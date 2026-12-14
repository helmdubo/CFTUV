"""Persistent Mesh element references. The caller also checks the analysis revision."""

from __future__ import annotations

import hashlib
import json
import uuid
from dataclasses import dataclass

import numpy as np

from .analysis_source_buffers import _read, read_source_buffers


MESH_ID = ".cftuv_mesh_id_v1"
VERTEX_ID = ".cftuv_vertex_id_v1"
HIGH_WATER = ".cftuv_vertex_max_v1"
_FIELDS = {"version", "mesh_id", "domain", "keys", "proof"}
_MAX_ID = 0x7fffffff


def _source(obj):
    if getattr(obj, "type", None) != "MESH" or obj.mode not in ("EDIT", "OBJECT"):
        raise ValueError("MESH_IDENTITY_SOURCE_INVALID")
    if obj.mode == "EDIT":
        import bmesh

        return obj.data, bmesh.from_edit_mesh(obj.data)
    return obj.data, None


def _token(block):
    return getattr(block, "session_uid", None) or (block.as_pointer() if hasattr(block, "as_pointer") else id(block))


def _copies(mesh, namespace):
    import bpy

    # Mesh.copy() copies custom properties too. Linked objects sharing ONE Mesh are fine.
    return tuple(sorted(_token(other) for other in bpy.data.meshes if other != mesh and other.get(MESH_ID) == namespace))


def _hex_digest(value):
    return isinstance(value, str) and len(value) == 32 and all(c in "0123456789abcdef" for c in value)


def _namespace(mesh, new, *, allow_copy=False):
    value = uuid.uuid4().hex if new else mesh.get(MESH_ID)
    if not _hex_digest(value):
        raise ValueError("MESH_IDENTITY_NAMESPACE_INVALID")
    if not allow_copy and _copies(mesh, value):
        raise ValueError("MESH_IDENTITY_NAMESPACE_COLLISION")
    return value


def _identity(mesh, bm, *, create):
    attr = mesh.attributes.get(VERTEX_ID)
    if attr is not None and (attr.domain, attr.data_type) != ("POINT", "INT"):
        raise ValueError("MESH_IDENTITY_ATTRIBUTE_CONFLICT")
    layer = bm.verts.layers.int.get(VERTEX_ID) if bm is not None else attr
    size = len(bm.verts if bm is not None else mesh.vertices)
    if MESH_ID not in mesh:
        if not create or layer is not None or attr is not None:
            raise ValueError("MESH_IDENTITY_NAMESPACE_MISSING")
        if HIGH_WATER in mesh:
            raise ValueError("MESH_IDENTITY_ATTRIBUTE_CONFLICT")
        return _namespace(mesh, True), np.arange(1, size + 1, dtype=np.int32), True
    namespace = _namespace(mesh, False)
    if layer is None:
        raise ValueError("MESH_IDENTITY_ATTRIBUTE_MISSING")
    if bm is None:
        ids = _read(attr.data, "value", np.int32)
    else:
        ids = np.fromiter((v[layer] for v in bm.verts), np.int32, size)
    if len(ids) != size or (ids <= 0).any() or np.unique(ids).size != size:
        raise ValueError("MESH_IDENTITY_VERTEX_IDS_INVALID")
    return namespace, ids, False


def _install(mesh, bm, namespace, ids):
    # Allocate only after validating the entire selection. Creating a custom data
    # layer can invalidate element references, so fetch the vertices afterwards.
    layers = bm.verts.layers.int if bm is not None else mesh.attributes
    layer = None
    try:
        layer = layers.new(VERTEX_ID) if bm is not None else layers.new(VERTEX_ID, "INT", "POINT")
        if layer.name != VERTEX_ID:
            raise ValueError("MESH_IDENTITY_ATTRIBUTE_CONFLICT")
        if bm is None:
            layer.data.foreach_set("value", ids)
        else:
            for v, value in zip(bm.verts, ids, strict=True):
                v[layer] = int(value)
        mesh[HIGH_WATER] = len(ids)
        mesh[MESH_ID] = namespace
    except (AttributeError, RuntimeError, TypeError, ValueError) as exc:
        if layer is not None:
            layers.remove(layer)
        for name in (MESH_ID, HIGH_WATER):
            if name in mesh:
                del mesh[name]
        raise ValueError("MESH_IDENTITY_WRITE_FAILED") from exc


def _proof(mesh, bm, namespace, ids, domain, keys):
    # Bind the recipe to the ordered ID column, independently of the native
    # analysis digest (geometry, seams and topology). No name or selection flags.
    counts = (len(mesh.edges), len(mesh.polygons)) if bm is None else (len(bm.edges), len(bm.faces))
    digest = hashlib.blake2s(digest_size=16, person=b"MESHID01")
    digest.update(ids)
    digest.update(json.dumps([namespace, counts, domain, keys], separators=(",", ":")).encode("ascii"))
    return digest.hexdigest()


def _key(vertices, domain):
    # Edge orientation is immaterial. A face keeps its winding, up to rotation.
    if domain == "EDGE":
        a, b = vertices
        return (a, b) if a < b else (b, a)
    start = vertices.index(min(vertices))
    return vertices[start:] + vertices[:start]


def _rows(mesh, bm, domain):
    if bm is None:
        return mesh.edges if domain == "EDGE" else mesh.polygons
    bm.verts.ensure_lookup_table()
    rows = bm.edges if domain == "EDGE" else bm.faces
    rows.ensure_lookup_table()
    return rows


def _row_key(row, index, bm, ids, domain):
    if bm is None:
        vertices = row.vertices
        if any(not 0 <= v < len(ids) for v in vertices):
            raise ValueError("MESH_IDENTITY_INDEX_INVALID")
    else:
        if row.index != index or any(not 0 <= v.index < len(ids) or bm.verts[v.index] != v for v in row.verts):
            raise ValueError("MESH_IDENTITY_INDEX_INVALID")
        vertices = (v.index for v in row.verts)
    return _key(tuple(int(ids[v]) for v in vertices), domain)


def _selected(rows, bm, ids, domain, selected):
    indices = tuple(selected)
    if (not indices or any(type(i) is not int or not 0 <= i < len(rows) for i in indices)
            or len(set(indices)) != len(indices)):
        raise ValueError("MESH_IDENTITY_SELECTION_INVALID")
    return [list(_row_key(rows[i], i, bm, ids, domain)) for i in sorted(indices)]


def _validate_keys(keys, domain):
    if not isinstance(keys, list) or not keys:
        raise ValueError("MESH_IDENTITY_KEYS_INVALID")
    wanted = set()
    for key in keys:
        if (not isinstance(key, list) or (len(key) != 2 if domain == "EDGE" else len(key) < 3)
                or any(type(v) is not int or not 0 < v <= _MAX_ID for v in key)
                or len(set(key)) != len(key)):
            raise ValueError("MESH_IDENTITY_KEYS_INVALID")
        wanted.add(tuple(key))
    if len(wanted) != len(keys):
        raise ValueError("MESH_IDENTITY_KEYS_AMBIGUOUS")
    return wanted


def capture(source_obj, selected, face_build) -> dict:
    """Capture source elements after a successful Build, before leaving Edit Mode."""
    mesh, bm = _source(source_obj)
    namespace, ids, new = _identity(mesh, bm, create=True)
    domain = "EDGE" if face_build is None else "FACE"
    rows = _rows(mesh, bm, domain)
    keys = _selected(rows, bm, ids, domain, selected if face_build is None else face_build.plan.selected)
    _validate_keys(keys, domain)
    proof = _proof(mesh, bm, namespace, ids, domain, keys)
    if new:
        _install(mesh, bm, namespace, ids)
    return dict(version=1, mesh_id=namespace, domain=domain, keys=keys, proof=proof)


def _vertex_ids(ids, indices):
    if (indices < 0).any() or (indices >= len(ids)).any():
        raise ValueError("MESH_IDENTITY_INDEX_INVALID")
    return ids[indices]


def _elements(mesh, bm, domain, ids):
    rows = _rows(mesh, bm, domain)
    if bm is not None:
        for i, row in enumerate(rows):
            yield _row_key(row, i, bm, ids, domain)
    elif domain == "EDGE":
        pairs = _vertex_ids(ids, _read(rows, "vertices", np.int32, 2)).reshape(-1, 2)
        pairs.sort(axis=1)
        yield from zip(*pairs.T.tolist())
    else:
        vertices = _vertex_ids(ids, _read(mesh.loops, "vertex_index", np.int32)).tolist()
        sizes = _read(rows, "loop_total", np.int32)
        if (sizes < 3).any() or sizes.sum() != len(vertices):
            raise ValueError("MESH_IDENTITY_INDEX_INVALID")
        start = 0
        for size in sizes.tolist():
            yield _key(tuple(vertices[start:start + size]), domain)
            start += size


def _validate_binding(binding):
    if (not isinstance(binding, dict) or binding.keys() != _FIELDS
            or type(binding["version"]) is not int or binding["version"] != 1
            or binding["domain"] not in ("EDGE", "FACE")):
        raise ValueError("MESH_IDENTITY_BINDING_INVALID")


def _match(mesh, bm, domain, ids, wanted):
    found = {}
    for index, key in enumerate(_elements(mesh, bm, domain, ids)):
        if key in wanted:
            if key in found:
                raise ValueError("MESH_IDENTITY_KEYS_AMBIGUOUS")
            found[key] = index
    if len(found) != len(wanted):
        raise ValueError("MESH_IDENTITY_KEYS_MISSING")
    return tuple(found.values())


def resolve(source_obj, binding) -> tuple[int, ...]:
    """Resolve every key exactly once. Never create or repair IDs while reading."""
    _validate_binding(binding)
    mesh, bm = _source(source_obj)
    namespace, ids, _ = _identity(mesh, bm, create=False)
    if namespace != binding["mesh_id"]:
        raise ValueError("MESH_IDENTITY_NAMESPACE_MISMATCH")
    domain, keys = binding["domain"], binding["keys"]
    wanted = _validate_keys(keys, domain)
    if _proof(mesh, bm, namespace, ids, domain, keys) != binding["proof"]:
        raise ValueError("MESH_IDENTITY_PROOF_MISMATCH")
    return _match(mesh, bm, domain, ids, wanted)


@dataclass(frozen=True, slots=True)
class _Stamp:
    namespace: str
    column: bytes
    high: int | None

    @property
    def ids(self):
        return np.frombuffer(self.column, np.int32)


@dataclass(frozen=True, slots=True, repr=False)
class RebindPlan:
    indices: tuple[int, ...]
    repairs: int
    _encoded: str
    _before: _Stamp
    _after: _Stamp
    _guard: tuple

    @property
    def binding(self) -> dict:
        return json.loads(self._encoded)

    @property
    def forked(self) -> bool:
        return self._before.namespace != self._after.namespace


def _object_mesh(obj):
    if getattr(obj, "mode", None) != "OBJECT" or getattr(getattr(obj, "data", None), "is_editmode", False):
        raise ValueError("MESH_IDENTITY_OBJECT_MODE_REQUIRED")
    return _source(obj)[0]


def _stamp(mesh):
    if MESH_ID not in mesh:
        raise ValueError("MESH_IDENTITY_NAMESPACE_MISSING")
    namespace = _namespace(mesh, False, allow_copy=True)
    attr = mesh.attributes.get(VERTEX_ID)
    if attr is None:
        raise ValueError("MESH_IDENTITY_ATTRIBUTE_MISSING")
    if (attr.domain, attr.data_type) != ("POINT", "INT"):
        raise ValueError("MESH_IDENTITY_ATTRIBUTE_CONFLICT")
    ids = _read(attr.data, "value", np.int32)
    if len(ids) != len(mesh.vertices) or (ids < 0).any():
        raise ValueError("MESH_IDENTITY_VERTEX_IDS_INVALID")
    high = mesh.get(HIGH_WATER)
    if HIGH_WATER in mesh and (type(high) is not int or not 0 < high <= _MAX_ID):
        raise ValueError("MESH_IDENTITY_HIGH_WATER_INVALID")
    return _Stamp(namespace, ids.tobytes(), high)


def _guard(obj, namespace):
    # Only the explicit, potentially delayed rebind needs a snapshot of the
    # current mesh. The analysis digest in the saved recipe may already be old.
    source = read_source_buffers(obj)
    digest = hashlib.blake2s()
    for column in (source.positions, source.edge_vertices, source.edge_seams,
                   source.loop_vertices, source.face_starts, source.face_sizes):
        digest.update(column.nbytes.to_bytes(8, "little"))
        digest.update(column)
    return _token(obj), _token(obj.data), digest.digest(), _copies(obj.data, namespace)


def _repair(stamp, namespace, reserved):
    ids = stamp.ids
    values, inverse, counts = np.unique(ids, return_inverse=True, return_counts=True)
    # Never crown one duplicate as the original. Every copy receives a fresh ID.
    dirty = (ids == 0) | (counts[inverse] > 1)
    repairs = int(dirty.sum())
    high = max(stamp.high or 0, reserved, int(values[-1]) if values.size else 0)
    if high + repairs > _MAX_ID:
        raise ValueError("MESH_IDENTITY_IDS_EXHAUSTED")
    if not repairs:
        return _Stamp(namespace, stamp.column, high), 0
    new = ids.copy()
    new[dirty] = np.arange(high + 1, high + repairs + 1, dtype=np.int32)
    return _Stamp(namespace, new.tobytes(), high + repairs), repairs


def _check_plan(obj, plan, expected):
    try:
        mesh = _object_mesh(obj)
        if (_stamp(mesh) == expected and _guard(obj, plan._before.namespace) == plan._guard
                and (not plan.forked or not _copies(mesh, plan._after.namespace))):
            return mesh
    except (ValueError, AttributeError, ReferenceError, RuntimeError) as exc:
        raise ValueError("MESH_IDENTITY_PLAN_STALE") from exc
    raise ValueError("MESH_IDENTITY_PLAN_STALE")


def plan_rebind(source_obj, binding, *, selected=None, fork=False, reserved_max=0, reuse=None) -> RebindPlan:
    """Plan a new binding to an explicitly authenticated recipe, without writing to Blender.

    Pass the maximum ID from all sibling recipes for files predating HIGH_WATER.
    A sibling can reuse the first plan's proposed vertex column and namespace.
    """
    _validate_binding(binding)
    if not _hex_digest(binding["mesh_id"]) or not _hex_digest(binding["proof"]):
        raise ValueError("MESH_IDENTITY_BINDING_INVALID")
    if (type(reserved_max) is not int or not 0 <= reserved_max <= _MAX_ID or type(fork) is not bool
            or (reuse is not None and not isinstance(reuse, RebindPlan))):
        raise ValueError("MESH_IDENTITY_OPTIONS_INVALID")
    domain = binding["domain"]
    wanted = _validate_keys(binding["keys"], domain)
    if any(_key(key, domain) != key for key in wanted):
        raise ValueError("MESH_IDENTITY_KEYS_INVALID")
    original = {v for key in wanted for v in key}
    reserved = max(reserved_max, max(original))
    if reuse is None:
        mesh = _object_mesh(source_obj)
        before = _stamp(mesh)
        guard = _guard(source_obj, before.namespace)
        if guard[-1] and not fork:
            raise ValueError("MESH_IDENTITY_NAMESPACE_COLLISION")
        namespace = _namespace(mesh, True) if guard[-1] else before.namespace
        after, repairs = _repair(before, namespace, reserved)
    else:
        mesh = _check_plan(source_obj, reuse, reuse._before)
        before, after, repairs, guard = reuse._before, reuse._after, reuse.repairs, reuse._guard
        if reserved > after.high - repairs:
            raise ValueError("MESH_IDENTITY_RESERVATION_MISSING")
    if binding["mesh_id"] != before.namespace and not (fork and selected is not None):
        raise ValueError("MESH_IDENTITY_NAMESPACE_MISMATCH")
    if selected is None:
        if repairs and any(v in original for v in before.ids[before.ids != after.ids].tolist()):
            raise ValueError("MESH_IDENTITY_KEYS_AMBIGUOUS")
        indices = _match(mesh, None, domain, after.ids, wanted)
    else:
        try:
            indices = tuple(selected)
        except TypeError as exc:
            raise ValueError("MESH_IDENTITY_SELECTION_INVALID") from exc
    keys = _selected(_rows(mesh, None, domain), None, after.ids, domain, indices)
    if selected is not None:
        indices = _match(mesh, None, domain, after.ids, _validate_keys(keys, domain))
    proof = _proof(mesh, None, after.namespace, after.ids, domain, keys)
    new = dict(version=1, mesh_id=after.namespace, domain=domain, keys=keys, proof=proof)
    return RebindPlan(indices, repairs, json.dumps(new, separators=(",", ":")), before, after, guard)


def _write_stamp(mesh, stamp, *, restoring=False):
    rows = mesh.attributes[VERTEX_ID].data
    if _read(rows, "value", np.int32).tobytes() != stamp.column:
        if restoring:
            # A bulk setter can fail after a partial write.
            for item, value in zip(rows, stamp.ids, strict=True):
                if item.value != value:
                    item.value = int(value)
        else:
            rows.foreach_set("value", stamp.ids)
    if mesh.get(HIGH_WATER) != stamp.high:
        if stamp.high is None:
            del mesh[HIGH_WATER]
        else:
            mesh[HIGH_WATER] = stamp.high
    if mesh.get(MESH_ID) != stamp.namespace:
        mesh[MESH_ID] = stamp.namespace


def _transition(obj, plan, old, new):
    mesh = _check_plan(obj, plan, old)
    if old == new:
        return
    try:
        _write_stamp(mesh, new)
        _check_plan(obj, plan, new)
    except Exception as exc:
        try:
            _write_stamp(mesh, old, restoring=True)
            if _stamp(mesh) != old:
                raise ValueError("MESH_IDENTITY_RESTORE_MISMATCH")
        except Exception as failure:
            raise ValueError("MESH_IDENTITY_ROLLBACK_FAILED") from failure
        raise ValueError("MESH_IDENTITY_WRITE_FAILED") from exc


def apply_rebind(source_obj, plan: RebindPlan) -> None:
    """Apply only the primary plan after confirmation and validation of all siblings."""
    _transition(source_obj, plan, plan._before, plan._after)


def rollback_rebind(source_obj, plan: RebindPlan) -> None:
    """Restore a committed primary plan if a later step in the caller's transaction failed."""
    _transition(source_obj, plan, plan._after, plan._before)
