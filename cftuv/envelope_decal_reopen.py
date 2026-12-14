"""Persist the inputs of a successful native Build. Recreate handles only on explicit Adjust."""

from __future__ import annotations

import hashlib
import json
import math
from types import SimpleNamespace

from . import mesh_identity
from .bevel_faces import FACE_SIDES
from .envelope_kernel_backend import DEFAULT_KERNEL_BACKEND
from .envelope_request_policy import (
    ENVELOPE_DISSOLVE_UV_PERCENT_RANGE,
    ENVELOPE_FAN_DENSITY_ITEMS,
    ENVELOPE_MAX_STRETCH_PERCENT_RANGE,
    ENVELOPE_UV_POLICY_DIRECT_STRIP,
)


RECIPE = "cftuv_decal_recipe_v1"
OFFSET = "cftuv_decal_offset_v1"
MAPPING = "cftuv_decal_mapping_digest_v1"
OUTPUT = "cftuv_decal_output_digest_v1"
INVALID = "REOPEN_RECIPE_INVALID"


def _encode(value):
    return json.dumps(value, separators=(",", ":"), sort_keys=True, allow_nan=False)


def _checksum(value):
    return hashlib.blake2s(_encode(value).encode(), digest_size=16).hexdigest()


def _in_range(value, limits):
    return type(value) in (int, float) and limits[0] <= value <= limits[1]


def _index(value):
    return type(value) is int and 0 <= value <= 0x7fffffff


def _decode(text):
    try:
        data = json.loads(text)
        if not isinstance(data, dict) or data.pop("checksum") != _checksum(data):
            raise ValueError(INVALID)
        if (type(data["version"]) is not int or data["version"] != 1
                or not isinstance(data["binding"], dict)
                or data["binding"]["domain"] != ("EDGE" if data["side"] is None else "FACE")
                or not isinstance(data["mesh_digest"], str) or not data["mesh_digest"]
                or data["side"] not in (None, *FACE_SIDES) or type(data["sides_only"]) is not bool
                or data["density"] not in tuple(row[0] for row in ENVELOPE_FAN_DENSITY_ITEMS)
                or type(data["stretch"]) is not int or not _in_range(data["stretch"], ENVELOPE_MAX_STRETCH_PERCENT_RANGE)
                or not _in_range(data["dissolve"], ENVELOPE_DISSOLVE_UV_PERCENT_RANGE)
                or data["rim"] not in ("OFF", "STRICT", "MODERATE", "STRONG", "LIMIT")
                or data["uv"] != ENVELOPE_UV_POLICY_DIRECT_STRIP
                or not isinstance(data["roles"], str)
                or not isinstance(data["cuts"], list) or not all(map(_index, data["cuts"]))
                or not isinstance(data["depths"], list)
                or not all(_index(p) and isinstance(row, list) and all(map(_index, row)) for p, row in data["depths"])):
            raise ValueError(INVALID)
        return data
    except (TypeError, KeyError, ValueError, RecursionError, OverflowError) as exc:
        raise ValueError(INVALID) from exc


def clear_recipe(decal):
    # Build may also replace a native result with an empty or reference result.
    if decal is not None and RECIPE in decal.keys():
        del decal[RECIPE]


def check_rebuild(source, decal, selection):
    """An index match must still refer to the same elements after mesh edits."""
    if RECIPE not in decal.keys():
        return
    from .envelope_production_mesh import element_selection_key

    binding = _decode(decal[RECIPE])["binding"]
    indices = mesh_identity.resolve(source, binding)
    if selection != element_selection_key(indices, faces=binding["domain"] == "FACE"):
        raise ValueError("The original elements moved. The saved decal was left untouched.")


def signed_recipe(data):
    return _encode(dict(data, checksum=_checksum(data)))


def recipe_text(binding, digest, analysis, density, stretch, dissolve, uv):
    face = analysis.face.build if analysis.face is not None else None
    plan = face.plan if face else None
    return signed_recipe(dict(
        version=1, mesh_digest=digest, binding=binding, density=density, stretch=stretch,
        dissolve=dissolve, rim=analysis.rim_cleanup, uv=uv, depths=analysis.classifications,
        side=plan.side if plan else None, sides_only=bool(plan and plan.strip_sides_only),
        cuts=sorted(plan.cut_edges) if plan else [], roles=plan.role_signature.hex() if plan else "",
    ))


def save_recipe(source, decal, record, offset):
    analysis = record.analysis_bundle
    face = analysis.face.build if analysis.face is not None else None
    try:
        binding = mesh_identity.capture(source, record.selected, face)
        text = recipe_text(binding, record.mesh_digest or record.source_digest, analysis, record.density,
                           record.stretch_percent, record.dissolve_percent, record.uv_policy_id)
        note_commit(decal.data, offset)
        decal[RECIPE] = text
        return ""
    except Exception as exc:
        # The mesh has already been written. A stale recipe must never survive a failed capture.
        return f" | REOPEN_UNAVAILABLE {exc}"


def _mapping_proof(mesh, actual=None):
    from .envelope_resident_history import _digest
    from .envelope_production_mesh import DECAL_UV_LAYER, HOTSPOT_MESH_PROPERTY, SEGMENT_ATTRIBUTE, WINGS_MESH_PROPERTY, _read
    from .hotspot_islands import MARK_ATTRIBUTE

    if actual is None:
        import numpy as np

        uv = _read(mesh.uv_layers[DECAL_UV_LAYER].data, "uv", np.float32, 2)
        flags = _read(mesh.edges, "use_seam", np.bool_)
        attr = mesh.attributes.get(MARK_ATTRIBUTE)
        marks = None if attr is None else _read(attr.data, "value", np.int32)
        attr = mesh.attributes.get(SEGMENT_ATTRIBUTE)
        segments = None if attr is None else _read(attr.data, "value", np.int32)
    else:
        uv, flags, marks, segments = actual.uvs, actual.image.edge_buffers[2], actual.marks, actual.segments
    mapping = _encode([mesh.get(HOTSPOT_MESH_PROPERTY), mesh.get(WINGS_MESH_PROPERTY)])
    return _digest((uv, flags, b"" if marks is None else marks, b"" if segments is None else segments), mapping).hex()


def note_mapping(mesh):
    if OFFSET not in mesh.keys() or not len(mesh.polygons):
        return
    mesh[MAPPING] = _mapping_proof(mesh)


def mapping_current(mesh):
    """A remap must not sign an unrelated manual edit already present at its start."""
    if OFFSET not in mesh.keys() or not mesh.get(MAPPING):
        return False
    try:
        return mesh[MAPPING] == _mapping_proof(mesh)
    except (KeyError, TypeError, ValueError, RuntimeError):
        return False


def check_mapping(mesh, actual):
    from .envelope_resident_history import _mapped

    if _mapped(mesh) or MAPPING in mesh.keys():
        if mesh.get(MAPPING) != _mapping_proof(mesh, actual):
            raise ValueError("REOPEN_DECAL_CHANGED mapped UVs or marks")


def _output_proof(mesh):
    import numpy as np

    from . import envelope_production_mesh as m
    from .envelope_resident_history import _digest

    columns = (
        m._read(mesh.vertices, "co", np.float32, 3),
        m._read(mesh.edges, "vertices", np.int32, 2),
        m._read(mesh.loops, "vertex_index", np.int32),
        m._read(mesh.loops, "edge_index", np.int32),
        m._read(mesh.polygons, "loop_start", np.int32),
        m._read(mesh.attributes[m.DECAL_DOMAIN_ATTRIBUTE].data, "value", np.int32),
        m._read(mesh.attributes[m.DECAL_OWNER_ATTRIBUTE].data, "value", np.int32),
    )
    return _digest(columns, _encode([mesh.get(m.DECAL_WIDTH_PROPERTY), mesh.get(OFFSET),
                                     mesh.get(m.BEVEL_HOTSPOT_SIDE_PROPERTY)])).hex()


def check_output(mesh):
    if not mesh.get(OUTPUT) or not mesh.get(MAPPING):
        raise ValueError("REBIND_UNVERIFIED_OUTPUT")
    if not len(mesh.polygons) or mesh[OUTPUT] != _output_proof(mesh):
        raise ValueError("REOPEN_DECAL_CHANGED geometry or settings")
    check_mapping(mesh, None)


def note_commit(mesh, offset):
    # Like width, these belong to the mesh of the confirmed history step.
    mesh[OFFSET] = float(offset)
    if len(mesh.polygons):
        mesh[OUTPUT] = _output_proof(mesh)
    note_mapping(mesh)


def can_reopen(context, controller):
    """Constant-time eligibility only. Never read arrays, parse JSON or start Rust from poll."""
    active = getattr(context, "active_object", None)
    if active is None or getattr(active, "type", None) != "MESH" or active.mode != "OBJECT" or RECIPE not in active.keys():
        return False
    record = getattr(controller, "width_build", None)
    binding = getattr(record, "decal_binding", None)
    if binding and binding[1] == active.session_uid and record.preview_inputs is not None:
        # A deliberate change of policy during a live session still requires Build.
        if active.parent is not None and record.source_name == active.parent.name:
            return False
    return True


def _inputs(decal):
    from . import envelope_production_mesh as mesh

    data = _decode(decal[RECIPE])
    width, offset = decal.data.get(mesh.DECAL_WIDTH_PROPERTY), decal.data.get(OFFSET)
    if (type(width) is not float or not math.isfinite(width) or width <= 0
            or not _in_range(offset, (mesh.DECAL_OFFSET_MIN * (1 - 1e-7), mesh.DECAL_OFFSET_MAX))):
        raise ValueError(INVALID)
    settings = SimpleNamespace(envelope_debug_alpha=width, envelope_debug_fan_density=data["density"],
                               envelope_debug_max_stretch=data["stretch"], envelope_debug_dissolve_uv_tolerance=data["dissolve"])
    options = SimpleNamespace(offset=offset, uv_policy_id=data["uv"], rim_cleanup=data["rim"], kernel_backend=DEFAULT_KERNEL_BACKEND,
                              face_side=data["side"], strip_sides_only=data["sides_only"])
    return data, settings, options


def _sync_controls(context, settings, options, material):
    from .envelope_width_live import sync_width_field

    fields, panel = context.scene.hotspotuv_settings, context.scene.hotspotuv_decal_mesh
    for name, value in vars(settings).items():
        if name != "envelope_debug_alpha" and getattr(fields, name) != value:
            setattr(fields, name, value)
    panel.material_name = material.name
    panel.offset = options.offset
    panel.rim_cleanup = options.rim_cleanup
    panel.uv_policy_id = options.uv_policy_id
    if options.face_side is not None:
        panel.face_side, panel.strip_sides_only = options.face_side, options.strip_sides_only
    sync_width_field(context)


def _protect_edits(decal):
    """The live writer replaces all geometry layers. Refuse data it cannot reproduce."""
    import numpy as np

    from . import envelope_production_mesh as mesh
    from .hotspot_islands import MARK_ATTRIBUTE

    data = decal.data
    if data.shape_keys or decal.vertex_groups or len(data.uv_layers) != 1 or data.has_custom_normals:
        raise ValueError("REOPEN_DECAL_CHANGED custom layers or weights")
    flat = data.attributes.get("sharp_face")
    if not flat or (flat.domain, flat.data_type) != ("FACE", "BOOLEAN"):
        raise ValueError("REOPEN_DECAL_CHANGED shading")
    allowed = {
        "position", ".edge_verts", ".corner_vert", ".corner_edge", "uv_seam",
        ".select_vert", ".select_edge", ".select_poly", ".vs.UVMap", ".es.UVMap",
        mesh.DECAL_UV_LAYER, mesh.DECAL_DOMAIN_ATTRIBUTE, mesh.DECAL_OWNER_ATTRIBUTE,
    }
    if mesh.HOTSPOT_MESH_PROPERTY in data.keys():
        allowed.add(MARK_ATTRIBUTE)
    if mesh.WINGS_MESH_PROPERTY in data.keys():
        allowed.add(mesh.SEGMENT_ATTRIBUTE)
    for attr in data.attributes:
        if attr.name in allowed:
            continue
        if attr.name in ("sharp_face", "sharp_edge", ".pn.UVMap", "material_index"):
            dtype = np.int32 if attr.name == "material_index" else np.bool_
            if np.all(mesh._read(attr.data, "value", dtype) == (attr.name == "sharp_face")):
                continue
        raise ValueError(f"REOPEN_DECAL_CHANGED attribute {attr.name}")


def check_resumed(record, source, decal):
    """A second Adjust can reuse the engine only while the saved result still belongs to it."""
    from . import envelope_production_mesh as mesh

    if not getattr(record, "reopened", None):
        return
    if not source or not decal or decal.parent != source or RECIPE not in decal.keys():
        raise ValueError("REOPEN_SOURCE_MISSING")
    if decal.data.users != 1 or source.data.users != 1 or decal.mode != "OBJECT":
        raise ValueError("REOPEN_SHARED_DATA")
    _protect_edits(decal)
    if OUTPUT in decal.data.keys():
        check_output(decal.data)
    elif record.analysis_bundle.legacy_output != (_output_proof(decal.data), _mapping_proof(decal.data)):
        raise ValueError("REOPEN_DECAL_CHANGED missing or stale output proof")
    check_rebuild(source, decal, decal[mesh.DECAL_SELECTION_PROPERTY])


def _restore(context):
    from . import envelope_production_mesh as mesh
    from .envelope_production_operator import _remember_written, _session
    from .envelope_reopen_native import prepare

    decal = context.active_object
    source = decal.parent
    if source is None or source.type != "MESH" or source.mode != "OBJECT":
        raise ValueError("REOPEN_SOURCE_MISSING")
    if (decal.data.users != 1 or source.data.users != 1 or decal.library or decal.data.library
            or source.library or source.data.library):
        raise ValueError("REOPEN_SHARED_DATA")
    if len(decal.data.materials) != 1 or decal.data.materials[0] is None:
        raise ValueError("REOPEN_DECAL_CHANGED material")
    data, settings, options = _inputs(decal)
    _protect_edits(decal)
    if OUTPUT in decal.data.keys():
        check_output(decal.data)
    try:
        selected = mesh_identity.resolve(source, data["binding"])
    except ValueError as exc:
        raise ValueError(f"REOPEN_IDENTITY_INVALID {exc}") from exc
    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    bundle, sources, revision, run, arrays = prepare(
        controller, source, decal, selected, settings, options,
        faces=options.face_side is not None, mesh_digest=data["mesh_digest"], classifications=data["depths"],
        cut_edges=data["cuts"], role_signature=data["roles"],
    )
    engine = run.resident.seed.engine
    try:
        if OUTPUT not in decal.data.keys():
            # Earlier scenes have no output hash. Remember only the verified
            # cold image in memory until the next successful width commit.
            bundle.legacy_output = _output_proof(decal.data), _mapping_proof(decal.data)
        alias = (decal[mesh.DECAL_SOURCE_PROPERTY], decal[mesh.DECAL_REVISION_PROPERTY])
        _remember_written(controller, settings, source, source.as_pointer(), source.data.as_pointer(), bundle,
                          sources, revision, run, options.offset, arrays, decal.name, reopened=alias)
        _sync_controls(context, settings, options, decal.data.materials[0])
    except Exception:
        if controller.width_engine is engine:
            from .envelope_resident_history import detach

            detach(controller, forget=True)
        elif not engine.released:
            engine.release()
        raise


def reopen_problem(context):
    try:
        _restore(context)
    except Exception as exc:
        message = str(exc)
        return message if message.startswith("REOPEN_") else f"REOPEN_FAILED {type(exc).__name__} {message}"
    return ""
