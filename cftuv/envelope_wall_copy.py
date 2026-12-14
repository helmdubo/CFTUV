"""Separate all saved wall cuts and owned decal bindings of one independent Mesh copy."""

from __future__ import annotations

from collections import Counter
import uuid

from . import envelope_decal_rebind as rebind
from . import envelope_decal_reopen as saved
from . import envelope_production_mesh as mesh
from . import envelope_wall_records as records
from . import mesh_identity as identity
from .envelope_wall_cut import _follower


def _journal_plan(source, stamp, rows):
    # One authenticated set of physical edges, including the uncut joints.
    data = source.data
    keys = [edge for row in rows.values() for chain in row["joints"] for edge in chain]
    proof = identity._proof(data, None, stamp.namespace, stamp.ids, "EDGE", keys)
    binding = dict(version=1, domain="EDGE", mesh_id=stamp.namespace, keys=keys, proof=proof)
    plan = identity.plan_rebind(source, binding, fork=True)
    if not plan.forked:
        raise ValueError("WALL_COPY_NOT_DUPLICATED")
    if plan.repairs or any(not data.edges[i].use_seam for i in plan.indices):
        raise ValueError("WALL_CUT_SCOPE_CHANGED")
    faces = Counter(saved._checksum(key) for key in identity._elements(data, None, "FACE", stamp.ids))
    if any(faces[key] != 1 for row in rows.values() for key in row["faces"]):
        raise ValueError("WALL_CUT_SCOPE_CHANGED")
    return plan


def _updates(source, stamp, rows, plan):
    import bpy

    followers = {}
    for row in rows.values():
        child = _follower(source, row)
        if child is not None:
            row["token"] = followers[child] = uuid.uuid4().hex
    taken = {o.get(mesh.DECAL_SELECTION_PROPERTY) for o in bpy.data.objects
             if o.parent is None and mesh._belongs_to(o, source)}
    for obj in source.children:
        if records.FOLLOW in obj.keys():
            if obj not in followers:
                raise ValueError("WALL_CUT_FOLLOWER_CHANGED")
            yield obj, records.FOLLOW, followers[obj]
        if not any(k in obj.keys() for k in (saved.RECIPE, mesh.DECAL_SELECTION_PROPERTY, mesh.DECAL_REVISION_PROPERTY)):
            continue
        if obj.type != "MESH" or obj.parent_type != "OBJECT":
            raise ValueError("WALL_COPY_INVALID_CHILD")
        rebind._check_target(obj)
        recipe = saved._decode(obj.get(saved.RECIPE))
        binding = recipe["binding"]
        other = identity.plan_rebind(source, binding, reuse=plan)
        domain = binding["domain"]
        if identity._proof(source.data, None, stamp.namespace, stamp.ids, domain, binding["keys"]) != binding["proof"]:
            raise ValueError("MESH_IDENTITY_PROOF_MISMATCH")
        marker = mesh.element_selection_key(other.indices, faces=domain == "FACE")
        if marker in taken:
            raise ValueError("REBIND_SELECTION_CONFLICT")
        taken.add(marker)
        yield obj, mesh.DECAL_SELECTION_PROPERTY, marker
        yield obj, mesh.DECAL_SOURCE_PROPERTY, source.name
        yield obj, saved.RECIPE, saved.signed_recipe(dict(recipe, binding=other.binding))
    yield source.data, records.RECORDS, records.encoded(plan.binding["mesh_id"], rows)


def separate(context):
    from .envelope_production_operator import _session

    source = context.active_object
    data = source.data
    if data.users != 1 or not rebind.local_editable(data) or not rebind.local_editable(source):
        raise ValueError("WALL_CUT_SHARED_DATA")
    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    stamp = identity._stamp(data)
    rows = records.read_records(data, stamp.namespace)
    if not rows:
        raise ValueError("WALL_CUT_RECORD_INVALID")
    plan = _journal_plan(source, stamp, rows)
    updates = list(_updates(source, stamp, rows, plan))
    record = controller.width_build
    invalidate = record and (record.source_object_key == source.as_pointer() or (
        record.decal_binding and any(identity._token(obj) == record.decal_binding[1]
                                     for obj, key, _ in updates if key == saved.RECIPE)))
    rebind._publish(source, None, plan, None, updates)
    warnings = []
    if invalidate:
        rebind.release_after_rebind(controller, warnings)
    return f"Separated {source.name} with {len(rows)} saved wall cuts", warnings
