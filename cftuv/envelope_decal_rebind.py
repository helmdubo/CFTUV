"""Explicit replacement of one saved native decal. No writes while resolving the source."""

from __future__ import annotations

from . import envelope_decal_reopen as saved
from . import envelope_production_mesh as mesh
from . import mesh_identity
from .envelope_wall_records import FOLLOW, RECORDS


def local_editable(item):
    # Older Blender IDs expose ownership but may lack the editability flag.
    return (item.library is None and getattr(item, "override_library", None) is None
            and getattr(item, "is_editable", True))


def _check_target(decal, *, source_mode="OBJECT"):
    source, old = decal.parent, decal.data
    if source is None or source.type != "MESH" or source.mode != source_mode or decal.mode != "OBJECT":
        raise ValueError("REBIND_SOURCE_MISSING")
    if (old.users != 1 or source.data.users != 1 or old.use_fake_user
            or not all(local_editable(item) for item in (decal, old, source, source.data))):
        raise ValueError("REOPEN_SHARED_DATA")
    if len(old.materials) != 1 or old.materials[0] is None or decal.material_slots[0].link != "DATA":
        raise ValueError("REOPEN_DECAL_CHANGED material")
    if mesh.DECAL_REVISION_PROPERTY not in decal or mesh.DECAL_SELECTION_PROPERTY not in decal:
        raise ValueError("REBIND_MISSING_OWNER")
    allowed = {
        saved.OFFSET, saved.MAPPING, saved.OUTPUT, mesh.DECAL_WIDTH_PROPERTY,
        mesh.HOTSPOT_MESH_PROPERTY, mesh.WINGS_MESH_PROPERTY, mesh.BEVEL_HOTSPOT_SIDE_PROPERTY,
    }
    if old.animation_data or set(old.keys()) - allowed or decal.modifiers:
        raise ValueError("REOPEN_DECAL_CHANGED custom data or modifiers")
    saved._protect_edits(decal)
    saved.check_output(old)
    return source


def _hotspot(old):
    from .hotspot_blender import face_codes, mesh_record

    record, error = mesh_record(old)
    if error:
        raise ValueError(f"REBIND_MAPPING_INVALID {error}")
    if record is None:
        return None
    codes = face_codes(old, len(old.polygons))
    if (codes is None or (codes != record.default).any()
            or any(item.code != record.default for item in record.islands)):
        # Island anchors belong to the old surface. Do not guess their new owners.
        raise ValueError("REBIND_LOCAL_MARKS")
    text = old[mesh.HOTSPOT_MESH_PROPERTY]
    mesh._require_rim_mapping(text)
    return text


def _selected(source, faces):
    rows = source.data.polygons if faces else source.data.edges
    result = tuple(row.index for row in rows if row.select and not row.hide)
    if not result:
        raise ValueError("REBIND_SELECT_SOURCE_FACES" if faces else "REBIND_SELECT_SOURCE_EDGES")
    return result


def _resolve(source, decal, binding, use_selection, fork):
    import bpy

    faces = binding["domain"] == "FACE"
    children = [o for o in source.children if o != decal and o.type == "MESH"
                and (saved.RECIPE in o or mesh.DECAL_SELECTION_PROPERTY in o)]
    siblings = [(o, saved._decode(o[saved.RECIPE])) for o in children if saved.RECIPE in o]
    high = max((v for _, row in siblings for key in row["binding"]["keys"] for v in key), default=0)
    plan = mesh_identity.plan_rebind(source, binding, selected=_selected(source, faces) if use_selection else None,
                                     fork=fork, reserved_max=high)
    # Wall records also own the Mesh namespace, even on a UV-only belt.
    # Re-signing the decal siblings alone would orphan those records.
    if plan.forked and RECORDS in source.data:
        raise ValueError("WALL_CUT_FORK_UNSUPPORTED cannot separate mesh IDs while wall cuts are saved")
    selection = mesh.element_selection_key(plan.indices, faces=faces)
    # Two valid bindings can exchange numeric indices in a single edit.
    # Check the whole proposed assignment before publishing either marker.
    # Build can still find detached decals by their previous source name.
    # Reserve their markers, but never rewrite their bindings by name.
    taken = {obj.get(mesh.DECAL_SELECTION_PROPERTY) for obj in bpy.data.objects
             if obj.parent is None and mesh._belongs_to(obj, source)}
    if selection in taken:
        raise ValueError("REBIND_SELECTION_CONFLICT")
    taken.add(selection)
    updates = []
    recipes = dict(siblings)
    for obj in children:
        marker = obj.get(mesh.DECAL_SELECTION_PROPERTY)
        before = len(updates)
        if obj in recipes:
            row = recipes[obj]
            other = row["binding"]
            try:
                rebound = mesh_identity.plan_rebind(source, other, reuse=plan)
            except ValueError as exc:
                # Keep an unresolved sibling's original keys for its own manual
                # replacement. A fork must migrate the whole namespace together.
                if plan.forked or str(exc) not in ("MESH_IDENTITY_KEYS_MISSING", "MESH_IDENTITY_KEYS_AMBIGUOUS"):
                    raise
            else:
                current = mesh.element_selection_key(rebound.indices, faces=other["domain"] == "FACE")
                if marker != current:
                    updates.append((obj, mesh.DECAL_SELECTION_PROPERTY, current))
                    marker = current
                if plan.forked or plan.repairs:
                    updates.append((obj, saved.RECIPE, saved.signed_recipe(dict(row, binding=rebound.binding))))
        if marker in taken:
            raise ValueError("REBIND_SELECTION_CONFLICT")
        taken.add(marker)
        if len(updates) != before and (not local_editable(obj) or obj.mode != "OBJECT"):
            raise ValueError("REBIND_SIBLING_READ_ONLY")
    return plan, selection, updates


def _candidate(controller, source, indices, binding, settings, options, name, hotspot, material, *, edit_edges=False):
    import bpy
    from .envelope_reopen_native import prepare_rebind

    analysis, _, revision, run, arrays, wings = prepare_rebind(
        controller, source, indices, settings, options, faces=options.face_side is not None, edit_edges=edit_edges,
    )
    candidate = None
    try:
        try:
            text = saved.recipe_text(binding, revision.digest, analysis, settings.envelope_debug_fan_density,
                                     settings.envelope_debug_max_stretch, settings.envelope_debug_dissolve_uv_tolerance,
                                     options.uv_policy_id)
            saved._decode(text)
            candidate, marked = mesh._build_mesh(name, arrays, hotspot, wings, options.face_side)
            if marked != arrays.seam_count:
                raise ValueError(f"REBIND_SEAM_MISSING {marked} of {arrays.seam_count}")
            if material is not None:
                candidate.materials.append(material)
            mesh._record_width(candidate, settings.envelope_debug_alpha)
            saved.note_commit(candidate, options.offset)
            return candidate, text, arrays.source_revision, sorted({code for _, code, _ in arrays.warnings})
        finally:
            run.resident.seed.engine.release()
    except Exception:
        if candidate is not None and not candidate.users:
            bpy.data.meshes.remove(candidate)
        raise


def _stage(controller, source, decal, plan, data, settings, options):
    return _candidate(controller, source, plan.indices, plan.binding, settings, options, decal.data.name,
                      _hotspot(decal.data), decal.data.materials[0])


def _publish(source, decal, plan, candidate, updates):
    import bpy

    # A namespace-only fork commits the journal and recipes without a mesh swap.
    old = decal.data if decal is not None else None
    before = [(obj, key, obj.get(key)) for obj, key, _ in updates]
    applied = False
    try:
        mesh_identity.apply_rebind(source, plan)
        applied = True
        if decal is not None:
            decal.data = candidate
        for obj, key, value in updates:
            obj[key] = value
        if ((decal is not None and decal.data != candidate)
                or any(obj.get(key) != value for obj, key, value in updates)):
            raise ValueError("REBIND_WRITE_FAILED")
    except Exception:
        if applied:
            try:
                if decal is not None:
                    decal.data = old
                for obj, key, value in before:
                    if value is None:
                        if key in obj:
                            del obj[key]
                    elif obj.get(key) != value:
                        obj[key] = value
            finally:
                mesh_identity.rollback_rebind(source, plan)
        raise
    finally:
        if candidate is not None and not candidate.users:
            bpy.data.meshes.remove(candidate)
    return old


def release_after_rebind(controller, warnings):
    """Publication has committed. A cleanup failure cannot cancel the edit."""
    from .envelope_resident_history import detach

    try:
        detach(controller, forget=True)
    except Exception as exc:
        warnings.append(f"REBIND_SESSION_RELEASE {exc}")
    finally:
        controller.width_build = None


def rebind(context, *, use_selection, fork):
    import bpy
    from .envelope_production_operator import _session

    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    decal = context.active_object
    if FOLLOW in decal.keys():
        raise ValueError("WALL_CUT_LINKED_DECAL use Move Wall UV Cut on the source")
    source = _check_target(decal)
    data, settings, options = saved._inputs(decal)
    plan, selection, updates = _resolve(source, decal, data["binding"], use_selection, fork)
    record = controller.width_build
    invalidate = record and (record.source_object_key == source.as_pointer()
                             or (record.decal_binding and record.decal_binding[1] == decal.session_uid))
    candidate, text, revision, warnings = _stage(controller, source, decal, plan, data, settings, options)
    updates.extend(((decal, saved.RECIPE, text), (decal, mesh.DECAL_SOURCE_PROPERTY, source.name),
                    (decal, mesh.DECAL_REVISION_PROPERTY, revision), (decal, mesh.DECAL_SELECTION_PROPERTY, selection)))
    old = _publish(source, decal, plan, candidate, updates)
    if invalidate:
        release_after_rebind(controller, warnings)
    try:
        if not old.users:
            name = old.name
            bpy.data.meshes.remove(old)
            candidate.name = name
    except RuntimeError as exc:
        warnings.append(f"REBIND_MESH_CLEANUP {exc}")
    unit = data["binding"]["domain"].lower() + ("s" if len(plan.indices) != 1 else "")
    return f"{decal.name} rebound to {len(plan.indices)} {unit}, {plan.repairs} new vertex IDs", warnings
