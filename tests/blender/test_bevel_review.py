"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_bevel_review.py"""

import sys
from pathlib import Path
from types import SimpleNamespace

import bmesh
import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT  # noqa: E402

assert REPO_ROOT == Path(__file__).resolve().parents[2]

from test_bevel_faces_build import _clean, _cube, _enter_face_selection, _mesh_state, _modifier_bevel, _object  # noqa: E402

import cftuv  # noqa: E402
from cftuv import bevel_review as ui  # noqa: E402
from cftuv.bevel_native import face_plan, roles_unchanged  # noqa: E402
from cftuv.bevel_provenance import PROOF, valid_roles  # noqa: E402


def _values():
    bm = bmesh.from_edit_mesh(bpy.context.active_object.data)
    layer = bm.faces.layers.int.get(ui.ROLE_ATTRIBUTE)
    return None if layer is None else [face[layer] for face in bm.faces]


def _select(obj, *indices):
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(obj.data)
    for face in bm.faces:
        if face.index in indices:
            face.select_set(True)
    bmesh.update_edit_mesh(obj.data, destructive=False)


def _automatic_roles():
    _clean()
    obj = _modifier_bevel("Bevel", "cube", 1, False)
    obj.location.x = 10
    truth = {p.index for p in obj.data.polygons if p.material_index == 1}
    _enter_face_selection(obj, truth)
    before = _mesh_state(obj)
    points, text = ui._preview(bpy.context)
    assert list(map(len, points)) == [12 * 6, 8 * 3, 0], text
    assert all(9 <= p[0] <= 11 for group in points for p in group)
    assert _mesh_state(obj) == before and _values() is None
    plan, _, _ = face_plan(obj, "BOTH")
    assert not plan.refusal and roles_unchanged(obj, plan)
    _select(obj, min(plan.split.strip))
    assert roles_unchanged(obj, plan)
    assert bpy.ops.hotspotuv.bevel_role(role="EXCLUDE") == {"FINISHED"}
    _select(obj, *truth)
    assert not roles_unchanged(obj, plan)
    try:
        bpy.ops.hotspotuv.build_envelope_decal_mesh()
    except RuntimeError as exc:
        assert "BEVEL_SPLIT_UNRESOLVED" in str(exc), exc
    else:
        raise AssertionError("Build accepted a selected excluded face")
    assert bpy.data.objects.get(obj.name + ".CFTUV_Decal") is None
    assert _mesh_state(obj) == before


def _manual_roles():
    _clean()
    obj = _object("Roles", _cube())
    _enter_face_selection(obj, set())
    apply = bpy.ops.hotspotuv.bevel_role
    assert "UNDO" in ui.HOTSPOTUV_OT_BevelRole.bl_options
    assert apply(role="STRIP") == {"CANCELLED"} and _values() is None
    _select(obj, 0)
    assert apply(role="AUTO") == {"CANCELLED"} and _values() is None
    before = _mesh_state(obj)
    assert apply(role="STRIP") == {"FINISHED"} and _values() == [1, 0, 0, 0, 0, 0]
    assert _mesh_state(obj) == before
    assert apply(role="STRIP") == {"CANCELLED"}
    _select(obj, 1)
    assert apply(role="JUNCTION") == {"FINISHED"}
    _select(obj, 2)
    assert apply(role="EXCLUDE") == {"FINISHED"} and _values() == [1, 2, -1, 0, 0, 0]
    assert apply(role="AUTO") == {"FINISHED"} and _values() == [1, 2, 0, 0, 0, 0]
    _select(obj, 0, 1, 2, 3)
    bm = bmesh.from_edit_mesh(obj.data)
    bm.faces.ensure_lookup_table()
    bm.faces[3].hide = True
    before = _mesh_state(obj), _values()
    points, text = ui._preview(bpy.context)
    assert list(map(len, points)) == [6, 6, 6], text  # two triangles per visible quad
    assert "BEVEL_MANUAL_ROLE" in text
    assert (_mesh_state(obj), _values()) == before
    assert apply(role="STRIP") == {"FINISHED"} and _values() == [1, 1, 1, 0, 0, 0]
    return obj


def _modal(obj):
    # The background window has no event loop. Exercise the registered draw handler and dispatch events here.
    area = next(area for area in bpy.context.screen.areas if area.type == "VIEW_3D")
    review = ui.HOTSPOTUV_OT_ReviewBevel
    handlers = []
    context = SimpleNamespace(
        area=area, active_object=obj, mode="EDIT_MESH", objects_in_mode_unique_data=[obj],
        window_manager=SimpleNamespace(modal_handler_add=handlers.append),
    )
    op = SimpleNamespace(report=lambda level, text: print(level, text))

    def event(kind):
        return review.modal(op, context, SimpleNamespace(type=kind, value="PRESS"))

    before = _mesh_state(obj), _values()
    for key, result in (("ESC", "CANCELLED"), ("RET", "FINISHED")):
        assert review.execute(op, context) == {"RUNNING_MODAL"} and handlers.pop() is op
        assert event("MIDDLEMOUSE") == {"PASS_THROUGH"} and ui._active is not None
        assert event(key) == {result} and ui._active is None
    review.execute(op, context)
    context.mode = "OBJECT"
    assert "CANCELLED" in event("MOUSEMOVE") and ui._active is None
    context.mode = "EDIT_MESH"
    assert (_mesh_state(obj), _values()) == before
    review.execute(op, context)
    assert bpy.ops.hotspotuv.bevel_role(role="AUTO") == {"FINISHED"}
    assert ui._active is None and "CANCELLED" in event("MOUSEMOVE")
    _select(obj)
    assert review.execute(op, context) == {"CANCELLED"} and ui._active is None


def _invalid_attribute():
    _clean()
    obj = _object("Invalid", _cube())
    obj.data.attributes.new(ui.ROLE_ATTRIBUTE, "FLOAT", "FACE")
    _enter_face_selection(obj, {0})
    assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"CANCELLED"}
    assert _values() is None
    area = next(area for area in bpy.context.screen.areas if area.type == "VIEW_3D")
    with bpy.context.temp_override(area=area):
        assert bpy.ops.hotspotuv.review_bevel() == {"CANCELLED"} and ui._active is None


def _valid(obj):
    if obj.mode == "EDIT":
        bm = bmesh.from_edit_mesh(obj.data)
        for rows in (bm.verts, bm.edges, bm.faces):
            rows.index_update()
        values = _values()
    else:
        values = [row.value for row in obj.data.attributes[ui.ROLE_ATTRIBUTE].data]
    return valid_roles(obj.data, ui.read_source_buffers(obj), np.asarray(values, np.int32).tobytes())


def _refuse_stale(obj):
    before = _mesh_state(obj), _values()
    select = bpy.ops.hotspotuv.select_bevel_faces
    for operation in (select, lambda: select(grow=True), bpy.ops.hotspotuv.seam_bevel,
                      bpy.ops.hotspotuv.build_envelope_decal_mesh):
        try:
            operation()
        except RuntimeError as exc:
            assert "BEVEL_ROLE_STALE" in str(exc) and "Auto" in str(exc), exc
        else:
            raise AssertionError(f"{operation} accepted stale bevel roles")
        assert (_mesh_state(obj), _values()) == before
        assert bpy.data.objects.get(obj.name + ".CFTUV_Decal") is None


def _stale():
    apply = bpy.ops.hotspotuv.bevel_role
    for change in ("join", "extrude", "subdivide", "bevel", "indices", "role", "missing"):
        _clean()
        obj = _object(change, _cube())
        _enter_face_selection(obj, {0, 1})
        assert apply(role="JUNCTION") == {"FINISHED"}
        _select(obj, 2)
        assert _valid(obj)
        bpy.ops.object.mode_set(mode="OBJECT")
        assert _valid(obj)
        if change == "join":
            plain = _object("Other", _cube())
            plain.location.x = 3
            plain.select_set(True)
            assert bpy.ops.object.join() == {"FINISHED"}
        _enter_face_selection(obj, {2})
        bm = bmesh.from_edit_mesh(obj.data)
        bm.faces.ensure_lookup_table()
        if change == "extrude":
            delta = bm.faces[0].normal * 0.1
            result = bmesh.ops.extrude_face_region(bm, geom=[bm.faces[0]])
            verts = [v for v in result["geom"] if isinstance(v, bmesh.types.BMVert)]
            bmesh.ops.translate(bm, verts=verts, vec=delta)
        elif change == "subdivide":
            bmesh.ops.subdivide_edges(bm, edges=bm.edges[:], cuts=1, use_grid_fill=True)
        elif change == "bevel":
            bmesh.ops.bevel(bm, geom=bm.edges[:], affect="EDGES", offset=0.04, segments=1)
        elif change == "indices":
            bm.verts.sort(key=lambda v: -v.index)
        elif change == "role":
            bm.faces[0][bm.faces.layers.int[ui.ROLE_ATTRIBUTE]] = 1
        elif change == "missing":
            bm.verts.layers.int.remove(bm.verts.layers.int[PROOF])
        bmesh.update_edit_mesh(obj.data)
        assert any(_values()) and not _valid(obj), change
        _select(obj, 2)
        stale = _values()
        if change == "extrude":
            _refuse_stale(obj)
        assert apply(role="STRIP") == {"CANCELLED"} and _values() == stale
        assert apply(role="AUTO") == {"FINISHED"} and not any(_values()) and _valid(obj)
        assert apply(role="STRIP") == {"FINISHED"} and _valid(obj)
        assert _values()[2] == 1 and sum(map(abs, _values())) == 1, change
        assert 2 in ui.review(obj).strip, change


def _history():
    _clean()
    obj = _object("History", _cube())
    bpy.ops.ed.undo_push(message="Initialize")
    bpy.ops.ed.undo_push(message="Ready")
    _enter_face_selection(obj, {0})
    bpy.ops.ed.undo_push(message="Before role")
    assert bpy.ops.hotspotuv.bevel_role("EXEC_DEFAULT", True, role="STRIP") == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")
    assert bpy.ops.ed.undo() == {"FINISHED"} and _values() is None
    bpy.ops.object.mode_set(mode="OBJECT")
    assert bpy.ops.ed.redo() == {"FINISHED"} and _values() == [1, 0, 0, 0, 0, 0]
    assert _valid(bpy.context.active_object)
    assert ui.review(bpy.context.active_object).strip == {0}


if __name__ == "__main__":
    cftuv.register()
    _automatic_roles()
    _modal(_manual_roles())
    _invalid_attribute()
    _stale()
    _history()
    _clean()
    print("BEVEL_REVIEW_BLENDER_OK", flush=True)
