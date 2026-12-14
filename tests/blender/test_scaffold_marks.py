"""Blender edit-mode integration for incremental UV constraints and undo."""

import sys
from math import cos, sin
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace
from unittest.mock import patch

import bmesh
import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT.parent / "SCAFFOLD")]
import cftuv
from cftuv import scaffold_uv_marks as marks


CTX = bpy.context
N = 75


def _strip():
    verts = [(x, y, 0) for x in range(2 * N + 1) for y in (0, 1)]
    faces = [(i, i + 2, i + 3, i + 1) for i in range(0, 4 * N, 2)]
    mesh = bpy.data.meshes.new("Two UV islands")
    mesh.from_pydata(verts, [], faces)
    for e in mesh.edges:
        e.use_seam = set(e.vertices) == {2 * N, 2 * N + 1}
    for index, title in enumerate(("Base", "Other")):
        uv = mesh.uv_layers.new(name=title)
        for j, loop in enumerate(mesh.loops):
            x, y, _ = verts[loop.vertex_index]
            offset = 3 if j >= 4 * N else 0
            uv.uv[j].vector = (x + .08 * sin(y * 2 + x * .8) + offset, y + .15 * cos(x * .3) + .1 * x + index)
    mesh.uv_layers["Other"].active_render = True
    obj = bpy.data.objects.new("Marks", mesh)
    CTX.collection.objects.link(obj)
    bpy.ops.object.select_all(action="DESELECT")
    CTX.view_layer.objects.active = obj
    obj.select_set(True)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type="EDGE")
    return mesh


def _select(mesh, indices):
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(mesh)
    loops = marks._flat(bm)
    for i in indices:
        loops[i].edge.select_set(True)
    bmesh.update_edit_mesh(mesh)


def _uv(mesh, name="Base"):
    bm = bmesh.from_edit_mesh(mesh)
    layer = bm.loops.layers.uv[name]
    return tuple(tuple(l[layer].uv) for l in marks._flat(bm))


def _flags(mesh):
    bm = bmesh.from_edit_mesh(mesh)
    return (
        [(e.select, e.seam, e.hide) for e in bm.edges],
        [v.select for v in bm.verts], [f.select for f in bm.faces],
        [(l[layer].pin_uv, l[layer].select, l[layer].select_edge)
         for l in marks._flat(bm) for layer in bm.loops.layers.uv.values()],
        mesh.uv_layers.active.name, mesh.uv_layers["Other"].active_render,
    )


def _apply(action):
    assert bpy.ops.hotspotuv.scaffold_mark("EXEC_DEFAULT", True, action=action) == {"FINISHED"}


def _reject(mesh, action, reason):
    before = _uv(mesh), _uv(mesh, "Other"), list(mesh.attributes.keys()), _flags(mesh)
    try:
        _apply(action)
    except RuntimeError as err:
        assert reason in str(err), err
    else:
        raise AssertionError(f"{reason} was not raised")
    assert (_uv(mesh), _uv(mesh, "Other"), list(mesh.attributes.keys()), _flags(mesh)) == before


def _increment(mesh):
    before = _uv(mesh)
    other = _uv(mesh, "Other")
    attrs = mesh.attributes.keys()
    start = 0
    times = []
    for stop in (4, 34, 68, 75):
        _select(mesh, range(4 * start, 4 * stop, 4))
        flags = _flags(mesh)
        t = perf_counter()
        _apply("V")
        times.append(round(1000 * (perf_counter() - t), 2))
        now = _uv(mesh)
        assert len({v for _, v in now[:4 * stop:4]}) == 1
        assert now[4 * N:] == before[4 * N:] and other == _uv(mesh, "Other")
        assert flags == _flags(mesh)
        start = stop
    print("MARK_TIMES_MS", times)
    _select(mesh, range(0, 4 * N, 4))
    _apply("CLEAR")
    assert _uv(mesh) == before and mesh.attributes.keys() == attrs
    _apply("LINE")
    _apply("RESET")
    assert _uv(mesh) == before and mesh.attributes.keys() == attrs


def _editor(mesh):
    before = _uv(mesh)
    seam = 4 * N - 3
    _select(mesh, (seam,))
    _reject(mesh, "U", "MARK_SELECT_UV_SIDE")
    _reject(mesh, "ANCHOR", "MARK_SELECT_UV_SIDE")
    area = next(a for a in CTX.screen.areas if a.type == "VIEW_3D")
    old = area.ui_type
    bpy.ops.mesh.select_all(action="SELECT")
    CTX.tool_settings.use_uv_select_sync = False
    CTX.tool_settings.uv_select_mode = "EDGE"
    area.type = "IMAGE_EDITOR"
    area.ui_type = "IMAGE_EDITOR"
    panel = marks.HOTSPOTUV_PT_ScaffoldRefine
    with CTX.temp_override(area=area):
        assert not panel.poll(CTX)
    area.ui_type = "UV"
    with CTX.temp_override(area=area):
        assert panel.poll(CTX)
        CTX.tool_settings.use_uv_select_sync = True
        _reject(mesh, "U", "MARK_SELECT_UV_SIDE")
        CTX.tool_settings.use_uv_select_sync = False
        bm = bmesh.from_edit_mesh(mesh)
        layer = bm.loops.layers.uv.active
        loops = marks._flat(bm)
        for loop in loops:
            loop[layer].select_edge = loop[layer].select = False
        # Select one UV side of a source edge shared by two charts.
        loops[seam][layer].select_edge = True
        loops[seam][layer].select = loops[seam + 1][layer].select = True
        flags = _flags(mesh)
        _apply("U")
        after = _uv(mesh)
        assert flags == _flags(mesh)
        assert before[:4 * N] != after[:4 * N] and before[4 * N:] == after[4 * N:]
        assert after[seam][0] == after[seam + 1][0]
    area.ui_type = old
    _select(mesh, (seam,))
    _apply("U")
    assert after == _uv(mesh)
    _reject(mesh, "V", "MARK_SELECT_UV_SIDE")
    _apply("RESET")
    assert before == _uv(mesh)


def _rollback(mesh):
    _select(mesh, (0, 4))
    bm = bmesh.from_edit_mesh(mesh)
    face = list(bm.faces)[N - 1]
    face.hide_set(True)
    _reject(mesh, "V", "MARK_HIDDEN_ISLAND")
    face.hide_set(False)
    api = marks.bridge._scaffold(marks=True)
    original = api.write_marks
    calls = []

    def interrupted(layer, edits):
        calls.append(True)
        if len(calls) == 1:
            original(layer, [next(edits)])
            raise RuntimeError("injected")
        original(layer, edits)

    api.write_marks = interrupted
    with patch.object(marks.bridge, "_scaffold", return_value=api):
        _reject(mesh, "V", "injected")
    assert len(calls) == 2
    layer = bm.loops.layers.uv.active
    for i in (0, 1):
        marks._flat(bm)[i][layer].pin_uv = True
    _reject(mesh, "V", "ANCHOR_CONFLICT")
    for i in (0, 1):
        marks._flat(bm)[i][layer].pin_uv = False
    first = _uv(mesh)
    _apply("V")
    layer = bm.loops.layers.uv.active
    marks._flat(bm)[0][layer].uv.x += .001
    changed = _uv(mesh)
    _reject(mesh, "RESET", "MARK_STALE")
    _apply("FINISH")
    assert _uv(mesh) == changed and changed != first


def _ownership(mesh):
    _select(mesh, (0, 4))
    before = _uv(mesh)
    _apply("V")
    solved = _uv(mesh)
    bpy.ops.object.mode_set(mode="OBJECT")
    maps = mesh.uv_layers
    maps.new(name="Third")
    maps.active = maps["Base"]
    bpy.ops.object.mode_set(mode="EDIT")
    _apply("RESET")
    assert _uv(mesh) == before
    _apply("V")
    bpy.ops.object.mode_set(mode="OBJECT")
    maps.active = maps["Other"]
    bpy.ops.object.mode_set(mode="EDIT")
    _apply("V")
    bpy.ops.object.mode_set(mode="OBJECT")
    maps.active = maps["Base"]
    maps.active.name = "Renamed"
    maps.active = maps.new(name="Base", do_init=True)
    bpy.ops.object.mode_set(mode="EDIT")
    assert _uv(mesh, "Base") == solved and _uv(mesh, "Renamed") == solved
    _reject(mesh, "RESET", "MARK_NOTHING_SELECTED")
    assert list(marks._orphaned(mesh))
    _apply("DISCARD")
    assert _uv(mesh, "Base") == solved and _uv(mesh, "Renamed") == solved
    assert not list(marks._orphaned(mesh))
    bpy.ops.object.mode_set(mode="OBJECT")
    maps.active = maps["Other"]
    bpy.ops.object.mode_set(mode="EDIT")
    _apply("RESET")
    assert not any(name.startswith(".cftuv_") for name in mesh.attributes.keys())


def _undo(mesh):
    _select(mesh, (0, 4, 8))
    bpy.ops.ed.undo_push(message="Initialize")
    bpy.ops.ed.undo_push(message="Before UV constraints")
    before = _uv(mesh, "Other")
    _apply("V")
    after = _uv(mesh, "Other")
    assert before != after
    assert bpy.ops.ed.undo() == {"FINISHED"}
    assert _uv(CTX.edit_object.data, "Other") == before
    assert bpy.ops.ed.redo() == {"FINISHED"}
    assert _uv(CTX.edit_object.data, "Other") == after
    _apply("RESET")
    assert _uv(CTX.edit_object.data, "Other") == before


def _topology(mesh):
    _select(mesh, (0, 4, 8))
    _apply("V")
    assert bpy.ops.mesh.subdivide(number_cuts=1) == {"FINISHED"}
    _reject(mesh, "RESET", "MARK_STALE")
    _apply("FINISH")


def _rotate(mesh):
    _select(mesh, (1,))
    _apply("U")
    assert bpy.ops.mesh.edge_rotate(use_ccw=True) == {"FINISHED"}
    _reject(mesh, "RESET", "MARK_STALE")
    _apply("FINISH")


def _seed_grid(mesh):
    bpy.ops.object.mode_set(mode="OBJECT")
    maps = mesh.uv_layers
    attr = mesh.attributes
    other = tuple(tuple(uv.vector) for uv in maps["Other"].uv)
    grid = maps.new(name="Scaffold", do_init=False)
    maps.active = grid
    for i, loop in enumerate(mesh.loops):
        x, y, z = mesh.vertices[loop.vertex_index].co
        grid.uv[i].vector = x + (2 if i >= 4 * N else 0), y
    attr.active_index = attr.find("Other")
    before = attr.keys()
    assignments = [(0, 0, "V"), (0, 3, "U")]

    class FailSecond:
        def __contains__(self, name):
            return name in attr

        def __getitem__(self, name):
            return attr[name]

        def __getattr__(self, name):
            return getattr(attr, name)

        def new(self, name, *args):
            if name.startswith(".cftuv_last_"):
                raise RuntimeError("no room")
            return attr.new(name, *args)

    fake = SimpleNamespace(uv_layers=maps, polygons=mesh.polygons, attributes=FailSecond(), is_editmode=False)
    try:
        marks.seed_grid(fake, assignments)
    except RuntimeError as exc:
        assert "no room" in str(exc)
    else:
        raise AssertionError("No rollback on failed metadata allocation")
    assert attr.keys() == before
    marks.seed_grid(mesh, assignments)
    assert attr.active.name == "Other"
    assert maps.active.name == "Scaffold" and maps["Other"].active_render
    assert tuple(tuple(uv.vector) for uv in maps["Other"].uv) == other
    original = tuple(tuple(uv.vector) for uv in maps.active.uv)
    maps.remove(maps.active)
    target = maps.new(name="Scaffold", do_init=False)
    marks.ensure_fresh_name(mesh, target)
    assert target.name == "Scaffold.001" and len(list(marks._orphaned(mesh))) == 1
    maps.active = target
    for point, uv in zip(target.uv, original):
        point.vector = uv
    marks.seed_grid(mesh, assignments)
    bpy.ops.object.mode_set(mode="EDIT")
    _apply("DISCARD")
    _select(mesh, (0,))
    _apply("V")
    _apply("CLEAR")
    _apply("RESET")
    assert _uv(mesh, "Scaffold.001") == original and _uv(mesh, "Other") == other
    _apply("FINISH")
    assert not any(name.startswith(".cftuv_") for name in mesh.attributes.keys())


if __name__ == "__main__":
    cftuv.register()
    CTX.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    mesh = _strip()
    _increment(mesh)
    _editor(mesh)
    _rollback(mesh)
    _ownership(mesh)
    _undo(mesh)
    _rotate(CTX.edit_object.data)
    bpy.ops.object.mode_set(mode="OBJECT")
    _topology(_strip())
    bpy.ops.object.mode_set(mode="OBJECT")
    _seed_grid(_strip())
    print("SCAFFOLD_MARKS_BLENDER_OK")
