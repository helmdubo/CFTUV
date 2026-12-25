"""Run in an empty background Blender. Select Corners: which edges it selects, and that nothing else changes (G0 DD-59)."""

from math import radians, tan
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_scaffold_apart_word import activate, press, say
from test_scaffold_detach import edit, leave, same, state
import cftuv
from cftuv import scaffold_corners as corners

BOX = [(x, y, z) for z in (0., 1.) for x, y in ((0., 0.), (1., 0.), (1., 1.), (0., 1.))]
FACES = [(0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
UPRIGHT = {(0, 4), (1, 5), (2, 6), (3, 7)}
LEVEL = {(0, 1), (1, 2), (2, 3), (0, 3), (4, 5), (5, 6), (6, 7), (4, 7)}
STANDS = Matrix.Identity(4)
LIES = Matrix.Translation((40., -30., 5.)) @ Matrix.Rotation(1., 4, (1., 2., 3.))
# Two cubes welded along (2, 9), where four walls meet, and three walls along (1, 5).
CUBES = [(x, y, z) for z in (0., 1.) for x, y in ((0, 0), (1, 0), (1, 1), (0, 1), (2, 1), (2, 2), (1, 2))]
CUBE_FACES = [(0, 3, 2, 1), (7, 8, 9, 10), (0, 1, 8, 7), (1, 2, 9, 8), (2, 3, 10, 9), (3, 0, 7, 10),
              (2, 6, 5, 4), (9, 11, 12, 13), (2, 4, 11, 9), (4, 5, 12, 11), (5, 6, 13, 12), (6, 2, 9, 13)]
TEE = [(x, y, z) for z in (0., 1.) for x, y in ((0, 0), (1, 0), (1, 1), (2, 0))]


def shape(faces=FACES, seams=lambda a, b: True, points=BOX, matrix=STANDS):
    """An object seen in the scene at these points; `matrix` says how its mesh lies in its own space."""
    mesh = bpy.data.meshes.new("shape")
    mesh.from_pydata([matrix.inverted() @ Vector(p) for p in points], [], faces)
    for edge in mesh.edges:
        edge.use_seam = seams(*sorted(edge.vertices))
    obj = bpy.data.objects.new("shape", mesh)
    obj.matrix_world = matrix
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.update()
    return obj


def picked(obj):
    """The selected edges by their vertices. A face is selected only as Blender itself does it: with all its edges."""
    bm = bmesh.from_edit_mesh(obj.data)
    assert tuple(bpy.context.tool_settings.mesh_select_mode) == (False, True, False) and bm.select_mode == {"EDGE"}
    assert all(face.select == all(edge.select for edge in face.edges) for face in bm.faces)
    return {tuple(sorted(v.index for v in edge.verts)) for edge in bm.edges if edge.select}


def heard(run):
    """What the operator reports while this runs. It warns of a named mesh and of nothing found."""
    seen, tell = [], corners._select
    with patch.object(corners, "_select", lambda *args: seen.append(tell(*args)) or seen[-1]):
        assert run() == {"FINISHED"}
    status, level = seen[-1]
    assert level == ("WARNING" if ", 0 edges" in status or "shape" in status else "INFO")
    return status


def button(side="OUTER", direction="VERTICAL", **fields):
    return heard(lambda: bpy.ops.hotspotuv.select_corners("EXEC_DEFAULT", True, side=side, direction=direction, **fields))


def repeat(**fields):
    """Other fields in the panel of the last operation: Blender undoes the press and executes it again."""
    last = bpy.context.window_manager.operators[-1]
    assert last.bl_idname == "HOTSPOTUV_OT_select_corners"
    for name, value in fields.items():
        setattr(last.properties, name, value)
    window = bpy.context.window_manager.windows[0]
    area = next(area for area in window.screen.areas if area.type == "VIEW_3D")
    region = next(region for region in area.regions if region.type == "WINDOW")
    with bpy.context.temp_override(window=window, area=area, region=region):
        return heard(lambda: bpy.ops.ed.undo_redo("EXEC_DEFAULT", True))


def stored(obj):
    """Every attribute of the mesh but the selection, value by value."""
    obj.update_from_editmode()
    twin = obj.data.copy()
    found = {}
    for a in twin.attributes:
        if not a.name.startswith((".select_", ".uv_select_")):
            key = next(key for key in ("value", "vector", "color") if hasattr(a.data[0], key))
            values = [getattr(item, key) for item in a.data]
            found[a.name, a.data_type, a.domain] = [v if isinstance(v, (bool, int, float)) else tuple(v) for v in values]
    bpy.data.meshes.remove(twin)
    return found


def the_kinds():
    """Outer and inner, along the vertical of the scene and across it, however the mesh lies in its own space."""
    inside_out = [face[::-1] for face in FACES]
    for matrix in (STANDS, LIES):
        for faces, side, other in ((FACES, "OUTER", "INNER"), (inside_out, "INNER", "OUTER")):
            obj = shape(faces, matrix=matrix)
            edit(obj, [3], mode="FACE")  # one wall is selected: the whole mesh is read all the same
            name = side.lower()
            assert button(side=side) == f"4 {name} vertical corners, 4 edges" and picked(obj) == UPRIGHT
            assert button(side=side, direction="HORIZONTAL") == f"8 {name} horizontal corners, 8 edges"
            assert picked(obj) == LEVEL
            assert button(side=other) == f"0 {other.lower()} vertical corners, 0 edges" and picked(obj) == set()
            leave()


def leaning(degrees):
    """The box with its upright edges inclined by so many degrees."""
    return [(x + z * tan(radians(degrees)), y, z) for x, y, z in BOX]


def what_is_left_out():
    """What the command does not select is counted, each edge of a seam once, and a part of the mesh without seams stops
    nothing."""
    turned = [face[::-1] if i == 2 else face for i, face in enumerate(FACES)]
    apart = BOX + [(x + 5., y, z) for x, y, z in BOX]
    two = FACES + [tuple(v + 8 for v in face) for face in FACES]
    floor = [(5, 1, 2, 6), (4, 7, 3, 0), (6, 7, 4, 5), (1, 2, 3, 0), (4, 0, 1, 5), (6, 2, 3, 7)]  # turned over, not the first
    nothing, left = "0 outer vertical corners, 0 edges", " | Edges not selected: "
    for obj, said, edges in (
        (shape(FACES[2:4]), "1 outer vertical corner, 1 edge", {(1, 5)}),
        (shape(points=leaning(30.)), nothing + left + "4 inclined outer", set()),
        (shape(turned), "2 outer vertical corners, 2 edges" + left + "4 not measured", {(2, 6), (3, 7)}),
        (shape(FACES[2:], lambda a, b: (a, b) == (0, 4)), nothing + left + "1 inside one patch", set()),
        (shape(floor, lambda a, b: (a, b) in ((3, 7), (2, 3))), nothing + left + "2 inside one patch", set()),
        (shape(two, lambda a, b: a < 8, apart), "4 outer vertical corners, 4 edges", UPRIGHT),
        (shape([(0, 1, 5, 4), (1, 3, 7, 5), (1, 2, 6, 5)], points=TEE), nothing + left + "1 not measured", set()),
        (shape(CUBE_FACES, points=CUBES), "6 outer vertical corners, 6 edges" + left + "1 not measured",
         {(0, 7), (1, 8), (3, 10), (4, 11), (5, 12), (6, 13)}),
        (shape(CUBE_FACES, lambda a, b: (a, b) == (2, 9), CUBES), nothing + left + "1 not measured", set()),
        # The welded edge parts two patches here without a seam of its own.
        (shape(CUBE_FACES, lambda a, b: (a, b) in ((1, 2), (1, 8), (8, 9)), CUBES), "1 outer vertical corner, 1 edge", {(1, 8)}),
    ):
        edit(obj, [])
        assert button() == said and picked(obj) == edges
        if "inclined" in said:  # they are the corners of the side asked, no more
            assert button(side="INNER") == "0 inner vertical corners, 0 edges"
        leave()


def mirrored_and_stretched():
    """A mirror does not turn an outer corner into an inner one. A stretched object answers as it stands in the scene."""
    for scale in ((-1., 1., 1.), (1., 2., .1), (-3., -.5, -7.), (1., 1., 3.)):
        matrix = Matrix.Translation((40., 0., 0.)) @ Matrix.Rotation(.7, 4, "Z") @ Matrix.Diagonal((*scale, 1.))
        for degrees, upright in ((0., True), (3., True), (30., False)):  # as seen in the scene
            obj = shape([face[::-1] for face in FACES] if matrix.is_negative else FACES, points=leaning(degrees), matrix=matrix)
            edit(obj, [])
            assert button().startswith("4 outer vertical corners, 4 edges" if upright else "0 outer vertical corners, 0 edges")
            assert picked(obj) == (UPRIGHT if upright else set())
            assert button(direction="HORIZONTAL").startswith("8 outer horizontal corners, 8 edges") and picked(obj) == LEVEL
            leave()
    obj = shape()
    obj.matrix_world = Matrix.Rotation(radians(45.), 4, "X") @ Matrix.Diagonal((1., 1., 10., 1.))
    edit(obj, [])
    assert button() == "0 outer vertical corners, 0 edges | Edges not selected: 8 inclined outer" and picked(obj) == set()
    assert button(direction="HORIZONTAL").startswith("4 outer") and picked(obj) == {(0, 1), (2, 3), (4, 5), (6, 7)}
    leave()


def hidden():
    """A hidden edge is not selected and is counted. A hidden wall is still a side of its corners."""
    obj = shape()
    edit(obj, [2, 3], mode="FACE")
    bpy.ops.mesh.hide()
    assert button() == "3 outer vertical corners, 3 edges | Edges not selected: 1 hidden"
    assert picked(obj) == UPRIGHT - {(1, 5)}
    leave()


def several():
    """Every mesh of the Edit Mode answers. One without seams or without a vertical is named, and the last keeps its selected edges."""
    first, second, bare, flat = shape(), shape([face[::-1] for face in FACES]), shape(seams=lambda a, b: False), shape()
    flat.matrix_world = Matrix.Diagonal((1., 1., 0., 1.))
    names = {obj: obj.name for obj in (first, second, bare, flat)}
    activate(first, second, bare, flat)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type="FACE")
    bpy.ops.mesh.select_all(action="SELECT")
    everything = UPRIGHT | LEVEL
    assert button().split(" | ") == ["4 outer vertical corners, 4 edges", f"{names[flat]} keeps its selected edges: "
        "SCAFFOLD_UV_INVALID_TRANSFORM zero scale: the object has no vertical", f"{names[bare]} has no seams"]
    assert [picked(obj) for obj in (first, second, bare, flat)] == [UPRIGHT, set(), set(), everything]
    assert button(side="INNER", extend=True).startswith("4 inner vertical corners, 4 edges | ")
    assert [picked(obj) for obj in (first, second, bare, flat)] == [UPRIGHT, UPRIGHT, set(), everything]
    leave()
    edit(flat, [0])
    before = state()
    try:
        bpy.ops.hotspotuv.select_corners("EXEC_DEFAULT", True)
        raise AssertionError("a mesh without a vertical answered")
    except RuntimeError as exc:
        assert f"{names[flat]} keeps its selected edges: SCAFFOLD_UV_INVALID_TRANSFORM" in str(exc)
    same(state(), before)
    leave()


def nothing_else():
    """The UVs, their homes, the words, the seams and every other attribute stay. One Ctrl+Z gives the selection back."""
    obj = shape()
    say(obj.data, {4: 1})
    for name, kind, domain in (("scaffold_straight", "BOOLEAN", "EDGE"), ("sharp_face", "BOOLEAN", "FACE")):
        obj.data.attributes.new(name, kind, domain).data[2].value = True
    press(obj)
    edit(obj, [0, 3], mode="FACE")
    bpy.ops.ed.undo_push(message="Selected")
    kept, before = stored(obj), state()
    assert {"Scaffold", "scaffold_apart", "scaffold_straight", "uv_seam", "position"} <= {name for name, *_ in kept}
    with patch("scaffold_core.layer_3_relations.build.mesh_lattice", side_effect=AssertionError("a lattice nobody reads")):
        button()
    after = state()
    assert stored(obj) == kept and picked(obj) == UPRIGHT
    same(after, before, ("picked", "history", "select_mode"))
    assert (after["picked"], after["select_mode"][0]) != (before["picked"], before["select_mode"][0])
    assert after["select_mode"][1:] == before["select_mode"][1:]
    assert bpy.ops.ed.undo() == {"FINISHED"}
    same(state(), before)
    leave()


def the_last_operation():
    """Another field in F9 answers from the selection before the press, and an empty answer leaves nothing selected."""
    obj = shape()
    edit(obj, [], mode="EDGE")
    bm = bmesh.from_edit_mesh(obj.data)
    next(edge for edge in bm.edges if {v.index for v in edge.verts} == {0, 1}).select_set(True)
    bmesh.update_edit_mesh(obj.data)
    bpy.ops.ed.undo_push(message="Selected")
    button()
    assert picked(obj) == UPRIGHT
    assert repeat(extend=True).startswith("4 outer") and picked(obj) == UPRIGHT | {(0, 1)}
    assert repeat(extend=False, side="INNER").startswith("0 inner") and picked(obj) == set()
    assert repeat(side="OUTER", direction="HORIZONTAL").startswith("8 outer") and picked(obj) == LEVEL
    leave()


def what_a_press_remembers():
    """Blender keeps the kind for the next press, and Shift is for one press."""
    obj = shape()
    edit(obj, [])
    button("INNER", "HORIZONTAL", extend=True)
    heard(lambda: bpy.ops.hotspotuv.select_corners("EXEC_DEFAULT", True))
    last = bpy.context.window_manager.operators[-1].properties
    assert (last.side, last.direction, last.extend) == ("INNER", "HORIZONTAL", False)
    leave()
    for shift in (False, True):
        press_of = SimpleNamespace(extend=False, execute=lambda context: {"FINISHED"})
        corners.HOTSPOTUV_OT_SelectCorners.invoke(press_of, bpy.context, SimpleNamespace(shift=shift))
        assert press_of.extend is shift


def the_panel():
    """The row Select stands under Detach and Attach, in Edit Mode only."""
    from cftuv import operators

    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    obj = shape()
    for mode in ("OBJECT", "EDIT"):
        edit(obj, [])
        bpy.ops.object.mode_set(mode=mode)
        names, ui = [], MagicMock()
        ui.operator.side_effect = lambda name, text="", **_: names.append((name, text)) or SimpleNamespace()
        ui.label.side_effect = lambda text="", **_: names.append(text)
        ui.column.return_value = ui.row.return_value = ui.split.return_value = ui.box.return_value = ui
        operators.HOTSPOTUV_PT_Panel.draw(SimpleNamespace(layout=ui), bpy.context)
        row = [("hotspotuv.apart_patch", "Detach Patch"), ("hotspotuv.apart_patch", "Attach Patch"),
               "Select", ("hotspotuv.select_corners", "Corners")]
        assert any(names[i:i + 4] == row for i in range(len(names))) == (mode == "EDIT")
        assert ("Select" in names) == bpy.ops.hotspotuv.select_corners.poll() == (mode == "EDIT")
    leave()


def run():
    assert bpy.app.background
    cftuv.register()
    the_kinds()
    what_is_left_out()
    mirrored_and_stretched()
    hidden()
    several()
    nothing_else()
    the_last_operation()
    what_a_press_remembers()
    the_panel()
    print("CORNERS_OK")


if __name__ == "__main__":
    run()
