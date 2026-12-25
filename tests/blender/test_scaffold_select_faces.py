"""Run in an empty background Blender. Select Faces and Select Borders: what they select, what they say of the rest, and
that nothing else changes (G0 DD-59)."""

from math import atan2, degrees, hypot, radians
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_scaffold_apart_word import activate, press, say
from test_scaffold_corners import BOX, FACES, LIES, RAILS, STANDS, house, leaning, picked, shape, shown, stored
from test_scaffold_detach import edit, leave, same, state
import cftuv
from cftuv import bevel_native, scaffold_corners as corners

SIDES = ("UP", "DOWN", "VERTICAL", "SLOPE_UP", "SLOPE_DOWN")
MIRRORED = LIES @ Matrix.Diagonal((-1., 1., 1., 1.))
STRETCHED = Matrix.Translation((40., 0., 0.)) @ Matrix.Rotation(.7, 4, "Z") @ Matrix.Diagonal((1., 2., .1, 1.))


def heard(run):
    """What the operator reports while this runs, without its level: it warns of a named mesh and of nothing found."""
    seen, tell = [], corners._select_sides
    with patch.object(corners, "_select_sides", lambda *args: seen.append(tell(*args)) or seen[-1]):
        assert run() == {"FINISHED"}
    status, level = seen[-1]
    assert level == ("WARNING" if ": 0 " in status or "shape" in status or "house" in status else "INFO"), (status, level)
    return status


def faces(facing="UP", **fields):
    return heard(lambda: bpy.ops.hotspotuv.select_faces("EXEC_DEFAULT", True, facing=facing, **fields))


def borders(side="TOP", **fields):
    return heard(lambda: bpy.ops.hotspotuv.select_borders("EXEC_DEFAULT", True, side=side, **fields))


def places(obj, element):
    return [obj.matrix_world @ v.co for v in element.verts]


def looks(obj, face):
    """Read off the places of the corners in the scene. A mirrored object shows the other side of its winding."""
    points = places(obj, face)
    area = sum((a.cross(b) for a, b in zip(points, points[1:] + points[:1])), Vector()) * (-1 if obj.matrix_world.is_negative else 1)
    lean = degrees(atan2(hypot(area.x, area.y), abs(area.z)))
    return "VERTICAL" if lean > 84.3 else ("" if lean < 5.7 else "SLOPE_") + ("UP" if area.z > 0. else "DOWN")


def every_side(obj, bevels=(), more=""):
    """Each side selects its faces, the bevels none, and all the sides together leave no face out."""
    bm = bmesh.from_edit_mesh(obj.data)
    truth = {side: {f.index for f in bm.faces if f.index not in bevels and looks(obj, f) == side} for side in SIDES}
    left = f" | Faces not selected: {len(bevels)} of bevels" if bevels else ""
    for side, expected in truth.items():
        n, word = len(expected), side.capitalize().replace("_", " ")
        assert faces(side) == f"{word}: {n} face{'s' * (n != 1)}{more}{left}" and shown(obj) == expected
    return [len(truth[side]) for side in SIDES]


def the_sides():
    """A face looks where it is seen to look in the scene, however its mesh lies in its own space."""
    inside_out = [face[::-1] for face in FACES]
    for matrix in (STANDS, LIES, MIRRORED, STRETCHED):
        for lean, counts in ((0., [1, 1, 4, 0, 0]), (5., [1, 1, 4, 0, 0]), (30., [1, 1, 2, 1, 1])):
            for cube in (FACES, inside_out):
                obj = shape([face[::-1] for face in cube] if matrix.is_negative else cube, points=leaning(lean), matrix=matrix)
                edit(obj, [3], mode="EDGE")  # one wall is selected: the whole mesh is read all the same
                assert every_side(obj) == counts
                leave()
    ceiling = shape(inside_out)
    edit(ceiling, [])
    assert faces("UP") == "Up: 1 face" and shown(ceiling) == {0}  # the floor of a room, not its ceiling
    leave()


def the_bevels():
    """The faces of the bevels belong to the corners: a house with bevels answers as the house without them."""
    for matrix in (STANDS, LIES, MIRRORED, STRETCHED):
        plain = house(matrix=matrix)
        edit(plain, [])
        assert every_side(plain) == [1, 1, 6, 0, 0]
        leave()
        for segments, rails in ((1, RAILS), (3, RAILS), (3, {})):
            obj = house(segments, matrix, **rails)
            edit(obj, [])
            assert every_side(obj, {f.index for f in obj.data.polygons if f.material_index}) == [1, 1, 6, 0, 0]
            leave()


def what_is_not_read():
    """A bevel that is not read answers face by face, and that is said."""
    def middle(edge, sides):
        a, b = (v.co for v in edge.verts)
        return sides == [1, 1] and (a - b).length > 1. and max(a.x, a.y, b.x, b.y) < .1

    obj = house(2, seams=middle)
    edit(obj, [])
    assert every_side(obj, more=" | 18 bevels not read: their faces answer as any other") == [1, 1, 18, 30, 30]
    leave()
    obj = shape()  # a wall the user calls a bevel: no such bevel is found, and all of them are refused by name
    edit(obj, [3], mode="FACE")
    assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
    assert faces("VERTICAL").startswith("Vertical: 4 faces | 1 bevel not read: its faces answer as any other | "
                                        f"{obj.name}: no bevel is read, BEVEL_BIND_RAILS")
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")):
        tell, seen = corners._select_sides, []
        with patch.object(corners, "_select_sides", lambda *args: seen.append(tell(*args)) or seen[-1]):
            bpy.ops.hotspotuv.select_faces("EXEC_DEFAULT", True, facing="UP")
    assert seen == [("Up: 1 face | Bevel detection unavailable", "WARNING")]
    leave()


def hidden_and_flat():
    """A hidden face is not selected and is counted, if it was asked for. A face without area is counted at any side."""
    obj = shape()
    edit(obj, [2, 3], mode="FACE")
    bpy.ops.mesh.hide()
    assert faces("VERTICAL") == "Vertical: 2 faces | Faces not selected: 2 hidden" and shown(obj) == {4, 5}
    assert faces("UP") == "Up: 1 face" and shown(obj) == {1}
    leave()
    obj = shape(points=[(x, y, 0. if y == 0. else z) for x, y, z in BOX])
    edit(obj, [])
    assert faces("DOWN") == "Down: 1 face | Faces not selected: 1 not measured" and shown(obj) == {0}
    assert faces("SLOPE_UP") == "Slope up: 1 face | Faces not selected: 1 not measured" and shown(obj) == {1}
    leave()
    obj = shape([], seams=lambda a, b: False)
    edit(obj, [])
    assert faces("UP") == "Up: 0 faces"
    leave()


def the_borders():
    """The top, the bottom and the sides of a surface are read off the places: from a free edge to the middle of its wall."""
    room = [face[::-1] for face in FACES]
    ring, floor = {(4, 5), (5, 6), (6, 7), (4, 7)}, {(0, 1), (1, 2), (2, 3), (0, 3)}
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=AssertionError("a bevel nobody asked for")):
        for matrix in (STANDS, LIES, MIRRORED, STRETCHED):
            for box in (FACES, room):
                for part, top, bottom, side, rest in (
                        (slice(2, 6), ring, floor, set(), ""), (slice(2, 3), {(4, 5)}, {(0, 1)}, {(0, 4), (1, 5)}, ""),
                        (slice(0, 6), set(), set(), set(), ""), (slice(0, 1), set(), set(), set(), "4 of level faces")):
                    cut = [face[::-1] for face in box[part]] if matrix.is_negative else box[part]
                    obj = shape(cut, matrix=matrix)
                    edit(obj, [])
                    for name, expected in (("TOP", top), ("BOTTOM", bottom), ("VERTICAL", side)):
                        n = len(expected)
                        assert borders(name) == (f"{name.capitalize()}: {n} border edge{'s' * (n != 1)}"
                                                 + f" | Edges not selected: {rest}" * bool(rest))
                        assert picked(obj) == expected
                    bm = bmesh.from_edit_mesh(obj.data)
                    for edge in (e for e in bm.edges if e.is_boundary and tuple(sorted(v.index for v in e.verts)) in top | bottom):
                        low = sum((obj.matrix_world @ edge.link_faces[0].calc_center_median()
                                   - obj.matrix_world @ v.co for v in edge.verts), Vector()).z < 0.
                        assert low == (tuple(sorted(v.index for v in edge.verts)) in top)
                    leave()


def the_rest_of_the_borders():
    """What is no border, and what is said of the borders that no side takes."""
    nothing = "Top: 0 border edges | Edges not selected: "
    slit = [(x / 2, 0., z / 2) for z in range(3) for x in range(3)]
    grid = [(i, i + 1, i + 4, i + 3) for i in (0, 1, 3, 4)]
    fin = [(0, 1, 5, 4), (1, 3, 7, 5), (1, 2, 6, 5)]
    tee = [(x, y, z) for z in (0., 1.) for x, y in ((0, 0), (1, 0), (1, 1), (2, 0))]
    for obj, said, edges in (
        (shape(grid, lambda a, b: (a, b) == (4, 7), slit), "Top: 2 border edges", {(6, 7), (7, 8)}),  # a slit is no border
        (shape(fin, points=tee), "Top: 3 border edges", {(4, 5), (5, 7), (5, 6)}),  # nor is an edge of three walls
        (shape(FACES[2:3], points=[(x, y, z + x) for x, y, z in BOX]), nothing + "2 inclined", set()),
        (shape(FACES[2:3], points=[(x, y, 0.) for x, y, z in BOX]), nothing + "4 not measured", set()),
    ):
        edit(obj, [])
        assert borders() == said and picked(obj) == edges
        leave()
    obj = shape(FACES[2:])
    edit(obj, [0, 1], mode="FACE")
    bpy.ops.mesh.hide()  # two walls next to each other
    assert borders() == "Top: 2 border edges | Edges not selected: 2 hidden" and picked(obj) == {(6, 7), (4, 7)}
    leave()


def the_whole_top_of_the_walls():
    """An open room beside a closed one: the free edges, then the corners with Shift."""
    apart = BOX + [(x + 5., y, z) for x, y, z in BOX]
    obj = shape(FACES + [tuple(v + 8 for v in face) for face in FACES[2:]], points=apart)
    edit(obj, [3], mode="FACE")
    assert borders() == "Top: 4 border edges"
    bpy.ops.hotspotuv.select_corners("EXEC_DEFAULT", True, side="OUTER", direction="HORIZONTAL", facing="UP", edges="SHARP",
                                     extend=True)
    assert picked(obj) == {(4, 5), (5, 6), (6, 7), (4, 7), (12, 13), (13, 14), (14, 15), (12, 15)}
    leave()


def several():
    """Every mesh of the Edit Mode answers. One without a vertical keeps its selected faces and is named."""
    first, second, flat = shape(), shape(seams=lambda a, b: False), shape()
    flat.matrix_world = Matrix.Diagonal((1., 1., 0., 1.))
    activate(first, second, flat)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type="FACE")
    bpy.ops.mesh.select_all(action="SELECT")
    why = "SCAFFOLD_UV_INVALID_TRANSFORM zero scale: the object has no vertical"
    assert faces("UP") == f"Up: 2 faces | {flat.name} keeps its selected faces: {why}"
    assert [shown(obj) for obj in (first, second, flat)] == [{1}, {1}, set(range(6))]
    assert faces("DOWN", extend=True).startswith("Down: 2 faces | ")
    assert [shown(obj) for obj in (first, second, flat)] == [{0, 1}, {0, 1}, set(range(6))]
    assert borders("TOP") == f"Top: 0 border edges | {flat.name} keeps its selected edges: {why}"
    assert [len(picked(obj)) for obj in (first, second, flat)] == [0, 0, 12]
    leave()


def with_the_corners():
    """Shift adds faces to edges and loses nothing."""
    obj = shape()
    edit(obj, [])
    bpy.ops.hotspotuv.select_corners("EXEC_DEFAULT", True, side="OUTER", direction="VERTICAL", edges="SHARP")
    edges = picked(obj)
    assert len(edges) == 4 and faces("UP", extend=True) == "Up: 1 face" and shown(obj, (False, True, True)) == {1}
    bm = bmesh.from_edit_mesh(obj.data)
    top = {tuple(sorted(v.index for v in edge.verts)) for edge in bm.faces[1].edges}
    assert {tuple(sorted(v.index for v in edge.verts)) for edge in bm.edges if edge.select} == edges | top
    assert faces("UP") == "Up: 1 face" and shown(obj) == {1} and sum(edge.select for edge in bm.edges) == 4
    leave()


def the_active_element():
    """A press without Shift is a new selection: the element the artist clicked last is not the active one of it, even when
    it is among the answers. With Shift it stays."""
    obj = shape(FACES[1:])
    for kind, press_it in (("faces", lambda **f: faces("VERTICAL", **f)), ("edges", lambda **f: borders("BOTTOM", **f))):
        for clicked in range(len(getattr(obj.data, "polygons" if kind == "faces" else kind))):
            edit(obj, [])
            bpy.ops.mesh.select_mode(type=kind[:-1].upper())
            bm = bmesh.from_edit_mesh(obj.data)
            getattr(bm, kind).ensure_lookup_table()
            getattr(bm, kind)[clicked].select_set(True)
            bm.select_history.add(getattr(bm, kind)[clicked])
            for extend, left in ((True, 1), (False, 0)):
                press_it(extend=extend)
                assert len(bmesh.from_edit_mesh(obj.data).select_history) == left, (kind, clicked, extend)
            leave()


def nothing_else(obj, run, chosen):
    """The UVs, their homes, the words, the seams and every other attribute stay. One Ctrl+Z gives the selection back."""
    say(obj.data, {4: 1})
    for name, kind, domain in (("scaffold_straight", "BOOLEAN", "EDGE"), ("sharp_face", "BOOLEAN", "FACE")):
        obj.data.attributes.new(name, kind, domain).data[2].value = True
    press(obj)
    edit(obj, [0, 3], mode="VERT")
    bpy.ops.ed.undo_push(message="Selected")
    kept, before = stored(obj), state()
    assert {"Scaffold", "scaffold_apart", "scaffold_straight", "uv_seam", "position"} <= {name for name, *_ in kept}
    run()
    after = state()
    assert stored(obj) == kept and chosen(obj)
    same(after, before, ("picked", "history", "select_mode"))
    assert after["select_mode"][0] != before["select_mode"][0] and after["select_mode"][1:] == before["select_mode"][1:]
    assert bpy.ops.ed.undo() == {"FINISHED"}
    same(state(), before)
    leave()


def the_last_operation():
    """Another side in F9 answers from the selection before the press. Blender keeps the side for the next press, not Shift."""
    obj = shape()
    edit(obj, [3], mode="FACE")
    bpy.ops.ed.undo_push(message="Selected")
    faces("UP", extend=True)
    assert shown(obj) == {1, 3}
    last = bpy.context.window_manager.operators[-1]
    assert last.bl_idname == "HOTSPOTUV_OT_select_faces"
    last.properties.facing = "DOWN"
    window = bpy.context.window_manager.windows[0]
    area = next(area for area in window.screen.areas if area.type == "VIEW_3D")
    region = next(region for region in area.regions if region.type == "WINDOW")
    with bpy.context.temp_override(window=window, area=area, region=region):
        assert heard(lambda: bpy.ops.ed.undo_redo("EXEC_DEFAULT", True)) == "Down: 1 face"
    assert shown(obj) == {0, 3}
    assert heard(lambda: bpy.ops.hotspotuv.select_faces("EXEC_DEFAULT", True)) == "Down: 1 face"
    assert shown(obj) == {0}
    leave()


def the_panel():
    """One row under Detach and Attach, in Edit Mode only."""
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
        row = ["Select", ("hotspotuv.select_corners", "Corners"), ("hotspotuv.select_faces", "Faces"),
               ("hotspotuv.select_borders", "Borders")]
        assert any(names[i:i + len(row)] == row for i in range(len(names))) == (mode == "EDIT")
        assert bpy.ops.hotspotuv.select_faces.poll() == bpy.ops.hotspotuv.select_borders.poll() == (mode == "EDIT")
    leave()


def run():
    assert bpy.app.background
    cftuv.register()
    the_sides()
    the_bevels()
    what_is_not_read()
    hidden_and_flat()
    the_borders()
    the_rest_of_the_borders()
    the_whole_top_of_the_walls()
    several()
    with_the_corners()
    the_active_element()
    nothing_else(house(2, **RAILS), lambda: faces("VERTICAL"), lambda obj: len(shown(obj)) == 6)
    nothing_else(shape(FACES[1:]), lambda: borders("BOTTOM"), lambda obj: len(picked(obj)) == 4)
    the_last_operation()
    the_panel()
    print("FACES_OK")


if __name__ == "__main__":
    run()
