"""Run in an empty background Blender. Select Corners: which edges and which bevels it selects, and that nothing else
changes (G0 DD-59)."""

from collections import Counter
from math import radians, tan
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_bevel_select_faces import _modifier_bevel
from test_scaffold_apart_word import activate, press, say
from test_scaffold_bevel_mapping import level_box
from test_scaffold_detach import edit, leave, same, state
import cftuv
from cftuv import bevel_native, scaffold_corners as corners, scaffold_overlay as overlay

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
# A house in plan: five outer corners and the inner one at (.6, .6). It is 2 high.
PLAN = [(0., 0.), (2., 0.), (2., .6), (.6, .6), (.6, 2.), (0., 2.)]
HOUSE = {("OUTER", "VERTICAL"): 5, ("INNER", "VERTICAL"): 1, ("OUTER", "HORIZONTAL"): 12, ("INNER", "HORIZONTAL"): 0}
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


def house(segments=0, matrix=STANDS, strength="FSTR_NONE", seams=lambda edge, sides: False):
    """The house as `shape` stands in the scene, with every edge beveled in so many segments. `sides`: the bevel or the wall
    on each side of an edge."""
    if not segments:
        faces = [(5, 4, 3, 2, 1, 0), (6, 7, 8, 9, 10, 11), *((i, (i + 1) % 6, (i + 1) % 6 + 6, i + 6) for i in range(6))]
        return shape([face[::-1] for face in faces] if matrix.is_negative else faces, matrix=matrix,
                     points=[(x, y, z) for z in (0., 2.) for x, y in PLAN])
    obj = _modifier_bevel("house", "lprofile", segments, strength)
    obj.data.transform(matrix.inverted())
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    if bm.calc_volume(signed=True) < 0.:  # a mirrored object shows an ordinary mesh
        bmesh.ops.reverse_faces(bm, faces=bm.faces)
    for edge in bm.edges:
        edge.seam = seams(edge, sorted(face.material_index for face in edge.link_faces))
    bm.to_mesh(obj.data)
    bm.free()
    obj.matrix_world = matrix
    bpy.context.view_layer.update()
    return obj


def bevels(obj, side, direction):
    """The faces of the bevels at these corners of the house, told by their places in the scene."""
    found = set()
    for face in obj.data.polygons:
        x, y, z = obj.matrix_world @ face.center
        corner = next((i for i, (a, b) in enumerate(PLAN) if abs(x - a) + abs(y - b) < .2), None)
        upright, level = corner is not None and .1 < z < 1.9, corner is None and not .1 < z < 1.9
        if face.material_index and (upright and direction == "VERTICAL" and side == ("INNER" if corner == 3 else "OUTER")
                                    or level and (side, direction) == ("OUTER", "HORIZONTAL")):
            found.add(face.index)
    return found


def shown(obj, modes=(False, False, True)):
    """The selected faces."""
    assert tuple(bpy.context.tool_settings.mesh_select_mode) == modes
    return {face.index for face in bmesh.from_edit_mesh(obj.data).faces if face.select}


def heard(run):
    """What the operator reports while this runs. It warns of a named mesh and of nothing found."""
    seen, tell = [], corners._select
    with patch.object(corners, "_select", lambda *args: seen.append(tell(*args)) or seen[-1]):
        assert run() == {"FINISHED"}
    status, level = seen[-1]
    quiet = any(f", 0 {kind}" in status for kind in ("edges", "faces"))
    assert level == ("WARNING" if quiet or "shape" in status or "house" in status else "INFO")
    return status


def answer(n, side, direction, picked, more="", edges="SHARP"):
    """What is said of so many corners of this kind."""
    kind, other = ("edge", "Beveled") if edges == "SHARP" else ("face", "Sharp")
    return (f"{n} {side.lower()} {direction.lower()} corner{'s' * (n != 1)}, {picked} {kind}{'s' * (picked != 1)}"
            + (f" | {more} more with Edges: {other}" if more else ""))


def refused(n):
    """What is said of so many bevels that were found and not read."""
    return "" if not n else (f" | {n} bevels not read: a seam on them answers as Sharp" if n > 1 else
                             " | 1 bevel not read: a seam on it answers as Sharp")


def button(side="OUTER", direction="VERTICAL", edges="SHARP", **fields):
    return heard(lambda: bpy.ops.hotspotuv.select_corners(
        "EXEC_DEFAULT", True, side=side, direction=direction, edges=edges, **{"facing": "ANY", **fields}))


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
        (shape(two, lambda a, b: a < 8, apart), "4 outer vertical corners, 4 edges | shape: closed parts without seams: 1",
         UPRIGHT),
        (shape([(0, 1, 5, 4), (1, 3, 7, 5), (1, 2, 6, 5)], points=TEE), nothing + left + "1 not measured", set()),
        (shape(CUBE_FACES, points=CUBES), "6 outer vertical corners, 6 edges" + left + "1 not measured",
         {(0, 7), (1, 8), (3, 10), (4, 11), (5, 12), (6, 13)}),
        (shape(CUBE_FACES, lambda a, b: (a, b) == (2, 9), CUBES), nothing + left + "1 not measured", set()),
        (shape([]), nothing + " | shape has no seams", set()),
        # The welded edge parts two patches here without a seam of its own.
        (shape(CUBE_FACES, lambda a, b: (a, b) in ((1, 2), (1, 8), (8, 9)), CUBES), "1 outer vertical corner, 1 edge", {(1, 8)}),
    ):
        edit(obj, [])
        assert button() == said.replace("shape", obj.name) and picked(obj) == edges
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


def a_bevel_is_one_corner():
    """The house with bevels has the corners of the house without them, wherever its mesh lies, mirrored or stretched. Its
    seams, if there are any, are no corners of their own."""
    mirrored = LIES @ Matrix.Diagonal((-1., 1., 1., 1.))
    stretched = Matrix.Translation((40., 0., 0.)) @ Matrix.Diagonal((1., 1.5, .5, 1.))
    for matrix in (STANDS, LIES, mirrored, stretched):
        sharp = house(matrix=matrix)
        edit(sharp, [])
        for kind, n in HOUSE.items():
            assert button(*kind) == answer(n, *kind, n)
            assert button(*kind, edges="BEVELED") == answer(0, *kind, 0, n, "BEVELED") and shown(sharp) == set()
        leave()
        for segments, seams in ((1, True), (3, True), (3, False)):
            obj = house(segments, matrix, seams=lambda edge, sides: seams and sides == [0, 1])
            edit(obj, [3], mode="EDGE")
            for kind, n in HOUSE.items():
                assert button(*kind) == answer(0, *kind, 0, n) + f" | {obj.name} has no seams" * (not seams)
                assert picked(obj) == set()
                assert button(*kind, edges="BEVELED") == answer(n, *kind, n * segments, edges="BEVELED")
                assert shown(obj) == bevels(obj, *kind) and len(shown(obj)) == n * segments
            leave()


def grounded(plan):
    """A house as it stands on the ground: the upright edges and those of the roof are beveled, the floor is not, and it has no
    seam."""
    n = len(plan)
    obj = shape([tuple(range(n))[::-1], tuple(range(n, 2 * n)), *((i, (i + 1) % n, (i + 1) % n + n, i + n) for i in range(n))],
                lambda a, b: False, [(x, y, z) for z in (0., 2.) for x, y in plan])
    for name in ("Wall", "Bevel"):
        obj.data.materials.append(bpy.data.materials.new(name))
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.bevel(bm, geom=[e for e in bm.edges if any(v.co.z > 1. for v in e.verts)], offset=.08, offset_type="OFFSET",
                    segments=1, profile=.5, affect="EDGES", material=1)
    bm.to_mesh(obj.data)
    bm.free()
    return obj


def a_house_on_the_ground():
    """Each wall goes on into the floor around the lower ends of its bevels. Unwrap can sew no such bevel, and it is a corner
    all the same."""
    for plan, inner in (([(0., 0.), (2., 0.), (2., 2.), (0., 2.)], 0), (PLAN, 1)):
        obj, n = grounded(plan), len(plan)
        edit(obj, [])
        for kind, count in ((("OUTER", "VERTICAL"), n - inner), (("INNER", "VERTICAL"), inner), (("OUTER", "HORIZONTAL"), n)):
            assert button(*kind) == answer(0, *kind, 0, count) + f" | {obj.name} has no seams"
            assert button(*kind, "BEVELED") == answer(count, *kind, count, edges="BEVELED")
            assert len(shown(obj)) == count and all(obj.data.polygons[i].material_index for i in shown(obj))
        leave()


def a_leaning_bevel():
    """It is said of the bevels alone, and only where they are asked for."""
    obj = house(1, **RAILS)
    obj.matrix_world = Matrix.Rotation(radians(30.), 4, "X")
    edit(obj, [])
    for (side, direction), n, inclined in ((("OUTER", "VERTICAL"), 0, 11), (("OUTER", "HORIZONTAL"), 6, 11),
                                           (("INNER", "VERTICAL"), 0, 1)):
        assert button(side, direction) == answer(0, side, direction, 0, n)
        assert button(side, direction, "BEVELED") == (answer(n, side, direction, n, edges="BEVELED")
                                                      + f" | Faces not selected: {inclined} inclined {side.lower()}")
    leave()


RAILS = {"seams": lambda edge, sides: sides == [0, 1]}  # a seam on each side of every bevel


def up_or_down():
    """A level corner looks where its level side does: the floor at a wall up, the ceiling down, through a bevel too. A roof
    of slopes has no level side, and that is said."""
    for matrix in (STANDS, LIES, LIES @ Matrix.Diagonal((-1., 1., 1., 1.))):
        for faces, side, top in ((FACES, "OUTER", "UP"), ([face[::-1] for face in FACES], "INNER", "DOWN")):
            obj = shape([face[::-1] for face in faces] if matrix.is_negative else faces, matrix=matrix)
            edit(obj, [])
            for facing in ("UP", "DOWN"):
                assert button(side, "HORIZONTAL", facing=facing) == (
                    f"4 {side.lower()} horizontal corners facing {facing.lower()}, 4 edges")
                assert picked(obj) == {pair for pair in LEVEL if (min(pair) > 3) == (facing == top)}
                assert button(side, "VERTICAL", facing=facing) == f"4 {side.lower()} vertical corners, 4 edges"
            leave()
        obj = house(3, matrix, **RAILS)
        edit(obj, [])
        for facing in ("UP", "DOWN"):
            said = f"outer horizontal corners facing {facing.lower()}"
            assert button("OUTER", "HORIZONTAL", facing=facing) == f"0 {said}, 0 edges | 6 more with Edges: Beveled"
            assert button("OUTER", "HORIZONTAL", "BEVELED", facing=facing) == f"6 {said}, 18 faces"
            assert shown(obj) == {i for i in bevels(obj, "OUTER", "HORIZONTAL")
                                  if ((matrix @ obj.data.polygons[i].center).z > 1.) == (facing == "UP")}
        leave()
    gable = shape([FACES[0], (4, 5, 9, 8), (8, 9, 6, 7), FACES[2], FACES[4], (1, 2, 6, 9, 5), (3, 0, 4, 8, 7)],
                  points=BOX + [(0., .5, 1.5), (1., .5, 1.5)])
    edit(gable, [])
    left = " | Edges not selected: 4 inclined outer"
    assert button("OUTER", "HORIZONTAL") == "7 outer horizontal corners, 7 edges" + left
    left += ", 3 neither up nor down"
    assert button("OUTER", "HORIZONTAL", facing="UP") == "0 outer horizontal corners facing up, 0 edges" + left
    assert button("OUTER", "HORIZONTAL", facing="DOWN") == "4 outer horizontal corners facing down, 4 edges" + left
    leave()


def the_fields():
    """F9 asks up or down of the horizontal corners alone."""
    for direction in ("VERTICAL", "HORIZONTAL"):
        ui = MagicMock()
        corners.HOTSPOTUV_OT_SelectCorners.draw(SimpleNamespace(layout=ui, direction=direction), bpy.context)
        assert [call.args[1] for call in ui.prop.call_args_list] == [
            "side", "direction", *["facing"] * (direction == "HORIZONTAL"), "edges", "extend"]


def what_is_not_read():
    """A bevel that is refused, by the program or because of a mark of the user, is counted, and the seams answer as they do
    in a mesh where no bevel is looked for."""
    along = [(x, y, z) for z in (0., 1.) for x, y in ((.1, 0.), (.9, 0.), (1., .1), (1., .9), (.9, 1.), (.1, 1.), (0., .9), (0., .1))]
    post = [tuple(range(8))[::-1], tuple(range(8, 16)), *((i, (i + 1) % 8, (i + 1) % 8 + 8, i + 8) for i in range(8))]
    bevel = [2 + i for i in (1, 3, 5, 7)]

    def middle(edge, sides):
        """The line along the middle of the bevel at (0, 0): the bevel of two patches is refused with its whole house."""
        a, b = (v.co for v in edge.verts)
        return sides == [1, 1] and (a - b).length > 1. and max(a.x, a.y, b.x, b.y) < .1

    # The bevels of a post with flat ends touch no junction: they are read when the user calls them strips.
    for obj, marked, sharp, beveled, unread, why in (
        (shape(post, points=along), (), 8, 0, 4, ""),
        (shape(post, points=along), bevel, 0, 4, 0, ""),
        (house(2, seams=middle), (), 0, 0, 19, ""),
        (shape(), [3], 4, 0, 1, "f3 (their sides and ends do not fit the faces beside them)"),
    ):
        edit(obj, marked, mode="FACE")
        if marked:
            assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
        said = button().split(f" | {obj.name}: Bevels not read, laid as plain faces: ")
        edges = picked(obj)
        assert said[0] == (answer(sharp, "OUTER", "VERTICAL", sharp, beveled) + refused(unread)
                           + " | Edges not selected: 1 inside one patch" * (unread == 19))
        assert said[1:] == [why] * bool(why)
        assert button(edges="BEVELED").startswith(answer(beveled, "OUTER", "VERTICAL", beveled, sharp, "BEVELED"))
        assert shown(obj) == set(bevel if beveled else ())
        with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")):
            seen, tell = [], corners._select
            with patch.object(corners, "_select", lambda *args: seen.append(tell(*args)) or seen[-1]):
                bpy.ops.hotspotuv.select_corners("EXEC_DEFAULT", True, side="OUTER", direction="VERTICAL", edges="SHARP")
        assert seen[0][0].endswith(" | Bevel detection unavailable") and seen[0][1] == "WARNING"
        assert beveled or picked(obj) == edges
        leave()
    # A bevel without seams promises none.
    obj = shape(post, lambda a, b: False, along)
    edit(obj, [])
    assert button() == answer(0, "OUTER", "VERTICAL", 0) + refused(4) + f" | {obj.name} has no seams"
    leave()


def a_bevel_without_two_walls():
    """The house has no roof: the bevels around it, strips by the word of the user, stand at one wall. No corner is read
    there, and that is said. Their seams are no corners either, and nothing says they are."""
    obj = house(1, **RAILS)
    edit(obj, [face.index for face in obj.data.polygons if face.center.z > 1.99], mode="FACE")
    bpy.ops.mesh.delete(type="FACE")
    leave()
    edit(obj, [face.index for face in obj.data.polygons if face.center.z > 1.9 and len(face.vertices) == 4], mode="FACE")
    assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
    assert button("OUTER", "HORIZONTAL") == answer(0, "OUTER", "HORIZONTAL", 0, 6) + " | 6 bevels not read"
    assert button("OUTER", "HORIZONTAL", "BEVELED") == (answer(6, "OUTER", "HORIZONTAL", 6, edges="BEVELED")
                                                        + " | 6 bevels not read")
    leave()


def a_bevel_with_two_gaps():
    """An upright bevel of four faces, its wall has a triangle without width beside the second and the fourth of them. Two
    of its rows are not measured, and it is still one bevel."""
    rails = (-2., 0.), (0., 0.), (.1, .1), (.1, 2.)  # wall, bevel, wall
    points = [(x, y, float(z)) for z in range(5) for x, y in rails] + [(0., 0., 1.5), (0., 0., 3.5)]
    polygons = [(4 * z + k, 4 * z + k + 1, 4 * z + k + 5, 4 * z + k + 4) for z in range(4) for k in (1, 2)]
    for z in range(4):
        gap = (20 + z // 2,) if z % 2 else ()
        polygons += [(4 * z, 4 * z + 1, *gap, 4 * z + 5, 4 * z + 4), *[(4 * z + 1, 4 * z + 5, middle) for middle in gap]]
    rail = lambda a, b: b - a == 4 and a % 4 in (1, 2)
    obj = shape(polygons, rail, points)
    edit(obj, range(0, 8, 2), mode="FACE")
    assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
    assert button(edges="BEVELED") == "2 outer vertical corners, 2 faces | 1 bevel not read"
    leave()


def one_refused_beside_another():
    """Two houses in one mesh, the bevel of one is cut along its middle. The other one is read, and the borders laid around
    the refused bevels are gone: the seam lies inside one patch, as it does without them."""
    first, second = house(2, **RAILS), house(2)
    bm = bmesh.new()
    bm.from_mesh(first.data)
    known = len(bm.faces)
    second.data.transform(Matrix.Translation((5., 0., 0.)))
    bm.from_mesh(second.data)
    for edge in bm.edges:
        a, b = (v.co - Vector((5., 0., 0.)) for v in edge.verts)
        if abs((a - b).z) > 1. and max(abs(v) for v in (a.x, a.y, b.x, b.y)) < .1 and all(
                face.material_index for face in edge.link_faces):
            edge.seam = True
    bm.to_mesh(first.data)
    bm.free()
    edit(first, [])
    more = refused(19)
    for kind, n in HOUSE.items():
        assert button(*kind) == answer(0, *kind, 0, n) + more + " | Edges not selected: 1 inside one patch"
        assert button(*kind, edges="BEVELED") == answer(n, *kind, 2 * n, edges="BEVELED") + more
        assert shown(first) == {i for i in bevels(first, *kind) if i < known} and len(shown(first)) == 2 * n
    leave()


def a_seam_across_the_bevels():
    """The artist parts the bevels of a box level at half its height, and its vertices are a millimetre off. The seam bends on
    the walls and on the bevels: it is a corner there, none here."""
    obj = level_box(.001)
    level = {tuple(sorted(e.vertices)) for e in obj.data.edges if all(abs(obj.data.vertices[v].co.z - 1.5) < .01 for v in e.vertices)}
    around = [set(face.vertices) for face in obj.data.polygons if face.material_index]
    inside = {edge for edge in level if sum(faces >= set(edge) for faces in around) == 2}
    assert (len(level), len(inside)) == (12, 8)
    edit(obj, [])
    found = set()
    for kind in HOUSE:
        assert "not read" not in button(*kind)
        found |= picked(obj)
    assert found & level and not found & inside
    assert button(edges="BEVELED").startswith("8 outer vertical corners, 16 faces")  # an edge parted by a seam is two corners
    leave()


def one_after_the_other():
    """Shift adds faces to edges and edges to faces, and loses nothing. The next press alone starts anew."""
    obj, sharp = house(1, **RAILS), shape(points=[(x + 5., y, z) for x, y, z in BOX])
    activate(obj, sharp)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="DESELECT")
    assert button(extend=True) == answer(4, "OUTER", "VERTICAL", 4, 5) and picked(sharp) == UPRIGHT
    assert button(edges="BEVELED", extend=True) == answer(5, "OUTER", "VERTICAL", 5, 4, "BEVELED")
    both = (False, True, True)
    assert shown(obj, both) == bevels(obj, "OUTER", "VERTICAL") and shown(sharp, both) == set()
    assert {tuple(sorted(v.index for v in e.verts)) for e in bmesh.from_edit_mesh(sharp.data).edges if e.select} == UPRIGHT
    button(edges="BEVELED")
    assert shown(obj) == bevels(obj, "OUTER", "VERTICAL")
    assert not any(e.select for e in bmesh.from_edit_mesh(sharp.data).edges)
    button("INNER", edges="BEVELED", extend=True)
    button("OUTER", "HORIZONTAL", edges="BEVELED", extend=True)
    every = {f.index for f in obj.data.polygons if f.material_index and len(f.vertices) == 4}
    assert shown(obj) == every  # no wall between them
    leave()


def joints(obj):
    """How many seams of this object the Joints layer of the overlay calls by each corner."""
    activate(obj)
    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    for layer in ("", "Joints"):
        assert bpy.ops.hotspotuv.structure_overlay(layer=layer) == {"FINISHED"}
    said = Counter(text.split(" · ")[0] for text, _, layers in overlay._active.labels if layers == {"Joints"})
    assert bpy.ops.hotspotuv.structure_overlay(layer="") == {"FINISHED"} and overlay._active is None
    return said


def the_same_words_in_joints():
    """Both sides of a bevel are called by the corner between the walls."""
    said, count = joints(house(1, **RAILS)), Counter()
    for (side, _), n in HOUSE.items():
        count[side] += 2 * n
    assert (said["outer 90°"], said["inner 90°"]) == (count["OUTER"], count["INNER"])


def hidden():
    """A hidden edge is not selected and is counted. A hidden wall is still a side of its corners, a hidden bevel is still a
    bevel."""
    obj = house(3, **RAILS)
    upright = bevels(obj, "OUTER", "VERTICAL")
    edit(obj, [min(upright)], mode="FACE")
    bpy.ops.mesh.hide()
    assert button() == answer(0, "OUTER", "VERTICAL", 0, 5)
    assert button(edges="BEVELED") == answer(5, "OUTER", "VERTICAL", 14, edges="BEVELED") + " | Faces not selected: 1 hidden"
    assert shown(obj) == upright - {min(upright)}
    leave()
    obj = house(1, **RAILS)  # a bevel hidden as a whole is not among those another press would show
    edit(obj, [min(bevels(obj, "OUTER", "VERTICAL"))], mode="FACE")
    bpy.ops.mesh.hide()
    assert button() == answer(0, "OUTER", "VERTICAL", 0, 4)
    leave()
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
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")):
        assert button(edges="BEVELED").split(" | ") == [  # each reason once, however many meshes there are
            "0 outer vertical corners, 0 faces", "4 more with Edges: Sharp", "Bevel detection unavailable",
            f"{names[flat]} keeps its selected faces: SCAFFOLD_UV_INVALID_TRANSFORM zero scale: the object has no vertical"]
    assert [len(shown(obj)) for obj in (first, second, bare, flat)] == [0, 0, 0, 6]
    leave()
    edit(flat, [0])
    before = state()
    try:
        bpy.ops.hotspotuv.select_corners("EXEC_DEFAULT", True, edges="SHARP")
        raise AssertionError("a mesh without a vertical answered")
    except RuntimeError as exc:
        assert f"{names[flat]} keeps its selected edges: SCAFFOLD_UV_INVALID_TRANSFORM" in str(exc)
    same(state(), before)
    leave()


def nothing_else(obj, chosen, **fields):
    """The UVs, their homes, the words, the seams and every other attribute stay. One Ctrl+Z gives the selection back."""
    say(obj.data, {4: 1})
    for name, kind, domain in (("scaffold_straight", "BOOLEAN", "EDGE"), ("sharp_face", "BOOLEAN", "FACE")):
        obj.data.attributes.new(name, kind, domain).data[2].value = True
    press(obj)
    edit(obj, [0, 3], mode="FACE")
    bpy.ops.ed.undo_push(message="Selected")
    kept, before = stored(obj), state()
    assert {"Scaffold", "scaffold_apart", "scaffold_straight", "uv_seam", "position"} <= {name for name, *_ in kept}
    unread, layer = AssertionError("nobody reads it"), "scaffold_core.layer_3_relations.build."
    with patch(layer + "mesh_lattice", side_effect=unread), patch(layer + "build_patch_chain_shape_relations", side_effect=unread):
        button(**fields)
    after = state()
    assert stored(obj) == kept and chosen(obj)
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
    obj = house(1, **RAILS)
    edit(obj, [])
    bpy.ops.ed.undo_push(message="Selected")
    assert button() == answer(0, "OUTER", "VERTICAL", 0, 5) and picked(obj) == set()
    assert repeat(edges="BEVELED") == answer(5, "OUTER", "VERTICAL", 5, edges="BEVELED")
    assert shown(obj) == bevels(obj, "OUTER", "VERTICAL")
    assert repeat(edges="SHARP") == answer(0, "OUTER", "VERTICAL", 0, 5) and picked(obj) == set()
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
    a_bevel_is_one_corner()
    a_house_on_the_ground()
    a_leaning_bevel()
    up_or_down()
    the_fields()
    what_is_not_read()
    a_bevel_without_two_walls()
    a_bevel_with_two_gaps()
    a_seam_across_the_bevels()
    one_refused_beside_another()
    one_after_the_other()
    the_same_words_in_joints()
    hidden()
    several()
    nothing_else(shape(), lambda obj: picked(obj) == UPRIGHT)
    nothing_else(house(2, **RAILS), lambda obj: shown(obj) == bevels(obj, "OUTER", "VERTICAL"), edges="BEVELED")
    the_last_operation()
    what_a_press_remembers()
    the_panel()
    print("CORNERS_OK")


if __name__ == "__main__":
    run()
