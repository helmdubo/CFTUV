"""Run in an empty background Blender. Reveals, Similar, and Borders without the openings: what they select, what they say of
the rest, and that nothing else changes (G0 DD-59)."""

from itertools import product
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock

import bmesh
import bpy
from mathutils import Matrix

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_scaffold_apart_word import activate
from test_scaffold_corners import LIES, STANDS, picked, shape, shown
from test_scaffold_detach import edit, leave
from test_scaffold_select_faces import MIRRORED, STRETCHED, borders, faces, heard, nothing_else
import cftuv
from cftuv import scaffold_corners as corners


def wall(windows=1, matrix=STANDS, merged=(), bare=(), chamfer=0., beveled=9):
    """A wall 3 high seen from -y, its windows 1 x 1 in a row, four reveals in each, a seam between every two patches. A
    window in `merged` has no seam around it, one in `bare` no reveals. chamfer: the width of a bevel between them and the wall,
    at so many first windows. The faces of the reveals have the material 1, those of the bevels 2."""
    wide = 2 * windows + 2
    points = [(float(x), 0., float(z)) for z in range(4) for x in range(wide)]
    cells = [(x, z) for z in range(3) for x in range(wide - 1) if z != 1 or x % 2 == 0]
    polygons = [(z * wide + x, z * wide + x + 1, (z + 1) * wide + x + 1, (z + 1) * wide + x) for x, z in cells]
    seams, kinds = set(), [0] * len(polygons)
    for k in range(windows):
        if k in bare:
            continue
        rim = [wide + 2 * k + 1, wide + 2 * k + 2, 2 * wide + 2 * k + 2, 2 * wide + 2 * k + 1]
        first = len(points)
        points += [(x, .5, z) for x, _, z in (points[i] for i in rim)]
        back = range(first, first + 4)
        for i, j in ((0, 1), (1, 2), (2, 3), (3, 0)):
            polygons.append((rim[i], rim[j], back[j], back[i]))
            kinds.append(1)
            if k not in merged:
                seams |= {tuple(sorted(pair)) for pair in ((rim[i], rim[j]), (rim[i], back[i]))}
    obj = shape([face[::-1] for face in polygons] if matrix.is_negative else polygons, lambda *pair: pair in seams, points, matrix)
    obj.data.polygons.foreach_set("material_index", kinds)
    if chamfer:
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        front = [edge for edge in bm.edges if sorted(face.material_index for face in edge.link_faces) == [0, 1]
                 and (matrix @ edge.verts[0].co).x < 2 * beveled + .5]
        bmesh.ops.bevel(bm, geom=front, offset=chamfer, offset_type="OFFSET", segments=2, profile=.5, affect="EDGES", material=2)
        for edge in bm.edges:
            kinds = sorted(face.material_index for face in edge.link_faces)
            edge.seam = kinds in ([0, 2], [1, 2], [0, 1], [1, 1])
        bm.to_mesh(obj.data)
        bm.free()
    return obj


def lining(obj):
    return {face.index for face in obj.data.polygons if face.material_index == 1}


def the_reveals():
    for matrix in (STANDS, LIES, MIRRORED, STRETCHED):
        for windows in (1, 3):
            obj = wall(windows, matrix)
            expected = lining(obj)
            edit(obj, [])
            n, s = 4 * windows, "s" * (windows > 1)
            assert faces(which="REVEALS") == f"Reveals: {n} faces | {n} reveals at {windows} opening{s}"
            assert len(expected) == n and shown(obj) == expected
            leave()


def behind_a_bevel():
    """The wall is asked over the bevel, and the bevel is no reveal. One that is not read is said, the ring answers for itself."""
    for matrix in (STANDS, LIES, MIRRORED, STRETCHED):
        obj = wall(2, matrix, chamfer=.1)
        edit(obj, [])
        assert faces(which="REVEALS").endswith(" | 2 bevels not read: their faces answer as any other") and shown(obj) != lining(obj)
        bm = bmesh.from_edit_mesh(obj.data)
        for face in bm.faces:
            face.select_set(face.material_index == 2)
        assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
        assert faces(which="REVEALS") == "Reveals: 8 faces | 8 reveals at 2 openings" and shown(obj) == lining(obj)
        for side in SIDES:
            assert_rims(obj, side)
        leave()


def what_is_missing():
    """The windows that are skipped are named by number, with the seam they miss, before anything else that is left. A hole
    with free edges alone may be the front of such a window in a wall of two sheets: it has a word and a number of its own."""
    obj = wall(5, merged=(1,), bare=(2, 4))
    edit(obj, [])
    assert faces(which="REVEALS") == ("Reveals: 8 faces | 8 reveals at 2 openings | 1 opening skipped: no seam between the "
                                      "reveals and the wall | 2 holes without reveals")
    assert shown(obj) == {f for f in lining(obj) if not 2.5 < obj.data.polygons[f].center.x < 6.5}  # the first and the fourth
    leave()
    obj = wall(1, merged=(0,))
    edit(obj, [])
    assert faces(which="REVEALS") == ("Reveals: 0 faces | 1 opening skipped: no seam between the reveals and the wall | "
                                      f"{obj.name} has no seams") and not shown(obj)
    leave()


def without_area():
    """A sill as deep as a point is no reveal and no sample: it is not measured, as Faces says of it."""
    obj = wall(2)
    sides = sorted(lining(obj))
    front, end, back_end, back = obj.data.polygons[sides[0]].vertices
    for deep, rim in ((back, front), (back_end, end)):
        obj.data.vertices[deep].co = obj.data.vertices[rim].co
    edit(obj, [], mode="FACE")
    left = " | Faces not selected: 1 not measured"
    assert faces("UP") == "Up: 1 face" + left
    assert faces(which="REVEALS") == "Reveals: 7 faces | 7 reveals at 2 openings" + left and shown(obj) == set(sides[1:])
    assert similar(obj, {sides[4]}) == ("Similar: 1 face | 1 patch selected, 0 more like it" + left, {sides[4]})
    assert similar(obj, {sides[0]}) == ("Similar: 1 face | 1 patch selected, 0 more like it | "
                                        f"{obj.name}: 1 selected patch without measured corners", {sides[0]})
    leave()


def hidden():
    obj = wall(2)
    sides = lining(obj)
    edit(obj, sorted(sides)[:3], mode="FACE")
    bpy.ops.mesh.hide()
    assert faces(which="REVEALS") == "Reveals: 5 faces | 8 reveals at 2 openings | Faces not selected: 3 hidden"
    assert shown(obj) == set(sorted(sides)[3:])
    leave()


SIDES = ("TOP", "BOTTOM", "VERTICAL")


def assert_rims(obj, side):
    """With the openings off the free edges on the outline of the wall stay, read off their places in the scene."""
    borders(side, openings=True)  # Blender keeps the field for the next press
    every, points = picked(obj), [obj.matrix_world @ v.co for v in obj.data.vertices]
    wide, high = max(p.x for p in points), max(p.z for p in points)
    outline = {pair for pair in every if any(all(abs(points[v][axis] - at) < 1e-4 for v in pair) for axis, at in (
        (0, min(p.x for p in points)), (0, wide), (2, min(p.z for p in points)), (2, high)))}
    said, inside = borders(side, openings=False), len(every) - len(outline)
    assert picked(obj) == outline and said.startswith(f"{side.capitalize()}: {len(outline)} border edges"), (said, len(every))
    assert said.endswith(f"{inside} of openings") if inside else "of openings" not in said, (said, inside)


def the_borders():
    """The outline of a wall, without the free edges of its windows and of their reveals. The openings are on by default."""
    assert bpy.ops.hotspotuv.select_borders.get_rna_type().properties["openings"].default is True
    for matrix in (STANDS, LIES, MIRRORED):
        obj = wall(3, matrix, merged=(1,), bare=(2,))
        edit(obj, [])
        for side in SIDES:
            assert_rims(obj, side)
        leave()


def a_stone_at_the_window():
    """A beveled stone out of the wall, up to the side of a window with reveals or without. The borders laid around its bevels
    run into the window, so no patch goes around it: the seams of the user, none in the wall, still say what an opening is."""
    across, up = (0., 1., 2., 4., 6.), (0., 2., 2.6, 3.4, 4., 6.)
    for matrix, lined in product((STANDS, LIES, MIRRORED, STRETCHED), (False, True)):
        bm = bmesh.new()
        grid = [[bm.verts.new((x, 0., z)) for x in across] for z in up]
        cells = {(i, j): bm.faces.new((grid[j][i], grid[j][i + 1], grid[j + 1][i + 1], grid[j + 1][i]))
                 for j in range(5) for i in range(4) if i != 2 or j in (0, 4)}
        out = bmesh.ops.extrude_discrete_faces(bm, faces=[cells[1, 2]])["faces"]
        bmesh.ops.translate(bm, vec=(0., -.3, 0.), verts=out[0].verts)
        bmesh.ops.delete(bm, geom=[f for f in bm.faces if all(v.co.x == 2. for v in f.verts)], context="FACES")
        convex = [e for e in bm.edges if any(v.co.y < 0. for v in e.verts) and not e.is_boundary]
        bmesh.ops.bevel(bm, geom=convex, offset=.05, offset_type="OFFSET", segments=2, profile=.5, affect="EDGES")
        rim = [e for e in bm.edges if e.is_boundary and all(2. <= v.co.x <= 4. and 2. <= v.co.z <= 4. for v in e.verts)]
        if lined:
            for vert in (e for e in bmesh.ops.extrude_edge_only(bm, edges=rim)["geom"] if isinstance(e, bmesh.types.BMVert)):
                x, y, z = vert.co
                vert.co = x + (x - 3.) * .2, y + .5, z + (z - 3.) * .2  # splayed: no side of the stone lies along it
        bm.verts.index_update()
        seams = {tuple(sorted(v.index for v in e.verts)) for e in rim if lined}
        polygons = [[v.index for v in face.verts] for face in bm.faces]
        obj = shape([face[::-1] for face in polygons] if matrix.is_negative else polygons, lambda *pair: pair in seams,
                    [v.co[:] for v in bm.verts], matrix)
        bm.free()
        (_, _, bevels), *_ = corners._read_mesh(corners.bridge._scaffold(bevels=True), obj)
        assert len(bevels.strips) >= 5 and len(bevels.junctions) == 2
        edit(obj, [])
        for side in SIDES:
            assert_rims(obj, side)
        leave()


def similar(obj, chosen):
    """Similar from these faces: what is said, and the faces that are selected then."""
    bm = bmesh.from_edit_mesh(obj.data)
    for index, face in enumerate(bm.faces):
        face.select_set(index in chosen)
    said = heard(lambda: bpy.ops.hotspotuv.select_faces("EXEC_DEFAULT", True, which="SIMILAR"))
    return said, shown(obj)


def the_similar():
    """From one reveal those of the other windows. The sample stays, a wall is no jamb, several samples add up."""
    for matrix in (STANDS, LIES, MIRRORED, STRETCHED):
        obj = wall(3, matrix)
        sides, front = sorted(lining(obj)), set(range(len(obj.data.polygons))) - lining(obj)
        sills, jambs = set(sides[::4]), set(sides[1::4]) | set(sides[3::4])
        edit(obj, [], mode="FACE")
        for sill in sills:
            assert similar(obj, {sill}) == ("Similar: 3 faces | 1 patch selected, 2 more like it", sills)
        for jamb in jambs:
            assert similar(obj, {jamb}) == ("Similar: 6 faces | 1 patch selected, 5 more like it", jambs)
        assert similar(obj, {min(front)}) == (f"Similar: {len(front)} faces | 1 patch selected, 0 more like it", front)
        assert similar(obj, {min(sills), *sorted(jambs)[:2]}) == ("Similar: 9 faces | 3 patches selected, 6 more like them", sills | jambs)
        leave()
    obj = wall(3)
    sides = sorted(lining(obj))
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.faces.ensure_lookup_table()
    bmesh.ops.delete(bm, geom=[bm.faces[sides[10]]], context="FACES_ONLY")  # the last window loses its head
    bm.to_mesh(obj.data)
    bm.free()
    jambs = set(sides[1:8:2])
    edit(obj, [], mode="FACE")
    assert similar(obj, {sides[1]}) == ("Similar: 4 faces | 1 patch selected, 3 more like it", jambs)
    assert similar(obj, {sides[9]}) == ("Similar: 6 faces | 1 patch selected, 5 more like it", jambs | {sides[9], sides[10]})
    leave()
    obj = wall(3, chamfer=.1, beveled=1)  # from a window with a bevel to those without, and back
    edit(obj, [f.index for f in obj.data.polygons if f.material_index == 2], mode="FACE")
    assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
    for side in lining(obj):
        said, found = similar(obj, {side})
        assert said in ("Similar: 3 faces | 1 patch selected, 2 more like it", "Similar: 6 faces | 1 patch selected, 5 more like it")
        assert side in found <= lining(obj)
    leave()


def the_sample():
    """Without a selected face nothing changes. One without corners stays alone, and that is said. Hidden faces are named."""
    obj = wall(2)
    sides = sorted(lining(obj))
    edit(obj, [], mode="EDGE")
    next(iter(bmesh.from_edit_mesh(obj.data).edges)).select_set(True)
    before = picked(obj)
    try:
        bpy.ops.hotspotuv.select_faces("EXEC_DEFAULT", True, which="SIMILAR")
    except RuntimeError as exc:
        assert "Similar needs a sample: select a face of a patch first" in str(exc)
    else:
        raise AssertionError("an empty selection was accepted")
    assert picked(obj) == before and len(before) == 1
    bpy.ops.mesh.select_mode(type="FACE")
    bm = bmesh.from_edit_mesh(obj.data)
    bm.faces.ensure_lookup_table()
    bm.faces[sides[4]].hide_set(True)
    assert similar(obj, {sides[0]}) == ("Similar: 1 face | 1 patch selected, 1 more like it | Faces not selected: 1 hidden", {sides[0]})
    leave()
    obj, other = wall(1, bare=(0,)), wall(2)
    activate(obj, other)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type="FACE")
    bpy.ops.mesh.select_all(action="DESELECT")
    said, found = similar(obj, {0})
    assert said == (f"Similar: 8 faces | 1 patch selected, 0 more like it | {obj.name}: 1 selected patch without measured corners | "
                    f"{obj.name} has no seams") and len(found) == 8 and not shown(other)
    leave()


def across_the_meshes():
    """A sample in one mesh of the Edit Mode finds its like in all of them, whichever of them is read first."""
    for sample in (0, 1):
        both = wall(1), wall(2)
        activate(*both)
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.mesh.select_mode(type="FACE")
        bpy.ops.mesh.select_all(action="DESELECT")
        said, found = similar(both[sample], {min(lining(both[sample]))})
        assert said == "Similar: 3 faces | 1 patch selected, 2 more like it"
        assert [shown(obj) for obj in both] == [set(sorted(lining(obj))[::4]) for obj in both]
        leave()


def several():
    """The numbers of all the meshes add up. One without a vertical keeps its selected faces and is named."""
    first, second, flat = wall(1), wall(2), wall(1)
    flat.matrix_world = Matrix.Diagonal((1., 1., 0., 1.))
    activate(first, second, flat)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type="FACE")
    bpy.ops.mesh.select_all(action="SELECT")
    assert faces(which="REVEALS").startswith(f"Reveals: 12 faces | 12 reveals at 3 openings | {flat.name} keeps its selected faces: ")
    assert [shown(obj) for obj in (first, second)] == [lining(first), lining(second)] and len(shown(flat)) == len(flat.data.polygons)
    leave()


def the_button():
    """Faces asks for one way after Reveals too. Shift adds, F9 changes the answer, the tooltip speaks of the button."""
    obj = wall(1)
    edit(obj, [])
    button = lambda **fields: heard(lambda: bpy.ops.hotspotuv.select_faces("EXEC_DEFAULT", True, **fields))
    assert faces("DOWN") == "Down: 1 face" and button(which="REVEALS") == "Reveals: 4 faces | 4 reveals at 1 opening"
    assert button() == "Down: 1 face" and len(shown(obj)) == 1
    assert faces("VERTICAL").startswith("Vertical: 10 faces") and faces(which="REVEALS", extend=True).startswith("Reveals: 4 faces")
    assert len(shown(obj)) == 12
    leave()
    command = corners.HOTSPOTUV_OT_SelectFaces
    said = {which: command.description(bpy.context, SimpleNamespace(which=which)) for which in ("FACING", "REVEALS", "SIMILAR")}
    assert said["FACING"] == command.bl_description and "openings" in said["REVEALS"] and "like the selected" in said["SIMILAR"]


def the_panel():
    """The second row, in Edit Mode only: a button of Select Faces with its value."""
    from cftuv import operators

    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    obj = wall(1)
    for mode in ("OBJECT", "EDIT"):
        edit(obj, [])
        bpy.ops.object.mode_set(mode=mode)
        buttons, ui = [], MagicMock()
        ui.operator.side_effect = lambda name, text="", icon="", **_: buttons.append((name, text, icon, SimpleNamespace())) or buttons[-1][3]
        ui.column.return_value = ui.row.return_value = ui.split.return_value = ui.box.return_value = ui
        operators.HOTSPOTUV_PT_Panel.draw(SimpleNamespace(layout=ui), bpy.context)
        found = [(text, icon, vars(fields)) for name, text, icon, fields in buttons if name == "hotspotuv.select_faces"]
        assert found == ([("Faces", "", {}), ("Reveals", "", {"which": "REVEALS"}), ("Similar", "", {"which": "SIMILAR"})] if mode == "EDIT" else [])
    leave()


def run():
    assert bpy.app.background
    cftuv.register()
    the_reveals()
    behind_a_bevel()
    what_is_missing()
    without_area()
    hidden()
    the_borders()
    a_stone_at_the_window()
    the_similar()
    the_sample()
    across_the_meshes()
    several()
    the_button()
    the_panel()
    nothing_else(wall(2), lambda: faces(which="REVEALS"), lambda obj: shown(obj) == lining(obj))
    nothing_else(wall(2), lambda: faces(which="SIMILAR"), lambda obj: 0 < len(shown(obj)))
    nothing_else(wall(2, bare=(0,)), lambda: borders("BOTTOM", openings=False), lambda obj: len(picked(obj)) == 5)
    print("OPENINGS_OK")


if __name__ == "__main__":
    run()
