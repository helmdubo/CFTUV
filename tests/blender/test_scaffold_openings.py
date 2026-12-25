"""Run in an empty background Blender. Reveals, and Borders without the openings: what they select, what they say of the rest,
and that nothing else changes (G0 DD-59)."""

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


def wall(windows=1, matrix=STANDS, merged=(), bare=(), chamfer=0.):
    """A wall 3 high seen from -y, its windows 1 x 1 in a row, four reveals in each, a seam between every two patches. A
    window in `merged` has no seam around it, one in `bare` no reveals. chamfer: the width of a bevel between them and the wall.
    The faces of the reveals have the material 1, those of the bevels 2."""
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
        front = [edge for edge in bm.edges if sorted(face.material_index for face in edge.link_faces) == [0, 1]]
        bmesh.ops.bevel(bm, geom=front, offset=chamfer, offset_type="OFFSET", segments=2, profile=.5, affect="EDGES", material=2)
        for edge in bm.edges:
            kinds = sorted(face.material_index for face in edge.link_faces)
            edge.seam = kinds in ([0, 2], [1, 2]) or kinds == [1, 1]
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
        assert faces(which="REVEALS").endswith(" | 2 bevels not read") and shown(obj) != lining(obj)
        bm = bmesh.from_edit_mesh(obj.data)
        for face in bm.faces:
            face.select_set(face.material_index == 2)
        assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
        assert faces(which="REVEALS") == "Reveals: 8 faces | 8 reveals at 2 openings" and shown(obj) == lining(obj)
        for side in SIDES:
            assert_rims(obj, side)
        leave()


def what_is_missing():
    """The windows that give nothing are named by number, and so is a mesh without seams."""
    obj = wall(5, merged=(1,), bare=(2, 4))
    edit(obj, [])
    assert faces(which="REVEALS") == ("Reveals: 8 faces | 8 reveals at 2 openings | 2 openings without reveals"
                                      " | 1 opening with a seam missing at the reveals")
    assert shown(obj) == {f for f in lining(obj) if not 2.5 < obj.data.polygons[f].center.x < 6.5}  # the first and the fourth
    leave()
    obj = wall(1, merged=(0,))
    edit(obj, [])
    assert faces(which="REVEALS") == ("Reveals: 0 faces | 1 opening with a seam missing at the reveals | "
                                      f"{obj.name} has no seams") and not shown(obj)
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
    for matrix in (STANDS, LIES, MIRRORED):
        obj = wall(3, matrix, merged=(1,), bare=(2,))
        edit(obj, [])
        for side in SIDES:
            assert_rims(obj, side)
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
    said = {which: command.description(bpy.context, SimpleNamespace(which=which)) for which in ("FACING", "REVEALS")}
    assert said["FACING"] == command.bl_description and "openings" in said["REVEALS"]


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
        assert found == ([("Faces", "", {}), ("Reveals", "", {"which": "REVEALS"})] if mode == "EDIT" else [])
    leave()


def run():
    assert bpy.app.background
    cftuv.register()
    the_reveals()
    behind_a_bevel()
    what_is_missing()
    hidden()
    the_borders()
    several()
    the_button()
    the_panel()
    nothing_else(wall(2), lambda: faces(which="REVEALS"), lambda obj: shown(obj) == lining(obj))
    nothing_else(wall(2, bare=(0,)), lambda: borders("BOTTOM", openings=False), lambda obj: len(picked(obj)) == 5)
    print("OPENINGS_OK")


if __name__ == "__main__":
    run()
