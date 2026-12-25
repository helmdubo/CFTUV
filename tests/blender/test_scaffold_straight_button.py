"""Run in an empty background Blender. Straighten Edges and Clear: the word and the maps change together, or nothing does."""

from cmath import rect
from contextlib import redirect_stdout
import io
from linecache import getline
from math import atan2, cos, degrees, dist, pi, radians, sin
from pathlib import Path
import re
import sys
from types import SimpleNamespace
from unittest import mock
from unittest.mock import patch

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_scaffold_panel as panel  # noqa: E402
import cftuv  # noqa: E402
from cftuv import bevel_faces as bf, bevel_native, scaffold_uv_operator as op, scaffold_word  # noqa: E402
from cftuv.envelope_wall_records import RECORDS  # noqa: E402

NAME = "scaffold_straight"
BUMPS = (0., 0., .1, -.08, .09, -.06, .08, 0., 0.)
TOP = [(k, k + 1) for k in range(8)]


def shell(points, faces, seams=()):
    return points, faces, {frozenset(pair) for pair in seams}


def top_points(y=0., rise=.4, bumps=BUMPS):
    return [(.5 * i, y, 2. + rise * i / 8 + bump) for i, bump in enumerate(bumps)]


def walls(y=0., rise=.4, bumps=BUMPS):
    """Three walls round two corners. The top of the middle one, the vertices 0 to 8, is a wave between the corners."""
    tops = top_points(y, rise, bumps)
    points = [(x, y, z * (3 - j) / 3) for j in range(4) for x, y, z in tops]
    left, right = len(points), len(points) + 4
    points += [(x, y + 1., z * (3 - j) / 3) for x, _, z in (tops[0], tops[-1]) for j in range(4)]
    faces = [(9 * j + i, 9 * j + i + 9, 9 * j + i + 10, 9 * j + i + 1) for j in range(3) for i in range(8)]
    faces += [(left + j, left + j + 1, 9 * j + 9, 9 * j) for j in range(3)]
    faces += [(9 * j + 8, 9 * j + 17, right + j + 1, right + j) for j in range(3)]
    return shell(points, faces, [(9 * j + i, 9 * j + i + 9) for j in range(3) for i in (0, 8)])


INNER = (9, 10)  # between two faces of the middle wall
WALL = range(24)  # the faces of the middle wall
APART = 30, 31  # the faces of the sheet, if it follows the walls


def sheet(place=(8., 0., 0.), top=()):
    """An independent wall of two faces, or of one with these points in its top. The top is the vertices from 2 on."""
    x, y, z = place
    if top:
        points = [(x, y, z), (x + 4., y, z), *((x + a, y, z + b) for a, _, b in top[::-1])]
        return shell(points, [tuple(range(len(points)))])
    points = [(x + a, y, z + b) for b in (0., 2.) for a in (0., 1., 2.)]
    return shell(points, [(0, 1, 4, 3), (1, 2, 5, 4)])


def kinked():
    """A wall with a wavy top under a panel whose level top has a vertex 2 mm off it: the island holds the wave alone."""
    points = [*top_points(rise=.2, bumps=[1.2 * x for x in BUMPS]), (0., 0., 0.), (4., 0., 0.), (4., 0., 4.), (2., 0., 4.002), (0., 0., 4.)]
    return shell(points, [(9, 10, *range(8, -1, -1)), (*range(9), 11, 12, 13)], TOP)


def mesh_of(*shells, name="straight"):
    points, faces, seams = [], [], set()
    for xyz, rings, cut in shells:
        n = len(points)
        points += xyz
        faces += [tuple(i + n for i in ring) for ring in rings]
        seams |= {frozenset(i + n for i in pair) for pair in cut}
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(points, [], faces)
    for edge in mesh.edges:
        edge.use_seam = frozenset(edge.vertices) in seams
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    panel._only(obj)
    return obj


def edges_of(mesh, pairs):
    at = {frozenset(edge.vertices): edge.index for edge in mesh.edges}
    return [at[frozenset(pair)] for pair in pairs]


def pick(pairs):
    """Edit Mode with exactly these edges selected, by their vertices, the last one active."""
    mesh = bpy.context.active_object.data
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    chosen = edges_of(mesh, pairs)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type="EDGE")
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(mesh)
    bm.edges.ensure_lookup_table()
    for i in chosen:
        bm.edges[i].select_set(True)
        bm.select_history.add(bm.edges[i])
    bm.select_flush_mode()
    bmesh.update_edit_mesh(mesh)
    return chosen


def whole():
    """The mesh to the bit, read in Object Mode, and what only Edit Mode knows. The mode stays."""
    obj, edit = bpy.context.active_object, {}
    before = obj.mode
    if before == "EDIT":
        bm = bmesh.from_edit_mesh(obj.data)
        edit = dict(history=[(type(x).__name__, x.index) for x in bm.select_history], face=bm.faces.active and bm.faces.active.index)
        bpy.ops.object.mode_set(mode="OBJECT")
    state = panel._whole(obj.data) | edit
    bpy.ops.object.mode_set(mode=before)
    return state


def same(now, before):
    """The two states are one, else what differs."""
    changed = [key for key in now.keys() | before.keys() if now.get(key) != before.get(key)]
    changed += [key for key in now["attrs"].keys() | before["attrs"].keys() if now["attrs"].get(key) != before["attrs"].get(key)]
    assert not changed, [(key, *(str(state.get(key, state["attrs"].get(key)))[:300] for state in (now, before))) for key in changed]


def press(clear=False, refused=None):
    """The line of the report, or the refusal by its name. Edit Mode stays, and so does the selection."""
    before, seen, build = whole(), [], op._build
    with patch.object(op, "_build", side_effect=lambda *args, **options: seen.append(build(*args, **options)) or seen[0]):
        try:
            assert bpy.ops.hotspotuv.scaffold_straight("EXEC_DEFAULT", True, clear=clear) == {"FINISHED"}
        except RuntimeError as exc:
            assert refused and re.search(refused, str(exc)), exc
            assert f"{'Clear' if clear else 'Straighten'} changed nothing. " in str(exc) and bpy.context.mode == "EDIT_MESH"
            same(whole(), before)
            return str(exc)
    assert refused is None, "the press went through"
    after = whole()
    keep = ".select_vert", ".select_edge", ".select_poly"
    assert bpy.context.mode == "EDIT_MESH" and [after[key] for key in ("history", "face")] == [before[key] for key in ("history", "face")]
    assert [after["attrs"].get(key) for key in keep] == [before["attrs"].get(key) for key in keep]
    return seen[0]


def unwrap(straighten=False):
    bpy.ops.object.mode_set(mode="OBJECT")
    return panel._press(straighten)


def said(mesh):
    """The edges with the word, in Object Mode. None: no word was ever said."""
    assert not mesh.is_editmode
    return [i for i, item in enumerate(mesh.attributes[NAME].data) if item.value] if NAME in mesh.attributes else None


def stored(mesh):
    """The map, its home and the word in Object Mode, to the bit."""
    if mesh.is_editmode:
        bpy.ops.object.mode_set(mode="OBJECT")
    attrs = panel._whole(mesh)["attrs"]
    name = mesh.uv_layers.active.name
    return attrs[name], attrs[panel._home_of(name)]


def places(mesh, vertices, faces):
    """Where these vertices lie in the active map, on these faces."""
    if mesh.is_editmode:
        bpy.ops.object.mode_set(mode="OBJECT")
    uv, at = mesh.uv_layers.active.uv, {}
    for i in faces:
        for k in mesh.polygons[i].loop_indices:
            at.setdefault(mesh.loops[k].vertex_index, set()).add(tuple(uv[k].vector))
    assert all(len(at[v]) == 1 for v in vertices)
    return [min(at[v]) for v in vertices]


def off(row):
    """The largest distance from the chord, as a share of it."""
    (a, b), (c, d) = row[0], row[-1]
    return max(abs((x - a) * (d - b) - (y - b) * (c - a)) for x, y in row) / dist(row[0], row[-1])**2


def slope(row):
    (a, b), (c, d) = row[0], row[-1]
    return degrees(atan2(*sorted((abs(c - a), abs(d - b)))))


STRAIGHT, WAVE = 1e-6, 1e-2  # shares of the chord: two steps of a float32 at the size of these maps, and a tenth of a bump
MODES = (False, True)


def straight_and_back(straighten):
    """The word, the map of either button, U or S after it, and Clear."""
    obj = mesh_of(walls(), sheet())
    mesh = obj.data
    unwrap(straighten)
    plain = stored(mesh)
    assert off(places(mesh, range(9), WALL)) > WAVE and said(mesh) is None
    chosen = pick(TOP)
    text, level = press()
    assert re.search(r"^Scaffold \| \d islands? \| 1 straight line, 5\.71° off the UV axis \| ", text) and level == "WARNING", text
    bpy.ops.object.mode_set(mode="OBJECT")
    row = places(mesh, range(9), WALL)
    assert off(row) < STRAIGHT and abs(slope(row) - 5.71) < 5e-3 and said(mesh) == sorted(chosen)
    assert len(mesh.uv_layers) == 1 and op.inspection_mode(mesh) is straighten  # into the working map, as its button
    line = stored(mesh)
    assert line != plain
    text, _ = unwrap(straighten)
    assert stored(mesh) == line and said(mesh) == sorted(chosen) and " | 1 straight line, 5.71° off the UV axis" in text
    pick(TOP)
    text, _ = press(clear=True)
    bpy.ops.object.mode_set(mode="OBJECT")
    assert "straight line" not in text and stored(mesh) == plain and said(mesh) == []
    # Without a map before it the press makes one, as U does, and Clear in it gives the map of U.
    fresh = mesh_of(walls(), sheet()).data
    pick(TOP)
    press()
    assert off(places(fresh, range(9), WALL)) < STRAIGHT and op.inspection_mode(fresh) is False
    pick(TOP)
    press(clear=True)
    twin = mesh_of(walls(), sheet()).data
    unwrap()
    assert stored(fresh) == stored(twin) and [layer.name for layer in fresh.uv_layers] == ["Scaffold"]


def exactly_the_selected_edges():
    """Not the edges linked to them, not a hidden one. The word of another press stays, and Clear takes only its own."""
    second = [(k + 46, k + 47) for k in range(8)]  # the top of the sheet: two vertices of its foot come before it
    obj = mesh_of(walls(), sheet((8., 0., 0.), top_points(rise=.1)))
    mesh = obj.data
    first, other = pick(TOP), edges_of(mesh, second)
    press()
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) == sorted(first)
    pick(second)
    text, _ = press()
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) == sorted(first + other) and " | 2 straight lines, 5.71° off the UV axis" in text and "LINE_CORNER" not in text
    assert off(places(mesh, range(46, 55), (30,))) < STRAIGHT and off(places(mesh, range(9), WALL)) < STRAIGHT
    pick(second)
    text, _ = press(clear=True)
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) == sorted(first) and " | 1 straight line, 5.71° off the UV axis" in text
    assert off(places(mesh, range(46, 55), (30,))) > WAVE
    # Pressed right after the clicks: the mesh itself still has the selection from before Edit Mode.
    pick(second)
    bpy.ops.object.mode_set(mode="OBJECT")
    chosen = pick(TOP[2:5])
    assert {e.index for e in mesh.edges if e.select} == {*other}
    assert bpy.ops.hotspotuv.scaffold_straight("EXEC_DEFAULT", False, clear=True) == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) == sorted({*first} - {*chosen})
    # Clear where nobody said anything takes nothing off, and so it presses nothing. Of a selection it takes the called edges.
    pick(second)
    with patch.object(op, "_build", side_effect=AssertionError("a press")):
        press(clear=True, refused="LINE_NO_WORD no selected edge is called straight")
    pick(second + TOP[:2])
    with patch.object(op, "_build", side_effect=ValueError("ASKED")) as build:
        press(clear=True, refused="ASKED")
    assert build.call_args.kwargs["word"] == {f"e{i}": False for i in first[:2]}
    press(clear=True)
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) == sorted({*first[2:]} - {*chosen})
    mesh = mesh_of(walls()).data
    pick(TOP)
    press(clear=True, refused="LINE_NO_WORD no selected edge is called straight")
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) is None and not mesh.uv_layers
    # A hidden edge that is still flagged as selected: Edit Mode drops the flag, and the word does not see it.
    mesh = mesh_of(walls(), shell([(0., 5., 0.), (1., 5., 0.)], [])).data
    mesh.edges.add(1)
    mesh.edges[-1].vertices = 38 + 6, 39 + 6
    assert {*mesh.edges[-1].vertices} == {44, 45} and mesh.edges[-1].is_loose
    chosen = pick(TOP)
    bpy.ops.object.mode_set(mode="OBJECT")
    mesh.edges[-1].select = mesh.edges[-1].hide = True
    bpy.ops.object.mode_set(mode="EDIT")
    press()
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) == sorted(chosen)


def clear_after_an_edit():
    """The mesh does not have an edit of Edit Mode yet, and its edges have other numbers there. Clear means the edges on the screen."""
    clear = lambda: bpy.ops.hotspotuv.scaffold_straight("EXEC_DEFAULT", False, clear=True)
    mesh = mesh_of(walls(), sheet()).data
    pick(TOP)
    press()
    bpy.ops.mesh.select_all(action="SELECT")
    assert bpy.ops.mesh.subdivide() == {"FINISHED"}
    bpy.ops.mesh.select_all(action="SELECT")
    bm = bmesh.from_edit_mesh(mesh)
    assert sum(edge[bm.edges.layers.bool[NAME]] for edge in bm.edges) == 2 * len(TOP) and len(mesh.edges) < len(bm.edges)
    assert clear() == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")
    assert said(mesh) == []
    # A face of another column goes, and with it an edge before the called one.
    for called in MODES:
        mesh = mesh_of(walls(), sheet()).data
        edge, = edges_of(mesh, [TOP[6]])
        mesh.attributes.new(NAME, "BOOLEAN", "EDGE").data[edge].value = True
        pick([])
        bm = bmesh.from_edit_mesh(mesh)
        bmesh.ops.delete(bm, geom=[face for face in bm.faces if {*TOP[1]} <= {v.index for v in face.verts}], context="FACES")
        word, = [e for e in bm.edges if e[bm.edges.layers.bool[NAME]]]
        assert [*bm.edges].index(word) != edge
        bpy.ops.mesh.select_all(action="SELECT")
        word.select_set(called)
        try:
            assert clear() == {"FINISHED"} and called
        except RuntimeError as exc:
            assert not called and "LINE_NO_WORD no selected edge is called straight" in str(exc), exc
        bpy.ops.object.mode_set(mode="OBJECT")
        assert len(said(mesh)) == (not called)


def the_active_attribute_stays():
    """Edit Mode counts the attributes in another way, and the word comes among them."""
    mine = [("points", "FLOAT", "POINT"), ("edges", "INT", "EDGE"), ("faces", "BOOLEAN", "FACE"), ("corners", "FLOAT_COLOR", "CORNER"), ("late", "FLOAT", "POINT")]
    for name, _, _ in mine:
        mesh = mesh_of(walls(), sheet()).data  # without the word: the first press brings it
        for row in mine:
            mesh.attributes.new(*row)
        for pairs, clear, refused in ((TOP, False, None), ([INNER], False, "LINE_INNER_EDGE"), (TOP, True, None)):
            pick(pairs)
            bpy.ops.object.mode_set(mode="OBJECT")
            mesh.attributes.active = mesh.attributes[name]
            bpy.ops.object.mode_set(mode="EDIT")
            press(clear, refused)
            bpy.ops.object.mode_set(mode="OBJECT")
            assert mesh.attributes.active.name == name, (name, mesh.attributes.active.name, clear, refused)


def moved_islands_stay(straighten):
    """Both islands lie where the user laid them, turned and halved. The one without the line keeps every bit."""
    mesh = mesh_of(walls(), sheet()).data
    unwrap(straighten)
    uv = mesh.uv_layers.active.uv
    for item in uv:
        u, v = item.vector
        item.vector = 5. - v / 2, 7. + u / 2
    foot, corners = range(27, 36), (0, 8)
    before = {key: places(mesh, *key) for key in ((tuple(foot), WALL), (corners, WALL), (tuple(range(44, 50)), APART))}
    pick(TOP)
    text, _ = press()
    assert "scale ×" not in text and off(places(mesh, range(9), WALL)) < STRAIGHT
    for (vertices, faces), row in before.items():
        now = places(mesh, vertices, faces)
        assert now == row if faces is APART else max(map(dist, now, row)) < 1e-5, (vertices, now, row)
    assert len(mesh.uv_layers) == 1


def rounds_leave_the_quilt(straighten):
    """Most corners of a wall in many rows go with its top. Straighten and Clear, again and again: the foot stays."""
    for angle, noise in ((None, 0.), (90, 0.), (30, 1e-6)):
        points = [(i / 4, 0., j / 6 * (2. + .3 * sin(pi * i / 16))) for i in range(17) for j in range(7)]
        faces = [(7 * i + j, 7 * i + j + 7, 7 * i + j + 8, 7 * i + j + 1) for i in range(16) for j in range(6)]
        mesh, top = mesh_of(shell(points, faces)).data, [(7 * i + 6, 7 * i + 13) for i in range(16)]
        unwrap(straighten)
        for item in mesh.uv_layers.active.uv if angle else ():
            (u, v), (c, s) = item.vector, (0., 1.) if angle == 90 else (cos(pi / 6), sin(pi / 6))
            item.vector = c * u - s * v + 3., s * u + c * v + 1.
        before = places(mesh, range(0, 119, 7), range(96))
        for _ in range(5):
            for clear in MODES:
                pick(top)
                press(clear)
                bpy.ops.object.mode_set(mode="OBJECT")
                now = places(mesh, range(0, 119, 7), range(96))
                assert max(map(dist, now, before)) <= noise, (angle, clear, max(map(dist, now, before)))
                assert (off(places(mesh, range(6, 119, 7), range(96))) < STRAIGHT) is not clear


def the_seam_of_a_line_goes(straighten):
    """The line lay on the seam between a wall and the course above. Without the seam it is inside the patch, and its corners go
    back. They vote, so the quilt may move, but once: no later press moves it on."""
    points = [(i / 4, 0., z) for i in range(17) for top in (2. + .3 * sin(pi * i / 16),) for z in (*(top * j / 6 for j in range(7)), 3.)]
    faces = [(8 * i + j, 8 * i + j + 8, 8 * i + j + 9, 8 * i + j + 1) for i in range(16) for j in range(7)]
    top = [(8 * i + 6, 8 * i + 14) for i in range(16)]
    mesh = mesh_of(shell(points, faces, top)).data
    unwrap(straighten)
    for item in mesh.uv_layers.active.uv:
        item.vector = 3. - item.vector.y, 1. + item.vector.x
    pick(top)
    press()
    bpy.ops.object.mode_set(mode="OBJECT")
    line, foot = (lambda row=row: places(mesh, row, range(112)) for row in (range(6, 136, 8), range(0, 136, 8)))
    before = foot()
    assert off(line()) < STRAIGHT
    for edge in edges_of(mesh, top):
        mesh.edges[edge].use_seam = False
    text, _ = unwrap(straighten)
    after = foot()
    assert "LINE_INNER_EDGE" in text and off(line()) > WAVE and max(map(dist, after, before)) < .02, (text, max(map(dist, after, before)))
    for other in (straighten, not straighten, straighten):
        unwrap(other)
        assert foot() == after, max(map(dist, foot(), after))


def undone(straighten, first):
    """Ctrl+Z takes back the map, its home, the recorded mode and the word together, and redo gives them. first: the press
    makes the first map of the mesh."""
    name = mesh_of(walls(), sheet()).name
    bpy.ops.ed.undo_push(message="Mesh")
    if not first:
        assert bpy.ops.hotspotuv.unwrap_scaffold("EXEC_DEFAULT", True, straighten_strips=straighten) == {"FINISHED"}
    pick(TOP)
    bpy.ops.ed.undo_push(message="Selected")
    before = whole()
    press()
    after = whole()
    assert NAME in after["attrs"] and NAME not in before["attrs"] and (before["props"] != after["props"]) is first
    assert bpy.ops.ed.undo() == {"FINISHED"} and bpy.context.mode == "EDIT_MESH" and bpy.context.active_object.name == name
    same(whole(), before)
    assert bpy.ops.ed.redo() == {"FINISHED"} and whole() == after
    # The same for Clear.
    press(clear=True)
    cleared = whole()
    assert cleared != after and bpy.ops.ed.undo() == {"FINISHED"} and whole() == after
    bpy.ops.object.mode_set(mode="OBJECT")


RIM = [(k, (k + 1) % 12) for k in range(12)]


def disc():
    """A lone round lid, on edge: its rim is one ring without a corner."""
    from math import cos, pi, sin
    return shell([(20. + cos(pi * k / 6), 0., 1. + sin(pi * k / 6)) for k in range(12)], [tuple(range(12))])


def refusals(straighten, worked):
    """Each has a name, and leaves the mesh to the bit as it was. worked: with a working map and an old word elsewhere."""
    def started(*shells, old=((44, 45), (45, 46))):
        mesh = mesh_of(*shells).data
        if worked:
            pick(old)
            press()
            unwrap(straighten)
        return mesh

    few = lambda mesh, pairs: ", ".join(f"e{i}" for i in edges_of(mesh, pairs))
    mesh = started(walls(), sheet())
    inner = few(mesh, [INNER])
    for pairs in ([INNER], [*TOP, INNER], [INNER, *TOP]):
        pick(pairs)
        text = press(refused="LINE_INNER_EDGE")
        assert text.rstrip().endswith(f"changed nothing. LINE_INNER_EDGE {inner}: not on the border of a patch"), text
    pick([])
    for clear in (False, True):
        press(clear, refused="LINE_NO_EDGES select edges of one mesh, and no other mesh object")
    pick([*TOP, (44, 45)])
    bpy.ops.object.mode_set(mode="OBJECT")
    while len(mesh.uv_layers) < 8:
        mesh.uv_layers.new(name="Extra", do_init=False)
    bpy.ops.object.mode_set(mode="EDIT")
    for clear in (False, True):
        press(clear, refused="LINE_NO_WORD no selected edge is called straight" if clear and not worked else "SCAFFOLD_UV_NO_FREE_MAP")

    mesh = started(walls(), disc(), sheet(), old=((56, 57), (57, 58)))
    rim = [(a + 44, b + 44) for a, b in RIM]
    pick(rim)
    assert "LINE_CLOSED" in press(refused="a ring has no two ends")
    pick(rim[:6])
    press(refused=r"LINE_END_FREE (e\d+, ){4}e\d+ \+1 more: an end has no fixed place")

    # The island cannot hold the line: with a map it would fall back to its wave, without one it is broken.
    mesh = started(kinked(), sheet(), old=((14, 15), (15, 16)))
    pick(TOP)
    press(refused=rf"LINE_NOT_STRAIGHT {'RETAINED' if worked else 'BROKEN'} SOURCE_CONTACT_MOVED (e\d+, )+e\d+ \+3 more: the island cannot hold it"
          + r"; it keeps its previous UVs" * worked + r"( \||$)")

    for domain, kind in (("POINT", "FLOAT"), ("EDGE", "INT"), ("CORNER", "BOOLEAN"), ("FACE", "BOOLEAN"), ("CORNER", "FLOAT_VECTOR"),
                         ("POINT", "FLOAT_COLOR"), ("EDGE", "STRING")):
        mesh = mesh_of(walls(), sheet()).data
        if worked:
            unwrap(straighten)
        data = mesh.attributes.new(NAME, kind, domain).data
        for i, item in enumerate(data if kind in ("FLOAT", "INT", "BOOLEAN") else ()):
            item.value = i % 2
        pick([tuple(edge.vertices) for edge in mesh.edges])  # more edges than the mesh has vertices or faces
        for clear in (False, True):
            press(clear, refused=f"LINE_ATTRIBUTE_TAKEN {NAME} is {kind} on {domain}, ")

    # A vertex group takes the name from every attribute.
    obj = mesh_of(walls(), sheet())
    if worked:
        unwrap(straighten)
    obj.vertex_groups.new(name=NAME)
    pick(TOP)
    press(refused=f"WORD_NAME_TAKEN {NAME} is a vertex group. Rename the group")
    press(clear=True, refused="LINE_NO_WORD")

    # A hidden face cannot be laid out: the core says so.
    mesh = started(walls(), sheet())
    mesh.polygons[APART[0]].hide = True
    pick(TOP)
    press(refused="1 solved faces are hidden")


def one_mesh_at_a_time():
    """Several users of the mesh, several meshes in Edit Mode, and one more mesh selected beside it, which the return to Edit
    Mode would take along: each is refused, and nobody changes the mode. A selected light does no harm."""
    obj = mesh_of(walls())
    twin = bpy.data.objects.new("twin", obj.data)
    bpy.context.scene.collection.objects.link(twin)
    pick(TOP)
    press(refused="SCAFFOLD_UV_SHARED_DATA")
    bpy.ops.object.mode_set(mode="OBJECT")
    other = mesh_of(walls(3.), name="other")
    obj.data = obj.data.copy()
    panel._only(obj)
    pick(TOP)
    other.select_set(True)
    for modes in (["EDIT", "OBJECT"], ["EDIT", "EDIT"]):
        assert [o.mode for o in (obj, other)] == modes
        try:
            bpy.ops.hotspotuv.scaffold_straight()
        except RuntimeError as exc:
            assert "LINE_NO_EDGES select edges of one mesh, and no other mesh object" in str(exc)
        else:
            raise AssertionError(modes)
        assert [(o.mode, o.select_get()) for o in (obj, other)] == [(mode, True) for mode in modes]
        bpy.ops.object.mode_set(mode="OBJECT")
        assert [len(o.data.uv_layers) for o in (obj, other)] == [0, 0]
        bpy.ops.object.mode_set(mode="EDIT")  # Blender takes both along
    bpy.ops.object.mode_set(mode="OBJECT")
    light = bpy.data.objects.new("light", bpy.data.lights.new("light", "POINT"))
    bpy.context.scene.collection.objects.link(light)
    panel._only(obj)
    pick(TOP)
    light.select_set(True)
    press()
    assert light.select_get() and light.mode == "OBJECT" and other.mode == "OBJECT"
    bpy.ops.object.mode_set(mode="OBJECT")


def status():
    """What a level artist reads: how many lines, how they lie, and by name what they cost."""
    side = [(0, 9), (9, 18), (18, 27)]
    # The top and the side of a lone sheet, one word: two lines, and the corner between them stays.
    tops = [(k + 2, k + 3) for k in range(8)]
    mesh = mesh_of(sheet(top=top_points())).data
    pick([*tops, (10, 0)])
    text, level = press()
    assert " | 2 straight lines, 5.71° off the UV axis | LINE_CORNER v10: two lines meet" in text and level == "WARNING", text
    foot, corner, end = places(mesh, (0, 10, 2), (0,))
    assert corner[0] == foot[0] and abs(dist(foot, corner) / dist(corner, end) - 2. / dist((0., 2.), (4., 2.4))) < 1e-3, (foot, corner, end)
    assert "LINE_CORNER" not in unwrap()[0]  # it was the question of that press
    # The seam between two walls and the top: the seam is no part of the line.
    mesh = mesh_of(walls()).data
    pick([*TOP, *side])
    assert "LINE_CORNER v0: two lines meet" in press()[0]
    # A gable: its top is a corner of the wall and ends both lines, and either line goes over the smaller turn at its foot.
    mesh = mesh_of(walls(bumps=(0., 0., 0., 0., .5, 0., 0., 0., 0.))).data
    pick(TOP)
    text = press()[0]
    assert re.search(r" \| 2 straight lines, 19\.29° off the UV axis \| Straight over (v3, v5|v5, v3): a turn as large as a corner "
                     r"\| LINE_CORNER v4: two lines meet \| ", text), text
    # A wall 75 mm wide beside the line whose top rises by 2.6 mm: the line holds the end that its repair would move.
    points = [*top_points(rise=0.), (0., 0., 0.), (4., 0., 0.), (4., .075, 0.), (4., .075, 2.0026), (4.05, .0375, 2.0526)]
    from math import cos, pi, sin
    first = len(points)
    for i in range(1, 7):
        points += [(-1.2 * sin(pi * i / 12), 1.2 - 1.2 * cos(pi * i / 12), z) for z in (0., 2.)]
    curve = [(9, 0), *((first + 2 * i, first + 2 * i + 1) for i in range(6))]
    faces = [(9, 10, *range(8, -1, -1)), (10, 11, 12, 8), (8, 12, 13), *((c, a, b, d) for (a, b), (c, d) in zip(curve, curve[1:]))]
    mesh = mesh_of(shell(points, faces, [(10, 8), (8, 12), (9, 0)])).data
    assert "LINE_" not in unwrap()[0]
    assert slope(places(mesh, (0, 8), (0,))) < 1e-4
    pick(TOP)
    text, level = press()
    assert " | 1 straight line, 0.01° off the UV axis | LINE_REPAIR_LOST f1, f2: straight, but slopes lost their repair" in text, text
    # Under U an old word with no line left only has its name, and stays on the mesh.
    mesh = mesh_of(walls(), sheet()).data
    chosen = pick(TOP)
    press()
    bpy.ops.object.mode_set(mode="OBJECT")
    word = mesh.attributes[NAME].data
    lone, = edges_of(mesh, [INNER])
    for i in chosen:
        word[i].value = False
    word[lone].value = True
    for straighten in MODES:
        text, level = panel._press(straighten)
        assert f" | LINE_INNER_EDGE e{lone}: not on the border of a patch" in text and level == "WARNING" and "straight line" not in text
        assert said(mesh) == [lone]


def an_edge_without_length():
    """Nobody sees it, so no refusal may rest on it."""
    points, *rest = walls()
    points[7] = points[8]
    mesh = mesh_of((points, *rest)).data
    unwrap()
    nothing, = edges_of(mesh, [(7, 8)])
    pick(TOP)
    text, _ = press()
    assert f"e{nothing}" not in text and " | 1 straight line, " in text and "LINE_" not in text, text
    assert off(places(mesh, range(9), range(8))) < STRAIGHT
    pick([(7, 8)])
    press(refused="LINE_NO_EDGES the selected edges have no length")
    press(clear=True)
    bpy.ops.object.mode_set(mode="OBJECT")
    assert nothing not in said(mesh) and len(said(mesh)) == 7
    # In the middle of the side it parts the word into two lines, and their corner is named by the first of its two vertices.
    points[7], points[4] = walls()[0][7], points[5]
    mesh_of((points, *rest))
    unwrap()
    pick(TOP)
    text, _ = press()
    assert " | 2 straight lines, " in text and " | LINE_CORNER v4: two lines meet" in text, text


def a_line_that_stands_with_a_name(straighten):
    """The button lays it and says the name, U and S after it say it too, and Clear gives the map from before."""
    rows, arc = 4, [pi * c / 72 for c in range(25)]
    wave = [.12 * sin(4.4 * pi * c / 24) if 0 < c < 24 else 0. for c in range(25)]
    cone = [((4. - .1 * z) * sin(t), (4. - .1 * z) * cos(t), z) for t, bump in zip(arc, wave) for r in range(rows + 1) for z in ((2.5 + bump) * r / rows,)]
    quads = [(5 * c + r, 5 * c + r + 5, 5 * c + r + 6, 5 * c + r + 1) for c in range(24) for r in range(rows)]
    # One vertex inside, higher than the top over it: the line comes down on it.
    low = [(x, 0., z) for x, z in ((0., 0.), (0., .75), (0., 1.5), (.5, 0.), (.29, 1.18), (.5, 1.08), (1., 0.), (1., .75), (1., 1.5))]
    fans = [(0, 3, 1), (3, 4, 1), (1, 4, 2), (4, 5, 2), (3, 6, 4), (6, 7, 4), (4, 7, 5), (7, 8, 5)]
    for points, faces, top, name, says in ((cone, quads, range(4, 125, 5), "LINE_BY_LENGTH", "the columns at it may lean"),
                                           (low, fans, (2, 5, 8), "LINE_FILL_KEPT", "the rows inside may bend")):
        mesh = mesh_of(shell(points, faces)).data
        unwrap(straighten)
        plain, pairs = stored(mesh), [*zip(top, top[1:])]
        chosen = pick(pairs)
        for text, level in (press(), unwrap(straighten)):
            assert re.search(rf" \| {name} e\d+[^|]*: straight, but {says}", text) and " | 1 straight line, " in text and level == "WARNING", text
        assert off(places(mesh, top, range(len(faces)))) < STRAIGHT and said(mesh) == sorted(chosen)
        pick(pairs)
        text, _ = press(clear=True)
        assert "LINE_" not in text and stored(mesh) == plain


def bevels_read_from_seams():
    """The same press when the native analysis answers, and its roles are reviewed on the source of the press."""
    empty = frozenset()
    roles = bevel_native.WholeMeshRoles(bf.BevelSplitV1(empty, empty, empty, bf.BEVEL_SELECT_GEOMETRIC), empty, empty, empty,
                                        bf.BEVEL_SELECT_GEOMETRIC, {})
    with patch.object(bevel_native, "whole_mesh_roles", return_value=roles) as query:
        mesh = mesh_of(walls(), sheet()).data
        chosen = pick(TOP)
        text, level = press()
        assert query.called and text.endswith(" | 1 straight line, 5.71° off the UV axis | " + text.split(" | ")[-1]), text
        assert off(places(mesh, range(9), WALL)) < STRAIGHT and said(mesh) == sorted(chosen)
        line = stored(mesh)
        unwrap()
        assert stored(mesh) == line
        pick([INNER])
        press(refused="LINE_INNER_EDGE")
        bpy.ops.object.mode_set(mode="OBJECT")


def no_step_leaves_half_a_press():
    """An error, or an interrupt, at every line of the press leaves the mesh to the bit, the word and Edit Mode as they were."""
    def first():
        mesh_of(walls(), sheet())

    def again():  # a working map moved by hand, a word that changes and one that stays, and a grown mesh
        mesh = mesh_of(walls(), sheet()).data
        pick([(44, 45), (45, 46), *TOP])
        press()
        unwrap(True)
        mesh.vertices[46].co.x += 1.

    def attempt(stop, error, clear):
        """Raise at this line, counted in the order in which the press first comes to them."""
        lines, over, files = {}, [], (op.__file__, scaffold_word.__file__)

        def step(frame, event, _):
            key = frame.f_code.co_name, frame.f_lineno
            if event == "return" and frame.f_code is op._build.__code__:
                over.append(True)
            # A bare `try:` does nothing, and Python leaves an inner one out of the outer block: only a trace can raise there.
            elif event == "line" and not over and key not in lines and key[0] != "poll" and (
                    getline(frame.f_code.co_filename, frame.f_lineno).strip() != "try:"):
                lines[key] = None
                if len(lines) == stop:
                    raise error
            return step

        sys.settrace(lambda frame, event, arg: step if frame.f_code.co_filename in files else None)
        try:
            with redirect_stdout(io.StringIO()):
                assert bpy.ops.hotspotuv.scaffold_straight(clear=clear) == {"FINISHED"}
        except RuntimeError as exc:
            assert stop and "STOPPED" in str(exc), exc
        else:
            assert stop is None, [*lines][stop - 1]
        finally:
            sys.settrace(None)
        return [*lines]

    for start, clear in ((first, False), (again, False), (again, True)):
        start()
        pick(TOP if clear else [*TOP, (47, 48), (48, 49)])
        before = whole()
        lines = attempt(None, None, clear)
        assert whole()["attrs"] != before["attrs"] and {name for name, _ in lines} >= {"execute", "press_word", "_build", "_unwrap", "_lines", "_placed"}
        start()
        pick(TOP if clear else [*TOP, (47, 48), (48, 49)])
        assert whole() == before
        for stop in range(1, len(lines) + 1):
            attempt(stop, (KeyboardInterrupt if stop % 2 else RuntimeError)("STOPPED"), clear)
            assert bpy.context.mode == "EDIT_MESH", lines[stop - 1]
            same(whole(), before)
        # And inside: in Edit Mode while Blender lays the islands out, while the lines are read, and at the return to its mode.
        core = sys.modules[op.bridge._scaffold().stage.__module__]
        for owner, name in ((core, "_rescale_loose_charts"), (core, "standing_lines"), (core, "_measure_charts"), (op, "_quality_warnings"),
                            (op, "_show")):
            for error in (KeyboardInterrupt("STOPPED"), ValueError("STOPPED")):
                calls = []

                def fail(*args, real=getattr(owner, name), **options):
                    calls.append(name)
                    if len(calls) == 1:
                        raise error
                    return real(*args, **options)

                with patch.object(owner, name, side_effect=fail), redirect_stdout(io.StringIO()):
                    try:
                        bpy.ops.hotspotuv.scaffold_straight(clear=clear)
                    except RuntimeError as exc:
                        assert "STOPPED" in str(exc), exc
                    else:
                        raise AssertionError(name)
                assert calls and whole() == before and bpy.context.mode == "EDIT_MESH", name
        attempt(None, None, clear)
        assert whole() != before
        print(f"NO_HALF_WORD_OK {start.__name__} clear={clear} {len(lines)} steps", flush=True)


def ring():
    """Four walls round a room of 4 by 3 metres, eight columns each and a seam at every corner. The first top is a wave."""
    corners, points = [(0., 0.), (4., 0.), (4., 3.), (0., 3.)], []
    for k, (x, y) in enumerate(corners):
        u, v = corners[(k + 1) % 4]
        for i in range(8):
            top = 2. + (BUMPS[i] if k == 0 else 0.)
            points += [(x + (u - x) * i / 8, y + (v - y) * i / 8, top * j / 3) for j in range(4)]
    faces = [(4 * i + j, (4 * i + 4) % 128 + j, (4 * i + 4) % 128 + j + 1, 4 * i + j + 1) for i in range(32) for j in range(3)]
    return shell(points, faces, [(32 * k + j, 32 * k + j + 1) for k in range(4) for j in range(3)])


RING_TOP = [(4 * i + 3, 4 * i + 7) for i in range(8)]


def the_cut_of_a_wall(straighten):
    """The record of a wall cut goes with the map of the press and comes back with it. The cut can be moved after either button,
    and the line of the word is straight in the map that Move writes."""
    mesh = mesh_of(ring()).data
    tops, first = [4 * i + 3 for i in range(9)], range(24)

    def move(corner):
        pick([(32 * corner + 1, 32 * corner + 2)])
        assert bpy.ops.hotspotuv.move_wall_cut("EXEC_DEFAULT", True, confirmed=True) == {"FINISHED"}
        return off(places(mesh, tops, first))

    unwrap(straighten)
    assert move(2) > WAVE
    old = mesh[RECORDS]
    pick(RING_TOP)
    bpy.ops.ed.undo_push(message="Selected")
    before = whole()
    with patch.object(op, "follow_unwrap", side_effect=RuntimeError("STOPPED")) as last:
        press(refused="STOPPED")
        assert last.called
    press()
    after = whole()
    assert after["props"][RECORDS] != old == before["props"][RECORDS]
    assert bpy.ops.ed.undo() == {"FINISHED"} and whole() == before
    assert bpy.ops.ed.redo() == {"FINISHED"} and whole() == after
    mesh = bpy.context.active_object.data
    for corner in (3, 2):
        assert move(corner) < STRAIGHT and len(said(mesh)) == 8
        foot, *rows = [places(mesh, range(j, 36, 4), first) for j in range(4)]
        assert all(over < 1e-4 for row in rows for over in off_columns(foot, row))
    pick(RING_TOP)
    press(clear=True)
    assert move(3) > WAVE and said(mesh) == []


def off_columns(foot, row):
    """How far every vertex of a row is from the column over its foot, as a share of the way between the ends of the foot."""
    (x, y), (u, v) = foot[0], foot[-1]
    return [abs((c - a) * (u - x) + (d - b) * (v - y)) / dist((x, y), (u, v)) ** 2 for (a, b), (c, d) in zip(foot, row)]


def booth(first, top):
    """A room of 1 by 1 metre: this wall from the corner 0 0 to the corner 1 0, whose points 0 to 5 are its two sides from the
    foot up, and three plain ones. top: the inner vertices of its top. Returns the shell, the vertices of the top and its faces."""
    points, faces = first
    points = [*points, *((x, 1., z) for x in (1., 0.) for z in (0., .75, 1.5))]
    a, b, (c, d) = (0, 1, 2), (3, 4, 5), [[len(points) - k + j for j in range(3)] for k in (6, 3)]
    plain = [(p[j], q[j], q[j + 1], p[j + 1]) for p, q in ((b, c), (c, d), (d, a)) for j in range(2)]
    return shell(points, faces + plain, [(p[j], p[j + 1]) for p in (a, b, c, d) for j in range(2)]), [2, *top, 5], range(len(faces))


SIDES = [(x, 0., z) for x in (0., 1.) for z in (0., .75, 1.5)]
# A top that climbs and goes back a little on the way; and one vertex inside that is higher than the top over it, on which the line comes down.
STEPS = [sum(rect(.2, radians(way)) for way in (0, 32, 64, 95, 64, 32)[:k]) for k in range(1, 7)]
BACK = booth(([*SIDES[:5], (1., 0., 2.3), *((step.real, 0., 1.5 + step.imag) for step in STEPS), *((k / 7, 0., 0.) for k in range(1, 7))],
              [(0, 12, 6, 2, 1), *((k + 12, k + 13, k + 7, k + 6) for k in range(5)), (17, 3, 4, 5, 11)]), range(6, 12))
LOW = booth(([*SIDES, (.5, 0., 0.), (.29, 0., 1.18), (.5, 0., 1.08)],
             [(0, 6, 1), (6, 7, 1), (1, 7, 2), (7, 8, 2), (6, 3, 7), (3, 4, 7), (7, 4, 8), (4, 5, 8)]), (8,))


def blade():
    """Two walls on one wavy top edge, never sewn: one goes down to the floor, the low one behind it folds over a straight top."""
    points = [(float(i), y, top if z is None else z) for y, z in ((0., None), (0., 0.), (.3, 1.5)) for i, top in enumerate((2., 2.6, 1.6, 2.))]
    faces = [(i + 4, i + 5, i + 1, i) for i in range(3)] + [(i, i + 1, i + 9, i + 8) for i in range(3)]
    return shell(points, faces, TOP[:3])


def a_neighbour_that_keeps_its_map(straighten):
    """The line is straight on one side of the seam, and the quilt behind it cannot be solved: it keeps every bit it had. The
    report names a face of it, and of a seam that the user had sewn by hand every edge that opens."""
    for sewn in (False, True):
        mesh = mesh_of(blade()).data
        unwrap(straighten)
        front, uv = dict(zip(range(4), places(mesh, range(4), range(3)))), mesh.uv_layers.active.uv
        for i in [i for f in range(3, 6) for i in mesh.polygons[f].loop_indices] if sewn else ():
            v = mesh.loops[i].vertex_index
            uv[i].vector = front[v] if v in front else (front[v - 8][0], .9)
        behind = places(mesh, [*range(4), *range(8, 12)], range(3, 6))
        assert sewn == (behind[:4] == [*front.values()])
        pick(TOP[:3])
        text, level = press()
        assert places(mesh, [*range(4), *range(8, 12)], range(3, 6)) == behind
        row = places(mesh, range(4), range(3))
        assert off(row) < STRAIGHT and [a == b for a, b in zip(row, front.values())] == [True, False, False, True]
        named = ", ".join(f"e{i}" for i in sorted(edges_of(mesh, TOP[:3])))
        assert level == "WARNING" and " | RETAINED_PREVIOUS_UV Scaffold ['island:1/f3']" in text, text
        assert f" | LINE_NOT_STRAIGHT RETAINED STORED_QUALITY on one side {named}: the island cannot hold it; it keeps its previous UVs | " in text, text


def a_neighbour_that_breaks_refuses_the_press(straighten):
    """Without a map to fall back to, the quilt behind the line would be written broken: nothing is written. After the other
    button the press goes through. A map that the button did not make, and that is no good for this quilt, is no help."""
    torn, advice = r"changed nothing\. BROKEN island:1/f3 QUILT_INVALID_UV: \d+ flipped, \d+ collapsed, \d+ overlapping face pairs", " | Unwrap first, then Straighten"
    for artist in MODES:
        mesh = mesh_of(blade()).data
        if artist:
            mesh.uv_layers.new(name="Artist")
            for item in mesh.uv_layers.active.uv:
                item.vector = (0., 0.)
        pick(TOP[:3])
        assert press(refused=torn).rstrip().endswith(advice)
        bpy.ops.object.mode_set(mode="OBJECT")
        assert [layer.name for layer in mesh.uv_layers] == ["Artist"] * artist and said(mesh) is None
        unwrap(straighten)
        roof = places(mesh, [*range(4), *range(8, 12)], range(3, 6))
        chosen = pick(TOP[:3])
        text, level = press()
        assert level == "WARNING" and " | RETAINED_PREVIOUS_UV Scaffold ['island:1/f3']" in text and "BROKEN" not in text, text
        assert places(mesh, [*range(4), *range(8, 12)], range(3, 6)) == roof and said(mesh) == sorted(chosen)
        assert off(places(mesh, range(4), range(3))) < STRAIGHT
        pick(TOP[:3])
        text, _ = press(clear=True)
        assert "straight line" not in text and "BROKEN" not in text and off(places(mesh, range(4), range(3))) > WAVE and said(mesh) == []
        text, _ = unwrap(straighten)
        assert "straight line" not in text and "BROKEN" not in text and off(places(mesh, range(4), range(3))) > WAVE

    # An old word on a new mesh: the button of the unwrap goes on, and reports. Straighten on it stays refused, without the advice.
    mesh = mesh_of(blade()).data
    word = mesh.attributes.new(NAME, "BOOLEAN", "EDGE").data
    for i in edges_of(mesh, TOP[:3]):
        word[i].value = True
    text, level = unwrap(straighten)
    assert level == "WARNING" and " | BROKEN island:1/f3 QUILT_INVALID_UV: " in text and " | 1 straight line, " in text and advice not in text, text
    pick(TOP[:3])
    assert advice not in press(refused=torn)


def tube():
    """Eight strips of one quad round a pipe. Two pairs of them are curved walls, that only the unrolled strip holds together."""
    points = [(cos(k * pi / 4), sin(k * pi / 4), z) for k in range(8) for z in (0., {2: 3.3, 3: 2.8}.get(k, 3.))]
    faces = [(2 * k, (2 * k + 2) % 16, (2 * k + 3) % 16, 2 * k + 1) for k in range(8)]
    return shell(points, faces, [(2 * k, 2 * k + 1) for k in (0, 1, 4, 5)])


def the_move_names_every_line_that_it_did_not_lay():
    def move(cut, tops, first, word):
        bpy.ops.object.mode_set(mode="OBJECT")
        mesh = bpy.context.active_object.data
        if NAME not in mesh.attributes:
            mesh.attributes.new(NAME, "BOOLEAN", "EDGE")
        for i in edges_of(mesh, word):
            mesh.attributes[NAME].data[i].value = True
        pick([cut])
        assert bpy.ops.hotspotuv.move_wall_cut("EXEC_DEFAULT", True, confirmed=True) == {"FINISHED"}
        return bpy.context.scene.hotspotuv_decal_mesh.status, off(places(mesh, tops, first))

    mesh_of(ring())
    unwrap()
    tops = [4 * i + 3 for i in range(9)]
    half = [(4 * i + 3, 4 * i + 7) for i in range(8, 12)]  # of the flat top of the second wall
    status, wave = move((65, 66), tops, range(24), half)
    assert wave > WAVE and " LINE_PARTIAL_RUN e" in status and "straight line" not in status, status
    mesh = bpy.context.active_object.data
    before = stored(mesh)
    with patch.object(op, "_lines", side_effect=RuntimeError("STOPPED")):  # what is said is a part of the move: without it the map goes back
        try:
            move((97, 98), tops, range(24), RING_TOP)
            raise AssertionError("the move went through")
        except RuntimeError as exc:
            assert "STOPPED" in str(exc)
    bpy.ops.object.mode_set(mode="OBJECT")
    assert stored(mesh) == before
    status, wave = move((97, 98), tops, range(24), RING_TOP)
    assert wave < STRAIGHT and " | 1 straight line, 0.00\N{DEGREE SIGN} off the UV axis" in status and " LINE_PARTIAL_RUN e" in status, status
    for (room, tops, first), name, says in ((BACK, "LINE_BY_LENGTH", "the columns at it may lean"), (LOW, "LINE_FILL_KEPT", "the rows inside may bend")):
        mesh_of(room)
        unwrap()
        status, wave = move((len(room[0]) - 3, len(room[0]) - 2), tops, first, [*zip(tops, tops[1:])])
        assert wave < STRAIGHT and " | 1 straight line, " in status and re.search(rf"{name} e\d+[^|]*: straight, but {says}", status), status
    mesh_of(tube())
    unwrap()
    status, wave = move((0, 1), [3, 5, 7, 9], (1, 2, 3), [(3, 5), (5, 7), (7, 9)])
    assert wave > WAVE and " LINE_DEVELOPED_STRIP e" in status and "straight line" not in status, status


def the_buttons_of_the_panel():
    """Two buttons of one operator, grey outside Edit Mode. The search menu gives no Clear after a Clear."""
    from cftuv import operators
    mesh_of(walls())
    settings, press = bpy.context.scene.hotspotuv_decal_mesh, bpy.ops.hotspotuv.scaffold_straight
    before = settings.uv_mapping_mode
    for mode, shown in (("SCAFFOLD", [("Straighten Edges", False), ("Clear", True)]), ("LEGACY", [])):
        settings.uv_mapping_mode = mode
        for place in ("OBJECT", "EDIT"):
            bpy.ops.object.mode_set(mode=place)
            buttons, ui = [], mock.MagicMock()

            def draw(idname, **options):
                button = SimpleNamespace()
                buttons.extend([(options["text"], button)] if idname == "hotspotuv.scaffold_straight" else ())
                return button

            ui.operator.side_effect = draw
            ui.column.return_value = ui.row.return_value = ui.split.return_value = ui.box.return_value = ui
            operators.HOTSPOTUV_PT_Panel.draw(SimpleNamespace(layout=ui), bpy.context)
            assert [(text, button.clear) for text, button in buttons] == shown and press.poll() is (place == "EDIT")
    settings.uv_mapping_mode = before
    assert press.get_rna_type().properties["clear"].is_skip_save


def run():
    assert bpy.app.background
    cftuv.register()
    for straighten in MODES:
        straight_and_back(straighten)
        moved_islands_stay(straighten)
        rounds_leave_the_quilt(straighten)
        the_seam_of_a_line_goes(straighten)
        a_line_that_stands_with_a_name(straighten)
        for first in (False,) if straighten else MODES:
            undone(straighten, first)
        for worked in MODES:
            refusals(straighten, worked)
        the_cut_of_a_wall(straighten)
        a_neighbour_that_keeps_its_map(straighten)
        a_neighbour_that_breaks_refuses_the_press(straighten)
    the_move_names_every_line_that_it_did_not_lay()
    the_buttons_of_the_panel()
    exactly_the_selected_edges()
    clear_after_an_edit()
    the_active_attribute_stays()
    an_edge_without_length()
    one_mesh_at_a_time()
    status()
    bevels_read_from_seams()
    no_step_leaves_half_a_press()
    print("STRAIGHT_BUTTON_OK")


if __name__ == "__main__":
    run()
