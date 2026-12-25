"""Run in an empty background Blender. Detach Patch and Attach Patch: the word, the press and what the artist sees after it."""

from cmath import phase
import contextlib
import io
from itertools import product
from math import degrees, dist
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_scaffold_apart_word as word
from test_scaffold_apart_word import NAME, activate, corners, islands, op, pick, press, read, say, spelled, walls
import cftuv
from cftuv import scaffold_apart as apart, scaffold_bevel
from cftuv.scaffold_word import press_word

STEP = 1 / 1024  # the gap of a fresh cut
FAULT = "TEST_FAULT"


def tools():
    return bpy.context.scene.tool_settings


def edit(obj, faces, mode="VERT", others=()):
    """Edit Mode as Blender starts it: UV Sync off, Sticky Selection at Shared Location. These faces are selected."""
    activate(obj, *others)
    for other in others:
        other.select_set(False)  # it stays out of Edit Mode
    tools().use_uv_select_sync, tools().uv_sticky_select_mode = False, "SHARED_LOCATION"
    bpy.ops.object.mode_set(mode="EDIT")
    for other in others:
        other.select_set(True)
    bpy.ops.mesh.select_mode(type=mode)
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(obj.data)
    bm.faces.ensure_lookup_table()
    for index in faces:
        bm.faces[index].select_set(True)
    bm.select_flush_mode()
    bmesh.update_edit_mesh(obj.data)


def button(attach=False, refused=None):
    """The real operator with its step of the undo: its report and the level, or the refusal."""
    seen, tell = [], apart._say

    def heard(*args):
        seen.append(tell(*args))
        return seen[-1]

    with patch.object(apart, "_say", heard), contextlib.redirect_stdout(io.StringIO()):
        try:
            done = bpy.ops.hotspotuv.apart_patch("EXEC_DEFAULT", True, attach=attach)
        except RuntimeError as exc:
            assert refused and refused in str(exc) and "Scaffold UV failed. " in str(exc), exc
            return str(exc).strip()
    assert refused is None, "the press went through"
    assert done == ({"FINISHED"} if seen[0][1] else {"CANCELLED"})
    return seen[0]


def active_attribute(mesh):
    """The one that Tab would show in Object Mode: a copy is there already. In Edit Mode the same number is another layer."""
    bpy.context.active_object.update_from_editmode()
    twin = mesh.copy()
    name = twin.attributes.active and twin.attributes.active.name
    bpy.data.meshes.remove(twin)
    return name


def state():
    """All that a refusal and Ctrl+Z give back, read in Edit Mode."""
    ctx, obj = bpy.context, bpy.context.active_object
    mesh, bm = obj.data, bmesh.from_edit_mesh(obj.data)
    loops, faces = [loop for face in bm.faces for loop in face.loops], bm.faces.layers.int
    return dict(
        objects=(obj.name, obj.mode, sorted(o.name for o in ctx.view_layer.objects if o.select_get()),
                 [o.name for o in ctx.objects_in_mode], len(bpy.data.meshes)),
        names=sorted((a.name, a.data_type, a.domain) for a in mesh.attributes),
        shown=(mesh.uv_layers.active and mesh.uv_layers.active.name, [m.name for m in mesh.uv_layers if m.active_render],
               active_attribute(mesh)),
        maps={name: [(*loop[layer].uv, loop[layer].pin_uv) for loop in loops] for name, layer in bm.loops.layers.uv.items()},
        homes={name: [tuple(loop[layer]) for loop in loops] for name, layer in bm.loops.layers.float_vector.items()},
        word=[face[faces[NAME]] for face in bm.faces] if NAME in faces else None,
        modes={key: value.to_dict() if hasattr(value, "to_dict") else value for key, value in mesh.items()},
        picked=[[x.select for x in xs] for xs in (bm.verts, bm.edges, bm.faces)],
        history=[(type(x).__name__, x.index) for x in bm.select_history], active=bm.faces.active and bm.faces.active.index,
        hidden=[face.hide for face in bm.faces], seams=[edge.seam for edge in bm.edges],
        select_mode=(tuple(tools().mesh_select_mode), tools().use_uv_select_sync, tools().uv_sticky_select_mode))


def same(found, expected, but=()):
    assert found.keys() == expected.keys()
    for key in found:
        assert key in but or found[key] == expected[key], (key, str(found[key])[:300], str(expected[key])[:300])


def picked_faces():
    return {i for i, chosen in enumerate(state()["picked"][2]) if chosen}


def leave():
    bpy.ops.object.mode_set(mode="OBJECT")
    return bpy.context.active_object


def of(obj, letters):
    return {p.index for p in obj.data.polygons if word.letter(p.center) in letters}


def loops_of(mesh, faces):
    return [i for f in sorted(faces) for i in mesh.polygons[f].loop_indices]


def gap(mesh, faces, before, after):
    """The one shift of these faces, whole steps of the gap along U: neither the shape nor the angle changed."""
    moves = [tuple(b - a for a, b in zip(before[i], after[i])) for i in loops_of(mesh, faces)]
    steps, = {round(du / STEP) for du, _ in moves}
    assert all(abs(du - steps * STEP) < 1e-6 and abs(dv) < 1e-6 for du, dv in moves), moves
    return steps


def native_g(value):
    """The stock G of the UV editor on what is selected in the mesh."""
    window = bpy.context.window_manager.windows[0]
    area = max(window.screen.areas, key=lambda a: a.width * a.height)
    kind = area.ui_type
    area.ui_type = "UV"
    region = next(r for r in area.regions if r.type == "WINDOW")
    with bpy.context.temp_override(window=window, area=area, region=region):
        assert bpy.ops.transform.translate(value=(*value, 0.)) == {"FINISHED"}
    area.ui_type = kind


# --------------------------------------------------------------------------- what the artist does


def the_row(straighten):
    """Five walls in one island. The middle one goes out, G carries it off, U or S leaves it there, Attach sews it back."""
    obj = walls()
    assert spelled(obj, press(obj, straighten)["quilts"]) == "abcde"
    mesh, wall = obj.data, of(obj, "c")
    before = corners(mesh)

    edit(obj, [min(wall) + 4])
    text, _ = button()
    assert text.startswith(
        "Detached 1 patch | 12 faces, 1 was selected | face select mode is on | UV Sync Selection is on | Sticky Selection is off | Scaffold | 3 islands"), text
    assert state()["select_mode"] == ((False, False, True), True, "DISABLED")
    assert picked_faces() == wall
    laid = [tuple(uv[:2]) for uv in state()["maps"]["Scaffold"]]
    native_g((.3, .2))
    moved = [tuple(uv[:2]) for uv in state()["maps"]["Scaffold"]]
    leave()
    assert islands(mesh) == {frozenset(of(obj, letters)) for letters in ("ab", "c", "de")}
    shifts = [gap(mesh, of(obj, letters), before, laid) for letters in ("ab", "c", "de")]
    assert 0 in shifts and max(map(abs, shifts)) <= 2 and shifts[0] != shifts[1] != shifts[2], shifts  # open on both sides
    for i, (a, b) in enumerate(zip(laid, moved)):
        assert (dist((a[0] + .3, a[1] + .2), b) < 1e-6) if i in loops_of(mesh, wall) else a == b, (i, a, b)
    assert op.inspection_mode(mesh) is straighten

    carried = None
    for _ in range(3):
        assert spelled(obj, press(obj, straighten)["quilts"]) == "ab c de"
        assert corners(mesh) == moved and carried in (None, word.bits(mesh))
        carried = word.bits(mesh)

    edit(obj, [min(wall)])
    bm = bmesh.from_edit_mesh(mesh)
    bm.verts.ensure_lookup_table()
    bm.verts[0].select_set(True)  # a stray vertex of wall a would go along with G
    text, _ = button(attach=True)
    assert text.startswith("Attached 1 patch | 12 faces, 1 was selected | Scaffold | 1 island"), text
    assert state()["select_mode"] == ((True, False, False), False, "SHARED_LOCATION")  # it changes no setting
    bm = bmesh.from_edit_mesh(mesh)
    assert {v.index for v in bm.verts if v.select} == {v.index for f in bm.faces if f.index in wall for v in f.verts}
    assert picked_faces() == wall and not any(state()["word"])
    leave()
    assert islands(mesh) == {frozenset(range(60))} and op.inspection_mode(mesh) is straighten
    first = gap(mesh, of(obj, "ab"), moved, corners(mesh))
    assert first == 0 and {gap(mesh, of(obj, x), before, corners(mesh)) for x in "abcde"} == {shifts[0]}
    sewn = word.bits(mesh)
    press(obj, straighten)
    assert word.bits(mesh) == sewn


def floor():
    """Three flat patches in a row, a seam between each two. The last one, the largest, lies slanted, and the other two alone
    are laid along another side than with it."""
    points = [(3, 0, 0), (4, 0, 0), (4, 3, 0), (3, 3, 0), (7, 2, 0), (6.5, 3, 0), (13, 9, 0)]
    mesh = bpy.data.meshes.new("floor")
    mesh.from_pydata(points, [], [(0, 1, 2, 3), (1, 4, 5, 2), (2, 5, 6)])
    for edge in mesh.edges:
        edge.use_seam = set(edge.vertices) in ({1, 2}, {2, 5})
    obj = bpy.data.objects.new("floor", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def turned(mesh, faces, before):
    """The angle these faces went through and how far a corner went, once it is sure that their shape is the same."""
    a, b = ([complex(*uv[i]) for i in loops_of(mesh, faces)] for uv in (before, corners(mesh)))
    arms = [[z - sum(points) / len(points) for z in points] for points in (a, b)]
    z = sum(q * p.conjugate() for p, q in zip(*arms))
    assert all(abs(z / abs(z) * p - q) < 1e-5 for p, q in zip(*arms))
    return abs(degrees(phase(z))), max(abs(q - p) for p, q in zip(a, b))


def the_angle(straighten):
    """What a cut or a join solves in another frame keeps its angle, on the map as it was written and moved by hand. Not
    told which faces the word was about, the press turns it: the rest after Detach, the whole island after Attach."""
    build = op._build
    deaf = lambda *args, said=(), **kwargs: build(*args, **kwargs)
    apart_, whole = {frozenset({0, 1}), frozenset({2})}, {frozenset({0, 1, 2})}
    for by_hand, attach, heard in product((False, True), repeat=3):
        obj = floor()
        mesh, first, then = obj.data, *((apart_, whole) if attach else (whole, apart_))
        if attach:  # the parts were laid one by one from the start
            mesh.attributes.new(NAME, "INT", "FACE").data[2].value = 1
        assert set(press(obj, straighten)["quilts"]) == first
        if by_hand:
            for item in mesh.uv_layers.active.uv:
                z = complex(*item.vector) * (.8 + .6j) + (3 - 2j)
                item.vector = z.real, z.imag
        before = corners(mesh)
        edit(obj, [2])
        with patch.object(op, "_build", build if heard else deaf):
            button(attach)
        leave()
        assert islands(mesh) == then
        # Sewn again, the small part goes to the large one.
        angles, ways = zip(*(turned(mesh, part, before) for part in (then if not attach else [{0, 1}])))
        if not heard:
            assert max(angles) > 30, (attach, by_hand, angles)
            continue
        assert max(angles) < 1e-3 and max(ways) < 2.5 * STEP, (attach, by_hand, angles, ways)
        written = word.bits(mesh)
        press(obj, straighten)
        assert word.bits(mesh) == written


def bevels():
    """A strip, a junction, and the strip that both its junctions leave: each lies alone and stays in place under U and S in
    turns, and Attach gives the map back. The status names the two junctions that fell, never the detached patch."""
    shell, loose = word.partial._notched_box(False)[0], "Bevels beside a cut lie apart: "
    with patch.object(word.bevel_native, "whole_mesh_roles", return_value=word.partial._from_seams()):
        for face, fallen in ((12, ()), (7, ()), (13, (3, 7))):
            mesh = word.partial._mesh(shell)
            obj = bpy.context.active_object
            whole = press(obj)["quilts"]
            before = corners(mesh)
            edit(obj, [face], "FACE")
            text, level = button()
            assert text.startswith("Detached 1 patch | ") and level == ("WARNING" if fallen else "INFO"), text
            assert [line for line in text.split(" | ") if "apart" in line] == ([loose + "f3, f7"] if fallen else []), text
            native_g((3., 2.))
            leave()
            alone = {frozenset((f,)) for f in (face, *fallen)}
            assert alone <= islands(mesh) and islands(mesh) - alone == {q for old in whole if (q := old.difference(*alone))}
            there = [corners(mesh)[i] for i in loops_of(mesh, [face])]
            for straighten in (True, False, True, False):
                press(obj, straighten)
                assert [corners(mesh)[i] for i in loops_of(mesh, [face])] == there and alone <= islands(mesh)
            edit(obj, [face], "FACE")
            text, _ = button(attach=True)
            assert text.startswith("Attached 1 patch | ") and "apart" not in text, text
            leave()
            assert islands(mesh) == whole
            for quilt in whole:
                angle, way = turned(mesh, quilt, before)
                assert angle < 1e-3 and way < 2.5 * STEP, (face, angle, way)


@contextlib.contextmanager
def corners_of_a_room():
    """Two corners without a seam, in edges each of three walls, three strips and a junction: 12 faces that touch nothing
    else. Unwrap refuses the bevels of the faces in uncut, at first those of the second corner, which is one patch then."""
    mesh, roles = word.partial._bevelled_corners()
    strips, nodes = ([set(row) for row in rows] for rows in (roles.split.topology.chains, roles.split.topology.junctions))
    rooms = []
    for second in (False, True):
        faces = {p.index for p in mesh.polygons if (p.center.x > 5) == second}
        rooms.append(SimpleNamespace(faces=faces, strips=[row for row in strips if row <= faces], node=nodes[second],
                                     walls=[{i} for i in sorted(faces.difference(*strips, *nodes))]))
    assert all((len(r.faces), len(r.strips), len(r.walls), r.node <= r.faces) == (12, 3, 3, True) for r in rooms)
    uncut = {*rooms[1].faces}

    def bind(api, base, asked, *index, real=scaffold_bevel.bind):
        if asked.split.strip & uncut:
            raise ValueError("BEVEL_JOIN_PARTIAL_SIDE")
        return real(api, base, asked, *index)

    with patch.object(word.bevel_native, "whole_mesh_roles", return_value=roles), patch.object(scaffold_bevel, "bind", bind):
        yield next(obj for obj in bpy.data.objects if obj.data == mesh), *rooms, uncut


SEWN = "APART_BEVEL_SEWN Unwrap does not cut this bevel out yet. Draw a seam around it"


def bevels_without_seams():
    """Where Unwrap cuts the bevels, each strip, junction and wall goes alone. Where it does not, a wall goes with all the
    bevels of its patch, and the status says why. No seam is written, and Attach gives the map back."""
    with corners_of_a_room() as (obj, cut, sewn, uncut):
        mesh, whole = obj.data, press(obj)["quilts"]
        assert sewn.faces in whole and len(whole) > 2, whole
        before, (strip, second, third) = word.bits(mesh), cut.strips
        for chosen, taken, grew in (
                (strip, strip, False), ({min(second)}, second, False), ({min(cut.node)}, cut.node, False),
                (cut.walls[0], cut.walls[0], False), (strip | cut.node, strip | cut.node, False), (sewn.walls[0], sewn.faces, True),
                (sewn.faces, sewn.faces, False), (sewn.walls[0] | sewn.walls[1], sewn.faces, True),
                (cut.walls[0] | sewn.walls[0], cut.walls[0] | sewn.faces, True), (third | sewn.walls[0], third | sewn.faces, True)):
            edit(obj, chosen, "FACE")
            text, _ = button()
            count = f" | {len(taken)} faces, {len(chosen)} {'was' if len(chosen) == 1 else 'were'} selected"
            assert (count + (": Unwrap does not cut its bevels out yet | " if grew else " | ") in text) == (len(taken) > len(chosen)), text
            assert ("its bevels" in text) == grew and "decides" not in text, text
            assert picked_faces() == taken and {f for f, n in enumerate(read(obj)) if n} == taken, (chosen, taken, read(obj))
            leave()
            assert all(q <= taken or q.isdisjoint(taken) for q in islands(mesh)), (chosen, islands(mesh))
            assert not any(edge.use_seam for edge in mesh.edges)
            edit(obj, taken, "FACE")
            assert "its bevels" not in button(attach=True)[0]
            leave()
            assert word.bits(mesh) == before and not any(read(obj)), chosen


def a_bevel_that_stays_sewn():
    """Unwrap leaves it in its wall: refused by the exact words, whatever else is selected and in however many patches, and
    nothing at all changes. The seam that the refusal asks for lets it go."""
    with corners_of_a_room() as (obj, cut, sewn, uncut):
        strip, twin = cut.strips[0], sewn.strips[0]
        press(obj)
        for both in (False, True):
            if both:
                uncut |= cut.faces
                press(obj)
                assert islands(obj.data) == {frozenset(cut.faces), frozenset(sewn.faces)}
            for chosen in (twin, sewn.node, twin | sewn.walls[0], strip | twin, cut.walls[0] | twin,
                           strip | cut.node | cut.walls[0] | sewn.walls[0] | {min(twin)},
                           *((strip, strip | sewn.walls[0], cut.node | sewn.node) if both else ())):
                edit(obj, chosen, "FACE")
                old = state()
                assert button(refused=SEWN) == f"Error: Scaffold UV failed. {SEWN}", chosen
                same(state(), old)
                leave()
            # Two walls of two patches, one word: each takes the bevels of its own patch.
            edit(obj, cut.walls[0] | sewn.walls[0], "FACE")
            text, _ = button()
            taken = sewn.faces | (cut.faces if both else cut.walls[0])
            assert text.startswith(f"Detached 2 patches | {len(taken)} faces, 2 were selected: ") and picked_faces() == taken, text
            assert {f for f, n in enumerate(read(obj)) if n} == taken and len({*read(obj)}) == (1 if both else 2)
            button(attach=True)
            assert not any(read(obj))
            leave()
        for edge in obj.data.edges:
            edge.use_seam = sum(p.index in twin for p in obj.data.polygons if edge.key in p.edge_keys) == 1
        edit(obj, twin, "FACE")
        button()
        leave()
        assert twin in islands(obj.data)


def attach_sews():
    """It takes the word off all the faces that lie together under one number up to the seams, or it would cut: the word may be
    older than the borders of the bevels. In a patch that Unwrap does not cut nothing is left of any word."""
    with corners_of_a_room() as (obj, cut, sewn, uncut):
        mesh, strip, twin = obj.data, cut.strips[0], sewn.strips[0]
        press(obj)
        before = word.bits(mesh)
        for chosen in (strip, cut.node, cut.walls[0]):  # Detach wrote it on a patch by the seams of the mesh
            word.say(mesh, dict.fromkeys(cut.faces, 1))
            press(obj)
            edit(obj, chosen, "FACE")
            text, _ = button(attach=True)
            assert text.startswith("Attached 1 patch | 12 faces, ") and picked_faces() == cut.faces and not any(read(obj)), text
            leave()
            assert word.bits(mesh) == before, chosen
        edit(obj, strip | cut.node, "FACE")  # two neighbours by one press
        button()
        leave()
        edit(obj, strip, "FACE")
        assert button(attach=True)[0].startswith(f"Attached 1 patch | {len(strip | cut.node)} faces, 2 were selected | ")
        leave()
        assert word.bits(mesh) == before and not any(read(obj))
        word.say(mesh, dict.fromkeys(strip, 1) | dict.fromkeys(cut.node, 2))  # the same two by two presses
        press(obj)
        edit(obj, strip, "FACE")
        assert "selected" not in button(attach=True)[0] and {f for f, n in enumerate(read(obj)) if n} == cut.node
        button(attach=True)  # nothing left of it here, and the word of the neighbour stays
        assert {f for f, n in enumerate(read(obj)) if n} == cut.node
        leave()
        # Unwrap cut two of these bevels before, and their words are on the mesh. Unwrap names a face that Attach works from.
        word.say(mesh, dict.fromkeys(twin, 1) | dict.fromkeys(sewn.strips[1], 2) | dict.fromkeys(strip, 3))
        named = press(obj)["text"].partition("the larger area decides: f")[2].partition(" | ")[0]
        assert named and int(named) in twin | sewn.strips[1], named
        edit(obj, [int(named)], "FACE")
        text, _ = button(attach=True)
        assert " | 4 faces, 1 was selected | " in text and "decides" not in text and picked_faces() == twin | sewn.strips[1], text
        assert {f for f, n in enumerate(read(obj)) if n} == strip
        leave()
        edit(obj, strip, "FACE")
        button(attach=True)
        leave()
        assert word.bits(mesh) == before


def hidden_faces():
    """Named before the bevels are read: Unwrap reads them without what is hidden and would answer for the bevel."""
    with corners_of_a_room() as (obj, cut, sewn, uncut):
        press(obj)
        for chosen in (sewn.strips[0], cut.strips[0], cut.walls[0]):
            edit(obj, chosen, "FACE")
            bm = bmesh.from_edit_mesh(obj.data)
            for face in bm.faces:
                if face.index in cut.walls[1] | sewn.walls[1]:
                    face.hide_set(True)
            old = state()
            with patch.object(apart, "asked", side_effect=AssertionError("the bevels were read")):
                assert button(refused="hidden") == "Error: Scaffold UV failed. 2 solved faces are hidden; reveal them and retry"
            same(state(), old)
            bpy.ops.mesh.reveal(select=False)
            leave()


def a_line_stays_beside_the_patch():
    """The press writes one word and loses no other: the wavy top of a wall, called straight, stays a line when the wall
    beside it goes and when it comes back."""
    obj = walls()
    mesh, top = obj.data, [4 * i + 3 for i in range(4, 9)]  # of the wall b
    for vertex, rise in zip(top[1:-1], (.05, -.05, .05)):
        mesh.vertices[vertex].co.z += rise

    def off():
        """How far the top lies off its chord in the map, as a share of it."""
        uv = {mesh.loops[k].vertex_index: complex(*corners(mesh)[k]) for k in loops_of(mesh, of(obj, "b"))}
        chord = uv[top[-1]] - uv[top[0]]
        return max(abs(((uv[vertex] - uv[top[0]]) / chord).imag) for vertex in top)

    press(obj)
    assert off() > 1e-2
    said = mesh.attributes.new("scaffold_straight", "BOOLEAN", "EDGE").data
    for edge in mesh.edges:
        said[edge.index].value = {*edge.vertices} <= {*top}
    assert sum(item.value for item in said) == 4 and " | 1 straight line, " in press(obj)["text"] and off() < 1e-6
    for attach, expected in ((False, "ab c de"), (True, "abcde")):
        edit(obj, of(obj, "c"), "FACE")
        text, _ = button(attach)
        leave()
        assert " | 1 straight line, " in text and off() < 1e-6 and spelled(obj, islands(mesh)) == expected, (text, off())


def two_patches():
    """Selected together they lie together. One of them again, and they part. The word of the other one stays, and the
    press hears of the faces with another number alone: no other patch keeps an angle that nobody asked for."""
    obj = walls()
    press(obj)
    b, c = of(obj, "b"), of(obj, "c")
    build, heard = op._build, []
    for chosen, attach, expected, numbers, said in (
        ((min(b), max(c)), False, "a bc de", (1, 1), b | c),
        ((max(b),), False, "a b c de", (2, 1), b),
        ((min(b),), True, "ab c de", (0, 1), b),
        ((min(b), min(c)), False, "a bc de", (2, 2), b | c),  # above every number there is
        ((min(b),), True, "ab c de", (0, 2), b),
        ((min(b), min(c)), True, "abcde", (0, 0), c),  # b had no word any more
    ):
        edit(obj, chosen, "FACE")
        with patch.object(op, "_build", lambda *args, said=(), **kw: heard.append(said) or build(*args, said=said, **kw)):
            button(attach)
        assert sorted(heard.pop()) == sorted(f"f{i}" for i in said) and not heard
        assert picked_faces() == {f for f in b | c if min(b if f in b else c) in chosen or max(b if f in b else c) in chosen}
        leave()
        assert spelled(obj, islands(obj.data)) == expected, (expected, spelled(obj, islands(obj.data)))
        assert [{read(obj)[f] for f in wall} for wall in (b, c)] == [{n} for n in numbers]
        assert not any(read(obj)[f] for f in of(obj, "ade"))


def more_than_was_selected():
    """A patch goes whole: where that is more than what was selected, as with a bevel without seams, the status counts it."""
    obj = walls()
    press(obj)
    wall = sorted(of(obj, "c"))
    for chosen, said in ((wall[:4], " | 12 faces, 4 were selected | "), (wall, " | ")):
        for attach in (False, True):
            edit(obj, chosen, "FACE")
            text, _ = button(attach)
            assert text.startswith(f"{'Attached' if attach else 'Detached'} 1 patch{said}") and ("selected" in text) == (chosen != wall), text
            assert picked_faces() == set(wall)
            leave()


def undone():
    """One Ctrl+Z after Detach and one after Attach. The first press on the mesh, and one on a map of the older kind."""
    for forget in (False, True):
        obj = walls()
        press(obj)
        mesh = obj.data
        mesh.uv_layers.new(name="Lightmap", do_init=False)
        mesh.uv_layers.active = mesh.uv_layers["Scaffold"]
        if forget:  # a map whose mode nobody wrote reads as U, and the press writes it
            del mesh[op._MAP_MODES]
        edit(obj, [min(of(obj, "c"))])
        bpy.ops.ed.undo_push(message="Initialize")
        bpy.ops.ed.undo_push(message="Selected")
        for attach in (False, True):
            before = state()
            button(attach)
            after = state()
            assert all(before[key] != after[key] for key in ("maps", "homes", "word", "picked")[: 4 if not attach else 3])
            assert (before["modes"] != after["modes"]) == (forget and not attach)
            assert (before["select_mode"] != after["select_mode"]) == (not attach)
            assert before["maps"]["Lightmap"] == after["maps"]["Lightmap"]
            assert bpy.ops.ed.undo() == {"FINISHED"}
            back, switches = state(), lambda seen: seen["select_mode"][1:]
            assert switches(back) == switches(after)  # Blender undoes no switch of the UV editor, for any operator
            same({**back, "select_mode": back["select_mode"][0]}, {**before, "select_mode": before["select_mode"][0]})
            assert bpy.ops.ed.redo() == {"FINISHED"}
            same(state(), after)
        leave()


# --------------------------------------------------------------------------- refusals


def fails(owner, name, error):
    """Stop at this step of the press, once it is done. A press that is done has nothing left to refuse."""
    step = getattr(owner, name)

    def late(*args, **kwargs):
        if name != "_build":
            step(*args, **kwargs)
        raise error

    return patch.object(owner, name, late)


def refusals():
    """All or nothing, whatever the step: the word, the map, the home, what is selected, the modes and Edit Mode."""
    neighbour = walls(y=9.)
    for said in (None, {"b": 3}):  # the attribute is new, or there is one already
        for attach in (False, True) if said else (False,):
            for mode in ("VERT", "EDGE", "FACE"):
                obj = walls(said)
                press(obj)
                mesh, chosen = obj.data, min(of(obj, "b" if attach else "d"))
                mesh.attributes.new("Artist", "FLOAT", "CORNER")
                mesh.attributes.active_index = mesh.attributes.find("Artist")

                def start():
                    edit(obj, [chosen], mode, others=[neighbour])
                    bm = bmesh.from_edit_mesh(mesh)
                    bm.faces.ensure_lookup_table()
                    bm.faces.active = bm.faces[chosen]
                    group = {"VERT": bm.verts, "EDGE": bm.edges, "FACE": bm.faces}[mode]
                    bm.select_history.clear()
                    for item in [x for x in group if x.select][::-1]:
                        bm.select_history.add(item)
                    return state()

                before = start()
                assert before["history"] and before["active"] == chosen and before["objects"][2:4] == (
                    sorted((obj.name, neighbour.name)), [obj.name])
                for owner, name in ((op, "_build"), (op, "_working"), (op, "_verify"), (op, "_placed"), (op, "_drop_old_marks"),
                                    (op, "inspection_mode"), (op.bridge, "_include_mesh_record_in_undo")):
                    for error in (ValueError(FAULT), KeyboardInterrupt(FAULT)):
                        with fails(owner, name, error):
                            if isinstance(error, KeyboardInterrupt):
                                try:
                                    with contextlib.redirect_stdout(io.StringIO()):
                                        apart._say(bpy.context, attach)
                                except KeyboardInterrupt:
                                    pass
                                else:
                                    raise AssertionError("the interrupt was swallowed")
                            else:
                                button(attach, refused=FAULT)
                        same(state(), before)

                twin = bpy.data.objects.new("twin", mesh)
                before = state()
                button(attach, refused="SCAFFOLD_UV_SHARED_DATA")
                same(state(), before)
                bpy.data.objects.remove(twin)

                # A hidden face stops the press as it stops Unwrap.
                bm = bmesh.from_edit_mesh(mesh)
                bm.faces.ensure_lookup_table()
                bm.faces[max(of(obj, "a"))].hide_set(True)
                before = state()
                assert sum(before["hidden"]) == 1
                button(attach, refused="1 solved faces are hidden")
                same(state(), before)
                bm = bmesh.from_edit_mesh(mesh)
                bm.faces.ensure_lookup_table()
                bm.faces[max(of(obj, "a"))].hide_set(False)
                leave()

                before = start()
                button(attach)
                after = state()
                assert all(before[key] != after[key] for key in ("maps", "homes", "word"))
                assert after["shown"] == before["shown"] and after["objects"] == before["objects"]
                assert (NAME in {n for n, *_ in before["names"]}) == bool(said)
                assert after["names"] == sorted({*before["names"], (NAME, "INT", "FACE")})
                leave()
    neighbour.select_set(False)


def no_working_map():
    """As Unwrap does, the press makes a working map if the active one is not. An artist's own map is never touched."""
    for maps in ((), ("UVMap",), ("UVMap", "Scaffold")):
        obj = walls()
        mesh = obj.data
        if "Scaffold" in maps:
            press(obj)
        if "UVMap" in maps:
            for i, item in enumerate(mesh.uv_layers.new(name="UVMap", do_init=False).uv):
                item.vector = i % 7, i % 5
            mesh.uv_layers.active = mesh.uv_layers["UVMap"]
        wall = of(obj, "c")
        for attach, expected in ((False, "ab c de"), (True, "abcde"), (False, "ab c de")):
            edit(obj, [min(wall)])
            button(attach)
            assert picked_faces() == wall
            leave()
            assert mesh.uv_layers.active.name.startswith("Scaffold") and len(mesh.uv_layers) == len(maps) + 1
            assert spelled(obj, islands(mesh)) == expected
        if "UVMap" in maps:
            assert [tuple(item.vector) for item in mesh.uv_layers["UVMap"].uv] == [(i % 7, i % 5) for i in range(len(mesh.loops))]


def any_word():
    """The shared step of every word: another attribute, on edges. To take off a word that is not there leaves no attribute."""
    obj = walls()
    press(obj)
    edit(obj, [])
    before = state()
    for value, names in ((False, ()), (True, ("probe",)), (False, ("probe",))):
        with contextlib.redirect_stdout(io.StringIO()):
            status, level = press_word(bpy.context, "probe", "BOOLEAN", "EDGE", {3: value})
        assert status.startswith("Scaffold | 1 island") and level in ("INFO", "WARNING")
        same(state(), before, but=("names",))
        assert state()["names"] == sorted([*before["names"], *((name, "BOOLEAN", "EDGE") for name in names)])
        leave()
        assert not names or [i for i, item in enumerate(obj.data.attributes["probe"].data) if item.value] == [3] * value
        edit(obj, [])
    leave()


def the_active_attribute():
    """The one the artist chose in Object Mode is active there again, after a press and after a refusal."""
    for name in ("Point", "Edge", "Face", "Artist", "Scaffold", "position", "sharp_face"):
        for said, attach, fault in ((None, False, None), (None, False, FAULT), ({"b": 3}, False, None), ({"b": 3}, True, FAULT), ({"b": 3}, True, None)):
            obj = walls(said)
            press(obj)
            mesh = obj.data
            for own, domain in (("Point", "POINT"), ("Edge", "EDGE"), ("Face", "FACE"), ("Artist", "CORNER")):
                mesh.attributes.new(own, "FLOAT", domain)
            if name == "sharp_face":
                mesh.polygons[0].use_smooth = False
            mesh.attributes.active_index = mesh.attributes.find(name)
            assert mesh.attributes.active.name == name
            edit(obj, [min(of(obj, "b" if attach else "d"))])
            with fails(op, "_verify", ValueError(FAULT)) if fault else contextlib.nullcontext():
                button(attach, refused=fault) if fault else button(attach)
            leave()
            assert mesh.attributes.active.name == name, (name, said, attach, fault, mesh.attributes.active)


def a_vertex_group_has_the_name():
    """Blender makes no attribute under the name of a vertex group: the refusal says what to do."""
    obj = walls()
    press(obj)
    obj.vertex_groups.new(name=NAME)
    edit(obj, [min(of(obj, "c"))])
    before = state()
    button(refused=f"WORD_NAME_TAKEN {NAME} is a vertex group. Rename the group")
    same(state(), before)
    obj.vertex_groups[NAME].name = "mine"
    button()
    assert picked_faces() == of(obj, "c")
    leave()


def a_name_that_is_taken():
    """An attribute of the artist under the name of the word, whatever it holds: the refusal names it, not a bit of it changes."""
    for kind, domain, field, value in (("FLOAT", "POINT", "value", .5), ("BOOLEAN", "FACE", "value", True), ("INT", "EDGE", "value", 7),
                                       ("FLOAT_VECTOR", "FACE", "vector", (1., 2., 3.)), ("FLOAT_COLOR", "CORNER", "color", (.1, .2, .3, 1.)),
                                       ("STRING", "FACE", "value", b"mine")):
        obj = walls()
        press(obj)
        for item in obj.data.attributes.new(NAME, kind, domain).data:
            setattr(item, field, value)
        held = lambda: (lambda a: (a.data_type, a.domain, [str(getattr(item, field)[:] if field != "value" else item.value)
                                                          for item in a.data]))(obj.data.attributes[NAME])
        mine = held()
        assert len({*mine[2]}) == 1
        edit(obj, [0])
        before = state()
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                press_word(bpy.context, NAME, "INT", "FACE", {0: 1, 59: 1})
        except ValueError as exc:
            assert "APART_ATTRIBUTE_TAKEN" in str(exc), (kind, domain, exc)
        else:
            raise AssertionError((kind, domain, "the press went through"))
        same(state(), before)
        leave()
        assert held() == mine


def refused_by_name():
    """Nothing selected, a name that is taken, a word that is not there, two meshes in Edit Mode."""
    obj = walls()
    press(obj)
    edit(obj, [])
    pick(obj, "EDGE", lambda points: all(p.x == 5. for p in points))  # edges are no faces
    assert any(state()["picked"][1]) and not picked_faces()
    before = state()
    for attach in (False, True):
        button(attach, refused="APART_NOTHING_SELECTED Select at least one face")
        same(state(), before)
    leave()

    for groups in (None, {"b": 1}):  # Attach where the number is 0 already
        obj = walls(groups)
        press(obj)
        edit(obj, [min(of(obj, "c"))])
        before = state()
        with patch.object(op, "_build", side_effect=AssertionError("counted")):
            text, level = button(attach=True)
        assert level is None and text == "Nothing to attach: no selected patch was detached"
        same(state(), before)
        leave()

    for domain, kind in (("POINT", "INT"), ("FACE", "FLOAT"), ("FACE", "BOOLEAN")):
        obj = walls()
        press(obj)
        obj.data.attributes.new(NAME, kind, domain)
        edit(obj, [min(of(obj, "c"))])
        before = state()
        for attach in (False, True):
            button(attach, refused=f"APART_ATTRIBUTE_TAKEN {NAME} is {kind} on {domain}, not INT on FACE")
            same(state(), before)
        leave()

    pair = [walls(), walls(y=3.)]
    for obj in pair:
        press(obj)
    activate(*pair)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    before = state()
    assert len(before["objects"][3]) == 2
    button(refused="APART_EDIT_ONE_OBJECT")
    same(state(), before)
    leave()


# --------------------------------------------------------------------------- the patch and the panel


def labels():
    """The patches of the fill are those of the plan: at seams, at open edges and where three faces meet at one edge."""
    fin = bpy.data.meshes.new("fin")
    fin.from_pydata([(0, 0, 0), (0, 0, 1), (1, 0, 0), (1, 0, 1), (-1, 0, 0), (-1, 0, 1), (0, 1, 0), (0, 1, 1), (2, 0, 0), (2, 0, 1)],
                    [], [(0, 2, 3, 1), (4, 0, 1, 5), (0, 6, 7, 1), (2, 8, 9, 3)])
    fins = bpy.data.objects.new("fin", fin)
    bpy.context.collection.objects.link(fins)
    ring = walls()
    for edge in ring.data.edges:  # a seam that does not go through cuts nothing
        edge.use_seam = edge.use_seam and max(ring.data.vertices[v].co.z for v in edge.vertices) < 1.4
    for obj, expected in ((fins, [0, 1, 2, 0]), (walls(), [i // 12 for i in range(60)]), (ring, [0] * 60)):
        source = word.CORE.read(SimpleNamespace(object=obj))
        patches = word.CORE.passes.run_pass_0(source).topology_snapshot.patches.values()
        bm = bmesh.new()
        bm.from_mesh(obj.data)
        before = [(e.select, e.seam) for e in bm.edges]
        found = apart.patch_labels(bm, ())
        assert found == expected and [(e.select, e.seam) for e in bm.edges] == before
        assert {frozenset(i for i, x in enumerate(found) if x == label) for label in found} == {
            frozenset(int(f[1:]) for f in p.source_face_ids) for p in patches}
        bm.free()


def the_panel():
    """Both buttons stand under Unwrap in Edit Mode only, and each says what becomes of the UVs."""
    from cftuv import operators

    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    obj = walls()
    for mode, expected in (("OBJECT", []), ("EDIT", [("Detach Patch", False), ("Attach Patch", True)])):
        activate(obj)
        bpy.ops.object.mode_set(mode=mode)
        drawn, ui = [], MagicMock()

        def draw(idname, *, text="", **_):
            drawn.append((idname, text, SimpleNamespace()))
            return drawn[-1][2]

        ui.operator.side_effect = draw
        ui.column.return_value = ui.row.return_value = ui.split.return_value = ui.box.return_value = ui
        operators.HOTSPOTUV_PT_Panel.draw(SimpleNamespace(layout=ui), bpy.context)
        names = [name for name, *_ in drawn]
        assert [(text, button.attach) for name, text, button in drawn if name == "hotspotuv.apart_patch"] == expected
        at = names.index("hotspotuv.apart_patch") if expected else 0
        assert not expected or names[at - 2:at] == ["hotspotuv.unwrap_scaffold", "hotspotuv.pick_patch"]
        assert bpy.ops.hotspotuv.apart_patch.poll() == (mode == "EDIT")
    leave()
    tips = [apart.HOTSPOTUV_OT_ApartPatch.description(bpy.context, SimpleNamespace(attach=attach)) for attach in (False, True)]
    assert all("UV" in tip for tip in tips) and tips[0] != tips[1]


def run():
    assert bpy.app.background
    cftuv.register()
    for straighten in (False, True):
        the_row(straighten)
        the_angle(straighten)
    bevels()
    bevels_without_seams()
    a_bevel_that_stays_sewn()
    attach_sews()
    hidden_faces()
    a_line_stays_beside_the_patch()
    two_patches()
    more_than_was_selected()
    undone()
    refusals()
    no_working_map()
    any_word()
    the_active_attribute()
    a_vertex_group_has_the_name()
    a_name_that_is_taken()
    refused_by_name()
    labels()
    the_panel()
    print("DETACH_OK")


if __name__ == "__main__":
    run()
