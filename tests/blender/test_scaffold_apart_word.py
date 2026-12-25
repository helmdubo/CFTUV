"""Run in an empty background Blender. The word that patches lie apart: from the attribute of the mesh to the written map."""

from array import array
from collections import defaultdict
import contextlib
import io
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import bmesh
import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "scaffold"), str(Path(__file__).resolve().parent)]
import cftuv
from cftuv import bevel_faces as bf, bevel_native, scaffold_uv_operator as op
from cftuv.envelope_wall_cut import _scaffold
import test_scaffold_partial as partial

CORE = _scaffold(bevels=True)  # the one loader of the core
PLAN = sys.modules[CORE.prepare_quilts.__module__]
NAME = "scaffold_apart"


def walls(groups=None, count=5, y=0.):
    """Flat walls a, b, c, ... side by side, each 2 wide, 1.5 high and of 12 faces, a seam at every joint."""
    points = [(.5 * i, y, .5 * j) for i in range(4 * count + 1) for j in range(4)]
    faces = [(4 * i + j, 4 * i + j + 4, 4 * i + j + 5, 4 * i + j + 1) for i in range(4 * count) for j in range(3)]
    mesh = bpy.data.meshes.new("walls")
    mesh.from_pydata(points, [], faces)
    for edge in mesh.edges:
        x, u = (mesh.vertices[v].co.x for v in edge.vertices)
        edge.use_seam = x == u and x % 2 == 0 and 0 < x < 2 * count
    obj = bpy.data.objects.new("walls", mesh)
    bpy.context.collection.objects.link(obj)
    if groups is not None:
        say(mesh, {p.index: groups.get(letter(p.center), 0) for p in mesh.polygons})
    return obj


def say(mesh, numbers):
    """The word by hand: the number of every face, 0 for the others."""
    attribute = mesh.attributes.get(NAME) or mesh.attributes.new(NAME, "INT", "FACE")
    attribute.data.foreach_set("value", [numbers.get(i, 0) for i in range(len(mesh.polygons))])


def letter(centre):
    if centre[1] < -.01:  # only b is ever pulled out of the plane
        return "b"
    return "abcdefghijklmnopqrstuvwxyz"[int(centre[0] // 2)]


def activate(*objects):
    """Select them; the first one is active."""
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]


def press(obj, straighten=False):
    """The button: its report, its console and what lies together in the solve, by faces."""
    activate(obj)
    seen, verify, console = {}, op._verify, io.StringIO()

    def watch(api, mesh, plan, result, info, *args):
        issues = verify(api, mesh, plan, result, info, *args)
        quilts = defaultdict(set)
        for face, patch_id in result.patch_by_source_face.items():
            quilts[result.assembly.island_by_patch_id[patch_id]].add(int(face[1:]))
        seen.update(quilts=set(map(frozenset, quilts.values())), info=info)
        return issues

    with patch.object(op, "_verify", watch), contextlib.redirect_stdout(console):
        seen["text"], seen["level"] = op._build(bpy.context, straighten)
    seen["console"] = console.getvalue().splitlines()
    return seen


def bits(mesh):
    """Every number of the map and of its home."""
    found = {}
    for name in ("Scaffold", op.home_name("Scaffold")):
        data = mesh.attributes[name].data
        found[name] = array("f", [0.]) * (len(data) * len(data[0].vector))
        data.foreach_get("vector", found[name])
    assert len(mesh.uv_layers) == 1
    return {name: values.tobytes() for name, values in found.items()}


def corners(mesh):
    return [tuple(item.vector) for item in mesh.uv_layers.active.uv]


def islands(mesh):
    """What lies together in the written map: two faces at an edge with both ends at one place."""
    uv, beside, root = corners(mesh), defaultdict(list), list(range(len(mesh.polygons)))

    def find(i):
        while root[i] != i:
            i = root[i]
        return i

    for face in mesh.polygons:
        at = {mesh.loops[i].vertex_index: uv[i] for i in face.loop_indices}
        for edge in face.edge_keys:
            for other, there in beside[edge]:
                if all(there[v] == at[v] for v in edge):
                    root[find(other)] = find(face.index)
            beside[edge].append((face.index, at))
    found = defaultdict(set)
    for i in range(len(root)):
        found[find(i)].add(i)
    return set(map(frozenset, found.values()))


def spelled(obj, quilts, name=letter):
    """The quilts by the letters of their walls."""
    return " ".join(sorted("".join(sorted({name(obj.data.polygons[f].center) for f in quilt})) for quilt in quilts))


def the_button():
    for straighten in (False, True):
        plain = walls()
        seen = press(plain, straighten)
        warnings = seen["text"].split(" | ")[2:]  # what the machine lacks, never the word
        assert spelled(plain, seen["quilts"]) == "abcde"
        whole = bits(plain.data)
        for groups, expected in (({"b": 1}, "a b cde"), ({"a": 1, "c": 1, "d": 1, "e": 5}, "a b cd e")):
            obj = walls(groups)
            seen = press(obj, straighten)
            assert spelled(obj, seen["quilts"]) == expected and seen["text"].split(" | ")[2:] == warnings, seen["text"]
            assert islands(obj.data) == seen["quilts"]
            first = bits(obj.data)
            assert first != whole
            assert press(obj, straighten)["quilts"] == seen["quilts"] and bits(obj.data) == first
            obj.data.attributes.remove(obj.data.attributes[NAME])
            assert spelled(obj, press(obj, straighten)["quilts"]) == "abcde"
            # The map as without the word, at the place where the largest of the quilts lay.
            moves = {tuple(round(a - b, 5) for a, b in zip(*pair)) for pair in zip(corners(obj.data), corners(plain.data))}
            assert len(moves) == 1 and islands(obj.data) == islands(plain.data) == {frozenset(range(60))}
            obj.data.uv_layers.remove(obj.data.uv_layers.active)
            press(obj, straighten)
            assert bits(obj.data) == whole
        obj = walls({})  # zeros alone
        assert NAME in obj.data.attributes and press(obj, straighten)["quilts"] == {frozenset(range(60))}
        assert bits(obj.data) == whole


def the_rest():
    """A side wall runs on high up before the front wall, over the place of the wall above that one: the two are cut only
    for the overlap. With the wall above detached they stay cut, in the solve and in the written map."""
    points = [(0, 2, 0), (0, 2, 2), (0, 0, 0), (0, 0, 2), (3, 0, 0), (3, 0, 2), (.5, 0, 4), (2.5, 0, 4), (3, 1, 0), (3, 1, 2),
              (3, 1, 2.5), (3, 1, 3.5), (3, 0, 2.5), (3, 0, 3.5), (3, -2, 2.5), (3, -2, 3.5), (5, 1, 0), (5, 1, 2)]
    front, above, side = [(0, 2, 3, 1), (2, 4, 5, 3)], [(3, 5, 7, 6)], [
        (4, 8, 9, 5), (5, 9, 10, 12), (12, 10, 11, 13), (14, 12, 13, 15), (8, 16, 17, 9)]
    mesh = bpy.data.meshes.new("arm")
    mesh.from_pydata(points, [], front + above + side)
    for edge in mesh.edges:
        edge.use_seam = set(edge.vertices) in ({2, 3}, {3, 5}, {4, 5}, {8, 9})
    obj = bpy.data.objects.new("arm", mesh)
    bpy.context.collection.objects.link(obj)
    for straighten in (False, True):
        for numbers, expected in (({}, ({0, 1, 2}, {3, 4, 5, 6, 7})), ({2: 1}, ({0, 1}, {2}, {3, 4, 5, 6, 7})),
                                  ({0: 1}, ({0}, {1, 2}, {3, 4, 5, 6, 7})), ({}, ({0, 1, 2}, {3, 4, 5, 6, 7}))):
            say(mesh, numbers)
            seen = press(obj, straighten)
            assert seen["quilts"] == islands(mesh) == set(map(frozenset, expected)), (numbers, seen["quilts"], islands(mesh))


def refused():
    """The plan without the word may refuse the bevels alone. Then they go by name, as for any other refusal, and the word
    and the press stay."""
    empty = frozenset()
    split = bf.BevelSplitV1(empty, empty, empty, bf.BEVEL_SELECT_GEOMETRIC)
    roles = bevel_native.WholeMeshRoles(split, empty, empty, empty, bf.BEVEL_SELECT_GEOMETRIC, {})
    shell = partial._notched_box(False)[0]
    wall = next(i for i, ring in enumerate(shell[1]) if len(ring) == 4 and len({v // 3 for v in ring}) == 4)
    resolve, asked, code = PLAN.resolve_seams, [], "BEVEL_JOIN_CONFLICT chain:e0"

    def without_the_word(context, proposals):
        proposals = tuple(proposals)
        if any(p.scope.kind == "JOIN_BEVELS" for p in proposals):
            asked.append(any(d.by_user for d in context.filter_snapshot.directives))
            if not asked[-1]:
                raise ValueError(code)
        return resolve(context, proposals)

    for groups in ({}, {wall: 1}):
        mesh = partial._mesh(shell)
        say(mesh, groups)
        with patch.object(bevel_native, "whole_mesh_roles", return_value=roles):
            assert code not in press(bpy.context.active_object)["text"]
            asked.clear()
            with patch.object(PLAN, "resolve_seams", without_the_word):
                seen = press(bpy.context.active_object)
        assert asked[0] is False and code in seen["text"].split(" | ") and "Bevels joined" not in seen["text"], seen["text"]
        assert (frozenset((wall,)) in seen["quilts"]) or not groups


def taken():
    """Another attribute under the name: no press, no change, and the reason by name."""
    for domain, kind in (("POINT", "INT"), ("FACE", "FLOAT"), ("FACE", "BOOLEAN")):
        obj = walls({"b": 1})
        press(obj)
        before = bits(obj.data)
        obj.data.attributes.remove(obj.data.attributes[NAME])
        obj.data.attributes.new(NAME, kind, domain)
        names = [(a.name, a.domain, a.data_type) for a in obj.data.attributes]
        try:
            assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) and False, "pressed without the word"
        except RuntimeError as exc:
            assert f"APART_ATTRIBUTE_TAKEN {NAME} is {kind} on {domain}, not INT on FACE" in str(exc), exc
        assert bits(obj.data) == before and [(a.name, a.domain, a.data_type) for a in obj.data.attributes] == names


def report():
    """One line for each code, with five patches at most, each by its first face with the word. The console has all of them."""
    mixed = "Patches detached only in part, the larger area decides: "
    for count, tail in ((1, "f4"), (5, "f4, f16, f28, f40, f52"), (7, "f4, f16, f28, f40, f52 +2 more")):
        obj = walls({}, count=count)
        say(obj.data, {12 * i + 4: 1 for i in range(count)})
        seen = press(obj)
        assert seen["level"] == "WARNING" and [line for line in seen["text"].split(" | ") if mixed in line] == [mixed + tail], seen["text"]
        assert sum(line.startswith("[CFTUV][Scaffold] APART_MIXED patch:") for line in seen["console"]) == count
        assert len(seen["quilts"]) == 1

    # The native selection names no bevel: they are read from the seams, as for the artist who drew only those.
    empty = frozenset()
    split = bf.BevelSplitV1(empty, empty, empty, bf.BEVEL_SELECT_GEOMETRIC)
    roles = bevel_native.WholeMeshRoles(split, empty, empty, empty, bf.BEVEL_SELECT_GEOMETRIC, {})
    loose = "Bevels beside a cut lie apart: "
    shell = partial._notched_box(False)[0]
    strips = [i for i, ring in enumerate(shell[1]) if len(ring) == 4 and len({v // 3 for v in ring}) == 2]
    nodes = [i for i, ring in enumerate(shell[1]) if len(ring) == 3]
    assert (strips[0], nodes, len(strips)) == (9, [*range(8)], 12)
    upright, = (i for i in strips if {v // 3 for v in shell[1][i]} == {3, 7})  # at the inner corner: both its junctions fall
    # A bevel that was detached is no news, whatever it was. Named is what fell beside it.
    with patch.object(bevel_native, "whole_mesh_roles", return_value=roles):
        for chosen, fallen, tail, count in (([], [], "", 0), (strips[:1], [], "", 1), ([upright], [3, 7], "", 3), ([7], [], "", 1),
                                            (nodes, [], "", 8), (strips, nodes, "3 more", 20), (strips + nodes, [], "", 20)):
            mesh = partial._mesh(shell)
            say(mesh, {f: n for n, f in enumerate(chosen, 1)})
            seen = press(bpy.context.active_object)
            lines = seen["text"].split(" | ")
            named = [line.removeprefix(loose).partition(" +") for line in lines if line.startswith(loose)]
            assert len(named) == bool(fallen) and all(more == tail for *_, more in named), seen["text"]
            for faces, *_ in named:
                assert {int(f[1:]) for f in faces.split(", ")} <= {*fallen} and faces.count("f") == min(5, len(fallen)), faces
            assert "BEVEL_JOIN" not in seen["text"] and "APART_" not in seen["text"] and mixed not in seen["text"]
            assert (seen["level"] == "INFO") == (not fallen), seen["text"]
            code = "BEVEL_JOIN_APART_BY_USER"
            notes = [line.partition("] ")[2] for line in seen["console"] if line.startswith(f"[CFTUV][Scaffold] {code} patch:")]
            assert len(notes) == count and [note for note in seen["info"]["guide_notes"] if note.startswith(code)] == notes
            assert {frozenset((f,)) for f in chosen} <= seen["quilts"] == islands(mesh)


# --------------------------------------------------------------------------- edits of the mesh


def read(obj):
    """The number of every face as the core reads it."""
    marks = CORE.read(SimpleNamespace(object=obj)).marks
    found = {int(m.target_id[1:]): m.value for m in marks if m.kind is CORE.mark_kind.APART}
    assert 0 not in found.values()
    return [found.get(p.index, 0) for p in obj.data.polygons]


def edited(kind, chosen, action):
    """One edit in Edit Mode of the walls with b and c detached, each by itself. Both modes read the same after it."""
    obj = walls({"b": 1, "c": 2})
    activate(obj)
    bpy.ops.object.mode_set(mode="EDIT")
    pick(obj, kind, chosen)
    action(obj)
    there = read(obj)
    assert not len(obj.data.attributes[NAME].data)  # why Edit Mode has a way of its own
    bpy.ops.object.mode_set(mode="OBJECT")
    assert read(obj) == there and {1, 2} <= set(there)
    return obj


def pick(obj, kind, chosen):
    bpy.ops.mesh.select_mode(type=kind)
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(obj.data)
    items = [x for x in {"EDGE": bm.edges, "FACE": bm.faces}[kind] if chosen([v.co for v in x.verts])]
    assert items
    for item in items:
        item.select_set(True)
    bmesh.update_edit_mesh(obj.data)


def edits():
    """An edit gives no patch the word of another one: b and c stay apart, and only where a seam went do two become one."""
    ops = bpy.ops.mesh
    every = lambda points: True
    wall_b = lambda points: 2 <= min(p.x for p in points) and max(p.x for p in points) <= 4
    at = lambda x: lambda points: all(abs(p.x - x) < 1e-5 for p in points)
    out = dict(TRANSFORM_OT_translate={"value": (0., -.25, 0.)})

    def moved_seam(obj):
        ops.mark_seam(clear=True)
        pick(obj, "EDGE", at(2.5))
        ops.mark_seam()

    for kind, chosen, action, expected, mixed in (
        ("FACE", every, lambda _: ops.subdivide(), "a b c de", 0),
        ("FACE", every, lambda _: ops.quads_convert_to_tris(), "a b c de", 0),
        ("FACE", every, lambda _: ops.bisect(plane_co=(0., 0., .7), plane_no=(0., 0., 1.)), "a b c de", 0),
        ("FACE", wall_b, lambda _: ops.inset(thickness=.1), "a b c de", 0),
        ("FACE", wall_b, lambda _: ops.extrude_region_move(**out), "a b c de", 1),  # its sides take the word across them
        ("FACE", wall_b, lambda _: ops.dissolve_faces(), "a b c de", 0),
        ("EDGE", at(3.), lambda _: ops.mark_seam(), "a b c de", 0),
        ("EDGE", at(4.), lambda _: ops.mark_seam(clear=True), "a bc de", 1),
        ("EDGE", at(2.), moved_seam, "ab b c de", 1),  # a quarter of b went over to a, and the seam cuts on both sides of it
        ("FACE", wall_b, lambda _: ops.duplicate_move(TRANSFORM_OT_translate={"value": (20., 0., 0.)}), "a b c de l", 0),
    ):
        obj = edited(kind, chosen, action)
        seen = press(obj)
        assert spelled(obj, seen["quilts"]) == expected, (expected, spelled(obj, seen["quilts"]), seen["text"])
        assert sum("APART_MIXED" in line for line in seen["console"]) == mixed, seen["console"]

    # A chamfer of the seam makes a strip of its own. It goes with one of its two walls, or stays alone; never with c.
    named = lambda centre: "s" if abs(centre[0] - 2.) < .04 else letter(centre)
    for segments in (1, 2):
        obj = edited("EDGE", at(2.), lambda _: ops.bevel(offset=.05, segments=segments, affect="EDGES"))
        assert spelled(obj, press(obj)["quilts"], named) in ("as b c de", "a bs c de", "a b c de s")

    for order in (1, -1):  # a join keeps the word of either, and the other one has none
        pair = [walls({"b": 1}), walls(y=3.)][::order]
        activate(*pair)
        assert bpy.ops.object.join() == {"FINISHED"} and len(pair[0].data.polygons) == 120
        numbers = read(pair[0])
        assert {(letter(p.center), p.center.y > 1.) for p, n in zip(pair[0].data.polygons, numbers) if n} == {("b", False)}
        assert spelled(pair[0], press(pair[0])["quilts"]) == "a abcde b cde"

    obj = walls({"b": 1, "c": 2})
    activate(obj)
    obj.modifiers.new("Mirror", "MIRROR")
    assert bpy.ops.object.modifier_apply(modifier="Mirror") == {"FINISHED"} and len(obj.data.polygons) == 120
    side = lambda centre: letter((-centre[0], 0.)).swapcase() if centre[0] < 0 else letter(centre)
    assert spelled(obj, press(obj)["quilts"], side) == "Aa B C DE b c de"


# --------------------------------------------------------------------------- the other button


def the_wall_cut():
    """Move Wall UV Cut on a ring with one wall detached: refused by name, and the wall stays apart."""
    bpy.ops.mesh.primitive_cube_add()
    source = bpy.context.active_object
    mesh = source.data
    mesh.uv_layers.remove(mesh.uv_layers.active)
    mesh.edges.foreach_set("use_seam", [True] * 12)
    wall, = (p.index for p in mesh.polygons if p.normal.x > .5)

    def cut(x, y):
        """The operator on the upright seam at this corner: what it says, back in Object Mode."""
        activate(source)
        bpy.ops.object.mode_set(mode="EDIT")
        pick(source, "EDGE", lambda points: all((p.x, p.y) == (x, y) for p in points))
        try:
            assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True) == {"FINISHED"}
            return ""
        except RuntimeError as exc:
            return str(exc)
        finally:
            bpy.ops.object.mode_set(mode="OBJECT")

    whole = press(source)["quilts"]
    say(mesh, {wall: 1})
    apart = press(source)["quilts"]
    before = bits(mesh)
    assert frozenset((wall,)) in apart - whole
    for x, y, code in ((1, 1, "WALL_CUT_NOT_BETWEEN_WALLS"), (1, -1, "WALL_CUT_NOT_BETWEEN_WALLS"),
                       (-1, 1, "WALL_CUT_NOT_A_CLOSED_BELT"), (-1, -1, "WALL_CUT_NOT_A_CLOSED_BELT")):
        said = cut(x, y)
        assert code in said and "detached, use Attach Patch first" in said and bits(mesh) == before
    # Without the word the same ring is cut there. Said again, it holds against the record of that cut.
    say(mesh, {})
    assert press(source)["quilts"] == whole and not cut(-1, 1)
    say(mesh, {wall: 1})
    assert press(source)["quilts"] == apart and frozenset((wall,)) in islands(mesh)
    before = bits(mesh)
    assert "WALL_CUT_NOT_A_CLOSED_BELT" in cut(-1, 1) and bits(mesh) == before


def run():
    assert bpy.app.background
    cftuv.register()
    the_button()
    the_rest()
    refused()
    taken()
    report()
    edits()
    the_wall_cut()
    print("APART_WORD_OK")


if __name__ == "__main__":
    run()
