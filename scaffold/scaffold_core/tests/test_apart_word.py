"""
Layer: tests

Rules:
- The user's word "these patches lie apart" (G0 DD-55): from the attribute of the mesh to the quilts of the plan.
- What lies together is read off the assembled plan, by the faces of the mesh as built, never off the directives.
- "Nothing changed" stands beside a case where the word must change the answer.
- No production logic here.
"""

import sys
from collections import Counter
from dataclasses import replace
from itertools import product
from math import fsum
from types import SimpleNamespace

import pytest

from scaffold_core.core.diagnostics import DiagnosticSeverity
from scaffold_core.layer_0_source.blender_io import read_source_mesh_from_blender
from scaffold_core.layer_0_source.marks import SourceFaceStrength, SourceMark, SourceMarkKind
from scaffold_core.layer_2_geometry.measures import cross, dot, normalize, subtract
from scaffold_core.layer_5_runtime.islands import StitchOutcome
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.wall_cut import plan_wall_cut
from scaffold_core.tests.fixtures.capped_prism import (
    make_capped_decagon_prism_odd_strips_source, make_capped_square_prism_all_seams_source,
)
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_bevel_joins import _bent_corner, _inner, _orders, _rails
from scaffold_core.tests.test_belt_openings import _window as _window_mesh
from scaffold_core.tests.test_blender_io import _fake_context
from scaffold_core.tests.test_filter_switches import (
    JOIN, PLACES, SPLIT, UP, _bevelled_room, _filtered, _planned, _round_room, _thick_room,
)
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.tests.test_layer_4_bevels import _permuted
from scaffold_core.tests.test_names_decide_nothing import NAMES, named
from scaffold_core.tests.test_wall_cut import _window
from scaffold_core.user_filters.model import RULE_USER_CUT, FilterOptions

APART, STRAIGHT = SourceMarkKind.APART, SourceMarkKind.STRAIGHT
NAME = "scaffold_apart"


# --------------------------------------------------------------------------- from the mesh to the marks


def _scene(monkeypatch, mode, domain="FACE", data_type="INT", **values):
    """The fake quad with int attributes. In Edit Mode only the face layers of the BMesh hold values, as in Blender."""
    class Faces(list):
        layers = SimpleNamespace(int={name: name for name in values})

    edit = mode == "EDIT"
    context = _fake_context(mode=mode)
    context.object.data.is_editmode = edit
    context.object.data.attributes = {name: SimpleNamespace(
        domain=domain, data_type=data_type, data=[] if edit else [SimpleNamespace(value=n)]) for name, n in values.items()}
    monkeypatch.setitem(sys.modules, "bmesh", SimpleNamespace(from_edit_mesh=lambda _: SimpleNamespace(faces=Faces([values]))))
    return context


@pytest.mark.parametrize("strength", [True, False])
@pytest.mark.parametrize("mode", ["OBJECT", "EDIT"])
def test_every_number_but_zero_is_a_mark_in_both_modes(monkeypatch, mode, strength):
    plain = read_source_mesh_from_blender(_fake_context(mode=mode))
    assert len(plain.marks) == 2 and APART not in {m.kind for m in plain.marks}
    for number in (0, 1, 900, -3):
        source = read_source_mesh_from_blender(_scene(monkeypatch, mode, **{NAME: number}), include_face_strength=strength)
        assert source == replace(plain, marks=plain.marks + ((SourceMark(APART, "f0", number),) if number else ()))
    # The other int on faces keeps its own values.
    both = {NAME: 16384, "__mod_weightednormals_faceweight": -16384}
    source = read_source_mesh_from_blender(_scene(monkeypatch, mode, **both), include_face_strength=strength)
    assert source.marks[2:] == (SourceMark(APART, "f0", 16384),)
    assert source.faces["f0"].face_strength is (SourceFaceStrength.WEAK if strength else None)


@pytest.mark.parametrize("mode", ["OBJECT", "EDIT"])
@pytest.mark.parametrize("domain, data_type", [("POINT", "INT"), ("EDGE", "INT"), ("FACE", "FLOAT"), ("FACE", "BOOLEAN")])
def test_another_attribute_of_that_name_is_refused(monkeypatch, mode, domain, data_type):
    context = _scene(monkeypatch, mode, domain, data_type, **{NAME: 1})
    with pytest.raises(ValueError, match=f"^APART_ATTRIBUTE_TAKEN {NAME} is {data_type} on {domain}, not INT on FACE$"):
        read_source_mesh_from_blender(context, include_face_strength=False)


# --------------------------------------------------------------------------- the meshes and what the plan says


def _sheets(shapes):
    """Walls by name, each a grid of quads over its columns (x, y) and its heights, seams around every wall."""
    points, faces, sides = {}, {}, Counter()
    for name, (columns, heights) in shapes.items():
        for (i, j) in product(range(len(columns) - 1), range(len(heights) - 1)):
            ring = tuple((*map(float, columns[a]), float(heights[b])) for a, b in ((i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)))
            keys = tuple(f"p{p}" for p in ring)
            points.update(zip(keys, ring))
            faces[f"{name}_{i}{j}"] = keys
            sides.update({(name, frozenset(pair)) for pair in zip(keys, keys[1:] + keys[:1])})
    around = Counter(pair for (_, pair), count in sides.items() if count == 1)
    return _mesh("walls", points, faces, [tuple(pair) for pair, walls in around.items() if walls == 2])


def _row():
    """Five walls side by side, their joints fold to and fro."""
    folds = [(2 * i, i % 2) for i in range(6)]
    return _sheets({name: ([a, ((a[0] + b[0]) / 2, .5), b], [0, 1, 2]) for name, a, b in zip("abcde", folds, folds[1:])})


def _cross():
    """A wall with a neighbour on each of its four sides."""
    spans = {"l": (0, 0), "m": (2, 0), "r": (4, 0), "u": (2, 2), "d": (2, -2)}
    return _sheets({name: ([(x + i, 0) for i in range(3)], [z + j for j in range(3)]) for name, (x, z) in spans.items()})


def _word(source, groups):
    return replace(source, marks=(*source.marks, *(SourceMark(APART, face, number) for face, number in groups.items() if number)))


def _meshes(source):
    """The mesh in other orders and under other names, each with the faces of the mesh as built by their new ids."""
    for still in _orders(source):
        yield still, {f: f for f in still.faces}
    for how in NAMES:
        still = named(source, how)
        yield still, dict(zip(still.faces, source.faces))
    yield _permuted(source, 3)


def _quilts(plan, was=None):
    """What lies together, by the faces of the mesh as built."""
    patches = plan.context.topology_snapshot.patches
    return {frozenset((was or {}).get(f, f) for p in quilt.patch_ids for f in patches[p].source_face_ids)
            for quilt in plan.topology.assembly.islands}


def _walls(quilts):
    """The quilts by the names of their walls, each wall whole."""
    names = [{f.partition("_")[0] for f in quilt} for quilt in quilts]
    assert sum(map(len, names)) == len(set().union(*names))
    return " ".join(sorted("".join(sorted(quilt)) for quilt in names))


def _found(context, code):
    """The patches a diagnostic names, the same one in the stage and in the whole run."""
    lists = [[d for d in all_ if d.code == code] for all_ in (context.filter_snapshot.diagnostics, context.diagnostics.diagnostics)]
    assert lists[0] == lists[1] and len(lists[0]) <= 1 and all(d.severity is DiagnosticSeverity.WARNING for d in lists[0])
    return tuple(p for d in lists[0] for p in d.entity_ids)


@pytest.mark.parametrize("make, groups, quilts", [
    (_row, {}, "abcde"),
    (_row, dict.fromkeys("abcde", 4), "abcde"),  # one group, the whole mesh: nothing to cut
    (_row, {"c": 1}, "ab c de"),
    (_row, {"a": 1}, "a bcde"),
    (_row, {"c": 1, "d": 2}, "ab c d e"),
    (_row, {"c": 1, "d": 1}, "ab cd e"),
    (_row, {"a": 1, "c": 1}, "a b c de"),  # one group of two that do not touch
    (_row, {"b": 1, "c": 2, "d": 1}, "a b c d e"),
    (_row, {"c": 40, "d": 7, "e": -3}, "ab c d e"),
    (_cross, {}, "dlmru"),
    (_cross, {"m": 1}, "d l m r u"),
    (_cross, {"u": 3}, "dlmr u"),
    (_cross, {"m": 9, "r": 9}, "d l mr u"),
])
def test_two_patches_lie_together_only_with_one_number(make, groups, quilts):
    source, seen = make(), 0
    for (degrees, offset), (still, was) in product(PLACES, _meshes(source)):
        mesh = moved(_word(still, {f: groups.get(was[f][0], 0) for f in still.faces}), degrees, offset)
        for up in (turned(UP, degrees), None):  # without an up axis there is no filter, and the word still cuts
            context, _ = _filtered(mesh, up)
            assert _walls(_quilts(_planned(context), was)) == quilts
            assert not _found(context, "APART_MIXED")
            seen += 1
    assert seen == 2 * 9 * 2


# --------------------------------------------------------------------------- a patch with several numbers


def _pair(widths):
    """Wall a with a face of each width, and wall b."""
    ends = [sum(widths[:i]) for i in range(len(widths) + 1)]
    return _sheets({"a": ([(x, 0) for x in ends], [0, 2]), "b": ([(ends[-1], 0), (ends[-1], 2)], [0, 2])})


def _group_of_a(source, was, numbers, degrees=0., offset=0.):
    """The one number with which wall b lies with wall a, whose faces have these numbers."""
    together = []
    for number in {*numbers, 77}:
        groups = {f: numbers[int(was[f][2])] if was[f][0] == "a" else number for f in source.faces}
        context, _ = _filtered(moved(_word(source, groups), degrees, offset), turned(UP, degrees))
        quilts = _walls(_quilts(_planned(context), was))
        assert quilts in ("ab", "a b")
        together += [number] * (quilts == "ab")
        mixed = _found(context, "APART_MIXED")
        patches = [context.topology_snapshot.patches[p] for p in mixed]
        assert [{was[f][0] for f in p.source_face_ids} for p in patches] == [{"a"}] * (len(set(numbers)) > 1)
    group, = together
    return group


@pytest.mark.parametrize("widths, numbers, group", [
    ((3, 1), (5, 5), 5),
    ((3, 1), (1, 2), 1),
    ((1, 3), (1, 2), 2),
    ((3, 1), (0, 1), 0),  # no word is a vote as any other
    ((1, 3), (0, 1), 1),
    ((1, 1, 1, 2), (4, 4, 4, 6), 4),  # the sum, not the largest face
    ((1, 1, 1, 4), (4, 4, 4, 6), 6),  # the area, not the number of faces
    ((2, 2, 3), (1, 2, 3), 3),  # no majority is asked for
])
def test_the_larger_area_of_a_patch_gives_its_number(widths, numbers, group):
    for still, was in _meshes(_pair(widths)):
        assert _group_of_a(still, was, numbers) == group


@pytest.mark.parametrize("widths, numbers, first, last", [
    ((1, 1), (2, 1), 2, 1),
    ((1, 1), (1, 2), 1, 2),
    ((1, 1), (0, 5), 0, 5),
    ((1, 2, 1), (3, 8, 3), 3, 3),
    ((1, 2, 2), (5, 2, 1), 2, 1),  # the first face of the patch has the smaller area
])
def test_of_two_equal_areas_the_first_face_of_the_mesh_decides(widths, numbers, first, last):
    for how in NAMES:
        still = named(_pair(widths), how)
        assert _group_of_a(still, dict(zip(still.faces, _pair(widths).faces)), numbers) == first
    _, back, *_ = _orders(_pair(widths))
    assert list(back.selected_face_ids) == list(back.faces) == list(_pair(widths).faces)[::-1]
    assert _group_of_a(back, {f: f for f in back.faces}, numbers) == last


@pytest.mark.parametrize("widths, numbers, group", [
    ((1, 1), (2, 1), 2),
    ((1, 1), (0, 5), 0),
    ((.7, 1.1, .7, 1.1), (3, 3, 8, 8), 3),
    ((1.1, .7, .4), (6, 1, 1), 6),  # equal only as sums
    ((1, 1.00001), (2, 1), 2),  # equal within tau
    ((1, 1.001), (2, 1), 1),  # not equal
])
def test_a_turn_and_a_shift_of_the_mesh_do_not_break_a_tie(widths, numbers, group):
    """The coordinates are float32: the halves of a turned wall differ in the last bits, and that is no answer."""
    source, noisy = _pair(widths), 0
    was = {f: f for f in source.faces}
    for degrees, offset in product((0., 13., 37., 61., 90., 151.), (0., 40., 400.)):
        assert _group_of_a(source, was, numbers, degrees, offset) == group, (degrees, offset)
        context, _ = _filtered(moved(source, degrees, offset), turned(UP, degrees))
        areas, = (dict(zip(p.source_face_ids, context.geometry_facts.patch_facts[p.id].face_areas))
                  for p in context.topology_snapshot.patches.values() if "a_00" in p.source_face_ids)
        sums = [fsum(area for f, area in areas.items() if numbers[int(f[2])] == n) for n in dict.fromkeys(numbers)]
        noisy += sums.index(max(sums)) != list(dict.fromkeys(numbers)).index(group)
    assert noisy > 0 or group != numbers[0]  # the exact comparison would have answered otherwise somewhere


# --------------------------------------------------------------------------- the word over the directives of the filter


def _unsaid(filters):
    """The snapshot with the changes of the word taken back: what the plan without the word starts from."""
    said = {d.seam: d for d in filters.directives}
    for change in filters.directive_changes:
        assert change.stage == "apart" and change.after.by_user and said[change.after.seam] == change.after
        if change.before is None:
            del said[change.after.seam]
        else:
            said[change.after.seam] = change.before
    return replace(filters, directives=tuple(said.values()), directive_changes=(),
                   diagnostics=tuple(d for d in filters.diagnostics if not d.code.startswith("APART_")))


@pytest.mark.parametrize("make, switches, kinds", [
    (lambda: _round_room(3, rows=2), {}, {(JOIN, False), None}),
    (make_capped_square_prism_all_seams_source, {}, {(SPLIT, False), None}),
    (_thick_room, {}, {(SPLIT, False), None}),
    (_thick_room, dict(cut_inner_corners=True), {(SPLIT, False), (SPLIT, True), None}),
    (lambda: _round_room(3, rows=2), dict(cut_inner_corners=True), {(JOIN, False), (SPLIT, True), None}),
    (_thick_room, dict(walls_apart=False), {None}),
], ids=("join", "split", "thick room", "inner corners", "inner corners with bevels", "no filter"))
def test_the_word_goes_over_any_directive_and_can_be_taken_back(make, switches, kinds):
    source, seen, kept = make(), set(), 0
    own, _ = _filtered(source, **switches)
    before = {d.seam: d for d in own.filter_snapshot.directives}
    assert not own.filter_snapshot.directive_changes
    for patch in own.topology_snapshot.patches.values():
        faces = frozenset(patch.source_face_ids)
        context, _ = _filtered(_word(source, dict.fromkeys(faces, 1)), **switches)
        filters = context.filter_snapshot
        around = {(a.chain_id, frozenset((a.first_patch_id, a.second_patch_id)))
                  for a in context.relation_snapshot.patch_adjacencies.values() if patch.id in (a.first_patch_id, a.second_patch_id)}
        after = {d.seam: d for d in filters.directives}
        assert around and all(after[seam].by_user and after[seam].rule == RULE_USER_CUT for seam in around)
        assert {seam: d for seam, d in after.items() if seam not in around} == {
            seam: d for seam, d in before.items() if seam not in around}
        # A seam the switch cuts already is no change of the word.
        changed = {c.after.seam for c in filters.directive_changes}
        assert changed == {seam for seam in around if seam not in before or not before[seam].by_user}
        assert _unsaid(filters) == own.filter_snapshot != filters
        assert faces in _quilts(_planned(context))
        seen |= {(before[seam].kind, before[seam].by_user) if seam in before else None for seam in around}
        kept += len(around - changed)
    assert seen == kinds and (kept > 0) == ((SPLIT, True) in kinds)


@pytest.mark.parametrize("make", [_thick_room, lambda: _round_room(3, rows=2), make_capped_decagon_prism_odd_strips_source])
def test_no_number_and_one_number_everywhere_change_nothing(make):
    source = make()
    own, _ = _filtered(source)
    for number in (0, 6):
        context, _ = _filtered(_word(source, dict.fromkeys(source.faces, number)))
        assert replace(context, source_snapshot=source) == own
    one = next(iter(source.faces))
    context, _ = _filtered(_word(source, {f: 6 for f in source.faces if f != one}))
    assert replace(context, source_snapshot=source) != own


# --------------------------------------------------------------------------- beside a bevel


def _attached(plan):
    """How many rails of every strip and contacts of every junction are sewn. Every patch is one face here."""
    sewn, binding = plan.topology.stitched_chain_ids, plan.binding
    face_of = {p.id: p.source_face_ids[0] for p in plan.context.topology_snapshot.patches.values()}
    nodes = Counter({face_of[j.id]: 0 for j in binding.junctions})
    for contact in binding.contacts:
        nodes[face_of[binding.junctions[contact.junction_index].id]] += contact.sides[0].use.chain_id in sewn
    apart = [face_of[note.split()[1]] for note in plan.notes if note.startswith("BEVEL_JOIN_APART_BY_USER ")]
    return {face_of[s.patch.id]: len(set.union(*_rails(s)) & sewn) for s in binding.strips}, nodes, apart


@pytest.mark.parametrize("make, fallen", [(_bevelled_room, {0: 12}), (lambda: _cube(transform=_inner)[0].source_snapshot, {0: 11, 2: 1})],
                         ids=("room", "inner corner"))
def test_the_detached_patch_lies_alone_and_every_other_bevel_stays_sewn(make, fallen):
    """The bevels are read from the seams around them. Each strip, junction and wall is detached by itself."""
    source = make()
    own = _planned(*_filtered(source, infer=True))
    before, nodes, apart = _attached(own)
    # Four strips are upright: three of them hold a wall on each side, the fourth is the opening of the ring.
    assert (len(before), sum(before.values()), len(nodes), set(nodes.values()), apart) == (12, 15, 8, {1}, [])
    seen, fell = Counter(), {}
    for face in source.faces:
        context, binding = _filtered(_word(source, {face: 1}), infer=True)
        plan = _planned(context, binding)
        rails, contacts, apart = _attached(plan)
        assert frozenset((face,)) in _quilts(plan)
        loose = {node for node, count in contacts.items() if count != 1}
        assert all(count > 0 for strip, count in rails.items() if strip != face) and not any(contacts[n] for n in loose)
        if face in nodes:
            kind = "junction"
            assert loose == {face} and apart == [face] and rails == before
        elif face in rails:
            kind = "strip"
            assert rails[face] == 0 and set(apart) == {face} | loose
            fell[face] = len(loose)
        else:
            kind = "roof" if face.startswith("base2") else "wall"
            assert not loose and not apart
        seen[kind, sum(rails.values())] += 1
    # A strip gives up its rails and the opening of the ring is sewn for it; a roof hands its strips to the walls.
    assert seen == {("junction", 15): 8, ("strip", 14): 12, ("wall", 14): 4, ("roof", 15): 2}
    # Without the upright strip at an inner corner its two junctions have no contact with room.
    assert Counter(fell.values()) == fallen


FROM_SEAMS = dict(strips=(), junctions=(), rails=(), contacts=(), infer_from_seams=True)


def _bent_window(cuts):
    """The bevelled window with every junction of three faces about a point off its plane, and with seams across the wall
    before it: each comes from the rim of the wall to a corner of the bevel. One leaves the wall whole, two cut it.
    Beside it the roles of its bevels: no seams tell them, the wall goes round the opening."""
    context, binding = _window_mesh(with_binding=True)
    source = context.source_snapshot
    points, faces = {k: v.position for k, v in source.vertices.items()}, {k: f.vertex_ids for k, f in source.faces.items()}
    seams = [source.edges[m.target_id].vertex_ids for m in source.marks if m.kind is SourceMarkKind.SEAM]
    seams += [(f"v{c}0", f"zv{c}0") for c in cuts]
    for i in range(8):
        ring = faces.pop(f"node{i}")
        a, b, c = (points[k] for k in ring)
        out = normalize(cross(subtract(b, a), subtract(c, a)))
        points[f"peak{i}"] = tuple(fsum(row) / 3 + .05 * n for *row, n in zip(a, b, c, out))
        faces.update({f"node{i}{p}": (p, q, f"peak{i}") for p, q in zip(ring, ring[1:] + ring[:1])})

    def edges(sides):
        return tuple(side.edge_id for side in sides)

    return _mesh("bent_window", points, faces, seams), dict(
        strips=tuple(frozenset(s.patch.source_face_ids) for s in binding.strips),
        junctions=tuple(frozenset(f for f in faces if f.startswith(j.source_face_ids[0])) for j in binding.junctions),
        rails=tuple(("OPEN", *map(edges, (s.rail_a, s.rail_b, s.start, s.end))) for s in binding.strips),
        contacts=tuple((c.strip_index, c.junction_index, edges(c.sides)) for c in binding.contacts))


def _bevelled(source, up, roles):
    """Pass 3 with these roles of the bevels."""
    context = run_pass_1_relations(run_pass_0(source))
    binding = bind_bevels(context, **roles)
    features = run_pass_2_features(replace(context, bound_bevel_roles=binding.feature_roles))
    return run_pass_3_filters(features, FilterOptions(up)), binding


def _at_contact(plan, junction, contact):
    """The quilt cut out of paper, with the junction at this contact and at no other: every face is laid as it is, at the
    edge it shares with the face before it, the junction first. The faces that the junction covers."""
    source, top = plan.context.source_snapshot, plan.context.topology_snapshot
    at, own, edges = {k: v.position for k, v in source.vertices.items()}, top.patches[junction].source_face_ids, top.chains[contact].source_edge_ids
    cut, beside = plan.topology.uv_cut_source_edge_ids.difference(edges), {}
    for face, ref in source.faces.items():
        for edge in ref.edge_ids:
            beside.setdefault(edge, []).append(face)

    def laid(face, a, b, here, there):
        ring = [at[v] for v in source.faces[face].vertex_ids]
        normal = normalize(tuple(map(fsum, zip(*(cross(subtract(p, ring[0]), subtract(q, ring[0])) for p, q in zip(ring[1:], ring[2:]))))))
        along = normalize(subtract(at[b], at[a]))
        frame, turn = (along, cross(normal, along)), (there - here) / abs(there - here)
        return {v: here + turn * complex(*(dot(subtract(at[v], at[a]), axis) for axis in frame)) for v in source.faces[face].vertex_ids}

    first, = set(own).intersection(beside[edges[0]])
    sheet = {first: laid(first, *source.edges[edges[0]].vertex_ids, 0j, 1 + 0j)}
    for face in (queue := [first]):
        for edge in source.faces[face].edge_ids:
            for other in beside[edge]:
                if edge not in cut and other not in sheet:
                    a, b = source.edges[edge].vertex_ids
                    sheet[other] = laid(other, a, b, sheet[face][a], sheet[face][b])
                    queue.append(other)
    inner = [(i * a + j * b + (24 - i - j) * c) / 24 for a, b, c in (sheet[f].values() for f in own)
             for i in range(1, 23) for j in range(1, 24 - i)]

    def holds(ring, p):
        return sum((a.imag > p.imag) != (b.imag > p.imag) and p.real < a.real + (p.imag - a.imag) / (b.imag - a.imag) * (b - a).real
                   for a, b in zip(ring, ring[1:] + ring[:1])) % 2

    return [f for f, ring in sheet.items() if f not in own and any(holds([*ring.values()], p) for p in inner)]


INNER = {("plain", "first"): 46, ("plain", "later"): 2, ("strip", "first"): 94, ("strip", "apart"): 2, ("node", "first"): 56}


@pytest.mark.parametrize("make, count", [
    (lambda: (_cube(transform=_inner)[0].source_snapshot, FROM_SEAMS), INNER),
    (lambda: (_bent_corner(_inner)[0].source_snapshot, FROM_SEAMS), INNER),
    (lambda: _bent_window("1"), {("plain", "first"): 40, ("plain", "later"): 8}),
    (lambda: _bent_window("13"), {("plain", "first"): 46, ("plain", "later"): 10}),
], ids=("inner corner", "bent inner corner", "slit to a corner", "wall in two"))
def test_a_junction_beside_a_detached_patch_lies_where_there_is_room(make, count):
    """Every patch by itself, about the opening only those that are no bevel. It lies alone. A junction goes to the first
    of its contacts where it covers nothing, and lies apart, by name, only where there is none."""
    (source, roles), seen = make(), Counter()
    top = _filtered(source)[0].topology_snapshot
    for degrees, offset in (*PLACES, (-71., -60.)):
        for patch in top.patches.values():
            kind = next((k for k in ("strip", "node") if patch.source_face_ids[0].startswith(k)), "plain")
            if kind != "plain" and roles is not FROM_SEAMS:
                continue
            mesh = moved(_word(source, dict.fromkeys(patch.source_face_ids, 1)), degrees, offset)
            plan = _planned(*_bevelled(mesh, turned(UP, degrees), roles))
            assert frozenset(patch.source_face_ids) in _quilts(plan)
            decisions = {d.chain_id: d for d in plan.topology.assembly.decisions}
            named = {note.split()[1] for note in plan.notes if note.startswith("BEVEL_JOIN_APART_BY_USER ")}
            for i, junction in enumerate(plan.binding.junctions):
                if junction.source_face_ids == patch.source_face_ids:
                    continue
                contacts = [decisions[c.sides[0].use.chain_id] for c in plan.binding.contacts if c.junction_index == i]
                sewn = [d for d in contacts if d.accepted]
                assert len(sewn) == (junction.id not in named)
                assert not any(_at_contact(plan, junction.id, d.chain_id) for d in sewn)
                where = "apart" if not sewn else "first" if sewn[0].directive.kind is JOIN else "later"
                if where != "first":  # the contact the plan names first was tried, and there the junction covers a face
                    first, = (d for d in contacts if d.directive.kind is JOIN)
                    assert first.outcome is StitchOutcome.OVERLAP
                    assert _at_contact(plan, junction.id, first.chain_id)
                if where == "apart":
                    assert all(d.directive.by_user or _at_contact(plan, junction.id, d.chain_id) for d in contacts)
                seen[kind, where] += 1
            assert len(named) == (kind != "plain") + sum(junction.id in named for junction in plan.binding.junctions
                                                         if junction.source_face_ids != patch.source_face_ids)
    assert seen == {key: 3 * n for key, n in count.items()}


@pytest.mark.parametrize("make, detached, states", [
    (lambda: _bent_window("1"), "base10", {"SUPERSEDED": 4 + 2}),
    (lambda: (_cube(transform=_inner)[0].source_snapshot, FROM_SEAMS), "strip011", {"REJECTED": 2, "PARTIAL": 2}),
], ids=("sewn by a later contact", "lies apart"))
def test_the_graph_refuses_only_the_junction_that_lies_apart(make, detached, states):
    """Four junctions hang by a later contact: they ask for the first one no more, nor do the two strips it belongs to.
    Two junctions without a place: each is refused, and the strip of its first contact got its rails alone."""
    source, roles = make()
    plan = _planned(*_bevelled(_word(source, {detached: 1}), UP, roles))
    graph = build_uv_graph(plan.context, plan.binding, solve_quilts(plan, structural_rows=True)[0], quilt_plan=plan)
    contacts = {c.sides[0].use.chain_id for c in plan.binding.contacts}
    joins = [n for n in graph["nodes"] if n["attrs"].get("proposal") == "JOIN_BEVELS"]
    assert Counter(n["state"] for n in joins if n["attrs"]["decision"]["missing"]
                   and contacts.issuperset(n["attrs"]["decision"]["missing"])) == states


def test_a_wall_comes_off_with_its_bevels_and_all_the_strips_leave_the_junctions():
    source = _bevelled_room()
    own = _planned(*_filtered(source, infer=True))
    strips, nodes, _ = _attached(own)
    edges = {face: set(ref.edge_ids) for face, ref in source.faces.items()}
    for wall in source.faces.keys() - strips.keys() - nodes.keys():
        group = {wall, *(strip for strip in strips if edges[strip] & edges[wall])}
        plan = _planned(*_filtered(_word(source, dict.fromkeys(group, 1)), infer=True))
        rails, contacts, apart = _attached(plan)
        assert len(group) == 5 and all(rails.values()) and set(contacts.values()) == {1} and not apart
        assert frozenset(group) in _quilts(plan)
    # Every strip, in one group or each in its own: no contact is left.
    for numbers in (dict.fromkeys(strips, 1), {face: i for i, face in enumerate(source.faces, 1)}):
        context, binding = _filtered(_word(source, numbers), infer=True)
        plan = _planned(context, binding)
        rails, contacts, apart = _attached(plan)
        assert not any(rails.values()) and not any(contacts.values()) and sorted(apart) == sorted(rails.keys() | contacts.keys())
        assert {frozenset((node,)) for node in nodes} <= set(_quilts(plan))
    # The junctions in one group and the strips in none: only the junctions leave.
    plan = _planned(*_filtered(_word(source, dict.fromkeys(nodes, 1)), infer=True))
    rails, contacts, apart = _attached(plan)
    assert rails == strips and not any(contacts.values()) and sorted(apart) == sorted(nodes)


# --------------------------------------------------------------------------- beside the other words and the other button


def test_the_word_and_the_straight_edges_are_both_heard():
    source = make_capped_decagon_prism_odd_strips_source()
    marks = tuple(SourceMark(STRAIGHT, edge) for edge in source.edges)
    wall, = (p for p in _filtered(source)[0].topology_snapshot.patches.values() if "f0" in p.source_face_ids)
    alone = [_filtered(mesh)[0].filter_snapshot for mesh in
             (_word(source, dict.fromkeys(wall.source_face_ids, 1)), replace(source, marks=source.marks + marks))]
    context, _ = _filtered(_word(replace(source, marks=source.marks + marks), dict.fromkeys(wall.source_face_ids, 1)))
    said = context.filter_snapshot
    assert said.directives == alone[0].directives != alone[1].directives
    assert said.lines == alone[1].lines and len(said.lines) > 5 and not alone[0].lines
    assert frozenset(wall.source_face_ids) in _quilts(_planned(context))


def test_move_wall_uv_cut_never_sews_a_detached_wall_back():
    """The stated behaviour today: a ring of walls with one detached is no closed belt, and the cut says so."""
    source = make_capped_square_prism_all_seams_source()
    upright = [f"e_v{i}" for i in range(4)]
    context, _ = _filtered(source)
    walls = [p.source_face_ids for p in context.topology_snapshot.patches.values()
             if sum(e in upright for f in p.source_face_ids for e in source.faces[f].edge_ids) == 2]
    assert len(walls) == 4 and all(plan_wall_cut(source, {e}).result.stitched_chain_ids for e in upright)
    refused = Counter()
    for faces, edge in product(walls, upright):
        with pytest.raises(ValueError, match="^WALL_CUT_NOT_") as error:
            plan_wall_cut(_word(source, dict.fromkeys(faces, 1)), {edge})
        beside = any(edge in source.faces[f].edge_ids for f in faces)
        refused[beside, str(error.value)] += 1
    assert refused == {(True, "WALL_CUT_NOT_BETWEEN_WALLS"): 8, (False, "WALL_CUT_NOT_A_CLOSED_BELT"): 8}
    # A wall that is detached beside the ring does not close it, and does not come along with the cut.
    ring, jamb = _window((.5,)), "jamb0"
    assert jamb in plan_wall_cut(ring, {"e_b0_t0"}).result.patch_by_source_face
    assert jamb not in plan_wall_cut(_word(ring, {jamb: 1}), {"e_b0_t0"}).result.patch_by_source_face
    # Four walls of one group are the same belt as four walls of none.
    group = _word(source, {f: 1 for faces in walls for f in faces})
    for edge in upright:
        assert plan_wall_cut(group, {edge}).result == plan_wall_cut(source, {edge}).result
