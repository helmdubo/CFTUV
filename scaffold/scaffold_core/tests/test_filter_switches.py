"""
Layer: tests

Rules:
- The two switches of the user in FilterOptions (G0 DD-55): cut_inner_corners and walls_apart.
- Where a mesh has an inner corner is read off its places and normals here, never from the code under test.
- No production logic here.
"""

from collections import defaultdict
from dataclasses import fields, replace
from itertools import product
from math import cos, hypot, pi, radians, sin
from types import SimpleNamespace

import pytest

from scaffold_core.layer_2_geometry.measures import cross, dot, length, normalize, subtract
from scaffold_core.layer_3_relations.model import DihedralKind
from scaffold_core.layer_4_features.model import (
    BevelCornerKind, BevelEvidenceSource, FeatureInstanceStatus, FeatureKind,
)
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import MEDIUM, STRONG, _mesh, make_corner_bevel_source
from scaffold_core.tests.fixtures.capped_prism import make_capped_square_prism_all_seams_source
from scaffold_core.tests.fixtures.planning import plan_bevel_joins, plan_quilts
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_bevel_joins import _corner, _orders
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.tests.test_layer_4_bevels import _permuted
from scaffold_core.tests.test_mixed_bevels import _infer
from scaffold_core.tests.test_names_decide_nothing import NAMES, named
from scaffold_core.tests.test_user_filters import _fake
from scaffold_core.tests.test_wall_belts import INNER, OUTER, _names, _single_defect
from scaffold_core.user_filters.build import build_filter_snapshot, rail_preferences
from scaffold_core.user_filters.model import (
    RULE_BEVEL_WITH_ITS_SURFACES, RULE_USER_CUT, RULE_VERTICAL_APART_FROM_HORIZONTAL, RULE_WALL_FRAME,
    FilterOptions, PatchClass, SeamDirectiveKind,
)

UP = (0., 0., 1.)
PLACES = ((0., 0.), (37., 40.))  # degrees with the up axis, metres
SPLIT, JOIN = SeamDirectiveKind.SPLIT, SeamDirectiveKind.JOIN


# --------------------------------------------------------------------------- the meshes


def _thick_room():
    """Walls with a thickness on an L-shaped plan: an outer ring, an inner ring, a rim below and one above."""
    rings = {"o": ((0, 0), (6, 0), (6, 3), (3, 3), (3, 6), (0, 6)),
             "i": ((.3, .3), (5.7, .3), (5.7, 2.7), (2.7, 2.7), (2.7, 5.7), (.3, 5.7))}
    points = {f"{ring}{i}{z}": (*p, 3. * z) for ring, plan in rings.items() for i, p in enumerate(plan) for z in (0, 1)}
    faces, seams = [], []
    for i in range(6):
        j = (i + 1) % 6
        faces += [(f"o{i}0", f"o{j}0", f"o{j}1", f"o{i}1"), (f"i{j}0", f"i{i}0", f"i{i}1", f"i{j}1"),
                  (f"o{i}1", f"o{j}1", f"i{j}1", f"i{i}1"), (f"o{j}0", f"o{i}0", f"i{i}0", f"i{j}0")]
        seams += [pair for r in rings for pair in ((f"{r}{i}0", f"{r}{i}1"), (f"{r}{i}0", f"{r}{j}0"), (f"{r}{i}1", f"{r}{j}1"))]
    return _mesh("thick_room", points, faces, tuple(seams))


def _round_room(segments, *, rows=1, marked=True, outside=False):
    """Four walls, their upright corners bevelled, open above and below. Each row of walls has its own patches."""
    n = segments + 1  # the points of one corner
    plan = [(x + .3 * cos(pi * (2 + k + i / segments) / 2), y + .3 * sin(pi * (2 + k + i / segments) / 2))
            for k, (x, y) in enumerate(((.3, .3), (4.7, .3), (4.7, 3.7), (.3, 3.7))) for i in range(n)]
    points = {f"p{i}_{j}": (*p, 1.5 * j) for i, p in enumerate(plan) for j in range(rows + 1)}
    faces, seams, strengths = [], [], {}
    for i, j in product(range(4 * n), range(rows)):
        k, wall = (i + 1) % (4 * n), i % n == segments
        face = (f"p{i}_{j}", f"p{k}_{j}", f"p{k}_{j + 1}", f"p{i}_{j + 1}")
        strengths[len(faces)] = STRONG if wall else MEDIUM
        faces.append(face if outside else face[::-1])
        if wall:
            seams += [(face[0], face[3]), (face[1], face[2])] + [face[:2]] * (j > 0)
    return _mesh("round_room", points, faces, tuple(seams), strengths if marked else None)


def _bevelled_room():
    """A box seen from inside, every edge and corner of it bevelled."""
    return _cube(transform=lambda x, y, z: (-x, y, z))[0].source_snapshot


def _profile(*points, strip=None):
    """A profile (x, z) drawn along y, a seam at each of its joints; `strip` is the face with the bevel mark."""
    names = [(f"a{i}", f"b{i}") for i in range(len(points))]
    places = {name: (x, 4. * y, z) for (x, z), pair in zip(points, names) for y, name in enumerate(pair)}
    faces = [(a, b, d, c) for (a, b), (c, d) in zip(names, names[1:])]
    marks = {i: MEDIUM if i == strip else STRONG for i in range(len(faces))} if strip is not None else None
    return _mesh("profile", places, faces, tuple(names[1:-1]), marks)


def _parapet(bevel, top):
    """An inner corner whose second wall, 1 wide and 1 high, is one patch with a level top of this depth."""
    w = .2 * bevel
    plan = {"a": (1.2, 0.), "b": (w, 0.), "c": (0., w), "d": (0., w + 1.)}
    points = {name + z: (*place, float(z)) for name, place in plan.items() for z in "01"}
    points.update(e=(-top, w, 1.), f=(-top, w + 1., 1.))
    s = "c" if bevel else "b"
    faces = [("a0", "b0", "b1", "a1"), (s + "0", "d0", "d1", s + "1"), (s + "1", "d1", "f", "e")]
    faces += [("b0", "c0", "c1", "b1")] * bevel
    return _mesh("parapet", points, faces, (("b0", "b1"), ("c0", "c1"))[:1 + bevel],
                 {0: STRONG, 1: STRONG, 2: STRONG, 3: MEDIUM} if bevel else None)


def _groove(left, right=None):
    """Walls folded toward each other over a line (x, z), or over the two rails of a marked bevel between them.

    Each piece of a line has a wall of its own. A wall leans out of the plane of the lines by about 27 degrees.
    """
    lines = left, right or left
    names = [[f"{side}{i}" for i in range(len(left))] for side in ("lr" if right else "ll")]
    points = {name: (x, 0., z) for row, line in zip(names, lines) for name, (x, z) in zip(row, line)}
    faces, seams = [], {}
    for side, row, line in zip((1, -1), names, lines):
        for a, b, (x, z), (u, w) in zip(row, row[1:], line, line[1:]):
            out, up = side * (z - w) / hypot(u - x, w - z), side * (u - x) / hypot(u - x, w - z)
            points.update({f"far{side}{a}": (x + out, .5, z + up), f"far{side}{b}_": (u + out, .5, w + up)})
            faces.append((b, a, f"far{side}{a}", f"far{side}{b}_")[::side])
            seams[a, b] = True
    strengths = dict.fromkeys(range(len(faces)), STRONG)
    if right:
        l, r = names
        strengths.update(dict.fromkeys(range(len(faces), len(faces) + len(l) - 1), MEDIUM))
        faces += [(l[i], l[i + 1], r[i + 1], r[i]) for i in range(len(l) - 1)]
    return _mesh("groove", points, faces, tuple(seams), strengths)


# --------------------------------------------------------------------------- what the mesh and the plan say


def _folds(source, up=UP):
    """Every fold between two faces: is it concave, are both faces walls, is it upright itself."""
    at, sides, folds = {k: v.position for k, v in source.vertices.items()}, defaultdict(list), {}
    for face in source.faces.values():
        a, *ring = (at[v] for v in face.vertex_ids)
        turns = [cross(subtract(b, a), subtract(c, a)) for b, c in zip(ring, ring[1:])]
        normal = normalize(tuple(map(sum, zip(*turns))))
        centre = tuple(sum(c) / len(face.vertex_ids) for c in zip(a, *ring))
        for edge in face.edge_ids:
            sides[edge].append((normal, centre))
    for edge, ((n, _), (m, centre)) in ((e, s) for e, s in sides.items() if len(s) == 2):
        a, b = (at[v] for v in source.edges[edge].vertex_ids)
        ahead, along = dot(n, subtract(centre, a)), subtract(b, a)
        if abs(ahead) > 1e-3:  # the other face lies before this one or behind it
            folds[edge] = SimpleNamespace(concave=ahead > 0, walls=max(abs(dot(n, up)), abs(dot(m, up))) < .7,
                                          upright=abs(dot(along, up)) > .71 * length(along))
    return folds


def _corners(source, up=UP):
    """The upright folds of two walls: the inner corners and the outer ones."""
    folds = {e: f.concave for e, f in _folds(source, up).items() if f.walls and f.upright}
    return {e for e, concave in folds.items() if concave}, {e for e, concave in folds.items() if not concave}


def _filtered(source, up=UP, infer=False, **switches):
    """Pass 3 with the switches; `infer` reads the bevels from the seams."""
    context, binding = run_pass_1_relations(run_pass_0(source)), None
    if infer:
        binding = _infer(context)
        context = replace(context, bound_bevel_roles=binding.feature_roles)
    return run_pass_3_filters(run_pass_2_features(context), FilterOptions(up, **switches)), binding


def _planned(context, binding=None):
    plan = plan_quilts(context, binding)
    solve_quilts(plan, structural_rows=True)
    return plan


def _edges(context, chains):
    return {e for chain in chains for e in context.topology_snapshot.chains[chain].source_edge_ids}


def _cut(context):
    """The source edges the filter cuts by the word of the user."""
    return _edges(context, (d.chain_id for d in context.filter_snapshot.directives if d.by_user))


def _sewn(plan):
    return _edges(plan.context, plan.topology.stitched_chain_ids)


def _rails(context):
    """The Chains of the two rails of every accepted strip with a wall on both sides."""
    walls = {c.patch_id for c in context.filter_snapshot.patch_classes if c.patch_class is PatchClass.VERTICAL}
    use = context.topology_snapshot.patch_chains
    return [tuple({use[u].chain_id for u in rail} for rail in (b.rail_a_patch_chain_ids, b.rail_b_patch_chain_ids))
            for b in context.feature_snapshot.bevels
            if b.kind is FeatureKind.BEVEL_STRIP and b.status is FeatureInstanceStatus.ACCEPTED
            and walls.issuperset(b.rail_a_neighbour_patch_ids + b.rail_b_neighbour_patch_ids)]


def _directives(context):
    return {(d.kind, d.rule) for d in context.filter_snapshot.directives}


# --------------------------------------------------------------------------- cut_inner_corners


def test_the_defaults_are_as_before_and_the_switches_come_last():
    assert [(f.name, f.default) for f in fields(FilterOptions)][2:] == [("walls_apart", True), ("cut_inner_corners", False)]
    for source in (_thick_room(), _round_room(1)):
        assert not _cut(_filtered(source)[0])


def test_every_inner_corner_of_a_thick_room_is_cut_and_every_outer_one_sewn():
    source, found = _thick_room(), []
    within = {v.position for k, v in source.vertices.items() if k.startswith("i")}
    for (degrees, offset), still in product(PLACES, [*_orders(source), _permuted(source, 3)[0]]):
        mesh, up = moved(still, degrees, offset), turned(UP, degrees)
        inner, outer = _corners(mesh, up)
        assert (len(inner), len(outer)) == (6, 6)
        context, _ = _filtered(mesh, up, cut_inner_corners=True)
        assert _cut(context) == inner
        assert _sewn(_planned(context)) & (inner | outer) == outer
        found.append({frozenset(still.vertices[v].position for v in still.edges[e].vertex_ids) for e in inner})
    assert sum(corner <= within for corner in found[0]) == 5
    assert len(found) == 12 and all(places == found[0] for places in found)


@pytest.mark.parametrize("source, concave", [
    (make_capped_square_prism_all_seams_source(), 0),
    (_profile((.5, 0), (0, 2), (.5, 4)), 1),  # two leaning walls, their joint is level
    (_profile((.5, 0), (.05, 1.8), (.05, 2.2), (.5, 4), strip=1), 2),  # the same with a bevel
    (_profile((0, 0), (0, 3), (.6, 3), (.6, 3.5)), 1),  # a wall, the soffit of its cornice, the face of the cornice
], ids=("cube", "leaning walls", "leaning walls with a bevel", "cornice"))
def test_a_joint_that_is_no_inner_corner_of_walls_is_left_alone(source, concave):
    assert sum(fold.concave for fold in _folds(source).values()) == concave and not _corners(source)[0]
    contexts = [_filtered(source, cut_inner_corners=on)[0] for on in (False, True)]
    assert len(_rails(contexts[1])) == (concave == 2)
    assert contexts[0].filter_snapshot.directives == contexts[1].filter_snapshot.directives
    assert not _cut(contexts[1])


@pytest.mark.parametrize("top, kind, cut", [
    (.5, PatchClass.VERTICAL, True), (1., PatchClass.UNRESOLVED, False), (2., PatchClass.HORIZONTAL, False)])
@pytest.mark.parametrize("bevel", [False, True])
def test_only_a_patch_with_the_class_of_a_wall_has_an_inner_corner(bevel, top, kind, cut):
    source = _parapet(bevel, top)
    assert len(_corners(source)[0]) == 1 + bevel
    before, context = (_filtered(source, cut_inner_corners=on)[0] for on in (False, True))
    kinds = [c.patch_class for c in context.filter_snapshot.patch_classes if not c.is_bevel]
    assert sorted(kinds) == sorted([kind, PatchClass.VERTICAL])
    assert sum(b.corner_kind is BevelCornerKind.CONCAVE for b in context.feature_snapshot.bevels) == bevel
    assert len(_cut(context)) == cut
    assert cut or context.filter_snapshot.directives == before.filter_snapshot.directives


@pytest.mark.parametrize("segments, rows", [(1, 1), (3, 1), (1, 2), (3, 2)])
def test_a_marked_bevel_in_an_inner_corner_is_cut_along_one_whole_rail(segments, rows):
    source = _round_room(segments, rows=rows)
    inner, outer = _corners(source)
    corners = len(inner) / (rows * (segments + 1))
    assert corners == 4 and not outer
    context, _ = _filtered(source, cut_inner_corners=True)
    sewn, cut = _sewn(_planned(context)), _cut(context)
    rails = [[_edges(context, rail) for rail in strip] for strip in _rails(context)]
    assert len(rails) == corners and all(len(rail) == rows for strip in rails for rail in strip)
    for strip in rails:
        (off,), (on,) = ([rail for rail in strip if bool(rail & cut) is said] for said in (True, False))
        assert off <= cut and not off & sewn and on <= sewn
    assert len(cut) == corners * rows
    # The same corners seen from outside keep both rails.
    outside, _ = _filtered(_round_room(segments, rows=rows, outside=True), cut_inner_corners=True)
    assert len(_rails(outside)) == 4 and not _cut(outside)


def test_a_bevel_read_from_the_seams_is_cut_the_same_and_its_contacts_never():
    source = _bevelled_room()
    inner, outer = _corners(source)
    assert len(inner) == 2 * 4 and not outer
    context, binding = _filtered(source, infer=True, cut_inner_corners=True)
    assert {b.source for b in context.feature_snapshot.bevels} == {BevelEvidenceSource.SEAM_NETWORK}
    assert (len(binding.strips), len(binding.junctions)) == (12, 8)
    contacts = _edges(context, (s.use.chain_id for c in binding.contacts for s in c.sides))
    plan = _planned(context, binding)
    sewn, cut = _sewn(plan), _cut(context)
    upright = [strip for strip in _rails(context) if _edges(context, strip[0] | strip[1]) <= inner]
    assert len(contacts) == 24 and len(upright) == 4 == len(cut)
    assert cut < inner and not cut & contacts and not cut & sewn
    assert all(len(_edges(context, strip[0] | strip[1]) & sewn) == 1 for strip in upright)
    assert not [note for note in plan.notes if "BEVEL_JOIN" in note]


@pytest.mark.parametrize("segments", [1, 3])
def test_a_bevel_without_a_mark_or_a_junction_is_a_narrow_wall_cut_on_both_sides(segments):
    """The stated limit: such a strip has no role, and each of its two joints is an inner corner of two walls."""
    source = _round_room(segments, marked=False)
    context, _ = _filtered(source, cut_inner_corners=True)
    assert not context.feature_snapshot.bevels
    cut = _cut(context)
    assert len(cut) == 8 and cut <= _corners(source)[0] and not cut & _sewn(_planned(context))
    without_layer_4 = replace(context, feature_snapshot=None)
    assert _cut(run_pass_3_filters(without_layer_4, FilterOptions(UP, cut_inner_corners=True))) == cut


JUNCTION = dict(kind=FeatureKind.BEVEL_JUNCTION, corner_kind=BevelCornerKind.UNDEFINED,  # Layer 4 gives it no rails
                rail_a_patch_chain_ids=(), rail_b_patch_chain_ids=(), rail_a_neighbour_patch_ids=(), rail_b_neighbour_patch_ids=())


@pytest.mark.parametrize("change, cut", [
    (dict(rail_a_neighbour_patch_ids=()), 3),
    (dict(rail_b_neighbour_patch_ids=()), 3),
    (dict(corner_kind=BevelCornerKind.MIXED), 3),
    (dict(corner_kind=BevelCornerKind.CONVEX), 3),
    (dict(status=FeatureInstanceStatus.SUPPRESSED), 5),  # no bevel: a narrow wall
    (JUNCTION, 3),  # a bevel still, and no wall
])
def test_a_strip_that_is_no_accepted_inner_corner_of_two_walls_is_not_cut(change, cut):
    context, _ = _filtered(_round_room(1))
    first, *others = context.feature_snapshot.bevels
    assert len(others) == 3
    for bevels, count in (((first, *others), 4), ((replace(first, **change), *others), cut)):
        features = replace(context.feature_snapshot, bevels=bevels)
        assert len(_cut(run_pass_3_filters(replace(context, feature_snapshot=features),
                                           FilterOptions(UP, cut_inner_corners=True)))) == count


@pytest.mark.parametrize("left, right, level", [
    (((0, 0), (0, 2), (0, 4)), ((1, 0), (1, 2), (1, 4)), 0),
    (((0, 0), (0, 2), (-2, 2.2)), ((1, 0), (1, 2), (1, 4)), 1),  # one Chain of one rail
    (((0, 0), (0, 2), (0, 4)), ((1, 0), (1, 2), (3, 2.2)), 1),
    (((0, 0), (-2, .2)), ((1, 0), (1, 2)), 1),  # one whole rail
    (((0, 0), (0, 2)), ((1, 0), (3, .2)), 1),
])
def test_a_bevel_is_cut_only_when_every_chain_of_both_rails_is_steep(left, right, level):
    source = _groove(left, right)
    folds, pieces = _folds(source).values(), len(left) - 1
    assert len(folds) == 2 * pieces and all(fold.concave and fold.walls for fold in folds)
    assert sum(not fold.upright for fold in folds) == level
    context, _ = _filtered(source, cut_inner_corners=True)
    (a, b), = _rails(context)
    assert len(a) == len(b) == pieces and context.feature_snapshot.bevels[0].corner_kind is BevelCornerKind.CONCAVE
    assert len(_cut(context)) == (0 if level else pieces)


@pytest.mark.parametrize("angle, cut", [(30., True), (50., True), (70., False)])
@pytest.mark.parametrize("bevel", [False, True])
def test_a_joint_is_steep_against_the_angle_of_the_classes(bevel, angle, cut):
    climb = cos(radians(60.)), sin(radians(60.))
    source = _groove(((0, 0), climb), ((1.5, 0), (1.5 + climb[0], climb[1])) if bevel else None)
    context, _ = _filtered(source, horizontal_angle_degrees=angle, cut_inner_corners=True)
    assert sum(fold.concave for fold in _folds(source).values()) == 1 + bevel
    kinds = [c.patch_class for c in context.filter_snapshot.patch_classes if not c.is_bevel]
    assert kinds == [PatchClass.VERTICAL] * 2 and len(_rails(context)) == bevel
    assert len(_cut(context)) == cut


@pytest.mark.parametrize("climb, cut", [(44.9, 0), (45., 0), (45.1, 1)])
@pytest.mark.parametrize("bevel", [False, True])
def test_a_joint_at_the_angle_of_the_classes_is_not_steep_wherever_the_mesh_lies(bevel, climb, cut):
    x, z = 2 * cos(radians(climb)), 2 * sin(radians(climb))
    source = _groove(((0, 0), (x, z)), ((1.5, 0), (1.5 + x, z)) if bevel else None)
    found = []
    for degrees, offset in product(range(0, 360, 13), (0., 7., 40.)):
        context, _ = _filtered(moved(source, degrees, offset), turned(UP, degrees), cut_inner_corners=True)
        kinds = [c.patch_class for c in context.filter_snapshot.patch_classes if not c.is_bevel]
        assert kinds == [PatchClass.VERTICAL] * 2 and len(_rails(context)) == bevel
        found.append(len(_cut(context)))
    assert len(found) == 84 and set(found) == {cut}


def test_the_rail_is_the_one_whose_chain_comes_first_in_layer_1():
    source, sides = _round_room(1, rows=2), set()
    rows = {}
    for order, still in enumerate(_orders(source)):
        for (degrees, offset), how in product(PLACES, NAMES):
            mesh = named(moved(still, degrees, offset), how)
            context, _ = _filtered(mesh, turned(UP, degrees), cut_inner_corners=True)
            place, cut = list(context.topology_snapshot.chains).index, _cut(context)
            strips = _rails(context)
            assert len(strips) == 4
            for a, b in strips:
                first, other = (a, b) if min(map(place, a)) < min(map(place, b)) else (b, a)
                assert _edges(context, first) <= cut and not _edges(context, other) & cut
                sides.add(first is a)
            row = {edge: i for i, edge in enumerate(mesh.edges)}
            rows.setdefault(order, []).append({row[e] for e in cut})
    assert sides == {True, False} and len(rows) == 5
    assert all(len(found) == 6 and all(other == found[0] for other in found) for found in rows.values())


@pytest.mark.parametrize("walls_apart", [True, False])
def test_the_word_of_the_user_comes_before_the_frame_of_the_walls(walls_apart):
    top, geometry, relations, features = _fake({"a": (1., 0., 0.), "b": (0., 1., 0.)}, [("s", "a", "b")])
    top.patches.update(dict.fromkeys(top.patches, SimpleNamespace(loop_ids=("outside",))))
    geometry.chain_facts = {"s": SimpleNamespace(chord_direction=UP)}
    seam = relations.patch_adjacencies["a0"]
    seam.dihedral_kind = DihedralKind.CONCAVE
    seam.segment_dihedrals = (SimpleNamespace(first_normal=UP, second_normal=UP, axis=(1., 0., 0.)),)
    for switch, rule in ((False, RULE_WALL_FRAME), (True, RULE_USER_CUT)):
        said, = build_filter_snapshot(top, geometry, relations, features,
                                      FilterOptions(UP, walls_apart=walls_apart, cut_inner_corners=switch)).directives
        assert (said.kind, said.rule, said.by_user) == (SPLIT, rule, switch)


def test_a_wall_belt_stays_when_the_hinges_of_its_inner_ring_are_cut():
    context = _single_defect()
    seams, _ = _names(context)
    assert _corners(context.source_snapshot) == tuple(_edges(context, map(seams.get, ring)) for ring in (INNER, OUTER))
    context = run_pass_3_filters(context, FilterOptions(UP, cut_inner_corners=True))
    assert {d.chain_id for d in context.filter_snapshot.directives} == {seams[name] for name in INNER}
    plan = _planned(context)
    assert sum(p.scope.kind == "WALL_BELT" for p in plan.accepted) == 1 and len(plan.walls) == 1
    sewn = plan.topology.stitched_chain_ids
    assert {name for name in OUTER + INNER if seams[name] in sewn} == {"a1", "a2", "a3"}


# --------------------------------------------------------------------------- walls_apart


@pytest.mark.parametrize("source, infer, splits", [
    (make_capped_square_prism_all_seams_source(), False, 8),
    (_bevelled_room(), True, 0),  # its bevels lie at 45 degrees and have no class: the plan of the bevels splits
], ids=("cube", "bevelled room"))
def test_without_walls_apart_a_box_is_one_quilt(source, infer, splits):
    apart, together = (_filtered(source, infer=infer, walls_apart=on) for on in (True, False))
    said = [(d.kind, d.rule) for d in apart[0].filter_snapshot.directives]
    assert said == [(SPLIT, RULE_VERTICAL_APART_FROM_HORIZONTAL)] * splits
    assert not together[0].filter_snapshot.directives
    assert together[0].filter_snapshot.patch_classes == apart[0].filter_snapshot.patch_classes
    assert [len(_planned(*said).topology.assembly.islands) for said in (apart, together)] == [3, 1]


@pytest.mark.parametrize("concave", [False, True])
def test_without_walls_apart_a_marked_bevel_beside_a_wall_and_a_floor_has_no_split(concave):
    source = make_corner_bevel_source(concave=concave)
    apart, together = (_filtered(source, walls_apart=on)[0] for on in (True, False))
    joined = RULE_BEVEL_WITH_ITS_SURFACES
    assert [(d.kind, d.rule) for d in apart.filter_snapshot.directives].count((JOIN, joined)) == 1
    assert _directives(apart) == {(JOIN, joined), (SPLIT, RULE_VERTICAL_APART_FROM_HORIZONTAL)}
    # The seam of the wall has no directive at all: the bevel and the wall have two classes.
    assert together.filter_snapshot.directives == tuple(d for d in apart.filter_snapshot.directives if d.kind is JOIN)


def test_without_walls_apart_a_rail_may_hold_a_wall_and_a_floor():
    source = make_corner_bevel_source(rows=3, marked=False)
    points = {k: replace(source.vertices[k], position=(.3, y, -1.8)) for k, y in (("p0_2", 2.), ("p0_3", 3.))}
    context, binding = _corner(cuts=("e1", "e11"), source=replace(source, vertices={**source.vertices, **points}))
    strip, = binding.strips
    kinds = {c.patch_id: c.patch_class for c in context.filter_snapshot.patch_classes}
    assert {kinds[r.opposite.patch_id] for r in strip.rail_a} == {PatchClass.HORIZONTAL, PatchClass.VERTICAL}
    with pytest.raises(ValueError, match=f"^BEVEL_JOIN_INCOMPATIBLE_SIDE {strip.patch.id}$"):
        plan_bevel_joins(context, binding)
    together = run_pass_3_filters(context, FilterOptions(UP, walls_apart=False))
    rails = {r.use.chain_id for r in strip.rail_a + strip.rail_b}
    assert len(rails) == 4
    said = plan_bevel_joins(together, binding).filter_snapshot.directives
    assert {d.chain_id for d in said} == rails and {(d.kind, d.rule) for d in said} == {(JOIN, RULE_BEVEL_WITH_ITS_SURFACES)}
    _planned(together, binding)


def test_a_rail_beside_a_patch_without_a_class_is_refused_with_or_without_walls_apart():
    for walls_apart in (True, False):
        with pytest.raises(ValueError, match="^BEVEL_JOIN_OWNER strip$"):
            rail_preferences("strip", (("wall",), ("unknown",)), {"wall": PatchClass.VERTICAL}, walls_apart)


def test_a_neighbour_between_two_classes_has_no_voice():
    classes = {"wall": PatchClass.VERTICAL, "floor": PatchClass.HORIZONTAL, "bent": PatchClass.UNRESOLVED}

    def joined(a, b, walls_apart=True):
        return rail_preferences("strip", (tuple(a.split()), tuple(b.split())), classes, walls_apart)[0]

    # Not the rule that prefers a floor: a belt may still open at the wall.
    assert rail_preferences("strip", (("wall",), ("bent",)), classes, True)[1] == RULE_BEVEL_WITH_ITS_SURFACES
    assert joined("wall", "bent") == joined("floor", "bent") == (True, False) and joined("bent", "wall") == (False, True)
    assert joined("bent", "bent") == joined("wall bent", "wall") == (True, True) and joined("wall bent", "floor") == (False, True)
    assert joined("wall", "bent", False) == joined("wall floor", "bent", False) == (True, True)
    with pytest.raises(ValueError, match="^BEVEL_JOIN_INCOMPATIBLE_SIDE strip$"):
        joined("wall floor", "bent")


# --------------------------------------------------------------------------- both


@pytest.mark.parametrize("source, infer", [(_round_room(1), False), (_round_room(3, rows=2), False), (_bevelled_room(), True)],
                         ids=("marked", "compound rails", "read from the seams"))
def test_with_both_switches_a_bevelled_room_is_planned_and_solved(source, infer):
    context, binding = _filtered(source, infer=infer, walls_apart=False, cut_inner_corners=True)
    assert {d.rule for d in context.filter_snapshot.directives if d.kind is SPLIT} == {RULE_USER_CUT}
    sewn, cut = _sewn(_planned(context, binding)), _cut(context)
    upright = [[_edges(context, rail) for rail in strip] for strip in _rails(context)
               if _edges(context, strip[0] | strip[1]) <= _corners(source)[0]]
    assert len(upright) == 4
    assert all(sorted((rail <= cut, rail <= sewn) for rail in strip) == [(False, True), (True, False)] for strip in upright)
