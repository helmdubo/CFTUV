"""
Layer: tests

Rules:
- Compare early refusals against full binding and join decisions.
- An unresolved component keeps the ordinary pipeline and its topology.
"""

from collections import Counter
from dataclasses import replace
from itertools import pairwise
from math import cos, radians, sin, sqrt
from unittest.mock import patch

import pytest

from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.pipeline import passes
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.bevel_joins import check_bevel_joins
from scaffold_core.pipeline.quilt_plan import prepare_quilts
from scaffold_core.tests.fixtures.planning import plan_bevel_joins
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_bevel_joins import _apart, _cross, _cubed, _inner, _planned, _sewn
from scaffold_core.user_filters.model import (
    RULE_BEVEL_WITH_ITS_SURFACES, RULE_WALL_FRAME, FilterOptions, SeamDirective, SeamDirectiveKind,
)


def _request(binding):
    def sides(strip):
        return tuple(tuple(s.edge_id for s in side) for side in (strip.rail_a, strip.rail_b, strip.start, strip.end))

    contacts = tuple((c.strip_index, c.junction_index, tuple(s.edge_id for s in c.sides)) for c in binding.contacts)
    return dict(strips=tuple(frozenset(s.patch.source_face_ids) for s in binding.strips), contacts=contacts,
                junctions=tuple(frozenset(p.source_face_ids) for p in binding.junctions),
                rails=tuple(("OPEN", *sides(s)) for s in binding.strips))


def test_uncovered_junction_stops_before_geometry_but_four_supported_sides_reuse_topology():
    full, binding = _cross()
    source = full.source_snapshot
    incomplete = replace(binding, strips=binding.strips[:-1], contacts=binding.contacts[:-1])
    with pytest.raises(ValueError, match="BEVEL_JOIN_INCOMPLETE") as expected:
        plan_bevel_joins(full, incomplete)
    with patch.object(passes, "build_geometry_facts", wraps=passes.build_geometry_facts) as geometry:
        first, failures = passes.prepare_inferred_joins(source, [_request(incomplete)])
        assert first is None and list(map(str, failures)) == [str(expected.value)]
        geometry.assert_not_called()

    with patch.object(passes, "build_topology_snapshot", wraps=passes.build_topology_snapshot) as topology:
        first, failures = passes.prepare_inferred_joins(source, [_request(binding)])
        topology.assert_called_once_with(source)
    assert not failures and first.topology_snapshot == full.topology_snapshot
    assert passes.run_pass_1_relations(first).relation_snapshot == full.relation_snapshot


def test_an_uncovered_junction_does_not_mask_a_missing_rail():
    grid = make_quad_grid_source(3, 1)
    source = replace(grid, marks=tuple(SourceMark(SourceMarkKind.SEAM, e) for e in grid.edges))
    request = dict(strips=(frozenset({"f0"}),), junctions=(frozenset({"f1"}),),
                   rails=(("OPEN", ("e0",), ("e2",), ("e1",), ("e3",)),), contacts=((0, 0, ("e1",)),))
    first, failures = passes.prepare_inferred_joins(source, [request])
    assert not failures
    base = passes.run_pass_1_relations(first)
    binding = bind_bevels(base, **request)
    full = passes.run_pass_3_filters(passes.run_pass_2_features(base), FilterOptions((0, 0, 1)))
    with pytest.raises(ValueError, match="BEVEL_JOIN_MISSING_SIDE patch:seed:f0"):
        plan_bevel_joins(full, binding)


def _split():
    return dict(strips=(frozenset(("f0", "f1")),), junctions=(frozenset(("f2",)),),
                rails=(("OPEN", ("e0", "e4"), ("e2", "e6"), ("e3",), ("e5",)),), contacts=((0, 0, ("e5",)),))


def test_virtual_seam_splits_a_strip_without_poisoning_the_clean_retry_or_a_second_component():
    source = make_quad_grid_source(6, 1)
    marks = tuple(SourceMark(SourceMarkKind.SEAM, e) for e in ("e5", "e8", "e11", "e14"))
    clean = replace(source, marks=marks)
    proposed = replace(clean, marks=marks + (SourceMark(SourceMarkKind.USER, "e1"),))
    split = _split()
    other = dict(strips=(frozenset({"f4"}),), junctions=(frozenset({"f5"}),),
                 rails=(("OPEN", ("e13",), ("e15",), ("e11",), ("e14",)),), contacts=((0, 0, ("e14",)),))
    full = passes.run_pass_1_relations(passes.run_pass_0(proposed))
    with pytest.raises(ValueError, match="BEVEL_BIND_PATCH_SPLIT") as expected:
        bind_bevels(full, **split)
    first, failures = passes.prepare_inferred_joins(proposed, [split])
    assert first is None and list(map(str, failures)) == [str(expected.value)]

    first, failures = passes.prepare_inferred_joins(proposed, [split, other])
    assert not failures and first.topology_snapshot == full.topology_snapshot
    retry = passes.run_pass_1_relations(passes.run_pass_0(clean))
    assert not retry.bound_bevel_roles and retry.source_snapshot.marks == marks
    assert len(retry.topology_snapshot.patches) == len(full.topology_snapshot.patches) - 1
    assert retry.relation_snapshot != full.relation_snapshot


def test_a_split_role_cannot_hide_a_blocking_loop_error():
    grid = make_quad_grid_source(4, 1)
    face = grid.faces["f2"]
    reversed_face = replace(face, vertex_ids=face.vertex_ids[:1] + face.vertex_ids[:0:-1],
                            edge_ids=face.edge_ids[::-1])
    source = replace(grid, faces={**grid.faces, "f2": reversed_face},
                     marks=(SourceMark(SourceMarkKind.SEAM, "e1"),))
    first, failures = passes.prepare_inferred_joins(source, [_split()])
    assert not failures and first.diagnostics.has_blocking
    assert first.diagnostics == passes.run_pass_0(source).diagnostics


def _long_cross(quarter=0, side=0, bend=0., cut=True, short=False, each=1, row=None):
    """Four strips of two faces on one junction, in a flat grid of five by five. One of the eight rails is under test.

    `cut` parts the surface beside it, so it is two Chains; `bend` lifts it there; `cut=False` leaves it one Chain. With
    `short` its strip has one face, and the other lies with the surface: one Chain runs along the rail and the end.
    `each`: the edges of each of the two Chains. `row`: how many edges from the outer end the bend lies, if not at the cut.
    """
    m = 2 * each
    grid = make_quad_grid_source(2 * m + 1, 2 * m + 1)
    edges = {frozenset(e.vertex_ids): k for k, e in grid.edges.items()}
    faces = {frozenset(f.vertex_ids): k for k, f in grid.faces.items()}

    def at(n, x, y):
        for _ in range(n):
            x, y = 2 * m + 1 - y, x
        return f"v{x}_{y}"

    def line(n, *points):
        return tuple(edges[frozenset((at(n, *p), at(n, *q)))] for p, q in pairwise(points))

    def face(n, x, y):
        return faces[frozenset(at(n, x + i, y + j) for i in (0, 1) for j in (0, 1))]

    rows, strips = [], []
    for n in range(4):
        first = int(short and n == quarter)
        rows.append(("OPEN", *(line(n, *((x, y) for y in range(first, m + 1))) for x in (m, m + 1)),
                     line(n, (m, first), (m + 1, first)), line(n, (m, m), (m + 1, m))))
        strips.append(frozenset(face(n, m, y) for y in range(first, m)))
    seams = {e for row in rows for part in row[1:] for e in part}
    if short:
        seams.update(line(quarter, (m + 1 - side, 0), (m + 1 - side, 1)))
    if cut:
        seams.update(line(quarter, *((x + (m + 1) * side, each) for x in range(m + 1))))
    middle = at(quarter, m + side, each if row is None else row)
    x, y, _ = grid.vertices[middle].position
    source = replace(grid, vertices={**grid.vertices, middle: replace(grid.vertices[middle], position=(x, y, bend))},
                     marks=tuple(SourceMark(SourceMarkKind.SEAM, e) for e in sorted(seams)))
    request = dict(strips=tuple(strips), junctions=(frozenset({face(0, m, m)}),), rails=tuple(rows),
                   contacts=tuple((i, 0, row[4]) for i, row in enumerate(rows)))
    return source, request


def _early(source, *requests):
    """What is refused before the geometry is measured."""
    with patch.object(passes, "build_geometry_facts", wraps=passes.build_geometry_facts) as geometry:
        first, failures = passes.prepare_inferred_joins(source, requests)
    assert geometry.called is (first is not None) is not failures
    return list(map(str, failures))


def _sewn_chains(source, request, quarter, side):
    """The whole way: how many Chains of the rail under test are sewn."""
    base = passes.run_pass_1_relations(passes.run_pass_0(source))
    binding = bind_bevels(base, **request)
    full = passes.run_pass_3_filters(passes.run_pass_2_features(replace(base, bound_bevel_roles=binding.feature_roles)),
                                     FilterOptions((0, 0, 1)))
    strip = binding.strips[quarter]
    return len({s.use.chain_id for s in (strip.rail_a, strip.rail_b)[side]} & _sewn(_planned(full, binding)[1]))


RAILS = [(quarter, side) for quarter in range(4) for side in (0, 1)]


@pytest.mark.parametrize("quarter,side", RAILS)
def test_a_rail_that_turns_from_chain_to_chain_is_refused_before_geometry_and_a_straight_one_is_sewn(quarter, side):
    for bend in (6e-5, 1.):  # the turn is twice the bend, the tolerance is 1e-4
        source, request = _long_cross(quarter, side, bend)
        with pytest.raises(ValueError, match="^BEVEL_JOIN_INCOMPATIBLE_SIDE patch:seed:") as whole:
            _sewn_chains(source, request, quarter, side)
        assert _early(source, request) == [str(whole.value)]
    for bend in (0., 4e-5):
        source, request = _long_cross(quarter, side, bend)
        assert not _early(source, request) and _sewn_chains(source, request, quarter, side) == 2


@pytest.mark.parametrize("quarter,side", RAILS)
def test_the_turn_is_read_where_the_two_chains_meet_and_not_inside_one_of_them(quarter, side):
    for bend, row, refused in ((.001, None, True), (.001, 0, False)):
        source, request = _long_cross(quarter, side, bend, each=2, row=row)
        assert [text.split()[0] for text in _early(source, request)] == ["BEVEL_JOIN_INCOMPATIBLE_SIDE"] * refused
        if refused:
            with pytest.raises(ValueError, match="^BEVEL_JOIN_INCOMPATIBLE_SIDE patch:seed:"):
                _sewn_chains(source, request, quarter, side)
        else:
            assert _sewn_chains(source, request, quarter, side) == 2


@pytest.mark.parametrize("quarter,side", RAILS)
def test_a_rail_on_a_part_of_a_chain_is_refused_before_geometry_and_a_bent_one_of_one_chain_is_sewn(quarter, side):
    source, request = _long_cross(quarter, side, cut=False, short=True)
    with pytest.raises(ValueError, match=f"^BEVEL_JOIN_PARTIAL_SIDE patch:seed:f[0-9]+ RAIL_{'AB'[side]}$") as whole:
        _sewn_chains(source, request, quarter, side)
    assert _early(source, request) == [str(whole.value)]
    source, request = _long_cross(quarter, side, bend=.001, cut=False)  # twenty tolerances
    assert not _early(source, request) and _sewn_chains(source, request, quarter, side) == 1


@pytest.mark.parametrize("corner", range(4))
def test_the_corner_a_face_starts_with_does_not_decide(corner):
    """A loop of a patch starts at the first side of its first face, so it may start inside the rail."""
    for quarter, side in RAILS:
        for bend in (0., 1.):
            source, request = _long_cross(quarter, side, bend)
            turned = {k: replace(f, vertex_ids=f.vertex_ids[corner:] + f.vertex_ids[:corner],
                                 edge_ids=f.edge_ids[corner:] + f.edge_ids[:corner]) for k, f in source.faces.items()}
            assert bool(_early(replace(source, faces=turned), request)) is bool(bend), (quarter, side)


def test_a_bent_rail_does_not_answer_for_another_network_or_for_a_named_face():
    source, request = _long_cross(bend=1.)
    named = {**request, "authored_faces": frozenset({"f2"})}
    assert len(_early(source, request, request)) == 2
    assert not _early(source, named) and not _early(source, request, named) and not _early(source, named, request)


def _far(x, y, z):
    turn = radians(37)
    return x * cos(turn) - y * sin(turn) + 60, x * sin(turn) + y * cos(turn) + 60, z


def _without(names, excluded, seams=False, transform=_far, authored=(), **switches):
    """The bevelled cube without these strips: their faces are excluded, or they are only not found. With `seams` the artist
    outlined them, without them each is one patch with its two walls."""
    base, whole = _cube(transform=transform)
    request, source = _request(whole), base.source_snapshot
    lost = frozenset(names.split())
    kept = [i for i, faces in enumerate(request["strips"]) if not faces & lost]
    assert len(kept) == len(request["strips"]) - len(lost)
    if not seams:
        rails = {e for i, sides in enumerate(request["rails"]) if i not in kept for side in sides[1:3] for e in side}
        source = replace(source, marks=tuple(m for m in source.marks if m.target_id not in rails))
    for key in ("strips", "rails"):
        request[key] = tuple(request[key][i] for i in kept)
    request["contacts"] = tuple((kept.index(i), j, edges) for i, j, edges in request["contacts"] if i in kept)
    if excluded:
        request["excluded_faces"] = lost
    if authored:
        request["authored_faces"] = frozenset(authored)
    first, failures = passes.prepare_inferred_joins(source, [request])
    base = passes.run_pass_1_relations(first or passes.run_pass_0(source))
    binding = bind_bevels(base, **request)
    return passes.run_pass_3_filters(passes.run_pass_2_features(base), FilterOptions((0, 0, 1), **switches)), binding, failures


def _tries(plan):
    return [p.evidence for p in plan.accepted if p.scope.kind == "JOIN_BEVELS" and p.evidence]


UPRIGHT = tuple(f"strip0{side}{other}" for side in (0, 1) for other in (0, 1))


@pytest.mark.parametrize("name", UPRIGHT)
def test_a_junction_beside_an_excluded_strip_keeps_its_group_and_beside_a_strip_not_found_it_does_not(name):
    """Without a seam the strip is one bent patch with its two walls. The word is the only difference of the two."""
    ctx, binding, failures = _without(name, excluded=False)
    assert [str(e).split()[0] for e in failures] == ["BEVEL_JOIN_INCOMPLETE"]
    with pytest.raises(ValueError, match="^BEVEL_JOIN_INCOMPLETE"):
        plan_bevel_joins(ctx, binding)

    ctx, binding, failures = _without(name, excluded=True)
    assert not failures and (len(binding.strips), len(binding.junctions)) == (11, 8)
    plan, _ = _planned(ctx, binding)
    assert len(plan.topology.assembly.islands) == 3 and not _apart(plan)


@pytest.mark.parametrize("name", UPRIGHT)
def test_a_junction_of_a_network_the_user_marked_ends_at_a_plain_patch_with_a_cut(name):
    """The strip is not found and nobody excluded it. The caller says all the faces of the network: its word is about them all."""
    lost, faces = frozenset(name.split()), {f for row in ("strips", "junctions") for part in _request(_cube()[1])[row] for f in part}
    ctx, binding, failures = _without(name, excluded=False, authored=faces - lost)
    assert not failures and (len(binding.strips), len(binding.junctions)) == (11, 8) and not binding.excluded_patches
    plan, decisions = _planned(ctx, binding)
    assert len(plan.topology.assembly.islands) == 3 and not _apart(plan)
    nodes, bevels = {p.id for p in binding.junctions}, {p.id for p in binding.junctions} | {s.patch.id for s in binding.strips}
    plain = {a.chain_id for a in ctx.relation_snapshot.patch_adjacencies.values()
             if len(nodes & {a.first_patch_id, a.second_patch_id}) == 1 and not {a.first_patch_id, a.second_patch_id} <= bevels}
    assert len(plain) == 2 and binding.excluded_borders == plain and not binding.excluded_places
    assert {decisions[k].directive.kind.value for k in plain} == {"SPLIT"}
    # A role on one strip alone says nothing of the junctions, unless the caller says it does.
    ctx, binding, _ = _without(name, excluded=False, authored=("strip210",))
    with pytest.raises(ValueError, match="^BEVEL_JOIN_INCOMPLETE"):
        plan_bevel_joins(ctx, binding)


def test_a_named_strip_beside_an_excluded_one_is_unwrapped():
    ctx, binding, _ = _without("strip000", excluded=True, authored=("strip010",))
    plan, _ = _planned(ctx, binding)
    assert len(binding.strips) == 11 and len(plan.topology.assembly.islands) == 3


@pytest.mark.parametrize("seams, places", [(True, 2), (False, 0)], ids=("outlined", "one patch with its walls"))
def test_the_border_to_an_excluded_strip_is_tried_last_and_only_if_the_strip_is_a_patch_of_its_own(seams, places):
    ctx, binding, _ = _without("strip000", excluded=True, seams=seams)
    plan, decisions = _planned(ctx, binding)
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    borders = {a.chain_id for a in ctx.relation_snapshot.patch_adjacencies.values()
               if {a.first_patch_id, a.second_patch_id} & {p.id for p in binding.junctions}} - contacts
    assert len(borders) == 2 and binding.excluded_borders == borders
    rows = _tries(plan)
    assert len(rows) == 8 and {k for row in rows for k in row} == contacts | (borders if places else set())
    assert sorted(map(len, rows)) == ([3] * 8 if places else [2, 2, 3, 3, 3, 3, 3, 3])
    assert all(row[-1] in borders for row in rows if set(row) & borders)
    assert {decisions[k].directive.kind.value for k in borders} == {"SPLIT"}


def test_a_junction_without_room_at_its_strips_hangs_on_the_excluded_one_or_lies_apart_by_name():
    """Round an inner corner. The strip the artist outlined holds the junction; one patch with its walls does not."""
    ctx, binding, _ = _without("strip201", excluded=True, seams=True, transform=_inner, walls_apart=False)
    plan, decisions = _planned(ctx, binding)
    hung = _sewn(decisions) & binding.excluded_borders
    assert len(hung) == 1 and not _apart(plan)
    with pytest.raises(ValueError, match="^BEVEL_JOIN_JUNCTION"):  # sewn to an ordinary patch the user did not exclude
        check_bevel_joins(plan.topology, replace(binding, excluded_places=frozenset()), notes=[])

    ctx, binding, _ = _without("strip201", excluded=True, transform=_inner)
    plan, decisions = _planned(ctx, binding)
    assert _apart(plan) == ["BEVEL_JOIN_APART patch:seed:node3"] and not _sewn(decisions) & binding.excluded_borders


@pytest.mark.parametrize("walls_apart", [True, False])
@pytest.mark.parametrize("name", [f"strip{i}{side}{other}" for i in (1, 2) for side in (0, 1) for other in (0, 1)])
def test_a_wall_and_a_floor_in_one_patch_through_an_excluded_strip_have_no_voice(name, walls_apart):
    """Such a patch leans at 45 degrees and has no class. A wall that leans so by itself still refuses the bevel."""
    ctx, binding, _ = _without(name, excluded=True, walls_apart=walls_apart)
    kinds = {c.patch_id: c.patch_class.value for c in ctx.filter_snapshot.patch_classes}
    bent, = binding.excluded_patches
    assert kinds[bent] == "UNRESOLVED" and len(ctx.topology_snapshot.patches[bent].source_face_ids) == 3
    plan, decisions = _planned(ctx, binding)
    assert len(binding.strips) == 11 and not _apart(plan)
    with pytest.raises(ValueError, match="^BEVEL_JOIN_OWNER patch:seed:strip"):
        _planned(ctx, replace(binding, excluded_patches=frozenset()))


def test_a_leaning_wall_refuses_the_bevel_as_before():
    c = sqrt(.5)
    ctx, binding = _cubed(lambda x, y, z: (x, c * (y - z), c * (y + z)))
    assert sum(k.patch_class.value == "UNRESOLVED" and not k.is_bevel for k in ctx.filter_snapshot.patch_classes) == 4
    with pytest.raises(ValueError, match="^BEVEL_JOIN_OWNER patch:seed:strip"):
        _planned(ctx, binding)


def test_the_rule_of_the_wall_axes_gives_way_to_a_bevel_beside_excluded_faces_and_nowhere_else():
    ctx, binding, _ = _without("strip000", excluded=True)
    bent, = binding.excluded_patches
    joins = {d.chain_id: d for p in prepare_quilts(ctx, binding).proposals if p.scope.kind == "JOIN_BEVELS" for d in p.directives
             if d.kind is SeamDirectiveKind.JOIN}

    def planned(chain, rule, patches=binding.excluded_patches):
        said = {d.chain_id: d for d in ctx.filter_snapshot.directives}
        said[chain] = replace(joins[chain], kind=SeamDirectiveKind.SPLIT, rule=rule)
        filters = replace(ctx.filter_snapshot, directives=tuple(said.values()))
        prepared = prepare_quilts(replace(ctx, filter_snapshot=filters), replace(binding, excluded_patches=patches))
        return {d.chain_id: d for d in prepared.context.filter_snapshot.directives}[chain].kind

    rails = {rail[0].use.chain_id: rail[0].opposite.patch_id == bent for s in binding.strips for rail in (s.rail_a, s.rail_b)}
    assert Counter(rails[chain] for chain in rails.keys() & joins) == {True: 2, False: 12}
    for chain in rails.keys() & joins:
        if rails[chain]:
            assert planned(chain, RULE_WALL_FRAME) is SeamDirectiveKind.JOIN
        for rule, patches in ((RULE_WALL_FRAME, frozenset()), ("a rule of tomorrow", binding.excluded_patches),
                              *([] if rails[chain] else [(RULE_WALL_FRAME, binding.excluded_patches)])):
            with pytest.raises(ValueError, match=f"^BEVEL_JOIN_CONFLICT {chain}$") as refused:
                planned(chain, rule, patches)
            assert refused.value.patch_ids == joins[chain].seam[1]  # whose seam it is, for the caller


def test_a_strip_without_room_lies_apart_with_the_junctions_that_hang_on_it():
    """Round an inner corner, with every surface sewn to the next."""
    ctx, binding, _ = _without("strip110", excluded=True, transform=_inner, walls_apart=False)
    plan, _ = _planned(ctx, binding)
    note, = _apart(plan)
    assert note.startswith("BEVEL_JOIN_APART patch:seed:strip011 ") and "OVERLAP" in note and "FRAME_BARRIER" in note
    quilt, = (set(q.patch_ids) for q in plan.topology.assembly.islands if "patch:seed:strip011" in q.patch_ids)
    assert quilt == {"patch:seed:strip011", "patch:seed:node3", "patch:seed:node7"}


def test_a_cut_of_the_user_at_the_border_to_an_excluded_strip_stays_and_is_not_tried():
    """Two of the junctions have two such borders each. The rigid one goes first (strip101 is twisted), then the longer."""
    def tall(x, y, z):
        return x, y, 2 * z + .4 * (x > 0 and y == -1 and z > 0)

    ctx, binding, _ = _without("strip100 strip000 strip101", excluded=True, seams=True, transform=tall)
    cut, other = "chain:e_v11_v12", "chain:e_v51_v52"
    plan, _ = _planned(ctx, binding, (cut,))
    rows = _tries(plan)
    tried = {k for row in rows for k in row}
    assert len(binding.excluded_borders) == 6 and tried & binding.excluded_borders == binding.excluded_borders - {cut}
    assert other in tried and not _apart(plan)
    assert {row[1:] for row in rows if len(set(row) & binding.excluded_borders) == 2} == {
        ("chain:e_v01_v02", "chain:e_v00_v01"), ("chain:e_v40_v41", "chain:e_v41_v42")}


def test_a_cut_of_another_rule_at_that_border_stays_and_is_not_tried():
    ctx, binding, _ = _without("strip001", excluded=True, seams=True, transform=_inner)
    before = {d.chain_id: d for d in ctx.filter_snapshot.directives if d.chain_id in binding.excluded_borders}
    assert len(before) == 2 and {(d.kind.value, d.by_user) for d in before.values()} == {("SPLIT", False)}
    plan, decisions = _planned(ctx, binding)
    assert not before.keys() & {k for row in _tries(plan) for k in row} and not _apart(plan)
    assert {k: decisions[k].directive for k in before} == before


def test_a_join_of_another_rule_at_that_border_gives_way_to_the_word():
    ctx, binding, _ = _without("strip000", excluded=True, seams=True)
    filters, joined = ctx.filter_snapshot, min(binding.excluded_borders)
    a, = (a for a in ctx.relation_snapshot.patch_adjacencies.values() if a.chain_id == joined)
    join = SeamDirective(joined, a.first_patch_id, a.second_patch_id, SeamDirectiveKind.JOIN, RULE_BEVEL_WITH_ITS_SURFACES)
    assert joined not in {d.chain_id for d in filters.directives}
    plan, decisions = _planned(replace(ctx, filter_snapshot=replace(filters, directives=(*filters.directives, join))), binding)
    assert decisions[joined].directive.kind is SeamDirectiveKind.SPLIT and not decisions[joined].accepted and not _apart(plan)


def test_a_named_junction_with_no_strip_left_is_an_ordinary_patch():
    """The artist named it, then excluded all three of its strips, each outlined by seams. It asks for no seam."""
    ctx, binding, failures = _without("strip000 strip100 strip200", excluded=True, seams=True, authored=("node0",))
    alone, = {p.id for p in binding.junctions} - {p.id for p in binding.joined_junctions}
    assert not failures and (len(binding.strips), len(binding.junctions), alone) == (9, 8, "patch:seed:node0")
    plan, _ = _planned(ctx, binding)
    borders = {a.chain_id for a in ctx.relation_snapshot.patch_adjacencies.values() if alone in (a.first_patch_id, a.second_patch_id)}
    assert len(borders) == 3 and borders <= binding.excluded_borders and not _apart(plan)
    assert len(_tries(plan)) == 7 and not borders & {k for row in _tries(plan) for k in row}


@pytest.mark.parametrize("excluded, refused", [(("f1", "f2"), False), (("f1",), True), ((), True)])
def test_every_edge_of_the_border_must_have_an_excluded_face_across_it(excluded, refused):
    """The junction f5, f6 has a border of two edges with the faces f1 and f2 of one strip."""
    source = make_quad_grid_source(4, 3)
    inside = {e for pair in (("f1", "f2"), ("f5", "f6"), ("f9", "f10"))
              for e in set(source.faces[pair[0]].edge_ids) & set(source.faces[pair[1]].edge_ids)}
    source = replace(source, marks=tuple(SourceMark(SourceMarkKind.SEAM, e) for e in source.edges if e not in inside))

    def side(a, b):
        return tuple(e for x in a for y in b for e in source.faces[x].edge_ids if e in source.faces[y].edge_ids)

    strips = ((("f4",), ("f0",), ("f8",), (), ("f5",)), (("f7",), ("f3",), ("f11",), ("f6",), ()),
              (("f9", "f10"), ("f8",), ("f11",), ("f5", "f6"), ()))
    rails = []
    for faces, *sides in strips:
        ends = [side(faces, other) for other in sides]
        free = tuple(e for f in faces for e in source.faces[f].edge_ids
                     if sum(e in face.edge_ids for face in source.faces.values()) == 1)
        rails.append(("OPEN", *(edges or free for edges in ends)))
    request = dict(strips=tuple(frozenset(s[0]) for s in strips), junctions=(frozenset(("f5", "f6")),), rails=tuple(rails),
                   contacts=tuple((i, 0, side(s[0], ("f5", "f6"))) for i, s in enumerate(strips)),
                   excluded_faces=frozenset(excluded))
    first, failures = passes.prepare_inferred_joins(source, [request])
    assert [str(e).split()[0] for e in failures] == ["BEVEL_JOIN_INCOMPLETE"] * refused
    base = passes.run_pass_1_relations(first or passes.run_pass_0(source))
    binding = bind_bevels(base, **request)
    assert len(binding.excluded_borders) == (not refused)
    ctx = passes.run_pass_3_filters(passes.run_pass_2_features(base), FilterOptions((0, 0, 1)))
    if refused:
        with pytest.raises(ValueError, match="^BEVEL_JOIN_INCOMPLETE"):
            plan_bevel_joins(ctx, binding)
    else:
        plan_bevel_joins(ctx, binding)
