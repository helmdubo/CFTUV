"""
Layer: tests

Rules:
- Compare early refusals against full binding and join decisions.
- An unresolved component keeps the ordinary pipeline and its topology.
"""

from dataclasses import replace
from math import cos, radians, sin
from unittest.mock import patch

import pytest

from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.pipeline import passes
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.bevel_joins import check_bevel_joins
from scaffold_core.tests.fixtures.planning import plan_bevel_joins
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_bevel_joins import _apart, _cross, _inner, _planned, _sewn
from scaffold_core.user_filters.model import RULE_BEVEL_WITH_ITS_SURFACES, FilterOptions, SeamDirective, SeamDirectiveKind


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
