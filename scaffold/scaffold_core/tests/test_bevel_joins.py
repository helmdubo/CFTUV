"""
Layer: tests

Rules:
- Exercise an explicit request after normal classification, using real side bindings.
- Check both directives and actual G5 stitching. No Blender or Face Strength.
"""

from collections import Counter
from dataclasses import replace
from itertools import combinations, groupby, product
from math import cos, nan, sin, sqrt
from random import Random

import pytest

from scaffold_core.layer_5_runtime.islands import (
    STITCH_NO_ROOM_REASON, StitchOutcome, build_islands, is_rigid_seam, seam_rigidity,
)
from scaffold_core.pipeline import bevel_binding, bevel_joins
from scaffold_core.pipeline.bevel_binding import BevelBinding, BevelChainKind, bevel_chain_roles, bind_bevels
from scaffold_core.pipeline.bevel_joins import check_bevel_joins
from scaffold_core.pipeline.chain_structure import ChainStructure
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.passes import run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import make_corner_bevel_source
from scaffold_core.tests.fixtures.planning import (
    cycle_openings, measured, plan_belt_cut, plan_bevel_joins, plan_quilts, ring_openings, run_skeleton_solve, solve_opened,
)
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source
from scaffold_core.tests.test_bevel_binding import _context
from scaffold_core.user_filters.model import RULE_USER_CUT, FilterOptions, PatchClass, SeamDirective, SeamDirectiveKind


def _corner(up=(0, 0, 1), cuts=(), turn=0, source=None):
    source = source or make_corner_bevel_source(rows=3, marked=False)
    if turn:
        points = dict(source.vertices)
        points["p1_1"] = replace(points["p1_1"], position=(.2 + turn, 1, 0))
        source = replace(source, vertices=points)
    context = _context(source, *cuts)
    binding = bind_bevels(
        context, strips=(frozenset(("f1", "f4", "f7")),), junctions=(), contacts=(),
        rails=(("OPEN", ("e0", "e10", "e17"), ("e4", "e13", "e20"), ("e6",), ("e21",)),),
    )
    return run_pass_3_filters(run_pass_2_features(context), FilterOptions(up)), binding


def _cross(up=(0, 0, 1), slopes=(), profile=(), places=()):
    # The four outer corners are ordinary surfaces. f4 touches the four strip ends.
    source = make_quad_grid_source(3, 3)
    vertices = dict(source.vertices)
    for (x, y), slope in zip(((0, 1), (0, 2), (3, 1), (3, 2)), slopes):
        key = f"v{x}_{y}"
        vertices[key] = replace(vertices[key], position=(x, y + slope, 0))
    for x, y, z in profile:
        key = f"v{x}_{y}"
        vertices[key] = replace(vertices[key], position=(x, y, z))
    for key, position in places:
        vertices[key] = replace(vertices[key], position=position)
    context = _context(replace(source, vertices=vertices), *source.edges)
    sides = [(1, 5, 4, 6), (2, 11, 10, 12), (9, 16, 13, 15), (17, 20, 14, 21)]
    binding = bind_bevels(
        context, strips=tuple(frozenset([f"f{i}"]) for i in (1, 3, 5, 7)),
        junctions=(frozenset(["f4"]),),
        rails=tuple(("OPEN", *((f"e{i}",) for i in side)) for side in sides),
        contacts=tuple((i, 0, (f"e{edge}",)) for i, edge in enumerate((6, 10, 13, 14))),
    )
    return run_pass_3_filters(run_pass_2_features(context), FilterOptions(up)), binding


@pytest.mark.parametrize("up,slopes", [
    ((0, 4, 0), (.1, .2, .5, .5)),
    ((0, -1, 0), (.2, .1, .5, .5)),
    ((0, 1, 0), (.1, .2, .1, .5)),
    ((0, 1, 0), (.1, .1, .5, .5)),
    ((0, .2, 1), (.1, .2, .5, .5)),
])
def test_flat_contact_cycle_is_not_a_wall_ring_even_when_the_ribs_lean(up, slopes):
    ctx, binding = _cross(up, slopes)
    plan = plan_bevel_joins(ctx, binding)
    rails = {side[0].use.chain_id for s in binding.strips for side in (s.rail_a, s.rail_b)}
    assert {d.chain_id for d in plan.filter_snapshot.directives if d.kind is SeamDirectiveKind.JOIN} >= rails
    result = run_skeleton_solve(plan)
    assert rails <= result.stitched_chain_ids
    assert len(check_bevel_joins(result, binding)) == 1


@pytest.mark.parametrize("straightness,cut", [(.99, True), (.999999, False)])
def test_rail_detour_counts_except_within_parallel_tolerance(straightness, cut):
    from scaffold_core.tests.test_bevel_belt_loops import _cube
    base, binding = _cube()
    ctx = run_pass_3_filters(run_pass_2_features(base), FilterOptions((0, 0, 1)))
    key = "chain:e_v11_v51"
    facts = dict(ctx.geometry_facts.chain_facts)
    facts[key] = replace(facts[key], straightness=straightness)
    ctx = replace(ctx, geometry_facts=replace(ctx.geometry_facts, chain_facts=facts))
    opening, = ring_openings(plan_bevel_joins(ctx, binding), binding)
    assert (opening.cut == key) == cut


@pytest.mark.parametrize("up,both", [((0, 0, 1), False), ((1, 0, 0), False), ((0, 1, 0), True)])
def test_two_sides_only_bridge_same_class_surfaces(up, both):
    ctx, binding = _corner(up)
    original = ctx.filter_snapshot
    plan = plan_bevel_joins(ctx, binding)
    assert ctx.filter_snapshot is original and plan.filter_snapshot.patch_classes is original.patch_classes
    assert plan.topology_snapshot is ctx.topology_snapshot and plan.relation_snapshot is ctx.relation_snapshot
    assert len(plan.filter_snapshot.directives) == 2
    result = run_skeleton_solve(plan)
    strip, = binding.strips
    expected = {r[0].use.chain_id for r, normal in ((strip.rail_a, (0, 0, 1)), (strip.rail_b, (1, 0, 0)))
                if both or normal == up}
    assert result.stitched_chain_ids == expected
    assert check_bevel_joins(result, binding) == {q.id for q in result.assembly.islands}
    with pytest.raises(ValueError, match="BEVEL_JOIN_DETACHED"):
        check_bevel_joins(replace(result, stitched_chain_ids=frozenset()), binding)


@pytest.mark.parametrize("longer, contact", [(2. ** -17, "chain:e6"), (2. ** -9, "chain:e14")])
def test_the_place_of_the_mesh_does_not_choose_the_contact_of_a_junction(longer, contact):
    """Two contacts are longer than the others: within the tolerance all are equal, wherever the mesh stands."""
    for offset in (0., 60.):
        at = {f"v{x}_{y}": (x + offset, y + offset, offset) for x in range(4) for y in range(4)}
        at["v2_2"] = 2. + longer + offset, 2. + offset, offset
        sewn = run_skeleton_solve(plan_bevel_joins(*_cross(places=at.items()))).stitched_chain_ids
        assert sewn & {"chain:e6", "chain:e10", "chain:e13", "chain:e14"} == {contact}, offset


# A flat profile leaves four equal contacts: the first in source order is sewn.
@pytest.mark.parametrize("profile,closed,contact", [((), True, "chain:e6"), (((1, 1, .4),), False, "chain:e10")])
def test_junction_is_a_leaf_and_only_a_proven_cycle_sews_both_rails(profile, closed, contact):
    ctx, binding = _cross(profile=profile)
    plan = plan_bevel_joins(ctx, binding)
    assert plan == plan_bevel_joins(ctx, replace(binding, contacts=binding.contacts[::-1]))
    result = run_skeleton_solve(plan)
    island, = result.assembly.islands
    assert len(island.tree_chain_ids) == 8
    assert len(island.closure_chain_ids) == int(closed)
    assert len(result.stitched_chain_ids) == 8 + int(closed)
    assert len(check_bevel_joins(result, binding)) == 1
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    assert contacts & result.stitched_chain_ids == {contact}
    for changed in (result.stitched_chain_ids - contacts, result.stitched_chain_ids | contacts):
        with pytest.raises(ValueError, match="BEVEL_JOIN_JUNCTION"):
            check_bevel_joins(replace(result, stitched_chain_ids=changed), binding)


def test_junction_prefers_same_class_owners_then_the_longest_contact():
    ctx, binding = _cross()
    filters = ctx.filter_snapshot
    classes = tuple(replace(c, patch_class=PatchClass.VERTICAL) if c.patch_id == "patch:seed:f0" else c
                    for c in filters.patch_classes)
    adj = ctx.relation_snapshot.patch_adjacencies
    longer = {k: replace(a, shared_length=2.0) if a.chain_id == "chain:e14" else a for k, a in adj.items()}
    ctx = replace(ctx, filter_snapshot=replace(filters, patch_classes=classes),
                  relation_snapshot=replace(ctx.relation_snapshot, patch_adjacencies=longer))
    plan = plan_bevel_joins(ctx, binding)
    sewn = {d.chain_id for d in plan.filter_snapshot.directives if d.kind is SeamDirectiveKind.JOIN}
    assert sewn & {"chain:e6", "chain:e10", "chain:e13", "chain:e14"} == {"chain:e14"}


def _belt(profile=((1, 1, .5),)):
    # Only the two strips on f0 have a common horizontal rail neighbour.
    ctx, binding = _cross(profile=profile)
    filters = ctx.filter_snapshot
    classes = tuple(replace(c, patch_class=PatchClass.VERTICAL) if c.patch_id != "patch:seed:f0" else c
                    for c in filters.patch_classes)
    return replace(ctx, filter_snapshot=replace(filters, patch_classes=classes)), binding


def _winner(ctx, binding):
    plan = plan_bevel_joins(ctx, binding)
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    owner, = [d for d in plan.filter_snapshot.directives if d.chain_id in contacts and d.kind is SeamDirectiveKind.JOIN]
    return owner


def test_unique_horizontal_belt_owns_a_corner_with_space():
    ctx, binding = _belt()
    winner = _winner(ctx, binding)
    assert winner.rule == "Join Bevels: common horizontal support"
    assert winner.chain_id in {"chain:e10", "chain:e6"}
    assert _winner(ctx, replace(binding, contacts=binding.contacts[::-1])) == winner
    # Preserve the existing preference for the longer contact within the belt.
    edges = ctx.relation_snapshot.patch_adjacencies
    longer = {k: replace(a, shared_length=3.) if a.chain_id == "chain:e6" else a for k, a in edges.items()}
    other = replace(ctx, relation_snapshot=replace(ctx.relation_snapshot, patch_adjacencies=longer))
    assert _winner(other, binding).chain_id == "chain:e6"
    result = run_skeleton_solve(plan_bevel_joins(ctx, binding))
    check_bevel_joins(result, binding)
    islands = result.assembly.island_by_patch_id
    assert islands["patch:seed:f0"] == islands["patch:seed:f4"] != islands["patch:seed:f8"]


@pytest.mark.parametrize("profile", [(), ((0, 1, .5), (2, 1, .5), (1, 0, -.5), (1, 2, -.5))])
def test_flat_or_saddle_vertex_has_no_free_sector_for_the_belt(profile):
    ctx, binding = _belt(profile)
    winner = _winner(ctx, binding)
    assert winner.chain_id in {"chain:e13", "chain:e14"}
    assert "no free sector" in winner.rule


def test_incomplete_incidence_or_compound_junction_keeps_the_original_owner():
    ctx, binding = _belt()
    geo = replace(ctx.geometry_facts, local_face_fan_facts={})
    missing = _winner(replace(ctx, geometry_facts=geo), binding)
    assert "incomplete corner" in missing.rule
    node, = binding.junctions
    topo = ctx.topology_snapshot
    patches = {**topo.patches, node.id: replace(node, source_face_ids=(*node.source_face_ids, "extra"))}
    complex_node = _winner(replace(ctx, topology_snapshot=replace(topo, patches=patches)), binding)
    assert "compound contact" in complex_node.rule
    assert missing.chain_id == complex_node.chain_id


def test_two_horizontal_rails_cannot_promise_which_one_the_tree_will_keep():
    ctx, binding = _belt()
    filters = ctx.filter_snapshot
    classes = tuple(replace(c, patch_class=PatchClass.HORIZONTAL) if c.patch_id == "patch:seed:f2" else c
                    for c in filters.patch_classes)
    winner = _winner(replace(ctx, filter_snapshot=replace(filters, patch_classes=classes)), binding)
    assert "no common belt" in winner.rule


def test_ordinary_end_stays_cut_and_an_unrelated_user_directive_survives():
    ctx, cross = _cross()
    binding = BevelBinding((cross.strips[0],), (), ())
    unrelated = next(d for d in plan_bevel_joins(ctx, cross).filter_snapshot.directives
                     if d.chain_id == "chain:e13")
    cut = replace(unrelated, rule="user")
    ctx = replace(ctx, filter_snapshot=replace(ctx.filter_snapshot, directives=(cut,)))
    plan = plan_bevel_joins(ctx, binding)
    directives = {d.chain_id: d for d in plan.filter_snapshot.directives}
    assert directives["chain:e6"].kind is SeamDirectiveKind.SPLIT
    assert directives[cut.chain_id] is cut
    assert directives.keys() == {"chain:e1", "chain:e5", "chain:e6", cut.chain_id}


@pytest.mark.parametrize("cuts", [(), ("e1",), ("e1", "e11")])
def test_t_splits_preserve_all_sections_of_a_single_straight_rail(cuts):
    ctx, binding = _corner(cuts=cuts)
    strip, = binding.strips
    candidate, = [c for c in ctx.feature_snapshot.candidates if c.patch_id == strip.patch.id]
    assert len(candidate.sides) == 4
    side, = [s for s in candidate.sides if strip.rail_a[0].use.id in s.patch_chain_ids]
    assert len(side.sections) == len(cuts) + 1
    beyond = [{u.patch_id for u in ctx.topology_snapshot.patch_chains.values() if u.chain_id == s.chain_id}
              - {strip.patch.id} for s in side.sections]
    assert all(len(b) == 1 for b in beyond) and len(set().union(*beyond)) == len(side.sections)
    assert side.sections[0].start == 0 and side.sections[-1].end == 3
    assert all(a.end == b.start for a, b in zip(side.sections, side.sections[1:]))
    assert {e for s in side.sections for e in s.source_edge_ids} == {"e0", "e10", "e17"}
    plan = plan_bevel_joins(ctx, binding)
    result = run_skeleton_solve(plan)
    assert result.stitched_chain_ids & {s.use.chain_id for s in strip.rail_a} == {s.chain_id for s in side.sections}
    assert check_bevel_joins(result, binding)


@pytest.mark.parametrize("cuts", [(), ("e14",), ("e14", "e21")])
def test_free_end_sections_stay_cut_at_neighbouring_t_junctions(cuts):
    base = _context(make_quad_grid_source(4, 4), "e6", "e9", "e18", "e27", "e26", "e28", "e13", "e22",
                    "e1", "e31", "e8", "e36", *cuts)
    faces = frozenset(("f5", "f6", "f9", "f10"))
    rails = ("OPEN", ("e6", "e9"), ("e26", "e28"), ("e13", "e22"), ("e18", "e27"))
    binding = bind_bevels(base, strips=(faces,), junctions=(), contacts=(), authored_faces=faces, rails=(rails,))
    ctx = run_pass_3_filters(run_pass_2_features(replace(base, bound_bevel_roles=binding.feature_roles)),
                             FilterOptions((0., 0., 1.)))
    roles = bevel_chain_roles(ctx, binding)
    assert len(roles) == 4 + len(cuts)
    plan = plan_quilts(ctx, binding)
    assert {r.use.chain_id for r in roles if r.role is BevelChainKind.FREE_END} <= set(plan.topology.uv_cut_chain_ids)
    assert {r.use.chain_id for r in roles if r.role is BevelChainKind.STRIP_SIDE} <= set(plan.topology.stitched_chain_ids)


@pytest.mark.parametrize("up", [(0, 0, 1), (1, 0, 0)])
@pytest.mark.parametrize("cuts", [("e5",), ("e14",), ("e5", "e14")])
def test_strips_end_to_end_stay_cut_from_one_another_and_sewn_to_their_surface(cuts, up):
    """The seams of the artist across a strip part it, and nothing sews them again. The surface beside it goes on."""
    base = _context(make_corner_bevel_source(rows=3, marked=False), *cuts)
    rows = (("f1", "e0", "e4"), ("f4", "e10", "e13"), ("f7", "e17", "e20"))
    across = ("e6", "e5", "e14", "e21")
    pieces = [list(piece) for joined, piece in groupby(range(3), lambda i: sum(e in cuts for e in across[1:i + 1]))]
    binding = bind_bevels(
        base, junctions=(), contacts=(), strips=tuple(frozenset(rows[i][0] for i in piece) for piece in pieces),
        rails=tuple(("OPEN", tuple(rows[i][1] for i in piece), tuple(rows[i][2] for i in piece),
                     (across[piece[0]],), (across[piece[-1] + 1],)) for piece in pieces))
    assert len(binding.strips) == len(cuts) + 1
    ctx = run_pass_3_filters(run_pass_2_features(replace(base, bound_bevel_roles=binding.feature_roles)), FilterOptions(up))
    plan = plan_quilts(ctx, binding)
    assert plan.topology.uv_cut_source_edge_ids >= set(cuts)
    assert check_bevel_joins(plan.topology, binding)
    surfaces = {plan.topology.assembly.island_by_patch_id[strip.patch.id] for strip in binding.strips}
    assert len(surfaces) == 1 and all(any(rail & set(plan.topology.stitched_chain_ids) for rail in _rails(strip))
                                      for strip in binding.strips)
    result, _ = solve_quilts(plan, structural_rows=True)
    assert result.uv_cut_source_edge_ids == plan.topology.uv_cut_source_edge_ids


def test_two_uses_on_one_rail_do_not_authorize_a_partial_stitch():
    ctx, binding = _corner(cuts=("e1",))  # split the surface across rail A
    sides = [r for r in bevel_chain_roles(ctx, binding) if r.slot == "RAIL_A"]
    assert [r.edge_ids for r in sides] == [("e0",), ("e10", "e17")]
    strip, = binding.strips
    with pytest.raises(ValueError, match="BEVEL_JOIN_PARTIAL_SIDE"):
        plan_bevel_joins(ctx, replace(binding, strips=(replace(strip, rail_a=strip.rail_a[:1]),)))


def test_real_turn_cannot_be_hidden_by_a_ladder_reading():
    ctx, binding = _corner(cuts=("e1",), turn=.001)
    assert not any(c.patch_id == binding.strips[0].patch.id for c in ctx.feature_snapshot.candidates)
    with pytest.raises(ValueError, match="BEVEL_JOIN_INCOMPATIBLE_SIDE"):
        plan_bevel_joins(ctx, binding)


def test_an_isolated_junction_is_kept_as_a_role_without_claiming_an_attachment():
    from scaffold_core.tests.fixtures.quad_ladders import _mesh

    points = {f"v{x}_{y}": (float(x), float(y), 0.) for x in (0, 1, 2, 3, 5, 6) for y in (0, 1)}
    source = _mesh("standalone node", points, [
        (f"v{x}_0", f"v{x+1}_0", f"v{x+1}_1", f"v{x}_1") for x in (0, 1, 2, 5)
    ])
    base = _context(source, "e1", "e5")
    binding = bind_bevels(base, strips=(frozenset({"f1"}),), junctions=(frozenset({"f3"}),),
                          rails=(("OPEN", ("e1",), ("e5",), ("e4",), ("e6",)),),
                          contacts=(), authored_faces=frozenset({"f1", "f3"}))
    features = run_pass_2_features(replace(base, bound_bevel_roles=binding.feature_roles))
    ctx = run_pass_3_filters(features, FilterOptions((0, 0, 1)))
    node, = binding.junctions
    assert not binding.joined_junctions
    assert any(b.patch_id == node.id and b.kind.value == "BEVEL_JUNCTION" for b in ctx.feature_snapshot.bevels)
    plan = plan_quilts(ctx, binding)
    assert plan.topology.stitched_chain_ids == {"chain:e1", "chain:e5"}
    assert all(node.id not in scope.patch_ids for scope in (p.scope for p in plan.accepted))
    assert len([r for r in bevel_chain_roles(ctx, binding) if r.use.patch_id == node.id]) >= 1


def test_planner_requires_the_exact_reciprocal_junction_use(monkeypatch):
    ctx, binding = _belt()
    expected = plan_bevel_joins(ctx, binding)
    records = tuple(reversed(bevel_chain_roles(ctx, binding)))
    monkeypatch.setattr(bevel_binding, "bevel_chain_roles", lambda *_: records)
    assert plan_bevel_joins(ctx, binding) == expected
    contact = next(r for r in records if r.role is BevelChainKind.JUNCTION_CONTACT)
    # An equal copy cannot stand in for the original occurrence on the junction.
    records = tuple(replace(r, use=replace(r.use)) if r is contact else r for r in records)
    with pytest.raises(ValueError, match="BEVEL_JOIN_CONTACT"):
        plan_bevel_joins(ctx, binding)


def test_each_patch_must_keep_its_own_occurrence_when_reversing_an_adjacency():
    ctx, binding = _corner()
    relations = ctx.relation_snapshot
    chain = binding.strips[0].rail_a[0].use.chain_id
    key, seam = next((k, v) for k, v in relations.patch_adjacencies.items() if v.chain_id == chain)

    def swap(changed):
        adj = {**relations.patch_adjacencies, key: changed}
        return plan_bevel_joins(replace(ctx, relation_snapshot=replace(relations, patch_adjacencies=adj)), binding)

    broken = replace(seam, first_patch_chain_id=seam.second_patch_chain_id,
                     second_patch_chain_id=seam.first_patch_chain_id)
    with pytest.raises(ValueError, match="BEVEL_JOIN_PARTIAL_SIDE"):
        swap(broken)
    valid = replace(broken, first_patch_id=seam.second_patch_id, second_patch_id=seam.first_patch_id)
    assert {d.seam for d in swap(valid).filter_snapshot.directives} == {
        d.seam for d in plan_bevel_joins(ctx, binding).filter_snapshot.directives}


def test_missing_or_ambiguous_roles_and_user_conflict_refuse_before_solve():
    ctx, binding = _corner()
    assert plan_bevel_joins(ctx, BevelBinding((), (), ())) is ctx
    with pytest.raises(ValueError, match="BEVEL_JOIN_CONTEXT"):
        plan_bevel_joins(replace(ctx, filter_snapshot=None), binding)
    strip, = binding.strips
    with pytest.raises(ValueError, match="BEVEL_JOIN_PARTIAL_SIDE"):
        plan_bevel_joins(ctx, replace(binding, strips=(replace(strip, rail_a=strip.rail_a[:1]),)))
    with pytest.raises(ValueError, match="BEVEL_JOIN_MISSING_END"):
        plan_bevel_joins(ctx, replace(binding, strips=(replace(strip, end=()),)))
    filters = ctx.filter_snapshot
    assert not filters.directives
    assert next(r for r in filters.patch_classes if r.patch_id == strip.patch.id).patch_class is PatchClass.UNRESOLVED
    cut, = (d for d in plan_bevel_joins(ctx, binding).filter_snapshot.directives if d.kind is SeamDirectiveKind.SPLIT)
    with pytest.raises(ValueError, match="BEVEL_JOIN_CONFLICT"):
        plan_bevel_joins(replace(ctx, filter_snapshot=replace(filters, directives=(replace(cut, rule="user"),))), binding)
    asked = replace(cut, rule=RULE_USER_CUT)  # the same seam, by the rule of the user
    plan = plan_bevel_joins(replace(ctx, filter_snapshot=replace(filters, directives=(asked,))), binding)
    assert [d for d in plan.filter_snapshot.directives if d.chain_id == cut.chain_id] == [asked]
    ctx, binding = _cross()
    with pytest.raises(ValueError, match="BEVEL_JOIN_CONTACT"):
        plan_bevel_joins(ctx, replace(binding, contacts=binding.contacts[1:]))
    with pytest.raises(ValueError, match="BEVEL_JOIN_INCOMPLETE"):
        plan_bevel_joins(ctx, replace(binding, strips=binding.strips[:-1], contacts=binding.contacts[:-1]))


@pytest.mark.parametrize("twist", (-.025, .025))
def test_inclination_alone_does_not_justify_an_extra_belt_cut(twist):
    from scaffold_core.tests.test_bevel_belt_loops import _cube

    def lean(x, y, z):
        return x + (.12 + twist * y if x > 0 and z > 0 else 0), y, z

    ctx, binding = _cube(transform=lean)
    plan = plan_bevel_joins(run_pass_3_filters(run_pass_2_features(ctx), FilterOptions((0, 0, 1))), binding)
    with pytest.raises(ValueError, match="BELT_CUT_UNSUPPORTED"):
        plan_belt_cut(plan, binding)


def test_incompatible_belt_end_keeps_both_strips_and_all_other_seams():
    plan, binding = _curved_belt(inner=False)
    proposal = plan_belt_cut(plan, binding)
    before = solve_opened(plan, {proposal.previous_cut})
    assert proposal.members == {before.patch_by_source_face[f] for f in ("base01", "strip010", "strip011")}
    assert {patch for patch, a, b in proposal.anchors} == proposal.members
    assert proposal.previous_cut in before.uv_cut_chain_ids
    uses = plan.topology_snapshot.patch_chains
    assert {uses[k].chain_id for k in proposal.anchor_use_ids} >= {proposal.previous_cut, proposal.cut}
    assert len({frozenset((a, b)) for patch, a, b in proposal.anchors}) == 4
    after = run_skeleton_solve(proposal.plan)
    body, end = proposal.validate(after)
    assert body != end
    assert check_bevel_joins(after, binding) >= {body, end}
    assert before.stitched_chain_ids == after.stitched_chain_ids | {proposal.cut}
    with pytest.raises(ValueError, match="BELT_CUT_CLUSTER_CHANGED"):
        proposal.validate(before)
    with pytest.raises(ValueError, match="BELT_CUT_CLUSTER_CHANGED"):
        replace(proposal, members=frozenset({before.patch_by_source_face["base01"]})).validate(after)
    assert plan_belt_cut(proposal.plan, binding) is None  # the two cuts open the ring


def test_no_belt_cut_on_a_regular_box():
    from scaffold_core.tests.test_bevel_belt_loops import _cube
    ctx, binding = _cube()
    filtered = run_pass_3_filters(run_pass_2_features(ctx), FilterOptions((0, 0, 1)))
    assert plan_belt_cut(plan_bevel_joins(filtered, binding), binding) is None
    plan = plan_quilts(filtered, binding)
    assert not any("BELT_CUT" in note for note in plan.notes)  # an upright ring does not even ask
    opening, = cycle_openings(plan)
    result, _ = solve_quilts(plan, structural_rows=True)
    graph = build_uv_graph(plan.context, binding, result, quilt_plan=plan)
    missing = {tuple(n["attrs"]["decision"]["missing"]): n["state"] for n in graph["nodes"]
               if n["attrs"].get("proposal") == "JOIN_BEVELS" and n["attrs"]["decision"]["missing"]}
    assert missing == {(opening.cut,): "SUPERSEDED"}  # by the opening of the ring, not refused


def test_a_belt_cut_moves_only_an_opening_beside_its_end_and_only_in_a_belt_joined_all_round():
    plan, binding = _curved_belt()
    proposal = plan_belt_cut(plan, binding)
    chains = plan.topology_snapshot.patch_chains
    far = min(proposal.rails - {chains[u].chain_id for u in proposal.anchor_use_ids})
    with pytest.raises(ValueError, match="BELT_CUT_UNSUPPORTED"):
        bevel_joins.belt_proposal(plan, binding, far)
    filters = plan.filter_snapshot
    directives = tuple(replace(d, kind=SeamDirectiveKind.SPLIT, rule="user") if d.chain_id == far else d
                       for d in filters.directives)
    with pytest.raises(ValueError, match="BELT_CUT_UNSUPPORTED"):
        bevel_joins.belt_proposal(replace(plan, filter_snapshot=replace(filters, directives=directives)), binding,
                                  proposal.previous_cut)


def _curved_input(lean=.13, bend=.12, side=1, inner=True, top_bend=None):
    # bend .12 m over 2 m turns the rails 6.9 degrees, beyond tau_angle (0.1 rad, LAT-4); .1 (5.7) sat on it.
    # Split the four longitudinal bevels and their supports into two facets
    # along X. The far end stays upright. The near end leans toward +X.
    from scaffold_core.tests.test_bevel_belt_loops import _cube
    from scaffold_core.tests.fixtures.strip_patches import _mesh
    from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations

    original, binding = _cube()
    source = original.source_snapshot
    points, faces, seams, paths = {}, {}, [], {}
    for key, vertex in source.vertices.items():
        x, y, z = vertex.position
        # Make the walls longer than the end and the bevels narrow.
        x = (1 if x > 0 else -1) * (2 if abs(x) == .8 else 2.03)
        y = (1 if y > 0 else -1) * (.4 if abs(y) == .8 else .43)
        if x > 0 and z > 0:
            x += lean + .002 * (abs(y) == (.4 if inner else .43) and side * y > 0)
        points[key] = (x, y, z)

    for key, edge in source.edges.items():
        a, b = edge.vertex_ids
        if points[a][0] * points[b][0] > 0:
            paths[key] = (key,)
            seams.append((a, b))
        else:
            m = "m" + a
            shift = top_bend if top_bend is not None and points[a][2] > 0 else bend
            points[m] = (0, points[a][1] + shift, points[a][2])
            seams.extend(((a, m), (m, b)))
            paths[key] = (f"e_{m}_{a}", f"e_{m}_{b}")

    groups = {}
    for key, face in source.faces.items():
        vertices = face.vertex_ids
        if all(len(paths[e]) == 1 for e in face.edge_ids):
            faces[key] = vertices
            groups[key] = frozenset((key,))
        else:
            start = next(i for i, e in enumerate(face.edge_ids) if len(paths[e]) == 1)
            a, b, c, d = vertices[start:] + vertices[:start]
            u, v = "m" + min(b, c), "m" + min(d, a)
            faces[key], faces[key + "b"] = (a, b, u, v), (v, u, c, d)
            groups[key] = frozenset((key, key + "b"))
    ctx = run_pass_1_relations(run_pass_0(_mesh("curved_belt", points, faces, seams)))
    binding = bind_bevels(
        ctx, strips=tuple(groups[s.patch.source_face_ids[0]] for s in binding.strips),
        junctions=tuple(frozenset(p.source_face_ids) for p in binding.junctions),
        rails=tuple(("OPEN", *(paths[side[0].edge_id] for side in (s.rail_a, s.rail_b, s.start, s.end)))
                    for s in binding.strips),
        contacts=tuple((c.strip_index, c.junction_index, paths[c.sides[0].edge_id]) for c in binding.contacts))
    return run_pass_3_filters(run_pass_2_features(ctx), FilterOptions((0, 0, 1))), binding


def _curved_belt(*args, **kwargs):
    context, binding = _curved_input(*args, **kwargs)
    return plan_bevel_joins(context, binding), binding


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("inner", [False, True])
def test_curved_walls_choose_the_same_end_before_solve_for_all_four_provisional_openings(side, inner):
    plan, binding = _curved_belt(side=side, inner=inner)
    proposal = plan_belt_cut(plan, binding)
    before = solve_opened(plan, {proposal.previous_cut})
    assert proposal.members == {before.patch_by_source_face[f] for f in ("base01", "strip010", "strip011")}
    outer = {"chain:e_v11_v51", "chain:e_v31_v71"}
    inside = {"chain:e_v10_v50", "chain:e_v30_v70"}
    assert proposal.outer_cuts == outer
    assert proposal.previous_cut in (inside if inner else outer)
    assert proposal.rejoined == ({proposal.previous_cut} if inner else set())
    uses = plan.topology_snapshot.patch_chains
    assert {uses[u].patch_id for pair in proposal.wall_use_ids for u in pair} == {
        before.patch_by_source_face[f] for f in ("base10", "base11")}
    assert {uses[u].patch_id for pair in proposal.profile_use_ids for u in pair} == {
        before.patch_by_source_face[f] for f in ("strip010", "strip011")}
    assert {uses[u].chain_id for u in proposal.support_use_ids} == {"chain:e_v01_v41", "chain:e_v21_v61"}
    for old, new in zip(plan.filter_snapshot.directives, proposal.plan.filter_snapshot.directives, strict=True):
        if old.chain_id not in outer | proposal.rejoined:
            assert old is new
    after = run_skeleton_solve(proposal.plan)
    body, end = proposal.validate(after)
    assert check_bevel_joins(after, binding) >= {body, end}
    assert inside <= after.stitched_chain_ids
    assert after.stitched_chain_ids == (before.stitched_chain_ids | inside) - outer
    assert set(after.uv_cut_chain_ids) == (set(before.uv_cut_chain_ids) | outer) - inside
    with pytest.raises(ValueError, match="BELT_CUT_CLUSTER_CHANGED"):
        proposal.validate(replace(after, stitched_chain_ids=after.stitched_chain_ids - inside))
    with pytest.raises(ValueError, match="BELT_CUT_CLUSTER_CHANGED"):
        proposal.validate(replace(after, uv_cut_chain_ids=before.uv_cut_chain_ids))
    with pytest.raises(ValueError, match="BELT_CUT_CLUSTER_CHANGED"):
        proposal.validate(replace(after, assembly=replace(after.assembly, islands=())))
    with pytest.raises((TypeError, ValueError), match="island_by_patch_id"):
        replace(after.assembly, island_by_patch_id={})


@pytest.mark.parametrize("lean,bend,inner", [
    (.05, .1, True), (.05, .1, False),   # Neither wall exceeds the reach of the profiles.
    (.0857, .1, True),                   # Only one does.
    (.13, 0., True), (.13, 0., False),   # Equal topology but straight walls.
])
def test_opening_requires_two_incompatible_curved_wall_attachments(lean, bend, inner):
    plan, binding = _curved_belt(lean, bend, inner=inner)
    with pytest.raises(ValueError, match="BELT_CUT_UNSUPPORTED"):
        plan_belt_cut(plan, binding)


def test_interior_opening_cannot_move_without_a_common_rib_or_over_a_user_split(monkeypatch):
    plan, binding = _curved_belt()
    filters = plan.filter_snapshot
    opening, = ring_openings(plan, binding)
    directives = tuple(replace(d, kind=SeamDirectiveKind.SPLIT, rule="user") if d.chain_id == opening.cut else d
                       for d in filters.directives)
    assert plan_belt_cut(replace(plan, filter_snapshot=replace(filters, directives=directives)),
                                    binding) is None
    monkeypatch.setattr(ChainStructure, "links", ())
    with pytest.raises(ValueError, match="BELT_CUT_UNSUPPORTED"):
        plan_belt_cut(plan, binding)


@pytest.mark.parametrize("inner", [True, False])
def test_different_wall_curvatures_alone_do_not_split_an_upright_end(inner):
    plan, binding = _curved_belt(lean=.001, bend=.6, top_bend=.8, inner=inner)
    with pytest.raises(ValueError, match="BELT_CUT_UNSUPPORTED"):
        plan_belt_cut(plan, binding)


def test_conflicting_wall_bends_or_ambiguous_belts_refuse_to_move_the_opening(monkeypatch):
    plan, binding = _curved_belt()
    graph = bevel_joins.inspect_chain_structure(plan, binding)
    proposal = plan_belt_cut(plan, binding)
    wall = plan.topology_snapshot.patch_chains[proposal.wall_use_ids[0][0]]
    facts = dict(plan.geometry_facts.chain_facts)
    side = facts[wall.chain_id]
    facts[wall.chain_id] = replace(side, chord_area_vector=tuple(-x for x in side.chord_area_vector))
    reversed_bend = replace(plan, geometry_facts=replace(plan.geometry_facts, chain_facts=facts))
    with pytest.raises(ValueError, match="BELT_CUT_UNSUPPORTED"):
        plan_belt_cut(reversed_bend, binding)
    duplicate = replace(graph, belts=graph.belts * 2)
    monkeypatch.setattr(bevel_joins, "inspect_chain_structure", lambda *_: duplicate)
    with pytest.raises(ValueError, match="BELT_CUT_AMBIGUOUS"):
        plan_belt_cut(plan, binding)


# =========================================================================== the user's cut


def _asked(ctx, chains, rule=RULE_USER_CUT):
    """The context with a SPLIT on these seams: the word of the user, by its rule."""
    seams = {a.chain_id: a for a in ctx.relation_snapshot.patch_adjacencies.values()}
    said = {d.chain_id: d for d in ctx.filter_snapshot.directives}
    for k in chains:
        said[k] = SeamDirective(k, seams[k].first_patch_id, seams[k].second_patch_id, SeamDirectiveKind.SPLIT, rule)
    return replace(ctx, filter_snapshot=replace(ctx.filter_snapshot, directives=tuple(said.values())))


def _planned(ctx, binding, chains=()):
    """The solved plan with these cuts of the user and its decisions by seam. The user's own directives reach them."""
    ctx = _asked(ctx, chains)
    plan = plan_quilts(ctx, binding)
    solve_quilts(plan, structural_rows=True)
    decisions = {d.chain_id: d for d in plan.topology.assembly.decisions}
    word = {d.chain_id: d for d in ctx.filter_snapshot.directives if d.by_user}
    assert word.keys() == set(chains) and all(decisions[k].directive is word[k] and not decisions[k].accepted for k in word)
    return plan, decisions


def _sewn(decisions):
    return {k for k, d in decisions.items() if d.accepted}


def _apart(plan):
    return [note for note in plan.notes if "BEVEL_JOIN" in note]


def _rails(strip):
    return [{side.use.chain_id for side in rail} for rail in (strip.rail_a, strip.rail_b)]


def _cubed(transform=None, **switches):
    from scaffold_core.tests.test_bevel_belt_loops import _cube
    base, binding = _cube(transform=transform)
    return run_pass_3_filters(run_pass_2_features(base), FilterOptions((0, 0, 1), **switches)), binding


def _inner(x, y, z, width=.1):
    """The bevelled cube on a plan with one inner corner, where x and y are positive. No two corners are alike."""
    plan = {(-1, -1): -1-1j, (1, -1): 2-1.3j, (1, 1): .1+0j, (-1, 1): -1.2+1.8j}
    i, j = (1 if x > 0 else -1), (1 if y > 0 else -1)
    corner = plan[i, j]
    s, t = ((end - corner) / abs(end - corner) for end in (plan[i, -j], plan[-i, j]))  # along the walls x and y
    step = s if abs(x) == 1 else t if abs(y) == 1 else -(s + t) / (i * j * (s.conjugate() * t).imag)
    place = corner + width * step
    return place.real, place.imag, (1 if z > 0 else -1) * (1. if abs(z) == 1 else 1 - width)


@pytest.mark.parametrize("up", [(0, 0, 1), (1, 0, 0), (0, 1, 0)])
def test_a_cut_of_the_user_sews_the_strip_to_its_other_surface(up):
    ctx, binding = _corner(up)
    strip, = binding.strips
    a, b = _rails(strip)
    own = _planned(ctx, binding)[1]
    for cut, other in ((a, b), (b, a)):
        plan, decisions = _planned(ctx, binding, cut)
        assert _sewn(decisions) == other and not _apart(plan)
        kept = _sewn(own) == other  # the plan leaves this rail cut without the user
        assert {decisions[k].directive.rule for k in other} == {
            own[k].directive.rule if kept else "Join Bevels: beside the user's cut" for k in other}
    plan, decisions = _planned(ctx, binding, a | b)
    assert not _sewn(decisions) and _apart(plan) == [f"BEVEL_JOIN_APART_BY_USER {strip.patch.id}"]
    with pytest.raises(ValueError, match=f"^BEVEL_JOIN_APART_BY_USER {strip.patch.id}$"):
        check_bevel_joins(plan.topology, binding)


# A seam is refused for want of room; an angle defect of the walls is that too, an angle that was not measured is no answer.
_NO_ROOM = {StitchOutcome.OVERLAP, StitchOutcome.FRAME_BARRIER, StitchOutcome.CUT_BEFORE_DETACH, StitchOutcome.GATE}
_MEASURED = dict(gate_vertex_ids=("v",), measured_defects=(("v", .1),))
_UNMEASURED = [dict(outcome=StitchOutcome.GATE, gate_vertex_ids=("v",), measured_defects=angles) for angles in ((), (("v", nan),))]


def _without_the_word(topology, chains):
    """The same decisions, with the directives on these seams no longer the user's."""
    decisions = tuple(replace(d, directive=replace(d.directive, rule="user")) if d.chain_id in chains else d
                      for d in topology.assembly.decisions)
    return replace(topology, assembly=replace(topology.assembly, decisions=decisions))


def test_a_junction_the_assembly_leaves_apart_is_noted_beside_a_cut_of_the_user_and_without_one():
    """The frame of the flat junction crosses no bent strip. The strips are sewn to their walls first and stay there:
    the junction lies apart, not a strip. Every contact must have been tried and had no room, as for a strip: with another
    outcome at one of them the plan has lost a seam."""
    ctx, binding = _cross(profile=((2, 1, .3), (1, 2, -.4)))
    strip, junction = binding.strips[-1], binding.junctions[0].id
    cut, other = _rails(strip)
    assert (cut, other) == ({"chain:e17"}, {"chain:e20"})
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    own, before = _planned(ctx, binding)
    assert cut <= _sewn(before) and _apart(own) == [f"BEVEL_JOIN_APART {junction}"]
    plan, decisions = _planned(ctx, binding, cut)
    assert other <= _sewn(decisions)
    assert _apart(plan) == [f"BEVEL_JOIN_APART_BY_USER {junction} chain:e14 FRAME_BARRIER"]
    for planned, said in ((own, before), (plan, decisions)):
        assert len(contacts) == 4 and {said[k].outcome for k in contacts} == {StitchOutcome.FRAME_BARRIER}
        assert (junction,) in [q.patch_ids for q in planned.topology.assembly.islands]
    for topology in (own.topology, _without_the_word(plan.topology, cut)):
        def said(chain=None, **change):
            notes, decisions = [], tuple(replace(d, **change) if d.chain_id == chain else d for d in topology.assembly.decisions)
            check_bevel_joins(replace(topology, assembly=replace(topology.assembly, decisions=decisions)), binding, notes=notes)
            return notes

        assert said() == [f"BEVEL_JOIN_APART {junction}"]
        for lost in contacts:
            for outcome in _NO_ROOM:
                assert said(lost, outcome=outcome, **_MEASURED) == said()
            for change in (*(dict(outcome=outcome) for outcome in set(StitchOutcome) - _NO_ROOM), *_UNMEASURED):
                with pytest.raises(ValueError, match="^BEVEL_JOIN_JUNCTION"):
                    said(lost, **change)


def test_a_junction_takes_a_place_that_nothing_else_wants():
    """Round an inner corner, with every surface sewn to the next, the longest contact has no room: another one has."""
    ctx, binding = _cubed(_inner, walls_apart=False)
    plan, decisions = _planned(ctx, binding)
    assert len(plan.topology.assembly.islands) == 1 and not _apart(plan)
    rows = [p.evidence for p in plan.accepted if p.scope.kind == "JOIN_BEVELS" and p.evidence]
    places = [next(i for i, k in enumerate(row) if k in _sewn(decisions)) for row in rows]
    assert len(rows) == 8 and len(_sewn(decisions) & {k for row in rows for k in row}) == 8
    assert 0 < sum(place > 0 for place in places) < 8


def test_a_strip_with_a_rail_shorter_than_its_contact_comes_first_and_the_junction_is_named():
    """A thin plate with one corner pressed in. Its junction lay on the strip that now takes the wall instead."""
    def plate(x, y, z):
        return x * 2, (y if abs(y) == 1 else y / 8) / 2, z * 2 - .2 * (x < 0 and y < 0 and z > 0)

    ctx, binding = _cubed(plate)
    lengths = {a.chain_id: a.shared_length for a in ctx.relation_snapshot.patch_adjacencies.values()}
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    rails = set().union(*(side for strip in binding.strips for side in _rails(strip)))
    assert max(lengths[k] for k in contacts) > min(lengths[k] for k in rails)
    plan, decisions = _planned(ctx, binding)
    note, = _apart(plan)
    junction, = (p.id for p in binding.junctions if note == f"BEVEL_JOIN_APART {p.id}")
    own = {c.sides[0].use.chain_id for c in binding.contacts if c.sides[0].opposite.patch_id == junction}
    assert len(own) == 3 and {decisions[k].outcome for k in own} == {StitchOutcome.OVERLAP}
    assert [q.patch_ids for q in plan.topology.assembly.islands if len(q.patch_ids) == 1] == [(junction,)]


def test_a_strip_beside_the_cut_one_that_comes_off_is_noted_too():
    """Both walls of the upright strip are bent. After the cut the seams are sewn in another order: neither takes it."""
    moves = {(-1, 1, 1): (0, 0, .3), (1, 1, -1): (.5, -.4, 0), (1, 1, 1): (0, .4, 0)}
    ctx, binding = _cubed(lambda *p: tuple(a + b for a, b in zip(p, moves.get(tuple(map(round, p)), (0, 0, 0)))))
    strip, = (s for s in binding.strips if set().union(*_rails(s)) == {UP_X, UP_Y})
    own, before = _planned(ctx, binding)
    assert before[UP_X].accepted and not _apart(own)
    plan, _ = _planned(ctx, binding, {X_TOP})
    assert _apart(plan) == [f"BEVEL_JOIN_APART_BY_USER {strip.patch.id} {UP_Y} FRAME_BARRIER {UP_X} FRAME_BARRIER"]

    # Without the word it lies apart as well: both rails were tried, and the note says what refused them.
    topology = _without_the_word(plan.topology, {X_TOP})
    barrier = "FRAME_BARRIER frame cannot cross between rigid parts"

    def said(chain=None, refusals=(), **change):
        decisions = tuple(replace(d, **change) if d.chain_id == chain else d for d in topology.assembly.decisions)
        notes = []
        check_bevel_joins(replace(topology, assembly=replace(
            topology.assembly, decisions=decisions, transfer_refusals=refusals)), binding, notes=notes)
        return notes

    assert said() == [f"BEVEL_JOIN_APART {strip.patch.id} {min(UP_X, UP_Y)} {barrier} {max(UP_X, UP_Y)} {barrier}"]
    assert said(refusals=((strip.patch.id, "RAIL_OFF_ITS_WALL"),)) == said()
    for chain in (UP_X, UP_Y):
        assert all(len(said(chain, outcome=outcome, **_MEASURED)) == 1 for outcome in _NO_ROOM)
        # Anything else is a seam that the program lost: a rail not tried, a cycle, an angle that was not measured.
        for change in (*(dict(outcome=outcome, **_MEASURED) for outcome in set(StitchOutcome) - _NO_ROOM), *_UNMEASURED,
                       dict(chain_id="chain:none")):
            with pytest.raises(ValueError, match=f"^BEVEL_JOIN_DETACHED {strip.patch.id}$"):
                said(chain, **change)
    with pytest.raises(ValueError, match=f"^BEVEL_JOIN_DETACHED {strip.patch.id}$"):
        said(refusals=((strip.patch.id, "METRIC_OR_WINDING"),))


def test_a_strip_with_both_rails_cut_is_noted_by_name_alone():
    ctx, binding = _corner(cuts=("e1", "e11"))
    strip, = binding.strips
    rail, other = _rails(strip)
    first = min(rail)  # one piece named by the user, the two others cut with it
    plan, _ = _planned(ctx, binding, {first} | other)
    assert len(rail) == 3 and _apart(plan) == [f"BEVEL_JOIN_APART_BY_USER {strip.patch.id}"]
    # Either of the two cuts is enough for the note, none is not.
    for words in ({first}, other):
        check_bevel_joins(_without_the_word(plan.topology, words), binding, notes=[])
    with pytest.raises(ValueError, match="^BEVEL_JOIN_DETACHED"):
        check_bevel_joins(_without_the_word(plan.topology, {first} | other), binding, notes=[])


@pytest.mark.parametrize("up, moves", [((0, 0, 1), True), ((1, 0, 0), False), ((0, 1, 0), True)])
def test_a_cut_of_one_piece_cuts_the_whole_rail(up, moves):
    ctx, binding = _corner(up, cuts=("e1", "e11"))
    rail, other = _rails(binding.strips[0])
    assert len(rail) == 3 and len(other) == 1
    own = {d.chain_id: d for d in plan_bevel_joins(ctx, binding).filter_snapshot.directives}
    for cut in (*({k} for k in rail), rail - {min(rail)}, rail):
        _, decisions = _planned(ctx, binding, cut)
        assert _sewn(decisions) & (rail | other) == other
        for k in (rail | other) - cut:
            said = decisions[k].directive
            assert said.rule == "Join Bevels: beside the user's cut" if moves else said == own[k]


def test_a_cut_on_the_cube_changes_only_what_is_beside_it():
    ctx, binding = _cubed()
    own, before = _planned(ctx, binding)
    opening, = (o.cut for o in cycle_openings(own))
    quilts = {frozenset(q.patch_ids) for q in own.topology.assembly.islands}
    rails = {k for strip in binding.strips for rail in _rails(strip) for k in rail}
    top = {p.patch_id for p in ctx.filter_snapshot.patch_classes if p.patch_class is PatchClass.HORIZONTAL}
    upright = [top.isdisjoint(r.neighbor.id for r in s.rail_a + s.rail_b) for s in binding.strips]
    contact = {(c.junction_index, c.strip_index): c.sides[0].use.chain_id for c in binding.contacts}
    assert (len(rails), sum(upright), len(contact), len(quilts)) == (24, 4, 24, 3)
    seen = Counter()
    for i, strip in enumerate(binding.strips):
        a, b = _rails(strip)
        for cut, other in ((a, b), (b, a), (a | b, set())):
            plan, after = _planned(ctx, binding, cut)
            sewn = _sewn(before) & rails | other | ({opening} if upright[i] else set())  # the cut opens the ring
            for node in range(8):
                near = {j: k for (n, j), k in contact.items() if n == node}
                if i in near and not upright[i] and cut & _sewn(before):
                    # The strip off the top leaves it to the other one there. Beside a strip on its own no two share a
                    # surface, and the upright one goes first, as without the user.
                    sewn |= {k for j, k in near.items() if j != i and upright[j] == (not other)}
                else:  # the common belt of the top keeps it
                    sewn |= set(near.values()) & _sewn(before)
            assert _sewn(after) == sewn - cut
            assert _apart(plan) == ([] if other else [f"BEVEL_JOIN_APART_BY_USER {strip.patch.id}"])
            now = {frozenset(q.patch_ids) for q in plan.topology.assembly.islands}
            moves = {strip.patch.id, *(binding.junctions[n].id for n, j in contact if j == i)}
            sides = moves.union(p for k in a | b for p in (before[k].first_patch_id, before[k].second_patch_id))
            assert {q for q in quilts if not q & sides} <= now
            assert all(any(q - moves <= quilt for quilt in now) for q in quilts)
            changed = {k for k in before if after[k] != before[k]}
            if not cut & _sewn(before) and not upright[i]:
                assert changed == cut and plan.topology.assembly.islands == own.topology.assembly.islands
            assert changed <= a | b | {opening} | {k for (n, j), k in contact.items() if (n, i) in contact}
            seen[upright[i], len(cut & _sewn(before))] += 1
    # The one rail of an upright strip that is cut already is the opening of the ring.
    assert seen == {(True, 0): 1, (True, 1): 8, (True, 2): 3, (False, 0): 8, (False, 1): 16}


BELT, NO_BELT = "common horizontal support", "junction fallback (no common belt)"
NO_SECTOR = "junction fallback (no free sector)"
UP_X, UP_Y, X_TOP, Y_TOP, X_WALL, Y_WALL = (  # the rails that end at the corner where x, y and z are positive
    f"chain:e_v{a}_v{b}" for a, b in ((30, 70), (31, 71), (52, 72), (62, 72), (50, 70), (61, 71)))
UP, X, Y = "chain:e_v70_v71", "chain:e_v70_v72", "chain:e_v71_v72"  # the ends of its three strips


CORNER = [  # the cuts, the choice at a corner of the cube, the choice at the inner corner
    ((), (Y, BELT), (UP, NO_SECTOR)),
    ((UP_X,), (Y, BELT), (UP, NO_SECTOR)),
    ((UP_Y,), (Y, BELT), (UP, NO_SECTOR)),
    ((UP_X, UP_Y), (Y, BELT), (UP, NO_SECTOR)),
    ((X_WALL,), (Y, BELT), (UP, NO_SECTOR)),  # cut already
    ((X_TOP,), (Y, NO_BELT), (Y, NO_BELT)),
    ((Y_TOP,), (X, NO_BELT), (X, NO_BELT)),
    ((X_TOP, X_WALL), (UP, NO_BELT), (UP, NO_BELT)),
    ((X_TOP, UP_X), (UP, NO_BELT), (UP, NO_BELT)),  # the strips x and up on two walls, y on the top: no two share
    ((X_TOP, UP_Y), (UP, BELT), (Y, NO_SECTOR)),  # the strips x and up on one wall
    ((Y_TOP, UP_X), (UP, BELT), (X, NO_SECTOR)),
    ((X_TOP, Y_TOP), (UP, NO_BELT), (UP, NO_BELT)),  # the strip up shares a wall with either: the choice without the user
]


@pytest.mark.parametrize("cuts, convex, inner", CORNER)
def test_without_a_common_belt_the_junction_goes_to_the_strip_on_its_own(cuts, convex, inner):
    for transform, (contact, reason) in ((None, convex), (_inner, inner)):
        ctx, binding = _cubed(transform)
        assert {ctx.geometry_facts.vertex_facts[f"vertex:v7{i}"].angle_defect > 0 for i in range(3)} == {transform is None}
        last = len(binding.strips) - 1
        backwards = replace(binding, strips=binding.strips[::-1], contacts=tuple(
            replace(c, strip_index=last - c.strip_index) for c in binding.contacts))
        plan, other = (plan_bevel_joins(_asked(ctx, cuts), b).filter_snapshot.directives for b in (binding, backwards))
        winner, = (d for d in plan if d.chain_id in (UP, X, Y) and d.kind is SeamDirectiveKind.JOIN)
        assert (winner.chain_id, winner.rule) == (contact, f"Join Bevels: {reason}") and other == plan


@pytest.mark.parametrize("cuts, convex, inner", CORNER[:-1])
def test_at_an_inner_corner_the_choice_without_the_user_would_overlap(cuts, convex, inner):
    _planned(*_cubed(), cuts)
    ctx, binding = _cubed(_inner)
    plan, decisions = _planned(ctx, binding, cuts)
    contact, _ = inner
    kinds = {contact: SeamDirectiveKind.SPLIT, UP: SeamDirectiveKind.JOIN}
    filters = plan.context.filter_snapshot
    directives = tuple(replace(d, kind=kinds.get(d.chain_id, d.kind)) for d in filters.directives)
    turned = build_islands(replace(plan.context, filter_snapshot=replace(filters, directives=directives)),
                           *measured(plan.context))
    stitch, = (d for d in turned.decisions if d.chain_id == UP)
    assert decisions[contact].overlap_checked and decisions[contact].accepted and stitch.overlap_checked
    assert stitch.outcome is (StitchOutcome.TREE if contact == UP else StitchOutcome.OVERLAP)


def _bent_corner(transform):
    """The cube with the junction at one corner of three faces about a point off their plane."""
    from scaffold_core.tests.fixtures.strip_patches import _mesh
    source = _cubed(transform)[0].source_snapshot
    points = {k: v.position for k, v in source.vertices.items()}
    faces = {k: f.vertex_ids for k, f in source.faces.items()}
    a, b, c = faces.pop("node7")
    x, y, z = (sum(points[k][i] for k in (a, b, c)) / 3 for i in range(3))
    points["peak"] = (x, y, z + .05)
    faces.update({f"node7{p}": (p, q, "peak") for p, q in ((a, b), (b, c), (c, a))})
    base = _context(_mesh("bent_corner", points, faces, [e.vertex_ids for e in source.edges.values()]))
    binding = bind_bevels(base, strips=(), junctions=(), contacts=(), rails=(), infer_from_seams=True)
    features = run_pass_2_features(replace(base, bound_bevel_roles=binding.feature_roles))
    return run_pass_3_filters(features, FilterOptions((0, 0, 1))), binding


@pytest.mark.parametrize("transform", [None, _inner])
def test_a_bent_junction_goes_to_the_strip_on_its_own_too(transform):
    """It carries no frame: none of its contacts is rigid, and Layer 5 has no check for overlap there but the corners."""
    ctx, binding = _bent_corner(transform)
    rigidity = seam_rigidity(ctx)
    sides = [c.sides[0] for c in binding.contacts]
    soft = {s.use.chain_id for s in sides
            if not is_rigid_seam(rigidity, s.use.chain_id, s.use.patch_id, s.opposite.patch_id)}
    assert len(sides) == 24 and soft == {UP, X, Y}
    for cuts, contact in (((), UP), ((X_TOP,), Y), ((Y_TOP,), X)):
        plan, decisions = _planned(ctx, binding, cuts)
        assert soft & _sewn(decisions) == {contact} and not _apart(plan)
        assert not decisions[contact].overlap_checked


def test_two_strips_off_the_top_at_a_bent_inner_corner_leave_the_junction_to_one_of_them():
    """The upright strip goes first, as at the flat corner below. The junction has no frame: the corners at an end of the
    contact say that it overlaps there. The written map: tests/blender/test_scaffold_partial.py."""
    cuts, _, (contact, _) = CORNER[-1]
    plan, decisions = _planned(*_bent_corner(_inner), cuts)
    assert (cuts, contact) == ((X_TOP, Y_TOP), UP)
    assert (decisions[UP].outcome, decisions[UP].reason) == (StitchOutcome.OVERLAP, STITCH_NO_ROOM_REASON)
    assert decisions[X].accepted and not decisions[X].overlap_checked and not _apart(plan)


def test_a_junction_the_first_strip_cannot_take_goes_to_the_next_one():
    """The upright strip shares a wall with either of the two (DD-55), so it goes first, and there the junction overlaps.
    It is sewn by one contact, whatever the plan says of the others."""
    cuts, _, (contact, _) = CORNER[-1]
    assert _planned(*_cubed(), cuts)[1][contact].accepted
    ctx, binding = _cubed(_inner)
    plan, decisions = _planned(ctx, binding, cuts)
    assert decisions[contact].outcome is StitchOutcome.OVERLAP and decisions[contact].overlap_checked
    assert {UP, X, Y} & _sewn(decisions) == {X} and not _apart(plan)
    assert [decisions[k].directive.kind.value for k in (contact, X, Y)] == ["JOIN", "SPLIT", "SPLIT"]


def test_every_junction_waits_and_names_all_its_contacts():
    """Beside a cut of the user and without one. The first contact is the one the plan joins."""
    ctx, binding = _cubed()
    contacts = {}
    for c in binding.contacts:
        contacts.setdefault(c.sides[0].opposite.patch_id, set()).add(c.sides[0].use.chain_id)
    cuts = [(), *(cut for strip in binding.strips for cut in _rails(strip))]
    assert len(contacts) == 8 and len(cuts) == 25
    for cut in cuts:
        plan, _ = _planned(ctx, binding, cut)
        rows = [p.evidence for p in plan.accepted if p.scope.kind == "JOIN_BEVELS" and p.evidence]
        assert sorted(map(sorted, rows)) == sorted(map(sorted, contacts.values()))
        kinds = {d.chain_id: d.kind.value for d in plan.context.filter_snapshot.directives}
        assert all([kinds[k] for k in row] == ["JOIN", "SPLIT", "SPLIT"] for row in rows)


def test_the_contacts_of_a_junction_are_tried_by_the_rank_that_chose_the_first():
    """Four strips lie alike, and only the lengths of their ends tell them apart: 1.32, 1.22, 1.1 and 1."""
    ctx, binding = _cross(places=(("v2_1", (2.1, 1., 0.)), ("v2_2", (2.3, 2.2, 0.))))
    for cut in (cut for strip in binding.strips for cut in _rails(strip)):
        plan, _ = _planned(ctx, binding, cut)
        row, = (p.evidence for p in plan.accepted if p.scope.kind == "JOIN_BEVELS" and p.evidence)
        assert row == ("chain:e14", "chain:e13", "chain:e6", "chain:e10")


def test_a_full_turn_of_corners_is_room_enough():
    """A sheet folded along a line through the bent junction. Whichever rail is cut, a whole turn lies sewn round one
    corner of the junction at least, and it has a place there: the sheet is flat."""
    fold = {(x, y): (.5 * (x + y), .5 * (x - y)) for x in range(4) for y in range(x)}
    ctx, binding = _cross(places=tuple((f"v{x}_{y}", (m + d * cos(.5), m - d * cos(.5), sqrt(2.) * d * sin(.5)))
                                       for (x, y), (m, d) in fold.items()))
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    for cut in (cut for strip in binding.strips for cut in _rails(strip)):
        _, decisions = _planned(ctx, binding, cut)
        sewn, = contacts & _sewn(decisions)
        assert not decisions[sewn].overlap_checked  # no frame: the corners answer
        assert not any(decisions[k].reason == STITCH_NO_ROOM_REASON for k in contacts)


@pytest.mark.parametrize("at_contact", [False, True], ids=("rail", "contact"))
def test_only_what_ends_at_a_junction_of_the_cut_strip_may_lie_apart(at_contact):
    """The plan of one cut on the cube, with one strip or junction unsewn by hand. A junction sewn twice is refused.
    Beside a cut contact only its junction may."""
    ctx, binding = _cubed()
    end = binding.strips[0].start[0]
    plan, _ = _planned(ctx, binding, {end.use.chain_id} if at_contact else _rails(binding.strips[0])[0])
    sewn = plan.topology.stitched_chain_ids
    joined = {d.chain_id for d in plan.context.filter_snapshot.directives if d.kind is SeamDirectiveKind.JOIN}
    nodes = {s.patch.id: {end[0].opposite.patch_id for end in (s.start, s.end)} for s in binding.strips}
    cut = binding.strips[0].patch.id
    seams = {s.patch.id: set().union(*_rails(s)) for s in binding.strips}
    contacts = {p.id: {c.sides[0].use.chain_id for c in binding.contacts if c.sides[0].opposite.patch_id == p.id}
                for p in binding.junctions}
    near = {end.opposite.patch_id} if at_contact else nodes[cut] | {p for p, at in nodes.items() if at & nodes[cut]}
    seen = Counter()
    for patch, chains in (*seams.items(), *contacts.items()):
        unsewn = replace(plan.topology, stitched_chain_ids=sewn - chains)
        notes = []
        if patch in near:
            check_bevel_joins(unsewn, binding, notes=notes)
            (_, name, *outcomes), = (note.split() for note in notes)
            assert name == patch and set(outcomes[::2]) == chains & joined
        else:
            error = f"BEVEL_JOIN_DETACHED {patch}$" if patch in seams else "BEVEL_JOIN_JUNCTION"
            with pytest.raises(ValueError, match=f"^{error}"):
                check_bevel_joins(unsewn, binding, notes=notes)
        seen[patch in seams, patch in near] += 1
    strips, corners = (0, 1) if at_contact else (5, 2)
    assert seen == Counter({(True, True): strips, (True, False): 12 - strips, (False, True): corners, (False, False): 8 - corners})
    for chains in contacts.values():
        assert len(chains) == 3 and len(chains & sewn) == 1
        twice = replace(plan.topology, stitched_chain_ids=sewn | {min(chains - sewn)})
        with pytest.raises(ValueError, match="^BEVEL_JOIN_JUNCTION"):
            check_bevel_joins(twice, binding, notes=[])


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize("inner", [False, True])
def test_a_cut_of_a_rail_beside_an_inclined_end_keeps_the_plan_but_for_two(side, inner):
    """A strip cut off the floor or the top leaves its two junctions to bent strips on their own. Layer 5 does not sew
    a flat junction to those, and the next contact takes it. Stated limit: a strip cut off so that only the detached end
    holds it goes with that end, and the belt cut is refused."""
    ctx, binding = _curved_input(side=side, inner=inner)
    own = _planned(ctx, binding)[0].belt.members
    names = {p.id: p.source_face_ids[0] for p in ctx.topology_snapshot.patches.values()}
    assert {names[p] for p in own} == {"base01", "strip010", "strip011"}
    belts, planned, later, refused = 0, 0, set(), set()
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    for strip in binding.strips:
        for cut, rail in zip(_rails(strip), (strip.rail_a, strip.rail_b)):
            key = names[strip.patch.id], names[rail[0].opposite.patch_id]
            try:
                plan, decisions = _planned(ctx, binding, cut)
            except ValueError as exc:
                assert str(exc) == "BELT_CUT_CLUSTER_CHANGED"
                refused.add(key)
                continue
            planned += 1
            assert not _apart(plan)
            if tried := [d for k, d in decisions.items() if k in contacts and d.outcome is StitchOutcome.FRAME_BARRIER]:
                later.add(key)
                assert len(tried) == 2
            if plan.belt:
                belts += 1
                assert plan.belt.members == own
    assert later == {("strip200", "base20"), ("strip210", "base21")}
    assert refused == {("strip201", "base20"), ("strip211", "base21")}
    assert (planned, belts) == (22, 14)


def test_without_a_change_of_side_the_junction_keeps_its_choice():
    """Two strips on f0 and two on f2, one of them on both. The fourth shares no surface, but the first is chosen."""
    ctx, binding = _cross()
    filters = ctx.filter_snapshot
    classes = tuple(replace(c, patch_class=PatchClass.VERTICAL if c.patch_id in ("patch:seed:f6", "patch:seed:f8")
                            else PatchClass.HORIZONTAL) for c in filters.patch_classes)
    ctx = replace(ctx, filter_snapshot=replace(filters, patch_classes=classes))
    first, left, right, _ = (_rails(s) for s in binding.strips)
    joined = {d.chain_id for d in plan_bevel_joins(ctx, binding).filter_snapshot.directives if d.kind is SeamDirectiveKind.JOIN}
    already = [rail for rail in (*left, *right) if not rail & joined]
    assert len(already) == 2 and set().union(*first) <= joined
    for cut in (set(), *already, set().union(*already)):
        assert _winner(_asked(ctx, cut), binding).chain_id == "chain:e6"
    for cut in first:
        assert _winner(_asked(ctx, cut), binding).chain_id == "chain:e14"


def test_a_cut_of_an_upright_bevel_leaves_the_top_and_the_floor_as_they_are():
    ctx, binding = _cubed()
    flat = {p.patch_id for p in ctx.filter_snapshot.patch_classes
            if p.patch_class is PatchClass.HORIZONTAL and not p.is_bevel}

    def sheets(cut=()):
        plan, _ = _planned(ctx, binding, cut)
        return {(q.patch_ids, q.stitched_chain_ids) for q in plan.topology.assembly.islands if flat & set(q.patch_ids)}

    before = sheets()
    rails = [rail for s in binding.strips if flat.isdisjoint(r.neighbor.id for r in s.rail_a + s.rail_b)
             for rail in _rails(s)]
    assert len(flat) == len(before) == 2 and len(rails) == 8
    assert all(sheets(rail) == before for rail in rails)


def test_one_cut_at_every_upright_strip_of_the_cube():
    ctx, binding = _cubed()
    own, before = _planned(ctx, binding)
    for wall in (0, 1):  # off the two walls x, off the two walls y
        cut = {f"chain:e_v{i}{wall}_v{i + 4}{wall}" for i in range(4)}
        plan, after = _planned(ctx, binding, cut)
        opening, = (o.cut for o in cycle_openings(own))
        assert _sewn(after) == (_sewn(before) | {opening}) - cut and not _apart(plan)
        assert sorted(len(q.patch_ids) for q in plan.topology.assembly.islands) == [1, 1, 3, 3, 9, 9]


@pytest.mark.parametrize("mesh", ["inner corner", "window"])
def test_a_cut_at_every_upright_strip_is_planned(mesh):
    """One rail of each strip between two walls: strip by strip, and all at once."""
    if mesh == "window":
        from scaffold_core.tests.test_belt_openings import _window
        base, binding = _window(with_binding=True)
        base = replace(base, bound_bevel_roles=binding.feature_roles)
        ctx = run_pass_3_filters(run_pass_2_features(base), FilterOptions((0, 0, 1)))
    else:
        ctx, binding = _cubed(_inner)
    walls = {p.patch_id for p in ctx.filter_snapshot.patch_classes if p.patch_class is PatchClass.VERTICAL}
    upright = [_rails(s) for s in binding.strips if walls.issuperset(r.neighbor.id for r in s.rail_a + s.rail_b)]
    assert len(upright) == 4
    for side in (0, 1):
        for cut in (*(rails[side] for rails in upright), set().union(*(rails[side] for rails in upright))):
            plan, decisions = _planned(ctx, binding, cut)
            others = set().union(*(rails[1 - side] for rails in upright if rails[side] <= cut))
            assert others <= _sewn(decisions) and not _apart(plan)


def test_a_cut_of_a_free_end_or_a_contact_is_kept_and_a_cut_by_another_rule_is_refused():
    ctx, cross = _cross()
    binding = BevelBinding((cross.strips[0],), (), ())
    own, asked = (plan_bevel_joins(c, binding).filter_snapshot for c in (ctx, _asked(ctx, ["chain:e6"])))
    assert [d.chain_id for d in asked.directives if d.by_user] == ["chain:e6"]
    assert {d.seam: d.kind for d in asked.directives} == {d.seam: d.kind for d in own.directives}
    assert {d for d in own.directives if d.chain_id != "chain:e6"} < set(asked.directives)
    refused = 0
    for ctx, binding in ((ctx, cross), _cubed()):
        contacts = [c.sides[0].use.chain_id for c in binding.contacts]
        rails = [k for strip in binding.strips for rail in _rails(strip) for k in rail]
        for k in contacts + rails:
            with pytest.raises(ValueError, match=f"^BEVEL_JOIN_CONFLICT {k}$"):
                plan_bevel_joins(_asked(ctx, [k], "user"), binding)
            refused += 1
    assert refused == 12 + 48


@pytest.mark.parametrize("make", [_cross, _cubed], ids=("one junction", "cube"))
def test_a_junction_leaves_by_the_contacts_the_user_cut(make):
    """With one of its contacts cut, or all but one, it lies at another one. With all cut it lies apart, and only then
    is it named, with no outcome: the plan joins nothing of it. No other seam changes, and no strip is named."""
    ctx, binding = make()
    own = _sewn(_planned(ctx, binding)[1])
    contacts = {c.sides[0].use.chain_id for c in binding.contacts}
    for i, junction in enumerate(binding.junctions):
        row = [c.sides[0].use.chain_id for c in binding.contacts if c.junction_index == i]
        for n in (1, len(row) - 1, len(row)):
            for cut in combinations(row, n):
                plan, decisions = _planned(ctx, binding, cut)
                assert _sewn(decisions) - contacts == own - contacts
                assert _sewn(decisions) & contacts - {*row} == own & contacts - {*row}
                assert len(_sewn(decisions) & {*row}) == (n < len(row))
                assert _apart(plan) == [f"BEVEL_JOIN_APART_BY_USER {junction.id}"] * (n == len(row))
        with pytest.raises(ValueError, match="^BEVEL_JOIN_JUNCTION"):
            check_bevel_joins(_without_the_word(plan.topology, row), binding, notes=[])


def _orders(source):
    """The mesh, its rows reversed and shuffled."""
    yield source
    for seed in (None, 0, 1, 2):
        def mixed(keys):
            keys = list(keys)[::-1]
            if seed is not None:
                Random(seed).shuffle(keys)
            return keys

        yield replace(source, selected_face_ids=tuple(mixed(source.selected_face_ids)), **{
            kind: {k: getattr(source, kind)[k] for k in mixed(getattr(source, kind))} for kind in ("vertices", "edges", "faces")})


def test_the_decisions_do_not_depend_on_order_names_turn_or_place():
    from scaffold_core.tests.test_lattice_invariance import moved, turned
    from scaffold_core.tests.test_layer_4_bevels import _permuted

    placements = [(0., 0.), (37., 40.), (-71., -60.)]  # degrees with the up axis, metres

    def place(still, *keys):
        return frozenset(still.vertices[v].position for v in keys)

    def by_place(still, ctx, binding, cuts):
        """What the plan decides at every seam, by the places of its vertices in the mesh as built."""
        def at(chain):
            return place(still, *(v for e in ctx.topology_snapshot.chains[chain].source_edge_ids for v in still.edges[e].vertex_ids))

        seams = {at(a.chain_id): a.chain_id for a in ctx.relation_snapshot.patch_adjacencies.values()}
        plan = plan_quilts(_asked(ctx, [seams[key] for key in cuts]), binding)
        found = {d.chain_id: (d.accepted, d.directive.kind, d.directive.by_user) for d in plan.topology.assembly.decisions}
        for opening in cycle_openings(plan):  # which of the two rails of one strip opens a ring is a tie by source (DD-56)
            pair, = (a | b for a, b in map(_rails, binding.strips) if opening.cut in a | b)
            assert opening.default_by_source and {found.pop(k)[0] for k in pair} == {False, True}
        return {at(k): said for k, said in found.items()}

    source = make_corner_bevel_source(rows=3, marked=False)
    a, b = (place(source, *(f"p{i}_{j}" for j in range(4))) for i in (1, 2))
    for up, cuts in product(((0, 0, 1), (1, 0, 0), (0, 1, 0)), ([a], [b], [a, b])):
        found = [by_place(still, *_corner(turned(up, degrees), source=moved(still, degrees, offset)), cuts)
                 for (degrees, offset), still in product(placements, _orders(source))]
        assert len(found[0]) == 2 and sum(user for *_, user in found[0].values()) == len(cuts)
        assert len(found) == 15 and all(other == found[0] for other in found)

    source = _cubed(_inner)[0].source_snapshot
    meshes = []
    for (degrees, offset), still in product(placements, [*_orders(source), *(_permuted(source, seed)[0] for seed in (3, 4))]):
        ctx = _context(moved(still, degrees, offset))
        binding = bind_bevels(ctx, strips=(), junctions=(), contacts=(), rails=(), infer_from_seams=True)
        features = run_pass_2_features(replace(ctx, bound_bevel_roles=binding.feature_roles))
        meshes.append((still, run_pass_3_filters(features, FilterOptions(turned((0, 0, 1), degrees))), binding))
    ends = [place(source, *k.removeprefix("chain:e_").split("_")) for k in (UP_X, UP_Y, X_TOP, Y_TOP, X_WALL, Y_WALL)]
    for cuts in ([], *([k] for k in ends), ends[:2], ends[1:3], ends[3:]):
        found = [by_place(*mesh, cuts) for mesh in meshes]
        assert len(found[0]) in (46, 48) and sum(user for *_, user in found[0].values()) == len(cuts)
        assert len(found) == 21 and all(other == found[0] for other in found)
