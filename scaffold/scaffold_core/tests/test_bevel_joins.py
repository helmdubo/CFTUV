"""
Layer: tests

Rules:
- Exercise an explicit request after normal classification, using real side bindings.
- Check both directives and actual G5 stitching. No Blender or Face Strength.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline import bevel_binding, bevel_joins
from scaffold_core.pipeline.bevel_binding import BevelBinding, BevelChainKind, bevel_chain_roles, bind_bevels
from scaffold_core.pipeline.bevel_joins import check_bevel_joins
from scaffold_core.pipeline.chain_structure import ChainStructure
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.passes import run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import make_corner_bevel_source
from scaffold_core.tests.fixtures.planning import (
    cycle_openings, plan_belt_cut, plan_bevel_joins, plan_quilts, ring_openings, solve_opened,
)
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source
from scaffold_core.tests.test_bevel_binding import _context
from scaffold_core.user_filters.model import FilterOptions, PatchClass, SeamDirectiveKind


def _corner(up=(0, 0, 1), cuts=(), turn=0):
    source = make_corner_bevel_source(rows=3, marked=False)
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


def _cross(up=(0, 0, 1), slopes=(), profile=()):
    # The four outer corners are ordinary surfaces. f4 touches the four strip ends.
    source = make_quad_grid_source(3, 3)
    vertices = dict(source.vertices)
    for (x, y), slope in zip(((0, 1), (0, 2), (3, 1), (3, 2)), slopes):
        key = f"v{x}_{y}"
        vertices[key] = replace(vertices[key], position=(x, y + slope, 0))
    for x, y, z in profile:
        key = f"v{x}_{y}"
        vertices[key] = replace(vertices[key], position=(x, y, z))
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
