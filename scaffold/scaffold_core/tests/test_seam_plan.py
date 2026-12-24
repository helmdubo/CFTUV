"""
Layer: tests

Rules:
- Change edge/face numbering and profile density independently of support identity.
- Inspect planned requests and real G5 decisions separately. Never retry placement.
"""

from dataclasses import replace
from math import acos, cos, dist, pi, radians, sin

import pytest

from scaffold_core.layer_3_relations.line_lattice import walks
from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands, seam_rigidity
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.bevel_joins import bevel_proposals
from scaffold_core.pipeline.display.spines import surface_spines
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.seam_plan import _wall_rings, resolve_seams
from scaffold_core.pipeline.slope_bands import slope_proposals
from scaffold_core.tests.fixtures.planning import cycle_openings, measured, plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.fixtures.capped_prism import make_capped_square_prism_all_seams_source
from scaffold_core.tests.fixtures.strip_patches import _mesh as _named_mesh
from scaffold_core.tests.test_bevel_joins import _corner
from scaffold_core.tests.test_lattice_invariance import premise, relations, solve, without_step
from scaffold_core.tests.test_mesh_lines import mesh_lines, step_relations
from scaffold_core.tests.test_slope_bands import _pitch
from scaffold_core.user_filters.model import (
    FilterOptions, PatchClassRule, RULE_BEVEL_WITH_ITS_SURFACES, RULE_PREFER_HORIZONTAL, SeamDirectiveKind,
)


def _belt(panels, reverse):
    """Extrude consecutive sections. A panel is named at its first station."""
    points, faces, names, starts = {}, [], [], {}
    for name, stations in panels:
        starts[name] = len(names)
        for x, y in stations:
            n = len(names)
            points[f"b{n}"] = (x, y, 0.)
            points[f"t{n}"] = (x, y, 3.)
            names.append(name)
    for i in range(len(names)):
        j = (i+1) % len(names)
        faces.append((f"b{i}", f"b{j}", f"t{j}", f"t{i}"))
    seams = [(f"b{i}", f"t{i}") for i in starts.values()]
    if reverse:
        faces.reverse()
        names.reverse()
    source = _mesh("belt", points, faces, seams)
    base = run_pass_1_relations(run_pass_0(source))
    owners = {p.id: names[int(p.source_face_ids[0][1:])] for p in base.topology_snapshot.patches.values()}
    roles, rails = [], []
    for name in starts:
        if not name.startswith("corner"):
            continue
        group = [f"f{i}" for i, n in enumerate(names) if n == name]
        roles.append(frozenset(group))
        rows = [source.faces[f].edge_ids for f in (group[::-1] if reverse else group)]
        rails.append(("OPEN", (rows[0][3],), (rows[-1][1],), tuple(r[0] for r in rows), tuple(r[2] for r in rows)))
    binding = None
    if roles:
        binding = bind_bevels(base, strips=tuple(roles), junctions=(), rails=tuple(rails), contacts=())
        base = replace(base, bound_bevel_roles=binding.feature_roles)
    context = run_pass_3_filters(run_pass_2_features(base), FilterOptions((0., 0., 1.)))
    return context, binding, owners


def _walls_beside(top, owners, seam):
    """The names of the two walls a seam lies between. A corner bevel beside it is passed to its other rail."""
    def sides(chains):
        return {u.patch_id for u in top.patch_chains.values() if u.chain_id in chains}

    beside = sides({seam})
    for bevel in [p for p in beside if owners[p].startswith("corner")]:
        beside |= sides({u.chain_id for u in top.patch_chains.values() if u.patch_id == bevel})
    return {owners[p] for p in beside if not owners[p].startswith("corner")}


def _assert_opening(data, pair):
    context, binding, owners = data
    plan = plan_quilts(context, binding)
    opening, = cycle_openings(plan)
    assert _walls_beside(context.topology_snapshot, owners, opening.cut) == pair
    assert opening.default_by_source
    assert f"CYCLE_CUT_DEFAULT_SOURCE_ORDER {opening.cut}" in plan.notes
    assert len(plan.topology.assembly.islands) == 1
    decision, = (d for d in plan.topology.assembly.decisions if not d.accepted)
    assert decision.chain_id == opening.cut
    # The plan names the seam and asks for nothing; the assembly finds the ring whole and leaves the seam cut.
    assert decision is plan.topology.assembly.decisions[-1] and decision.outcome is StitchOutcome.CYCLE
    assert opening.cut not in {d.chain_id for d in plan.context.filter_snapshot.directives if d.kind is SeamDirectiveKind.SPLIT}
    scope, = (p.scope for p in plan.accepted if p.scope.kind == "CYCLE_CUT")
    selected, = (p for p in plan.accepted if p.scope == scope)
    assert selected.evidence is opening
    assert scope.patch_ids == owners.keys()
    assert len(scope.patch_chain_ids) == 2 * len(scope.chain_ids)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("segments", range(6))
@pytest.mark.parametrize("radii", [(.2, .2, .2, .2), (.4, .2, .2, .1)])
def test_a_sharp_corner_and_a_bound_transition_open_between_the_same_walls(reverse, segments, radii):
    panels = []
    for i, (x, y) in enumerate(((0., 0.), (6., 0.), (6., 4.), (0., 4.))):
        if segments:
            r = radii[i]
            centre = (r if not x else x-r, r if not y else y-r)
            angles = [pi + (i + j/segments)*pi/2 for j in range(segments+1)]
            arc = [(centre[0]+r*cos(a), centre[1]+r*sin(a)) for a in angles]
            panels.append((f"corner{i}", arc[:-1]))
            x, y = arc[-1]
        panels.append((f"wall{i}", [(x, y)]))
    # All four corners tie. The first face of the source is wall 0, or the bevel behind it, or wall 3 in reverse.
    _assert_opening(_belt(panels, reverse), {"wall0", "wall3" if segments or reverse else "wall1"})


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("n", [6, 16, 24, 48])
def test_arc_density_does_not_choose_a_different_end(reverse, n):
    angles = [pi*i/n for i in range(n)]
    panels = [
        ("outer", [(3*cos(a), 3*sin(a)) for a in angles]),
        ("left", [(-3., 0.)]),
        ("inner", [(-2.5*cos(a), 2.5*sin(a)) for a in angles]),
        ("right", [(2.5, 0.)]),
    ]
    _assert_opening(_belt(panels, reverse), {"outer", "right"})


def test_symmetric_ring_reports_source_tie_without_sorting_world_axes():
    points = [(0., 0.), (6., 0.), (6., 4.), (0., 4.)]
    cuts = []
    for shape in (points, [(-y, x) for x, y in points]):
        context, _, _ = _belt([(f"wall{i}", [p]) for i, p in enumerate(shape)], False)
        plan = plan_quilts(context)
        opening, = cycle_openings(plan)
        assert opening.default_by_source
        assert f"CYCLE_CUT_DEFAULT_SOURCE_ORDER {opening.cut}" in plan.notes
        cuts.append(opening.cut)
    assert cuts[0] == cuts[1]


@pytest.mark.parametrize("filters", [FilterOptions(), FilterOptions((0., 0., 1.))], ids=["no_up", "up_z"])
def test_equal_corners_open_away_from_a_wall_with_a_window(filters):
    """The wall with the window comes first in the source, so the order of the source alone would open beside it."""
    plan = [(0., 0.), (6., 0.), (6., 4.), (0., 4.)]
    points = {f"{n}{i}": (x, y, z) for i, (x, y) in enumerate(plan) for n, z in (("b", 0.), ("t", 3.))}
    points.update(h0=(2., 0., 1.), h1=(4., 0., 1.), h2=(4., 0., 2.), h3=(2., 0., 2.))
    rim, hole = ("b0", "b1", "t1", "t0"), ("h0", "h1", "h2", "h3")
    faces = [(rim[k], rim[(k+1) % 4], hole[(k+1) % 4], hole[k]) for k in range(4)]
    faces += [(f"b{i}", f"b{(i+1) % 4}", f"t{(i+1) % 4}", f"t{i}") for i in range(1, 4)]
    context, quilts, _ = solve(_mesh("room", points, faces, [(f"b{i}", f"t{i}") for i in range(4)]), filters)
    opening, = cycle_openings(quilts)
    assert set(context.geometry_facts.chain_facts[opening.cut].source_vertex_run) == {"b2", "t2"}


def test_of_equal_seams_those_of_a_wall_with_a_window_are_sewn_last():
    """The third wall has the window. The source order alone would sew its two seams first."""
    points = {f"{n}{i}": (x, y, z) for i, (x, y) in enumerate([(0., 0.), (4., 0.), (4., 4.), (0., 4.)])
              for n, z in (("b", 0.), ("t", 3.))}
    points.update(h0=(3., 4., 1.), h1=(1., 4., 1.), h2=(1., 4., 2.), h3=(3., 4., 2.))
    rim, hole = ("b2", "b3", "t3", "t2"), ("h0", "h1", "h2", "h3")
    plain = [(f"b{i}", f"b{(i+1) % 4}", f"t{(i+1) % 4}", f"t{i}") for i in range(4)]
    faces = plain[:2] + [(rim[k], rim[(k+1) % 4], hole[(k+1) % 4], hole[k]) for k in range(4)] + plain[3:]
    context = relations(_mesh("room", points, faces, [(f"b{i}", f"t{i}") for i in range(4)]))
    decisions = build_islands(context, *measured(context)).decisions
    assert all(d.priority_tie for d in decisions)
    runs = [set(context.geometry_facts.chain_facts[d.chain_id].source_vertex_run) for d in decisions]
    assert runs == [{"b0", "t0"}, {"b1", "t1"}, {"b3", "t3"}, {"b2", "t2"}]


def _court(rise, first, reverse):
    """Four walls around a court with one sharp corner, seam 0; only the bottom rim returns, seam 2 is higher. Each
    wall is four triangles around a vertex 1.5 m up its middle, which stands out by rise. first: the wall that comes
    first in the source order. reverse: the walls face the other way."""
    plan = [(0., 0.), (4., 0.), (4., 3.), (.5, 3.)]
    points, faces, seams = {}, [], []
    for k in range(4):
        i, j = (first + k) % 4, (first + k + 1) % 4
        (x, y), (u, v) = plan[i], plan[j]
        size = dist(plan[i], plan[j])
        points.update({f"b{i}": (x, y, 0.), f"t{i}": (x, y, 4. if i == 2 else 3.),
                       f"m{i}": ((x + u) / 2 + rise * (v - y) / size, (y + v) / 2 + rise * (x - u) / size, 1.5)})
        rim = (f"b{i}", f"b{j}", f"t{j}", f"t{i}")[::-1 if reverse else 1]
        faces.extend((a, b, f"m{i}") for a, b in zip(rim, rim[1:] + rim[:1]))
        seams.append((f"b{i}", f"t{i}"))
    return _mesh("court", points, faces, seams)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("first", range(4))
def test_a_ring_of_walls_that_are_not_planar_opens_at_the_corner_of_the_flat_ring(first, reverse):
    for rise in (0., .04):
        source = _court(rise, first, reverse)
        context, plan, result = solve(source)
        # Drawn flat, a corner of a wall is the two angles of its triangles there, over the right angle by tau times:
        over = []
        for i in range(4):
            b, m, side = (source.vertices[k].position for k in (f"b{i}", f"m{i}", f"b{(i + 1) % 4}"))
            over.append((acos(dist(b, side) / 2 / dist(b, m)) + acos(1.5 / dist(b, m)) - pi / 2) / 1e-4)
        (walk, closed), = [(ids, closed) for ids, closed in mesh_lines(context.relation_snapshot) if closed]
        assert len(walk) == 4  # only the bottom rim returns
        for r in step_relations(context.relation_snapshot, walk, closed):
            i = int(r.node_id[-1])
            assert r.closure.residual / 1e-4 == pytest.approx(over[i - 1] + over[i], abs=1e-6)
            premise(1. < r.closure.residual / 1e-4 < 10. if rise else r.closure.exact, "1 to 10 tau off, or flat")
        # The spine asks for an exact development, the ring does not.
        assert any(s.status == "CLOSED" for s in surface_spines(context, inspect_chain_structure(context))) is not bool(rise)
        opening, = cycle_openings(plan)
        assert set(context.geometry_facts.chain_facts[opening.cut].source_vertex_run) == {"b0", "t0"}
        assert result.uv_cut_chain_ids == (opening.cut,)


def _same_lines_stored_otherwise(context):
    """The steps of the lines and the runs themselves in another order, from another run, and backwards."""
    relations = context.relation_snapshot
    mesh, steps = relations.line_lattice, tuple(relations.line_lattice.following.items())
    runs = relations.patch_chain_directional_evidence
    assert steps
    for start in range(4):
        for step in (1, -1):
            yield replace(context, relation_snapshot=replace(
                relations, patch_chain_directional_evidence=(*runs[start:], *runs[:start])[::step],
                line_lattice=replace(mesh, following=dict((*steps[start:], *steps[:start])[::step]))))


@pytest.mark.parametrize("radius", [0., .3])
def test_the_opening_does_not_depend_on_the_order_the_lattice_stores_its_lines_in(radius):
    plan_of_walls = [(0., 0.), (6., 0.), (6., 4.), (0., 4.)]
    panels = []
    for i, (x, y) in enumerate(plan_of_walls):
        if radius:  # a bound bevel at each corner: the opening is one of two seams
            dx, dy = (1 if not x else -1), (1 if not y else -1)
            ends = [(x, y + dy * radius), (x + dx * radius, y)]
            first, last = ends if i % 2 == 0 else ends[::-1]
            panels.append((f"corner{i}", [first]))
            x, y = last
        panels.append((f"wall{i}", [(x, y)]))
    context, binding, _ = _belt(panels, False)
    base = plan_quilts(context, binding)
    opening, = cycle_openings(base)
    for other in _same_lines_stored_otherwise(context):
        plan = plan_quilts(other, binding)
        assert cycle_openings(plan) == (opening,) and plan.topology.uv_cut_chain_ids == base.topology.uv_cut_chain_ids


def test_wall_rings_open_in_source_order_not_in_the_order_of_ids():
    points, faces, seams = {}, {}, []
    for name, x0 in (("b", 0.), ("a", 9.)):
        for i, (x, y) in enumerate(((0., 0.), (6., 0.), (6., 4.), (0., 4.))):
            points[f"{name}b{i}"], points[f"{name}t{i}"] = (x0 + x, y, 0.), (x0 + x, y, 3.)
            faces[f"{name}{i}"] = (f"{name}b{i}", f"{name}b{(i+1) % 4}", f"{name}t{(i+1) % 4}", f"{name}t{i}")
            seams.append((f"{name}b{i}", f"{name}t{i}"))
    context = run_pass_3_filters(run_pass_2_features(run_pass_1_relations(run_pass_0(
        _named_mesh("rings", points, faces, seams)))), FilterOptions((0., 0., 1.)))
    openings = cycle_openings(plan_quilts(context))
    assert [{v[0] for v in context.geometry_facts.chain_facts[o.cut].source_vertex_run} for o in openings] == [{"b"}, {"a"}]
    for other in _same_lines_stored_otherwise(context):
        assert cycle_openings(plan_quilts(other)) == openings


def test_a_ring_of_spines_that_is_no_line_of_the_lattice_is_left_to_the_joins():
    # The spines of a closed box close six times round it, but the line of a rim stops at every corner, where the
    # cap behind it turns (DD-56): no line returns, and no ring is opened.
    context, plan, result = solve(make_capped_square_prism_all_seams_source())
    spines = surface_spines(context, inspect_chain_structure(context))
    assert sum(s.status == "CLOSED" for s in spines if len(s.uses) > 1) == 6
    assert not context.relation_snapshot.line_lattice.following
    assert not any(closed for _, closed in mesh_lines(context.relation_snapshot))
    assert cycle_openings(plan) == ()


def test_a_line_that_stops_at_one_hinge_is_no_ring():
    context, plan, _ = solve(_court(0., 0, False))
    assert len(cycle_openings(plan)) == 1
    lattice = context.relation_snapshot.line_lattice
    following = {a: b for a, (b, _) in lattice.following.items()}
    steps, = (ids for ids, closed in walks(following, following) if closed)
    assert len(steps) == 4  # only the bottom rim returns
    for run in steps:
        assert cycle_openings(plan_quilts(without_step(context, run))) == ()


def _four_walls(*, split=False, jog=0.):
    """A room 4 x 3 whose top rim does not return. split: the foot of wall 0 is the seam of two flaps, so two sides of
    the wall. jog: the upper part of the hinge 0 stands aside, so that the hinge bends while both walls keep their feet."""
    plan, heights = ((0., 0.), (4., 0.), (4., 3.), (0., 3.)), (3., 3., 4., 3.)
    points = {f"{i}{k}": (*(v + (jog if not i and k > 1 else 0.) for v in (x, y)), (0., 1., 2., heights[i])[k])
              for i, (x, y) in enumerate(plan) for k in range(4)}
    faces = [(f"{i}{k}", f"{(i+1) % 4}{k}", f"{(i+1) % 4}{k+1}", f"{i}{k+1}") for i in range(4) for k in range(3)]
    seams = [(f"{i}{k}", f"{i}{k+1}") for i in range(4) for k in range(3)]
    if split:
        points.update(m=(2., 0., 0.), p=(1., -1., 0.), q=(3., -1., 0.))
        faces[0] = ("00", "m", "10", "11", "01")
        faces += [("m", "00", "p"), ("10", "m", "q")]
        seams += [("00", "m"), ("m", "10")]
    return _mesh("room", points, faces, seams)


@pytest.mark.parametrize("change, opened", [({}, 1), ({"split": True}, 0), ({"jog": .5}, 0)])
def test_a_ring_has_one_side_on_every_wall_and_a_straight_seam_at_every_corner(change, opened):
    context, plan, _ = solve(_four_walls(**change))
    following = {a: b for a, (b, _) in context.relation_snapshot.line_lattice.following.items()}
    assert any(closed and len(ids) >= 4 for ids, closed in walks(following, following))  # the foot returns every time
    assert len(_wall_rings(context, inspect_chain_structure(context))) == len(cycle_openings(plan)) == opened


def test_a_ring_over_a_three_sided_panel_is_left_to_the_joins():
    """Two triangles and two trapezoids on a 2 x 3 foot: 60 and 120 degrees meet at every corner, so the foot returns.
    A triangle has no rim opposite its foot."""
    h = 2. ** .5
    points = {"a": (0., 0., 0.), "b": (2., 0., 0.), "c": (2., 3., 0.), "d": (0., 3., 0.), "e": (1., -1., h), "f": (1., 4., h)}
    faces = [("a", "b", "e"), ("b", "c", "f", "e"), ("c", "d", "f"), ("d", "a", "e", "f")]
    context, plan, _ = solve(_mesh("tent", points, faces, [("a", "e"), ("b", "e"), ("c", "f"), ("d", "f"), ("e", "f")]))
    assert sorted(len(x.patch_chain_ids) for x in context.topology_snapshot.loops.values()) == [3, 3, 4, 4]
    following = {a: b for a, (b, _) in context.relation_snapshot.line_lattice.following.items()}
    assert any(closed and len(ids) == 4 for ids, closed in walks(following, following))
    assert _wall_rings(context, inspect_chain_structure(context)) == {} and cycle_openings(plan) == ()


def _two_storeys(lean):
    """A shaft 6 x 6 of two storeys of 3 m. The walls 0 and 3 run through both, so both rings go over the corner 0. The far
    corner has its own point in each storey, so each ring has its own walls 1 and 2. lean: metres a storey leans in by."""
    plan = [(0., 0.), (6., 0.), (6., 6.), (0., 6.)]
    points = {f"{i}{h}": (x + lean * (3 - x) / 3 * h / 2, y + lean * (3 - y) / 3 * h / 2, 3. * h)
              for i, (x, y) in enumerate(plan) for h in range(3)}
    points["q"] = points["21"]
    faces = [("00", "10", "11", "01"), ("01", "11", "12", "02"), ("30", "00", "01", "31"), ("31", "01", "02", "32"),
             ("10", "20", "21", "11"), ("20", "30", "31", "21"), ("11", "q", "22", "12"), ("q", "31", "32", "22")]
    return _mesh("shaft", points, faces,
                 [("00", "01"), ("01", "02"), ("10", "11"), ("11", "12"), ("30", "31"), ("31", "32"), ("20", "21"), ("q", "22")])


@pytest.mark.parametrize("lean", [0., .02, .1])
def test_a_ring_that_another_opening_has_cut_keeps_its_own_seam_sewn(lean):
    _, plan, result = solve(_two_storeys(lean))
    openings = {o.cut for o in cycle_openings(plan)}
    premise(len(openings) == 2, "each storey is a ring of its own, and the rings open at two seams")
    cut, = result.uv_cut_chain_ids
    assert cut in openings and len(result.assembly.islands) == 1
    assert openings - {cut} <= result.stitched_chain_ids
    graph = build_uv_graph(plan.context, None, result, quilt_plan=plan)
    assert {n["attrs"]["decision"]["cut"]: n["state"] for n in graph["nodes"]
            if n["attrs"].get("proposal") == "CYCLE_CUT"} == {c: "APPLIED" if c == cut else "SUPERSEDED" for c in openings}


def test_same_seam_conflict_refused_in_both_submission_orders():
    context, binding = _corner()
    proposal, = bevel_proposals(context, binding, seam_rigidity(context))
    assert {d.rule for d in proposal.directives} == {RULE_PREFER_HORIZONTAL}
    directive, = (d for d in proposal.directives if d.kind is SeamDirectiveKind.JOIN)
    contrary = replace(proposal, directives=(replace(directive, kind=SeamDirectiveKind.SPLIT),))
    for requests in ((proposal, contrary), (contrary, proposal)):
        with pytest.raises(ValueError, match="SEAM_PROPOSAL_CONFLICT"):
            resolve_seams(context, requests)
    assert not context.filter_snapshot.directives


@pytest.mark.parametrize("kind, conflict", [("JOIN_BEVELS", "BEVEL_JOIN_CONFLICT"), ("BELT_CUT", "SEAM_DIRECTIVE_CONFLICT")])
def test_a_proposal_that_repeats_the_directive_already_there_is_no_conflict(kind, conflict):
    context, binding = _corner()
    proposal, = bevel_proposals(context, binding, seam_rigidity(context))
    proposal = replace(proposal, scope=replace(proposal.scope, kind=kind))
    assert {d.kind for d in proposal.directives} == set(SeamDirectiveKind)
    for i, said in enumerate(proposal.directives):
        def resolved(prior):
            there = replace(context, filter_snapshot=replace(context.filter_snapshot, directives=(prior,)))
            return resolve_seams(there, (proposal,))[0].filter_snapshot

        found = resolved(said)
        assert set(found.directives) == set(proposal.directives)
        assert [change.after for change in found.directive_changes] == [proposal.directives[1 - i]]
        turned, = set(SeamDirectiveKind) - {said.kind}
        for prior in (replace(said, rule="user"), replace(said, kind=turned)):
            with pytest.raises(ValueError, match=f"^{conflict} {said.chain_id}$"):
                resolved(prior)


def test_ambiguous_band_scopes_preserve_the_original_splits_in_both_orders():
    context = _pitch(double=True)
    pair = tuple(slope_proposals(context))
    assert len(pair) == 2
    for proposals in (pair, pair[::-1]):
        planned, accepted = resolve_seams(context, proposals)
        assert not accepted and planned.filter_snapshot.directives == context.filter_snapshot.directives
        refusals = [d for d in planned.filter_snapshot.diagnostics if d.code == "SLOPE_BAND_AMBIGUOUS"]
        assert len(refusals) == 2 and all(d.evidence["conflicts"] == ("SLOPE_BAND",) for d in refusals)


def test_bound_request_and_slope_claiming_a_panel_have_one_named_outcome_in_either_order():
    context = _pitch()
    binding = bind_bevels(context, strips=(frozenset(("f3",)),), junctions=(), contacts=(),
                          rails=(("OPEN", ("e4",), ("e9",), ("e10",), ("e8",)),))
    bevel, = bevel_proposals(context, binding, seam_rigidity(context))
    slope, = slope_proposals(context)
    assert bevel.scope.patch_ids & slope.scope.patch_ids
    first, accepted = resolve_seams(context, (slope, bevel))
    assert accepted == (bevel,) and resolve_seams(context, (bevel, slope)) == (first, accepted)
    conflict, = [d for d in first.filter_snapshot.diagnostics if d.code == "SLOPE_BAND_AMBIGUOUS"]
    assert conflict.evidence["conflicts"] == ("JOIN_BEVELS",)
    plan = plan_quilts(context, binding)
    assert not plan.slopes and tuple(p.scope for p in plan.accepted) == (bevel.scope,)
    assert "chain:e9" in plan.topology.stitched_chain_ids and "chain:e12" in plan.topology.uv_cut_chain_ids


@pytest.mark.parametrize("tilt,indices", [(44, (0,)), (45, (0, 1)), (46, (1,))])
def test_either_side_of_world_up_boundary_preserves_the_named_rail_policy(tilt, indices):
    up = (sin(radians(tilt)), 0., cos(radians(tilt)))
    context, binding = _corner(up)
    strip, = binding.strips
    rails = (strip.rail_a[0].use.chain_id, strip.rail_b[0].use.chain_id)
    plan = plan_quilts(context, binding)
    policy = RULE_BEVEL_WITH_ITS_SURFACES if tilt == 45 else RULE_PREFER_HORIZONTAL
    assert {d.directive.rule for d in plan.topology.assembly.decisions} == {policy}
    assert plan.topology.stitched_chain_ids == {rails[i] for i in indices}
    if tilt == 45:
        supports = [c for c in context.filter_snapshot.patch_classes if c.patch_id != strip.patch.id]
        assert len(supports) == 2 and all(c.rule is PatchClassRule.BY_LOCAL_SUPPORT for c in supports)


def test_closed_bevel_between_cylinder_and_cap_refuses_before_an_open_end_is_assumed():
    n = 12
    points, faces, seams = {}, [], []
    for i in range(n):
        theta = 2*pi*i/n
        for row, r, z in (("a", 1., 0.), ("b", 1., 2.), ("c", .9, 2.1)):
            points[f"{row}{i}"] = (r*cos(theta), r*sin(theta), z)
    for a, b in (("a", "b"), ("b", "c")):
        for i in range(n):
            j = (i+1) % n
            faces.append((f"{a}{i}", f"{a}{j}", f"{b}{j}", f"{b}{i}"))
            seams.append((f"{b}{i}", f"{b}{j}"))
    faces.append(tuple(f"c{i}" for i in range(n)))
    source = _mesh("closed bevel", points, faces, [*seams, ("a0", "b0")])
    base = run_pass_1_relations(run_pass_0(source))
    group = [f"f{i}" for i in range(n, 2*n)]
    rails = [tuple(source.faces[f].edge_ids[j] for f in group) for j in (0, 2)]
    bound = bind_bevels(base, strips=(frozenset(group),), junctions=(), contacts=(),
                        rails=(("RING", *rails, (), ()),))
    features = run_pass_2_features(replace(base, bound_bevel_roles=bound.feature_roles))
    context = run_pass_3_filters(features, FilterOptions((0., 0., 1.)))
    assert all(r.opposite for strip in bound.strips for r in (*strip.rail_a, *strip.rail_b))
    with pytest.raises(ValueError, match=f"^BEVEL_JOIN_CLOSED {bound.strips[0].patch.id}$"):
        plan_quilts(context, bound)
