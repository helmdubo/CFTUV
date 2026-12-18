"""
Layer: tests

Rules:
- Compare physical steps, occurrences and active freedoms across a transverse break.
- Verify measured rises and explicit step overruns on complete walks.
"""

from collections import defaultdict
from dataclasses import replace
from math import sqrt

import pytest

from scaffold_core.layer_5_runtime.islands import StitchOutcome
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.relief_stations import STEP_LIMIT
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_panel_levels import panel_case
from scaffold_core.tests.test_relief_stations import wall
from scaffold_core.user_filters.model import FilterSnapshot, SeamDirective, SeamDirectiveKind


def _plan(points, faces, seams):
    mesh = _mesh("relief", points, faces, seams)
    return plan_quilts(run_pass_2_features(run_pass_1_relations(run_pass_0(mesh))))


def _split(*, reverse=False, tip=None, row=4):
    source = wall(reverse=reverse).source_snapshot
    points = {v: r.position for v, r in source.vertices.items()}
    faces = {f: r.vertex_ids for f, r in source.faces.items()}
    seams = [source.edges[m.target_id].vertex_ids for m in source.marks]
    seams.append((f"r1_{row}", f"r2_{row}"))
    if tip is not None:
        points.update(t=(-5. + tip, 6., -1.), u=(-5., 0., -1.), v=(5., 6., -1.))
        faces.update(ft=("u", "t", "r1_0", "r0_0"), fu=("t", "v", "r2_0", "r1_0"))
        seams.extend((("t", "r1_0"), ("r1_0", "r2_0")))
    return _plan(points, faces, seams)


@pytest.mark.parametrize("reverse", (False, True))
@pytest.mark.parametrize("row", (4, 5))
def test_transverse_subdivision_preserves_measure_and_freedom_on_both_banks(reverse, row):
    original, = plan_quilts(wall(reverse=reverse)).station_plans
    plan = _split(reverse=reverse, row=row)
    split, = plan.station_plans
    assert split.crossings == plan.topology.stitched_chain_ids
    assert len(split.crossings) == 1
    assert len(split.levels) == len(original.levels)
    assert dict(split.stations) == pytest.approx(dict(original.stations))
    result, _ = solve_quilts(plan, structural_rows=True)
    assert result.uv_cut_source_edge_ids == plan.topology.uv_cut_source_edge_ids
    assert len(result.assembly.islands) == 3
    for v in (f"r1_{row}", f"r2_{row}"):
        pins = [p for p in result.vertices if p.source_vertex_id == v]
        assert len(pins) == 3 and {p.source for p in pins} == {"RELIEF"}
        assert len({p.island_id for p in pins}) == 2
        assert len({p.uv[1] for p in pins}) == 1


def test_a_real_cut_keeps_only_the_new_terminals_fixed():
    plan = _split()
    cross, = [d for d in plan.topology.assembly.decisions if d.accepted]
    directive = SeamDirective(cross.chain_id, cross.first_patch_id, cross.second_patch_id,
                              SeamDirectiveKind.SPLIT, "artist")
    actual = plan_quilts(replace(plan.context, filter_snapshot=FilterSnapshot(directives=(directive,))))
    result, _ = solve_quilts(actual, structural_rows=True)
    assert cross.chain_id in result.uv_cut_chain_ids
    assert len(result.assembly.islands) == 4
    for v in ("r1_4", "r2_4"):
        pins = [p for p in result.vertices if p.source_vertex_id == v]
        assert len({p.island_id for p in pins}) == 3
        assert len({p.uv[1] for p in pins}) == 1
        assert {p.source for p in pins if p.patch_id not in
                (cross.first_patch_id, cross.second_patch_id)} == {"RELIEF"}
        assert sum(p.source == "RELIEF_END" for p in pins) == 2


@pytest.mark.parametrize("turn", (0., .1))
def test_split_profile_supports_a_real_corner_continuation_but_not_a_turned_extension(turn):
    plan = _split(tip=turn)
    tip, = [d for d in plan.topology.assembly.decisions
            if "t" in plan.context.geometry_facts.chain_facts[d.chain_id].source_vertex_run]
    if turn:
        assert not tip.corner_support and tip.accepted
        assert any(note.startswith("RELIEF_EXISTING_GUIDE") for note in plan.notes)
    else:
        assert tip.outcome == StitchOutcome.PARTIAL_CORNER
        cut, bridge = tip.corner_support
        assert {cut, tip.chain_id} <= set(plan.topology.uv_cut_chain_ids)
        assert bridge in plan.topology.stitched_chain_ids
        assert len(plan.station_plans[0].stations) == 20


def _steps(depth, *, slope=(0., 0.), kink=0., ratio=1.8):
    source = panel_case(rectangular=False, ratio=ratio).source_snapshot
    points = {}
    for v, ref in source.vertices.items():
        x, a, b = ref.position
        y, z = (a-b)/sqrt(2), (a+b)/sqrt(2)
        d = .021 if v.endswith(("_2", "_3")) else 0.
        x = -d * depth if x < 1 else 5. + d * depth
        points[v] = (x, y, z + slope[0]*x + slope[1]*y + (kink if v == "r0_2" else 0.))
    return _plan(points, {k: f.vertex_ids for k, f in source.faces.items()},
                 [source.edges[m.target_id].vertex_ids for m in source.marks])


@pytest.mark.parametrize("depth", (0., .02, .1, .3, .6))
def test_conflicting_shallow_steps_record_the_overrun_without_breaking_the_cut(depth):
    plan = _steps(depth)
    measure, = plan.station_plans
    result, notes = solve_quilts(plan, structural_rows=True)
    assert len(result.uv_cut_chain_ids) == 2
    assert any(n.startswith("RELIEF_STEP_OVERRUN") for n in notes)
    assert any(max(s.ratio, 1/s.ratio) > STEP_LIMIT for s in measure.spans)
    assert all(s.residual == s.inherited - s.own for s in measure.spans)
    assert all(s.inherited > 0 for s in measure.spans)
    heights = defaultdict(set)
    for p in result.vertices:
        heights[p.source_vertex_id].add(p.uv[1])
    for v, h in measure.stations:
        assert heights[v] == {h - measure.centre}


@pytest.mark.parametrize("slope,ratio", (((.08, .05), 1.8), ((.30, .20), 1.)))
def test_a_ramp_keeps_the_measured_rise_and_each_occurrence_has_one_level(slope, ratio):
    plan = _steps(1., slope=slope, ratio=ratio)
    result, notes = solve_quilts(plan, structural_rows=True)
    assert any(note.startswith("RELIEF_INCLINED_LEVELS") for note in notes)
    measure, = plan.station_plans
    pins = {(p.patch_id, p.vertex_id): p.uv[1] for p in result.vertices}
    anchors = {(a.patch_id, a.vertex_id): a.height for c in result.constraints for a in c.level_anchors}
    assert not pins.keys() & anchors.keys()
    accepted = pins | anchors
    for level in measure.levels:
        row = {}
        for site in level.sites:
            key = site.patch, result.vertex_by_face_corner[site.face, site.vertex]
            assert accepted[key] == level.height(site.vertex) - measure.centre
            row[site.vertex] = accepted[key]
        xyz = plan.context.source_snapshot.vertices
        for v, h in row.items():
            for w, k in row.items():
                assert h-k == pytest.approx(xyz[v].position[2]-xyz[w].position[2])


def test_one_disputed_row_disallows_a_steep_inferred_order():
    plan = _steps(1., slope=(.30, .20), kink=.001, ratio=1.)
    assert not any(p.ordered for p in plan.station_plans)


def test_a_short_mitred_return_inherits_the_direction_of_the_certified_walk():
    from scaffold_core.layer_3_relations.relief import _profile_directions
    # Subdivide two long profiles at a groove. Each individual fragment
    # can exceed the direction budget, while the complete walk returns.
    plan = _split(row=4)
    ctx = plan.context
    facts = ctx.geometry_facts.chain_facts
    from scaffold_core.layer_3_relations.relief import relief_crossings
    crossings = tuple(relief_crossings(ctx.topology_snapshot, ctx.geometry_facts, ctx.relation_snapshot))
    (_, ends), = crossings
    changed = dict(facts)
    for a, b in ends:
        changed[b] = replace(facts[b], chord_direction=(.2, 0., .98))
    whole = _profile_directions(changed, crossings, ctx.source_snapshot.vertices)
    for a, b in ends:
        assert whole[a] == whole[b] and abs(whole[a][2]) == pytest.approx(1.)
        assert _profile_directions(changed, (), ctx.source_snapshot.vertices)[b] == changed[b].chord_direction
