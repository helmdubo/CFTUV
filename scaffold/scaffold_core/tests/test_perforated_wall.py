"""
Layer: tests

Rules:
- Exercise automatic planning and placement on the actual perforated surface.
- Measure the frame and final pins independently of the choice of root or UV axes.
"""

from collections import Counter
from math import dist

import pytest

from scaffold_core.layer_1_topology.model import BoundaryLoopKind
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime.islands import StitchOutcome
from scaffold_core.pipeline import passes
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.perforated_wall import ROTATED_UP, make_perforated_wall_source
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.user_filters.model import FilterOptions


def _solve(straighten, *, bevels=True, rotated=False, **options):
    source = make_perforated_wall_source(rotated=rotated, **options)
    ctx = passes.run_pass_1_relations(passes.run_pass_0(source))
    features = FeatureOptions(straighten_strips=straighten, straighten_bevel_strips=bevels)
    ctx = passes.run_pass_2_features(ctx, features)
    up = ROTATED_UP if rotated else (0., 0., 1.)
    plan = plan_quilts(passes.run_pass_3_filters(ctx, FilterOptions(world_up=up)))
    result, _ = solve_quilts(plan, structural_rows=True)
    assert result.assembly is plan.topology.assembly
    return plan, result


def _assert_stations(source, development, result):
    # The sill's cumulative chord lengths, including both returns, give
    # intrinsic distances even where a window interrupts a higher row.
    sill = [source.vertices[f"v{i}0"].position for i in range(11)]
    x = [0.]
    for a, b in zip(sill, sill[1:]):
        x.append(x[-1] + dist(a, b))
    expected = {f"v{i}{j}": (u, v) for i, u in enumerate(x) for j, v in enumerate((0., .8, 2.4, 3.))}
    assert set(development) == {f"v{i}{j}" for i in range(1, 10) for j in range(4)}
    pins = {p.source_vertex_id: p.uv for p in result.vertices if p.pinned}
    uses = Counter(e for f in source.faces.values() for e in f.edge_ids)
    border = {v for e, n in uses.items() if n == 1 for v in source.edges[e].vertex_ids}
    assert border <= pins.keys()
    for i in (1, 9):
        for j in range(4):
            a, b = (p for p in result.vertices if p.source_vertex_id == f"v{i}{j}" and p.pinned)
            assert a.patch_id != b.patch_id and a.uv == pytest.approx(b.uv, abs=1e-10)
    for chart in (development, pins):
        for anchor in ("v10", "v90", "v13"):
            for key, point in chart.items():
                assert dist(point, chart[anchor]) == pytest.approx(dist(expected[key], expected[anchor]), abs=1e-9)


@pytest.mark.parametrize("straighten", [False, True])
@pytest.mark.parametrize("bevels", [False, True])
@pytest.mark.parametrize("pose", [
    pytest.param({}, id="original"),
    pytest.param(dict(translated=True), id="translated"),
    pytest.param(dict(rotated=True), id="rotated"),
    pytest.param(dict(rotated=True, translated=True, reverse=True), id="moved-and-renumbered"),
])
@pytest.mark.parametrize("windows,triangulate", [(1, True), (2, False), (2, True)])
def test_curved_wall_keeps_openings_and_both_returns_in_one_frame(straighten, bevels, pose, windows, triangulate):
    plan, r = _solve(straighten, bevels=bevels, windows=windows, triangulate=triangulate, **pose)
    top = plan.context.topology_snapshot
    source = plan.context.source_snapshot
    wall, = (p for p in top.patches.values() if len(p.loop_ids) > 1)
    holes = {k for k in wall.loop_ids if top.loops[k].kind is BoundaryLoopKind.INNER}
    assert len(holes) == windows
    transfer, = plan.structure.transitions
    assert transfer.patch_id == wall.id and set(transfer.reading.hole_loop_ids) == holes
    assert set(r.patch_by_source_face) == set(source.faces)
    assert len(r.assembly.islands) == 1, r.assembly.decisions
    island, = r.assembly.islands
    assert len(island.patch_ids) == 3
    assert {p for p, _, _ in island.frame.transforms} == set(top.patches)
    assert len(r.stitched_chain_ids) == 2 and not r.uv_cut_chain_ids and not r.uv_cut_source_edge_ids
    sewn = {e for k in r.stitched_chain_ids for e in top.chains[k].source_edge_ids}
    assert sewn == {m.target_id for m in source.marks}
    for d in r.assembly.decisions:
        assert d.outcome is StitchOutcome.TREE and d.gate_accepted and d.overlap_checked
        assert not d.directive and not d.gate_bypassed
    skeleton, = r.skeletons
    assert skeleton.frame == "UNFOLDED"
    assert not skeleton.axis_a.contradiction_by_run and not skeleton.axis_b.contradiction_by_run
    assert not r.node_frame_mismatches and not r.line_frame_conflicts
    assert not r.axis_parallel_violations and not r.seam_length_mismatches
    (developed_patch, points), = island.frame.developments
    assert developed_patch == wall.id
    _assert_stations(source, dict(points), r)


def test_distorted_window_alone_invalidates_transport_despite_straight_end_rails():
    plan, result = _solve(False, twist=.1)
    wall, = (p for p in plan.context.topology_snapshot.patches.values() if len(p.loop_ids) > 1)
    assert result.assembly.transfer_refusals == ((wall.id, "METRIC_OR_WINDING"),)
    assert all(d.gate_accepted and not d.gate_bypassed for d in result.assembly.decisions)
    refused, = (d for d in result.assembly.decisions if not d.accepted)
    assert refused.outcome is StitchOutcome.FRAME_BARRIER
    assert result.uv_cut_chain_ids == (refused.chain_id,)
    assert len(result.stitched_chain_ids) == 1
    assert all(not q.frame or not q.frame.developments for q in result.assembly.islands)
