"""
Layer: tests

Rules:
- Vary only the transferred pins, leaving the same solve and occurrence identities.
- Check the constraint node and the supporting pChain's summary together.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE
from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.wall_cut import plan_wall_cut
from scaffold_core.tests import test_layer_5_quilt_ladders as ladders
from scaffold_core.tests.fixtures.run_corner_sheets import make_folded_cut_corner_source
from scaffold_core.tests.test_developable_cut import _subdivided
from scaffold_core.tests.test_structural_rows import _notch
from scaffold_core.tests.test_uv_constraints import _released


def _shift(result, site, axis):
    def moved(p):
        if (p.vertex_id, p.patch_id) != (site.vertex_id, site.patch_id):
            return p
        uv = list(p.uv)
        uv[axis] += .75
        return replace(p, uv=tuple(uv))

    return replace(result, vertices=tuple(map(moved, result.vertices)))


def _summary(graph, use):
    side, = (n for n in graph["nodes"] if n["kind"] == "pChain" and n["attrs"]["patch_chain_id"] == use)
    return side["attrs"]["constraint_status"]


def _check_bridge(context, result, bridge, status):
    graph = build_uv_graph(context, None, result)
    node, = (n for n in graph["nodes"] if n["attrs"].get("run_id") == bridge.run_id)
    assert node["attrs"]["transfer"] == status
    assert node["state"] == ("OBSERVED" if status == "RELEASED" else status)
    assert dict(scope="RUN", kind="BRIDGE", status=status) in _summary(graph, bridge.patch_chain_id)


@pytest.mark.parametrize("turn,axis", [(45., 0), (44.99, 1)])
def test_bridge_transfers_the_solved_vector_including_accepted_drift(turn, axis):
    ctx = run_pass_1_relations(run_pass_0(make_folded_cut_corner_source(turn, turn)))
    result = run_skeleton_solve(ctx)
    island, = result.constraints
    bridge, = (r for r in island.runs if r.kind == "BRIDGE")
    if turn != 45.:
        assert abs(bridge.end.b - bridge.start.b - bridge.delta_b) > RESIDUAL_TOLERANCE
    _check_bridge(ctx, result, bridge, "APPLIED")
    shifted = _shift(result, bridge.end, axis)
    _check_bridge(ctx, shifted, bridge, "REJECTED")
    _check_bridge(ctx, _shift(shifted, bridge.start, axis), bridge, "APPLIED")
    retry = _released(result, frozenset({island.island_id}))
    _check_bridge(ctx, retry, bridge, "RELEASED")


def test_bridge_keeps_the_measured_turn_at_an_interior_station():
    plan = plan_wall_cut(_subdivided(), ["e_b0_t0"])
    bridge, = (r for r in plan.result.constraints[0].runs if any(s.source_vertex_id == "u" for s in r.stations))
    site, = bridge.stations
    assert abs(site.bridge_offset[1]) == pytest.approx(.001)
    _check_bridge(plan.context, plan.result, bridge, "APPLIED")
    _check_bridge(plan.context, _shift(plan.result, site, 1), bridge, "REJECTED")


@pytest.mark.parametrize("axis,skew", [(0, .0015), (1, .000001)])
def test_row_checks_only_the_shared_coordinate_on_its_own_occurrence(axis, skew):
    ctx = _notch(stitched=axis == 0, skew=skew)
    result = run_skeleton_solve(ctx, structural_rows=True)
    island, = result.constraints
    first, second = (island.rows_a, island.rows_b)[axis]
    support, = (r for r in island.runs if r.run_id == first.run_id)

    def check(pins, *states):
        graph = build_uv_graph(ctx, None, pins)
        rows = [n for n in graph["nodes"] if "extension_edge_id" in n["attrs"]]
        assert [(n["attrs"]["source_vertex_id"], n["state"]) for n in rows] == list(zip("eh", states))
        assert {c["status"] for c in _summary(graph, support.patch_chain_id)
                if c["scope"] == "ROW" and c["kind"] == support.kind} == set(states)

    check(result, "APPLIED", "APPLIED")
    check(_shift(result, first, 1 - axis), "APPLIED", "APPLIED")
    displaced = _shift(result, first, axis)
    check(displaced, "REJECTED", "APPLIED")
    check(_shift(displaced, second, axis), "REJECTED", "REJECTED")
    moved_support = _shift(_shift(result, support.start, axis), support.end, axis)
    check(moved_support, "REJECTED", "REJECTED")
    check(_released(result, frozenset({island.island_id})), "OBSERVED", "OBSERVED")


def test_isolated_ladder_needs_every_profile_pin_even_between_run_ends():
    ctx, result, patch = ladders._synthetic(
        ladders.STRAIGHT_A, ladders.LIFTED_B, splits=("A", "B", "EA", "EB"),
    )
    island, = (i for i in result.constraints if i.frame == "LADDER")
    ends = {s.vertex_id for r in island.runs for s in (r.start, r.end)}
    assert len(island.ladder_pins) == 8 and len(ends) == 6
    site = next(s for s in island.ladder_pins if s.vertex_id not in ends)

    def check(pins, status):
        graph = build_uv_graph(ctx, None, pins)
        feature, = (n for n in graph["nodes"] if n["label"] == "STRAIGHT_LADDER")
        runs = [n for n in graph["nodes"] if n["attrs"].get("kind") == "LADDER"]
        assert runs and feature["attrs"]["patch_id"] == patch
        assert {n["attrs"]["transfer"] for n in [feature, *runs]} == {status}
        state = "OBSERVED" if status in ("PARTIAL", "REPLACED") else status
        assert {n["state"] for n in [feature, *runs]} == {state}
        for run in island.runs:
            summary = _summary(graph, run.patch_chain_id)
            assert dict(scope="FEATURE", kind="STRAIGHT_LADDER", status=status) in summary
            assert dict(scope="RUN", kind="LADDER", status=status) in summary

    check(result, "APPLIED")
    check(_shift(result, site, 0), "REJECTED")
    kept = tuple(p for p in result.vertices if (p.vertex_id, p.patch_id) != (site.vertex_id, patch))
    check(replace(result, vertices=kept), "PARTIAL")
    old, = set(result.vertices) - set(kept)
    check(replace(result, vertices=(*kept, replace(old, source="LADDER_TIE"))), "REPLACED")
