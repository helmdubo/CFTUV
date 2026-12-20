"""
Layer: tests

Rules:
- Compare relief supports by physical edges across changes of border segmentation.
- A shared measurement retains the two different patch-local surface readings.
"""

from collections import defaultdict
from dataclasses import replace
from math import copysign

import pytest

from scaffold_core.layer_1_topology import build
from scaffold_core.layer_3_relations.relief import returning_relief_chains
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.pipeline.relief_stations import _integrate
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.test_relief_stations import wall


def _supports(context, plan):
    chains = context.topology_snapshot.chains
    return {tuple(chains[s.chain_id].source_edge_ids[i] for i in s.segment_indices) for s in plan.supports}


@pytest.mark.parametrize("reverse", [False, True])
def test_one_sided_line_still_measures_when_it_becomes_a_whole_returning_chain(monkeypatch, reverse):
    original = build._coalesce_boundary_runs

    def separate_ends(*args, **kwargs):
        runs = []
        for run in original(*args, **kwargs):
            sides = run.sides
            if run.run_kind.value == "BORDER_RUN" and len(sides) > 2:
                runs.extend(replace(run, sides=s) for s in (sides[:1], sides[1:-1], sides[-1:]))
            else:
                runs.append(run)
        return tuple(runs)

    before = wall(reverse=reverse)
    base, = plan_quilts(before).station_plans
    monkeypatch.setattr(build, "_coalesce_boundary_runs", separate_ends)
    after = wall(reverse=reverse)
    plan = plan_quilts(after)
    split, = plan.station_plans
    saws = returning_relief_chains(after.geometry_facts)
    assert len(split.supports) == 2
    for support in split.supports:
        span, = after.relation_snapshot.patch_chain_spans[support.patch_chain_id]
        assert span.one_sided and span.kind.value == "SURFACE_LINE" and support.chain_id in saws
    result, _ = solve_quilts(plan, structural_rows=True)
    graph = build_uv_graph(plan.context, None, result, quilt_plan=plan)
    measured = [span for node in graph["nodes"] for span in node["attrs"].get("boundary_spans", ())
                if span["station_support"]]
    assert len(measured) == 2
    assert all(s["station_support"] == "APPLIED" and len(s["segments"]) == 9 for s in measured)
    assert _supports(before, base) == _supports(after, split)
    assert (base.axis, base.samples, base.stations) == (split.axis, split.samples, split.stations)


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("both", [False, True])
def test_opposite_banks_share_the_ordered_union_of_surface_breaks(reverse, both):
    def stagger_depths(point):
        x, y, z = point
        if 0 < y < 6 and z < 5:
            y -= .2
        if both and abs(x) < 5 and z > 5:
            x -= copysign(.2, x)
        return x, y, z

    context = wall(amplitude=1.3, transform=stagger_depths, reverse=reverse)
    plan, = plan_quilts(context).station_plans
    partitions = defaultdict(list)
    for interval in plan.intervals:
        partitions[interval.chain_id].append(interval.segment_indices)
        assert len(interval.sides) == 2
        for uid, span in interval.sides:
            assert span in context.relation_snapshot.patch_chain_spans[uid]
            assert set(interval.segment_indices) <= set(span.segment_indices)
        if interval.segment_indices == (0,):
            assert {s.kind.value for _, s in interval.sides} == {"SURFACE_LINE", "SURFACE_CURVE"}
    expected = [(i,) for i in range(9)] if both else [(0,), (1,), (2,), (3,), (4, 5, 6, 7, 8)]
    assert len(partitions) == 2 and all(p == expected for p in partitions.values())
    pairs = defaultdict(list)
    for row in plan.spans:
        pairs[row.start, row.end].append(row)
    assert len(pairs) == 18
    assert all(a.use != b.use and a.inherited == b.inherited for a, b in pairs.values())
    assert any(a.own != b.own for a, b in pairs.values())


def test_fallback_preserves_both_mitre_estimates_until_the_median():
    rows, _ = _integrate([(0., 1., (1., 1.08), False), (0., 1., (1., 1.), False)])
    assert rows[-1][1] == 1.


def test_runtime_uses_the_complete_side_span_without_replacing_its_oblique_runs():
    from scaffold_core.pipeline.relief_stations import apply_stations

    ctx = wall()
    plan = plan_quilts(ctx)
    result, _ = solve_quilts(plan, structural_rows=True)
    support = plan.station_plans[0].supports[0]
    uid = support.patch_chain_id
    chart = next(q for q in result.constraints if any(u == uid for u, _ in q.surface_spans))
    assert tuple(s for u, s in chart.surface_spans if u == uid) == ctx.relation_snapshot.patch_chain_spans[uid]
    span, = [s for u, s in chart.surface_spans if u == uid and len(s.segment_indices) == 9]
    assert len(span.directional_evidence_ids) > 1
    assert set(span.directional_evidence_ids) <= {r.run_id for r in chart.runs}
    stale = replace(result, constraints=tuple(replace(q, surface_spans=()) for q in result.constraints))
    same, notes = apply_stations(ctx, stale, plan.station_plans)
    assert same is stale and notes == ("RELIEF_REFUSED SUPPORT_SPAN_MISMATCH",)
    charts = result.constraints
    swapped = replace(result, constraints=tuple(replace(q, surface_spans=charts[i-1].surface_spans)
                                                for i, q in enumerate(charts)))
    same, notes = apply_stations(ctx, swapped, plan.station_plans)
    assert same is swapped and notes == ("RELIEF_REFUSED SUPPORT_SPAN_MISMATCH",)
