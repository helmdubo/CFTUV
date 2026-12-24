"""
Layer: tests

Rules:
- Compare both orientations of each incidence and actual transferred stations.
- An unsupported or stale family must never partially replace a quilt.
"""

from collections import defaultdict
from dataclasses import replace
from math import hypot, sqrt

import pytest

from scaffold_core.layer_5_runtime.pins import solve_quilt_topology
from scaffold_core.layer_5_runtime.quilt_fill import _keeps_station
from scaffold_core.pipeline.relief_stations import (
    _BANK, _CLEAN, _RULING, _bounded_stations, _integrate, apply_stations, plan_stations,
)
from scaffold_core.tests.fixtures.planning import measured, plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.display.uv_graph import build_uv_graph


def wall(straighten=False, amplitude=.32, transform=lambda p: p, reverse=False):
    points, faces, seams = {}, {}, []
    for i, s in enumerate((0, 0, 1, 1, 0, 0, 1, 1, 0, 0)):
        d = amplitude * s
        for j, (x, y) in enumerate(((-5+d, 0), (-5+d, 6-d), (5-d, 6-d), (5-d, 0))):
            v = f"r{j}_{i}"
            points[v] = transform((x, y, float(i)))
            if i and j in (1, 2):
                seams.append((v, f"r{j}_{i-1}"))
            if i and j:
                faces[f"f{j}_{i}"] = (f"r{j-1}_{i-1}", f"r{j}_{i-1}", v, f"r{j-1}_{i}")
    if reverse:
        faces = {k: v[::-1] for k, v in reversed(faces.items())}
    return run_pass_2_features(run_pass_1_relations(run_pass_0(_mesh("wall", points, faces, seams))),
                               FeatureOptions(straighten_strips=straighten))


@pytest.mark.parametrize("straighten", [False, True])
@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("unit", [1., 0.01])
def test_shared_stations_use_clean_steps_across_cuts(straighten, reverse, unit):
    def rotate(p):
        x, y, z = p
        return tuple(unit*t for t in (x, (y+z)/sqrt(2), (z-y)/sqrt(2)))

    ctx = wall(straighten, transform=rotate, reverse=reverse)
    plan = plan_quilts(ctx)
    proposal, = plan.station_plans
    assert plan.route == "STRUCTURAL_BANDS"
    result, notes = solve_quilts(plan, structural_rows=True)
    assert any(note.startswith("RELIEF_STATIONS") for note in notes)
    assert len(result.assembly.islands) == 3
    assert result.uv_cut_chain_ids == plan.topology.uv_cut_chain_ids
    assert len(proposal.spans) == 36
    assert all(s.ratio == pytest.approx(1.) for s in proposal.spans)
    pairs = defaultdict(list)
    for pin in result.vertices:
        pairs[pin.source_vertex_id].append(pin)
    for side in (1, 2):
        last = 0.
        for i, distance in enumerate((0, 1, hypot(1, .32), 1, hypot(1, .32), 1, hypot(1, .32), 1, hypot(1, .32), 1)):
            a, b = pairs[f"r{side}_{i}"]
            assert a.patch_id != b.patch_id and a.island_id != b.island_id
            assert a.uv[1] == b.uv[1]
            if i:
                assert abs(a.uv[1] - last) == pytest.approx(unit * distance)
            last = a.uv[1]
    # No evidence or pChain identity is lost to the station transfer.
    assert plan.context.topology_snapshot == ctx.topology_snapshot
    assert any(e.shape_kind.value == "SURFACE_CURVE" for e in ctx.relation_snapshot.patch_chain_directional_evidence)


def test_graph_shows_the_two_measured_border_spans_only_after_station_transfer():
    plan = plan_quilts(wall())
    before = solve_quilt_topology(plan.context, plan.topology, *measured(plan.context))
    after, _ = solve_quilts(plan, structural_rows=True)
    for result, state in ((before, "REQUESTED"), (after, "APPLIED")):
        graph = build_uv_graph(plan.context, None, result, quilt_plan=plan)
        supports = [s for n in graph["nodes"] for s in n["attrs"].get("boundary_spans", ())
                    if s["station_support"]]
        assert len(supports) == 2
        assert all(s["station_support"] == state and len(s["segments"]) == 9 for s in supports)
        steps = [s for n in graph["nodes"] for s in n["attrs"].get("station_steps", ())]
        assert len(steps) == sum(len(p.spans) for p in plan.station_plans) > 0
        for step in steps:
            assert step["state"] == state
            assert abs(step["levels"][1] - step["levels"][0]) == pytest.approx(step["inherited"])
            assert step["residual"] == pytest.approx(step["own"] * (step["ratio"] - 1))


def test_interval_support_is_local_and_independent_of_subdivision():
    a = _integrate([(0, 1, 1, _CLEAN), (1, 2, 1.1, _CLEAN), (0, 3, 3.6, _BANK)])
    b = _integrate([(0, 1, 1, _CLEAN), (1, 1.5, .55, _CLEAN), (1.5, 2, .55, _CLEAN), (0, 3, 3.6, _BANK)])
    assert a[0][-1][1] == b[0][-1][1] == pytest.approx(3.3)
    assert a[0][1][1] == 1.
    assert a[0][2][1] == pytest.approx(2.1)
    assert _integrate([(0, 1, 1, _CLEAN), (0, 1, 1.1, _CLEAN)])[1] == 1


def test_only_the_uncovered_part_of_a_ruling_uses_the_bank_estimate():
    steps = [(0., 3., (1.5, 1.5), _BANK), (1., 3., (3., 3.), _RULING), (2., 3., 1., _CLEAN)]
    expected = ((0., 0., .5), (1., .5, 1.5), (2., 2., 1.), (3., 3., 1.))
    assert _integrate(steps) == (expected, 0)
    assert _integrate([*reversed(steps), (1.5, 2.5, 10., _BANK)]) == (expected, 0)


def test_conflict_respects_both_banks_and_both_ends():
    steps = [(1., 1.1), (1., .9)]
    values = _bounded_stations([0., .4, 2.], steps)
    assert values[0] == 0 and values[-1] == 2.
    assert values == _bounded_stations([2., .4, 0.], steps[::-1])[::-1]
    for a, b, pair in zip(values, values[1:], steps):
        assert all(.75 <= (b-a)/length <= 4/3 for length in pair)
    assert _bounded_stations([0., 1., 2.], [(1., 1.9), (1., .1)]) is None
    assert _bounded_stations([0., 1., 2.4], steps) is None


def test_asymmetric_steps_share_the_correction_independently_of_walk_and_axis():
    reference = [2., 6., 8., 14.]
    steps = [(4., 3.), (4., 5.), (4., 4.)]
    values = _bounded_stations(reference, steps)
    # The two feasible walks put the middle step at 6..9.75 and 5..8.75.
    assert values == [2., 5.5, 9.25, 14.]
    assert _bounded_stations(reference[::-1], steps[::-1]) == values[::-1]
    assert _bounded_stations([-h for h in reference], steps) == [-h for h in values]
    for a, b, pair in zip(values, values[1:], steps):
        assert all(.75 <= (b-a)/length <= 4/3 for length in pair)


def test_terminal_stations_are_exact_even_when_the_last_step_rounds_down():
    reference = [0., .12, 1.7]
    steps = [(1.2, 1.2), (.5, .5)]
    assert _bounded_stations(reference, steps)[::2] == reference[::2]
    assert _bounded_stations(reference[::-1], steps[::-1])[::2] == reference[::-2]


@pytest.mark.parametrize("span", [2.62, 2.75])
def test_locally_feasible_steps_can_still_fail_to_reach_the_other_end(span):
    # Both banks measure 2.75, but their shared steps span only 2.625..8/3.
    steps = [(1., 1.75), (1.75, 1.)]
    assert _bounded_stations([0., 1., span], steps) is None


@pytest.mark.parametrize("stale", ["cut", "site", "guide"])
def test_stale_or_conflicting_support_declines_entire_family(stale):
    plan = plan_quilts(wall())
    before = solve_quilt_topology(plan.context, plan.topology, *measured(plan.context))
    if stale == "cut":
        before = replace(before, uv_cut_chain_ids=())
    elif stale == "site":
        before = replace(before, vertex_by_face_corner={})
    else:
        snap = replace(before.constraints[-1], profile_grid_pinned=True)
        before = replace(before, constraints=(*before.constraints[:-1], snap))
    unchanged, notes = apply_stations(plan.context, before, plan.station_plans)
    assert unchanged is before
    assert notes[0].startswith("RELIEF_REFUSED")


def test_a_row_of_the_solve_gives_way_to_the_stations():
    """The stations replace every pin of their quilts, the aligned ones too. One row once left the whole relief out."""
    plan = plan_quilts(wall())
    before = solve_quilt_topology(plan.context, plan.topology, *measured(plan.context))
    expected, _ = apply_stations(plan.context, before, plan.station_plans)
    first, *rest = before.constraints
    rowed = replace(before, constraints=(replace(first, rows_a=("row",), rows_b=("row",)), *rest))
    result, notes = apply_stations(plan.context, rowed, plan.station_plans)
    assert result == expected and result.constraints == expected.constraints and notes[0].startswith("RELIEF_STATIONS")


def test_no_automatic_claim_over_explicit_guide_or_flat_wall():
    assert not plan_quilts(wall(amplitude=0.)).station_plans
    plan = plan_quilts(wall())
    proposals, diagnostics = plan_stations(plan.context, plan.topology, {plan.topology.assembly.islands[0].id})
    assert not proposals and diagnostics[0].startswith("RELIEF_EXISTING_GUIDE")


def test_stored_tip_cannot_slide_a_shared_station_or_release_the_gauge():
    step = 2. ** -24
    base = (.5, .75)
    assert _keeps_station("RELIEF_SUPPORT", base, (.6, .75 - step))
    assert not _keeps_station("RELIEF_SUPPORT", base, (.6, .75 - 2 * step))
    assert not _keeps_station("RELIEF", base, (.6, .75 - step))
    assert _keeps_station("RELIEF", base, (.6, .75))
    assert not _keeps_station("RELIEF_END", base, (.6, .75))
