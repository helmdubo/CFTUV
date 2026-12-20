"""
Layer: tests

Rules:
- A ledge has two distinct levels at one altitude.
- Interior sites, reversed walks and both banks must agree without joining cuts.
"""

from dataclasses import replace
from math import sqrt
from types import SimpleNamespace

import pytest

from scaffold_core.layer_3_relations.relief import relief_families
from scaffold_core.layer_3_relations.relief_panels import LevelSite, PanelLevels
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.pipeline.height_layout import make_height_layout
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.relief_levels import partial_levels
from scaffold_core.pipeline.relief_stations import STEP_LIMIT, StationPlan
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_height_layout import _matrix, _wall_uv


def panel_case(*, ratio=1.8, closed=False, rectangular=True, reverse=False, straighten=False,
               middle=False, height=3.9):
    steps = [(0., 0.), (.4, 0.), (.4 if rectangular else .413, .021),
             (.43 if rectangular else .433, .021), (.43 if rectangular else .446, 0.), (height, 0.)]
    points, faces, seams = {}, {}, []
    for j, (z, d) in enumerate(steps):
        end = -1.5*d if closed else 0.
        rim = ((-d, end), (-d, 6.+ratio*d), (5.+1.3*d, 6.+ratio*d), (5.+1.3*d, end))
        for k, (x, y) in enumerate(rim):
            points[f"r{k}_{j}"] = (x, (y+z)/sqrt(2), (z-y)/sqrt(2))
            if j and (closed or k in (1, 2)):
                seams.append((f"r{k}_{j-1}", f"r{k}_{j}"))
        for k in range(4 if closed else 3):
            a, b = f"r{k}", f"r{(k+1)%4}"
            row = [a, b]
            if middle:
                m = f"m{k}"
                points[f"{m}_{j}"] = tuple((x+y)/2 for x, y in zip(points[f"{a}_{j}"], points[f"{b}_{j}"]))
                row.insert(1, m)
            if j:
                for left, right in zip(row, row[1:]):
                    faces[f"{left}f{j}"] = (f"{left}_{j-1}", f"{left}_{j}", f"{right}_{j}", f"{right}_{j-1}")
    if reverse:
        faces = {k: v[::-1] for k, v in reversed(faces.items())}
    source = _mesh("profile", points, faces, seams)
    return run_pass_2_features(run_pass_1_relations(run_pass_0(source)), FeatureOptions(straighten_strips=straighten))


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("closed", [False, True])
def test_opposite_banks_and_interiors_follow_the_profile_across_a_shelf(reverse, closed):
    ctx = panel_case(reverse=reverse, closed=closed, middle=True)
    family, = relief_families(ctx.topology_snapshot, ctx.geometry_facts, ctx.relation_snapshot, ctx.source_snapshot)
    groups = [family.levels.groups[i] for i in family.levels.order]
    assert len(groups) == 6
    for group in groups:
        assert len({s.vertex.split("_")[1] for s in group}) == 1
        assert len(group) == (12 if closed else 9)
        assert any(s.vertex.startswith("m") for s in group)
        assert all(s.vertex in ctx.source_snapshot.faces[s.face].vertex_ids for s in group)
    assert len({frozenset(s.vertex for s in g) for g in groups}) == 6


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("height", [3.9, 8.])
def test_one_recess_carries_the_same_level_to_interior_occurrences(height, reverse):
    ctx = panel_case(reverse=reverse, height=height, rectangular=False, middle=True)
    plan = plan_quilts(ctx)
    stations, = plan.station_plans
    result, _ = solve_quilts(plan, structural_rows=True)
    assert result.uv_cut_chain_ids == plan.topology.uv_cut_chain_ids
    heights = {(p.patch_id, p.vertex_id): p.uv[1] for p in result.vertices}
    anchors = [a for q in result.constraints for a in q.level_anchors]
    assert len(anchors) == 18
    assert all((a.patch_id, a.vertex_id) not in heights for a in anchors)
    heights.update({(a.patch_id, a.vertex_id): a.height for a in anchors})
    for level in stations.levels:
        assert {heights[s.patch, result.vertex_by_face_corner[s.face, s.vertex]] for s in level.sites} == {
            level.value - stations.centre}


@pytest.mark.parametrize("ratio,expected", [(1.7, "ok"), (1.8, "over"), (2.5, "declined")])
def test_shelf_budget_has_three_explicit_outcomes(ratio, expected):
    plan = plan_quilts(panel_case(ratio=ratio))
    if expected == "declined":
        assert not plan.station_plans
        assert any(n.startswith("RELIEF_MEASURE_INCOMPATIBLE") for n in plan.notes)
        return
    station, = plan.station_plans
    worst = max(max(s.ratio, 1/s.ratio) for s in station.spans)
    assert (worst > STEP_LIMIT + 1.e-12) == (expected == "over")
    assert any(n.startswith("RELIEF_STEP_OVERRUN") for n in plan.notes) == (expected == "over")
    heights = dict(station.stations)
    for side in (1, 2):
        shelf = abs(heights[f"r{side}_1"] - heights[f"r{side}_2"])
        if expected == "over":
            assert shelf == pytest.approx(.021 * sqrt(ratio))
        else:
            assert 0 < shelf <= .021 * STEP_LIMIT + 1.e-12
    assert all(s.ratio == pytest.approx(abs(heights[s.end] - heights[s.start]) / s.own) for s in station.spans)


def test_partial_groups_keep_each_end_fixed_and_preserve_cut_contacts():
    heights = dict(a=0., b=.5, c=1., d=.0005, e=.5004, f=1.)
    source = SimpleNamespace(vertices={v: SimpleNamespace(position=(0., 0., h)) for v, h in heights.items()})
    steps = [(use, u, v, .5) for use in ("abc", "def") for u, v in zip(use, use[1:])]
    plan = StationPlan((0., 0., 1.), 0., ((0., 0., 1.), (1., 1., 1.)), (), (), 0, ())
    panel = PanelLevels(tuple(tuple(LevelSite("p", v, "face") for v in row) for row in ("ad", "be", "cf")))
    selected, levels, declined = partial_levels(panel, source, plan, heights, steps, STEP_LIMIT, {"c"})
    assert declined == (("INCOMPATIBLE_BOUNDS", panel.groups[0]), ("SLIT_CONTACT", panel.groups[2]))
    assert selected == dict(heights, b=.5002, e=.5002)
    assert levels[0].sites == panel.groups[1] and levels[0].value == .5002
    assert all(1 / STEP_LIMIT <= (selected[b] - selected[a]) / own <= STEP_LIMIT for _, a, b, own in steps)


def test_closed_ring_reuses_the_same_measure_with_and_without_rectangularization():
    free = plan_quilts(panel_case(closed=True))
    grid = plan_quilts(panel_case(closed=True, straighten=True))
    assert not free.profiles.proposals and not grid.station_plans
    measure, = free.station_plans
    assert not measure.supports
    grid_measure, = grid.profiles.measures
    assert grid_measure.stations == measure.stations
    assert len(grid.profiles.proposals) == 4
    for p in grid.profiles.proposals:
        heights = dict(measure.stations)
        assert p.profile_steps == pytest.approx([abs(heights[a[0]] - heights[b[0]])
                                                for a, b in zip(p.rows, p.rows[1:])])
    for plan in (free, grid):
        result, notes = solve_quilts(plan, structural_rows=True)
        assert len(result.assembly.islands) == 4
        assert not any("SKIPPED" in n or "REFUSED" in n for n in notes)
        assert all(c.profile_grid_pinned == (plan is grid) for c in result.constraints)


@pytest.mark.parametrize("reverse", [False, True])
def test_overlapping_altitudes_of_a_slanted_shelf_do_not_reset_the_datum(reverse):
    original = panel_case(closed=True, middle=True, reverse=reverse).source_snapshot
    points = {}
    for v, ref in original.vertices.items():
        x, y, z = ref.position
        offset = .001 * x / sqrt(2)
        points[v] = replace(ref, position=(x, y+offset, z+offset))
    mesh = replace(original, vertices=points)
    ctx = run_pass_2_features(run_pass_1_relations(run_pass_0(mesh)), FeatureOptions(straighten_strips=True))
    result, notes = solve_quilts(plan_quilts(ctx), structural_rows=True)
    assert any(n.startswith("PROFILE_RAIL_MEASURED") for n in notes)
    out, _ = make_height_layout(mesh, result, mode="NEAREST", matrix_world=_matrix(angle=45))(_wall_uv(mesh, result))
    for row in range(6):
        assert len({uv[1] for f, corners in out.items() for v, uv in zip(mesh.faces[f].vertex_ids, corners)
                    if v.endswith(f"_{row}")}) == 1
