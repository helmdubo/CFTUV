"""A stable partition includes the identity of the slit, not just a chart count."""
from dataclasses import replace
from math import cos, radians, sin
from struct import pack, unpack

import pytest

from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import cycle_openings, plan_quilts
from scaffold_core.tests.test_noisy_hinges import _ring
from scaffold_core.user_filters.model import FilterOptions


def _signature(rows, microns, seed, offset, tilt=0):
    src = _ring(rows, microns, seed).source_snapshot
    c, s = cos(radians(tilt)), sin(radians(tilt))
    def turn(x, y, z):
        x, y = .8*x - .6*y, .6*x + .8*y
        coords = (x, c*y - s*z, s*y + c*z)
        return coords
    src = replace(src, vertices={k: replace(v, position=unpack("fff", pack("fff", *(x + offset for x in turn(*v.position))))) for k, v in src.vertices.items()})
    ctx = run_pass_2_features(run_pass_1_relations(run_pass_0(src)))
    plan = plan_quilts(run_pass_3_filters(ctx, FilterOptions(world_up=turn(0., 0., 1.))))
    if cycle_openings(plan):
        opening, = cycle_openings(plan)
        assert opening.default_by_source and any("CYCLE_CUT_DEFAULT_SOURCE_ORDER" in n for n in plan.notes)
    else:
        # Uncertain rim turns cannot authorize a closed belt.
        assert any("SEAM_PRIORITY_TIE" in n for n in plan.notes)
    result, _ = solve_quilts(plan, structural_rows=True)
    cut, = result.uv_cut_chain_ids
    if cycle_openings(plan):
        assert cut == opening.cut
    sk, = result.skeletons
    return set(ctx.geometry_facts.chain_facts[cut].source_vertex_run), sorted(sk.axis_role_by_run.values())


@pytest.mark.parametrize("rows", (1, 2, 4, 8, 16))
def test_default_opening_retains_stations_and_roles_under_noise(rows):
    base = _signature(rows, 0, 0, 0)
    for microns, seed, offset, tilt in ((10, 304, 0, 0), (1, 171, 64, 0), (0, 50, 0, 13), (0, 3, 1024, 0),
                                       (0, 3, 1024, 13), (10, 303, 64, 13)):
        assert _signature(rows, microns, seed, offset, tilt) == base
