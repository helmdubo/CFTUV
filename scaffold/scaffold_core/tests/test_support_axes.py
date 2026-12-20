"""
Layer: tests

Rules:
- Select axis supports by their connected right corners.
- Changing only an interior vertex must not straighten a sloping boundary.
"""

from math import dist, radians, tan
from struct import pack, unpack

import pytest

from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.user_filters.model import FilterOptions


def _wall(width, left, right, bump, turn=None, straighten=False, twist=0.):
    n = 4 if turn is None else 3
    points, faces = {}, {}
    for j in range(3):
        for i in range(n):
            t = i / (n - 1)
            height = left + (right - left) * t
            if turn is not None and i == 1:
                height += width / 2 * tan(radians(turn / 2))
            a = j * n + i
            y = bump if j == 1 and 0 < i < n - 1 else twist * (1 - t) * j / 2
            points[str(a)] = unpack("3f", pack("3f", t * width, y, height * j / 2))
            if j < 2 and i < n - 1:
                faces[str(a)] = tuple(map(str, (a, a + 1, a + n + 1, a + n)))
    base = run_pass_1_relations(run_pass_0(_mesh("wall", points, faces)))
    features = run_pass_2_features(base, FeatureOptions(straighten_strips=straighten))
    plan = plan_quilts(run_pass_3_filters(features, FilterOptions(world_up=(0., 0., 1.))))
    result, _ = solve_quilts(plan, structural_rows=True)
    skeleton, = result.skeletons
    roles = {frozenset((int(e.start_source_vertex_id), int(e.end_source_vertex_id))): skeleton.axis_role_by_run[e.id]
             for e in base.relation_snapshot.patch_chain_directional_evidence}
    return skeleton.frame, roles, {int(v.source_vertex_id): v.uv for v in result.vertices if v.pinned}


@pytest.mark.parametrize('angle', range(1, 6))
@pytest.mark.parametrize('twist', (.001, .03))
def test_measured_slope_on_a_twisted_outline_survives_the_interior_planarity_threshold(angle, twist):
    right = 1 + 3 * tan(radians(angle))
    cases = [_wall(3, 1, right, bump, twist=twist) for bump in (0., .069285, .069286, .15)]
    if angle == 3 and twist == .001:
        assert [frame for frame, _, _ in cases[1:3]] == ['UNFOLDED', 'FRAME_FREE']
    for _, roles, pins in cases:
        assert roles[frozenset((8, 11))] == 'OBLIQUE'
        assert roles == cases[0][1]
        assert set(pins) == {0, 1, 2, 3, 4, 7, 8, 11}
        assert dist(pins[0], pins[8]) == pytest.approx(dist((0., 0.), (1., twist)))
        assert dist(pins[3], pins[11]) == pytest.approx(right)


@pytest.mark.parametrize("width,left,right", [(.6, 1, 3), (3, 1, 3), (2, 4, 5)] + [
    (3, 1, 1 + 3 * tan(radians(angle))) for angle in range(1, 6)])
@pytest.mark.parametrize("bump", [0., .15, .3])
@pytest.mark.parametrize("straighten", [False, True])
def test_two_right_corners_support_the_base_and_both_sides(width, left, right, bump, straighten):
    _, roles, pins = _wall(width, left, right, bump, straighten=straighten)
    assert roles[frozenset((8, 11))] == "OBLIQUE"
    assert {roles[frozenset((0, 8))], roles[frozenset((0, 3))]} == {"AXIS_A", "AXIS_B"}
    assert roles[frozenset((0, 8))] == roles[frozenset((3, 11))]
    assert dist(pins[0], pins[3]) == pytest.approx(width)
    assert dist(pins[0], pins[8]) == pytest.approx(left)
    assert dist(pins[3], pins[11]) == pytest.approx(right)
    assert dist(pins[8], pins[11]) == pytest.approx(dist((0, left), (width, right)))


@pytest.mark.parametrize("turn", [4., 5., 5.3, 5.5, 5.7, 6., 8., 12.])
@pytest.mark.parametrize("straighten", [False, True])
def test_a_peak_stays_free_through_a_frame_change(turn, straighten):
    cases = [_wall(3, 2, 2, bump, turn, straighten) for bump in (0., .1662, .166201, .2)]
    if turn == 5.5:
        assert [frame for frame, _, _ in cases[1:3]] == ["UNFOLDED", "FRAME_FREE"]
    for _, roles, pins in cases:
        assert roles == cases[0][1]
        assert {edge for edge, role in roles.items() if role != "OBLIQUE"} == {
            frozenset((0, 2)), frozenset((0, 6)), frozenset((2, 8))}
        assert set(pins) == {0, 1, 2, 3, 5, 6, 8}


@pytest.mark.parametrize("degrees", [.05, .5, 2., 5.])
def test_the_island_names_each_right_corner_its_chords_veto(degrees):
    # LAT-4 (K6): Layer 3 reads four right corners on a quad whose right side leans in its plane; the island's
    # chords disprove the two at the leaning side beyond its drift, and the island says so (INFO) instead of
    # dropping them silently. The leaning line stays outside the bipartition (OBLIQUE), never a conflict.
    from scaffold_core.layer_5_runtime.frame_free import RIGHT_CORNER_VETOED
    from scaffold_core.tests.test_lattice_gaps import _leaning_quad

    base = run_pass_1_relations(run_pass_0(_leaning_quad(degrees)))
    plan = plan_quilts(run_pass_3_filters(run_pass_2_features(base, FeatureOptions()), FilterOptions(world_up=(0., 0., 1.))))
    result, _ = solve_quilts(plan, structural_rows=True)
    skeleton, = result.skeletons
    vetoed = [d for d in skeleton.diagnostics if d.startswith(RIGHT_CORNER_VETOED)]
    assert len(vetoed) == (0 if degrees < .1 else 2)
    assert not [d for d in skeleton.diagnostics if "conflict" in d]
    assert ("OBLIQUE" in skeleton.axis_role_by_run.values()) == bool(vetoed)
