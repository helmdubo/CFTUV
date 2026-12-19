"""
Layer: tests

Rules:
- On a planar slit only the interior tip is shared.
- Check the actual bank occurrences, including stations, before the fill.
"""

from dataclasses import replace
from math import cos, dist, sin

import pytest

from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime.self_seams import SELF_SEAM_REL_TOLERANCE, measure_self_seams
from scaffold_core.layer_5_runtime.slit_fill import slit_drift
from scaffold_core.layer_5_runtime.uv_quality import storage_step, stored_uv
from scaffold_core.layer_5_runtime.uv_transfer import _check_slit
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.relief_stations import StationPlan, _bank_pins
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.user_filters.model import FilterOptions


def _grid_context(height, cut, triangles, straighten, transform=lambda x, y: (x, 0., y)):
    stride = height + 1
    points = {f"v{i*stride+j}": transform(i-1.5, j-height/2) for i in range(4) for j in range(stride)}
    cells = [(k, k+stride, k+stride+1, k+1) for k in range(3*stride) if k % stride != height]
    if triangles:
        cells = [tri for a, b, c, d in cells for tri in ((a, b, c), (a, c, d))]
    seams = [(f"v{k}", f"v{k+1}") for k in range(stride, stride+cut)]
    source = _mesh("slit", points, [tuple(f"v{i}" for i in cell) for cell in cells], seams)
    relations = run_pass_1_relations(run_pass_0(source))
    return run_pass_3_filters(run_pass_2_features(relations, FeatureOptions(straighten_strips=straighten)),
                              FilterOptions(world_up=(0., 0., 1.)))


def _grid(*args):
    context = _grid_context(*args)
    return solve_quilts(plan_quilts(context), structural_rows=True)[0]


@pytest.mark.parametrize("height,cut", [(4, 0), (4, 1), (4, 2), (4, 3), (4, 4), (6, 2), (6, 5)])
@pytest.mark.parametrize("triangles", [False, True])
@pytest.mark.parametrize("straighten", [False, True])
def test_straight_slit_only_pins_the_tip_in_common(height, cut, triangles, straighten):
    result = _grid(height, cut, triangles, straighten)
    if cut in (0, height):
        assert not result.self_seam_edges
        assert result.vertices == result.skeleton_vertices
        return
    assert len(result.self_seam_edges) == cut
    assert len(result.pin_changes) == cut * 2
    assert all(c.reason == "SLIT_OPEN" and c.action == "REPLACED" for c in result.pin_changes)
    assert [r.parent_chain_id for r in result.constraints[0].runs if r.released_kind] == [
        result.self_seam_edges[0].chain_id] * 2
    pins = {(p.patch_id, p.vertex_id): stored_uv(p.uv) for p in result.vertices if p.pinned}
    tip = f"v{height+1+cut}"
    for edge in result.self_seam_edges:
        assert edge.slit and edge.source_edge_id in result.uv_cut_source_edge_ids
        for v in edge.vertices:
            a, b = [result.vertex_by_face_corner[f, v] for f in edge.faces]
            assert (a == b) == (v == tip)
            if v != tip:
                assert dist(pins[edge.patch_id, a], pins[edge.patch_id, b]) > 1e-5


@pytest.mark.parametrize("scale,width,theta", [(1., 1., .5), (.01, 1., 1.1), (100., .125, 2.1)])
def test_aperture_is_intrinsic_and_bounded_by_both_incident_faces(scale, width, theta):
    def transform(x, y):
        u = width * (x + .5) if x < -.5 else x + .5
        return scale*(cos(theta)*u - sin(theta)*y + 3), 0., scale*(sin(theta)*u + cos(theta)*y - 7)

    result = _grid(4, 2, False, False, transform)
    shifts = sorted(dist(c.before.uv, c.after.uv) / scale for c in result.pin_changes)
    assert shifts == pytest.approx([width * t for t in (.0005, .0005, .001, .001)])


def test_readback_checks_signed_aperture_only_for_anchored_banks_and_preserves_tip():
    result = _grid(4, 1, False, False)
    edge, = result.self_seam_edges
    anchors = {(p.patch_id, p.vertex_id) for p in result.vertices}
    first = {5: (0., 0.), 6: (1., 0.)}
    second = {6: (1., 0.), 5: (0., -.001)}
    _check_slit(result, edge, first, second, anchors)
    for point in ((0., 0.), (0., -2.78e-17), (0., 2.78e-17)):  # a slit that has no width is closed, not lost
        _check_slit(result, edge, first, {**second, 5: point}, anchors)
    for point in ((.001, 0.), (0., .001)):
        with pytest.raises(ValueError, match=f"SLIT_CROSSED {edge.source_edge_id} v5"):
            _check_slit(result, edge, first, {**second, 5: point}, anchors)
    with pytest.raises(ValueError, match="SLIT_SPLIT_TIP"):
        _check_slit(result, edge, first, {**second, 6: (.999, 0.)}, set())
    _check_slit(result, edge, first, {**second, 5: (0., .001)}, set())


@pytest.mark.parametrize("tilt,expected", [(0., "MATCH"), (.1, "MISMATCH")])
def test_relief_slit_survives_scaled_float32_layout_and_measures_both_banks(tilt, expected):
    context = _grid_context(4, 1, False, False)
    result = solve_quilts(plan_quilts(context), structural_rows=True)[0]
    edge, = result.self_seam_edges
    left, right = edge.faces
    plan = StationPlan((0., 0., 1.), -2., ((-2., 0., 1.), (2., 4., 1.)), (), (), 0, ())
    # At this phase of the float32 grid even three mesh ULPs become one layout ULP.
    u = 1800. + 4 * storage_step(1800.)
    points = {"v5": (u, -2.), "v6": (u + tilt, -1.)}
    pins = {(edge.patch_id, p.vertex_id): replace(p, uv=points[p.source_vertex_id], source="RELIEF_END")
            for p in result.vertices if p.source_vertex_id in points}
    sewn = edge.patch_id, result.vertex_by_face_corner[left, "v5"]
    free = edge.patch_id, result.vertex_by_face_corner[right, "v5"]
    _bank_pins(context, result, plan, pins, {sewn}, (edge,))
    assert pins[sewn].uv == points["v5"]
    assert 0 < pins[free].uv[0] - u <= slit_drift(context.source_snapshot, (edge,))

    def layout(face, vertex):
        site = result.vertex_by_face_corner[face, vertex]
        return stored_uv(tuple(x * .0025 for x in stored_uv(pins[edge.patch_id, site].uv)))

    first = {5: layout(left, "v5"), 6: layout(left, "v6")}
    second = {6: layout(right, "v6"), 5: layout(right, "v5")}
    assert first[6] == second[6]
    assert second[5][0] - first[5][0] >= 2 * storage_step(first[5][0])
    _check_slit(result, edge, first, second, set(pins))
    corners = {(f, f"v{i}"): uv for f, row in ((left, first), (right, second)) for i, uv in row.items()}
    reading, = measure_self_seams(result, corners)
    assert reading.first_length == dist(first[5], first[6])
    assert reading.second_length == dist(second[5], second[6])
    assert reading.status == expected
    assert (reading.relative_error <= SELF_SEAM_REL_TOLERANCE) == (expected == "MATCH")
