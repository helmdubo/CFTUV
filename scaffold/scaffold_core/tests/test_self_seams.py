"""
Layer: tests

Rules:
- Keep geometry fixed and perturb exactly one bank of a cut in UV.
- Compare known stations before fill and independent face corners after fill.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_5_runtime.self_seams import measure_self_seams
from scaffold_core.tests.fixtures.cylinder_tube import make_segmented_cylinder_tube_without_caps_with_one_seam_source
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source, make_quad_grid_with_inner_seam_source
from scaffold_core.tests.test_profile_rails import _ring
from scaffold_core.tests.test_surface_run_occurrences import _solve


def _tube(reverse, straighten):
    mesh = make_segmented_cylinder_tube_without_caps_with_one_seam_source()
    if reverse:
        faces = {key: replace(f, vertex_ids=f.vertex_ids[:1] + f.vertex_ids[:0:-1], edge_ids=f.edge_ids[::-1])
                 for key, f in reversed(mesh.faces.items())}
        mesh = replace(mesh, faces=faces, selected_face_ids=mesh.selected_face_ids[::-1])
    return _solve(mesh, straighten)[1]


def _corners(result):
    pins = {p.vertex_id: p.uv for p in result.vertices}
    return {corner: pins[site] for corner, site in result.vertex_by_face_corner.items() if site in pins}


@pytest.mark.parametrize("reverse", (False, True))
@pytest.mark.parametrize("straighten", (False, True))
def test_one_bank_can_change_at_a_station_without_changing_its_total_length(reverse, straighten):
    result = _tube(reverse, straighten)
    assert len(result.self_seam_edges) == 2
    baseline = measure_self_seams(result)
    assert {m.source_edge_id for m in baseline} == {"e_va_top", "e_va_bot"}
    assert all(m.status == "MATCH" and m.first_length == m.second_length == 1. for m in baseline)
    assert measure_self_seams(result, _corners(result)) == baseline
    middle = result.vertex_by_face_corner["f_ab_top", "v_a_m"]
    assert middle != result.vertex_by_face_corner["f_da_top", "v_a_m"]
    changed = replace(result, vertices=tuple(
        replace(p, uv=(p.uv[0], p.uv[1] + .25)) if p.vertex_id == middle else p for p in result.vertices))
    readings = measure_self_seams(changed)
    assert all(m.status == "MISMATCH" for m in readings)
    assert sorted(x for m in readings for x in (m.first_length, m.second_length)) == pytest.approx([.75, 1., 1., 1.25])
    assert measure_self_seams(result, _corners(changed)) == readings
    assert measure_self_seams(changed, _corners(result)) == baseline
    assert not changed.seam_length_mismatches and changed.skeleton_vertices is result.skeleton_vertices


@pytest.mark.parametrize("straighten", (False, True))
def test_unpinned_corner_is_pending_until_its_own_uv_is_read(straighten):
    result = _tube(False, straighten)
    top = result.vertex_by_face_corner["f_ab_top", "v_a_t"]
    partial = replace(result, vertices=tuple(p for p in result.vertices if p.vertex_id != top))
    pending = {m.source_edge_id: m for m in measure_self_seams(partial)}
    assert pending["e_va_bot"].status == "MATCH"
    edge = pending["e_va_top"]
    assert edge.status == "PENDING_FILL" and {edge.first_length, edge.second_length} == {1., None}
    assert all(m.status == "MATCH" for m in measure_self_seams(partial, _corners(result)))
    assert {m.status for m in measure_self_seams(partial, _corners(partial))} == {"MISSING_UV", "MATCH"}
    assert {m.status for m in measure_self_seams(partial, {})} == {"MISSING_UV"}
    corners = _corners(result)
    corners["f_ab_top", "v_a_t"] = (float("nan"), 0.)
    assert {m.status for m in measure_self_seams(partial, corners)} == {"INVALID_UV", "MATCH"}
    corners["f_ab_top", "v_a_t"] = corners["f_ab_top", "v_a_m"]
    assert {m.status for m in measure_self_seams(partial, corners)} == {"INVALID_UV", "MATCH"}


def test_arbitrary_cuts_between_panels_do_not_require_equal_uv_lengths():
    _, result = _solve(_ring())
    assert result.uv_cut_chain_ids
    assert measure_self_seams(result) == measure_self_seams(result, {}) == ()


@pytest.mark.parametrize("reverse", [False, True])
def test_one_patch_chain_walks_two_edges_out_and_back(reverse):
    grid = make_quad_grid_source(3, 3)
    mark, = make_quad_grid_with_inner_seam_source().marks
    mesh = replace(grid, marks=(mark, replace(mark, target_id="e10")))
    if reverse:
        faces = {k: replace(f, vertex_ids=f.vertex_ids[:1] + f.vertex_ids[:0:-1], edge_ids=f.edge_ids[::-1])
                 for k, f in reversed(mesh.faces.items())}
        mesh = replace(mesh, faces=faces, selected_face_ids=mesh.selected_face_ids[::-1])
    _, result = _solve(mesh)
    assert len(result.self_seam_edges) == 2
    assert {e.source_edge_id: set(e.faces) for e in result.self_seam_edges} == {
        "e1": {"f0", "f1"}, "e10": {"f3", "f4"}}
    corners = {(f, v): (0., float(v[-1])) for edge in result.self_seam_edges
               for f in edge.faces for v in edge.vertices}
    assert all(m.status == "MATCH" for m in measure_self_seams(result, corners))
    corners["f0", "v1_0"] = (1., 0.)
    assert {m.source_edge_id: m.status for m in measure_self_seams(result, corners)} == {
        "e1": "MISMATCH", "e10": "MATCH"}


@pytest.mark.parametrize("scale", (1.e-10, 1.e-3, 1., 1.e6))
def test_uv_scale_cannot_hide_a_relative_length_error(scale):
    result = _tube(False, False)
    corners = {k: (x*scale, y*scale) for k, (x, y) in _corners(result).items()}
    assert all(m.status == "MATCH" for m in measure_self_seams(result, corners))
    key = "f_da_top", "v_a_t"
    x, y = corners[key]
    corners[key] = x, y + 5*scale
    assert {m.source_edge_id: m.status for m in measure_self_seams(result, corners)} == {
        "e_va_top": "MISMATCH", "e_va_bot": "MATCH"}
