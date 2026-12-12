"""Local UV and tessellation invariants for the rounded-wall experiment."""
import numpy as np
import pytest

from tools.rim_strip_check import compare


UV = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]])
XYZ = np.column_stack((UV, np.zeros(4)))
FIRST = [[0, 1, 2], [2, 3, 0]]
SECOND = [[1, 2, 3], [3, 0, 1]]


def split(faces, xyz=XYZ, uv=UV):
    return [(uv[f], xyz[f]) for f in faces]


@pytest.mark.parametrize('orientation', [1, -1])
def test_strip_keeps_coverage_with_either_orientation(orientation):
    uv = UV * [orientation, 1]
    result = compare(split(FIRST, uv=uv), split(SECOND, uv=uv))
    assert result == pytest.approx(dict(max_xyz_at_same_uv=0, max_normal_degrees=0, min_scale=1, max_scale=1, max_uv_on_common_surface=0))


def test_strip_detects_displacement_at_diagonal_intersection_despite_matching_loops():
    xyz = XYZ.copy()
    xyz[2, 2] = .25
    result = compare(split(FIRST, xyz), split(SECOND, xyz))
    assert result['max_xyz_at_same_uv'] == pytest.approx(.125)
    assert result['max_normal_degrees'] > 0
    assert result['min_scale'] < 1 < result['max_scale']


def test_strip_can_remove_boundary_vertex_but_reports_distortion():
    uv = np.vstack((UV, [.6, 1.]))
    xyz = np.vstack((XYZ, [.6, 1.03, 0.]))
    result = compare(split([[0, 1, 4], [4, 3, 0], [1, 2, 4]], xyz, uv), split(FIRST))
    assert result['max_xyz_at_same_uv'] == pytest.approx(.03)
    assert result['max_uv_on_common_surface'] == pytest.approx(.03 / 1.03)
    assert result['min_scale'] < 1


def test_strip_rejects_overlap_gap_flip_and_degenerate_surface():
    reference = split(FIRST)
    for after, reason in [(reference[:1] * 2, 'overlap'), (reference[:1], 'coverage'),
                          (split([[0, 2, 1], [2, 3, 0]]), 'reversed'),
                          (split(FIRST, XYZ * [-1, 1, 1]), 'Reversed'),
                          (split(FIRST, XYZ * [0, 1, 1]), 'Degenerate')]:
        with pytest.raises(ValueError, match=reason):
            compare(reference, after)
