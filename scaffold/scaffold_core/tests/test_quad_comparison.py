"""
Layer: tests

Rules:
- Compare the same candidate on two independent chart tessellations.
"""

import pytest

from scaffold_core.layer_5_runtime.quilt_fill import _improved
from scaffold_core.layer_5_runtime.uv_quality import comparison_triangulations, score_chart


XYZ = ((0., 0., 0.), (1., 0., 0.), (1., 1., .5), (0., 1., 0.))
FACE = (0, 1, 2, 3)
AC = ((0, 1, 2), (2, 3, 0))
BD = ((1, 2, 3), (3, 0, 1))


@pytest.mark.parametrize(("actual", "face"), [(AC, FACE), (BD[::-1], (1, 2, 3, 0))])
def test_same_candidate_improves_one_diagonal_but_worsens_the_other(actual, face):
    charts = comparison_triangulations(XYZ, actual, (face,))
    assert charts == (BD, AC)
    initial = ((0., 0.), (1., 0.), (.25, 1.25), (0., 1.))
    trial = ((0., 0.), (1., 0.), (.5, .75), (0., 1.))
    decisions = []
    for tri in charts:
        old, new = (score_chart(XYZ, tri, uv) for uv in (initial, trial))
        assert old.valid and new.valid
        decisions.append(_improved(old, new))
    assert decisions == [False, True]


@pytest.mark.parametrize(("tip", "bad"), [(.25, (1, 0, 1)), (.5, (0, 1, 0))])
def test_alternate_diagonal_exposes_fold_or_collapse_even_when_actual_improves(tip, bad):
    initial = ((0., 0.), (20., 0.), (20., 1.), (0., 1.))
    trial = ((0., 0.), (1., 0.), (tip, tip), (0., 1.))
    alternate, actual = comparison_triangulations(XYZ, AC, (FACE,))
    assert _improved(score_chart(XYZ, actual, initial), score_chart(XYZ, actual, trial))
    quality = score_chart(XYZ, alternate, trial)
    assert (quality.flipped, quality.collapsed, quality.overlaps) == bad
    assert not _improved(score_chart(XYZ, alternate, initial), quality)


def test_equal_length_diagonals_follow_geometry_after_site_renumbering():
    square = tuple((x, y, 0.) for x, y, z in XYZ)
    assert comparison_triangulations(square, BD, (FACE,)) == (AC, BD)
    shifted = square[1:] + square[:1]
    assert comparison_triangulations(shifted, BD, (FACE,)) == (BD[::-1], AC)


def test_keep_partial_quad_and_other_triangles_in_a_reduced_solve():
    xyz = XYZ + tuple((x + 2., y, z) for x, y, z in XYZ) + XYZ[:3]
    faces = (FACE, (4, 5, 6, 7), (8, 9, 10))
    tail = ((4, 5, 6), (8, 9, 10))
    assert comparison_triangulations(xyz, AC + tail, faces) == (BD + tail, AC + tail)


@pytest.mark.parametrize("tip", [(.25, .25, 0.), (.5, .5, 0.), (1., -.5, 0.)])
def test_no_alternative_for_concave_collinear_or_crossed_source(tip):
    xyz = XYZ[:2] + (tip, XYZ[3])
    assert comparison_triangulations(xyz, AC, (FACE,)) == ()
