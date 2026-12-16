"""
Layer: tests

Rules:
- Signed source area against a fixed normal, including closed rounding-cell boundaries.
"""

import pytest

from scaffold_core.layer_2_geometry.measures import triangle_signs


def test_two_thin_triangles_on_the_same_face_have_different_sign_certainty():
    # objrotz33 f2264. Both altitudes are below the spacing in Z.
    a = (-427.7590637207031, 396.7051696777344, -2140.389404296875)
    b = (-600.8255615234375, 396.7051086425781, -2140.389404296875)
    c = (-801.43310546875, 396.70501708984375, -2140.389404296875)
    d = (-973.4630737304688, 396.70501708984375, -2140.389404296875)
    normal = (0., 0., -51592.972215366084)
    assert triangle_signs((b, c, d), normal) == (1, 1, 1)
    assert triangle_signs((a, b, d), normal) == (1, -1, 1)
    assert triangle_signs((d, c, b), normal) == (-1, -1, -1)


def test_projection_uses_the_entire_fixed_normal():
    points = ((0., 0., 0.), (1., 0., 0.), (0., 1., 1.))
    assert triangle_signs(points, (0., 1., 1. + 2**-25)) == (1, -1, 1)
    assert triangle_signs(points, (0., 1., 1.)) == (0, -1, 1)
    assert triangle_signs(points, (0., 0., 0.)) == (0, 0, 0)


@pytest.mark.parametrize(("base", "apex", "expected"), [
    (1. - 2**-24, 1., (1, 0, 1)),
    (-1. + 2**-24, -1., (-1, -1, 0)),
    (0., 2**-149, (1, 0, 1)),
    (0., 0., (0, -1, 1)),
    (1. + 2**-25, 1. + 2**-26, (-1, -1, -1)),  # Not stored in binary32.
])
def test_rounding_cells_at_powers_of_two_and_zero(base, apex, expected):
    points = ((0., base, 0.), (2., base, 0.), (1., apex, 0.))
    assert triangle_signs(points, (0., 0., 1.)) == expected
