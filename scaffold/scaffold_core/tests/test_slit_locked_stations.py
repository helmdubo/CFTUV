"""
Layer: tests

Rules:
- A subdivided slit can cross at a free pair even on a convex fan.
- Both terminal occurrences and the shared root must stay exactly in place.
"""

from math import dist

import pytest

from scaffold_core.layer_5_runtime.slit_fill import refine_slits
from scaffold_core.layer_5_runtime.uv_quality import score_chart, stored_uv


@pytest.mark.parametrize("locked", [{5, 7}, {5}, {4, 5, 7}, {5, 6, 7}])
def test_subdivided_slit_requires_two_fixed_ends_and_free_intermediate_banks(locked):
    points = [(0, 0, .2), (0, 1, 0), (-1, 0, 0), (0, -1, 0)] + [(1, 0, 0), (2, 0, 0)] * 2
    tris = [(0, 4, 1), (4, 5, 1), (0, 1, 2), (0, 2, 3), (0, 3, 6), (6, 3, 7)]
    uv = list(map(stored_uv, [(0, 0), (-.5, 1), (-1, 0), (-.5, -1),
                              (.8, -.05), (2, 1e-5), (.9, .05), (2, -1e-5)]))
    before = score_chart(points, tris, uv)
    assert before.overlaps and not before.flipped
    out = refine_slits(points, tris, uv, [(0, [(4, 6), (5, 7)])], locked, before)
    if locked != {5, 7}:
        assert out is None
        return
    assert out and {i for i, p in enumerate(out) if p != uv[i]} == {4, 6}
    assert out[4] != out[6] and all(stored_uv(p) == p for p in out)
    for a, b, c, d in ((0, 4, 0, 6), (4, 5, 6, 7)):
        assert dist(out[a], out[b]) == pytest.approx(dist(out[c], out[d]), rel=1e-5)
    after = score_chart(points, tris, out)
    assert after.valid and after.stretch_max < before.stretch_max
