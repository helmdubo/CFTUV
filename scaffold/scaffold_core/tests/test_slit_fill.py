"""
Layer: tests

Rules:
- A saddle slit has one root, two banks and one physical arc length.
- Refusing a station transfer must preserve the accepted terminal repair.
"""

from math import dist
from statistics import median

import pytest

from scaffold_core.layer_5_runtime.self_seams import SelfSeamEdge, slit_paths
from scaffold_core.layer_5_runtime.slit_fill import refine_slits
from scaffold_core.layer_5_runtime.uv_quality import score_chart, stored_uv, uv_sites


_SOURCE = "otlsabcabc"


def _saddle():
    # Both walks follow the same bent 3D path with successive lengths 1, 2, 1.
    arm = [(.8, 0, .6), (2.8, 0, .6), (3.8, 0, .6)]
    points = [(0, 0, 0), (0, 3, -.5), (-1, 0, .5), (0, -3, -.5)] + arm * 2
    tris = [(0, 4, 1), (4, 5, 1), (5, 6, 1), (0, 1, 2), (0, 2, 3),
            (0, 3, 7), (7, 3, 8), (8, 3, 9)]
    # Only the last edge crosses. The oblique UV ray spans unequal float32 grids.
    raw = [(0, 0), (0, 3), (-1, 0), (0, -3), (.5, .125), (2.5, .125), (4, -.25),
           (1.5, -.125), (3.25, -.125), (4, .25)]
    uv = [(1024 + 3*x - 4*y, 2 + 4*x + 3*y) for x, y in raw]
    corners = {(str(f), _SOURCE[i]): (i, _SOURCE[j]) for f, tri in enumerate(tris)
               for i, j in zip(tri, tri[1:] + tri[:1])}
    edges = [SelfSeamEdge("cut", a, "p", (a, b), (str(k+5), str(k)), slit=True)
             for k, (a, b) in enumerate(zip("abc", "oab"))]
    paths = list(slit_paths(edges[::-1], corners))
    assert paths == [(0, [(4, 7), (5, 8), (6, 9)])]
    return points, tris, uv, paths


def test_both_banks_use_physical_stations_between_the_same_repaired_ends():
    points, tris, uv, paths = _saddle()
    base = score_chart(points, tris, uv)
    ends = refine_slits(points, tris, uv, paths, {4}, base)
    out = refine_slits(points, tris, uv, paths, set(), base)
    assert base.overlaps and out is not None and ends is not None
    assert out[:4] == uv[:4] and (out[6], out[9]) == (ends[6], ends[9])
    assert all(stored_uv(p) == p for p in out)
    assert all(out[i] != out[j] for i, j in paths[0][1])
    faces = [tuple(_SOURCE[i] for i in tri) for tri in tris]

    def partition(data):
        return uv_sites(faces, [data[i] for tri in tris for i in tri])

    def lengths(walk):
        return [dist(out[i], out[j]) for i, j in zip(walk, walk[1:])]

    assert partition(out) == partition(uv)
    left, right = lengths((0, 4, 5, 6)), lengths((0, 7, 8, 9))
    span = dist(out[0], out[6])
    assert left == pytest.approx([span/4, span/2, span/4], rel=1e-5)
    assert left == pytest.approx(right, rel=1e-5)
    before, after = (score_chart(points, tris, data) for data in (ends, out))
    assert after.valid and after.stretch_max < before.stretch_max
    assert median(after.stretches) < median(before.stretches)


def test_rounding_must_not_trade_a_shorter_total_error_for_more_mismatched_edges():
    points, tris, _, paths = _saddle()
    raw = [(0, 0), (0, 3), (-1, 0), (0, -3), (.25, .125), (3.5, .125), (4, -.25),
           (.25, -.125), (3.5, -.125), (4, .25)]
    uv = [stored_uv((32+(i-.75*j)/1024, (2+.75*i+j)/1024)) for i, j in raw]
    base = score_chart(points, tris, uv)
    terminal = refine_slits(points, tris, uv, paths, {4}, base)
    assert terminal and not score_chart(points, tris, terminal).overlaps
    assert refine_slits(points, tris, uv, paths, set(), base) == terminal


@pytest.mark.parametrize("guard", ["locked", "zero_length", "degenerate", "shared", "root"])
def test_one_blocked_station_preserves_both_walks_and_keeps_the_terminal_repair(guard):
    points, tris, uv, paths = _saddle()
    if guard == "zero_length":
        points[5] = points[8] = points[4]
    elif guard == "degenerate":
        points[5] = points[8] = (.4, 1.5, .05)  # On the opposite edge of triangle (4, 5, 1).
    elif guard == "shared":
        paths.append((0, [(4, 7)]))
    elif guard == "root":
        # A second slit starts at site 4 and splits the upper support.
        points.append(points[1])
        uv.append((uv[1][0] + .125, uv[1][1]))
        tris[1:3] = [(4, 5, 10), (5, 6, 10)]
        paths.append((4, [(1, 10)]))
    locked = {8} if guard == "locked" else set()
    out = refine_slits(points, tris, uv, paths, locked, score_chart(points, tris, uv))
    assert out is not None
    assert {i for i, (a, b) in enumerate(zip(uv, out)) if a != b} == {6, 9}
