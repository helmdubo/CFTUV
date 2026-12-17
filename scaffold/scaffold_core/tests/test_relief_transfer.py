"""
Layer: tests

Rules:
- A complete station transfer already supplies both coordinates of a valid sheet.
- Only a missing site or a failed embedding needs a new sliding solve.
"""

from types import SimpleNamespace as Record

import pytest

from scaffold_core.layer_5_runtime.quilt_fill import _fit
from scaffold_core.layer_5_runtime.relief_fill import contour_fold, guard_contours, support_contours
from scaffold_core.layer_5_runtime.uv_quality import score_chart


@pytest.mark.parametrize("triangulated", [False, True])
@pytest.mark.parametrize("free", [False, True])
def test_supported_sheet_keeps_its_coordinates_until_a_site_needs_filling(triangulated, free):
    xyz = [(0., 0., 0.), (1., 0., 0.), (1., 1., 0.), (0., 1., 0.)]
    uv = [(0., 0.), (.95, 0.), (1., 1.), (0., 1.)]
    tris = [(0, 1, 2), (0, 2, 3)]
    faces = tris if triangulated else [(0, 1, 2, 3)]
    snapshot = Record(station_axis=(0., 1., 0.), level_anchors=())
    pins = [Record(patch_id="p", vertex_id=i, source="RELIEF_END" if i in (0, 3) else "RELIEF")
            for i in range(4) if not free or i != 1]
    sites = {("p", i): i for i in range(4)}
    placed, reason = _fit(snapshot, xyz, tris, uv, sites, (), pins, faces, score_chart(xyz, tris, uv), set())
    if free:
        assert reason == "RELIEF_SLIDING" and placed[1][0] > uv[1][0]
    else:
        assert placed is None and reason == "RELIEF_STATION_SEED"


def test_free_contour_survives_a_diagonal_but_cannot_cross_a_level_or_a_crease():
    # Three actual triangles are positive. Another legal ear of this same
    # pentagon would flip if the original outline were left unprotected.
    xy = [(0., 0.), (1., -.1), (2., 0.), (2., 1.), (0., 1.), (-1., 0.)]
    xyz = [(x, y, 0.) for x, y in xy]
    seed = [xy[0], (1.25, .35), *xy[2:]]
    roles = {0: "RELIEF_SUPPORT", 5: "RELIEF_LEVEL"}
    triangles = [(4, 0, 1), (4, 1, 2), (4, 2, 3), (4, 5, 0)]

    def cyclic(points):
        assert points == xyz[:5]
        return [(0, 1, 2), (2, 3, 4), (4, 0, 2)]

    assert score_chart(xyz, triangles, seed).valid
    checks = support_contours(xyz, triangles, roles, cyclic)
    assert contour_fold(checks, seed)
    fixed, _ = guard_contours(xyz, triangles, checks, seed, roles, set())
    assert fixed and not contour_fold(checks, fixed) and fixed[5] == seed[5]
    assert support_contours(xyz, triangles[::-1], roles, cyclic) == checks
    assert not support_contours(xyz, triangles, {**roles, 1: "RELIEF_LEVEL"}, cyclic)
    assert not support_contours(xyz, triangles, {**roles, 2: "RELIEF_END"}, cyclic)
    assert not support_contours(xyz, triangles, dict.fromkeys(range(5), "RELIEF_SUPPORT") | roles, cyclic)
    xyz[1] = (1., -.1, 1.)
    assert not support_contours(xyz, triangles, roles, cyclic)


def test_connected_cells_around_a_hole_have_no_single_support_contour():
    xyz = [(x*r, y*r, 0.) for r in (2., 1.) for x, y in ((1, 1), (-1, 1), (-1, -1), (1, -1))]
    cells = [(i, (i+1)%4, 4+(i+1)%4, 4+i) for i in range(4)]
    triangles = [t for a, b, c, d in cells for t in ((a, b, c), (a, c, d))]
    xyz.append((0., 3., 0.))
    assert not support_contours(xyz, [*triangles, (1, 0, 8)], {0: "RELIEF_SUPPORT", 8: "RELIEF_LEVEL"}, None)


def test_thin_ears_locate_stations_without_voting_for_the_support_plane():
    # Both small ears have positive winding in the plane of the large
    # triangle. Their normals can be mutually obtuse after quantization.
    roles = {0: "RELIEF_SUPPORT", 5: "RELIEF_LEVEL"}
    pts = [(0., 0., 0.), (1., -1e-6, 2e-6), (2., 0., 0.),
           (1., 1., 0.), (.5, .500001, -2e-6), (-1., 0., 0.)]
    tris = [(0, 1, 2), (0, 2, 3), (3, 4, 0)]
    for order in (tris, tris[::-1]):
        (ring, _), = support_contours(pts, order, roles, lambda _: ())
        assert set(ring) == set(range(5))
    pts[1] = (1., -1e-6, .1)
    assert not support_contours(pts, tris, roles, lambda _: ())


def test_support_disk_distinguishes_one_rounding_cell_from_a_reversed_ear():
    # At x=y near 2, one float32 step can reverse a collinear ear.
    roles = {0: "RELIEF_SUPPORT", 5: "RELIEF_LEVEL"}
    pts = [(1., 1., 0.), (2., 2. + 2**-22, 0.), (3., 3., 0.),
           (1.5, 3., 0.), (1., 2., 0.), (0., 1., 0.)]
    cells = [(0, 1, 2), (0, 2, 3), (3, 4, 0)]
    (ring, members), = support_contours(pts, cells, roles, lambda _: ())
    assert set(ring) == set(range(5)) and (0, 1, 2) in members
    pts[1] = (2., 2. + 3 * 2**-22, 0.)
    assert not support_contours(pts, cells, roles, lambda _: ())
