"""
Layer: tests

Rules:
- Bound correction by the source contour, even if its UV datum is near zero.
- Keep every triangle, its winding, stored coordinates and hard constraints.
"""

from types import SimpleNamespace

import pytest

from scaffold_core.layer_5_runtime import quilt_fill as fill
from scaffold_core.layer_5_runtime.relief_fill import _free_tips, contour_checks, contour_fold, guard_contours
from scaffold_core.layer_5_runtime.uv_quality import score_chart, storage_step, stored_uv


STEP = storage_step(.75)
ACTUAL = [(4, 0, 1), (4, 1, 2), (4, 2, 3)]
ALTERNATE = [(0, 1, 2), (2, 3, 4), (4, 0, 2)]


def _ear(width=4., height=STEP, role="RELIEF_SUPPORT", turn=False):
    xy = [(0., .75), (.5 * width, .75 - height), (width, .75), (width, 1.), (0., 1.)]
    xyz = [(0., y, -x) if turn else (x, y, 0.) for x, y in xy]
    seed = [*xy]
    seed[1] = (.5 * width, .75 + 3 * STEP)
    roles = dict.fromkeys(range(5), "RELIEF_END")
    roles[1] = role
    checks, protected, skipped = contour_checks(xyz, ACTUAL, [tuple(range(5))], lambda _: ALTERNATE)
    assert not skipped and not protected
    assert score_chart(xyz, ACTUAL, seed).valid
    assert score_chart(xyz, ALTERNATE, seed).flipped == int(height != 0.)
    return xyz, ACTUAL, checks, seed, roles, protected


def test_zero_area_source_ear_only_rejects_negative_stored_winding():
    xyz, tris, checks, seed, roles, protected = _ear(height=0.)
    assert checks[0][1][0, 1, 2] == 0.
    for y in (.75 - STEP, .75):
        seed[1] = (2., y)
        assert not contour_fold(checks, seed)
        assert guard_contours(xyz, tris, checks, seed, roles, protected) == (None, "")
    seed[1] = (2., .75 + STEP)
    assert contour_fold(checks, seed)
    fixed, note = guard_contours(xyz, tris, checks, seed, roles, protected)
    assert note.startswith("LOCAL_CONTOUR 1 UNCERTAIN 1")
    assert fixed[1] == (2., .75) and not contour_fold(checks, fixed)
    roles[1] = "RELIEF_END"
    fixed, note = guard_contours(xyz, tris, checks, seed, roles, protected)
    assert fixed is None and note.startswith("CONTOUR_UNRESOLVED ")


def test_uncertain_ear_needs_more_than_one_local_step_but_keeps_both_triangulations():
    xyz, tris, checks, seed, roles, protected = _ear()
    limits = {}
    fixed, note = guard_contours(xyz, tris, checks, seed, roles, protected, support_limits=limits)
    assert note.startswith("LOCAL_CONTOUR 1 UNCERTAIN 1 SUPPORT_RESOLUTION ") and "DELTA_V" in note
    assert limits == {1: storage_step(4.)}
    assert STEP < seed[1][1] - fixed[1][1] <= limits[1]
    assert fixed == list(map(stored_uv, fixed))
    assert not contour_fold(checks, fixed)
    assert all(score_chart(xyz, cells, fixed).valid for cells in (tris, ALTERNATE))
    assert all(fill._keeps_station(role, seed[i], fixed[i], limits.get(i, 0.)) for i, role in roles.items())
    assert guard_contours(*_ear(turn=True)) == (fixed, note)


@pytest.mark.parametrize("case", [
    {"width": .5}, {"height": 3 * STEP}, {"role": "RELIEF"}, {"role": "RELIEF_LEVEL"}, {"role": "RELIEF_END"},
])
def test_small_span_known_sign_and_shared_sites_do_not_gain_extra_motion(case):
    limits = {}
    fixed, note = guard_contours(*_ear(**case), support_limits=limits)
    assert fixed is None and note.startswith("CONTOUR_UNRESOLVED ") and not limits


def test_only_free_collinear_tips_extend_an_unshared_support():
    points = [(0., 0., 0.), (1., 0., 0.), (2., STEP, 0.), (2., 1., 0.), (0., 1., 0.)]
    stored = [(0., .75), (1., .75), (2., .6), (2., 1.), (0., 1.)]
    ring = tuple(range(5))
    roles = {0: "RELIEF_SUPPORT", 1: "RELIEF_SUPPORT"}

    def tips(face=ring, protected=()):
        return dict(_free_tips(points, face, (0., 0., 1.), stored, roles, protected))

    assert tips() == tips(ring[::-1]) == {2: .75}
    assert not tips(protected=(2,))
    roles[1] = "RELIEF_LEVEL"
    assert not tips()
    roles[1] = "RELIEF_SUPPORT"
    points[2] = (2., .25, 0.)
    assert not tips()


@pytest.mark.parametrize("implicit", [False, True])
def test_valid_projected_levels_do_not_require_a_second_conformal_solve(monkeypatch, implicit):
    xyz, tris, _, seed, _, _ = _ear()
    pins = (SimpleNamespace(source="RELIEF_LEVEL"),) if implicit else ()
    snapshot = SimpleNamespace(station_axis=(0., 1., 0.), level_anchors=() if implicit else (object(),))
    monkeypatch.setattr(fill, "solve_conformal", lambda *a, **kw: pytest.fail("redundant solve"))
    assert fill._fit(snapshot, xyz, tris, seed, {}, (), pins, [tuple(range(5))],
                     score_chart(xyz, tris, seed), set()) == (None, "RELIEF_LEVEL_SEED")


def test_stations_without_confirmed_levels_solve_with_both_diagonals(monkeypatch):
    uv = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)]
    xyz = [(u, v, 0.) for u, v in uv]
    tris = [(0, 1, 2), (2, 3, 0)]
    snapshot = SimpleNamespace(station_axis=(0., 1., 0.), level_anchors=())

    def solve(points, cells, seed, *, proximity, **kwargs):
        assert proximity == 2 * fill.DEFAULT_PROXIMITY
        assert len(cells) == len(set(map(frozenset, cells))) == 4
        return SimpleNamespace(reason="CHECKED")

    monkeypatch.setattr(fill, "solve_conformal", solve)
    assert fill._fit(snapshot, xyz, tris, uv, {}, (), (), [tuple(range(4))],
                     score_chart(xyz, tris, uv), set()) == (None, "RELIEF_STATIONS CHECKED")
