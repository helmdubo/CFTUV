"""
Layer: tests

Rules:
- Certify actual and cyclic alternative ears independently on stored UV sites.
- Keep stations and contacts, including across the last layout translation.
"""

from types import SimpleNamespace as Record

import pytest

from scaffold_core.layer_5_runtime import quilt_fill as fill, relief_fill
from scaffold_core.layer_5_runtime.constraints import LevelAnchor
from scaffold_core.layer_5_runtime.relief_fill import contour_checks, contour_fold, guard_contours
from scaffold_core.layer_5_runtime.uv_quality import score_chart, storage_step, stored_uv


PENTAGON = (0, 1, 2, 3, 4)
XY = [(0., 0.), (1., -.1), (2., 0.), (2., 1.), (0., 1.)]
SEED = [XY[0], (1.25, .35), *XY[2:]]
ACTUAL = [(4, 0, 1), (4, 1, 2), (4, 2, 3)]
ALT = [(0, 1, 2), (2, 3, 4), (4, 0, 2)]


def _guard(xy, polygons, initial, roles):
    xyz = [(*p, 0.) for p in xy]
    tris = [tuple(face[i] for i in t) for face in polygons for t in ACTUAL]
    seed = list(map(stored_uv, initial))
    checks, protected, skipped = contour_checks(xyz, tris, polygons, lambda _: ALT)
    assert not skipped and score_chart(xyz, tris, seed).valid
    assert contour_fold(checks, seed)
    fixed, reason = guard_contours(xyz, tris, checks, seed, roles, protected)
    assert reason.startswith("LOCAL_CONTOUR") and fixed is not None
    assert list(map(stored_uv, fixed)) == fixed
    assert not contour_fold(checks, fixed) and score_chart(xyz, tris, fixed).valid
    assert all(fill._keeps_station(role, seed[i], fixed[i]) for i, role in roles.items())
    assert guard_contours(xyz, tris, checks, fixed, roles, protected) == (None, "")
    return fixed, reason


def test_fold_seen_only_on_alternative_ear_is_repaired_without_releasing_levels():
    fixed, reason = _guard(XY, [PENTAGON], SEED, {0: "RELIEF", 3: "RELIEF_END", 4: "RELIEF_SUPPORT"})
    assert reason.endswith("1 UNCERTAIN 0") and fixed[1][1] < .1


def test_float32_ambiguous_source_does_not_waive_the_uv_check():
    xy = [(u, v + 1.) for u, v in XY]
    xy[1] = (1., 1. - 2.**-24)
    seed = [*xy]
    seed[1] = (1., 1.02)
    _, reason = _guard(xy, [PENTAGON], seed, {})
    assert reason.endswith("1 UNCERTAIN 1")


def test_an_alternative_ear_one_float32_step_high_is_collapsed_and_repaired():
    xy = [(u, v + 1.) for u, v in XY]
    checks, _, _ = contour_checks([(*p, 0.) for p in xy], ACTUAL, [PENTAGON], lambda _: ALT)
    folds = []
    for depth in (1, 8):
        seed = [*xy]
        seed[1] = (1., 1. - depth * storage_step(1.))
        folds.append(contour_fold(checks, seed))
    # The ear (0, 1, 2) keeps one stored step of a tenth-unit request: collapsed. Eight steps stay a sound ear.
    assert folds == [True, False]
    seed[1] = (1., 1. - storage_step(1.))
    fixed, _ = _guard(xy, [PENTAGON], seed, {})
    assert 1. - fixed[1][1] > storage_step(1.)


def test_face_order_does_not_select_a_different_common_target():
    faces = [PENTAGON, (2, 5, 6, 7, 3)]
    xy = XY + [(3., -.1), (4., 0.), (4., 1.)]
    seed = SEED + [(3., .15), *xy[6:]]
    roles = {4: "RELIEF_END", 7: "RELIEF_END"}
    assert _guard(xy, faces, seed, roles) == _guard(xy, faces[::-1], seed, roles)


def test_degenerate_bridge_protected_but_subdivided_ear_has_another_triangulation():
    xyz = [(u, v, 0.) for u, v in [*XY, (3., 0.), (4., 0.)]]
    xyz[1] = (1., 0., 0.)
    tris = ALT + [(2, 5, 6)]
    faces = [PENTAGON, (2, 5, 6)]
    _, protected, _ = contour_checks(xyz, tris, faces, lambda _: ACTUAL)
    assert protected == {2, 5, 6}
    _, protected, _ = contour_checks(xyz, tris, faces, lambda _: ALT)
    assert protected == {0, 1, 2, 5, 6}


def test_large_ring_is_counted_without_unbounded_tessellation():
    face = tuple(range(257))
    xyz = [(float(i), float(i*i), 0.) for i in face]
    assert contour_checks(xyz, [(0, i, i+1) for i in face[1:-1]], [face], None) == ([], set(), 1)


def test_persistent_zero_area_bridge_inside_one_face_keeps_all_three_contacts():
    xy = [(0., 0.), (.5, -1.), (1., 0.), (1.5, -1.), (2., 0.), (1., 1.)]
    tris = [(0, 2, 4), (0, 1, 2), (2, 3, 4), (0, 4, 5)]
    _, protected, _ = contour_checks([(*p, 0.) for p in xy], tris, [tuple(range(6))], lambda _: tris)
    assert protected == {0, 2, 4}


def _chart(xy, initial, locked, *, quad=False):
    xyz = [(*p, 0.) for p in xy]
    faces, cells = {"f0": PENTAGON}, {"f0": ACTUAL}
    if quad:
        faces["f1"] = (2, 5, 6, 3)
        cells["f1"] = [(0, 1, 2), (2, 3, 0)]
    seed = {f: tuple(stored_uv(initial[i]) for i in ring) for f, ring in faces.items()}
    pins = tuple(Record(island_id="i", patch_id="p", vertex_id=i, pinned=True, source="RELIEF_END")
                 for i in locked)
    snapshot = Record(island_id="i", frame="UNFOLDED", runs=(), rows_a=(), rows_b=(),
                      station_axis="V", ladder_ties=())
    result = Record(assembly=Record(island_by_patch_id={"p": "i"}), patch_by_source_face=dict.fromkeys(faces, "p"),
                    vertices=pins, constraints=(snapshot,),
                    vertex_by_face_corner={(f, f"v{i}"): i for f, vs in faces.items() for i in vs})
    return result, faces, xyz, cells, seed


def test_repaired_actual_winding_reaches_the_common_ear_check(monkeypatch):
    # The slide repairs an actual inverted triangle. A different ear of the
    # same face still needs the local contour projection before materialisation.
    initial = [XY[0], (1., .72), *XY[2:]]
    args = _chart(XY, initial, [0, 3, 4])
    points = [(*p, 0.) for p in XY]
    assert not score_chart(points, ACTUAL, initial).valid
    assert score_chart(points, ACTUAL, SEED).valid and not score_chart(points, ALT, SEED).valid
    monkeypatch.setattr(fill, "_trial", lambda *args: (list(map(stored_uv, SEED)), "RELIEF_SLIDING"))
    output, _, notes = fill.refine_quilts(*args, None, cyclic=lambda _: ALT)
    assert "LOCAL_CONTOUR" in notes["i"] and "RELIEF_SLIDING" in notes["i"]
    assert all(score_chart(points, cells, output["f0"]).valid for cells in (ACTUAL, ALT))


def test_known_alternative_fold_with_fixed_ends_cannot_silently_ship():
    args = _chart(XY, SEED, PENTAGON)
    seed = args[-1].copy()
    with pytest.raises(ValueError, match="CONTOUR_FOLD i CONTOUR_UNRESOLVED"):
        fill.refine_quilts(*args, None, cyclic=lambda _: ALT)
    assert args[-1] == seed


def test_adjacent_quad_is_rechecked_on_both_diagonals_after_correction(monkeypatch):
    extra = [(2.08, 0.), (2.2, 1.)]
    args = _chart(XY + extra, SEED + extra, [5, 6], quad=True)
    monkeypatch.setattr(fill, "_trial", lambda *args: (None, "UNCHANGED"))
    with pytest.raises(ValueError, match="CONTOUR_QUAD_QUALITY i"):
        fill.refine_quilts(*args, None, cyclic=lambda _: ALT)


def test_fixed_quad_fallback_still_needs_both_diagonals():
    xy = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)]
    result, faces, xyz, cells, seed = _chart(XY, SEED, range(4))
    xyz = [(*p, 0.) for p in xy]
    faces["f0"] = (0, 1, 2, 3)
    cells["f0"] = [(0, 1, 2), (2, 3, 0)]
    seed["f0"] = tuple(map(stored_uv, [*xy[:2], (.3, .3), xy[3]]))
    with pytest.raises(ValueError, match="CONTOUR_QUAD_QUALITY i"):
        fill.refine_quilts(result, faces, xyz, cells, seed, None, cyclic=lambda _: ())


def test_a_one_sided_level_cannot_split_an_existing_stitch():
    faces = {"f0": (0, 1, 2), "f1": (0, 2, 3)}
    xyz = [(0., 0., 0.), (1., 0., 0.), (1., 1., 0.), (0., 1., 0.)]
    uv = {f: tuple(xyz[v][:2] for v in vs) for f, vs in faces.items()}
    snapshot = Record(island_id="i", level_anchors=(LevelAnchor("p", 0, .0005),))
    result = Record(assembly=Record(island_by_patch_id={"p": "i", "q": "i"}),
                    patch_by_source_face={"f0": "p", "f1": "q"}, vertices=(), constraints=(snapshot,),
                    vertex_by_face_corner={(f, f"v{v}"): v for f, vs in faces.items() for v in vs})
    with pytest.raises(ValueError, match="RELIEF_LEVEL_CUT_CHANGED"):
        fill.refine_quilts(result, faces, xyz, {f: [(0, 1, 2)] for f in faces}, uv, None)

def test_one_projection_prioritizes_winding_over_restoring_an_ear_area(monkeypatch):
    # A tip must stay between y=0 and .04. The second ear has a larger
    # source area but a shallower fold and a second free site (3).
    seed = [(0., 0.), (1., 0.), (.5, -.2), (.49, -.1), (1.49, -.1), (1., .04), (0., .04)]
    source = [(*p, 0.) for p in seed]
    source[2], source[3], source[4] = (.5, .01, 0.), (.49, -.2, 0.), (1.49, -.2, 0.)
    cells = {(0, 1, 2): .01, (3, 4, 2): .21, (5, 6, 2): .03}
    start = dict(enumerate(map(stored_uv, seed)))
    monkeypatch.setattr(relief_fill, "_MAX_ROUNDS", 1)
    fixed = relief_fill._positive(source, start, {}, {0, 1, 4, 5, 6}, cells, {})
    assert fixed and 0 < fixed[2][1] < .04
    assert all(fixed[i] == start[i] for i in start if i != 2)
