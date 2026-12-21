"""
Layer: tests

Rules:
- The outcome of the UV quality check of one mesh does not depend on where
  the mesh stands: the check pair's pentagon at the origin, at (100, 100, 0)
  and in copies x0.01 and x100, all coordinates stored as float32.
- A UV ear flattened by Blender may come exactly flat or one float32 step off
  flat; the outcome is the same either way.
"""

from struct import Struct

import pytest

from scaffold_core.layer_2_geometry.measures import float32_half_widths
from scaffold_core.layer_5_runtime.uv_quality import measure_uv_quality, storage_step, stored_uv

_F32 = Struct("fff")
# The ear height is counted in float32 steps of x at (100, 100, 0), the
# coarsest relative step of the places below: 104 is stored in steps of 2 ** -17.
STEP = 2. ** -17
PLACES = {"origin": ((0., 0., 0.), 1.), "100": ((100., 100., 0.), 1.),
          "x0.01": ((0., 0., 0.), .01), "x100": ((0., 0., 0.), 100.)}
# Between the smallest and the largest relative step of the places the 3D ear
# itself is place-dependent (at (100, 100, 0) 0.2 step rounds onto the side).
BAND = (.2, 1.)
HEIGHTS = (0., *BAND, 3., 243., 2000.)
# Source loop order; the node N bulges out of the almost straight side P1-P2.
LOOP = ((0., 0., 0.), (4., 0., 0.), None, (4., 3., 0.), (0., 3., 0.))
# A fixed fan from P1 cuts off the ear (P1, N, P2) first.
TRIANGLES = (("ear", (1, 2, 3)), ("middle", (1, 3, 4)), ("base", (1, 4, 0)))
EAR = 2


def stored_xyz(point):
    return _F32.unpack(_F32.pack(*point))


def pentagon(height, place, flatten):
    """Readback rows of the pentagon as Blender stores and unwraps it.

    flatten: "flat" puts the UV of N exactly on the side, "step" one float32
    step of its u outside, as Blender's float32 unwrap leaves it.
    """
    (ox, oy, oz), scale = PLACES[place]
    loop = list(LOOP)
    loop[EAR] = (4. + height * STEP, 1.5, 0.)
    xyz = [stored_xyz((ox + x * scale, oy + y * scale, oz + z * scale)) for x, y, z in loop]
    # A planar unwrap keeps the mesh's own coordinates, so the UV carries the
    # place's offset and float32 step as Blender's does (u ~ 349 on the spike).
    uv = [stored_uv((x, y)) for x, y, _ in xyz]
    side = uv[1][0]
    uv[EAR] = stored_uv((side + (storage_step(side) if flatten == "step" else 0.), uv[EAR][1]))
    # A mild distortion of the base triangle gives the chart one definite peak.
    uv[0] = stored_uv((uv[0][0] + scale, uv[0][1]))
    return xyz, uv, [(0, name, tuple(xyz[i] for i in tri), tuple(uv[i] for i in tri), k, tri)
                     for k, (name, tri) in enumerate(TRIANGLES)]


def quality(height, place, flatten):
    return measure_uv_quality(pentagon(height, place, flatten)[2])[0]


def collapse_outcome(q):
    return q.source_degenerate, q.collapsed, q.unresolved, q.flipped, q.overlaps, q.invalid_faces


def stretch_outcome(q):
    report = q.stretch_report
    return q.worst_face, report.worst_loop_triangle, report.worst_loops, pytest.approx(q.stretch_max, rel=1e-5)


def outcomes(height, cases):
    """Outcomes per (place, flatten), with the guards that the test is not empty."""
    assert len(cases) > 1
    result = {}
    for place, flatten in cases:
        xyz, uv, _ = pentagon(height, place, flatten)
        # Lazy-answer guard: unrounded coordinates give zero half widths across the ear.
        assert all(float32_half_widths(xyz[i])[0] for i in TRIANGLES[0][1])
        assert all(stored_uv(p) == p for p in uv)
        result[place, flatten] = quality(height, place, flatten)
    return result


def assert_same(height, cases, *, collapse):
    found = outcomes(height, cases)
    first, *rest = found
    for case in rest:
        assert stretch_outcome(found[case]) == stretch_outcome(found[first]), (case, first)
        if collapse:
            assert collapse_outcome(found[case]) == collapse_outcome(found[first]), (case, first)


def test_the_pentagon_is_what_the_check_pair_names():
    heights = {}
    for place in PLACES:
        xyz = pentagon(2000., place, "flat")[0]
        scale = PLACES[place][1]
        heights[place] = (xyz[EAR][0] - xyz[1][0]) / scale / STEP
    assert heights["origin"] == heights["100"] == heights["x100"] == 2000.
    assert heights["x0.01"] == pytest.approx(2000., rel=1e-3)
    # At (100, 100, 0) a fifth of a step rounds onto the side: the 3D ear is gone.
    assert pentagon(.2, "100", "flat")[0][EAR][0] == pentagon(.2, "100", "flat")[0][1][0]
    assert pentagon(.2, "origin", "flat")[0][EAR][0] > pentagon(.2, "origin", "flat")[0][1][0]
    side = pentagon(3., "100", "step")[1]
    assert side[EAR][0] - side[1][0] == storage_step(side[1][0]) == STEP


@pytest.mark.parametrize("height", HEIGHTS)
def test_an_exactly_flat_ear_has_one_outcome_at_every_place(height):
    """Y still holds: an ear Blender left exactly flat is judged alike everywhere."""
    assert_same(height, [(place, "flat") for place in PLACES], collapse=height not in BAND)
    q = quality(height, "100", "flat")
    assert q.worst_face == "base" and q.stretch_max > 1.
    if height not in BAND:
        expected = (1, 0, 0, 0, 0, frozenset()) if not height else (0, 1, 0, 0, 0, frozenset({"ear"}))
        assert collapse_outcome(q) == expected


_REASON = ("not solved: the repair decides on the raw fill grid, the refusal on the final grid - STATE "
           "(gate mesh-place); meanwhile uv_quality._measure (_RELATIVE_EPS) calls a UV triangle collapsed only when "
           "|signed| <= 1e-12 * edge**2, far below the float32 step, so an ear one step off flat "
           "counts as sound and its stretch depends on the place")


def _ear_stored(height, places):
    """Does the 3D ear keep a height at any of the places, so that its UV decides?"""
    return any(xyz[EAR][0] != xyz[1][0] for xyz in (pentagon(height, place, "flat")[0] for place in places))


def _xfail_where_the_ear_is_stored(cases):
    return [pytest.param(*case, marks=pytest.mark.xfail(strict=True, reason=_REASON))
            if _ear_stored(case[0], PLACES if len(case) == 1 else case[1:]) else pytest.param(*case)
            for case in cases]


@pytest.mark.parametrize("height", _xfail_where_the_ear_is_stored([(h,) for h in HEIGHTS]))
def test_an_ear_one_step_off_flat_has_one_outcome_at_every_place(height):
    assert_same(height, [(place, "step") for place in PLACES], collapse=height not in BAND)


@pytest.mark.parametrize("height,place", _xfail_where_the_ear_is_stored(
    [(h, place) for h in HEIGHTS for place in PLACES]))
def test_an_ear_flat_or_one_step_off_flat_has_one_outcome(height, place):
    assert_same(height, [(place, "flat"), (place, "step")], collapse=True)
