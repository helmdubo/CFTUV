"""
Layer: tests

Rules:
- Exercise the constrained pass between Blender fill and chart placement.
- Retain cut topology, chart independence and the ordinary fill on refusal.
"""

from collections import Counter
from dataclasses import replace
from math import cos, pi, sin
from types import SimpleNamespace as Record

import pytest

from scaffold_core.layer_5_runtime import quilt_fill as fill
from scaffold_core.layer_5_runtime.self_seams import SelfSeamEdge
from scaffold_core.layer_5_runtime.uv_quality import measure_uv_quality, overlap_area, uv_sites


def _case():
    # The first three boundary stations lie on one row in the seed UV.
    # They actually make a triangle. The interior station must be released.
    points = ((0., 0., 0.), (1., -.2, 0.), (2., 0., 0.), (0., 1., 0.))
    faces = {"f0": (0, 1, 2, 3)}
    tri = {"f0": ((0, 1, 2), (2, 3, 0))}
    seed = {"f0": ((0., 0.), (1., 0.), (2., 0.), (0., 1.))}
    a, b, c = (Record(patch_id="p", vertex_id=str(i)) for i in range(3))
    run = Record(run_id="r", kind="SHARED_B", start=a, end=c, stations=(b,))
    snap = Record(island_id="i", frame="UNFOLDED", runs=(run,), rows_a=(), rows_b=())
    result = Record(assembly=Record(island_by_patch_id={"p": "i"}), patch_by_source_face={"f0": "p"}, vertices=(),
                    constraints=(snap,), vertex_by_face_corner={("f0", f"v{i}"): str(i) for i in range(4)})
    return result, faces, points, tri, seed


def test_sites_use_complete_edges_not_a_coordinate_bucket():
    faces = ((0, 1, 2), (2, 1, 3))
    coords = ((0., 0.), (1., 0.), (0., 1.), (0., 1.), (1., 0.), (1., 1.))
    assert uv_sites(faces, coords) == (0, 1, 2, 2, 1, 5)
    assert uv_sites(faces, (*coords[:4], (2., 0.), coords[-1])) == tuple(range(6))
    assert uv_sites((faces[0], (2, 4, 5)), coords) == tuple(range(6))
    with pytest.raises(ValueError, match="CORNER_COUNT"):
        uv_sites(faces, coords[:-1])


def test_release_only_the_automatic_interior_station_then_apply_layout():
    result, faces, xyz, tris, seed = _case()

    def place(data):
        return {"f0": tuple((u, v + 3.) for u, v in data["f0"])}, {"used": True}

    released = {}
    after, info, diagnostics = fill.refine_quilts(result, faces, xyz, tris, seed, place, released_runs=released)
    assert released == {"i": ("r",)}
    assert diagnostics == {"i": "SLIDING_RELEASED 1"}
    assert info["used"] and after["f0"][0][1] == after["f0"][2][1]
    assert 2.5 < after["f0"][1][1] < after["f0"][0][1]
    assert fill._score(xyz, tris["f0"], after["f0"]).valid
    assert seed["f0"][1] == (1., 0.)


def test_profiles_remain_owned_by_their_layout():
    result, faces, xyz, tris, seed = _case()
    result.constraints[0].frame = "STRIP"
    assert fill.refine_quilts(result, faces, xyz, tris, seed, None) == (seed, {}, {})


def test_failed_solve_uses_the_unmodified_fill(monkeypatch):
    monkeypatch.setattr(fill, "solve_conformal", lambda *a, **k: Record(reason="NO_CONVERGENCE"))
    args = _case()
    assert fill.refine_quilts(*args, None) == (args[-1], {}, {"i": "NO_CONVERGENCE"})


@pytest.mark.parametrize("mirrored", [False, True])
def test_the_fit_lays_every_station_of_a_rail_between_its_ends(mirrored):
    """The fill laid the middle station half an edge beyond the end of its rail: the fit puts it back. Over a mirrored
    fill the solve finds a chart without one bad triangle and with the station beyond the end: refused."""
    result, *_ = _case()
    xyz = ((0., 0., 0.), (1., 0., 0.), (2., 0., 0.), (2., 1., 0.), (0., 1., 0.))
    faces, tris = {"f0": tuple(range(5))}, {"f0": ((0, 1, 4), (1, 3, 4), (1, 2, 3))}
    result.vertex_by_face_corner = {("f0", f"v{i}"): str(i) for i in range(5)}
    flat = [(x, y) for x, y, _ in xyz]
    seed = {"f0": tuple((-u, v) for u, v in flat) if mirrored else (flat[0], (2.5, 0.), *flat[2:])}
    out, _, notes = fill.refine_quilts(result, faces, xyz, tris, seed, None)
    if mirrored:
        loose = fill.solve_conformal(xyz, tris["f0"], seed["f0"], equal_v=[(0, 1, 2)], density=1.).uv
        assert fill._score(xyz, tris["f0"], loose).valid and loose[2][0] < loose[0][0] < loose[1][0]
        assert out == seed and notes == {"i": "ORDER_CHANGED"}
    else:
        assert out["f0"][0][0] < out["f0"][1][0] < out["f0"][2][0] and notes == {"i": "SLIDING"}


def test_nonmanifold_sites_not_refined():
    result, faces, xyz, tris, seed = _case()
    for f in ("f1", "f2"):
        faces[f] = (1, 0, 3)
        result.patch_by_source_face[f] = "p"
    assert fill.refine_quilts(result, faces, xyz, tris, seed, None) == (seed, {}, {"i": "NONMANIFOLD"})


def test_invalid_layout_never_writes_the_attempt():
    args = _case()

    def layout(data):
        if data != args[-1]:
            raise ValueError("HEIGHT_CUT_COLLISION")
        return data, {"baseline": True}

    restored, info, diagnostics = fill.refine_quilts(*args, layout)
    assert restored == args[-1] and info["baseline"]
    assert diagnostics == {"i": "LAYOUT_REFUSED HEIGHT_CUT_COLLISION"}


def _stretched():
    result, faces, _, tris, seed = _case()
    result.constraints[0].runs = ()
    result.vertices = tuple(Record(island_id="i", pinned=True, patch_id="p", vertex_id=str(i))
                            for i in (0, 1, 3))
    points = ((0., 0., 0.), (1., 0., 0.), (1., 1., 0.), (0., 1., 0.))
    seed["f0"] = ((0., 0.), (1., 0.), (.0625, 1.), (0., 1.))
    return result, faces, points, tris, seed


def test_stretched_fill_moves_only_free_occurrences():
    result, faces, xyz, tris, seed = _stretched()
    out, _, report = fill.refine_quilts(result, faces, xyz, tris, seed, None)
    assert report == {"i": "LOCAL_FREE"}
    assert all(out["f0"][i] == seed["f0"][i] for i in (0, 1, 3))
    after = fill._score(xyz, tris["f0"], out["f0"])
    assert after.valid and not after.exceeds_guide_budget
    assert fill._score(xyz, tris["f0"], seed["f0"]).worst_face == 1


def test_stretched_fill_protects_pins_guides_and_ambiguous_sites():
    result, faces, xyz, tris, seed = _stretched()

    def layout(data):
        return data, {}

    layout.axis_edges = (("f0", 2, 3),)
    assert fill.refine_quilts(result, faces, xyz, tris, seed, layout) == (seed, {}, {})
    result.vertices += (Record(island_id="i", pinned=True, patch_id="p", vertex_id="2"),)
    assert fill.refine_quilts(result, faces, xyz, tris, seed, None) == (seed, {}, {})
    result.vertex_by_face_corner.clear()
    assert fill.refine_quilts(result, faces, xyz, tris, seed, None) == (seed, {}, {})


@pytest.mark.parametrize("role", ["AXIS_A", "OBLIQUE"])
def test_a_run_that_leaves_its_axis_releases_its_flat_station_too(role):
    """The solve divides the straight way between the ends of the run; its middle vertex stands .02 beside it. The seed
    is sound, so only the released station asks for the fill. A bridge of no axis is measured, not divided."""
    result, faces, _, tri, _ = _case()
    points = ((0., 0., 0.), (1., -.02, 0.), (2., .001, 0.), (0., 1., 0.))
    seed = {"f0": ((0., 0.), (1., .0005 - 1.e-5), (2., .001), (0., 1.))}
    run, = result.constraints[0].runs
    run.kind, run.axis_role = "BRIDGE", role
    side = Record(run_id="s", kind="SHARED_A", start=run.start, end=Record(patch_id="p", vertex_id="3"), stations=())
    result.constraints[0].runs += (side,)
    before = fill._score(points, tri["f0"], seed["f0"])
    assert before.valid and before.stretch_max > 100.
    out, _, report = fill.refine_quilts(result, faces, points, tri, seed, None)
    if role == "OBLIQUE":
        assert out == seed and not report
    else:
        assert report == {"i": "SLIDING_RELEASED 1"}
        assert fill._score(points, tri["f0"], out["f0"]).stretch_max < 1.1


def test_local_stretch_win_must_survive_layout():
    *args, seed = _stretched()
    assert fill.refine_quilts(*args, seed, lambda data: (seed, {})) == (
        seed, {}, {"i": "STORED_QUALITY"})


def _station_chart():
    result, faces, _, tri, seed = _case()
    # One thin ear of an n-gon. Intermediate stations have lost precision
    # along a rail that was far from the origin when written to Blender.
    step = 2.**-23
    points = ((0., 1., 0.), (1., 1. - step/2, 0.), (2., 1., 0.), (3., 2., 0.))
    seed["f0"] = ((0., 1.), (1. + 2.**-12, 1. - step/2), (2., 1.), (3., 2.))
    run, = result.constraints[0].runs
    run.stations[0].fraction = .5
    run.stations[0].bridge_offset = None
    run.issues = ()
    result.vertices = tuple(Record(island_id="i", pinned=True, patch_id="p", vertex_id=str(i),
                                   source="STATION" if i == 1 else "RUN_END") for i in range(4))
    return result, faces, points, tri, seed


def test_precision_uses_the_final_storage_grid_and_keeps_the_tip_height():
    result, faces, points, tri, seed = _station_chart()
    def layout(data):
        return {"f0": tuple((-y, x + 8.) for x, y in data["f0"])}, {}
    out, _, report = fill.refine_quilts(result, faces, points, tri, seed, layout)
    expected = list(layout(seed)[0]["f0"])
    expected[1] = (expected[1][0], 9.)
    assert out["f0"] == tuple(expected)
    assert report["i"].startswith("LOCAL_PRECISION")
    assert fill._score(points, tri["f0"], out["f0"]).valid


@pytest.mark.parametrize("stop", ["authored", "guide", "real_slope", "far_slope", "offset", "shared"])
def test_precision_preserves_independent_constraints_and_measured_slope(stop):
    result, faces, points, tri, seed = _station_chart()
    def layout(data):
        return data, {}
    if stop == "authored":
        result.vertices[1].source = "RUN_END"
    elif stop == "guide":
        layout.axis_edges = (("f0", 0, 1),)
    elif stop == "offset":
        result.constraints[0].runs[0].stations[0].bridge_offset = (1., .1)
    elif stop == "shared":
        result.constraints[0].runs *= 2
    else:
        points = points[:1] + ((1., fill._stored((.999, 0.))[0], 0.),) + points[2:]
        if stop == "far_slope":
            points = tuple((x, y, 100000.) for x, y, z in points)
    out, _, report = fill.refine_quilts(result, faces, points, tri, seed, layout)
    assert out == seed and "LOCAL_PRECISION" not in report.get("i", "")


def test_precision_only_does_not_authorize_moving_an_endpoint_on_a_coarser_grid():
    args = _station_chart()

    def layout(data):
        return {"f0": tuple(fill._stored((x, y+8.)) for x, y in data["f0"])}, {}

    out, _, report = fill.refine_quilts(*args, layout)
    assert out == layout(args[-1])[0]
    assert report == {"i": "STORED_QUALITY"}


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("guard", ["free", "guide", "oblique", "unresolved"])
def test_independent_thin_ears_share_a_support_without_moving_the_guides(reverse, guard):
    height = 2.**-24
    xyz = ((0., 1., 0.), (1., 1.-height, 0.), (2., 1., 0.), (2., 2., 0.),
           (3., 1.-height, 0.), (4., 1., 0.))
    uv = [(x, y) for x, y, _ in xyz]
    uv[1] = 1. + 2.**-10, 1. - height
    uv[4] = 3. - 2.**-11, 1. - height
    tris = [(0, 1, 2), (2, 4, 5), (0, 2, 3), (2, 5, 3)]
    if reverse:
        tris.reverse()
    snapshot = Record(runs=(), rows_a=(), rows_b=())
    sites = {("p", i): i for i in range(6)}
    pins = [Record(patch_id="p", vertex_id=i) for i in (0, 2, 3, 5)]
    before = fill._score(xyz, tris, uv)
    if guard in ("oblique", "unresolved"):
        snapshot.runs = (Record(kind="OBLIQUE", start=Record(patch_id="p", vertex_id=4),
                                end=Record(patch_id="p", vertex_id=5),
                                stations=(None,) if guard == "unresolved" else ()),)
    target = fill._precision_target(xyz, tris, before, snapshot, sites, pins, [(4, 5)] if guard == "guide" else [])
    if guard == "unresolved":
        assert target is None
        return
    out, after = fill._restore_precision(xyz, tris, uv, target, before)
    assert after.valid and after.stretch_max < before.stretch_max
    assert {i for i in range(6) if out[i] != uv[i]} == ({1, 4} if guard == "free" else {1})
    assert out[1][0] == 1.
    if guard == "free":
        assert out[4][0] == 3. and after.stretch_max <= 2.


def test_precision_never_repositions_a_station_on_a_slit():
    result, _, points, tri, seed = _station_chart()
    result.self_seam_edges = (SelfSeamEdge("slit", "e", "p", ("v1", "v0"), ("f0", None), slit=True),)
    out, _, report = fill.refine_quilts(result, {"f0": (0, 1, 2, 3)}, points, tri, seed, None)
    assert out == seed and "LOCAL_PRECISION" not in report.get("i", "")


def test_tied_precision_peaks_never_choose_a_rail_by_face_order():
    h = 2.**-24
    xyz = ((0., 1., 0.), (1., 1.-h, 0.), (2., 1., 0.), (2., 2., 0.),
           (3., 1.-h, 0.), (4., 1., 0.))
    uv = [(x + (2.**-10 if i in (1, 4) else 0.), y) for i, (x, y, _) in enumerate(xyz)]
    tris = [(0, 1, 2), (2, 4, 5), (0, 2, 3), (2, 5, 3)]
    pins = [Record(patch_id="p", vertex_id=i) for i in (0, 2, 3, 4)]
    snapshot = Record(runs=(), rows_a=(), rows_b=())
    for order in [tris, tris[::-1]]:
        before = fill._score(xyz, order, uv)
        target = fill._precision_target(xyz, order, before, snapshot, {("p", i): i for i in range(6)}, pins, [(3, 4)])
        out, after = fill._restore_precision(xyz, order, uv, target, before)
        assert after.stretch_max <= 2.
        assert {i for i in range(6) if out[i] != uv[i]} == {1, 5}


def test_unrepresentable_precision_candidate_cannot_poison_the_other_support():
    xyz = ((0., 1., 0.), (1./256., 1.-2.**-24, 0.), (1., 1., 0.))
    tris = [(0, 1, 2)]
    uv = list(map(fill._stored, [(0., 0.), (1.e37, 0.), (1.e37, 1.e36)]))
    baseline = fill._score(xyz, tris, uv)
    out, after = fill._restore_precision(xyz, tris, uv, ((), {0}), baseline)
    assert after.valid and after.stretch_max < baseline.stretch_max and out[2] == uv[2]


def test_precision_keeps_a_station_touching_a_degenerate_source_triangle():
    result, faces, points, _, seed = _station_chart()
    h = 2.**-24
    xyz = points[:3] + ((2., 1.-2*h, 0.),)
    uv = {"f0": seed["f0"][:3] + ((2.+2.**-12, 1.-2*h),)}
    triangles = {"f0": ((0, 1, 2), (1, 0, 3))}
    out, _, _ = fill.refine_quilts(result, faces, xyz, triangles, uv, None)
    assert out == uv


def test_precision_checks_each_free_site_at_most_once(monkeypatch):
    n = 16
    xyz = [(0., 1., 0.)] + [(1., 1.+k*2.**-23, 0.) for k in range(n+1)]
    uv = [(0., 1.)] + [(1., 1.+3*k*2.**-23) for k in range(n+1)]
    tris = [(0, k, k+1) for k in range(1, n+1)]
    visited = []
    develop = fill._develop_tip

    def counted(*args, **kwargs):
        visited.append(kwargs["movable"])
        develop(*args, **kwargs)

    monkeypatch.setattr(fill, "_develop_tip", counted)
    fill._precision_fans(xyz, tris, uv, {n+1}, fill._score(xyz, tris, uv))
    assert len(visited) == len(set(visited)) == n+1


def _slit(height=.4):
    result, _, _, _, _ = _case()
    result.constraints[0].runs = ()
    result.self_seam_edges = (SelfSeamEdge("slit", "e", "p", ("v1", "v0"), ("f3", "f0"), slit=True),)
    xyz = [(0, 0, 0), (1, 0, height), (0, 1, -height), (-1, 0, height), (0, -1, -height)]
    faces = {f"f{i}": (0, i+1, (i+1) % 4 + 1) for i in range(4)}
    result.patch_by_source_face = dict.fromkeys(faces, "p")
    result.vertex_by_face_corner = {(f, f"v{i}"): f if i == 1 else str(i) for f, vs in faces.items() for i in vs}
    tri = dict.fromkeys(faces, ((0, 1, 2),))
    ring = [(1., 0.), (0., 1.), (-1., 0.), (0., -1.), (.6, .1)]
    uv = {f: ((0., 0.), ring[i], ring[i+1]) for i, f in enumerate(faces)}
    return result, faces, xyz, tri, uv


def test_saddle_slit_retains_two_occurrences_and_an_unmoved_tip():
    result, faces, xyz, tri, seed = _slit()
    out, _, report = fill.refine_quilts(result, faces, xyz, tri, seed, None)
    assert report["i"].startswith("LOCAL_SLIT_BANKS")
    assert out["f0"][1] != out["f3"][2]
    assert all(v[0] == (0., 0.) for v in out.values())
    def quality(data):
        return measure_uv_quality((0, f, [xyz[i] for i in vs], data[f]) for f, vs in faces.items())[0]
    assert quality(seed).overlaps and quality(out).valid
    assert quality(out).stretch_max <= quality(seed).stretch_max


@pytest.mark.parametrize("scale", [.125, 1., 256.])
def test_partial_slit_step_can_reduce_area_without_removing_the_pair(scale):
    result, faces, xyz, tri, seed = _slit(.3)
    seed["f3"] = (*seed["f3"][:2], (1., .1))
    seed = {f: tuple((x*scale, y*scale) for x, y in row) for f, row in seed.items()}
    out, _, report = fill.refine_quilts(result, faces, xyz, tri, seed, None)
    assert report["i"].startswith("LOCAL_SLIT_BANKS")
    tris = [(0, i+1, i+2) for i in range(4)]

    def quality(data):
        uv = [(0., 0.)] + [data[f][1] for f in faces] + [data["f3"][2]]
        q = fill._score(xyz + [xyz[1]], tris, uv)
        assert q.overlaps == 1 and not (q.flipped or q.collapsed)
        return q, overlap_area(tris, uv, q.overlap_pairs)

    before, old_area = quality(seed)
    after, new_area = quality(out)
    assert after.overlap_pairs == before.overlap_pairs
    assert after.stretch_max <= before.stretch_max
    assert 0 < new_area < old_area
    assert all(out[f][0] == seed[f][0] for f in faces)
    assert out["f0"][1] != out["f3"][2]


def test_slit_refuses_a_goal_outside_the_storage_grid():
    result, faces, xyz, tri, _ = _slit()
    rim = [(3e38, -2e38), (0, 3e38), (-3e38, 0), (0, -3e38), (3e38, 2e38)]
    seed = {f: ((0., 0.), fill._stored(rim[i]), fill._stored(rim[i+1])) for i, f in enumerate(faces)}
    out, _, report = fill.refine_quilts(result, faces, xyz, tri, seed, None)
    assert out == seed and "SLIT_FLOAT32_OVERFLOW" in report["i"]


@pytest.mark.parametrize("guard", ["pin", "guide", "planar", "two_walks", "other_side", "unresolved"])
def test_a_slit_cannot_override_its_support(guard):
    result, faces, xyz, tri, seed = _slit(0 if guard == "planar" else .4)
    def layout(data):
        return data, {}
    if guard == "pin":
        result.vertices = (Record(island_id="i", patch_id="p", vertex_id="f3", pinned=True),)
    if guard == "guide":
        layout.axis_edges = (("f0", 0, 1),)
    if guard == "two_walks":
        result.self_seam_edges = (SelfSeamEdge("tube", "e", "p", ("v1", "v0"), ("f3", "f0")),)
    if guard == "other_side":
        seed["f3"] = (*seed["f3"][:2], (.6, -.1))
    if guard == "unresolved":
        result.constraints[0].runs = (Record(kind="SHARED_B", run_id="r", stations=(None,),
                                            start=Record(patch_id="p", vertex_id="0"),
                                            end=Record(patch_id="p", vertex_id="f0")),)
    out, _, report = fill.refine_quilts(result, faces, xyz, tri, seed, layout)
    assert out == seed and "SLIT_BANKS" not in report.get("i", "")


def test_actual_cut_is_preserved_after_layout():
    result, faces, xyz, tris, seed = _case()
    faces["f1"] = (2, 1, 3)
    result.assembly.island_by_patch_id["q"] = "j"
    result.patch_by_source_face["f1"] = "q"
    seed["f1"] = ((5., 0.), (4., 0.), (4., 1.))

    def layout(data):
        if data == seed:
            return data, {}
        return dict(data, f1=(data["f0"][2], data["f0"][1], (4., 1.))), {}

    assert fill.refine_quilts(result, faces, xyz, tris, seed, layout) == (seed, {}, {"i": "CUT_CHANGED"})


@pytest.mark.parametrize("outcome", ["STORED_QUALITY", "CUT_CHANGED", "LAYOUT_REFUSED bad"])
def test_local_refusal_keeps_independent_chart(outcome):
    result, faces, xyz, tris, seed = _case()
    result.assembly.island_by_patch_id.update(q="j", other="k")
    result.patch_by_source_face.update(f1="q", f2="other")
    faces.update(f1=(4, 5, 6, 7), f2=(2, 1, 3))
    seed.update(f1=seed["f0"], f2=((5., 0.), (4., 0.), (4., 1.)))
    tris["f1"] = tris["f0"]
    result.vertex_by_face_corner.update({("f1", f"v{i+4}"): str(i) for i in range(4)})
    a, b, c = (Record(patch_id="q", vertex_id=str(i)) for i in range(3))
    run = Record(run_id="s", kind="SHARED_B", start=a, end=c, stations=(b,))
    result.constraints += (Record(island_id="j", frame="UNFOLDED", runs=(run,),
                                  rows_a=(), rows_b=()),)

    def layout(data):
        if data["f0"] != seed["f0"]:
            if outcome.startswith("LAYOUT"):
                raise ValueError("bad")
            if outcome == "CUT_CHANGED":
                return dict(data, f2=(data["f0"][2], data["f0"][1], (4., 1.))), {}
            return dict(data, f0=seed["f0"]), {}
        return data, {"kept": data["f1"] != seed["f1"]}

    out, info, reasons = fill.refine_quilts(result, faces, xyz * 2, tris, seed, layout)
    assert info == {"kept": True}
    assert out["f0"] == seed["f0"] and out["f2"] == seed["f2"]
    assert fill._score(xyz, tris["f1"], out["f1"]).valid
    assert reasons == {"i": outcome, "j": "SLIDING_RELEASED 1"}


def _beside_a_degenerate_triangle():
    result, faces, xyz, tris, seed = _case()
    result.vertices = (Record(island_id="i", pinned=True),)
    xyz += ((0., 0.5, 0.),)
    faces["f1"], tris["f1"] = (0, 3, 4), ((0, 1, 2),)
    result.patch_by_source_face["f1"] = "p"
    seed["f1"] = ((0., 0.), (0., 1.), (0., .5))
    return result, faces, xyz, tris, seed


@pytest.mark.parametrize("rotate", [False, True])
def test_recover_valid_stations_next_to_a_degenerate_source_triangle(rotate):
    result, faces, xyz, tris, seed = _beside_a_degenerate_triangle()

    def layout(data):
        return {f: tuple((x - y, x + y) for x, y in row) for f, row in data.items()}, {}

    released = {}
    out, _, reasons = fill.refine_quilts(result, faces, xyz, tris, seed, layout if rotate else None,
                                         released_runs=released)
    assert released == {"i": ("r",)}
    assert reasons == {"i": "LOCAL_ORIENTATION SOURCE_DEGENERATE"}
    assert out["f1"] == (layout(seed)[0] if rotate else seed)["f1"]
    assert fill._score(xyz, tris["f0"], out["f0"]).valid


@pytest.mark.parametrize("climbs", [False, True])
def test_a_repair_may_not_move_a_station_of_the_relief(climbs):
    """The repair sets the flat middle station .2 beside its rail. A level rail loses its height by that, a rail that
    climbs keeps every height."""
    result, _, xyz, _, seed = _case()
    faces = {"f0": (0, 1, 2), "f1": (2, 3, 0)}
    uv = [(-v, u) for u, v in seed["f0"]] if climbs else seed["f0"]
    seed = {f: tuple(uv[i] for i in ring) for f, ring in faces.items()}
    result.patch_by_source_face["f1"] = "p"
    result.vertex_by_face_corner = {(f, f"v{i}"): str(i) for f, ring in faces.items() for i in ring}
    result.constraints[0].runs, result.constraints[0].station_axis = (), (0., 1., 0.)
    result.vertices = tuple(Record(island_id="i", pinned=True, patch_id="p", vertex_id=str(i), source="RELIEF_LEVEL")
                            for i in range(4))
    out, _, notes = fill.refine_quilts(result, faces, xyz, dict.fromkeys(faces, ((0, 1, 2),)), seed, None)
    if climbs:
        assert notes == {"i": "LOCAL_ORIENTATION RELIEF_STATIONS COLLAPSED_UV"}
        assert out == {"f0": ((0., 0.), fill._stored((.2, 1.)), (0., 2.)), "f1": seed["f1"]}
    else:
        assert out == seed and notes == {"i": "RELIEF_STATION_MOVED"}


def _side_by_side(cases):
    """The charts as the quilts of one mesh, named as given, each on a level of its own."""
    joint = Record(assembly=Record(island_by_patch_id={}), patch_by_source_face={}, vertices=(), constraints=(),
                   vertex_by_face_corner={}, self_seam_edges=())
    faces, xyz, tris, seed = {}, (), {}, {}
    for level, (name, (result, rings, points, cells, uv)) in enumerate(cases.items()):
        n = len(xyz)
        xyz += tuple((x, y, z + level) for x, y, z in points)
        joint.assembly.island_by_patch_id[name] = name
        for f, ring in rings.items():
            joint.patch_by_source_face[name, f] = name
            faces[name, f], tris[name, f], seed[name, f] = tuple(n + i for i in ring), cells[f], uv[f]
            for i in ring:
                joint.vertex_by_face_corner[(name, f), f"v{n + i}"] = result.vertex_by_face_corner.get((f, f"v{i}"))
        snap, = result.constraints
        for record in (snap, *result.vertices, *(p for r in snap.runs for p in (r.start, *r.stations, r.end))):
            record.island_id = record.patch_id = name
        joint.constraints += result.constraints
        joint.vertices += result.vertices
        joint.self_seam_edges += tuple(
            replace(e, patch_id=name, vertices=tuple(f"v{n + int(v[1:])}" for v in e.vertices),
                    faces=tuple((name, f) for f in e.faces)) for e in getattr(result, "self_seam_edges", ()))
    return joint, faces, xyz, tris, seed


def _slit_with_a_flat_station():
    """The saddle with a slit, and in the same quilt the quad of _case nine units along U."""
    (result, faces, xyz, tris, seed), (quad, _, points, tri, uv) = _slit(), _case()
    n = len(xyz)
    faces["quad"], tris["quad"] = tuple(range(n, n + 4)), tri["f0"]
    seed["quad"] = tuple((u + 9., v) for u, v in uv["f0"])
    result.patch_by_source_face["quad"] = "p"
    run, = result.constraints[0].runs = quad.constraints[0].runs
    for i, point in enumerate((run.start, *run.stations, run.end)):
        point.vertex_id = result.vertex_by_face_corner["quad", f"v{n + i}"] = f"q{i}"
    return result, faces, xyz + [(x + 9., y, z) for x, y, z in points], tris, seed


def test_a_refused_quilt_has_only_the_moved_ones_judged_again(monkeypatch):
    """The first pass refuses a quilt. The second stores two others anew: the late one flat, so it is refused in its
    turn, and the turned one a quarter turn round. The third moves nothing. Each map a quilt gets is judged once."""
    cases = {"refused": _case(), "slit": _slit_with_a_flat_station(), "late": _case(),
             "ear": _beside_a_degenerate_triangle(), "turned": _beside_a_degenerate_triangle(),
             "station": _station_chart()}
    joint, faces, xyz, tris, seed = _side_by_side(cases)
    flat, sound = seed["late", "f0"], ((0., 0.), (1., -.2), (2., 0.), (0., 1.))
    passes = []

    def layout(data):
        if data == seed:
            return data, {}
        stored = dict(seed)
        stored["slit", "quad"] = tuple((u + 9., v) for u, v in sound)
        if data["refused", "f0"] != flat:
            stored["late", "f0"] = sound
        else:
            stored.update({f: tuple((-v, u) for u, v in seed[f]) for f in faces if f[0] == "turned"})
        passes.append({f: tuple((u + 1., v) for u, v in row) for f, row in stored.items()})
        return passes[-1], {"pass": len(passes)}

    asked = Counter()
    for name in ("_score", "_best_orientation", "_restore_precision"):
        def watched(points, tris, uv, *rest, inner=getattr(fill, name)):
            asked[points[0][2], tuple(uv)] += 1
            return inner(points, tris, uv, *rest)
        monkeypatch.setattr(fill, name, watched)

    released = {}
    out, info, reasons = fill.refine_quilts(joint, faces, xyz, tris, seed, layout, released_runs=released)
    assert info == {"pass": 3}
    judged = {}
    for level, quilt in enumerate(cases):
        maps = [tuple(dict.fromkeys(p for f in faces if f[0] == quilt for p in stored[f])) for stored in passes]
        judged[quilt] = [asked[level, uv] for uv in dict.fromkeys(maps)]
    assert judged == {"refused": [1], "slit": [1], "late": [1, 1], "ear": [1], "turned": [1, 1], "station": [1]}
    assert reasons == {"refused": "STORED_QUALITY", "late": "STORED_QUALITY",
                       "slit": "LOCAL_SLIT_BANKS SLIDING_RELEASED 1", "station": "LOCAL_PRECISION BASE_FILL",
                       "ear": "LOCAL_ORIENTATION SOURCE_DEGENERATE", "turned": "LOCAL_ORIENTATION SOURCE_DEGENERATE"}
    assert released == {"slit": ("r",), "ear": ("r",), "turned": ("r",)}
    # The banks of the slit meet halfway. The tip of an ear stands .2 beside its rail, turned with its quilt.
    banks = out["slit", "f0"][1], out["slit", "f3"][2]
    assert banks[0] != banks[1] and all(p == pytest.approx((1.8025721, .0501608), abs=2.e-7) for p in banks)
    across, down = fill._stored((1.2, -.2))
    assert out == passes[-1] | {
        ("slit", "f0"): ((1., 0.), banks[0], (1., 1.)), ("slit", "f3"): ((1., 0.), (1., -1.), banks[1]),
        ("ear", "f0"): ((1., 0.), (2., down), (3., 0.), (1., 1.)),
        ("turned", "f0"): ((1., 0.), (across, 1.), (1., 2.), (0., 0.)),
        ("station", "f0"): ((1., 1.), (2., 1. - 2.**-24), (3., 1.), (4., 2.))}


def test_local_orientation_remeasures_stored_heights_in_the_same_datum():
    from scaffold_core.tests.test_height_layout import _mesh, _matrix
    from scaffold_core.pipeline.height_layout import make_height_layout

    result, faces, _, tri, seed = _case()
    xyz = ((0., 0., 0.), (1., -.2, 0.), (2., 0., 0.), (0., 0., 1.))
    result.constraints[0].runs = ()
    result.vertices = tuple(Record(pinned=True, island_id="i", patch_id="p", source_vertex_id=k) for k in (1, 3))
    layout = make_height_layout(_mesh(xyz, faces), result, mode="WORLD", matrix_world=_matrix(), wall_islands=("i",))
    out, report, _ = fill.refine_quilts(result, faces, xyz, tri, seed, layout)
    assert out["f0"][1][1] == pytest.approx(-.2)
    assert report["max_error"] == report["charts"]["i"]["max_error"] == pytest.approx(.2)
    assert report["charts"]["i"]["wall_scales"]["p"] == pytest.approx(1.2)
    assert any("HEIGHT_RESIDUAL i" in entry for entry in report["diagnostics"])


def test_positive_triangles_cannot_overrule_a_reversed_belt_anchor():
    from scaffold_core.tests.test_height_layout import _mesh, _matrix
    from scaffold_core.pipeline.height_layout import make_height_layout

    result, faces, _, tri, seed = _case()
    xyz = ((0., 0., 0.), (1., -.2, 0.), (2., 0., 0.), (0., 0., 1.), (0., 0., -.1))
    faces["f1"], tri["f1"] = (1, 0, 4), ((0, 1, 2),)
    seed["f1"] = ((1., 0.), (0., 0.), (0., -.1))
    result.constraints[0].runs = ()
    result.vertices = tuple(Record(pinned=True, island_id="i", patch_id="p", source_vertex_id=k) for k in range(5))
    result.patch_by_source_face["f1"] = "p"
    anchors = (("p", 3, 0), ("p", 3, 2), ("p", 1, 4), ("p", 0, 4))
    layout = make_height_layout(_mesh(xyz, faces), result, mode="WORLD", matrix_world=_matrix(), belt_anchors=anchors)
    assert layout(seed)[1]["aligned"] == 1
    with pytest.raises(ValueError, match="BELT_HEIGHT_CONFLICT"):
        fill.refine_quilts(result, faces, xyz, tri, seed, layout)


def test_development_must_retain_both_longitudinal_supports_of_a_slope():
    from dataclasses import replace
    from scaffold_core.tests.test_height_layout import _mesh, _matrix
    from scaffold_core.pipeline.height_layout import make_height_layout

    result, faces, _, tri, seed = _case()
    xyz = ((0., 0., 0.), (1., -.2, 0.), (2., 0., 0.), (0., 0., 1.), (2., -.4, 1.))
    faces["f1"], tri["f1"] = (3, 2, 4), ((0, 1, 2),)
    seed["f1"] = ((0., 1.), (2., 0.), (2., 1.))
    result.constraints[0].runs = ()
    result.vertices = (Record(pinned=True, island_id="i", patch_id="p", source_vertex_id=1),)
    result.patch_by_source_face["f1"] = "p"
    src = _mesh(xyz, faces)
    edges = {"f0": ("ab", "bc", "cd", "da"), "f1": ("cd", "ce", "ed")}
    src = replace(src, faces={k: replace(v, edge_ids=edges[k]) for k, v in src.faces.items()})
    layout = make_height_layout(src, result, mode="WORLD", matrix_world=_matrix(), band_axes={"i": ("ab", "ed")})
    assert layout(seed)[1]["charts"]["i"]["reason"] == "SLOPE_BAND_ALIGNED"
    with pytest.raises(ValueError, match="SLOPE_BAND_DIVERGENT_AXES"):
        fill.refine_quilts(result, faces, xyz, tri, seed, layout)


def test_tip_development_does_not_transfer_collapse_to_an_adjacent_triangle():
    xyz = ((0., 0., 0.), (1., -.2, 0.), (2., 0., 0.), (0., 0., 1.), (.5, 0., -.1))
    triangles = ((0, 1, 2), (2, 3, 0), (1, 0, 4))
    start = tuple(map(fill._stored, ((0., 0.), (1., 0.), (2., 0.), (0., 1.), (.5, -.10000001))))
    before = fill._score(xyz, triangles, start)
    assert before.collapsed == 1
    fixed, measured = fill._best_orientation(xyz, triangles, start, before, [1.] * 3)
    final = fill._score(xyz, triangles, fixed)
    assert measured == final
    assert final.valid and final.stretch_max < 4


def test_float32_correction_is_bounded_and_cannot_invent_a_chart():
    tri = [(0, 1, 2), (2, 3, 0)]
    xyz = [(0., 0., 0.), (1., -1.e-8, 0.), (2., 0., 0.), (0., 1., 0.)]
    start = [(a, 8. + max(0., b)) for a, b, _ in xyz]
    for keep in (True, False):
        out = fill._restore_orientation(xyz, tri, start, keep_middle=keep)
        assert fill._score(xyz, tri, out).valid
        assert (out[1] == start[1]) is keep
    assert fill._restore_orientation(xyz, tri, [(0., 0.)] * 4) is None


def test_grid_rows_follow_only_the_proven_strip_side_and_survive_a_quarter_turn():
    # The second patch uses the same physical side across a cut.
    a, b, c, d, e, f = [Record(patch_id="p", vertex_id=str(i)) for i in range(6)]
    def run(label, kind, first, last, mid=()):
        return Record(run_id=label, kind=kind, start=first, end=last, stations=mid)
    runs = (run("bottom", "SHARED_B", a, c, (b,)), run("end", "FREE", c, f),
            run("top", "SHARED_B", f, d, (e,)), run("start", "FREE", d, a))
    snap = Record(island_id="i", frame="STRIP", runs=runs, rows_a=(), rows_b=())
    result = Record(assembly=Record(island_by_patch_id={"p": "i", "q": "j"}),
                    patch_by_source_face={"f0": "p", "f1": "p", "f2": "q"}, vertices=(),
                    constraints=(snap,), vertex_by_face_corner={
                        (face, f"v{i}"): str(i) for face in ("f0", "f1") for i in range(6)})
    faces = {"f0": (0, 1, 4, 3), "f1": (1, 2, 5, 4), "f2": (0, 3, 6)}
    xyz = tuple((float(i % 3), float(i // 3), 0.) for i in range(6)) + ((-1., 0., 0.),)
    tris = {key: ((0, 1, 2), (0, 2, 3)) for key in ("f0", "f1")}
    seed = {"f0": ((0., 0.), (1., 0.), (1.1, 1.), (.1, 1.)),
            "f1": ((1., 0.), (2., 0.), (2.1, 1.), (1.1, 1.)),
            "f2": ((6., 1.), (5.8, 2.), (5., 1.))}
    def place(data):
        return {k: tuple((-v, u) for u, v in row) for k, row in data.items()}, {}
    original = place(seed)[0]
    assert fill.refine_quilts(result, faces, xyz, tris, seed, place)[0] == original
    after, _, notes = fill.refine_quilts(result, faces, xyz, tris, seed, place, strip_rows=True)
    assert notes == {"i": "SLIDING_GRID 2 rows, 3 guides"}
    assert after["f2"] == original["f2"]
    # After the quarter turn sides 0 and 2 of a quad share U, sides 1 and 3 share V.
    sides = [(fi, k, k % 2) for fi in ("f0", "f1") for k in range(4)]
    assert len(sides) == 8
    for fi, k, coord in sides:
        assert after[fi][k][coord] == after[fi][(k + 1) % 4][coord]
    assert any(original[fi][k][coord] != original[fi][(k + 1) % 4][coord] for fi, k, coord in sides)


def _panel(taper=.15, rotate=False):
    """A square support, two row stations and a parallel continuation."""
    faces = {"f0": (0, 1, 4, 3), "f1": (1, 2, 5, 4)}
    triangles = {f: ((0, 1, 2), (0, 2, 3)) for f in faces}
    xyz = tuple((0., float(i % 3) - (taper if i in (4, 5) else 0.), 2. * (i // 3)) for i in range(6))
    uv = [(float(i % 3), 2. * (i // 3)) for i in range(6)]
    seed = {f: tuple((-v, u) if rotate else (u, v) for u, v in (uv[i] for i in vs)) for f, vs in faces.items()}
    ends = [Record(patch_id="p", vertex_id=str(i)) for i in range(6)]

    def run(line, a, b, target, station=None):
        row = station is not None
        if rotate and not row:
            target = -target
        along_u = row != rotate
        return Record(run_id=line, line_id=line, start=ends[a], end=ends[b],
                      stations=(station,) if row else (), kind="SHARED_B" if along_u else "SHARED_A",
                      delta_a=target if along_u else None, delta_b=None if along_u else target)

    runs = (run("base", 0, 2, 2., Record(patch_id="p", vertex_id="1", fraction=.5)),
            run("top", 5, 3, taper - 2., Record(patch_id="p", vertex_id="4", fraction=1. / (2. - taper))),
            run("middle", 1, 4, 2.), run("last", 2, 5, 2.))
    snap = Record(island_id="i", frame="FRAME_FREE", runs=runs, rows_a=(), rows_b=())
    result = Record(assembly=Record(island_by_patch_id={"p": "i"}), patch_by_source_face=dict.fromkeys(faces, "p"),
                    vertices=(Record(pinned=True, island_id="i"),), constraints=(snap,),
                    vertex_by_face_corner={(f, f"v{i}"): str(i) for f, vs in faces.items() for i in vs})
    return result, faces, xyz, triangles, seed


@pytest.mark.parametrize("rotate", [False, True])
@pytest.mark.parametrize("taper", [.15, -.15])
def test_signed_row_targets_recover_the_taper_in_both_frames(rotate, taper):
    args = _panel(taper, rotate)
    output, _, notes = fill.refine_quilts(*args, None)
    assert notes == {"i": "SLIDING_SLOPES 2"}
    a, b = int(rotate), int(not rotate)
    left, right = output.values()
    assert left[0][a] == left[3][a]
    assert left[1] == right[0] and left[2] == right[3]
    for quad in (left, right):
        assert quad[0][b] == quad[1][b] and quad[2][b] == quad[3][b]
        assert quad[1][a] - quad[2][a] == pytest.approx(taper, abs=1.e-6)
    assert left[2][a] - left[3][a] == pytest.approx(1. - taper, abs=1.e-6)


@pytest.mark.parametrize("taper", [0., .0001])
def test_rectangle_and_existing_g5_drift_keep_the_input(taper):
    args = _panel(taper)
    assert fill.refine_quilts(*args, None) == (args[-1], {}, {})


@pytest.mark.parametrize("scale", [.001, 1., 100.])
def test_support_proof_is_invariant_to_object_units(scale):
    result, faces, xyz, tri, seed = _panel()
    # A tiny offset of the upper row gives a nonzero diagonal residual.
    xyz = tuple((x * scale, (y + z * 1.e-6) * scale, z * scale) for x, y, z in xyz)
    seed = {f: tuple((u * scale, v * scale) for u, v in row) for f, row in seed.items()}
    for run in result.constraints[0].runs:
        if run.delta_a is not None:
            run.delta_a *= scale
        else:
            run.delta_b *= scale
    output, _, notes = fill.refine_quilts(result, faces, xyz, tri, seed, None)
    assert notes == {"i": "SLIDING_SLOPES 2"}
    for quad in output.values():
        assert (quad[1][0] - quad[2][0]) / scale == pytest.approx(.15, abs=1.e-6)


def test_a_support_at_the_far_end_blocks_the_whole_continuation():
    args = _panel()
    def layout(data):
        return data, {}
    layout.axis_edges = (("f1", 1, 2),)
    assert fill.refine_quilts(*args, layout) == (args[-1], {}, {})


def test_width_difference_alone_cannot_prove_a_square_support():
    result, faces, xyz, tri, seed = _panel()
    skew = tuple((x, y + .05 * z, z) for x, y, z in xyz)
    assert fill.refine_quilts(result, faces, skew, tri, seed, None) == (seed, {}, {})


def test_wrong_sign_or_a_lost_slope_rejects_the_attempt(monkeypatch):
    args = _panel()
    monkeypatch.setattr(fill, "solve_conformal", lambda xyz, tris, uv, **kw: Record(reason=None, uv=uv))
    assert fill.refine_quilts(*args, None) == (args[-1], {}, {"i": "SLOPE_LOST"})


def test_two_distinct_lines_claiming_one_row_cannot_prove_a_taper():
    args = _panel()
    snap = args[0].constraints[0]
    snap.runs += (Record(**dict(vars(snap.runs[0]), line_id="ambiguous", run_id="other")),)
    assert fill.refine_quilts(*args, None) == (args[-1], {}, {})


@pytest.mark.parametrize("cut", [False, True])
def test_propagation_ends_at_a_different_row_or_the_other_side_of_a_cut(cut):
    _, faces, xyz, _, seed = _panel()
    # The physical side (1, 4) occurs twice. Its two UV uses may be independent
    # even when both sides refer to the very same structural lines.
    if cut:
        seed["f1"] = tuple((u + 3., v) for u, v in seed["f1"])
    uv = tuple(p for row in seed.values() for p in row)
    ids = uv_sites(tuple(faces.values()), uv)
    points = [xyz[i] for vs in faces.values() for i in vs]
    left, right = ids[:4], ids[4:]
    lines = [(1, 2), (5, 6)]
    rows = {(left[0], left[1]): {("base", 1.)}, (left[3], left[2]): {("top", .85)},
            (right[0], right[1]): {("base" if cut else "another", 1.)},
            (right[3], right[2]): {("top", 1.)}}
    anchors, slopes = fill._slope_anchors(points, (left, right), uv, (lines, []), (rows, {}), set())
    assert len(slopes) == 1
    assert lines == [(5, 6)] and set(anchors) == set(left)


def test_release_requires_a_proven_reversal_on_the_same_surface_line():
    from dataclasses import replace
    from scaffold_core.layer_5_runtime.constraints import RunConstraint, RunEnd

    def step(key, start, end, delta):
        a, b = (RunEnd("p", v, v, v, 0., 1.) for v in (start, end))
        return RunConstraint(key, "rail", "pc", "ch", (key,), "SHARED_A", "AXIS_B",
                             a, b, (), None, delta, ())

    first = step("left", "a", "b", 1.)
    second = step("right", "b", "c", -.5)
    sites = {("p", v): i for i, v in enumerate("abc")}

    def conflicts(other):
        return fill._reverse_runs(Record(runs=(first, other)), sites)

    assert conflicts(second) == {"left", "right"}
    assert conflicts(step("right", "c", "b", .5)) == {"left", "right"}
    assert not conflicts(replace(second, line_id="other"))
    assert not conflicts(replace(second, delta_b=.5))
    assert not conflicts(replace(second, issues=("CONTRADICTION_B",)))
    assert not conflicts(step("same", "b", "a", -1.))
    sites["p", "c"] = None
    assert not conflicts(second)


def _strip():
    """Three by two unit quads between two rails."""
    xyz = tuple((float(i % 4), float(i // 4), 0.) for i in range(12))
    points = [Record(patch_id="p", vertex_id=i) for i in range(12)]
    sites = {("p", i): i for i in range(12)}
    faces = [(i, i + 1, i + 5, i + 4) for i in (0, 1, 2, 4, 5, 6)]
    tris = [tri for a, b, c, d in faces for tri in ((a, b, c), (a, c, d))]
    def run(kind, *ids):
        return Record(run_id=ids[0], kind=kind, start=points[ids[0]], end=points[ids[-1]],
                      stations=tuple(points[i] for i in ids[1:-1]))
    snap = Record(runs=(run("SHARED_B", 0, 1, 2, 3), run("SHARED_A", 3, 7, 11),
                        run("SHARED_B", 11, 10, 9, 8), run("SHARED_A", 8, 4, 0)),
                  rows_a=(), rows_b=())
    return snap, xyz, tris, sites, faces


def test_full_strip_corrects_an_interior_fold_only_with_a_complete_grid():
    snap, xyz, tris, sites, faces = _strip()
    uv = [p[:2] for p in xyz]
    assert fill._profile(snap, xyz, tris, uv, sites, faces) == (None, "UNCHANGED")
    uv[5] = (2.2, .8)
    assert fill._score(xyz, tris, uv).flipped
    assert fill._profile(snap, xyz, tris, uv, sites, faces[:-1])[0] is None
    after, reason = fill._profile(snap, xyz, tris, uv, sites, faces)
    assert reason == "SLIDING_GRID 3 rows, 4 guides"
    assert fill._score(xyz, tris, after).valid
    assert all(after[i][0] == after[i + 4][0] for i in range(8))


@pytest.mark.parametrize("fault, line, axis", [("mirrored", (0, 4, 8), 1), ("rail_backwards", (8, 9, 10, 11), 0)])
def test_a_grid_never_lays_a_column_or_a_rail_of_the_fill_end_for_end(fault, line, axis):
    """Without the order the solve finds a sound grid over both fills, with one line the other way round."""
    snap, xyz, tris, sites, faces = _strip()
    uv = [(-u, v) if fault == "mirrored" else (3. - u if v == 2. else u, v) for u, v, _ in xyz]
    rows = [tuple(range(k, k + 4)) for k in (0, 4, 8)]
    loose = fill.solve_conformal(xyz, tris, uv, equal_u=list(zip(*rows)), equal_v=rows, density=1.).uv
    assert fill._score(xyz, tris, loose).valid
    assert (loose[line[-1]][axis] - loose[line[0]][axis]) * (uv[line[-1]][axis] - uv[line[0]][axis]) < 0
    assert fill._profile(snap, xyz, tris, uv, sites, faces) == (None, "ORDER_CHANGED")


def test_a_grid_takes_the_place_of_a_worse_fill_only():
    """A quarter of a flat ring. No straight grid is better than the ring itself, any is better than the ring squeezed
    to a quarter of its height."""
    snap, xyz, tris, sites, faces = _strip()
    for end in snap.runs[1::2]:
        end.kind = "FREE"
    ring = [((3. - y) * sin(x * pi / 6), (y - 3.) * cos(x * pi / 6), 0.) for x, y, _ in xyz]
    exact, squeezed = [(u, v) for u, v, _ in ring], [(u, v / 4) for u, v, _ in ring]
    assert fill._score(ring, tris, exact).valid and fill._score(ring, tris, squeezed).valid
    assert fill._profile(snap, ring, tris, exact, sites, faces) == (None, "QUALITY")
    after, reason = fill._profile(snap, ring, tris, squeezed, sites, faces)
    assert reason == "SLIDING_GRID 3 rows, 2 guides"
    assert fill._score(ring, tris, after).stretch_max < fill._score(ring, tris, squeezed).stretch_max


def _touching_slivers(width, scale=1.):
    """A quad with a flat ear, and charts that touch it wherever one stored step could restore the ear."""
    rise = 4.e-6
    faces = {"f0": (0, 1, 2, 3), "f1": (4, 5, 6), "f2": (7, 8, 9), "f3": (10, 11, 12)}
    flat = ((0., 0.), (1., -width), (2., 0.), (1., 0.), (0., 0.), (2., 0.), (1., 1.),
            (0., 0.), (-1., -width), (1., -width), (2., 0.), (1., -width), (3., -width))
    xyz = [(x, y + rise * (i == 3), float(i > 3)) for i, (x, y) in enumerate(flat)]
    tri = {"f0": ((0, 1, 2), (0, 2, 3)), **{f: ((0, 1, 2),) for f in ("f1", "f2", "f3")}}
    seed = {f: tuple(fill._stored((scale * flat[v][0], 36. + scale * flat[v][1])) for v in ring) for f, ring in faces.items()}
    corners = {(f, f"v{v}"): str(v) for f, ring in faces.items() for v in ring}
    snap = Record(island_id="i", frame="UNFOLDED", runs=(), rows_a=(), rows_b=(), ladder_ties=())
    pin = Record(pinned=True, island_id="i", patch_id="p", vertex_id="6", source="RUN_END")
    result = Record(assembly=Record(island_by_patch_id={"p": "i"}), patch_by_source_face=dict.fromkeys(faces, "p"),
                    vertices=(pin,), constraints=(snap,), vertex_by_face_corner=corners)
    return result, faces, xyz, tri, seed


def _chart(faces, xyz, tri, uv):
    rows = [("i", f, tuple(xyz[faces[f][k]] for k in t), tuple(uv[f][k] for k in t)) for f in faces for t in tri[f]]
    return measure_uv_quality(rows, track_pairs=True)["i"]


def test_a_repair_may_touch_a_neighbour_within_the_assembly_budget():
    """The last stored step cannot leave a contact unbroken. The assembly sews such a contact, so the fill keeps it."""
    result, faces, xyz, tri, seed = _touching_slivers(1.)
    before = _chart(faces, xyz, tri, seed)
    assert (before.collapsed, before.overlaps) == (1, 0)
    after, _, reasons = fill.refine_quilts(result, faces, xyz, tri, seed, None)
    quality = _chart(faces, xyz, tri, after)
    assert reasons["i"].startswith("LOCAL_ORIENTATION")
    assert not (quality.collapsed or quality.flipped) and quality.overlaps


@pytest.mark.parametrize("width, scale", [(1.e-3, 1.), (1., 1.e-3)])
def test_a_repair_may_not_touch_a_neighbour_beyond_the_budget(width, scale):
    """On a face of a millimetre, or on a chart laid a thousand times smaller, one stored step is too much."""
    result, faces, xyz, tri, seed = _touching_slivers(width, scale)
    after, _, reasons = fill.refine_quilts(result, faces, xyz, tri, seed, None)
    assert after == seed and reasons["i"] == "STORED_QUALITY"


def test_the_budget_of_a_long_strip_is_taken_across_it():
    assert fill._width(((0., 0., 0.), (9., 0., 0.), (9., .01, 0.), (0., .01, 0.))) == pytest.approx(.01)
