"""
Layer: tests

Rules:
- Exercise the loop triangle quality check on plain data, without Blender.
"""

from math import inf, nan, sqrt, ulp
from types import SimpleNamespace

import pytest

from scaffold_core.layer_5_runtime import quilt_fill, uv_quality, uv_transfer
from scaffold_core.layer_5_runtime.uv_quality import bank_step, measure_uv_quality, overlap_area
from scaffold_core.layer_5_runtime.self_seams import SelfSeamEdge
from scaffold_core.layer_5_runtime.uv_transfer import check_wall_uvs, measure_quilt_uvs, retain_quilt_uvs

XYZ = ((0., 0., 0.), (1., 0., 0.), (0., 1., 0.))
UV = ((0., 0.), (1., 0.), (0., 1.))


def test_bank_step_stops_before_a_flip_and_reserves_the_storage_margin():
    tris = [(0, 1, 2)]
    assert bank_step(XYZ, tris, UV, 2, (0., -1.), 2., 0.) == .25
    assert bank_step(XYZ, tris, UV, 2, (0., -1.), 2., .125) == .1875
    assert bank_step(XYZ, tris, UV, 2, (0., -1.), 2., .75) == 0.
    boundary = UV[:2] + ((0., .5),)
    assert bank_step(XYZ, tris, boundary, 2, (0., 1.), 2., 0.) == 1.
    assert bank_step(XYZ, tris, boundary, 2, (1., .5), 2., 0.) == 0.
    assert bank_step(XYZ, tris, boundary, 2, (0., 0.), 2., 0.) == 0.
    near = UV[:2] + ((0., .5 + ulp(.5)),)
    assert bank_step(XYZ, tris, near, 2, (0., -.5 + ulp(.5)), 2., 0.) == ulp(.5)


@pytest.mark.parametrize("scale,offset", [(1., 2**40), (1e-12, 0.), (1e12, 0.)])
def test_bank_step_in_a_sloping_source_frame_matches_measured_stretch(scale, offset):
    xyz = ((2., 1., 3.), (2., 4., 7.), (2., 3., 14.))
    uv = [(offset + u*scale, -offset + v*scale) for u, v in ((0., 0.), (0., 1.), (-1., 2.))]
    goal = offset - 2*scale, -offset + 3*scale
    t = bank_step(xyz, [(2, 0, 1)], uv, 2, goal, 2., 0.)
    assert t == pytest.approx((1 + sqrt(17)) / 8)
    # Read the same fraction at unit scale so that a large offset cannot
    # round the contact point back into the disk.
    placed = ((0., 0.), (0., 1.), (-1. - t, 2. + t))
    assert measure_uv_quality([(0, 0, xyz, placed)])[0].stretch_max == pytest.approx(2.)


def test_bank_step_intersects_incident_disks_and_rejects_invalid_starts():
    xyz, uv = XYZ + ((1., 1., 0.),), UV + ((1., 1.),)
    tris = [(0, 1, 2), (3, 2, 1)]
    for order in (iter(tris), reversed(tris)):
        assert bank_step(xyz, order, uv, 2, (0., 3.), 2., 0.) == pytest.approx(sqrt(.5) / 2)
    for y in (-1., 0., 3.):
        assert bank_step(XYZ, tris[:1], UV[:2] + ((0., y),), 2, UV[2], 2., 0.) == 0.
    assert bank_step(XYZ, tris[:1], UV, 2, UV[2], 2., 0.) == 0.
    assert bank_step(XYZ, tris[:1], UV, 2, UV[1], 0., 0.) == 0.
    assert bank_step(XYZ, tris[:1], UV, 2, UV[1], 2., nan) == 0.
    assert bank_step((XYZ[0],) * 3, tris[:1], UV, 2, UV[1], 2., 0.) == 0.


def test_contact_is_allowed_and_islands_can_stack():
    rows = [
        ("a", 1, XYZ, UV),
        ("a", 2, XYZ, ((1., 0.), (1., 1.), (0., 1.))),
        ("a", 3, XYZ, ((1., 1.), (2., 1.), (1., 2.))),
        ("b", 4, XYZ, UV),
    ]
    report = measure_uv_quality(iter(rows))
    assert report == measure_uv_quality(reversed(rows))
    assert report["a"].triangle_count == 3 and report["b"].triangle_count == 1
    assert all(q.valid and q.overlaps == 0 for q in report.values())
    assert measure_uv_quality([]) == {}


@pytest.mark.parametrize("scale", [1e-12, 1., 1e12])
def test_containment_mirror_and_fold_within_the_same_ngon(scale):
    def scaled(points):
        return tuple(((u + 5) * scale, (v - 7) * scale) for u, v in points)

    rows = [
        (1, "ngon", XYZ, scaled(UV)),
        (1, "ngon", XYZ, scaled(((0., 1.), (1., 0.), (.2, .2)))),
        (1, "inner", XYZ, scaled(((.3, .3), (.4, .3), (.3, .4)))),
        (1, "other", XYZ, scaled(((2., 0.), (3., 0.), (2., 1.)))),
        (2, "mirror", XYZ, scaled((UV[0], UV[2], UV[1]))),
    ]
    q, mirrored = measure_uv_quality(rows).values()
    assert (q.flipped, q.overlaps, q.collapsed) == (1, 3, 0)
    assert q.invalid_faces == {"ngon", "inner"} and not q.valid
    assert mirrored.flipped == 1 and not mirrored.valid
    assert mirrored.stretch_max == pytest.approx(1.)


def test_crossing_without_any_contained_vertex_and_coincident_triangles():
    up = ((-2., -1.), (2., -1.), (0., 2.))
    down = ((2., 1.), (-2., 1.), (0., -2.))
    rows = [(0, 1, XYZ, up), (0, 2, XYZ, down), (0, 3, XYZ, up)]
    q = measure_uv_quality(rows)[0]
    assert q.overlaps == 3 and q.invalid_faces == {1, 2, 3}


@pytest.mark.parametrize("scale,offset", [(1., 2**40), (1e-12, 0.), (1e12, 0.)])
def test_overlap_area_of_crossing_triangles_is_independent_of_order_and_winding(scale, offset):
    up = ((-2., -1.), (2., -1.), (0., 2.))
    down = ((2., 1.), (-2., 1.), (0., -2.))
    uv = [(x * scale + offset, y * scale - offset) for x, y in up + down]
    a, b = (0, 1, 2), (3, 4, 5)
    # Six-sided intersection, area 4 inside each triangle of area 6.
    area = overlap_area((a, b), uv, [(0, 1)])
    expected = 4 * scale**2
    assert abs(area - expected) <= ulp(expected)
    assert overlap_area((a[::-1], b), uv, [(1, 0)]) == area
    assert overlap_area((b[::-1], a), uv, [(0, 1)]) == area


@pytest.mark.parametrize("other", [
    ((1., 0.), (1., 1.), (0., 1.)),  # shared edge
    ((1., 0.), (2., 0.), (1., 1.)),  # one point
    ((2., 0.), (3., 0.), (2., 1.)),  # disjoint
    ((0., .25), (.25, .25), (.5, .25)),  # collinear
    ((.25, .25),) * 3,
])
def test_overlap_area_excludes_contact_and_degeneracy(other):
    assert overlap_area(((0, 1, 2), (3, 4, 5)), UV + other, [(0, 1)]) == 0.


def test_overlap_area_sums_only_the_requested_pairs_including_containment():
    uv = UV + ((.25, .25), (.5, .25), (.25, .5))
    tris = ((0, 1, 2), (3, 4, 5), (2, 1, 0))
    assert overlap_area(tris, uv, ()) == 0.
    assert overlap_area(tris, uv, [(0, 1)]) == 1 / 32
    assert overlap_area(tris, uv, [(0, 1), (1, 2), (0, 2)]) == 1 / 16 + .5


def test_fewer_scored_overlap_pairs_can_cover_more_area():
    tris = ((0, 1, 2), (3, 4, 5), (6, 7, 8))

    def score(offsets):
        uv = [(u + offset, v) for offset in offsets for u, v in UV]
        quality = quilt_fill._score(XYZ * 3, tris, uv)
        return uv, quality, overlap_area(tris, uv, quality.overlap_pairs)

    uv, before, small = score((0., .75, -.75))
    trial, after, large = score((0., 0., -1.))
    assert after.overlap_pairs < before.overlap_pairs and (small, large) == (1 / 16, .5)
    assert not uv_quality.preserves_overlap(tris, uv, trial, before, after)
    assert not uv_quality.preserves_overlap(tris, trial, uv, after, before)
    reduced, fewer, _ = score((0., .75, -1.))
    assert uv_quality.preserves_overlap(tris, uv, reduced, before, fewer)


def test_thin_neighbours_agree_on_a_long_shared_diagonal():
    a, b = (0., 0.), (9., 11.)
    rows = [
        (0, 0, XYZ, ((-14 * 1e-6, -81 * 1e-6), b, a)),
        (0, 1, XYZ, ((-38 * 1e-6, -5 * 1e-6), a, b)),
    ]
    assert measure_uv_quality(rows)[0].valid


@pytest.mark.parametrize("height,uv,unresolved", [
    (.5, "flat", 1), (1., "flat", 1), (1.01, "flat", 0), (2 ** 22, "flat", 0),  # in stored steps of the sheet
    (.5, "point", 0),  # the longest edge is lost as well
])
def test_only_a_height_below_the_stored_step_excuses_a_collapse(height, uv, unresolved):
    v = 1.125  # binary32 keeps it in steps of 2 ** -23
    step = 2. ** -23
    # Near the origin the source height is exact: only the sheet can lose it.
    thin = ((0., 0., 0.), (1., 0., 0.), (.5, height * step, 0.))
    flat = {"flat": ((0., v), (1., v), (.5, v)), "point": ((.5, v),) * 3}[uv]
    sound = (0, 0, XYZ, UV[:3])
    q = measure_uv_quality([sound, (0, 1, thin, flat)])[0]
    assert (q.collapsed, q.unresolved, q.invalid_faces) == (1, unresolved, {1})
    assert measure_uv_quality([(0, 1, thin, flat)])[0].unresolved == 0  # no sound triangle, no density


def test_a_source_height_inside_its_own_rounding_excuses_a_collapse_and_a_flip_is_never_excused():
    # f1318 of building_walls: 0.53 um high, its positions stored in steps of 3.8 um.
    thin = ((11.22207260131836, 21.921619415283203, 34.179290771484375),
            (14.78035831451416, 21.92161750793457, 34.17928695678711),
            (10.72207260131836, 21.921619415283203, 34.179290771484375))
    v = 1.1630792617797852
    sound = (0, 0, XYZ, tuple((x / 4, y / 4) for x, y in UV[:3]))
    u = [(x - thin[2][0]) / 4 for x, _, _ in thin]
    q = measure_uv_quality([sound, (0, 1, thin, tuple((x, v) for x in u))])[0]
    assert (q.collapsed, q.unresolved, q.flipped) == (1, 1, 0)
    sides = [measure_uv_quality([sound, (0, 1, thin, ((u[0], v + s * 1.e-6), (u[1], v), (u[2], v)))])[0] for s in (1, -1)]
    assert sorted(q.flipped for q in sides) == [0, 1] and not any(q.unresolved for q in sides)


def test_new_collapse_is_distinct_from_an_originally_flat_triangle():
    line = ((0., 0.), (1., 0.), (2., 0.))
    original = ((0., 0., 0.), (1., 0., 0.), (2., 0., 0.))
    report = measure_uv_quality([(0, 0, original, line), (1, 1, XYZ, line), (1, 2, XYZ, (UV[0],) * 3)])
    assert report[0].valid and report[0].source_degenerate == 1
    assert report[0].collapsed == report[0].stretch_max == 0
    assert report[1].collapsed == 2 and report[1].invalid_faces == {1, 2}


def test_singular_value_ratio_in_a_rotated_source_frame_and_under_shear():
    xyz = ((2., 1., 3.), (2., 4., 7.), (2., 3., 14.))  # local edges (5, 0) and (10, 5)
    uv = ((0., 0.), (0., 1.), (-1., 2.))
    shear = ((0., 0.), (1., 0.), (1., 1.))
    q = measure_uv_quality([(0, 0, xyz, uv), (1, 1, XYZ, shear)])
    assert q[0].stretch_max == pytest.approx(1.)
    assert q[1].stretch_max == pytest.approx((3 + sqrt(5)) / 2)


@pytest.mark.parametrize("scale", [1.e-6, 1., 1.e6])
def test_final_stretch_keeps_an_extreme_source_sliver_and_its_actual_area(scale):
    def xyz(height):
        return ((0., 0., 0.), (scale, 0., 0.), (0., height * scale, 0.))

    rows = [
        (0, "normal", xyz(1.), UV),
        (0, "thin", xyz(1.e-7), ((2., 0.), (3., 0.), (2., .03))),
        (0, "flat", xyz(0.), UV),
    ]
    q = measure_uv_quality(rows, stretch_report=True)[0]
    assert q.valid and q.source_degenerate == 1 and q.exceeds_guide_budget
    assert q.stretch_max == q.stretch_p95 == pytest.approx(300000.)
    report = q.stretch_report
    assert q.worst_face == "thin"
    assert report.stretch_warning == "STRETCH_SOURCE_SLIVERS"
    assert report.worst_source_sliver
    assert report.source_area / scale**2 == pytest.approx(.50000005)
    assert report.stretch_area_over_1_3 == report.stretch_area_over_2 == report.worst_source_area
    assert report.worst_source_area / scale**2 == pytest.approx(5.e-8)
    assert measure_uv_quality(reversed(rows), stretch_report=True)[0].stretch_report == report


def test_stretch_warnings_detect_area_ignored_by_raw_p95_and_local_peaks():
    # One broad distorted triangle among 100 small, well-shaped samples.
    tiny = tuple(tuple(x * .01 for x in p) for p in XYZ)
    rows = [(0, i, tiny, ((2*i, 0.), (2*i+1, 0.), (2*i, 1.))) for i in range(100)]

    def trial(xyz, factor):
        return measure_uv_quality([*rows, (0, "peak", xyz, ((201., 0.), (201.+factor, 0.), (201., 1.)))],
                                  stretch_report=True)[0]

    q = trial(XYZ, 1.5)
    assert q.valid and not q.exceeds_guide_budget and q.stretch_p95 == pytest.approx(1.)
    assert q.stretch_report.stretch_warning == "STRETCH_AREA_P95"
    local = trial(tiny, 3.)
    assert local.exceeds_guide_budget and local.stretch_report.stretch_warning == "STRETCH_LOCAL"
    assert not local.stretch_report.worst_source_sliver
    assert trial(tiny, 2.).stretch_report.stretch_warning is None


@pytest.mark.parametrize("bad", [nan, inf, -inf])
def test_nonfinite_coordinates_are_rejected_with_the_face_id(bad):
    for xyz, uv in [(((bad, 0., 0.), *XYZ[1:]), UV), (XYZ, ((bad, 0.), *UV[1:]))]:
        with pytest.raises(ValueError, match="f21"):
            measure_uv_quality([(0, "f21", xyz, uv)])


@pytest.mark.parametrize("axis", [0, 1])
def test_a_strip_of_disjoint_triangles_skips_sat_and_keeps_stretch_tail(monkeypatch, axis):
    monkeypatch.setattr(uv_quality, "_triangles_overlap", lambda *_: pytest.fail("disjoint boxes"))
    rows = []
    for i in range(100):
        a, b = (200 * i, 0) if axis == 0 else (0, 200 * i)
        rows.append((0, i, XYZ, ((a, b), (a + i + 1, b), (a, b + 1))))
    q = measure_uv_quality(rows)[0]
    assert q.valid and q.stretch_p95 == pytest.approx(96.) and q.stretch_max == pytest.approx(100.)


def test_wall_readback_allows_only_a_strict_subset_of_existing_local_conflicts():
    def sample(groups):
        return measure_uv_quality([
            (0, i, XYZ, [(x + offset, y) for x, y in UV]) for i, offset in enumerate(groups)
        ], track_pairs=True)[0]

    old = sample([0, 0, 0, 3])
    fewer = sample([0, 0, 2, 3])
    assert not fewer.valid and fewer.improves_wall([old])
    assert not old.improves_wall([old])
    assert not sample([0, 1, 2, 2]).improves_wall([old])
    assert not sample([0, 1]).improves_wall([old])
    assert not measure_uv_quality([(0, 1, XYZ, UV[::-1])])[0].improves_wall([sample([0])])


def test_wall_refinement_cannot_inherit_cross_patch_overlaps():
    # Three coincident triangles on A, one on B. The surviving contact
    # includes B and must fail despite reducing the number of overlaps.
    raw = measure_uv_quality([("A" if i < 3 else "B", i, XYZ, UV) for i in range(4)], track_pairs=True)
    final = measure_uv_quality([
        ("Q", i, XYZ, tuple((x + offset, y) for x, y in UV))
        for i, offset in enumerate((0, 1, 2, 0))
    ], track_pairs=True)["Q"]
    assert final.overlaps == 1 and not final.improves_wall(raw.values())


def _wall_stage(monkeypatch, mesh, solve):
    # Rotate the first face's Edit Mode loop origin. Blender may number
    # the loops differently after the transition back to Object Mode.
    class Loop:
        def __init__(self, index):
            self.vert = SimpleNamespace(index=mesh.loops[index].vertex_index)
            self.uv = mesh.uv_layers.active.uv[index].vector

        def __getitem__(self, key):
            return self

    class Vertices(list):
        def index_update(self):
            pass

    obj = SimpleNamespace
    bm = obj(verts=Vertices(mesh.vertices), loops=obj(layers=obj(uv=obj(active=mesh.uv_layers.active))),
             faces=[obj(index=i, loops=[Loop(k) for k in ids])
                    for i, ids in enumerate(((1, 2, 3, 0), (4, 5, 6)))],
             calc_loop_triangles=lambda: ())

    def refine(result, faces, xyz, triangles, uv, layout, **kwargs):
        moved = {f: tuple((x + 2., y) for x, y in points) for f, points in uv.items()}
        return moved, {}, {}

    monkeypatch.setattr(quilt_fill, "refine_quilts", refine)
    info = {}
    uv_transfer._apply_layout(bm, solve, None, constrained=True, strip_rows=False, summary=info, wall_islands={"Q"})
    for item in mesh.uv_layers.active.uv:
        item.vector = (item.vector[0] + 2., item.vector[1])
    return info


def test_wall_readback_uses_one_fill_and_one_object_mode_tessellation(monkeypatch):
    mesh, solve, _, _ = _stage()
    info = _wall_stage(monkeypatch, mesh, solve)
    samples = []

    def record(rows, **kwargs):
        samples.append(list(rows))
        return measure_uv_quality(samples[-1], **kwargs)

    monkeypatch.setattr(uv_transfer, "measure_uv_quality", record)
    notes, measured, rejected, crossed = check_wall_uvs(mesh, solve, {"Q"}, info)
    assert not rejected and not crossed
    assert notes == ["WALL_BELT_VERIFIED Q remaining face pairs 0"]
    assert measured["Q"].triangle_count == 3
    assert measured["Q"].stretch_report is not None  # the add-on warns from the final report
    final, raw = samples
    assert [k for k, *_ in raw] == ["A", "A", "B"]
    assert [k for k, *_ in final] == ["Q"] * 3
    for before, after in zip(raw, final, strict=True):
        assert before[1:3] == after[1:3]
        assert before[3] == tuple(p[:2] for p in before[2])
        assert after[3] == tuple((x + 2., y) for x, y in before[3])
    with pytest.raises(ValueError, match="WALL_BELT_MISSING_FILL"):
        check_wall_uvs(mesh, solve, {"Q"}, info)


@pytest.mark.parametrize("failure", ["broken", "layer", "scope", "solve"])
def test_wall_readback_rejects_broken_stitch_or_foreign_capture(monkeypatch, failure):
    mesh, solve, uv, _ = _stage()
    info = _wall_stage(monkeypatch, mesh, solve)
    error = "WALL_BELT_MISSING_FILL"
    if failure == "broken":
        uv[4].vector = (3., 3.)
        error = "BEVEL_JOIN_BROKEN_EDGE"
    elif failure == "layer":
        mesh.uv_layers.active.name = "Other"
    elif failure == "scope":
        del info["_wall_fill"][2]["f0"]
        error = "WALL_BELT_FILL_SCOPE"
    else:
        solve = SimpleNamespace(**vars(solve))
    with pytest.raises(ValueError, match=error):
        check_wall_uvs(mesh, solve, {"Q"}, info)


def _stage():
    # Quad joined to a triangle at e1. The quad tessellates along 1-3, not 0-2.
    obj = SimpleNamespace
    points = [(0., 0.), (1., 0.), (1., 1.), (0., 1.), (2., 0.)]
    loops = [obj(vertex_index=v, edge_index=e) for v, e in [(0, 0), (1, 1), (2, 2), (3, 3), (2, 1), (1, 4), (4, 5)]]
    uv = [obj(vector=points[loop.vertex_index]) for loop in loops]
    triangles = [obj(polygon_index=p, loops=t) for p, t in [(0, (0, 1, 3)), (0, (1, 2, 3)), (1, (4, 5, 6))]]
    mesh = obj(
        is_editmode=False, vertices=[obj(co=(*p, 0.)) for p in points], loops=loops,
        polygons=[obj(index=0, loop_indices=range(4)), obj(index=1, loop_indices=range(4, 7))],
        uv_layers=obj(active=obj(uv=uv, name="Scaffold")), calc_loop_triangles=lambda: setattr(mesh, "loop_triangles", triangles),
    )
    solve = obj(
        patch_by_source_face={"f0": "A", "f1": "B"}, uv_cut_source_edge_ids=frozenset(),
        assembly=obj(island_by_patch_id={"A": "Q", "B": "Q"}),
    )
    return mesh, solve, uv, triangles


@pytest.mark.parametrize("loop", [4, 5])
def test_readback_checks_both_ends_of_a_sewn_edge(loop):
    mesh, result, uv, _ = _stage()
    q = measure_quilt_uvs(mesh, result, {"Q"})[0]["Q"]
    assert q.valid and q.triangle_count == 3
    uv[loop].vector = (1.0000001, uv[loop].vector[1])
    with pytest.raises(ValueError, match="BEVEL_JOIN_BROKEN_EDGE e1"):
        measure_quilt_uvs(mesh, result, {"Q"})


def test_readback_uses_actual_loop_tessellation_and_checks_neighbouring_cuts():
    mesh, result, uv, _ = _stage()
    result.uv_cut_source_edge_ids = {"e1"}
    result.assembly.island_by_patch_id["B"] = "other"
    with pytest.raises(ValueError, match="BEVEL_JOIN_UNEXPECTED_STITCH"):
        measure_quilt_uvs(mesh, result, {"Q"})
    uv[2].vector = (.2, .2)
    q, crossed = measure_quilt_uvs(mesh, result, {"Q"})
    assert set(q) == {"Q"} and q["Q"].invalid_faces == {"f0"} and not crossed
    assert q["Q"].overlaps == q["Q"].flipped == 1
    assert q["Q"].worst_face == "f0"


def test_a_cut_inside_one_quilt_may_close_but_does_not_hold_the_quilt_together():
    """A cut lets its banks part, it does not ask them to. Whether they overlap is measured on the faces."""
    mesh, result, uv, _ = _stage()
    result.uv_cut_source_edge_ids = {"e1"}
    with pytest.raises(ValueError, match="BEVEL_JOIN_DISCONNECTED"):  # e1 is the only contact of the two faces
        measure_quilt_uvs(mesh, result, {"Q"})
    uv[4].vector = (1.1, 1.)
    with pytest.raises(ValueError, match="BEVEL_JOIN_DISCONNECTED"):
        measure_quilt_uvs(mesh, result, {"Q"})


def _slit_stage():
    """A sheet Q of 3 x 3 quads with a slit v1-v5-v9 from its lower border, its tip v9 inside, and a loose quad R."""
    obj = SimpleNamespace
    points = [(x, y) for y in range(4) for x in range(4)] + [(5, 0), (6, 0), (6, 1), (5, 1)]
    faces = [(k, k + 1, k + 5, k + 4) for k in (0, 1, 2, 4, 5, 6, 8, 9, 10)] + [(16, 17, 18, 19)]
    edges, loops = {}, []
    for face in faces:
        for a, b in zip(face, face[1:] + face[:1]):
            loops.append(obj(vertex_index=a, edge_index=edges.setdefault(frozenset((a, b)), len(edges))))
    slit = [f"e{edges[frozenset(pair)]}" for pair in ((1, 5), (5, 9))]
    sites = {(f"f{i}", f"v{v}"): f"v{v}" + "b" * (i in (1, 4) and v in (1, 5)) for i, face in enumerate(faces) for v in face}

    def layer(name, chart=lambda x, y: (x, y)):
        # The second bank stands .01 to the right of the first.
        return obj(name=name, uv=[obj(vector=chart(points[v][0] + .01 * sites[f"f{i}", f"v{v}"].endswith("b"), points[v][1]))
                                  for i, face in enumerate(faces) for v in face])

    layers = type("Layers", (dict,), {})(Scaffold=layer("Scaffold"), Old=layer("Old", lambda x, y: (x / 3 + 7, y / 3 - .1)))
    layers.active = layers["Scaffold"]
    mesh = obj(
        is_editmode=False, vertices=[obj(co=(*map(float, p), 0.)) for p in points], loops=loops, uv_layers=layers,
        polygons=[obj(index=i, vertices=face, loop_start=4 * i, loop_indices=range(4 * i, 4 * i + 4)) for i, face in enumerate(faces)],
        loop_triangles=[obj(polygon_index=i, loops=tuple(4 * i + k for k in t)) for i in range(len(faces)) for t in ((0, 1, 2), (0, 2, 3))],
        calc_loop_triangles=lambda: None,
    )
    solve = obj(
        patch_by_source_face={f"f{i}": "B" if i == 9 else "A" for i in range(len(faces))}, uv_cut_source_edge_ids=frozenset(slit),
        assembly=obj(island_by_patch_id={"A": "Q", "B": "R"}), vertex_by_face_corner=sites,
        vertices=[obj(patch_id="A", vertex_id=v, pinned=True) for v in ("v1", "v1b", "v5", "v5b", "v9")],
        self_seam_edges=tuple(SelfSeamEdge("c", e, "A", pair, banks, slit=True) for e, pair, banks in zip(
            slit, (("v1", "v5"), ("v5", "v9")), (("f0", "f1"), ("f3", "f4")))),
    )
    return mesh, solve, slit


def _put(layer, face, corner, uv):
    layer.uv[4 * face + corner].vector = uv


def _stored(layer):
    return [tuple(map(float.hex, map(float, item.vector))) for item in layer.uv]


def _slide(layer, *rows):
    """The second bank moves along the slit: its corner leaves the first one and no two faces overlap."""
    if 0 in rows:
        _put(layer, 0, 1, (1., 0.))
        _put(layer, 1, 0, (1., .001))
    if 1 in rows:
        for face, corner, v in ((0, 2, 1.), (3, 1, 1.), (1, 3, 1.001), (4, 0, 1.001)):
            _put(layer, face, corner, (1., v))


@pytest.mark.parametrize("backwards", [False, True])
def test_a_crossed_slit_belongs_to_its_quilt_and_every_quilt_is_still_measured(backwards):
    mesh, solve, (low, _) = _slit_stage()
    if backwards:
        solve.self_seam_edges = solve.self_seam_edges[::-1]
    report, crossed = measure_quilt_uvs(mesh, solve, {"Q", "R"})
    assert not crossed and all(q.valid for q in report.values())
    sheet = mesh.uv_layers.active
    _slide(sheet, 1)
    assert measure_quilt_uvs(mesh, solve, {"Q", "R"})[1] == {"Q": f"SLIT_CROSSED {low} v5"}
    _slide(sheet, 0)  # now three places on two edges: the first one of the mesh is named
    report, crossed = measure_quilt_uvs(mesh, solve, {"Q", "R"})
    assert crossed == {"Q": f"SLIT_CROSSED {low} v1"}
    assert {k: (q.triangle_count, q.valid) for k, q in report.items()} == {"Q": (18, True), "R": (2, True)}
    assert measure_quilt_uvs(mesh, solve, {"R"})[1] == {}
    _put(sheet, 7, 3, (1.5, 2.))  # a torn seam is no fault of one quilt
    with pytest.raises(ValueError, match="BEVEL_JOIN_BROKEN_EDGE"):
        measure_quilt_uvs(mesh, solve, {"Q", "R"})


def test_a_split_tip_of_a_slit_is_named():
    mesh, solve, (_, high) = _slit_stage()
    _put(mesh.uv_layers.active, 4, 3, (1.01, 1.99))
    solve.uv_cut_source_edge_ids |= {f"e{mesh.loops[4 * 4 + 2].edge_index}"}  # a second cut meets the tip and lets it part
    assert measure_quilt_uvs(mesh, solve, {"Q"})[1] == {"Q": f"SLIT_SPLIT_TIP {high} v9"}


@pytest.mark.parametrize("crossing", [False, True])
def test_a_wall_with_a_crossed_slit_is_rejected_though_its_faces_are_sound(crossing):
    mesh, solve, (low, _) = _slit_stage()
    sheet = mesh.uv_layers.active
    fill = {f"f{p.index}": {v: tuple(sheet.uv[i].vector) for v, i in zip(p.vertices, p.loop_indices)} for p in mesh.polygons}
    if crossing:
        _slide(sheet, 0)
    notes, report, rejected, crossed = check_wall_uvs(mesh, solve, {"Q", "R"}, {"_wall_fill": (solve, "Scaffold", fill)})
    assert report["Q"].valid and crossed == ({"Q": f"SLIT_CROSSED {low} v1"} if crossing else {})
    assert rejected == set(crossed)
    assert [n.split()[1] for n in notes] == ["R"] if crossing else ["Q", "R"]


def test_a_previous_chart_that_fits_is_taken_for_its_quilt_only():
    mesh, solve, _ = _slit_stage()
    new, old = mesh.uv_layers.active, mesh.uv_layers["Old"]
    fill, source = _stored(new), _stored(old)
    q = retain_quilt_uvs(mesh, solve, "Q", "Old")
    assert q.valid and q.triangle_count == 18
    assert _stored(new) == source[:36] + fill[36:] and _stored(old) == source


@pytest.mark.parametrize("fault, error", [
    ("torn", "BEVEL_JOIN_BROKEN_EDGE"), ("crossed", "SLIT_CROSSED e1 v1"), ("mirrored", "QUILT_UNSAFE_PREVIOUS_CONTOUR"),
    ("overlap", "QUILT_UNSAFE_PREVIOUS_UV"), ("missing", "QUILT_NO_PREVIOUS_UV"),
    ("flat", "QUILT_UNSAFE_PREVIOUS_UV"),
])
def test_a_previous_chart_that_does_not_fit_leaves_the_fill_bit_for_bit(fault, error):
    mesh, solve, _ = _slit_stage()
    new, old = mesh.uv_layers.active, mesh.uv_layers["Old"]
    new.uv[0].vector = (-0., .1 + .2)
    if fault == "torn":
        _put(old, 7, 3, (7.5, .95))
    elif fault == "crossed":
        for item, sound in zip(old.uv, new.uv):
            item.vector = sound.vector
        _slide(old, 0)
    elif fault == "mirrored":
        for item in old.uv:
            item.vector = (-item.vector[0], item.vector[1])
    elif fault == "overlap":  # without pins only the faces say that the banks passed each other
        solve.vertices = ()
        x, y = old.uv[1].vector
        _put(old, 0, 1, (x + .2, y))
    elif fault == "flat":  # a corner of f2 on the diagonal of its quad: every triangle of the map itself is sound
        mesh.vertices[3].co = (2.5, .5, 0.)
        q = measure_quilt_uvs(mesh, solve, {"Q"})[0]["Q"]
        assert q.valid and q.source_degenerate == 1
    fill, source = _stored(new), _stored(old)
    with pytest.raises(ValueError, match=error):
        retain_quilt_uvs(mesh, solve, "Q", "Gone" if fault == "missing" else "Old")
    assert _stored(new) == fill and _stored(old) == source


def test_self_seam_readback_uses_both_face_loops_even_if_one_bank_is_free():
    from scaffold_core.layer_5_runtime.uv_transfer import read_self_seams

    mesh, solve, uv, _ = _stage()
    solve.self_seam_edges = (SelfSeamEdge("c", "e1", "A", ("v1", "v2"), ("f0", "f1")),)
    solve.vertices, solve.vertex_by_face_corner = (), {}
    reading, = read_self_seams(mesh, solve)
    assert reading["initial"] == "PENDING_FILL"
    assert reading["final"] == "MATCH" and reading["uv"] == (1., 1.)
    uv[4].vector = (1., 1.5)
    changed, = read_self_seams(mesh, solve)
    assert changed["uv"] == (1., 1.5) and changed["final"] == "MISMATCH"
    assert changed["initial"] == "PENDING_FILL"
    assert changed["island_id"] == "Q" and changed["patch_id"] == "A" and changed["faces"] == ("f0", "f1")
    assert changed["relative_error"] == pytest.approx(1 / 3)
    solve.self_seam_edges = (SelfSeamEdge("c", "e1", "A", ("v1", "missing"), ("f0", "f1")),)
    missing, = read_self_seams(mesh, solve)
    assert missing["relative_error"] is None and missing["final"] == "MISSING_UV"


def test_readback_refuses_missing_or_unsafe_data():
    mesh, result, uv, triangles = _stage()
    with pytest.raises(ValueError, match="BEVEL_JOIN_MISSING_ISLAND"):
        measure_quilt_uvs(mesh, result, {"other"})
    mesh.vertices[4].co = mesh.vertices[1].co
    assert measure_quilt_uvs(mesh, result, {"Q"})[0]["Q"].source_degenerate > 0
    triangles.pop()
    with pytest.raises(ValueError, match="BEVEL_JOIN_MISSING_TRIANGLES"):
        measure_quilt_uvs(mesh, result, {"Q"})
    uv[0].vector = (nan, 0.)
    with pytest.raises(ValueError, match="BEVEL_JOIN_INVALID_DATA"):
        measure_quilt_uvs(mesh, result, {"Q"})
    mesh.uv_layers.active = None
    with pytest.raises(ValueError, match="BEVEL_JOIN_MISSING_UVS"):
        measure_quilt_uvs(mesh, result, {"Q"})
    mesh.is_editmode = True
    with pytest.raises(ValueError, match="BEVEL_JOIN_EDIT_MODE"):
        measure_quilt_uvs(mesh, result, {"Q"})
