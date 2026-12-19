"""
Layer: tests

Rules:
- Omit only proven zero-area energy terms. Retain the original UV sites.
- Verify stored orientation, support, cut topology and rollback on refusal.
"""

from types import SimpleNamespace as Record

import pytest

from scaffold_core.layer_5_runtime import quilt_fill as fill


def _bridge(axis=None):
    # A zero-area triangle connects three fans, one along each edge.
    xyz = [(0., 0., 0.), (1., 0., 0.), (2., 0., 0.),
           (.5, -1., 0.), (1.5, -1., 0.), (1., 1., 0.)]
    faces = {"f0": (0, 1, 2), "f1": (1, 0, 3), "f2": (2, 1, 4), "f3": (0, 2, 5)}
    tris = dict.fromkeys(faces, ((0, 1, 2),))
    uv = [p[:2] for p in xyz]
    uv[5] = (1., 0. if axis else .125)
    seed = {f: tuple(uv[i] for i in vs) for f, vs in faces.items()}
    pins = tuple(Record(island_id="i", patch_id="p", vertex_id=i, pinned=True) for i in range(5))
    runs = (Record(kind=axis, run_id="r", start=pins[0], end=pins[1], stations=()),) if axis else ()
    snapshot = Record(island_id="i", frame="UNFOLDED", runs=runs, rows_a=(), rows_b=(), ladder_ties=())
    result = Record(assembly=Record(island_by_patch_id={"p": "i"}), patch_by_source_face=dict.fromkeys(faces, "p"),
                    vertices=() if axis else pins, constraints=(snapshot,),
                    vertex_by_face_corner={(f, f"v{i}"): i for f, vs in faces.items() for i in vs})
    return result, faces, xyz, tris, seed


@pytest.mark.parametrize("axis,method", [(None, "LOCAL_FREE"), ("SHARED_B", "SLIDING")])
def test_three_supported_fans_retain_contacts_and_repair_the_last_triangle(axis, method):
    result, faces, xyz, tris, seed = _bridge(axis)
    out, _, reasons = fill.refine_quilts(result, faces, xyz, tris, seed, None)
    assert reasons == {"i": f"{method} SOURCE_ISOLATED 1/4"}
    assert out["f0"] == seed["f0"] and out["f3"][2][1] > .99
    assert all(out[f][:2] == seed[f][:2] for f in faces)
    if not axis:
        assert all(out[f] == seed[f] for f in ("f1", "f2"))
    quality = fill._score(xyz, list(faces.values()), [*out["f0"], *(out[f][2] for f in ("f1", "f2", "f3"))])
    assert quality.triangle_count == 4 and quality.source_degenerate == 1
    assert quality.valid and len(quality.stretches) == 3 and quality.stretch_max < 1.01


def test_conflicting_equality_cannot_move_a_contact():
    args = _bridge("SHARED_A")
    assert fill.refine_quilts(*args, None) == (args[-1], {}, {"i": "ANCHOR_CONFLICT SOURCE_ISOLATED 1/4"})


def test_orientation_fallback_cannot_move_an_isolated_contact():
    result, faces, xyz, tris, _ = _bridge()
    uv = [p[:2] for p in xyz]
    uv[0] = (.5, -1.)
    seed = {f: tuple(uv[i] for i in vs) for f, vs in faces.items()}
    out, _, reasons = fill.refine_quilts(result, faces, xyz, tris, seed, None)
    assert out == seed
    assert reasons == {"i": "SOURCE_CONTACT_MOVED NO_AXES SOURCE_ISOLATED 1/4"}


def test_unsupported_site_cannot_be_removed_with_its_only_triangle():
    result, faces, xyz, tris, seed = _bridge("SHARED_B")
    for face in ("f2", "f3"):
        del faces[face], tris[face], seed[face]
    actual = fill.refine_quilts(result, faces, xyz, tris, seed, None)
    assert actual == (seed, {}, {"i": "SOURCE_DEGENERATE"})


def test_positive_source_sliver_remains_in_the_energy():
    result, faces, xyz, tris, seed = _bridge("SHARED_B")
    xyz[1] = (1., -2.**-24, 0.)
    out, _, reasons = fill.refine_quilts(result, faces, xyz, tris, seed, None)
    assert reasons == {"i": "SLIDING"}
    assert fill._score(xyz, [faces["f0"]], out["f0"]).valid


def test_unanchored_component_keeps_the_fill():
    result, faces, xyz, tris, seed = _bridge("SHARED_B")
    faces["other"] = (0, 3, 5)
    tris["other"] = ((0, 1, 2),)
    result.patch_by_source_face["other"] = "p"
    seed["other"] = ((3., 0.), (4., 0.), (4., 1.))
    actual = fill.refine_quilts(result, faces, xyz, tris, seed, None)
    assert actual == (seed, {}, {"i": "SOURCE_DEGENERATE MISSING_GAUGE"})


@pytest.mark.parametrize("failure", ["STORED_QUALITY", "CUT_CHANGED"])
def test_recheck_all_stored_triangles_and_original_cut_after_isolation(failure):
    *args, seed = _bridge("SHARED_B")

    def place(data):
        if data == seed:
            return data, {}
        if failure == "CUT_CHANGED":
            return dict(data, f3=((.0625, 0.), *data["f3"][1:])), {}
        return dict(data, f3=(*data["f3"][:2], (1., -1.))), {}

    assert fill.refine_quilts(*args, seed, place) == (seed, {}, {"i": f"{failure} SLIDING SOURCE_ISOLATED 1/4"})


def test_recheck_rounding_sensitive_tips_after_the_definite_inversion():
    step = 2.**-23
    xyz = [(i, 1. + step*k, 0.) for i, k in enumerate((0, 2, 2, 3, 3, 3, 4))] + [(9., 1.25, 0.)]
    uv = [(0., .9375)] + [(i, 1. + step*k) for i, k in enumerate((0, -1, 0, 1, -1, -1), 1)] + [(9., 1.25)]
    tris = ((1, 2, 3), (7, 0, 1), (4, 5, 6), (7, 1, 3), (3, 4, 6), (3, 6, 7))
    before = fill._score(xyz, tris, uv)
    assert before.flipped == 2
    assert {fill._uncertain_tip(xyz, tris[k]) for k in fill._flips(uv, tris)} == {None, 4}
    for keep in (True, False):
        assert fill._restore_orientation(xyz, tris, uv, keep_middle=keep) is None
    out, after = fill._best_orientation(xyz, tris, uv, before, [1.] * len(tris))
    assert fill._score(xyz, tris, out) == after
    assert after.valid and after.stretch_max < before.stretch_max
