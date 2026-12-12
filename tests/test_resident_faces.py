"""The face adapter must retain only the final session and publish the fixed copy once."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from cftuv import bevel_faces_blender as policy
from cftuv import envelope_resident_faces as faces
from cftuv.envelope_production_export import ProductionRunV1
from cftuv.envelope_production_mesh import ProductionWriteError
from cftuv.envelope_resident import Complete, FrameSeed, Session


def _run(released, revision, failures):
    native = SimpleNamespace(release=lambda: released.append(revision))
    engine = Session(native, revision, (), 1)
    seed = FrameSeed(engine, SimpleNamespace(failures_v1=lambda: failures), "before", 0.1, 0.005, 1)
    return ProductionRunV1((), revision, True, None, 0.01, resident=Complete(seed, ()))


def test_cuts_see_the_exact_failure_and_retire_only_superseded_sessions(monkeypatch):
    released = []
    first = _run(released, "first", {3: ("DEVELOPABLE_STRETCH_BUDGET_EXCEEDED", "overlap 5 6")})
    last = _run(released, "last", {0: ("SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE", "triangle 2")})
    final_build = SimpleNamespace(plan=SimpleNamespace(cut_edges=(14,)))
    initial_build = SimpleNamespace(with_cuts=lambda ids: final_build if ids == {14} else None)
    nodes = {i: SimpleNamespace(face_indices=(i,)) for i in range(2)}
    final_bundle = SimpleNamespace(patch_graph=SimpleNamespace(nodes=nodes))
    seen = []

    def cuts(_bm, _obj, _bundle, run, origin, _ids):
        (failure,) = run.results
        seen.append((failure.patch_id, failure.outcome, failure.detail))
        if origin:
            return set(), 0
        origin.append(frozenset((0, 1)))
        return {14}, 0

    def analyse(build):
        assert build is final_build and released == ["first"]
        return final_bundle, (7,), last

    monkeypatch.setattr(policy, "_round_cuts", cuts)
    result = faces.split_refused_faces(initial_build, None, None, None, (), first, analyse)
    assert result[:4] == (final_build, final_bundle, (7,), last)
    assert result[4] == policy.PatchSplitV1(1, 2, 1, (("SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE", 1),), 0, 1)
    assert seen == [(3, "DEVELOPABLE_STRETCH_BUDGET_EXCEEDED", "overlap 5 6"), (0, "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE", "triangle 2")]
    assert released == ["first"] and not last.resident.seed.engine.released
    assert last.results == () and first.results == ()


def test_failure_during_reanalysis_releases_the_old_epoch_once(monkeypatch):
    released = []
    first = _run(released, "first", {3: ("DEVELOPABLE_STRETCH_BUDGET_EXCEEDED", "")})
    build = SimpleNamespace(with_cuts=lambda ids: ids)
    monkeypatch.setattr(policy, "_round_cuts", lambda *args: ({14}, 0))

    def failed(_item):
        raise ValueError("BEVEL_SOURCE_REVISION_CHANGED")

    with pytest.raises(ValueError, match="BEVEL_SOURCE_REVISION_CHANGED"):
        faces.split_refused_faces(build, None, None, None, (), first, failed)
    assert released == ["first"]


@pytest.mark.parametrize("count, failures, sources, accept", [
    (2, {}, {7, 11}, True),
    (1, {5: ("PARTIAL", "failed")}, {7, 11}, False),
    (2, {}, {7, 11, 99}, False),
    (0, {3: ("RETRY", "failed")}, {7, 11}, False),
])
def test_strip_retry_requires_all_wings_from_the_original_rails(monkeypatch, count, failures, sources, accept):
    from cftuv import bevel_native

    released = []
    old = _run(released, "original", {0: ("CHART", "unfold")})
    new = _run(released, "new", failures)
    old.resident.seed = replace(old.resident.seed, count=0)
    new.resident.seed = replace(new.resident.seed, count=count)
    original = SimpleNamespace(patch_graph=SimpleNamespace(nodes={0: SimpleNamespace(face_indices=(10, 11))}))
    build = SimpleNamespace(plan="strip", with_cuts=lambda edges: "isolated" if edges == {9} else None)
    monkeypatch.setattr(bevel_native, "passive_cuts", lambda obj, plan, ids: {9} if plan == "strip" and ids == {10, 11} else set())
    result = faces.retry_strip_sides(build, None, original, {7, 11}, old, lambda item: ("retry", sources, new))
    if accept:
        assert result == ("isolated", "retry", sources, new)
        assert released == ["original"]
    else:
        assert result == (build, original, {7, 11}, old)
        assert released == ["new"]


def test_copy_alone_stays_in_mesh_columns_and_out_of_materialized_counts():
    complete = _run([], "revision", {}).resident
    copy = SimpleNamespace(patch_id=2, domain_id="bevel-copy:a", view_bytes=b"copy", spec=SimpleNamespace(boundary={1, 0}), source_normal=(0, 0, 1))
    old = complete.seed
    with pytest.raises(ProductionWriteError) as error:
        faces.attach(complete, copy)
    assert error.value.outcome == "RESIDENT_BEVEL_COPY_UNAVAILABLE"
    assert complete.seed == old and old.engine.bevel_copy is None

    def attach(*args):
        assert args == (2, "bevel-copy:a", b"copy", [0, 1], (0, 0, 1))
        return object(), {"layout_digest": "after", "domains": 0, "bevel": (1, 2, 3)}

    old.native.with_bevel_v1 = attach
    faces.attach(complete, copy)
    assert complete.seed.layout == "after" and complete.seed.count == 0
    assert complete.seed.native is complete.answer[0] and old.engine.bevel_copy is copy
    arrays = SimpleNamespace(domains=(2,), domain_keys=((2, copy.domain_id),), weld_counters=())
    assert faces.complete_arrays(complete, arrays) is arrays
    assert arrays.domains == () and arrays.tick_entries == 0 and arrays.bevel_copy is copy
    assert arrays.domain_keys == ((2, copy.domain_id),) and arrays.source_revision == "revision"
    assert dict(arrays.weld_counters) == {"BEVEL_COPY_RAIL_SPLIT": 1, "BEVEL_COPY_RAIL_SPLIT_REFUSED": 2, "BEVEL_COPY_RAIL_SPLIT_MITER_FALLBACK": 3}
    with pytest.raises(ProductionWriteError) as error:
        faces.complete_arrays(complete, SimpleNamespace(domains=(1,)))
    assert error.value.outcome == "BEVEL_COPY_DOMAIN_MISSING"
