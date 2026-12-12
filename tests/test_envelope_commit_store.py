"""Full COMMIT leases stay readable across publication, eviction and revision changes."""

import pickle
from types import SimpleNamespace

import pytest

from cftuv import envelope_commit_result as records
from cftuv import envelope_content_store as content
from cftuv import envelope_tick_domain as tick
from cftuv.envelope_production_result import deferred_result, lean_result, rebased_result
from cftuv.envelope_view_bytes import TICK_ANSWER_FIELD
from content_fixtures import cold_domain, with_revision
from envelope_fixture_bundles import quad_row_bundle


class _Reader:
    """Wheel-free lease. Only these tests use a pickle in place of CFCB."""

    def __init__(self, identity, payload):
        self.identity = identity
        self.payload = payload
        self.calls = 0

    def read(self):
        self.calls += 1
        return self.payload

    def __reduce__(self):
        raise AssertionError("a process-local lease reached the worker pickle")


def _read_fixture(data, material):
    batch, normals = pickle.loads(data)
    assert all(face.material_id.value == material for face in batch.faces)
    return batch, normals


@pytest.fixture
def sample(monkeypatch):
    monkeypatch.setattr(records, "unpack_rows", _read_fixture)
    source = with_revision(quad_row_bundle(2, lifted_corner=1.0))
    cold, prepared, revision, base = cold_domain(source, 1, {0, 1})
    reference = cold.materialized()
    assert reference.vertex_normals
    request = prepared.compilation.decal_request
    item = SimpleNamespace(
        prepared=SimpleNamespace(commit_material=request.material_policy_id.value),
        inputs=(None, request), patch_id=cold.patch_id, domain_id=cold.domain_id,
    )
    run = SimpleNamespace(
        frame_id=37, revision=revision, request_id=base, density="1", topology_export=None,
        alpha_text="0.25", uv_policy_id=cold.uv_policy_id, topology_law=cold.decal_topology_law, decal_offset="",
    )
    laws = tick.frame_laws(run.alpha_text, run.uv_policy_id, run.topology_law)
    thin = lean_result(reference)
    view = vars(thin).pop("view_bytes")
    frame = SimpleNamespace(frame_id=run.frame_id, laws=laws, view_head=lambda: view[:16], view_bytes=lambda: view)
    vars(thin)[TICK_ANSWER_FIELD] = frame
    labels = (revision, request.decal_request_id.value, cold.domain_id, *laws)
    handle = _Reader((run.frame_id, labels), pickle.dumps((reference.batch, reference.vertex_normals)))
    return reference, handle, lambda: records.committed_result(thin, item, run, handle, frame)


def test_cached_views_and_rebased_copies_do_not_export_a_lease(sample, monkeypatch):
    reference, handle, commit = sample
    monkeypatch.setattr(records, "_portable", lambda *_: pytest.fail("local read went through compression"))
    result = commit()
    assert result.is_materialized and deferred_result(result) is result
    assert result.view is not None and "batch" not in vars(result)
    changed = result.with_changes(placement="cache")
    assert changed.view == result.view
    rebased = rebased_result(changed, view=result.view, certificate=result.parametric)
    assert rebased.lean and rebased.heavy is None
    assert handle.calls == 0
    assert result.content_digest == reference.content_digest
    assert result.batch == reference.batch and result.vertex_normals == reference.vertex_normals
    assert result.materialized() == reference and handle.calls == 1


def test_relabel_on_a_new_revision_remains_exact_after_content_eviction(sample, monkeypatch):
    reference, handle, commit = sample
    monkeypatch.setattr(content, "CONTENT_STORE_RESULT_LIMIT", 1)
    store = content.ContentStoreV1()
    store.register_preparation("domain", object(), reference.labels)
    store.register_result("domain", ("old",), commit())
    kept = store.result("domain", ("old",))
    labels = reference.labels
    assert content.relabel_result(kept, labels.revision, "other", labels.patch_id) is kept
    store.register_result("domain", ("new",), reference)
    assert store.result("domain", ("old",)) is None and handle.calls == 0
    target = ("host-source:changed:row", "request:other", 7)
    assert content.relabel_result(kept, *target) == content.relabel_result(reference, *target)
    assert handle.calls == 1


def test_only_portable_export_compresses_and_all_copies_share_it(sample):
    reference, handle, commit = sample
    result = commit()
    copy = result.with_changes(placement="cache")
    assert handle.calls == 0
    sent = pickle.loads(pickle.dumps(copy))
    assert "batch" not in vars(sent) and "batch" not in vars(result)
    assert type(sent.heavy) is bytes and result.heavy is copy.heavy and result.heavy == sent.heavy
    assert sent == result == reference and handle.calls == 1
    assert records.result_leases([copy, sent]) == [handle]


@pytest.mark.parametrize("wrong", ["frame", "revision", "request", "domain", "width"])
def test_crossed_records_are_rejected_without_reading_their_body(sample, wrong):
    _, handle, commit = sample
    frame, labels = handle.identity
    if wrong == "frame":
        handle.identity = frame + 1, labels
    else:
        position = ("revision", "request", "domain", "width").index(wrong)
        handle.identity = frame, (*labels[:position], "other", *labels[position + 1:])
    with pytest.raises(ValueError, match="NATIVE_COMMIT_FRAME_MISMATCH" if wrong == "frame" else "NATIVE_COMMIT_ROWS_MISMATCH"):
        commit()
    assert handle.calls == 0


@pytest.mark.parametrize("limit, resident", [(1 << 20, True), (0, True), (1 << 20, False)])
def test_native_lease_archive_and_eager_control_match_the_same_full_oracle(monkeypatch, limit, resident):
    from cftuv.envelope_commit_tick import commit_frame
    from cftuv.envelope_engine_session import ResidentDomains, publish_results, release_engine

    module = tick._module()
    if getattr(module, "ENGINE_SESSION_SCHEMA", 0) != 1:
        pytest.skip("requires the EngineSession wheel")
    from test_native_commit_result import ROW, _assert_full_commit, _native_inputs

    monkeypatch.setenv("CFTUV_ENGINE_SESSION", "1")
    monkeypatch.setenv("CFTUV_RESIDENT_RESULTS", str(int(resident)))
    monkeypatch.setenv("CFTUV_PARAMETRIC", "1")
    run, item, oracle, labels = _native_inputs(ROW - 1, 1.0, "0.4")
    engine = ResidentDomains(module, run.revision, 1)
    native = engine.native = module.EngineSessionV1(run.revision, 1, result_limit=limit)
    run.controller = SimpleNamespace(width_engine=engine, width_engine_generation=1)
    assert commit_frame(run, [item]) == []
    result = run.tick_frame[item.domain_id][1]
    before = native.result_stats()
    assert before["resident_bytes"] <= before["peak_bytes"] <= limit
    assert before["published"] == before["exports"] == 0
    assert before["eager"] == int(not resident)
    assert before["evicted"] == int(resident and not limit)
    assert before["encodes"] == int(not resident or not limit)
    assert bool(before["encoded_bytes"]) == bool(before["encodes"])
    assert bool(before["copied_bytes"]) is not resident
    publish_results(run.controller, run)
    assert native.result_stats()["published"] == int(resident)
    assert native.result_stats()["encodes"] == before["encodes"]
    release_engine(run.controller)
    assert native.result_stats()["resident_bytes"] == 0
    assert native.stats()["decode_calls"] == 1
    _assert_full_commit(result, oracle)
    assert native.result_stats()["exports"] == int(resident)
    portable = pickle.loads(pickle.dumps(result.with_changes(labels=labels)))
    assert portable == oracle and portable.heavy == result.heavy
    assert native.stats()["decode_calls"] == 1
    assert native.result_stats()["encodes"] == 1


@pytest.fixture
def native_scene(monkeypatch):
    import io

    from cftuv import envelope_domain_pool as pool
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController
    from cftuv.envelope_production_export import run_production

    if getattr(tick._module(), "ENGINE_SESSION_SCHEMA", 0) != 1:
        pytest.skip("requires the EngineSession wheel")
    monkeypatch.setenv("CFTUV_ENGINE_SESSION", "1")
    monkeypatch.setenv("CFTUV_RESIDENT_RESULTS", "1")

    class ColdPool:
        requested = 2

        def run(self, tasks):
            replies = {task.task_id: pool.read_frame(io.BytesIO(pool.serve_task(task))) for task in tasks}
            return pool.DomainPoolRunV1(replies, self.requested)

    source = with_revision(quad_row_bundle(2, lifted_corner=1.0))
    controller = EnvelopeDebugSessionController()
    keys = dict(source_object_key="object", source_data_key="mesh", density=None)

    def calculate(bundle, width, **options):
        return run_production(controller, bundle, {0, 1}, width, workers=0, **(keys | options))

    def reference(bundle):
        return run_production(EnvelopeDebugSessionController(), bundle, {0, 1}, 0.45, workers=0, kernel_backend="PYTHON", **keys)

    try:
        run_production(controller, source, {0, 1}, 0.25, workers=2, domain_pool=ColdPool(), **keys)
        yield controller, source, calculate, reference
    finally:
        controller.clear()
        pool.STORE.clear()


def test_publish_after_mesh_write_preserves_the_previous_frame_and_relabels_archived_rows(native_scene):
    from threading import Event

    from cftuv.envelope_engine_session import publish_results
    from cftuv.envelope_production_export import ProductionCancelled, PublicationJournal
    from content_equivalence import result_projection
    from content_fixtures import renumbered

    controller, source, calculate, reference = native_scene
    warm = calculate(source, 0.4)
    assert warm.counter("TICK_COMMIT_ANSWERED") == 2
    publish_results(controller, warm)
    native = controller.width_engine.native
    assert native.result_stats()["published_frame"] == warm.frame_id
    previous = controller.content_store.result_count

    journal, cancel = PublicationJournal(), Event()
    cancelled = calculate(source, 0.42, journal=journal, cancel=cancel)
    cancel.set()
    with pytest.raises(ProductionCancelled):
        journal.publish()
    assert native.result_stats()["published_frame"] == warm.frame_id
    assert controller.content_store.result_count == previous

    journal = PublicationJournal()
    accepted = calculate(source, 0.45, journal=journal)
    assert native.result_stats()["published_frame"] == warm.frame_id
    assert controller.content_store.result_count == previous
    journal.publish()
    publish_results(controller, accepted)
    assert native.result_stats()["published_frame"] == accepted.frame_id
    assert controller.content_store.result_count == previous + 2
    assert native.result_stats()["exports"] == native.result_stats()["copied_bytes"] == native.result_stats()["encodes"] == 0

    changed = renumbered(source, {0: 7, 1: 8})
    carried = calculate(changed, 0.45)
    assert carried.counter("PRODUCTION_CONTENT_RELABELED") == 2
    assert native.result_stats()["resident_bytes"] == 0 and native.result_stats()["exports"] == 2
    assert native.stats()["decode_calls"] == 2 and native.stats()["repeat_decodes"] == 0
    originals = reference(source)
    for moved, original, cold in zip(carried.results, originals.results, reference(changed).results, strict=True):
        assert moved == content.relabel_result(original, carried.revision, moved.batch.decal_request_id.value, moved.patch_id)
        assert result_projection(moved) == result_projection(cold)
    assert accepted.results == originals.results
    assert all(item.content_digest for run in (warm, cancelled) for item in run.results)


def test_cache_hits_publish_the_applied_set_even_without_a_new_dispatch(native_scene):
    from cftuv.envelope_engine_session import publish_results

    controller, source, calculate, _ = native_scene
    frames = []
    for width, published in [(0.4, 2), (0.41, 2), (0.4, 2), (0.25, 0)]:
        run = calculate(source, width)
        publish_results(controller, run)
        frames.append(run)
        stats = controller.width_engine.native.result_stats()
        assert stats["published_frame"] == run.frame_id and stats["published"] == published
        assert stats["encodes"] == stats["copied_bytes"] == 0
    assert records.result_leases(frames[0].results) == records.result_leases(frames[2].results)
    assert controller.width_engine.native.stats()["commit_ticks"] == 4


def test_partial_cache_hit_protects_fresh_and_reused_leases(native_scene):
    from cftuv.envelope_engine_session import publish_results

    controller, source, calculate, _ = native_scene
    first = calculate(source, 0.4)
    publish_results(controller, first)
    # Evict just one domain at this width, leaving its preparation in place.
    key = next(key for key, result in controller._production_result_cache.items()
               if result.patch_id == 0 and records.result_leases([result]))
    del controller._production_result_cache[key]
    controller.content_store.clear()
    mixed = calculate(source, 0.4)
    assert mixed.counter("TICK_COMMIT_ANSWERED") == mixed.counter("PRODUCTION_RESULT_CACHE_HIT") == 1
    publish_results(controller, mixed)
    stats = controller.width_engine.native.result_stats()
    assert stats["published"] == 2 and stats["published_frame"] == mixed.frame_id
    assert stats["encodes"] == 0


def test_publication_on_another_object_releases_the_old_revision_without_a_dispatch(native_scene):
    from cftuv.envelope_engine_session import publish_results
    from content_fixtures import renumbered

    controller, source, calculate, _ = native_scene
    first = calculate(source, 0.4)
    publish_results(controller, first)
    native = controller.width_engine.native
    moved = calculate(renumbered(source, {0: 7, 1: 8}), 0.4, source_object_key="other", source_data_key="other_mesh")
    assert moved.counter("PRODUCTION_CONTENT_RELABELED") == 2
    publish_results(controller, moved)
    assert native.stats()["resident"] == native.result_stats()["resident_bytes"] == 0
    assert controller.width_engine is None
    assert all(item.content_digest for item in first.results)

def test_renumbered_patches_move_on_the_current_revision_without_foreign_handles(native_scene, monkeypatch):
    from content_fixtures import renumbered

    monkeypatch.setenv("CFTUV_PLAYBACK", "1")
    controller, source, calculate, _ = native_scene
    options = dict(prepare_playback=True, decal_offset=0.01)
    warm = calculate(source, 0.4, **options)
    assert warm.playback is not None
    changed = renumbered(source, {0: 7, 1: 8})
    for width in (0.4, 0.45, 0.5, 0.4):
        current = calculate(changed, width, **options)
        assert current.playback is not None
        assert current.playback.engine is controller.width_engine
        assert current.playback.engine.revision == current.revision != warm.revision
        assert current.playback.engine.native.stats()["repeat_decodes"] == 0
        _, job = current.playback.native.advance_v1(0.401, True, (1, False, 0, False))
        frame, info, *_ = job.poll_v1(True)
        assert info["domains"] == 2 and info["failure_count"] == 0
        assert not frame.failures_v1()
    assert warm.playback.engine.released
