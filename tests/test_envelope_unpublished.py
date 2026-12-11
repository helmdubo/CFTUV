"""Full paused COMMIT. Only the accepted mesh write may publish its cache transitions."""

from threading import Event

import pytest

from cftuv import envelope_content_store as content
from cftuv import envelope_debug_session as session
from cftuv import envelope_production_export as production
from cftuv import envelope_snap_retry as retry
from cftuv.envelope_production_export import ProductionCancelled, PublicationJournal
from cftuv.envelope_snapshot_byte_check import SnapshotByteCheckPlanV1
from content_fixtures import InProcessPool, renumbered, with_revision
from envelope_fixture_bundles import quad_row_bundle


@pytest.fixture
def scene():
    return session.EnvelopeDebugSessionController(), with_revision(quad_row_bundle(2))


def _press(scene, width=0.25, journal=None, pool=None, **kwargs):
    controller, bundle = scene
    return production.run_production(
        controller, bundle, {0, 1}, width, source_object_key="object", source_data_key="mesh",
        density=None, kernel_backend="PYTHON", domain_pool=pool, journal=journal, **kwargs,
    )


def _visible(controller):
    store = controller.content_store
    return (
        tuple((k, id(v)) for k, v in controller._production_result_cache.items()),
        tuple(controller._content_bindings.items()), tuple(store._entries),
        tuple((k, s, id(store._entries[k].results[s])) for k, s in store._recent),
    )


def _hits(run):
    return run.counter(production.PRODUCTION_RESULT_CACHE_HIT), run.counter(production.PRODUCTION_RESULT_CACHE_MISS)


def test_a_resumed_drag_interrupts_the_scan_before_the_next_patch(scene, monkeypatch):
    from cftuv import envelope_production_scan as scan

    _press(scene)
    before = _visible(scene[0])
    cancel, seen = Event(), []
    entry = scan._Scan.entry

    def first(self, patch):
        seen.append(patch)
        value = entry(self, patch)
        cancel.set()
        return value

    monkeypatch.setattr(scan._Scan, "entry", first)
    with pytest.raises(ProductionCancelled):
        _press(scene, 0.32, PublicationJournal(), cancel=cancel)
    assert len(seen) == 1 and _visible(scene[0]) == before


def test_cold_and_warm_commit_keep_the_previous_answers_and_lru_until_publication(scene, monkeypatch):
    controller, _ = scene
    monkeypatch.setattr(session, "PRODUCTION_RESULT_CACHE_LIMIT", 3)
    monkeypatch.setattr(content, "CONTENT_STORE_RESULT_LIMIT", 3)
    pool = InProcessPool()
    journal = PublicationJournal()
    old = _visible(controller)
    cold = _press(scene, journal=journal, pool=pool)
    assert _hits(cold) == (0, 2)
    assert cold.counter(production.PRODUCTION_CONTENT_REGISTERED) == 2
    assert _visible(controller) == old
    journal.publish()
    assert controller.production_result_count == controller.content_store.result_count == 2
    with pytest.raises(RuntimeError):
        journal.publish()
    old = _visible(controller)
    journal = PublicationJournal()
    newer = _press(scene, 0.35, journal)
    assert _hits(newer) == (0, 2)
    assert _visible(controller) == old
    assert _hits(_press(scene)) == (2, 0)
    journal.publish()
    assert controller.production_result_count == controller.content_store.result_count == 3
    hit = _press(scene, 0.35)
    assert _hits(hit) == (2, 0)
    assert newer.results == hit.results
    assert all(result.batch is not None and result.content_digest for result in cold.results)


def test_cache_hits_do_not_thaw_the_published_result_or_change_recency(scene):
    controller, _ = scene
    _press(scene, pool=InProcessPool())
    _press(scene, 0.35)
    old = _visible(controller)
    first = next(iter(controller._production_result_cache.values()))
    assert first.heavy and "batch" not in vars(first)
    journal = PublicationJournal()
    cached = _press(scene, journal=journal)
    assert _hits(cached) == (2, 0)
    assert cached.results[0].batch is not None
    assert "batch" not in vars(first)
    assert _visible(controller) == old
    journal.publish()
    assert _visible(controller) != old


@pytest.mark.parametrize("stop", ["error", "cancel", "superseded", "reset"])
def test_failed_and_cancelled_commits_cannot_publish_partial_work(scene, monkeypatch, stop):
    controller, _ = scene
    _press(scene)
    old = _visible(controller)
    journal, cancel = PublicationJournal(), Event()
    ordinary = production._production_run

    def after_dispatch(*args, **kwargs):
        if stop == "error":
            raise RuntimeError("assembly failed")
        if stop == "cancel":
            cancel.set()
        return ordinary(*args, **kwargs)

    monkeypatch.setattr(production, "_production_run", after_dispatch)
    if stop in {"error", "cancel"}:
        with pytest.raises(ProductionCancelled if stop == "cancel" else RuntimeError):
            _press(scene, 0.35, journal, cancel=cancel)
    else:
        _press(scene, 0.35, journal, cancel=cancel)
        if stop == "reset":
            controller.clear()
            old = _visible(controller)
        else:
            cancel.set()
    with pytest.raises(RuntimeError):
        journal.publish()
    assert _visible(controller) == old


def test_retry_publishes_both_raw_answers_under_their_own_keys_and_never_caches_exceptions(scene, monkeypatch):
    controller, _ = scene
    calls = []
    lottery = "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE"

    def refuse(patch, domain, *_args, **_kwargs):
        calls.append(patch)
        outcome = production.OUTCOME_DOMAIN_RAISED if patch == 1 else lottery if calls.count(0) == 1 else "SECOND_REFUSAL"
        return production._refusal(patch, domain, outcome, "cause")

    monkeypatch.setattr(production, "produce_domain", refuse)
    journal = PublicationJournal()
    run = _press(scene, journal=journal)
    assert run.counter(retry.SNAP_RETRY_ATTEMPTED) == run.counter(retry.SNAP_RETRY_REFUSED_AGAIN) == 1
    assert lottery in run.results[0].detail and run.results[0].outcome == "SECOND_REFUSAL"
    assert controller.production_result_count == controller.content_store.result_count == 0
    journal.publish()
    results = list(controller._production_result_cache.items())
    assert [v.outcome for _, v in results] == [lottery, "SECOND_REFUSAL"]
    assert [v.detail for _, v in results] == ["cause", "cause"]
    assert results[0][0][0] != results[1][0][0]
    repeated = _press(scene)
    assert _hits(repeated) == (1, 1)
    assert repeated.results == run.results
    assert calls == [0, 1, 0, 1]


def test_carry_from_another_revision_publishes_moved_labels_only_to_the_revision_cache(scene):
    controller, bundle = scene
    _press(scene, pool=InProcessPool())
    moved = renumbered(bundle, {0: 7, 1: 8})
    with pytest.raises(ProductionCancelled):
        _press((controller, moved), journal=PublicationJournal())
    assert controller.production_result_count == 2
    controller.get_topology_export(moved, "object", "mesh")
    old = _visible(controller)
    journal = PublicationJournal()
    carried = _press((controller, moved), journal=journal)
    assert carried.counter(production.PRODUCTION_CONTENT_RELABELED) == 2
    assert _hits(carried) == (2, 0)
    assert _visible(controller) == old
    journal.publish()
    assert _visible(controller)[3] == old[3]
    assert {v.labels.patch_id for v in controller._production_result_cache.values()} == {7, 8}
    assert all(v.labels.revision == carried.revision and v.batch is not None for v in carried.results)
    assert _hits(_press((controller, moved))) == (2, 0)


def test_content_hit_in_the_same_revision_waits_for_publish(scene):
    controller, bundle = scene
    _press(scene, pool=InProcessPool())
    controller.get_topology_export(with_revision(bundle, digest="temporary"), "object", "mesh")
    controller.get_topology_export(bundle, "object", "mesh")
    old = _visible(controller)
    journal = PublicationJournal()
    hit = _press(scene, journal=journal)
    assert _hits(hit) == (2, 0) and hit.counter(production.PRODUCTION_CONTENT_RESULT_REUSED) == 2
    assert _visible(controller) == old
    journal.publish()
    assert controller.production_result_count == 2


def test_first_press_deferred_byte_check_declines_only_worker_exports(scene, monkeypatch):
    pool = InProcessPool()
    pool.run_idle = pytest.fail
    deferred = SnapshotByteCheckPlanV1("sample", first_press=True, defer=True)
    monkeypatch.setattr(production, "resolve_plan", lambda *a, **k: deferred)
    with pytest.raises(ProductionCancelled, match="SNAPSHOT_BYTE_CHECK_DEFERRED"):
        _press(scene, journal=PublicationJournal(), pool=pool)
    assert pool.kinds == []
    controller, _ = scene
    assert controller.production_result_count == controller.content_store.result_count == 0
    _press(scene)
    journal = PublicationJournal()
    assert _hits(_press(scene, 0.35, journal, pool=pool)) == (0, 2)
    journal.publish()
    assert _hits(_press(scene, 0.35)) == (2, 0)


def test_failed_relabel_does_not_remove_the_source_before_the_fresh_answer_is_accepted(scene, monkeypatch):
    controller, bundle = scene
    _press(scene, pool=InProcessPool())
    moved = renumbered(bundle, {0: 7, 1: 8})
    controller.get_topology_export(moved, "object", "mesh")
    previous = _visible(controller)
    previous_answers = [v for entry in controller.content_store._entries.values() for v in entry.results.values()]

    def failed(*args):
        raise production.ContentRelabelFailed("unmappable token")

    monkeypatch.setattr(production, "carried_to_run", failed)
    journal = PublicationJournal()
    run = _press((controller, moved), journal=journal)
    assert run.counter(production.PRODUCTION_CONTENT_RELABEL_FAILED) == 2
    assert all(result.is_materialized for result in run.results)
    assert _visible(controller) == previous
    assert all(controller.content_store.holds(answer) for answer in previous_answers)
    journal.publish()
    assert not any(controller.content_store.holds(answer) for answer in previous_answers)
    assert all(answer.batch is not None for answer in previous_answers)
    assert controller.production_result_count == 2


def test_changed_width_on_carried_preparations_keeps_both_label_sets(scene):
    controller, bundle = scene
    _press(scene, pool=InProcessPool())
    moved = renumbered(bundle, {0: 7, 1: 8})
    controller.get_topology_export(moved, "object", "mesh")
    previous = _visible(controller)
    journal = PublicationJournal()
    run = _press((controller, moved), 0.35, journal)
    assert run.counter(production.PRODUCTION_CONTENT_PREPARATION_REUSED) == 2
    assert run.counter(production.PRODUCTION_CONTENT_RELABELED) == 2
    assert _hits(run) == (0, 2)
    assert _visible(controller) == previous
    journal.publish()
    assert controller.content_store.result_count == 4
    assert {v.labels.patch_id for entry in controller.content_store._entries.values() for v in entry.results.values()} == {0, 1}
    assert {v.labels.patch_id for v in controller._production_result_cache.values()} == {7, 8}
    assert _hits(_press((controller, moved), 0.35)) == (2, 0)
