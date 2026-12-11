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
    assert bool(before["copied_bytes"]) is not resident
    publish_results(run.controller, run)
    assert native.result_stats()["published"] == int(resident and bool(limit))
    release_engine(run.controller)
    assert native.result_stats()["resident_bytes"] == 0
    assert native.stats()["decode_calls"] == 1
    _assert_full_commit(result, oracle)
    assert native.result_stats()["exports"] == int(resident)
    portable = pickle.loads(pickle.dumps(result.with_changes(labels=labels)))
    assert portable == oracle and portable.heavy == result.heavy
    assert native.stats()["decode_calls"] == 1
