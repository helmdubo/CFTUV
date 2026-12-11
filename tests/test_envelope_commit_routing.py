"""Full native confirmations publish only results accepted in the current run."""

from types import SimpleNamespace

import pytest

from cftuv import envelope_commit_tick as commit
from cftuv.envelope_lazy_preparation import LazyPreparationV1
from cftuv.envelope_production_result import ProductionCancelled
from cftuv.envelope_tick_domain import frame_laws


def _item(domain, wire=b"wire"):
    prepared = LazyPreparationV1(b"preparation", "worker-key", (), wire, commit_material="metal")
    prepared.cache_key = ("source", domain, frozenset())
    return SimpleNamespace(domain_id=domain, patch_id=1, prepared=prepared, carried=None,
                           inputs=(object(), object()), result_key=(prepared.cache_key, "width"),
                           labeling=None, reuse="", selected=frozenset())


def _run():
    return SimpleNamespace(backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None,
                           frame_id=7, revision="source", uv_policy_id="uv", topology_law="topology",
                           decal_offset="0.005", alpha_text="0.3", tick_frame={}, profile=None, cancel=None)


def _enable(monkeypatch, run, answer):
    from cftuv import envelope_commit_result

    monkeypatch.setenv("CFTUV_DOMAIN_TOPOLOGY_BACKEND", "NATIVE")
    tick = commit.tick
    module = SimpleNamespace(tick_commit_batch_v1=object())
    monkeypatch.setattr(tick, "tick_route", lambda run: "")
    monkeypatch.setattr(tick, "_batch_module", lambda: module)
    monkeypatch.setattr(tick, "policy_decline", lambda *args: "")
    monkeypatch.setattr(tick, "_frame_of", lambda *args: run.frame_id)
    monkeypatch.setattr(tick, "tick_threads", lambda profile: 1)
    monkeypatch.setattr(tick, "_batch_answers", answer)
    monkeypatch.setattr(tick, "_settled", lambda mod, run, batch, answers: [(SimpleNamespace(is_materialized=True), "")] * len(batch))
    def admit(thin, item, run, heavy, frame):
        if heavy == b"moved":
            raise ValueError("wrong source")
        return heavy
    monkeypatch.setattr(envelope_commit_result, "committed_result", admit)


def test_full_batch_keeps_named_fallbacks_independent_of_valid_neighbors(monkeypatch):
    run = _run()
    entries = [_item("missing", None), _item("valid"), _item("stale"), _item("foreign"), _item("refused")]
    laws = frame_laws(run.alpha_text, run.uv_policy_id, run.topology_law, run.decal_offset)
    def answer(module, run, batch, *args, **kwargs):
        assert [entry.domain_id for entry, _, _ in batch] == ["valid", "stale", "foreign", "refused"]
        return [(None, SimpleNamespace(laws=laws, frame_id=frame), "", "", heavy)
                for frame, heavy in ((7, b"full"), (8, b"old"), (7, b"moved"))] + [(None, None, "AT_WIDTH:unsupported", "", None)]
    _enable(monkeypatch, run, answer)
    assert commit.commit_frame(run, entries) == [entries[0], *entries[2:]]
    assert run.tick_frame == {"valid": (entries[1].prepared, b"full")}


def test_mixed_materialization_order_uses_full_reference(monkeypatch):
    run = _run()
    entries = [_item("domain")]
    _enable(monkeypatch, run, lambda *args, **kwargs: pytest.fail("mixed order entered full Rust batch"))
    monkeypatch.setenv("CFTUV_MATERIALIZE_W1_BACKEND", "PYTHON")
    assert commit.commit_frame(run, entries) is entries and not run.tick_frame


def test_cancelled_full_batch_publishes_no_results(monkeypatch):
    from threading import Event
    run = _run()
    run.cancel = Event()
    def answer(*args, **kwargs):
        run.cancel.set()
        return []
    _enable(monkeypatch, run, answer)
    with pytest.raises(ProductionCancelled):
        commit.commit_frame(run, [_item("domain")])
    assert not run.tick_frame
