"""Переиспользование открытых подготовок для точного тика, паузы и подтверждения."""

import gc
from types import SimpleNamespace

import pytest

from cftuv import envelope_engine_session as engine
from cftuv import envelope_tick_domain as tick
from cftuv.envelope_debug_session import EnvelopeDebugSessionController
from cftuv.envelope_production_result import ProductionCancelled


class _Slots:
    def __init__(self, revision, generation):
        self.source_revision = revision
        self.generation = generation
        self.keys = set()
        self.calls = []
        self.released = False
        self.cancelled = False

    def open_v1(self, rows, *, threads, cancel):
        assert all(isinstance(wire, bytes) for _, wire in rows)
        self.calls.append(rows)
        self.keys.update(key for key, _ in rows)
        if cancel:
            raise ProductionCancelled("interrupted")
        return [object() for _ in rows]

    def drop_v1(self, keys):
        self.keys.difference_update(keys)

    def cancel(self):
        self.cancelled = True

    def release(self):
        self.released = True
        self.keys.clear()


@pytest.fixture
def session(monkeypatch):
    monkeypatch.setenv("CFTUV_ENGINE_SESSION", "1")
    controller = EnvelopeDebugSessionController()
    run = SimpleNamespace(controller=controller, revision="test", cancel=None, profile=None)
    module = SimpleNamespace(ENGINE_SESSION_SCHEMA=1, EngineSessionV1=_Slots)

    def bind(side, *, cancel=False):
        batch = [(SimpleNamespace(domain_id="D"), side, side.handle or side.wire)]
        current = engine.bind_resident(module, run, batch, 1, cancel)
        assert batch[0][-1] is side.handle
        return current.native

    return run, bind


def test_cancelled_open_keeps_the_key_and_the_same_side_is_released_on_reset(session):
    run, bind = session
    side = tick.DomainTickV1(b"one")
    with pytest.raises(ProductionCancelled):
        bind(side, cancel=True)
    first = bind(side)
    assert bind(side) is first
    assert len(first.calls) == 2 and first.calls[0] == first.calls[1]
    run.revision = "other"
    second = bind(side)
    assert second.generation > first.generation and first.released and first.cancelled
    assert not first.keys and second.keys
    run.controller.clear()
    assert second.released and side.handle is None and run.controller.width_engine is None


def test_previously_standalone_side_opens_from_wire_and_replaces_the_old_handle(session):
    _, bind = session
    side = tick.DomainTickV1(b"existing")
    old = side.handle = object()
    current = bind(side)
    assert side.handle is not old and current.calls[0][0][1] == b"existing"


def test_retiring_an_engine_disconnects_eviction_observers_of_live_preparations(session):
    run, bind = session
    held = [tick.DomainTickV1(b"held") for _ in range(16)]
    for _ in range(100):
        for side in held:
            bind(side)
        old = run.controller.width_engine
        observers = [binding.finalizer for binding in old._sides.values()]
        engine.release_engine(run.controller)
        assert not any(f.alive for f in observers)
        assert not old._evicted


def test_eviction_of_preparations_frees_native_slots_across_repeated_sweeps(session):
    _, bind = session
    kept = tick.DomainTickV1(b"kept")
    current = bind(kept)
    for _ in range(3):
        other = tick.DomainTickV1(b"temporary")
        bind(other)
        assert len(current.keys) == 2
        del other
        gc.collect()
        bind(kept)
        assert len(current.keys) == 1


@pytest.mark.parametrize("threads", [1, 12])
def test_a_commit_reuses_the_prepared_domain_but_not_the_drag_certificate_history(monkeypatch, threads):
    from cftuv.envelope_commit_tick import commit_frame
    from test_native_commit_result import _assert_full_commit, _native_inputs

    module = tick._module()
    if getattr(module, "ENGINE_SESSION_SCHEMA", 0) != 1:
        pytest.skip("requires EngineSessionV1")
    monkeypatch.setenv("CFTUV_ENGINE_SESSION", "1")
    monkeypatch.setenv("CFTUV_RESIDENT_RESULTS", "1")
    monkeypatch.setenv("CFTUV_PARAMETRIC", "1")
    monkeypatch.setattr(tick, "tick_threads", lambda profile: threads)
    run, item, oracle, _ = _native_inputs(0, 0.0, "0.25")
    run.controller = EnvelopeDebugSessionController()
    side = tick.side_of(item.prepared)
    batch = [(item, side, side.wire)]
    native = engine.bind_resident(module, run, batch, threads, None).native
    for text in ("0.249979", "0.250021", "0.25", "0.249979"):
        data, reason = side.handle.tick(text, run.uv_policy_id, run.topology_law, tick.lift_law(), run.decal_offset or "")
        assert data is not None, reason
    assert commit_frame(run, [item]) == []
    result = run.tick_frame[item.domain_id][1]
    engine.publish_results(run.controller, run)
    assert native.stats()["decode_calls"] == 1
    assert native.stats()["commit_ticks"] == 1 and native.stats()["drag_ticks"] == 4
    assert native.result_stats()["copied_bytes"] == native.result_stats()["exports"] == 0
    assert native.result_stats()["published_frame"] == run.frame_id
    run.controller.clear()
    assert side.handle is None
    _assert_full_commit(result, oracle)
