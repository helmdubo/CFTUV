"""The production frame boundary is immutable, cancellable and independent of Python domain packets."""

import json
import pickle
from types import SimpleNamespace

import pytest

from cftuv import envelope_engine_session as engine
from cftuv import envelope_tick_domain as tick
from cftuv import envelope_width_playback as playback
from cftuv.envelope_debug_session import EnvelopeDebugSessionController


@pytest.fixture
def scene(monkeypatch):
    from cftuv.envelope_commit_tick import commit_frame
    from cftuv.envelope_production_mesh import weld_law_of
    from test_native_commit_result import _native_inputs

    module = tick._module()
    if not hasattr(module, "PlaybackV1"):
        pytest.skip("requires PlaybackV1")
    monkeypatch.setenv("CFTUV_ENGINE_SESSION", "1")
    monkeypatch.setenv("CFTUV_RESIDENT_RESULTS", "1")
    monkeypatch.setenv("CFTUV_PARAMETRIC", "1")
    run, item, _, _ = _native_inputs(0, 0.0, "0.25")
    run.controller = EnvelopeDebugSessionController()
    assert commit_frame(run, [item]) == []
    result = run.tick_frame[item.domain_id][1]
    host = run.controller.width_engine
    key = host.key_of(tick.side_of(item.prepared))
    inputs = [(key, None, result, vars(result)["view_bytes"])]
    policy = run.uv_policy_id, run.topology_law, tick.lift_law(), run.decal_offset or ""
    native, layout, count = module.PlaybackV1.seed_v1(host.native, inputs, 0.25, 0.0, weld_law_of([result]), policy, 2)
    assert layout and count == 1 and not native.failures_v1()
    try:
        yield native, host, run.controller
    finally:
        engine.release_engine(run.controller)


def test_motion_and_crossing_never_need_python_domain_records_or_serialization(scene, monkeypatch):
    from cftuv.envelope_width_preview_model import DomainSampleV1
    from cftuv.envelope_production_result import ProductionDomainResultV1

    native, host, _ = scene
    def forbidden(*args, **kwargs):
        raise AssertionError("per-domain construction or transport in a frame")

    with monkeypatch.context() as guard:
        for codec in (json, pickle):
            guard.setattr(codec, "dumps", forbidden)
            guard.setattr(codec, "loads", forbidden)
        for cls in (DomainSampleV1, ProductionDomainResultV1):
            guard.setattr(cls, "__init__", forbidden)
        frame = native
        for event, width in enumerate((0.249, 0.36, 0.249, 0.25), 1):
            (xyz, uv, _, _), ticket = frame.advance_v1(width, True, (event, True, 2, False))
            assert isinstance(xyz, bytes) and isinstance(uv, bytes)
            frame, info, exact, textures, owners, _ = ticket.poll_v1(True)
            assert info["event"] == event and info["alpha"] == width
            assert "failures" not in info and info["failure_count"] == 0
            assert isinstance(info["trust_events"], dict)
            assert all(isinstance(buffer, bytes) for buffer in (exact, textures, owners))
    assert host.native.stats()["decode_calls"] == 1
    assert host.native.stats()["repeat_decodes"] == host.native.result_stats()["encodes"] == 0


def test_cancel_stale_order_and_release_cannot_overwrite_a_displayed_frame(scene):
    native, _, controller = scene
    before = native.advance_v1(0.25, True)[0]
    _, ticket = native.advance_v1(0.26, True, (1, False, 0, False))
    ticket.cancel()
    with pytest.raises(RuntimeError, match="SUPERSEDED"):
        ticket.poll_v1(True)
    _, fresh = native.advance_v1(0.27, False, (2, False, 0, True), False)
    frame = fresh.poll_v1(True)[0]
    _, stale = frame.advance_v1(0.26, False, (2, False, 0, True))
    with pytest.raises(RuntimeError, match="SUPERSEDED"):
        stale.poll_v1(True)
    checked, deviation, _ = native.checked_against_v1(frame)
    assert deviation[0] == 0.25
    assert checked is not native and native.advance_v1(0.25, True)[0] == before
    engine.release_engine(controller)
    with pytest.raises(RuntimeError):
        checked.advance_v1(0.25, True)


def test_one_render_offers_the_matching_exact_job_without_resubmission():
    starts = []
    def advance(width, coherent, order, render):
        starts.append((width, coherent, order, render))
        return "preview", SimpleNamespace(cancel=lambda: None)

    base = SimpleNamespace()
    seed = SimpleNamespace(native=SimpleNamespace(advance_v1=advance), engine=SimpleNamespace(released=False))
    drag = playback.Drag(base, seed, True)
    request = SimpleNamespace(sequence=4, alpha=0.25, payload=SimpleNamespace(workers=12, stream=True))
    assert drag.advance(0.25, request, True) == "preview"
    job = drag.take(request, "context")
    assert len(starts) == 1 and job.event == 1
    assert job.context == "context" and drag.offered is None
    controller = SimpleNamespace(width_playback=drag, width_displayed=base, width_engine=seed.engine)
    assert playback.current(controller) is drag
    controller.width_displayed = object()
    assert playback.valid(controller, request, job) == "PLAYBACK_BASE_CHANGED"
    playback.end(controller)
    assert controller.width_playback is None


def test_validity_rechecks_source_and_mesh_identity_after_the_worker_finishes(monkeypatch):
    import sys
    from cftuv import envelope_production_mesh as meshes, envelope_width_live as live
    from cftuv.envelope_production_result import REFRESH_LEAN

    source = object()
    context = SimpleNamespace(scene=SimpleNamespace())
    monkeypatch.setitem(sys.modules, "bpy", SimpleNamespace(context=context, data=SimpleNamespace(objects={"source": source})))
    monkeypatch.setattr(meshes, "find_decal_object", lambda source: object())
    record = SimpleNamespace(mesh_digest="R")
    job = playback.FrameJob(None, None, None, 1)
    job.context = live._JobContextV1(record, False, objects=(1, 2, 3, 4))
    controller = SimpleNamespace(width_build=record, width_drag_active=True)
    request = SimpleNamespace(payload=SimpleNamespace(source_name="source", grade=REFRESH_LEAN, destination=None))
    monkeypatch.setattr(live, "_source_digest", lambda controller, source: "R2")
    assert live._validity(controller, request, job) == live.SOURCE_CHANGED
    monkeypatch.setattr(live, "_source_digest", lambda controller, source: "R")
    monkeypatch.setattr(live, "_identities", lambda *args: (1, 2, 3, 5))
    assert live._validity(controller, request, job) == "WIDTH_TARGET_REPLACED"
