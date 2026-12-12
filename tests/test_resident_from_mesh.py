"""The normal button and width scheduler must not need the reference conveyor."""

import ast
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

from cftuv import analysis_source_buffers as source, envelope_resident as resident
from cftuv import envelope_width_live as live, envelope_width_mesh_preview as preview
from cftuv.envelope_alpha_preview import PreviewUnavailable
from cftuv.envelope_debug_session import EnvelopeDebugSessionController


def _mesh():
    return source.SourceBuffers(
        "quad", np.array([0, 0, 0, 2, 0, 0, 2, 2, 0, 0, 2, 0], dtype=np.float32),
        np.array([0, 1, 1, 2, 2, 3, 3, 0], dtype=np.int32), np.zeros(4, dtype=np.uint8),
        np.arange(4, dtype=np.int32), np.zeros(1, dtype=np.int32), np.array([4], dtype=np.int32),
    )


def _forbidden(*args, **kwargs):
    pytest.fail("a resident operation entered the reference conveyor")


def test_incompatible_native_build_and_explicit_reference_are_distinct(monkeypatch):
    for name in ("CFTUV_PLAYBACK", "CFTUV_ENGINE_SESSION", "CFTUV_RESIDENT"):
        monkeypatch.delenv(name, raising=False)
    monkeypatch.setattr(resident.tick, "_module", lambda: NS(PlaybackV1=NS()))
    assert resident.reference_reason("NATIVE") == "NATIVE_SESSION_UNAVAILABLE"
    assert resident.reference_reason("PYTHON") == "REFERENCE_REQUESTED"
    monkeypatch.setattr(resident.tick, "_module", lambda: NS(PlaybackV1=NS(from_mesh_v1=_forbidden)))
    assert resident.direct("NATIVE")
    monkeypatch.setenv("CFTUV_RESIDENT", "0")
    assert resident.reference_reason("NATIVE") == "RESIDENT_DISABLED"


@pytest.fixture
def button(monkeypatch):
    from cftuv import envelope_production_export as export, envelope_domain_pool as pool
    from cftuv.envelope_production_result import ProductionDomainResultV1

    if not resident.direct("NATIVE"):
        pytest.skip("requires PlaybackV1.from_mesh_v1")
    monkeypatch.setattr(source, "read_source_buffers", lambda obj: _mesh())
    for owner, name in [(export, "run_production"), (pool, "get_domain_pool"), (pool, "peek_domain_pool"),
                        (ProductionDomainResultV1, "__init__"), (resident, "cold")]:
        monkeypatch.setattr(owner, name, _forbidden)
    monkeypatch.setattr(live, "_identities", lambda *args: (1, 2, 3, 4, None))
    obj = NS(name="quad")
    settings = NS(envelope_debug_alpha=0.25, envelope_debug_fan_density="1", envelope_debug_max_stretch=20,
                  envelope_debug_dissolve_uv_tolerance=0.390625)
    controller = EnvelopeDebugSessionController()
    engines = []

    def make(*, face_build=None, cancel=None):
        bundle, run = resident.from_mesh(controller, obj, [0, 2], settings, NS(offset=0.02), face_build=face_build, cancel=cancel)
        engines.append(run.resident.seed.engine)
        return bundle, run

    yield controller, make
    for engine in engines:
        if not engine.released:
            engine.release()


@pytest.mark.parametrize("threads", [1, 12])
def test_direct_button_and_commit_need_neither_pool_nor_python_domains(button, monkeypatch, threads):
    controller, make = button
    monkeypatch.setenv("CFTUV_TICK_THREADS", str(threads))
    bundle, run = make()
    assert run.results == () and bundle.request_id and run.resident.seed.engine.threads == threads
    record = live.remember_build(controller, "quad", bundle, run, source_object_key=1, source_data_key=2,
                                 selected=(0, 2), density="1", stretch_percent=20, width=0.25)
    key = preview.sample_key(record, 0.02)
    initial = run.resident.display(key)
    preview.note_button_display(controller, initial)
    assert initial.info["domains"] == 1
    assert "CONVEYOR_ARRIVAL_LAWS" in initial.info["conveyor"]
    monkeypatch.setattr(live, "_checked_objects", lambda *args: (record, None, None))
    request = NS(alpha=0.5, payload=NS(grade=live.REFRESH_COMMIT, offset=0.02))
    job = live._begin(controller, request)
    job.join()
    confirmed = job.result()
    assert not job.valid(controller, 0.5)
    assert confirmed.sample.alpha == 0.5 and confirmed.sample.info["reason"] == "COMMIT"
    assert confirmed.arrays.face_count and confirmed.sample.image.edge_buffers
    assert controller.width_engine.committed is initial
    assert job.valid(controller, 0.6) == "PLAYBACK_EVENT_CHANGED"
    old = controller.width_mesh_owner
    controller.width_mesh_owner = object()
    assert job.valid(controller, 0.5) == "WIDTH_DISPLAY_CHANGED"
    controller.width_mesh_owner = old
    controller.width_engine_generation += 1
    assert job.valid(controller, 0.5) == "WIDTH_GENERATION_CHANGED"
    stats = controller.width_engine.native.stats()
    assert not any(stats[name] for name in ("decode_calls", "wire_bytes", "warm_replays", "repeat_decodes"))
    held = confirmed.sample.positions.tobytes()
    controller.width_engine.release()
    assert held == confirmed.sample.positions.tobytes()
    assert controller.width_engine.committed is None
    with pytest.raises(PreviewUnavailable, match="WIDTH_GENERATION_CHANGED"):
        live._begin(controller, request)
    controller.width_displayed = None
    with pytest.raises(PreviewUnavailable, match="WIDTH_NATIVE_FRAME_UNAVAILABLE"):
        live._begin(controller, request)


def test_a_cancelled_source_request_cannot_publish_or_release_an_existing_scene(button):
    from cftuv.envelope_alpha_preview import CancelOrderV1
    from cftuv.envelope_production_result import ProductionCancelled

    controller, make = button
    _, run = make()
    resident.publish(controller, run.resident)
    previous = controller.width_engine
    signal = CancelOrderV1()
    signal.set()
    with pytest.raises(ProductionCancelled, match="RUN:COLD_CANCELLED"):
        make(cancel=signal)
    assert controller.width_engine is previous and not previous.released


def test_scope_revision_is_checked_before_exposing_an_inward_session(button):
    from cftuv.bevel_faces import INWARD, BevelFacesPlanV1, scope_digest
    from cftuv.bevel_faces_blender import FaceBuildV1

    _, make = button
    bundle, _ = make()
    plan = BevelFacesPlanV1(INWARD, frozenset({0}), (0,))
    build = FaceBuildV1(plan, bundle.source_revision, bundle.source_revision)
    with pytest.raises(PreviewUnavailable, match="BEVEL_SOURCE_REVISION_CHANGED"):
        make(face_build=build)
    build = replace(build, revision=replace(bundle.source_revision, digest=scope_digest(bundle.source_revision.digest, plan)))
    scoped, run = make(face_build=build)
    assert scoped.face.sources == frozenset(range(4))
    assert run.resident.seed.engine.revision != bundle.source_revision.digest
    assert scoped.patch_graph.face_to_patch == {0: 0}
    assert tuple(t.source_face_id for t in scoped.patch_surface.triangles) == (0, 0)
    for ids in (frozenset({0, 2}), frozenset({1, 3})):
        strict = replace(plan, strip_sides_only=True, outward_sources=ids)
        revision = replace(bundle.source_revision, digest=scope_digest(bundle.source_revision.digest, strict))
        assert revision not in (scoped.source_revision, build.revision)
        build = replace(build, plan=strict, revision=revision)
        result, _ = make(face_build=build)
        assert result.face.sources == ids


def test_virtual_strip_seams_use_the_edge_request_and_reject_mismatched_sources(button, monkeypatch):
    from cftuv.bevel_faces import STRIP_BOUNDARIES, BevelFacesPlanV1
    from cftuv.bevel_faces_blender import FaceBuildV1

    _, make = button
    plain, _ = make()
    marked = _mesh()
    marked.edge_seams[[0, 2]] = 1
    monkeypatch.setattr(source, "read_source_buffers", lambda obj: marked)
    manual, _ = make()
    assert manual.source_revision != plain.source_revision
    edges = frozenset({0, 2})
    plan = BevelFacesPlanV1(STRIP_BOUNDARIES, frozenset({0}), (0,), cut_edges=edges, outward_sources=edges)
    build = FaceBuildV1(plan, plain.source_revision, manual.source_revision, buffers=_mesh())
    virtual, run = make(face_build=build)
    answer = run.resident.answer
    assert "strip_groups" in answer[1]
    assert len(answer[1]["strip_groups"]) == 2 * len(answer[4])
    assert run.resident.display(("strip",)).image.strip_groups is answer[1]["strip_groups"]
    assert virtual.source_revision == manual.source_revision and virtual.request_id == manual.request_id
    assert not build.buffers.edge_seams.any()
    assert virtual.face.sources == edges
    with pytest.raises(PreviewUnavailable, match="BEVEL_SOURCE_REVISION_CHANGED"):
        make(face_build=replace(build, revision=plain.source_revision))
    with pytest.raises(RuntimeError, match="BEVEL_STRIP_BOUNDARIES_INVALID"):
        make(face_build=replace(build, plan=replace(plan, outward_sources=frozenset({0}))))


def test_resident_width_dispatch_precedes_all_reference_work_and_has_no_transport():
    path = Path(live.__file__)
    module = ast.parse(path.read_text(encoding="utf-8"))
    funcs = {node.name: node for node in module.body if isinstance(node, ast.FunctionDef)}
    calls = {ast.unparse(node.func): node.lineno for node in ast.walk(funcs["_begin"]) if isinstance(node, ast.Call)}
    assert calls["_resident_job"] < min(calls["peek_domain_pool"], calls["run_production"])
    for function in (funcs["_resident_job"], *(node for node in ast.parse(Path(resident.__file__).read_text(encoding="utf-8")).body
                                              if isinstance(node, ast.FunctionDef) and node.name in {"from_mesh", "commit"})):
        used = {node.id for node in ast.walk(function) if isinstance(node, ast.Name)}
        assert used.isdisjoint({"pickle", "json", "run_production", "analysis_packet", "get_domain_pool",
                                "peek_domain_pool", "build_analysis_bundle", "prepare_domain", "ProductionDomainResultV1"})


def test_frame_timer_reuses_the_next_blender_turn_without_mixing_controllers_or_old_tickets(monkeypatch):
    import sys

    scheduled = []
    timers = NS(register=lambda fn, first_interval: scheduled.append(fn), is_registered=lambda fn: fn in scheduled)
    monkeypatch.setitem(sys.modules, "bpy", NS(app=NS(timers=timers)))
    monkeypatch.setattr(live, "FRAME_TIMERS", live._FrameTimers())
    calls = []
    monkeypatch.setattr(live, "width_event_preview", lambda c, width, offset: calls.append((c.name, width)))
    a = NS(name="a", width_drag_active=True)
    b = NS(name="b", width_drag_active=True)
    for width in (0.1, 0.2, 0.3, 0.4):
        assert live.queue_event_frame(a, width, 0.02)
    assert live.queue_event_frame(b, 0.8, 0.02)
    pulse, = scheduled
    assert pulse() == 0.0
    assert calls == [("a", 0.4), ("b", 0.8)]
    assert live.queue_event_frame(a, 0.5, 0.02)
    a.width_frame_pending = None
    assert live.queue_event_frame(a, 0.6, 0.02)
    assert live.queue_event_frame(b, 0.7, 0.02)
    b.width_drag_active = False
    assert scheduled == [pulse] and pulse() == 0.0
    assert calls[2:] == [("a", 0.6)]
    assert pulse() is None
    scheduled.clear()
    assert live.queue_event_frame(a, 0.8, 0.02)
    abandoned, = scheduled
    scheduled.clear()  # File load discards the timer without invoking it.
    b.width_drag_active = True
    assert live.queue_event_frame(b, 0.9, 0.02)
    assert abandoned() is None and pulse() is None
    pulse, = scheduled
    assert pulse() == 0.0
    assert calls[3:] == [("b", 0.9)] and pulse() is None
    assert live.queue_event_frame(a, 0.95, 0.02)  # the same controller was pending at file load
    assert pulse() == 0.0 and calls[-1] == ("a", 0.95)


def test_a_failed_timer_or_mesh_write_cannot_strand_a_controller(monkeypatch, capsys):
    import sys

    scheduled, calls = [], []

    def register(fn, first_interval):
        raise RuntimeError("registration failed")

    def preview(c, width, offset):
        if c is a:
            raise RuntimeError("mesh lost")
        calls.append(width)

    timers = NS(register=register, is_registered=lambda fn: fn in scheduled)
    monkeypatch.setitem(sys.modules, "bpy", NS(app=NS(timers=timers)))
    monkeypatch.setattr(live, "FRAME_TIMERS", live._FrameTimers())
    monkeypatch.setattr(live, "width_event_preview", preview)
    a, b = NS(width_drag_active=True), NS(width_drag_active=True)
    with pytest.raises(RuntimeError, match="registration failed"):
        live.queue_event_frame(a, 0.2, 0.0)
    assert a.width_frame_pending is None
    timers.register = lambda fn, first_interval: scheduled.append(fn)
    assert live.queue_event_frame(a, 0.3, 0.0)
    assert live.queue_event_frame(b, 0.4, 0.0)
    pulse, = scheduled
    assert pulse() == 0.0 and calls == [0.4] and a.width_frame_pending is None and b.width_frame_pending is None
    assert "WIDTH_FRAME_WRITE_FAILED: RuntimeError: mesh lost" in capsys.readouterr().out
    assert live.queue_event_frame(b, 0.5, 0.0)
    assert pulse() == 0.0 and calls == [0.4, 0.5] and pulse() is None


def test_strip_islands_follow_ownership_without_rewriting_the_layout(monkeypatch):
    from cftuv import envelope_width_playback as playback, hotspot_islands
    from cftuv.envelope_playback_seed import FrameSeed

    if not resident.direct("NATIVE"):
        pytest.skip("requires native strip groups")

    def ints(*items):
        return np.asarray(items, np.int32).tobytes()

    groups = np.array([0, 0], np.int64).tobytes()
    edges = (b"", ints(0, 1, 2, 2, 3, 4), bytes(5), 0)
    topology = (ints(0, 3), ints(0, 1, 2, 0, 2, 3), ints(0, 0), b"")
    info = {"strip_groups": groups, "edge_buffers": edges}
    seed = FrameSeed(NS(revision="r"), None, "layout", 0.1, 0.01, 1)
    frame = playback.complete_display(seed, (None, info, bytes(48), bytes(48), ints(0, 0), topology), ())

    def advance(owners):
        summary = {"layout_digest": seed.layout, "alpha": 0.2, "domains": 1}
        data = (None, summary, bytes(48), bytes(48), owners, None)
        return playback._result(frame, seed, data).sample.image

    with monkeypatch.context() as mp:
        mp.setattr(hotspot_islands, "strip_border_groups", _forbidden)
        assert advance(ints(0, 0)).strip_groups is groups
    changed = advance(ints(0, 1))
    assert changed.edge_buffers is edges
    assert np.frombuffer(changed.strip_groups, np.int64).tolist() == [0, 1]
    assert frame.image.strip_groups is groups
