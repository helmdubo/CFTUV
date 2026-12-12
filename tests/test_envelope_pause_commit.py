"""Перетаскивание через модальный инструмент, настоящий полный прогон и калбэк свойства."""

from dataclasses import replace
import threading

import pytest

from cftuv import envelope_width_live as live, envelope_width_session as modal
from cftuv import envelope_production_export as export
from cftuv.envelope_debug_session import EnvelopeDebugSessionController
from cftuv.envelope_production_mesh import build_mesh_arrays
from cftuv.envelope_width_adjust import KIND_CANCEL, KIND_CONFIRM, KIND_MOVE, WidthEventV1, canonical_rna_width
from test_envelope_width_live import _Props, _World, _direct


def _open(monkeypatch):
    monkeypatch.delenv("CFTUV_PAUSE_COMMIT", raising=False)
    world = _World(monkeypatch)
    source = world.objects["row"]
    source.data = _Props("mesh")
    source.as_pointer = lambda: "object"
    source.data.as_pointer = lambda: "mesh"
    world.fake.context = world.context
    world.context.window_manager.windows = []
    world.settings.hook = lambda settings: live.schedule_width_live(settings, world.context)
    world.starts = []
    original = export.run_production

    def counted(*args, **kwargs):
        world.starts.append((kwargs.get("journal") is not None, args[3]))
        return original(*args, **kwargs)

    monkeypatch.setattr(export, "run_production", counted)
    world.runtime = modal.begin_adjust(world.context, (0, 0), modal.ViewScaleV1((0, 0), 1.0))
    assert isinstance(world.runtime, modal.AdjustRuntimeV1)
    return world


def _event(world, kind, x=0):
    step = world.runtime.session.handle(WidthEventV1(kind, x=x))
    modal.apply_step(world.context, world.runtime, step)
    if kind == KIND_MOVE:
        live.flush_event_frame(world.controller)
        return canonical_rna_width(step.width)
    result = modal.finish_adjust(world.context, world.runtime, confirmed=kind == KIND_CONFIRM)
    assert result == ("FINISHED" if kind == KIND_CONFIRM else "CANCELLED")


@pytest.mark.parametrize("when", ["READY", "IN_FLIGHT", "NOT_STARTED"])
def test_one_full_run_and_one_publication_at_the_exact_rna_value(monkeypatch, when):
    world = _open(monkeypatch)
    controller = world.controller
    previous = controller.production_result_keys()
    prior_count = controller.content_store.result_count
    unblock = threading.Event()
    entered = threading.Event()
    run = export.run_production

    def blocked(*args, **kwargs):
        entered.set()
        assert unblock.wait(10)
        return run(*args, **kwargs)

    width = _event(world, KIND_MOVE, .021)
    scheduler = world.scheduler
    try:
        if when == "READY":
            scheduler.settle()
        elif when == "IN_FLIGHT":
            monkeypatch.setattr(export, "run_production", blocked)
            scheduler._preparation.deadline = 0
            scheduler.step()
            assert entered.wait(5), scheduler.preparation_outcome
        assert not world.written and controller.production_result_keys() == previous
        assert controller.content_store.result_count == prior_count
        assert world.settings.envelope_debug_alpha == .25 and not world.mesh_settings.status
        assert scheduler.last_applied is None and scheduler.counters.requested == 0
        _event(world, KIND_CONFIRM)
        assert scheduler.preparation_outcome == when
        assert not world.written and world.settings.envelope_debug_alpha == width
    finally:
        unblock.set()
    scheduler.settle()
    assert world.starts == [(when != "NOT_STARTED", width)]
    assert scheduler.counters.applied == len(world.written) == 1
    results, offset, _, alpha = world.written[0]
    assert scheduler.last_applied.alpha == alpha == width
    assert not any(result.lean for result in results)
    assert len(controller.production_result_keys()) > len(previous)
    reference = _direct(world.bundle, EnvelopeDebugSessionController(), width)
    assert build_mesh_arrays(results, offset).digest == build_mesh_arrays(reference.results, offset).digest


def test_turn_back_does_not_resurrect_a_previous_result_and_escape_keeps_the_old_answer(monkeypatch):
    world = _open(monkeypatch)
    before = world.controller.production_result_keys()
    first = _event(world, KIND_MOVE, .04)
    world.scheduler.settle()
    _event(world, KIND_MOVE, .01)
    assert _event(world, KIND_MOVE, .04) == first
    world.scheduler.settle()
    _event(world, KIND_CANCEL)
    world.scheduler.settle()
    assert world.starts == [(True, first)] * 2
    assert world.controller.production_result_keys() == before
    assert not world.written and world.settings.envelope_debug_alpha == .25
    assert not world.scheduler.busy and world.scheduler._preparation is None


@pytest.mark.parametrize("change", ["offset", "after_confirm", "byte_check", "generation", "slider"])
def test_a_mismatch_or_an_external_slider_uses_the_regular_path(monkeypatch, change):
    world = _open(monkeypatch)
    width = _event(world, KIND_MOVE, .04)
    world.scheduler.settle()
    assert world.scheduler.preparation_outcome == "READY"
    if change == "offset":
        world.mesh_settings.offset += .002
    if change == "byte_check":
        monkeypatch.setattr(world.controller, "byte_check_refused_patches", lambda revision: frozenset({99999}))
    if change == "slider":
        world.settings.envelope_debug_alpha = width
    else:
        _event(world, KIND_CONFIRM)
    if change == "generation":
        world.controller._moved()  # ответ уже принят, но таймер ещё не дошёл до записи
    if change == "after_confirm":
        world.mesh_settings.offset += .004
    world.scheduler.settle()
    assert world.starts == [(True, width), (False, width)]
    assert world.scheduler.preparation_outcome not in ("READY", "IN_FLIGHT")
    assert len(world.written) == 1 and world.written[0][1] == world.mesh_settings.offset


@pytest.mark.parametrize("change", ["decal_data", "source_data", "digest", "build"])
def test_an_adopted_job_rechecks_identity_immediately_before_writing(monkeypatch, change):
    world = _open(monkeypatch)
    _event(world, KIND_MOVE, .04)
    world.scheduler.settle()
    _event(world, KIND_CONFIRM)
    assert world.scheduler.preparation_outcome == "READY"
    if change == "decal_data":
        world.decal.data = _Props("other")
    elif change == "source_data":
        world.objects["row"].data = _Props("other")
    elif change == "digest":
        world.digest_now = "changed"
    elif change == "build":
        world.controller.width_build = replace(world.record, selected=frozenset())
    world.scheduler.settle()
    assert not world.written and world.scheduler.counters.invalid == 1
    assert len(world.starts) == 1 and world.scheduler.last_applied is None


@pytest.mark.parametrize("mode", ["plain", "live", "ticks"])
@pytest.mark.parametrize("when", ["READY", "IN_FLIGHT"])
@pytest.mark.parametrize("end", ["empty_cancel", "moved_cancel", "confirm"])
def test_fast_second_drag_resumes_the_first_commit_only_on_cancel(monkeypatch, mode, when, end):
    world = _open(monkeypatch)
    width = _event(world, KIND_MOVE, .04)
    scheduler = world.scheduler
    entered, unblock = threading.Event(), threading.Event()
    run = export.run_production

    def blocked(*args, **kwargs):
        entered.set()
        assert unblock.wait(10)
        return run(*args, **kwargs)

    try:
        if when == "READY":
            scheduler.settle()
        else:
            monkeypatch.setattr(export, "run_production", blocked)
            scheduler._preparation.deadline = 0
            scheduler.step()
            assert entered.wait(5)
        _event(world, KIND_CONFIRM)
        assert scheduler.preparation_outcome == when
        world.mesh_settings.drag_live_mesh = mode == "live"
        world.mesh_settings.drag_exact_ticks = mode == "ticks"
        world.runtime = modal.begin_adjust(world.context, (0, 0), modal.ViewScaleV1((0, 0), 1.0))
        if end != "empty_cancel":
            new_width = _event(world, KIND_MOVE, .03)
        _event(world, KIND_CONFIRM if end == "confirm" else KIND_CANCEL)
    finally:
        unblock.set()
    scheduler.settle()
    expected = new_width if end == "confirm" else width
    assert scheduler.counters.applied == len(world.written) == 1
    assert world.written[0][3] == world.settings.envelope_debug_alpha == expected
    assert world.controller.width_resume is None


@pytest.mark.parametrize("retry", [False, True])
@pytest.mark.parametrize("change", ["source", "target", "before_start"])
def test_unprepared_or_restarted_commit_keeps_the_destination_until_the_write(monkeypatch, retry, change):
    world = _open(monkeypatch)
    _event(world, KIND_MOVE, .04)
    scheduler = world.scheduler
    if retry:
        scheduler.settle()
    _event(world, KIND_CONFIRM)
    if retry:
        world.controller._moved()
    if change != "before_start":
        scheduler._deadline = 0
        scheduler.step()
        assert scheduler.in_flight
    if change == "source":
        world.digest_now = "changed"
    else:
        world.decal.data = _Props("other")
    scheduler.settle()
    assert not world.written and scheduler.last_applied is None
    assert scheduler.counters.invalid + scheduler.counters.unavailable == 1


@pytest.mark.parametrize("ready", [True, False])
def test_a_cold_debug_queue_cannot_cancel_the_product_commit_in_the_shared_callback(monkeypatch, ready):
    from cftuv import envelope_alpha_preview_gp as gp

    world = _open(monkeypatch)
    world.settings.envelope_debug_engine = "QUEUE"
    world.settings.envelope_debug_source_object = "row"
    world.settings.hook = lambda settings: gp.schedule_alpha_preview(settings, world.context)
    width = _event(world, KIND_MOVE, .01)
    if ready:
        world.scheduler.settle()
    _event(world, KIND_CONFIRM)
    world.scheduler.settle()
    assert world.controller.alpha_preview.status_text == gp.NO_WARM_SESSION
    assert world.starts == [(ready, width)]
    assert world.scheduler.counters.applied == len(world.written) == 1
