from ctypes import c_float
from types import SimpleNamespace

import pytest

from cftuv import envelope_width_session as glue
from cftuv.envelope_width_adjust import (
    KIND_CANCEL, KIND_CONFIRM, KIND_DIGIT, KIND_MOVE, KIND_POINT, WidthAdjustSessionV1, WidthEventV1, canonical_rna_width,
)


@pytest.mark.parametrize(("value", "stored"), [
    (-1.0, 0.0),
    (2.0 ** -150, 0.0),
    (0.121, c_float(0.121).value),
    (1.0 + 2.0 ** -24, 1.0),
    (1e300, float.fromhex("0x1.fffffep127")),
    (float("inf"), float.fromhex("0x1.fffffep127")),
])
def test_canonical_width_matches_float_property_bounds_and_precision(value, stored):
    assert canonical_rna_width(value) == stored
    assert canonical_rna_width(stored) == stored


def _modal(monkeypatch, *, queued, scale, start=0.25):
    calls = []
    controller = SimpleNamespace(width_frame_pending=object())
    settings = SimpleNamespace(envelope_debug_alpha=start)
    context = SimpleNamespace(area=None, scene=SimpleNamespace(hotspotuv_settings=settings))
    session = WidthAdjustSessionV1(start, pivot=(0, 0), start_mouse=(0, 0), metres_per_pixel=scale)
    runtime = glue.AdjustRuntimeV1(session, controller, 0.02, start)

    def queue(controller, width, offset):
        calls.append(("queue", width))
        return queued

    monkeypatch.setattr(glue, "queue_event_frame", queue)
    monkeypatch.setattr(glue, "width_event_preview", lambda ctrl, width, offset: calls.append(("preview", width)))
    monkeypatch.setattr(glue, "request_drag_tick", lambda ctx, ctrl, width: calls.append(("tick", width)))
    monkeypatch.setattr(glue, "settle_at_confirm", lambda ctrl: calls.append(("settle",)))
    monkeypatch.setattr(glue, "finish_drag", lambda ctrl, *, restore: calls.append(("restore", restore)))
    monkeypatch.setattr(glue, "end_live_drag", lambda ctrl, hits: None)
    monkeypatch.setattr(glue, "set_preview", lambda ctrl, preview: calls.append(("clear", preview)))
    return context, runtime, calls


@pytest.mark.parametrize("queued", [True, False])
def test_numeric_preview_tick_and_property_receive_the_same_width(monkeypatch, queued):
    context, runtime, calls = _modal(monkeypatch, queued=queued, scale=1)
    for char in ".121":
        event = WidthEventV1(KIND_POINT if char == "." else KIND_DIGIT, char=char)
        glue.apply_step(context, runtime, runtime.session.handle(event))
    assert runtime.session.width == 0.121
    stored = c_float(0.121).value
    last = [("queue", stored)] + ([] if queued else [("preview", stored)]) + [("tick", stored)]
    assert calls[-len(last):] == last
    glue.apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_CONFIRM)))
    assert glue.finish_adjust(context, runtime, confirmed=True) == "FINISHED"
    assert context.scene.hotspotuv_settings.envelope_debug_alpha == stored
    assert calls[-2:] == [("settle",), ("restore", False)]


@pytest.mark.parametrize("leave_start", [False, True])
def test_sub_ulp_motion_accumulates_and_confirm_at_start_restores_the_preview(monkeypatch, leave_start):
    context, runtime, calls = _modal(monkeypatch, queued=False, scale=2.0 ** -27)
    for x in (1, 2):
        glue.apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, x=x)))
    assert calls == []
    if leave_start:
        glue.apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, x=3)))
        assert calls[-1] == ("tick", 0.25 + 2.0 ** -25)
        glue.apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, x=1)))
        assert calls[-1] == ("tick", 0.25)
    assert runtime.session.width != runtime.start_width
    glue.apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_CONFIRM)))
    assert glue.finish_adjust(context, runtime, confirmed=True) == "CANCELLED"
    assert calls[-2:] == [("restore", True), ("clear", None)]
    assert ("settle",) not in calls
    assert runtime.controller.width_frame_pending is None


def test_ctrl_drag_beyond_float_property_range_saturates_only_at_the_output(monkeypatch):
    context, runtime, calls = _modal(monkeypatch, queued=True, scale=1e307)
    glue.apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, x=1, ctrl=True)))
    assert runtime.session.width == 1e307
    assert calls[-1] == ("tick", float.fromhex("0x1.fffffep127"))


@pytest.mark.parametrize("in_flight", [False, True])
@pytest.mark.parametrize("closing", [KIND_CANCEL, KIND_CONFIRM])
def test_an_exact_only_tick_cannot_land_on_the_drag_after_an_empty_finish(monkeypatch, in_flight, closing):
    from cftuv import envelope_width_live as live
    from test_envelope_refresh_lean import _drag_world

    landed = []
    world = _drag_world(monkeypatch, calls=landed)
    world.mesh_settings.drag_live_mesh = False
    view = glue.ViewScaleV1((0, 0), 1)
    runtime = glue.begin_adjust(world.context, (0, 0), view)
    glue.apply_step(world.context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, x=0.02)))
    scheduler = world.scheduler
    assert not scheduler._pending.stream and scheduler._pending.payload.grade in live.DRAG_GRADES
    if in_flight:
        scheduler._deadline = 0
        scheduler.step()
        assert scheduler.in_flight
    if closing == KIND_CONFIRM:
        glue.apply_step(world.context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, x=2.0 ** -28)))
        assert runtime.session.width != runtime.start_width
    requested = scheduler.counters.requested
    pending_frame = world.controller.width_frame_pending
    glue.apply_step(world.context, runtime, runtime.session.handle(WidthEventV1(closing)))
    assert scheduler.counters.requested == requested and world.controller.width_frame_pending is pending_frame
    assert glue.finish_adjust(world.context, runtime, confirmed=closing == KIND_CONFIRM) == "CANCELLED"
    assert world.controller.width_frame_pending is None and scheduler._pending is None
    assert scheduler.counters.cancelled == 1

    restarted = glue.begin_adjust(world.context, (0, 0), view)
    assert isinstance(restarted, glue.AdjustRuntimeV1)
    live.settle_width_live(world.controller)
    assert not landed and not world.written and not scheduler.busy
    assert glue.finish_adjust(world.context, restarted, confirmed=False) == "CANCELLED"
