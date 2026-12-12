"""Resident Coherent drag renders immediately even when it defers an exact request."""

from types import SimpleNamespace as NS

import pytest

from test_envelope_alpha_preview import Harness
from cftuv import envelope_width_live as live
from cftuv import envelope_width_playback as playback
from cftuv.envelope_alpha_preview import STREAM_POLL_SECONDS
from cftuv.envelope_width_stream import PREEMPT_REST_SECONDS, SETTLE_PAUSE_SECONDS


def _scene(*, cost=.01, coherent=True, last=.0, resident=True):
    h = Harness()
    calls = []

    def advance(width, whole, order, render):
        calls.append((width, whole, order, render))
        return (b"", b"", (), None), None if order is None else NS()

    seed = NS(engine=NS(released=False), native=NS(advance_v1=advance))
    base = playback.Display((), "rev", .1, "layout", (), (), None, seed, {"event": 1})
    drag = playback.Drag(base, seed, coherent)
    drag.exact_seconds = cost
    c = NS(width_playback=drag, width_displayed=base, width_engine=seed.engine, width_live=h.scheduler,
           width_drag_active=True, width_drag_origin=object())
    c.width_build = NS(analysis_bundle=NS(contours=()) if resident else None)
    log = NS(coherent=coherent, last_step_at=last)

    def move(width, now):
        h.at(now)
        request = h.scheduler.request(width, NS(workers=4, stream=True), stream=True)
        playback.coalesce_motion(c, log, request)
        log.last_step_at = now
        playback.motion_buffers(c, drag, width)
        return request

    return h, move, calls, drag


def test_render_every_move_and_start_only_latest_at_rest():
    h, move, calls, drag = _scene()
    old = move(.2, .01)
    assert 0 < h.step() <= STREAM_POLL_SECONDS
    fresh = move(.3, .02)
    h.scheduler.defer_pending_stream(old, 0.)
    assert calls == [(.2, True, None, True), (.3, True, None, True)]
    assert not drag.started
    h.at(.02 + PREEMPT_REST_SECONDS - .001).step()
    assert not h.begun and h.scheduler.due_stream() is None
    h.at(.02 + PREEMPT_REST_SECONDS)
    assert h.scheduler.due_stream() is fresh
    h.step()
    assert h.begun == [fresh] and h.scheduler.due_stream() is None
    h.jobs[0].finished = True
    h.step()
    assert h.applied == [(.3, ("scene", .3))]


@pytest.mark.parametrize("settings", [{"last": None}, {"last": -SETTLE_PAUSE_SECONDS}, {"coherent": False},
                                       {"cost": None}, {"cost": SETTLE_PAUSE_SECONDS}, {"resident": False}])
def test_first_unknown_slow_and_noncoherent_still_submit_immediately(settings):
    h, move, calls, drag = _scene(**settings)
    req = move(.2, .01)
    assert calls[0][2] is not None and drag.started == 1
    assert h.scheduler.due_stream() is req
    job = drag.take(req, None)
    assert job.drag is drag and len(calls) == 1


@pytest.mark.parametrize("confirm", [True, False])
def test_pending_width_cannot_outlive_escape_or_delay_confirm(confirm):
    h, move, calls, drag = _scene()
    move(.2, .01)
    if confirm:
        commit = h.scheduler.request(.2, immediate=True)
        h.step()
        assert h.begun == [commit] and not commit.stream
    else:
        h.scheduler.retire_stream("ESC")
        h.at(1).step()
        assert not h.begun
    assert h.scheduler.due_stream() is None and not drag.started


@pytest.mark.parametrize("enabled,coherent,resident", [(True, True, True), (True, False, False), (False, True, False)])
def test_panel_shows_effective_switches_and_preserves_stored_values(enabled, coherent, resident):
    options = NS(drag_live_mesh=enabled, drag_gpu_affine=True, drag_exact_ticks=True,
                 drag_coherent=coherent, drag_settle_on_pause=False)
    saved = vars(options).copy()
    props, labels = {}, []

    class Layout:
        enabled = True

        def row(self):
            return Layout()

        def prop(self, obj, key, **kwargs):
            props[key] = self.enabled

        def label(self, **kwargs):
            labels.append(kwargs["text"])

    live._draw_drag_options(Layout(), options, NS(width_displayed=NS(seed=True) if resident else None))
    assert props["drag_live_mesh"] and props["drag_exact_ticks"] == (not enabled)
    assert props["drag_gpu_affine"] == (not resident) and props["drag_coherent"] == enabled
    assert ("drag_settle_on_pause" in props) == (enabled and not coherent)
    assert bool(labels) == (enabled and coherent)
    assert vars(options) == saved
