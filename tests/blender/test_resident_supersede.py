"""A cancelled native COMMIT must not strand a partial preview on its decal."""

from pathlib import Path
import sys
from unittest.mock import patch

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT

assert REPO_ROOT == ROOT
import test_resident_history_blender as history
from test_resident_history_blender import cftuv, fixture
from cftuv import envelope_width_mesh_preview as preview


def _coherent_release(confirm, return_to_first):
    """Confirm or cancel with a native job running and a newer width still inside the motion window."""
    controller = history._press()
    initial = fixture._digest()
    options = fixture._decal_settings()
    options.drag_live_mesh = options.drag_gpu_affine = options.drag_coherent = True
    options.drag_exact_ticks = False
    ctx = bpy.context
    runtime = history.begin_adjust(ctx, (0., 0.), history.ViewScaleV1((0., 0.), .001))
    assert not isinstance(runtime, str), runtime
    drag = history.playback.current(controller)
    assert drag.coherent and not controller.width_gpu_drag
    scheduler = history.live.scheduler_of(controller)

    def step(kind, x=0):
        history.apply_step(ctx, runtime, runtime.session.handle(history.WidthEventV1(kind, x)))
        history.live.flush_event_frame(controller)

    with patch.object(scheduler, "_clock", return_value=1.):
        step(history.KIND_MOVE, 60)
        scheduler.step()
        assert scheduler.in_flight
        drag.exact_seconds = .01
        step(history.KIND_MOVE, 75)
        if return_to_first:
            step(history.KIND_MOVE, 60)
        target = scheduler.latest_request.alpha
        assert scheduler.latest_request.stream and scheduler.due_stream() is None
        assert drag.started == 1 and drag.moved >= 2
        step(history.KIND_CONFIRM if confirm else history.KIND_CANCEL)
        assert history.finish_adjust(ctx, runtime, confirmed=confirm) == ("FINISHED" if confirm else "CANCELLED")
    fixture._pump()
    assert controller.width_displayed is controller.width_engine.committed
    if confirm:
        assert fixture._width_property(fixture.DECAL) == target == controller.width_displayed.alpha
        assert fixture._digest() != initial
    else:
        assert fixture._digest() == initial
    print("COHERENT RELEASE OK", confirm, return_to_first)


def _pending():
    controller = history._press()
    initial = fixture._digest()
    history._drag(controller, True)
    pending = controller.width_live.latest_request
    assert pending is not None and pending.payload.grade == "COMMIT"
    assert initial != fixture._digest()
    return controller, initial


def _policy(name, value, *, in_flight=False):
    controller, initial = _pending()
    scheduler = controller.width_live
    if in_flight:
        scheduler._deadline = 0
        scheduler.step()
        assert scheduler.in_flight and scheduler.latest_request is not None
    settings = fixture._settings()
    previous = getattr(settings, name)
    assert previous != value
    with patch.object(preview, "restore_committed", wraps=preview.restore_committed) as restore:
        setattr(settings, name, value)
        assert scheduler.latest_request is None
        assert fixture._digest() == initial, (name, scheduler.status_text)
        assert controller.width_displayed is controller.width_engine.committed
        assert controller.width_mesh_preview is None
        fixture._pump()
        assert fixture._digest() == initial
        setattr(settings, name, previous)
        restore.assert_called_once_with(controller)
    print("SUPERSEDE OK", name, "in flight" if in_flight else "pending")


def _after_commit():
    controller, initial = _pending()
    fixture._pump()
    committed = fixture._digest()
    assert committed != initial
    base = controller.width_engine.committed
    history._drag(controller, True)
    assert fixture._digest() != committed
    controller.invalidate_queue_session()
    fixture._pump()
    assert controller.width_displayed is base
    assert fixture._width_property(fixture.DECAL) == base.alpha
    assert fixture._digest() == committed
    print("SUPERSEDE OK latest committed width")


def _failed_build():
    from cftuv import analysis_source_buffers

    controller, initial = _pending()
    source = bpy.data.objects[fixture.SOURCE]
    fixture._enter_edge_selection(source, [edge.index for edge in source.data.edges if edge.use_seam])
    with patch.object(analysis_source_buffers, "read_source_buffers", side_effect=RuntimeError("failed after quiesce")) as fail:
        try:
            result = bpy.ops.hotspotuv.build_envelope_decal_mesh()
        except RuntimeError as exc:
            assert "failed after quiesce" in str(exc)
        else:
            assert result == {"CANCELLED"}
        assert fail.call_count == 1
    assert controller.width_live.latest_request is None
    assert fixture._digest() == initial
    assert controller.width_displayed is controller.width_engine.committed
    bpy.ops.object.mode_set(mode="OBJECT")
    print("SUPERSEDE OK failed build")


def _stale_target(kind):
    controller, _ = _pending()
    decal = bpy.data.objects[fixture.DECAL]
    source = bpy.data.objects[fixture.SOURCE]
    if kind == "owner":
        controller.width_mesh_owner = None
    elif kind == "generation":
        controller.width_engine_generation += 1
    elif kind == "layout":
        controller.width_layout_generation += 1
    elif kind == "decal":
        decal.data = decal.data.copy()
    elif kind == "source":
        source.data.vertices[0].co.x += 0.5
    else:
        raise AssertionError(kind)
    before = fixture._digest()
    with patch.object(preview, "restore_committed", wraps=preview.restore_committed) as restore:
        controller.invalidate_queue_session()
        fixture._pump()
        restore.assert_not_called()
    assert fixture._digest() == before
    print("SUPERSEDE OK stale", kind)


def _other_events():
    with patch.object(preview, "restore_committed", wraps=preview.restore_committed) as restore:
        controller, initial = _pending()
        history._drag(controller, False)
        assert controller.width_live.latest_request is not None
        fixture._pump()
        assert fixture._digest() != initial
        for handler in (history.modal._before_history, history.modal._before_load):
            controller, _ = _pending()
            before = fixture._digest()
            handler()
            assert controller.width_live.latest_request is None
            assert before == fixture._digest()
        restore.assert_not_called()
    print("SUPERSEDE OK NEW_DRAG, history and load")


if __name__ == "__main__":
    cftuv.register()
    try:
        _policy("envelope_debug_fan_density", "2")
        _policy("envelope_debug_max_stretch", 25)
        _policy("envelope_debug_dissolve_uv_tolerance", 0.25)
        _policy("envelope_debug_fan_density", "2", in_flight=True)
        _after_commit()
        _failed_build()
        for kind in ("owner", "generation", "layout", "decal", "source"):
            _stale_target(kind)
        _other_events()
        for confirm in (True, False):
            for return_to_first in (True, False):
                _coherent_release(confirm, return_to_first)
    finally:
        cftuv.unregister()
