"""Isolated Blender background test. Optional arguments after -- are package directories."""

from pathlib import Path
import sys
from unittest.mock import patch

import bpy


ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(Path(__file__).resolve().parent)]
if "--" in sys.argv:
    sys.path[3:3] = sys.argv[sys.argv.index("--") + 1:]

from test_envelope_debug_bridge import REPO_ROOT
assert REPO_ROOT == ROOT
import test_envelope_decal_width_live as fixture
import cftuv
from cftuv import envelope_production_export as export, envelope_production_mesh as mesh
from cftuv import envelope_resident as resident, envelope_width_live as live
from cftuv import envelope_width_modal as modal, envelope_width_playback as playback
from cftuv.envelope_width_adjust import KIND_CANCEL, KIND_CONFIRM, KIND_MOVE, WidthEventV1
from cftuv.envelope_width_session import ViewScaleV1, apply_step, begin_adjust, finish_adjust


def _press():
    source = fixture._fresh()
    fixture._enable_background_undo(source)
    options = fixture._decal_settings()
    options.kernel_backend = "NATIVE"
    options.drag_live_mesh = False
    options.drag_gpu_affine = False
    assert bpy.ops.hotspotuv.build_envelope_decal_mesh(True) == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.ed.undo_push(message="Resident cold")
    controller = fixture._controller()
    assert isinstance(controller.width_build.analysis_bundle, resident.HostAnalysis)
    assert controller.width_mesh_owner.sample is controller.width_engine.committed
    return controller


def _drag(controller, confirm):
    context = bpy.context
    runtime = begin_adjust(context, (0.0, 0.0), ViewScaleV1((0.0, 0.0), 0.001))
    assert not isinstance(runtime, str), runtime
    assert playback.current(controller) is not None
    apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, 60)))
    live.flush_event_frame(controller)
    apply_step(context, runtime, runtime.session.handle(WidthEventV1(KIND_CONFIRM if confirm else KIND_CANCEL)))
    assert finish_adjust(context, runtime, confirmed=confirm) == ("FINISHED" if confirm else "CANCELLED")


def _tick():
    # Background Blender doesn't run timers.
    assert bpy.app.timers.is_registered(modal._reconcile_once)
    bpy.app.timers.unregister(modal._reconcile_once)
    modal._reconcile_once()


def _failed_redo(controller):
    from cftuv.envelope_resident_history import _actual, _expected

    decal = bpy.data.objects[fixture.DECAL]
    before = _actual(decal)
    with patch.object(mesh, "_fill_mesh", side_effect=RuntimeError("failure after clear")) as fail:
        live.reconcile_after_history()
        assert fail.call_count == 1
    restored = _actual(decal)
    assert _expected(restored) == _expected(before)
    assert (restored.alpha, restored.source_revision) == (before.alpha, before.source_revision)
    assert controller.width_engine is controller.width_mesh_owner is controller.width_displayed is None
    assert "DECAL_MESH_WRITE_FAILED" in controller.width_live.status_text
    print("RESIDENT_HISTORY restored pre-COMMIT image after a failed Redo write")


def _history(controller, event, expected, *, rewrite):
    previous = controller.width_engine
    generation = controller.width_engine_generation
    assert event() == {"FINISHED"}
    assert previous.released and previous.committed is None
    assert controller.width_mesh_owner is controller.width_displayed is controller.width_engine is None
    assert live.width_problem(bpy.context)
    bpy.context.view_layer.update()
    if rewrite:
        _failed_redo(controller)
    with patch.object(mesh, "rewrite_decal_mesh", wraps=mesh.rewrite_decal_mesh) as writer:
        _tick()
        assert writer.call_count == int(rewrite), writer.call_count
    assert controller.width_engine_generation == generation + 1, controller.width_live.status_text
    assert controller.width_displayed is controller.width_engine.committed is controller.width_mesh_owner.sample
    assert not live.width_problem(bpy.context)
    assert fixture._digest() == expected
    assert controller.width_displayed.alpha == fixture._width_property(fixture.DECAL) == fixture._settings().envelope_debug_alpha


def _round_trip():
    controller = _press()
    initial = fixture._digest()
    counts = fixture._datablock_counts()
    _drag(controller, True)
    assert controller.width_build.analysis_bundle.history.steps[-1].pending == fixture._settings().envelope_debug_alpha
    assert fixture._width_property(fixture.DECAL) == 0.25
    bpy.ops.ed.undo_push(message="Width confirmed before COMMIT timer")
    fixture._pump()
    committed = fixture._digest()
    assert initial != committed
    _history(controller, bpy.ops.ed.undo, initial, rewrite=False)
    _history(controller, bpy.ops.ed.redo, committed, rewrite=True)
    _drag(controller, False)
    assert fixture._digest() == committed
    fixture._settings().envelope_debug_alpha = 0.375
    fixture._pump()
    assert fixture._width_property(fixture.DECAL) == 0.375
    assert fixture._datablock_counts() == counts
    print("RESIDENT_HISTORY round trip", initial, committed)
    return controller


def _refusals(controller):
    source = bpy.data.objects[fixture.SOURCE]
    decal = bpy.data.objects[fixture.DECAL]
    original = decal.data
    uvs = original.uv_layers[mesh.DECAL_UV_LAYER].data
    modal._before_history()
    with patch.object(mesh, "rewrite_decal_mesh", side_effect=AssertionError("foreign history write")) as writer:
        for change, expected in (
            (lambda: setattr(decal, "data", original.copy()), "OWNERSHIP_LOST"),
            (lambda: setattr(uvs[0].uv, "x", 0.125), "MESH_CHANGED"),
            (lambda: setattr(source.data.vertices[0].co, "x", 3.25), "SOURCE_CHANGED"),
            (lambda: setattr(source.data.edges[0], "select", not source.data.edges[0].select), "SELECTION_CHANGED"),
        ):
            x, uv, selected = source.data.vertices[0].co.x, uvs[0].uv.x, source.data.edges[0].select
            change()
            before = fixture._digest()
            live.reconcile_after_history()
            assert not writer.called and before == fixture._digest()
            assert "WIDTH_HISTORY_" + expected in controller.width_live.status_text, controller.width_live.status_text
            assert controller.width_engine is controller.width_mesh_owner is controller.width_displayed is None
            decal.data = original
            source.data.vertices[0].co.x, uvs[0].uv.x, source.data.edges[0].select = x, uv, selected
    live.reconcile_after_history()
    assert controller.width_engine is not None, controller.width_live.status_text
    print("RESIDENT_HISTORY refused copied datablock, UV edit, source edit, selection change")


def _lifecycle(controller):
    engine = controller.width_engine
    bpy.data.objects.remove(bpy.data.objects[fixture.DECAL], do_unlink=True)
    live.follow_active_object(bpy.context)
    assert engine.released and controller.width_build is controller.width_engine is controller.width_displayed is None
    controller = _press()
    engine = controller.width_engine
    modal._before_load()
    assert engine.released and controller.width_build is controller.width_engine is controller.width_displayed is None
    modal._after_load()
    controller = _press()
    engine = controller.width_engine
    cftuv.unregister()
    assert engine.released and controller.width_build is controller.width_engine is controller.width_displayed is None


if __name__ == "__main__":
    cftuv.register()
    with patch.object(export, "run_production", side_effect=AssertionError("Python protocol for native analysis")) as legacy:
        state = _round_trip()
        _refusals(state)
        _lifecycle(state)
        assert not legacy.called
    print("RESIDENT_HISTORY_BLENDER_OK")
