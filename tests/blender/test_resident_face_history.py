"""Undo, Redo and fault injection on all native bevel face modes."""

from pathlib import Path
import sys
from unittest.mock import patch

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT
assert REPO_ROOT == ROOT
import test_resident_history_blender as history
import test_bevel_faces_build as bevel
from cftuv import envelope_resident_history as restore
from cftuv.bevel_faces import BOTH, FACE_STRENGTH_ATTRIBUTE, FACE_STRENGTH_WEAK, INWARD, OUTWARD, STRIP_BOUNDARIES
from cftuv.bevel_faces_blender import FaceBuildV1
from cftuv.bevel_wings import MESH_PROPERTY, SEGMENT_ATTRIBUTE


def _press(side, segments):
    bevel._clean()
    source = bevel._modifier_bevel(history.fixture.SOURCE, "cube", segments, True)
    bpy.context.view_layer.objects.active = source
    source.select_set(True)
    selected = frozenset(face.index for face in source.data.polygons if face.material_index == 1)
    bpy.ops.ed.undo_push(message="Initialize")
    bpy.ops.ed.undo_push(message="Bevel ready")
    bevel._enter_face_selection(source, selected)
    bevel._settings().envelope_debug_alpha = bevel.ALPHA
    options = bevel._decal_settings()
    options.kernel_backend, options.face_side = "NATIVE", side
    options.strip_sides_only = side == STRIP_BOUNDARIES
    options.drag_live_mesh = options.drag_gpu_affine = False
    before = bevel._mesh_state(source)
    assert bpy.ops.hotspotuv.build_envelope_decal_mesh(True) == {"FINISHED"}
    assert bevel._mesh_state(source) == before
    controller = bevel._controller()
    record = controller.width_build
    face = record.analysis_bundle.face
    if side == STRIP_BOUNDARIES:
        assert "refused 0" in options.status and "ADAPTER_WELD" not in options.status, options.status
        assert len(record.selected) == 24
        assert face.build.plan.strip_sides_only and face.build.plan.native_side == STRIP_BOUNDARIES
    assert face.build.plan.selected == selected and record.selected == face.sources
    assert set(face.patch_graph.face_to_patch) == set(face.build.plan.scope)
    assert {t.source_face_id for t in face.patch_surface.triangles} == set(face.build.plan.scope)
    assert record.mesh_digest == before[0] != record.source_digest
    assert (controller.width_engine.bevel_copy is not None) == (side == BOTH)
    history.modal._before_history()
    with patch.object(history.mesh, "rewrite_decal_mesh", side_effect=AssertionError("matched edit history")) as writer:
        options.face_side = OUTWARD if side == BOTH else BOTH
        history.live.reconcile_after_history()
        assert controller.width_engine is None and "WIDTH_HISTORY_POLICY_CHANGED" in controller.width_live.status_text
        options.face_side = side
        if side == STRIP_BOUNDARIES:
            # Even when all ends meet junctions, a changed policy requires a rebuild.
            options.strip_sides_only = False
            history.live.reconcile_after_history()
            assert controller.width_engine is None and "WIDTH_HISTORY_POLICY_CHANGED" in controller.width_live.status_text
            options.strip_sides_only = True
            mesh = history.mesh.decal_for_build(source, record).data
            del mesh[history.mesh.BEVEL_HOTSPOT_SIDE_PROPERTY]
            try:
                history.live.reconcile_after_history()
                assert controller.width_engine is None and "WIDTH_HISTORY_POLICY_CHANGED" in controller.width_live.status_text
            finally:
                mesh[history.mesh.BEVEL_HOTSPOT_SIDE_PROPERTY] = side
        history.live.reconcile_after_history()
        assert controller.width_engine is not None and not writer.called, controller.width_live.status_text
        assert bevel._mesh_state(source) == before
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.ed.undo_push(message="Face build")
    return controller


def _proof():
    return restore._expected(restore._actual(bpy.data.objects[history.fixture.DECAL]))


def _reject_modified_step(controller, side):
    history.modal._before_history()
    source = bpy.data.objects[history.fixture.SOURCE]
    decal = bpy.data.objects[history.fixture.DECAL]
    with patch.object(history.mesh, "rewrite_decal_mesh", side_effect=AssertionError("foreign face write")) as writer:
        polygon = source.data.polygons[0]
        polygon.select = not polygon.select
        history.live.reconcile_after_history()
        assert "WIDTH_HISTORY_SELECTION_CHANGED" in controller.width_live.status_text, controller.width_live.status_text
        polygon.select = not polygon.select
        if side in (INWARD, BOTH, STRIP_BOUNDARIES):
            index = min(controller.width_build.analysis_bundle.face.build.plan.selected)
            strength = source.data.attributes[FACE_STRENGTH_ATTRIBUTE].data[index]
            original = strength.value
            strength.value = 0 if original else FACE_STRENGTH_WEAK
            history.live.reconcile_after_history()
            assert "BEVEL_ROLES_CHANGED_REBUILD" in controller.width_live.status_text, controller.width_live.status_text
            strength.value = original
        if side == BOTH:
            data = decal.data
            value = data[MESH_PROPERTY]
            data[MESH_PROPERTY] = value + " "
            history.live.reconcile_after_history()
            assert "WIDTH_HISTORY_WINGS_CHANGED" in controller.width_live.status_text
            data[MESH_PROPERTY] = value
            segment = data.attributes[SEGMENT_ATTRIBUTE].data[0]
            segment.value += 1
            history.live.reconcile_after_history()
            assert "WIDTH_HISTORY_MESH_CHANGED" in controller.width_live.status_text
            segment.value -= 1
        assert not writer.called and controller.width_engine is None
        history.live.reconcile_after_history()
        assert controller.width_engine is not None and not writer.called, controller.width_live.status_text


def _test(side, segments=2):
    controller = _press(side, segments)
    fixture = history.fixture
    initial = fixture._digest(), _proof()
    history._drag(controller, True)
    assert controller.width_build.analysis_bundle.history.steps[-1].pending == fixture._settings().envelope_debug_alpha
    bpy.ops.ed.undo_push(message="Confirm face width")
    fixture._pump()
    committed = fixture._digest(), _proof()
    assert controller.width_displayed.alpha == fixture._settings().envelope_debug_alpha
    history._history(controller, bpy.ops.ed.undo, initial[0], rewrite=False)
    assert _proof() == initial[1]
    history._history(controller, bpy.ops.ed.redo, committed[0], rewrite=True)
    assert _proof() == committed[1]
    history._drag(controller, False)
    assert _proof() == committed[1]
    _reject_modified_step(controller, side)
    assert _proof() == committed[1]
    print("RESIDENT_FACE_HISTORY", side, initial[1].hex(), committed[1].hex(), flush=True)


if __name__ == "__main__":
    history.cftuv.register()
    try:
        with patch.object(FaceBuildV1, "build_bundle", side_effect=AssertionError("Python analysis")) as reference:
            for mode in (INWARD, OUTWARD, BOTH, STRIP_BOUNDARIES):
                _test(mode)
            _test(STRIP_BOUNDARIES, segments=1)
            assert not reference.called
    finally:
        history.cftuv.unregister()
    print("RESIDENT_FACE_HISTORY_BLENDER_OK")
