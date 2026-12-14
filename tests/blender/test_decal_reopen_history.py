"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_decal_reopen_history.py"""

import json
import sys
import tempfile
from pathlib import Path

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_decal_reopen as reopen  # noqa: E402
import test_resident_history_blender as history  # noqa: E402
import test_bevel_faces_build as bevel  # noqa: E402

import cftuv  # noqa: E402
from cftuv import envelope_production_mesh as mesh, mesh_identity  # noqa: E402


def _save(path):
    assert bpy.ops.wm.save_as_mainfile(filepath=str(path), copy=True, relative_remap=False) == {"FINISHED"}


def _objects(saved):
    return tuple(bpy.data.objects[saved[key]["name"]] for key in ("source", "other", "target"))


def _load(path, saved):
    assert bpy.ops.wm.open_mainfile(filepath=str(path), load_ui=False, use_scripts=False) == {"FINISHED"}
    bpy.context.view_layer.update()
    assert getattr(bevel._controller(), "width_build", None) is None
    assert getattr(bevel._controller(), "width_engine", None) is None
    scene = _objects(saved)
    assert reopen._snapshot(*scene) == saved
    return scene


def _check(controller, expected):
    source, other, target = _objects(expected)
    assert not history.live.width_problem(bpy.context), controller.width_live.status_text
    assert controller.width_displayed is controller.width_engine.committed is controller.width_mesh_owner.sample
    assert controller.width_displayed.alpha == target.data[mesh.DECAL_WIDTH_PROPERTY] == bevel._settings().envelope_debug_alpha
    binding = json.loads(target[reopen.RECIPE])["binding"]
    assert controller.width_build.selected == frozenset(mesh_identity.resolve(source, binding))
    assert mesh.decal_for_build(source, controller.width_build) == target
    actual = reopen._snapshot(source, other, target)
    for prop, value in expected["target"]["obj_props"].items():
        assert actual["target"]["obj_props"][prop] == value, (prop, value, actual["target"]["obj_props"][prop])
    assert actual == expected, [(obj, key) for obj in expected for key in expected[obj] if expected[obj][key] != actual[obj][key]]


def _prepare(path, saved):
    source, other, target = _load(path, saved)
    source.name, target.name = "RenamedSource", "RenamedTop"
    bpy.context.view_layer.update()
    scene = source, other, target
    before = reopen._snapshot(*scene)
    # A cancelled first edit binds the selected decal and synchronizes the panel before the Undo step.
    reopen._cancel(scene)
    controller = bevel._controller()
    _check(controller, before)
    return controller, before


def _pending(controller, before):
    history._drag(controller, True)
    width = bevel._settings().envelope_debug_alpha
    assert controller.width_live.busy
    assert controller.width_build.analysis_bundle.history.steps[-1].pending == width
    target = _objects(before)[2]
    assert target.data[mesh.DECAL_WIDTH_PROPERTY] == before["target"]["mesh_props"][mesh.DECAL_WIDTH_PROPERTY] < width
    return width


def _round_trip(path, saved):
    controller, before = _prepare(path, saved)
    assert bpy.ops.ed.undo_push(message="Initialize") == {"FINISHED"}
    assert bpy.ops.ed.undo_push(message="Reopened top decal") == {"FINISHED"}
    width = _pending(controller, before)
    assert bpy.ops.ed.undo_push(message="Confirm before COMMIT timer") == {"FINISHED"}
    history.fixture._pump()
    after = reopen._snapshot(*_objects(before))
    assert after["source"] == before["source"] and after["other"] == before["other"]
    assert after["target"]["positions"] != before["target"]["positions"]
    assert after["target"]["mesh_props"][mesh.DECAL_WIDTH_PROPERTY] == width
    _check(controller, after)
    for action, expected in ((bpy.ops.ed.undo, before), (bpy.ops.ed.redo, after)):
        previous = controller.width_engine
        assert action() == {"FINISHED"}
        assert previous.released and controller.width_engine is None
        bpy.context.view_layer.update()
        history._tick()
        _check(controller, expected)
    history._drag(controller, False)
    _check(controller, after)
    print("DECAL_REOPEN_UNDO_REDO_OK", width, flush=True)
    return after


def _save_pending(path, saved, expected):
    controller, before = _prepare(path, saved)
    destination = path.with_name("confirmed.blend")
    width = _pending(controller, before)
    _save(destination)  # No manual timer or scheduler callback between Enter and Save.
    assert expected["target"]["mesh_props"][mesh.DECAL_WIDTH_PROPERTY] == width
    scene = _load(destination, expected)
    reopen._cancel(scene)
    _check(bevel._controller(), expected)
    print("DECAL_REOPEN_PENDING_SAVE_OK", width, flush=True)


if __name__ == "__main__":
    cftuv.register()
    try:
        with tempfile.TemporaryDirectory(prefix="decal-reopen-history-") as directory:
            path = Path(directory) / "original.blend"
            saved = reopen._snapshot(*reopen._make())
            _save(path)
            expected = _round_trip(path, saved)
            _save_pending(path, saved, expected)
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("DECAL_REOPEN_HISTORY_BLENDER_OK", flush=True)
