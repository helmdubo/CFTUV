"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_decal_reopen_faces.py"""

import sys
import tempfile
from pathlib import Path

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_decal_reopen as reopen  # noqa: E402
import test_bevel_both_hotspot as hotspot  # noqa: E402
import test_bevel_faces_build as bevel  # noqa: E402
from test_bevel_strip_sides import _strip_with_cap  # noqa: E402
from test_decal_multiple import _confirm  # noqa: E402
from test_envelope_decal_width_live import _modal  # noqa: E402

import cftuv  # noqa: E402
from cftuv import envelope_production_mesh as mesh  # noqa: E402
from cftuv.bevel_faces import BOTH, STRIP_BOUNDARIES  # noqa: E402
from cftuv.hotspot_blender import mesh_record  # noqa: E402


def _bake(side, sides_only):
    bevel._clean()
    bevel._settings().envelope_debug_workers = 0
    options = bevel._decal_settings()
    options.kernel_backend = "NATIVE"
    options.strip_sides_only = sides_only
    options.material_name = mesh.DEFAULT_DECAL_MATERIAL
    options.offset = 0.005 if side == STRIP_BOUNDARIES else mesh.DEFAULT_DECAL_OFFSET
    if side == BOTH and sides_only:
        # A partial strip has two rails and four exposed junction edges. Only the rails emit.
        source, selected, _, rails, _ = _strip_with_cap()
    else:
        bevel._settings().envelope_debug_alpha = 0.025 if side == STRIP_BOUNDARIES else bevel.BOTH_ALPHA
        source = bevel._modifier_bevel("Faces", "cube", 3 if side == STRIP_BOUNDARIES else 2, True)
        selected = {f.index for f in source.data.polygons if f.material_index == 1}
        bevel._enter_face_selection(source, selected)
        rails = None
    hotspot._markup()
    hotspot._hotspot(True, 1 if side == BOTH else 0)
    before = bevel._mesh_state(source)
    built, refused, status, _ = bevel._press(source, side)
    assert built and not refused and bevel._mesh_state(source) == before, status
    target = mesh.find_decal_object(source)
    assert target and target.get(reopen.RECIPE), status
    record = bevel._controller().width_build
    assert record.analysis_bundle.face.build.plan.selected == selected
    if rails is not None:
        assert record.selected == rails and len(rails) == 2
    bpy.ops.mesh.select_all(action="DESELECT")
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.context.view_layer.update()
    return source, target, frozenset(selected), record.selected


def _activate(source, target):
    bpy.ops.object.select_all(action="DESELECT")
    target.select_set(True)
    bpy.context.view_layer.objects.active = target
    bpy.context.view_layer.update()
    assert bpy.context.selected_objects == [target] and set(source.children) == {target}
    assert not any(f.select for f in source.data.polygons)


def _load(path, saved):
    assert bpy.ops.wm.open_mainfile(filepath=str(path), load_ui=False, use_scripts=False) == {"FINISHED"}
    source, target = (bpy.data.objects[state["name"]] for state in saved)
    _activate(source, target)
    assert getattr(bevel._controller(), "width_build", None) is None
    assert getattr(bevel._controller(), "width_engine", None) is None
    assert (reopen._state(source), reopen._state(target)) == saved
    return source, target


def _mapping(target, side):
    record, error = mesh_record(target.data)
    assert record and not error and bool(record.segments) == (side == BOTH), error
    assert record.mapping(record.default).mark == hotspot._marks()[1 if side == BOTH else 0]
    assert len({tuple(loop.uv) for loop in target.data.uv_layers.active.data}) > 2
    return bevel._copy_positions(target.data) if side == BOTH else None


def _commit(target, side, sides_only, selected, sources):
    # Saved policy must win even if the next Build would use a different face mode.
    options = bevel._decal_settings()
    options.face_side = STRIP_BOUNDARIES if side == BOTH else BOTH
    options.strip_sides_only = not sides_only
    hotspot._hotspot(False)
    assert reopen._poll() and getattr(bevel._controller(), "width_build", None) is None
    width = target.data[mesh.DECAL_WIDTH_PROPERTY]
    # Same pointer path as _confirm, but the first begin_adjust creates the missing controller.
    runtime, widths, result = _modal((202.0, 205.0), confirm=True)
    assert result == "FINISHED" and runtime.start_width == width < widths[-1]
    controller = runtime.controller
    applied, failed = bevel._counts(controller.width_live)
    scheduler = bevel._pump_width_live()
    assert bevel._counts(scheduler) == (applied + 1, failed), scheduler.counters
    assert target.data[mesh.DECAL_WIDTH_PROPERTY] == bevel._settings().envelope_debug_alpha > width
    record = controller.width_build
    plan = record.analysis_bundle.face.build.plan
    assert plan.selected == selected and record.selected == sources
    assert options.face_side == plan.side == side
    assert options.strip_sides_only == plan.strip_sides_only == sides_only


def _run(path, side, sides_only):
    source, target, selected, sources = _bake(side, sides_only)
    saved = reopen._state(source), reopen._state(target)
    fixed = _mapping(target, side)
    assert bpy.ops.wm.save_as_mainfile(filepath=str(path), copy=True, relative_remap=False) == {"FINISHED"}
    _activate(source, target)
    _confirm(target)
    expected = reopen._state(target)
    assert expected["positions"] != saved[1]["positions"] and expected["uv"] != saved[1]["uv"]
    assert bevel._controller().width_build and bevel._controller().width_engine

    source, target = _load(path, saved)
    ids = reopen._identities((source, target))
    _commit(target, side, sides_only, selected, sources)
    assert _mapping(target, side) == fixed
    assert reopen._identities((source, target)) == ids and not any(f.select for f in source.data.polygons)
    assert reopen._state(source) == saved[0]
    actual = reopen._state(target)
    assert actual == expected, [key for key in expected if expected[key] != actual[key]]

    source, target = _load(path, saved)
    target.data.uv_layers.active.data[0].uv.x += 0.125
    target.data.update()
    bpy.context.view_layer.update()
    edited = reopen._state(target)
    assert edited["uv"] != saved[1]["uv"]
    reason = reopen.begin_adjust(bpy.context, (0.0, 0.0), reopen.VIEW)
    assert isinstance(reason, str) and "REOPEN_DECAL_CHANGED" in reason, reason
    assert getattr(bevel._controller(), "width_build", None) is None
    assert (reopen._state(source), reopen._state(target)) == (saved[0], edited)
    print("DECAL_REOPEN_FACES", side, "sides_only", sides_only, len(selected), len(sources), reason, flush=True)


if __name__ == "__main__":
    cftuv.register()
    try:
        with tempfile.TemporaryDirectory(prefix="decal-reopen-faces-") as directory:
            for side, sides_only in ((BOTH, False), (BOTH, True), (STRIP_BOUNDARIES, True)):
                _run(Path(directory) / f"{side}-{sides_only}.blend", side, sides_only)
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("DECAL_REOPEN_FACES_BLENDER_OK", flush=True)
