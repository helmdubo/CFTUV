"""Blender 4.5 background. Несколько независимых сборок на одном источнике."""

import sys
import tempfile
from pathlib import Path

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_faces_build as bevel  # noqa: E402
from test_envelope_decal_width_live import _modal, _pump_all  # noqa: E402


def _build(source, material):
    from cftuv.envelope_production_mesh import find_decal_object

    bevel._decal_settings().material_name = material
    built, refused, status, _ = bevel._press(source, "BOTH")
    assert built and not refused, status
    target = find_decal_object(source)
    assert target is not None and target.parent == source, status
    assert target.active_material.name == material, (target.name, status)
    return target


def _state(target):
    from cftuv.envelope_production_mesh import DECAL_WIDTH_PROPERTY, mesh_content_digest

    mesh = target.data
    assert mesh.uv_layers.active and mesh.polygons
    return (
        target.session_uid, mesh.session_uid, mesh_content_digest(mesh), mesh[DECAL_WIDTH_PROPERTY],
        tuple(material.session_uid for material in mesh.materials),
    )


def _confirm(target):
    from cftuv.envelope_production_mesh import DECAL_WIDTH_PROPERTY, mesh_content_digest

    before = mesh_content_digest(target.data)
    controller = bevel._controller()
    applied, failed = bevel._counts(controller.width_live)
    _, widths, result = _modal((202.0, 205.0), confirm=True)
    assert result == "FINISHED" and widths[-1] > widths[0], result
    scheduler = bevel._pump_width_live()
    assert bevel._counts(scheduler) == (applied + 1, failed), scheduler.counters
    assert mesh_content_digest(target.data) != before
    assert target.data[DECAL_WIDTH_PROPERTY] == bevel._settings().envelope_debug_alpha


def _cancel(target, other, saved):
    from cftuv.envelope_production_mesh import DECAL_WIDTH_PROPERTY, mesh_content_digest
    from cftuv.envelope_width_adjust import KIND_CANCEL, KIND_MOVE, WidthEventV1, canonical_rna_width
    from cftuv.envelope_width_live import flush_event_frame
    from cftuv.envelope_width_session import ViewScaleV1, apply_step, begin_adjust, finish_adjust

    before = _state(target)
    original = mesh_content_digest(target.data)
    width = bevel._settings().envelope_debug_alpha
    bevel._decal_settings().drag_exact_ticks = True
    runtime = begin_adjust(bpy.context, (0.0, 0.0), ViewScaleV1(pivot=(0.0, 0.0), metres_per_pixel=0.001))
    assert not isinstance(runtime, str), runtime
    step = runtime.session.handle(WidthEventV1(KIND_MOVE, 4.0, 0.0))
    apply_step(bpy.context, runtime, step)
    flush_event_frame(bevel._controller())
    _pump_all()
    assert target.data[DECAL_WIDTH_PROPERTY] == canonical_rna_width(step.width)
    assert mesh_content_digest(target.data) != original
    assert _state(other) == saved, "the exact drag frame overwrote a sibling decal"
    apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_CANCEL)))
    assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
    assert _state(target) == before and _state(other) == saved
    assert bevel._settings().envelope_debug_alpha == width


def _undo_redo(names, siblings):
    import test_resident_history_blender as history

    controller = bevel._controller()
    before = _state(bpy.data.objects[names[2]])
    history._drag(controller, True)
    bpy.ops.ed.undo_push(message="Adjust second decal")
    _pump_all()
    after = _state(bpy.data.objects[names[2]])
    assert before != after
    for action, expected in ((bpy.ops.ed.undo, before), (bpy.ops.ed.redo, after)):
        assert action() == {"FINISHED"}
        bpy.context.view_layer.update()
        history._tick()
        source, first, second, third = (bpy.data.objects[name] for name in names)
        assert not history.live.width_problem(bpy.context), controller.width_live.status_text
        assert _state(second) == expected
        assert (_state(first), _state(third)) == siblings
    return source, first, second, third


def _reopen_and_rebuild(source, first, second, third, top):
    from cftuv.envelope_width_live import width_problem

    bpy.ops.object.mode_set(mode="OBJECT")
    names = (source.name, first.name, second.name, third.name)
    with tempfile.TemporaryDirectory(prefix="decal-multiple-") as directory:
        path = str(Path(directory) / "multiple.blend")
        assert bpy.ops.wm.save_as_mainfile(filepath=path, copy=True, relative_remap=False) == {"FINISHED"}
        assert bpy.ops.wm.open_mainfile(filepath=path, load_ui=False, use_scripts=False) == {"FINISHED"}
        source, first, second, third = (bpy.data.objects[name] for name in names)
        siblings = _state(first), _state(third)
        bpy.ops.ed.undo_push(message="Initialize")
        bpy.ops.ed.undo_push(message="Three decals")
        bevel._enter_edge_selection(source, [top])
        assert _build(source, "EdgeDecal") == second, "selection identity was lost on reload"
        assert set(source.children) == {first, second, third}
        assert (_state(first), _state(third)) == siblings

        bpy.ops.object.mode_set(mode="OBJECT")
        bpy.ops.ed.undo_push(message="Build second decal")
        source, first, second, third = _undo_redo(names, siblings)
        bpy.ops.object.select_all(action="DESELECT")
        second.select_set(True)
        bpy.context.view_layer.objects.active = second
        assert not width_problem(bpy.context), width_problem(bpy.context)
        old_name = second.name
        second.name = "Renamed"
        assert not width_problem(bpy.context)
        second.select_set(False)
        third.select_set(True)
        bpy.context.view_layer.objects.active = third
        assert width_problem(bpy.context), "the active sibling must not adjust the last build"
        assert not bpy.ops.hotspotuv.adjust_decal_width.poll()
        third.name = old_name
        bpy.data.objects.remove(second, do_unlink=True)
        bpy.context.view_layer.objects.active = source
        assert width_problem(bpy.context), "deleting the live target must not redirect edits to a sibling"
        bevel._settings().envelope_debug_alpha *= 1.2
        _pump_all()
        assert (_state(first), _state(third)) == siblings


def _run_multiple():
    from cftuv.envelope_production_mesh import mesh_content_digest

    bevel._clean()
    settings = bevel._settings()
    settings.envelope_debug_workers = 0
    settings.envelope_debug_alpha = bevel.BOTH_ALPHA
    source = bevel._modifier_bevel("Multi", "cube", 2, True)
    faces = {face.index for face in source.data.polygons if face.material_index == 1}
    for edge in source.data.edges:
        edge.use_seam = True
    top, bottom = (
        next(edge.index for edge in source.data.edges if all(source.data.vertices[i].co.z == height for i in edge.vertices))
        for height in (1.0, -1.0)
    )
    bevel._enter_face_selection(source, faces)
    first = _build(source, "FaceDecal")
    _confirm(first)
    saved = _state(first)

    bevel._enter_edge_selection(source, [top])
    second = _build(source, "EdgeDecal")
    assert first != second, "a different selection replaced the bevel decal"
    assert _state(first) == saved
    _cancel(second, first, saved)
    _confirm(second)
    assert _state(first) == saved
    confirmed = mesh_content_digest(second.data)
    assert _build(source, "EdgeDecal") == second, "changing width must not fork the selection"
    assert mesh_content_digest(second.data) == confirmed
    assert _state(first) == saved
    second_saved = _state(second)

    bevel._enter_edge_selection(source, [bottom])
    third = _build(source, "EdgeDecal")
    assert third not in (first, second), "two seams with the same material need distinct decals"
    assert _state(first) == saved and _state(second) == second_saved
    third_saved = _state(third)

    bevel._enter_face_selection(source, faces)
    assert _build(source, "FaceDecal") == first, "returning to the original selection must reuse its object"
    assert _state(second) == second_saved and _state(third) == third_saved
    assert set(source.children) == {first, second, third}
    _reopen_and_rebuild(source, first, second, third, top)


def _main():
    import cftuv

    cftuv.register()
    try:
        _run_multiple()
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("DECAL_MULTIPLE_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
