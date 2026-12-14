"""SAVE-1. Запустить A, B, C по очереди отдельными процессами с одним временным каталогом.

blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_decal_reopen.py -- A <tmp>
"""

import hashlib
import json
import os
import sys
from pathlib import Path

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(Path(__file__).resolve().parent)]
sys.path.append(bpy.utils.user_resource("SCRIPTS", path="modules"))
import test_bevel_faces_build as bevel  # noqa: E402
from test_decal_multiple import _build, _confirm  # noqa: E402
from test_envelope_debug_bridge import _enter_edge_selection  # noqa: E402
from test_envelope_decal_width_live import _pump_all  # noqa: E402

import cftuv  # noqa: E402
from cftuv import envelope_production_mesh as mesh, envelope_width_live as live  # noqa: E402
from cftuv.envelope_width_adjust import KIND_CANCEL, KIND_MOVE, WidthEventV1, canonical_rna_width  # noqa: E402
from cftuv.envelope_width_session import ViewScaleV1, apply_step, begin_adjust, finish_adjust  # noqa: E402

RECIPE = "cftuv_decal_recipe_v1"
TOP_OFFSET = 0.03125
BOTTOM_OFFSET = 0.015625
VIEW = ViewScaleV1((0.0, 0.0), 0.001)


def _digest(values):
    return hashlib.sha256(json.dumps(values, sort_keys=True, allow_nan=False).encode()).hexdigest()


def _props(block):
    return {key: block[key] for key in block.keys() if key.startswith("cftuv_")}


def _identities(scene):
    return [(obj.session_uid, obj.data.session_uid, [getattr(m, "session_uid", None) for m in obj.data.materials])
            for obj in scene]


def _state(obj):
    data = obj.data
    return dict(
        name=obj.name, mesh=data.name, parent=obj.parent.name if obj.parent else None,
        matrix=[list(row) for row in obj.matrix_world], obj_props=_props(obj), mesh_props=_props(data),
        positions=_digest([list(v.co) for v in data.vertices]),
        topology=_digest([[list(e.vertices) for e in data.edges], [list(f.vertices) for f in data.polygons]]),
        edges=_digest([[e.use_seam, e.use_edge_sharp] for e in data.edges]),
        uv={layer.name: _digest([[*p.uv, p.pin_uv] for p in layer.data]) for layer in data.uv_layers},
        marks={a.name: [a.domain, _digest([p.value for p in a.data])] for a in data.attributes if a.data_type == "INT"},
        materials=[mat.name if mat else None for mat in data.materials],
        assignment=_digest([f.material_index for f in data.polygons]),
    )


def _snapshot(source, other, target):
    assert bpy.context.mode == "OBJECT" and bpy.context.active_object == target
    assert bpy.context.selected_objects == [target]
    assert not any(x.select for group in (source.data.vertices, source.data.edges, source.data.polygons) for x in group)
    assert set(source.children) == {target, other} and target.data != other.data
    for obj in (other, target):
        assert obj.data.uv_layers.active and obj.data.polygons
        assert len({tuple(p.uv) for p in obj.data.uv_layers.active.data}) >= 3
        assert mesh.DECAL_DOMAIN_ATTRIBUTE in obj.data.attributes and mesh.DECAL_OWNER_ATTRIBUTE in obj.data.attributes
    return dict(source=_state(source), other=_state(other), target=_state(target))


def _make():
    bevel._clean()
    bevel._settings().envelope_debug_workers = 0
    bevel._settings().envelope_debug_alpha = bevel.BOTH_ALPHA
    settings = bevel._decal_settings()
    settings.kernel_backend = "NATIVE"
    settings.drag_exact_ticks = True
    source = bevel._modifier_bevel("Fixture", "cube", 2, True)
    uv = source.data.uv_layers.new(name="SourceUV")
    uv.data[0].uv, uv.data[0].pin_uv = (0.125, 0.375), True
    for edge in source.data.edges:
        edge.use_seam = True
    top, bottom = (
        next(e.index for e in source.data.edges if all(source.data.vertices[v].co.z == z for v in e.vertices))
        for z in (1.0, -1.0)
    )
    _enter_edge_selection(source, [top])
    settings.offset = TOP_OFFSET
    target = _build(source, "TopTrim")
    saved = _state(target)
    _enter_edge_selection(source, [bottom])
    settings.offset = BOTTOM_OFFSET
    other = _build(source, "BottomTrim")
    assert target != other and _state(target) == saved
    assert target[mesh.DECAL_SELECTION_PROPERTY] != other[mesh.DECAL_SELECTION_PROPERTY]
    assert target[mesh.DECAL_BUILD_PROPERTY] < other[mesh.DECAL_BUILD_PROPERTY]
    assert json.loads(target[RECIPE]) != json.loads(other[RECIPE])
    bpy.ops.mesh.select_all(action="DESELECT")
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.object.select_all(action="DESELECT")
    target.select_set(True)
    bpy.context.view_layer.objects.active = target
    bpy.context.view_layer.update()
    return source, other, target


def _open(path, report):
    assert hashlib.sha256(path.read_bytes()).hexdigest() == report["sha256"]
    assert bpy.ops.wm.open_mainfile(filepath=str(path), load_ui=False, use_scripts=False) == {"FINISHED"}
    bpy.context.view_layer.update()
    assert getattr(bevel._controller(), "width_build", None) is None
    assert not bpy.ops.ed.undo.poll()
    scene = tuple(bpy.data.objects[report["saved"][key]["name"]] for key in ("source", "other", "target"))
    assert _snapshot(*scene) == report["saved"]
    return scene


def _poll():
    window = bpy.context.window_manager.windows[0]
    area = next(a for a in window.screen.areas if a.type == "VIEW_3D")
    region = next(r for r in area.regions if r.type == "WINDOW")
    with bpy.context.temp_override(window=window, area=area, region=region):
        return bpy.ops.hotspotuv.adjust_decal_width.poll()


def _cancel(scene):
    before = _snapshot(*scene)
    target = scene[2]
    width = target.data[mesh.DECAL_WIDTH_PROPERTY]
    assert _poll(), "the active saved decal cannot start Adjust Decal Width"
    assert getattr(bevel._controller(), "width_build", None) is None, "poll restored a live session"
    runtime = begin_adjust(bpy.context, (0.0, 0.0), VIEW)
    assert not isinstance(runtime, str), runtime
    assert runtime.start_width == width and runtime.offset == TOP_OFFSET, (runtime.start_width, runtime.offset)
    assert not live.width_problem(bpy.context)
    assert bevel._decal_settings().drag_exact_ticks
    applied, failed = bevel._counts(runtime.controller.width_live)
    step = runtime.session.handle(WidthEventV1(KIND_MOVE, 4.0, 0.0))
    apply_step(bpy.context, runtime, step)
    live.flush_event_frame(runtime.controller)
    _pump_all()
    assert bevel._counts(runtime.controller.width_live) == (applied + 1, failed)
    moved = _snapshot(*scene)
    assert target.data[mesh.DECAL_WIDTH_PROPERTY] == canonical_rna_width(step.width) > width
    assert moved["target"]["positions"] != before["target"]["positions"]
    assert moved["other"] == before["other"] and moved["source"] == before["source"]
    apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_CANCEL)))
    assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
    _pump_all()
    assert _snapshot(*scene) == before and bevel._settings().envelope_debug_alpha == width


def _edit(source, other, target):
    assert bevel._decal_settings().offset == BOTTOM_OFFSET
    source.name, target.name = "RenamedSource", "RenamedTop"
    bpy.context.view_layer.update()
    scene = source, other, target
    before = _snapshot(*scene)
    identities = _identities(scene)
    _cancel(scene)
    _confirm(target)
    after = _snapshot(*scene)
    assert identities == _identities(scene)
    assert before["source"] == after["source"] and before["other"] == after["other"]
    old, new = before["target"], after["target"]
    for key in ("materials", "assignment", "edges", "marks", "topology", "matrix"):
        assert old[key] == new[key], key
    for key in (mesh.DECAL_SELECTION_PROPERTY, mesh.DECAL_BUILD_PROPERTY):
        assert old["obj_props"][key] == new["obj_props"][key], key
    assert old["positions"] != new["positions"] and new["uv"].keys() == old["uv"].keys()
    assert target.data[mesh.DECAL_WIDTH_PROPERTY] > old["mesh_props"][mesh.DECAL_WIDTH_PROPERTY]
    assert min(v.co.z for v in target.data.vertices) > 0, "the width edit used the bottom seam"


def _refuse(scene, *codes):
    bpy.context.view_layer.update()
    before = _snapshot(*scene)
    identities = _identities(scene)
    reason = begin_adjust(bpy.context, (0.0, 0.0), VIEW)
    assert isinstance(reason, str) and any(code in reason for code in codes), reason
    assert getattr(bevel._controller(), "width_build", None) is None
    assert _snapshot(*scene) == before and _identities(scene) == identities
    return reason


def _switch(scene):
    source, other, target = scene
    before = _snapshot(*scene)
    for obj, offset in ((other, BOTTOM_OFFSET), (target, TOP_OFFSET)):
        bpy.ops.object.select_all(action="DESELECT")
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.context.view_layer.update()
        previous = bevel._controller().width_engine
        assert _poll() and previous is bevel._controller().width_engine
        runtime = begin_adjust(bpy.context, (0.0, 0.0), VIEW)
        assert not isinstance(runtime, str), runtime
        assert previous.released and runtime.offset == offset
        assert runtime.start_width == obj.data[mesh.DECAL_WIDTH_PROPERTY]
        assert mesh.decal_for_build(source, runtime.controller.width_build) == obj
        apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_CANCEL)))
        assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
    assert before == _snapshot(*scene)


def _verify(path, previous):
    scene = _open(path, previous)
    _cancel(scene)
    _switch(scene)
    scene = _open(path, previous)
    scene[0].data.vertices[0].co.x += 0.125
    scene[0].data.update()
    changed = _refuse(scene, "REOPEN_SOURCE_CHANGED", "REOPEN_IDENTITY_")
    scene = _open(path, previous)
    scene[2][RECIPE] = "{"
    corrupt = _refuse(scene, "REOPEN_RECIPE_INVALID")
    scene = _open(path, previous)
    scene[2].data.uv_layers.active.data[0].uv.x += 0.125
    scene[2].data.update()
    edited = _refuse(scene, "REOPEN_DECAL_CHANGED")
    scene = _open(path, previous)
    linked = bpy.data.objects.new("LinkedMesh", scene[2].data)
    bpy.context.scene.collection.objects.link(linked)
    assert linked.data.users > 1
    shared = _refuse(scene, "REOPEN_SHARED_DATA")
    assert linked.data == scene[2].data
    scene = _open(path, previous)
    scene[2].data.uv_layers.new(name="Artist UV")
    extra_uv = _refuse(scene, "REOPEN_DECAL_CHANGED")
    scene = _open(path, previous)
    scene[2].data.attributes.new("artist_mask", "INT", "POINT").data[0].value = 7
    extra_attr = _refuse(scene, "REOPEN_DECAL_CHANGED")
    scene = _open(path, previous)
    scene[2].data.uv_layers.active.data[0].pin_uv = True
    pinned = _refuse(scene, "REOPEN_DECAL_CHANGED")
    scene = _open(path, previous)
    del scene[2][RECIPE]
    before = _snapshot(*scene)
    assert not _poll() and _snapshot(*scene) == before
    return dict(changed=changed, corrupt=corrupt, edited=edited, shared=shared,
                extra_uv=extra_uv, extra_attr=extra_attr, pinned=pinned)


def _main():
    phase, directory = sys.argv[sys.argv.index("--") + 1:]
    assert phase in ("A", "B", "C")
    folder = Path(directory).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    assert Path(cftuv.__file__).resolve().is_relative_to(ROOT)
    cftuv.register()
    report = dict(phase=phase, pids=[os.getpid()], blender=bpy.app.version_string)
    if phase == "A":
        scene = _make()
    else:
        previous = "A" if phase == "B" else "B"
        path = folder / f"{previous}.blend"
        saved = json.loads((folder / f"{previous}.json").read_text(encoding="utf8"))
        assert saved["phase"] == previous and saved["blender"] == report["blender"]
        assert os.getpid() not in saved["pids"]
        report["pids"] = saved["pids"] + report["pids"]
        if phase == "B":
            scene = _open(path, saved)
            _edit(*scene)
        else:
            report["refusals"] = _verify(path, saved)
    if phase != "C":
        path = folder / f"{phase}.blend"
        report["saved"] = _snapshot(*scene)
        assert bpy.ops.wm.save_as_mainfile(filepath=str(path), copy=True, relative_remap=False) == {"FINISHED"}
        assert _snapshot(*scene) == report["saved"]
        report["sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    (folder / f"{phase}.json").write_text(json.dumps(report, indent=2), encoding="utf8")
    print("DECAL_REOPEN_BLENDER_OK", phase, report["pids"], flush=True)


if __name__ == "__main__":
    try:
        _main()
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
