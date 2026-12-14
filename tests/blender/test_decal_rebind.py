"""blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tests/blender/test_decal_rebind.py"""

import json
import math
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_decal_reopen as reopen  # noqa: E402
import test_decal_reopen_faces as faces  # noqa: E402
from cftuv import envelope_decal_rebind as rebind  # noqa: E402
from cftuv import envelope_production_mesh as mesh, mesh_identity as identity  # noqa: E402


def _save(path):
    assert bpy.ops.wm.save_as_mainfile(filepath=str(path), copy=True, relative_remap=False) == {"FINISHED"}


def _open(path, names):
    assert bpy.ops.wm.open_mainfile(filepath=str(path), load_ui=False, use_scripts=False) == {"FINISHED"}
    bpy.context.view_layer.update()
    assert getattr(reopen.bevel._controller(), "width_build", None) is None
    objects = tuple(bpy.data.objects[name] for name in names)
    assert bpy.context.active_object == objects[-1] and bpy.context.selected_objects == [objects[-1]]
    return objects


def _active(target):
    bpy.ops.object.select_all(action="DESELECT")
    target.select_set(True)
    bpy.context.view_layer.objects.active = target
    bpy.context.view_layer.update()
    assert bpy.context.mode == "OBJECT" and bpy.context.selected_objects == [target]


def _binding(target):
    return json.loads(target[reopen.RECIPE])["binding"]


def _indices(source, target):
    binding = _binding(target)
    assert binding["mesh_id"] == source.data[identity.MESH_ID]
    indices = identity.resolve(source, binding)
    key = mesh.element_selection_key(indices, faces=binding["domain"] == "FACE")
    assert target[mesh.DECAL_SELECTION_PROPERTY] == key
    return indices


def _state(obj):
    data = obj.data
    selection = tuple(tuple(e.index for e in group if e.select) for group in (data.vertices, data.edges, data.polygons))
    return reopen._state(obj), data.get(identity.MESH_ID), data.get(identity.HIGH_WATER), selection


def _all_objects():
    objects = sorted(bpy.context.scene.objects, key=lambda obj: obj.name)
    return (bpy.context.active_object.name, sorted(o.name for o in bpy.context.selected_objects),
            sorted(m.session_uid for m in bpy.data.meshes), reopen._identities(objects), [_state(obj) for obj in objects])


def _deny(code, **kwargs):
    bpy.context.view_layer.update()
    before = _all_objects()
    assert bpy.ops.hotspotuv.rebind_decal.poll()
    try:
        result = bpy.ops.hotspotuv.rebind_decal(**kwargs)
    except RuntimeError as exc:  # Blender turns an operator's ERROR report into an exception.
        assert code in str(exc), (code, str(exc))
    else:
        assert result == {"CANCELLED"} and code in reopen.bevel._decal_settings().status, (code, result)
    bpy.context.view_layer.update()
    assert _all_objects() == before, code
    print("DECAL_REBIND_REFUSED", code, flush=True)


def _accept(scene, *, repair=False, reindexed=False, **kwargs):
    source, other, target = scene
    before, namespace, high, selection = _state(source)
    sibling = reopen._state(other)
    materials = reopen._state(target)["materials"]
    assert bpy.ops.hotspotuv.rebind_decal(confirmed=True, **kwargs) == {"FINISHED"}
    bpy.context.view_layer.update()
    assert bpy.context.active_object == target and bpy.context.selected_objects == [target]
    assert set(source.children) == {other, target} and reopen._state(target)["materials"] == materials
    after, new_namespace, new_high, new_selection = _state(source)
    assert new_selection == selection
    assert (new_namespace != namespace) == kwargs.get("fork", False)
    if repair:
        before["marks"].pop(identity.VERTEX_ID)
        after["marks"].pop(identity.VERTEX_ID)
    else:
        assert high == new_high
    assert before == after
    # Binding proofs may change with the vertex column or the new mesh namespace.
    actual = reopen._state(other)
    if kwargs.get("fork") or repair or reindexed:
        for state in (actual, sibling):
            state["obj_props"].pop(reopen.RECIPE)
            if reindexed:
                state["obj_props"].pop(mesh.DECAL_SELECTION_PROPERTY)
    assert actual == sibling


def _round_trip(path, scene, *, both=False):
    source, other, target = scene
    for group in (source.data.polygons, source.data.edges, source.data.vertices):
        for element in group:
            element.select = False
    source.data.update()
    bpy.context.view_layer.update()
    saved = [_state(obj) for obj in scene]
    names = [obj.name for obj in scene]
    _save(path)
    scene = _open(path, names)
    assert [_state(obj) for obj in scene] == saved
    source, other, target = scene
    selected = _indices(source, target)
    reopen._cancel(scene)
    assert reopen.bevel._controller().width_build.selected == frozenset(selected)
    if both:
        _indices(source, other)
        reopen._switch(scene)
    reopen._confirm(target)
    assert _state(source) == saved[0] and _state(other) == saved[1]
    assert reopen._state(target)["positions"] != saved[2][0]["positions"]


def _move(source):
    for v in source.data.vertices:
        if v.co.z > 0:
            v.co.z += 0.25
    source.data.update()
    bpy.context.view_layer.update()


def _saved_keys(scene, path):
    source, _, target = scene
    old = _binding(target)
    upper, = _indices(source, target)
    bpy.ops.object.select_all(action="DESELECT")
    reopen._enter_edge_selection(source, [])
    bm = bmesh.from_edit_mesh(source.data)
    replacement = next(e.index for e in bm.edges if e.index != upper and all(v.co.z == 1.0 for v in e.verts))
    swap = {upper: replacement, replacement: upper}
    bm.edges.sort(key=lambda edge: swap.get(edge.index, edge.index))
    bm.edges.index_update()
    bmesh.update_edit_mesh(source.data)
    bpy.ops.object.mode_set(mode="OBJECT")
    _active(target)
    _move(source)
    assert identity.resolve(source, old) == (replacement,) and not any(e.select for e in source.data.edges)
    old_top = max(v.co.z for v in target.data.vertices)
    _deny("REBIND_CONFIRM_REQUIRED")
    _accept(scene)
    assert _binding(target)["keys"] == old["keys"] and _indices(source, target) == (replacement,)
    assert abs(max(v.co.z for v in target.data.vertices) - old_top - 0.25) < 1e-5
    _round_trip(path, scene)


def _select(source, target, index):
    bpy.ops.object.select_all(action="DESELECT")
    reopen._enter_edge_selection(source, [index])
    bpy.ops.object.mode_set(mode="OBJECT")
    _active(target)
    assert [e.index for e in source.data.edges if e.select] == [index]


def _swap_indices(scene, path):
    source, other, target = scene
    lower, = _indices(source, other)
    upper, = _indices(source, target)
    old_keys = [_binding(obj)["keys"] for obj in (other, target)]
    markers = [obj[mesh.DECAL_SELECTION_PROPERTY] for obj in (other, target)]
    sibling_mesh = other.data.session_uid
    bpy.ops.object.select_all(action="DESELECT")
    reopen._enter_edge_selection(source, [])
    bm = bmesh.from_edit_mesh(source.data)
    swap = {lower: upper, upper: lower}
    bm.edges.sort(key=lambda edge: swap.get(edge.index, edge.index))
    bm.edges.index_update()
    bmesh.update_edit_mesh(source.data)
    bpy.ops.object.mode_set(mode="OBJECT")
    _active(target)
    assert [identity.resolve(source, _binding(obj)) for obj in (other, target)] == [(upper,), (lower,)]
    assert [obj[mesh.DECAL_SELECTION_PROPERTY] for obj in (other, target)] == markers
    _accept(scene, reindexed=True)
    assert other.data.session_uid == sibling_mesh
    assert [obj[mesh.DECAL_SELECTION_PROPERTY] for obj in (other, target)] == markers[::-1]
    assert [_indices(source, obj) for obj in (other, target)] == [(upper,), (lower,)]
    assert [_binding(obj)["keys"] for obj in (other, target)] == old_keys
    _active(other)
    _accept((source, target, other))
    assert [_indices(source, obj) for obj in (other, target)] == [(upper,), (lower,)]
    assert [_binding(obj)["keys"] for obj in (other, target)] == old_keys
    _active(target)
    _round_trip(path, scene, both=True)


def _replace(scene, path):
    source, other, target = scene
    lower, = _indices(source, other)
    sibling = _binding(other)
    upper, = _indices(source, target)
    _deny("REBIND_SELECT_SOURCE_EDGES", confirmed=True, use_selection=True)
    _select(source, target, lower)
    _deny("REBIND_SELECTION_CONFLICT", confirmed=True, use_selection=True)
    edge = source.data.edges[upper]
    a, b = edge.vertices
    replacement = next(e.index for e in source.data.edges if e.index != upper and a in tuple(e.vertices)
                       and all(source.data.vertices[v].co.z == 1.0 for v in e.vertices))
    _select(source, target, replacement)
    high = source.data[identity.HIGH_WATER]
    ids = source.data.attributes[identity.VERTEX_ID].data
    ids[b].value = ids[a].value
    original = [row.value for row in ids]
    source.data.update()
    _deny("MESH_IDENTITY_KEYS_AMBIGUOUS", confirmed=True)
    _deny("REBIND_CONFIRM_REQUIRED", use_selection=True)
    _accept(scene, repair=True, use_selection=True)
    repaired = [row.value for row in source.data.attributes[identity.VERTEX_ID].data]
    assert {i for i, pair in enumerate(zip(original, repaired)) if pair[0] != pair[1]} == {a, b}
    assert min(repaired[a], repaired[b]) > high and len(set(repaired)) == len(repaired)
    assert source.data[identity.HIGH_WATER] >= max(repaired)
    assert _indices(source, target) == (replacement,)
    assert _binding(target)["keys"] == [sorted(repaired[v] for v in source.data.edges[replacement].vertices)]
    assert _indices(source, other) == (lower,)
    assert _binding(other)["proof"] != sibling["proof"]
    assert _binding(other) == dict(sibling, proof=_binding(other)["proof"])
    _round_trip(path, scene, both=True)


def _topology(scene, path):
    source, _, target = scene
    upper, = _indices(source, target)
    binding = _binding(target)
    data = source.data
    high, faces_before = data[identity.HIGH_WATER], len(data.polygons)
    original = [v.value for v in data.attributes[identity.VERTEX_ID].data]
    bpy.ops.object.select_all(action="DESELECT")
    reopen._enter_edge_selection(source, [])
    bm = bmesh.from_edit_mesh(data)
    bm.faces.new([bm.verts.new(p) for p in ((5, 0, 0), (6, 0, 0), (5, 1, 0))])
    bmesh.update_edit_mesh(data, destructive=True)
    bpy.ops.object.mode_set(mode="OBJECT")
    _active(target)
    assert len(data.polygons) == faces_before + 1
    assert [v.value for v in data.attributes[identity.VERTEX_ID].data] == original + [0, 0, 0]
    _deny("REBIND_CONFIRM_REQUIRED")
    _accept(scene, repair=True)
    current = [v.value for v in data.attributes[identity.VERTEX_ID].data]
    assert current[:-3] == original and min(current[-3:]) > high and len(set(current)) == len(current)
    assert data[identity.HIGH_WATER] >= max(current)
    assert _indices(source, target) == (upper,) and _binding(target)["keys"] == binding["keys"]
    assert _binding(target)["proof"] != binding["proof"]
    _round_trip(path, scene)


def _copy(obj, parent=None):
    copied = obj.copy()
    copied.data = obj.data.copy()
    copied.parent = parent
    bpy.context.scene.collection.objects.link(copied)
    return copied


def _failed_publication(scene):
    source, _, target = scene
    controller = reopen.bevel._controller()
    engine, record = controller.width_engine, controller.width_build
    assert engine is not None and not engine.released
    publish, rollback = rebind._publish, identity.rollback_rebind
    candidates, namespaces = [], []

    def fail_last_write(parent, decal, plan, candidate, updates):
        assert parent == source and decal == target and plan.forked
        candidates.append(candidate.session_uid)
        publish(parent, decal, plan, candidate, [*updates, (decal, "invalid_value", object())])

    def observe_rollback(parent, plan):
        namespaces.append(parent.data[identity.MESH_ID])
        rollback(parent, plan)

    before = source.data[identity.MESH_ID]
    with patch.object(rebind, "_publish", fail_last_write), patch.object(identity, "rollback_rebind", observe_rollback):
        _deny("Rebind failed", confirmed=True, fork=True)
    assert len(namespaces) == 1 and namespaces[0] != before == source.data[identity.MESH_ID]
    assert len(candidates) == 1 and candidates[0] not in {m.session_uid for m in bpy.data.meshes}
    assert "invalid_value" not in target.keys()
    assert controller.width_engine is engine and not engine.released and controller.width_build is record


def _fork(scene, path):
    source, other, target = scene
    reopen._cancel(scene)
    original = {o.name: _state(o) for o in scene}
    indices = [_indices(source, obj) for obj in (other, target)]
    copied = _copy(source)
    copy = copied, _copy(other, copied), _copy(target, copied)
    _active(copy[2])
    assert copied.data[identity.MESH_ID] == source.data[identity.MESH_ID]
    _deny("MESH_IDENTITY_NAMESPACE_COLLISION", confirmed=True)
    _deny("REBIND_CONFIRM_REQUIRED", fork=True)
    _failed_publication(copy)
    _accept(copy, fork=True)
    assert [_indices(copied, obj) for obj in copy[1:]] == indices
    assert [_indices(source, obj) for obj in scene[1:]] == indices
    assert {o.name: _state(o) for o in scene} == original
    _round_trip(path, copy, both=True)
    assert {name: _state(bpy.data.objects[name]) for name in original} == original


def _duplicate(scene):
    source, _, target = scene
    duplicate = _copy(target, source)
    _active(target)
    assert duplicate[reopen.RECIPE] == target[reopen.RECIPE] and duplicate.data != target.data
    _deny("REBIND_SELECTION_CONFLICT", confirmed=True)


def _protected(scene, edit_uv):
    source, _, target = scene
    _move(source)
    if edit_uv:
        target.data.uv_layers.active.data[0].uv.x += 0.125
    else:
        target.data.vertices[0].co.x += 0.125
    target.data.update()
    _deny("REOPEN_DECAL_CHANGED", confirmed=True)


def _smooth(scene):
    data = scene[2].data
    assert data.polygons and not any(face.use_smooth for face in data.polygons)
    data.attributes.remove(data.attributes["sharp_face"])
    data.update()
    assert all(face.use_smooth for face in data.polygons)
    _deny("REOPEN_DECAL_CHANGED", confirmed=True)
    assert "sharp_face" not in data.attributes and all(face.use_smooth for face in data.polygons)


def _damaged_output(scene):
    data = scene[2].data
    original = data[rebind.saved.OUTPUT]
    damaged = ("1" if original[0] == "0" else "0") + original[1:]
    data[rebind.saved.OUTPUT] = damaged
    _deny("REOPEN_DECAL_CHANGED", confirmed=True)
    assert data[rebind.saved.OUTPUT] == damaged


def _stale_confirmation(scene):
    from cftuv.envelope_decal_rebind_operator import HOTSPOTUV_OT_RebindDecal as operator

    source, _, target = scene
    reports = []
    tool = SimpleNamespace(fork=False, use_selection=False, report=lambda _, message: reports.append(message))
    manager = SimpleNamespace(invoke_props_dialog=lambda *a, **kw: {"RUNNING_MODAL"})
    context = SimpleNamespace(active_object=target, window_manager=manager)
    before = _all_objects()
    assert operator.invoke(tool, context, None) == {"RUNNING_MODAL"}
    assert tool.confirmed and tool._count == 1 and before == _all_objects()
    _move(source)
    before = _all_objects()
    assert operator.execute(tool, context) == {"CANCELLED"}
    assert "REBIND_TARGET_CHANGED" in reports[-1] and _all_objects() == before


def _detached_sibling(scene):
    source, other, target = scene
    index, = _indices(source, other)
    other.parent = None
    _select(source, target, index)
    _deny("REBIND_SELECTION_CONFLICT", confirmed=True, use_selection=True)


def _repeat(scene, edit):
    source, _, target = scene
    reopen._cancel(scene)
    if edit == "missing":
        del target.data[rebind.saved.OUTPUT]
    if edit in ("uv", "missing"):
        target.data.uv_layers.active.data[0].uv.x += 0.25
    elif edit == "layer":
        target.data.attributes.new("artist_mask", "INT", "FACE")
    else:
        _copy(source)
    bpy.context.view_layer.update()
    before = _all_objects()
    problem = reopen.begin_adjust(bpy.context, (0.0, 0.0), reopen.VIEW)
    expected = "MESH_IDENTITY_NAMESPACE_COLLISION" if edit == "copy" else "REOPEN_DECAL_CHANGED"
    assert isinstance(problem, str) and expected in problem, problem
    assert _all_objects() == before


def _legacy_output(scene):
    target = scene[2]
    del target.data[rebind.saved.OUTPUT]
    del target.data[rebind.saved.MAPPING]
    _deny("REBIND_UNVERIFIED_OUTPUT", confirmed=True)
    reopen._cancel(scene)
    assert rebind.saved.OUTPUT not in target.data
    target.data.uv_layers.active.data[0].uv.x += 0.25
    before = _all_objects()
    problem = reopen.begin_adjust(bpy.context, (0.0, 0.0), reopen.VIEW)
    assert isinstance(problem, str) and "REOPEN_DECAL_CHANGED" in problem, problem
    assert _all_objects() == before


def _history(scene):
    names = [o.name for o in scene]
    _move(scene[0])
    before = [_state(obj) for obj in scene]
    assert bpy.ops.ed.undo_push(message="Initialize") == {"FINISHED"}
    assert bpy.ops.ed.undo_push(message="Before Rebind") == {"FINISHED"}
    _accept(scene)
    after = [_state(obj) for obj in scene]
    assert after != before
    assert bpy.ops.ed.undo_push(message="After Rebind") == {"FINISHED"}
    for action, expected in ((bpy.ops.ed.undo, before), (bpy.ops.ed.redo, after)):
        assert action() == {"FINISHED"}
        bpy.context.view_layer.update()
        assert [_state(bpy.data.objects[name]) for name in names] == expected
    print("REBIND_UNDO_REDO_OK")


def _tube():
    # A fresh conformal solve needs the artist's Edit Mode. Do not silently
    # recycle depths computed on the old mesh, or enter Edit Mode behind their back.
    reopen.bevel._clean()
    count = 8
    points = [(math.cos(i * math.tau / count), math.sin(i * math.tau / count), z)
              for z in (0, 1) for i in range(count)]
    faces = [(i, (i + 1) % count, count + (i + 1) % count, count + i) for i in range(count)]
    data = bpy.data.meshes.new("Ring")
    data.from_pydata(points, [], faces)
    data.update()
    source = bpy.data.objects.new("Ring", data)
    bpy.context.collection.objects.link(source)
    ring = [e.index for e in data.edges if max(e.vertices) < count]
    reopen._enter_edge_selection(source, ring)
    target = reopen._build(source, "Trim")
    assert json.loads(target[reopen.RECIPE])["depths"]
    bpy.ops.object.mode_set(mode="OBJECT")
    _active(target)
    _move(source)
    _deny("REBIND_CONFORMAL_REQUIRES_EDIT_MODE", confirmed=True)


def _faces(path):
    source, target, selected, sources = faces._bake(faces.BOTH, False)
    _active(target)
    _move(source)
    before = _state(source)
    keys = _binding(target)["keys"]
    mapping = target.data[mesh.HOTSPOT_MESH_PROPERTY]
    assert bpy.ops.hotspotuv.rebind_decal(confirmed=True) == {"FINISHED"}
    assert _state(source) == before and frozenset(_indices(source, target)) == selected
    assert _binding(target)["keys"] == keys and target.data[mesh.HOTSPOT_MESH_PROPERTY] == mapping
    fixed = faces._mapping(target, faces.BOTH)
    saved = reopen._state(source), reopen._state(target)
    _save(path)
    source, target = faces._load(path, saved)
    faces._commit(target, faces.BOTH, False, selected, sources)
    assert faces._mapping(target, faces.BOTH) == fixed and _state(source) == before


def _main(folder):
    scene = reopen._make()
    names = [obj.name for obj in scene]
    base = folder / "original.blend"
    _save(base)
    for case in (_saved_keys, _replace, _fork, _topology, _swap_indices):
        case(_open(base, names), folder / f"{case.__name__}.blend")
        print("DECAL_REBIND_OK", case.__name__, flush=True)
    _duplicate(_open(base, names))
    for edit_uv in (True, False):
        _protected(_open(base, names), edit_uv)
    _smooth(_open(base, names))
    _damaged_output(_open(base, names))
    _stale_confirmation(_open(base, names))
    _detached_sibling(_open(base, names))
    for edit in ("uv", "missing", "layer", "copy"):
        _repeat(_open(base, names), edit)
    _legacy_output(_open(base, names))
    _history(_open(base, names))
    _tube()
    _faces(folder / "faces.blend")


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    reopen.cftuv.register()
    try:
        with tempfile.TemporaryDirectory(prefix="decal-rebind-") as directory:
            _main(Path(directory))
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("DECAL_REBIND_BLENDER_OK", flush=True)
