"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_wall_cut.py"""

import json
import math
import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

import bmesh
import bpy
from mathutils import Matrix, Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_decal_reopen as reopen  # noqa: E402
import test_scaffold_panel as panel  # noqa: E402


def _fixture(*, fresh=False):
    reopen.bevel._clean()
    reopen.bevel._settings().envelope_debug_workers = 0
    reopen.bevel._settings().envelope_debug_alpha = reopen.bevel.BOTH_ALPHA
    reopen.bevel._decal_settings().kernel_backend = "NATIVE"
    bm = bmesh.new()
    for x in (0, 5):
        bmesh.ops.create_cube(bm, size=2.0, matrix=Matrix.Translation((x, 0, 0)), calc_uvs=False)
    for edge in bm.edges:
        edge.seam = True
    mesh = bpy.data.meshes.new("Two rooms")
    bm.faces.index_update()
    bm.normal_update()
    for layer_index, name in enumerate(() if fresh else ("Lightmap", "Wall")):
        layer = bm.loops.layers.uv.new(name)
        for face in bm.faces:
            for i, loop in enumerate(face.loops):
                loop[layer].uv = (face.index / 4 + (i in (1, 2)) / 8, layer_index + (i >= 2) / 8)
                loop[layer].pin_uv = i == 1 and (not layer_index or abs(face.normal.z) > 0.5)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    mesh.materials.append(bpy.data.materials.new("Plaster"))
    if not fresh:
        mesh.uv_layers.active_index = 1
    source = bpy.data.objects.new("Rooms", mesh)
    bpy.context.scene.collection.objects.link(source)
    reopen._enter_edge_selection(source, [])
    _select(source, (-1, -1))
    if fresh:
        return source
    manual = reopen._build(source, "Manual trim")
    _check_decal(manual, (-1, -1))
    reopen.bevel._decal_settings().material_name = "Auto trim"
    return source, manual


def _vertical(bm):
    edges = {tuple(e.verts[0].co.xy): e for e in bm.edges if e.verts[0].co.z != e.verts[1].co.z}
    assert len(edges) == 8 and all(e.seam and len(e.link_faces) == 2 for e in edges.values())
    return edges


def _select(source, *corners):
    assert bpy.context.mode == "EDIT_MESH" and bpy.context.active_object == source
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(source.data)
    edges = _vertical(bm)
    for xy in corners:
        edges[xy].select_set(True)
        bm.select_history.add(edges[xy])
    bmesh.update_edit_mesh(source.data, destructive=False)


def _check_cut(source, corner):
    bm = bmesh.from_edit_mesh(source.data)
    uv = bm.loops.layers.uv.active
    seen = 0
    walls = set()
    for xy, edge in _vertical(bm).items():
        if abs(xy[0] - corner[0]) > 2:
            continue
        seen += 1
        walls.update(edge.link_faces)
        for v in edge.verts:
            a, b = [loop[uv].uv for face in edge.link_faces for loop in face.loops if loop.vert == v]
            distance = (a - b).length
            assert math.isfinite(distance) and (distance > 1e-5) == (xy == corner), (
                "wrong UV split", corner, tuple(v.co), tuple(a), tuple(b))
    assert seen == len(walls) == 4
    for face in walls:
        points = [loop[uv].uv for loop in face.loops]
        area = sum(a.x * b.y - a.y * b.x for a, b in zip(points, points[1:] + points[:1]))
        assert abs(area) > 1e-9, ("collapsed wall", face.index)


def _check_decal(obj, corner):
    data = obj.data
    assert obj[reopen.RECIPE] and data.polygons and data.uv_layers.active
    assert len({tuple(p.uv) for p in data.uv_layers.active.data}) >= 3
    points = [obj.matrix_local @ v.co for v in data.vertices]
    assert max(math.dist(v.xy, corner) for v in points) < 0.5, (obj.name, corner)
    assert min(v.z for v in points) < -0.9 and max(v.z for v in points) > 0.9


def _source_state(source, moving=None):
    assert bpy.context.active_object == source and bpy.context.selected_objects == [source]
    assert bpy.context.mode == "EDIT_MESH"
    bm = bmesh.from_edit_mesh(source.data)
    active = bm.loops.layers.uv.active.name
    assert active == "Wall" and set(bm.loops.layers.uv.keys()) == {"Wall", "Lightmap"}
    loops = []
    for face in bm.faces:
        wall = moving is not None and abs(face.normal.z) < 0.5 and abs(face.calc_center_median().x - moving[0]) <= 2
        for loop in face.loops:
            for name, layer in bm.loops.layers.uv.items():
                item = loop[layer]
                xy = None if wall and name == active else tuple(item.uv)
                loops.append((face.index, loop.vert.index, name, xy, item.pin_uv, item.select, item.select_edge))
    return dict(
        uv=loops,
        vertices=[tuple(v.co) for v in bm.verts],
        edges=[(tuple(v.index for v in e.verts), e.seam, e.smooth) for e in bm.edges],
        materials=([m.name for m in source.data.materials], [f.material_index for f in bm.faces]),
        attributes={name: [v[layer] for v in bm.verts] for name, layer in bm.verts.layers.int.items()},
        mode=tuple(bpy.context.tool_settings.mesh_select_mode),
        selection=[[item.index for item in group if item.select] for group in (bm.verts, bm.edges, bm.faces)],
        history=[(type(item).__name__, item.index) for item in bm.select_history],
    )


def _snapshot(source):
    bpy.context.view_layer.update()
    return dict(
        source=_source_state(source),
        decals={obj.name: reopen._state(obj) for obj in source.children},
        properties=[{item.name: dict(item.items()) for item in group} for group in (bpy.data.objects, bpy.data.meshes)],
        identities=[sorted((item.name, item.session_uid) for item in group)
                    for group in (bpy.data.objects, bpy.data.meshes, bpy.data.materials)],
    )


def _same(actual, saved):
    assert actual == saved, [key for key in saved if actual.get(key) != saved[key]]


def _refuse(source, code, **options):
    before = _snapshot(source)
    assert bpy.ops.hotspotuv.move_wall_cut.poll()
    try:
        result = bpy.ops.hotspotuv.move_wall_cut(**options)
    except RuntimeError as exc:
        assert code in str(exc), (code, exc)
    else:
        assert result == {"CANCELLED"} and code in reopen.bevel._decal_settings().status, (code, result)
    _same(_snapshot(source), before)
    print("WALL_CUT_REFUSED", code, flush=True)


def _rollback(source, **options):
    from cftuv import envelope_wall_cut

    write = envelope_wall_cut._write_records

    def fail(*args, **kwargs):
        write(*args, **kwargs)
        raise RuntimeError("WALL_CUT_TEST_FAILURE")

    with patch.object(envelope_wall_cut, "_write_records", side_effect=fail) as publish:
        _refuse(source, "WALL_CUT_TEST_FAILURE", confirmed=True, **options)
        publish.assert_called_once()


def _move(source, corner, target=None, **options):
    before = _source_state(source, corner)
    siblings = {obj: (reopen._identities([obj]), reopen._state(obj)) for obj in source.children if obj != target}
    previous = target[reopen.RECIPE] if target else None
    assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True, **options) == {"FINISHED"}
    bpy.context.view_layer.update()
    _same(_source_state(source, corner), before)
    _check_cut(source, corner)
    if options.get("create_decal"):
        target, = set(source.children) - siblings.keys()
    assert set(source.children) == set(siblings) | ({target} if target else set())
    for obj, saved in siblings.items():
        assert (reopen._identities([obj]), reopen._state(obj)) == saved, obj.name
    if target:
        _check_decal(target, corner)
        assert previous != target[reopen.RECIPE]
    return target


def _history_state():
    source = bpy.context.active_object
    bm = bmesh.from_edit_mesh(source.data)
    layers = bm.loops.layers
    layer = layers.uv.active
    return dict(
        uv=[tuple(loop[layer].uv) for face in bm.faces for loop in face.loops] if layer else None,
        homes={name: [tuple(loop[home]) for face in bm.faces for loop in face.loops]
               for name, home in layers.float_vector.items()},
        flags={name: [loop[flag] for face in bm.faces for loop in face.loops] for name, flag in layers.bool.items()},
        ids=sorted(bm.verts.layers.int.keys()),
        source={key: value.to_dict() if hasattr(value, "to_dict") else value for key, value in source.data.items()},
        children={o.name: reopen._state(o) for o in source.children},
        meshes=sorted(m.name for m in bpy.data.meshes),
    )


def _history():
    from cftuv import envelope_wall_cut as cut

    source = _fixture(fresh=True)
    baseline = _history_state()
    assert baseline["uv"] is None and not baseline["ids"] and not baseline["homes"]
    # Fail after the first mesh ID, UV map, child and journal are all written.
    writer = cut._write_records

    def fail(*args):
        writer(*args)
        raise RuntimeError("WALL_CUT_FRESH_FAILURE")

    with patch.object(cut, "_write_records", side_effect=fail):
        try:
            bpy.ops.hotspotuv.move_wall_cut(confirmed=True, create_decal=True)
        except RuntimeError as exc:
            assert "WALL_CUT_FRESH_FAILURE" in str(exc), exc
        else:
            raise AssertionError("expected failure")
    _same(_history_state(), baseline)

    for xy, create in (((1, -1), False), ((1, 1), False), ((-1, 1), True), ((-1, -1), False)):
        source = bpy.context.active_object
        _select(source, xy)
        bpy.ops.ed.undo_push(message="Before wall edit")
        before = _history_state()
        assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True, create_decal=create) == {"FINISHED"}
        _check_cut(source, xy)
        bpy.ops.ed.undo_push(message="After wall edit")
        after = _history_state()
        assert before["uv"] != after["uv"] and before["source"] != after["source"] and not after["homes"]
        assert bpy.ops.ed.undo() == {"FINISHED"}
        _same(_history_state(), before)
        assert bpy.ops.ed.redo() == {"FINISHED"}
        _same(_history_state(), after)
    print("WALL_HISTORY_OK", flush=True)


def _unwrap(source, straighten=False):
    """Button U or S on this object, from Edit Mode as well."""
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    panel._only(source)
    assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=straighten) == {"FINISHED"}
    return [tuple(p.vector) for p in source.data.uv_layers.active.uv]


def _in_the_working_map():
    """The cut writes the home of its wall as a button does: its answer and the scale it has, 1 without a height.

    So the next unwrap finds no hand of the user: neither the other place nor the other scale is one."""
    from contextlib import contextmanager
    from cftuv import envelope_wall_cut as cut
    from cftuv.scaffold_uv_operator import home_name

    settings = bpy.context.scene.hotspotuv_settings
    settings.target_texel_density, settings.texture_size, settings.uv_scale = 512, 2048, 1.
    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    bpy.context.scene.hotspotuv_decal_mesh.uv_height_mode = "OFF"
    source = _fixture(fresh=True)
    first = _unwrap(source)
    mesh = source.data
    wall = [i for p in mesh.polygons if abs(p.normal.z) < .5 and p.center.x > 3 for i in p.loop_indices]
    cap, = (p for p in mesh.polygons if p.normal.z > .5 and p.center.x > 3)
    for i in cap.loop_indices:
        mesh.uv_layers.active.uv[i].vector.x += 9.
    key, laid = home_name("Scaffold"), [tuple(p.vector) for p in mesh.uv_layers.active.uv]
    assert len(wall) == 16 and laid != first and mesh.uv_layers.active.name == "Scaffold"
    reopen._enter_edge_selection(source, [])
    _select(source, (4, 1))
    before = _history_state()
    assert before["uv"] == laid and all(row[2] == .25 for row in before["homes"][key])

    # A failure after the home is gone, at the last step and on the way out of the UV write, brings all of it back.
    seen, scaffold = [], cut._scaffold

    def fail(*args):
        seen.append(_history_state())
        raise RuntimeError("WALL_HOME_FAILURE")

    def leaving(**options):
        api = scaffold(**options)
        stage = api.stage

        @contextmanager
        def late(*args, **kwargs):
            with stage(*args, **kwargs) as info:
                yield info
                fail()

        api.stage = late
        return api

    for name, side_effect in (("_include_mesh_record_in_undo", fail), ("_scaffold", leaving)):
        with patch.object(cut, name, side_effect=side_effect):
            try:
                bpy.ops.hotspotuv.move_wall_cut(confirmed=True)
            except RuntimeError as exc:
                assert "WALL_HOME_FAILURE" in str(exc), exc
            else:
                raise AssertionError("expected failure")
        spoiled = seen.pop()
        assert all(spoiled[k] != before[k] for k in ("uv", "homes", "source")), name
        _same(_history_state(), before)

    bpy.ops.ed.undo_push(message="Before the cut")
    assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True) == {"FINISHED"}
    bpy.ops.ed.undo_push(message="After the cut")
    after = _history_state()
    changed = {i for i, (a, b) in enumerate(zip(after["uv"], laid)) if a != b}
    assert changed and changed <= set(wall)
    assert after["homes"][key] == [(*after["uv"][i], 1.) if i in wall else row
                                   for i, row in enumerate(before["homes"][key])]
    assert bpy.ops.ed.undo() == {"FINISHED"}
    _same(_history_state(), before)
    assert bpy.ops.ed.redo() == {"FINISHED"}
    _same(_history_state(), after)

    source = bpy.context.active_object
    again = _unwrap(source)
    # The height and the scale are those of the first press. Along U the wall follows its corners.
    along, = {round(again[i][0] - first[i][0], 6) for i in wall}
    assert [again[i][1] for i in wall] == [first[i][1] for i in wall] and again != after["uv"] and abs(along) < 2.
    assert [p for i, p in enumerate(again) if i not in wall] == [p for i, p in enumerate(laid) if i not in wall]
    assert len(source.data.uv_layers) == 1
    print("WALL_HOME_OK", flush=True)


def _edit(source, corner):
    panel._only(source)
    reopen._enter_edge_selection(source, [])
    _select(source, corner)


def _cut(source, corner, target=None, **options):
    """Open the wall here on the active map, whichever it is. Back to Object Mode, with the decal that follows."""
    children = set(source.children)
    _edit(source, corner)
    assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True, **options) == {"FINISHED"}
    bpy.context.view_layer.update()
    _check_cut(source, corner)
    if options.get("create_decal"):
        target, = set(source.children) - children
        children.add(target)
    assert set(source.children) == children
    if target:
        _check_decal(target, corner)
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    return target


def _rows(source):
    from cftuv import envelope_wall_records as records, mesh_identity

    return records.read_records(source.data, source.data[mesh_identity.MESH_ID])


def _will_not_cut(source, code, enter):
    enter()
    before = _history_state()
    try:
        bpy.ops.hotspotuv.move_wall_cut(confirmed=True)
    except RuntimeError as exc:
        assert code in str(exc), exc
    else:
        raise AssertionError(f"expected {code}")
    _same(_history_state(), before)
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}


def _an_interrupt_leaves_nothing():
    """Ctrl+C in the middle of the cut brings back the UVs, the pins, the home, the record and the decal, and goes on."""
    from cftuv import envelope_wall_cut as cut

    source = _fixture(fresh=True)
    _unwrap(source)
    _cut(source, (4, 1))
    target = _cut(source, (1, -1), create_decal=True)
    pins = source.data.uv_layers.active.pin
    for i in range(0, len(pins), 3):
        pins[i].value = True
    _unwrap(source)
    seen = []

    def interrupt(*args, **kwargs):
        seen.append(_history_state())
        raise KeyboardInterrupt

    writer = cut._write_records

    def written(*args):
        writer(*args)
        interrupt()

    # (6, 1) has no decal yet, (1, 1) moves the one there is. Every place is past the write of the UVs, all but the
    # first past the one of the home.
    for corner, create, name, stop, more in (
            ((6, 1), False, "_verify_uv", interrupt, ()),
            ((6, 1), False, "_include_mesh_record_in_undo", interrupt, {"homes", "source"}),
            ((6, 1), True, "_write_records", written, {"homes", "source", "children", "meshes"}),
            ((1, 1), False, "_write_records", written, {"homes", "source", "children"})):
        _edit(source, corner)
        before = _history_state()
        with patch.object(cut, name, side_effect=stop):
            try:
                cut.move(bpy.context, create_decal=create)
            except KeyboardInterrupt:
                pass
            else:
                raise AssertionError("the interrupt was swallowed")
        spoiled = seen.pop()
        assert not seen and all(spoiled[key] != before[key] for key in {"uv", *more}), (name, corner)
        _same(_history_state(), before)
        bpy.ops.object.mode_set(mode="OBJECT")
    assert set(source.children) == {target}
    assert _cut(source, (1, 1), target) == target
    print("WALL_INTERRUPT_OK", flush=True)


def _after_an_unwrap():
    """An accepted U or S is no edit by hand. Both walls take its map and UVs, so each can be cut again."""
    from cftuv import envelope_wall_records as records

    for fresh in (True, False):  # in the working map, or in a map of the artist, and the press makes the working one
        for straighten in (False, True):
            source = _fixture(fresh=fresh)
            if fresh:
                _unwrap(source)
            else:
                source, _ = source
            laid = source.data.uv_layers.active.name
            _cut(source, (4, 1))
            target = _cut(source, (1, -1), create_decal=True)
            old, whole = _rows(source), panel._whole(source.data)
            assert len(old) == 2 and {row["layer"] for row in old.values()} == {laid}
            assert (laid == "Scaffold") is fresh
            _unwrap(source, straighten)
            new = _rows(source)
            assert new.keys() == old.keys() and len(source.data.uv_layers) == (1 if fresh else 3)
            for key, row in new.items():
                assert row["layer"] == "Scaffold" and row["uv"] != old[key]["uv"]
                assert row == {**old[key], "layer": row["layer"], "uv": row["uv"]}
            if not fresh:  # what the artist had is not touched
                assert all(panel._whole(source.data)["attrs"][name] == whole["attrs"][name] for name in ("Lightmap", "Wall"))
            _cut(source, (6, -1))
            assert _cut(source, (1, 1), target) == target
            _unwrap(source, not straighten)
            _cut(source, (6, -1))  # the same place once more

            # An edit after the press is by hand.
            _unwrap(source, straighten)
            wall = next(p for p in source.data.polygons if abs(p.normal.z) < .5 and p.center.x > 3)
            source.data.uv_layers.active.uv[wall.loop_start].vector.x += .125
            _will_not_cut(source, "WALL_CUT_UV_EDITED", lambda: _edit(source, (4, 1)))
            _cut(source, (1, -1), target)  # the other wall was not edited

    # A copy keeps the record of its original until it is separated. The press on it counts all the same.
    _unwrap(source)
    _cut(source, (4, 1))
    copy = source.copy()
    copy.data = source.data.copy()
    bpy.context.scene.collection.objects.link(copy)
    for child in source.children:
        twin = child.copy()
        twin.data, twin.parent = child.data.copy(), copy
        bpy.context.scene.collection.objects.link(twin)
    assert copy.data[records.RECORDS] == source.data[records.RECORDS]
    laid = panel._uv(copy.data)
    assert _unwrap(copy) != laid
    assert bpy.ops.hotspotuv.separate_wall_copy(confirmed=True) == {"FINISHED"}
    _cut(copy, (4, 1))
    print("WALL_AFTER_UNWRAP_OK", flush=True)


THIRD = 1 / 3


def _a_wall_moved_by_hand():
    """A wall that the user moved stays there: a press after the cut keeps the place, and the next cut is refused."""
    from cftuv.scaffold_uv_operator import home_name

    decals = bpy.context.scene.hotspotuv_decal_mesh
    for height, size in (("OFF", 1.), ("WORLD", 1.), ("WORLD", 2.), ("NEAREST", 1.)):
        decals.uv_height_mode = height
        for unwrap_first in (False, True):
            source = _fixture(fresh=True)
            source.scale = (size,) * 3
            bpy.context.view_layer.update()
            _unwrap(source)
            _cut(source, (4, 1))
            if unwrap_first:
                _unwrap(source)
            mesh = source.data
            wall = [i for p in mesh.polygons if abs(p.normal.z) < .5 and p.center.x > 3 for i in p.loop_indices]
            uv = mesh.uv_layers.active.uv
            unit = mesh.attributes[home_name("Scaffold")].data[wall[0]].vector[2]
            for i in wall:
                u, v = uv[i].vector
                uv[i].vector = 5. - v, 3. + u
            laid, rows, still = [tuple(uv[i].vector) for i in wall], _rows(source), unwrap_first
            for _ in range(2):
                new = _unwrap(source)
                new = [new[i] for i in wall]
                if still:
                    assert new == laid
                elif unit == .25:  # it opens elsewhere: one wall of four goes to the other end
                    assert sum(max(abs(a - b) for a, b in zip(p, q)) < 1e-5 for p, q in zip(new, laid)) == 12
                else:  # a quarter of the size, in the middle of the place
                    assert unit == 1. and height == "OFF" and all(
                        min(p[k] for p in laid) < p[k] < max(p[k] for p in laid) for p in new for k in (0, 1))
                assert _rows(source) == rows
                _will_not_cut(source, "WALL_CUT_UV_EDITED", lambda: _edit(source, (6, 1)))
                laid, still = new, True
    decals.uv_height_mode = "OFF"
    print("WALL_BY_HAND_OK", flush=True)


def _belt(*, window=False, chamfer=False):
    """One cube with a seam on every edge. Its faces are cut in nine and the middle of one wall is open, or one of the
    corners is a bevel without a seam."""
    reopen.bevel._clean()
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=2.)
    corner, = (e for e in bm.edges if all(v.co.x > 0 and v.co.y > 0 for v in e.verts))
    if chamfer:
        bmesh.ops.bevel(bm, geom=[corner], offset=.2, segments=1, profile=.5, affect="EDGES", face_strength_mode="ALL")
    for edge in bm.edges:
        edge.seam = any(abs(f.normal.z) > .5 for f in edge.link_faces) or all(
            abs(abs(v.co.x) - 1) + abs(abs(v.co.y) - 1) < 1e-6 for v in edge.verts)
    for normal in ((1, 0, 0), (0, 1, 0), (0, 0, 1)) if window else ():
        for sign in (-1, 1):
            bmesh.ops.bisect_plane(bm, geom=[*bm.verts, *bm.edges, *bm.faces], plane_no=normal,
                                   plane_co=[sign * THIRD * c for c in normal])
    if window:
        middle, = (f for f in bm.faces if (f.calc_center_median() - Vector((-1, 0, 0))).length < 1e-5)
        bmesh.ops.delete(bm, geom=[middle], context="FACES")
    bm.normal_update()
    mesh = bpy.data.meshes.new("Belt")
    bm.to_mesh(mesh)
    bm.free()
    source = bpy.data.objects.new("Belt", mesh)
    bpy.context.scene.collection.objects.link(source)
    panel._only(source)
    return source


def _edit_belt(source, x, y):
    panel._only(source)
    reopen._enter_edge_selection(source, [])
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(source.data)
    edges = [e for e in bm.edges if all((v.co - Vector((x, y, v.co.z))).length < 1e-6 for v in e.verts)]
    assert edges and all(e.seam for e in edges)
    edges[0].select_set(True)
    bmesh.update_edit_mesh(source.data, destructive=False)


def _a_wall_that_changed():
    """The record of a wall that is no longer the same, or is damaged, stays as it is and does not stop the press."""
    from cftuv import envelope_wall_records as records

    def seam(mesh, a, b):
        def ends(edge):
            return sorted(tuple(round(c, 4) for c in mesh.vertices[i].co) for i in edge.vertices)

        edge, = (e for e in mesh.edges if ends(e) == sorted(tuple(round(c, 4) for c in p) for p in (a, b)))
        assert not edge.use_seam
        edge.use_seam = True

    def cut(source, x, y):
        _edit_belt(source, x, y)
        assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True) == {"FINISHED"}
        assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}

    halves = tuple(((THIRD, -1, a), (THIRD, -1, b)) for a, b in ((-1, -THIRD), (-THIRD, THIRD), (THIRD, 1)))
    # From the window to the corner: the faces of the wall stay together, but the joint at that corner is in two.
    spur = (((-1, -1, THIRD), (-1, -THIRD, THIRD)),)
    for added, code in ((halves, "WALL_CUT_SCOPE_CHANGED"), (spur, "WALL_CUT_NOT_A_CLOSED_BELT")):
        source = _belt(window=True)
        _unwrap(source)
        cut(source, 1, 1)
        old = source.data[records.RECORDS]
        _unwrap(source)
        assert source.data[records.RECORDS] != old
        cut(source, 1, -1)
        old = source.data[records.RECORDS]
        for ends in added:
            seam(source.data, *ends)
        for straighten in (False, True):
            _unwrap(source, straighten)
            assert source.data[records.RECORDS] == old
        _will_not_cut(source, code, lambda: _edit_belt(source, 1, 1))

    # One wall that changed does not hold the other one back.
    source = _fixture(fresh=True)
    _unwrap(source)
    _cut(source, (4, 1))
    _cut(source, (1, 1))
    old = _rows(source)
    mesh = source.data
    corner, = (e.index for e in mesh.edges if all(mesh.vertices[i].co.xy[:] == (6., 1.) for i in e.vertices))
    mesh.edges[corner].use_seam = False
    _unwrap(source)
    new = _rows(source)
    assert new.keys() == old.keys() and [new[key] != old[key] for key in old].count(True) == 1
    mesh.edges[corner].use_seam = True  # as the cut saw it, but the UVs came in between. One more press and it can be cut
    _cut(source, (1, -1))
    _will_not_cut(source, "WALL_CUT_UV_EDITED", lambda: _edit(source, (6, -1)))
    _unwrap(source)
    _cut(source, (6, -1))

    # Damaged: nothing in it can be trusted, and a press is not the place to say so.
    data = json.loads(mesh[records.RECORDS])
    for damaged in (json.dumps(dict(data, checksum="0" * 32)), "", 7):
        mesh[records.RECORDS] = damaged
        for straighten in (False, True):
            _unwrap(source, straighten)
            assert mesh[records.RECORDS] == damaged

    # A bevel is a virtual cut for the unwrap alone. The wall is as the cut saw it.
    source = _belt(chamfer=True)
    _unwrap(source)
    cut(source, -1, -1)
    old = source.data[records.RECORDS]
    _unwrap(source)
    assert source.data[records.RECORDS] != old
    cut(source, -1, 1)
    print("WALL_CHANGED_OK", flush=True)


def _record_and_map_are_one():
    """The record goes back with the map, the home and the mode: after an error, after an interrupt and with Ctrl+Z."""
    from cftuv import envelope_wall_records as records, scaffold_uv_operator as uv

    source = _fixture(fresh=True)
    _unwrap(source)
    _cut(source, (4, 1))
    _cut(source, (1, 1))
    mesh = source.data
    cap = next(p for p in mesh.polygons if p.normal.z > .5)
    for i in cap.loop_indices:
        mesh.uv_layers.active.uv[i].vector.x += 9.
    follow, whole = uv.follow_unwrap, panel._whole(mesh)

    def press(error, stop):
        """Raise once the rows are written, or at a line on the way there. Count these lines.

        The error is made on the spot: a kept one keeps its frames, and with them the BMesh."""
        lines = []

        def step(frame, event, _):
            if event == "line":
                lines.append(frame.f_lineno)
                if len(lines) == stop:
                    raise error("STOPPED")
            return step

        def last(*args):
            sys.settrace(lambda frame, event, arg: step if frame.f_code is follow.__code__ else None)
            try:
                follow(*args)
            finally:
                sys.settrace(None)
            assert mesh[records.RECORDS] != whole["props"][records.RECORDS]
            if error and not stop:
                raise error("STOPPED")

        with patch.object(uv, "follow_unwrap", side_effect=last):
            try:
                assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=True) == {"FINISHED"} and not error
            except RuntimeError as exc:
                assert error and "STOPPED" in str(exc), exc
        return len(lines)

    for error in (RuntimeError, KeyboardInterrupt):
        count = press(error, None)
        assert count > 12 and panel._whole(mesh) == whole
    for stop in range(1, count + 1):
        press(KeyboardInterrupt, stop)
        assert panel._whole(mesh) == whole, stop

    bpy.ops.ed.undo_push(message="Before the press")
    press(None, None)
    bpy.ops.ed.undo_push(message="After the press")
    after = panel._whole(mesh)
    assert all(after[key] != whole[key] for key in ("attrs", "props"))
    assert bpy.ops.ed.undo() == {"FINISHED"}
    assert panel._whole(bpy.context.active_object.data) == whole
    assert bpy.ops.ed.redo() == {"FINISHED"}
    source = bpy.context.active_object
    assert panel._whole(source.data) == after
    _cut(source, (4, -1))
    print("WALL_RECORD_ROLLBACK_OK", flush=True)


def _dialog(source):
    from cftuv import envelope_wall_cut as action, envelope_wall_operator as operator

    obj, bm, indices = action._source(bpy.context)
    _, wall, _ = action._plan(obj, bm, indices)
    before = operator._snapshot(source, bm, indices, wall)
    layer = bm.loops.layers.uv.active
    loop = bm.faces[next(iter(wall.faces))].loops[0]
    initial = tuple(loop[layer].uv)
    loop[layer].uv.x += 0.125
    assert operator._snapshot(source, bm, indices, wall) != before
    loop[layer].uv = initial
    assert operator._snapshot(source, bm, indices, wall) == before


def _height_and_outer_edge():
    source, _ = _fixture()
    source.matrix_world = Matrix.Rotation(math.radians(30), 4, "X")
    bpy.context.view_layer.update()
    settings = bpy.context.scene.hotspotuv_settings
    settings.target_texel_density = 512
    settings.texture_size = 2048
    settings.uv_scale = 1.0
    bpy.context.scene.hotspotuv_decal_mesh.uv_height_mode = "NEAREST"
    first, second = (4, 1), (6, 1)
    _select(source, first)
    _move(source, first)
    bm = bmesh.from_edit_mesh(source.data)
    layer = bm.loops.layers.uv.active
    walls = [f for f in bm.faces if abs(f.normal.z) < 0.5 and f.calc_center_median().x > 3]
    assert len(walls) == 4
    for face in walls:
        for loop in face.loops:
            expected = (loop.vert.co.z + 1) * 0.25
            assert abs(loop[layer].uv.y - expected) < 1e-5, (face.index, loop[layer].uv, expected)

    # Copy one wall's top UV edge onto the cap only after moving the cut away.
    # Repeating the original cut would now join two islands along that edge.
    wall = next(face for face in walls if face.normal.y > 0.5)
    top = {loop.vert.index: tuple(loop[layer].uv) for loop in wall.loops if loop.vert.co.z > 0}
    assert len(top) == 2
    _select(source, second)
    _move(source, second)
    bm = bmesh.from_edit_mesh(source.data)
    layer = bm.loops.layers.uv.active
    cap = next(f for f in bm.faces if f.normal.z > 0.5 and f.calc_center_median().x > 3)
    for loop in cap.loops:
        if loop.vert.index in top:
            loop[layer].uv = top[loop.vert.index]
    bmesh.update_edit_mesh(source.data, destructive=False)
    _select(source, first)
    _refuse(source, "WALL_CUT_OUTER_EDGE_JOINED", confirmed=True)
    _check_cut(source, second)

    # A single coincident endpoint still leaves the islands separate.
    bm = bmesh.from_edit_mesh(source.data)
    cap = next(f for f in bm.faces if f.normal.z > 0.5 and f.calc_center_median().x > 3)
    endpoint = next(loop for loop in cap.loops if loop.vert.index in top)
    endpoint[bm.loops.layers.uv.active].uv.x += 0.125
    bmesh.update_edit_mesh(source.data, destructive=False)
    _move(source, first)
    print("WALL_CUT_HEIGHT_OK", flush=True)


def _run(path):
    source, manual = _fixture()
    _select(source, (4, 1))
    _dialog(source)
    source.matrix_world = Matrix.Rotation(math.radians(45), 4, "Y") @ Matrix.Diagonal((20, 1, 1, 1))
    bpy.context.view_layer.update()
    _refuse(source, "WALL_CUT_NOT_A_CLOSED_BELT", confirmed=True)
    source.matrix_world = Matrix.Identity(4)
    bpy.context.view_layer.update()
    from cftuv import envelope_wall_cut as action

    with patch.object(action, "_include_mesh_record_in_undo", side_effect=RuntimeError("WALL_LATE_FAILURE")):
        _refuse(source, "WALL_LATE_FAILURE", confirmed=True)
    _move(source, (4, 1))
    _select(source, (1, -1))
    _refuse(source, "WALL_CUT_CONFIRM_REQUIRED", create_decal=True)
    _rollback(source, create_decal=True)
    target = _move(source, (1, -1), create_decal=True)
    _select(source, (-1, -1))
    _refuse(source, "WALL_CUT_SELECTION_OCCUPIED", confirmed=True)
    _select(source, (6, -1))
    other = _move(source, (6, -1), create_decal=True)
    _select(source, (1, 1), (-1, 1))
    _refuse(source, "WALL_CUT_MULTIPLE_CHAINS", confirmed=True)
    _select(source, (1, 1))
    _rollback(source)
    duplicate = target.copy()
    bpy.context.scene.collection.objects.link(duplicate)
    _refuse(source, "WALL_CUT_FOLLOWER_MISSING_OR_DUPLICATED", confirmed=True)
    bpy.data.objects.remove(duplicate, do_unlink=True)
    target.location.x = 10
    _refuse(source, "WALL_CUT_FOLLOWER_TRANSFORMED", confirmed=True)
    target.location.x = 0
    _move(source, (1, 1), target)
    _check_cut(source, (6, -1))

    target.name = "Renamed auto"
    names = [obj.name for obj in (source, manual, target, other)]
    saved = _snapshot(source)
    assert bpy.ops.wm.save_as_mainfile(filepath=str(path), copy=True, relative_remap=False) == {"FINISHED"}
    assert bpy.ops.wm.open_mainfile(filepath=str(path), load_ui=False, use_scripts=False) == {"FINISHED"}
    source, manual, target, other = (bpy.data.objects[name] for name in names)
    current = _snapshot(source)
    for key in ("source", "decals", "properties"):
        assert current[key] == saved[key], key
    _check_cut(source, (1, 1))
    _select(source, (-1, 1))
    _refuse(source, "WALL_CUT_CONFIRM_REQUIRED")
    _move(source, (-1, 1), target)
    _check_cut(source, (6, -1))
    _check_decal(manual, (-1, -1))
    _check_decal(other, (6, -1))

    _select(source, (1, -1))
    uv = target.data.uv_layers.active.data[0]
    original = tuple(uv.uv)
    uv.uv.x += 0.125
    target.data.update()
    _refuse(source, "REOPEN_DECAL_CHANGED", confirmed=True)
    target.data.uv_layers.active.data[0].uv = original
    target.data.update()
    bm = bmesh.from_edit_mesh(source.data)
    face = _vertical(bm)[(-1, 1)].link_faces[0]
    face.loops[0][bm.loops.layers.uv.active].uv.x += 0.125
    bmesh.update_edit_mesh(source.data, destructive=False)
    _refuse(source, "WALL_CUT_UV_EDITED", confirmed=True)


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    reopen.cftuv.register()
    try:
        with tempfile.TemporaryDirectory(prefix="wall-cut-") as directory:
            _history()
            _in_the_working_map()
            _an_interrupt_leaves_nothing()
            _after_an_unwrap()
            _a_wall_moved_by_hand()
            _a_wall_that_changed()
            _record_and_map_are_one()
            _run(Path(directory) / "rooms.blend")
            _height_and_outer_edge()
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("WALL_CUT_BLENDER_OK", flush=True)
