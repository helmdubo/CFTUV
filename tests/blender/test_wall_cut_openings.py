"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_wall_cut_openings.py"""

import math
import sys
import tempfile
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_wall_cut as wall  # noqa: E402

reopen = wall.reopen
CORNERS = ((0, 0), (4, 0), (4, 3), (0, 3))
JAMB = (8, 11)
CAPS = {8, 9}


def _select(source, pair):
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(source.data)
    edge, = (e for e in bm.edges if {v.index for v in e.verts} == set(pair))
    assert edge.seam
    edge.select_set(True)
    bm.select_history.add(edge)
    bmesh.update_edit_mesh(source.data, destructive=False)


def _fixture():
    reopen.bevel._clean()
    reopen.bevel._settings().envelope_debug_workers = 0
    reopen.bevel._settings().envelope_debug_alpha = reopen.bevel.BOTH_ALPHA
    reopen.bevel._decal_settings().kernel_backend = "NATIVE"
    mesh = bpy.data.meshes.new("Window and jamb")
    points = [(x, y, z) for z in (0, 3) for x, y in CORNERS]
    points.extend([(1, 0, 1), (3, 0, 1), (3, 0, 2), (1, 0, 2), (1, 0.5, 1), (1, 0.5, 2)])
    faces = [(5, 1, 2, 6), (6, 2, 3, 7), (7, 3, 0, 4),
             (4, 0, 8, 11), (0, 1, 9, 8), (1, 5, 10, 9), (5, 4, 11, 10),
             (11, 8, 12, 13), (4, 5, 6, 7), (0, 3, 2, 1)]
    bm = bmesh.new()
    vertices = [bm.verts.new(p) for p in points]
    for face in faces:
        bm.faces.new([vertices[i] for i in face])
    bm.verts.index_update()
    bm.faces.index_update()
    bm.normal_update()
    for edge in bm.edges:
        key = tuple(sorted(v.index for v in edge.verts))
        edge.seam = max(key) < 8 or key == JAMB
    for offset, name in enumerate(("Lightmap", "Wall")):
        layer = bm.loops.layers.uv.new(name)
        for face in bm.faces:
            for i, loop in enumerate(face.loops):
                loop[layer].uv = (10 + face.index / 4 + (i in (1, 2)) / 8, offset + (i >= 2) / 8)
                loop[layer].pin_uv = i == 1 and (name == "Lightmap" or face.index in CAPS)
    bm.to_mesh(mesh)
    bm.free()
    mesh.update()
    mesh.uv_layers.active_index = 1
    mesh.materials.append(bpy.data.materials.new("Plaster"))
    source = bpy.data.objects.new("Room", mesh)
    bpy.context.scene.collection.objects.link(source)
    reopen._enter_edge_selection(source, [])
    _select(source, (2, 6))
    manual = reopen._build(source, "Manual trim")
    reopen.bevel._decal_settings().material_name = "Auto trim"
    return source, manual


def _check_uv(source, corner):
    bm = bmesh.from_edit_mesh(source.data)
    layer = bm.loops.layers.uv.active
    seen = set()
    for e in bm.edges:
        if len(e.link_faces) != 2:
            continue
        rim = any(f.index in CAPS for f in e.link_faces)
        key = tuple(sorted(v.index for v in e.verts))
        if not rim:
            seen.add(key)
        for v in e.verts:
            a, b = [loop[layer].uv for f in e.link_faces for loop in f.loops if loop.vert == v]
            if rim or key == (corner, corner + 4):
                assert (a - b).length > 1e-5
            else:
                assert tuple(a) == tuple(b), (key, tuple(a), tuple(b))
    assert len(seen) == 9 and JAMB in seen and (corner, corner + 4) in seen
    winding = set()
    for face in bm.faces:
        uv = [loop[layer].uv for loop in face.loops]
        area = sum(a.x * b.y - a.y * b.x for a, b in zip(uv, uv[1:] + uv[:1]))
        assert math.isfinite(area) and abs(area) > 1e-9, face.index
        if face.index not in CAPS:
            winding.add(area > 0)
    assert len(winding) == 1, "folded UV at opening"


def _move(source, manual, corner, target=None):
    from cftuv import envelope_wall_cut as action

    _select(source, (corner, corner + 4))
    # The room spans x=0..4. Exclude only the active UV coordinates of its vertical faces.
    before = wall._source_state(source, (2, 0))
    sibling = reopen._identities([manual]), reopen._state(manual)
    previous = target[reopen.RECIPE] if target else None
    obj, bm, indices = action._source(bpy.context)
    plan, scope, _ = action._plan(obj, bm, indices)
    assert scope.cut == indices and len(scope.chains) == 5 and set(scope.faces) == set(range(8))
    rims = {f"e{e.index}" for e in bm.edges if any(f.index in CAPS for f in e.link_faces)}
    assert plan.result.uv_cut_source_edge_ids == rims | {f"e{indices[0]}"}
    assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True, create_decal=target is None) == {"FINISHED"}
    bpy.context.view_layer.update()
    wall._same(wall._source_state(source, (2, 0)), before)
    _check_uv(source, corner)
    assert (reopen._identities([manual]), reopen._state(manual)) == sibling
    if target is None:
        target, = set(source.children) - {manual}
    assert set(source.children) == {manual, target} and target[reopen.RECIPE] != previous
    assert target.data.polygons and len({tuple(p.uv) for p in target.data.uv_layers.active.data}) >= 3
    points = [target.matrix_local @ v.co for v in target.data.vertices]
    assert max(math.dist(v.xy, CORNERS[corner]) for v in points) < 0.5
    assert min(v.z for v in points) < 0.1 and max(v.z for v in points) > 2.9
    return target


def _run(path):
    source, manual = _fixture()
    target = _move(source, manual, 0)
    names = [obj.name for obj in (source, manual, target)]
    saved = wall._snapshot(source)
    assert bpy.ops.wm.save_as_mainfile(filepath=str(path), copy=True, relative_remap=False) == {"FINISHED"}
    assert bpy.ops.wm.open_mainfile(filepath=str(path), load_ui=False, use_scripts=False) == {"FINISHED"}
    source, manual, target = (bpy.data.objects[name] for name in names)
    loaded = wall._snapshot(source)
    for key in ("source", "decals", "properties"):
        assert loaded[key] == saved[key], key
    _select(source, JAMB)
    wall._refuse(source, "WALL_CUT_NOT_ON_CYCLE", confirmed=True)
    _check_uv(source, 0)
    _move(source, manual, 1, target)


def _overlap():
    # A jamb can pass the placement tolerance of a long wall and overlap
    # the other side of the window once its actual UVs have been written.
    source, _ = _fixture()
    bm = bmesh.from_edit_mesh(source.data)
    for v in bm.verts:
        if v.index in (12, 13):
            v.co.y = 2.000002
    bm.normal_update()
    bmesh.update_edit_mesh(source.data)
    _select(source, (0, 4))
    wall._refuse(source, "WALL_CUT_UV_OVERLAP", confirmed=True, create_decal=True)


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    reopen.cftuv.register()
    try:
        with tempfile.TemporaryDirectory(prefix="wall-window-") as directory:
            _run(Path(directory) / "room.blend")
            _overlap()
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("WALL_CUT_OPENINGS_OK", flush=True)
