"""JOIN-2. Exercise the SCAFFOLD package from this checkout in factory-startup Blender."""

import math
import sys
from pathlib import Path
from unittest.mock import patch

import bmesh
import bpy
from mathutils import Matrix

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "scaffold")]
import cftuv  # noqa: E402


def _storeys(axis=None, baked=False):
    # Coincident storey boundaries have independent vertices and can form distinct UV islands.
    mesh = bpy.data.meshes.new("Facade")
    points = [(x, 0, z) for base in (0, 3) for x, z in ((0, base), (2, base), (2, base + 3), (0, base + 3))]
    mesh.from_pydata(points, [], [(0, 1, 2, 3), (4, 5, 6, 7)])
    mesh.edges[0].use_seam = True
    mesh.update()
    bm = bmesh.new()
    bm.from_mesh(mesh)
    for n, name in enumerate(("Texture", "Lightmap")):
        layer = bm.loops.layers.uv.new(name)
        for face in bm.faces:
            for j, loop in enumerate(face.loops):
                loop[layer].uv = (n + j / 8, loop.vert.index / 8)
                loop[layer].pin_uv = j == n
    bm.to_mesh(mesh)
    bm.free()
    mesh.uv_layers.active_index = 1
    mesh.uv_layers[0].active_render = True
    obj = bpy.data.objects.new("Storeys", mesh)
    bpy.context.scene.collection.objects.link(obj)
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    if axis:
        rotation = Matrix.Rotation(math.radians(30), 4, axis)
        if baked:
            mesh.transform(rotation)
        else:
            obj.matrix_world = rotation
    obj.location = (5, -12, 20)
    mesh.update()
    bpy.context.view_layer.update()
    return obj


def _snapshot():
    obj = bpy.context.active_object
    mesh = obj.data
    assert bpy.context.mode == "OBJECT" and bpy.context.selected_objects == [obj]
    return dict(
        names=(obj.name, mesh.name),
        transform=tuple(map(tuple, obj.matrix_world)),
        vertices=[tuple(v.co) for v in mesh.vertices],
        edges=[(tuple(e.vertices), e.use_seam, e.use_edge_sharp) for e in mesh.edges],
        faces=[tuple(f.vertices) for f in mesh.polygons],
        maps=[(layer.name, layer.active_render, [(tuple(p.uv), p.pin_uv) for p in layer.data])
              for layer in mesh.uv_layers],
        active=mesh.uv_layers.active.name,
    )


def _check_height(obj, mode, scale, *, top=6):
    """The height setting belongs to Move Wall UV Cut. The buttons give one height whatever it says."""
    bpy.context.scene.hotspotuv_decal_mesh.uv_height_mode = mode
    before = _snapshot()
    assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
    after = _snapshot()
    assert after["active"] == after["maps"][-1][0]
    assert after["active"].startswith("Scaffold") and not after["maps"][-1][1]
    # A map of the artist stays as it is. The working map is written again: only its own corners differ.
    maps = [row for row in before["maps"] if row[0] != "Scaffold"]
    assert len(maps) == 2 and dict(after, maps=after["maps"][:-1], active=before["active"]) == dict(before, maps=maps)
    uv = [item.uv.copy() for item in obj.data.uv_layers.active.data]
    for i, z in enumerate((0, 0, 3, 3, 3, 3, top, top)):
        assert abs(uv[i].y - scale * z) < 1e-5, (mode, i, uv[i], scale * z)
    for start, height in ((0, 3), (4, top - 3)):
        for i, length in enumerate((2, height, 2, height)):
            delta = uv[start + (i + 1) % 4] - uv[start + i]
            assert abs(delta.length - scale * length) < 1e-5, (mode, i, delta.length)


def _refused(code):
    before = _snapshot()
    try:
        status = bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False)
    except RuntimeError as exc:
        assert code in str(exc), exc
    else:
        assert status == {"CANCELLED"}
    assert _snapshot() == before


def _failures():
    from cftuv import envelope_wall_cut as bridge

    obj = _storeys()
    # Force an error after Conformal and layout have written the new map.
    with patch.object(bridge, "layout_status", side_effect=ValueError("HEIGHT_LATE_FAILURE")) as report:
        _refused("HEIGHT_LATE_FAILURE")
        report.assert_called_once()
    obj.scale.x = 2
    bpy.context.view_layer.update()
    _refused("HEIGHT_NON_UNIFORM_TRANSFORM")
    obj.scale.x = 1
    copy = obj.copy()
    bpy.context.scene.collection.objects.link(copy)
    copy.select_set(False)
    bpy.context.view_layer.update()
    _refused("SCAFFOLD_UV_SHARED_DATA")
    assert obj.data == copy.data


def _run():
    settings = bpy.context.scene.hotspotuv_settings
    settings.target_texel_density = 512
    settings.texture_size = 2048
    settings.uv_scale = 1.0
    assert bpy.context.scene.hotspotuv_decal_mesh.uv_height_mode == "OFF"
    obj = _storeys()
    _check_height(obj, "OFF", 0.25)
    assert obj.data.uv_layers.active.name == "Scaffold"
    for i in (6, 7):  # the upper storey grows, so the working map has something to change
        obj.data.vertices[i].co.z += 1
    bpy.ops.ed.undo_push(message="Before height map")
    before = _snapshot()
    _check_height(obj, "WORLD", 0.25, top=7)
    bpy.ops.ed.undo_push(message="After height map")
    after = _snapshot()
    assert after["maps"][:-1] == before["maps"][:-1] and after["maps"][-1] != before["maps"][-1]
    assert bpy.ops.ed.undo() == {"FINISHED"}
    assert _snapshot() == before
    assert bpy.ops.ed.redo() == {"FINISHED"}
    assert _snapshot() == after
    for baked in (False, True):
        _check_height(_storeys("X", baked), "NEAREST", 0.25)
        _check_height(_storeys("Z", baked), "WORLD", 0.25)
    bpy.context.scene.hotspotuv_settings.uv_scale = 2.0
    _check_height(_storeys(), "WORLD", 0.5)
    _failures()


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    cftuv.register()
    try:
        _run()
    finally:
        cftuv.unregister()
    print("SCAFFOLD_HEIGHT_BLENDER_OK", flush=True)
