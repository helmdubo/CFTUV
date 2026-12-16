"""Run in an empty background Blender. Inject a bad chart at the final readback."""

from pathlib import Path
import sys
from unittest.mock import patch

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "scaffold")]
import cftuv
from cftuv import scaffold_uv_operator as op


def run():
    assert bpy.app.background
    cftuv.register()
    mesh = bpy.data.meshes.new("two independent sheets")
    square = ((0, 0), (1, 0), (1, 1), (0, 1))
    mesh.from_pydata([(x+a, 0., b) for x in (0., 4.) for a, b in square], [], [(0, 1, 2, 3), (4, 5, 6, 7)])
    obj = bpy.data.objects.new("paired", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    verify = op._verify
    retained = []

    def fault(api, target, plan, result, info, *args):
        layer = target.uv_layers.active.uv
        for i in range(4):
            x, y = layer[i].vector
            layer[i].vector = (-x, y)
        issues = verify(api, target, plan, result, info, *args)
        retained.extend(r for r in info["quality"].values() if r["verdict"] == "RETAINED")
        return issues

    def attempt():
        with patch.object(op, "_verify", fault):
            try:
                return bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
            except RuntimeError as exc:
                assert "QUILT_" in str(exc)
                return False

    def read(layer):
        return [tuple(item.vector) for item in layer.uv]

    assert not attempt() and not len(mesh.uv_layers)
    mesh.uv_layers.new(name="Source", do_init=False)
    assert not attempt() and len(mesh.uv_layers) == 1
    points = [(a+i, b) for i in (10., 20.) for a, b in square]
    for item, point in zip(mesh.uv_layers.active.uv, points):
        item.vector = point
    assert bpy.ops.ed.undo_push(message="before") == {"FINISHED"}
    assert attempt() and len(mesh.uv_layers) == 2
    after = read(mesh.uv_layers.active)
    assert len(retained) == 1 and retained[0]["rejected"]["flipped"] == 2
    assert after[:4] == points[:4] and after[4:] != points[4:]
    assert read(mesh.uv_layers["Source"]) == points
    assert bpy.ops.ed.undo_push(message="after") == {"FINISHED"}
    assert bpy.ops.ed.undo() == {"FINISHED"}
    maps = bpy.data.objects["paired"].data.uv_layers
    assert len(maps) == 1 and read(maps.active) == points


if __name__ == "__main__":
    run()
