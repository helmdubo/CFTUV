"""Run in background Blender. U and S on a bevelled cube load no display module, the graph of the same cube does."""

import sys
from pathlib import Path

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "scaffold")]
import cftuv  # noqa: E402


def shown():
    return sorted(name for name in sys.modules if "scaffold_core.pipeline.display" in name)


def run():
    from cftuv import envelope_wall_cut as bridge, scaffold_graph

    bpy.ops.mesh.primitive_cube_add(size=2.)
    obj = bpy.context.active_object
    modifier = obj.modifiers.new("Bevel", "BEVEL")
    modifier.width, modifier.segments = .2, 2
    bpy.ops.object.modifier_apply(modifier=modifier.name)
    for edge in obj.data.edges:
        edge.use_seam = True
    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    for straighten in (False, True):
        assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=straighten) == {"FINISHED"}
        assert any(name.endswith("scaffold_core.pipeline.quilt_plan") for name in sys.modules)
        assert shown() == [], shown()
    assert bridge._scaffold(graph=True) and shown()
    assert scaffold_graph.snapshot(bpy.context)["nodes"]


if __name__ == "__main__":
    cftuv.register()
    try:
        run()
    finally:
        cftuv.unregister()
    print("SCAFFOLD_BUTTON_MODULES_OK")
