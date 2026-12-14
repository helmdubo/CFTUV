"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_frontier_replay.py"""

import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import bpy

root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(root), str(root / "kernel/src")]
sys.path.append(bpy.utils.user_resource("SCRIPTS", path="modules"))

import cftuv
from cftuv import operators


def check_frontier():
    layers = bpy.context.object.data.layers
    layer = next(layer for layer in layers if operators.gp_layer_name(layer) == "Frontier_Path")
    assert len(layer.frames) > 1


def main():
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    cftuv.register()
    try:
        cube = bpy.context.object
        for edge in cube.data.edges:
            edge.use_seam = True
        # A background process has no timeline. Only playback is simulated.
        screen = SimpleNamespace(animation_play=lambda: {"FINISHED"}, animation_cancel=lambda **kw: {"FINISHED"})
        ops = SimpleNamespace(screen=screen, object=bpy.ops.object, mesh=bpy.ops.mesh, uv=bpy.ops.uv)
        headless = SimpleNamespace(context=bpy.context, data=bpy.data, ops=ops)
        settings = bpy.context.scene.hotspotuv_settings
        for from_debug in (False, True):
            if from_debug:
                assert bpy.ops.hotspotuv.debug_analysis() == {"FINISHED"}
                assert settings.dbg_active
                check_frontier()
            with patch.object(operators, "bpy", headless):
                assert bpy.ops.hotspotuv.frontier_replay() == {"FINISHED"}
                assert settings.dbg_replay_active and cube.hide_viewport
                check_frontier()
                assert bpy.ops.hotspotuv.frontier_replay() == {"FINISHED"}
            assert not settings.dbg_replay_active and not settings.dbg_active
            assert bpy.context.object == cube and not cube.hide_viewport
    finally:
        cftuv.unregister()
    print("FRONTIER_REPLAY_BLENDER_OK")


if __name__ == "__main__":
    main()
