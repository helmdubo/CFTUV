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
    layer = next(layer for layer in layers if layer.name == "Frontier_Path")
    assert len(layer.frames) > 1


def a_frame_of_a_fixed_duration(replay):
    """The user puts one into a layer, with a frame right behind it, and presses Replay. No end frame is there yet."""
    assert bpy.ops.hotspotuv.debug_analysis() == {"FINISHED"}
    data = bpy.context.object.data
    data.layers.active = layer = data.layers["Loops_Chains"]
    bpy.ops.object.mode_set(mode="EDIT")
    for frame, duration in ((14, 0), (10, 4)):
        bpy.context.scene.frame_set(frame)
        assert bpy.ops.grease_pencil.insert_blank_frame(all_layers=False, duration=duration) == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")
    assert [(frame.frame_number, frame.drawing is None) for frame in layer.frames] == [(0, False), (10, False), (14, False)]
    replay()
    layers = bpy.context.object.data.layers
    assert len(layers["Loops_Chains"].frames) == 1 and all(frame.drawing for layer in layers for frame in layer.frames)
    check_frontier()
    replay()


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

        def replay():
            with patch.object(operators, "bpy", headless):
                assert bpy.ops.hotspotuv.frontier_replay() == {"FINISHED"}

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
        a_frame_of_a_fixed_duration(replay)
    finally:
        cftuv.unregister()
    print("FRONTIER_REPLAY_BLENDER_OK")


if __name__ == "__main__":
    main()
