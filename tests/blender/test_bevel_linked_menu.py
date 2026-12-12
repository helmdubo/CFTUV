"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_bevel_linked_menu.py"""

import sys
from pathlib import Path
from types import SimpleNamespace

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.append(bpy.utils.user_resource("SCRIPTS", path="modules"))
import test_envelope_debug_bridge  # noqa: F401 - use the checkout, including kernel/src

import cftuv


def _ctrl_l():
    return sorted(
        (config.name, keymap.name, item.idname, item.value, item.active)
        for config in bpy.context.window_manager.keyconfigs
        for keymap in config.keymaps if keymap.name == "Mesh"
        for item in keymap.keymap_items if item.type == "L" and item.ctrl
    )


def main():
    linked = bpy.types.VIEW3D_MT_edit_mesh_select_linked
    original = tuple(getattr(linked.draw, "_draw_funcs", (linked.draw,)))
    shortcuts = _ctrl_l()
    for _ in range(2):
        cftuv.register()
        try:
            from cftuv.bevel_select_operator import draw_bevel_linked_menu

            assert tuple(linked.draw._draw_funcs) == (*original, draw_bevel_linked_menu)
            assert _ctrl_l() == shortcuts
            drawn = []

            def operator(idname, *, text, icon):
                props = SimpleNamespace()
                drawn.append((idname, text, props))
                return props

            layout = SimpleNamespace(separator=lambda: None, operator=operator)
            linked.draw._draw_funcs[-1](SimpleNamespace(layout=layout), bpy.context)
            assert [(name, text, props.grow) for name, text, props in drawn] == [
                ("hotspotuv.select_bevel_faces", "Select Bevel", False),
                ("hotspotuv.select_bevel_faces", "Grow Bevel", True),
            ]
        finally:
            cftuv.unregister()
        assert tuple(linked.draw._draw_funcs) == original
        assert _ctrl_l() == shortcuts
    print("BEVEL_LINKED_MENU_BLENDER_OK")


if __name__ == "__main__":
    main()
