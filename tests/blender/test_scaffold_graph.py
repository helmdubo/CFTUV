"""Run in background Blender. Inspect a selected mesh and preserve all artist data."""
from pathlib import Path
import json
import sys
from tempfile import TemporaryDirectory
from unittest.mock import patch

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT.parent / "SCAFFOLD")]
import cftuv


def state(ctx, obj):
    mesh = obj.data
    return (ctx.view_layer.objects.active, ctx.mode, set(bpy.data.objects), set(bpy.data.meshes),
            {o for o in ctx.view_layer.objects if o.select_get()}, list(mesh.attributes.keys()),
            [(tuple(v.co), v.select) for v in mesh.vertices],
            [(e.use_seam, e.select) for e in mesh.edges], mesh.uv_layers.active_index,
            [(layer.name, layer.active_render, [tuple(v.vector) for v in layer.uv],
              [pin.value for pin in layer.pin] if ".pn." + layer.name in mesh.attributes else None)
             for layer in mesh.uv_layers])


def run():
    from cftuv import scaffold_graph as app, scaffold_overlay
    ctx = bpy.context
    settings = ctx.scene.hotspotuv_decal_mesh
    graph = bpy.ops.hotspotuv.inspect_uv_graph
    settings.uv_mapping_mode = "LEGACY"
    assert not graph.poll()
    settings.uv_mapping_mode = "SCAFFOLD"
    first = ctx.active_object
    bpy.ops.mesh.primitive_plane_add(size=1.0)
    obj = ctx.active_object
    first.select_set(True)
    obj.name = 'A "<' + '/script> & B'
    obj.data.uv_layers.active.pin[0].value = True
    obj.data.edges[0].use_seam = True
    for i in range(1, 8):
        obj.data.uv_layers.new(name=f"Filled {i}")
    assert len(obj.data.uv_layers) == 8
    expected = state(ctx, obj)
    assert graph.poll()
    with TemporaryDirectory() as tmp:
        with patch.object(app.webbrowser, "open_new_tab") as open_browser, \
                patch.object(app.bpy.utils, "user_resource", return_value=tmp):
            assert graph() == {"FINISHED"} and state(ctx, obj) == expected
            assert graph(straighten_strips=True) == {"FINISHED"} and state(ctx, obj) == expected
            open_browser.assert_not_called()
        paths = list(Path(tmp).glob("*.html"))
        assert len(paths) == 2
        for path in paths:
            text = path.read_text(encoding="utf8")
            assert obj.name not in text
            payload = text.partition('<script id="snapshot" type="application/json">')[2].partition("</script>")[0]
            data = json.loads(payload)
            assert data["mesh"] == obj.name and data["schema"] == "CFTUV_UV_GRAPH_V1"
            assert data["nodes"] and len(data["quilts"]) == 1
    with patch.object(app.scaffold_uv_operator, "_build", side_effect=ValueError("GRAPH_TEST_FAILURE")):
        try:
            app.snapshot(ctx)
            raise AssertionError("expected failure")
        except ValueError as exc:
            assert str(exc) == "GRAPH_TEST_FAILURE"
    assert state(ctx, obj) == expected

    toggle = bpy.ops.hotspotuv.structure_overlay
    assert toggle() == {"FINISHED"}
    try:
        masked = state(ctx, obj)
        assert obj.hide_get()
        assert app.snapshot(ctx)["mesh"] == obj.name
        assert state(ctx, obj) == masked
        assert obj.hide_get() and scaffold_overlay._active.current(ctx)
    finally:
        if scaffold_overlay._active:
            assert toggle() == {"FINISHED"}
    assert state(ctx, obj) == expected
    first.scale = (2, 1, 1)
    obj.parent = first
    obj.rotation_euler.z = .42
    ctx.view_layer.update()
    with app._inspection_mesh(ctx, obj):
        assert ctx.active_object != obj
        assert ctx.active_object.matrix_world == obj.matrix_world
    assert state(ctx, obj) == expected
    print("SCAFFOLD_GRAPH_BLENDER_OK")


if __name__ == "__main__":
    assert bpy.app.background
    cftuv.register()
    try:
        run()
    finally:
        cftuv.unregister()
