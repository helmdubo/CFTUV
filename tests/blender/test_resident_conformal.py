"""Blender supplies the ambiguous boundary depths once, on its owning thread."""

import math
import sys
import threading
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import bmesh
import bpy

root = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(root), str(root / "kernel" / "src"), *sys.argv[sys.argv.index("--") + 1:]]
from cftuv import analysis, envelope_resident as resident
from cftuv.envelope_debug_session import EnvelopeDebugSessionController


def cylinder(n, swap):
    points = [(math.cos(i * math.tau / n), math.sin(i * math.tau / n), k) for k in range(2) for i in range(n)]
    faces = [(i, (i + 1) % n, n + (i + 1) % n, n + i) for i in range(n)]
    mesh = bpy.data.meshes.new("Tube")
    mesh.from_pydata(points, [], [face[2:] + face[:2] if swap else face for face in faces])
    mesh.update()
    obj = bpy.data.objects.new("Tube", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode="EDIT")
    bm = bmesh.from_edit_mesh(mesh)
    selected = sorted(e.index for e in bm.edges if all(v.index < n for v in e.verts))
    reference = analysis.build_analysis_bundle(bm, list(range(n)), obj)
    expected = tuple(loop.depth for loop in reference.patch_graph.nodes[0].boundary_loops)
    settings = NS(envelope_debug_alpha=0.25, envelope_debug_fan_density="1", envelope_debug_max_stretch=20,
                  envelope_debug_dissolve_uv_tolerance=0.390625)
    controller = EnvelopeDebugSessionController()
    classify = resident._classify

    def on_ui(*args):
        assert threading.current_thread() is threading.main_thread()
        return classify(*args)

    with patch.object(resident, "_classify", side_effect=on_ui) as callback:
        first, run = resident.from_mesh(controller, obj, selected, settings, NS(offset=0.02))
        assert first.classifications == ((0, expected),), (n, swap, expected, first.classifications)
        assert callback.call_count == 1
        bpy.ops.object.mode_set(mode="OBJECT")
        replay, again = resident.from_mesh(controller, obj, selected, settings, NS(offset=0.02), classifications=first.classifications)
        assert callback.call_count == 1 and replay.classifications == first.classifications
        assert run.resident.answer[2:] == again.resident.answer[2:]
        assert run.resident.seed.failures == again.resident.seed.failures
        run.resident.seed.engine.release()
        again.resident.seed.engine.release()


for parameters in ((8, False), (8, True), (4, False)):
    cylinder(*parameters)
print("RESIDENT_CONFORMAL_OK")
