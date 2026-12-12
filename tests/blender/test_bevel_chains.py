"""A strip is one chain across profile segments. Its two sides seed the adjacent patches."""
import os
import sys
import tempfile
from dataclasses import replace
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_both_hotspot as hotspot
import test_bevel_faces_build as cases
from test_bevel_recognition import _bevel, _edit

import cftuv
from cftuv.bevel_copy import copy_spec
from cftuv.bevel_faces_blender import plan_face_build, read_view
from cftuv.bevel_native import face_plan
from cftuv.envelope_production_mesh import mesh_content_digest


def _select(obj, ids):
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(obj.data)
    for face in bm.faces:
        if face.index in ids:
            face.select_set(True)
    bmesh.update_edit_mesh(obj.data, destructive=False)


def _open():
    cases._clean()
    bm = cases._cube()
    generated = _bevel(bm, [bm.edges[:][0]], "NONE")
    obj, edit, ids = _edit("Open", bm, generated)
    _select(obj, ids)
    plan = plan_face_build(edit, obj, "BOTH").plan
    graph = plan.split.topology
    assert len(graph.chains) == 1 and not graph.junctions and not graph.contacts
    kind, a, b, start, end = graph.rails[0]
    assert kind == "OPEN" and plan.outward_sources == set(a + b) and len(plan.outward_sources) == 2
    assert len(start) == len(end) == 1 and not (plan.outward_sources & set(start + end))
    view = read_view(edit)
    face, = ids
    ring = view.faces[face]
    for i in range(4):
        rotated = replace(view, faces={**view.faces, face: ring[i:] + ring[:i]})
        copy = copy_spec(rotated, plan.split)
        us, vs = zip(*copy.uvs)
        assert max(us) - min(us) > 1.9 and max(vs) - min(vs) < 0.06, (i, copy.uvs)
        assert copy.owners == (0,)
    assert not any(e.seam for e in edit.edges)


def _ring():
    cases._clean()
    bm = bmesh.new()
    bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=16, radius1=1, radius2=1, depth=2)
    top = [e for e in bm.edges if all(v.co.z > 0.9 for v in e.verts)]
    generated = _bevel(bm, top, "NONE", segments=2)
    obj, edit, ids = _edit("Ring", bm, generated)
    _select(obj, ids)
    plan = plan_face_build(edit, obj, "BOTH").plan
    graph = plan.split.topology
    assert len(graph.chains) == 1 and not graph.junctions
    kind, a, b, start, end = graph.rails[0]
    assert kind == "RING" and len(a) == len(b) == 16 and not start and not end
    assert plan.outward_sources == set(a + b)
    borders = plan_face_build(edit, obj, "STRIP_BOUNDARIES").plan
    assert borders.cut_edges == borders.outward_sources == set(a + b)
    assert set(borders.scope) == {f.index for f in edit.faces}
    _select(obj, ids - {min(ids)})
    for side in ("INWARD", "OUTWARD", "BOTH", "STRIP_BOUNDARIES"):
        partial, _, _ = face_plan(obj, side)
        assert partial.refusal == "BEVEL_INTERRUPTED_STRIP", (side, partial)
    assert bpy.ops.hotspotuv.seam_bevel() == {"CANCELLED"}
    assert not any(e.seam for e in edit.edges)


def _short_miter():
    for noise in (0.04, 0.12):
        cases._clean()
        obj = cases._object("ShortMiter", cases._noisy_wall(noise, levels=3))
        ids = {f.index for f in obj.data.polygons if f.material_index == 1}
        cases._enter_face_selection(obj, ids)
        plan, _, _ = face_plan(obj, "BOTH")
        assert not plan.refusal, (plan.refusal, plan.detail)
        g = plan.split.topology
        assert len(g.chains) == 12 and len(g.junctions) == 8 and len(g.contacts) == 24
        assert all(kind == "OPEN" and len(a) == len(b) and len(start) == len(end) == 2
                   for kind, a, b, start, end in g.rails)
        assert len(plan.split.strip) == 168 and len(plan.split.node) == 24
        assert not any(e.seam for e in bmesh.from_edit_mesh(obj.data).edges)


def _density_threads():
    cases._clean()
    hotspot._markup()
    hotspot._hotspot(True, 1)
    obj, ids = hotspot._source("cube")
    cases._decal_settings().rim_cleanup = "STRONG"
    for density in range(5):
        cases._settings().envelope_debug_fan_density = str(density)
        results = []
        for threads in (1, 12):
            os.environ["CFTUV_TICK_THREADS"] = str(threads)
            mesh, status, _ = hotspot._press(obj, ids)
            assert "refused 0" in status and "Rim:" not in status, status
            assert cases._decal_settings().rim_cleanup == "STRONG"
            assert mesh.get("cftuv_bevel_hotspot_side") == "BOTH"
            segments = tuple(int(a.value) for a in mesh.attributes["cftuv_bevel_segment"].data)
            assert len(set(segments)) == 12 and min(segments) >= 0
            results.append((mesh_content_digest(mesh), segments))
        assert results[0] == results[1], density
        print("BEVEL_DENSITY", density, results[0][0], flush=True)


def _reopen_with_overrides():
    from cftuv.hotspot_blender import mesh_record
    from test_bevel_review import _values

    assert bpy.app.background and not bpy.data.filepath
    cases._clean()
    hotspot._markup()
    hotspot._hotspot(True, 1)
    obj, ids = hotspot._source("cube")
    name = obj.name
    cases._enter_face_selection(obj, ids)
    plan, _, _ = face_plan(obj, "BOTH")
    for group, role in ((plan.split.strip, "STRIP"), (plan.split.node, "JUNCTION")):
        _select(obj, {min(group)})
        assert bpy.ops.hotspotuv.bevel_role(role=role) == {"FINISHED"}
    _select(obj, ids)
    manual = _values()
    assert manual.count(1) == manual.count(2) == 1
    plan, _, _ = face_plan(obj, "BOTH")
    assert not plan.refusal
    mesh, _, _ = hotspot._press(obj, ids)
    digest = mesh_content_digest(mesh)
    with tempfile.TemporaryDirectory(prefix="bevel-roundtrip-") as directory:
        saved = str(Path(directory) / "synthetic.blend")
        assert bpy.ops.wm.save_as_mainfile(filepath=saved, copy=True, relative_remap=False) == {"FINISHED"}
        assert bpy.ops.wm.open_mainfile(filepath=saved, load_ui=False, use_scripts=False) == {"FINISHED"}
        obj = bpy.data.objects[name]
        mesh = bpy.data.objects[name + ".CFTUV_Decal"].data
        record, error = mesh_record(mesh)
        assert record and record.segments and not error, error
        assert digest == mesh_content_digest(mesh)
        bpy.ops.object.select_all(action="DESELECT")
        cases._enter_face_selection(obj, ids)
        assert _values() == manual
        again, _, _ = face_plan(obj, "BOTH")
        assert not again.refusal and plan.split == again.split
        mesh, status, _ = hotspot._press(obj, ids)
        assert digest == mesh_content_digest(mesh), status
        print("BEVEL_REOPEN_OK", digest, flush=True)


if __name__ == "__main__":
    cftuv.register()
    _open()
    _ring()
    _short_miter()
    _density_threads()
    _reopen_with_overrides()
    print("BEVEL_CHAINS_BLENDER_OK", flush=True)
