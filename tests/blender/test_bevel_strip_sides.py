"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_bevel_strip_sides.py"""

import sys
from pathlib import Path
from unittest.mock import patch

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT

assert REPO_ROOT == Path(__file__).resolve().parents[2]

import test_bevel_both_hotspot as hotspot
import test_bevel_faces_build as cases
from test_bevel_chains import _select

import cftuv
from cftuv import envelope_production_export as production
from cftuv.bevel_faces_blender import plan_face_build
from cftuv.bevel_native import face_plan
from cftuv.envelope_production_mesh import mesh_content_digest
from cftuv.envelope_width_live import width_problem
from cftuv.hotspot_blender import mesh_record


def _strip_with_cap():
    """One vertical two-segment strip and its top junction. The other two arms at the junction are unselected."""
    cases._clean()
    obj, bevel = hotspot._source("cube")
    selected = {p.index for p in obj.data.polygons if p.index in bevel and min(p.center.x, p.center.y) > 0.9 and p.center.z > -0.9}
    strip = {i for i in selected if abs(obj.data.polygons[i].center.z) < 0.1}
    cap = selected - strip
    assert len(strip) == 2 and len(cap) == 3, (strip, cap)
    cases._enter_face_selection(obj, selected)
    bm = bmesh.from_edit_mesh(obj.data)
    rails, exposed, cuts = set(), set(), set()
    for edge in bm.edges:
        faces = {f.index for f in edge.link_faces}
        if faces & strip and faces & cap:
            cuts.add(edge.index)
        if faces & cap and faces - selected:
            exposed.add(edge.index)
        if faces & strip and faces - selected and edge.calc_length() > 1.0:
            rails.add(edge.index)
        # Isolate the two host panels from the rest of the cube, keeping the contact unseamed.
        edge.seam = faces.isdisjoint(selected) and bool(faces - bevel)
    bmesh.update_edit_mesh(obj.data, destructive=False)
    assert (len(rails), len(exposed), len(cuts)) == (2, 4, 2)
    full = plan_face_build(bm, obj, "BOTH").plan
    assert not full.strip_sides_only and full.outward_sources == rails | exposed
    assert full.split.strip == strip and full.split.node == cap
    return obj, selected, cap, rails, cuts


def _press(obj, side, rails, before):
    with patch.object(production, "production_timing_text", wraps=production.production_timing_text) as timing:
        built, refused, status, _ = cases._press(obj, side)
    assert built and not refused and "BEVEL_WINGS_OFF" not in status, status
    assert "BEVEL_COPY_RAIL_UNPAIRED" not in status, status
    run, = timing.call_args.args
    assert run.counter("SELECTION_COMPLETED_EDGES") == run.counter("SELECTION_COMPLETED_CHAINS") == 0, (side, status)
    record = cases._controller().width_build
    assert record.selected == rails and record.analysis_bundle.face.sources == rails, (side, record.selected)
    assert cases._mesh_state(obj) == before
    return bpy.data.objects[obj.name + ".CFTUV_Decal"].data


def _junction_only(obj, cap, digest):
    _select(obj, cap)
    before = cases._mesh_state(obj)
    for side in ("INWARD", "OUTWARD", "BOTH"):
        plan, _, _ = face_plan(obj, side, strip_sides_only=True)
        assert plan.refusal == "BEVEL_STRIP_NO_SOURCE", (side, plan)
    try:
        result = bpy.ops.hotspotuv.build_envelope_decal_mesh()
    except RuntimeError as exc:
        assert "BEVEL_STRIP_NO_SOURCE" in str(exc), exc
    else:
        assert result == {"CANCELLED"}
    assert "BEVEL_STRIP_NO_SOURCE" in cases._decal_settings().status
    assert cases._mesh_state(obj) == before
    assert mesh_content_digest(bpy.data.objects[obj.name + ".CFTUV_Decal"].data) == digest


def _main():
    cftuv.register()
    cases._settings().envelope_debug_workers = 0
    options = cases._decal_settings()
    assert not options.strip_sides_only
    cases._clean()
    edge = cases._edge_press_digest()
    options.strip_sides_only = True
    assert cases._edge_press_digest() == edge

    obj, selected, cap, rails, cuts = _strip_with_cap()
    before = cases._mesh_state(obj)
    assert before[1] and before[2] == selected
    hotspot._markup()
    hotspot._hotspot(False)
    for side in ("INWARD", "OUTWARD", "BOTH"):
        build = plan_face_build(bmesh.from_edit_mesh(obj.data), obj, side, strip_sides_only=True)
        plan = build.plan
        assert plan.strip_sides_only and plan.selected == selected and plan.outward_sources == rails
        if side == "INWARD":
            assert plan.cut_edges == cuts and plan.cut_edges.isdisjoint(rails)
        if side == "BOTH":
            assert set(build.copy.face_ids) == selected
            hotspot._hotspot(True, 1)
        mesh = _press(obj, side, rails, before)

    record, error = mesh_record(mesh)
    assert record and record.segments and record.mapping(record.default).mark.kind == "corner" and not error, error
    _, copies, outside, copied_verts, outside_verts = cases._parts(mesh, cases._copy_domain(mesh))
    assert len(copies) == len(selected) and outside and len(copied_verts & outside_verts) == 4
    owners = mesh.attributes["cftuv_owner"].data
    assert sum(owners[f.index].value % 2 for f in copies) == len(cap)
    positions = cases._copy_positions(mesh)
    initial = mesh_content_digest(mesh)
    controller = cases._controller()
    options.strip_sides_only = False
    assert "Strip Sides Only" in width_problem(bpy.context)
    options.strip_sides_only = True
    assert not width_problem(bpy.context)
    applied, failed = cases._counts(controller.width_live)
    cases._settings().envelope_debug_alpha = cases.BOTH_ALPHA * 1.25
    scheduler = cases._pump_width_live()
    assert cases._counts(scheduler) == (applied + 1, failed), scheduler.counters
    live = bpy.data.objects[obj.name + ".CFTUV_Decal"].data
    digest = mesh_content_digest(live)
    assert digest != initial and cases._copy_positions(live) == positions
    assert cases._mesh_state(obj) == before
    controller.clear()
    assert mesh_content_digest(_press(obj, "BOTH", rails, before)) == digest
    bm = bmesh.from_edit_mesh(obj.data)
    for edge in bm.edges:
        edge.seam = False
    bmesh.update_edit_mesh(obj.data, destructive=False)
    unseamed = cases._mesh_state(obj)
    mesh = _press(obj, "BOTH", rails, unseamed)
    assert controller.width_build.analysis_bundle.face.build.plan.cut_edges
    _junction_only(obj, cap, mesh_content_digest(mesh))
    print("BEVEL_STRIP_SIDES_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
