"""Manual Cover Faces on disconnected strips of a closed cube, without Select Bevel."""

import sys
from pathlib import Path
from unittest.mock import patch

import bmesh
import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT

assert REPO_ROOT == Path(__file__).resolve().parents[2]

import test_bevel_faces_build as cases
import test_resident_history_blender as history
from test_bevel_both_hotspot import _state

import cftuv
from cftuv import bevel_native, envelope_resident
from cftuv.envelope_production_mesh import find_decal_object, mesh_content_digest


def _cube(count, extra_panel):
    cases._clean()
    bpy.ops.mesh.primitive_cube_add()
    obj = bpy.context.object
    bpy.ops.object.mode_set(mode="EDIT")
    bm = bmesh.from_edit_mesh(obj.data)
    bmesh.ops.bevel(bm, geom=bm.edges[:], offset=0.08, segments=2, affect="EDGES", profile=0.5)
    if extra_panel:
        # The callback must identify the failed patch even when it is not patch zero.
        bm.faces.new([bm.verts.new((x, y, 3.0)) for x, y in ((0, 0), (1, 0), (1, 1), (0, 1))])
    bm.normal_update()
    bm.faces.index_update()
    bm.edges.index_update()
    bm.verts.index_update()
    bpy.context.tool_settings.mesh_select_mode = (False, False, True)
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(obj.data)
    # Select complete vertical strips. Leave all junctions and the horizontal strips untouched.
    strips = set()
    for face in bm.faces:
        x, y, z = face.calc_center_median()
        if sum(abs(t) > 0.9 for t in (x, y, z)) == 2:
            strips.add(face.index)
            if abs(z) < 0.01 and {1: min(x, y) > 0, 2: x * y > 0, 3: max(x, y) > 0}[count]:
                face.select_set(True)
    bmesh.update_edit_mesh(obj.data)
    before = cases._mesh_state(obj)
    assert before[1] == 0 and len(before[2]) == 2 * count
    perimeter = {e.index for e in bm.edges if sum(f.index in strips for f in e.link_faces) == 1}
    rails = {e.index for e in bm.edges if e.index in perimeter and e.calc_length() > 1 and any(f.select for f in e.link_faces)}
    assert len(rails) == 2 * count and len(perimeter) == 72
    return obj, before, rails, perimeter - rails


def _reject_twice(obj, before, target, digest):
    # Force invalid depths even on Blender versions that unwrap this fixture differently.
    def incomplete_cuts(*args):
        # Leave holes in the patch so the Rust retry needs a second host classification.
        return {min(original_cuts(*args))}

    original_cuts = bevel_native.passive_cuts
    with patch.object(envelope_resident, "_classify", side_effect=[[[1, 0, 0]], RuntimeError("SECOND_ANALYSIS_REFUSED")]) as classify, \
            patch.object(bevel_native, "passive_cuts", side_effect=incomplete_cuts) as cuts, \
            patch.object(envelope_resident, "from_mesh", wraps=envelope_resident.from_mesh) as calls:
        try:
            bpy.ops.hotspotuv.build_envelope_decal_mesh()
        except RuntimeError as exc:
            assert "SECOND_ANALYSIS_REFUSED" in str(exc), exc
        else:
            raise AssertionError("the second analysis refusal must reach the operator")
        assert calls.call_count == cuts.call_count == 1 and classify.call_count == 2
    assert cases._mesh_state(obj) == before and mesh_content_digest(target.data) == digest


def _run(count, sides_only):
    obj, before, rails, passive = _cube(count, extra_panel=sides_only)
    cases._decal_settings().strip_sides_only = sides_only
    with patch.object(bevel_native, "passive_cuts", wraps=bevel_native.passive_cuts) as cuts:
        built, refused, status, _ = cases._press(obj, "BOTH")
    assert (built, refused) == (2 if count == 1 else 4, 0), status
    receiving = {f.index for f in bmesh.from_edit_mesh(obj.data).faces if f.calc_center_median().z < 2 and not f.select}
    assert cuts.call_count == 1 and cuts.call_args.args[2] == receiving
    controller = cases._controller()
    record = controller.width_build
    plan = record.analysis_bundle.face.build.plan
    assert plan.selected == before[2] and plan.cut_edges == passive
    assert plan.outward_sources == record.selected == rails
    assert cases._mesh_state(obj) == before
    target = find_decal_object(obj)
    digest = mesh_content_digest(target.data)
    geometry = _state(target.data)
    if count == 3:
        history.modal._before_history()
        history.live.reconcile_after_history()
        assert controller.width_engine is not None and not history.live.width_problem(bpy.context)
        assert cases._mesh_state(obj) == before and mesh_content_digest(target.data) == digest
        _reject_twice(obj, before, target, digest)

    # The same manual selection with the other strips isolated by real seams.
    controller.clear()
    for edge in bmesh.from_edit_mesh(obj.data).edges:
        edge.seam = edge.index in passive
    bmesh.update_edit_mesh(obj.data, destructive=False)
    with patch.object(bevel_native, "passive_cuts", side_effect=AssertionError("already isolated")):
        built, refused, status, _ = cases._press(obj, "BOTH")
    assert (built, refused) == (2 if count == 1 else 4, 0) and find_decal_object(obj) == target, status
    # Real seams change the revision and local owner numbering. Compare positions, topology, UVs and seams.
    assert all(np.array_equal(a, b) for a, b in zip(geometry, _state(target.data), strict=True)), (count, sides_only)
    print("MANUAL_COVER", count, sides_only, digest, flush=True)


def _manual_strip_borders(count):
    obj, before, rails, _ = _cube(count, False)
    built, refused, status, _ = cases._press(obj, "STRIP_BOUNDARIES")
    assert (built, refused) == (3 if count == 1 else 4 + count, 0), status
    record = cases._controller().width_build
    assert record.selected == rails and record.analysis_bundle.face.build.plan.selected == before[2]
    assert not history.live.width_problem(bpy.context)
    assert cases._mesh_state(obj) == before


if __name__ == "__main__":
    cftuv.register()
    cases._settings().envelope_debug_workers = 0
    for strips in (3, 2, 1):
        _manual_strip_borders(strips)
        for sides_only in (False, True):
            _run(strips, sides_only)
    print("BEVEL_MANUAL_BUILD_BLENDER_OK", flush=True)
