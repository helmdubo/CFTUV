"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_bevel_strip_boundaries.py"""

import sys
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_both_hotspot as hotspot
import test_bevel_faces_build as cases
from test_bevel_chains import _select
from test_bevel_recognition import _bevel
from test_decal_multiple import _confirm

import cftuv
from cftuv.envelope_production_mesh import find_decal_object, mesh_content_digest
from cftuv.envelope_width_live import width_problem
from cftuv.hotspot_blender import mesh_record


SIDE = "STRIP_BOUNDARIES"


def _open_fold(square=False):
    bm = cases._from_pydata(
        ((0, 0, 0), (2, 0, 0), (2, 2, 0), (0, 2, 0), (0, 0, 2), (0, 2, 2)),
        ((0, 1, 2, 3), (0, 3, 5, 4)),
    )
    _bevel(bm, [edge for edge in bm.edges if edge.is_manifold], "NEW", segments=1 if square else 2)
    if square:
        for vertex in bm.verts:
            if vertex.co.y > 1:
                vertex.co.y = 0.04 * (2 ** 0.5)
        bm.normal_update()
    return cases._object("OpenFold", bm)


def _fixture(segments):
    obj = cases._modifier_bevel(f"Cube{segments}", "cube", segments, True) if segments else _open_fold()
    selected = {f.index for f in obj.data.polygons if f.material_index == 1}
    cases._enter_face_selection(obj, selected)
    bm = bmesh.from_edit_mesh(obj.data)
    # Independent of the add-on's role detection. Only strip faces span the length of a cube edge.
    strip = {f.index for f in bm.faces if f.index in selected and any(e.calc_length() > 1 for e in f.edges)}
    perimeter = [e for e in bm.edges if sum(f.index in strip for f in e.link_faces) == 1]
    junctions = selected - strip
    contacts = {e.index for e in perimeter if any(f.index in junctions for f in e.link_faces)}
    borders = {e.index for e in perimeter if e.is_boundary}
    if segments:
        assert len(strip) == 12 * segments and len(contacts) == 24 * segments
        assert len(perimeter) == 24 + len(contacts) and not borders
    else:
        assert strip == selected and len(strip) == 2 and len(perimeter) == 6 and len(borders) == 4
        next(e for e in perimeter if not e.is_boundary).seam = True
        bmesh.update_edit_mesh(obj.data, destructive=False)
    before = cases._mesh_state(obj)
    assert before[1] == (0 if segments else 1) and before[2] == selected
    return obj, {e.index for e in perimeter}, before


def _square_strip():
    obj = _open_fold(square=True)
    chosen = {f.index for f in obj.data.polygons if f.material_index == 1}
    assert len(chosen) == 1
    cases._enter_face_selection(obj, chosen)
    assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
    bm = bmesh.from_edit_mesh(obj.data)
    edges = {e.index for e in bm.edges if any(f.select for f in e.link_faces)}
    assert len(edges) == 4
    before = cases._mesh_state(obj)
    target = _face_press(obj, edges, before, 3)
    rails = cases._controller().width_build.analysis_bundle.face.build.plan.split.topology.rails
    assert len(rails) == 1 and rails[0][0] == "UNRESOLVED", rails
    _manual_build(obj, edges, target, 3)


def _partial_cube(isolate):
    cases._settings().envelope_debug_alpha = 0.025
    obj, all_edges, _ = _fixture(2)
    bm = bmesh.from_edit_mesh(obj.data)
    # One vertical strip and the junction at its upper end. The lower junction is unselected.
    centers = {f.index: f.calc_center_median() for f in bm.faces if f.select}
    chosen = {i for i, p in centers.items() if min(p.x, p.y) > 0.9 and p.z > -0.1}
    strip = {i for i in chosen if abs(centers[i].z) < 0.1}
    assert len(strip) == 2 and len(chosen) == 5
    edges = {e.index for e in bm.edges if sum(f.index in strip for f in e.link_faces) == 1}
    assert len(edges) == 6 and edges <= all_edges
    # Isolate the other strips so all receiving patches are developable.
    passive = all_edges - edges if isolate else set()
    for e in bm.edges:
        e.seam = e.index in passive
    _select(obj, chosen)
    before = cases._mesh_state(obj)
    assert before[2] == chosen
    # With no other seams the rest of the cube is a single receiving patch.
    domains = 5 if isolate else 2
    target = _face_press(obj, edges, before, domains)
    _manual_build(obj, edges, target, domains)


def _face_press(obj, edges, before, domains):
    enabled = cases._decal_settings().strip_sides_only
    built, refused, status, _ = cases._press(obj, SIDE)
    assert (built, refused) == (domains, 0), (obj.name, status)
    record = cases._controller().width_build
    assert record.selected == edges, (obj.name, record.selected ^ edges)
    assert cases._decal_settings().strip_sides_only == enabled
    assert cases._mesh_state(obj) == before and tuple(bpy.context.tool_settings.mesh_select_mode) == (False, False, True)
    assert not width_problem(bpy.context), width_problem(bpy.context)
    target = find_decal_object(obj)
    assert len(obj.children) == 1 and target.data.polygons and target.data.uv_layers.active
    assert target.data.get("cftuv_bevel_wings") is None and "cftuv_bevel_segment" not in target.data.attributes
    return target


def _manual_build(obj, edges, target, domains):
    """Make the actual cuts only after checking that the face press left the source unchanged."""
    expected = mesh_content_digest(target.data)
    revision = cases._controller().width_build.source_digest
    cases._controller().clear()
    existing = {e.index for e in bmesh.from_edit_mesh(obj.data).edges if e.seam}
    bpy.ops.mesh.select_all(action="DESELECT")
    cases._enter_edge_selection(obj, edges)
    assert bpy.ops.mesh.mark_seam(clear=False) == {"FINISHED"}
    assert {e.index for e in bmesh.from_edit_mesh(obj.data).edges if e.seam} == existing | edges
    built, refused, status, _ = cases._press(obj, "BOTH")
    assert (built, refused) == (domains, 0), (obj.name, status)
    reference = find_decal_object(obj)
    assert reference != target and cases._controller().width_build.selected == edges
    assert cases._controller().width_build.source_digest == revision
    actual = mesh_content_digest(reference.data)
    assert actual == expected, (obj.name, "edge vs face geometry, UVs, seams and ownership", actual, expected)
    print("STRIP_BOUNDARIES", obj.name, len(edges), domains, actual, flush=True)


def _run(segments):
    cases._clean()
    options = cases._decal_settings()
    options.strip_sides_only = False
    cases._settings().envelope_debug_alpha = 0.025
    options.rim_cleanup = "MODERATE" if segments is None else "OFF"
    hotspot._hotspot(segments in (3, 6), 1 if segments == 6 else 0)
    obj, edges, before = _fixture(segments)
    domains = 6 + 12 + 8 if segments else 3  # panels, strips, junctions
    if segments == 1:
        built, refused, status, _ = cases._press(obj, "BOTH")
        assert built and not refused and find_decal_object(obj).data.get("cftuv_bevel_wings"), status
        assert cases._mesh_state(obj) == before
    if segments == 6:
        # An existing Seam Bevel may already have marked the entire perimeter.
        for edge in bmesh.from_edit_mesh(obj.data).edges:
            edge.seam = edge.index in edges
        bmesh.update_edit_mesh(obj.data, destructive=False)
        before = cases._mesh_state(obj)
    target = _face_press(obj, edges, before, domains)
    if segments == 6:
        assert cases._controller().width_build.source_digest == before[0]
        record, error = mesh_record(target.data)
        assert record and not record.segments and record.mapping(record.default).mark == hotspot._marks()[1], error
    if segments is None:
        assert cases._controller().width_build.analysis_bundle.rim_cleanup == "MODERATE"
    if segments == 3:
        pressed = mesh_content_digest(target.data)
        options.strip_sides_only = True
        assert not width_problem(bpy.context), width_problem(bpy.context)
        assert _face_press(obj, edges, before, domains) == target and mesh_content_digest(target.data) == pressed
        _confirm(target)
        assert cases._mesh_state(obj) == before
        live = mesh_content_digest(target.data)
        record, error = mesh_record(target.data)
        assert record and not record.segments and record.mapping(record.default).mark == hotspot._marks()[0], error
        cases._controller().clear()
        assert _face_press(obj, edges, before, domains) == target and mesh_content_digest(target.data) == live
    _manual_build(obj, edges, target, domains)


def _main():
    cftuv.register()
    cases._settings().envelope_debug_workers = 0
    hotspot._markup()
    for segments in (1, 3, 6, None):
        _run(segments)
    cases._clean()
    cases._decal_settings().rim_cleanup = "OFF"
    _partial_cube(isolate=True)
    cases._clean()
    _partial_cube(isolate=False)
    cases._clean()
    _square_strip()
    print("BEVEL_STRIP_BOUNDARIES_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
