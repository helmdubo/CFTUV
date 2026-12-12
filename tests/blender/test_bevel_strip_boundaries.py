"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_bevel_strip_boundaries.py"""

import sys
from pathlib import Path

import bmesh
import bpy
from mathutils.bvhtree import BVHTree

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
    perimeter = {e.index for e in perimeter}
    return obj, perimeter - contacts, perimeter, before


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


def _check_open_wings(obj, target, perimeter, active):
    # Probe both incident faces in 3D. A rail must reach the requested width
    # on the bevel AND on the support. Inactive ends must have neither wing.
    width = cases._settings().envelope_debug_alpha
    offset = cases._decal_settings().offset
    mesh = target.data
    tree = BVHTree.FromPolygons([v.co for v in mesh.vertices], [tuple(f.vertices) for f in mesh.polygons])
    for edge in bmesh.from_edit_mesh(obj.data).edges:
        if edge.index not in perimeter:
            continue
        assert len(edge.link_faces) == 2
        a, b = (v.co for v in edge.verts)
        middle = (a + b) * 0.5
        axis = (b - a).normalized()
        for face in edge.link_faces:
            delta = face.calc_center_median() - middle
            inward = (delta - axis * delta.dot(axis)).normalized()
            for depth in (0.75, 1.5):
                point = middle + inward * (depth * width)
                distance = tree.find_nearest(point)[3]
                covered = edge.index in active and depth < 1
                assert (distance < 2 * offset) == covered, (edge.index, face.index, depth, width, distance, covered)


def _open_strip_with_supports():
    cases._clean()
    hotspot._hotspot(False)
    options = cases._decal_settings()
    options.offset = 0.001
    options.rim_cleanup = "OFF"
    cases._settings().envelope_debug_alpha = 0.012
    bm = cases._cube()
    edge, = [e for e in bm.edges if all(v.co.x == v.co.y == 1 for v in e.verts)]
    bmesh.ops.bevel(bm, geom=[edge], offset=0.12, segments=1, affect="EDGES", material=1, face_strength_mode="NEW")
    bm.normal_update()
    obj = cases._object("OpenStripWithSupports", bm)
    chosen = {f.index for f in obj.data.polygons if f.material_index == 1}
    assert len(chosen) == 1
    cases._enter_face_selection(obj, chosen)
    bm = bmesh.from_edit_mesh(obj.data)
    strip, = [f for f in bm.faces if f.select]
    perimeter = {e.index for e in strip.edges}
    rails = {e.index for e in strip.edges if e.calc_length() > 1}
    assert len(perimeter) == 4 and len(rails) == 2
    # Isolate the supporting panels. All four strip edges are unmarked,
    # including the two short edges next to the top and bottom of the cube.
    for e in bm.edges:
        e.seam = e.index not in perimeter
    bmesh.update_edit_mesh(obj.data, destructive=False)
    before = cases._mesh_state(obj)
    for sides_only in (False, True):
        options.strip_sides_only = sides_only
        if sides_only:
            assert "Strip Sides Only" in width_problem(bpy.context)
        active = rails if sides_only else perimeter
        target = _face_press(obj, active, before, 3 if sides_only else 5)
        for phase in ("build", "width"):
            if phase == "width":
                _confirm(target)
            record = cases._controller().width_build
            assert record.selected == record.analysis_bundle.face.sources == active
            assert cases._mesh_state(obj) == before
            _check_open_wings(obj, target, perimeter, active)
    options.strip_sides_only = False
    assert "Strip Sides Only" in width_problem(bpy.context)


def _partial_cube(isolate):
    cases._settings().envelope_debug_alpha = 0.025
    obj, rails, all_edges, _ = _fixture(2)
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
    # Neither the selected junction nor the unselected end is a source.
    assert len(edges & rails) == 2
    _face_press(obj, edges & rails, before, 3 if isolate else None)


def _face_press(obj, edges, before, domains):
    enabled = cases._decal_settings().strip_sides_only
    seams = {e.index for e in bmesh.from_edit_mesh(obj.data).edges if e.seam}
    built, refused, status, _ = cases._press(obj, SIDE)
    assert built and not refused and (domains is None or built == domains), (obj.name, status)
    assert {e.index for e in bmesh.from_edit_mesh(obj.data).edges if e.seam} == seams
    record = cases._controller().width_build
    assert record.selected == edges, (obj.name, record.selected ^ edges)
    assert record.analysis_bundle.face.build.plan.strip_sides_only == enabled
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


def _components(vertices, *, boundary=False):
    unseen = set(vertices)
    while unseen:
        todo = [unseen.pop()]
        group = set()
        while todo:
            v = todo.pop()
            group.add(v)
            for e in v.link_edges:
                other = e.other_vert(v)
                if other in unseen and (not boundary or e.is_boundary):
                    unseen.remove(other)
                    todo.append(other)
        yield group


def _check_triangle_coverage(obj, decal):
    tree = BVHTree.FromBMesh(decal)
    offset = cases._decal_settings().offset
    width = cases._settings().envelope_debug_alpha
    triangles = [f for f in bmesh.from_edit_mesh(obj.data).faces if len(f.verts) == 3]
    assert len(triangles) == 8
    for tri in triangles:
        center = tri.calc_center_median()
        # No transverse sources, and no copied junction face.
        for point in (center, *((e.verts[0].co + e.verts[1].co) * 0.5 for e in tri.edges)):
            assert tree.find_nearest(point)[3] > width * 0.5, (tri.index, tuple(point))
        # Sample inside the triangle, well beyond the offset, on each corner bisector.
        for v in tri.verts:
            point = v.co + (center - v.co).normalized() * (0.8 * width)
            distance = tree.find_nearest(point)[3]
            assert distance < 1.5 * offset, (tri.index, tuple(point), distance)


def _check_bands(obj, target, segments):
    assert cases._decal_settings().offset > 0
    bm = bmesh.new()
    try:
        bm.from_mesh(target.data)
        assert not any(e.is_wire for e in bm.edges)
        for v in bm.verts:
            assert v.is_manifold, (obj.name, "non-manifold", tuple(v.co))
            if v.is_boundary:
                assert sum(e.is_boundary for e in v.link_edges) == 2, (obj.name, tuple(v.co))
        # Each original panel is surrounded by a single annulus. A gap across the
        # strip opens it into a disk, even if both lips of the gap are manifold.
        bands = list(_components(bm.verts))
        assert len(bands) == 6, (obj.name, "bands", len(bands))
        for band in bands:
            loops = list(_components((v for v in band if v.is_boundary), boundary=True))
            assert len(loops) == 2, (obj.name, "boundary loops", len(loops))
        if segments == 1:
            _check_triangle_coverage(obj, bm)
    finally:
        bm.free()


def _marked_triangle():
    # A manually selected bevel with both longitudinal and transverse seams,
    # without a Face Strength hint or a material separating it from the panels.
    cases._clean()
    obj = cases._modifier_bevel("MarkedTriangle", "cube", 1, False)
    selected = {f.index for f in obj.data.polygons if f.material_index == 1}
    cases._enter_face_selection(obj, selected)
    bm = bmesh.from_edit_mesh(obj.data)
    for f in bm.faces:
        f.material_index = 0
    for e in bm.edges:
        e.seam = True
    bmesh.update_edit_mesh(obj.data, destructive=False)
    rails = {e.index for e in bm.edges if sum(f.index in selected for f in e.link_faces) == 1}
    assert len(rails) == 24
    before = cases._mesh_state(obj)
    cases._decal_settings().offset = 0.001
    for width in (0.012, 0.035):
        cases._settings().envelope_debug_alpha = width
        target = _face_press(obj, rails, before, 14)
        _check_bands(obj, target, 1)


def _run(segments):
    cases._clean()
    options = cases._decal_settings()
    options.strip_sides_only = False
    cases._settings().envelope_debug_alpha = 0.025
    options.rim_cleanup = "MODERATE" if segments is None else "OFF"
    hotspot._hotspot(segments in (3, 6), 1 if segments == 6 else 0)
    obj, edges, perimeter, before = _fixture(segments)
    domains = (14 if segments == 1 else 30) if segments else 3  # six panels and either eight turns or 24 sectors
    if segments:
        assert len(edges) == 24
    if segments == 1:
        built, refused, status, _ = cases._press(obj, "BOTH")
        assert built and not refused and find_decal_object(obj).data.get("cftuv_bevel_wings"), status
        assert cases._mesh_state(obj) == before
    if segments == 6:
        # An existing Seam Bevel may already have marked the entire perimeter.
        for edge in bmesh.from_edit_mesh(obj.data).edges:
            edge.seam = edge.index in perimeter
        bmesh.update_edit_mesh(obj.data, destructive=False)
        before = cases._mesh_state(obj)
    target = _face_press(obj, edges, before, domains)
    if segments == 6:
        assert cases._controller().width_build.mesh_digest == before[0]
        record, error = mesh_record(target.data)
        assert record and not record.segments and record.mapping(record.default).mark == hotspot._marks()[1], error
    if segments is None:
        assert cases._controller().width_build.analysis_bundle.rim_cleanup == "MODERATE"
    if segments == 3:
        _check_bands(obj, target, segments)
        pressed = mesh_content_digest(target.data)
        options.strip_sides_only = True
        assert "Strip Sides Only" in width_problem(bpy.context)
        # A fully beveled cube has junction contacts at every strip end.
        # Rebuilding with just the rails still gives the same six bands.
        assert _face_press(obj, edges, before, domains) == target and mesh_content_digest(target.data) == pressed
        _confirm(target)
        _check_bands(obj, target, segments)
        assert cases._mesh_state(obj) == before
        live = mesh_content_digest(target.data)
        record, error = mesh_record(target.data)
        assert record and not record.segments and record.mapping(record.default).mark == hotspot._marks()[0], error
        cases._controller().clear()
        assert _face_press(obj, edges, before, domains) == target and mesh_content_digest(target.data) == live
    if segments:
        _check_bands(obj, target, segments)
    else:
        _manual_build(obj, edges, target, domains)


def _main():
    cftuv.register()
    cases._settings().envelope_debug_workers = 0
    cases._decal_settings().offset = 0.005
    hotspot._markup()
    for segments in (1, 2, 3, 4, 5, 6, None):
        _run(segments)
    cases._clean()
    cases._decal_settings().rim_cleanup = "OFF"
    _partial_cube(isolate=True)
    cases._clean()
    _partial_cube(isolate=False)
    cases._clean()
    _square_strip()
    _marked_triangle()
    _open_strip_with_supports()
    print("BEVEL_STRIP_BOUNDARIES_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
