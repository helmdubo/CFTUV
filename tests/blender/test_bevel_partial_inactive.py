"""Strip Borders must ignore an unselected disconnected component with ambiguous boundary loops."""

import sys
from collections import Counter
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_faces_build as cases
import test_bevel_strip_boundaries as borders

import cftuv


def _wall(base):
    obj = cases._modifier_bevel("Wall", base, 1, False)
    bm = bmesh.new()
    try:
        bm.from_mesh(obj.data)
        middle = 1.0 if base == "lprofile" else 0.0
        caps = [f for f in bm.faces if abs(f.calc_center_median().z - middle) > 0.001]
        bmesh.ops.delete(bm, geom=caps, context="FACES")
        bm.to_mesh(obj.data)
    finally:
        bm.free()
    return obj


def _inactive_cube(wall, mode):
    bpy.ops.mesh.primitive_cube_add()
    other = bpy.context.object
    bpy.ops.object.mode_set(mode="EDIT")
    bm = bmesh.from_edit_mesh(other.data)
    bmesh.ops.bevel(bm, geom=bm.edges[:], offset=0.08, segments=2, affect="EDGES", profile=0.5)
    bm.normal_update()
    vertical = []
    for f in bm.faces:
        x, y, z = f.calc_center_median()
        if abs(z) < 0.01 and min(abs(x), abs(y)) > 0.9:
            vertical.append(f)
    assert len(vertical) == 8
    if mode == "seams":
        for edge in bm.edges:
            edge.seam = sum(f in vertical for f in edge.link_faces) == 1
    else:
        bmesh.ops.delete(bm, geom=vertical, context="FACES")
    bmesh.ops.translate(bm, vec=(5, 0, 0), verts=bm.verts[:])
    bmesh.update_edit_mesh(other.data)
    bpy.ops.object.mode_set(mode="OBJECT")
    other.select_set(False)
    if mode == "separate":
        return
    joined = bmesh.new()
    try:
        joined.from_mesh(wall.data)
        joined.from_mesh(other.data)
        joined.to_mesh(wall.data)
    finally:
        joined.free()
    bpy.data.objects.remove(other, do_unlink=True)


def _build(base, mode):
    cases._clean()
    obj = _wall(base)
    _inactive_cube(obj, mode)
    # Four vertical strips, leaving the two at the far end of the L unselected.
    chosen = {p.index for p in obj.data.polygons if p.material_index == 1 and p.center.x < 3 and p.center.y < 1}
    assert len(chosen) == 4
    cases._enter_face_selection(obj, chosen)
    bm = bmesh.from_edit_mesh(obj.data)
    for face in bm.faces:
        face.material_index = 0
    bmesh.update_edit_mesh(obj.data, destructive=False)
    perimeter = {e.index for e in bm.edges if any(f.select for f in e.link_faces)}
    assert len(perimeter) == 16  # two rails and two open ends per selected strip
    before = cases._mesh_state(obj)
    assert before[1] == (24 if mode == "seams" else 0) and before[2] == chosen
    target = borders._face_press(obj, perimeter, before, 8)
    mesh = target.data
    assert all(v.co.x < 3 for v in mesh.vertices), "an inactive face received a decal"
    points = [tuple(round(x, 6) for x in v.co) for v in mesh.vertices]
    faces = Counter(tuple(sorted(points[i] for i in face.vertices)) for face in mesh.polygons)
    print("PARTIAL_INACTIVE", base, mode, len(points), len(mesh.polygons), flush=True)
    return Counter(points), faces


def _main():
    cftuv.register()
    cases._settings().envelope_debug_workers = 0
    cases._settings().envelope_debug_alpha = 0.02
    cases._decal_settings().offset = 0.001
    for base in ("lprofile", "cube"):
        expected = _build(base, "separate")
        for mode in ("holes", "seams"):
            assert _build(base, mode) == expected, (base, mode, "the active wall geometry changed")
    print("BEVEL_PARTIAL_INACTIVE_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
