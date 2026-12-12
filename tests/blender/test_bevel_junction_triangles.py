"""Strip Borders at Fan Density 0. Each triangular junction has three separate straight corner sections."""

import math
import sys
from collections import Counter
from pathlib import Path

import bmesh

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_faces_build as cases
import test_bevel_strip_boundaries as borders

import cftuv


def _check_sections(obj, mesh):
    width = cases._settings().envelope_debug_alpha
    offset = cases._decal_settings().offset
    assert 0 < offset < 0.1 * width
    source = bmesh.from_edit_mesh(obj.data)
    junctions = [face for face in source.faces if len(face.verts) == 3]
    assert len(junctions) == 8
    decal = bmesh.new()
    try:
        decal.from_mesh(mesh)
        assert all(v.link_faces and v.is_manifold for v in decal.verts), "loose or non-manifold vertex"
        assert all(not edge.is_wire for edge in decal.edges)
        # Group by source corner, independently of output order, triangulation and owner IDs.
        sections = {}
        for junction in junctions:
            for tip in junction.verts:
                inward = (junction.calc_center_median() - tip.co).normalized()
                near = {v for v in decal.verts if (v.co - tip.co).length < 1.5 * width
                        and (v.co - tip.co).dot(inward) > -2 * offset}
                faces = [f for f in decal.faces if near.issuperset(f.verts)]
                sections[junction.index, tip.index] = (junction, tip, near, faces)
        counts = Counter(len(faces) for _, _, _, faces in sections.values())
        print("JUNCTION_SECTIONS", width, "faces per section", dict(counts), "vertices", len(decal.verts), flush=True)
        assert counts == {1: 24}, ("expected one triangle at each of 24 corners", counts)

        uv = mesh.uv_layers.active.data
        triangles = set()
        for key, (junction, tip, near, faces) in sections.items():
            face, = faces
            assert len(near) == len(face.verts) == 3 and face.calc_area() > 0, key
            triangles.add(face)
            area = cases._uv_face_area(uv, mesh.polygons[face.index])
            assert math.isfinite(area) and abs(area) > 1e-8, (key, "degenerate UV", area)
            free = [edge for edge in face.edges if edge.is_boundary]
            assert len(free) == 1 and all(e.is_manifold for e in face.edges if e != free[0]), key
            apex, = near.difference(free[0].verts)
            assert (apex.co - tip.co).length < 2 * offset, key
            # At positive offset the welded corners can move slightly away from the source plane.
            ends = set(free[0].verts)
            for side in junction.edges:
                if tip not in side.verts:
                    continue
                expected = tip.co + (side.other_vert(tip).co - tip.co).normalized() * width
                hit = {v for v in ends if (v.co - expected).length < 2 * offset}
                assert len(hit) == 1, (key, "missing endpoint on junction side", side.index)
                ends -= hit
            assert not ends, key
        assert len(triangles) == 24 and triangles == {f for f in decal.faces if len(f.verts) == 3}
    finally:
        decal.free()


def _main():
    cftuv.register()
    settings = cases._settings()
    settings.envelope_debug_workers = 0
    settings.envelope_debug_fan_density = "0"
    cases._decal_settings().offset = 0.001
    for width in (0.012, 0.025):
        cases._clean()
        settings.envelope_debug_alpha = width
        cases._decal_settings().rim_cleanup = "OFF" if width == 0.012 else "MODERATE"
        obj, rails, _, before = borders._fixture(1)
        target = borders._face_press(obj, rails, before, 14)
        _check_sections(obj, target.data)
        borders._confirm(target)
        _check_sections(obj, target.data)
        assert cases._mesh_state(obj) == before
    print("BEVEL_JUNCTION_TRIANGLES_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
