"""Strip Borders at Fan Density 0. Each triangular junction has three separate straight corner sections."""

import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import bmesh
import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_both_hotspot as hotspot
import test_bevel_faces_build as cases
import test_bevel_strip_boundaries as borders

import cftuv
from cftuv.hotspot_blender import KERNEL_UVS


def _uv_contact(face, apex, end, uvs, seams):
    edge, = (e for e in face.edges if apex in e.verts and end in e.verts)
    assert edge.is_manifold, ("split geometry", edge.index)
    strip, = (f for f in edge.link_faces if f != face)
    assert len(strip.verts) > 3, ("expected a strip neighbour", strip.index)
    pair = tuple(sorted((apex.index, end.index)))
    for i in pair:
        gap = (uvs[face.index, i] - uvs[strip.index, i]).length
        assert math.isfinite(gap) and (pair in seams) == (gap > 1e-6), (pair, gap, "UV break and seam disagree")
    if pair in seams:
        a = [uvs[face.index, v.index].x for v in face.verts]
        b = [uvs[strip.index, v.index].x for v in strip.verts]
        assert max(a) < min(b) or max(b) < min(a), (pair, "triangle overlaps detached strip", a, b)
    return pair not in seams


def _check_sections(obj, mesh, *, unequal=False):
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
        uvs = {(p.index, mesh.loops[i].vertex_index): uv[i].uv for p in mesh.polygons for i in p.loop_indices}
        seams = {e.key for e in mesh.edges if e.use_seam}
        # The translation must not leave an unmarked break farther down a strip.
        for edge in decal.edges:
            if edge.is_manifold and not edge.seam:
                first, second = edge.link_faces
                for v in edge.verts:
                    gap = (uvs[first.index, v.index] - uvs[second.index, v.index]).length
                    assert gap < 1e-6, (edge.index, "unmarked UV gap", gap)
        for polygon in mesh.polygons:
            area = cases._uv_face_area(uv, polygon)
            assert math.isfinite(area) and abs(area) > 1e-8, (polygon.index, "degenerate UV", area)
        attached = {}
        triangles = set()
        for key, (junction, tip, near, faces) in sections.items():
            face, = faces
            assert len(near) == len(face.verts) == 3 and face.calc_area() > 0, key
            triangles.add(face)
            free = [edge for edge in face.edges if edge.is_boundary]
            assert len(free) == 1 and all(e.is_manifold for e in face.edges if e != free[0]), key
            apex, = near.difference(free[0].verts)
            assert (apex.co - tip.co).length < 2 * offset, key
            # At positive offset the welded corners can move slightly away from the source plane.
            ends = set(free[0].verts)
            welded, lengths = [], {}
            for side in junction.edges:
                if tip not in side.verts:
                    continue
                expected = tip.co + (side.other_vert(tip).co - tip.co).normalized() * width
                hit = {v for v in ends if (v.co - expected).length < 2 * offset}
                assert len(hit) == 1, (key, "missing endpoint on junction side", side.index)
                ends -= hit
                end, = hit
                strip, = (f for f in side.link_faces if f != junction)
                lengths[side.index] = max(e.calc_length() for e in strip.edges)
                if _uv_contact(face, apex, end, uvs, seams):
                    welded.append(side.index)
            assert not ends, key
            assert len(welded) == 1, (key, "exactly one UV contact must be welded", welded)
            attached[key] = welded[0]
            if unequal:
                assert max(lengths.values()) - min(lengths.values()) > 0.9, lengths
                assert welded[0] == max(lengths, key=lengths.get), (key, "UV must follow the longer strip", lengths, welded)
        assert len(triangles) == 24 and triangles == {f for f in decal.faces if len(f.verts) == 3}
        return attached
    finally:
        decal.free()


def _elongate(obj, rails):
    # Move whole corners to make a 4 x 3 x 2 box without scaling the bevel profile.
    bm = bmesh.from_edit_mesh(obj.data)
    for v in bm.verts:
        v.co.x += math.copysign(1.0, v.co.x)
        v.co.y += math.copysign(0.5, v.co.y)
    bm.normal_update()
    for edge in bm.edges:
        edge.seam = edge.index in rails and edge.calc_length() > 3
    bmesh.update_edit_mesh(obj.data, destructive=False)


def _source_seams(obj):
    return {e.index for e in bmesh.from_edit_mesh(obj.data).edges if e.seam}


def _check_paired_rails(mesh, mark):
    # The raw V=0 edges are the longitudinal rails. Check both ends of
    # every piece, including the middle of strips bounded by two junctions.
    layer = mesh.uv_layers.active.data
    kernel = KERNEL_UVS[mesh.session_uid]
    middle = (mark.y + mark.h / 2) / hotspot.SIZE
    pairs = defaultdict(list)
    for f in mesh.polygons:
        loops = list(f.loop_indices)
        for i, j in zip(loops, loops[1:] + loops[:1]):
            if max(abs(kernel[i, 1]), abs(kernel[j, 1])) > 1e-6:
                continue
            a, b = mesh.loops[i].vertex_index, mesh.loops[j].vertex_index
            edge = tuple(sorted((a, b)))
            row = [layer[k].uv.copy() for k in ((i, j) if a < b else (j, i))]
            side = sum(layer[k].uv.y - middle for k in loops)
            pairs[edge].append((row, side))
    assert len(pairs) >= 24
    for edge, sides in pairs.items():
        (first, left), (second, right) = sides
        assert left * right < 0, (edge, "wings on the same side")
        for a, b in zip(first, second):
            assert abs(a.y - middle) < 1e-6 and (a - b).length < 1e-6, (edge, a, b)


def _swap_after_reload(target, mark):
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.object.select_all(action="DESELECT")
    bpy.context.view_layer.objects.active = target
    target.select_set(True)
    mesh = target.data
    KERNEL_UVS.pop(mesh.session_uid, None)
    before = hotspot._state(mesh)[3]
    assert bpy.ops.hotspotuv.hotspot_swap_wings() == {"FINISHED"}
    # A half turn about the start of the centre line preserves the U offset
    # of each detached junction arm even without the original build cache.
    pivot = ((mark.x + mark.w if mark.up == "-y" else mark.x), mark.y + mark.h / 2)
    after = hotspot._state(mesh)[3]
    np.testing.assert_allclose(after, 2 * np.array(pivot) / hotspot.SIZE - before, rtol=0, atol=2e-6)
    assert bpy.ops.hotspotuv.hotspot_swap_wings() == {"FINISHED"}
    np.testing.assert_allclose(hotspot._state(mesh)[3], before, rtol=0, atol=2e-6)


def _main():
    cftuv.register()
    settings = cases._settings()
    settings.envelope_debug_workers = 0
    settings.envelope_debug_fan_density = "0"
    cases._decal_settings().offset = 0.001
    hotspot._markup()
    for width, unequal, mark in (
        (0.012, False, None), (0.025, False, None), (0.012, True, None),
        (0.012, False, 0), (0.025, False, 1), (0.012, True, 2),
    ):
        cases._clean()
        hotspot._hotspot(mark is not None, mark or 0, swap=mark == 2)
        settings.envelope_debug_alpha = width
        cases._decal_settings().rim_cleanup = "OFF" if width == 0.012 else "MODERATE"
        obj, rails, _, before = borders._fixture(1)
        if unequal:
            _elongate(obj, rails)
            before = cases._mesh_state(obj)
        seams = _source_seams(obj)
        assert len(seams) == (8 if unequal else 0)
        target = borders._face_press(obj, rails, before, 14)
        if mark is not None:
            record, error = borders.mesh_record(target.data)
            assert record and record.mapping(record.default).mark == hotspot._marks()[mark], error
        attached = _check_sections(obj, target.data, unequal=unequal)
        if mark in (1, 2):
            _check_paired_rails(target.data, hotspot._marks()[mark])
        borders._confirm(target)
        after = _check_sections(obj, target.data, unequal=unequal)
        assert after == attached, ("UV contact changed during width drag", attached, after)
        assert cases._mesh_state(obj) == before and _source_seams(obj) == seams
        if mark in (1, 2):
            _check_paired_rails(target.data, hotspot._marks()[mark])
            _swap_after_reload(target, hotspot._marks()[mark])
    print("BEVEL_JUNCTION_TRIANGLES_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
