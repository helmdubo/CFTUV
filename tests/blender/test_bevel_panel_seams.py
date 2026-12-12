"""Strip Borders panel diagonals are welded in 3D and separate adjacent UV strips."""

import math
import sys
from collections import defaultdict
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_both_hotspot as hotspot
import test_bevel_faces_build as cases
import test_bevel_strip_boundaries as borders
from test_bevel_chains import _select
from cftuv.envelope_production_mesh import find_decal_object

import cftuv


def _fixture(shape):
    obj, rails, _, _ = borders._fixture(1)
    if shape != "full":
        # One complete junction with its three incident strips, leaving the rest inactive.
        bm = bmesh.from_edit_mesh(obj.data)
        selected = {f.index for f in bm.faces if f.select and min(f.calc_center_median()) > -0.1}
        assert len(selected) == 4
        _select(obj, selected)
        bm = bmesh.from_edit_mesh(obj.data)
        active = {e.index for e in bm.edges if e.index in rails and any(f.select for f in e.link_faces)}
        assert len(active) == 6
        if shape == "skew":
            # Keep the three incident panels planar but give their corners different angles near 90 degrees.
            for v in bm.verts:
                x, y, z = v.co
                v.co = (x + 0.04 * y - 0.03 * z, y + 0.02 * z, z)
            bm.normal_update()
        else:
            passive = rails - active
            for e in bm.edges:
                e.seam = e.index in passive
        bmesh.update_edit_mesh(obj.data, destructive=False)
        rails = active
    return obj, rails


def _diagonals(obj, rails, mesh):
    # A panel is a large quad. Its two inward edge directions point away from the bevel
    # triangle, whose other edges lie on the opposite side of the same host vertex.
    bm = bmesh.from_edit_mesh(obj.data)
    width = cases._settings().envelope_debug_alpha
    offset = cases._decal_settings().offset

    def vertex_at(point):
        matches = [v.index for v in mesh.vertices if (v.co - point).length < 2 * offset]
        assert len(matches) == 1, ("missing or split panel vertex", tuple(point), matches)
        return matches[0]

    for panel in bm.faces:
        if len(panel.edges) != 4 or any(e.calc_length() < 1 for e in panel.edges):
            continue
        for tip in panel.verts:
            sides = [e for e in panel.edges if tip in e.verts and e.index in rails]
            if len(sides) != 2:
                continue
            a, b = ((e.other_vert(tip).co - tip.co).normalized() for e in sides)
            outer = vertex_at(tip.co)
            # Intersection of the two inward parallels at the requested perpendicular width.
            inner = vertex_at(tip.co + (a + b) * (width / a.cross(b).length) + panel.normal * offset)
            yield (panel.index, tip.index), (outer, inner), panel.normal, (1 + a.dot(b)) / a.cross(b).length


def _check(obj, target, rails, before, source_seams, shape, mark, phase):
    assert cases._mesh_state(obj) == before
    assert {e.index for e in bmesh.from_edit_mesh(obj.data).edges if e.seam} == source_seams
    mesh = target.data
    if mark is not None:
        record, error = borders.mesh_record(mesh)
        assert record and record.mapping(record.default).mark == hotspot._marks()[mark], error
    else:
        assert mesh.get("cftuv_hotspot") is None
    uv = mesh.uv_layers.active.data
    corners = {(p.index, mesh.loops[i].vertex_index): uv[i].uv for p in mesh.polygons for i in p.loop_indices}
    adjacent = defaultdict(list)
    for p in mesh.polygons:
        for pair in p.edge_keys:
            adjacent[pair].append(p)
    seams = {e.key for e in mesh.edges if e.use_seam}
    found, failures = set(), []
    for key, ends, normal, inset in _diagonals(obj, rails, mesh):
        pair = tuple(sorted(ends))
        assert pair not in found, (key, pair)
        found.add(pair)
        faces = adjacent[pair]
        assert len(faces) == 2 and all(p.normal.dot(normal) > 0.99 for p in faces), (key, pair, "expected a shared panel edge")
        first, second = faces
        gaps = [(corners[first.index, i] - corners[second.index, i]).length for i in ends]
        # A Corner mark may map both apex loops to its common anchor.
        split = gaps[1] > 1e-6 and (mark == 1 or gaps[0] > 1e-6)
        if pair not in seams or not all(map(math.isfinite, gaps)) or not split:
            failures.append((key, pair, pair in seams, gaps))
            continue
        # On each side the inside corner must project towards its OWN rail.
        # Merely marking a seam or translating one UV island does not fix shear.
        for face in faces:
            tip, inner = (corners[face.index, i] for i in ends)
            rail, = (corners[face.index, v] for v in face.vertices
                     if v not in ends and abs(corners[face.index, v].y - tip.y) < 1e-6)
            assert (rail.x - tip.x) * (inner.x - tip.x) > 0, (key, face.index, tip, inner, rail)
            if mark != 1:
                ratio = abs((inner.x - tip.x) / (inner.y - tip.y))
                assert math.isclose(ratio, inset, abs_tol=0.005), (key, ratio, inset)
    assert len(found) == (24 if shape == "full" else 3), (shape, len(found))
    label = (shape, mark, phase)
    print("PANEL_SEAMS", label, "checked", len(found), "failed", len(failures), failures[:3], flush=True)
    return [(label, failures)] if failures else []


def _marked_rails(obj, rails):
    # Control with real transverse seams and explicit edge selection.
    bm = bmesh.from_edit_mesh(obj.data)
    for edge in bm.edges:
        edge.seam = any(f.material_index == 1 for f in edge.link_faces)
    bmesh.update_edit_mesh(obj.data, destructive=False)
    bpy.ops.mesh.select_all(action="DESELECT")
    cases._enter_edge_selection(obj, rails)


def _main():
    cftuv.register()
    settings = cases._settings()
    settings.envelope_debug_workers = 0
    settings.envelope_debug_fan_density = "0"
    cases._decal_settings().offset = 0.001
    cases._decal_settings().rim_cleanup = "OFF"
    hotspot._markup()
    failures = []
    for shape in ("full", "partial", "skew", "edges"):
        for mark in (None, 0, 1):
            cases._clean()
            hotspot._hotspot(mark is not None, mark or 0)
            settings.envelope_debug_alpha = 0.012
            obj, rails = _fixture("skew" if shape == "edges" else shape)
            if shape == "edges":
                _marked_rails(obj, rails)
            before = cases._mesh_state(obj)
            source_seams = {e.index for e in bmesh.from_edit_mesh(obj.data).edges if e.seam}
            if shape == "edges":
                assert rails <= source_seams
                built, refused, status, _ = cases._press(obj, "BOTH")
                assert built and not refused, status
                target = find_decal_object(obj)
            else:
                assert len(source_seams) == (18 if shape == "partial" else 0)
                target = borders._face_press(obj, rails, before, 14 if shape == "full" else None)
            for phase in ("build", "width"):
                if phase == "width":
                    borders._confirm(target)
                failures.extend(_check(obj, target, rails, before, source_seams, shape, mark, phase))
    assert not failures, ("panel corner, edge, use_seam, UV gaps at outer and inner ends", failures)
    print("BEVEL_PANEL_SEAMS_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
