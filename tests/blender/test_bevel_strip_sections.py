"""Strip Borders must keep a bisected rail welded and both side strips continuous."""

import sys
from unittest.mock import patch
from pathlib import Path

import bmesh
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_bevel_both_hotspot as hotspot
import test_bevel_faces_build as cases
import test_bevel_strip_boundaries as borders

import cftuv
from cftuv import envelope_width_mesh_preview as preview, hotspot_blender
from cftuv.envelope_production_mesh import BEVEL_HOTSPOT_SIDE_PROPERTY, mesh_content_digest


def _fixture(shape):
    obj, rails, _, _ = borders._fixture(1)
    bm = bmesh.from_edit_mesh(obj.data)
    if shape == "shifted":
        # A 0.01 mm deviation at one strip endpoint used to leave the miter
        # at its virtual middle unwelded, despite all 14 domains succeeding.
        for v in bm.verts:
            x, y, z = v.co
            if z > 0.99 and x > 0.9 and y > 0.9:
                x += 0.00001
            v.co = (x + 7.2, y - 4.73, z + 0.37)
        bm.normal_update()
    if shape == "marked":
        for edge in bm.edges:
            edge.seam = edge.index in rails
    bmesh.update_edit_mesh(obj.data, destructive=False)
    assert len(rails) == 24
    return obj, rails, cases._mesh_state(obj)


def _gaps(edge, layer):
    # Compare the two UV loops at each physical endpoint, even when only
    # the free edge of a transverse section has a discontinuity.
    a, b = edge.link_loops
    assert a.vert == b.link_loop_next.vert and b.vert == a.link_loop_next.vert
    return tuple((p[layer].uv - q.link_loop_next[layer].uv).length for p, q in ((a, b), (b, a)))


def _sections(host, rail_ids, decal, corner):
    uv = decal.loops.layers.uv.active
    offset = cases._decal_settings().offset
    assert uv and 0 < 2 * offset < cases._settings().envelope_debug_alpha
    failures = []
    split = []
    checked = set()

    def vertex_at(point):
        return [v for v in decal.verts if (v.co - point).length < 2 * offset]

    for rail in host.edges:
        if rail.index not in rail_ids:
            continue
        a, b = (v.co for v in rail.verts)
        # Anchor to source XYZ, independent of generated face and owner IDs.
        stations = [vertex_at(p) for p in (a, (a + b) * 0.5, b)]
        if any(len(row) != 1 for row in stations):
            split.append((rail.index, "XYZ missing or split", [[v.index for v in row] for row in stations]))
            continue
        (start,), (middle,), (end,) = stations
        assert middle not in checked and middle.is_manifold and not middle.is_boundary, rail.index
        checked.add(middle)
        halves = [decal.edges.get((middle, tip)) for tip in (start, end)]
        for half in halves:
            assert half and half.is_manifold and half.is_contiguous, (rail.index, "unpaired rail half")
            # One face on the panel and one on the strip must use this very edge.
            for side in rail.link_faces:
                assert sum(f.normal.dot(side.normal) > 0.99 for f in half.link_faces) == 1, rail.index
            if corner:
                assert half.seam, (rail.index, 'missing longitudinal seam')
                gaps = _gaps(half, uv)
                if not all(gap < 1e-6 for gap in gaps):
                    failures.append((rail.index, "Corner rail", half.index, gaps))
        # If one polygon already spans both halves on a side it has a single
        # loop at the middle. Otherwise test every intervening transverse edge.
        for edge in middle.link_edges:
            if edge in halves:
                continue
            assert edge.is_manifold and edge.is_contiguous, (rail.index, "unpaired section")
            gaps = _gaps(edge, uv)
            if edge.seam or not all(gap < 1e-6 for gap in gaps):
                side = "panel" if any(f.normal.dot(edge.link_faces[0].normal) > 0.99 and not f.select
                                      for f in rail.link_faces) else "strip"
                failures.append((rail.index, side, edge.index, edge.seam, gaps))
    assert len(checked) + len(split) == len(rail_ids)
    return split, failures


def _check(obj, target, rails, before, shape, corner, phase):
    assert cases._mesh_state(obj) == before
    host = bmesh.from_edit_mesh(obj.data)
    assert {e.index for e in host.edges if e.seam} == (rails if shape == "marked" else set())
    if corner:
        controller = cases._controller()
        display = controller.width_displayed
        ids = display.image.strip_groups
        assert ids is not None
        rebuilt = hotspot_blender.mesh_arrays(target.data)[2]
        assert np.array_equal(rebuilt, np.frombuffer(ids, np.int64))
        # A stale binding must fail before even a preview can overwrite the atlas.
        if phase == "build":
            digest = mesh_content_digest(target.data)
            side = target.data[BEVEL_HOTSPOT_SIDE_PROPERTY]
            assert not preview._mesh_problem(controller, display, target)
            del target.data[BEVEL_HOTSPOT_SIDE_PROPERTY]
            try:
                assert preview._mesh_problem(controller, display, target) == "HOTSPOT_STRIP_LAYOUT_MISMATCH"
                assert mesh_content_digest(target.data) == digest
            finally:
                target.data[BEVEL_HOTSPOT_SIDE_PROPERTY] = side
        record, error = borders.mesh_record(target.data)
        assert record and record.mapping(record.default).mark == hotspot._marks()[1], error
    else:
        assert target.data.get("cftuv_hotspot") is None
    decal = bmesh.new()
    try:
        decal.from_mesh(target.data)
        split, failures = _sections(host, rails, decal, corner)
    finally:
        decal.free()
    label = (shape, corner, cases._settings().envelope_debug_fan_density, phase)
    print("SECTIONS", label, "rails", len(rails), "split", len(split), "UV/seams", len(failures), flush=True)
    return [(label, split[:1] + failures[:2])] if split or failures else []


def _main():
    cftuv.register()
    settings = cases._settings()
    settings.envelope_debug_workers = 0
    cases._decal_settings().offset = 0.001
    cases._decal_settings().rim_cleanup = "OFF"
    hotspot._markup()
    failures = []
    for shape, corner, density in (
        ("plain", False, 0), ("plain", True, 0), ("marked", True, 0),
        ("shifted", False, 0), ("shifted", True, 0), ("shifted", True, 2), ("wide", True, 4),
    ):
        cases._clean()
        settings.envelope_debug_fan_density = str(density)
        hotspot._hotspot(corner, 1)
        # At 70 mm the two wings meet on the bevel and clip the junction.
        settings.envelope_debug_alpha = 0.07 if shape == "wide" else 0.012
        obj, rails, before = _fixture(shape)
        for phase in ("build", "width"):
            with patch.object(hotspot_blender, "map_mesh_uvs", wraps=hotspot_blender.map_mesh_uvs) as mapped:
                if phase == "build":
                    target = borders._face_press(obj, rails, before, 14)
                else:
                    borders._confirm(target)
                if corner:
                    assert mapped.called and all(call.kwargs.get("strip_groups") is not None for call in mapped.call_args_list)
            failures.extend(_check(obj, target, rails, before, shape, corner, phase))
    assert not failures, failures
    print("BEVEL_STRIP_SECTIONS_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
