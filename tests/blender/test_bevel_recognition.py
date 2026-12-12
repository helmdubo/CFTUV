"""B0. blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_bevel_recognition.py"""

from __future__ import annotations

import sys
from collections import Counter
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_bevel_faces_build import _clean, _cube, _enter_face_selection, _object  # noqa: E402


def _bevel(bm, edges, mode, segments=1):
    before = {face for face in bm.faces if face.material_index == 1}
    result = bmesh.ops.bevel(
        bm, geom=edges, offset=0.04, offset_type="OFFSET", segments=segments, profile=0.5, affect="EDGES",
        clamp_overlap=True, material=1, loop_slide=True, face_strength_mode=mode,
    )
    bm.normal_update()
    generated = set(result["faces"])
    assert generated and all(face.is_valid for face in before)
    assert {face for face in bm.faces if face.material_index == 1} == before | generated
    return generated


def _panel(width):
    """После Bevel на вертикальном ребре остаётся обычная панель шириной width."""

    y = 0.04 + width
    profile = [(-1, 0), (0, 0), (0, y), (-0.5, y + 0.8660254), (-1, y + 0.8660254)]
    bm = bmesh.new()
    columns = [[bm.verts.new((x, y, z)) for z in (0, 2)] for x, y in profile]
    for (a, b), (c, d) in zip(columns, columns[1:] + columns[:1]):
        bm.faces.new((a, c, d, b))
    bm.faces.new([a for a, _ in reversed(columns)])
    bm.faces.new([b for _, b in columns])
    bm.normal_update()
    return bm, bm.edges.get(columns[1])


def _edit(name, bm, generated, join=False):
    bm.faces.index_update()
    truth = {face.index for face in generated}
    assert all(edge.is_manifold and edge.is_contiguous for edge in bm.edges)
    obj = _object(name, bm)
    if join:
        other = _object(name + "_plain", _cube())
        other.location.x = 4
        obj.select_set(True)
        other.select_set(True)
        bpy.context.view_layer.objects.active = obj
        assert bpy.ops.object.join() == {"FINISHED"}
    _enter_face_selection(obj, set())
    edit = bmesh.from_edit_mesh(obj.data)
    assert truth == {face.index for face in edit.faces if face.material_index == 1}
    for face in edit.faces:
        face.material_index = 0
    bmesh.update_edit_mesh(obj.data)
    return obj, edit, truth


def _compare(errors, case, operation, expected, actual):
    extra, missed = actual - expected, expected - actual
    errors[operation + "_extra"] += len(extra)
    errors[operation + "_missed"] += len(missed)
    print(f"B0 {case} {operation} expected={len(expected)} extra={sorted(extra)} missed={sorted(missed)}", flush=True)


def _seed_component(bm, truth, seed):
    found = {seed}
    pending = [seed] if seed in truth else []
    while pending:
        for edge in bm.faces[pending.pop()].edges:
            for face in edge.link_faces:
                if face.index in truth and face.index not in found:
                    pending.append(face.index)
                    found.add(face.index)
    return found


def _selection(errors, obj, bm, truth, seeds):
    bm.faces.ensure_lookup_table()
    for seed in [None, *seeds]:
        bpy.ops.mesh.select_all(action="DESELECT")
        if seed is not None:
            bm.faces[seed].select_set(True)
        bmesh.update_edit_mesh(obj.data, destructive=False)
        assert {f.index for f in bm.faces if f.select} == (set() if seed is None else {seed})
        expected = truth if seed is None else _seed_component(bm, truth, seed)
        result = bpy.ops.hotspotuv.select_bevel_faces(grow=seed is not None)
        if (seed is None or seed in truth) and result != {"FINISHED"}:
            errors["select_cancelled" if seed is None else "grow_cancelled"] += 1
            print(f"B0 {obj.name} seed={seed} {result}", flush=True)
        actual = {face.index for face in bm.faces if face.select}
        _compare(errors, f"{obj.name} seed={seed}", "select" if seed is None else "grow", expected, actual)


def _single_and_repeated(errors):
    for mode in ("NONE", "NEW", "AFFECTED", "ALL"):
        _clean()
        bm = _cube()
        generated = _bevel(bm, [bm.edges[:][0]], mode)
        assert len(generated) == 1
        obj, edit, truth = _edit("one_edge_" + mode, bm, generated)
        _selection(errors, obj, edit, truth, [*truth, min(f.index for f in edit.faces if f.index not in truth)])

    for mode in ("NONE", "ALL"):
        _clean()
        bm = _cube()
        generated = set()
        for sign in (-1, 1):
            edge, = [e for e in bm.edges if all(v.co.x == sign and v.co.y == sign for v in e.verts)]
            generated.update(_bevel(bm, [edge], mode))
        assert len(generated) == 2
        obj, edit, truth = _edit("two_pass_" + mode, bm, generated)
        _selection(errors, obj, edit, truth, sorted(truth))


def _ordinary_neighbours(errors):
    for join in (False, True):
        _clean()
        bm = _cube()
        generated = _bevel(bm, bm.edges[:], "ALL")
        if not join:
            added = bmesh.ops.create_cube(bm, size=1.0)["verts"]
            bmesh.ops.translate(bm, vec=(4, 0, 0), verts=added)
        obj, edit, truth = _edit("join_ALL" if join else "appended_ALL", bm, generated, join)
        ordinary = {face.index for face in edit.faces if face.calc_center_median().x > 2}
        assert len(ordinary) == 6 and len(truth) == 20 and not truth & ordinary
        _selection(errors, obj, edit, truth, [min(truth), min(ordinary)])

    for mode in ("NONE", "NEW"):
        for segments, width in ((1, 0.08), (3, 0.02)):
            _clean()
            bm, edge = _panel(width)
            generated = _bevel(bm, [edge], mode, segments)
            assert len(generated) == segments and len(bm.faces) == 7 + segments
            obj, edit, truth = _edit(f"solid_{segments}_{width}_{mode}", bm, generated)
            _selection(errors, obj, edit, truth, sorted(truth))


def _bad_strength(errors):
    from cftuv.bevel_faces import FACE_STRENGTH_ATTRIBUTE
    from cftuv.bevel_faces_blender import plan_face_build

    for stale in (False, True):
        _clean()
        bm = _cube()
        generated = _bevel(bm, bm.edges[:], "ALL")
        obj, edit, truth = _edit("stale" if stale else "zero", bm, generated)
        nodes = {face.index for face in edit.faces if len(face.verts) == 3}
        strips = truth - nodes
        assert len(strips) == 12 and len(nodes) == 8 and nodes <= truth
        layer = edit.faces.layers.int[FACE_STRENGTH_ATTRIBUTE]
        for face in edit.faces:
            if not stale or face.index == min(nodes):
                face[layer] = 0
        _selection(errors, obj, edit, truth, [min(strips)])
        bpy.ops.mesh.select_all(action="DESELECT")
        for face in edit.faces:
            if face.index in truth:
                face.select_set(True)
        bmesh.update_edit_mesh(obj.data, destructive=False)
        split = plan_face_build(edit, obj, "BOTH").plan.split
        _compare(errors, obj.name, "strip", strips, split.strip)
        _compare(errors, obj.name, "junction", nodes, split.node)
        _compare(errors, obj.name, "unresolved", set(), split.unresolved)
        graph = split.topology
        assert len(graph.chains) == 12 and len(graph.junctions) == 8 and not graph.interrupted
        assert len(graph.contacts) == 24
        assert set(Counter(chain for chain, _, _ in graph.contacts).values()) == {2}
        assert set(Counter(node for _, node, _ in graph.contacts).values()) == {3}
        inward = plan_face_build(edit, obj, "INWARD").plan
        assert inward.split.topology == graph
        assert inward.cut_edges == {e for _, _, edges in graph.contacts for e in edges}
        assert not any(edge.seam for edge in edit.edges)
        expected = {e.index for e in edit.edges if any(f.index in strips for f in e.link_faces)}
        assert len(expected) == 48
        assert bpy.ops.hotspotuv.seam_bevel() == {"FINISHED"}
        _compare(errors, obj.name, "seam", expected, {e.index for e in edit.edges if e.seam})
        assert {f.index for f in edit.faces if f.select} == truth


def _main():
    import cftuv

    cftuv.register()
    errors = Counter()
    _single_and_repeated(errors)
    _ordinary_neighbours(errors)
    _bad_strength(errors)
    _clean()
    print("B0 totals", dict(errors), flush=True)
    assert not sum(errors.values()), errors
    print("BEVEL_RECOGNITION_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
