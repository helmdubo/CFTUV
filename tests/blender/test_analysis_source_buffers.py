"""Background parity against the live BMesh before and after Edit Mode synchronization.

cargo build --manifest-path native/Cargo.toml -p cftuv-analysis --locked --example source_revision
blender -b --factory-startup scene.blend --python-exit-code 1 -P tests/blender/test_analysis_source_buffers.py -- --rust <source_revision.exe> --object building --object cover.008
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from cftuv.analysis_source_buffers import read_source_buffers
from cftuv.analysis_surface import source_revision_from_bmesh
from cftuv.surface_ir import AnalysisSchemaError, SourceRevision


def _rust_revisions(executable, mesh, scopes):
    # Test transport only. Send the exact binary32 bits, including signed zero.
    packet = {
        "source_name": mesh.source_name,
        "position_bits": mesh.positions.view(np.uint32).tolist(),
        "edge_vertices": mesh.edge_vertices.tolist(),
        "edge_seams": mesh.edge_seams.view(np.uint8).tolist(),
        "loop_vertices": mesh.loop_vertices.tolist(),
        "face_starts": mesh.face_starts.tolist(),
        "face_sizes": mesh.face_sizes.tolist(),
        "scopes": scopes,
    }
    run = subprocess.run(
        [str(executable)], input=json.dumps(packet).encode("ascii"),
        capture_output=True, timeout=120,
    )
    if run.returncode:
        raise RuntimeError(run.stderr.decode("utf-8", "replace"))
    return tuple(SourceRevision(**item) for item in json.loads(run.stdout))


def _scopes(bm):
    count = len(bm.faces)
    return (
        None, (), tuple(reversed(range(count))),
        (count - 1, 0, -1, count - 1, count + 2),
        tuple(range(1, count, 2)),
        tuple(face.index for face in bm.faces if face.select),
    )


def _check_rows(bm, mesh):
    def rows(seq):
        items = sorted(seq, key=lambda item: item.index)
        assert all(item.index == i for i, item in enumerate(items)), "NON_DENSE_BMESH_INDICES"
        return items

    xyz = np.array([tuple(v.co) for v in rows(bm.verts)], dtype=np.float32).ravel()
    np.testing.assert_array_equal(xyz.view(np.uint32), mesh.positions.view(np.uint32))
    edges = rows(bm.edges)
    expected = [sorted(v.index for v in edge.verts) for edge in edges]
    assert np.sort(mesh.edge_vertices.reshape(-1, 2), axis=1).tolist() == expected
    assert mesh.edge_seams.tolist() == [edge.seam for edge in edges]
    faces = rows(bm.faces)
    assert len(mesh.face_starts) == len(mesh.face_sizes) == len(faces)
    for i, face in enumerate(faces):
        start, size = int(mesh.face_starts[i]), int(mesh.face_sizes[i])
        cycle = mesh.loop_vertices[start:start + size].tolist()
        assert cycle == [loop.vert.index for loop in face.loops], (i, cycle)


def _compare(executable, obj, stage):
    import bmesh

    edit = obj.mode == "EDIT"
    bm = bmesh.from_edit_mesh(obj.data) if edit else bmesh.new()
    try:
        if not edit:
            bm.from_mesh(obj.data)
        for seq in (bm.verts, bm.edges, bm.faces):
            seq.ensure_lookup_table()
        scopes = _scopes(bm)
        before = tuple(source_revision_from_bmesh(bm, obj, scope) for scope in scopes)
        captured = read_source_buffers(obj)
        if edit:
            bm = bmesh.from_edit_mesh(obj.data)
            after = tuple(source_revision_from_bmesh(bm, obj, scope) for scope in scopes)
            assert before == after, (stage, obj.name, "EDIT_SYNC_CHANGED_REVISION", before, after)
        _check_rows(bm, captured)
        actual = _rust_revisions(executable, captured, scopes)
        assert actual == before, (stage, obj.name, actual, before)
        print(json.dumps({
            "object": obj.name, "mode": obj.mode, "stage": stage, "scopes": len(scopes),
            "vertices": len(bm.verts), "edges": len(bm.edges), "faces": len(bm.faces),
            "seams": int(captured.edge_seams.sum()), "digest": actual[0].digest,
        }), flush=True)
        return actual[0]
    finally:
        if not edit:
            bm.free()


def _exercise(executable, obj, fixture):
    import bmesh
    import bpy

    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    initial = _compare(executable, obj, "baseline")
    bpy.ops.object.mode_set(mode="EDIT")
    try:
        assert obj.mode == "EDIT"
        current = _compare(executable, obj, "baseline")
        if fixture:
            assert current == initial
        bm = bmesh.from_edit_mesh(obj.data)
        bm.edges.ensure_lookup_table()
        bm.edges[0].seam = not bm.edges[0].seam
        seam = _compare(executable, obj, "pending_seam")
        assert seam != current
        bm = bmesh.from_edit_mesh(obj.data)
        bm.verts.ensure_lookup_table()
        bm.verts[0].co.x += 0.125
        moved = _compare(executable, obj, "pending_position")
        assert moved != seam
        if fixture:
            bm = bmesh.from_edit_mesh(obj.data)
            bm.faces.sort(key=lambda face: -face.index)
            bm.faces.index_update()
            reordered = _compare(executable, obj, "reordered_faces")
            assert reordered != moved
    finally:
        bpy.ops.object.mode_set(mode="OBJECT")
    result = _compare(executable, obj, "flushed")
    if fixture:
        assert result == reordered


def _edit_state(obj):
    import bmesh

    bm = bmesh.from_edit_mesh(obj.data)
    return {
        "indices": [[item.index for item in rows] for rows in (bm.verts, bm.edges, bm.faces)],
        "digest": source_revision_from_bmesh(bm, obj).digest,
    }


def _dirty_indices(fixture, stage):
    import bmesh
    import bpy

    obj = bpy.data.objects.new(f"Parity.{stage}", fixture.copy())
    bpy.context.scene.collection.objects.link(obj)
    bpy.context.view_layer.update()
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    bpy.ops.object.mode_set(mode="EDIT")
    try:
        bm = bmesh.from_edit_mesh(obj.data)
        if stage == "swapped_faces":
            first, second = bm.faces
            first.index, second.index = second.index, first.index
        else:
            if stage == "delete_add":
                bm.verts.remove(next(iter(bm.verts)))
            bm.verts.new((3, 4, 5))
        before = _edit_state(obj)
        try:
            read_source_buffers(obj)
        except AnalysisSchemaError as exc:
            assert exc.reason == "SOURCE_BUFFERS_EDIT_INDEX_MISMATCH", exc
            refusal = str(exc)
        else:
            raise AssertionError((stage, "accepted inconsistent edit indices", before))
        assert before == _edit_state(obj), "refusal changed the edit mesh"

        # Force synchronization on the disposable copy to expose the original hazard.
        synced = obj.update_from_editmode()
        assert synced
        after = _edit_state(obj)
        print(json.dumps({
            "stage": stage, "refusal": refusal, "before_sync": before, "after_sync": after,
        }), flush=True)
        assert before["indices"] != after["indices"]
        assert before["digest"] != after["digest"]
    finally:
        bpy.ops.object.mode_set(mode="OBJECT")


def main():
    import bpy

    if not bpy.app.background:
        raise RuntimeError("Run the source parity test in background Blender")
    parser = argparse.ArgumentParser()
    parser.add_argument("--rust", type=Path, required=True)
    parser.add_argument("--object", action="append", default=[])
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    fixture = bpy.data.meshes.new("SourceRevisionFixture")
    fixture.from_pydata(
        [(-0.1, 0, 0), (1, 0, 0), (0, 1, 0), (2, 0, 0.25), (2, 1, 0), (1, 1.5, 0), (8, 9, 7)],
        [], [(2, 0, 1), (1, 3, 4, 5, 2)],
    )
    fixture.edges[1].use_seam = True
    for stage in ("new_vertex", "delete_add", "swapped_faces"):
        _dirty_indices(fixture, stage)
    for name in [None, *args.object]:
        mesh = fixture if name is None else bpy.data.objects[name].data.copy()
        obj = bpy.data.objects.new(f"Parity.{name or 'fixture'}", mesh)
        bpy.context.scene.collection.objects.link(obj)
        bpy.context.view_layer.update()
        _exercise(args.rust.resolve(strict=True), obj, name is None)
    print("SOURCE_REVISION_BLENDER_PARITY_OK", flush=True)


if __name__ == "__main__":
    main()
