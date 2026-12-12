"""Compare resident corner, edge, UV and face arrays with Blender's own edge generation."""

from dataclasses import replace
from pathlib import Path
import sys

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "tests"), str(Path(__file__).parent)]

from test_envelope_debug_bridge import REPO_ROOT  # noqa: E402

assert REPO_ROOT == ROOT

from test_envelope_mesh_numpy_paths import _fingerprint, _same, mesh_module as writer  # noqa: E402
from cftuv.envelope_debug_session import EnvelopeDebugSessionController  # noqa: E402
from cftuv.envelope_production_export import run_production  # noqa: E402
from cftuv.envelope_width_preview_model import mesh_image_of  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402


def _never_read_edges(*_args):
    raise AssertionError("a resident write read Blender's edges back to place seams")


def _compare(arrays):
    reference = bpy.data.meshes.new("reference")
    candidate = bpy.data.meshes.new("candidate")
    expected = writer._fill_mesh(reference, replace(arrays, buffers=None))
    fingerprint = _fingerprint(reference)
    original = writer._mark_seams
    writer._mark_seams = _never_read_edges
    try:
        assert writer._fill_mesh(candidate, arrays) == expected
        _same(fingerprint, _fingerprint(candidate), "cold")
        assert not candidate.validate()
        image = mesh_image_of(arrays)
        assert image.edge_buffers is arrays.buffers.edge_buffers
        xyz, uv, _, owners = arrays.buffers.write_arrays
        for _ in range(2):
            marked = writer.rebuild_mesh_from_image(candidate, xyz.reshape(-1, 3), uv.reshape(-1, 2), image)
            assert marked == expected
            _same(fingerprint, _fingerprint(candidate), "layout change")
        changed = owners + np.int32(7)
        writer.write_preview_geometry(candidate, xyz, uv, changed)
        writer.write_preview_geometry(reference, xyz, uv, changed)
        _same(_fingerprint(reference), _fingerprint(candidate), "owner change")
        assert writer.mesh_content_digest(candidate) == writer.mesh_content_digest(reference)
        print("RESIDENT_EDGES_MATCH", bpy.app.version_string, arrays.face_count, len(candidate.edges), marked)
    finally:
        writer._mark_seams = original
        bpy.data.meshes.remove(reference)
        bpy.data.meshes.remove(candidate)


def _main():
    for count in (3, 249, 250):
        result = run_production(
            EnvelopeDebugSessionController(), quad_row_bundle(count), frozenset(range(3 * count + 1)), 0.25,
            source_object_key="synthetic", source_data_key="row", density=None, kernel_backend="NATIVE",
            domain_pool=None, prepare_playback=True, resident=True, decal_offset=0.02,
        )
        resident = result.resident
        try:
            arrays = resident.arrays()
            assert arrays.face_count == 4 * count and arrays.seam_count
            _compare(arrays)
            if count == 3:
                answer = resident.seed.native.commit_v1(1, 0.375).poll_v1(True)
                _compare(writer.resident_mesh_arrays(answer, resident.seed.offset, resident.seed.engine.weld))
        finally:
            resident.seed.engine.release()
    print("RESIDENT_MESH_EDGES_BLENDER_SMOKE_OK")


if __name__ == "__main__":
    _main()
