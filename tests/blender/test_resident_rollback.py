"""Blender background smoke for in-place COMMIT failure and a complete refusal."""

import sys
from pathlib import Path
from unittest.mock import patch

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(Path(__file__).parent), str(ROOT / "tests")]

from test_envelope_debug_bridge import REPO_ROOT  # noqa: E402

assert REPO_ROOT == ROOT

import test_bevel_both_hotspot as bevel  # noqa: E402
from test_envelope_mesh_numpy_paths import _fingerprint, _same, mesh_module as writer  # noqa: E402
import cftuv  # noqa: E402
from cftuv import envelope_resident_history as history  # noqa: E402
from cftuv.bevel_wings import SEGMENT_ATTRIBUTE  # noqa: E402
from cftuv.envelope_debug_session import EnvelopeDebugSessionController  # noqa: E402
from cftuv.envelope_production_export import run_production  # noqa: E402
from cftuv.envelope_width_playback import complete_display  # noqa: E402
from cftuv.envelope_width_preview_model import MeshImageV1  # noqa: E402
from cftuv.hotspot_mapping import HotspotMappingV1, mapping_to_json  # noqa: E402
from cftuv.hotspot_markup import HotspotMarkV1  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402


def _state(decal):
    mesh = decal.data
    identities = tuple((item.as_pointer(), item.session_uid) for item in (decal, mesh, *mesh.materials))
    return identities, dict(decal.items()), dict(mesh.items()), _fingerprint(mesh)


def _fail_write(source, arrays, committed, when, *, width=0.375):
    decal = writer.find_decal_object(source)
    fill = writer._fill_mesh

    def fail(mesh, pending):
        assert not len(mesh.vertices) and not len(mesh.polygons)
        if when == "partial":
            mesh.vertices.add(2)
        elif when in ("filled", "wings"):
            fill(mesh, pending)
            if when == "wings":
                del mesh[writer.WINGS_MESH_PROPERTY]
                mesh.attributes[SEGMENT_ATTRIBUTE].data[0].value = 99
        raise RuntimeError("injected after clear")

    with patch.object(writer, "_fill_mesh", side_effect=fail) as attempt:
        try:
            writer.rewrite_decal_mesh(source, (), width=width, arrays=arrays, rollback=committed)
        except writer.ProductionWriteError as exc:
            assert exc.restored and exc.outcome == "DECAL_MESH_WRITE_FAILED", exc
            assert "injected after clear" in str(exc)
        else:
            raise AssertionError("COMMIT succeeded after a write fault")
        assert attempt.call_count == 1
    assert writer.find_decal_object(source) == decal


def _both(hotspot):
    if hotspot:
        bevel._markup()
    bevel._hotspot(hotspot)
    source, selected = bevel._source("cube")
    mesh, _, _ = bevel._press(source, selected)
    controller = bevel.T._controller()
    assert controller.width_engine.bevel_copy is not None
    base = controller.width_engine.committed
    answer = base.seed.native.commit_v1(1, 0.125).poll_v1(True)
    pending = writer.resident_mesh_arrays(answer, base.seed.offset, base.seed.engine.weld, revision=base.source_revision)
    decal = writer.find_decal_object(source)
    before = _state(decal)
    step = writer.capture_history_mesh(decal, MeshImageV1)
    assert history._expected(step) == controller.width_build.analysis_bundle.history.steps[-1].digest
    assert step.wings == mesh[writer.WINGS_MESH_PROPERTY] and len(set(step.segments)) > 1
    assert step.image.edge_buffers[3] > 0 and (step.marks is not None) == hotspot
    for rollback in (step, base):
        for fault in ("partial", "wings"):
            _fail_write(source, pending, rollback, fault, width=0.125)
            after = _state(decal)
            assert after[:3] == before[:3]
            _same(before[3], after[3], "Both")
    print("BOTH_ROLLBACK_PRODUCTION_OK", hotspot, len(mesh.polygons), len(set(step.segments)), step.image.edge_buffers[3])
    controller.clear()


def _exercise(source, resident):
    base = resident.display(())
    answer = resident.seed.native.commit_v1(1, 0.375).poll_v1(True)
    pending = writer.resident_mesh_arrays(answer, resident.seed.offset, resident.seed.engine.weld)
    mark = HotspotMarkV1(0, "trim", "trim", 0, 0, 1024, 64, "+y")
    mapping = mapping_to_json(HotspotMappingV1("Sheet", mark, 1024, 512))
    writer.write_decal_object(source, (), arrays=resident.arrays(), width=base.alpha, hotspot=mapping)
    decal = writer.find_decal_object(source)
    mesh = decal.data
    before = _state(decal)
    assert len(mesh.materials) and any(edge.use_seam for edge in mesh.edges)
    assert before[3]["uv:UVMap"] != base.uvs.tobytes()
    for when in ("cleared", "partial", "filled"):
        if when == "partial":
            xyz, uv, _, owners = pending.buffers.write_arrays
            writer.write_preview_geometry(mesh, xyz, uv, owners)
            writer.record_decal_width(mesh, 0.375)
            assert _fingerprint(mesh) != before[3]
        _fail_write(source, pending, base, when)
        after = _state(decal)
        assert after[:3] == before[:3], when
        _same(before[3], after[3], when)
    step = writer.capture_history_mesh(decal, MeshImageV1)
    assert step.uvs.tobytes() == before[3]["uv:UVMap"] and step.marks is not None
    _fail_write(source, pending, step, "filled")
    assert _state(decal) == before

    info = dict(answer[1], edge_buffers=(b"", b"", b"", 0))
    info["receipt"] = dict(info["receipt"], revision="", domains=(), skipped=((2, "d2", "REFUSED", ""),))
    empty = (None, info, b"", b"", b"", (b"", b"", b"", b""))
    arrays = writer.resident_mesh_arrays(empty, resident.seed.offset, resident.seed.engine.weld, revision=base.source_revision)
    receipt = writer.rewrite_decal_mesh(source, (), arrays=arrays, width=base.alpha, rollback=base)
    assert not receipt.faces and receipt.skipped == arrays.skipped
    assert receipt.source_revision == decal[writer.DECAL_REVISION_PROPERTY] == base.source_revision
    assert not len(mesh.polygons) and not len(mesh.uv_layers)
    blank = complete_display(resident.seed, empty, ())
    state = _state(decal)
    writer.write_preview_geometry(mesh, blank.positions.reshape(-1), blank.uvs.reshape(-1), blank.image.face_owner)
    _fail_write(source, pending, blank, "partial")
    assert _state(decal) == state
    _fail_write(source, pending, writer.capture_history_mesh(decal, MeshImageV1), "filled")
    assert _state(decal) == state
    receipt = writer.rewrite_decal_mesh(source, (), arrays=pending, width=0.375, rollback=blank)
    assert receipt.faces == pending.face_count and mesh[writer.DECAL_WIDTH_PROPERTY] == 0.375
    assert _state(decal)[0] == before[0]


def _main():
    source = bpy.data.objects.new("Source", bpy.data.meshes.new("Source"))
    bpy.context.scene.collection.objects.link(source)
    resident = run_production(
        EnvelopeDebugSessionController(), quad_row_bundle(3), frozenset(range(10)), 0.25,
        source_object_key="synthetic", source_data_key="row", density=None, kernel_backend="NATIVE",
        domain_pool=None, prepare_playback=True, resident=True, decal_offset=0.02,
    ).resident
    try:
        _exercise(source, resident)
    finally:
        resident.seed.engine.release()
    cftuv.register()
    try:
        _both(False)
        _both(True)
    finally:
        cftuv.unregister()
    print("RESIDENT_ROLLBACK_BLENDER_SMOKE_OK", bpy.app.version_string)


if __name__ == "__main__":
    _main()
