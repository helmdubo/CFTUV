"""A failed COMMIT restores the confirmed display, even over a different drag layout."""

import sys
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from cftuv import envelope_production_mesh as writer, envelope_width_live as live, envelope_width_mesh_preview as preview
from cftuv.bevel_wings import SEGMENT_ATTRIBUTE, WingsRecordV3, wings_to_json
from cftuv.envelope_alpha_preview import PreviewUnavailable
from cftuv.envelope_debug_session import EnvelopeDebugSessionController
from cftuv.envelope_playback_seed import FrameSeed
from cftuv.envelope_resident import Complete, Confirmation
from test_resident_mesh_arrays import _answer


class _ID(dict):
    name = "decal"

    def as_pointer(self):
        return id(self)

    session_uid = property(as_pointer)


class _Column(list):
    def foreach_get(self, name, array):
        array[:] = self


@pytest.fixture
def scene(monkeypatch):
    source = NS(name="row")
    mesh = _ID({writer.DECAL_WIDTH_PROPERTY: 0.5, writer.HOTSPOT_MESH_PROPERTY: "original"})
    mesh.materials = [object()]
    mesh.vertices, mesh.loops, mesh.polygons = ["drag"], [], []
    mesh.uv_layers, mesh.attributes = {}, {}
    mesh.clear_geometry = mesh.vertices.clear
    decal = _ID({writer.DECAL_REVISION_PROPERTY: "R", writer.DECAL_SOURCE_PROPERTY: source.name})
    decal.parent, decal.data = source, mesh
    monkeypatch.setattr(writer, "_find_decal", lambda *_: (decal, []))
    seed = FrameSeed(NS(revision="R", weld=writer.WELD_LAW), None, "layout", 0.25, 0.02, 1)
    frame = Complete(seed, _answer())
    display = frame.display(())
    remembered = []

    def remember(data):
        remembered.append(tuple(data.vertices))
        data[writer.HOTSPOT_MESH_PROPERTY] = "saved marks"

    def rebuild(data, positions, uvs, image, *, remember, mapped):
        assert not mapped
        assert positions is display.positions and uvs is display.uvs and image is display.image
        assert data is mesh and data[writer.HOTSPOT_MESH_PROPERTY] == "saved marks"
        writer._clear_mesh_in_place(data, remember=remember)
        data.vertices.extend(map(tuple, positions))
        data.loops, data.polygons = _Column(image.face_vertices), _Column(image.face_starts)
        data.edges = range(len(image.edge_buffers[2]))

    monkeypatch.setattr(writer, "_remember_hotspot", remember)
    monkeypatch.setattr(writer, "rebuild_mesh_from_image", rebuild)
    return NS(source=source, decal=decal, mesh=mesh, base=display, arrays=frame.arrays(), remembered=remembered)


@pytest.mark.parametrize("fault", ["fill", "named", "width"])
def test_commit_restores_the_previous_frame_without_retrying_the_failed_writer(scene, monkeypatch, fault):
    material = scene.mesh.materials[0]
    attempts = []

    def fill(mesh, arrays):
        assert not mesh.vertices
        attempts.append(arrays)
        mesh.vertices.append("partial")
        if fault == "named":
            raise writer.ProductionWriteError("BAD_FRAME", "injected")
        if fault == "fill":
            raise RuntimeError("injected")
        return 1

    def fail_width(mesh, width):
        mesh[writer.DECAL_WIDTH_PROPERTY] = width
        raise RuntimeError("injected")

    monkeypatch.setattr(writer, "_fill_mesh", fill)
    monkeypatch.setattr(writer, "_record_width", fail_width)
    with pytest.raises(writer.ProductionWriteError, match="injected") as error:
        writer.rewrite_decal_mesh(scene.source, (), width=0.75, arrays=scene.arrays, rollback=scene.base)
    assert error.value.restored
    assert error.value.outcome == ("BAD_FRAME" if fault == "named" else "DECAL_MESH_WRITE_FAILED")
    assert attempts == [scene.arrays] and scene.remembered == [("drag",)]
    assert scene.decal.data is scene.mesh and scene.mesh.vertices == list(map(tuple, scene.base.positions))
    assert scene.mesh.materials == [material] and scene.mesh[writer.HOTSPOT_MESH_PROPERTY] == "original"
    assert scene.mesh[writer.DECAL_WIDTH_PROPERTY] == scene.base.alpha
    assert scene.decal[writer.DECAL_REVISION_PROPERTY] == scene.base.source_revision


def test_live_apply_reclaims_the_restored_display_after_a_drag(scene, monkeypatch):
    controller = EnvelopeDebugSessionController()
    controller.width_engine = scene.base.seed.engine
    preview.note_button_display(controller, scene.base)
    controller.width_displayed = replace(scene.base, alpha=0.5, layout_digest="drag")
    controller.width_mesh_owner = NS(sample=controller.width_displayed)
    controller.width_mesh_preview = object()
    monkeypatch.setitem(sys.modules, "bpy", NS(data=NS(objects={scene.source.name: scene.source})))
    monkeypatch.setattr(writer, "find_decal_object", lambda _: scene.decal)

    def fail(mesh, arrays):
        assert not mesh.vertices
        raise RuntimeError("injected")

    monkeypatch.setattr(writer, "_fill_mesh", fail)
    payload = NS(grade=live.REFRESH_COMMIT, source_name=scene.source.name, offset=0.02, material_name="mat")
    job = NS(seed=scene.base.seed, valid=lambda *_: None)
    result = Confirmation(replace(scene.base, alpha=0.75), scene.arrays, object())
    with pytest.raises(PreviewUnavailable, match="DECAL_MESH_WRITE_FAILED"):
        live._apply(controller, NS(payload=payload, alpha=0.75), job, result)
    assert controller.width_mesh_owner.sample is controller.width_displayed is controller.width_engine.committed is scene.base
    assert controller.width_mesh_preview is None
    scene.mesh.uv_layers[writer.DECAL_UV_LAYER] = NS(data=scene.base.uvs)
    assert not preview._mesh_problem(controller, scene.base, scene.decal)


def test_both_failures_are_named_and_no_restore_is_claimed(scene, monkeypatch):
    def fail_write(*_):
        raise RuntimeError("write fault")

    def fail_restore(*_, **kwargs):
        raise RuntimeError("restore fault")

    monkeypatch.setattr(writer, "_fill_mesh", fail_write)
    monkeypatch.setattr(writer, "rebuild_mesh_from_image", fail_restore)
    with pytest.raises(writer.ProductionWriteError, match="write fault.*restore fault") as error:
        writer.rewrite_decal_mesh(scene.source, (), width=0.75, arrays=scene.arrays, rollback=scene.base)
    assert not error.value.restored and error.value.outcome == "DECAL_MESH_ROLLBACK_FAILED"


def test_refused_commit_keeps_revision_and_skips_and_accepts_an_empty_frame_without_uv(scene):
    info = _answer()[1]
    info["receipt"].update(revision="", domains=(), warnings=())
    info["edge_buffers"] = b"", b"", b"", 0
    answer = None, info, b"", b"", b"", (b"", b"", b"", b"")
    blank = Complete(scene.base.seed, answer)
    arrays = blank.arrays()
    receipt = writer.rewrite_decal_mesh(scene.source, (), width=0.25, arrays=arrays, rollback=scene.base)
    assert receipt.skipped == arrays.skipped == info["receipt"]["skipped"]
    assert receipt.offset_counters == arrays.offset_counters and receipt.seam_counters == arrays.seam_counters
    assert receipt.source_revision == scene.decal[writer.DECAL_REVISION_PROPERTY] == "R"
    assert receipt.vertices == receipt.faces == receipt.loops == 0
    display = blank.display(())
    writer.write_preview_geometry(scene.mesh, display.positions, display.uvs, display.image.face_owner)
    scene.mesh.vertices.append("foreign")
    with pytest.raises(writer.ProductionWriteError, match=writer.OUTCOME_PREVIEW_NO_UV_LAYER):
        writer.write_preview_geometry(scene.mesh, display.positions, display.uvs, display.image.face_owner)


@pytest.mark.parametrize("invalid", ["missing", "type", "domain", "size", "no wings"])
def test_history_rejects_missing_or_malformed_bevel_segments(scene, invalid):
    from test_resident_history import _triangle

    _triangle(scene.mesh)
    if invalid != "no wings":
        scene.mesh[writer.WINGS_MESH_PROPERTY] = wings_to_json(WingsRecordV3(0))
    if invalid != "missing":
        scene.mesh.attributes[SEGMENT_ATTRIBUTE] = NS(
            domain="POINT" if invalid == "domain" else "FACE",
            data_type="FLOAT" if invalid == "type" else "INT",
            data=_Column([0, 1] if invalid == "size" else [0]),
        )
    reason = "FRAME_SEGMENTS_MISSING" if invalid == "missing" else "FRAME_SEGMENT_SHAPE_MISMATCH"
    with pytest.raises(writer.ProductionWriteError, match=reason):
        writer.capture_history_mesh(scene.decal, preview.MeshImageV1)
