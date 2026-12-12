"""A native width write can prove its new layout without reading it back."""

from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest

from cftuv import envelope_production_mesh as mesh, envelope_resident as resident
from cftuv import envelope_resident_history as history, envelope_width_live as live
from cftuv import envelope_width_mesh_preview as preview
from test_resident_history import _Column, _reconcile, world  # noqa: F401
from test_resident_mesh_arrays import _answer


def _frame(base, empty=False):
    info = _answer()[1]
    info["verification"] = (0, 0.375)
    info["receipt"].update(revision=base.source_revision, warnings=())
    image = base.image
    if empty:
        info["receipt"].update(domains=(), revision="")
        info["edge_buffers"] = (b"", b"", b"", 0)
        answer = (None, info, b"", b"", b"", (b"", b"", b"", b""))
    else:
        # Same dimensions as the displayed triangle, different corner order.
        pairs, corners, flags, marked = image.edge_buffers
        info["edge_buffers"] = (pairs, np.roll(np.frombuffer(corners, np.int32), 1).tobytes(), flags, marked)
        topology = (image.face_starts.tobytes(), np.roll(image.face_vertices, 1).tobytes(),
                    image.face_domain.tobytes(), image.seams.tobytes())
        answer = (None, info, base.positions.tobytes(), base.uvs.tobytes(), image.face_owner.tobytes(), topology)
    candidate = resident.Complete(replace(base.seed, width=0.375, layout="new"), answer)
    return resident.Confirmation(candidate.display(base.key), candidate.arrays(), candidate)


@pytest.mark.parametrize("mode", ["ordinary", "empty", "hotspot", "wings"])
def test_commit_captures_written_topology_and_preserves_undo_and_external_checks(world, monkeypatch, mode):
    result = _frame(world.base, mode == "empty")
    data = world.decal.data
    previous = world.c.width_mesh_owner

    def write(source, results, *, arrays, width, **kw):
        assert arrays is result.arrays and kw["rollback"] is world.base
        data[mesh.DECAL_WIDTH_PROPERTY] = width
        if mode == "empty":
            data.vertices, data.edges = _Column(0, co=[]), _Column(0, vertices=[], use_seam=[])
            data.loops, data.polygons = _Column(0, vertex_index=[], edge_index=[]), _Column(0, loop_start=[])
            data.uv_layers.clear()
            data.attributes.clear()
        else:
            data.loops.values["vertex_index"] = arrays.buffers.face_vertices.tolist()
            data.loops.values["edge_index"] = np.frombuffer(arrays.buffers.edge_buffers[1], np.int32)
        if mode == "hotspot":
            data[mesh.HOTSPOT_MESH_PROPERTY] = "mapped"
            data.uv_layers[mesh.DECAL_UV_LAYER].data.values["uv"][0] = 0.5
        if mode == "wings":
            data[mesh.WINGS_MESH_PROPERTY] = "wings"
            data.edges.values["use_seam"] = [0, 1, 1]
            data.attributes[mesh.SEGMENT_ATTRIBUTE] = NS(data_type="INT", domain="FACE", data=_Column(1, value=[7]))
        return NS(object_name=world.decal.name, domains=(), skipped=arrays.skipped, warnings=(),
                  faces=arrays.face_count, vertices=arrays.vertex_count)

    target = live.target_of(world.settings, world.options, world.c.width_build)
    request = NS(payload=target, alpha=result.sample.alpha)
    job = NS(seed=world.base.seed, valid=lambda *_: None, seconds=0)
    with monkeypatch.context() as guard:
        guard.setattr(mesh, "rewrite_decal_mesh", write)
        guard.setattr(resident.Complete, "lines", lambda self: ())
        guard.setattr(preview, "_read_layout", lambda *_: pytest.fail("redundant mesh layout read"))
        live._apply(world.c, request, job, result)
    owner = world.c.width_mesh_owner
    assert owner.sample is world.c.width_displayed is result.sample
    assert owner.generation == previous.generation + 1 and owner.layout != previous.layout
    owner.verified_at = float("-inf")
    assert not preview._mesh_problem(world.c, result.sample, world.decal)
    step, _ = history._step(world.c.width_build, world.decal, target, request.alpha)
    assert step.native == history._expected(result.sample)
    assert (step.native != step.digest) == (mode in {"hotspot", "wings"})
    if mode != "empty":
        data.loops.values["vertex_index"].reverse()
        owner.verified_at = float("-inf")
        assert preview._mesh_problem(world.c, result.sample, world.decal) == preview.MESH_LAYOUT_CHANGED


def test_the_image_must_match_both_write_columns_even_when_dimensions_match(world):
    result = _frame(world.base)
    image = result.sample.image
    assert live._committed_image(result.arrays, result.sample) is image
    for other in (replace(image, face_starts=image.face_starts + 1), world.base.image):
        assert live._committed_image(result.arrays, replace(result.sample, image=other)) is None
    assert live._committed_image(NS(), result.sample) is None


def test_verified_undo_reacquires_ownership_without_recording_the_same_step_again(world, monkeypatch):
    monkeypatch.setattr(history, "remember_exact", lambda *_: pytest.fail("duplicate Undo proof"))
    _reconcile(world)
    assert world.c.width_mesh_owner.sample is world.c.width_displayed
    assert world.c.width_mesh_owner.own_writes == 0 and not world.writes
