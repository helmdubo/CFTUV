"""Cold and COMMIT publish the mesh they already assembled, including named failures."""

from types import SimpleNamespace

import numpy as np
import pytest

from cftuv import envelope_production_mesh as mesh
from test_envelope_width_playback import scene as playback_scene  # noqa: F401


def _answer():
    def pack(values, dtype=np.int32):
        return np.asarray(values, dtype=dtype).tobytes()

    xyz = (0., -0., 0., 1. / 3., 0., 0., 0., 1., 0.)
    uv = (0., 0., 0.5, 0., 0., 1.)
    data = dict(index=pack((0, 1, 2)), vertex_counts=(3,), domain_keys=((2, "d2"),), domain_tokens=("token",),
                domain_loop_counts=(3,), domain_partners=((),), domain_wall_splits=((),))
    columns = SimpleNamespace(exact_v1=lambda: (pack(xyz, np.float64), pack(uv, np.float64)), domains_v1=data.copy)
    receipt = dict(columns=columns, domains=(2,), skipped=((5, "d5", "SOURCE_T_VERTEX", "named"),),
                   warnings=((2, True, 4),), revision="R", topology_law="QUAD_STRIPS_V1",
                   weld=(0, 0, 0, (), 0, 0., (), 0, 0, 0, 0, 0., (), (), 0, (), (), 0),
                   reports=((0, 0), (0., 0), 0), folds=0, placed=0, unplaced=0)
    topology = pack((0,)), pack((0, 1, 2)), pack((2,)), pack((0, 1))
    edges = pack((0, 2, 0, 1, 1, 2)), pack((1, 2, 0)), bytes((0, 1, 0)), 1
    return None, {"receipt": receipt, "edge_buffers": edges}, pack(xyz, np.float32), pack(uv, np.float32), pack((11,)), topology


def test_full_frame_reuses_write_buffers_and_reads_exact_columns_only_on_demand(monkeypatch):
    answer = _answer()
    columns = answer[1]["receipt"]["columns"]

    def forbidden():
        pytest.fail("writing a frame requested diagnostic data")

    with monkeypatch.context() as guard:
        guard.setattr(columns, "exact_v1", forbidden)
        guard.setattr(columns, "domains_v1", forbidden)
        arrays = mesh.resident_mesh_arrays(answer, 0.02, mesh.WELD_LAW)
        assert (arrays.vertex_count, arrays.face_count, arrays.loop_count, arrays.seam_count) == (3, 1, 3, 1)
        assert arrays.corner_counts() == (0, 1, 0)
        assert arrays.skipped == ((5, "d5", "SOURCE_T_VERTEX", "named"),)
        assert [row[1] for row in arrays.warnings] == [mesh.OUTCOME_SOURCE_NORMAL_UNKNOWN, mesh.OUTCOME_FLIPPED_VS_SOURCE]
        for array, data in zip(arrays.buffers.write_arrays, (answer[2], answer[3], answer[5][2], answer[4])):
            assert not array.flags.writeable and array.base is data
    assert arrays.domain_keys == ((2, "d2"),)
    assert arrays.domain_vertex_index == ((0, 1, 2),)
    assert arrays.domain_loop_counts == (3,) and arrays.domain_tokens == ("token",)
    assert arrays.domain_partners == arrays.domain_wall_splits == ((),)
    assert arrays.positions[1][0] == 1. / 3. and np.signbit(arrays.positions[0][1])
    assert arrays.faces == ((0, 1, 2),)
    assert arrays.face_owner == (11,) and arrays.face_domain == (2,)
    assert arrays.seam_edges == ((0, 1),)


def test_a_lean_or_incomplete_frame_cannot_replace_the_committed_mesh():
    frame, info, positions, uv, owners, topology = _answer()
    for summary, layout, claims, failure in (
        ({}, topology, owners, mesh.OUTCOME_LEAN_ARRAYS),
        (info, None, owners, mesh.OUTCOME_LEAN_ARRAYS),
        (dict(info, edge_buffers=None), topology, owners, "FRAME_EDGES_MISSING"),
        (dict(info, edge_buffers=(b"", b"", b"", 0)), topology, owners, "FRAME_EDGE_SHAPE_MISMATCH"),
        (info, topology, b"", "FRAME_BUFFER_SHAPE_MISMATCH"),
    ):
        with pytest.raises(mesh.ProductionWriteError, match=failure):
            mesh.resident_mesh_arrays((frame, summary, positions, uv, claims, layout), 0.02, mesh.WELD_LAW)


def test_resident_commit_matches_the_independent_python_assembly_after_release(playback_scene, monkeypatch):  # noqa: F811
    from cftuv import envelope_engine_session
    from cftuv.envelope_production_result import ProductionDomainResultV1
    from test_native_commit_result import _native_inputs
    from test_native_mesh_buffers import _fields

    native, _, controller = playback_scene
    if not hasattr(native, "commit_v1"):
        pytest.skip("requires resident COMMIT")
    _, _, oracle, _ = _native_inputs(0, 0.0, "0.25")
    monkeypatch.setenv("CFTUV_MESH_ASSEMBLY_BACKEND", "PYTHON")
    expected = mesh.build_mesh_arrays((oracle,), 0.0, digest=False)

    def forbidden(*args, **kwargs):
        pytest.fail("a full frame asked Python to rebuild domain records or assemble the mesh again")

    monkeypatch.setattr(ProductionDomainResultV1, "__init__", forbidden)
    monkeypatch.setattr(mesh, "build_mesh_arrays", forbidden)
    monkeypatch.setattr(mesh, "native_answer", forbidden)
    _, preview = native.advance_v1(0.26, False, (1, False, 0, True), False)
    prior = preview.poll_v1(True)
    assert "receipt" not in prior[1]
    answer = prior[0].commit_v1(2, 0.25).poll_v1(True)
    arrays = mesh.resident_mesh_arrays(answer, 0.0, expected.weld_law)
    envelope_engine_session.release_engine(controller)
    assert _fields(arrays) == _fields(expected)
    assert arrays.assembly == "playback"
    assert arrays.buffers.write_arrays[0].tobytes() == np.asarray(expected.positions, np.float32).tobytes()
    assert arrays.buffers.write_arrays[1].tobytes() == np.asarray(expected.uvs, np.float32).tobytes()


def test_cold_mesh_and_reports_are_identical_across_pools_and_match_the_python_oracle(monkeypatch):
    from cftuv import envelope_tick_domain
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController
    from cftuv.envelope_production_export import run_production
    from envelope_fixture_bundles import quad_row_bundle
    from test_native_mesh_buffers import _fields

    if not hasattr(getattr(envelope_tick_domain._module(), "PlaybackV1", None), "cold_v1"):
        pytest.skip("requires resident cold assembly")
    bundle = quad_row_bundle(3, lifted_corner=1.0)
    monkeypatch.setenv("CFTUV_MESH_ASSEMBLY_BACKEND", "PYTHON")

    def cold(resident):
        return run_production(
            EnvelopeDebugSessionController(), bundle, frozenset(range(10)), 0.25,
            source_object_key="synthetic", source_data_key="row", density=None, kernel_backend="NATIVE" if resident else "PYTHON",
            domain_pool=None, prepare_playback=resident, resident=resident, decal_offset=0.02,
        )

    reference = mesh.build_mesh_arrays(cold(False).results, 0.02, digest=False)
    assert reference.seam_count and len(reference.domains) == 3
    answers = []
    for threads in (1, 12):
        monkeypatch.setenv("CFTUV_TICK_THREADS", str(threads))
        candidate = cold(True).resident
        try:
            assert candidate.seed.engine.threads == threads
            arrays = candidate.arrays()
            assert _fields(arrays) == _fields(reference)
            pairs, corners, flags, marked = arrays.buffers.edge_buffers
            assert len(corners) == 4 * arrays.loop_count
            assert len(pairs) == 8 * len(flags)
            assert marked == sum(flags) == reference.seam_count
            answers.append((candidate.answer[2:], arrays.buffers.edge_buffers))
        finally:
            candidate.seed.engine.release()
    assert answers[0] == answers[1]
