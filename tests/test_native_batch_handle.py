"""The batch of the fused tail as a native handle (BATCH_HANDLE_NATIVE_V1, `native/cftuv-python/src/batch_handle.rs`, `cftuv_native/lazy_batch.py`): every step of the
kernel's fixtures on the worker's path (deferred digests, the meshes captured) answers with the handle as it answers with the records built in the call - the batch, the
counters, the structure, the certificate - and the native readers read the handle's rows as they read the records: the checks, the view bytes and the pack are the same
bytes. The batch is the records' batch to every other reader (equality, hashing, the codec, pickling, `replace`), and an older wheel builds the records by rule.
"""

from __future__ import annotations

import copy
import dataclasses
import pickle
import sys
from decimal import Decimal
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT / "kernel" / "src", ROOT / "kernel" / "tests", ROOT / "tests"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

from test_native_straight_uv import _preparations, canon  # noqa: E402

needs_handle = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "BATCH_HANDLE_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без BatchHandle)"
)


@pytest.fixture
def approved():
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    assert op.status() == "available", op.status()
    assert op.tail_verdict() == ("available",), op.tail_verdict()
    yield
    op.refresh()


def _steps(monkeypatch, handle: bool) -> list:
    """`(prepared, step)` of every step of the fixtures on the worker's path (digests deferred, the meshes captured), the handle on or off by its schema."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import step_domain

    monkeypatch.setattr(cftuv_native, "BATCH_HANDLE_SCHEMA", 1 if handle else 0)
    found = []
    for prepare, laws, alpha in _preparations():
        with backend.use_backend("PYTHON", materialize_backend="NATIVE"):
            prepared = prepare()
        text = str(prepared.requested_alpha.value) if alpha is None else alpha
        with memo_disabled():
            for width, parametric in ((text, True), (str(Decimal(text) * Decimal("0.5")), False)):
                with backend.use_backend("PYTHON", materialize_backend="NATIVE"), cftuv_native.materialized_buffer_scope():
                    step = step_domain(
                        prepared, width, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"), near_planar_lift_law=laws[0],
                        decal_topology_law=laws[1], parametric=parametric, digests=False,
                    )
                    found.append((prepared, step, _readers(prepared, step.result.batch, step.result.vertex_normals)))
    monkeypatch.setattr(cftuv_native, "BATCH_HANDLE_SCHEMA", 1)
    return found


def _readers(prepared, batch, vertex_normals) -> tuple:
    """`(view bytes, checks)` of a batch through the shim (inside the capture scope of its step), before anything builds its records."""

    if batch is None:
        return None, None
    from cftuv.envelope_production_task import _summary_normal
    from cftuv_envelope.contracts.geometry_batch import GEOMETRY_BATCH_SCHEMA_V1
    from cftuv_envelope.contracts.metric import CUT_RIGHT_COPY_MARK
    from cftuv_envelope.ids import SemanticDigestValue
    from cftuv_envelope.materialize import domain
    from cftuv_envelope.materialize.lift import plane_normal_binary64

    # the normal of the product's result (`produce_domain`): the summary of the offset normals, or the plane's
    normal = _summary_normal(vertex_normals) or plane_normal_binary64(prepared.context.frame)
    try:
        view = cftuv_native.domain_view_bytes(batch, (normal.x, normal.y, normal.z), tuple(vertex_normals), None, 7)
    except cftuv_native.NativePortUnsupported as decline:
        view = str(decline)
    try:
        checks = cftuv_native.batch_checks(
            batch, GEOMETRY_BATCH_SCHEMA_V1, SemanticDigestValue, domain._source_normal(prepared), dict(vertex_normals) or None, CUT_RIGHT_COPY_MARK, True, True, True
        )
    except cftuv_native.NativePortUnsupported as decline:
        checks = str(decline)
    return view, checks


def _answer(step) -> list:
    r = step.result
    return canon((step.path, r.outcome, r.batch, r.detail, r.counters, r.diagnostics, r.vertex_normals, r.offset_normals_digest, r.interval, r.structure, r.parametric))


@needs_handle
def test_the_handle_answers_every_step_and_its_readers_as_the_records_do(approved, monkeypatch):
    from cftuv_envelope.materialize.audit import batch_shape_counters
    from cftuv_native import lazy_batch

    records = _steps(monkeypatch, handle=False)
    handles = _steps(monkeypatch, handle=True)
    assert len(handles) == len(records) >= 10
    unbuilt = views = 0
    for index, ((_p, with_records, read_records), (_q, with_handle, read_handle)) in enumerate(zip(records, handles)):
        batch = with_handle.result.batch
        if batch is None:
            assert with_records.result.batch is None, index
            continue
        assert lazy_batch.handle_of(with_records.result.batch) is None, index
        handle = lazy_batch.handle_of(batch)
        if handle is None:
            # not the fused tail (the planar polygons law assembles in the kernel): the records, as before
            assert read_handle == read_records and _answer(with_handle) == _answer(with_records), index
            continue
        unbuilt += not handle.built()
        # the readers: the same view bytes (the handle's rows and mesh, the records and the mesh) and the same checks
        assert read_handle == read_records, index
        views += isinstance(read_handle[0], bytes)
        # the counters of the batch's shape, counted on the rows while the records are not built, are the oracle's on the records
        built = handle.built()
        assert batch.shape_counters() == batch_shape_counters(with_records.result.batch) and handle.built() == built, index
        # the pack of the worker, each step with its own offset normals: the same bytes as the records' batch (the same objects, the same sharing - the keys of the
        # normals are the texts of the records' `VertexKey`s - the same frozenset order)
        packed = cftuv_native.graph_pack((batch, tuple(with_handle.result.vertex_normals)))
        assert packed == cftuv_native.graph_pack((with_records.result.batch, tuple(with_records.result.vertex_normals))), index
        assert handle.built()
        assert _answer(with_handle) == _answer(with_records), index
    # the checks, the views and the certificates the port computes never build the records
    assert views and unbuilt, (views, unbuilt)


@needs_handle
def test_the_batch_of_a_handle_is_the_records_batch_to_every_other_reader(approved, monkeypatch):
    from cftuv_envelope.codec import GeometryBatchCodecV1, canonical_json_bytes
    from cftuv_envelope.contracts.geometry_batch import GeometryBatchV1
    from cftuv_envelope.ids import SemanticDigestValue
    from cftuv_envelope.materialize.audit import batch_shape_counters
    from cftuv_native import lazy_batch

    # a batch nothing built yet (the certificate of a step off the native clip reads the records by the oracle)
    pairs = zip(_steps(monkeypatch, handle=False), _steps(monkeypatch, handle=True))
    (plain, lazy), = [(p[1].result.batch, q[1].result.batch) for p, q in pairs if lazy_batch.handle_of(q[1].result.batch) and not lazy_batch.handle_of(q[1].result.batch).built()][:1]
    assert type(plain) is GeometryBatchV1 and type(lazy) is not GeometryBatchV1 and isinstance(lazy, GeometryBatchV1)
    assert type(lazy).__name__ == type(lazy).__qualname__ == "GeometryBatchV1"
    handle = lazy_batch.handle_of(lazy)
    assert lazy.native_counts() == (len(plain.faces), len(plain.vertices))
    assert handle.sorted_keys() == sorted(item.vert_key.value for item in plain.vertices)
    views = handle.sorted_positions()
    assert [key for key, _ in views] == handle.sorted_keys()
    assert lazy.shape_counters() == batch_shape_counters(plain) and not handle.built()
    # the first read builds all six records once; the handle keeps them
    assert lazy.faces is handle.records()[1] and handle.records() is handle.records()
    assert lazy.station_facts is handle.records()[2] and handle.built()
    assert lazy == plain and plain == lazy and hash(lazy) == hash(plain) and repr(lazy) == repr(plain)
    assert canonical_json_bytes(lazy) == canonical_json_bytes(plain)
    assert GeometryBatchCodecV1.dumps(lazy) == GeometryBatchCodecV1.dumps(plain) and GeometryBatchCodecV1.canonical_record(lazy) == plain
    for twin in (*(pickle.loads(pickle.dumps(lazy, protocol=protocol)) for protocol in (0, 2, 5)), copy.copy(lazy), copy.deepcopy(lazy), lazy.plain(), lazy_batch.plain(lazy), lazy_batch.plain((lazy, 1))[0]):
        assert type(twin) is GeometryBatchV1 and twin == plain
    sealed = dataclasses.replace(lazy, semantic_digest=SemanticDigestValue("x" * 64))
    assert sealed == dataclasses.replace(plain, semantic_digest=SemanticDigestValue("x" * 64)) and lazy_batch.handle_of(sealed) is None
    assert lazy_batch.plain(plain) is plain and lazy_batch.handle_of(plain) is None
    assert lazy.vertex_views() is lazy.vertices


@needs_handle
def test_vertex_views_give_the_offset_normals_the_records_give(approved, monkeypatch):
    from cftuv_native import lazy_batch

    found = [(p, step) for p, step, _r in _steps(monkeypatch, handle=True) if lazy_batch.handle_of(step.result.batch) is not None and step.result.vertex_normals]
    assert found, "the fixtures have developable domains"
    for _prepared, step in found:
        batch = step.result.batch
        keys = [view.vert_key.value for view in batch.vertex_views()] if not lazy_batch.handle_of(batch).built() else sorted(item.vert_key.value for item in batch.vertices)
        assert keys == [key for key, _normal in step.result.vertex_normals]
        positions = {item.vert_key.value: item.position for item in batch.vertices}
        assert all(position is positions[key] for key, position in lazy_batch.handle_of(batch).sorted_positions())
        # the keys the handle gave out before the records were built are the texts the records hold (the pack shares them, as it shared the records' own)
        texts = {item.vert_key.value: item.vert_key.value for item in batch.vertices}
        assert all(key is texts[key] for key, _normal in step.result.vertex_normals)
        assert all(key is texts[key] for key in lazy_batch.sorted_keys(batch))


@needs_handle
def test_an_older_wheel_builds_the_records_by_rule(approved, monkeypatch):
    from cftuv_envelope.contracts.geometry_batch import GeometryBatchV1

    batches = [step.result.batch for _p, step, _r in _steps(monkeypatch, handle=False) if step.result.batch is not None]
    assert batches and all(type(batch) is GeometryBatchV1 for batch in batches)

