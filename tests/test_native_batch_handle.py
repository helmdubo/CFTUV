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
    assert op.handle_verdict() == ("available",), op.handle_verdict()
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


def _unbuilt_pairs(monkeypatch, count: int) -> list:
    """`(plain result, lazy result)` of the first `count` steps whose batch is a handle nothing built yet (the certificate of a step off the native clip reads
    the records by the oracle), each with the records' twin of the same step."""

    from cftuv_native import lazy_batch

    pairs = zip(_steps(monkeypatch, handle=False), _steps(monkeypatch, handle=True))
    found = [(p[1].result, q[1].result) for p, q in pairs if lazy_batch.handle_of(q[1].result.batch) and not lazy_batch.handle_of(q[1].result.batch).built()]
    assert len(found) >= count, len(found)
    return found[:count]


@needs_handle
def test_the_batch_of_a_handle_is_the_records_batch_to_every_other_reader(approved, monkeypatch):
    from cftuv_envelope.codec import GeometryBatchCodecV1, canonical_json_bytes
    from cftuv_envelope.contracts.geometry_batch import GeometryBatchV1
    from cftuv_envelope.ids import SemanticDigestValue
    from cftuv_envelope.materialize.audit import batch_shape_counters
    from cftuv_native import lazy_batch

    (plain_result, lazy_result), = _unbuilt_pairs(monkeypatch, 1)
    plain, lazy = plain_result.batch, lazy_result.batch
    assert type(plain) is GeometryBatchV1 and type(lazy) is not GeometryBatchV1 and isinstance(lazy, GeometryBatchV1)
    assert type(lazy).__name__ == type(lazy).__qualname__ == "GeometryBatchV1" and lazy.__class__ is GeometryBatchV1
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
    assert lazy.plain() is lazy.plain() and type(lazy.plain()) is GeometryBatchV1
    for twin in (*(pickle.loads(pickle.dumps(lazy, protocol=protocol)) for protocol in range(6)), copy.copy(lazy), copy.deepcopy(lazy), lazy.plain()):
        assert type(twin) is GeometryBatchV1 and twin == plain
    # a copy `replace` makes (the sealed batch of the cold path) and a constructor call are plain batches
    sealed = dataclasses.replace(lazy, semantic_digest=SemanticDigestValue("x" * 64))
    assert type(sealed) is GeometryBatchV1 and sealed == dataclasses.replace(plain, semantic_digest=SemanticDigestValue("x" * 64)) and lazy_batch.handle_of(sealed) is None
    made = type(lazy)(**{item.name: getattr(lazy, item.name) for item in dataclasses.fields(GeometryBatchV1)})
    assert type(made) is GeometryBatchV1 and made == plain
    if hasattr(copy, "replace"):
        assert type(copy.replace(lazy)) is GeometryBatchV1
    assert lazy.vertex_views() is lazy.vertices


@needs_handle
def test_the_tail_answers_the_readers_facts_with_the_handle_as_the_handle_answers_them(approved, monkeypatch):
    """TAIL_READERS_NATIVE_V1: the counts, the shape counters, the sorted keys (the same text objects) and the mesh come out of the tail's crossing with the handle and
    are what the handle answers when asked; every step answers the same with them (the batch, the counters, the structure, the certificate, the view and the checks) as
    without them (`TAIL_READERS_SCHEMA` 0: each reader asks the handle, as an older wheel)."""

    from cftuv_native import lazy_batch

    if getattr(cftuv_native, "TAIL_READERS_SCHEMA", 0) != 1:
        pytest.skip("the wheel predates TAIL_READERS_NATIVE_V1")
    monkeypatch.setattr(cftuv_native, "TAIL_READERS_SCHEMA", 0)
    asked = _steps(monkeypatch, handle=True)
    monkeypatch.setattr(cftuv_native, "TAIL_READERS_SCHEMA", 1)
    answered = _steps(monkeypatch, handle=True)
    assert len(asked) == len(answered) >= 10
    seen = 0
    for index, ((_p, without, read_without), (_q, with_facts, read_with)) in enumerate(zip(asked, answered)):
        assert lazy_batch.facts_of(without.result.batch) is None, index
        batch = with_facts.result.batch
        handle = lazy_batch.handle_of(batch)
        facts = lazy_batch.facts_of(batch)
        assert (facts is None) == (handle is None), index
        if facts is not None:
            faces, vertices, shape, keys, mesh = facts
            assert (faces, vertices) == tuple(handle.counts()) and shape == handle.shape_counts() and mesh is handle.mesh(), index
            assert type(keys) is tuple and len(keys) == len(handle.sorted_keys()) and all(a is b for a, b in zip(keys, handle.sorted_keys())), index
            assert batch.native_counts() == (faces, vertices) and lazy_batch.sorted_keys(batch) is keys, index
            seen += 1
        assert read_with == read_without and _answer(with_facts) == _answer(without), index
    assert seen


@needs_handle
def test_pickle_replace_and_the_pack_of_a_handle_are_the_plain_batchs_bytes(approved, monkeypatch):
    """The bytes of the plain batch of the same step wherever the batch of native rows is written: pickle of every protocol (the batch alone, with its normals,
    met twice), the pack with the batch at the top, nested in tuples, in a frozenset and met twice, and pickle and pack of the sealed copy."""

    from cftuv_envelope.ids import SemanticDigestValue

    for plain_result, lazy_result in _unbuilt_pairs(monkeypatch, 2):
        plain, lazy = plain_result.batch, lazy_result.batch
        normals_plain, normals_lazy = tuple(plain_result.vertex_normals), tuple(lazy_result.vertex_normals)
        graphs = (
            (lambda batch, normals: (batch, normals)),
            (lambda batch, normals: ((batch, normals), 1)),
            (lambda batch, normals: (((batch,), normals), (batch, 2))),
            (lambda batch, normals: (frozenset((batch,)), normals)),
            (lambda batch, normals: batch),
        )
        for graph in graphs:
            assert cftuv_native.graph_pack(graph(lazy, normals_lazy)) == cftuv_native.graph_pack(graph(plain, normals_plain))
            for protocol in range(6):
                assert pickle.dumps(graph(lazy, normals_lazy), protocol=protocol) == pickle.dumps(graph(plain, normals_plain), protocol=protocol), protocol
        sealed = dataclasses.replace(lazy, semantic_digest=SemanticDigestValue("x" * 64))
        sealed_plain = dataclasses.replace(plain, semantic_digest=SemanticDigestValue("x" * 64))
        assert pickle.dumps(sealed, protocol=5) == pickle.dumps(sealed_plain, protocol=5)
        assert cftuv_native.graph_pack(((sealed, 1), 2)) == cftuv_native.graph_pack(((sealed_plain, 1), 2))


@needs_handle
def test_a_kernel_whose_handle_functions_moved_gets_the_records_by_rule(approved, monkeypatch):
    """An older kernel (its writer refuses the batch of native rows) or a moved function the handle replaces: the handle verdict is stale naming the function,
    the fused tail stays available and answers plain batches (counted in `HANDLE_DECLINES`), the same answers, and the writer writes them."""

    from cftuv_envelope.codec import GeometryBatchCodecV1
    from cftuv_envelope.contracts.geometry_batch import GeometryBatchV1
    from cftuv_native import materialize_hot_op as op

    records = _steps(monkeypatch, handle=False)
    file, name, digest = op.HANDLE_FUNCTIONS[0]
    monkeypatch.setattr(op, "HANDLE_FUNCTIONS", ((file, name, "0" * len(digest)),) + op.HANDLE_FUNCTIONS[1:])
    monkeypatch.setattr(op, "HANDLE_DECLINES", {})
    op.refresh()
    assert op.handle_verdict() == ("stale", (f"{file}:{name}",)) and op.tail_verdict() == ("available",)
    moved = _steps(monkeypatch, handle=True)
    batches = [step.result.batch for _p, step, _r in moved if step.result.batch is not None]
    assert batches and all(type(batch) is GeometryBatchV1 for batch in batches)
    assert op.HANDLE_DECLINES and set(op.HANDLE_DECLINES) == {f"stale({file}:{name})"}
    for (_p, with_records, read_records), (_q, with_moved, read_moved) in zip(records, moved):
        assert read_moved == read_records and _answer(with_moved) == _answer(with_records)
    assert all(GeometryBatchCodecV1.dumps(batch) for batch in batches)


#: Source edits of a copy of the kernel and the handle verdict they must give (the tail verdict stays available): an older writer (no plain form), the order the
#: sorted keys replay, a reader of the vertex views that reads another attribute, the oracle of the shape counters.
_EDITS = (
    ("codec.py", "        if _PLAIN_FORMS.get(type(record)) is cls.root_type:\n            record = record.plain()\n", "", "codec.py:ContractCodecV1.canonical_record"),
    ("codec.py", "def register_plain_form(", "def _register_plain_form(", "codec.py:register_plain_form"),
    ("materialize/parametric.py", "    return sorted(batch.vertices, key=lambda item: item.vert_key.value)\n", "    return sorted(batch.vertices, key=lambda item: item.vert_key.value, reverse=True)\n",
     "materialize/parametric.py:_sorted_vertices"),
    ("materialize/lift_surface.py", "for item in sorted(vertices, key=lambda entry: entry.vert_key.value)", "for item in sorted(vertices, key=lambda entry: (entry.semantic_location_id.value, entry.vert_key.value))",
     "materialize/lift_surface.py:BoundSurfaceLiftV1.offset_normals"),
    ("materialize/audit.py", "def batch_shape_counters(", "def batch_shape_counters(  ", "materialize/audit.py:batch_shape_counters"),
)


@needs_handle
def test_a_source_edit_of_a_handle_function_flips_the_handle_verdict(tmp_path):
    """The verdict reads the kernel's source: each edit of `_EDITS`, made in a copy of the kernel imported by a fresh interpreter, makes the handle verdict stale
    naming the function and only it; the unedited copy is available."""

    import json
    import os
    import shutil
    import subprocess

    package = tmp_path / "cftuv_envelope"
    shutil.copytree(ROOT / "kernel" / "src" / "cftuv_envelope", package, ignore=shutil.ignore_patterns("__pycache__"))
    probe = "import json, cftuv_envelope; from cftuv_native import materialize_hot_op as op; print(json.dumps([cftuv_envelope.__file__, op.handle_verdict(), op.tail_verdict()]))"
    environment = dict(os.environ, PYTHONPATH=os.pathsep.join([str(tmp_path), *(path for path in sys.path if path)]), PYTHONDONTWRITEBYTECODE="1")
    environment.pop("PYTHONSAFEPATH", None)

    def verdicts():
        done = subprocess.run([sys.executable, "-B", "-c", probe], env=environment, capture_output=True, text=True, cwd=str(tmp_path), timeout=600)
        assert done.returncode == 0, done.stderr[-2000:]
        found, handle, tail = json.loads(done.stdout.strip().splitlines()[-1])
        assert Path(found).resolve().is_relative_to(package.resolve()), found
        return handle, tail

    assert verdicts() == (["available"], ["available"])
    for file, old, new, named in _EDITS:
        path = package / file
        text = path.read_text(encoding="utf-8")
        assert text.count(old) == 1, (file, old)
        path.write_text(text.replace(old, new), encoding="utf-8", newline="\n")
        try:
            assert verdicts() == (["stale", [named]], ["available"]), named
        finally:
            path.write_text(text, encoding="utf-8", newline="\n")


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

