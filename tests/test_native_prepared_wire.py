"""PREPARED_DOMAIN_WIRE_V1: the prepared domain as a wire Rust reads with no Python object, and the proof that the wire is the whole preparation.

The proof builds the preparation twice: live (A), and from the wire only (B: `rebuild_at_edge` - regions and partitions from `REGIONS`, the topology owner
and supports by a replay of `COVERAGE_PROGRAM` in Rust, the budget recorded after PREPARE). Production of A and B must be the same decal by the semantic
comparator (`tools/semantic_decal_equivalence.py`). The corpus run of the same proof is `tools/native_prepared_wire_corpus.py`; the container's own
refusals (a missing, duplicated, unknown or corrupt section under a good table) are the `cftuv-prepared` crate tests.
"""

from __future__ import annotations

import struct
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = (
    ("building_002_weighted_normals_v1", "decal_request.json"),
    ("binding_noise_canonical_v1/building_patch114", "decal_request_density4.json"),
)
WIDTHS = ("0.25", "0.3")


def _wire_module():
    pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "PREPARED_WIRE_SCHEMA", 0) != 7:
        pytest.skip("requires the native prepared wire (PREPARED_WIRE_SCHEMA 7)")
    return native


def _prepared(name, request_name, backend="NATIVE"):
    from cftuv.envelope_production_task import prepare_for_production, prepare_for_production_recorded
    from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1

    fixture = ROOT / "kernel/fixtures" / name
    snapshot = AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = DecalRequestCodecV1.loads((fixture / request_name).read_bytes())
    if backend == "PYTHON":
        return prepare_for_production(snapshot, request, backend="PYTHON")
    return prepare_for_production_recorded(snapshot, request)[0]


def _produce(prepared, width):
    from cftuv.envelope_production_task import produce_domain

    return produce_domain(0, prepared.compilation.plan_key.patch_domain_id.value, prepared, width, backend="NATIVE")


def _rows(native, wire):
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    return native.prepared_wire_decode_v1(wire).rows(Fraction, SqrtSumV1)


def _refusal(native, data) -> str:
    try:
        native.prepared_wire_decode_v1(data)
    except ValueError as refusal:
        return str(refusal).split(":", 1)[0]
    return "DECODED"


@pytest.mark.parametrize("name,request_name", FIXTURES)
def test_the_preparation_rebuilt_from_the_wire_produces_the_same_decal(name, request_name):
    native = _wire_module()
    from cftuv.envelope_native_preparation import NativeProductionPreparationV1
    from cftuv.envelope_prepared_wire import prepared_rows, rebuild_at_edge, wire_of
    from cftuv.envelope_production_view import build_domain_view
    from tools import semantic_decal_equivalence as semantic

    live = _prepared(name, request_name)
    assert isinstance(live, NativeProductionPreparationV1)
    assert _produce(live, "0.25").outcome == "MATERIALIZED"  # the worker writes the wire after the first production
    wire = wire_of(live)
    assert wire == wire_of(live)  # deterministic
    assert _rows(native, wire) == prepared_rows(live)  # every value on the wire reads back equal, int and Fraction included
    full = wire_of(live, recovery=True)
    assert _rows(native, full) == prepared_rows(live, recovery=True)

    rebuilt = rebuild_at_edge(full)

    assert rebuilt is not live and rebuilt.native_owner is not live.native_owner
    assert all(region.skeleton is None and region.bridge is None for region in rebuilt.regions)  # the skeleton is not on the wire
    assert prepared_rows(rebuilt, recovery=True) == _rows(native, full)  # the rebuilt preparation is the wire's
    for width in WIDTHS:
        first, second = _produce(live, width), _produce(rebuilt, width)
        assert first.outcome == second.outcome == "MATERIALIZED", (first.detail, second.detail)
        report = semantic.compare_press_records(
            semantic.press_record([first], None, build_domain_view), semantic.press_record([second], None, build_domain_view),
        )
        assert report.verdict in ("EQUAL", "EQUIVALENT"), [item.line() for item in report.findings]


def test_a_partial_or_corrupt_wire_is_a_named_refusal():
    native = _wire_module()
    from cftuv.envelope_prepared_wire import WireRefused, prepared_rows, rebuild_at_edge, wire_of

    live = _prepared(*FIXTURES[0])
    wire = wire_of(live, recovery=True)
    expected = _rows(native, wire)
    assert {_refusal(native, wire[:end]) for end in range(len(wire))} == {"PREPARED_WIRE_TRUNCATED"}
    for at in range(0, len(wire), 5):
        flipped = bytearray(wire)
        flipped[at] ^= 0x41
        name = _refusal(native, bytes(flipped))
        if name == "DECODED":  # a flip inside an LZ4 block may decode to the same bytes, never to other values
            assert _rows(native, bytes(flipped)) == expected, at
        else:
            assert name.startswith("PREPARED_WIRE_"), (at, name)
    version = bytearray(wire)
    struct.pack_into("<H", version, 8, 2)
    assert _refusal(native, bytes(version)) == "PREPARED_WIRE_VERSION_UNSUPPORTED"
    assert _refusal(native, b"NOTAWIRE" + wire[8:]) == "PREPARED_WIRE_BAD_MAGIC"
    assert _refusal(native, wire + b"\0") == "PREPARED_WIRE_TRAILING_BYTES"

    product = wire_of(live)  # the product wire carries no recipe: the proof refuses it by name, the parent keeps the pickle for that
    assert _rows(native, product)[:6] == prepared_rows(live)[:6]
    with pytest.raises(WireRefused, match="PREPARED_WIRE_RECOVERY_MISSING"):
        rebuild_at_edge(product)

    decoded, replayed, refusals, _decode_ns, _replay_ns = native.prepared_wire_decode_all_v1([product, product[:-3], wire], True)
    assert (decoded, replayed) == (2, 2)
    assert [(index, text.split(":", 1)[0]) for index, text in refusals] == [(1, "PREPARED_WIRE_TRUNCATED")]


def test_the_worker_writes_the_wire_of_a_native_preparation_and_names_why_not_otherwise():
    native = _wire_module()
    from cftuv import envelope_domain_pool as pool_module
    from cftuv import envelope_worker_store as store
    from cftuv.envelope_domain_pool import DomainTaskResultV1
    from cftuv.envelope_lazy_preparation import LazyPreparationV1
    from cftuv.envelope_prepared_wire import WIRE_OUTCOMES, WIRE_WRITTEN, WireRefused, cold_preparation_fields, prepared_rows, wire_of

    live = _prepared(*FIXTURES[0])
    reply = DomainTaskResultV1(0, prepared=live, production=_produce(live, "0.25"))
    store.STORE.clear()
    try:
        packed = pool_module._packed_cold_reply(SimpleNamespace(cold=object()), reply)
    finally:
        store.STORE.clear()
    assert packed.prepared is None and packed.prepared_blob and packed.prepared_wire
    assert packed.prepared_wire_outcome == WIRE_WRITTEN
    assert _rows(native, packed.prepared_wire) == prepared_rows(live)
    handle = LazyPreparationV1(packed.prepared_blob, packed.prepared_key, packed.prepared_facts, packed.prepared_wire)
    assert handle.wire is packed.prepared_wire  # the parent keeps the bytes; nothing decodes them on the way

    reference = _prepared(*FIXTURES[0], backend="PYTHON")
    before = WIRE_OUTCOMES.get("PREPARED_WIRE_NOT_NATIVE", 0)
    fields = cold_preparation_fields(reference)
    assert fields["prepared_wire"] is None and fields["prepared_wire_outcome"] == "PREPARED_WIRE_NOT_NATIVE"
    assert WIRE_OUTCOMES["PREPARED_WIRE_NOT_NATIVE"] == before + 1
    with pytest.raises(WireRefused, match="PREPARED_WIRE_NOT_NATIVE"):
        wire_of(reference)


_WIRE_DIGEST = """
import hashlib, sys
from pathlib import Path
from cftuv.envelope_prepared_wire import wire_of
from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1
fixture = Path(sys.argv[1])
snapshot = AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
request = DecalRequestCodecV1.loads((fixture / sys.argv[2]).read_bytes())
prepared = prepare_for_production_recorded(snapshot, request)[0]
produce_domain(0, prepared.compilation.plan_key.patch_domain_id.value, prepared, "0.25", backend="NATIVE")
print("WIRE", hashlib.sha256(wire_of(prepared, recovery=True)).hexdigest())
"""


@pytest.mark.parametrize("name,request_name", FIXTURES)
def test_the_wire_is_the_same_bytes_under_any_hash_seed(name, request_name):
    """The snapshot's collections are sets: the facts the coverage program is compiled from are sorted at their producers, so the wire of the same
    preparation is the same bytes in processes with different `PYTHONHASHSEED` (two workers, or a worker and the parent)."""

    _wire_module()
    import os
    import subprocess
    import sys

    digests = {}
    for seed in ("1", "2"):
        path = os.pathsep.join(item for item in (str(ROOT / "kernel" / "src"), str(ROOT), os.environ.get("PYTHONPATH", "")) if item)
        done = subprocess.run(
            [sys.executable, "-c", _WIRE_DIGEST, str(ROOT / "kernel/fixtures" / name), request_name],
            env={**os.environ, "PYTHONHASHSEED": seed, "PYTHONPATH": path}, capture_output=True, text=True, timeout=600, check=False,
        )
        assert done.returncode == 0, done.stderr[-2000:]
        digests[seed] = [line for line in done.stdout.splitlines() if line.startswith("WIRE ")][-1]
    assert digests["1"] == digests["2"], digests


class PanicException(BaseException):
    """What pyo3 raises for a Rust panic: a `BaseException`, which `except Exception` lets through."""


def test_an_encoder_panic_is_named_in_the_reply_and_counted_by_the_parent(monkeypatch):
    """Rule 4 across the pipe: the worker names why it wrote no wire (`prepared_wire_outcome`), the answer is still the decal (the pickle path),
    and the parent's press profile counts the outcome by name. The pool runs in this process: each task is answered through the worker's
    reply frame (`serve_task`, where `cold_preparation_fields` is called outside the frame's `try`) and read back like the pipe reader does."""

    pytest.importorskip("cftuv_envelope")
    import io

    from cftuv import envelope_domain_pool as pool_module
    from cftuv import envelope_prepared_wire as wire_module
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController
    from cftuv.envelope_production_export import run_production
    from envelope_fixture_bundles import quad_row_bundle

    def panicking(prepared, *, recovery=False):
        raise PanicException("the encoder panicked")

    class _InProcessPool:
        requested = 2

        def run(self, tasks):
            frames = {task.task_id: pool_module.serve_task(task) for task in tasks}
            return pool_module.DomainPoolRunV1({key: pool_module.read_frame(io.BytesIO(frame)) for key, frame in frames.items()}, self.requested)

    monkeypatch.setattr(wire_module, "wire_of", panicking)
    monkeypatch.setattr(pool_module, "get_domain_pool", lambda workers, external_python="": _InProcessPool())
    rows = 4
    run = run_production(
        EnvelopeDebugSessionController(), quad_row_bundle(rows), frozenset(range(rows)), 0.25,
        source_object_key="object", source_data_key="mesh", density=None, workers=2,
    )

    assert len(run.results) == rows and all(item.is_materialized for item in run.results)
    assert run.counter(wire_module.WIRE_OUTCOME_COUNTER_PREFIX + "PREPARED_WIRE_ENCODE_REFUSED") == rows
    assert run.counter(wire_module.WIRE_OUTCOME_COUNTER_PREFIX + wire_module.WIRE_WRITTEN) is None
