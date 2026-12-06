"""PREPARE reads each pure input once per transaction, and the recovery of a preparation is the codec's bytes.

GEOMETRY_PAYLOAD_SETTLED_V1: the geometry payload (and the certificates inside it) is validated once per transaction memory.
PARTITION_RECOVERY_NATIVE_V1: the recovery records are `dumps` of the snapshot and the request, written by the wheel's encoder or by the oracle.
"""

from __future__ import annotations

import dataclasses
from pathlib import Path
from types import SimpleNamespace

import pytest

import cftuv_envelope as kernel
from cftuv_envelope import domain_preparation
from cftuv_envelope.codec import ContractCodecError, canonical_json_bytes
from cftuv_envelope.reference import compile as compiler
from cftuv_envelope.reference import validation
from cftuv_envelope.reference.metric import _DensityExactMemo

_PATCH10 = Path(__file__).parents[1] / "fixtures" / "building_patch10_density4_v1"


def _inputs():
    snapshot = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt((_PATCH10 / "analysis_snapshot.json").read_bytes()).record
    request = kernel.DecalRequestCodecV1.loads((_PATCH10 / "decal_request.json").read_bytes())
    return snapshot, request


def _counted(monkeypatch, module, name):
    calls = []
    real = getattr(module, name)

    def run(*args, **kwargs):
        calls.append((args, kwargs))
        return real(*args, **kwargs)

    monkeypatch.setattr(module, name, run)
    return calls


def test_the_payload_is_settled_by_the_memory_and_asked_directly_without_it(monkeypatch):
    answers = []

    def validate(snapshot, domain, *, density_bounded, density_exact_memo, certificates=None):
        answers.append((snapshot, domain, density_bounded))
        assert (certificates is None) == (density_exact_memo is None)  # under the memory the certificates are the settled ones
        return ("frame", len(answers)), ()

    monkeypatch.setattr(compiler, "validate_reference_geometry_payload", validate)
    snapshot, domain = object(), object()
    memo = _DensityExactMemo()
    first = compiler.settled_geometry_payload(snapshot, domain, density_bounded=True, density_exact_memo=memo)
    assert compiler.settled_geometry_payload(snapshot, domain, density_bounded=True, density_exact_memo=memo) is first
    assert len(answers) == 1
    compiler.settled_geometry_payload(snapshot, domain, density_bounded=False, density_exact_memo=memo)  # another authority: asked again
    compiler.settled_geometry_payload(object(), domain, density_bounded=True, density_exact_memo=memo)  # another snapshot: asked again
    assert len(answers) == 3
    compiler.settled_geometry_payload(snapshot, domain, density_bounded=True)
    compiler.settled_geometry_payload(snapshot, domain, density_bounded=True)
    assert len(answers) == 5  # no memory: the validator itself, every time


def test_a_refused_payload_is_not_kept(monkeypatch):
    calls = []

    def validate(*args, **kwargs):
        calls.append(1)
        raise ValueError("refused")

    monkeypatch.setattr(compiler, "validate_reference_geometry_payload", validate)
    memo, snapshot, domain = _DensityExactMemo(), object(), object()
    for _ in range(2):
        with pytest.raises(ValueError, match="refused"):
            compiler.settled_geometry_payload(snapshot, domain, density_bounded=True, density_exact_memo=memo)
    assert len(calls) == 2


def _domain(snapshot):
    return next(item.patch_domain_id for item in snapshot.patch_domains if any(
        getattr(metric, "patch_domain_id", None) == item.patch_domain_id for metric in snapshot.surface_metric_descriptors))


@pytest.mark.parametrize("plan_first", [False, True])
def test_the_certificates_are_settled_once_and_the_payload_and_the_plan_read_that_answer(monkeypatch, plan_first):
    """One pass for any answer: a refusal diagnostic is kept like an empty answer, and both readers get the compile module's name at the call."""

    snapshot, _ = _inputs()
    domain = _domain(snapshot)
    refusal = (validation.ReferenceEvaluationDiagnosticV1(
        outcome=validation.ReferenceOutcome.REFERENCE_PLANAR_METRIC_CERTIFICATE_MISMATCH,
        severity=validation.ReferenceDiagnosticSeverity.UNSUPPORTED, message="the seam answered"),)
    calls = []
    monkeypatch.setattr(compiler, "validate_reference_geometry_certificates", lambda *args, **kwargs: calls.append(args) or refusal)
    memo = _DensityExactMemo()
    readers = [
        lambda: compiler.settled_geometry_certificates(snapshot, domain, density_bounded=True, density_exact_memo=memo),
        lambda: compiler.settled_geometry_payload(snapshot, domain, density_bounded=True, density_exact_memo=memo)[1],
    ]
    for read in (readers[::-1] if plan_first else readers) * 2:
        assert read() is refusal
    assert len(calls) == 1
    # without the memory: the payload asks the validation module's certificates (the real ones: a frame), the plan the compile module's
    frame, found = compiler.settled_geometry_payload(snapshot, domain, density_bounded=True)
    assert frame is not None and found == ()
    assert compiler.settled_geometry_certificates(snapshot, domain, density_bounded=True) is refusal and len(calls) == 2


def test_a_raised_certificate_refusal_is_not_kept(monkeypatch):
    calls = []

    def refuse(*args, **kwargs):
        calls.append(1)
        raise ValueError("refused")

    monkeypatch.setattr(compiler, "validate_reference_geometry_certificates", refuse)
    memo, snapshot, domain = _DensityExactMemo(), object(), object()
    for _ in range(2):
        with pytest.raises(ValueError, match="refused"):
            compiler.settled_geometry_certificates(snapshot, domain, density_bounded=True, density_exact_memo=memo)
    assert len(calls) == 2


def test_one_density_preparation_validates_its_geometry_once(monkeypatch):
    from cftuv_envelope.wavefront import prepare_conveyor

    snapshot, request = _inputs()
    payloads = _counted(monkeypatch, compiler, "validate_reference_geometry_payload")
    certificates = _counted(monkeypatch, validation, "validate_reference_geometry_certificates")
    plan_certificates = _counted(monkeypatch, compiler, "validate_reference_geometry_certificates")
    prepared = prepare_conveyor(snapshot, request)
    assert prepared.outcome.value == "EXACT", prepared.detail
    domains = {args[1] for args, _ in payloads}
    assert len(payloads) == len(domains) == 1
    assert len(plan_certificates) == 1 and not certificates  # one pass, under the compile module's name


def test_a_certificate_refusal_at_the_compile_seam_refuses_the_preparation(monkeypatch):
    """The seam `compile.validate_reference_geometry_certificates` is the one the transaction reads (Fable review of PREPARE-4, H2)."""

    from cftuv_envelope.wavefront import prepare_conveyor

    snapshot, request = _inputs()
    refusal = (validation.ReferenceEvaluationDiagnosticV1(
        outcome=validation.ReferenceOutcome.REFERENCE_PLANAR_METRIC_CERTIFICATE_MISMATCH,
        severity=validation.ReferenceDiagnosticSeverity.UNSUPPORTED, message="the seam answered"),)
    calls = []
    monkeypatch.setattr(compiler, "validate_reference_geometry_certificates", lambda *args, **kwargs: calls.append(1) or refusal)
    prepared = prepare_conveyor(snapshot, request)
    assert prepared.outcome.value != "EXACT" and len(calls) == 1


class _Refusal(Exception):
    pass


def test_the_recovery_bytes_are_the_codec_bytes_or_the_oracle_names_why(monkeypatch):
    snapshot, request = _inputs()
    monkeypatch.setattr(domain_preparation, "RECOVERY_ENCODINGS", {})

    def declined(value):
        raise _Refusal("NOT_WALKED")

    def broken(value):
        raise KeyError("a defect of the caller, not a refusal of the port")

    for codec, record in ((kernel.AnalysisSnapshotCodecV1, snapshot), (kernel.DecalRequestCodecV1, request)):
        canonical = codec.canonical_record(record)
        wanted = codec.dumps(record)
        assert canonical_json_bytes(canonical) == wanted
        assert domain_preparation.recovery_bytes(SimpleNamespace(NATIVE_REFUSALS=(_Refusal,)), canonical) == wanted
        with pytest.raises(ContractCodecError):  # bytes are not a record: the oracle's refusal, as `dumps` would raise it
            domain_preparation.recovery_bytes(object(), wanted)
        assert domain_preparation.recovery_bytes(SimpleNamespace(NATIVE_REFUSALS=(_Refusal,), canonical_json_bytes=declined), canonical) == wanted
        with pytest.raises(KeyError):
            domain_preparation.recovery_bytes(SimpleNamespace(NATIVE_REFUSALS=(_Refusal,), canonical_json_bytes=broken), canonical)
    assert domain_preparation.RECOVERY_ENCODINGS == {"WHEEL_HAS_NO_CANONICAL_ENCODER": 4, "_Refusal: NOT_WALKED": 2}
    with pytest.raises(ContractCodecError):
        kernel.AnalysisSnapshotCodecV1.canonical_record(request)


def test_the_writer_writes_a_registered_plain_form_by_its_plain_record_and_refuses_any_other(monkeypatch):
    """BATCH_HANDLE_NATIVE_V1: a record of a subclass REGISTERED as a plain form of the record class (`codec.register_plain_form`) is written as its `plain()`;
    a subclass that only offers `plain()`, a form registered for another record class and a `plain()` that is not the record class are refused by name."""

    from cftuv_envelope import codec

    _, request = _inputs()
    root = type(request)
    monkeypatch.setattr(codec, "_PLAIN_FORMS", {})

    def made(kind):
        found = object.__new__(kind)
        for item in dataclasses.fields(root):
            object.__setattr__(found, item.name, getattr(request, item.name))
        return found

    class Lazy(root):
        def plain(self):
            return request

    class Unregistered(root):
        def plain(self):
            return request

    class Wrong(root):
        def plain(self):
            return self

    class Other(root):
        pass

    codec.register_plain_form(Lazy, root)
    codec.register_plain_form(Wrong, root)
    assert kernel.DecalRequestCodecV1.canonical_record(made(Lazy)) == kernel.DecalRequestCodecV1.canonical_record(request)
    assert kernel.DecalRequestCodecV1.dumps(made(Lazy)) == kernel.DecalRequestCodecV1.dumps(request)
    for kind in (Unregistered, Wrong, Other):
        with pytest.raises(ContractCodecError, match=f"expects DecalRequestV1, got {kind.__name__}"):
            kernel.DecalRequestCodecV1.dumps(made(kind))
    with pytest.raises(ContractCodecError, match="expects AnalysisSnapshotV1, got Lazy"):
        kernel.AnalysisSnapshotCodecV1.dumps(made(Lazy))
    for subclass, base in ((Other, root), (root, root), (Lazy, type(_inputs()[0])), (object(), root)):
        with pytest.raises(ContractCodecError, match="PLAIN_FORM_REFUSED"):
            codec.register_plain_form(subclass, base)
    assert codec._PLAIN_FORMS == {Lazy: root, Wrong: root}

    class Named(root):
        pass

    Named.__name__ = Named.__qualname__ = root.__name__
    with pytest.raises(ContractCodecError, match=f"got {__name__}.DecalRequestV1"):
        kernel.DecalRequestCodecV1.dumps(made(Named))


def test_the_recovery_encodings_are_counted_by_name_and_capped(monkeypatch):
    """A decline names its reason before the first `:` (the declined value after it is not kept); past the cap the names go under `OTHER`."""

    monkeypatch.setattr(domain_preparation, "RECOVERY_ENCODINGS", {})
    monkeypatch.setattr(domain_preparation, "RECOVERY_ENCODING_NAMES", 3)

    def module(text):
        def declined(value):
            raise _Refusal(text)

        return SimpleNamespace(NATIVE_REFUSALS=(_Refusal,), canonical_json_bytes=declined)

    for index in range(50):
        domain_preparation.recovery_bytes(module(f"canonical_json_bytes: a Decimal the port does not normalize: 1E+{index}"), ("x",))
    for index in range(4):
        domain_preparation.recovery_bytes(module(f"REASON_{index}: detail {index}"), ("x",))
    assert domain_preparation.RECOVERY_ENCODINGS == {
        "_Refusal: a Decimal the port does not normalize": 50, "_Refusal: REASON_0": 1, "_Refusal: REASON_1": 1, "OTHER": 2,
    }


def test_the_recovery_records_raise_in_the_order_dumps_raised(monkeypatch):
    """`dumps(snapshot)` then `dumps(request)`: the snapshot's type check and bytes come before the request's type check (Fable review, H9)."""

    order = []

    def checked(name):
        def canonical_record(record):
            order.append(f"{name} type")
            if record == "wrong":
                raise ContractCodecError(f"{name} of the wrong type")
            return record

        return canonical_record

    def encode(record):
        order.append(f"{record} bytes")
        if record == "unencodable":
            raise ContractCodecError("the snapshot cannot be encoded")
        return record.encode()

    monkeypatch.setattr(kernel.AnalysisSnapshotCodecV1, "canonical_record", checked("snapshot"))
    monkeypatch.setattr(kernel.DecalRequestCodecV1, "canonical_record", checked("request"))
    module = SimpleNamespace(NATIVE_REFUSALS=(_Refusal,), canonical_json_bytes=encode)
    assert domain_preparation.recovery_records(module, "snap", "req") == (b"snap", b"req")
    assert order == ["snapshot type", "snap bytes", "request type", "req bytes"]
    order.clear()
    with pytest.raises(ContractCodecError, match="cannot be encoded"):
        domain_preparation.recovery_records(module, "unencodable", "wrong")
    assert order == ["snapshot type", "unencodable bytes"]


def test_the_wheel_encodes_the_recovery_as_the_codec_does(monkeypatch):
    native = pytest.importorskip("cftuv_native")
    if not hasattr(native, "canonical_json_bytes"):
        pytest.skip("the wheel has no canonical encoder")
    snapshot, request = _inputs()
    monkeypatch.setattr(domain_preparation, "RECOVERY_ENCODINGS", {})
    for codec, record in ((kernel.AnalysisSnapshotCodecV1, snapshot), (kernel.DecalRequestCodecV1, request)):
        assert domain_preparation.recovery_bytes(native, codec.canonical_record(record)) == codec.dumps(record)
    # the wheel wrote both, or yielded by name (a stale pin) and the oracle wrote them
    assert sum(domain_preparation.RECOVERY_ENCODINGS.values()) == 2 and all(domain_preparation.RECOVERY_ENCODINGS)
