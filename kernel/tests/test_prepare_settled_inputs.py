"""PREPARE reads each pure input once per transaction, and the recovery of a preparation is the codec's bytes.

GEOMETRY_PAYLOAD_SETTLED_V1: the geometry payload (and the certificates inside it) is validated once per transaction memory.
PARTITION_RECOVERY_NATIVE_V1: the recovery records are `dumps` of the snapshot and the request, written by the wheel's encoder or by the oracle.
"""

from __future__ import annotations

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

    def validate(snapshot, domain, *, density_bounded, density_exact_memo):
        answers.append((snapshot, domain, density_bounded))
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


@pytest.mark.parametrize("answer", [(None, ("payload refusal",)), (None, ())])
def test_the_plan_certificates_yield_to_the_validator_unless_a_frame_proves_them_empty(monkeypatch, answer):
    certificates = []
    monkeypatch.setattr(compiler, "validate_reference_geometry_payload", lambda *args, **kwargs: answer)
    monkeypatch.setattr(compiler, "validate_reference_geometry_certificates",
                        lambda *args, **kwargs: certificates.append(1) or ("certificate refusal",))
    memo = _DensityExactMemo()
    found = compiler._settled_geometry_certificates(object(), object(), density_bounded=True, density_exact_memo=memo)
    assert found == ("certificate refusal",) and certificates == [1]
    # a frame: the payload ran the certificates on the same inputs and they answered nothing
    monkeypatch.setattr(compiler, "validate_reference_geometry_payload", lambda *args, **kwargs: ("frame", ()))
    assert compiler._settled_geometry_certificates(object(), object(), density_bounded=True, density_exact_memo=memo) == ()
    assert certificates == [1]
    # without the memory the plan asks the certificate validator alone
    assert compiler._settled_geometry_certificates(object(), object(), density_bounded=True) == ("certificate refusal",)
    assert certificates == [1, 1]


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
    assert len(certificates) == 1 and not plan_certificates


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
        assert domain_preparation.recovery_bytes(object(), wanted) == wanted  # bytes pass through
        assert domain_preparation.recovery_bytes(SimpleNamespace(NATIVE_REFUSALS=(_Refusal,), canonical_json_bytes=declined), canonical) == wanted
        with pytest.raises(KeyError):
            domain_preparation.recovery_bytes(SimpleNamespace(NATIVE_REFUSALS=(_Refusal,), canonical_json_bytes=broken), canonical)
    assert domain_preparation.RECOVERY_ENCODINGS == {"WHEEL_HAS_NO_CANONICAL_ENCODER": 2, "_Refusal: NOT_WALKED": 2}
    with pytest.raises(ContractCodecError):
        kernel.AnalysisSnapshotCodecV1.canonical_record(request)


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
