"""RESOLVE_ALPHAS_NATIVE_V1: the owner path of the effective-alpha resolver answers whole in Rust, or defers by name.

Every fixture pair of the repository is produced under NATIVE at a cold width and two later widths. At every call of the
resolver the Rust answer (strip instance names, certificate kinds, step window) is compared with the reference's
(`resolve_component_alphas`, `resolved_strip_names`, `_contact_window` of its trace) on the same preparation, and the
produced batches with the Rust resolver on and off must be the same. A case Rust does not carry is deferred by name.
SymPy 1.14's `sqrt` raises on some radicands (a defect of its `factorint`); the square class Rust writes never asks SymPy
(the Rust side of that fact is `alphas::tests::the_sympy_factorint_defect_radicand_has_a_square_class`).
"""

from decimal import Decimal
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "kernel" / "fixtures"
WIDTHS = ("0.25", str(Decimal("0.25") * Decimal("1.005")), str(Decimal("0.25") * Decimal("1.25")))


def _native():
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "RESOLVE_ALPHAS_SCHEMA", None) != 1:
        pytest.skip("requires the native effective-alpha resolver")
    return kernel


def _pairs():
    pairs = []
    for snapshot in sorted(FIXTURES.rglob("analysis_snapshot.json")):
        for request in sorted(snapshot.parent.glob("decal_request*.json")):
            pairs.append(pytest.param(snapshot, request, id=str(request.relative_to(FIXTURES))))
    return pairs


def _load(kernel, snapshot, request):
    record = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(snapshot.read_bytes()).record
    return record, kernel.DecalRequestCodecV1.loads(request.read_bytes())


def _reference(prepared, alpha_value):
    from cftuv_envelope.domain_preparation import resolved_strip_names
    from cftuv_envelope.materialize.step import _contact_window
    from cftuv_envelope.reference.boundary import resolve_component_alphas

    alpha = Fraction(str(alpha_value.value))
    trace = []
    try:
        resolutions, _ = resolve_component_alphas(prepared.context, alpha_value, prepared.domain, None, trace)
    except Exception as exc:  # noqa: BLE001 - a refusal of the reference is a case Rust must have deferred
        return ("RAISED", type(exc).__name__)
    names, kinds = resolved_strip_names(prepared.native_owner, alpha, resolutions)
    return dict(names), dict(kinds), _contact_window(trace, alpha)


def _produce(snapshot, request, monkeypatch, *, native, calls=None):
    from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
    from cftuv_envelope.codec import GeometryBatchCodecV1
    from cftuv_envelope import domain_preparation
    from cftuv_envelope.domain_preparation import window_trace
    from cftuv_envelope.materialize.step import _contact_window
    from cftuv_envelope.wavefront import conveyor

    resolution = domain_preparation.resident_resolution

    def compared(prepared, alpha_value):
        answer = resolution(prepared, alpha_value)
        expected = _reference(prepared, alpha_value)
        if answer is None:
            calls.append(("DEFERRED", expected))
        else:
            names, kinds, window = answer
            window = _contact_window(window_trace(window), Fraction(str(alpha_value.value)))
            calls.append(((dict(names), dict(kinds), window), expected))
        return answer

    with monkeypatch.context() as patch:
        if native:
            patch.setattr(domain_preparation, "resident_resolution", compared)
        else:
            patch.setattr(conveyor, "resident_strip_names", lambda *args: None)
        try:
            prepared, _ = prepare_for_production_recorded(snapshot, request, backend="NATIVE")
        except Exception as exc:  # noqa: BLE001 - the refusal itself is compared
            return ("RAISED", type(exc).__name__, str(exc))
        if prepared.compilation is None:
            return ("PREPARED", prepared.outcome, prepared.detail)
        domain = prepared.compilation.plan_key.patch_domain_id.value
        replies = []
        for width in WIDTHS:
            reply = produce_domain(0, domain, prepared, width, backend="NATIVE")
            batch = None if reply.batch is None else GeometryBatchCodecV1.dumps(reply.batch)
            replies.append((reply.outcome, reply.detail, batch, reply.vertex_normals, reply.content_digest, getattr(reply, "step_path", None)))
        return ("PREPARED", tuple(replies))


@pytest.mark.parametrize("snapshot_path, request_path", _pairs())
def test_rust_resolves_every_fixture_as_the_reference(snapshot_path, request_path, monkeypatch):
    kernel = _native()
    snapshot, request = _load(kernel, snapshot_path, request_path)
    calls = []
    actual = _produce(snapshot, request, monkeypatch, native=True, calls=calls)
    if not any(answer != "DEFERRED" for answer, _ in calls):
        pytest.skip("the resolver of this fixture is not asked on a resident chart")
    for answer, expected in calls:
        if answer != "DEFERRED":
            assert answer == expected
    assert actual == _produce(snapshot, request, monkeypatch, native=False)


def test_a_case_rust_does_not_carry_is_deferred_by_name(monkeypatch):
    kernel = _native()
    fixture = FIXTURES / "building_patch17_crowded_v1"
    snapshot, request = _load(kernel, fixture / "analysis_snapshot.json", fixture / "decal_request_density2.json")
    from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
    from cftuv_envelope import domain_preparation

    seen = []

    resolution = domain_preparation.resident_resolution

    def kept(prepared, alpha_value):
        seen.append(prepared)
        return resolution(prepared, alpha_value)

    monkeypatch.setattr(domain_preparation, "resident_resolution", kept)
    prepared, _ = prepare_for_production_recorded(snapshot, request, backend="NATIVE")
    produce_domain(0, prepared.compilation.plan_key.patch_domain_id.value, prepared, "0.25", backend="NATIVE")
    if not seen or getattr(seen[0], "native_owner", None) is None:
        pytest.skip("the fixture has no native owner")
    conveyed = seen[0]
    context = conveyed.context
    supports = context.native_support_view.owner(context)
    names, kinds, window, why = conveyed.native_owner.resolve_alphas(
        supports, [("spec", "no-such-chain-use", "component")], "1", "4", "Rational(1, 4)"
    )
    assert (names, kinds, window) == (None, None, None)
    assert why.startswith("supports refused")


def test_sympy_1_14_sqrt_raises_on_a_radicand_rust_classifies():
    """A known oracle defect (ORACLE_SYMPY_FACTORINT): the reference crashes in SymPy where the native path answers; it is not reproduced."""

    import subprocess
    import sys

    sympy = pytest.importorskip("sympy")
    if sympy.__version__ != "1.14.0":
        pytest.skip("the factorint defect is pinned for SymPy 1.14.0")
    # a fresh process: SymPy's factor cache makes the defect depend on what the process factored before
    probe = (
        "import sympy\n"
        "try:\n"
        "    sympy.sqrt(sympy.Rational(93327806016, 850593689074072711657))\n"
        "except ValueError as exc:\n"
        "    print('RAISED', exc)\n"
    )
    reply = subprocess.run([sys.executable, "-c", probe], capture_output=True, text=True, check=True)
    assert "is not a prime factor" in reply.stdout
