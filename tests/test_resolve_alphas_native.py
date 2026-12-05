"""RESOLVE_ALPHAS_NATIVE_V1: the owner path of the effective-alpha resolver answers whole in Rust, or defers by name.

Every fixture pair of the repository is produced under NATIVE at a cold width and two later widths. At every call of the
resolver the Rust answer (strip instance names, certificate kinds, step window) is compared with the reference's
(`resolve_component_alphas`, `resolved_strip_names`, `_contact_window` of its trace) on the same preparation, and the
produced batches with the Rust resolver on and off must be the same. A case Rust does not carry is deferred by name.

The unit rows' square classes (SQUARE_CLASS_SYMPY_V1) are SymPy's: a differential fuzz against `_project_unit` in a process
whose factor cache is cleared before every reference call. SymPy 1.14's `sqrt` raises on some radicands (a defect of its
`factorint`, after a Fermat split); there Rust yields by name (`SQUARE_CLASS_FERMAT_SPLIT`) and the reference decides. The
reference functions the resolver mirrors are held by the digest of their source; when one moves the domain defers
`ORACLE_MOVED`.
"""

import random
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


_ONE, _ZERO = ("1", "1"), ("0", "1")


def _unit_native():
    _native()
    sympy = pytest.importorskip("sympy")
    if sympy.__version__ != "1.14.0":
        pytest.skip("the square classes mirror SymPy 1.14.0")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "resolve_alphas_unit_covector", None) is None:
        pytest.skip("requires the unit covector of the native resolver")
    return native


def _wire(value):
    return (str(value.numerator), str(value.denominator))


def _reference_unit(x, y, squared, tangent_squared, density):
    """`_project_unit`'s terms in a process whose SymPy caches know nothing (the factor cache makes `sqrt` depend on what was factored before)."""

    from sympy.core.cache import clear_cache
    from sympy.ntheory.factor_ import factor_cache

    from cftuv_envelope.reference import native_exact, support_directions_native
    from cftuv_envelope.reference.metric import _native_pair

    factor_cache.cache_clear()
    clear_cache()
    native_exact.from_sympy.cache_clear()
    wire = [_wire(x), _wire(y), _wire(squared)]
    try:
        vector = support_directions_native._project_unit(wire, density, None if tangent_squared is None else _wire(tangent_squared))
    except ValueError as exc:  # ORACLE_SYMPY_FACTORINT
        return ("RAISED", str(exc))
    return tuple(item.terms for item in _native_pair(vector))


def _rust_unit(native, x, y, squared, tangent_squared):
    gram = [_ONE, _ZERO, _ZERO, _ONE]
    answer, why = native.resolve_alphas_unit_covector(gram, [_wire(x), _wire(y)], _wire(squared), None if tangent_squared is None else _wire(tangent_squared))
    if answer is None:
        return why
    return tuple(tuple((int(radicand), Fraction(int(numerator), int(denominator))) for radicand, numerator, denominator in terms) for terms in answer)


def test_the_square_class_of_a_square_numerator_is_sympys():
    # sqrt(1048583^2 / 1000003) = 1048583 sqrt(1000003) / 1000003: SymPy takes the numerator and the denominator apart
    native = _unit_native()
    p = 1048583
    x, y, squared = Fraction(p), Fraction(0), Fraction(p * p, 1000003)
    expected = (((1000003, Fraction(1)),), ())
    for density in (False, True):
        assert _reference_unit(x, y, squared, None, density) == expected
    assert _rust_unit(native, x, y, squared, None) == expected


def test_the_square_classes_of_unit_rows_are_sympys():
    """SQUARE_CLASS_SYMPY_V1, differential: the terms Rust writes for `G.(v / sqrt(q))` are `_project_unit`'s, for squares of large primes over
    a denominator, perfect powers of odd exponent and face normals whose two classes share a prime; a Fermat split yields by name."""

    native = _unit_native()
    from sympy import nextprime

    rng = random.Random(20261205)
    compared, yielded = 0, 0

    def check(x, y, squared, tangent_squared=None):
        nonlocal compared, yielded
        got = _rust_unit(native, x, y, squared, tangent_squared)
        if got == "SQUARE_CLASS_FERMAT_SPLIT":
            yielded += 1
            return
        for density in (False, True):
            assert got == _reference_unit(x, y, squared, tangent_squared, density), (x, y, squared, tangent_squared, density)
        compared += 1

    for _ in range(24):
        p = nextprime(rng.randrange(2**15, 2 ** rng.choice((16, 20, 24, 31, 40, 52, 64))))
        denominator = rng.choice((1, 3, 1000003, 210, rng.randrange(2, 10**6), nextprime(rng.randrange(2**15, 2**40)), rng.randrange(2, 2**64)))
        x = Fraction(rng.randrange(-10**6, 10**6) or 1)
        y = Fraction(rng.randrange(-10**6, 10**6), rng.randrange(1, 10**4))
        for squared in (Fraction(p * p, denominator), Fraction(7 * p * p, denominator), Fraction(p**3), Fraction(6 * p**3, denominator)):
            check(x, y, squared)
        tangent_squared = rng.choice((Fraction(p * p, denominator), Fraction(7 * p, denominator), Fraction(p**3), Fraction(3 * p, 5)))
        for ratio in (Fraction(rng.randrange(1, 99) ** 2, rng.randrange(1, 99) ** 2), Fraction(p), Fraction(6, 35)):
            check(x, y, tangent_squared * ratio, tangent_squared)
    assert compared >= 150 and yielded <= 5, (compared, yielded)


def test_sympy_1_14_sqrt_raises_where_rust_yields_by_name():
    """A known oracle defect (ORACLE_SYMPY_FACTORINT): SymPy's Fermat step splits the denominator and the limited factorization of a part is not
    prime. Rust does not write that class (from the split on, SymPy's answer depends on its factor cache): it yields by name, the reference decides."""

    import subprocess
    import sys

    native = _unit_native()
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
    squared = Fraction(93327806016, 850593689074072711657)
    assert _rust_unit(native, Fraction(1), Fraction(1), squared, None) == "SQUARE_CLASS_FERMAT_SPLIT"


def test_a_wrapped_reference_function_does_not_move_the_oracle(monkeypatch):
    """The digests are of the definitions as their files write them: a counter or an eager projection wrapped around a mirrored function before
    the first resolver call of the process (the corpus parity tool does it) leaves the resolver on; a name the file lost is a moved oracle."""

    _native()
    cost = pytest.importorskip("cftuv_native").cost
    from cftuv_envelope.reference import support_directions_native

    project_unit = support_directions_native._project_unit
    monkeypatch.setattr(support_directions_native, "_project_unit", lambda *args: project_unit(*args))
    monkeypatch.setattr(cost, "_RESOLVE_ALPHAS_ORACLE", [])
    assert cost.resolve_alphas_oracle_unchanged()
    assert cost.oracle_digest("reference.support_directions_native", "_no_such_function") == "MISSING"


def test_a_moved_oracle_defers_by_name(monkeypatch):
    """The reference functions the resolver mirrors live in files no pin of this stage holds whole: they are held by the digest of their source
    (`cost.RESOLVE_ALPHAS_FUNCTIONS`, read once per process), and when they moved the domain defers `ORACLE_MOVED` and the reference resolves."""

    kernel = _native()
    cost = pytest.importorskip("cftuv_native").cost
    from cftuv_envelope import domain_preparation

    moved = [f"{module}:{name}" for module, name, wanted in cost.RESOLVE_ALPHAS_FUNCTIONS if cost.oracle_digest(module, name) != wanted]
    assert not moved, f"compare `alphas.rs` with the moved reference and renew `RESOLVE_ALPHAS_FUNCTIONS`: {moved}"
    assert cost.resolve_alphas_oracle_unchanged()
    fixture = FIXTURES / "building_patch17_crowded_v1"
    snapshot, request = _load(kernel, fixture / "analysis_snapshot.json", fixture / "decal_request_density2.json")
    expected = _produce(snapshot, request, monkeypatch, native=False)
    monkeypatch.setattr(cost, "_RESOLVE_ALPHAS_ORACLE", [False])
    monkeypatch.setattr(domain_preparation, "RESOLVE_ALPHAS_DEFERRALS", {})
    calls = []
    assert _produce(snapshot, request, monkeypatch, native=True, calls=calls) == expected
    assert calls and all(answer == "DEFERRED" for answer, _ in calls)
    assert domain_preparation.RESOLVE_ALPHAS_DEFERRALS.get("ORACLE_MOVED", 0) >= 1
