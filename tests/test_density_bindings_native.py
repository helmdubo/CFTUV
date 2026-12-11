"""DENSITY_BINDINGS_NATIVE_V1: Rust answers the Density binding check of a resident principal fan, or yields to the reference.

`angular._angular_support_data_uncached` asks the resident fan whether `verify_huber_density_direction_bindings` passes before it
runs the SymPy re-derivation. Every fan of the fixture charts is asked for both turns and every `q`: a fan Rust certifies is one the
frozen reference passes, and the preparation with the native check is the preparation with the reference alone. A fan Rust cannot
prove (another chart, a supplied certificate, a moved oracle, a wrong cardinality) is deferred by name.
"""

from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "kernel" / "fixtures"
PREPARED = ("outcome", "detail", "lattice", "law_names", "counters", "regions", "compilation")
#: the fixtures whose preparation reads the Density binding check on resident fans: one hidden ray (`q = 4`, exact ties at
#: `pi / 4`) and fans without hidden rays (`q = 2`)
DIFFERENTIAL = [
    ("density4_exact_limit_v1/building_patch20", "decal_request_density2.json"),
    ("density4_exact_limit_v1/building_patch3", "decal_request_density2.json"),
    ("density4_exact_limit_v1/mesh2_patch2", "decal_request_density2.json"),
    ("building_patch89_fold_miter_v1", "decal_request_density2.json"),
    ("sagging_wall_convex_partition_v1", "decal_request.json"),
    ("wall_noise_top_join_density4_v1/wall_noise_top_patch1", "decal_request.json"),
]


def _native():
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "DENSITY_BINDINGS_SCHEMA", None) != 2:
        pytest.skip("requires the native Density binding check")
    return kernel


def _load(kernel, fixture, request_name):
    snapshot = FIXTURES / fixture / "analysis_snapshot.json"
    record = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(snapshot.read_bytes()).record
    return record, kernel.DecalRequestCodecV1.loads((FIXTURES / fixture / request_name).read_bytes())


def _bound_context(kernel, fixture, request_name):
    from cftuv.envelope_production_task import prepare_for_production

    snapshot, request = _load(kernel, fixture, request_name)
    context = prepare_for_production(snapshot, request, backend="NATIVE").context
    if context is None or context.native_support_view is None or not context._density_bounded():
        pytest.skip("fixture has no resident Density chart")
    return context


def _reference_passes(metric, fan, orientation, certificates, q):
    from cftuv_envelope.reference.direction_binding import verify_huber_density_direction_bindings

    try:
        verify_huber_density_direction_bindings(metric, fan, orientation, certificates, q)
    except Exception:  # noqa: BLE001 - every refusal of the reference is a failed check here
        return False
    return True


@pytest.mark.parametrize("fixture, request_name", DIFFERENTIAL)
def test_a_certified_fan_is_one_the_reference_passes(fixture, request_name):
    kernel = _native()
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.reference import density_binding_native

    context = _bound_context(kernel, fixture, request_name)
    metric = context.metric
    fans = [fan for fan in context.native_support_view.geometry.angular_fans.values() if fan.handle is not None]
    if not fans:
        pytest.skip("requires the resident fan handle")
    certified = refused = 0
    for fan in fans:
        certificates = (None,) * (len(fan) - 2)
        for orientation in (TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION, TurnOrientation.CW_IN_OWNER_PATCH_ORIENTATION):
            for q in range(2, 7):
                native = density_binding_native.density_bindings_certified(metric, fan, orientation, certificates, q)
                passes = _reference_passes(metric, fan, orientation, certificates, q)
                assert passes or not native, (fan.reply, orientation, q)
                certified += native
                refused += not passes
    assert certified, "no fan of this fixture was certified"
    assert refused, "no fan of this fixture was refused by the reference"


def _prepare(kernel, fixture, request_name, monkeypatch, native: bool):
    from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
    from cftuv_envelope.codec import GeometryBatchCodecV1
    from cftuv_envelope.reference import density_binding_native

    snapshot, request = _load(kernel, fixture, request_name)
    before = density_binding_native.OUTCOMES["CERTIFIED"]
    with monkeypatch.context() as patch:
        if not native:
            patch.setattr(density_binding_native, "density_bindings_certified", lambda *args: False)
        try:
            prepared, _ = prepare_for_production_recorded(snapshot, request, backend="NATIVE")
        except Exception as exc:  # noqa: BLE001 - the refusal itself is compared
            return ("RAISED", type(exc).__name__, str(getattr(exc, "outcome", "")), str(exc)), 0
        certified = density_binding_native.OUTCOMES["CERTIFIED"] - before
        fields = tuple(getattr(prepared, name) for name in PREPARED)
        if prepared.compilation is None:
            return ("PREPARED", fields), certified
        reply = produce_domain(0, prepared.compilation.plan_key.patch_domain_id.value, prepared, "0.25", backend="NATIVE")
        batch = None if reply.batch is None else GeometryBatchCodecV1.dumps(reply.batch)
        return ("PREPARED", fields, reply.outcome, reply.detail, batch, reply.vertex_normals), certified


@pytest.mark.parametrize("fixture, request_name", DIFFERENTIAL)
def test_the_native_check_leaves_the_preparation_unchanged(fixture, request_name, monkeypatch):
    kernel = _native()
    actual, certified = _prepare(kernel, fixture, request_name, monkeypatch, native=True)
    if not certified:
        pytest.skip("no Density binding of this fixture is checked on a resident fan")
    expected, _ = _prepare(kernel, fixture, request_name, monkeypatch, native=False)
    assert actual == expected


def test_a_fan_rust_cannot_prove_is_deferred_by_name(monkeypatch):
    kernel = _native()
    cftuv_native = pytest.importorskip("cftuv_native")
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.reference import density_binding_native
    from cftuv_envelope.reference.density_binding_native import OUTCOMES, _wire, density_bindings_certified

    context = _bound_context(kernel, "density4_exact_limit_v1/building_patch20", "decal_request_density2.json")
    metric = context.metric
    turns = (TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION, TurnOrientation.CW_IN_OWNER_PATCH_ORIENTATION)
    fan, turn, q = next(
        (fan, turn, q)
        for fan in context.native_support_view.geometry.angular_fans.values()
        for turn in turns
        for q in range(2, 7)
        if fan.handle is not None and len(fan) > 2 and density_bindings_certified(metric, fan, turn, (None,) * (len(fan) - 2), q)
    )
    hidden, handle = len(fan) - 2, fan.handle
    gram, inverse, owner = _wire(metric.gram), _wire(metric.inverse_gram), metric.owner_orientation_sign
    e = 1 if turn is turns[0] else -1
    assert handle.density_bindings(gram, inverse, owner, e, q, hidden) is None
    assert handle.density_bindings(gram, inverse, owner, -e, q, hidden) == "CANONICAL_FAN_INVALID"
    assert handle.density_bindings(gram, inverse, owner, e, q, hidden + 1) == "CARDINALITY_MISMATCH"
    assert handle.density_bindings(gram, inverse, -owner, e, q, hidden) == "OWNER_ORIENTATION_MISMATCH"
    assert handle.density_bindings(gram, [(str(2 * int(n)), d) for n, d in inverse], owner, e, q, hidden) == "INVERSE_GRAM_MISMATCH"
    assert handle.density_bindings([(str(2 * int(n)), d) for n, d in gram], inverse, owner, e, q, hidden) == "GRAM_MISMATCH"
    assert handle.density_bindings(gram[:3], inverse, owner, e, q, hidden) == "INVALID_OPERANDS"
    assert handle.density_bindings(gram, inverse, owner, e, 7, hidden) == "UNSUPPORTED_DECLARATION"
    # the glue: a supplied certificate and a moved oracle are the reference's
    before = OUTCOMES.copy()
    assert not density_bindings_certified(metric, fan, turn, (object(),) * hidden, q)
    assert OUTCOMES["SUPPLIED_CERTIFICATE"] == before["SUPPLIED_CERTIFICATE"] + 1
    monkeypatch.setattr(cftuv_native.cost, "_DENSITY_BINDINGS_ORACLE", [False])
    assert not density_bindings_certified(metric, fan, turn, (None,) * hidden, q)
    assert OUTCOMES["ORACLE_MOVED"] == before["ORACLE_MOVED"] + 1
    assert not density_binding_native.density_bindings_certified(metric, tuple(fan), turn, (None,) * hidden, q)


def test_sympy_1_14_projection_raises_where_rust_yields_by_name():
    """The reference's first act is to project the fan (`_project_fan`). In the chart `G = g I` the root `sqrt(g)` meets SymPy's Fermat step
    and the limited factorization of a part is not prime (ORACLE_SYMPY_FACTORINT): the reference raises SymPy's ValueError. Rust does not
    certify that fan: it yields `SQUARE_CLASS_FERMAT_SPLIT` by name and the reference decides."""

    import json
    import os
    import subprocess
    import sys

    _native()
    cftuv_native = pytest.importorskip("cftuv_native")
    g, inverse, zero, one = ("93327806016", "850593689074072711657"), ("850593689074072711657", "93327806016"), ("0", "1"), ("1", "1")
    gram = [g, zero, zero, g]
    # owner +1, incoming (1, 0), outgoing (0, 1), one hidden ray of a quarter turn, CCW
    handle, refused = cftuv_native.synthetic_principal_fan(gram, 1, [[one, zero], [zero, one]], [None, None], 1, 1)
    assert refused is None
    assert handle.density_bindings(gram, [inverse, zero, zero, inverse], 1, 1, 4, 1) == "SQUARE_CLASS_FERMAT_SPLIT"
    # a fresh process: SymPy's factor cache makes the defect depend on what the process factored before
    probe = (
        "import json, sys\n"
        "import sympy as sp\n"
        "from cftuv_envelope.contracts.analysis import TurnOrientation\n"
        "from cftuv_envelope.reference.angular_fan_native import ResidentFan\n"
        "from cftuv_envelope.reference.direction_binding import verify_huber_density_direction_bindings\n"
        "from cftuv_envelope.reference.metric import ExactPlanarMetric\n"
        "g, zero = sp.Rational(93327806016, 850593689074072711657), sp.Integer(0)\n"
        "metric = ExactPlanarMetric(((g, zero), (zero, g)), ((1 / g, zero), (zero, 1 / g)), 1)\n"
        "fan = ResidentFan(None, json.loads(sys.argv[1]), metric)\n"
        "try:\n"
        "    verify_huber_density_direction_bindings(metric, fan, TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION, (None,), 4)\n"
        "except ValueError as exc:\n"
        "    print('RAISED', exc)\n"
        "else:\n"
        "    print('PASSED')\n"
    )
    environment = {**os.environ, "PYTHONPATH": os.pathsep.join(sys.path)}
    reply = subprocess.run([sys.executable, "-c", probe, json.dumps(json.loads(handle.reply()))], capture_output=True, text=True, check=True, env=environment)
    assert "is not a prime factor" in reply.stdout, reply.stdout + reply.stderr


#: `det G` of the fuzz charts: the square classes the check meets in `Q(sqrt 2, sqrt 3, sqrt(det G))`, and a large squarefree one whose primes
#: lie beyond SymPy's trial division
_FUZZ_DETS = (1, 2, 3, 6, 5, 10, 15, Fraction(4, 9), 8, 12, 32771 * 65537)
#: `cos^2` of the exact twelfth turns: `pi/2`, `pi/3` or `2pi/3`, `pi/4` or `3pi/4`, `pi/6` or `5pi/6`
_FUZZ_TIES = (Fraction(0), Fraction(1, 4), Fraction(1, 2), Fraction(3, 4))
#: the charts that reach the rarest names, with the ties of their fans: two Fermat splits (fully factored and unresolved), charts so
#: flat that a window needs more Farey denominators than the reference's work cap or is narrower than the 27-digit grid, a det below the
#: floats (its quarter turns only: the eighth turn's `2 10^-600` makes the class mirror take a 599th root, seconds in `dashu`)
_FUZZ_EDGES = (
    ("FERMAT_PRIMES", (1, 0, 0, 1000003 * 1000033), _FUZZ_TIES),
    ("SQUARE_CLASS_FERMAT_SPLIT", (1, 0, 0, 850593689074072711657), _FUZZ_TIES),
    ("DENSITY_PREPARATION_CAP", (1, 0, 0, Fraction(1, 10**24)), _FUZZ_TIES),
    ("DENSITY_ENVELOPES_OVERLAP", (1, 0, 0, Fraction(1, 10**60)), _FUZZ_TIES),
    ("FIELD_OUT_OF_RANGE", (Fraction(1, 10**200), 0, 0, Fraction(1, 10**200)), (Fraction(0),)),
)
#: every name a principal fan of a synthetic chart defers with. Not reachable here by construction: `FAN_NOT_PRINCIPAL` (a canonical or table
#: fan), `FAN_WITHOUT_TURN` and `FAN_WITHOUT_BASIS` (a principal fan with hidden rays has both), `DENSITY_CANDIDATE_NORM` (a candidate's norm
#: `c . G^-1 c` is rational), `DENSITY_CHART_DENOMINATOR_ZERO` (only a supplied certificate has one, and the glue defers those as
#: `SUPPLIED_CERTIFICATE`), `SQUARE_CLASS_RECURSION` (each step of the class strictly shrinks it); the operand names are asked by
#: `test_a_fan_rust_cannot_prove_is_deferred_by_name`.
_FUZZ_NAMES = {
    "TURN_NOT_PI_RATIONAL",
    "TURN_OUTSIDE_TWELFTHS",
    "SUPPLIED_FAN_INVALID",
    "CANONICAL_FAN_INVALID",
    "EMPTY_AUTHORITY_RATIO_UNDECIDED",
    "DENSITY_ENVELOPE_WITHIN_MARGIN",
    "DENSITY_WINDOW_ATLAS",
    "SQUARE_CLASS_FERMAT_SPLIT",
    "DENSITY_PREPARATION_CAP",
    "DENSITY_ENVELOPES_OVERLAP",
    "FIELD_OUT_OF_RANGE",
    "GRAM_NOT_POSITIVE",
    "UNIT_SQUARE_NOT_POSITIVE",
}


def _fuzz_fans(gram, ties=_FUZZ_TIES, generic=True):
    """`(owner, incoming, outgoing, incoming tangent square, orientation)` of the fans of one chart: the outgoing normal `a x + b l` (`l` the
    owner's Gram-orthogonal left of `x`) at every exact tie the chart realizes with rational normals (`det G cos^2 / (1 - cos^2)` a rational
    square), both dot signs, and at generic turns; the incoming one a plain normal or a face normal of a unit tangent."""

    from math import isqrt

    det = gram[0] * gram[3] - gram[1] * gram[2]

    def root(value):
        top, bottom = isqrt(value.numerator), isqrt(value.denominator)
        return Fraction(top, bottom) if top * top == value.numerator and bottom * bottom == value.denominator else None

    pairs = []
    for c2 in ties:
        a = Fraction(0) if c2 == 0 else root(det * c2 / (1 - c2))
        if a is not None:
            pairs += sorted({(s * a, t) for s in (1, -1) for t in (1, -1)})
    if generic:
        pairs += [(1, 1), (-1, 2), (3, -1), (-2, -3)]
    for owner in (1, -1):
        for x, tangent in (((Fraction(1), Fraction(0)), None), ((Fraction(2), Fraction(-1)), Fraction(5, 3))):
            cx, cy = gram[0] * x[0] + gram[1] * x[1], gram[2] * x[0] + gram[3] * x[1]
            left = (-cy, cx) if owner > 0 else (cy, -cx)
            for a, b in pairs:
                yield owner, x, (a * x[0] + b * left[0], a * x[1] + b * left[1]), tangent, 1 if b > 0 else -1


def _fuzz_reference(gram, owner, handle, expected, q, hidden):
    """The frozen reference on the fan Rust holds, projected by the reference itself: `PASS` or the name of its refusal."""

    import json

    import sympy as sp
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.reference.angular_fan_native import ResidentFan
    from cftuv_envelope.reference.direction_binding import verify_huber_density_direction_bindings
    from cftuv_envelope.reference.metric import ExactPlanarMetric

    det = gram[0] * gram[3] - gram[1] * gram[2]
    inverse = (gram[3] / det, -gram[1] / det, -gram[2] / det, gram[0] / det)
    matrix = lambda m: tuple(tuple(sp.Rational(v.numerator, v.denominator) for v in m[i : i + 2]) for i in (0, 2))  # noqa: E731
    metric = ExactPlanarMetric(matrix(gram), matrix(inverse), owner)
    fan = ResidentFan(None, json.loads(handle.reply()), metric)
    turn = TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION if expected > 0 else TurnOrientation.CW_IN_OWNER_PATCH_ORIENTATION
    try:
        verify_huber_density_direction_bindings(metric, fan, turn, (None,) * hidden, q)
    except Exception as exc:  # noqa: BLE001 - every refusal of the reference is a failed check here
        return type(exc).__name__
    return "PASS"


def test_a_fermat_split_into_primes_certifies_the_same_fan_as_the_reference():
    _native()
    cftuv_native = pytest.importorskip("cftuv_native")
    from sympy.core.cache import clear_cache
    from sympy.ntheory.factor_ import factor_cache

    det = 1000003 * 1000033
    one, zero = ("1", "1"), ("0", "1")
    gram = [one, zero, zero, (str(det), "1")]
    handle, refused = cftuv_native.synthetic_principal_fan(gram, 1, [[one, zero], [zero, one]], [None, None], 1, 1)
    assert refused is None
    factor_cache.cache_clear()
    clear_cache()
    assert _fuzz_reference(tuple(map(Fraction, (1, 0, 0, det))), 1, handle, 1, 4, 1) == "PASS"
    assert handle.density_bindings(gram, [one, zero, zero, ("1", str(det))], 1, 1, 4, 1) is None


def test_a_synthetic_fan_rust_certifies_is_one_the_reference_passes():
    """Differential of `OwnedAngularFan.density_bindings` against `verify_huber_density_direction_bindings` on synthetic principal fans:
    skew and diagonal charts of the square classes of `_FUZZ_DETS`, both owners, both turns, `H = 0..5`, `q = 2..6`, plain and face normals.
    A seeded sample of the grid is asked; every fan Rust certifies is one the reference passes, a sample of every deferral runs the reference
    (which decides it), a fan Rust proves invalid is one the reference refuses, and every name of `_FUZZ_NAMES` is hit."""

    import random

    _native()
    cftuv_native = pytest.importorskip("cftuv_native")
    wire = lambda value: (str(Fraction(value).numerator), str(Fraction(value).denominator))  # noqa: E731

    def ask(gram, owner, x, y, tangent, orientation, hidden):
        normals = [[wire(x[0]), wire(x[1])], [wire(y[0]), wire(y[1])]]
        tangents = [None if tangent is None else wire(tangent), None]
        handle, refused = cftuv_native.synthetic_principal_fan([wire(v) for v in gram], owner, normals, tangents, hidden, orientation)
        assert refused is None, refused
        det = gram[0] * gram[3] - gram[1] * gram[2]
        inverse = [wire(v) for v in (gram[3] / det, -gram[1] / det, -gram[2] / det, gram[0] / det)]
        return handle, lambda expected, q: handle.density_bindings([wire(v) for v in gram], inverse, owner, expected, q, hidden)

    grid = []
    for index, det in enumerate(map(Fraction, _FUZZ_DETS)):
        # a diagonal chart and a skew one of the same `det`
        skew = (Fraction(2), Fraction(1), Fraction(1), (det + 1) / 2) if index % 2 else (Fraction(3), Fraction(-2), Fraction(-2), (det + 4) / 3)
        for gram in ((Fraction(1), Fraction(0), Fraction(0), det), skew):
            grid += [(gram, *fan, hidden) for fan in _fuzz_fans(gram) for hidden in range(6)]
    rng = random.Random(20261205)
    asked = [(case, False) for case in rng.sample(grid, 700)]
    for name, gram, ties in _FUZZ_EDGES:
        gram = tuple(map(Fraction, gram))
        asked += [((gram, *fan, hidden), True) for fan in _fuzz_fans(gram, ties, generic=False) for hidden in (0, 1, 2, 5)]
    # two rays in an indefinite chart, and a face normal whose tangent square is not positive
    asked.append((((Fraction(1), Fraction(0), Fraction(0), Fraction(-1)), 1, (Fraction(1), Fraction(0)), (Fraction(2), Fraction(1)), None, 1, 0), True))
    asked.append((((Fraction(1), Fraction(0), Fraction(0), Fraction(1)), 1, (Fraction(1), Fraction(0)), (Fraction(0), Fraction(1)), Fraction(-1), 1, 1), True))

    answers = {}
    for (gram, owner, x, y, tangent, orientation, hidden), edge in asked:
        handle, density_bindings = ask(gram, owner, x, y, tangent, orientation, hidden)
        for q in range(2, 7):
            for expected in (1, -1):
                answers.setdefault(density_bindings(expected, q), []).append((edge, gram, owner, handle, expected, q, hidden))
    missing = _FUZZ_NAMES - set(answers)
    assert not missing, f"no fuzz fan deferred with {sorted(missing)}"

    # an edge chart's Farey sweeps reach the reference's work cap of 2^16 denominators, minutes of SymPy: its certified fans are compared
    # with two rays only, and a name only an edge chart reaches runs the reference on its fans with the fewest hidden rays
    disagreements, decided = [], {}
    for name, cases in answers.items():
        plain = [case for case in cases if not case[0]]
        if name is None:
            chosen = plain + [case for case in cases if case[0] and case[-1] == 0]
        elif plain:
            chosen = rng.sample(plain, min(3, len(plain)))
        else:
            chosen = sorted(cases, key=lambda case: case[-1])[:2]
        for edge, gram, owner, handle, expected, q, hidden in chosen:
            reference = _fuzz_reference(gram, owner, handle, expected, q, hidden)
            decided.setdefault(name, set()).add(reference)
            if name is None and reference != "PASS":
                disagreements.append(("CERTIFIED", reference, gram, owner, expected, q, hidden, handle.reply()))
            if name in ("CANONICAL_FAN_INVALID", "SUPPLIED_FAN_INVALID") and reference == "PASS":
                disagreements.append((name, reference, gram, owner, expected, q, hidden, handle.reply()))
    assert not disagreements, disagreements[:3]
    assert set(decided) == set(answers)
    assert len(answers.get(None, ())) >= 100, "too few certified fuzz fans"


def test_the_mirrored_reference_functions_did_not_move():
    """DENSITY_BINDINGS_NATIVE_V1 mirrors the functions of `cost.DENSITY_BINDINGS_FUNCTIONS` (read once per process); when they moved the fan
    defers `ORACLE_MOVED` and the reference checks it."""

    _native()
    cost = pytest.importorskip("cftuv_native").cost

    parsed = {}
    moved = [f"{module}:{name}" for module, name, wanted in cost.DENSITY_BINDINGS_FUNCTIONS if cost.oracle_digest(module, name, parsed) != wanted]
    assert not moved, f"compare `bindings.rs` with the moved reference and renew `DENSITY_BINDINGS_FUNCTIONS`: {moved}"


def test_another_sympy_or_mpmath_moves_the_oracle(monkeypatch):
    """The square classes are SymPy 1.14.0's `factorint` and the `2^-100` margins outrun the widths of mpmath 1.3.0's 160-bit intervals: a
    process with another version of either defers both Density checks `ORACLE_MOVED`."""

    _native()
    cftuv_native = pytest.importorskip("cftuv_native")
    cost, density_pin = cftuv_native.cost, pytest.importorskip("cftuv_native.density_pin")

    assert cost.reference_packages_pinned()
    for package in ("sympy", "mpmath"):
        moved = tuple((name, "0.0" if name == package else version) for name, version in density_pin.VERSIONS)
        with monkeypatch.context() as patch:
            patch.setattr(density_pin, "VERSIONS", moved)
            patch.setattr(cost, "_DENSITY_BINDINGS_ORACLE", [])
            patch.setattr(cost, "_DENSITY_TURN_ORACLE", [])
            assert not cost.reference_packages_pinned()
            assert not cost.density_bindings_oracle_unchanged()
            assert not cost.density_turn_oracle_unchanged()
