"""DENSITY_TURN_CERTIFIED_V1: Rust proves the angle certificate of a Density-bounded domain, or the exact path decides.

`validation._density_interval_contains_oriented_support_delta` asks `density_turn_native` before its exact SymPy path: does the
certified reflex excess contain the oriented turn of the two rational supports. A proven answer is the exact path's answer; an end
within the margin, a moved oracle, a backend other than NATIVE and operands outside the rationals are left to the exact path by name.
"""

from decimal import Decimal
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "kernel" / "fixtures"
#: Density-bounded fixtures whose preparation reads angle certificates; the sagging wall also has ends exactly at the turn
DIFFERENTIAL = [
    ("sagging_wall_convex_partition_v1", "decal_request.json"),
    ("mesh2_patch0_cut_fans_v1", "decal_request.json"),
    ("building_patch17_crowded_v1", "decal_request_density2.json"),
]


def _native():
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "DENSITY_TURN_SCHEMA", None) != 1:
        pytest.skip("requires the native Density angle certificate")
    return kernel


def _load(kernel, fixture, request_name):
    snapshot = FIXTURES / fixture / "analysis_snapshot.json"
    record = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(snapshot.read_bytes()).record
    return record, kernel.DecalRequestCodecV1.loads((FIXTURES / fixture / request_name).read_bytes())


def _exact(metric, incoming, outgoing, orientation, interval):
    from cftuv_envelope.reference import validation

    try:
        return validation._density_interval_contains_oriented_support_delta_exact(metric, incoming, outgoing, orientation, interval)
    except Exception as exc:  # noqa: BLE001 - a refusal of the exact path is compared by its type
        return type(exc).__name__


@pytest.mark.parametrize("fixture, request_name", DIFFERENTIAL)
def test_a_proven_corner_is_the_answer_of_the_exact_path(fixture, request_name, monkeypatch):
    kernel = _native()
    from cftuv.envelope_production_task import prepare_for_production_recorded
    from cftuv_envelope.reference import density_turn_native, validation

    seen = []

    def both(metric, incoming, outgoing, orientation, interval):
        proven = density_turn_native.density_turn_certified(metric, incoming, outgoing, orientation, interval)
        exact = _exact(metric, incoming, outgoing, orientation, interval)
        seen.append((proven, exact))
        return exact

    monkeypatch.setattr(validation, "_density_interval_contains_oriented_support_delta", both)
    snapshot, request = _load(kernel, fixture, request_name)
    prepare_for_production_recorded(snapshot, request, backend="NATIVE")
    assert seen, "the fixture reads no Density angle certificate"
    assert all(proven is None or proven == exact for proven, exact in seen), seen
    assert any(proven is not None for proven, _ in seen)
    if fixture.startswith("sagging_wall"):
        assert any(proven is None for proven, _ in seen), "the ends at the turn itself are the exact path's"


def _metric(kernel):
    from cftuv.envelope_production_task import prepare_for_production

    snapshot, request = _load(kernel, *DIFFERENTIAL[2])
    context = prepare_for_production(snapshot, request, backend="NATIVE").context
    if context is None:
        pytest.skip("fixture has no prepared context")
    return context.metric


def _turn_over_pi(metric, a, b) -> str:
    """The turn from `a` to `b` in the metric over pi, to 40 digits (60-digit mpmath)."""

    import mpmath

    with mpmath.workdps(60):
        g = [[mpmath.mpf(int(item.p)) / int(item.q) for item in row] for row in metric.gram]
        dot = lambda u, v: sum(u[i] * g[i][j] * v[j] for i in range(2) for j in range(2))  # noqa: E731
        turn = mpmath.acos(dot(a, b) / mpmath.sqrt(dot(a, a) * dot(b, b))) / mpmath.pi
        return mpmath.nstr(turn, 40, min_fixed=-1, max_fixed=1)


def test_synthetic_turns_are_the_answers_of_the_exact_path():
    kernel = _native()
    import sympy as sp
    from cftuv_envelope.backend import KernelBackendV1, use_backend
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.numeric import CertifiedDecimalIntervalV1, IntervalEndpointKind
    from cftuv_envelope.reference import density_turn_native
    from cftuv_envelope.reference.planar_types import ExactPlanarVector

    metric = _metric(kernel)
    closed, open_ = IntervalEndpointKind.CLOSED, IntervalEndpointKind.OPEN
    vector = lambda x, y: ExactPlanarVector.from_values(sp.Rational(x), sp.Rational(y))  # noqa: E731
    supports = [((1, 0), (3, 4)), ((1, 0), (0, 1)), ((2, -1), (-1, 3)), ((1, 0), (1, 1)), ((5, 2), (5, 2)), ((0, 0), (1, 0))]
    ends = [("0.1", "0.4", closed, closed), ("0.29516", "0.29517", open_, open_), ("0.5", "0.5", closed, closed),
            ("0.5", "0.7", open_, closed), ("0.25", "0.3", closed, closed), ("0.6", "0.9", closed, open_), ("0", "1", open_, open_)]
    # an end 1e-40 off the turn of (1, 0), (3, 4) in this metric: inside the margin of Rust, outside the resolution of the 160-bit interval
    near = _turn_over_pi(metric, (1, 0), (3, 4))
    ends += [(near, str(Decimal(near) + Decimal("0.01")), closed, closed), (str(Decimal(near) - Decimal("0.01")), near, closed, open_)]
    proven = deferred = 0
    with use_backend(KernelBackendV1.NATIVE):
        for (a, b) in supports:
            for lower, upper, lower_kind, upper_kind in ends:
                interval = CertifiedDecimalIntervalV1(Decimal(lower), Decimal(upper), lower_kind, upper_kind, Decimal(0))
                for orientation in (TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION, TurnOrientation.CW_IN_OWNER_PATCH_ORIENTATION):
                    incoming, outgoing = vector(*a), vector(*b)
                    answer = density_turn_native.density_turn_certified(metric, incoming, outgoing, orientation, interval)
                    if answer is None:
                        deferred += 1
                        assert type(_exact(metric, incoming, outgoing, orientation, interval)) is bool
                        continue
                    proven += 1
                    assert answer == _exact(metric, incoming, outgoing, orientation, interval), (a, b, lower, upper, orientation)
    assert proven and deferred


def test_what_rust_cannot_prove_is_left_to_the_exact_path_by_name(monkeypatch):
    kernel = _native()
    import sympy as sp
    cftuv_native = pytest.importorskip("cftuv_native")
    from cftuv_envelope.backend import KernelBackendV1, use_backend
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.numeric import CertifiedDecimalIntervalV1, IntervalEndpointKind
    from cftuv_envelope.reference import density_turn_native
    from cftuv_envelope.reference.planar_types import ExactPlanarVector

    metric = _metric(kernel)
    turn = TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION
    interval = CertifiedDecimalIntervalV1(Decimal(0), Decimal(1), IntervalEndpointKind.OPEN, IntervalEndpointKind.OPEN, Decimal(0))
    incoming = ExactPlanarVector.from_values(sp.Rational(1), sp.Rational(0))
    outgoing = ExactPlanarVector.from_values(sp.Rational(0), sp.Rational(1))
    # outside a NATIVE block the exact path decides
    assert density_turn_native.density_turn_certified(metric, incoming, outgoing, turn, interval) is None
    with use_backend(KernelBackendV1.NATIVE):
        before = density_turn_native.OUTCOMES.copy()
        assert density_turn_native.density_turn_certified(metric, incoming, outgoing, turn, interval) is not None
        irrational = ExactPlanarVector.from_values(sp.sqrt(2), sp.Rational(1))
        assert density_turn_native.density_turn_certified(metric, irrational, outgoing, turn, interval) is None
        assert density_turn_native.OUTCOMES["OUTSIDE_RATIONALS"] == before["OUTSIDE_RATIONALS"] + 1
        monkeypatch.setattr(cftuv_native.cost, "_DENSITY_TURN_ORACLE", [False])
        assert density_turn_native.density_turn_certified(metric, incoming, outgoing, turn, interval) is None
        assert density_turn_native.OUTCOMES["ORACLE_MOVED"] == before["ORACLE_MOVED"] + 1
    one, zero = ("1", "1"), ("0", "1")
    check = cftuv_native.density_turn_certified
    assert check([one, zero, zero, one], 1, [one, zero], [zero, one], True, [zero, one], [False, False]) == (True, None)
    assert check([one, zero, zero, one], 1, [one, zero], [zero, one], True, [one, one], [True, True]) == (False, None)
    assert check([one, zero, zero, ("1", "0")], 1, [one, zero], [zero, one], True, [zero, one], [False, False]) == (None, "INVALID_OPERANDS")
    assert check([one, zero, zero, one], 2, [one, zero], [zero, one], True, [zero, one], [False, False]) == (None, "UNSUPPORTED_DECLARATION")
    quarter = ("1", "4")
    assert check([one, zero, zero, one], 1, [one, zero], [one, one], True, [quarter, one], [True, True]) == (None, "DENSITY_TURN_WITHIN_MARGIN")


def test_the_mirrored_reference_functions_did_not_move():
    """DENSITY_TURN_CERTIFIED_V1 mirrors the functions of `cost.DENSITY_TURN_FUNCTIONS` (read once per process); when they moved the
    corner defers `ORACLE_MOVED` and the exact path decides it."""

    _native()
    cost = pytest.importorskip("cftuv_native").cost
    parsed = {}
    moved = [f"{module}:{name}" for module, name, wanted in cost.DENSITY_TURN_FUNCTIONS if cost.oracle_digest(module, name, parsed) != wanted]
    assert not moved, f"compare `cftuv-snapshot/src/angle.rs` with the moved reference and renew `DENSITY_TURN_FUNCTIONS`: {moved}"
