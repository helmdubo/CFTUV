"""The angle certificate of a Density-bounded domain, proven by Rust (DENSITY_TURN_CERTIFIED_V1).

`validation._density_interval_contains_oriented_support_delta` asks this module before its exact path: whether the certified reflex
excess of a corner contains the oriented turn between its two rational supports. Rust reads the norms and the cross exactly and proves
the two signs `cos(turn) - cos(pi r)` on a 256-bit box with a margin of `2^-100` (`cftuv-snapshot/src/angle.rs`,
`density_contains_turn`), far outside what the reference's 160-bit interval resolves, so a proven answer is the reference's. A sign
within the margin, a radicand whose SymPy square root depends on its factor cache, operands outside the rationals, a moved oracle and
any backend but NATIVE leave the corner to the exact path unchanged (`None`), each counted by name.
"""

from __future__ import annotations

from collections import Counter

from ..contracts.analysis import TurnOrientation
from ..numeric import IntervalEndpointKind

SCHEMA = 1
#: How many corners Rust proved and why the others were left to the reference; diagnostics and tests read it, nothing decides on it.
OUTCOMES: Counter = Counter()


def _module():
    from ..backend import KernelBackendV1, _native, active_backend

    if active_backend() is not KernelBackendV1.NATIVE:
        return None
    try:
        module, _ = _native()
    except Exception:  # noqa: BLE001 - no extension: the reference decides
        return None
    return module if getattr(module, "DENSITY_TURN_SCHEMA", None) == SCHEMA else None


def _wire(value) -> tuple[str, str] | None:
    return (str(value.p), str(value.q)) if getattr(value, "is_Rational", False) else None


def density_turn_certified(metric, incoming, outgoing, orientation, interval) -> bool | None:
    """The answer of the reference predicate when Rust proves it; `None` - the exact path decides."""

    module = _module()
    if module is None:
        return None
    if not module.density_turn_oracle_unchanged():
        OUTCOMES["ORACLE_MOVED"] += 1
        return None
    operands = [_wire(item) for item in (*metric.gram[0], *metric.gram[1])]
    vectors = [_wire(item) for item in (*metric.density_expressions(incoming), *metric.density_expressions(outgoing))]
    try:
        ends = [interval.lower.as_integer_ratio(), interval.upper.as_integer_ratio()]
    except (AttributeError, ValueError, OverflowError):
        ends = None
    if None in operands or None in vectors or ends is None:
        OUTCOMES["OUTSIDE_RATIONALS"] += 1
        return None
    matches, why = module.density_turn_certified(
        operands,
        metric.owner_orientation_sign,
        vectors[:2],
        vectors[2:],
        orientation is TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION,
        [(str(numerator), str(denominator)) for numerator, denominator in ends],
        [interval.lower_kind is IntervalEndpointKind.CLOSED, interval.upper_kind is IntervalEndpointKind.CLOSED],
    )
    OUTCOMES["CERTIFIED" if why is None else why] += 1
    return matches
