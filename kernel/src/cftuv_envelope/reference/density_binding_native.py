"""The Density binding check of a resident principal fan, decided by Rust (DENSITY_BINDINGS_NATIVE_V1).

`angular._angular_support_data_uncached` asks this module before `verify_huber_density_direction_bindings`. A fan whose
handle CERTIFIES that every check of `adaptive_density_fan.verify_legacy_density_bindings_factor_free` passes skips the SymPy
projection of its rays and the re-derivation of its B(w) winners; any other fan runs the frozen reference unchanged, so every
refusal keeps its name, its detail and its order. The answer of Rust is a filter that proves or yields
(`native/cftuv-domain-topology/src/supports/bindings.rs`); this module reads only the metric and the supplied certificates.

The native path is used only where the reference itself reads a resident fan (`angular_fan_native.owned_fan` with a handle),
with a wheel of `DENSITY_BINDINGS_SCHEMA == 2` (one of schema 1 does not yield on a root SymPy splits by Fermat) whose mirrored reference functions are the ones it was compared with
(`cftuv_native.cost.DENSITY_BINDINGS_FUNCTIONS`). Without them the module answers `False` and the reference decides alone.
"""

from __future__ import annotations

from collections import Counter

SCHEMA = 2
#: How many fans Rust certified and why the others were left to the reference (Rust's names, and `SUPPLIED_CERTIFICATE`,
#: `ORACLE_MOVED`, `FOREIGN_METRIC`); diagnostics and tests read it, nothing decides on it.
OUTCOMES: Counter = Counter()


def _module():
    from ..backend import _native

    try:
        module, _ = _native()
    except Exception:  # noqa: BLE001 - no extension: the reference decides
        return None
    return module if getattr(module, "DENSITY_BINDINGS_SCHEMA", None) == SCHEMA else None


def _wire(matrix) -> list[tuple[str, str]]:
    return [(str(entry.p), str(entry.q)) for row in matrix for entry in row]


def density_bindings_certified(metric, ideal, orientation, certificates, max_subturn_q: int) -> bool:
    """`True` when Rust proves that `verify_huber_density_direction_bindings(metric, ideal, orientation, certificates, q)`
    passes; `False` - the caller runs the reference."""

    from .angular_fan_native import ResidentFan

    handle = ideal.handle if type(ideal) is ResidentFan else None
    if handle is None or not hasattr(handle, "density_bindings"):
        return False
    module = _module()
    if module is None:
        return False
    if any(certificate is not None for certificate in certificates):
        OUTCOMES["SUPPLIED_CERTIFICATE"] += 1
        return False
    if not module.density_bindings_oracle_unchanged():
        OUTCOMES["ORACLE_MOVED"] += 1
        return False
    projected = ideal.metric
    if projected is not metric and (
        projected.gram != metric.gram or projected.owner_orientation_sign != metric.owner_orientation_sign
    ):
        # the rays would be projected in another chart than the one the check reads them in
        OUTCOMES["FOREIGN_METRIC"] += 1
        return False
    from .density_projective import _expected_orientation

    why = handle.density_bindings(
        _wire(metric.gram),
        _wire(metric.inverse_gram),
        metric.owner_orientation_sign,
        _expected_orientation(orientation),
        max_subturn_q,
        len(certificates),
    )
    OUTCOMES["CERTIFIED" if why is None else why] += 1
    return why is None
