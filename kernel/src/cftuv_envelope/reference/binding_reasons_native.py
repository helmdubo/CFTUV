"""Binding reasons of the evaluation geometry, decided by Rust on the resident charts (EVALUATION_BINDING_REASONS_NATIVE_V1).

`angular.verify_evaluation_direction_binding_reasons` asks this module, spec by spec, whether the native owner of both
charts CERTIFIES every check of `_verify_evaluation_binding_reasons` (the canonical count law, the source fan and its subturn
law, the reasons of each hidden ray). A certified spec skips the SymPy re-derivation of its source fan; any other spec runs
the frozen reference unchanged, so every refusal keeps its name, its detail and its order. The answer of Rust is a filter
that proves or yields (`native/cftuv-domain-topology/src/supports/reasons.rs`); this module only reads plan records.

The native path is used only where the reference itself reads the resident fans (`angular_fan_native.owned_fan`): a NATIVE
domain preparation, a Density-bounded chart, a wheel with `BINDING_REASONS_SCHEMA == 1`. Without them the module answers
`None` and the reference decides alone.
"""

from __future__ import annotations

import json

from .._density_policy import huber_density_value_contract
from .._canonical_angle import canonical_count_is_tight
from ..contracts.analysis import TurnOrientation
from ..contracts.envelopes import (
    AdaptiveDensityAngularEnvelopeSpecV2,
    AdaptiveMinimalRationalFanAuthorityV2,
    CanonicalRationalRotationFanAuthorityV1,
    CertifiedBoundHiddenSupportSpecV1,
    DirectionBindingReasonV1,
    EvaluationGeometryDirectionBindingCertificateV1,
    ZERO_SUPPORT_SELECTION_LAWS,
)
from ..contracts.request import AngularProfileSelectionPolicyId

SCHEMA = 1
#: Where the native replies are kept on the bound context (diagnostics and tests read them; nothing decides on them twice).
CACHE_KEY = "native-binding-reasons"


class NativeBindingReasons:
    """The native owner of one bound context and its unbound twin."""

    def __init__(self, context, source_context, owner):
        self.context = context
        self.source_context = source_context
        self.owner = owner

    def certified(self, spec, hidden_by_ordinal) -> bool:
        try:
            facts = _spec_facts(self.context, self.source_context, spec, hidden_by_ordinal)
        except Exception:  # noqa: BLE001 - the reference reads the same records and names whatever broke here
            facts = None
        if facts is None:
            reply = {"outcome": "DEFER", "why": "PLAN_RECORDS_OUTSIDE_THE_NATIVE_LAW", "rays": {}}
        else:
            from .support_directions_native import _call

            packet = json.dumps(facts, separators=(",", ":")).encode()
            reply = json.loads(_call(self.owner, "binding_reasons", packet))
        self.context.evaluation_noise_cache[(CACHE_KEY, spec.envelope_spec_id.value)] = reply
        return reply["outcome"] == "CERTIFIED"


def _owner(context, method):
    """The resident support owner of a Density-bounded context whose wheel answers `method`, else `None`."""

    from ..backend import _native

    view = context.native_support_view
    if view is None or not context._density_bounded():
        return None
    try:
        module, _ = _native()
    except Exception:  # noqa: BLE001 - no extension: the reference decides
        return None
    if getattr(module, "BINDING_REASONS_SCHEMA", None) != SCHEMA:
        return None
    owner = view.owner(context)
    return owner if callable(getattr(owner, method, None)) else None


def native_binding_reasons(context, source_context) -> NativeBindingReasons | None:
    """The native check of this bound context, or `None` when only the reference can answer."""

    owner = _owner(context, "binding_reasons")
    if owner is None or source_context.native_support_view is None:
        return None
    return NativeBindingReasons(context, source_context, owner)


def principal_subturn_feasible(context, relation, sector, count: int, q: int) -> bool | None:
    """`_density_ideal_is_subturn_feasible` of the principal fan `owned_fan` gave this context, decided by Rust.

    `None` - Rust yields (a tie outside the field of square roots, a sign within its margin, no resident fan): the caller
    asks the SymPy reference on the same fan.
    """

    from .angular_fan_native import _matches

    owner = _owner(context, "subturn_feasible")
    if owner is None:
        return None
    view = context.native_support_view
    first, last = sector.ordered_incident_chain_use_ids[0], sector.ordered_incident_chain_use_ids[-1]
    if not _matches(context, view, first) or not _matches(context, view, last):
        return None
    from .support_directions_native import _call

    orientation = 1 if sector.turn_orientation is TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION else -1
    source = context.compilation.evaluation_geometry_binding is None
    return _call(owner, "subturn_feasible", first.value, last.value, relation.source_vertex_id.value, source, count,
                 orientation, q)


def _ratio(value) -> list[str]:
    return [str(value.numerator), str(value.denominator)]


def _spec_facts(context, source_context, spec, hidden_by_ordinal):
    from .angular_fan_native import _matches
    from .evaluation_binding_noise import _corner_ids, canonical_noise_fact

    compilation = context.compilation
    selection = next(
        item for item in compilation.profile_selection_certificates if item.certificate_id == spec.selection_certificate_id
    )
    if selection.selection_policy_id is not AngularProfileSelectionPolicyId.HUBER_EMANATED_COUNT_DENSITY_A_V1:
        return None
    relation, sector = _corner_ids(context, spec)
    first, last = sector.ordered_incident_chain_use_ids[0], sector.ordered_incident_chain_use_ids[-1]
    for ctx in (context, source_context):
        if ctx.native_support_view is None or not ctx._density_bounded():
            return None
        if not _matches(ctx, ctx.native_support_view, first) or not _matches(ctx, ctx.native_support_view, last):
            return None
    count = spec.resolved_hidden_edge_count
    contract = huber_density_value_contract(selection.max_subturn_value_id)
    q = None if contract is None else contract[0]
    key = spec.envelope_spec_id.value
    restoration = next(
        (item for item in compilation.canonical_angle_restorations if item.selection_certificate_id == selection.certificate_id),
        None,
    )
    # `_verify_canonical_count_law` / `canonical_count_law_error`: the law reaches the canonical fan only when tight.
    count_law = None
    if contract is not None and selection.selection_law not in ZERO_SUPPORT_SELECTION_LAWS:
        fact = canonical_noise_fact(context, spec, selection)
        source_count = selection.resolved_hidden_edge_count
        if fact is not None and count <= source_count and canonical_count_is_tight(fact.canonical, source_count, q):
            count_law = {"canonical": _ratio(fact.canonical), "count": source_count}
    # The fan the bound context holds (`_canonical_subturn_fan_or_source` has already run on it).
    bound_canonical = None
    if context.canonical_subturn_fan.get(key):
        if restoration is not None:
            canonical = restoration.canonical_reflex_excess_over_pi
        else:
            fact = canonical_noise_fact(context, spec, selection)
            if fact is None:
                return None
            canonical = fact.canonical
        bound_canonical = _ratio(canonical)
    if type(spec) is AdaptiveDensityAngularEnvelopeSpecV2:
        # `_verify_evaluation_subturn_count_lift`: a lift is proven by the reference; without one the count is the selector's.
        if spec.evaluation_subturn_count_lift is not None or count != selection.resolved_hidden_edge_count:
            return None
        authority = spec.direction_fan_authority
        if type(authority) is CanonicalRationalRotationFanAuthorityV1:
            reasons = {"kind": "canonical_rays"}
        elif type(authority) is AdaptiveMinimalRationalFanAuthorityV2:
            if any(item is not None and type(item) is not DirectionBindingReasonV1 for item in authority.binding_reasons):
                return None
            reasons = {"kind": "adaptive",
                       "reasons": [None if item is None else item.value for item in authority.binding_reasons]}
        else:
            return None
    else:
        bound = []
        for ordinal in range(1, count + 1):
            support = hidden_by_ordinal[ordinal]
            if type(support) is not CertifiedBoundHiddenSupportSpecV1:
                continue
            certificate = support.direction_binding
            if (type(certificate) is not EvaluationGeometryDirectionBindingCertificateV1
                    or type(certificate.binding_reason) is not DirectionBindingReasonV1):
                return None
            bound.append([ordinal, certificate.binding_reason.value])
        reasons = {"kind": "plain", "bound": bound}
    source_compilation = source_context.compilation
    return {
        "first": first.value,
        "last": last.value,
        "anchor": relation.source_vertex_id.value,
        "orientation": 1 if sector.turn_orientation is TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION else -1,
        "count": count,
        "q": q,
        "source_authority": any(
            item.envelope_spec_id == spec.envelope_spec_id for item in source_compilation.canonical_subturn_fan_authorities
        ),
        "source_restoration": any(
            item.selection_certificate_id == selection.certificate_id for item in source_compilation.canonical_angle_restorations
        ),
        "bound_canonical": bound_canonical,
        "count_law": count_law,
        "reasons": reasons,
    }
