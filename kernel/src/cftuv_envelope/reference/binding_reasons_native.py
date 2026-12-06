"""Binding reasons of the evaluation geometry, decided by Rust on the resident charts (EVALUATION_BINDING_REASONS_NATIVE_V1).

`angular.verify_evaluation_direction_binding_reasons` asks this module, spec by spec, whether the native owner of both
charts CERTIFIES every check of `_verify_evaluation_binding_reasons` (the canonical count law, the source fan and its subturn
law, the reasons of each hidden ray). A certified spec skips the SymPy re-derivation of its source fan; any other spec runs
the frozen reference unchanged, so every refusal keeps its name, its detail and its order. The answer of Rust is a filter
that proves or yields (`native/cftuv-domain-topology/src/supports/reasons.rs`); this module only reads plan records.

The native path is used only where the reference itself reads the resident fans (`angular_fan_native.owned_fan`): a NATIVE
domain preparation, a Density-bounded chart, a wheel with `BINDING_REASONS_SCHEMA` 1 or 2. Without them the module answers
`None` and the reference decides alone.

EVALUATION_SUBTURN_LIFT_NATIVE_V1 (schema 2): a strict evaluation subturn-count lift (`EVALUATION_GEOMETRY_SUBTURN_COUNT_LIFTED_V1`)
is checked here on its record alone, with the reference's own words (`_strict_lift`), and its turn witness is read by Rust on the
bound chart. The canonical-limit and exact-limit lifts, a moved reference (`cftuv_native.binding_lift_oracle_unchanged`) and a
schema-1 wheel leave a lifted spec to the reference.
"""

from __future__ import annotations

import json

from .._density_policy import EVALUATION_SUBTURN_LIFT_PREDICATES, huber_density_value_contract
from .._canonical_angle import canonical_count_is_tight
from ..contracts.analysis import TurnOrientation
from ..contracts.envelopes import (
    AdaptiveDensityAngularEnvelopeSpecV2,
    AdaptiveMinimalRationalFanAuthorityV2,
    CanonicalRationalRotationFanAuthorityV1,
    CertifiedBoundHiddenSupportSpecV1,
    DirectionBindingReasonV1,
    EvaluationGeometryDirectionBindingCertificateV1,
    EvaluationGeometrySubturnCountLiftLawV1,
    EvaluationGeometrySubturnCountLiftV1,
    ExactTurnSignV1,
    ZERO_SUPPORT_SELECTION_LAWS,
)
from ..contracts.request import AngularProfileSelectionPolicyId
from ..numeric import ExactRatioV1

#: The wheel schemas this module speaks: 1 without lifts, 2 with the turn witness of a strict lift.
SCHEMAS = (1, 2)
LIFT_SCHEMA = 2
#: Where the native replies are kept on the bound context (diagnostics and tests read them; nothing decides on them twice).
CACHE_KEY = "native-binding-reasons"


class NativeBindingReasons:
    """The native owner of one bound context and its unbound twin."""

    def __init__(self, context, source_context, owner, lifts: bool = False):
        self.context = context
        self.source_context = source_context
        self.owner = owner
        #: Whether a strict lift is sent with its witness (a schema-2 wheel and an unmoved reference).
        self.lifts = lifts

    def certified(self, spec, hidden_by_ordinal) -> bool:
        try:
            facts = _spec_facts(self.context, self.source_context, spec, hidden_by_ordinal, self.lifts)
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
    if getattr(module, "BINDING_REASONS_SCHEMA", None) not in SCHEMAS:
        return None
    owner = view.owner(context)
    return owner if callable(getattr(owner, method, None)) else None


def native_binding_reasons(context, source_context) -> NativeBindingReasons | None:
    """The native check of this bound context, or `None` when only the reference can answer."""

    owner = _owner(context, "binding_reasons")
    if owner is None or source_context.native_support_view is None:
        return None
    from ..backend import _native

    module, _ = _native()
    unchanged = getattr(module, "binding_lift_oracle_unchanged", None)
    lifts = getattr(module, "BINDING_REASONS_SCHEMA", None) == LIFT_SCHEMA and unchanged is not None and unchanged()
    return NativeBindingReasons(context, source_context, owner, lifts)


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


def _strict_lift(spec, selection):
    """`_verify_evaluation_subturn_count_lift` of a strict lift up to its turn witness: the checks of the record alone, word for word
    (`cost.BINDING_LIFT_FUNCTIONS` pins the reference they copy). `None` when one fails, when the law is another or the turn is a right
    angle: the reference then decides and names it. Otherwise the witness Rust compares with the bound chart's turn."""

    from .angular import _lift_count_is_feasible

    lift = spec.evaluation_subturn_count_lift
    q_contract = huber_density_value_contract(selection.max_subturn_value_id)
    if (
        type(lift) is not EvaluationGeometrySubturnCountLiftV1
        or lift.lift_law not in EVALUATION_SUBTURN_LIFT_PREDICATES
        or q_contract is None
        or lift.source_selection_certificate_id != selection.certificate_id
        or lift.source_hidden_edge_count != selection.resolved_hidden_edge_count
        or lift.effective_hidden_edge_count != spec.resolved_hidden_edge_count
        or lift.max_subturn_q != q_contract[0]
        or lift.effective_hidden_edge_count <= lift.source_hidden_edge_count
        or any(
            type(value) is not int
            for value in (
                lift.source_hidden_edge_count,
                lift.effective_hidden_edge_count,
                lift.max_subturn_q,
                lift.minimality_predecessor_hidden_edge_count,
            )
        )
        or lift.minimality_predecessor_hidden_edge_count != lift.effective_hidden_edge_count - 1
        or lift.proven_predicates != EVALUATION_SUBTURN_LIFT_PREDICATES[lift.lift_law]
        or type(lift.evaluation_turn_sign) is not ExactTurnSignV1
        or type(lift.evaluation_turn_cosine_squared) is not ExactRatioV1
        or type(lift.evaluation_turn_cosine_squared.numerator) is not int
        or type(lift.evaluation_turn_cosine_squared.denominator) is not int
    ):
        return None
    if not _lift_count_is_feasible(lift, lift.effective_hidden_edge_count):
        return None
    if lift.lift_law is not EvaluationGeometrySubturnCountLiftLawV1.EVALUATION_GEOMETRY_SUBTURN_COUNT_LIFTED_V1:
        return None
    for count in (lift.source_hidden_edge_count, lift.minimality_predecessor_hidden_edge_count):
        if _lift_count_is_feasible(lift, count):
            return None
    sign = {ExactTurnSignV1.POSITIVE: 1, ExactTurnSignV1.NEGATIVE: -1}.get(lift.evaluation_turn_sign)
    if sign is None:
        return None
    ratio = lift.evaluation_turn_cosine_squared
    return {"sign": sign, "cosine_squared": [str(ratio.numerator), str(ratio.denominator)]}


def _spec_facts(context, source_context, spec, hidden_by_ordinal, lifts: bool = False):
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
    lift = None
    if type(spec) is AdaptiveDensityAngularEnvelopeSpecV2:
        # `_verify_evaluation_subturn_count_lift`: without a lift the count is the selector's; a strict lift is checked on its record
        # here and on the bound chart's turn in Rust; any other lift is proven by the reference.
        if spec.evaluation_subturn_count_lift is None:
            if count != selection.resolved_hidden_edge_count:
                return None
        else:
            lift = _strict_lift(spec, selection) if lifts else None
            if lift is None:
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
    facts = {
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
    if lift is not None:
        facts["lift"] = lift
    return facts
