"""Contract projection of the chart owned by the native domain preparation."""

from __future__ import annotations

import json
from dataclasses import replace
from decimal import Decimal
from fractions import Fraction

from ..backend import domain_geometry_compute
from ..contracts.metric import (
    DevelopableBandChartCertificateV1,
    ExactPoint2V1,
    ExactRationalV1,
    ExactVector2V1,
)
from ..contracts.plan import (
    CHAIN_STRAIGHT_EVALUATION_GEOMETRY_BINDING_SCHEMA_V2,
    EVALUATION_GEOMETRY_BINDING_SCHEMA_V1,
    ChainStraightAssignmentDispositionV2,
    ChainStraightCapacityDeficitV2,
    ChainStraightEvaluationGeometryBindingLawV2,
    ChainStraightEvaluationGeometryBindingV2,
    ChainStraightInternalAssignmentV2,
    ChainStraightPhysicalChainBindingV2,
    ChainStraightVertexAuthorityRecordV2,
    ChainStraightVertexAuthorityV2,
    EvaluationGeometryBindingLawV1,
    EvaluationGeometryBindingV1,
    EvaluationGeometrySourceVertexV1,
)
from ..ids import PhysicalChainId, SourceVertexId
from ..validation import (
    validate_chain_straight_evaluation_geometry_binding,
    validate_evaluation_geometry_binding,
)
from .evaluation_geometry import (
    ChainStraightBindingDisplacementExceeded,
    EvaluationGeometryBindingInvalid,
    EvaluationGeometryRefinementBudgetExhausted,
    SourceDeclaredStraightChainIsNotLinear,
    SourceDeclaredStraightEndpointsCoincide,
    _expected_support_ids,
    _support_authority_matches,
)


def _wire(rational):
    return (str(Decimal(rational.numerator)), str(Decimal(rational.denominator)))


def _integer(value):
    # Python limits direct conversion of decimal strings above 4300 digits.
    return int(Decimal(value))


def _rational(value):
    return ExactRationalV1(_integer(value[0]), _integer(value[1]))


def _point(value):
    return ExactPoint2V1(_rational(value[0]), _rational(value[1]))


def _vector(value):
    return ExactVector2V1(_rational(value[0]), _rational(value[1]))


def _node(value):
    return _integer(value[0]), _integer(value[1])


def _authority(key, row):
    return ChainStraightVertexAuthorityRecordV2(
        source_vertex_id=SourceVertexId(key),
        authority=ChainStraightVertexAuthorityV2(row["authority"]),
        physical_chain_ids=frozenset(map(PhysicalChainId, row["physical_chain_ids"])),
        source_domain_coordinate=_point(row["source_domain_coordinate"]),
        base_bound_node=_node(row["base_bound_node"]),
        base_bound_coordinate=_point(row["base_bound_coordinate"]),
        assigned_refined_node=_node(row["assigned_refined_node"]),
        assigned_domain_coordinate=_point(row["assigned_domain_coordinate"]),
        exact_offset_from_source=_vector(row["exact_offset_from_source"]),
    )


def _assignment(chain, row):
    return ChainStraightInternalAssignmentV2(
        physical_chain_id=chain,
        ordinal=row["ordinal"],
        source_vertex_id=SourceVertexId(row["source_vertex_id"]),
        lower_k=_integer(row["lower_k"]),
        upper_k=_integer(row["upper_k"]),
        projection_k_gram=_rational(row["projection_k_gram"]),
        unconstrained_canonical_k=_integer(row["unconstrained_canonical_k"]),
        selected_k=_integer(row["selected_k"]),
        clamped=row["clamped"],
        disposition=ChainStraightAssignmentDispositionV2(row["disposition"]),
        assigned_refined_node=_node(row["assigned_refined_node"]),
        exact_offset_from_source=_vector(row["exact_offset_from_source"]),
        exact_gram_displacement_squared=_rational(row["exact_gram_displacement_squared"]),
        half_step_gram_squared_bound=_rational(row["half_step_gram_squared_bound"]),
        exact_longitudinal_displacement_k=_rational(row["exact_longitudinal_displacement_k"]),
        longitudinal_half_step_bound_k=_rational(row["longitudinal_half_step_bound_k"]),
    )


def _chain(key, row):
    chain = PhysicalChainId(key)
    return ChainStraightPhysicalChainBindingV2(
        physical_chain_id=chain,
        ordered_source_vertex_ids=tuple(map(SourceVertexId, row["ordered_source_vertex_ids"])),
        primitive_direction=_node(row["primitive_direction"]),
        base_start_node=_node(row["base_start_node"]),
        base_end_node=_node(row["base_end_node"]),
        base_endpoint_span_k=_integer(row["base_endpoint_span_k"]),
        refined_endpoint_span_k=_integer(row["refined_endpoint_span_k"]),
        internal_assignments=tuple(_assignment(chain, item) for item in row["internal_assignments"]),
    )


def _binding(reply, compilation, frame, scale):
    common = dict(
        source_revision=compilation.source_revision,
        patch_domain_id=compilation.plan_key.patch_domain_id,
        reference_metric_id=frame.reference_metric_id,
        bound_hidden_support_ids=frozenset(),
        source_vertex_coordinates=frozenset(
            EvaluationGeometrySourceVertexV1(SourceVertexId(key), _point(row))
            for key, row in reply["vertices"].items()
        ),
    )
    power = reply["power"]
    if power is None:
        return EvaluationGeometryBindingV1(
            schema_version=EVALUATION_GEOMETRY_BINDING_SCHEMA_V1,
            lattice_scale=scale,
            **common,
            binding_law=EvaluationGeometryBindingLawV1.EVALUATION_GEOMETRY_CHART_LATTICE_BOUND_V1,
        )
    return ChainStraightEvaluationGeometryBindingV2(
        schema_version=CHAIN_STRAIGHT_EVALUATION_GEOMETRY_BINDING_SCHEMA_V2,
        binding_law=ChainStraightEvaluationGeometryBindingLawV2.EVALUATION_GEOMETRY_CHART_LATTICE_BOUND_CHAIN_STRAIGHT_V2,
        base_lattice_scale=scale,
        refinement_power=power,
        lattice_scale=scale << power,
        **common,
        vertex_authorities=frozenset(_authority(key, row) for key, row in reply["authorities"].items()),
        straight_chain_bindings=frozenset(_chain(key, row) for key, row in reply["chains"].items()),
        previous_refinement_capacity_deficits=frozenset(
            ChainStraightCapacityDeficitV2(
                PhysicalChainId(key), **{name: _integer(n) for name, n in row.items()}
            )
            for key, row in reply["deficits"].items()
        ),
    )


class GeometryProjection:
    def __init__(self, receipt, compilation, frame, lattice, binding, residual):
        self.receipt = receipt
        self.snapshot = compilation.analysis_snapshot
        self.owner_patch_id = compilation.owner_patch_id
        self.frame = frame
        self.lattice = lattice
        self.binding = binding
        self.residual = residual
        self.validated = None
        self.validated_specs = None
        self.validated_certified = False
        self.points = None
        self.source_points = None
        self.support_bindings = {}
        self.support_segments = {}
        self.angular_fans = {}

    def matches(self, compilation, frame):
        return (
            frame is self.frame
            and compilation.analysis_snapshot is self.snapshot
            and compilation.source_revision == self.binding.source_revision
            and compilation.plan_key.patch_domain_id == self.binding.patch_domain_id
        )

    def verify(self, binding, compilation, require_certified):
        if (
            binding is self.validated
            and compilation.envelope_specs is self.validated_specs
            and (self.validated_certified or not require_certified)
        ):
            return True
        if type(binding) is not type(self.binding):
            if type(self.binding) is ChainStraightEvaluationGeometryBindingV2:
                raise EvaluationGeometryBindingInvalid(
                    "declared straight multi-vertex chain requires V2 binding"
                )
            raise EvaluationGeometryBindingInvalid("V2 binding is forbidden without declared straight chains")
        support_ids = _expected_support_ids(compilation)
        if not _support_authority_matches(binding, compilation, support_ids, require_certified):
            return False
        expected = replace(self.binding, bound_hidden_support_ids=support_ids)
        if binding != expected:
            return False
        validator = (
            validate_evaluation_geometry_binding
            if type(binding) is EvaluationGeometryBindingV1
            else validate_chain_straight_evaluation_geometry_binding
        )
        if validator(binding):
            return False
        self.validated = binding
        self.validated_specs = compilation.envelope_specs
        self.validated_certified = require_certified
        return True


def build(compilation, frame, lattice):
    matrix = frame.exact_gram_matrix
    facts = {
        "scale": str(Decimal(lattice.scale)),
        "magnitude_bound": lattice.magnitude_bound,
        "band": type(frame.planarity_certificate) is DevelopableBandChartCertificateV1,
        "gram": [_wire(v) for v in (matrix.m00, matrix.m01, matrix.m10, matrix.m11)],
        "points": {
            v.source_vertex_id.value: [_wire(v.domain_coordinate.x), _wire(v.domain_coordinate.y)]
            for v in frame.exact_source_vertex_coordinates
        },
    }
    # sorted keys: the points are a set, the request is the same bytes under any `PYTHONHASHSEED` (PREPARED_DOMAIN_WIRE_V1)
    receipt, response = domain_geometry_compute(json.dumps(facts, separators=(",", ":"), sort_keys=True).encode())
    reply = json.loads(response)
    if reply["outcome"] == "REFUSED":
        exceptions = (
            EvaluationGeometryBindingInvalid,
            EvaluationGeometryRefinementBudgetExhausted,
            SourceDeclaredStraightEndpointsCoincide,
            SourceDeclaredStraightChainIsNotLinear,
            ChainStraightBindingDisplacementExceeded,
        )
        exc = {kind.__name__: kind for kind in exceptions}[reply["code"]]
        raise exc(reply["detail"])
    if reply["outcome"] != "EXACT":
        raise ValueError("DOMAIN_GEOMETRY_RESPONSE_INVALID")
    residual = _rational(reply["residual"])
    return GeometryProjection(
        receipt,
        compilation,
        frame,
        lattice,
        _binding(reply, compilation, frame, lattice.scale),
        Fraction(residual.numerator, residual.denominator),
    )
