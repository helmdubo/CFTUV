"""Pack validated snapshot facts and restore the structural source records returned by Rust."""

from __future__ import annotations

import json
from decimal import Decimal
from fractions import Fraction

from .._canonical_angle import CanonicalAngleRestorationV1
from ..contracts.analysis import (
    CertifiedReflexAngleMeasureV1,
    DeclaredRoutePairsTopologyV1,
    TJunctionRouteTopologyV1,
    UnavailableJunctionRouteTopologyV1,
    XJunctionRouteTopologyV1,
    YJunctionRouteTopologyV1,
)
from ..contracts.envelopes import (
    AdmissibilityUpperBound,
    AngularRegressionFixtureId,
    CanonicalReflexAngleRelationV1,
    CapClosureLawId,
    CapEnvelopeSpec,
    EffectiveAlphaBindingKind,
    ExactTwoPiHandling,
    HuberDensitySelectionIntervalCertificateV1,
    IntervalBoundKind,
    JunctionEnvelopeSpec,
    JunctionSupportLawId,
    MinimalityLowerBound,
    MixedAlphaPolicy,
    SelectionIntervalCertificateV1,
    SelectionLaw,
    StationModelId,
    StripEnvelopeSpec,
    StripSupportLawId,
    TerminalInterfacePolicy,
    TransverseModelId,
)
from ..contracts.plan import (
    ActiveIntervalModel,
    BranchCountPolicy,
    CapacityReason,
    FrontComponentV1,
    FrontLifecycle,
    FrontTerminalOutcome,
)
from ..contracts.seeds import (
    CapSeedV1,
    EndpointRole,
    FrontSeedV1,
    JunctionProjectionRole,
    JunctionSeedV1,
)
from ..ids import (
    CapSeedId,
    ChainUseId,
    CornerRelationId,
    CornerSeedId,
    EnvelopeSpecId,
    FrontComponentId,
    FrontSeedId,
    JunctionRelationId,
    JunctionSeedId,
    LineageId,
    OwnerSectorId,
    PatchId,
    PerPatchProjectionId,
    RoutePairingId,
    SelectionCertificateId,
    SharedSemanticAnchorId,
    SourceVertexId,
    TerminalRelationId,
)
from .contracts import ReferenceOutcome
from .provenance import make_reference_provenance
from .source_plan_records import (
    AngularSource,
    ResolvedAngularProfileSelection,
    SourceDeclarations,
)


def _values(ids):
    return [item.value for item in ids]


def _sorted_values(ids):
    """The values of an id SET in canonical order: the facts are the same bytes under any `PYTHONHASHSEED` (PREPARED_DOMAIN_WIRE_V1 stores them)."""

    return sorted(item.value for item in ids)


def _id(row):
    return row["id"]


def _junction(relation):
    topology = relation.route_topology
    if isinstance(topology, TJunctionRouteTopologyV1):
        kind, pairs = "T", [topology.through_route_pair]
    else:
        kind = {
            XJunctionRouteTopologyV1: "X",
            YJunctionRouteTopologyV1: "Y",
            DeclaredRoutePairsTopologyV1: "DECLARED",
            UnavailableJunctionRouteTopologyV1: "UNAVAILABLE",
        }.get(type(topology), "OTHER")
        pairs = getattr(topology, "route_pairs", ())
    anchor = relation.shared_semantic_anchor_id
    return {
        "id": relation.junction_relation_id.value,
        "vertex": relation.source_vertex_id.value,
        "kind": relation.relation_kind.value,
        "anchor": anchor.value if anchor is not None else None,
        "route_kind": kind,
        "route_pairs": sorted(pair.route_pairing_id.value for pair in pairs),
        "uses": _values(relation.incident_chain_use_ids),
    }


def _angle_wire(measure):
    if not isinstance(measure, CertifiedReflexAngleMeasureV1):
        return None
    interval = measure.reflex_excess_over_pi
    # Decimal preserves arbitrarily long integer spellings even under CPython's int-to-str digit limit.
    return {
        "lower": [str(Decimal(n)) for n in interval.lower.as_integer_ratio()],
        "upper": [str(Decimal(n)) for n in interval.upper.as_integer_ratio()],
        "lower_kind": interval.lower_kind.value,
        "upper_kind": interval.upper_kind.value,
    }


def compile_domain_sources(snapshot, request, domain):
    from ..backend import domain_plan_compute

    angles = {
        c.certificate_id: c.measure_payload for c in snapshot.reflex_angle_certificates
    }
    facts = {
        "profile_policy": request.angular_profile_selection_policy_id.value,
        "max_subturn": request.max_subturn_value_id.value,
        "request": request.decal_request_id.value,
        "domain": None if domain is None else domain.value,
        "selected": _sorted_values(request.selected_chain_use_ids),
        "domains": {
            d.patch_domain_id.value: {
                "owner": d.owner_patch_id.value,
                "sectors": sorted(
                    [s.chain_use_id.value, s.owner_sector_id.value] for s in d.sectors
                ),
            }
            for d in snapshot.patch_domains
        },
        "uses": {
            u.chain_use_id.value: {
                "domain": u.patch_domain_id.value,
                "chain": u.physical_chain_id.value,
                "orientation": u.orientation.value,
                "launch": u.launch_locus.boundary_constraint_id.value,
            }
            for u in snapshot.chain_uses
        },
        "chains": {
            c.physical_chain_id.value: {
                "vertices": _values(c.ordered_source_vertex_ids),
                "edges": _values(c.ordered_physical_edge_ids),
                "lineage": _sorted_values(c.source_lineage),
                "closed": c.is_closed,
            }
            for c in snapshot.physical_chains
        },
        "corners": sorted(
            (
                {
                    "id": c.corner_relation_id.value,
                    "vertex": c.source_vertex_id.value,
                    "sector": c.owner_sector_id.value,
                    "angle": _angle_wire(angles.get(c.reflex_angle_certificate_id)),
                }
                for c in snapshot.corner_relations
            ),
            key=_id,
        ),
        "angular_sectors": {
            s.owner_sector_id.value: {
                "domain": s.patch_domain_id.value,
                "uses": _values(s.ordered_incident_chain_use_ids),
            }
            for s in snapshot.angular_owner_sectors
        },
        "junctions": sorted((_junction(relation) for relation in snapshot.junction_relations), key=_id),
        "terminals": sorted(
            (
                {
                    "id": t.terminal_relation_id.value,
                    "domain": t.patch_domain_id.value,
                    "use_id": t.chain_use_id.value,
                    "vertex": t.source_vertex_id.value,
                }
                for t in snapshot.terminal_relations
            ),
            key=_id,
        ),
    }
    # The snapshot's collections are sets: their lists are sorted above and the keys of every object here, so the request is the same bytes
    # under any `PYTHONHASHSEED` (the wire of a prepared domain carries it: PREPARED_DOMAIN_WIRE_V1).
    return json.loads(
        domain_plan_compute(json.dumps(facts, separators=(",", ":"), sort_keys=True).encode("utf-8"))
    )


def _provenance(spec, domain, row, uses, constraints=()):
    return make_reference_provenance(
        envelope_spec_ids=frozenset({spec.value}),
        physical_edge_ids=frozenset(row["edges"]),
        chain_use_ids=frozenset(uses),
        patch_domain_ids=frozenset({domain.value}),
        boundary_constraint_ids=frozenset(constraints),
        lineage_ids=frozenset(row["lineage"]),
    )


def _restore_front(graph, row, request, domain, owner):
    use, sector = ChainUseId(row["use_id"]), OwnerSectorId(row["sector"])
    seed, component, strip = (
        FrontSeedId(row["seed"]),
        FrontComponentId(row["component"]),
        EnvelopeSpecId(row["strip"]),
    )
    graph.seeds.add(
        FrontSeedV1(
            seed_id=seed,
            decal_request_id=request.decal_request_id,
            patch_domain_id=domain,
            chain_use_id=use,
            owner_patch_id=owner,
            sector_ids=frozenset({sector}),
        )
    )
    graph.components.add(
        FrontComponentV1(
            front_component_id=component,
            decal_request_id=request.decal_request_id,
            patch_domain_id=domain,
            front_seed_id=seed,
            chain_use_id=use,
            owner_patch_id=owner,
            sector_id=sector,
            active_interval_model=ActiveIntervalModel.CONTINUOUS_INTERVAL_SET,
            initial_branch_count=1,
            branch_count_policy=BranchCountPolicy.NON_INCREASING,
            lifecycle=FrontLifecycle.COMPILE_TRACKED,
            front_reading_ids=frozenset(),
            requested_alpha=request.requested_alpha,
            effective_alpha=request.requested_alpha,
            capacity_reason=CapacityReason.NONE,
            terminal_outcome=FrontTerminalOutcome.NONE,
        )
    )
    graph.specs.add(
        StripEnvelopeSpec(
            envelope_spec_id=strip,
            source_seed_id=seed,
            decal_request_id=request.decal_request_id,
            patch_domain_id=domain,
            source_lineage_ids=frozenset(map(LineageId, row["lineage"])),
            front_component_ids=frozenset({component}),
            support_law_id=StripSupportLawId.PLANAR_LINEAR_NORMAL_OFFSET_V1,
            station_model_id=StationModelId.SEMANTIC_CHAIN_USE_S,
            transverse_model_id=TransverseModelId.SIGNED_OWNER_INTERIOR_R,
            terminal_interface_spec_ids=frozenset(
                map(EnvelopeSpecId, row["interfaces"])
            ),
            terminal_interface_policy=TerminalInterfacePolicy.REFERENCED_ENVELOPE_SPECS,
        )
    )
    graph.provenance[strip] = _provenance(
        strip, domain, row, [use.value], [row["launch"]]
    )


def _restore_junction(graph, row, request, domain, owner):
    relation = JunctionRelationId(row["id"])
    seed, spec = JunctionSeedId(row["seed"]), EnvelopeSpecId(row["spec"])
    anchor = (
        SharedSemanticAnchorId(row["anchor"]) if row["anchor"] is not None else None
    )
    graph.seeds.add(
        JunctionSeedV1(
            seed_id=seed,
            decal_request_id=request.decal_request_id,
            patch_domain_id=domain,
            source_relation_id=relation,
            owner_patch_id=owner,
            incident_chain_use_ids=frozenset(map(ChainUseId, row["uses"])),
            projection_role=JunctionProjectionRole(row["projection_role"]),
            shared_semantic_anchor_id=anchor,
        )
    )
    graph.specs.add(
        JunctionEnvelopeSpec(
            envelope_spec_id=spec,
            source_seed_id=seed,
            decal_request_id=request.decal_request_id,
            patch_domain_id=domain,
            source_lineage_ids=frozenset(map(LineageId, row["lineage"])),
            source_relation_id=relation,
            incident_front_component_ids=frozenset(
                map(FrontComponentId, row["components"])
            ),
            support_law_id=JunctionSupportLawId.DECLARED_JUNCTION_RELATION_SUPPORTS_V1,
            route_pairing_ids=frozenset(map(RoutePairingId, row["route_pairs"])),
            shared_semantic_anchor_id=anchor,
            per_patch_projection_id=PerPatchProjectionId(row["projection"])
            if row["projection"] is not None
            else None,
            mixed_alpha_policy=MixedAlphaPolicy.INCIDENT_EFFECTIVE_ALPHA_VECTOR,
        )
    )
    graph.provenance[spec] = _provenance(spec, domain, row, row["uses"])


def _restore_cap(graph, row, request, domain, owner):
    use, vertex = ChainUseId(row["use_id"]), SourceVertexId(row["vertex"])
    role, seed, spec = (
        EndpointRole(row["role"]),
        CapSeedId(row["seed"]),
        EnvelopeSpecId(row["spec"]),
    )
    terminal = (
        TerminalRelationId(row["terminal"]) if row["terminal"] is not None else None
    )
    graph.seeds.add(
        CapSeedV1(
            seed_id=seed,
            decal_request_id=request.decal_request_id,
            patch_domain_id=domain,
            source_vertex_id=vertex,
            terminal_relation_id=terminal,
            chain_use_id=use,
            owner_patch_id=owner,
            endpoint_role=role,
        )
    )
    graph.specs.add(
        CapEnvelopeSpec(
            envelope_spec_id=spec,
            source_seed_id=seed,
            decal_request_id=request.decal_request_id,
            patch_domain_id=domain,
            source_lineage_ids=frozenset(map(LineageId, row["lineage"])),
            physical_terminal_source_vertex_id=vertex,
            terminal_relation_id=terminal,
            incident_chain_use_id=use,
            incident_strip_spec_id=EnvelopeSpecId(row["strip"]),
            closure_law_id=CapClosureLawId.PHYSICAL_TERMINAL_LINEAR_CLOSURE_V1,
            endpoint_role=role,
            station_law=StationModelId.CONSTANT_PHYSICAL_ENDPOINT_S,
            effective_alpha_binding=EffectiveAlphaBindingKind.INCIDENT_STRIP_EFFECTIVE_ALPHA,
            exact_two_pi_handling=ExactTwoPiHandling.TERMINAL_OR_JUNCTION_NEVER_ANGULAR_PROFILE,
        )
    )
    graph.provenance[spec] = _provenance(spec, domain, row, [use.value])


def _ratio(pair):
    numerator, denominator = pair
    return Fraction(int(Decimal(numerator)), int(Decimal(denominator)))


def _restore_profile(profile):
    if profile is None:
        return None
    proof = profile["interval_certificate"]
    lower = IntervalBoundKind(proof["lower_bound_kind"])
    upper = IntervalBoundKind(proof["upper_bound_kind"])
    if "q" in proof:
        certificate = HuberDensitySelectionIntervalCertificateV1(
            proof["q"],
            proof["bucket_c"],
            lower,
            proof["lower_bound_numerator"],
            upper,
            proof["upper_bound_numerator"],
        )
    else:
        certificate = SelectionIntervalCertificateV1(
            lower, proof["lower_bound_integer"], upper, proof["upper_bound_integer"]
        )
    raw_restoration = profile["canonical_restoration"]
    restoration = None
    if raw_restoration is not None:
        restoration = CanonicalAngleRestorationV1(
            CanonicalReflexAngleRelationV1(raw_restoration["relation"]),
            _ratio(raw_restoration["canonical_excess_over_pi"]),
            _ratio(raw_restoration["deviation_upper_bound_radians"]),
        )
    fixture = profile["regression_fixture_id"]
    return ResolvedAngularProfileSelection(
        hidden_count=profile["hidden_count"],
        selection_law=SelectionLaw(profile["selection_law"]),
        minimality_lower_bound=MinimalityLowerBound(profile["minimality_lower_bound"]),
        admissibility_upper_bound=AdmissibilityUpperBound(
            profile["admissibility_upper_bound"]
        ),
        interval_certificate=certificate,
        regression_fixture_id=AngularRegressionFixtureId(fixture)
        if fixture is not None
        else None,
        canonical_restoration=restoration,
    )


def _restore_corners(snapshot, rows):
    relations = {r.corner_relation_id: r for r in snapshot.corner_relations}
    sectors = {s.owner_sector_id: s for s in snapshot.angular_owner_sectors}
    for row in rows:
        relation = relations[CornerRelationId(row["id"])]
        yield AngularSource(
            relation=relation,
            sector=sectors[relation.owner_sector_id],
            selection_id=SelectionCertificateId(row["selection"]),
            seed_id=CornerSeedId(row["seed"]),
            spec_id=EnvelopeSpecId(row["spec"]),
            uses=tuple(map(ChainUseId, row["uses"])),
            components=tuple(map(FrontComponentId, row["components"])),
            lineage=frozenset(map(LineageId, row["lineage"])),
            edges=frozenset(row["edges"]),
            profile=_restore_profile(row["profile"]),
        )


def native_source_graph(
    snapshot, request, domain, plan, uses_by_id, chains_by_id, declare_angular, fail
):
    if plan["front_error"] is not None:
        err = plan["front_error"]
        return fail(ReferenceOutcome(err["outcome"]), err["detail"])
    graph = SourceDeclarations()
    domain_id, owner = domain.patch_domain_id, PatchId(plan["owner"])
    for row in plan["fronts"]:
        _restore_front(graph, row, request, domain_id, owner)
    failure = declare_angular(
        snapshot,
        request,
        domain,
        uses_by_id,
        chains_by_id,
        _restore_corners(snapshot, plan["corners"]),
        graph,
        profiles_compiled=True,
    )
    if failure is not None:
        return failure
    if plan["junction_error"] is not None:
        err = plan["junction_error"]
        return fail(ReferenceOutcome(err["outcome"]), err["detail"])
    for row in plan["junctions"]:
        _restore_junction(graph, row, request, domain_id, owner)
    for row in plan["caps"]:
        _restore_cap(graph, row, request, domain_id, owner)
    return graph
