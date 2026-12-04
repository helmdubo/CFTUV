"""Frozen Python structural compiler for differential evaluation of the native source plan."""

from dataclasses import dataclass, field

from ..contracts.analysis import (
    DeclaredRoutePairsTopologyV1,
    JunctionRelationKind,
    PhysicalChainV1,
    TJunctionRouteTopologyV1,
    UnavailableJunctionRouteTopologyV1,
    XJunctionRouteTopologyV1,
    YJunctionRouteTopologyV1,
)
from ..contracts.envelopes import (
    CapClosureLawId,
    CapEnvelopeSpec,
    EffectiveAlphaBindingKind,
    ExactTwoPiHandling,
    JunctionEnvelopeSpec,
    JunctionSupportLawId,
    MixedAlphaPolicy,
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
    CornerSeedId,
    EnvelopeSpecId,
    FrontComponentId,
    FrontSeedId,
    JunctionSeedId,
    PerPatchProjectionId,
    SelectionCertificateId,
)
from .common import stable_id
from .contracts import ReferenceCompileResultV1, ReferenceOutcome
from .provenance import make_reference_provenance
from .source_plan_records import AngularSource, SourceDeclarations


def _route_pair_ids(topology) -> frozenset:
    if isinstance(topology, TJunctionRouteTopologyV1):
        return frozenset({topology.through_route_pair.route_pairing_id})
    if isinstance(
        topology,
        (
            XJunctionRouteTopologyV1,
            YJunctionRouteTopologyV1,
            DeclaredRoutePairsTopologyV1,
        ),
    ):
        return frozenset(pair.route_pairing_id for pair in topology.route_pairs)
    return frozenset()


def _physical_endpoint_order(chain_use, chain) -> tuple:
    vertices = chain.ordered_source_vertex_ids
    if not vertices:
        return ()
    if chain_use.orientation.value == "B_START_TO_END":
        vertices = tuple(reversed(vertices))
    return vertices[0], vertices[-1]


def python_domain_selection(snapshot, request, patch_domain_id, uses_by_id, fail):
    selected_uses = [uses_by_id[item] for item in request.selected_chain_use_ids]
    if frozenset(item.chain_use_id for item in selected_uses) != (
        request.selected_chain_use_ids
    ):
        return fail(
            ReferenceOutcome.REFERENCE_INPUT_CONTRACT_INVALID,
            "selected ChainUse resolution must be total and exact",
        )
    domain_ids = {item.patch_domain_id for item in selected_uses}
    if patch_domain_id is None:
        if len(domain_ids) != 1:
            return fail(
                ReferenceOutcome.REFERENCE_PATCH_DOMAIN_SELECTION_REQUIRED,
                "request spans multiple PatchDomains; select one explicit plan key",
            )
        patch_domain_id = next(iter(domain_ids))
    if patch_domain_id not in domain_ids:
        return fail(
            ReferenceOutcome.REFERENCE_PATCH_DOMAIN_SELECTION_REQUIRED,
            "selected PatchDomain has no selected ChainUse",
        )

    domain = next(
        (
            item
            for item in snapshot.patch_domains
            if item.patch_domain_id == patch_domain_id
        ),
        None,
    )
    if domain is None:
        return fail(
            ReferenceOutcome.REFERENCE_PATCH_DOMAIN_SELECTION_REQUIRED,
            "selected PatchDomain is absent from AnalysisSnapshotV1",
        )
    return domain, selected_uses


@dataclass(slots=True)
class _StripSource:
    chain: PhysicalChainV1
    seed: FrontSeedId
    component: FrontComponentId
    spec: EnvelopeSpecId
    interfaces: set[EnvelopeSpecId] = field(default_factory=set)


def _python_corners(snapshot, request, domain, fronts):
    owner_sectors = {
        item.owner_sector_id: item for item in snapshot.angular_owner_sectors
    }
    for relation in sorted(
        snapshot.corner_relations, key=lambda item: item.corner_relation_id.value
    ):
        sector = owner_sectors.get(relation.owner_sector_id)
        if sector is None or sector.patch_domain_id != domain.patch_domain_id:
            continue
        if not frozenset(sector.ordered_incident_chain_use_ids).issubset(fronts):
            continue
        uses = sector.ordered_incident_chain_use_ids
        chains = [fronts[use].chain for use in uses]
        spec_id = EnvelopeSpecId(
            stable_id(
                "angular-spec", request.decal_request_id, relation.corner_relation_id
            )
        )
        for use in uses:
            fronts[use].interfaces.add(spec_id)
        yield AngularSource(
            relation=relation,
            sector=sector,
            selection_id=SelectionCertificateId(
                stable_id(
                    "profile-selection",
                    request.decal_request_id,
                    relation.corner_relation_id,
                )
            ),
            seed_id=CornerSeedId(
                stable_id(
                    "corner-seed", request.decal_request_id, relation.corner_relation_id
                )
            ),
            spec_id=spec_id,
            uses=uses,
            components=tuple(fronts[use].component for use in uses),
            lineage=frozenset(
                item for chain in chains for item in chain.source_lineage
            ),
            edges=frozenset(
                item.value
                for chain in chains
                for item in chain.ordered_physical_edge_ids
            ),
        )


def _python_fronts(request, domain, local_uses, chains_by_id, graph, fail):
    patch_domain_id = domain.patch_domain_id
    fronts = {}
    sectors_by_use = {}
    for sector in domain.sectors:
        sectors_by_use.setdefault(sector.chain_use_id, []).append(sector)

    for chain_use in local_uses:
        sectors = sorted(
            sectors_by_use.get(chain_use.chain_use_id, ()),
            key=lambda item: item.owner_sector_id.value,
        )
        if not sectors:
            return fail(
                ReferenceOutcome.PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED,
                f"ChainUse {chain_use.chain_use_id} has no analysis-proven owner sector",
            )
        if len(sectors) != 1:
            return fail(
                ReferenceOutcome.REFERENCE_MULTISECTOR_CHAIN_USE_UNSUPPORTED,
                "planar reference v1 requires exactly one analysis-proven "
                f"OwnerSector per ChainUse; {chain_use.chain_use_id} has {len(sectors)}",
            )
        sector = sectors[0]
        front_seed_id = FrontSeedId(
            stable_id(
                "front-seed",
                request.decal_request_id,
                patch_domain_id,
                chain_use.chain_use_id,
            )
        )
        seed = FrontSeedV1(
            seed_id=front_seed_id,
            decal_request_id=request.decal_request_id,
            patch_domain_id=patch_domain_id,
            chain_use_id=chain_use.chain_use_id,
            owner_patch_id=domain.owner_patch_id,
            sector_ids=frozenset({sector.owner_sector_id}),
        )
        graph.seeds.add(seed)
        component_id = FrontComponentId(
            stable_id("front-component", front_seed_id, sector.owner_sector_id)
        )
        component = FrontComponentV1(
            front_component_id=component_id,
            decal_request_id=request.decal_request_id,
            patch_domain_id=patch_domain_id,
            front_seed_id=front_seed_id,
            chain_use_id=chain_use.chain_use_id,
            owner_patch_id=domain.owner_patch_id,
            sector_id=sector.owner_sector_id,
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
        graph.components.add(component)
        strip_id = EnvelopeSpecId(
            stable_id(
                "strip-spec",
                request.decal_request_id,
                patch_domain_id,
                chain_use.chain_use_id,
            )
        )
        chain = chains_by_id[chain_use.physical_chain_id]
        graph.provenance[strip_id] = make_reference_provenance(
            envelope_spec_ids=frozenset({strip_id.value}),
            physical_edge_ids=frozenset(
                item.value for item in chain.ordered_physical_edge_ids
            ),
            chain_use_ids=frozenset({chain_use.chain_use_id.value}),
            patch_domain_ids=frozenset({patch_domain_id.value}),
            boundary_constraint_ids=frozenset(
                {chain_use.launch_locus.boundary_constraint_id.value}
            ),
            lineage_ids=frozenset(item.value for item in chain.source_lineage),
        )
        fronts[chain_use.chain_use_id] = _StripSource(
            chain, front_seed_id, component_id, strip_id
        )
    return fronts


def _python_junctions(snapshot, request, domain, fronts, graph, fail):
    patch_domain_id = domain.patch_domain_id
    junction_vertices = set()
    for relation in sorted(
        snapshot.junction_relations, key=lambda item: item.junction_relation_id.value
    ):
        local_incident = frozenset(
            item for item in relation.incident_chain_use_ids if item in fronts
        )
        if not local_incident:
            continue
        junction_vertices.add(relation.source_vertex_id)
        if isinstance(relation.route_topology, UnavailableJunctionRouteTopologyV1):
            return fail(
                ReferenceOutcome.JUNCTION_ROUTE_PAIRING_REQUIRED,
                f"JunctionRelation {relation.junction_relation_id} lacks declared route topology",
            )
        route_pairing_ids = _route_pair_ids(relation.route_topology)
        if not route_pairing_ids:
            return fail(
                ReferenceOutcome.JUNCTION_ROUTE_PAIRING_REQUIRED,
                f"JunctionRelation {relation.junction_relation_id} has no route pair",
            )
        seed_id = JunctionSeedId(
            stable_id(
                "junction-seed",
                request.decal_request_id,
                patch_domain_id,
                relation.junction_relation_id,
            )
        )
        seed = JunctionSeedV1(
            seed_id=seed_id,
            decal_request_id=request.decal_request_id,
            patch_domain_id=patch_domain_id,
            source_relation_id=relation.junction_relation_id,
            owner_patch_id=domain.owner_patch_id,
            incident_chain_use_ids=local_incident,
            projection_role=(
                JunctionProjectionRole.PER_PATCH_PROJECTION
                if relation.relation_kind is JunctionRelationKind.CROSS_PATCH
                else JunctionProjectionRole.GLOBAL_RELATION
            ),
            shared_semantic_anchor_id=relation.shared_semantic_anchor_id,
        )
        graph.seeds.add(seed)
        spec_id = EnvelopeSpecId(
            stable_id(
                "junction-spec",
                request.decal_request_id,
                patch_domain_id,
                relation.junction_relation_id,
            )
        )
        lineage = frozenset(
            item
            for chain_use_id in local_incident
            for item in fronts[chain_use_id].chain.source_lineage
        )
        spec = JunctionEnvelopeSpec(
            envelope_spec_id=spec_id,
            source_seed_id=seed_id,
            decal_request_id=request.decal_request_id,
            patch_domain_id=patch_domain_id,
            source_lineage_ids=lineage,
            source_relation_id=relation.junction_relation_id,
            incident_front_component_ids=frozenset(
                component.front_component_id
                for component in graph.components
                if component.chain_use_id in local_incident
            ),
            support_law_id=JunctionSupportLawId.DECLARED_JUNCTION_RELATION_SUPPORTS_V1,
            route_pairing_ids=route_pairing_ids,
            shared_semantic_anchor_id=relation.shared_semantic_anchor_id,
            per_patch_projection_id=(
                PerPatchProjectionId(
                    stable_id(
                        "junction-projection",
                        relation.junction_relation_id,
                        patch_domain_id,
                    )
                )
                if relation.relation_kind is JunctionRelationKind.CROSS_PATCH
                else None
            ),
            mixed_alpha_policy=MixedAlphaPolicy.INCIDENT_EFFECTIVE_ALPHA_VECTOR,
        )
        graph.specs.add(spec)
        for chain_use_id in local_incident:
            fronts[chain_use_id].interfaces.add(spec_id)
        graph.provenance[spec_id] = make_reference_provenance(
            envelope_spec_ids=frozenset({spec_id.value}),
            physical_edge_ids=frozenset(
                item.value
                for chain_use_id in local_incident
                for item in fronts[chain_use_id].chain.ordered_physical_edge_ids
            ),
            chain_use_ids=frozenset(item.value for item in local_incident),
            patch_domain_ids=frozenset({patch_domain_id.value}),
            lineage_ids=frozenset(item.value for item in lineage),
        )

    return junction_vertices


def _python_caps(
    snapshot, request, domain, local_uses, fronts, junction_vertices, graph
):
    patch_domain_id = domain.patch_domain_id
    corner_vertices = {item.source_vertex_id for item in snapshot.corner_relations}
    terminal_by_use_vertex = {
        (item.chain_use_id, item.source_vertex_id): item
        for item in snapshot.terminal_relations
        if item.patch_domain_id == patch_domain_id
    }
    for chain_use in local_uses:
        chain = fronts[chain_use.chain_use_id].chain
        if chain.is_closed:
            continue
        endpoints = _physical_endpoint_order(chain_use, chain)
        if not endpoints:
            # Accepted EC0 v5 projections deliberately have no coordinates or
            # physical endpoint path.  Compile keeps the Strip law but never
            # invents Cap geometry/identity from missing facts.
            continue
        start_vertex, end_vertex = endpoints
        for endpoint_role, source_vertex_id in (
            (EndpointRole.START, start_vertex),
            (EndpointRole.END, end_vertex),
        ):
            if (
                source_vertex_id in corner_vertices
                or source_vertex_id in junction_vertices
            ):
                continue
            terminal = terminal_by_use_vertex.get(
                (chain_use.chain_use_id, source_vertex_id)
            )
            seed_id = CapSeedId(
                stable_id(
                    "cap-seed",
                    request.decal_request_id,
                    chain_use.chain_use_id,
                    endpoint_role.value,
                )
            )
            seed = CapSeedV1(
                seed_id=seed_id,
                decal_request_id=request.decal_request_id,
                patch_domain_id=patch_domain_id,
                source_vertex_id=source_vertex_id,
                terminal_relation_id=terminal.terminal_relation_id
                if terminal
                else None,
                chain_use_id=chain_use.chain_use_id,
                owner_patch_id=domain.owner_patch_id,
                endpoint_role=endpoint_role,
            )
            graph.seeds.add(seed)
            spec_id = EnvelopeSpecId(
                stable_id(
                    "cap-spec",
                    request.decal_request_id,
                    chain_use.chain_use_id,
                    endpoint_role.value,
                )
            )
            spec = CapEnvelopeSpec(
                envelope_spec_id=spec_id,
                source_seed_id=seed_id,
                decal_request_id=request.decal_request_id,
                patch_domain_id=patch_domain_id,
                source_lineage_ids=chain.source_lineage,
                physical_terminal_source_vertex_id=source_vertex_id,
                terminal_relation_id=terminal.terminal_relation_id
                if terminal
                else None,
                incident_chain_use_id=chain_use.chain_use_id,
                incident_strip_spec_id=fronts[chain_use.chain_use_id].spec,
                closure_law_id=CapClosureLawId.PHYSICAL_TERMINAL_LINEAR_CLOSURE_V1,
                endpoint_role=endpoint_role,
                station_law=StationModelId.CONSTANT_PHYSICAL_ENDPOINT_S,
                effective_alpha_binding=EffectiveAlphaBindingKind.INCIDENT_STRIP_EFFECTIVE_ALPHA,
                exact_two_pi_handling=ExactTwoPiHandling.TERMINAL_OR_JUNCTION_NEVER_ANGULAR_PROFILE,
            )
            graph.specs.add(spec)
            fronts[chain_use.chain_use_id].interfaces.add(spec_id)
            graph.provenance[spec_id] = make_reference_provenance(
                envelope_spec_ids=frozenset({spec_id.value}),
                physical_edge_ids=frozenset(
                    item.value for item in chain.ordered_physical_edge_ids
                ),
                chain_use_ids=frozenset({chain_use.chain_use_id.value}),
                patch_domain_ids=frozenset({patch_domain_id.value}),
                lineage_ids=frozenset(item.value for item in chain.source_lineage),
            )


def _python_strips(request, domain, fronts, graph):
    for source in fronts.values():
        graph.specs.add(
            StripEnvelopeSpec(
                envelope_spec_id=source.spec,
                source_seed_id=source.seed,
                decal_request_id=request.decal_request_id,
                patch_domain_id=domain.patch_domain_id,
                source_lineage_ids=source.chain.source_lineage,
                front_component_ids=frozenset({source.component}),
                support_law_id=StripSupportLawId.PLANAR_LINEAR_NORMAL_OFFSET_V1,
                station_model_id=StationModelId.SEMANTIC_CHAIN_USE_S,
                transverse_model_id=TransverseModelId.SIGNED_OWNER_INTERIOR_R,
                terminal_interface_spec_ids=frozenset(source.interfaces),
                terminal_interface_policy=TerminalInterfacePolicy.REFERENCED_ENVELOPE_SPECS,
            )
        )


def python_source_graph(
    snapshot,
    request,
    domain,
    selected_uses,
    uses_by_id,
    chains_by_id,
    declare_angular,
    fail,
):
    patch_domain_id = domain.patch_domain_id
    graph = SourceDeclarations()
    local_uses = sorted(
        (item for item in selected_uses if item.patch_domain_id == patch_domain_id),
        key=lambda item: item.chain_use_id.value,
    )
    fronts = _python_fronts(request, domain, local_uses, chains_by_id, graph, fail)
    if isinstance(fronts, ReferenceCompileResultV1):
        return fronts
    failure = declare_angular(
        snapshot,
        request,
        domain,
        uses_by_id,
        chains_by_id,
        _python_corners(snapshot, request, domain, fronts),
        graph,
    )
    if failure is not None:
        return failure
    junctions = _python_junctions(snapshot, request, domain, fronts, graph, fail)
    if isinstance(junctions, ReferenceCompileResultV1):
        return junctions
    _python_caps(snapshot, request, domain, local_uses, fronts, junctions, graph)
    _python_strips(request, domain, fronts, graph)
    return graph
