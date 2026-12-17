"""
Layer: 3 - Relations

Rules:
- Build derived relation snapshots from Layer 1 topology and Layer 2 geometry.
- Do not mutate lower-layer snapshots.
- Do not derive features, runtime solve data, UV data, API data, or UI data.
"""

from __future__ import annotations

from math import atan2, cos, fsum, sin

from scaffold_core.ids import ChainId
from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import PatchChain, SurfaceModel
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot, Vector3
from scaffold_core.layer_2_geometry.measures import EPSILON, cross, direction_roundoff, dot, length, scale
from scaffold_core.layer_3_relations.alignment import build_alignment_classes, build_patch_axes
from scaffold_core.layer_3_relations.chain_refinement import (
    build_patch_chain_directional_evidence,
    build_patch_chain_spans,
    build_chain_directional_runs,
)
from scaffold_core.layer_3_relations.continuation import build_chain_continuations
from scaffold_core.layer_3_relations.direction_families import (
    build_connected_direction_families,
    connected_direction_family_diagnostics,
)
from scaffold_core.layer_3_relations.loop_corners import build_loop_corners
from scaffold_core.layer_3_relations.model import (
    DihedralKind, PatchAdjacency, RelationObservations, RelationSnapshot, SegmentDihedral,
)
from scaffold_core.layer_3_relations.patch_chain_incidence import (
    build_chain_patch_chain_incidence_index,
    build_patch_chain_vertex_incidence_index,
)
from scaffold_core.layer_3_relations.patch_chain_endpoint_relations import (
    build_patch_chain_endpoint_relations,
)
from scaffold_core.layer_3_relations.patch_chain_endpoint_samples import build_patch_chain_endpoint_samples
from scaffold_core.layer_3_relations.patch_chain_shape import build_patch_chain_shape_relations
from scaffold_core.layer_3_relations.quad_ladders import build_patch_quad_ladder_relations
from scaffold_core.layer_3_relations.roundoff import structural_match
from scaffold_core.layer_3_relations.run_corners import (
    build_run_bridged_corner_relations,
    build_run_corner_relations,
)
from scaffold_core.layer_3_relations.run_endpoint_junctions import build_run_endpoint_junctions
from scaffold_core.layer_3_relations.scaffold_continuity import build_scaffold_continuity_components
from scaffold_core.layer_3_relations.scaffold_graph import build_scaffold_graph
from scaffold_core.layer_3_relations.scaffold_graph_relations import build_scaffold_graph_relations
from scaffold_core.layer_3_relations.scaffold_junctions import build_scaffold_junctions
from scaffold_core.layer_3_relations.scaffold_nodes import build_scaffold_nodes
from scaffold_core.layer_3_relations.scaffold_rails import build_scaffold_traces_and_rails


def build_relation_snapshot(
    topology: SurfaceModel,
    geometry: GeometryFactSnapshot,
    source: SourceMeshSnapshot | None = None,
) -> RelationSnapshot:
    """Build G3a derived relations.

    The quad ladder readings need the Layer 0 source faces: without source
    (the default, kept for callers that only need the other relations)
    patch_quad_ladder_relations is empty. Pass 1 always passes it.
    """

    chain_patch_chain_incidence = build_chain_patch_chain_incidence_index(topology)
    patch_adjacencies: dict[str, PatchAdjacency] = {}
    for chain_id in topology.chains:
        uses = chain_patch_chain_incidence.get(chain_id, ())
        if not is_normal_patch_adjacency(uses):
            continue

        first_use, second_use = uses
        adjacency = _build_patch_adjacency(
            geometry,
            chain_id,
            first_use,
            second_use,
        )
        patch_adjacencies[adjacency.id] = adjacency

    patch_chain_vertex_incidence = build_patch_chain_vertex_incidence_index(topology)
    # Shape evidence has one reader: the per-use chord shortcut of the runs
    # (chain shape Stage B). Nothing else reads it.
    patch_chain_shape_relations, patch_chain_shape_diagnostics = build_patch_chain_shape_relations(
        topology,
        geometry,
    )
    chain_directional_runs = build_chain_directional_runs(topology, geometry, patch_chain_shape_relations)
    patch_chain_directional_evidence = build_patch_chain_directional_evidence(
        topology,
        chain_directional_runs,
        patch_chain_shape_relations,
    )
    loop_corners = build_loop_corners(topology)
    patch_chain_endpoint_samples = build_patch_chain_endpoint_samples(
        topology,
        geometry,
        patch_chain_directional_evidence,
    )
    patch_chain_endpoint_relations = build_patch_chain_endpoint_relations(patch_chain_endpoint_samples)
    scaffold_nodes = build_scaffold_nodes(
        topology,
        loop_corners,
        patch_chain_endpoint_samples,
        patch_chain_endpoint_relations,
    )
    scaffold_edges, scaffold_graph = build_scaffold_graph(topology, scaffold_nodes)
    scaffold_junctions = build_scaffold_junctions(scaffold_nodes, scaffold_edges)
    run_endpoint_junctions = build_run_endpoint_junctions(
        topology,
        geometry,
        patch_chain_directional_evidence,
        scaffold_nodes,
    )
    run_corner_relations = build_run_corner_relations(
        geometry,
        patch_chain_directional_evidence,
        patch_chain_endpoint_samples,
        run_endpoint_junctions,
    )
    patch_chain_spans = build_patch_chain_spans(
        topology, patch_chain_directional_evidence, run_corner_relations, patch_chain_shape_relations,
    )
    rounded = {(p.patch_chain_id, frozenset(p.segment_indices)) for p in patch_chain_shape_relations if p.tangent_arc}
    run_bridged_corner_relations = build_run_bridged_corner_relations(run_corner_relations, patch_chain_spans, rounded)
    alignment_classes = build_alignment_classes(patch_chain_directional_evidence)
    patch_axes = build_patch_axes(
        topology,
        patch_chain_directional_evidence,
        alignment_classes,
    )
    (
        side_surface_continuity_evidence,
        surface_flow_compatibility_evidence,
        scaffold_node_incident_edge_relations,
        shared_chain_patch_chain_relations,
    ) = build_scaffold_graph_relations(
        scaffold_nodes,
        scaffold_edges,
        patch_chain_endpoint_samples,
        patch_chain_endpoint_relations,
        patch_adjacencies,
        loop_corners,
        alignment_classes,
        patch_axes,
        chain_facts=geometry.chain_facts,
    )
    scaffold_continuity_components = build_scaffold_continuity_components(
        scaffold_edges,
        scaffold_node_incident_edge_relations,
    )
    connected_direction_families = build_connected_direction_families(
        topology,
        geometry,
        patch_adjacencies,
        patch_chain_directional_evidence,
        patch_chain_endpoint_samples,
        scaffold_nodes,
        scaffold_edges,
        run_endpoint_junctions,
        scaffold_node_incident_edge_relations,
        shared_chain_patch_chain_relations,
    )
    scaffold_traces, scaffold_rails = build_scaffold_traces_and_rails(
        connected_direction_families,
        patch_chain_directional_evidence,
        run_endpoint_junctions,
    )
    return RelationSnapshot(
        patch_adjacencies=patch_adjacencies,
        chain_continuations=build_chain_continuations(topology, patch_chain_vertex_incidence),
        chain_directional_runs=chain_directional_runs,
        patch_chain_directional_evidence=patch_chain_directional_evidence,
        patch_chain_spans=patch_chain_spans,
        loop_corners=loop_corners,
        patch_chain_endpoint_samples=patch_chain_endpoint_samples,
        patch_chain_endpoint_relations=patch_chain_endpoint_relations,
        scaffold_nodes=scaffold_nodes,
        scaffold_edges=scaffold_edges,
        observations=RelationObservations(scaffold_graph, scaffold_continuity_components, scaffold_traces),
        scaffold_junctions=scaffold_junctions,
        run_endpoint_junctions=run_endpoint_junctions,
        run_corner_relations=run_corner_relations,
        run_bridged_corner_relations=run_bridged_corner_relations,
        side_surface_continuity_evidence=side_surface_continuity_evidence,
        surface_flow_compatibility_evidence=surface_flow_compatibility_evidence,
        scaffold_node_incident_edge_relations=scaffold_node_incident_edge_relations,
        shared_chain_patch_chain_relations=shared_chain_patch_chain_relations,
        connected_direction_families=connected_direction_families,
        scaffold_rails=scaffold_rails,
        alignment_classes=alignment_classes,
        patch_axes=patch_axes,
        patch_chain_shape_relations=patch_chain_shape_relations,
        # Shared topological readings for strip, bevel and profile planning.
        patch_quad_ladder_relations=build_patch_quad_ladder_relations(topology, source),
        diagnostics=connected_direction_family_diagnostics(
            connected_direction_families,
            patch_chain_directional_evidence,
            geometry,
        ) + patch_chain_shape_diagnostics,
    )


def is_normal_patch_adjacency(uses: tuple[PatchChain, ...]) -> bool:
    return len(uses) == 2 and uses[0].patch_id != uses[1].patch_id


def _build_patch_adjacency(
    geometry: GeometryFactSnapshot,
    chain_id: ChainId,
    first_use: PatchChain,
    second_use: PatchChain,
) -> PatchAdjacency:
    chain = geometry.chain_facts[chain_id]
    samples = []
    signed_angle, dihedral_kind = 0.0, DihedralKind.UNDEFINED
    if first_use.orientation_sign != -second_use.orientation_sign:
        status = "UNPAIRED"
    else:
        # G2 stores both sides in the same physical segment order. The
        # first use supplies the winding even for a ring with no chord.
        a = geometry.patch_chain_facts.get(first_use.id)
        b = geometry.patch_chain_facts.get(second_use.id)
        for i, segment in enumerate(chain.segments):
            axis = scale(segment.direction, first_use.orientation_sign)
            n1 = a.segment_side_normals[i] if a and i < len(a.segment_side_normals) else None
            n2 = b.segment_side_normals[i] if b and i < len(b.segment_side_normals) else None
            angle = _signed_angle(n1, n2, axis) if n1 and n2 else None
            # For a coplanarity test use the same measured projection axis
            # on both sides. A perturbation of equal normals moves both together.
            error = sum(direction_roundoff(length(cross(axis, normal)), 2 * sin(side.segment_side_normal_errors[i] / 2))
                        for side, normal in ((a, n1), (b, n2))
                        if normal and i < len(side.segment_side_normal_errors))
            samples.append(SegmentDihedral(segment.source_edge_id, axis, n1, n2, angle, error))
        angles = [s.signed_angle_radians for s in samples]
        if not angles or None in angles:
            status = "INCOMPLETE"
        else:
            flat = [structural_match(abs(s.signed_angle_radians), s.angle_error_radians) for s in samples]
            kinds = {_dihedral_kind(angle, coplanar) for angle, coplanar in zip(angles, flat)}
            if len(kinds) != 1:
                status = "MIXED"
            else:
                # Preserve the measured turn on a poorly resolved face.
                # Only LOCAL can authorize a transport or coplanar link.
                status = "UNCERTAIN" if None in flat else "LOCAL"
                dihedral_kind, = kinds
                signed_angle = atan2(
                    fsum(s.length * sin(t) for s, t in zip(chain.segments, angles)),
                    fsum(s.length * cos(t) for s, t in zip(chain.segments, angles)),
                )
    adjacency_id = f"adjacency:{chain_id}:{first_use.patch_id}:{second_use.patch_id}"

    return PatchAdjacency(
        id=adjacency_id,
        first_patch_id=first_use.patch_id,
        second_patch_id=second_use.patch_id,
        chain_id=chain_id,
        first_patch_chain_id=first_use.id,
        second_patch_chain_id=second_use.id,
        shared_length=chain.length,
        signed_angle_radians=signed_angle,
        dihedral_kind=dihedral_kind,
        segment_dihedrals=tuple(samples),
        dihedral_status=status,
    )


def _signed_angle(
    first_normal: Vector3,
    second_normal: Vector3,
    edge_direction: Vector3,
) -> float | None:
    # Compare the two normals in the plane normal to the edge. A warped
    # polygon's measured face normal need not be perpendicular to it.
    a, b = cross(edge_direction, first_normal), cross(edge_direction, second_normal)
    if min(length(a), length(b)) <= EPSILON:
        return None
    sine = dot(cross(a, b), edge_direction)
    cosine = dot(a, b)
    return atan2(sine, cosine)


def _dihedral_kind(signed_angle: float, coplanar: bool | None) -> DihedralKind:
    if coplanar:
        return DihedralKind.COPLANAR
    if signed_angle > 0.0:
        return DihedralKind.CONVEX
    if signed_angle < 0.0:
        return DihedralKind.CONCAVE
    return DihedralKind.UNDEFINED
