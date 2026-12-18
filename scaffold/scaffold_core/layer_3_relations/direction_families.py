"""
Layer: 3 - Relations

Rules:
- Build ConnectedDirectionFamily evidence over existing directional and graph records.
- Propagate only through ScaffoldNode / ScaffoldEdge connectivity and shared PatchChain relations.
- SHARED_CHAIN transport crosses only straight hinges: both PatchChains of the
  shared Chain carry one surface line along the same physical 3D axis.
  At a node transport uses the hinge segment incident at that node.
- A family is one connected line that visits each patch at most once as one
  continuous in-patch segment. Parallel runs are never merged by direction
  comparison alone, and merges that would revisit a patch are blocked, so
  opposite sides of a patch never share a family (plan Slice L2).
- Do not mutate ScaffoldNodes, ScaffoldEdges, AlignmentClass, or Layer 1 identity.
- Do not build traces, rails, circuits, UV, solve, feature, API, UI, or runtime semantics.
"""

from __future__ import annotations

from dataclasses import dataclass
from itertools import groupby
from math import atan2, cos, sin
from typing import Iterable, Mapping, Sequence

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.core.evidence import Evidence
from scaffold_core.ids import ChainId, PatchChainId, PatchId, SourceVertexId, VertexId
from scaffold_core.layer_1_topology.model import SelfSeamKind, SurfaceModel
from scaffold_core.layer_1_topology.queries import self_seam_kinds
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot, Vector3
from scaffold_core.layer_2_geometry.measures import COLLINEAR_SINE, EPSILON, add, cross, dot, length, normalize, scale, vertex_vector
from scaffold_core.layer_3_relations.model import (
    ConnectedDirectionFamily,
    CrossingRecord,
    OwnerNormalSource,
    PatchAdjacency,
    PatchChainDirectionalEvidence,
    PatchChainEndpointRole,
    PatchChainEndpointSample,
    PatchChainShapeKind,
    RunCornerKind,
    RunCornerRelation,
    RunEndpointJunction,
    ScaffoldEdge,
    ScaffoldNode,
    ScaffoldNodeIncidentEdgeRelationKind,
    SharedChainPatchChainRelation,
)
from scaffold_core.layer_3_relations.roundoff import (
    is_parallel, is_same_direction, straight_chord_error, structural_match, uncertain_near,
)
from scaffold_core.layer_3_relations.scaffold_graph_relations import COMPATIBLE_NORMAL_MIN_DOT


POLICY_NAME = "connected_direction_family_v1"
SHARED_CHAIN_NORMAL_MIN_DOT = 0.9
SHARED_CHAIN_HINGE_MAX_RUNS = 1
OPPOSITE_SIDE_MIN_OFFSET = 1.0e-6
OPPOSITE_PATCH_SIDES_CODE = "FAMILY_SPANS_OPPOSITE_PATCH_SIDES"
CROSSING_KIND_PRIORITY = {"IN_PATCH_GEODESIC": 0, "SHARED_CHAIN": 1, "SCAFFOLD_NODE": 2}


def _crossing(first, second, kind, confidence, *, node=None, adjacency=None, corner=None,
              signed_dihedral=0., direction_dot=1., normal_dot=None) -> CrossingRecord:
    """Retain the exact pair of occurrences from proposal through both projections."""
    return CrossingRecord(
        kind=kind, confidence=confidence, scaffold_node_id=node,
        shared_chain_id=adjacency.chain_id if adjacency else None,
        patch_adjacency_id=adjacency.id if adjacency else None,
        first_directional_evidence_id=first.id, second_directional_evidence_id=second.id,
        first_patch_chain_id=first.patch_chain_id, second_patch_chain_id=second.patch_chain_id,
        first_patch_id=first.patch_id, second_patch_id=second.patch_id,
        signed_dihedral_radians=signed_dihedral, transported_direction_dot=direction_dot,
        transported_normal_dot=normal_dot, measured_angle_radians=corner.interior_angle_sum if corner else None,
        run_endpoint_junction_id=corner.run_endpoint_junction_id if corner else None,
    )


class RunEnds:
    """One transient index for corner pairs and crossings, including local segment samples.

    runs come in the walk of each use (build_patch_chain_directional_evidence); following is the next run in the
    walk of the loop.
    """

    def __init__(self, runs, samples):
        self.runs = {e.id: e for e in runs if e.confidence > 0.0 and length(e.direction) > EPSILON}
        self.by_use = {}
        for run in self.runs.values():
            self.by_use.setdefault(run.patch_chain_id, []).append(run)
        loops = {}
        for run in sorted((e for e in runs if e.id in self.runs), key=lambda e: e.position_in_loop):
            loops.setdefault((run.patch_id, run.loop_id), []).append(run.id)
        self.following = {a: b for walk in loops.values() for a, b in zip(walk, walk[1:] + walk[:1]) if a != b}
        self.samples = {s.id: s for s in sorted(samples, key=lambda s: s.id)}
        self.runs_by_sample = {}
        self.samples_by_run = {}
        for sample in self.samples.values():
            ids = self._run_ids(sample)
            self.runs_by_sample[sample.id] = ids
            for key in ids:
                self.samples_by_run.setdefault(key, []).append(sample)

    def _run_ids(self, sample):
        if sample.directional_evidence_id in self.runs:
            return (sample.directional_evidence_id,)
        if not sample.evidence:
            return ()
        # A local endpoint may address a particular edge or station instead of a full run.
        data = sample.evidence[0].data
        edge, index = data.get("source_edge_id"), data.get("segment_index")
        return tuple(e.id for e in self.by_use.get(sample.patch_chain_id, ())
                     if (edge is not None and str(edge) in map(str, e.source_edge_ids))
                     or (isinstance(index, int) and index in e.segment_indices))


def build_connected_direction_families(
    topology: SurfaceModel,
    geometry: GeometryFactSnapshot,
    patch_adjacencies: Mapping[str, PatchAdjacency],
    ends: RunEnds,
    scaffold_nodes: tuple[ScaffoldNode, ...],
    scaffold_edges: tuple[ScaffoldEdge, ...],
    run_endpoint_junctions: tuple[RunEndpointJunction, ...],
    run_corners: tuple[RunCornerRelation, ...],
    scaffold_node_incident_edge_relations,
    shared_chain_relations: tuple[SharedChainPatchChainRelation, ...],
    *,
    hinge_marks: list,
) -> tuple[ConnectedDirectionFamily, ...]:
    """Build DD-43/DD-45 connectivity-propagated direction-family evidence.

    hinge_marks collects (hinge Chain, rule C mark) of every node transport axis.
    """

    evidence_by_id = ends.runs
    if not evidence_by_id:
        return ()

    edge_by_patch_chain_id = {edge.patch_chain_id: edge for edge in scaffold_edges}
    adjacency_by_patch_pair = _adjacency_by_patch_pair(patch_adjacencies)
    self_seam_chain_ids = _self_seam_chain_ids(topology)

    shared_chain_candidates = _shared_chain_crossings(
        geometry,
        patch_adjacencies,
        shared_chain_relations,
        ends.by_use,
        ends.samples_by_run,
    )
    crossing_candidates = (
        *shared_chain_candidates,
        *_node_crossings(
            geometry,
            scaffold_nodes,
            scaffold_node_incident_edge_relations,
            ends.samples,
            ends.runs_by_sample,
            evidence_by_id,
            edge_by_patch_chain_id,
            adjacency_by_patch_pair,
            self_seam_chain_ids,
            hinge_marks,
        ),
        *_in_patch_geodesic_crossings(
            run_corners,
            {j.id: j for j in run_endpoint_junctions},
            evidence_by_id,
            self_seam_chain_ids,
        ),
    )
    components, blocked_by_evidence_id = _connected_components(evidence_by_id, crossing_candidates)
    family_crossings = _crossings_by_component(components, crossing_candidates)

    families: list[ConnectedDirectionFamily] = []
    for index, member_ids in enumerate(components.values()):  # in source order, each by its first run
        members = tuple(evidence_by_id[member_id] for member_id in member_ids)
        crossings = tuple(sorted(
            family_crossings.get(tuple(member_ids), ()),
            key=lambda item: (
                item.kind,
                item.scaffold_node_id or "",
                item.run_endpoint_junction_id or "",
                str(item.shared_chain_id or ""),
                item.first_directional_evidence_id,
                item.second_directional_evidence_id,
            ),
        ))
        ordered_member_ids, branch_records = _ordered_members_and_branches(member_ids, crossings)
        member_map = _family_member_map(
            member_ids,
            evidence_by_id,
            edge_by_patch_chain_id,
            ends.samples_by_run,
        )
        confidence_values = [member.confidence for member in members]
        confidence_values.extend(crossing.confidence for crossing in crossings)
        confidence = min(confidence_values) if confidence_values else 0.0
        families.append(
            ConnectedDirectionFamily(
                id=f"connected_direction_family:{index}",
                member_directional_evidence_ids=tuple(member_ids),
                patch_ids=tuple(sorted({member.patch_id for member in members}, key=str)),
                crossing_records=crossings,
                ordered_member_directional_evidence_ids=ordered_member_ids,
                branch_records=branch_records,
                member_map=member_map,
                confidence=confidence,
                evidence=(_family_evidence(
                    member_ids,
                    crossings,
                    confidence,
                    sum(blocked_by_evidence_id.get(member_id, 0) for member_id in member_ids),
                ),),
            )
        )
    return tuple(families)


@dataclass(frozen=True)
class InPatchRunEndPair:
    """Two run ends at one junction in one patch-use view, with the patch's angle there."""

    junction: RunEndpointJunction
    first: PatchChainDirectionalEvidence
    first_role: PatchChainEndpointRole
    second: PatchChainDirectionalEvidence
    second_role: PatchChainEndpointRole
    vertex_ids: tuple[VertexId, ...]
    angle: float


def in_patch_run_end_pairs(
    geometry: GeometryFactSnapshot,
    ends: RunEnds,
    run_endpoint_junctions: tuple[RunEndpointJunction, ...],
) -> tuple[InPatchRunEndPair, ...]:
    """The run-end pairs of DD-45 in-patch continuation, with a usable angle.

    The END of a run and the START of the next run in the walk of their loop, at one junction: the patch has the
    one sector between them there. Two ends that arrive, two that leave, or the ends of two passes of the
    boundary through the vertex have no sector between them and no angle, however equal the sectors are.
    vertex_ids are the occurrences the two run ends sit on. The SEAM_SELF veto is a continuation rule (a rim
    never continues through its seam), not part of the pairing, so it is not applied here: a seam side meets its
    rim at a corner of the patch like any other chain.
    """

    local_face_fans = _local_face_fans_by_patch_vertex(geometry)
    pairs: list[InPatchRunEndPair] = []
    for junction in run_endpoint_junctions:
        occurrences = junction.incident_run_endpoint_occurrences
        for arriving in occurrences:
            leaving = ends.following.get(arriving[0]), PatchChainEndpointRole.START
            if arriving[1] is not PatchChainEndpointRole.END or leaving not in occurrences:
                continue
            # The pair names its ends in the order of the junction.
            (first_id, first_role), (second_id, second_role) = sorted((arriving, leaving), key=occurrences.index)
            first, second = ends.runs[first_id], ends.runs[second_id]
            vertices = _pair_endpoint_vertex_ids(
                ends.samples_by_run, first.id, first_role, second.id, second_role, junction.topology_vertex_ids,
            )
            angle = _patch_occurrence_angle(local_face_fans, first.patch_id, vertices)
            if angle is not None:
                pairs.append(InPatchRunEndPair(junction, first, first_role, second, second_role, vertices, angle))
    return tuple(pairs)


def _in_patch_geodesic_crossings(
    corners: tuple[RunCornerRelation, ...],
    junctions: Mapping[str, RunEndpointJunction],
    evidence_by_id: Mapping[str, PatchChainDirectionalEvidence],
    self_seam_chain_ids: set[ChainId],
) -> tuple[CrossingRecord, ...]:
    """Only an existing straight corner at one materialized occurrence can continue."""
    candidates: list[CrossingRecord] = []
    for corner in corners:
        if corner.kind is not RunCornerKind.STRAIGHT:
            continue
        first = evidence_by_id[corner.first_directional_evidence_id]
        second = evidence_by_id[corner.second_directional_evidence_id]
        if first.parent_chain_id in self_seam_chain_ids or second.parent_chain_id in self_seam_chain_ids:
            continue
        # Tangency at a support is local. The two ends of a sampled bend
        # cannot make their supports one line by transitive continuation.
        if (first.patch_chain_id == second.patch_chain_id and first.shape_kind != second.shape_kind
                and PatchChainShapeKind.SURFACE_CURVE in (first.shape_kind, second.shape_kind)):
            continue
        junction = junctions[corner.run_endpoint_junction_id]
        candidates.append(_crossing(first, second, "IN_PATCH_GEODESIC", corner.confidence,
                                    node=junction.anchor_scaffold_node_id, corner=corner))
    return _deduplicate_crossings(candidates)


def _pair_endpoint_vertex_ids(
    samples_by_evidence_id: Mapping[str, Sequence[PatchChainEndpointSample]],
    first_id: str,
    first_role: PatchChainEndpointRole,
    second_id: str,
    second_role: PatchChainEndpointRole,
    junction_vertex_ids: tuple[VertexId, ...],
) -> tuple[VertexId, ...]:
    """Occurrences of both runs at the junction.

    A run carries samples in its own orientation and in its PatchChain loop
    orientation, so a role alone can name the far end of the run. Only samples
    at the junction count; the far-end angle must not veto DD-45 continuation.
    """

    vertex_ids = tuple(
        sample.vertex_id
        for evidence_id, role in ((first_id, first_role), (second_id, second_role))
        for sample in samples_by_evidence_id.get(evidence_id, ())
        if sample.endpoint_role is role and sample.vertex_id in junction_vertex_ids
    )
    return tuple(sorted(set(vertex_ids), key=str)) or junction_vertex_ids


def _local_face_fans_by_patch_vertex(geometry: GeometryFactSnapshot):
    fans: dict[tuple[PatchId, VertexId], list] = {}
    for fan in geometry.local_face_fan_facts.values():
        fans.setdefault((fan.patch_id, fan.vertex_id), []).append(fan)
    return {
        key: tuple(sorted(values, key=lambda item: item.id))
        for key, values in fans.items()
    }


def _patch_occurrence_angle(
    local_face_fans_by_patch_vertex,
    patch_id: PatchId,
    topology_vertex_ids: tuple[VertexId, ...],
) -> float | None:
    fans = tuple(
        fan
        for vertex_id in topology_vertex_ids
        for fan in local_face_fans_by_patch_vertex.get((patch_id, vertex_id), ())
    )
    if not fans:
        return None
    angles = tuple(sorted(fan.interior_angle_sum for fan in fans))
    first_angle = angles[0]
    if all(abs(angle - first_angle) <= EPSILON for angle in angles[1:]):
        return first_angle
    return None


def _self_seam_chain_ids(topology: SurfaceModel) -> set[ChainId]:
    """The SEAM_SELF Chains with two sides in one patch (a slit is no SEAM_SELF for a family)."""
    return {chain_id for chain_id, kind in self_seam_kinds(topology).items() if kind is SelfSeamKind.TWO_SIDES}


def _shared_chain_crossings(
    geometry: GeometryFactSnapshot,
    patch_adjacencies: Mapping[str, PatchAdjacency],
    shared_chain_relations: tuple[SharedChainPatchChainRelation, ...],
    evidence_by_patch_chain: Mapping[PatchChainId, Sequence[PatchChainDirectionalEvidence]],
    samples_by_evidence_id: Mapping[str, Sequence[PatchChainEndpointSample]],
) -> tuple[CrossingRecord, ...]:
    candidates: list[CrossingRecord] = []
    for relation in sorted(shared_chain_relations, key=lambda item: item.id):
        sides = (relation.first_patch_chain_id, relation.second_patch_chain_id)
        if not is_straight_hinge(geometry, relation.chain_id, (evidence_by_patch_chain.get(pc, ()) for pc in sides)):
            continue
        adjacency = patch_adjacencies.get(relation.patch_adjacency_id or "")
        if adjacency is None or adjacency.dihedral_status != "LOCAL":
            continue
        axis = _transport_axis(geometry, relation.chain_id, (), [])
        # The stored sign follows the first use. The chain axis may face
        # the other way, independently of the order of the two patches.
        if dot(axis, adjacency.segment_dihedrals[0].axis) < 0:
            axis = scale(axis, -1)
        if any(cos(s.signed_angle_radians - adjacency.signed_angle_radians) < SHARED_CHAIN_NORMAL_MIN_DOT
               for s in adjacency.segment_dihedrals):
            continue
        for first in evidence_by_patch_chain.get(relation.first_patch_chain_id, ()):
            for second in evidence_by_patch_chain.get(relation.second_patch_chain_id, ()):
                shared_source_edge_ids = tuple(
                    sorted(set(first.source_edge_ids) & set(second.source_edge_ids), key=str)
                )
                if not shared_source_edge_ids:
                    continue
                signed_dihedral = _signed_dihedral_for_patch_order(
                    adjacency,
                    first.patch_id,
                    second.patch_id,
                    adjacency.signed_angle_radians,
                )
                # A straight hinge holds one SURFACE_LINE run per side over all its segments: each runs along the
                # chord, the axis, which the transport keeps, so no direction check is needed (LAT-4 review).
                transport_dot = _transport_direction_dot(first.direction, second.direction, axis, signed_dihedral)
                normal_dot = _max_endpoint_normal_dot(
                    samples_by_evidence_id.get(first.id, ()),
                    samples_by_evidence_id.get(second.id, ()),
                    axis,
                    signed_dihedral,
                )
                normal_gate = normal_dot is not None and normal_dot >= SHARED_CHAIN_NORMAL_MIN_DOT
                if not normal_gate:
                    continue
                confidence = min(first.confidence, second.confidence, relation.confidence)
                candidates.append(_crossing(first, second, "SHARED_CHAIN", confidence, adjacency=adjacency,
                                            signed_dihedral=signed_dihedral, direction_dot=transport_dot,
                                            normal_dot=normal_dot))
    return tuple(candidates)


def connected_direction_family_diagnostics(
    families: tuple[ConnectedDirectionFamily, ...],
    directional_evidence_items: tuple[PatchChainDirectionalEvidence, ...],
    geometry: GeometryFactSnapshot,
) -> tuple[Diagnostic, ...]:
    """Flag families that hold two distinct parallel lines of one patch.

    A family is one transported line (rail). Two PatchChains of the same patch
    that run parallel on different lines, such as the top and bottom rim of a
    strip, must never share a family. Collinear pieces of one line and one
    continuous in-patch segment bending over a fold are not flagged. One
    diagnostic is emitted per family and patch. The family builder already
    blocks patch revisits, so this is a guard, not a repair.
    """

    evidence_by_id = {item.id: item for item in directional_evidence_items}
    diagnostics: list[Diagnostic] = []
    for family in sorted(families, key=lambda item: item.id):
        members_by_patch: dict[str, list[PatchChainDirectionalEvidence]] = {}
        for member_id in family.member_directional_evidence_ids:
            evidence = evidence_by_id.get(member_id)
            if evidence is not None:
                members_by_patch.setdefault(str(evidence.patch_id), []).append(evidence)
        segment_of = _in_patch_segments(family)
        for patch_id, members in sorted(members_by_patch.items()):
            pair = _opposite_side_pair(members, family.member_map, geometry, segment_of)
            if pair is None:
                continue
            first, second = pair
            diagnostics.append(Diagnostic(
                code=OPPOSITE_PATCH_SIDES_CODE,
                severity=DiagnosticSeverity.WARNING,
                message=(
                    f"{family.id} holds two parallel sides of {patch_id}: "
                    f"{first.patch_chain_id} and {second.patch_chain_id}"
                ),
                source="layer_3_relations.direction_families",
                entity_ids=(family.id, patch_id, str(first.patch_chain_id), str(second.patch_chain_id)),
                evidence={
                    "first_loop_id": str(first.loop_id),
                    "second_loop_id": str(second.loop_id),
                    "first_directional_evidence_id": first.id,
                    "second_directional_evidence_id": second.id,
                },
            ))
    return tuple(diagnostics)


def _in_patch_segments(family: ConnectedDirectionFamily) -> dict[str, str]:
    """Map each member to its continuous in-patch segment inside the family."""

    segment_of = {member_id: member_id for member_id in family.member_directional_evidence_ids}

    def find(member_id: str) -> str:
        while segment_of[member_id] != member_id:
            segment_of[member_id] = segment_of[segment_of[member_id]]
            member_id = segment_of[member_id]
        return member_id

    for crossing in family.crossing_records:
        if crossing.kind != "IN_PATCH_GEODESIC":
            continue
        first = find(crossing.first_directional_evidence_id)
        second = find(crossing.second_directional_evidence_id)
        if first != second:
            segment_of[max(first, second)] = min(first, second)
    return {member_id: find(member_id) for member_id in segment_of}


def _opposite_side_pair(
    members: list[PatchChainDirectionalEvidence],
    member_map: Mapping[str, tuple[PatchChainId, str | None, VertexId | None, VertexId | None]],
    geometry: GeometryFactSnapshot,
    segment_of: Mapping[str, str],
) -> tuple[PatchChainDirectionalEvidence, PatchChainDirectionalEvidence] | None:
    ordered = sorted(members, key=lambda item: item.id)
    for first_index, first in enumerate(ordered):
        first_start = member_map[first.id][2] if first.id in member_map else None
        first_direction = normalize(first.direction)
        if first_start not in geometry.vertex_facts or length(first_direction) <= EPSILON:
            continue
        for second in ordered[first_index + 1:]:
            if second.patch_chain_id == first.patch_chain_id:
                continue
            if segment_of.get(first.id) == segment_of.get(second.id):
                continue  # one continuous in-patch line bending over a fold
            if not is_parallel(first_direction, second.direction):
                continue
            second_start = member_map[second.id][2] if second.id in member_map else None
            if second_start not in geometry.vertex_facts:
                continue
            offset = vertex_vector(geometry.vertex_facts, first_start, second_start)
            along = dot(offset, first_direction)
            perpendicular = tuple(o - along * d for o, d in zip(offset, first_direction))
            if length(perpendicular) > OPPOSITE_SIDE_MIN_OFFSET:
                return first, second
    return None


def is_straight_hinge(
    geometry: GeometryFactSnapshot,
    chain_id: ChainId,
    runs_by_use: Iterable[Sequence[PatchChainDirectionalEvidence]],
) -> bool:
    """Rigid transport needs the same complete 3D line on every side."""

    facts = geometry.chain_facts.get(chain_id)
    if facts is None or straight_chord_error(facts) is None:
        return False
    indices = tuple(segment.segment_index for segment in facts.segments)
    sides = tuple(runs_by_use)
    return bool(sides) and all(
        len(runs) == SHARED_CHAIN_HINGE_MAX_RUNS
        and runs[0].shape_kind is PatchChainShapeKind.SURFACE_LINE
        and runs[0].segment_indices == indices
        for runs in sides
    )


def _node_crossings(
    geometry: GeometryFactSnapshot,
    scaffold_nodes: tuple[ScaffoldNode, ...],
    scaffold_node_incident_edge_relations,
    sample_by_id: Mapping[str, PatchChainEndpointSample],
    sample_evidence_ids_by_sample_id: Mapping[str, tuple[str, ...]],
    evidence_by_id: Mapping[str, PatchChainDirectionalEvidence],
    edge_by_patch_chain_id: Mapping[PatchChainId, ScaffoldEdge],
    adjacency_by_patch_pair: Mapping[frozenset[PatchId], tuple[PatchAdjacency, ...]],
    self_seam_chain_ids: set[ChainId],
    hinge_marks: list,
) -> tuple[CrossingRecord, ...]:
    node_by_id = {node.id: node for node in scaffold_nodes}
    candidates: list[CrossingRecord] = []
    for relation in sorted(scaffold_node_incident_edge_relations, key=lambda item: item.id):
        node = node_by_id.get(relation.scaffold_node_id)
        if node is None:
            continue
        if relation.kind in {
            ScaffoldNodeIncidentEdgeRelationKind.MISSING_ENDPOINT_EVIDENCE,
            ScaffoldNodeIncidentEdgeRelationKind.DEGRADED,
        }:
            continue
        first_sample = sample_by_id.get(relation.first_endpoint_sample_id or "")
        second_sample = sample_by_id.get(relation.second_endpoint_sample_id or "")
        if first_sample is None or second_sample is None:
            continue
        if _is_degraded_sample(first_sample) or _is_degraded_sample(second_sample):
            continue
        for first_id in sample_evidence_ids_by_sample_id.get(first_sample.id, ()):
            for second_id in sample_evidence_ids_by_sample_id.get(second_sample.id, ()):
                if first_id == second_id:
                    continue
                first = evidence_by_id.get(first_id)
                second = evidence_by_id.get(second_id)
                if first is None or second is None:
                    continue
                first_edge = edge_by_patch_chain_id.get(first.patch_chain_id)
                second_edge = edge_by_patch_chain_id.get(second.patch_chain_id)
                if first_edge is None or second_edge is None:
                    continue
                if first_edge.chain_id in self_seam_chain_ids or second_edge.chain_id in self_seam_chain_ids:
                    continue
                if first_edge.chain_id == second_edge.chain_id:
                    continue
                adjacency = None
                axis = (0.0, 0.0, 0.0)
                signed_dihedral = 0.0
                if first.patch_id != second.patch_id:
                    adjacency = _adjacency_through_node(
                        adjacency_by_patch_pair.get(frozenset((first.patch_id, second.patch_id)), ()),
                        node.source_vertex_ids,
                        geometry,
                    )
                    if adjacency is None:
                        continue
                    axis = _transport_axis(geometry, adjacency.chain_id, node.source_vertex_ids, hinge_marks)
                    if length(axis) <= EPSILON:
                        continue
                    # A node compares the endpoint fans. Never substitute
                    # a patch-wide normal for a missing local measurement.
                    signed_dihedral = _local_signed_dihedral_for_samples(first_sample, second_sample, axis)
                    if signed_dihedral is None:
                        continue
                # Both tangents leave their own occurrence. A continuation
                # points the opposite way after transport, never back on itself.
                # Opposite within tau_angle (LAT-4; formerly cos 0.996).
                transported = _rotate_around_axis(first_sample.tangent_away_from_vertex, axis, signed_dihedral)
                leaving = scale(second_sample.tangent_away_from_vertex, -1.)
                if not (any(transported) and any(leaving) and is_same_direction(transported, leaving)):
                    continue
                transport_dot = -dot(transported, second_sample.tangent_away_from_vertex)
                confidence = min(first.confidence, second.confidence, first_sample.confidence, second_sample.confidence)
                candidates.append(_crossing(first, second, "SCAFFOLD_NODE", confidence, node=node.id,
                                            adjacency=adjacency, signed_dihedral=signed_dihedral,
                                            direction_dot=transport_dot))
    return _deduplicate_crossings(candidates)


def _adjacency_by_patch_pair(
    patch_adjacencies: Mapping[str, PatchAdjacency],
) -> dict[frozenset[PatchId], tuple[PatchAdjacency, ...]]:
    adjacencies: dict[frozenset[PatchId], list[PatchAdjacency]] = {}
    for adjacency in patch_adjacencies.values():
        adjacencies.setdefault(frozenset((adjacency.first_patch_id, adjacency.second_patch_id)), []).append(adjacency)
    return {pair: tuple(items) for pair, items in adjacencies.items()}


def _adjacency_through_node(
    adjacencies: tuple[PatchAdjacency, ...],
    node_source_vertex_ids: tuple[SourceVertexId, ...],
    geometry: GeometryFactSnapshot,
) -> PatchAdjacency | None:
    """Return the hinge between two patches that passes through the node.

    Two patches may share several Chains (the two seams of a split tube). The
    crossing provenance and transport axis must name the hinge at this node,
    not an arbitrary Chain of the patch pair. Without a hinge through the node
    there is no transport axis, so there is no crossing.
    """

    for adjacency in adjacencies:
        chain_facts = geometry.chain_facts.get(adjacency.chain_id)
        if chain_facts is not None and any(
            vertex_id in node_source_vertex_ids
            for segment in chain_facts.segments
            for vertex_id in (segment.start_source_vertex_id, segment.end_source_vertex_id)
        ):
            return adjacency
    return None


def _transport_axis(
    geometry: GeometryFactSnapshot,
    chain_id,
    node_source_vertex_ids: tuple[SourceVertexId, ...],
    hinge_marks: list,
) -> Vector3:
    facts = geometry.chain_facts.get(chain_id)
    if facts is None:
        return (0.0, 0.0, 0.0)
    if not node_source_vertex_ids:
        return facts.chord_direction  # already proved a physical straight hinge
    segments = [
        segment for segment in facts.segments
        if segment.length > EPSILON and (
            segment.start_source_vertex_id in node_source_vertex_ids
            or segment.end_source_vertex_id in node_source_vertex_ids
        )
    ]
    # Rule C: the hinge is one direction at the node within the tolerance; the error only marks.
    turns = [(length(cross(s.direction, segments[0].direction)), s.direction_error + segments[0].direction_error)
             for s in segments[1:]]
    hinge_marks.append((chain_id, any(uncertain_near(*turn) for turn in turns)))
    if not segments or not all(structural_match(*turn) for turn in turns):
        return (0.0, 0.0, 0.0)
    return segments[0].direction


def _signed_dihedral_for_patch_order(
    adjacency: PatchAdjacency,
    first_patch_id: PatchId,
    second_patch_id: PatchId,
    angle: float,
) -> float:
    if (adjacency.first_patch_id, adjacency.second_patch_id) == (first_patch_id, second_patch_id):
        return angle
    return -angle


def _local_signed_dihedral_for_samples(
    first_sample: PatchChainEndpointSample,
    second_sample: PatchChainEndpointSample,
    axis: Vector3,
) -> float | None:
    if any(s.owner_normal_source is not OwnerNormalSource.LOCAL_FACE_FAN_NORMAL or length(s.owner_normal) <= EPSILON
           for s in (first_sample, second_sample)):
        return None
    first_normal, second_normal = first_sample.owner_normal, second_sample.owner_normal
    return atan2(
        dot(axis, cross(first_normal, second_normal)),
        dot(first_normal, second_normal),
    )


def _transport_direction_dot(
    first_direction: Vector3,
    second_direction: Vector3,
    axis: Vector3,
    signed_dihedral: float,
) -> float:
    transported = _rotate_around_axis(first_direction, axis, signed_dihedral)
    return abs(dot(normalize(transported), normalize(second_direction)))


def _rotate_around_axis(vector: Vector3, axis: Vector3, angle: float) -> Vector3:
    axis = normalize(axis)
    if length(axis) <= EPSILON:
        return vector
    return add(
        add(
            scale(vector, cos(angle)),
            scale(cross(axis, vector), sin(angle)),
        ),
        scale(axis, dot(axis, vector) * (1.0 - cos(angle))),
    )


def _max_endpoint_normal_dot(
    first_samples: Sequence[PatchChainEndpointSample],
    second_samples: Sequence[PatchChainEndpointSample],
    axis: Vector3,
    signed_dihedral: float,
) -> float | None:
    normal_dots = [
        dot(
            normalize(_rotate_around_axis(first.owner_normal, axis, signed_dihedral)),
            normalize(second.owner_normal),
        )
        for first in first_samples
        for second in second_samples
        if first.vertex_id == second.vertex_id
        and not _is_degraded_sample(first)
        and not _is_degraded_sample(second)
        and length(first.owner_normal) > EPSILON
        and length(second.owner_normal) > EPSILON
    ]
    return max(normal_dots) if normal_dots else None


def _is_degraded_sample(sample: PatchChainEndpointSample) -> bool:
    return sample.confidence <= 0.0 or length(sample.tangent_away_from_vertex) <= EPSILON


def _deduplicate_crossings(candidates: list[CrossingRecord]) -> tuple[CrossingRecord, ...]:
    unique = {}
    for c in candidates:
        a, b = sorted((c.first_directional_evidence_id, c.second_directional_evidence_id))
        key = (a, b, c.kind, c.scaffold_node_id or "", c.run_endpoint_junction_id or "", str(c.shared_chain_id or ""))
        unique.setdefault(key, c)
    return tuple(unique[key] for key in sorted(unique))


def _connected_components(
    evidence_by_id: Mapping[str, PatchChainDirectionalEvidence],
    crossing_candidates: tuple[CrossingRecord, ...],
) -> tuple[dict[str, tuple[str, ...]], dict[str, int]]:
    """Union crossings into families that visit each patch at most once.

    IN_PATCH_GEODESIC crossings first form continuous in-patch segments. Other
    crossings then merge families in deterministic priority order: SHARED_CHAIN
    merges two uses of the same source edges (identity of one physical line)
    before SCAFFOLD_NODE continuations (an inferred geodesic between different
    Chains). A merge that would put two separate segments of one patch into one
    family is blocked, so opposite or otherwise disconnected sides of a patch
    never share a family (Slice L2). Returns components and the
    blocked-crossing count per evidence id.
    """

    parents = {evidence_id: evidence_id for evidence_id in evidence_by_id}
    patch_segments: dict[str, dict[str, str]] = {
        evidence_id: {str(evidence.patch_id): evidence_id}
        for evidence_id, evidence in evidence_by_id.items()
    }

    def find(evidence_id: str) -> str:
        while parents[evidence_id] != evidence_id:
            parents[evidence_id] = parents[parents[evidence_id]]
            evidence_id = parents[evidence_id]
        return evidence_id

    def union(first_id: str, second_id: str, constrained: bool) -> bool:
        first_root = find(first_id)
        second_root = find(second_id)
        if first_root == second_root:
            return True
        first_patches = patch_segments[first_root]
        second_patches = patch_segments[second_root]
        if constrained and first_patches.keys() & second_patches.keys():
            return False
        root, child = sorted((first_root, second_root))
        parents[child] = root
        merged = {**patch_segments.pop(child), **patch_segments[root]}
        patch_segments[root] = merged
        return True

    blocked: dict[str, int] = {}
    place = {evidence_id: i for i, evidence_id in enumerate(evidence_by_id)}  # source order decides a tie
    ordered = sorted(crossing_candidates, key=lambda c: (*_crossing_priority(c), *sorted(map(
        place.get, (c.first_directional_evidence_id, c.second_directional_evidence_id)))))
    for _, group in groupby(ordered, key=_crossing_priority):
        candidates = tuple(group)
        kind = candidates[0].kind
        ambiguous = set()
        if kind == "SCAFFOLD_NODE" and len(candidates) > 1:
            # Equally supported continuations into distinct segments of the
            # same patch cannot both be true. Don't let seed face IDs choose.
            choices = {}
            for index, crossing in enumerate(candidates):
                a, b = find(crossing.first_directional_evidence_id), find(crossing.second_directional_evidence_id)
                if a == b or patch_segments[a].keys() & patch_segments[b].keys():
                    continue
                for source, target in ((a, b), (b, a)):
                    for patch in patch_segments[target]:
                        choices.setdefault((source, patch), {}).setdefault(target, []).append(index)
            ambiguous = {i for targets in choices.values() if len(targets) > 1 for group_ids in targets.values()
                         for i in group_ids}
        for index, crossing in enumerate(candidates):
            pair = crossing.first_directional_evidence_id, crossing.second_directional_evidence_id
            if index not in ambiguous and union(*pair, kind != "IN_PATCH_GEODESIC"):
                continue
            for evidence_id in pair:
                blocked[evidence_id] = blocked.get(evidence_id, 0) + 1

    components: dict[str, list[str]] = {}
    for evidence_id in evidence_by_id:
        components.setdefault(find(evidence_id), []).append(evidence_id)
    return (
        {root: tuple(member_ids) for root, member_ids in components.items()},
        blocked,
    )


def _crossing_priority(crossing: CrossingRecord) -> tuple:
    rank = CROSSING_KIND_PRIORITY.get(crossing.kind, len(CROSSING_KIND_PRIORITY))
    return (
        rank,
        -(crossing.transported_direction_dot or 0.0),
    )


def _crossings_by_component(
    components: Mapping[str, tuple[str, ...]],
    crossing_candidates: tuple[CrossingRecord, ...],
) -> dict[tuple[str, ...], tuple[CrossingRecord, ...]]:
    component_by_member_id = {
        member_id: tuple(member_ids)
        for member_ids in components.values()
        for member_id in member_ids
    }
    crossings: dict[tuple[str, ...], list[CrossingRecord]] = {}
    for candidate in crossing_candidates:
        first_component = component_by_member_id[candidate.first_directional_evidence_id]
        second_component = component_by_member_id[candidate.second_directional_evidence_id]
        if first_component != second_component:
            continue
        crossings.setdefault(first_component, []).append(candidate)
    return {
        member_ids: tuple(records)
        for member_ids, records in crossings.items()
    }


def _ordered_members_and_branches(
    member_ids: tuple[str, ...],
    crossings: tuple[CrossingRecord, ...],
) -> tuple[tuple[str, ...], Mapping[str, tuple[str, ...]]]:
    graph: dict[str, set[str]] = {member_id: set() for member_id in member_ids}
    member_set = set(member_ids)
    for crossing in crossings:
        first_id = crossing.first_directional_evidence_id
        second_id = crossing.second_directional_evidence_id
        if first_id not in member_set or second_id not in member_set:
            continue
        graph[first_id].add(second_id)
        graph[second_id].add(first_id)

    branch_records = {
        member_id: tuple(sorted(neighbor_ids))
        for member_id, neighbor_ids in sorted(graph.items())
        if len(neighbor_ids) > 2
    }
    if not crossings:
        return member_ids, branch_records

    ordered: list[str] = []
    visited: set[str] = set()
    start_candidates = sorted(member_id for member_id, neighbors in graph.items() if len(neighbors) <= 1)
    start_candidates.extend(member_id for member_id in sorted(member_ids) if member_id not in start_candidates)
    for start_id in start_candidates:
        if start_id in visited:
            continue
        stack = [start_id]
        while stack:
            member_id = stack.pop()
            if member_id in visited:
                continue
            visited.add(member_id)
            ordered.append(member_id)
            stack.extend(sorted(graph[member_id] - visited, reverse=True))
    ordered.extend(member_id for member_id in member_ids if member_id not in visited)
    return tuple(ordered), branch_records


def _family_member_map(
    member_ids: tuple[str, ...],
    evidence_by_id: Mapping[str, PatchChainDirectionalEvidence],
    edge_by_patch_chain_id: Mapping[PatchChainId, ScaffoldEdge],
    samples_by_evidence_id: Mapping[str, Sequence[PatchChainEndpointSample]],
) -> Mapping[str, tuple[PatchChainId, str | None, VertexId | None, VertexId | None]]:
    member_map: dict[str, tuple[PatchChainId, str | None, VertexId | None, VertexId | None]] = {}
    for member_id in member_ids:
        evidence = evidence_by_id[member_id]
        edge = edge_by_patch_chain_id.get(evidence.patch_chain_id)
        samples = samples_by_evidence_id.get(member_id, ())
        member_map[member_id] = (
            evidence.patch_chain_id,
            edge.id if edge is not None else None,
            _sample_vertex_id(samples, PatchChainEndpointRole.START),
            _sample_vertex_id(samples, PatchChainEndpointRole.END),
        )
    return member_map


def _sample_vertex_id(
    samples: Sequence[PatchChainEndpointSample],
    role: PatchChainEndpointRole,
) -> VertexId | None:
    role_samples = tuple(sample for sample in samples if sample.endpoint_role is role)
    if not role_samples:
        return None
    return sorted(role_samples, key=lambda item: item.id)[0].vertex_id


def _family_evidence(
    member_ids: tuple[str, ...],
    crossings: tuple[CrossingRecord, ...],
    confidence: float,
    blocked_patch_revisit_crossings: int = 0,
) -> Evidence:
    return Evidence(
        source="layer_3_relations.direction_families",
        summary="ConnectedDirectionFamily v1 propagated over graph and geodesic in-patch crossings",
        data={
            "policy": POLICY_NAME,
            "member_count": len(member_ids),
            "crossing_count": len(crossings),
            "compatible_normal_min_dot": COMPATIBLE_NORMAL_MIN_DOT,
            "shared_chain_normal_min_dot": SHARED_CHAIN_NORMAL_MIN_DOT,
            "shared_chain_hinge_max_runs": SHARED_CHAIN_HINGE_MAX_RUNS,
            "shared_chain_collinear_sine": COLLINEAR_SINE,
            "blocked_patch_revisit_crossings": blocked_patch_revisit_crossings,
            "confidence": confidence,
        },
    )
