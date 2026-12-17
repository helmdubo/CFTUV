"""
Layer: 3 - Relations

Rules:
- Measure all segment endpoints of existing PatchChain occurrences together.
- Plane evidence is unoriented. It selects no continuation or constraint.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

from scaffold_core.ids import PatchChainId
from scaffold_core.layer_1_topology.model import PatchChain
from scaffold_core.layer_2_geometry.facts import Vector3
from scaffold_core.layer_2_geometry.measures import COLLINEAR_SINE, group_plane, segment_problem


@dataclass(frozen=True)
class ChainPlane:
    """Deviation from a candidate plane through the distinct source vertices' mean."""

    use_ids: tuple[PatchChainId, ...]
    status: str
    normal: Vector3 | None = None
    deviation: float = 0.0
    extent: float = 0.0
    reason: str | None = None

    @property
    def roundoff(self) -> float:
        return COLLINEAR_SINE * self.extent


def chain_geometry_problem(chain, facts, use: PatchChain) -> str | None:
    """Keep an incomplete G2 path from turning into an implicit closing chord."""
    if chain is None or facts is None or not facts.segments:
        return "MISSING_CHAIN_GEOMETRY"
    run = facts.source_vertex_run
    if (facts.chain_id != use.chain_id or chain.id != use.chain_id
            or len(facts.segments) != len(chain.source_edge_ids)
            or len(run) != len(facts.segments) + 1):
        return "INCOMPLETE_CHAIN_GEOMETRY"
    for i, segment in enumerate(facts.segments):
        if (segment.chain_id != chain.id or segment.segment_index != i
                or segment.source_edge_id != chain.source_edge_ids[i]
                or (segment.start_source_vertex_id, segment.end_source_vertex_id) != run[i:i + 2]):
            return "SEGMENT_MISMATCH"
    return segment_problem(facts.segments)


def start_offset(top, use, vertices, count):
    # Opposite uses of a closed Chain may start at different stations.
    start = top.vertices.get(use.start_vertex_id)
    if (start and len(start.source_vertex_ids) == 1 and len(vertices) == count + 1
            and vertices[0] == vertices[-1] and vertices[0] != start.source_vertex_ids[0]
            and vertices.count(start.source_vertex_ids[0]) == 1):
        return vertices.index(start.source_vertex_ids[0])
    return 0


def oriented_segments(top, geometry, use):
    sign = use.orientation_sign
    facts = geometry.chain_facts.get(use.chain_id)
    side = geometry.patch_chain_facts.get(use.id)
    edges = top.chains[use.chain_id].source_edge_ids[::sign]
    vertices = facts.source_vertex_run[::sign] if facts else ()
    faces = side.segment_side_face_ids[::sign] if side else ()
    normals = side.segment_side_normals[::sign] if side else ()
    i = start_offset(top, use, vertices, len(edges))
    if i:
        vertices = vertices[i:] + vertices[1:i + 1]
        edges = edges[i:] + edges[:i]
        faces = faces[i:] + faces[:i]
        normals = normals[i:] + normals[:i]
    return edges, vertices, faces, normals


def measure_chain_plane(context, uses: Iterable[PatchChain], spans=()) -> ChainPlane:
    """Keep both sides of shared chains in the evidence, counting each point once."""
    uses = tuple(uses)
    ids = tuple(use.id for use in uses)

    def unresolved(reason: str) -> ChainPlane:
        return ChainPlane(ids, "UNRESOLVED", reason=reason)

    topology, geometry = context.topology_snapshot, context.geometry_facts
    if not uses:
        return unresolved("EMPTY_GROUP")
    if topology is None or geometry is None:
        return unresolved("MISSING_SNAPSHOT")
    segments = []
    measured = set()
    for use, span in zip(uses, spans or (None,) * len(uses), strict=True):
        if topology.patch_chains.get(use.id) is not use:
            return unresolved("UNKNOWN_OCCURRENCE")
        if span is None and use.chain_id in measured:
            continue
        if span is None:
            measured.add(use.chain_id)
        chain = topology.chains.get(use.chain_id)
        facts = geometry.chain_facts.get(use.chain_id)
        problem = chain_geometry_problem(chain, facts, use)
        if problem:
            return unresolved(problem)
        if span is None:
            segments.extend(facts.segments)
        else:
            segments.extend(facts.segments[i] for i in span.segment_indices)
    measurement = group_plane(segments)
    if measurement is None:
        return unresolved("INCONSISTENT_POSITION")
    normal, deviation, extent = measurement
    if normal is None:
        return ChainPlane(ids, "COLLINEAR", extent=extent, reason="NO_UNIQUE_PLANE")
    if deviation > COLLINEAR_SINE * extent:
        return ChainPlane(ids, "NONPLANAR", normal, deviation, extent, "OUT_OF_PLANE")
    return ChainPlane(ids, "PLANAR", normal, deviation, extent)
