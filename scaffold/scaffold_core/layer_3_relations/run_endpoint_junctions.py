"""
Layer: 3 - Relations

Rules:
- Build evidence-only junctions for PatchChainDirectionalEvidence run endpoints, one per source vertex.
- Preserve Layer 1 Vertex, Chain, PatchChain, ScaffoldNode and ScaffoldEdge identity.
- Do not choose traces, rails, circuits, continuations, runtime behavior or UV data.
"""

from __future__ import annotations

from scaffold_core.ids import SourceVertexId
from scaffold_core.layer_3_relations.model import (
    PatchChainDirectionalEvidence,
    PatchChainEndpointRole,
    RunEndpointJunction,
    ScaffoldNode,
)


def build_run_endpoint_junctions(
    directional_evidence_items: tuple[PatchChainDirectionalEvidence, ...],
    scaffold_nodes: tuple[ScaffoldNode, ...],
) -> tuple[RunEndpointJunction, ...]:
    """Build grouped junction evidence for every directional-run endpoint."""

    ends_by_vertex: dict[SourceVertexId, list[tuple[str, PatchChainEndpointRole]]] = {}
    for run in directional_evidence_items:  # in source order, so are the ends at a junction
        ends_by_vertex.setdefault(run.start_source_vertex_id, []).append((run.id, PatchChainEndpointRole.START))
        ends_by_vertex.setdefault(run.end_source_vertex_id, []).append((run.id, PatchChainEndpointRole.END))
    node_by_vertex = {vertex: node.id for node in scaffold_nodes for vertex in node.source_vertex_ids}
    return tuple(  # in source order, each by its first run
        RunEndpointJunction(f"run_endpoint_junction:source:{vertex}", vertex, tuple(ends), node_by_vertex.get(vertex))
        for vertex, ends in ends_by_vertex.items()
    )
