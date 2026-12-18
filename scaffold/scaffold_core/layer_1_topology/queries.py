"""
Layer: 1 — Topology

Rules:
- Read-only topology query helpers only.
- No mutation, no builders, no geometry facts, no relations, no features, no runtime solve.
- This module imports only Layer 1 model and ids.
"""

from __future__ import annotations

from collections import defaultdict

from scaffold_core.ids import BoundaryLoopId, ChainId, PatchChainId, VertexId
from scaffold_core.layer_1_topology.model import PatchChain, SelfSeamKind, SurfaceModel


def patch_chains_for_chain(model: SurfaceModel, chain_id: ChainId) -> tuple[PatchChain, ...]:
    """Return all PatchChains referencing a Chain."""

    return tuple(use for use in model.patch_chains.values() if use.chain_id == chain_id)


def self_seam_kinds(model: SurfaceModel) -> dict[ChainId, SelfSeamKind]:
    """The one definition of SEAM_SELF: the Chains that are a seam of one Patch with itself, by kind.

    TWO_SIDES: two of the Chain's uses lie in one Patch. SLIT: the Chain has
    one use and its source edges repeat (the use walks an edge out and back).
    Each reader takes the kind it needs.
    """

    uses: dict[ChainId, list[PatchChain]] = defaultdict(list)
    for use in model.patch_chains.values():
        uses[use.chain_id].append(use)
    kinds: dict[ChainId, SelfSeamKind] = {}
    for chain_id, chain_uses in uses.items():
        patches = [use.patch_id for use in chain_uses]
        edges = model.chains[chain_id].source_edge_ids if chain_id in model.chains else ()
        if len(patches) != len(set(patches)):
            kinds[chain_id] = SelfSeamKind.TWO_SIDES
        elif len(chain_uses) == 1 and len(edges) != len(set(edges)):
            kinds[chain_id] = SelfSeamKind.SLIT
    return kinds


def patch_chains_in_loop(model: SurfaceModel, loop_id: BoundaryLoopId) -> tuple[PatchChain, ...]:
    """Return PatchChains in loop order."""

    loop = model.loops[loop_id]
    return tuple(model.patch_chains[use_id] for use_id in loop.patch_chain_ids)


def patch_chain_vertices(model: SurfaceModel, patch_chain_id: PatchChainId) -> tuple[VertexId, VertexId]:
    """Return materialized start/end vertices for a PatchChain."""

    use = model.patch_chains[patch_chain_id]
    if use.start_vertex_id is not None and use.end_vertex_id is not None:
        return use.start_vertex_id, use.end_vertex_id

    chain = model.chains[use.chain_id]
    if use.orientation_sign == 1:
        return chain.start_vertex_id, chain.end_vertex_id
    return chain.end_vertex_id, chain.start_vertex_id
