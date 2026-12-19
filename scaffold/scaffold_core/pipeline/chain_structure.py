"""
Layer: pipeline

Rules:
- Describe the shared pre-cut structure once, independently of UV transfer and display.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Mapping

from scaffold_core.ids import PatchChainId
from scaffold_core.layer_1_topology.model import SurfaceModel
from scaffold_core.layer_3_relations.belts import Belt, Panels
from scaffold_core.layer_3_relations.model import PatchChainSpan
from scaffold_core.layer_4_features.model import Transition
from scaffold_core.pipeline.belt_openings import BeltOpening, belt_openings
from scaffold_core.pipeline.bevel_binding import (
    BevelBinding, BevelChainRole, BevelTransition, bevel_chain_roles, bevel_transitions,
)
from scaffold_core.pipeline.chain_relations import enclosures
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.layer_3_relations.loop_sides import LoopSides, loop_sides
from scaffold_core.layer_3_relations.surface_paths import SurfaceLink, SurfaceSpine, surface_paths


@dataclass(frozen=True)
class ChainStructure:
    loops: tuple[LoopSides, ...]
    links: tuple[SurfaceLink, ...]
    spines: tuple[SurfaceSpine, ...]
    belts: tuple[Belt, ...]
    openings: tuple[BeltOpening, ...]
    bevel_binding: BevelBinding | None
    bevel_roles: tuple[BevelChainRole, ...]
    bevel_transitions: tuple[BevelTransition, ...]
    topology: SurfaceModel = field(repr=False, compare=False)
    transitions: tuple[Transition, ...] = ()
    boundary_spans: Mapping[PatchChainId, tuple[PatchChainSpan, ...]] = field(default_factory=dict)

    def require_topology(self, context: PipelineContext) -> None:
        if self.topology is not context.topology_snapshot:
            raise ValueError("CHAIN_STRUCTURE_TOPOLOGY_MISMATCH")


def inspect_chain_structure(context: PipelineContext, binding: BevelBinding | None = None) -> ChainStructure:
    """Observe the original patch occurrences before filters or a choice of cuts."""
    if context.relation_snapshot is None:
        raise ValueError("CHAIN_STRUCTURE_REQUIRES_RELATIONS")
    loops = loop_sides(context)
    links, spines = surface_paths(context, loops)
    panels = Panels(context.topology_snapshot, context.relation_snapshot)
    roles = transitions = openings = rails = ()
    if binding is not None:
        roles = bevel_chain_roles(context, binding)
        transitions = bevel_transitions(context, binding, roles=roles)
        rails = {r.use.chain_id for t in transitions if t.supported for r in t.rail_a + t.rail_b}
    belts = panels.belts(rails)
    if binding is not None:
        openings = belt_openings(panels, belts, {s.patch.id for s in binding.strips}, enclosures(context)[0])
    # A composite border has local sides even when it cannot participate
    # as one whole side of a spine. Keep the original loop and its arity.
    borders = {uid: spans for uid, spans in context.relation_snapshot.patch_chain_spans.items()
               if len(spans) > 1 and spans[0].one_sided}
    return ChainStructure(loops, links, spines, belts, openings, binding, roles, transitions, context.topology_snapshot,
                          context.feature_snapshot.transitions if context.feature_snapshot else (), borders)

