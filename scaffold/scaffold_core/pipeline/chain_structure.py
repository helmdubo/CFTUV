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
from scaffold_core.layer_3_relations.model import PatchChainSpan
from scaffold_core.layer_4_features.model import Transition
from scaffold_core.pipeline.belt_openings import BeltOpening, belt_openings
from scaffold_core.pipeline.bevel_belts import BevelBeltPair, inspect_bevel_belts
from scaffold_core.pipeline.bevel_binding import (
    BevelBinding, BevelChainRole, BevelTransition, bevel_chain_roles, bevel_transitions,
)
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.loop_sides import LoopSides, loop_sides
from scaffold_core.pipeline.surface_paths import (
    SpineSection, SurfaceLink, SurfaceSpine, complete_belt_spines, opposite_spines, spine_sections, surface_paths, whole_sections,
)


@dataclass(frozen=True)
class ChainStructure:
    loops: tuple[LoopSides, ...]
    links: tuple[SurfaceLink, ...]
    spines: tuple[SurfaceSpine, ...]
    opposite_spines: tuple[tuple[SurfaceSpine, SurfaceSpine], ...]
    belts: tuple[BevelBeltPair, ...]
    openings: tuple[BeltOpening, ...]
    spine_sections: tuple[SpineSection, ...]
    bevel_binding: BevelBinding | None
    bevel_roles: tuple[BevelChainRole, ...]
    bevel_transitions: tuple[BevelTransition, ...]
    topology: SurfaceModel = field(repr=False, compare=False)
    transitions: tuple[Transition, ...] = ()
    boundary_spans: Mapping[PatchChainId, tuple[PatchChainSpan, ...]] = field(default_factory=dict)

    @property
    def span_roles(self):
        """Interval-scoped roles. Never promote either tip to the complete occurrence."""
        roles = {}
        for path in self.spines:
            if len(path.uses) < 2:
                continue
            for role in ("Spine", "Rib"):
                for use, span in path.portions(role == "Rib"):
                    if span:
                        roles.setdefault(use.id, {})[span.key, role] = span
        return roles

    def require_topology(self, context: PipelineContext) -> None:
        if self.topology is not context.topology_snapshot:
            raise ValueError("CHAIN_STRUCTURE_TOPOLOGY_MISMATCH")


def inspect_chain_structure(context: PipelineContext, binding: BevelBinding | None = None) -> ChainStructure:
    """Observe the original patch occurrences before filters or a choice of cuts."""
    if context.relation_snapshot is None:
        raise ValueError("CHAIN_STRUCTURE_REQUIRES_RELATIONS")
    loops = loop_sides(context)
    links, spines = surface_paths(context, loops)
    roles = transitions = pairs = ()
    if binding is not None:
        roles = bevel_chain_roles(context, binding)
        transitions = bevel_transitions(context, binding, roles=roles)
        pairs = inspect_bevel_belts(context, binding, transitions=transitions)
    spines = complete_belt_spines(context, loops, links, spines, pairs)
    opposite = opposite_spines(tuple(whole_sections(context, spines)), loops)
    # A composite border has local sides even when it cannot participate
    # as one whole side of a spine. Keep the original loop and its arity.
    borders = {uid: spans for uid, spans in context.relation_snapshot.patch_chain_spans.items()
               if len(spans) > 1 and spans[0].one_sided}
    return ChainStructure(loops, links, spines, opposite, pairs, belt_openings(context, pairs),
                          spine_sections(opposite, loops), binding, roles, transitions, context.topology_snapshot,
                          context.feature_snapshot.transitions if context.feature_snapshot else (), borders)
