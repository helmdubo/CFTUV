"""
Layer: pipeline

Rules:
- Describe the pre-cut structure the plan reads once. The links are measured when somebody asks: of the plan only
  an inclined belt does. With walls_apart off a strip with mitred ends keeps no frame: it would make the house one
  piece, and the overlap of one junction would refuse all of it. The display derives its spines and openings from them. The rigidity of the seams waits to be
  asked too: it reads topology, facts and relations, which resolve_seams leaves as they are.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from functools import cached_property

from scaffold_core.layer_3_relations.belts import Belt, Panels
from scaffold_core.layer_4_features.model import Transition
from scaffold_core.layer_5_runtime.islands import SeamRigidity, seam_rigidity
from scaffold_core.pipeline.bevel_binding import BevelBinding, BevelTransition, bevel_transitions
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.layer_3_relations.loop_sides import LoopSides, loop_sides
from scaffold_core.layer_3_relations.surface_paths import SurfaceLink, surface_links


@dataclass(frozen=True)
class ChainStructure:
    loops: tuple[LoopSides, ...]
    belts: tuple[Belt, ...]
    bevel_binding: BevelBinding | None
    bevel_transitions: tuple[BevelTransition, ...]
    context: PipelineContext = field(repr=False, compare=False)
    transitions: tuple[Transition, ...] = ()

    @cached_property
    def links(self) -> tuple[SurfaceLink, ...]:
        return surface_links(self.context, self.loops)

    @cached_property
    def rigidity(self) -> SeamRigidity:
        return seam_rigidity(self.context)

    def require_topology(self, context: PipelineContext) -> None:
        if self.context.topology_snapshot is not context.topology_snapshot:
            raise ValueError("CHAIN_STRUCTURE_TOPOLOGY_MISMATCH")


def inspect_chain_structure(context: PipelineContext, binding: BevelBinding | None = None) -> ChainStructure:
    """Observe the original patch occurrences before filters or a choice of cuts."""
    if context.relation_snapshot is None:
        raise ValueError("CHAIN_STRUCTURE_REQUIRES_RELATIONS")
    loops = loop_sides(context)
    bound = () if binding is None else bevel_transitions(context, binding)
    rails = {r.use.chain_id for t in bound if t.supported for r in t.rail_a + t.rail_b}
    belts = Panels(context.topology_snapshot, context.relation_snapshot).belts(rails)
    transitions = context.feature_snapshot.transitions if context.feature_snapshot else ()
    if context.filter_snapshot and not context.filter_snapshot.options.walls_apart:
        transitions = tuple(t for t in transitions if t.layout == "LADDER")
    return ChainStructure(loops, belts, binding, bound, context, transitions)
