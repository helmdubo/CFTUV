"""
Layer: pipeline

Rules:
- Describe the shared pre-cut structure once, independently of UV transfer and display.
"""

from __future__ import annotations

from dataclasses import dataclass

from scaffold_core.pipeline.belt_openings import BeltOpening, belt_openings
from scaffold_core.pipeline.bevel_belts import BevelBeltPair, inspect_bevel_belts
from scaffold_core.pipeline.bevel_binding import BevelBinding
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.loop_sides import LoopSides, loop_sides
from scaffold_core.pipeline.surface_paths import (
    SpineSection, SurfaceLink, SurfaceSpine, complete_belt_spines, opposite_spines, spine_sections, surface_paths,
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


def inspect_chain_structure(context: PipelineContext, binding: BevelBinding | None = None) -> ChainStructure:
    """Observe the original patch occurrences before filters or a choice of cuts."""
    if context.relation_snapshot is None:
        raise ValueError("CHAIN_STRUCTURE_REQUIRES_RELATIONS")
    loops = loop_sides(context)
    links, spines = surface_paths(context, loops)
    pairs = inspect_bevel_belts(context, binding) if binding is not None else ()
    spines = complete_belt_spines(context, loops, links, spines, pairs)
    opposite = opposite_spines(spines, loops)
    return ChainStructure(loops, links, spines, opposite, pairs, belt_openings(context, pairs),
                          spine_sections(opposite, loops))
