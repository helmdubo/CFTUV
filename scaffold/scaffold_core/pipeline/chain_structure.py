"""
Layer: pipeline

Rules:
- Describe the shared pre-cut structure once, independently of UV transfer and display.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, field
from typing import Mapping

from scaffold_core.layer_3_relations.chain_plane import measure_chain_plane
from scaffold_core.ids import PatchChainId
from scaffold_core.layer_1_topology.model import SurfaceModel
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind
from scaffold_core.layer_3_relations.model import PatchChainSpan, RunCornerKind
from scaffold_core.layer_4_features.model import Transition
from scaffold_core.pipeline.belt_openings import BeltOpening, belt_openings
from scaffold_core.pipeline.bevel_belts import BevelBeltPair, inspect_bevel_belts
from scaffold_core.pipeline.bevel_binding import (
    BevelBinding, BevelChainRole, BevelTransition, bevel_chain_roles, bevel_transitions,
)
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.layer_3_relations.loop_sides import LoopSides, loop_sides
from scaffold_core.layer_3_relations.surface_paths import (
    SpineSection, SurfaceLink, SurfaceSpine, opposite_spines, spine_sections, surface_paths, whole_sections,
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


def complete_belt_spines(context, loops, links, spines, pairs):
    """Extend a unique pair of strict runs around reciprocal exterior belts.

    A measured turn stays a turn. Only the scope of the two paths changes. A step crosses a hinge where the
    lattice carries the two end runs straight across it (ACROSS_HINGE, STRAIGHT), whether or not a family
    crosses there: a turn by its exactness (LAT-5: an inexact angle, or an exact continuation of the strict
    paths), not by its class.
    """
    if not pairs:
        return spines
    peers = {a.uses[0].id: b for pair in opposite_spines(spines, loops) for a, b in (pair, pair[::-1])
             if a.status == "OPEN" and len(a.uses) > 1}
    if not peers:
        return spines
    owners = {u.id: s for s in spines if not s.member_spans for u in s.uses}
    sides = {loop.loop.id: loop for loop in loops}
    measured = {u.id for loop in loops for u, line in zip(loop.uses, loop.surface_lines) if line}
    crossings = defaultdict(list)
    for link in links:
        if (link.before.id in measured and link.after.id in measured
                and (not link.exact or link.status == "CONTINUES")
                and link.relation is not None and link.relation.kind is LatticeRelationKind.ACROSS_HINGE
                and link.relation.carries and link.relation.angle_kind is RunCornerKind.STRAIGHT):
            crossings[link.before.id, link.hinge].append(link.after.id)

    def extend(belt):
        path = []
        for i, step in enumerate(belt.steps):
            a, end, b = step.incoming, step.profile.end_use, step.outgoing
            if (end is None or crossings[a.use.id, a.rail.chain_id] != [end.id]
                    or crossings[end.id, b.rail.chain_id] != [b.use.id]
                    or b.use is not belt.steps[(i + 1) % len(belt.steps)].incoming.use):
                return None
            path.extend((a.use, end))

        members = {u.id for u in path}
        parts = {s.uses[0].id: s for u in path if (s := owners.get(u.id)) is not None}
        runs = [s for s in parts.values() if s.status != "SINGLE"]
        if len(members) != len(path) or len(runs) != 1:
            return None
        run, = runs
        head = run.uses[0]
        if head.id not in peers or head.id not in members:
            return None
        start = path.index(head)
        cycle = tuple(path[start:] + path[:start])
        n = len(run.uses)
        if cycle[:n] != run.uses:
            return None
        plane = measure_chain_plane(context, cycle)
        if plane.status == "UNRESOLVED":
            return None
        ribs = {(u.id, z.key if z else ()): (u, z)
                for s in parts.values() for u, z in s.portions(True) if u.id not in members}
        intervals = tuple(z for _, z in ribs.values())
        return SurfaceSpine(cycle, tuple(u for u, _ in ribs.values()), plane, "CLOSED", cycle[n:],
                            rib_spans=intervals if any(intervals) else ())

    candidates = []
    for pair in pairs:
        if (pair.status != "PAIRED" or len(pair.belts) != 2
                or any(s.winding != "POSITIVE" for s in pair.supports)
                or any(b.status != "CLOSED" or b.center is None or b.center_status != "CONFIRMED"
                       or b.center_winding != "POSITIVE" or len(b.steps) != len(pair.supports)
                       for b in pair.belts)):
            continue
        a, b = map(extend, pair.belts)
        if (a and b and peers[a.uses[0].id] is owners[b.uses[0].id]
                and opposite_spines((a, b), (sides[u.loop_id] for u in a.uses))):
            candidates.append((a, b))

    # Competing claims invalidate both pairs, independent of discovery order.
    claims = Counter(u.id for pair in candidates for s in pair for u in s.uses)
    accepted = [s for pair in candidates if all(claims[u.id] == 1 for p in pair for u in p.uses) for s in pair]
    absorbed = {u.id for s in accepted for u in s.deviations}
    replacements = {s.uses[0].id: s for s in accepted}
    return tuple(replacements.get(s.uses[0].id, s) for s in spines if s.uses[0].id not in absorbed)
