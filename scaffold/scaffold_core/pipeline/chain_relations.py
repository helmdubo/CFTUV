"""
Layer: pipeline

Rules:
- Index existing evidence by final PatchChain occurrence, before cuts or solve.
- A shared plane does not prove continuation. Opposite sides need not be parallel.
- Projected containment is independent of G1 loop order and does not prove a through opening.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass
from typing import TYPE_CHECKING

from scaffold_core.ids import BoundaryLoopId, PatchChainId
from scaffold_core.layer_1_topology.model import BoundaryLoopKind
from scaffold_core.layer_2_geometry.measures import add, length, subtract
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.layer_3_relations.roundoff import straight_chord_error, structural_match, uncertain_near
from scaffold_core.pipeline.belt_openings import projection_contains
from scaffold_core.pipeline.bevel_belts import _loop_points, _projected_winding
from scaffold_core.pipeline.context import PipelineContext

if TYPE_CHECKING:
    from scaffold_core.pipeline.chain_structure import ChainStructure


@dataclass(frozen=True)
class ChainRelations:
    """Continuation follows the walk. Spine indices address ChainStructure.spines."""

    previous: PatchChainId | None
    next: PatchChainId | None
    twin: PatchChainId | None
    twin_status: str
    twin_candidates: tuple[PatchChainId, ...]
    continues: tuple[PatchChainId, ...]
    ambiguous: tuple[PatchChainId, ...]
    common_support: tuple[PatchChainId, ...]
    orthogonal: tuple[PatchChainId, ...]
    parallel: tuple[PatchChainId, ...]
    opposite: PatchChainId | None
    across_bevel: tuple[PatchChainId, ...]
    bevel_contacts: tuple[PatchChainId, ...]
    spine: int | None
    ribs: tuple[PatchChainId, ...]
    rib_of: tuple[int, ...]
    outer_loops: tuple[BoundaryLoopId, ...]
    opening_loops: tuple[BoundaryLoopId, ...]
    through_opening: tuple[PatchChainId, ...]
    enclosure_slit: bool
    reason: str | None
    # Rule C mark of the parallel opposite: its directions lie within their error of the tolerance.
    # No decision reads it.
    parallel_uncertain: bool = False


def patch_chain_roles(structure: ChainStructure) -> dict[PatchChainId, tuple[str, ...]]:
    """Roles in compound paths, by oriented use. A rib can carry another spine."""
    paths = [path for path in structure.spines if len(path.uses) > 1]
    roles = {u.id: ("Spine",) for path in paths for u, part in path.portions() if part is None}
    for uid in dict.fromkeys(r.id for path in paths for r, part in path.portions(True) if part is None):
        roles[uid] = roles.get(uid, ()) + ("Rib",)
    return roles


def _parallel(first, second):
    """Entire G2 unit directions against each other in either traversal: (residual, error), or None unmeasured."""
    a, b = first.chord_direction, second.chord_direction
    errors = (straight_chord_error(first), straight_chord_error(second))
    if None in errors:
        return None
    return min(length(add(a, b)), length(subtract(a, b))), sum(errors)


def _bevel_links(transitions):
    """Each side sees just the occurrences facing it, in strip station order."""
    across, contacts = defaultdict(dict), defaultdict(dict)
    for transition in transitions:
        for a, b in transition.stations:
            across[a.use.id][b.use.id] = across[b.use.id][a.use.id] = None
            if transition.supported:
                across[a.opposite.id][b.opposite.id] = across[b.opposite.id][a.opposite.id] = None
        for contact in transition.contacts:
            if transition.whole(contact.slot):
                a, b = contact.use.id, contact.opposite.id
                contacts[a][b] = contacts[b][a] = None
    return across, contacts


def _returning_slits(context, patch, edge_counts):
    """An entire use must walk two banks of one unbranched slit, from the same mouth."""
    top, geometry = context.topology_snapshot, context.geometry_facts
    visits, candidates = Counter(), {}
    faces = set(patch.source_face_ids)
    for lid in patch.loop_ids:
        for uid in top.loops[lid].patch_chain_ids:
            use = top.patch_chains[uid]
            chain = geometry.chain_facts.get(use.chain_id)
            if not chain or use.orientation_sign not in (-1, 1):
                return set()
            vertices = chain.source_vertex_run[::use.orientation_sign]
            visits.update(vertices[:-1])
            edges = top.chains[use.chain_id].source_edge_ids
            mid = len(edges) // 2
            if (not mid or len(edges) % 2 or edges != edges[::-1] or vertices != vertices[::-1]
                    or use.start_vertex_id == use.end_vertex_id or len(set(vertices[:mid + 1])) != mid + 1
                    or any(edge_counts[e] != 2 for e in edges)):
                continue
            side = geometry.patch_chain_facts.get(uid)
            banks = side.segment_side_face_ids if side else ()
            if (len(banks) == len(edges) and faces.issuperset(banks)
                    and all(a != b for a, b in zip(banks, reversed(banks)))):
                candidates[uid] = vertices[:mid + 1]
    return {uid for uid, path in candidates.items()
            if visits[path[-1]] == 1 and all(visits[v] == 2 for v in path[:-1])}


def contour_points(context, loop, slits):
    """Keep the complete validated walk for topology. Measure the area boundary only."""
    points = _loop_points(context, loop)
    if not slits:
        return points
    top = context.topology_snapshot
    keep, start = [], 0
    for uid in loop.patch_chain_ids:
        end = start + len(top.chains[top.patch_chains[uid].chain_id].source_edge_ids)
        if uid not in slits:
            keep.extend(points[start:end])
        start = end
    return tuple(keep)


def enclosed_loops(context: PipelineContext) -> dict[BoundaryLoopId, tuple[BoundaryLoopId, ...]]:
    return _enclosures(context)[0]


def _enclosures(context):
    """Require a unique exterior and a disjoint, enclosed contour in its patch projection."""
    top = context.topology_snapshot
    if top is None or context.geometry_facts is None:
        raise ValueError("ENCLOSED_LOOPS_REQUIRES_TOPOLOGY_AND_GEOMETRY")
    openings, slits = {}, set()
    edge_counts = Counter(e for use in top.patch_chains.values() for e in top.chains[use.chain_id].source_edge_ids)
    for patch in top.patches.values():
        if len(patch.loop_ids) < 2:
            continue
        winding = {lid: _projected_winding(context, top.loops[lid]) for lid in patch.loop_ids
                   if top.loops[lid].kind is not BoundaryLoopKind.DEGRADED}
        positive = [lid for lid, sign in winding.items() if sign == "POSITIVE"]
        if len(positive) != 1:
            continue
        outer, = positive
        candidates = _returning_slits(context, patch, edge_counts)
        normal = context.geometry_facts.patch_facts[patch.id].normal
        rim = _loop_points(context, top.loops[outer])
        inner = tuple(lid for lid, sign in winding.items() if sign == "NEGATIVE"
                      and projection_contains(normal, rim, contour_points(context, top.loops[lid], candidates)))
        if inner:
            openings[outer] = inner
            slits.update(uid for lid in inner for uid in top.loops[lid].patch_chain_ids if uid in candidates)
    return openings, slits


def chain_relations(
    context: PipelineContext, structure: ChainStructure,
) -> dict[PatchChainId, ChainRelations]:
    """Project every use, retaining the reason when a use belongs to no spine."""
    top = context.topology_snapshot
    if top is None or context.geometry_facts is None or context.relation_snapshot is None:
        raise ValueError("CHAIN_RELATIONS_REQUIRES_RELATIONS")
    structure.require_topology(context)
    incidence = build_chain_patch_chain_incidence_index(top)
    facts = context.geometry_facts.chain_facts
    previous, following, opposite, parallel, reasons, parallel_marks = {}, {}, {}, {}, {}, {}
    for sides in structure.loops:
        for i, use in enumerate(sides.uses):
            if sides.reason != "LOOP_INCOMPLETE":
                previous[use.id] = sides.uses[i - 1].id
                following[previous[use.id]] = use.id
            reasons[use.id] = sides.reason if sides.status == "UNRESOLVED" else sides.side_status[i]
        for a, b in sides.opposites:
            opposite[a.id], opposite[b.id] = b.id, a.id
            measured = _parallel(facts[a.chain_id], facts[b.chain_id]) if reasons[a.id] == reasons[b.id] == "LINE" \
                else None
            if measured is not None:
                parallel_marks[a.id] = parallel_marks[b.id] = uncertain_near(*measured)
                if structural_match(*measured):
                    parallel[a.id], parallel[b.id] = (b.id,), (a.id,)

    continues, ambiguous = defaultdict(set), defaultdict(set)
    common, orthogonal = defaultdict(set), defaultdict(set)
    for link in structure.links:
        a, b = link.before.id, link.after.id
        if a == b or link.local:
            continue
        status = link.semantic_status
        if status == "CONTINUES":
            continues[a].add(b)
        for x, y in ((a, b), (b, a)):
            if status == "AMBIGUOUS":
                ambiguous[x].add(y)
            if link.plane.status in ("PLANAR", "COLLINEAR"):
                common[x].add(y)
            if status == "ORTHOGONAL":
                orthogonal[x].add(y)

    members, rib_of = {}, defaultdict(list)
    for i, spine in enumerate(structure.spines):
        for use, part in spine.portions():
            if part is None:
                members[use.id] = i
        for rib, part in spine.portions(True):
            if part is None:
                rib_of[rib.id].append(i)
    across, contacts = _bevel_links(structure.bevel_transitions)
    openings, slits = _enclosures(context)
    outer = {lid: (rim,) for rim, ids in openings.items() for lid in ids}
    through = defaultdict(set)
    for item in structure.openings:
        if item.status == "THROUGH_OPENING":
            for a, b in item.sides:
                through[a.id].add(b.id)
                through[b.id].add(a.id)
    result = {}
    for uid, use in top.patch_chains.items():
        peers = tuple(sorted(p.id for p in incidence[use.chain_id] if p.id != uid))
        twin = None
        if not peers:
            status = "BOUNDARY"
        elif len(peers) > 1:
            status = "AMBIGUOUS"
        elif top.patch_chains[peers[0]].orientation_sign == use.orientation_sign:
            status = "SAME_ORIENTATION"
        else:
            status, twin = "TWIN", peers[0]
        index = members.get(uid)
        reason = reasons.get(uid, "NO_LOOP_EVIDENCE") if index is None else None
        ribs = (r for r in orthogonal[uid] if index in rib_of[r] and top.patch_chains[r].loop_id == use.loop_id)
        result[uid] = ChainRelations(
            previous=previous.get(uid), next=following.get(uid), twin=twin, twin_status=status,
            twin_candidates=peers, continues=tuple(sorted(continues[uid])), ambiguous=tuple(sorted(ambiguous[uid])),
            common_support=tuple(sorted(common[uid])), orthogonal=tuple(sorted(orthogonal[uid])),
            parallel=parallel.get(uid, ()), opposite=opposite.get(uid), across_bevel=tuple(across.get(uid, ())),
            bevel_contacts=tuple(contacts.get(uid, ())),
            spine=index, ribs=tuple(sorted(ribs)),
            rib_of=tuple(rib_of[uid]), outer_loops=outer.get(use.loop_id, ()),
            opening_loops=openings.get(use.loop_id, ()), through_opening=tuple(sorted(through[uid])),
            enclosure_slit=uid in slits,
            reason="NO_SPINE" if reason == "LINE" else reason,
            parallel_uncertain=parallel_marks.get(uid, False),
        )
    return result
