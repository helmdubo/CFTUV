"""
Layer: pipeline

Rules:
- Submit whole pChain scopes. Decide competing requests together before assembly.
- Only a proved refinement may replace an existing directive. Preserve its history.
- Open a physical belt by support pair, independently of traversal and mesh IDs.
"""

from collections import defaultdict
from dataclasses import dataclass, replace
from math import acos, fsum

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_2_geometry.measures import dot, normalize
from scaffold_core.layer_3_relations.belts import Panels
from scaffold_core.layer_3_relations.line_lattice import chain_order, source_order, walks
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_3_relations.roundoff import development_residual, structural_match
from scaffold_core.layer_3_relations.run_corners import turns
from scaffold_core.layer_5_runtime.islands import find_root, is_rigid_seam
from scaffold_core.user_filters.build import rib_preference
from scaffold_core.user_filters.model import (
    RULE_BEVEL_WITH_ITS_SURFACES, RULE_VERTICAL_APART_FROM_HORIZONTAL, RULE_WALL_FRAME,
    FilterSnapshot, SeamDirective, SeamDirectiveKind,
)


@dataclass(frozen=True)
class ProposalScope:
    kind: str
    shell_id: str
    patch_ids: frozenset[str]
    chain_ids: frozenset[str]
    patch_chain_ids: frozenset[str]


def proposal_scope(top, kind, patches, chains=None):
    patches = frozenset(patches)
    shell, = {top.patches[p].shell_id for p in patches}
    sides = frozenset(u for p in patches for k in top.patches[p].loop_ids for u in top.loops[k].patch_chain_ids
                      if chains is None or top.patch_chains[u].chain_id in chains)
    return ProposalScope(kind, shell, patches, frozenset(top.patch_chains[u].chain_id for u in sides), sides)


@dataclass(frozen=True)
class SeamProposal:
    scope: ProposalScope
    directives: tuple[SeamDirective, ...]
    evidence: object
    releases: tuple[SeamDirective, ...] = ()
    refusal: Diagnostic | None = None
    excluded: frozenset[str] = frozenset()  # the patches with faces the user excluded: the wall-frame rule gives way there


_STAGES = {
    "JOIN_BEVELS": "bevel_joins", "SLOPE_BAND": "slope_bands", "WALL_BELT": "wall_belts", "BELT_CUT": "belt_cut",
}


def _can_replace(kind, prior, new, excluded):
    if prior.seam != new.seam:
        return False
    if kind == "JOIN_BEVELS":
        return (prior.rule, prior.kind) in (
            (RULE_VERTICAL_APART_FROM_HORIZONTAL, SeamDirectiveKind.SPLIT),
            (RULE_BEVEL_WITH_ITS_SURFACES, SeamDirectiveKind.JOIN),
            *(((RULE_WALL_FRAME, SeamDirectiveKind.SPLIT),) if prior.seam[1] & excluded else ()),
        )
    return (kind == "BELT_CUT" and new.kind is SeamDirectiveKind.SPLIT
            and prior.kind is SeamDirectiveKind.JOIN and prior.rule == RULE_BEVEL_WITH_ITS_SURFACES)


def resolve_seams(context, proposals):
    """Independent attachments can share owners. A band requires exact membership.

    A bound attachment takes precedence over an optional band. Competing bands
    on a common panel are both refused. A shared split alone claims no panel.
    """
    proposals = tuple(proposals)
    if not proposals:
        return context, ()
    diagnostics = [p.refusal for p in proposals if p.refusal]
    proposals = tuple(p for p in proposals if not p.refusal)
    owners = defaultdict(list)
    for proposal in proposals:
        for patch in proposal.scope.patch_ids:
            owners[patch].append(proposal)
    snapshot = context.filter_snapshot or FilterSnapshot()
    rules = {d.chain_id: d for d in snapshot.directives}
    accepted, changes = [], defaultdict(dict)
    claimed = {}
    for proposal in proposals:
        scope = proposal.scope
        kind = scope.kind
        if kind not in _STAGES:
            raise ValueError(f"SEAM_PROPOSAL_UNKNOWN {kind}")
        if kind in ("SLOPE_BAND", "WALL_BELT"):
            conflicts = {other.scope.kind for p in scope.patch_ids for other in owners[p] if other is not proposal}
            if conflicts:
                band = proposal.evidence
                if kind == "SLOPE_BAND":
                    code = "SLOPE_BAND_AMBIGUOUS"
                    entities = (band.centre_patch_id, *band.patch_ids)
                    facts = {"rail_paths": band.rail_paths}
                else:
                    code = "WALL_BELT_SCOPE_CONFLICT"
                    entities = tuple(sorted(scope.patch_ids))
                    facts = {"rails": tuple(sorted(band.rails))}
                diagnostics.append(Diagnostic(
                    code, DiagnosticSeverity.INFO, "Competing proposals require the same panels.",
                    "pipeline.seam_plan", entities, {**facts, "conflicts": tuple(sorted(conflicts))},
                ))
                continue
        updates = changes[kind]
        for d in proposal.releases:
            if (kind != "SLOPE_BAND" or d.chain_id not in scope.chain_ids or d.chain_id in claimed
                    or d.rule != RULE_VERTICAL_APART_FROM_HORIZONTAL or rules.get(d.chain_id) != d):
                raise ValueError(f"SEAM_RELEASE_CONFLICT {d.chain_id}")
            claimed[d.chain_id] = updates[d.chain_id] = None
        for d in proposal.directives:
            k = d.chain_id
            if k not in scope.chain_ids or (k in claimed and claimed[k] != d):
                raise ValueError(f"SEAM_PROPOSAL_CONFLICT {k}")
            if k in rules and rules[k] != d and not _can_replace(kind, rules[k], d, proposal.excluded):
                reason = "BEVEL_JOIN_CONFLICT" if kind == "JOIN_BEVELS" else "SEAM_DIRECTIVE_CONFLICT"
                error = ValueError(f"{reason} {k}")
                error.patch_ids = d.seam[1]
                raise error
            claimed[k] = updates[k] = d
        accepted.append(proposal)
    for kind, stage in _STAGES.items():
        for k, d in changes.get(kind, {}).items():
            if d is None:
                del rules[k]
            else:
                rules[k] = d
        if kind in changes:
            snapshot = snapshot.with_directives(stage, tuple(rules.values()))
    snapshot = replace(snapshot, diagnostics=snapshot.diagnostics + tuple(diagnostics))
    return replace(context, filter_snapshot=snapshot, diagnostics=context.diagnostics.extend(diagnostics)), tuple(accepted)


@dataclass(frozen=True)
class CycleOpening:
    """The seam where a wall ring opens and why. The assembly sews it last: it stays cut if the ring is still whole."""

    cut: str
    alignment: float
    default_by_source: bool


def framed_patch_ids(structure):
    """The one mark `framed` (DD-55): a rigid panel, or a patch a Transition develops, carries a frame."""
    rigidity = structure.rigidity
    return (rigidity.planar_patch_ids - rigidity.warped_patch_ids) | {t.patch_id for t in structure.transitions}


@dataclass(frozen=True)
class PanelRing:
    """How the plan opens a ring of panels (DD-55). The assembly sews the openings last; one sewn is noted."""

    keeper: str
    cut_off: tuple[str, ...]
    openings: tuple[str, ...]
    key: str  # the key that chose the keeper: CORNER, LENGTH or SOURCE_ORDER
    tie: bool  # the first key that was read left more than one panel
    notes: tuple[str, ...] = ()  # PANEL_RING_CORNER_UNMEASURED <panel>: the corner key gave way to the length


def _equal(residual):
    """Two measures of one kind, radians or relative lengths, are equal within the structural tolerance."""
    return structural_match(residual, 0.)


def _blocks(links):
    """The keys of the links (key, a, b) by blocks, the parts in which every two links lie on one simple cycle:
    Hopcroft and Tarjan over a graph with parallel links. Two parallel links are a cycle; a block of one is a bridge."""
    near, rank, low, edges, blocks = defaultdict(list), {}, {}, [], []
    for key, a, b in links:
        near[a].append((b, key))
        near[b].append((a, key))
    for start in near:
        if start in rank:
            continue
        rank[start] = low[start] = len(rank)
        stack = [(start, None, iter(near[start]))]
        while stack:
            node, via, todo = stack[-1]
            step = next(todo, None)
            if step is None:
                stack.pop()
                if stack:
                    parent = stack[-1][0]
                    low[parent] = min(low[parent], low[node])
                    if low[node] >= rank[parent]:  # the parent cuts the links pushed since `via` off the rest
                        cut = edges.index(via)
                        blocks.append(set(edges[cut:]))
                        del edges[cut:]
            elif step[1] != via:
                other, key = step
                if other not in rank:
                    rank[other] = low[other] = len(rank)
                    edges.append(key)
                    stack.append((other, key, iter(near[other])))
                elif rank[other] < rank[node]:  # a link back to an ancestor, pushed once from below
                    low[node] = min(low[node], rank[other])
                    edges.append(key)
    return blocks


def _keeper_order(context, panels, seams):
    """The panels of a ring in the order of the key of DD-55, the key that chose the first, whether the first key read
    tied and the notes. Key: the largest departure from a right angle of the corners (RunCornerRelation) on the
    frameless patch at the two ends of each seam with the panel, the smaller first; then the longer seam; then the
    source order. Equal within the structural tolerance, lengths against the longest of their tie."""
    relations = context.relation_snapshot
    use_of = {e.id: e.patch_chain_id for e in relations.patch_chain_directional_evidence}
    ends = defaultdict(list)  # a use: the corners where its patch's boundary leaves it or comes to it
    for (arriving, leaving), corner in turns(relations.run_corner_relations).items():
        if use_of[arriving] != use_of[leaving]:
            ends[use_of[arriving]].append(corner)
            ends[use_of[leaving]].append(corner)
    departure, lengths, notes = defaultdict(list), defaultdict(list), []
    for seam, panel, free in seams:
        corners = ends[seam.first_patch_chain_id if seam.first_patch_id == free else seam.second_patch_chain_id]
        if len(corners) != 2:  # an end without one fan of faces (RUN_CORNER_UNMEASURED) or a closed use
            notes.append(f"PANEL_RING_CORNER_UNMEASURED {panel}")
        departure[panel] += [development_residual(c.interior_angle_sum, RunCornerKind.RIGHT) for c in corners]
        lengths[panel].append(seam.shared_length)
    order, first = [], None
    while len(order) < len(panels):
        tied, key, read = [p for p in panels if p not in order], "CORNER", []  # read: what each key read left
        if not notes:
            best = min(max(departure[p]) for p in tied)
            tied = [p for p in tied if _equal(max(departure[p]) - best)]
            read.append(len(tied))
        if len(tied) > 1:
            top = max(max(lengths[p]) for p in tied)
            tied, key = [p for p in tied if _equal((top - max(lengths[p])) / top)], "LENGTH"
            read.append(len(tied))
        first = first or (key if len(tied) == 1 else "SOURCE_ORDER", max(read, default=0) > 1)
        order.append(tied[0])  # the first in the source of the tie
    return order, *first, tuple(dict.fromkeys(notes))


def _panel_rings(context, structure):
    """Each ring of panels (DD-55) in source order, with its patches.

    Links: the seams without a directive between a patch without a frame and a frameless or rigid patch. A group, the
    patches the links connect, is a ring of panels when two or more panels lie on one cycle of links, in one block of
    the links: a simple cycle passes through both. The panels on such a cycle are the candidates for the keeper. Two
    panels of the group joined by a path of rigid seams no filter splits, through any rigid patches, make it no ring.
    """
    top = context.topology_snapshot
    rigidity = structure.rigidity
    rigid, framed = rigidity.planar_patch_ids - rigidity.warped_patch_ids, framed_patch_ids(structure)
    allowed = rigid | (top.patches.keys() - framed)
    directives = context.filter_snapshot.directives if context.filter_snapshot else ()
    split = {d.seam for d in directives if d.kind is SeamDirectiveKind.SPLIT}
    said = {d.seam for d in directives}
    place = {p: i for i, p in enumerate(top.patches)}  # Layer 1 keeps the patches in source order (first face)
    paths, groups = {p: p for p in top.patches}, {p: p for p in top.patches}
    links = []
    for a in context.relation_snapshot.patch_adjacencies.values():
        pair = a.first_patch_id, a.second_patch_id
        if pair[0] == pair[1]:
            continue
        if is_rigid_seam(rigidity, a.chain_id, *pair) and (a.chain_id, frozenset(pair)) not in split:
            paths[find_root(paths, pair[0])] = find_root(paths, pair[1])
        if allowed.issuperset(pair) and not rigid.issuperset(pair) and (a.chain_id, frozenset(pair)) not in said:
            links.append(a)
            groups[find_root(groups, pair[0])] = find_root(groups, pair[1])
    candidates = set()
    for block in _blocks((a.id, a.first_patch_id, a.second_patch_id) for a in links):
        on = {p for a in links if a.id in block for p in (a.first_patch_id, a.second_patch_id) if p in rigid}
        candidates |= on if len(on) > 1 else set()
    by_group = defaultdict(list)
    for a in links:
        by_group[find_root(groups, a.first_patch_id)].append(a)
    rings = []
    for ring in by_group.values():
        members = {p for a in ring for p in (a.first_patch_id, a.second_patch_id)}
        seams = [(a, panel, free) for a in ring for panel, free in ((a.first_patch_id, a.second_patch_id),
                                                                  (a.second_patch_id, a.first_patch_id))
                 if panel in rigid]  # (seam, panel, frameless patch)
        panels = sorted({p for _, p, _ in seams}, key=place.get)
        if candidates.isdisjoint(panels) or len({find_root(paths, p) for p in panels}) < len(panels):
            continue
        loose = {p: p for p in members}
        for a in ring:
            if framed.isdisjoint((a.first_patch_id, a.second_patch_id)):
                loose[find_root(loose, a.first_patch_id)] = find_root(loose, a.second_patch_id)
        rings.append((min(map(place.get, members)), seams, panels, loose, frozenset(members)))
    order = chain_order(top, context.source_snapshot)
    for _, seams, panels, loose, members in sorted(rings):  # source order: disjoint groups, a unique first place
        # The key of DD-55 orders the candidates, then by itself the other panels of the group (on a bridge, on another
        # cycle) to which the frameless patches the keeper does not reach go: the keeper is a candidate.
        (panels, key, tie, notes), *rest = (
            _keeper_order(context, part, [s for s in seams if s[1] in part])
            for part in ([p for p in panels if p in candidates], [p for p in panels if p not in candidates]) if part)
        for more, *_, later in rest:
            panels, notes = panels + more, tuple(dict.fromkeys(notes + later))
        touching = defaultdict(set)
        for _, panel, free in seams:
            touching[find_root(loose, free)].add(panel)
        owner = {part: next(p for p in panels if p in near) for part, near in touching.items()}  # the keeper first
        openings = sorted({a.chain_id for a, panel, free in seams if owner[find_root(loose, free)] != panel}, key=order.get)
        yield PanelRing(panels[0], tuple(panels[1:]), tuple(openings), key, tie, notes), members


def _support_normal(geo, seam, patch):
    """Measure the incident side at this rail, even when the patch curves elsewhere."""
    uid = seam.first_patch_chain_id if seam.first_patch_id == patch else seam.second_patch_chain_id
    side = geo.patch_chain_facts[uid]
    segments = geo.chain_facts[side.chain_id].segments
    if len(side.segment_side_normals) != len(segments) or None in side.segment_side_normals:
        return None
    weighted = (tuple(s.length * x for x in n) for s, n in zip(segments, side.segment_side_normals))
    normal = normalize(tuple(map(fsum, zip(*weighted))))
    return normal if any(normal) else None


def _support_opening(context, rails, bridges, rules, adjacent):
    """Reduce intermediate strips to their two supports before choosing a physical seam."""
    geo = context.geometry_facts
    starts = [geo.vertex_facts[u.start_vertex_id].position for u in rails]
    ends = [geo.vertex_facts[u.end_vertex_id].position for u in rails]
    # All ribs must cross between the two rims. A coplanar fan with a
    # geometrically compatible closure has no such directed separation.
    offsets = [tuple(y-x for x, y in zip(a, b)) for a, b in zip(starts, ends)]
    axis = tuple(map(sum, zip(*offsets)))
    if any(dot(axis, d) <= 0 for d in offsets):
        return None
    normals = [n for u in rails for n, _ in geo.patch_facts[u.patch_id].face_normals]
    if not normals or all(abs(dot(normals[0], n)) > 1 - DEFAULT_FLOAT_EPSILON for n in normals):
        return None
    if any(d.kind is SeamDirectiveKind.SPLIT for u in rails if (d := rules.get(u.chain_id))):
        return None

    order = chain_order(context.topology_snapshot, context.source_snapshot)
    seams = [u.chain_id for u in rails]
    panels = [u.patch_id for u in rails]
    candidates = []
    for i, patch in enumerate(panels):
        if patch in bridges:
            continue
        other = panels[i-1]
        pair = [seams[i]]
        if other in bridges:
            pair.append(seams[i-1])
            if bridges[other] != set(pair) or panels[i-2] in bridges:
                return None
            other = panels[i-2]
        choices = [k for k in pair if k not in rules or rules[k].rule == RULE_BEVEL_WITH_ITS_SURFACES]
        if not choices:
            continue
        preference = {k: rib_preference(context.filter_snapshot, geo.chain_facts[k], patch) for k in choices}
        a = _support_normal(geo, adjacent[pair[0]], patch)
        b = _support_normal(geo, adjacent[pair[-1]], other)
        if a is None or b is None:
            return None
        support = tuple(sorted(len(context.topology_snapshot.patches[p].loop_ids) for p in (patch, other)))
        rank = min(preference.values()), dot(a, b), support, min(map(order.get, choices))
        candidates.append((rank, preference))
    if not candidates:
        return None
    # Tie relative to the minimum at each priority. Rounding into buckets
    # makes the same symmetric support lose a tie at a bucket boundary.
    def tied(value, best):
        # Both scores are cosines. A fixed difference in cosine would
        # erase an inclination of nearly a degree at a vertical rail.
        return _equal(acos(max(-1., min(1., best))) - acos(max(-1., min(1., value))))

    for i in range(2):
        best = min(c[0][i] for c in candidates)
        candidates = [c for c in candidates if tied(c[0][i], best)]
    support = min(c[0][2] for c in candidates)
    peers = {rank[3]: (rank[0], preference) for rank, preference in candidates if rank[2] == support}
    score, preference = peers[min(peers)]  # a tie: the first seam in source order
    weakest = [k for k, value in preference.items() if tied(value, score)]
    return CycleOpening(min(weakest, key=order.get), score, len(weakest) > 1 or len(peers) > 1)


def _wall_rings(context, structure):
    """The hinges around every wall ring, each ring once, in source order.

    A ring is a line of the lattice that returns to itself (DD-56, MeshLattice.following) with one side on every
    panel and a whole surface line at every hinge. How exactly the walls develop is not asked: a wall of faces that are
    not quite planar turns its border by more than the structural tolerance and is a wall of the ring all the same.
    """
    top, relations = context.topology_snapshot, context.relation_snapshot
    panels, evidence = Panels(top, relations), relations.patch_chain_directional_evidence
    order, use_of = source_order(evidence, top, context.source_snapshot), {e.id: e.patch_chain_id for e in evidence}
    lines = {u.id for loop in structure.loops for u, line in zip(loop.uses, loop.surface_lines)
             if line and len(loop.uses) > 3}
    following = {a: b for a, (b, _) in relations.line_lattice.following.items()}
    rings = {}
    for runs, closed in walks(sorted(use_of, key=order.get), following):
        rim = [top.patch_chains[u] for u in dict.fromkeys(map(use_of.get, runs))]
        if closed and len(rim) > 2 and all(
                panels.over(a) is b and {panels.side(a, 1).id, panels.side(b, -1).id} <= lines
                for a, b in zip(rim, rim[1:] + rim[:1])):
            ribs = tuple(panels.side(u, -1) for u in rim)
            rings.setdefault(frozenset(u.chain_id for u in ribs), ribs)  # the other rim crosses the same hinges
    return rings


def cycle_proposals(context, structure):
    """Open each ring of panels, then choose where each other wall ring opens, once, even when both its rims
    return. It asks for no directive."""
    top = context.topology_snapshot
    seams = {a.chain_id: a for a in context.relation_snapshot.patch_adjacencies.values()}
    rules = {d.chain_id: d for d in context.filter_snapshot.directives} if context.filter_snapshot else {}
    bridges = {t.patch_id: {top.patch_chains[k].chain_id for k in t.patch_chain_ids}
               for t in structure.transitions if t.origin == "BEVEL"}
    bridges.update({t.strip.patch.id: {r.use.chain_id for r in t.rail_a + t.rail_b}
                    for t in structure.bevel_transitions if t.supported})
    rings = tuple(_panel_rings(context, structure))
    for ring, patches in rings:
        yield SeamProposal(proposal_scope(top, "PANEL_RING", patches, ring.openings), (), ring)
    for keys, rails in _wall_rings(context, structure).items():
        if any({u.patch_id for u in rails} <= patches for _, patches in rings):
            continue  # a ring of panels is opened by its panels (DD-56)
        opening = _support_opening(context, rails, bridges, rules, seams)
        if opening is None:
            continue
        yield SeamProposal(proposal_scope(top, "CYCLE_CUT", (u.patch_id for u in rails), keys), (), opening)
