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
from scaffold_core.layer_2_geometry.measures import dot, normalize, subtract
from scaffold_core.layer_3_relations.alignment import source_order
from scaffold_core.layer_3_relations.roundoff import structural_match
from scaffold_core.user_filters.build import rib_preference
from scaffold_core.user_filters.model import (
    RULE_BEVEL_WITH_ITS_SURFACES, RULE_VERTICAL_APART_FROM_HORIZONTAL,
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


RING_RULE = "closed wall ring: largest support turn, then local position"
INCLINED_RULE = "closed wall ring: prefer upright supports, then turn"
_STAGES = {
    "JOIN_BEVELS": "bevel_joins", "SLOPE_BAND": "slope_bands", "WALL_BELT": "wall_belts",
    "CYCLE_CUT": "cycle_cut", "BELT_CUT": "belt_cut",
}


def _can_replace(kind, prior, new):
    if prior.seam != new.seam:
        return False
    if kind == "JOIN_BEVELS":
        return (prior.rule, prior.kind) in (
            (RULE_VERTICAL_APART_FROM_HORIZONTAL, SeamDirectiveKind.SPLIT),
            (RULE_BEVEL_WITH_ITS_SURFACES, SeamDirectiveKind.JOIN),
        )
    if kind in ("CYCLE_CUT", "BELT_CUT") and new.kind is SeamDirectiveKind.SPLIT:
        return prior.kind is SeamDirectiveKind.JOIN and prior.rule == RULE_BEVEL_WITH_ITS_SURFACES
    return kind == "BELT_CUT" and prior.kind is SeamDirectiveKind.SPLIT and prior.rule == INCLINED_RULE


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
            if k in rules and not _can_replace(kind, rules[k], d):
                reason = "BEVEL_JOIN_CONFLICT" if kind == "JOIN_BEVELS" else "SEAM_DIRECTIVE_CONFLICT"
                raise ValueError(f"{reason} {k}")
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
    support_patch_ids: frozenset[str]
    rail_chain_ids: frozenset[str]
    cut: str
    alignment: float
    turn_cosine: float
    position: tuple[float, float, float]
    default_by_position: bool
    default_by_source: bool = False


def _ring(top, steps, seams, lines):
    """The seams around a ring. steps: each use with the one it goes on into, in the ring's order either way around.

    Each step must share the same opposite rib on the next panel, so a ring with a step missing has none.
    """
    walk = [top.patch_chains[u] for u in steps]
    if len(walk) < 3:
        return ()
    if steps[walk[0].id] != walk[1].id:
        walk.reverse()
    rails = []
    for a, b in zip(walk[-1:] + walk[:-1], walk):
        before, after = (top.loops[u.loop_id].patch_chain_ids for u in (a, b))
        if len(before) < 4 or len(after) < 4:
            return ()
        left, right = before[(a.position_in_loop + 1) % len(before)], after[b.position_in_loop - 1]
        u, v = top.patch_chains[left], top.patch_chains[right]
        seam = seams.get(v.chain_id)
        if (left not in lines or right not in lines or u.chain_id != v.chain_id
                or u.orientation_sign == v.orientation_sign or seam is None
                or {left, right} != {seam.first_patch_chain_id, seam.second_patch_chain_id}):
            return ()
        rails.append(v)
    return tuple(rails)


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


def _support_anchor(a, b, x, y, cosine):
    """Nearest point of the two support planes' intersection to the rail midpoint."""
    if x == y:
        return x
    centre = tuple((p + q) / 2 for p, q in zip(x, y))
    det = 1 - cosine * cosine
    if det <= DEFAULT_FLOAT_EPSILON:
        return centre
    u, v = dot(a, subtract(x, centre)), dot(b, subtract(y, centre))
    return tuple(p + ((u - cosine*v)*m + (v - cosine*u)*n) / det for p, m, n in zip(centre, a, b))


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

    # Canonicalise only the spatial tie break in units of the belt extent.
    box = tuple(zip(*(starts + ends)))
    span = max(max(c) - min(c) for c in box)
    minima = tuple(map(min, box))
    def spatial_key(point):
        return tuple(round((x - lo) / span, 9) for x, lo in zip(point, minima))

    points = {u.chain_id: tuple((x+y)/2 for x, y in zip(a, b)) for u, a, b in zip(rails, starts, ends)}
    intrinsic = context.filter_snapshot and context.filter_snapshot.options.intrinsic
    def witness(chain):
        return tuple(sorted(geo.chain_facts[chain].source_vertex_run))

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
        cosine = dot(a, b)
        position = _support_anchor(a, b, points[pair[0]], points[pair[-1]], cosine)
        if intrinsic:
            support = tuple(sorted(len(context.topology_snapshot.patches[p].loop_ids) for p in (patch, other)))
            tie_key = min(map(witness, choices))
        else:
            support, tie_key = (), spatial_key(position)
        rank = min(preference.values()), cosine, support, tie_key
        candidates.append((rank, patch, other, pair, preference, position))
    if not candidates:
        return None
    # Tie relative to the minimum at each priority. Rounding into buckets
    # makes the same symmetric support lose a tie at a bucket boundary.
    def tied(value, best):
        # Both scores are cosines. A fixed difference in cosine would
        # erase an inclination of nearly a degree at a vertical rail.
        return structural_match(acos(max(-1., min(1., best))) - acos(max(-1., min(1., value))), 0.)

    for i in range(2):
        best = min(c[0][i] for c in candidates)
        candidates = [c for c in candidates if tied(c[0][i], best)]
    support = min(c[0][2] for c in candidates)
    peers = [c for c in candidates if c[0][2] == support]
    key = min(c[0][3] for c in peers)
    winners = [c for c in peers if c[0][3] == key]
    if len(winners) != 1:
        raise ValueError("CYCLE_CUT_AMBIGUOUS_SUPPORT")
    (score, cosine, *_), a, b, pair, preference, position = winners[0]
    weakest = [k for k, value in preference.items() if tied(value, score)]
    if len({points[k] for k in weakest}) != len(weakest):
        raise ValueError("CYCLE_CUT_AMBIGUOUS_RAIL")
    by_default = len(weakest) > 1 or len(peers) > 1
    cut = min(weakest, key=witness if intrinsic else points.get)
    return CycleOpening(frozenset((a, b)), frozenset(pair), cut, score, cosine, position,
                        by_default and not intrinsic, bool(by_default and intrinsic))


def cycle_proposals(context, structure):
    """Open each wall ring once, even when both its rims return.

    A ring is a line of the lattice that returns to itself (DD-56) as one line of one family (DD-43): a contact
    of the family leads over every hinge. How exactly the walls develop is not asked: a wall of faces that are
    not quite planar turns its border by more than the structural tolerance and is a wall of the ring all the same.
    The rings come in source order, not in the order the lattice names them.
    """
    top, lattice = context.topology_snapshot, context.relation_snapshot.line_lattice
    order = source_order(context.relation_snapshot.patch_chain_directional_evidence, top, context.source_snapshot)

    def place(ring):
        return sorted(order[run] for r in ring.relations for run in (r.first_run_id, r.second_run_id))

    lines = {u.id for loop in structure.loops for u, line in zip(loop.uses, loop.surface_lines) if line}
    seams = {a.chain_id: a for a in context.relation_snapshot.patch_adjacencies.values()}
    rules = {d.chain_id: d for d in context.filter_snapshot.directives} if context.filter_snapshot else {}
    bridges = {t.patch_id: {top.patch_chains[k].chain_id for k in t.patch_chain_ids}
               for t in structure.transitions if t.origin == "BEVEL"}
    bridges.update({t.strip.patch.id: {r.use.chain_id for r in t.rail_a + t.rail_b}
                    for t in structure.bevel_transitions if t.supported})
    contacts = {frozenset((a.id, b.id)): (a.patch_chain_id, b.patch_chain_id) for a, b, _ in lattice.contacts}
    seen = set()
    for ring in sorted(lattice.rings, key=place):
        pairs = [frozenset((r.first_run_id, r.second_run_id)) for r in ring.relations]
        rails = _ring(top, dict(contacts[p] for p in pairs if p in contacts), seams, lines)
        keys = frozenset(u.chain_id for u in rails)
        if not rails or keys in seen:
            continue
        seen.add(keys)
        opening = _support_opening(context, rails, bridges, rules, seams)
        if opening is None:
            continue
        a = seams[opening.cut]
        rule = INCLINED_RULE if opening.alignment < 1 else RING_RULE
        if rule == RING_RULE and context.filter_snapshot and context.filter_snapshot.options.intrinsic:
            rule = "closed wall ring: support turn and neighbourhood"
        split = SeamDirective(a.chain_id, a.first_patch_id, a.second_patch_id, SeamDirectiveKind.SPLIT, rule)
        scope = proposal_scope(top, "CYCLE_CUT", (u.patch_id for u in rails), keys)
        yield SeamProposal(scope, (split,), opening)
