"""
Layer: pipeline

Rules:
- Read oriented uses and local boundary witnesses, G2 corner angles and existing G3 corners and crossings.
- Keep precision and measured turns separate from the paths supported by G3.
- A crossing from a family is necessary but cannot overrule an actual bend.
- A perpendicular side can be a rib of another path and have its own path.
- Keep cycles and surface lines without a common plane. Choose no cut or UV axis.
"""

from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from itertools import accumulate
from math import pi

from scaffold_core.ids import ChainId
from scaffold_core.layer_1_topology.model import PatchChain
from scaffold_core.layer_3_relations.chain_refinement import BoundaryLines
from scaffold_core.layer_3_relations.model import CrossingRecord, PatchChainEndpointRole, PatchChainSpan, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import roundoff_match
from scaffold_core.layer_3_relations.run_corners import RIGHT_CORNER_ANGLES, run_corner_kind
from scaffold_core.pipeline.chain_plane import ChainPlane, measure_chain_plane
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.loop_sides import LoopSides, line_precision


@dataclass(frozen=True)
class SurfaceLink:
    before: PatchChain
    after: PatchChain
    hinge: ChainId | None
    angle: float | None
    crossing: CrossingRecord | None
    plane: ChainPlane
    status: str
    angle_error_radians: float
    semantic_status: str
    before_span: PatchChainSpan | None = None
    after_span: PatchChainSpan | None = None

    @property
    def local(self):
        return self.before_span is not None or self.after_span is not None


@dataclass(frozen=True)
class SurfaceSpine:
    uses: tuple[PatchChain, ...]
    ribs: tuple[PatchChain, ...]
    plane: ChainPlane
    status: str
    deviations: tuple[PatchChain, ...] = ()
    member_spans: tuple[PatchChainSpan | None, ...] = ()
    rib_spans: tuple[PatchChainSpan | None, ...] = ()

    def portions(self, ribs=False):
        uses, spans = (self.ribs, self.rib_spans) if ribs else (self.uses, self.member_spans)
        return zip(uses, spans or (None,) * len(uses), strict=True)

    @property
    def straighten_candidate(self) -> bool:
        """An open common-plane path. A cut or a solver constraint is a later decision."""
        return (self.status in ("SINGLE", "OPEN") and self.plane.status in ("PLANAR", "COLLINEAR")
                and (bool(self.member_spans) or self.uses[0].start_vertex_id != self.uses[-1].end_vertex_id))


def _corners(relations, runs, junctions):
    """Match END to START on the same occurrence, even on a two-use loop."""
    by_key = defaultdict(list)
    for corner in relations.run_corner_relations:
        ends = {corner.first_endpoint_role: runs.get(corner.first_directional_evidence_id),
                corner.second_endpoint_role: runs.get(corner.second_directional_evidence_id)}
        a, b = ends.get(PatchChainEndpointRole.END), ends.get(PatchChainEndpointRole.START)
        junction = junctions.get(corner.run_endpoint_junction_id)
        if (a and b and junction and len(corner.vertex_ids) == 1
                and a.patch_id == b.patch_id == corner.patch_id and a.loop_id == b.loop_id
                and a.end_source_vertex_id == b.start_source_vertex_id == junction.source_vertex_id
                and corner.vertex_ids[0] in junction.topology_vertex_ids):
            by_key[a.patch_chain_id, b.patch_chain_id, corner.vertex_ids[0]].append(corner)
    return by_key


def _crossings(relations, runs, junctions):
    # Require the endpoints of these runs. The same patches can meet at
    # several nodes, and a shared-chain station is never a successive step.
    nodes = {n.id: n for n in relations.scaffold_nodes}
    by_key = defaultdict(list)
    for family in relations.connected_direction_families:
        for c in family.crossing_records:
            if c.kind not in ("SCAFFOLD_NODE", "IN_PATCH_GEODESIC"):
                continue
            a, b = runs.get(c.first_directional_evidence_id), runs.get(c.second_directional_evidence_id)
            if (not a or not b or a.parent_chain_id == b.parent_chain_id
                    or (a.patch_chain_id, b.patch_chain_id) != (c.first_patch_chain_id, c.second_patch_chain_id)
                    or (a.patch_id, b.patch_id) != (c.first_patch_id, c.second_patch_id)):
                continue
            if c.kind == "SCAFFOLD_NODE":
                node = nodes.get(c.scaffold_node_id)
                adj = relations.patch_adjacencies.get(c.patch_adjacency_id)
                if (not node or not adj or adj.chain_id != c.shared_chain_id
                        or {a.patch_id, b.patch_id} != {adj.first_patch_id, adj.second_patch_id}):
                    continue
                sources = node.source_vertex_ids
            else:
                junction = junctions.get(c.run_endpoint_junction_id)
                if not junction or c.shared_chain_id is not None or a.loop_id != b.loop_id:
                    continue
                sources = (junction.source_vertex_id,)
            for left, right in ((a, b), (b, a)):
                if left.end_source_vertex_id == right.start_source_vertex_id in sources:
                    key = left.patch_chain_id, right.patch_chain_id, left.end_source_vertex_id, c.shared_chain_id
                    by_key[key].append(c)
    return by_key


def _supports_turn(angle, error, kind, turns, before, after, hinge):
    """The target must lie within the incident directions actually sampled on the surface."""
    target = pi if kind is RunCornerKind.STRAIGHT else min(RIGHT_CORNER_ANGLES, key=lambda r: abs(angle - r))
    low, high = angle - error, angle + error
    # The two sectors through a hinge end at the same vertex. Walk away
    # from it on each side, respecting each patch's own signed fan turns.
    for use, incoming in zip((before, after, *hinge), (True, False, False, True)):
        samples = turns.get(use.id)
        if samples:
            if incoming == (use.orientation_sign == 1):
                samples = reversed(samples)
            offsets = tuple(accumulate((a for a, _ in samples), initial=0.))
            low += min(offsets)
            high += max(offsets)
    return low <= target <= high


def _links(context, loops, linear, border, runs):
    top = context.topology_snapshot
    relations = context.relation_snapshot
    junctions = {j.id: j for j in relations.run_endpoint_junctions}
    crossings = _crossings(relations, runs, junctions)
    corners = _corners(relations, runs, junctions)
    contacts = defaultdict(list)
    for (a, b, _, hinge), candidates in crossings.items():
        if hinge:
            contacts[a, -1].extend(candidates)
            contacts[b, 0].extend(candidates)
    noisy = {u.id for loop in loops for u, status in zip(loop.uses, loop.side_status)
             if status in ("SIDE_TURNS", "UNCERTAIN") and u.id in linear}
    turns = {p.patch_chain_id: p.measured_turns for p in relations.patch_chain_shape_relations
             if p.patch_chain_id in noisy and p.measured_turns}
    eligible = {u.id for loop in loops for u, status in zip(loop.uses, loop.side_status)
                if status == "NOT_ONE_SURFACE_LINE"}
    following, angles, twins = {}, {}, {}
    for loop in loops:
        if loop.status == "UNRESOLVED":
            continue
        for i, use in enumerate(loop.uses):
            following[loop.uses[i - 1].id] = use
            angles[use.id] = loop.angles[i], loop.angle_errors[i]
    for adj in context.relation_snapshot.patch_adjacencies.values():
        a, b = top.patch_chains[adj.first_patch_chain_id], top.patch_chains[adj.second_patch_chain_id]
        if a.orientation_sign != b.orientation_sign and a.id in following and b.id in following:
            twins[a.id], twins[b.id] = b, a

    def measure(a, b, angle, error, hinge_uses=()):
        hinge = hinge_uses[0].chain_id if hinge_uses else None
        vertex = top.vertices[a.end_vertex_id]
        evidence = [record for v in vertex.source_vertex_ids for record in crossings.get((a.id, b.id, v, hinge), ())]
        crossing = evidence[0] if len(evidence) == 1 else None
        parts, local_turns = [], {}
        for use, end in ((a, -1), (b, 0)):
            # An orthogonal contact on this patch can share the same
            # terminal witness as the continuation through its hinge.
            supporting = contacts.get((use.id, end), ())
            witness = crossing or (supporting[0] if len(supporting) == 1 and not evidence else None)
            item = border.terminal(use, end, witness) if use.id in eligible else None
            span = None
            if item:
                candidate, samples = item
                precision = line_precision(samples, sum(x for x, _ in samples))
                if precision == "SIDE_TURNS":
                    local_turns[use.id] = samples
                if precision != "UNCERTAIN":
                    span = candidate
            parts.append(span)
        plane = measure_chain_plane(context, (a, b), parts)
        continuation = "CONTINUES" if crossing else ("AMBIGUOUS" if evidence else "NO_CROSSING")
        if angle is None or plane.status == "UNRESOLVED":
            status = "UNRESOLVED"
        elif (a.id not in linear and not parts[0]) or (b.id not in linear and not parts[1]):
            status = "NOT_TWO_LINES"
        elif a.chain_id == b.chain_id:
            status = "SAME_CHAIN"
        elif (straight := roundoff_match(abs(angle - pi), error)):
            status = continuation
        elif (right := roundoff_match(min(abs(angle - r) for r in RIGHT_CORNER_ANGLES), error)):
            status = "ORTHOGONAL"
        elif straight is None or right is None:
            status = "UNCERTAIN"
        else:
            status = "TURN"

        noisy_side = a.id in noisy or b.id in noisy or bool(local_turns)
        samples = turns | local_turns if local_turns else turns
        noise = any(u.id in samples for u in (a, b, *hinge_uses))
        semantic = status
        if noise and status not in ("UNRESOLVED", "NOT_TWO_LINES", "SAME_CHAIN", "UNCERTAIN"):
            kind = run_corner_kind(angle)
            if kind is RunCornerKind.OTHER or (
                    status == "TURN" and not _supports_turn(angle, error, kind, samples, a, b, hinge_uses)):
                semantic = "TURN"
            elif hinge is not None:
                if any(u.id not in linear for u in hinge_uses):
                    semantic = "NOT_TWO_LINES" if noisy_side else status
                elif kind is RunCornerKind.STRAIGHT:
                    semantic = continuation
            else:
                records = corners.get((a.id, b.id, a.end_vertex_id), ())
                if not records:
                    semantic = "UNRESOLVED"
                elif len(records) != 1 or records[0].kind is not kind or records[0].interior_angle_sum != angle:
                    semantic = "AMBIGUOUS"
                else:
                    semantic = "ORTHOGONAL" if kind is RunCornerKind.RIGHT else continuation
        # Precision status describes whole uses. A local claim is only
        # valid over the two recorded intervals, even at an exact angle.
        if (noisy_side or any(parts)) and status != "UNRESOLVED":
            status = "NOT_TWO_LINES"
        return SurfaceLink(a, b, hinge, angle, crossing, plane, status, error, semantic, *parts)

    for uid, side in following.items():
        incoming = top.patch_chains[uid]
        yield measure(incoming, side, *angles[side.id])
        # At the same end of the hinge, arrive on the first patch and leave
        # on the second. Only the two incident sectors enter the angle.
        twin = twins.get(side.id)
        if twin is not None:
            leaving = following[twin.id]
            (first, e1), (second, e2) = angles[side.id], angles[leaving.id]
            combined = None if first is None or second is None else first + second
            yield measure(incoming, leaving, combined, e1 + e2, (side, twin))


def _unambiguous(links, field):
    candidates = [link for link in links if getattr(link, field) == "CONTINUES"]
    outgoing = Counter(link.before.id for link in candidates)
    incoming = Counter(link.after.id for link in candidates)
    return tuple(replace(link, **{field: "AMBIGUOUS"})
                 if getattr(link, field) == "CONTINUES" and (outgoing[link.before.id] > 1 or incoming[link.after.id] > 1)
                 else link for link in links)


def surface_paths(context: PipelineContext, loops: tuple[LoopSides, ...]):
    """Maximal one-to-one walks within the measured directional families."""
    linear = {u.id: u for loop in loops for u, line in zip(loop.uses, loop.surface_lines) if line}
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}
    border = BoundaryLines(context.relation_snapshot, runs)
    links = _unambiguous(tuple(_links(context, loops, linear, border, runs)), "status")
    links = _unambiguous(links, "semantic_status")
    following, ribs = {}, defaultdict(dict)
    # The graph is over intervals. Two ends of a mixed border must never
    # connect just because their parent occurrence is the same.
    lines = {(u.id, ()): (u, None) for u in linear.values()}

    def key(use, span):
        return use.id, span.key if span else ()

    for link in links:
        a, b = link.before, link.after
        x, y = key(a, link.before_span), key(b, link.after_span)
        if link.semantic_status == "CONTINUES":
            following[x] = y
            lines[x], lines[y] = (a, link.before_span), (b, link.after_span)
        elif link.semantic_status == "ORTHOGONAL" and link.hinge is None:
            ribs[x][y] = b, link.after_span
            ribs[y][x] = a, link.before_span

    spines, seen = [], set()
    heads = lines.keys() - set(following.values())
    # An ID only rotates the presentation of a closed path. It cannot open it.
    for start in (*sorted(heads), *sorted(lines)):
        if start in seen:
            continue
        ids = []
        cursor = start
        while cursor not in seen:
            seen.add(cursor)
            ids.append(cursor)
            cursor = following.get(cursor)
            if cursor is None:
                break
        path, parts = zip(*(lines[uid] for uid in ids))
        members = set(ids)
        sides = {k: side for uid in ids for k, side in ribs[uid].items() if k not in members}
        for use, span in zip(path, parts):
            if span:
                for rib in border.perpendicular(use, span):
                    if key(use, rib) not in members:
                        sides[key(use, rib)] = use, rib
        closed = cursor == start or (len(path) == 1 and path[0].start_vertex_id == path[0].end_vertex_id)
        status = "CLOSED" if closed else "SINGLE" if len(ids) == 1 else "OPEN"
        rib_uses = tuple(u for u, _ in sides.values())
        rib_parts = tuple(z for _, z in sides.values())
        spines.append(SurfaceSpine(path, rib_uses, measure_chain_plane(context, path, parts), status,
                                   member_spans=parts if any(parts) else (),
                                   rib_spans=rib_parts if any(rib_parts) else ()))
    return links, tuple(spines)


def whole_sections(context, spines):
    """A longer path can contain a complete paired row between two partial ends."""
    for spine in spines:
        if not spine.member_spans:
            yield spine
            continue
        # A local end can lead into the row, but can't replace an entire panel.
        whole = tuple(u for u, part in spine.portions() if part is None)
        if not whole or any(a.end_vertex_id != b.start_vertex_id for a, b in zip(whole, whole[1:])):
            continue
        loops = {u.loop_id for u in whole}
        ribs = tuple(u for u, part in spine.portions(True) if part is None and u.loop_id in loops)
        yield SurfaceSpine(whole, ribs, measure_chain_plane(context, whole),
                           "OPEN" if len(whole) > 1 else "SINGLE")


def opposite_spines(spines, loops):
    """Pair complete paths through opposite sides in every traversed loop.

    Both sides keep their own metric lengths. Closed walks can start at
    different corners, but must agree on every step after rotation.
    """
    opposite = {a.id: b.id for loop in loops for x, y in loop.opposites for a, b in ((x, y), (y, x))}
    stations = {u.id: (i, j) for i, spine in enumerate(spines) if not spine.member_spans
                for j, u in enumerate(spine.uses)}
    pairs = []
    for i, path in enumerate(spines):
        if path.member_spans:
            continue
        n = len(path.uses)
        j, start = stations.get(opposite.get(path.uses[0].id), (-1, -1))
        if j <= i or path.status != spines[j].status or len(spines[j].uses) != n:
            continue
        if path.status != "CLOSED" and start != n - 1:
            continue
        if all(opposite.get(u.id) == spines[j].uses[(start-k) % n].id for k, u in enumerate(path.uses)):
            pairs.append((path, spines[j]))
    return tuple(pairs)


@dataclass(frozen=True)
class SpineSection:
    first: PatchChain
    second: PatchChain
    start: PatchChain
    end: PatchChain


def spine_sections(pairs, loops):
    """Read complete opposite_spines in first-path order, independently of corner angles."""
    sides = defaultdict(list)
    for loop in loops:
        for x, y in loop.opposites:
            for a, b in ((x, y), (y, x)):
                sides[a.id].append((b, loop.uses))
    pairs = tuple(pairs)
    claims = Counter(u.id for pair in pairs for s in pair for u in s.uses)
    sections = []
    for first, second in pairs:
        if len(first.uses) <= 1 or len(first.uses) != len(second.uses):
            continue
        peers = {u.id for u in second.uses}
        rows = []
        for a in first.uses:
            if len(sides[a.id]) != 1:
                break
            (b, uses), = sides[a.id]
            if b.id not in peers or len(sides[b.id]) != 1 or claims[a.id] != 1 or claims[b.id] != 1:
                break
            i = a.position_in_loop
            rows.append(SpineSection(a, b, uses[i - 1], uses[(i + 1) % 4]))
        else:
            sections.extend(rows)
    return tuple(sections)


def paired_sections(graph):
    """Walk a complete row of distinct panels between two reciprocal spines."""
    sections = {s.first.id: s for s in graph.spine_sections}
    for first, second in graph.opposite_spines:
        if first.status not in ("OPEN", "CLOSED") or second.status != first.status:
            continue
        if not all(u.id in sections for u in first.uses):
            continue
        rows = tuple(sections[u.id] for u in first.uses)
        if len({r.first.patch_id for r in rows}) != len(rows):
            continue
        closed = first.status == "CLOSED"
        rails = [r.start.chain_id for r in rows]
        if not closed:
            rails.append(rows[-1].end.chain_id)
        if len(set(rails)) != len(rails):
            continue
        if all(a.end.chain_id == b.start.chain_id and a.end.orientation_sign == -b.start.orientation_sign
               for a, b in zip(rows, rows[1:] + (rows[:1] if closed else ()))):
            yield first, second, rows


def complete_belt_spines(context, loops, links, spines, pairs):
    """Extend a unique pair of strict runs around reciprocal exterior belts.

    A measured turn stays a turn. Only the scope of the two paths changes.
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
                and link.semantic_status in ("CONTINUES", "TURN")
                and link.crossing and link.crossing.kind == "SCAFFOLD_NODE"):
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
