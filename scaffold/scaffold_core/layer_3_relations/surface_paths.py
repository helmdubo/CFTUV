"""
Layer: 3 - Relations

Rules:
- Read oriented uses, local boundary witnesses, the family crossings and the stored line lattice (G0 DD-56).
- A link between two lines is the lattice relation of its two end runs at their node: a carrying STRAIGHT
  continues and a carrying RIGHT is orthogonal when the lattice closes it exactly on the chords of the two
  runs (LatticeClosure, by tau; its error only marks it); anything else turns. No tolerance of this
  module decides a link.
- No link asks a direction family whether a line goes on. A crossing only witnesses the short straight end of a
  mixed border and marks, for the belts, the links their own family leads over.
- A perpendicular side can be a rib of another path and have its own path.
- Keep cycles and surface lines without a common plane. Choose no cut or UV axis.
"""

from collections import Counter, defaultdict
from dataclasses import dataclass, replace

from scaffold_core.ids import ChainId
from scaffold_core.layer_1_topology.model import PatchChain
from scaffold_core.layer_3_relations.chain_refinement import BoundaryLines
from scaffold_core.layer_3_relations.line_lattice import LatticeRelation, LatticeRelationKind
from scaffold_core.layer_3_relations.model import (
    CrossingRecord, PatchChainEndpointRole, PatchChainSpan, RunCornerKind,
)
from scaffold_core.layer_3_relations.scaffold_rails import span_terminal
from scaffold_core.layer_3_relations.chain_plane import ChainPlane, measure_chain_plane
from scaffold_core.layer_3_relations.loop_sides import LoopSides


@dataclass(frozen=True)
class SurfaceLink:
    before: PatchChain
    after: PatchChain
    hinge: ChainId | None
    relation: LatticeRelation | None  # the lattice relation of the two end runs at their node, as stored
    crossing: CrossingRecord | None
    plane: ChainPlane
    status: str
    before_span: PatchChainSpan | None = None
    after_span: PatchChainSpan | None = None

    @property
    def angle(self) -> float | None:
        """The development of the pair at its node."""
        return None if self.relation is None else self.relation.angle

    @property
    def uncertain(self) -> bool:
        """Rule C mark: the class of the pair or its closure lies within its error of the tolerance. No decision
        reads it."""
        pair = self.relation
        return pair is not None and (pair.uncertain or pair.closure is not None and pair.closure.uncertain)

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


def _lattice_pairs(relations):
    """The stored lattice relations by node and pair of runs (a run is open: its two ends are two nodes), and the
    node of each run end."""
    mesh = relations.line_lattice
    if mesh is None:
        raise ValueError("SURFACE_PATHS_REQUIRE_LINE_LATTICE")
    pairs = {(node, frozenset((r.first_run_id, r.second_run_id))): r
             for node, found in mesh.node_relations.items() for r in found}
    node_of = {(run, role): junction.anchor_scaffold_node_id or junction.id
               for junction in relations.run_endpoint_junctions
               for run, role in junction.incident_run_endpoint_occurrences}
    return pairs, node_of


def _relation(pairs, node_of, arriving, leaving, hinge):
    """The lattice relation of the end of the arriving run and the start of the leaving run at their node: inside
    a patch its CORNER, across a hinge the development through that hinge."""
    node = node_of.get((arriving, PatchChainEndpointRole.END))
    if node is None or node != node_of.get((leaving, PatchChainEndpointRole.START)):
        return None
    relation = pairs.get((node, frozenset((arriving, leaving))))
    found = relation is not None and (
        relation.kind is LatticeRelationKind.CORNER if hinge is None else relation.hinge_chain_id == hinge)
    return relation if found else None


def _status(relation):
    """The status of a link between two lines from the lattice relation of its end runs: without one
    UNRESOLVED. A carrying pair whose closure is exact CONTINUES when it is STRAIGHT and is
    ORTHOGONAL when it is RIGHT; one without a closure (a face without a normal beside a run) is UNRESOLVED;
    anything else is a TURN."""
    if relation is None:
        return "UNRESOLVED"
    if not relation.carries:
        return "TURN"
    if relation.closure is None:
        return "UNRESOLVED"
    if not relation.closure.exact:
        return "TURN"
    return "CONTINUES" if relation.angle_kind is RunCornerKind.STRAIGHT else "ORTHOGONAL"


def _lattice_links(context, loops, linear, border):
    top = context.topology_snapshot
    relations = context.relation_snapshot
    spans = relations.patch_chain_spans
    pairs, node_of = _lattice_pairs(relations)
    crossings, contacts = defaultdict(list), defaultdict(list)
    for a, b, c in relations.line_lattice.contacts:
        crossings[a.patch_chain_id, b.patch_chain_id, a.end_source_vertex_id, c.shared_chain_id].append(c)
        if c.shared_chain_id:
            contacts[a.patch_chain_id, -1].append(c)
            contacts[b.patch_chain_id, 0].append(c)
    eligible = {u.id for loop in loops for u, status in zip(loop.uses, loop.side_status)
                if status == "NOT_ONE_SURFACE_LINE"}
    following, twins = {}, {}
    for loop in loops:
        if loop.status == "UNRESOLVED":
            continue
        for i, use in enumerate(loop.uses):
            following[loop.uses[i - 1].id] = use
    for adj in relations.patch_adjacencies.values():
        a, b = top.patch_chains[adj.first_patch_chain_id], top.patch_chains[adj.second_patch_chain_id]
        if a.orientation_sign != b.orientation_sign and a.id in following and b.id in following:
            twins[a.id], twins[b.id] = b, a

    def measure(a, b, hinge=None):
        vertex = top.vertices[a.end_vertex_id]
        evidence = [record for v in vertex.source_vertex_ids for record in crossings.get((a.id, b.id, v, hinge), ())]
        crossing = evidence[0] if len(evidence) == 1 else None
        parts = []
        for use, end in ((a, -1), (b, 0)):
            # An orthogonal contact on this patch can share the same
            # terminal witness as the continuation through its hinge.
            supporting = contacts.get((use.id, end), ())
            witness = crossing or (supporting[0] if len(supporting) == 1 and not evidence else None)
            item = border.terminal(use, end, witness) if use.id in eligible else None
            parts.append(item[0] if item else None)
        plane = measure_chain_plane(context, (a, b), parts)
        arriving = parts[0].directional_evidence_ids[-1] if parts[0] else span_terminal(spans, a.id, -1)
        leaving = parts[1].directional_evidence_ids[0] if parts[1] else span_terminal(spans, b.id, 0)
        relation = _relation(pairs, node_of, arriving, leaving, hinge)
        if plane.status == "UNRESOLVED":
            status = "UNRESOLVED"
        elif (a.id not in linear and not parts[0]) or (b.id not in linear and not parts[1]):
            status = "NOT_TWO_LINES"
        elif a.chain_id == b.chain_id:
            status = "SAME_CHAIN"
        else:
            status = _status(relation)
        return SurfaceLink(a, b, hinge, relation, crossing, plane, status, *parts)

    for uid, side in following.items():
        incoming = top.patch_chains[uid]
        yield measure(incoming, side)
        # At the same end of the hinge, arrive on the first patch and leave
        # on the second. Only the two incident sectors enter the angle.
        twin = twins.get(side.id)
        if twin is not None:
            yield measure(incoming, following[twin.id], side.chain_id)


def _unambiguous(links):
    candidates = [link for link in links if link.status == "CONTINUES"]
    outgoing = Counter(link.before.id for link in candidates)
    incoming = Counter(link.after.id for link in candidates)
    return tuple(replace(link, status="AMBIGUOUS")
                 if link.status == "CONTINUES" and (outgoing[link.before.id] > 1 or incoming[link.after.id] > 1)
                 else link for link in links)


def surface_paths(context, loops: tuple[LoopSides, ...]):
    """Maximal one-to-one walks over the stored lattice. Where two links continue one line, neither does."""
    linear = {u.id: u for loop in loops for u, line in zip(loop.uses, loop.surface_lines) if line}
    border = BoundaryLines(context.relation_snapshot)
    links = _unambiguous(tuple(_lattice_links(context, loops, linear, border)))
    following, ribs = {}, defaultdict(dict)
    # The graph is over intervals. Two ends of a mixed border must never
    # connect just because their parent occurrence is the same.
    lines = {(u.id, ()): (u, None) for u in linear.values()}

    def key(use, span):
        return use.id, span.key if span else ()

    for link in links:
        a, b = link.before, link.after
        x, y = key(a, link.before_span), key(b, link.after_span)
        if link.status == "CONTINUES":
            following[x] = y
            lines[x], lines[y] = (a, link.before_span), (b, link.after_span)
        elif link.status == "ORTHOGONAL" and link.hinge is None:
            ribs[x][y] = b, link.after_span
            ribs[y][x] = a, link.before_span

    spines, seen = [], set()
    followed = set(following.values())
    # Source order only rotates the presentation of a closed path. It cannot open it.
    for start in (*(k for k in lines if k not in followed), *lines):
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
