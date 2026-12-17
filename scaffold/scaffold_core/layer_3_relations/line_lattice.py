"""
Layer: 3 - Relations

Rules:
- Partition a cut view of the lines by relative direction, independently of placement.
- Only the supplied occurrences take part. A contradiction propagates no direction.
- Groups are local to this view. They carry neither a sign nor a coordinate.
- The lattice of one patch (G0 DD-56) reads only the relation snapshot, the Layer 2
  facts and a drift per span from its caller: no plan, solver mode, feature or filter.
  It is computed on demand and stored nowhere.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
from heapq import heappop, heappush
from math import cos, fsum, isclose

from scaffold_core.ids import PatchId
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot
from scaffold_core.layer_2_geometry.measures import EPSILON, cross, dot, length, max_station_error, normalize
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RelationSnapshot, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE, structural_match
from scaffold_core.layer_3_relations.scaffold_rails import PatchChainLines, cut_scaffold_rail


@dataclass(frozen=True)
class LatticeLine:
    """A line of one patch: its runs joined by STRAIGHT continuations of the patch (DD-49).

    The ConnectedDirectionFamily of its runs is a display identity across
    hinges (DD-43, DD-45); it carries no group to another patch.
    """

    id: str
    direction_family_id: str
    run_ids: tuple[str, ...]
    group: int | None
    support: int | None


@dataclass(frozen=True)
class LatticeSupport:
    """One connected right-corner component of a patch. Its seed line is group 0."""

    seed_line_id: str
    line_ids: tuple[str, ...]


@dataclass(frozen=True)
class PatchLattice:
    """The lattice of one patch (G0 DD-56), lines in the source order of their runs.

    A line without a group either lies in no right-corner component (support
    None) or is a conflict its component could not decide (support set).
    """

    patch_id: PatchId
    drift: float
    lines: tuple[LatticeLine, ...]
    supports: tuple[LatticeSupport, ...]
    ungrouped_line_ids: tuple[str, ...]

    @property
    def group_by_run(self) -> dict[str, int | None]:
        return {run: line.group for line in self.lines for run in line.run_ids}


def patch_lattice(
    relations: RelationSnapshot,
    geometry: GeometryFactSnapshot,
    patch_id: PatchId,
    *,
    drift_per_span: float | None,
    lines: PatchChainLines | None = None,
) -> PatchLattice:
    """The lines of one patch, their two groups and one support per right-corner component.

    No Chain is joined: a line is a piece of a family's rail inside the
    patch. The drift is drift_per_span times the patch's longest run; a
    measured chord within it may veto a RIGHT corner, as in partition_lines.
    Without a drift per span no chord vetoes a corner. Each component is
    partitioned from its own strongest line, the heaviest first; a component
    that reaches only one group holds no right corner and gives no group.
    """
    lines = PatchChainLines(relations) if lines is None else lines
    runs = tuple(e for e in lines.runs.values() if e.patch_id == patch_id)
    corners = tuple(c for c in lines.corners if c.patch_id == patch_id)
    bridged = tuple(c for c in lines.bridged if c.patch_id == patch_id)
    line_of, family_of, members = {}, {}, defaultdict(list)
    for section in lines.sections(runs, ()):
        for piece in cut_scaffold_rail(*section):
            ids = piece.ordered_member_directional_evidence_ids
            line = f"{piece.direction_family_id}@{min(ids)}"
            family_of[line] = piece.direction_family_id
            members[line].extend(ids)
            line_of.update(dict.fromkeys(ids, line))
    order = tuple(dict.fromkeys(line_of[e.id] for e in runs if e.id in line_of))
    total = {line: fsum(lines.runs[run].length for run in members[line]) for line in order}
    drift = 0. if drift_per_span is None else drift_per_span * max((e.length for e in runs), default=0.)
    errors = {} if drift_per_span is None else chord_errors(runs, geometry)
    chords = {run for run, error in errors.items() if error <= drift}
    flat = boundary_normals(runs, geometry)
    group_of, support_of, supports = {}, {}, []
    left = dict.fromkeys(order)
    while left:
        open_lines = {run: line for run, line in line_of.items() if line in left}
        groups = partition_lines(
            tuple(e for e in runs if e.id in open_lines), open_lines, {line: total[line] for line in left},
            corners, bridged, chords=chords, drift=drift, alignment_by_run=lines.alignment_by_run, flat=flat,
            patch_facts=geometry.patch_facts,
        )
        for line in groups:
            del left[line]
        # The seed is decided first. Only a component with both groups holds a right corner.
        if {0, 1} <= set(groups.values()):
            seed = next(iter(groups))
            support_of.update(dict.fromkeys(groups, len(supports)))
            group_of.update(groups)
            supports.append(LatticeSupport(seed, tuple(line for line in order if line in groups)))
    result = tuple(
        LatticeLine(line, family_of[line], tuple(members[line]), group_of.get(line), support_of.get(line))
        for line in order
    )
    return PatchLattice(patch_id, drift, result, tuple(supports),
                        tuple(line.id for line in result if line.group is None))


def boundary_normals(runs, geometry):
    """Keep patch normals where every boundary step preserves its length in projection."""
    normals = {patch: normalize(geometry.patch_facts[patch].normal) for patch in {e.patch_id for e in runs}}
    limit = STRUCTURAL_TOLERANCE * (2 - STRUCTURAL_TOLERANCE)
    seen = set()
    for e in runs:
        key = e.patch_id, e.parent_chain_id
        if key in seen or e.patch_id not in normals:
            continue
        seen.add(key)
        normal = normals[e.patch_id]
        segments = geometry.chain_facts[e.parent_chain_id].segments
        if (not segments or dot(normal, normal) < EPSILON
                or any(dot(s.vector, normal)**2 > limit * s.length**2 for s in segments)):
            del normals[e.patch_id]
    return normals


def chord_errors(runs, geometry):
    """A physical chord may contradict a right turn only on a measured straight span."""
    errors = {}
    for e in runs:
        if e.shape_kind is not PatchChainShapeKind.SURFACE_LINE:
            continue
        segments = geometry.chain_facts[e.parent_chain_id].segments
        errors[e.id] = 0. if len(e.segment_indices) == 1 else max_station_error(segments, e.segment_indices)
    return errors


def surface_support(runs, line_of, lengths, stitched, fixed_uses):
    """Only a measured side or the very same sewn span can justify stations.

    A single tangent can carry a corner. A run of tangents on the same
    curve cannot inherit a straight layout from that corner, nor from
    another side that happens to continue the same island line.
    """
    fixed = [e for e in runs if e.shape_kind is PatchChainShapeKind.SURFACE_LINE or e.patch_chain_id in fixed_uses]
    supports = {line_of[e.id] for e in fixed if e.id in line_of}
    sewn = set(stitched)
    spans = {(e.parent_chain_id, frozenset(e.segment_indices)) for e in fixed if e.parent_chain_id in sewn}
    edges, starts, ends = defaultdict(set), {}, {}
    for e in runs:
        piece = e.patch_chain_id, e.shape_relation_id
        edges[line_of.get(e.id)].update(e.source_edge_ids)
        starts.setdefault(piece, e.start_source_vertex_id)
        ends[piece] = e.end_source_vertex_id
    free = set()
    for e in runs:
        if e.shape_kind is PatchChainShapeKind.SURFACE_LINE or e.patch_chain_id in fixed_uses:
            continue
        if (e.parent_chain_id, frozenset(e.segment_indices)) in spans:
            continue
        piece = e.patch_chain_id, e.shape_relation_id
        if starts[piece] == ends[piece] or len(edges[line_of.get(e.id)]) > 1:
            free.add(e.id)
    # A tangent continuation beyond a panel must not inflate its seed
    # length. Keep the original sewn lengths on unaffected lines.
    seeds = {line: value for line, value in lengths.items() if line in supports}
    mixed = supports.intersection(line_of.get(run) for run in free)
    if mixed:
        measured = {line: {} for line in mixed}
        for e in fixed:
            line = line_of.get(e.id)
            if line in mixed:
                measured[line][e.parent_chain_id, frozenset(e.segment_indices)] = e.length
        seeds.update((line, fsum(parts.values())) for line, parts in measured.items())
    return seeds, frozenset(free)


def _support_seed(lengths, edges, parallels):
    """Rank each connected component once, counting only supported lengths."""
    seen = set()
    visited = set()
    choices = []
    for start in lengths:
        if start in seen:
            continue
        pending = [start]
        seen.add(start)
        members = []
        while pending:
            line = pending.pop()
            if line in lengths:
                members.append(line)
            neighbours = list(edges.get(line, ()))
            for peers, _ in parallels.get(line, ()):
                if peers not in visited:
                    visited.add(peers)
                    neighbours.extend(other for other, _ in peers)
            for other in neighbours:
                if other not in seen:
                    seen.add(other)
                    pending.append(other)
        choices.append((fsum(lengths[line] for line in members), members))
    weight = max(total for total, _ in choices)
    candidates = [line for total, lines in choices if isclose(total, weight) for line in lines]
    longest = max(lengths[line] for line in candidates)
    return min(line for line in candidates if isclose(lengths[line], longest))


def _parallel_sets(group, directions, drift):
    """A coarse alignment can contain multiple directions. Measure each
    against its longest members, never by chaining near-parallel pairs.
    Tied supports must agree on the entire set of tied witnesses.
    """
    pending = sorted(group, key=lambda e: -e.length)
    while len(pending) > 1:
        strongest = {directions[e.id] for e in pending if isclose(e.length, pending[0].length)}
        votes = defaultdict(list)
        for e in pending:
            d = directions[e.id]
            support = frozenset(k for k in strongest if length(cross(k, d)) * e.length <= drift)
            votes[support].append(e)
        pending = votes.pop(frozenset(), [])
        for support, members in votes.items():
            if len(members) > 1 and support.issubset(directions[e.id] for e in members):
                yield members


def _parallel_targets(memberships, group, sent):
    """Send each direction once. On a fold the source loop waits for another loop to confirm it."""
    for peers, loop in memberships:
        key = peers, group
        if key not in sent:
            sent[key] = loop
            yield from (line for line, witness in peers if loop is None or witness != loop)
        elif sent[key] is not None and sent[key] != loop:
            remaining = sent[key]
            sent[key] = None
            yield from (line for line, witness in peers if witness == remaining)


def partition_lines(runs, line_of, lengths, corners, bridged=(), *, anchor=None, chords=(), drift=0.,
                    alignment_by_run=None, flat=(), patch_facts=None):
    """Return the two groups relative to the strongest support, or None on conflict.

    RIGHT is a candidate. Two measured chords can disprove it even within
    recognition tolerance. Curved surfaces need their intrinsic turns.
    On a flat outline parallel members of the same alignment can tie
    otherwise disconnected stretches. Across a fold, compare only distinct
    loops along a common tangent to all faces of the patch. This direction
    is invariant under transport about each hinge.
    """
    if not lengths:
        return {}
    members = {e.id: e for e in runs if e.id in line_of}
    edges = defaultdict(set)

    pairs = [(c.first_directional_evidence_id, c.second_directional_evidence_id, c)
             for c in corners if c.kind is RunCornerKind.RIGHT]
    pairs.extend((c.arriving_directional_evidence_id, c.leaving_directional_evidence_id, c) for c in bridged)
    directions = {key: normalize(e.direction) for key, e in members.items() if key in chords}
    for a, b, corner in pairs:
        if a not in members or b not in members:
            continue
        if a in directions and b in directions:
            deviation = (dot(directions[a], directions[b]) if members[a].patch_id in flat
                         else cos(corner.interior_angle_sum))
            if abs(deviation) * min(members[a].length, members[b].length) > drift:
                continue
        first, second = line_of[a], line_of[b]
        if first != second:
            edges[first].add(second)
            edges[second].add(first)

    parallels = defaultdict(list)
    if alignment_by_run:
        by_alignment = defaultdict(list)
        for key in directions:
            if key in alignment_by_run:
                by_alignment[members[key].patch_id, alignment_by_run[key]].append(members[key])
        for (patch, _), group in by_alignment.items():
            if patch not in flat:
                if len({e.loop_id for e in group}) < 2:
                    continue
                # A long oblique return can share a coarse alignment with
                # true generators. Rank only directions supported by the surface.
                normals = patch_facts[patch].face_normals
                group = [e for e in group if normals and all(
                    structural_match(abs(dot(directions[e.id], n)), error)
                    for n, error in normals)]
            for parallel in _parallel_sets(group, directions, drift):
                peers = frozenset((line_of[e.id], None if patch in flat else e.loop_id) for e in parallel)
                if patch not in flat and len({loop for _, loop in peers}) < 2:
                    continue
                for line, loop in peers:
                    parallels[line].append((peers, loop))

    seed = anchor if anchor is not None else _support_seed(lengths, edges, parallels)
    # Decide a line only after its stronger neighbours. Equal candidates
    # that contradict each other cannot be distinguished by their IDs.
    groups = {}
    sent = {}
    pending = [(-lengths.get(seed, 0.), seed, 0)]
    while pending:
        priority = pending[0][0]
        votes = {}
        while pending and isclose(pending[0][0], priority):
            _, line, group = heappop(pending)
            votes[line] = group if votes.get(line, group) == group else None
        if len(votes) == 1:
            groups.update(votes)
        else:
            # Check simultaneous proposals against the same unchanged votes.
            witnesses = defaultdict(set)
            for line, group in votes.items():
                if group is not None:
                    for peers, loop in parallels.get(line, ()):
                        witnesses[peers, group].add(loop)
            for line in sorted(votes):
                group = votes[line]
                if group is None or any(votes.get(other) == group for other in edges.get(line, ())):
                    groups[line] = None
                    continue
                for peers, loop in parallels.get(line, ()):
                    opposite = witnesses.get((peers, group ^ 1))
                    if opposite and (loop is None or opposite != {loop}):
                        group = None
                        break
                groups[line] = group
        for line in votes:
            group = groups[line]
            if group is None:
                continue
            for proposal, targets in ((group ^ 1, edges.get(line, ())),
                                      (group, _parallel_targets(parallels.get(line, ()), group, sent))):
                for other in targets:
                    if other not in groups:
                        heappush(pending, (-lengths.get(other, 0.), other, proposal))
    return groups
