"""
Layer: 3 - Relations

Rules:
- Partition a cut view of the lines by relative direction, independently of placement.
- Only the supplied occurrences take part. A contradiction propagates no direction.
- Groups are local to this view. They carry neither a sign nor a coordinate.
"""

from __future__ import annotations

from collections import defaultdict
from heapq import heappop, heappush
from itertools import chain
from math import cos, fsum, isclose

from scaffold_core.layer_2_geometry.measures import EPSILON, cross, dot, length, max_station_error, normalize
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE, structural_match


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
            neighbours = [edges.get(line, ())]
            for peers, _ in parallels.get(line, ()):
                if peers not in visited:
                    visited.add(peers)
                    neighbours.append(peers)
            for other, _ in chain.from_iterable(neighbours):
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

    def link(a, b, different):
        first, second = line_of[a], line_of[b]
        if first != second:
            edges[first].add((second, different))
            edges[second].add((first, different))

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
        link(a, b, 1)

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
        votes = defaultdict(set)
        while pending and isclose(pending[0][0], priority):
            _, line, group = heappop(pending)
            if line not in groups:
                votes[line].add(group)
        agreed = {line: next(iter(v)) for line, v in votes.items() if len(v) == 1}
        # Equal-strength proposals see every peer, even when no direction
        # has yet reached the longest member of their parallel set.
        witnesses = defaultdict(set)
        for line, group in agreed.items():
            for peers, loop in parallels.get(line, ()):
                witnesses[peers, group].add(loop)
        for line in sorted(votes):
            group = agreed.get(line)
            if group is not None and any(other in agreed and agreed[other] != (group ^ parity)
                                         for other, parity in edges[line]):
                group = None
            if group is not None:
                for peers, loop in parallels.get(line, ()):
                    opposite = witnesses.get((peers, group ^ 1))
                    if opposite and (loop is None or opposite != {loop}):
                        group = None
                        break
            groups[line] = group
        for line in votes:
            if groups[line] is not None:
                for other, parity in edges[line]:
                    if other not in groups:
                        heappush(pending, (-lengths.get(other, 0.), other, groups[line] ^ parity))
                for other in _parallel_targets(parallels.get(line, ()), groups[line], sent):
                    if other not in groups:
                        heappush(pending, (-lengths.get(other, 0.), other, groups[line]))
    return groups
