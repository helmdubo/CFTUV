"""
Layer: 3 - Relations

Rules:
- Group repeated returns only on adjacent, twin-bounded profiles.
- Preserve the individual surface pieces, runs and sides of each chain.
- Return measured support, never a UV direction or a pin.
"""

from collections import defaultdict
from dataclasses import dataclass
from itertools import groupby
from math import fsum, sin

from scaffold_core.layer_2_geometry.facts import ChainShapeHint
from scaffold_core.layer_2_geometry.measures import EPSILON, cross, dot, length, normalize, scale
from scaffold_core.layer_3_relations.direction_families import GEODESIC_STRAIGHT_TOLERANCE
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, PatchChainSpan
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.layer_3_relations.relief_panels import PanelLevels, panel_levels


@dataclass(frozen=True)
class SurfaceSupport:
    patch_id: str
    patch_chain_id: str
    chain_id: str
    segment_indices: tuple[int, ...]


@dataclass(frozen=True)
class SharedInterval:
    """A physical interval and the two local spans covering it, each in its own walk."""
    chain_id: str
    segment_indices: tuple[int, ...]
    sides: tuple[tuple[str, PatchChainSpan], ...]


@dataclass(frozen=True)
class ReliefFamily:
    direction: tuple[float, float, float]
    sides: tuple
    supports: tuple[SurfaceSupport, ...]
    intervals: tuple[SharedInterval, ...]
    levels: PanelLevels
    crossings: tuple = ()


def _parallel(a, b):
    return length(cross(a, b)) <= sin(GEODESIC_STRAIGHT_TOLERANCE)


def _returns(segments, axis, *, panel=False):
    return _reversals(tuple(s.vector for s in segments), axis, panel)


def _reversals(vectors, axis, panel=False):
    # In the transverse plane successive excursions must actually reverse.
    # Two complete recesses require at least three changes of sense.
    last = None
    turns = 0
    sign = dot(vectors[0], axis)
    if panel and (not sign or not all(_parallel(normalize(v), axis) for v in (vectors[0], vectors[-1]))):
        return False
    for v in vectors:
        advance = dot(v, axis)
        if advance * sign <= 0 and not (panel and abs(advance) <= length(v) * sin(GEODESIC_STRAIGHT_TOLERANCE)):
            return False
        if _parallel(normalize(v), axis):
            continue
        step = cross(axis, v)
        if last and dot(last, step) < 0:
            turns += 1
        last = step
    return turns >= (1 if panel else 3)


def _direction(segments):
    d = normalize(tuple(map(fsum, zip(*(s.vector for s in segments)))))
    return d if max(d, key=abs) >= 0 else scale(d, -1.)


def _axis(directions):
    """Use the observed angular median, averaging tied unoriented axes."""
    scores = {d: fsum(length(cross(d, e)) for e in directions) for d in directions}
    limit = min(scores.values()) + EPSILON
    tied = [d for d in scores if scores[d] <= limit]
    if len(tied) == 1:
        return tied[0]
    parallel = [d if dot(d, tied[0]) > 0 else scale(d, -1.) for d in tied]
    return normalize(tuple(map(fsum, zip(*parallel))))


def returning_relief_chains(geometry):
    """3D profiles with repeated returns, independent of each side's surface reading."""
    return {k for k, c in geometry.chain_facts.items() if c.shape_hint is ChainShapeHint.SAWTOOTH_STRAIGHT
            and c.chord_direction and _returns(c.segments, c.chord_direction)}


def _shared_intervals(chain, uses, spans):
    # In physical Chain order, a change of either owner starts a new interval.
    # Opposite walks can have different breaks even on the same source edges.
    owners = [{i: (u.id, s) for s in spans[u.id] for i in s.segment_indices} for u in uses]
    for sides, indices in groupby(range(len(chain.source_edge_ids)), lambda i: tuple(b[i] for b in owners)):
        yield SharedInterval(chain.id, tuple(indices), sides)


def relief_crossings(topology, geometry, relations, pairs=None):
    """A transverse break has a unique continuing profile on BOTH ends."""
    if pairs is None:
        pairs = build_chain_patch_chain_incidence_index(topology)
    fans = defaultdict(list)
    for corner in relations.loop_corners:
        fans[corner.vertex_id].append(corner)
    matches = defaultdict(list)
    facts = geometry.chain_facts
    for fan in fans.values():
        if len(fan) != 3 or len({c.patch_id for c in fan}) != 3:
            continue
        sides = [(topology.patch_chains[c.previous_patch_chain_id],
                  topology.patch_chains[c.next_patch_chain_id]) for c in fan]
        chains = {u.chain_id for a, b in sides for u in (a, b)}
        if len(chains) != 3 or any(len(pairs[k]) != 2 for k in chains):
            continue
        for a, b in sides:
            if a.chain_id == b.chain_id:
                continue
            bridge, = chains - {a.chain_id, b.chain_id}
            if not any(facts[u.chain_id].shape_hint is ChainShapeHint.SAWTOOTH_STRAIGHT for u in (a, b)):
                continue
            walk = tuple(scale(e.vector, u.orientation_sign) for u in (a, b)
                         for e in facts[u.chain_id].segments[::u.orientation_sign])
            axis = normalize(tuple(map(fsum, zip(*walk))))
            if not _reversals(walk, axis) or any(abs(dot(axis, e.direction)) > sin(GEODESIC_STRAIGHT_TOLERANCE)
                                                 for e in facts[bridge].segments):
                continue
            matches[bridge].append((a.chain_id, b.chain_id))
    for bridge, ends in matches.items():
        if len(ends) != 2 or len({k for pair in ends for k in pair}) != 4:
            continue
        n, m = (geometry.patch_facts[u.patch_id].normal for u in pairs[bridge])
        if dot(n, m) > 0 and _parallel(n, m):
            yield bridge, tuple(ends)


def _profile_directions(facts, crossings):
    """A verified transverse seam subdivides the walk, never its direction."""
    paths = {}
    for _, ends in crossings:
        for a, b in ends:
            group = paths.get(a, {a}) | paths.get(b, {b})
            for k in group:
                paths[k] = group
    directions = {k: f.chord_direction for k, f in facts.items()}
    for group in {frozenset(g) for g in paths.values()}:
        # Internal stations cancel. Only two terminal stations define an axis.
        endpoints = {}
        for k in group:
            edges = facts[k].segments
            for v, xyz in ((edges[0].start_source_vertex_id, edges[0].start_position),
                           (edges[-1].end_source_vertex_id, edges[-1].end_position)):
                if v in endpoints:
                    del endpoints[v]
                else:
                    endpoints[v] = xyz
        if len(endpoints) == 2:
            a, b = (endpoints[v] for v in sorted(endpoints))
            d = normalize(tuple(x - y for x, y in zip(a, b)))
            if any(d):
                directions.update(dict.fromkeys(group, d))
    return directions


def relief_families(topology, geometry, relations, source):
    """A shared run of grooves supported by independent straight surface traces."""
    facts = geometry.chain_facts
    saws = returning_relief_chains(geometry)
    pairs = build_chain_patch_chain_incidence_index(topology)
    candidates = {k for k, uses in pairs.items() if len(uses) == 2 and facts[k].chord_direction
                  and len(facts[k].segments) >= 4
                  and _returns(facts[k].segments, facts[k].chord_direction, panel=True)}
    # A short piece of a saw may no longer contain three reversals by
    # itself. Require a full returning walk on each end of the crossing.
    crossings = tuple(relief_crossings(topology, geometry, relations, pairs))
    for _, ends in crossings:
        saws.update(*ends)
    if len(saws | candidates) < 2:
        return
    at, clean = defaultdict(set), defaultdict(list)
    for k in saws | candidates:
        uses = pairs[k]
        if len(uses) == 2 and uses[0].patch_id != uses[1].patch_id:
            for u in uses:
                at[u.patch_id].add(k)
    for uid, spans in relations.patch_chain_spans.items():
        use = topology.patch_chains[uid]
        if use.patch_id not in at:
            continue
        for span in spans:
            if not span.one_sided or span.kind is not PatchChainShapeKind.SURFACE_LINE or len(span.segment_indices) < 4:
                continue
            # The measured vectors point along the physical Chain, including
            # intervals that wrap past segment zero on a closed boundary.
            indices = span.segment_indices[::use.orientation_sign]
            steps = tuple(facts[use.chain_id].segments[i] for i in indices)
            axis = _direction(steps)
            if _returns(steps, axis) or _returns(steps, axis, panel=True):
                piece = SurfaceSupport(use.patch_id, uid, use.chain_id, indices)
                clean[use.patch_id].append((axis, piece))
    directions = _profile_directions(facts, crossings)
    left = set().union(*at.values())
    for seed in sorted(left):
        if seed not in left:
            continue
        left.remove(seed)
        stack, group = [seed], {seed}
        while stack:
            k = stack.pop()
            for use in pairs[k]:
                peers = {j for j in at[use.patch_id] & left
                         if _parallel(directions[j], directions[k])}
                left.difference_update(peers)
                group.update(peers)
                stack.extend(peers)
        uses = tuple(u for k in sorted(group) for u in pairs[k])
        supports = [(d, piece) for p in {u.patch_id for u in uses} for d, piece in clean[p]
                    if all(_parallel(d, directions[k]) for k in group)]
        if len(group) < 2:
            continue
        # Choose an observed axis rather than tilting it towards a mitred end.
        # Median by angular distance, independent of sampling along each trace.
        dirs = tuple({(p.chain_id, p.segment_indices): d for d, p in supports}.values())
        if not dirs:
            dirs = tuple(_direction(facts[k].segments) for k in group)
        axis = _axis(dirs)
        if all(_parallel(directions[k], axis) for k in group):
            intervals = tuple(piece for k in sorted(group)
                              for piece in _shared_intervals(topology.chains[k], pairs[k], relations.patch_chain_spans))
            ordered = tuple(sorted((s for _, s in supports), key=lambda s: (s.patch_chain_id, s.segment_indices)))
            levels = panel_levels(source, topology, geometry, axis, uses, ordered)
            if levels.order or (group <= saws and len({s.chain_id for s in ordered}) >= 2):
                through = tuple((k, ends) for k, ends in crossings
                                if all(group.issuperset(pair) for pair in ends))
                yield ReliefFamily(axis, uses, ordered, intervals, levels, through)
