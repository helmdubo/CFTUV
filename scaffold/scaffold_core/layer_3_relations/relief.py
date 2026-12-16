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
from scaffold_core.layer_2_geometry.measures import cross, dot, length, normalize, scale, subtract
from scaffold_core.layer_3_relations.direction_families import GEODESIC_STRAIGHT_TOLERANCE
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, PatchChainSpan
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index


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


def _parallel(a, b):
    return length(cross(a, b)) <= sin(GEODESIC_STRAIGHT_TOLERANCE)


def _returns(segments, axis):
    # In the transverse plane successive excursions must actually reverse.
    # Two complete recesses require at least three changes of sense.
    last = None
    turns = 0
    sign = dot(segments[0].vector, axis)
    for edge in segments:
        if dot(edge.vector, axis) * sign <= 0:
            return False
        if _parallel(normalize(edge.vector), axis):
            continue
        step = cross(axis, edge.vector)
        if last and dot(last, step) < 0:
            turns += 1
        last = step
    return turns >= 3


def _direction(segments):
    d = normalize(tuple(map(fsum, zip(*(s.vector for s in segments)))))
    return d if max(d, key=abs) >= 0 else scale(d, -1.)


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


def relief_families(topology, geometry, relations):
    """A shared run of grooves supported by independent straight surface traces."""
    facts = geometry.chain_facts
    saws = returning_relief_chains(geometry)
    if not saws:
        return
    pairs = build_chain_patch_chain_incidence_index(topology)
    at, clean = defaultdict(set), defaultdict(list)
    for k in saws:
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
            if _returns(steps, axis):
                piece = SurfaceSupport(use.patch_id, uid, use.chain_id, indices)
                clean[use.patch_id].append((axis, piece))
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
                         if _parallel(facts[j].chord_direction, facts[k].chord_direction)}
                left.difference_update(peers)
                group.update(peers)
                stack.extend(peers)
        uses = tuple(u for k in sorted(group) for u in pairs[k])
        supports = [(d, piece) for p in {u.patch_id for u in uses} for d, piece in clean[p]
                    if all(_parallel(d, facts[k].chord_direction) for k in group)]
        if len(group) < 2 or len({s.chain_id for _, s in supports}) < 2:
            continue
        # Choose an observed axis rather than tilting it towards a mitred end.
        # Median by angular distance, independent of sampling along each trace.
        dirs = sorted({(p.chain_id, p.segment_indices): d for d, p in supports}.values())
        axis = min(set(dirs), key=lambda d: (fsum(length(cross(d, e)) for e in dirs), d))
        if all(_parallel(facts[k].chord_direction, axis) for k in group):
            intervals = tuple(piece for k in sorted(group)
                              for piece in _shared_intervals(topology.chains[k], pairs[k], relations.patch_chain_spans))
            ordered = tuple(sorted((s for _, s in supports), key=lambda s: (s.patch_chain_id, s.segment_indices)))
            yield ReliefFamily(axis, uses, ordered, intervals)
