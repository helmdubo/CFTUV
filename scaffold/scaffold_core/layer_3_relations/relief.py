"""
Layer: 3 - Relations

Rules:
- Group repeated returns only on adjacent, twin-bounded profiles.
- Preserve the individual surface pieces, runs and sides of each chain.
- Return measured support, never a UV direction or a pin.
"""

from collections import defaultdict
from dataclasses import dataclass
from math import fsum, sin

from scaffold_core.layer_2_geometry.facts import ChainShapeHint
from scaffold_core.layer_2_geometry.measures import cross, dot, length, normalize, scale, subtract
from scaffold_core.layer_3_relations.direction_families import GEODESIC_STRAIGHT_TOLERANCE
from scaffold_core.layer_3_relations.model import PatchChainShapeKind
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index


@dataclass(frozen=True)
class SurfaceSupport:
    patch_id: str
    patch_chain_id: str
    chain_id: str
    segment_indices: tuple[int, ...]


@dataclass(frozen=True)
class ReliefFamily:
    direction: tuple[float, float, float]
    sides: tuple
    supports: tuple[SurfaceSupport, ...]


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


def relief_families(topology, geometry, relations):
    """A shared run of grooves supported by independent straight surface traces."""
    facts = geometry.chain_facts
    saws = {k for k, c in facts.items() if c.shape_hint is ChainShapeHint.SAWTOOTH_STRAIGHT
            and c.chord_direction and _returns(c.segments, c.chord_direction)}
    if not saws:
        return
    pairs = build_chain_patch_chain_incidence_index(topology)
    at, clean = defaultdict(set), defaultdict(list)
    for k in saws:
        uses = pairs[k]
        if len(uses) == 2 and uses[0].patch_id != uses[1].patch_id:
            for u in uses:
                at[u.patch_id].add(k)
    # The run evidence retains its surface grouping even when a single
    # straight trace has been refined into many short directional runs.
    traces = defaultdict(set)
    for e in relations.patch_chain_directional_evidence:
        if (e.patch_id in at and e.parent_chain_id not in saws and e.shape_relation_id
                and e.shape_kind is PatchChainShapeKind.SURFACE_LINE):
            traces[e.patch_id, e.patch_chain_id, e.parent_chain_id, e.shape_relation_id].update(e.segment_indices)
    for (p, use, chain, _), indices in traces.items():
        if len(indices) < 4 or max(indices) - min(indices) + 1 != len(indices):
            continue
        piece = SurfaceSupport(p, use, chain, tuple(sorted(indices)))
        steps = tuple(facts[chain].segments[i] for i in piece.segment_indices)
        axis = _direction(steps)
        if _returns(steps, axis):
            clean[p].append((axis, piece))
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
            yield ReliefFamily(axis, uses, tuple(sorted((s for _, s in supports),
                                                        key=lambda s: (s.patch_chain_id, s.segment_indices))))
