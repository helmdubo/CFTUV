"""
Layer: pipeline

Rules:
- Choose a ruling's level before pinning any of its occurrences.
- Keep longitudinal measure on an established twin, even when a cross-link disagrees.
- A ledge is ordered by traversal, never by world height.
"""

from collections import defaultdict
from dataclasses import dataclass, replace
from math import fsum, sqrt
from statistics import median

from scaffold_core.layer_2_geometry.measures import dot
from scaffold_core.layer_3_relations.relief_panels import LevelSite
from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE_PER_SPAN


@dataclass(frozen=True)
class Level:
    sites: tuple[LevelSite, ...]
    value: float
    offsets: tuple[tuple[str, float], ...] = ()

    def height(self, vertex):
        return self.value + next((h for v, h in self.offsets if v == vertex), 0.)


def partial_levels(panel, source, plan, step_limit, protected):
    """Interrupted traces can share levels locally without identifying two whole walks."""
    fixed = dict(plan.stations)
    levels, declined = [], []
    tolerance = RESIDUAL_TOLERANCE_PER_SPAN * plan.samples[-1][1]
    # Reserve half the slack at either end of a step. Intersecting these
    # envelopes lets neighbouring levels move simultaneously, in any order.
    bounds = {v: (h - tolerance, h + tolerance) for v, h in fixed.items()}
    neighbours = defaultdict(set)
    for s in plan.spans:
        a, b = sorted((s.start, s.end), key=fixed.get)
        neighbours[s.use, a].add(b)
        neighbours[s.use, b].add(a)
        grow = max(0., step_limit * s.own - s.inherited) / 2
        shrink = max(0., s.inherited - s.own / step_limit) / 2
        for v, lo, hi in ((a, grow, shrink), (b, shrink, grow)):
            bounds[v] = max(bounds[v][0], fixed[v]-lo), min(bounds[v][1], fixed[v]+hi)
    for (_, v), peers in neighbours.items():
        if len(peers) != 2 and v not in plan.continued:
            bounds[v] = fixed[v], fixed[v]
    selected = fixed.copy()
    for group in panel.groups:
        if any(s.vertex in protected for s in group):
            declined.append(("SLIT_CONTACT", group))
            continue
        locked = {s.vertex for s in group if s.vertex in fixed}
        readings = [plan.height(source.vertices[v].position) for v in {s.vertex for s in group}]
        lo = max([max(readings)-tolerance] + [bounds[v][0] for v in locked])
        hi = min([min(readings)+tolerance] + [bounds[v][1] for v in locked])
        if lo > hi:
            declined.append(("INCOMPATIBLE_BOUNDS", group))
            continue
        target = median(fixed[v] for v in locked) if locked else median(readings)
        value = min(hi, max(lo, target))
        selected.update(dict.fromkeys(locked, value))
        levels.append(Level(group, value))
    spans = []
    for s in plan.spans:
        length = abs(selected[s.end] - selected[s.start])
        spans.append(replace(s, inherited=length, ratio=length/s.own))
    return replace(plan, levels=tuple(levels), declined=tuple(declined), spans=tuple(spans),
                   stations=tuple(sorted(selected.items())))


def ordered_levels(panel, traces, step_limit, span_drift, axis, source):
    """One physical advance per step. A mitre does not measure the diagonal of the groove."""
    order = panel.order
    index = {s.vertex: i for i, key in enumerate(order) for s in panel.groups[key]}
    votes = [dict() for _ in order[1:]]
    advances = []
    for rows in traces.values():
        for edge, sides, lengths in rows:
            a, b = index[edge.start_source_vertex_id], index[edge.end_source_vertex_id]
            if abs(a - b) != 1 or not edge.length:
                return ()
            advances.append(dot(edge.vector, axis) * (b - a) / edge.length)
            for (uid, _), length in zip(sides, lengths, strict=True):
                votes[min(a, b)][uid] = length
    # A strictly advancing walk proves the order independently of the
    # requested lengths. A shelf has no such proof for an excessive step.
    advancing = min(advances, default=0.) > RESIDUAL_TOLERANCE_PER_SPAN
    values = [0.]
    for step in votes:
        if not step or min(step.values()) <= 0:
            return ()
        lower = max(step.values()) / step_limit
        upper = min(step.values()) * step_limit
        if lower > upper:
            # The geometric midpoint minimises the largest multiplicative error.
            size = sqrt(lower * upper)
            if not advancing and size > upper * (1 + span_drift):
                return ()
        else:
            size = min(upper, max(lower, median(step.values())))
        values.append(values[-1] + size)
    for uid in votes[0]:
        if any(uid not in step for step in votes):
            return ()
        if not advancing and abs(values[-1] / fsum(step[uid] for step in votes) - 1.) > span_drift:
            return ()
    levels = tuple(Level(panel.groups[key], value) for key, value in zip(order, values, strict=True))
    # An inclined ruling has one profile advance plus its measured rise.
    # A single noisy point cannot establish a slope for a whole family.
    reads = [{s.vertex: dot(source.vertices[s.vertex].position, axis) for s in level.sites} for level in levels]
    if advancing and all(max(h.values()) - min(h.values()) > RESIDUAL_TOLERANCE_PER_SPAN * values[-1]
                         for h in reads):
        result = []
        for level, row in zip(levels, reads, strict=True):
            centre = fsum(row.values()) / len(row)
            result.append(replace(level, offsets=tuple((v, h - centre) for v, h in row.items())))
        levels = tuple(result)
    return levels
