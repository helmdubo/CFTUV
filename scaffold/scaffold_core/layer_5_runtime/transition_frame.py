"""
Layer: 5 - Runtime

Rules:
- Develop only a proposed transition, using its ordered profile lines.
- A rectangular grid must reproduce every face, including both diagonals,
  with consistent winding and disjoint interiors. Never fit a bent rail.
- Freeze the transforms and local coordinates actually tested by assembly.
"""

from dataclasses import dataclass
from itertools import combinations
from math import dist, fsum, isfinite

from scaffold_core.layer_2_geometry.measures import EPSILON, float32_radius
from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE_PER_SPAN


@dataclass(frozen=True)
class TransportFrame:
    normal: tuple
    transforms: tuple[tuple[str, tuple, tuple], ...]
    developments: tuple[tuple[str, tuple], ...]
    station_bounds: tuple[tuple[str, float], ...]


@dataclass(frozen=True)
class Development:
    points: dict
    supports: dict


def _stations(lines, positions):
    """Distance along matching chords, invariant under reversing the ladder."""
    stations = [0.]
    for start, end in zip(lines, lines[1:]):
        step = fsum(dist(positions[a], positions[b]) for a, b in zip(start, end)) / len(start)
        if not isfinite(step) or step <= EPSILON:
            return None
        stations.append(stations[-1] + step)
    return stations


def _metric_matches(vertices, positions, points):
    """Absolute storage uncertainty is capped by the smallest local span."""
    radius = max(float32_radius(positions[v]) for v in vertices)
    distances = [(dist(positions[a], positions[b]), dist(points[a], points[b]))
                 for a, b in combinations(vertices, 2)]
    span = min(d for d, _ in distances)
    budget = min(RESIDUAL_TOLERANCE_PER_SPAN * span,
                 4 * radius + EPSILON * max(d for d, _ in distances))
    return span > EPSILON and all(abs(d - target) <= budget for d, target in distances)


def develop_transition(source, topology, transition):
    """Check the proposed stations against all source quads before any join."""
    reading = transition.reading
    rows = reading.profile_vertex_ids
    if (reading.is_closed or reading.shared_patch_chain_ids or len(rows) < 2 or reading.faces_per_column < 2
            or len(rows) != len(reading.columns) + 1
            or any(len(row) != reading.faces_per_column + 1 for row in rows)
            or any(v not in source.vertices for row in rows for v in row)):
        return None
    positions = {v: source.vertices[v].position for row in rows for v in row}
    if len(positions) != len(rows) * len(rows[0]):
        return None
    x, y = _stations(tuple(zip(*rows)), positions), _stations(rows, positions)
    if x is None or y is None:
        return None
    points = {v: (x[i], y[j], 0.) for j, row in enumerate(rows) for i, v in enumerate(row)}
    winding = None
    remaining = set(topology.patches[transition.patch_id].source_face_ids)
    for column, a, b in zip(reading.columns, rows, rows[1:]):
        if len(column) != reading.faces_per_column:
            return None
        for i, face in enumerate(column):
            if face not in remaining:
                return None
            remaining.remove(face)
            cycle = source.faces[face].vertex_ids
            expected = (a[i], a[i + 1], b[i + 1], b[i])
            if len(cycle) != 4 or set(cycle) != set(expected):
                return None
            index = cycle.index(a[i])
            step = 1 if cycle[(index + 1) % 4] == a[i + 1] else -1
            if (winding not in (None, step) or any(cycle[(index + k * step) % 4] != v
                                                   for k, v in enumerate(expected))
                    or not _metric_matches(cycle, positions, points)):
                return None
            winding = step
    if remaining or winding is None:
        return None
    if winding < 0:
        points = {v: (u, -w, z) for v, (u, w, z) in points.items()}
    supports = {}
    for sides, hosts in ((reading.rail_a_patch_chain_ids, transition.rail_a_supports),
                         (reading.rail_b_patch_chain_ids, transition.rail_b_supports)):
        if not sides or len(sides) != len(hosts):
            return None
        for side, host in zip(sides, hosts):
            use = topology.patch_chains.get(side)
            if use is None or use.patch_id != transition.patch_id or use.chain_id in supports:
                return None
            supports[use.chain_id] = host
    return Development(points, supports)
