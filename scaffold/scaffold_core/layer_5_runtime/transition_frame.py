"""
Layer: 5 - Runtime

Rules:
- Develop only a proposed transition, using its ordered profile lines, or
  one face folded along a line.
- Reproduce all face distances, including diagonals, with consistent winding.
- Perforated patches must close around every opening. Assembly checks overlap.
- Freeze the transforms and local coordinates actually tested by assembly.
"""

from collections import deque
from dataclasses import dataclass
from itertools import combinations
from math import dist, fsum, isfinite

from scaffold_core.layer_2_geometry.measures import (
    EPSILON, add, cross, dot, length, normalize, scale, subtract,
)
from scaffold_core.layer_4_features.model import WindowProfile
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


def _metric_matches(vertices, positions, points, closure=0.):
    """Every distance is kept within the assembly budget of the smallest local span."""
    span = float('inf')
    for a, b in combinations(vertices, 2):
        expected = dist(positions[a], positions[b])
        error = abs(expected - dist(points[a], points[b]))
        if not isfinite(error) or expected <= EPSILON:
            return False
        span = min(span, expected)
        closure = max(closure, error)
    return closure <= RESIDUAL_TOLERANCE_PER_SPAN * span


def _ladder_points(source, topology, transition):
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
    return points


def _unfold_face(cycle, a, b, positions, points):
    """Put a convex face to the left of its own directed edge a -> b.

    The other face walks the edge in reverse. A second route to a vertex
    must reproduce its existing station; never move it to fit the new face.
    """
    axis = normalize(subtract(positions[b], positions[a]))
    along = normalize(subtract(points[b], points[a]))
    across = (-along[1], along[0], 0.)
    closure = 0.
    for vertex in cycle:
        delta = subtract(positions[vertex], positions[a])
        step = add(scale(along, dot(axis, delta)), scale(across, length(cross(axis, delta))))
        trial = add(points[a], step)
        closure = max(closure, dist(points.setdefault(vertex, trial), trial))
    # Keeping every corner on the same side of each edge excludes bow ties.
    for start, end in zip(cycle, cycle[1:] + cycle[:1]):
        direction = normalize(subtract(points[end], points[start]))
        if any(cross(direction, subtract(points[v], points[start]))[2] <= EPSILON
               for v in cycle if v not in (start, end)):
            return False
    return _metric_matches(cycle, positions, points, closure)


def _window_points(source, topology, transition):
    """Develop the whole patch from a profile edge, including the sides of every opening."""
    reading = transition.reading
    patch = topology.patches.get(transition.patch_id)
    loops = (transition.instance_id,) + reading.hole_loop_ids
    if (not patch or not reading.hole_loop_ids or len(set(loops)) != len(loops)
            or set(loops) != set(patch.loop_ids)):
        return None
    a, b = reading.rail_a_patch_chain_ids, reading.rail_b_patch_chain_ids
    ends = reading.end_a_patch_chain_ids + reading.end_b_patch_chain_ids
    outer = a[:1] + b[:1] + ends
    if (transition.patch_chain_ids != a + b or len(ends) != 2 or len(set(outer)) != 4
            or set(outer) != set(topology.loops[transition.instance_id].patch_chain_ids)):
        return None
    owner, edge_ids = {}, {}
    for face in patch.source_face_ids:
        ref = source.faces.get(face)
        if ref is None or len(ref.vertex_ids) != len(ref.edge_ids):
            return None
        cycle = ref.vertex_ids
        if len(cycle) < 3 or len(set(cycle)) != len(cycle) or any(v not in source.vertices for v in cycle):
            return None
        for edge, key in zip(zip(cycle, cycle[1:] + cycle[:1]), ref.edge_ids):
            if edge in owner or edge_ids.get(edge[::-1], key) != key:
                return None
            owner[edge] = face
            edge_ids[edge] = key
    positions = {v: source.vertices[v].position for v, _ in owner}
    # A slit walks an interior edge twice. It must never be crossed by
    # the shared-edge traversal, even if the supplied reading is stale.
    rim = [e for k in loops for u in topology.loops[k].patch_chain_ids
           for e in topology.chains[topology.patch_chains[u].chain_id].source_edge_ids]
    boundary = {key for edge, key in edge_ids.items() if edge[::-1] not in owner}
    if len(rim) != len(boundary) or set(rim) != boundary:
        return None
    edges = []
    for row, sides in ((reading.end_a_vertex_ids, reading.end_a_patch_chain_ids),
                       (reading.end_b_vertex_ids, reading.end_b_patch_chain_ids)):
        run = list(zip(row, row[1:]))
        if not run or any((edge in owner) == (edge[::-1] in owner) for edge in run):
            return None
        expected = {e for k in sides for e in topology.chains[topology.patch_chains[k].chain_id].source_edge_ids}
        if expected != {edge_ids.get(edge, edge_ids.get(edge[::-1])) for edge in run}:
            return None
        edges.extend(run)
    # A profile only sets the local frame. Unequal lengths and sloping ends
    # stay as measured, without inventing a matching row across a hole.
    a, b = max(edges, key=lambda edge: dist(positions[edge[0]], positions[edge[1]]))
    points = {a: (0., 0., 0.), b: (dist(positions[a], positions[b]), 0., 0.)}
    pending = deque([(a, b) if (a, b) in owner else (b, a)])
    seen = set()
    while pending:
        a, b = pending.popleft()
        face = owner[a, b]
        if face in seen:
            continue
        seen.add(face)
        cycle = source.faces[face].vertex_ids
        if not _unfold_face(cycle, a, b, positions, points):
            return None
        for start, end in zip(cycle, cycle[1:] + cycle[:1]):
            if (end, start) in owner and owner[end, start] not in seen:
                pending.append((end, start))
    if len(seen) != len(patch.source_face_ids) or any(points[b][0] <= points[a][0] + EPSILON for a, b in edges):
        return None
    return points


def develop_fold(cycles, positions, neighbours):
    """One face folded along a line: its two sides unfold about the diagonal that is the fold.

    The fold must be the only one. A warped quad bends along either diagonal, so it names no line and has no frame.
    Every side can carry the frame on to its neighbour: both measure the same edges.
    """
    cycle, *others = cycles
    if others or len(set(cycle)) != len(cycle):
        return None
    found = []
    for i, j in combinations(range(len(cycle)), 2):
        a, b = cycle[i], cycle[j]
        sides = cycle[i:j + 1], cycle[j:] + cycle[:i + 1]
        points = {a: (0., 0., 0.), b: (dist(positions[a], positions[b]), 0., 0.)}
        if (min(map(len, sides)) > 2 and _unfold_face(sides[0], b, a, positions, points)
                and _unfold_face(sides[1], a, b, positions, points)):
            found.append(points)
    return Development(found[0], neighbours) if len(found) == 1 else None


def develop_transition(source, topology, transition):
    """Verify a single proposal and preserve only its named support pairs."""
    reading = transition.reading
    develop = _window_points if isinstance(reading, WindowProfile) else _ladder_points
    points = develop(source, topology, transition)
    if points is None:
        return None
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
