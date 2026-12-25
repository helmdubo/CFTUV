"""
Layer: 5 - Runtime

Rules:
- Develop only a proposed transition, using its ordered profile lines, or
  one face folded along a line.
- Reproduce all face distances, including diagonals, with consistent winding.
- A strip with rails parallel in space keeps them parallel: its unfolding is
  only the proof. A profile longer at one end bends the strip, it never turns
  the wall behind it.
- Perforated patches must close around every opening. Assembly checks overlap.
- Freeze the transforms and local coordinates actually tested by assembly.
"""

from dataclasses import dataclass
from itertools import accumulate
from math import dist, fsum, isfinite

from scaffold_core.layer_2_geometry.measures import (
    EPSILON, add, cross, dot, keeps_lengths, normalize, scale, single_fold, subtract, unfold_faces,
)
from scaffold_core.layer_4_features.model import WindowProfile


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
                    or not keeps_lengths(cycle, positions, points)):
                return None
            winding = step
    if remaining or winding is None:
        return None
    if winding < 0:
        points = {v: (u, -w, z) for v, (u, w, z) in points.items()}
    return points


def _strip_points(source, topology, transition):
    """The strip face by face, or with parallel rails: along by the projection on them, across by the share of a
    vertex in its row, every row laid over the mean length of the rows."""
    points = unfold_faces(source, topology.patches[transition.patch_id].source_face_ids)
    if points is None or transition.layout == "FACE_BY_FACE":
        return points
    rows = transition.reading.profile_vertex_ids
    origin, last = rows[0][0], rows[-1][0]
    positions = {v: source.vertices[v].position for row in rows for v in row}
    offsets = [[subtract(positions[v], positions[origin]) for v in row] for row in rows]
    axis = normalize(add(offsets[-1][0], subtract(offsets[-1][-1], offsets[0][-1])))
    along = [[dot(axis, offset) for offset in row] for row in offsets]
    across = [tuple(accumulate((dist(cross(axis, a), cross(axis, b)) for a, b in zip(row, row[1:])), initial=0.))
              for row in offsets]
    # The rows run from rail A to rail B: to the right of the way along the rails, or to the left.
    width = fsum(row[-1] for row in across) / len(rows)
    if cross(subtract(points[last], points[origin]), subtract(points[rows[0][-1]], points[origin]))[2] > 0.:
        width = -width
    return {v: (width * x / xs[-1], y, 0.) for row, xs, ys in zip(rows, across, along) for v, x, y in zip(row, xs, ys)}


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
    points = unfold_faces(source, patch.source_face_ids, edges)
    if points is None or any(points[b][0] <= points[a][0] + EPSILON for a, b in edges):
        return None
    return points


def develop_fold(cycles, positions, neighbours):
    """One face folded along a line: its two sides unfold about the diagonal that is the fold.

    Layer 2 finds the fold, the only one (single_fold): without it the face has no frame.
    Every side can carry the frame on to its neighbour: both measure the same edges.
    """
    cycle, *others = cycles
    fold = None if others else single_fold(cycle, positions)
    return fold and Development(fold[1], neighbours)


def develop_transition(source, topology, transition):
    """Verify a single proposal and preserve only its named support pairs."""
    reading = transition.reading
    develop = (_window_points if isinstance(reading, WindowProfile)
               else _ladder_points if transition.layout == "LADDER" else _strip_points)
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
