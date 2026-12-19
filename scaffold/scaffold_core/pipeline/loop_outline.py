"""
Layer: pipeline

Rules:
- Walk the measured outline of one whole loop. Compare outlines only in the projection used for their winding.
"""

from math import isfinite

from scaffold_core.layer_2_geometry.measures import EPSILON, cross, dot, length, polyline_chord_area_vector, subtract
from scaffold_core.layer_3_relations.chain_plane import chain_geometry_problem, start_offset


def loop_points(context, loop):
    """Walk every edge in the loop, including the interiors of curved uses."""
    facts, top = context.geometry_facts, context.topology_snapshot
    points = []
    last = None
    for i, uid in enumerate(loop.patch_chain_ids):
        use = top.patch_chains.get(uid)
        if (not use or use.loop_id != loop.id or use.patch_id != loop.patch_id
                or use.position_in_loop != i or use.orientation_sign not in (-1, 1)):
            return ()
        chain = facts.chain_facts.get(use.chain_id)
        if chain_geometry_problem(top.chains.get(use.chain_id), chain, use):
            return ()
        start = len(points)
        if use.orientation_sign == 1:
            points.extend(s.start_position for s in chain.segments)
            end = chain.segments[-1].end_position
        else:
            points.extend(s.end_position for s in reversed(chain.segments))
            end = chain.segments[0].start_position
        if len(loop.patch_chain_ids) == 1:
            offset = start_offset(top, use, chain.source_vertex_run[::use.orientation_sign], len(points))
            if offset and points[0] == end:
                return tuple(points[offset:] + points[:offset])
        if last is not None and points[start] != last:
            return ()
        last = end
    return tuple(points) if points and points[0] == last else ()


def projected_winding(context, loop):
    """G1's kind may depend on IDs. The projected sign alone cannot prove a hole."""
    patch = context.geometry_facts.patch_facts.get(loop.patch_id)
    if patch is None:
        return "UNRESOLVED"
    area = polyline_chord_area_vector(loop_points(context, loop))
    if area is None:
        return "UNRESOLVED"
    signed = dot(area, patch.normal)
    if not isfinite(signed) or abs(signed) <= EPSILON * length(area):
        return "UNRESOLVED"
    return "POSITIVE" if signed > 0 else "NEGATIVE"


def projection_contains(normal, rim, hole):
    """Require simple disjoint polygons, including after any contour reduction."""
    if len(rim) < 3 or len(hole) < 3:
        return False
    origin = rim[0]
    y = cross(normal, subtract(rim[1], origin))
    x = cross(y, normal)

    def edges(points):
        polygon = [(dot(x, subtract(p, origin)), dot(y, subtract(p, origin))) for p in points]
        return list(zip(polygon, polygon[1:] + polygon[:1]))

    def turn(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    outside, inside = edges(rim), edges(hole)
    all_edges = outside + inside
    if len({a for a, b in all_edges}) != len(all_edges):
        return False
    # Sweep along the axis with less overlap. Keep touching boxes: contact
    # between two contours makes the enclosure ambiguous.
    def coverage(i):
        extent = max(a[i] for a, b in all_edges) - min(a[i] for a, b in all_edges)
        return sum(abs(b[i] - a[i]) for a, b in all_edges) / extent if extent else float("inf")

    axis = min((0, 1), key=coverage)
    j = 1 - axis
    ordered = sorted((min(a[axis], b[axis]), max(a[axis], b[axis]), a, b) for a, b in all_edges)
    for i, (_, stop, a, b) in enumerate(ordered):
        low, high = sorted((a[j], b[j]))
        for k in range(i + 1, len(ordered)):
            start, _, c, d = ordered[k]
            if start > stop:
                break
            if b == c or d == a or min(c[j], d[j]) > high or max(c[j], d[j]) < low:
                continue
            if turn(a, b, c) * turn(a, b, d) <= 0 and turn(c, d, a) * turn(c, d, b) <= 0:
                return False
    # Without crossings, one point locates the entire inner boundary.
    p = inside[0][0]
    return sum((a[1] > p[1]) != (b[1] > p[1]) and (turn(a, b, p) > 0) == (b[1] > a[1])
               for a, b in outside) % 2 == 1
