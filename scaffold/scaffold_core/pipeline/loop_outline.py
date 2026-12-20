"""
Layer: pipeline

Rules:
- Walk the measured outline of one whole loop. Compare outlines only in the projection used for their winding.
"""

from math import isfinite

from scaffold_core.layer_2_geometry.measures import EPSILON, dot, length, polyline_chord_area_vector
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
