"""
Layer: pipeline display

Rules:
- Projected containment is independent of G1 loop order and does not prove a through opening.
- A through opening is a closed belt of reveals with a bevel strip between every two of them. Over the strips laid
  along them its two rims face two whole inner contours of different patches. Observation only, no join policy.
"""

from collections import Counter
from dataclasses import dataclass

from scaffold_core.layer_1_topology.model import BoundaryLoopKind, Patch, PatchChain
from scaffold_core.layer_2_geometry.measures import cross, dot, subtract
from scaffold_core.layer_3_relations.belts import Belt, Panels
from scaffold_core.pipeline.loop_outline import loop_points, projected_winding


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


def _returning_slits(context, patch, edge_counts):
    """An entire use must walk two banks of one unbranched slit, from the same mouth."""
    top, geometry = context.topology_snapshot, context.geometry_facts
    visits, candidates = Counter(), {}
    faces = set(patch.source_face_ids)
    for lid in patch.loop_ids:
        for uid in top.loops[lid].patch_chain_ids:
            use = top.patch_chains[uid]
            chain = geometry.chain_facts.get(use.chain_id)
            if not chain or use.orientation_sign not in (-1, 1):
                return set()
            vertices = chain.source_vertex_run[::use.orientation_sign]
            visits.update(vertices[:-1])
            edges = top.chains[use.chain_id].source_edge_ids
            mid = len(edges) // 2
            if (not mid or len(edges) % 2 or edges != edges[::-1] or vertices != vertices[::-1]
                    or use.start_vertex_id == use.end_vertex_id or len(set(vertices[:mid + 1])) != mid + 1
                    or any(edge_counts[e] != 2 for e in edges)):
                continue
            side = geometry.patch_chain_facts.get(uid)
            banks = side.segment_side_face_ids if side else ()
            if (len(banks) == len(edges) and faces.issuperset(banks)
                    and all(a != b for a, b in zip(banks, reversed(banks)))):
                candidates[uid] = vertices[:mid + 1]
    return {uid for uid, path in candidates.items()
            if visits[path[-1]] == 1 and all(visits[v] == 2 for v in path[:-1])}


def contour_points(context, loop, slits):
    """Keep the complete validated walk for topology. Measure the area boundary only."""
    points = loop_points(context, loop)
    if not slits:
        return points
    top = context.topology_snapshot
    keep, start = [], 0
    for uid in loop.patch_chain_ids:
        end = start + len(top.chains[top.patch_chains[uid].chain_id].source_edge_ids)
        if uid not in slits:
            keep.extend(points[start:end])
        start = end
    return tuple(keep)


def enclosures(context):
    """Require a unique exterior and a disjoint, enclosed contour in its patch projection."""
    top = context.topology_snapshot
    if top is None or context.geometry_facts is None:
        raise ValueError("ENCLOSED_LOOPS_REQUIRES_TOPOLOGY_AND_GEOMETRY")
    openings, slits = {}, set()
    edge_counts = Counter(e for use in top.patch_chains.values() for e in top.chains[use.chain_id].source_edge_ids)
    for patch in top.patches.values():
        if len(patch.loop_ids) < 2:
            continue
        winding = {lid: projected_winding(context, top.loops[lid]) for lid in patch.loop_ids
                   if top.loops[lid].kind is not BoundaryLoopKind.DEGRADED}
        positive = [lid for lid, sign in winding.items() if sign == "POSITIVE"]
        if len(positive) != 1:
            continue
        outer, = positive
        candidates = _returning_slits(context, patch, edge_counts)
        normal = context.geometry_facts.patch_facts[patch.id].normal
        rim = loop_points(context, top.loops[outer])
        inner = tuple(lid for lid, sign in winding.items() if sign == "NEGATIVE"
                      and projection_contains(normal, rim, contour_points(context, top.loops[lid], candidates)))
        if inner:
            openings[outer] = inner
            slits.update(uid for lid in inner for uid in top.loops[lid].patch_chain_ids if uid in candidates)
    return openings, slits


@dataclass(frozen=True)
class BeltOpening:
    """In belt order, each reveal connects the two facing uses of its pair of sides."""

    belt: Belt
    status: str
    centers: tuple[str, ...] = ()
    reveals: tuple[Patch, ...] = ()
    sides: tuple[tuple[PatchChain, PatchChain], ...] = ()


def _facing(panels, rim, strips):
    """The uses a rim faces over the strips laid along it, when they are one whole loop."""
    uses = []
    for use in rim:
        rail = panels.twin.get(use.id)
        far = rail is not None and rail.patch_id in strips and panels.twin.get(panels.side(rail, 2).id)
        if not far:
            return ()
        uses.append(far)
    loop = panels.topology.loops[uses[0].loop_id].patch_chain_ids
    return tuple(uses) if len(uses) == len(loop) and {u.id for u in uses} == set(loop) else ()


def belt_openings(panels, belts, strips, enclosures) -> tuple[BeltOpening, ...]:
    """One observation per closed belt that alternates reveals and strips. enclosures: the inner contours by rim."""
    found, inner = [], {loop for loops in enclosures.values() for loop in loops}
    for belt in belts:
        laid = [r.first.patch_id in strips for r in belt.rows]
        if not belt.closed or any(a == b for a, b in zip(laid, laid[1:] + laid[:1])):
            continue
        rows = [r for r, strip in zip(belt.rows, laid) if not strip]
        rims = [_facing(panels, rim, strips) for rim in zip(*((r.first, r.second) for r in rows))]
        if not all(rims):
            found.append(BeltOpening(belt, "NO_FACING_CONTOUR"))
            continue
        centers = tuple(rim[0].loop_id for rim in rims)
        if rims[0][0].patch_id == rims[1][0].patch_id or not inner.issuperset(centers):
            found.append(BeltOpening(belt, "NOT_INNER_CONTOUR", centers))
            continue
        found.append(BeltOpening(belt, "THROUGH_OPENING", centers,
                                 tuple(panels.topology.patches[r.first.patch_id] for r in rows), tuple(zip(*rims))))
    return tuple(found)


def through_openings(context, structure) -> tuple[BeltOpening, ...]:
    """The openings of the belts of a structure. Without bound bevels no belt alternates reveals and strips."""
    if structure.bevel_binding is None:
        return ()
    return belt_openings(Panels(context.topology_snapshot, context.relation_snapshot), structure.belts,
                         {s.patch.id for s in structure.bevel_binding.strips}, enclosures(context)[0])
