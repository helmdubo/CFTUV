"""
Layer: 5 - Runtime

Rules:
- A slit has one shared root and two distinct walks on one patch.
- Before fill, release coincident straight guides only at a proven cut.
- After fill only free bank sites may move. Use intrinsic distances along the same
  path for both sides, and test the actual float32 sites before acceptance.
- The transfer rechecks the partition across the other quilts.
"""

from collections import Counter, defaultdict
from math import atan2, dist, fsum, hypot, tau
from statistics import median

from scaffold_core.layer_2_geometry.measures import (
    cross, direction_roundoff, dot, float32_radius, length, subtract,
)
from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE_PER_SPAN
from scaffold_core.layer_5_runtime.islands import station_depth
from scaffold_core.layer_5_runtime.self_seams import SELF_SEAM_REL_TOLERANCE, slit_paths
from scaffold_core.layer_5_runtime.uv_quality import (
    bank_step, preserves_overlap, score_chart, storage_step, stored_uv,
)

# A length correction may spend at most 1% anisotropy on either incident fan.
_TERMINAL_STRETCH_LIMIT = 1.01


def slit_drift(source, edges):
    """One bank may use at most the frame drift of the slit and both adjacent faces."""
    arc, depth = 0., float("inf")
    for edge in edges:
        a, b = (source.vertices[v].position for v in edge.vertices)
        arc += dist(a, b)
        for face in edge.faces:
            depth = min(depth, station_depth(source, face, a, b))
    return RESIDUAL_TOLERANCE_PER_SPAN * min(arc, depth)


def slit_targets(source, result):
    """Open two superposed axis runs in their own frame. Keep the tip and
    the transverse support at the mouth. Split fans come from the source
    before coincident UVs can erase their distinction in the fill.
    """
    paths = defaultdict(list)
    for edge in result.self_seam_edges:
        if edge.slit:
            paths[edge.chain_id].append(edge)
    if not paths:
        return
    pins = {(p.patch_id, p.vertex_id): p.uv for p in result.vertices
            if p.pinned and p.source in ("RUN_END", "STATION")}
    eligible = {q.id for q in result.assembly.islands if not q.stitched_chain_ids}
    runs = defaultdict(list)
    for snapshot in result.constraints:
        if (snapshot.island_id in eligible and snapshot.frame == "UNFOLDED"
                and not snapshot.rows_a and not snapshot.rows_b):
            for run in snapshot.runs:
                runs[run.parent_chain_id].append(run)
    for chain, edges in paths.items():
        pair = runs[chain]
        if (len(pair) != 2 or pair[0].kind != pair[1].kind or pair[0].kind not in ("SHARED_A", "SHARED_B")
                or any(r.issues or len(r.source_edge_ids) != len(edges) for r in pair)
                or any(e.source_edge_id not in result.uv_cut_source_edge_ids or None in e.faces for e in edges)):
            continue
        patch = edges[0].patch_id
        corners = {}
        for face in {f for e in edges for f in e.faces}:
            ring = source.faces[face].vertex_ids
            for v, w in zip(ring, ring[1:] + ring[:1]):
                site = (patch, result.vertex_by_face_corner.get((face, v)))
                if site in pins:
                    corners[face, v] = site, w
        for tip, banks in slit_paths(edges, corners):
            origin = pins[tip]
            mouth = pins[banks[-1][0]]
            span = dist(origin, mouth)
            if not span or any(dist(pins[i], pins[j]) > span * SELF_SEAM_REL_TOLERANCE for i, j in banks):
                continue
            # The two rays can only coincide under both shared-coordinate
            # equations. Maximize their opening within the local drift,
            # tapering linearly by each station's solved distance to the tip.
            drift = slit_drift(source, edges)
            if not drift:
                continue
            dx, dy = ((x - y) / span for x, y in zip(mouth, origin))
            targets = {}
            for i, j in banks:
                for site, sign in ((i, 1), (j, -1)):
                    u, v = pins[site]
                    step = sign * drift * dist(origin, (u, v)) / span
                    targets[site] = u - dy * step, v + dx * step
            yield chain, drift, targets


def _saddle(points, tris, root):
    angles = []
    for tri in tris:
        r = tri.index(root)
        ends = points[tri[r-1]], points[tri[r-2]]
        a, b = (subtract(p, points[root]) for p in ends)
        error = sum(direction_roundoff(dist(p, points[root]), float32_radius(p) + float32_radius(points[root]))
                    for p in ends)
        angles.append(atan2(length(cross(a, b)), dot(a, b)) - error)
    return fsum(angles) > tau


def _separate(origin, u, v, radius, *, station=False):
    x, y = origin[0] + radius*u, origin[1] + radius*v
    sx, sy = storage_step(x), storage_step(y)
    gap = max(storage_step(radius), abs(v)*sx + abs(u)*sy)
    if station:
        # Quantize the displacement on the coarser projected axis.
        # Otherwise independent rounding can shorten just one bank.
        step, normal = (sx, abs(v)) if abs(u)*sx > abs(v)*sy else (sy, abs(u))
        offset = round(gap*normal/step) * step
        if normal and offset >= storage_step(radius)*normal:
            gap = offset/normal
    return (x-v*gap, y+u*gap), (x+v*gap, y-u*gap)


def _terminal(points, tris, trial, incident, previous, pair, goals, limit):
    """Each bank has its own stretch bound. Compare the last physical edge."""
    start = tuple(trial[i] for i in pair)
    steps = []
    for i, goal in zip(pair, goals):
        margin = hypot(*(storage_step(max(abs(a), abs(b))) for a, b in zip(trial[i], goal)))
        local = (tris[k] for k in incident[i])
        steps.append(bank_step(points, local, trial, i, goal, limit, margin))

    def placed(fractions):
        return tuple(stored_uv(tuple(a+t*(b-a) for a, b in zip(p, goal)))
                     for p, goal, t in zip(start, goals, fractions))

    def mismatch(ends):
        a, b = (dist(trial[k], end) for k, end in zip(previous, ends))
        return abs(a-b)

    return min((start, placed(steps), placed([min(steps)]*2)), key=mismatch)


def _allowed(old, new, base):
    return (not (new.flipped or new.collapsed or new.source_degenerate)
            and new.stretch_max <= base.stretch_max
            and sum(s > base.stretch_p95 for s in new.stretches)
            <= sum(s > base.stretch_p95 for s in old.stretches))


def _match_terminal(points, tris, trial, incident, previous, pair, scale, base):
    """Transfer the last physical step along each existing ray without changing its support."""
    ends = tuple(trial[i] for i in pair)
    starts = tuple(trial[i] for i in previous)
    spans = tuple(map(dist, starts, ends))
    radius = scale * dist(points[previous[0]], points[pair[0]])
    if radius <= 0 or not min(spans) or max(spans) - min(spans) <= SELF_SEAM_REL_TOLERANCE * max(spans):
        return
    goals = [tuple(x + (y-x) * radius/span for x, y in zip(a, b))
             for a, b, span in zip(starts, ends, spans)]
    limit = min(base.stretch_p95, _TERMINAL_STRETCH_LIMIT)
    placed = _terminal(points, tris, trial, incident, previous, pair, goals, limit)
    lengths = (*map(dist, starts, placed), radius)
    if placed[0] == placed[1] or max(lengths) - min(lengths) > SELF_SEAM_REL_TOLERANCE * min(lengths):
        return
    i, j = pair
    local = [tris[k] for k in incident[i] | incident[j]]
    trial[i], trial[j] = placed
    new = score_chart(points, local, trial)
    # The terminal limit already bounds every local stretch by the original p95.
    if new.flipped or new.collapsed or new.source_degenerate or not new.stretch_max <= limit:
        trial[i], trial[j] = ends


def _stations(points, tris, trial, root, banks, base, *, fixed_ends=False):
    """Redistribute free intermediate pairs only between agreed endpoints."""
    walk = [(root, root), *banks]
    lengths = [dist(points[a], points[b]) for (a, _), (b, _) in zip(walk, banks)]
    if not all(lengths):
        return
    x, y = trial[root]
    a, b = (trial[k] for k in banks[-1])
    dx, dy = (a[0]+b[0])*.5-x, (a[1]+b[1])*.5-y
    radius = hypot(dx, dy)
    if not radius:
        return

    def error():
        for (i, j), (k, m) in zip(walk, banks):
            left, right = dist(trial[i], trial[k]), dist(trial[j], trial[m])
            yield abs(left-right)/max(left, right) if min(left, right) else float("inf")

    saved = {i: trial[i] for pair in banks[:-1] for i in pair}
    old = score_chart(points, tris, trial)
    loss = tuple(error())
    total, arc = fsum(lengths), 0.
    for segment, (i, j) in zip(lengths, banks[:-1]):
        arc += segment
        pair = _separate((x, y), dx/radius, dy/radius, radius*(arc/total), station=True)
        trial[i], trial[j] = map(stored_uv, pair)
    new = score_chart(points, tris, trial)
    changed = tuple(error())
    def mismatches(errors):
        return sum(e > SELF_SEAM_REL_TOLERANCE for e in errors)

    def improved():
        if fixed_ends:
            return old.overlaps and new.valid and new.stretch_max < old.stretch_max and not mismatches(changed)
        return median(new.stretches) <= median(old.stretches) and fsum(new.stretches) < fsum(old.stretches)

    if (not _allowed(old, new, base) or not new.overlap_pairs <= old.overlap_pairs
            or mismatches(changed) > mismatches(loss)
            or any(trial[i] == trial[j] for i, j in banks)
            or not improved()
            or fsum(changed) >= fsum(loss) or max(changed) > max(loss)):
        for i, point in saved.items():
            trial[i] = point


def refine_slits(points, tris, uv, paths, locked, base, *, mesh_scale=None, comparisons=()):
    """Repair crossings or match free terminal lengths on an already valid station chart."""
    if (not base.overlaps and not mesh_scale) or base.flipped or base.collapsed:
        return None
    incident = defaultdict(set)
    for k, tri in enumerate(tris):
        for i in tri:
            incident[i].add(k)
    trial = list(uv)
    claims = Counter(i for _, banks in paths for pair in banks for i in pair)
    fixed = locked | {root for root, _ in paths} | {i for i in claims if claims[i] != 1}
    for root, banks in paths:
        if not banks:
            continue
        if base.valid:
            i, j = banks[-1]
            if fixed.isdisjoint((i, j)) and incident[i].isdisjoint(incident[j]):
                previous = banks[-2] if len(banks) > 1 else (root, root)
                _match_terminal(points, tris, trial, incident, previous, (i, j), mesh_scale, base)
            continue
        if not _saddle(points, (tris[k] for k in incident[root]), root):
            # A subdivided slit can cross inside its span even at a convex tip.
            inner = {i for pair in banks[:-1] for i in pair}
            if inner and inner.isdisjoint(fixed) and locked.issuperset(banks[-1]):
                left, right = ({k for i in side for k in incident[i]} for side in zip(*banks[:-1]))
                if any(pair & left and pair & right for pair in base.overlap_pairs):
                    _stations(points, [tris[k] for k in left | right], trial, root, banks, base, fixed_ends=True)
            continue
        x, y = uv[root]
        for n, (i, j) in enumerate(banks):
            touched = incident[i] | incident[j]
            if i in fixed or j in fixed or not touched.intersection(base.invalid_faces):
                continue
            a, b = uv[i][0]-x, uv[i][1]-y
            c, d = uv[j][0]-x, uv[j][1]-y
            if a*d <= b*c:
                continue
            radius = (hypot(a, b) + hypot(c, d)) / 2
            norm = hypot(a+c, b+d)
            goals = _separate((x, y), (a+c)/norm, (b+d)/norm, radius)
            local = [tris[k] for k in touched]
            old = score_chart(points, local, trial)
            trial[i], trial[j] = map(stored_uv, goals)
            if _allowed(old, score_chart(points, local, trial), base):
                if n and n+1 == len(banks) and not any(k in fixed for pair in banks for k in pair):
                    indices = {k for pair in banks for site in pair for k in incident[site]}
                    _stations(points, [tris[k] for k in indices], trial, root, banks, base)
                continue
            trial[i], trial[j] = uv[i], uv[j]
            if n+1 == len(banks) and incident[i].isdisjoint(incident[j]):
                previous = banks[n-1] if n else (root, root)
                trial[i], trial[j] = _terminal(points, tris, trial, incident, previous, (i, j),
                                                goals, base.stretch_p95)
                if not _allowed(old, score_chart(points, local, trial), base):
                    trial[i], trial[j] = uv[i], uv[j]
    moved = {i for i, p in enumerate(uv) if trial[i] != p}
    if not moved:
        return None
    for cells in (tris, *comparisons):
        before = base if cells is tris else score_chart(points, cells, uv)
        after = score_chart(points, cells, trial)
        if (after.overlaps > before.overlaps or after.flipped or after.collapsed
                or after.stretch_p95 > before.stretch_p95 or after.stretch_max > before.stretch_max
                or not preserves_overlap(cells, uv, trial, before, after, strict=True)):
            return None
        if base.valid and cells is not tris:
            # An alternate diagonal can put a different neighbour on the moving bank.
            local = [t for t in cells if not moved.isdisjoint(t)]
            if score_chart(points, local, trial).stretch_max > _TERMINAL_STRETCH_LIMIT:
                return None
    return trial
