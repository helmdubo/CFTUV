"""
Layer: 5 - Runtime

Rules:
- A loop rotation can change Blender's internal diagonals, never the UV sites.
- Use the existing chart as the frame for a face target. Hold shared stations
  and true zero-area contacts. Only an internal diagonal can be retriangulated.
- A correction must survive storage and the complete chart's quality check.
"""

from __future__ import annotations

from collections import defaultdict
from math import dist, fsum

try:
    import numpy as np
except ImportError:
    np = None

from scaffold_core.layer_2_geometry.measures import (
    RESIDUAL_TOLERANCE_PER_SPAN, cross, dot, length, subtract, triangle_signs,
)
from scaffold_core.layer_3_relations.roundoff import relative_match
from scaffold_core.layer_5_runtime.axis_solve import component_roots
from scaffold_core.layer_5_runtime.uv_quality import (
    score_chart, signed_double_area as _area, source_area, storage_height, storage_step, stored_uv,
)

# Bound the scratch tessellation work per contour and the local float-grid search.
_MAX_CYCLIC_CORNERS = 256
_MAX_ROUNDS = 64
_MAX_TRIALS = 16


def seed_levels(result, faces, uv, supported):
    """Blender supplies the free coordinate. Keep V in the same frame as its anchors."""
    heights = {}
    for chart in result.constraints:
        for anchor in getattr(chart, "level_anchors", ()):
            key = anchor.patch_id, anchor.vertex_id
            if key in heights:
                raise ValueError("RELIEF_DUPLICATE_SITE")
            heights[key] = anchor.height
            supported[chart.island_id].append(anchor)
    if not heights:
        return uv
    seed, found = dict(uv), set()
    for f, ring in faces.items():
        patch = result.patch_by_source_face[f]
        row = list(uv[f])
        for i, v in enumerate(ring):
            key = patch, result.vertex_by_face_corner.get((f, f"v{v}"))
            if key in heights:
                found.add(key)
                row[i] = stored_uv((row[i][0], heights[key]))
        seed[f] = tuple(row)
    if found != heights.keys():
        raise ValueError("RELIEF_LEVEL_MISSING_SITE")
    return seed


def _span(points, tri):
    return max(dist(points[i], points[tri[j-1]]) for j, i in enumerate(tri))


def _storage_area(uv, tri):
    """Double area a stored ear can hide: its float32 step across the longest edge, times that edge."""
    p = [uv[i] for i in tri]
    # The tip opposite the longest edge, ties as the quality measure breaks them.
    edges = [dist(p[k-2], p[k-1]) for k in (2, 1, 0)]
    run = max(edges)
    return storage_height(p, 2 - edges.index(run)) * run if run else 0.


def _target(points, ring, seed):
    # Orthogonally project the *current coordinates* onto the affine images
    # of the polygon's best fitting plane. No diagonal participates in the fit.
    p = np.asarray([points[i] for i in ring])
    uv = np.asarray([seed[i] for i in ring])
    basis, sizes, _ = np.linalg.svd(p - p.mean(axis=0), full_matrices=False)
    if not sizes[1]:
        return None
    basis = basis[:, :2]
    center = uv.mean(axis=0)
    return center + basis @ (basis.T @ (uv - center))


def _steps(uv, seed, roles, locked, tri, target, limits):
    """Winding is linear when only the shorter UV coordinate can move."""
    a, b, c = tri
    k = int(max(uv[i][0] for i in tri) - min(uv[i][0] for i in tri) >
            max(uv[i][1] for i in tri) - min(uv[i][1] for i in tri))
    x, y, z = (uv[i][1-k] * (1 if k else -1) for i in tri)
    gradient = {a: z-y, b: x-z, c: y-x}
    free = [i for i in tri if gradient[i] and i not in locked
            and (not k or i not in roles or roles[i] == "RELIEF_SUPPORT")]
    if not free:
        return
    free.sort(key=lambda i: abs(gradient[i]), reverse=True)
    area = _area(uv, tri)
    for group in [free] + [[i] for i in free if len(free) > 1]:
        norm = fsum(gradient[i]**2 for i in group)
        # Project to intrinsic height, or the nearest positive stored area
        # if incident constraints compete for a common tip.
        margin = (_storage_area(uv, tri) +
                  .5 * fsum(storage_step(uv[i][k]) * abs(gradient[i]) for i in group))
        for goal in (max(margin, target), margin):
            trial = uv.copy()
            for i in group:
                pair = list(uv[i])
                pair[k] += (goal - area) * gradient[i] / norm
                if k and roles.get(i) == "RELIEF_SUPPORT":
                    v = seed[i][1]
                    step = limits.get(i, storage_step(v))
                    pair[1] = min(v + step, max(v - step, pair[1]))
                trial[i] = stored_uv(pair)
            yield trial


def _winding_deficit(uv, tri, source):
    # A zero source area may remain zero. Every resolved ear must be positive beyond its stored step.
    area = _area(uv, tri)
    threshold = _storage_area(uv, tri) if source else 0.
    if area < 0 or (source and area <= threshold):
        return threshold - area
    return None


def _positive(points, start, roles, locked, cells, limits):
    """Keep a bounded set of joint projections when several ears share a site."""
    rows = []
    for tri, area in cells.items():
        size = _span(points, tri)
        span = _span(start, tri)
        if not size or not span:
            return None
        rows.append((tri, span, area * (span / size)**2))

    def rank(uv):
        bad = []
        for tri, span, goal in rows:
            deficit = _winding_deficit(uv, tri, goal)
            if deficit is not None:
                bad.append((deficit / span, span, goal, tri))
        if not bad:
            return None
        _, _, target, focus = max(bad, key=lambda item: item[:3])
        loss = fsum(item[0]**2 for item in bad)
        motion = fsum(dist(start[i], uv[i])**2 for i in start)
        # One deep fold can be worse than several tips a single step away.
        return (loss, len(bad), motion), focus, target

    pending, seen = [(rank(start), start)], set()
    for _ in range(_MAX_ROUNDS):
        next_rows = []
        for failure, row in pending:
            if not failure:
                return row
            _, tri, goal = failure
            for trial in _steps(row, start, roles, locked, tri, goal, limits):
                state = frozenset((i, trial[i]) for i in start if trial[i] != start[i])
                if state in seen:
                    continue
                seen.add(state)
                failure = rank(trial)
                if not failure:
                    return trial
                next_rows.append((failure, trial))
        if not next_rows:
            break
        pending = sorted(next_rows, key=lambda item: item[0][0])[:_MAX_TRIALS]
    return None


def contour_checks(points, triangles, polygons, cyclic):
    """Unique ears per simple contour. A removed source face always keeps its contacts."""
    offset = 0
    checks, protected = [], set()
    skipped = 0
    for ring in polygons:
        end = offset + len(ring) - 2
        present = triangles[offset:end]
        offset = end
        if len(ring) <= 4 or len(set(ring)) != len(ring) or len(ring) > _MAX_CYCLIC_CORNERS:
            skipped += len(ring) > _MAX_CYCLIC_CORNERS
            for tri in present:
                if not source_area([points[i] for i in tri]):
                    protected.update(tri)
            continue
        vertices = [points[i] for i in ring]
        candidates = list(present)
        candidates.extend(tuple(ring[i] for i in t) for t in cyclic(vertices))
        cells = {}
        for tri in candidates:
            # Site identity only deduplicates cyclic occurrences of a directed ear.
            tri = min(tri, tri[1:] + tri[:1], tri[2:] + tri[:2])
            if tri not in cells:
                cells[tri] = source_area([points[i] for i in tri])
        # One directed edge in two different triangles proves they cannot
        # coexist in a single tessellation. Keep a persistent zero-area
        # bridge even when each endpoint belongs to a neighbouring fan.
        supported = {i for t, area in cells.items() if area for i in t}
        edges = {(t[k-1], i) for t, area in cells.items() if area for k, i in enumerate(t)}
        for tri, area in cells.items():
            if not area and (not supported.issuperset(tri) or
                             not any((tri[k-1], i) in edges for k, i in enumerate(tri))):
                protected.update(tri)
        checks.append((ring, cells))
    return checks, protected, skipped


def support_contours(points, triangles, roles, cyclic):
    """Read simple disks between levels independently of the internal diagonals.

    Bound departure from each resolved supporting plane.
    A sliver can locate its vertices but cannot determine a reliable normal.
    Keep the original ears as separate checks.
    """
    if "RELIEF_LEVEL" not in roles.values() or "RELIEF_SUPPORT" not in roles.values():
        return []
    normals, spans, sides, links = {}, {}, {}, []
    for i, tri in enumerate(triangles):
        if any(roles.get(v) in ("RELIEF_LEVEL", "RELIEF_END") for v in tri):
            continue
        a, b, c = (points[v] for v in tri)
        n = cross(subtract(b, a), subtract(c, a))
        if not length(n):
            continue
        normals[i], spans[i] = n, _span(points, tri)
        for k, v in enumerate(tri):
            u = tri[k-1]
            sides[u, v] = i
            j = sides.get((v, u))
            if j is None:
                continue
            drift = RESIDUAL_TOLERANCE_PER_SPAN * max(spans[i], spans[j])
            witnesses = [(x, y) for x, y in ((i, j), (j, i))
                         if not relative_match(length(normals[x]), spans[x]**2)]
            if all(abs(dot(normals[x], subtract(points[w], points[u]))) <= drift * length(normals[x])
                   for x, y in witnesses for w in triangles[y] if w not in (u, v)):
                links.append((i, j))
    groups = defaultdict(list)
    for i, root in component_roots(links).items():
        groups[root].append(i)
    checks = []
    for group in groups.values():
        if not 3 <= len(group) <= _MAX_CYCLIC_CORNERS - 2:
            continue
        # Adjacent slivers can join the same disk only if it has a
        # well-supported plane for all their vertices.
        anchor = max(group, key=lambda i: length(normals[i]))
        area = length(normals[anchor])
        # A rounded ear can point backwards even on the same flat support.
        # Only a resolved reversal vetoes the disk. Its original triangles
        # still participate in the independent stored-UV winding check.
        if relative_match(area, spans[anchor]**2) or any(
                dot(normals[anchor], normals[i]) <= 0 and
                triangle_signs(tuple(points[v] for v in triangles[i]), normals[anchor])[2] <= 0
                for i in group):
            continue
        origin = points[triangles[anchor][0]]
        drift = RESIDUAL_TOLERANCE_PER_SPAN * max(spans[i] for i in group)
        if any(abs(dot(normals[anchor], subtract(points[v], origin))) > drift * area
               for i in group for v in triangles[i]):
            continue
        cells = [triangles[i] for i in group]
        vertices = {i for t in cells for i in t}
        if len(vertices) != len(group) + 2 or vertices <= roles.keys():
            continue
        edges = {(t[k-1], i) for t in cells for k, i in enumerate(t)}
        boundary = {i: j for i, j in edges if (j, i) not in edges}
        if boundary.keys() != vertices or set(boundary.values()) != vertices:
            continue
        ring = [min(vertices)]
        while boundary[ring[-1]] != ring[0]:
            ring.append(boundary[ring[-1]])
        if len(ring) == len(vertices):
            cycles, _, _ = contour_checks(points, cells, [tuple(ring)], cyclic)
            checks.extend(cycles)
    return checks


def _failed(cells, uv):
    for tri, area in cells.items():
        if _winding_deficit(uv, tri, area) is not None:
            yield tri


def contour_fold(checks, uv):
    return any(next(_failed(cells, uv), None) for _, cells in checks)


def _free_tips(points, ring, normal, stored, roles, protected):
    """A tiny change of turn can add or remove an ear at a support's free tip."""
    for k, i in enumerate(ring):
        if i in roles or i in protected:
            continue
        targets = []
        for d in (-1, 1):
            a, b = (ring[(k + d*n) % len(ring)] for n in (1, 2))
            if roles.get(a) != "RELIEF_SUPPORT" or roles.get(b) != "RELIEF_SUPPORT":
                continue
            base, tip = subtract(points[a], points[b]), subtract(points[i], points[a])
            if dot(tip, base) <= 0 or abs(dot(cross(base, tip), normal)) > (
                    storage_step(_span(points, ring)) * length(base) * length(normal)):
                continue
            slope = (stored[a][1] - stored[b][1]) / dot(base, base)
            targets.append(stored[a][1] + dot(tip, base) * slope)
        if len(targets) == 1 and abs(targets[0] - stored[i][1]) > storage_step(_span(stored, ring)):
            yield i, targets[0]


def guard_contours(points, triangles, checks, stored, roles, protected, *, support_limits=None, required=()):
    """Check cyclic ears jointly, then certify one actual Blender triangulation."""
    affected = []
    limits, tips = {}, {}
    uncertain = count = 0
    for ring, members in checks:
        failed = list(_failed(members, stored))
        centered = [subtract(points[i], points[ring[0]]) for i in ring]
        normal = tuple(map(fsum, zip(*(cross(centered[k-1], p) for k, p in enumerate(centered)))))
        free = list(_free_tips(points, ring, normal, stored, roles, protected)) if any(normal) else []
        if failed or free:
            affected.append(ring)
            for i, value in free:
                tips.setdefault(i, []).append(value)
            previous = uncertain
            for tri in failed:
                _, low, high = triangle_signs(tuple(points[i] for i in tri), normal)
                uncertain += low <= 0 <= high
                count += 1
            if uncertain > previous:
                # The small V ordinate can have much finer spacing than the
                # measured contour. Convert one source span ULP to whole stored
                # steps, only on unshared supports of this uncertain contour.
                size = _span(points, ring)
                resolution = storage_step(size) * _span(stored, ring) / size
                for i in ring:
                    if roles.get(i) == "RELIEF_SUPPORT":
                        step = storage_step(stored[i][1])
                        bound = max(1, int(resolution / step)) * step
                        limits[i] = min(limits.get(i, bound), bound)
    if not count:
        return None, ""
    detail = f"{count} UNCERTAIN {uncertain}"
    if tips:
        detail += f" SUPPORT_TIPS {len(tips)}"
    if np is None:
        return None, f"CONTOUR_NUMPY_UNAVAILABLE {detail}"
    # Include touching ears in the check, without moving sites outside
    # the affected polygons or expanding the search to unrelated contours.
    sites = {i for ring in affected for i in ring}
    cells = {t: area for _, members in (*checks, *required) for t, area in members.items() if not sites.isdisjoint(t)}
    start = {i: stored[i] for tri in cells for i in tri}
    locked = protected | {i for i in start if i not in sites or roles.get(i) == "RELIEF_END"}
    targets = {}
    try:
        for ring in affected:
            target = _target(points, ring, stored)
            if target is None:
                return None, f"CONTOUR_SINGULAR {detail}"
            for i, value in zip(ring, target):
                if i not in locked:
                    targets.setdefault(i, []).append(value)
        # Two affected faces can share a site. Combine their evidence before
        # storage so the last polygon in iteration order has no special role.
        for i, values in targets.items():
            u, v = (fsum(axis) / len(values) for axis in zip(*values))
            if i in tips:
                v = fsum(tips[i]) / len(tips[i])
            start[i] = stored_uv((u, stored[i][1] if i in roles else v))
        placed = _positive(points, start, roles, locked, cells, {})
        if placed is not None:
            limits.clear()
        elif limits:
            placed = _positive(points, start, roles, locked, cells, limits)
            if placed is not None:
                motion = max(abs(placed[i][1] - stored[i][1]) for i in limits)
                detail += f" SUPPORT_RESOLUTION {max(limits.values()):.9g} DELTA_V {motion:.9g}"
    except (OverflowError, np.linalg.LinAlgError):
        return None, f"CONTOUR_NUMERICAL_FAILURE {detail}"
    if placed is None:
        return None, f"CONTOUR_UNRESOLVED {detail}"
    fixed = [placed.get(i, p) for i, p in enumerate(stored)]
    if not score_chart(points, triangles, fixed).valid:
        return None, f"CONTOUR_QUALITY {detail}"
    if support_limits is not None:
        support_limits.update(limits)
    return fixed, f"LOCAL_CONTOUR {detail}"
