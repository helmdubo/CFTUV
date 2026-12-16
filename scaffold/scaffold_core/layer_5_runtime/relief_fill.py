"""
Layer: 5 - Runtime

Rules:
- A loop rotation can change Blender's internal diagonals, never the UV sites.
- Use the existing chart as the frame for a face target. Hold shared stations
  and true zero-area contacts. Only an internal diagonal can be retriangulated.
- A correction must survive storage and the complete chart's quality check.
"""

from __future__ import annotations

from math import dist, fsum

try:
    import numpy as np
except ImportError:
    np = None

from scaffold_core.layer_2_geometry.measures import cross, subtract, triangle_signs
from scaffold_core.layer_5_runtime.uv_quality import score_chart, source_area, storage_step, stored_uv

# Bound the scratch tessellation work per contour and the local float-grid search.
_MAX_CYCLIC_CORNERS = 256
_MAX_ROUNDS = 64
_MAX_TRIALS = 8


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


def _area(uv, tri):
    a, b, c = (uv[i] for i in tri)
    return (b[0]-a[0]) * (c[1]-a[1]) - (c[0]-a[0]) * (b[1]-a[1])


def _span(points, tri):
    return max(dist(points[i], points[tri[j-1]]) for j, i in enumerate(tri))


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


def _steps(uv, seed, roles, locked, tri, target):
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
    area = _area(uv, tri)
    for group in [free] + [[i] for i in free if len(free) > 1]:
        norm = fsum(gradient[i]**2 for i in group)
        # Project to intrinsic height, or the nearest positive stored area
        # if incident constraints compete for a common tip.
        margin = (1.e-12 * _span(uv, tri)**2 +
                  .5 * fsum(storage_step(uv[i][k]) * abs(gradient[i]) for i in group))
        for goal in (max(margin, target), margin):
            trial = uv.copy()
            for i in group:
                pair = list(uv[i])
                pair[k] += (goal - area) * gradient[i] / norm
                if k and roles.get(i) == "RELIEF_SUPPORT":
                    v = seed[i][1]
                    step = storage_step(v)
                    pair[1] = min(v + step, max(v - step, pair[1]))
                trial[i] = stored_uv(pair)
            yield trial


def _positive(points, start, roles, locked, cells):
    """Keep a bounded set of joint projections when several ears share a site."""
    rows = []
    for tri, area in cells.items():
        size = _span(points, tri)
        span = _span(start, tri)
        if not size or not span:
            return None
        rows.append((tri, span, area * (span / size)**2))
    order = sorted(start, key=lambda i: (points[i], start[i]))

    def rank(uv):
        bad = []
        for tri, span, goal in rows:
            d = _area(uv, tri)
            if d < 0 or (goal and d <= 1.e-12 * span**2):
                bad.append(((goal - d) / span, tuple(points[i] for i in tri), tri, goal))
        if not bad:
            return None
        _, _, focus, target = max(bad)
        loss = fsum(item[0]**2 for item in bad)
        motion = fsum(dist(start[i], uv[i])**2 for i in order)
        return (len(bad), loss, motion), focus, target

    pending, seen = [start], set()
    for _ in range(_MAX_ROUNDS):
        next_rows = []
        for row in pending:
            failure = rank(row)
            if not failure:
                return row
            _, tri, goal = failure
            for trial in _steps(row, start, roles, locked, tri, goal):
                state = tuple((k, trial[i]) for k, i in enumerate(order) if trial[i] != start[i])
                if state in seen:
                    continue
                seen.add(state)
                failure = rank(trial)
                if not failure:
                    return trial
                next_rows.append((failure[0], state, trial))
        if not next_rows:
            break
        pending = [item[2] for item in sorted(next_rows)[:_MAX_TRIALS]]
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
            j = min(range(3), key=lambda k: points[tri[k]])
            tri = tri[j:] + tri[:j]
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


def _failed(cells, uv):
    for tri, area in cells.items():
        if area and _area(uv, tri) <= 1.e-12 * _span(uv, tri)**2:
            yield tri


def contour_fold(checks, uv):
    return any(next(_failed(cells, uv), None) for _, cells in checks)


def guard_contours(points, triangles, checks, stored, roles, protected):
    """Check cyclic ears jointly, then certify one actual Blender triangulation."""
    affected = []
    uncertain = count = 0
    for ring, members in checks:
        failed = list(_failed(members, stored))
        if failed:
            affected.append(ring)
            centered = [subtract(points[i], points[ring[0]]) for i in ring]
            normal = tuple(map(fsum, zip(*(cross(centered[k-1], p) for k, p in enumerate(centered)))))
            for tri in failed:
                _, low, high = triangle_signs(tuple(points[i] for i in tri), normal)
                uncertain += low <= 0 <= high
                count += 1
    if not affected:
        return None, ""
    detail = f"{count} UNCERTAIN {uncertain}"
    if np is None:
        return None, f"CONTOUR_NUMPY_UNAVAILABLE {detail}"
    # Include touching ears in the check, without moving sites outside
    # the affected polygons or expanding the search to unrelated contours.
    sites = {i for ring in affected for i in ring}
    cells = {t: area for _, members in checks for t, area in members.items() if not sites.isdisjoint(t)}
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
            start[i] = stored_uv((u, stored[i][1] if i in roles else v))
        placed = _positive(points, start, roles, locked, cells)
    except (OverflowError, np.linalg.LinAlgError):
        return None, f"CONTOUR_NUMERICAL_FAILURE {detail}"
    if placed is None:
        return None, f"CONTOUR_UNRESOLVED {detail}"
    fixed = [placed.get(i, p) for i, p in enumerate(stored)]
    if not score_chart(points, triangles, fixed).valid:
        return None, f"CONTOUR_QUALITY {detail}"
    return fixed, f"LOCAL_CONTOUR {detail}"
