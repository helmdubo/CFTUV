"""
Layer: 5 - Runtime

Rules:
- Measure the supplied loop tessellation after unwrap, without changing UVs.
- Winding follows source loop order. Even a wholly mirrored chart is flipped.
- Check intersections inside each island, including pairs from the same face.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field
from struct import Struct
from math import frexp, fsum, hypot, isfinite, sqrt, ulp
from typing import Iterable

from scaffold_core.layer_2_geometry.measures import cross, dot, float32_half_widths, length, subtract
from scaffold_core.layer_5_runtime.axis_solve import merge_sites
from scaffold_core.layer_5_runtime.islands import _triangles_overlap

_Id = int | str
_XYZ = tuple[float, float, float]
_UV = tuple[float, float]
_Triangle = tuple[_Id, _Id, tuple[_XYZ, _XYZ, _XYZ], tuple[_UV, _UV, _UV]]
_LoopTriangle = tuple[_Id, _Id, tuple[_XYZ, _XYZ, _XYZ], tuple[_UV, _UV, _UV], int, tuple[int, int, int]]
_RELATIVE_EPS = 1e-12
_GUIDE_P95 = 1.30
_GUIDE_MAX = 2.0
# Diagnostic only. A low altitude relative to the longest edge makes the
# Jacobian sensitive to small displacements. Keep even these samples.
_SLIVER_HEIGHT_RATIO = 1e-5


_F32 = Struct("ff")


def stored_uv(pair):
    u, v = _F32.unpack(_F32.pack(*pair))
    if not (isfinite(u) and isfinite(v)):
        raise OverflowError("FLOAT32_OVERFLOW")
    return u, v


def storage_step(value):
    return 2. ** max(-149, frexp(value)[1]-24) if value else 2. ** -149


def storage_height(points, k):
    """Thinner than storage: the height of points[k] over the opposite edge that float32 rounding can hide.

    UV: the storage step across the edge, each axis step of the three points weighed by the run of the edge along
    the other axis. Source: the float32 half widths along the altitude of the tip and of the coarser end.
    """
    a, b, tip = points[k - 2], points[k - 1], points[k]
    if len(tip) == 2:
        du, dv = b[0] - a[0], b[1] - a[1]
        steps = [max(storage_step(p[i]) for p in points) for i in (0, 1)]
        return (abs(dv) * steps[0] + abs(du) * steps[1]) / hypot(du, dv)
    edge = subtract(b, a)
    normal = cross(edge, cross(subtract(tip, a), edge))
    radius = [dot(tuple(map(abs, normal)), float32_half_widths(p)) for p in (a, b, tip)]
    return (radius[2] + max(radius[:2])) / length(normal)


def closed(first, second):
    """Two banks of one edge that no float32 coordinate of the edge tells apart."""
    step = storage_step(max(abs(x) for p in (*first, *second) for x in p))
    return all(abs(x - y) <= step for p, q in zip(first, second) for x, y in zip(p, q))


def signed_double_area(uv, tri):
    a, b, c = (uv[i] for i in tri)
    return (b[0]-a[0]) * (c[1]-a[1]) - (b[1]-a[1]) * (c[0]-a[0])


def score_chart(xyz, triangles, uv, *, track_pairs=True):
    rows = ((0, i, tuple(xyz[j] for j in tri), tuple(uv[j] for j in tri)) for i, tri in enumerate(triangles))
    return measure_uv_quality(rows, track_pairs=track_pairs)[0]


def comparison_triangulations(xyz, triangles, faces):
    """Separate short- and long-diagonal charts for strictly convex source quads.

    Preserve other triangles, including any partial pair in a reduced solve.
    The actual loop tessellation still needs its own quality check.
    """
    def key(tri):
        a, b, c = tri
        return min((a, b, c), (b, c, a), (c, a, b))

    def admissible(tri, normal):
        p, q, r = (xyz[i] for i in tri)
        return source_area((p, q, r)) and dot(normal, cross(subtract(q, p), subtract(r, p))) > 0.

    index = defaultdict(list)
    for i, tri in enumerate(triangles):
        index[key(tri)].append(i)
    short, long = list(triangles), list(triangles)
    changed = False
    for face in faces:
        if len(face) != 4:
            continue
        # Geometry breaks equal-length ties independently of face start and site IDs.
        k = min(range(4), key=lambda j: xyz[face[j]])
        a, b, c, d = face[k:] + face[:k]
        turns = ((a, b, c), (b, c, d), (c, d, a), (d, a, b))
        rows = [(j, i) for j, tri in enumerate(turns) for i in index.get(key(tri), ())]
        if len(rows) != 2 or rows[1][0] - rows[0][0] != 2:
            continue
        ac, bd = subtract(xyz[c], xyz[a]), subtract(xyz[d], xyz[b])
        normal = cross(ac, bd)
        if not all(admissible(tri, normal) for tri in turns):
            continue
        i, j = sorted(i for _, i in rows)
        first, second = (short, long) if dot(ac, ac) <= dot(bd, bd) else (long, short)
        first[i], first[j] = turns[::2]
        second[i], second[j] = turns[1::2]
        changed = True
    return (tuple(short), tuple(long)) if changed else ()


def preserves_overlap(tris, uv, trial, before, after, *, strict=False):
    """Removing many small crossings cannot pay for a larger total overlap."""
    if not after.overlaps:
        return True
    if not after.overlap_pairs <= before.overlap_pairs:
        return False
    changed = {k for k, tri in enumerate(tris) if any(uv[i] != trial[i] for i in tri)}
    old, new = (tuple(p for p in q.overlap_pairs if not changed.isdisjoint(p))
                for q in (before, after))
    start, end = overlap_area(tris, uv, old), overlap_area(tris, trial, new)
    return end < start if strict else end <= start


def source_area(xyz):
    """Double area in the source metric, zero for a degenerate triangle."""
    return _source_metric(xyz)[0]


def _source_metric(xyz):
    x, y = subtract(xyz[1], xyz[0]), subtract(xyz[2], xyz[0])
    z = subtract(xyz[2], xyz[1])
    area = length(cross(x, y))
    span2 = max(dot(x, x), dot(y, y), dot(z, z))
    return (area if area > _RELATIVE_EPS * span2 else 0.), span2


def bank_step(points, triangles, uv, site, goal, limit, margin) -> float:
    """Fraction of the segment to goal inside every incident stretch disk."""
    x, y = uv[site]
    u, v = goal[0] - x, goal[1] - y
    aa = u*u + v*v
    if not aa or limit <= 1. or margin < 0. or not all(map(isfinite, (aa, limit, margin))):
        return 0.
    step = 1.
    for tri in triangles:
        n = tri.index(site)
        a, b = tri[n-2], tri[n-1]
        edge = subtract(points[b], points[a])
        area = source_area((points[a], points[b], points[site]))
        if not area:
            return 0.
        base = dot(edge, edge)
        foot = dot(edge, subtract(points[site], points[a])) / base
        height = area / base
        dx, dy = uv[b][0] - uv[a][0], uv[b][1] - uv[a][1]
        # In units of the fixed base, condition <= K and positive winding
        # place the apex in a disk above its projected source foot.
        rise = height * (limit + 1/limit) / 2
        radius = hypot(dx, dy) * height * (limit - 1/limit) / 2 - margin
        px = x - uv[a][0] - foot*dx + rise*dy
        py = y - uv[a][1] - foot*dy - rise*dx
        distance = hypot(px, py)
        if radius <= 0. or distance > radius:
            return 0.
        bb = u*px + v*py
        slack = (radius - distance) * (radius + distance)
        root = sqrt(bb*bb + aa*slack)
        # Rationalize the outward exit near the boundary.
        step = min(step, slack / (root + bb) if bb > 0. else (root - bb) / aa)
    return step


def overlap_area(tris, uv, pairs) -> float:
    """Sum UV intersection areas over the supplied pairs of triangle indices."""
    def turn(a, b, p):
        return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0])

    def triangle(i):
        points = sorted(uv[k] for k in tris[i])
        signed = turn(*points)
        return abs(signed), points if signed >= 0 else points[::-1]

    def intersection(i, j):
        # Clip the smaller triangle in local coordinates. Canonical vertex
        # and triangle order keep roundoff independent of winding and ids.
        (area, subject), (_, clip) = sorted((triangle(i), triangle(j)))
        if not area:
            return 0.
        x, y = subject[0]
        poly = [(u - x, v - y) for u, v in subject]
        clip = [(u - x, v - y) for u, v in clip]
        for k, b in enumerate(clip):
            a = clip[k - 1]
            kept = []
            p = poly[-1]
            dp = turn(a, b, p)
            for q in poly:
                dq = turn(a, b, q)
                if dp < 0 < dq or dq < 0 < dp:
                    t = dp / (dp - dq)
                    kept.append((p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])))
                if dq >= 0:
                    kept.append(q)
                p, dp = q, dq
            if len(kept) < 3:
                return 0.
            poly = kept
        return abs(fsum(turn(poly[0], p, q) for p, q in zip(poly[1:], poly[2:]))) / 2

    return fsum(intersection(i, j) for i, j in pairs)


def edge_uses(faces):
    """Source edge uses in flat corner order, reusable across candidate UV maps."""
    uses = defaultdict(list)
    offset = 0
    for face in faces:
        for k, a in enumerate(face):
            b = face[k - 1]
            i, j = offset + k, offset + (k - 1) % len(face)
            uses[min(a, b), max(a, b)].append((i, j) if a < b else (j, i))
        offset += len(face)
    return offset, uses


def edge_sites(size, uses, uv):
    """Only a continuous two-sided edge joins fans. Retest both ends after each move."""
    if size != len(uv):
        raise ValueError("UV_SITE_CORNER_COUNT")

    def linked():
        for (u, v), sides in uses.items():
            if u == v or len(sides) != 2:
                continue
            (a, b), (c, d) = sides
            if tuple(uv[a]) == tuple(uv[c]) and tuple(uv[b]) == tuple(uv[d]):
                yield a, c
                yield b, d

    return merge_sites(range(size), linked())


def uv_sites(faces, uv):
    return edge_sites(*edge_uses(faces), uv)


def strip_grid(faces, rails, order=None) -> tuple[tuple[int, ...], ...]:
    """Prove a complete quad grid between two supplied boundary rails.

    Rows follow the first rail's face winding. A cell between (a, b) and
    (d, c) therefore has cycle (a, b, c, d). No tessellation edges enter.
    The first rail is the one whose head comes first: by the vertex itself
    (its source row), or by order where the vertices are names.
    """
    width, odd = divmod(len(rails), 2)
    if odd or not width or not faces or len(faces) % width:
        return ()
    across = {}
    for face in faces:
        if len(face) != 4 or len(set(face)) != 4:
            return ()
        for i, a in enumerate(face):
            edge = a, face[(i + 1) % 4]
            if edge in across:
                return ()
            across[edge] = face[i - 1], face[i - 2]

    along = {}
    for a, b in rails:
        if ((a, b) in across) == ((b, a) in across):
            return ()  # missing edge or interior edge
        if (b, a) in across:
            a, b = b, a
        if a in along:
            return ()
        along[a] = b
    heads = along.keys() - set(along.values())
    if len(heads) != 2:
        return ()
    first = [min(heads, key=order)]
    for _ in range(width):
        if first[-1] not in along:
            return ()
        first.append(along.pop(first[-1]))

    rows = [tuple(first)]
    seen = set(first)
    if len(seen) != len(first):
        return ()
    for _ in range(len(faces) // width):
        row = []
        for edge in zip(rows[-1], rows[-1][1:]):
            if edge not in across:
                return ()
            a, b = across[edge]
            if row and row[-1] != a:
                return ()
            if not row:
                row.append(a)
            row.append(b)
        if len(set(row)) != len(row) or seen.intersection(row):
            return ()
        seen.update(row)
        rows.append(tuple(row))
    if along != dict(zip(rows[-1][1:], rows[-1])):
        return ()
    return tuple(rows)


def _p95(stretches):
    return stretches[int(0.95 * len(stretches))] if stretches else 0.0


@dataclass(frozen=True)
class StretchReport:
    """Readback only. Areas in local mesh units squared, excluding maps without a Jacobian."""
    source_area: float
    stretch_area_p95: float
    stretch_count_over_1_3: int
    stretch_area_over_1_3: float
    stretch_count_over_2: int
    stretch_area_over_2: float
    worst_loop_triangle: int
    worst_loops: tuple[int, int, int]
    worst_source_area: float
    worst_source_altitude: float
    worst_source_height_ratio: float
    worst_source_sliver: bool
    stretch_warning: str | None
    stretch_budget_reason: str | None


def _stretch_report(samples, p95, peak):
    # The upper percentile agrees with _p95 when triangles have equal area.
    total = fsum(area for _, area, _ in samples)
    above = 0.
    for weighted, area, _ in sorted(samples, reverse=True):
        above += area
        if above >= total * .05:
            break
    high = [(area, sliver) for s, area, sliver in samples if s > _GUIDE_P95]
    extreme = [area for s, area, _ in samples if s > _GUIDE_MAX]
    warning = None
    if weighted > _GUIDE_P95:
        warning = "STRETCH_AREA_P95"
    elif p95 > _GUIDE_P95 or extreme:
        warning = "STRETCH_SOURCE_SLIVERS" if all(s for _, s in high) else "STRETCH_LOCAL"
    triangle, loops, area, span2 = peak
    reason = "P95" if p95 > _GUIDE_P95 else "MAX_ONLY" if extreme else None
    return StretchReport(total, weighted, len(high), fsum(a for a, _ in high), len(extreme), fsum(extreme),
                         triangle, loops, area / 2, area / sqrt(span2), area / span2,
                         area / span2 <= _SLIVER_HEIGHT_RATIO, warning, reason)


@dataclass(frozen=True)
class IslandQuality:
    triangle_count: int
    source_degenerate: int
    flipped: int
    collapsed: int
    overlaps: int
    invalid_faces: frozenset[_Id]
    stretch_p95: float
    stretch_max: float
    stretches: tuple[float, ...] = field(repr=False, compare=False, default=())
    overlap_pairs: frozenset[frozenset[_Id]] = field(repr=False, compare=False, default=frozenset())
    worst_face: _Id | None = field(repr=False, compare=False, default=None)
    stretch_report: StretchReport | None = field(repr=False, compare=False, default=None)
    cell_stretch: tuple[float, ...] = field(repr=False, compare=False, default=())
    # Not collapsed: thinner than the float32 step and no taller in the source. Valid, without a stretch sample.
    unresolved: int = 0

    @property
    def exceeds_guide_budget(self) -> bool:
        return self.stretch_p95 > _GUIDE_P95 or self.stretch_max > _GUIDE_MAX

    def improves_wall(self, previous: Iterable[IslandQuality]) -> bool:
        """Only overlaps within a patch of this very fill may survive refinement."""
        parts = tuple(previous)
        if (self.source_degenerate or self.flipped or self.collapsed
                or self.triangle_count != sum(p.triangle_count for p in parts)):
            return False
        if self.valid:
            return True
        # Per-patch measurement excludes cross-patch pairs even when they
        # already overlapped in the raw Conformal fill of this quilt.
        return bool(self.overlap_pairs and self.overlaps < sum(p.overlaps for p in parts)
                    and self.overlap_pairs <= frozenset().union(*(p.overlap_pairs for p in parts))
                    and all(len(p.stretches) == p.triangle_count for p in parts)
                    and self.stretch_p95 <= _p95(sorted(s for p in parts for s in p.stretches)))

    @property
    def valid(self) -> bool:
        return not self.invalid_faces


def measure_uv_quality(triangles: Iterable[_Triangle | _LoopTriangle], *, track_pairs=False) -> dict[_Id, IslandQuality]:
    """Rows are (island id, face UID, three XYZ, three UV) in matching loop order.

    Append the mesh triangle index and loop indices for a final area report.
    Stretch is sigma_max / sigma_min for nondegenerate maps (1 for a similarity,
    0 when no samples). Overlaps count triangle pairs, including containment.
    """
    islands = defaultdict(list)
    for row in triangles:
        island, face, xyz, uv = row[:4]
        if len(xyz) != 3 or len(uv) != 3 or any(
            len(p) != size or not all(map(isfinite, p))
            for group, size in ((xyz, 3), (uv, 2)) for p in group
        ):
            raise ValueError(f"Invalid loop triangle coordinates on face {face} of island {island}")
        islands[island].append(row)
    return {island: _measure(rows, track_pairs) for island, rows in islands.items()}


def _measure(rows, track_pairs) -> IslandQuality:
    source_degenerate = flipped = collapsed = unresolved = 0
    kept = source = 0.
    thin, invalid = [], set()
    stretches, boxes = [], []
    peak, worst = 0., None
    samples, location = [], None
    readback = len(rows[0]) == 6
    for row in rows:
        if readback:
            _, face, xyz, uv, index, loops = row
        else:
            _, face, xyz, uv = row
        area, span2 = _source_metric(xyz)
        if not area:
            source_degenerate += 1
            continue
        x, y = subtract(xyz[1], xyz[0]), subtract(xyz[2], xyz[0])
        u, v = zip(*uv)
        box = (min(u), max(u)), (min(v), max(v)), face, uv
        a, b = u[1] - u[0], v[1] - v[0]
        c, d = u[2] - u[0], v[2] - v[0]
        signed = a * d - b * c
        edges = hypot(a, b), hypot(c, d), hypot(a - c, b - d)
        # The tip opposite the longest UV edge: edges[0] lies opposite vertex 2, edges[2] opposite vertex 0.
        run = max(edges)
        k = 2 - edges.index(run)
        # Three coincident UV points have no step across: any source height collapses.
        step = storage_height(uv, k) if run else 0.
        if abs(signed) <= step * run:
            height = area / length(subtract(xyz[k - 1], xyz[k - 2]))
            thin.append((box, min(edges), height, abs(signed) / run if run else 0., step, storage_height(xyz, k)))
            continue
        kept += abs(signed)
        source += area
        if signed < 0:
            flipped += 1
            invalid.add(face)
        # Jacobian in an orthonormal source frame aligned with the first edge.
        # sigma_max * sigma_min = |det J|, avoiding subtraction of near equals.
        base = length(x)
        projection, height = dot(x, y) / base, area / base
        a, b = a / base, b / base
        c, d = (c - a * projection) / height, (d - b * projection) / height
        sigma = (hypot(a + d, b - c) + hypot(a - d, b + c)) / 2
        stretches.append(max(1.0, sigma * sigma * area / abs(signed)))
        if readback:
            samples.append((stretches[-1], area / 2, area / span2 <= _SLIVER_HEIGHT_RATIO))
        if stretches[-1] > peak:
            peak, worst = stretches[-1], face
            if readback:
                location = index, loops, area, span2
        boxes.append((*box, min(edges)))

    # A UV height within its own float32 step is judged once the chart's density is known: COLLAPSED_UV when the
    # stored height is below the source's request rounded to the nearest step, unresolved when it keeps that
    # rounding or the source lies within its own float32 half widths.
    density = sqrt(kept / source) if source else None
    for box, shortest, height, stored, step, rounded in thin:
        # Storage keeps a request as the nearest whole number of steps, a half step rounding up.
        if height <= rounded or (density is not None and step
                                 and (height * density + step / 2) // step * step <= stored):
            unresolved += 1
            # A valid thin triangle still covers its neighbours; one without an edge covers nothing.
            if shortest:
                boxes.append((*box, shortest))
        else:
            collapsed += 1
            invalid.add(box[2])
    pairs = set()
    overlaps = 0
    for first, second in _overlapping_faces(boxes):
        overlaps += 1
        if track_pairs:
            pairs.add(frozenset((first, second)))
        invalid.update((first, second))
    # Chart comparisons also need the association with actual triangle slots.
    cells = tuple(stretches) if track_pairs and len(rows) == len(stretches) else ()
    stretches.sort()
    return IslandQuality(
        len(rows), source_degenerate, flipped, collapsed, overlaps, frozenset(invalid),
        _p95(stretches), peak, tuple(stretches), frozenset(pairs), worst,
        _stretch_report(samples, _p95(stretches), location) if samples else None, cells, unresolved,
    )


def _overlapping_faces(boxes):
    if len(boxes) < 2:
        return

    # Sweep the axis on which the triangles occupy the least relative space.
    def coverage(axis):
        spans = [box[axis] for box in boxes]
        return sum(b - a for a, b in spans) / (max(b for _, b in spans) - min(a for a, _ in spans))

    axis = min((0, 1), key=coverage)
    boxes.sort(key=lambda box: box[axis][0])
    for i, first in enumerate(boxes):
        low, high = first[1 - axis]
        for j in range(i + 1, len(boxes)):
            second = boxes[j]
            if second[axis][0] >= first[axis][1]:
                break
            if second[1 - axis][0] >= high or second[1 - axis][1] <= low:
                continue
            # The shared SAT uses an absolute edge epsilon. Work in units of
            # the shorter edge so its result is independent of the UV scale.
            size = min(first[4], second[4])
            x, y = max(first[0][0], second[0][0]), max(first[1][0], second[1][0])

            def local(points):
                return tuple(((u - x) / size, (v - y) / size) for u, v in points)

            p, q = local(first[3]), local(second[3])
            # A long shared diagonal of thin triangles can project several rounding units of the
            # local coordinates apart even though both endpoints match exactly.
            if _triangles_overlap(p, q, 8 * ulp(max(abs(t) for point in p + q for t in point))):
                yield first[2], second[2]
