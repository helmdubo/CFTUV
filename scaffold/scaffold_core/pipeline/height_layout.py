"""
Layer: pipeline

Rules:
- Apply the optional height convention to completed UV charts, after G5.
- Use one datum for the selection and one direct similarity per quilt.
- Never change a solve, pack the charts, or infer a seam from UV proximity.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass
from math import cos, fsum, hypot, isfinite, radians
from struct import error as StructError
from typing import Callable

from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_2_geometry.measures import dot, float32_radius, length, normalize, scale as times, subtract
from scaffold_core.layer_3_relations.roundoff import roundoff_match
from scaffold_core.layer_5_runtime.pins import AXIS_PARALLEL_TOLERANCE, SolveResult
from scaffold_core.layer_5_runtime.strip_development import DEVELOPED_FRAME
from scaffold_core.layer_5_runtime.uv_quality import closed, stored_uv


_UP = (0., 0., 1.)
_PARALLEL = cos(radians(0.1))
_SEARCH_CONE = cos(radians(45)) - 1e-8


@dataclass(frozen=True)
class HeightLayout:
    """Fill guides and placement read the same axis. Placement reads the completed charts."""

    place: Callable
    axis_edges: frozenset[tuple[str, int, int]]
    measure: Callable
    mesh_scale: float | None = None  # UV units per object-space unit.

    def __call__(self, uv):
        return self.place(uv)


def _along(part, whole):
    """An edge runs along an axis if its part on the axis is all of its length."""
    return part > 1e-9 and part >= _PARALLEL * whole


def _upright(a, b, points, heights):
    return _along(abs(heights[b] - heights[a]), length(subtract(points[b], points[a])))


def _geometry(source, matrix_world):
    try:
        matrix = tuple(tuple(float(v) for v in row) for row in matrix_world)
        if (len(matrix) != 4 or any(len(row) != 4 or not all(map(isfinite, row)) for row in matrix)
                or matrix[3] != (0., 0., 0., 1.)):
            raise ValueError
    except (TypeError, OverflowError, ValueError) as exc:
        raise ValueError("HEIGHT_INVALID_TRANSFORM") from exc

    # G5 uses object-space lengths. A single similarity cannot compensate for shear.
    basis = tuple(zip(*(row[:3] for row in matrix[:3])))
    unit = length(basis[0])
    if not isfinite(unit) or unit < 1e-12:
        raise ValueError("HEIGHT_INVALID_TRANSFORM")
    if any(abs(dot(a, b) / unit**2 - (i == j)) > 1e-5
           for i, a in enumerate(basis) for j, b in enumerate(basis)):
        raise ValueError("HEIGHT_NON_UNIFORM_TRANSFORM")

    if not source.selected_face_ids:
        raise ValueError("HEIGHT_EMPTY_SELECTION")
    faces = {fid: tuple(source.faces[fid].vertex_ids) for fid in source.selected_face_ids}
    # Keep the common translation separate so a distant object loses no local detail.
    points = {vid: tuple(dot(row, source.vertices[vid].position) for row in matrix[:3])
              for vid in {vid for face in faces.values() for vid in face}}
    if not points or any(not all(map(isfinite, p)) for p in points.values()):
        raise ValueError("HEIGHT_INVALID_GEOMETRY")
    return faces, points, tuple(row[3] for row in matrix[:3]), unit


def _axis(faces, points, mode, up):
    if len(up) != 3 or not all(map(isfinite, up)) or not isfinite(length(up)) or not any(normalize(up)):
        raise ValueError("HEIGHT_INVALID_UP")
    up = normalize(up)
    if mode == "WORLD":
        return up, []
    if mode != "NEAREST":
        raise ValueError("HEIGHT_INVALID_MODE")

    # One vote per physical edge, weighted by its length along the requested
    # axis. Group near-parallel directions, irrespective of winding and edge splits.
    edges = {tuple(sorted((a, b))) for vs in faces.values() for a, b in zip(vs, vs[1:] + vs[:1])}
    groups = defaultdict(list)
    for a, b in sorted(edges):
        delta = subtract(points[b], points[a])
        if dot(delta, up) < 0:
            delta = times(delta, -1)
        direction = normalize(delta)
        if dot(direction, up) >= _SEARCH_CONE:
            groups[tuple(round(x, 3) for x in direction)].append(delta)
    votes = []
    for members in groups.values():
        # A few tapered edges close to a dominant axis should not tilt the other storeys.
        votes.append((fsum(dot(d, up) for d in members), members))
    if not votes:
        return up, ["HEIGHT_AXIS_NO_SUPPORT"]
    votes.sort(key=lambda item: -item[0])
    weight, members = votes[0]
    directions = [(normalize(d), length(d)) for d in members]
    best = normalize(tuple(_median([(d[k], w) for d, w in directions]) for k in range(3)))
    if dot(best, up) < _SEARCH_CONE + 1e-7 or any(
            score >= 0.95 * weight and dot(best, normalize(other[0])) < _PARALLEL for score, other in votes[1:]):
        return up, ["HEIGHT_AXIS_AMBIGUOUS"]
    return best, []


def resolve_height_axis(source: SourceMeshSnapshot, *, mode, matrix_world, up=_UP):
    """Use the same selection-wide direction when choosing a cut before solving."""
    faces, points, _, _ = _geometry(source, matrix_world)
    return _axis(faces, points, mode, up)[0]


def _median(samples):
    remaining = fsum(weight for _, weight in samples) * 0.5
    for value, weight in sorted(samples):
        remaining -= weight
        if remaining <= 0:
            return value
    return value


def _inclined_edges(faces, heights, uv, ratio, moved):
    # A wall can be cut entirely on diagonals. Accept its height gradient only
    # if a rigid rotation alone can describe the height of every corner.
    pts = [(x, y, heights[v]) for fid, vs in faces.items() for (x, y), v in zip(uv[fid], vs) if (fid, v) not in moved]
    x0, y0, z0 = (fsum(col) / len(pts) for col in zip(*pts))
    if max(abs(z - z0) for x, y, z in pts) <= 1e-6:
        return None
    centred = [(x - x0, y - y0, z - z0) for x, y, z in pts]
    xx, yy, xy, xz, yz = (fsum(pt[i] * pt[j] for pt in centred)
                           for i, j in ((0, 0), (1, 1), (0, 1), (0, 2), (1, 2)))
    det = xx * yy - xy * xy
    if det <= 1e-10 * xx * yy:
        return None
    a, b = (xz * yy - yz * xy) / det, (yz * xx - xz * xy) / det
    size = hypot(a, b)
    if abs(size - ratio) > 1e-4 * ratio:
        return None
    dx, dy = a * ratio / size, b * ratio / size
    if all(abs(dx * x + dy * y - z) <= 1e-4 for x, y, z in centred):
        return dx, dy, z0 - dx * x0 - dy * y0, None
    return None


def _descending_rows(faces, heights, uv, ratio):
    """The sign is known only if successive solved rows have disjoint height ranges."""
    rows = defaultdict(list)
    for fid, vs in faces.items():
        levels = [v for _, v in uv[fid]]
        if len(vs) != 4 or sum(a == b for a, b in zip(levels, levels[1:] + levels[:1])) != 2:
            return False
        if levels[0] == levels[2] or levels[1] == levels[3]:
            return False
        for vid, v in zip(vs, levels):
            rows[v].append(heights[vid])
    order = sorted(rows)
    return (len(order) >= 3
            and min(rows[order[0]]) - max(rows[order[-1]]) >= _SEARCH_CONE * ratio * (order[-1] - order[0])
            and all(min(rows[a]) > max(rows[b]) for a, b in zip(order, order[1:])))


def _descending_cut(source, faces, cuts, heights, uv):
    """Only the selected cut has two sides in this development. Rim cuts have one."""
    sides = defaultdict(list)
    for fid, vs in faces.items():
        for i, edge in enumerate(source.faces[fid].edge_ids):
            if edge in cuts:
                j = (i + 1) % len(vs)
                dz = heights[vs[j]] - heights[vs[i]]
                dv = uv[fid][j][1] - uv[fid][i][1]
                sides[edge].append(dz * dv < 0)
    shared = [pair for pair in sides.values() if len(pair) > 1]
    return shared == [[True, True]]


def _transverse_rise(faces, points, heights, uv, limits):
    """Every edge along U, on both halves of the chart, must run uphill the same way."""
    if limits[0] == limits[1]:
        return None
    sides, signs, middle = set(), set(), sum(limits) / 2
    for fid, vertices in faces.items():
        row = uv[fid]
        for i, b in enumerate(vertices):
            x, y = row[i - 1]
            u, v = row[i]
            if not _along(abs(u - x), hypot(u - x, v - y)):  # the far rail of a developed strip is not at one V
                continue
            a = vertices[i - 1]
            dz = heights[b] - heights[a]
            if not dz or abs(dz) <= _SEARCH_CONE * length(subtract(points[b], points[a])):
                return None
            sides.add(y > middle)
            signs.add(1 if dz * (u - x) > 0 else -1)
    return signs.pop() if len(sides) == 2 and len(signs) == 1 else None


def moved_corners(source, result, edges, quilts):
    """The corners of these quilts, by face and vertex, that a line on these edges moves: they do not say how a quilt stands."""
    on, owner = Counter(v for edge in edges for v in source.edges[edge].vertex_ids), result.patch_by_source_face
    slid = {(s.patch_id, s.vertex_id) for quilt in result.constraints for run in quilt.runs for s in run.stations
            if s and max(on[run.start.source_vertex_id], on[run.end.source_vertex_id]) > 1}
    kept = {(p.patch_id, p.vertex_id) for p in result.vertices if on[p.source_vertex_id] < 2} - slid
    return {(f, v) for (f, v), corner in result.vertex_by_face_corner.items()
            if result.assembly.island_by_patch_id[owner[f]] in quilts and (owner[f], corner) not in kept}


def _placement(faces, points, heights, uv, ratio, *, profile=False, descending_cut=False, moved=frozenset()):
    # True upright segments are anchors. A small skew in one window opening
    # must not tilt a whole facade: use length-weighted medians, not a mean.
    anchors = []
    for fid, vs in faces.items():
        pts = uv[fid]
        for i, b in enumerate(vs):
            a = vs[i - 1]
            dz = heights[b] - heights[a]
            if not _upright(a, b, points, heights):
                continue
            x, y = pts[i - 1]
            u, v = pts[i]
            size = hypot(u - x, v - y)
            if size > 1e-12:
                sign = 1 if dz > 0 else -1
                anchors.append(((u - x) * sign / size, (v - y) * sign / size, abs(dz), (fid, a), (fid, b), (x, y), (u, v)))
    if still := [r for r in anchors if moved.isdisjoint(r[3:5])]:
        dx, dy = (_median([(r[k], r[2]) for r in still]) for k in (0, 1))
        magnitude = hypot(dx, dy)
        if magnitude > 0.5:
            dx, dy = dx * ratio / magnitude, dy * ratio / magnitude
            offset = _median([(heights[vid] - (dx * x + dy * y), weight)
                              for _, _, weight, a, b, p, q in anchors for (f, vid), (x, y) in ((a, p), (b, q)) if (f, vid) not in moved])
            return dx, dy, offset, None

    elif fit := _inclined_edges(faces, heights, uv, ratio, moved):
        return fit

    # A floor has no in-plane height direction. Keep its shape and orientation.
    vs = [vid for face in faces.values() for vid in face]
    values = [v for fid in faces for u, v in uv[fid]]
    datum = (min(heights[v] for v in vs) + max(heights[v] for v in vs)) / 2
    if not anchors and (descending_cut or (profile and _descending_rows(faces, heights, uv, ratio))):
        # A tapered strip can prove its up direction without an isometric
        # height fit. Turn both axes together and keep the centred datum.
        return 0., -ratio, datum + (min(values) + max(values)) * ratio / 2, "HEIGHT_STRIP_TURNED"
    if not anchors and not profile:
        sign = _transverse_rise(faces, points, heights, uv, (min(values), max(values)))
        if sign:
            levels = [sign * ratio * u for fid in faces for u, _ in uv[fid]]
            return sign * ratio, 0., datum - (min(levels) + max(levels)) / 2, "HEIGHT_SIDES_TURNED"
    reason = "HEIGHT_DIRECTION_AMBIGUOUS" if anchors else "HEIGHT_NO_UPRIGHT_EDGE"
    return 0., ratio, datum - (min(values) + max(values)) * ratio / 2, reason


def _f32(row):
    try:
        return tuple(map(stored_uv, row))
    except OverflowError as exc:
        raise ValueError("HEIGHT_UV_OUT_OF_RANGE") from exc


def visible_residual(distance, scale):
    """More than a millimetre of the mesh. It is only named, it decides nothing."""
    return distance > 1e-3 * scale


def _area(row):
    x, y = row[0]
    return fsum((u - x) * (b - y) - (v - y) * (a - x)
                for (u, v), (a, b) in zip(row[1:], row[2:]))


def _edge_keys(faces, before, after):
    # Blender stores float32, even for a chart near a very distant datum.
    # Compare each side to its input so an old degeneracy is not a new failure.
    keys = {}
    for fid, vs in faces.items():
        row, old = after[fid], before[fid]
        area, previous = _area(row), _area(old)
        if not area and previous:
            raise ValueError(f"HEIGHT_UV_AREA_LOST {fid}")
        if area * previous < 0:
            raise ValueError(f"HEIGHT_UV_WINDING_REVERSED {fid}")
        for i, b in enumerate(vs):
            j = i - 1
            if row[j] == row[i] and old[j] != old[i]:
                raise ValueError(f"HEIGHT_UV_EDGE_LOST {fid}")
            m, n = (j, i) if vs[j] < b else (i, j)
            key = vs[m], vs[n], row[m], row[n]
            # A quilt may loop back to a cut of its own. A deterministic
            # similarity cannot split equal inputs, but rounding can join two.
            if not closed(keys.setdefault(key, (old[m], old[n])), (old[m], old[n])):
                raise ValueError(f"HEIGHT_UV_CUT_LOST {fid}")
    return keys.keys()


def _belt_placement(anchors, chart, patches, uv, heights, unit, placement):
    # A cut can give the same source vertex two UVs. Only its named patch counts.
    corners = {(patch, v): None for patch, a, b in anchors for v in (a, b)}
    for fid, vs in chart.items():
        for v, point in zip(vs, uv[fid]):
            key = patches[fid], v
            if key in corners:
                if corners[key] is not None and corners[key] != tuple(point):
                    raise ValueError("BELT_HEIGHT_AMBIGUOUS_CORNER")
                corners[key] = tuple(point)
    if None in corners.values():
        raise ValueError("BELT_HEIGHT_MISSING_CORNER")

    directions, samples = [], []
    for patch, a, b in anchors:
        (x, y), (u, v) = _f32((corners[patch, a], corners[patch, b]))
        dz = heights[b] - heights[a]
        size = hypot(u - x, v - y)
        if abs(dz) <= 1e-9 or size <= 1e-12:
            raise ValueError("BELT_HEIGHT_DEGENERATE")
        sign = 1 if dz > 0 else -1
        directions.append((sign * (u - x) / size, sign * (v - y) / size))
        samples.extend(((x, y, heights[a]), (u, v, heights[b])))

    dx, dy, _, reason = placement
    if not reason:
        if any(dx * x + dy * y <= 0 for x, y in directions):
            raise ValueError("BELT_HEIGHT_CONFLICT")
        return placement
    dx, dy = map(fsum, zip(*directions))
    size = hypot(dx, dy)
    if (reason == "HEIGHT_DIRECTION_AMBIGUOUS" or size <= 1e-12
            or any(dx * x + dy * y < _SEARCH_CONE * size for x, y in directions)):
        raise ValueError("BELT_HEIGHT_AMBIGUOUS_DIRECTION")
    dx, dy = dx * unit / size, dy * unit / size
    offset = fsum(z - dx * x - dy * y for x, y, z in samples) / len(samples)
    return dx, dy, offset, None


def _band_placement(edge_ids, source, chart, uv, points, heights, unit):
    """Fit one unoriented axis to the sewn longitudinal supports, never to a single patch."""
    wanted = set(edge_ids)
    vectors, samples, radii = {}, [], []
    for fid in chart:
        for i, edge in enumerate(source.faces[fid].edge_ids):
            if edge not in wanted or edge in vectors:
                continue
            vs = chart[fid]
            j = (i + 1) % len(vs)
            a, b = vs[i], vs[j]
            x, y = uv[fid][i]
            u, v = uv[fid][j]
            size = hypot(u - x, v - y)
            if size <= 1e-12:
                raise ValueError("SLOPE_BAND_DEGENERATE")
            delta = subtract(points[b], points[a])
            radii.extend(float32_radius(source.vertices[k].position) for k in (a, b))
            vectors[edge] = ((u - x) / size, (v - y) / size, delta)
            samples.append((length(delta), (x + u) / 2, (y + v) / 2, (heights[a] + heights[b]) / 2))
    if len(wanted) < 2 or vectors.keys() != wanted:
        raise ValueError("SLOPE_BAND_MISSING_SUPPORT")
    # Opposed slopes have no single uphill sign. Orient the common line by
    # the dominant component of the traverse across the crest.
    dx, dy, _ = vectors[edge_ids[0]]
    traverse = []
    for x, y, delta in vectors.values():
        if abs(dx * y - dy * x) > AXIS_PARALLEL_TOLERANCE:
            raise ValueError("SLOPE_BAND_DIVERGENT_AXES")
        traverse.append(times(delta, 1 if dx * x + dy * y > 0 else -1))
    components = tuple(map(fsum, zip(*traverse)))
    peak = max(map(abs, components))
    if not peak:
        raise ValueError("SLOPE_BAND_NO_TRAVERSE")
    # Compare both component magnitudes against the same peak, in X, Y, Z order.
    error = hypot(unit, unit) * fsum(radii) / peak
    direction = next(v for v in components if roundoff_match((peak - abs(v)) / peak, error))
    factor = unit if direction > 0 else -unit
    dx, dy = dx * factor, dy * factor
    # Integrate the residual along each support, independent of tessellation.
    offset = fsum(w * (z - dx * x - dy * y) for w, x, y, z in samples) / fsum(s[0] for s in samples)
    return dx, dy, offset, "SLOPE_BAND_ALIGNED"


def _reverse_tied_supports(snapshot, source, chart, uv, points, heights, unit):
    """Only choose the sign of U, by the same world traverse as a band."""
    measured = []
    for r in snapshot.runs:
        if not r.line_id or r.issues or r.released_kind:
            continue
        if (r.kind == "SHARED_B" and r.delta_a_available) or (r.kind == "SHARED_A" and r.delta_b_available):
            radius = fsum(float32_radius(source.vertices[e.source_vertex_id].position) for e in (r.start, r.end))
            measured.append((abs(r.delta_a if r.kind == "SHARED_B" else r.delta_b), radius, r))
    longest, error = max(((size, radius) for size, radius, _ in measured), default=(0., 0.))
    tied = [r for size, radius, r in measured
            if size and roundoff_match((longest - size) / longest, (error + radius) / longest)]
    if len({r.line_id for r in tied}) < 2 or any(r.kind != "SHARED_B" for r in tied):
        return False
    edges = tuple(edge for r in tied for edge in r.source_edge_ids)
    try:
        dx, dy, _, _ = _band_placement(edges, source, chart, uv, points, heights, unit)
    except ValueError:
        return False  # No common traverse survived the fill.
    return dx < 0 and abs(dy) <= unit * AXIS_PARALLEL_TOLERANCE


def _profile_levels(result, heights):
    """One height datum only where the entire band agrees on the order of its rows."""
    families = defaultdict(dict)
    for snapshot in getattr(result, "constraints", ()):
        reference = getattr(snapshot, "profile_rows", None) or getattr(snapshot, "reference_rows", None)
        if reference:
            family, rows = reference
            families[family][snapshot.island_id] = rows
    levels = {}
    for panels in families.values():
        # A chart excluded by an existing guide leaves an open rim.
        if {rows[0][0] for rows in panels.values()} != {rows[0][-1] for rows in panels.values()}:
            continue
        ranges = []
        for parts in zip(*panels.values()):
            zs = [heights[v] for row in parts for v in row]
            ranges.append((min(zs), max(zs)))
        sign = 1 if ranges[0] < ranges[-1] else -1
        ordered = ranges[::sign]
        if all(a[1] < b[0] for a, b in zip(ordered, ordered[1:])):
            centre = (ordered[0][0] + ordered[-1][1]) / 2
            for island, rows in panels.items():
                levels[island] = rows[0], rows[-1], sign, centre
    return levels


def _profile_placement(level, chart, uv, unit):
    # Turn the chart as a whole. The two rail chords establish the tangent,
    # independently of which upright end segments survived the fill.
    first, last, sign, centre = level
    sites = {v: p for f, vs in chart.items() for v, p in zip(vs, uv[f])}
    (a, b), (c, d) = ((sites[row[0]], sites[row[-1]]) for row in (first, last))
    x, y = ((end - start) + (other_end - other_start)
            for start, end, other_start, other_end in zip(a, b, c, d))
    span = hypot(x, y)
    if not span:
        raise ValueError("HEIGHT_PROFILE_DEGENERATE")
    dx, dy = -sign * unit * y / span, sign * unit * x / span
    offset = centre - fsum(dx * u + dy * v for u, v in (a, b, c, d)) / 4
    return dx, dy, offset, None


def _wall_scales(chart, placed, heights, scale, patch_by_face, pinned):
    """Measure signed V per requested unit at the actual anchors of each wall."""
    samples = defaultdict(set)
    for fid, vertices in chart.items():
        patch = patch_by_face[fid]
        points = samples[patch]
        for vid, (_, v) in zip(vertices, placed[fid]):
            if (patch, vid) in pinned:
                points.add((heights[vid] * scale, v))
    ratios = {}
    for patch, points in samples.items():
        if not points:
            raise ValueError(f"WALL_BELT_NO_ANCHORS {patch}")
        centre = fsum(z for z, v in points) / len(points)
        spread = fsum((z - centre)**2 for z, v in points)
        if not spread:
            raise ValueError(f"WALL_BELT_NO_RISE {patch}")
        mean = fsum(v for z, v in points) / len(points)
        ratios[patch] = fsum((z - centre) * (v - mean) for z, v in points) / spread
    return ratios


def make_height_layout(source: SourceMeshSnapshot, result: SolveResult, *, mode="OFF", matrix_world, scale=1., up=_UP,
                       belt_anchors=(), band_axes=None, wall_islands=()):
    """Return a post-unwrap layout callback. The datum includes the full source selection even for a local cut."""
    if mode == "OFF":
        return None
    if not isfinite(scale) or scale <= 0:
        raise ValueError("HEIGHT_INVALID_SCALE")
    faces, points, translation, unit = _geometry(source, matrix_world)
    # A belt is cut where its witnesses stand against up itself, so its inclined rails do not vote for another axis.
    axis, messages = _axis(faces, points, "WORLD" if belt_anchors else mode, up)

    def uphill(direction):
        """The sign of a direction of the mesh along the axis, 0 when it is another direction."""
        rise = dot(axis, tuple(dot(row[:3], direction) for row in matrix_world[:3]))
        return 0 if abs(rise) < _PARALLEL * unit else 1 if rise > 0 else -1

    local_axis = None
    directions = {c.station_axis for c in getattr(result, "constraints", ()) if getattr(c, "station_axis", None)}
    if len(directions) == 1 and (sign := uphill(*directions)):
        # Use the measured station direction, not the mean of a family
        # which may also contain slightly tapered chains.
        station, = directions
        local_axis = times(station, sign * unit)
        axis, messages = normalize(tuple(sign * dot(row[:3], station) for row in matrix_world[:3])), []
    # Avoid a second projection through a rounded object matrix when
    # the station solver already supplied the direction in source space.
    projected = {v: dot(local_axis, source.vertices[v].position) if local_axis else dot(axis, p)
                 for v, p in points.items()}
    base = min(projected.values())
    heights = {v: h - base for v, h in projected.items()}
    profiles = _profile_levels(result, heights) if not messages else {}
    station_frames = {}
    for snapshot in getattr(result, "constraints", ()):
        direction = getattr(snapshot, "station_axis", None)
        if direction and not messages and (sign := uphill(direction)):
            # One datum per family. A fresh fit per quilt would move
            # the stations to different heights on either bank of a cut.
            dy = sign * unit
            station_frames[snapshot.island_id] = (0., dy, dy * snapshot.station_origin - base, None)
    snapshots = {s.island_id: s for s in getattr(result, "constraints", ())}
    charts = defaultdict(dict)
    for fid, patch in result.patch_by_source_face.items():
        charts[result.assembly.island_by_patch_id[patch]][fid] = faces[fid]
    pinned = {(p.patch_id, p.source_vertex_id) for p in result.vertices
              if p.island_id in wall_islands and p.pinned} if wall_islands else set()
    anchors_by_island, moved = defaultdict(list), set().union(*(
        moved_corners(source, result, line.source_edge_ids, {line.island_id})
        for line in getattr(result, "line_outcomes", ()) if not line.reason))
    if belt_anchors:
        try:
            for p, a, b in belt_anchors:
                anchors_by_island[result.assembly.island_by_patch_id[p]].append((p, a, b))
            for target, anchors in anchors_by_island.items():
                if (target not in charts or len(anchors) != 4
                        or len({frozenset((a, b)) for p, a, b in anchors}) != 4):
                    raise ValueError
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("BELT_HEIGHT_INVALID_ANCHORS") from exc

    def layout(uv):
        raw = uv
        try:
            if (uv.keys() != result.patch_by_source_face.keys()
                    or any(len(pts) != len(faces[fid]) for fid, pts in uv.items())):
                raise ValueError("HEIGHT_INVALID_UV_SCOPE")
            uv = {fid: _f32(row) for fid, row in uv.items()}
        except (ValueError, TypeError, StructError) as exc:
            if belt_anchors:
                raise ValueError("BELT_HEIGHT_INVALID_UV") from exc
            raise
        output, notes, occupied = {}, {}, set()
        for cid, chart in sorted(charts.items()):
            frame = snapshots[cid].frame if cid in snapshots else None
            descending = frame == DEVELOPED_FRAME and _descending_cut(
                source, chart, result.uv_cut_source_edge_ids, heights, uv
            )
            if band_axes and cid in band_axes:
                placement = _band_placement(band_axes[cid], source, chart, uv, points, heights, unit)
            elif cid in station_frames:
                placement = station_frames[cid]
            elif cid in profiles and cid not in anchors_by_island:
                placement = _profile_placement(profiles[cid], chart, uv, unit)
            else:
                placement = _placement(chart, points, heights, uv, unit,
                                       profile=frame == "STRIP", descending_cut=descending, moved=moved)
            transferred = False
            if cid in anchors_by_island:
                transferred = placement[3] is not None
                placement = _belt_placement(anchors_by_island[cid], chart, result.patch_by_source_face, raw,
                                            heights, unit, placement)
            dx, dy, offset, reason = placement
            if (mode == "NEAREST" and frame == "UNFOLDED" and reason == "HEIGHT_NO_UPRIGHT_EDGE"
                    and _reverse_tied_supports(snapshots[cid], source, chart, uv, points, heights, unit)):
                levels = [v for fid in chart for _, v in uv[fid]]
                dy, offset, reason = -dy, offset + dy * (min(levels) + max(levels)), "HEIGHT_SUPPORT_TURNED"
            left = min(dy * x - dx * y for fid in chart for x, y in uv[fid])
            # Independent storeys share U=0. Offset a chart only if otherwise
            # the two sides of a cut would become the same edge in Blender.
            for trial in range(len(occupied) + 1):
                shift = trial / 1024
                placed = {fid: _f32(((dy * x - dx * y - left) * scale + shift,
                                      (dx * x + dy * y + offset) * scale) for x, y in uv[fid])
                          for fid in chart}
                keys = _edge_keys(chart, uv, placed)
                if not occupied.intersection(keys):
                    break
            else:
                raise ValueError("HEIGHT_CUT_COLLISION")
            occupied.update(keys)
            output.update(placed)
            notes[cid] = dict(aligned=not reason, shift_u=shift, reason=reason)
            if cid in profiles and cid not in anchors_by_island and not (band_axes and cid in band_axes):
                notes[cid]["profile_aligned"] = True
            if transferred:
                notes[cid]["belt_aligned"] = True
        return output, measure(output, notes)

    def measure(output, placement):
        """Read the stored stations in the original datum, without placing the charts again."""
        aligned, worst, diagnostics, notes = 0, 0., list(messages), {}
        for cid, entry in placement.items():
            chart = charts[cid]
            row = notes[cid] = dict(entry, max_error=None)
            if cid in anchors_by_island:
                # In the stored frame +V is up. Test each named bank in
                # that frame, with no new fit, rotation or translation.
                _belt_placement(anchors_by_island[cid], chart, result.patch_by_source_face, output,
                                heights, unit, (0., 1., 0., None))
            if band_axes and cid in band_axes:
                dx, dy, _, _ = _band_placement(band_axes[cid], source, chart, output, points, heights, unit)
                if dy <= 0 or abs(dx) > unit * AXIS_PARALLEL_TOLERANCE:
                    raise ValueError(f"SLOPE_BAND_ORIENTATION {cid}")
            if entry["aligned"]:
                aligned += 1
                error = max(abs(v - heights[vid] * scale) for fid, vs in chart.items()
                            for vid, (_, v) in zip(vs, output[fid]))
                row["max_error"] = error
                worst = max(worst, error)
                if visible_residual(error, scale):
                    diagnostics.append(f"HEIGHT_RESIDUAL {cid} {error:.6g}")
                rises = [(heights[b] - heights[vs[i-1]]) * (output[fid][i][1] - output[fid][i-1][1])
                         for fid, vs in chart.items() for i, b in enumerate(vs)
                         if (fid, (i-1) % len(vs), i) in support]
                if rises and min(rises) < 0 < max(rises):
                    diagnostics.append(f"HEIGHT_MIXED_UPRIGHTS {cid}")
            else:
                diagnostics.append(f"{entry['reason']} {cid}")
            if cid in wall_islands:
                row["wall_scales"] = _wall_scales(chart, output, heights, scale, result.patch_by_source_face, pinned)
        return dict(mode=mode, axis=axis, origin=base + dot(axis, translation), scale=scale, aligned=aligned,
                    unsupported=len(charts) - aligned, max_error=worst, diagnostics=diagnostics, charts=notes)

    support = frozenset(
        (fid, (i - 1) % len(vs), i) for fid, vs in faces.items()
        for i, b in enumerate(vs) if _upright(vs[i - 1], b, points, heights)
    )
    return HeightLayout(layout, support, measure, unit * scale)

