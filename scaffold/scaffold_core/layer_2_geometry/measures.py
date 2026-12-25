"""
Layer: 2 - Geometry

Rules:
- Low-level vector measurement functions only.
- No topology building, relation derivation, feature interpretation, or solve logic.
- No semantic classification.
"""

from __future__ import annotations

from collections import deque
from itertools import combinations, product
from math import acos, asin, atan2, dist, frexp, fsum, hypot, isfinite, ldexp, pi, sin, sqrt

Vector3 = tuple[float, float, float]


EPSILON = 1.0e-9
COLLINEAR_SINE = 1.0e-6
# Modelling drift the solve absorbs: 1 mm per metre (plan Slice S) of the
# island: of its rigid frame's extent, or without a frame of the larger of
# its two axis spans (skeleton.py); larger residuals are contradictions.
# The same budget bounds an angle defect at a stitch (islands.py, wall_belts.py):
# a defect of d radians laid over a span L drifts by d * L (LAT-4: one name,
# formerly also STITCH_DEFECT_TOLERANCE).
# And it says which parts of a folded face are flat (single_fold).
RESIDUAL_TOLERANCE_PER_SPAN = 1e-3


def float32_half_widths(point: Vector3) -> Vector3:
    """Half a binary32 spacing per stored coordinate, in mesh units.

    A coordinate which is not representable in binary32 does not justify
    attributing a difference to binary32 storage.
    """
    def radius(value):
        mantissa, exponent = frexp(value)
        if not value or exponent > 128 or not (mantissa * (1 << 24)).is_integer():
            return 0.0
        return ldexp(1.0, max(-150, exponent - 25))

    return radius(point[0]), radius(point[1]), radius(point[2])


def float32_radius(point: Vector3) -> float:
    return hypot(*float32_half_widths(point))


def polygon_vector_error(points, widths) -> Vector3:
    """Component bounds on the polygon cross sum, in twice-area units.

    Perturbing point i contributes d_i x (p_next - p_prev) and d_i x d_next.
    A narrow face can have an uncertain azimuth yet a well measured tilt.
    """
    ex = ey = ez = 0  # Preserve exact integer bounds for triangle_signs.
    for i, (dx, dy, dz) in enumerate(widths):
        j = (i + 1) % len(widths)
        x, y, z = subtract(points[j], points[i - 1])
        a, b, c = widths[j]
        x, y, z = abs(x) + a, abs(y) + b, abs(z) + c
        ex += dy * z + dz * y
        ey += dz * x + dx * z
        ez += dx * y + dy * x
    return ex, ey, ez


def triangle_signs(points: tuple[Vector3, Vector3, Vector3], normal: Vector3) -> tuple[int, int, int]:
    """Signs of stored, minimum and maximum double area against a fixed normal.

    Use one closed rounding cell per binary32 coordinate and hold other
    coordinates fixed. Lift to integers so even a midpoint tie is exact.
    The half-step at zero is 2**-150.
    """
    unit = max(1 << 150, *(x.as_integer_ratio()[1] for p in (*points, normal) for x in p))
    half = unit >> 150

    def lift(value):
        numerator, denominator = value.as_integer_ratio()
        return numerator * (unit // denominator)

    def bounds(x, w):
        if x % (2 * half):  # Not on the binary32 subnormal grid.
            return x, x
        # At a power of two the step towards zero can be half as large.
        inward = w // 2 if w > half and abs(x) == w << 24 else w
        return (x - inward, x + w) if x > 0 else (x - w, x + inward)

    def sign(value):
        return (value > 0) - (value < 0)

    def area(a, b, c):
        return dot(cross(subtract(b, a), subtract(c, a)), axis)

    axis = tuple(map(lift, normal))
    centers = tuple(tuple(map(lift, p)) for p in points)
    widths = tuple(tuple(lift(w) if x else half for x, w in zip(p, float32_half_widths(p))) for p in points)
    stored = area(*centers)
    if abs(stored) > dot(tuple(map(abs, axis)), polygon_vector_error(centers, widths)):
        return (sign(stored),) * 3

    # Affine in each independent coordinate, so extrema occur at corners.
    corners = (product(*map(bounds, p, w)) for p, w in zip(centers, widths))
    lo = hi = stored
    for triangle in product(*corners):
        sample = area(*triangle)
        lo, hi = min(lo, sample), max(hi, sample)
        if lo < 0 < hi:
            break
    return sign(stored), sign(lo), sign(hi)


def direction_roundoff(size: float, radius: float) -> float:
    """Largest angular displacement in a ball about a measured vector."""
    return asin(radius / size) if size > radius else pi


def add(left: Vector3, right: Vector3) -> Vector3:
    return (left[0] + right[0], left[1] + right[1], left[2] + right[2])


def subtract(left: Vector3, right: Vector3) -> Vector3:
    return (left[0] - right[0], left[1] - right[1], left[2] - right[2])


def scale(vector: Vector3, factor: float) -> Vector3:
    return (vector[0] * factor, vector[1] * factor, vector[2] * factor)


def cross(left: Vector3, right: Vector3) -> Vector3:
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def dot(left: Vector3, right: Vector3) -> float:
    return left[0] * right[0] + left[1] * right[1] + left[2] * right[2]


def length(vector: Vector3) -> float:
    return sqrt(vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2])


def normalize(vector: Vector3) -> Vector3:
    vector_length = length(vector)
    if vector_length <= EPSILON:
        return (0.0, 0.0, 0.0)
    return scale(vector, 1.0 / vector_length)


def angle_between(left: Vector3, right: Vector3) -> float:
    left_normal = normalize(left)
    right_normal = normalize(right)
    if length(left_normal) <= EPSILON or length(right_normal) <= EPSILON:
        return 0.0
    cosine = max(-1.0, min(1.0, dot(left_normal, right_normal)))
    return acos(cosine)


def signed_dihedral(first_normal: Vector3, second_normal: Vector3, edge_direction: Vector3) -> float | None:
    """The signed dihedral of two sides about an edge, convex > 0; None where a normal lies along the edge."""
    # Compare the two normals in the plane normal to the edge. A warped
    # polygon's measured face normal need not be perpendicular to it.
    a, b = cross(edge_direction, first_normal), cross(edge_direction, second_normal)
    if min(length(a), length(b)) <= EPSILON:
        return None
    return atan2(dot(cross(a, b), edge_direction), dot(a, b))


def average(points: tuple[Vector3, ...]) -> Vector3:
    if not points:
        return (0.0, 0.0, 0.0)
    total = (0.0, 0.0, 0.0)
    for point in points:
        total = add(total, point)
    return scale(total, 1.0 / len(points))


def triangle_area_normal_centroid(
    first: Vector3,
    second: Vector3,
    third: Vector3,
) -> tuple[float, Vector3, Vector3]:
    area_vector = cross(subtract(second, first), subtract(third, first))
    area = 0.5 * length(area_vector)
    centroid = scale(add(add(first, second), third), 1.0 / 3.0)
    return area, area_vector, centroid


def vertex_vector(vertices, start, end) -> Vector3:
    return subtract(vertices[end].position, vertices[start].position)


def interval_chord(first, last) -> tuple[Vector3, float]:
    """Displacement and absolute storage uncertainty over a closed interval of segments."""
    a, b = first.start_position, last.end_position
    return subtract(b, a), float32_radius(a) + float32_radius(b)


def segment_points(segments) -> tuple[Vector3, ...]:
    return (segments[0].start_position,) + tuple(s.end_position for s in segments) if segments else ()


def max_station_error(segments, indices, positions=None) -> float:
    """Check the chord and each arc-length station against the original step lengths."""
    if not indices:
        return float("inf")
    if not all(0 <= i < len(segments) and segments[i].segment_index == i for i in indices):
        segments = {s.segment_index: s for s in segments}
        if any(i not in segments for i in indices):
            return float("inf")
    path = tuple(segments[i] for i in indices)
    if any(a.end_source_vertex_id != b.start_source_vertex_id for a, b in zip(path, path[1:])):
        return float("inf")
    if positions is None:
        points = segment_points(path)
    else:
        points = (positions[path[0].start_source_vertex_id],) + tuple(positions[s.end_source_vertex_id] for s in path)
    chord = subtract(points[-1], points[0])
    span = fsum(s.length for s in path)
    if span <= EPSILON or length(chord) <= EPSILON:
        return float("inf")
    error = abs(span - length(chord))
    walked = 0.
    for step, point in zip(path, points[1:-1]):
        walked += step.length
        offset = subtract(point, points[0])
        error = max(error, length(subtract(offset, scale(chord, walked / span))))
    return error


def polyline_plane_normal(points: tuple[Vector3, ...]) -> Vector3 | None:
    """Unit normal of the plane a polyline lies in, or None when it is collinear.

    Estimate: the cross products of consecutive segment vectors, each flipped to
    agree with the largest one, summed and normalized. Pairs whose sine is
    below COLLINEAR_SINE do not take part.
    """

    vectors = []
    for start, end in zip(points, points[1:]):
        vector = subtract(end, start)
        if length(vector) > EPSILON:
            vectors.append(vector)
    crosses = []
    for first, second in zip(vectors, vectors[1:]):
        product = cross(first, second)
        if length(product) > COLLINEAR_SINE * length(first) * length(second):
            crosses.append(product)
    if not crosses:
        return None
    reference = max(crosses, key=length)
    total = (0.0, 0.0, 0.0)
    for product in crosses:
        total = add(total, product if dot(product, reference) >= 0.0 else scale(product, -1.0))
    if length(total) <= EPSILON:
        return None
    return normalize(total)


def polyline_chord_area_vector(points: tuple[Vector3, ...]) -> Vector3 | None:
    """Area vector of the polygon a polyline makes with its chord (Newell sum), or None.

    Half the sum of the cross products of consecutive points (measured from
    their mean), the chord from the last point back to the first closing
    it. Walking the points the other way flips it. A closed polyline (last
    point on the first) has no chord: it is the area of the ring itself.
    None when the area is numerically zero: at most COLLINEAR_SINE times the
    squared polyline length (a collinear polyline, or bows on both sides
    that cancel exactly). The test is relative to the polyline's own length;
    it is a numeric zero test and no shape threshold (the smallest curved
    strip side on the captures and buildings is about 400 times above it).
    """

    if len(points) < 3:
        return None
    center = average(points)
    relative = [subtract(point, center) for point in points]
    total = (0.0, 0.0, 0.0)
    for first, second in zip(relative, relative[1:] + relative[:1]):
        total = add(total, cross(first, second))
    area = scale(total, 0.5)
    polyline_length = sum(length(subtract(end, start)) for start, end in zip(points, points[1:]))
    if length(area) <= COLLINEAR_SINE * polyline_length * polyline_length:
        return None
    return area


def max_plane_distance(points: tuple[Vector3, ...], normal: Vector3 | None) -> float:
    """Largest distance of a point from the plane through their mean with this normal."""

    if normal is None or not points:
        return 0.0
    center = average(points)
    return max(abs(dot(subtract(point, center), normal)) for point in points)


def max_line_distance(points: tuple[Vector3, ...], start: Vector3, end: Vector3) -> float:
    """Largest distance of a point from the line through start and end.

    When start and end coincide, the distance is measured from start.
    """

    if not points:
        return 0.0
    axis = subtract(end, start)
    axis_length = length(axis)
    if axis_length <= EPSILON:
        return max(length(subtract(point, start)) for point in points)
    unit = scale(axis, 1.0 / axis_length)
    return max(length(cross(subtract(point, start), unit)) for point in points)


def plane_tilt(plane_normal: Vector3, surface_normal: Vector3) -> float | None:
    """Angle between a surface normal and a plane: asin(|dot|); None for a zero normal."""

    unit = normalize(surface_normal)
    if length(unit) <= EPSILON:
        return None
    return asin(min(1.0, abs(dot(plane_normal, unit))))


def segment_problem(segments) -> str | None:
    for i, segment in enumerate(segments):
        a, b = segment.start_position, segment.end_position
        if (not isfinite(segment.length) or segment.length <= EPSILON
                or not all(map(isfinite, a + b)) or length(subtract(b, a)) <= EPSILON):
            return "DEGENERATE_SEGMENT"
        if i and segments[i - 1].end_position != a:
            return "INCONSISTENT_POSITION"
    return None


def group_plane(segments) -> tuple[Vector3 | None, float, float] | None:
    """Unordered plane witness through distinct vertices, or None for inconsistent samples."""
    points = {}
    for s in segments:
        if (points.setdefault(s.start_source_vertex_id, s.start_position) != s.start_position
                or points.setdefault(s.end_source_vertex_id, s.end_position) != s.end_position):
            return None
    if not points:
        return None
    # Work locally to preserve precision far from the origin. ID ties make
    # the two spanning vectors independent of traversal order and winding.
    origin = points[min(points)]
    center = tuple(fsum(p[i] - origin[i] for p in points.values()) / len(points) for i in range(3))
    vectors = {k: subtract(subtract(p, origin), center) for k, p in points.items()}
    extent, first = max((length(v), k) for k, v in vectors.items())
    if not extent:
        return None, 0.0, extent
    axis = scale(vectors[first], 1.0 / extent)
    # The widest triangle gives a witness even if opposite bends cancel.
    # Measure every point against it, with no pairwise scan.
    width, second = max((length(cross(axis, v)), k) for k, v in vectors.items())
    if width <= COLLINEAR_SINE * extent:
        return None, 0.0, extent
    normal = scale(cross(axis, vectors[second]), 1.0 / width)
    deviation = max(abs(dot(normal, v)) for v in vectors.values())
    return normal, deviation, extent


def tangent_mismatch(entry, exit_segment, chord, span, radius):
    """Outgoing tangent residual, with twice the measured chord rotation error."""
    tangent = entry.direction
    reflected = subtract(scale(chord, 2 * dot(tangent, chord) / span**2), tangent)
    error = entry.direction_error + exit_segment.direction_error + 2 * direction_roundoff(span, radius)
    return length(subtract(reflected, exit_segment.direction)), error


def surface_turn_error(previous, following, fan, surface_turn) -> float | None:
    """|3D turn x sin(local tilt) - |surface turn||, or None without a local plane."""

    normal = cross(previous.vector, following.vector)
    if length(normal) <= COLLINEAR_SINE * previous.length * following.length:
        return None
    local_tilt = plane_tilt(normalize(normal), fan.normal)
    if local_tilt is None:
        return None
    predicted = angle_between(previous.vector, following.vector) * sin(local_tilt)
    return abs(predicted - abs(surface_turn))


def is_across_the_face(winding: float, span: float) -> bool:
    """The plane of a corner is nearer to square to its face than to the face: it leans past 60 degrees.

    span is the length of the corner normal, winding its part along the normal of the face."""
    return abs(winding) < span - abs(winding)


def keeps_lengths(vertices, positions, points, closure=0.):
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


def unfold_face(cycle, a, b, positions, points):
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
    return keeps_lengths(cycle, positions, points, closure)


def unfold_faces(source, faces, edges=()):
    """Lay the faces of one patch one after another, each by an edge it shares with a face already laid, the first by
    the longest of the edges (of all, if none is named): a short one turns its face by its own error. None where a
    face does not keep its lengths or no edge leads to it."""
    cycles = {face: source.faces[face].vertex_ids for face in faces}
    owner = {edge: face for face, cycle in cycles.items() for edge in zip(cycle, cycle[1:] + cycle[:1])}
    positions = {v: source.vertices[v].position for v, _ in owner}
    a, b = max(edges or owner, key=lambda edge: dist(positions[edge[0]], positions[edge[1]]))
    points = {a: (0., 0., 0.), b: (dist(positions[a], positions[b]), 0., 0.)}
    pending, seen = deque([(a, b) if (a, b) in owner else (b, a)]), set()
    while pending:
        a, b = pending.popleft()
        face = owner[a, b]
        if face in seen:
            continue
        seen.add(face)
        cycle = cycles[face]
        if not unfold_face(cycle, a, b, positions, points):
            return None
        pending.extend((end, start) for start, end in zip(cycle, cycle[1:] + cycle[:1]) if (end, start) in owner)
    return points if len(seen) == len(cycles) else None


def single_fold(cycle, positions):
    """The one diagonal that folds a face into two flat convex sides: the two sides and the points of the
    unfolded face. None without one, or with several: a warped quad bends along either diagonal.

    A corner that turns against the face lies on the fold: the same face with that corner folded over would
    fit its lengths as well."""
    if len(set(cycle)) != len(cycle):
        return None
    rim = [positions[v] for v in cycle]
    corners = [cross(subtract(p, rim[i - 1]), subtract(rim[(i + 1) % len(rim)], p)) for i, p in enumerate(rim)]
    normal = normalize(tuple(map(fsum, zip(*(cross(a, b) for a, b in zip(
        (subtract(p, rim[0]) for p in rim), (subtract(p, rim[0]) for p in rim[1:])))))))
    windings = [dot(corner, normal) for corner in corners]
    reflex = {i for i, (w, corner) in enumerate(zip(windings, corners))
              if w < 0. and not is_across_the_face(w, length(corner))}
    found = None
    for i, j in combinations(range(len(cycle)), 2):
        a, b = cycle[i], cycle[j]
        sides = cycle[i:j + 1], cycle[j:] + cycle[:i + 1]
        points = {a: (0., 0., 0.), b: (dist(positions[a], positions[b]), 0., 0.)}
        if (min(map(len, sides)) > 2 and reflex <= {i, j} and unfold_face(sides[0], b, a, positions, points)
                and unfold_face(sides[1], a, b, positions, points)):
            if found:
                return None
            found = sides, points
    return found
