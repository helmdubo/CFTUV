"""Screen-space pChain labels for the Structure Overlay."""

from math import atan2, cos, pi, sin

import blf
from mathutils.geometry import box_fit_2d


def _clip(a, b):
    # Clip before perspective division, including segments crossing the eye plane.
    lo, hi = 0., 1.
    for i in range(3):
        for sign in (-1, 1):
            p, q = a.w + sign * a[i], b.w + sign * b[i]
            if p < 0 and q < 0:
                return None
            if p < 0:
                lo = max(lo, p / (p - q))
            elif q < 0:
                hi = min(hi, p / (p - q))
    if hi > lo:
        return (a if lo == 0 else a.lerp(b, lo), b if hi == 1 else a.lerp(b, hi))
    return None


def _project_segments(matrix, segments, width, height, visible=None):
    """Project local line pairs into the visible region of a Blender viewport."""
    points = []
    for i in range(0, len(segments), 2):
        pair = _clip(matrix @ segments[i].to_4d(), matrix @ segments[i + 1].to_4d())
        if not pair or min(pair[0].w, pair[1].w) <= 0:
            continue
        if visible and not visible(segments[i], segments[i + 1]):
            continue
        for p in pair:
            xy = (1 + p.x / p.w) * width * .5, (1 + p.y / p.w) * height * .5
            if not points or points[-1] != xy:
                points.append(xy)
    return points


def placement(points):
    """Return the screen-space box center and upright text angle in radians."""
    if len(points) < 2:
        return None
    if len(points) == 2:
        (x, y), (u, v) = points
        angle = atan2(v - y, u - x)
    else:
        angle = -box_fit_2d(points)
    c, s = cos(angle), sin(angle)
    xs = [x * c + y * s for x, y in points]
    ys = [y * c - x * s for x, y in points]
    left, right, bottom, top = min(xs), max(xs), min(ys), max(ys)
    if max(right - left, top - bottom) < 1:
        return None
    u, v = (left + right) * .5, (bottom + top) * .5
    if top - bottom > right - left:
        angle += pi / 2
    return u * c - v * s, u * s + v * c, (angle + pi / 2) % pi - pi / 2


def _origin(pose, size, region, occupied):
    x, y, angle = pose
    w, h = size
    c, s = cos(angle), sin(angle)
    dx = (abs(c) * w + abs(s) * h) * .5 + 3
    dy = (abs(s) * w + abs(c) * h) * .5 + 3
    # Try the two sides first, then a second row. Keep both readings of a twin.
    for step in (1, -1, 2, -2):
        offset = step * (h + 4)
        cx = max(dx, min(region.width - dx, x - s * offset))
        cy = max(dy, min(region.height - dy, y + c * offset))
        # Test the rotated footprint. Axis-aligned boxes would hide diagonal twins.
        cells = {(i, j)
                 for i in range(int(cx - dx) // 6, int(cx + dx) // 6 + 1)
                 for j in range(int(cy - dy) // 6, int(cy + dy) // 6 + 1)
                 if abs((i * 6 + 3 - cx) * c + (j * 6 + 3 - cy) * s) <= w * .5 + 5
                 and abs((j * 6 + 3 - cy) * c - (i * 6 + 3 - cx) * s) <= h * .5 + 5}
        if cells.isdisjoint(occupied):
            occupied.update(cells)
            return cx - (w * c - h * s) * .5, cy - (w * s + h * c) * .5
    return None


def _visibility(context, obj, surface):
    # The quilt is opaque. Check its cached triangles without a GPU depth readback.
    rv = context.region_data
    camera = (rv.view_matrix @ obj.matrix_world).inverted_safe()
    origin, back = camera.translation, camera.col[2].xyz.normalized()
    tree, epsilon = surface

    def visible(a, b):
        point = (a + b) * .5
        direction = origin - point if rv.is_perspective else back
        distance = direction.length if rv.is_perspective else 1.e30
        direction.normalize()
        return tree.ray_cast(point + direction * epsilon, direction, distance)[0] is None

    return visible


def draw(context, obj, labels, hidden, surface=None):
    visible = _visibility(context, obj, surface) if surface else None
    region = context.region
    matrix = context.region_data.perspective_matrix @ obj.matrix_world
    occupied = set()
    blf.size(0, 12 * max(1., context.preferences.system.ui_scale))
    blf.color(0, 1., 1., 1., 1.)
    blf.enable(0, blf.ROTATION)
    blf.enable(0, blf.SHADOW)
    try:
        blf.shadow(0, 3, 0., 0., 0., 1.)
        blf.shadow_offset(0, 1, -1)
        for text, segments, layers in labels:
            if layers.issubset(hidden):
                continue
            points = _project_segments(matrix, segments, region.width, region.height, visible)
            pose = placement(points)
            if pose is None:
                continue
            # Suppress tiny or colliding captions until there is room at this zoom.
            size = blf.dimensions(0, text)
            c, s = cos(pose[2]), sin(pose[2])
            if max(abs((x - pose[0]) * c + (y - pose[1]) * s) for x, y in points) < size[0] * .32:
                continue
            origin = _origin(pose, size, region, occupied)
            if origin is None:
                continue
            x, y = origin
            blf.rotation(0, pose[2])
            blf.position(0, x, y, 0)
            blf.draw(0, text)
    finally:
        blf.rotation(0, 0.)
        blf.disable(0, blf.ROTATION)
        blf.disable(0, blf.SHADOW)
