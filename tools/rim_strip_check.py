"""Compare Blender tessellations of one strip cell on the common UV subdivision."""
import math

import numpy as np


def _cross(a, b):
    return a[0] * b[1] - a[1] * b[0]


def _area(poly):
    return sum(_cross(a - poly[0], b - poly[0]) for a, b in zip(poly[1:], poly[2:])) * .5


def _clip(poly, tri, sign):
    for i, a in enumerate(tri):
        if not len(poly):
            break
        side = tri[(i + 1) % 3] - a
        result = []
        for j, p in enumerate(poly):
            q = poly[j - 1]
            u, v = sign * _cross(side, p - a), sign * _cross(side, q - a)
            if u * v < 0:
                result.append(p + (q - p) * (u / (u - v)))
            if u >= 0:
                result.append(p)
        poly = result
    return poly


def _cells(tris, sign):
    cells = []
    for uv, xyz in tris:
        area = sign * _area(uv)
        normal = np.cross(xyz[1] - xyz[0], xyz[2] - xyz[0])
        if not (np.isfinite(xyz).all() and np.isfinite(uv).all() and area > 0 and np.linalg.norm(normal) > 0):
            raise ValueError("Degenerate or reversed triangle")
        for other, *_ in cells:
            if abs(_area(_clip(uv, other, sign))) > 1e-12:
                raise ValueError("UV overlap")
        jac = np.linalg.solve(uv[1:] - uv[0], xyz[1:] - xyz[0])
        cells.append((uv, xyz[0], jac, normal / np.linalg.norm(normal), area))
    return cells


def _uv_slide(before, after, normal):
    """Texture motion on the shared footprint projected onto the new cell's tangent plane."""
    origin = after[0][1][0]
    axis = after[0][1][1] - origin
    axis /= np.linalg.norm(axis)
    basis = np.column_stack((axis, np.cross(normal, axis)))

    def project(tris):
        for uv, xyz in tris:
            xy = (xyz - origin) @ basis
            if _area(xy) <= 0:
                raise ValueError("Folded projection")
            jac = np.linalg.solve(xy[1:] - xy[0], uv[1:] - uv[0])
            yield xy, uv[0], jac

    peak = 0.
    projected = list(project(after))
    for a, p, j in project(before):
        for b, q, h in projected:
            overlap = _clip(a, b, 1)
            if abs(_area(overlap)) > 0:
                shift = (p - q) + (overlap - a[0]) @ j - (overlap - b[0]) @ h
                peak = max(peak, float(np.linalg.norm(shift, axis=1).max()))
    return peak


def compare(before, after):
    """Affine on each intersection, so maximum displacement occurs at its vertices."""
    sign = np.sign(_area(before[0][0]))
    old, new = _cells(before, sign), _cells(after, sign)
    coverage = np.zeros((len(old), len(new)))
    displacement = angle = upper = 0.
    lower = math.inf
    for i, (a, p, j, n, _) in enumerate(old):
        for k, (b, q, h, m, _) in enumerate(new):
            polygon = _clip(a, b, sign)
            coverage[i, k] = abs(_area(polygon))
            if not coverage[i, k]:
                continue
            cosine = float(n @ m)
            if cosine <= 0:
                raise ValueError("Reversed surface")
            angle = max(angle, math.degrees(math.acos(min(1., cosine))))
            left = p + (polygon - a[0]) @ j
            right = q + (polygon - b[0]) @ h
            displacement = max(displacement, float(np.linalg.norm(left - right, axis=1).max()))
            scales = np.linalg.svd(np.linalg.solve(np.linalg.cholesky(j @ j.T), h), compute_uv=False)
            lower, upper = min(lower, float(scales[-1])), max(upper, float(scales[0]))
    for cells, axis in [(old, 1), (new, 0)]:
        if not np.allclose(coverage.sum(axis), [c[-1] for c in cells], rtol=1e-9, atol=1e-12):
            raise ValueError("UV coverage changed")
    return dict(max_xyz_at_same_uv=displacement, max_normal_degrees=angle, min_scale=lower, max_scale=upper,
                max_uv_on_common_surface=_uv_slide(before, after, new[0][3]))