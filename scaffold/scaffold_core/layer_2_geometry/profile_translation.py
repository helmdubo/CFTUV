"""
Layer: 2 - Geometry

Rules:
- Compare ordered profile stations in the mesh metric, without classifying a bevel.
- Return evidence for one ladder reading, without deciding attachment or pins.
"""

from math import dist, fsum

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.layer_2_geometry.measures import (
    EPSILON, cross, direction_roundoff, dot, float32_radius, length, normalize, subtract,
)


def profile_translation(source, ids) -> str | tuple[float, float]:
    """Return developed rail and profile lengths, or a named reason for declining."""
    vertices = [v for row in ids for v in row]
    rows = tuple(tuple(source.vertices[v].position for v in row) for row in ids)
    base = rows[0]
    axis = subtract(rows[-1][0], base[0])
    span = length(axis)
    if span <= EPSILON or len(set(vertices)) != len(vertices):
        return 'DEGENERATE'
    axis = normalize(axis)
    angle_error = direction_roundoff(span, float32_radius(rows[-1][0]) + float32_radius(base[0]))
    along = 0.
    for row in rows[1:]:
        offset = subtract(row[0], base[0])
        step = dot(offset, axis)
        if step <= along + EPSILON:
            return 'NON_MONOTONE'
        for p, q in zip(base, row):
            delta = subtract(q, p)
            error = sum(map(float32_radius, (p, q, base[0], row[0])))
            residual = max(dist(offset, delta), length(cross(axis, delta)))
            # Only propose a development here. G5 checks every quad, including
            # both diagonals. This never promotes a noisy rail to a rigid hinge.
            if residual > error + step * (angle_error + DEFAULT_FLOAT_EPSILON):
                return 'VARIABLE_PROFILE'
        along = step
    widths = []
    turns = []
    for a, b in zip(base, base[1:]):
        size = dist(a, b)
        if size <= EPSILON:
            return 'DEGENERATE'
        direction = normalize(subtract(b, a))
        uncertainty = direction_roundoff(size, float32_radius(a) + float32_radius(b))
        if abs(dot(direction, axis)) > angle_error + uncertainty + DEFAULT_FLOAT_EPSILON:
            return 'OBLIQUE_PROFILE'
        widths.append(size)
        turns.append((direction, uncertainty))
    if all(dist(turns[0][0], t) <= turns[0][1] + e + DEFAULT_FLOAT_EPSILON for t, e in turns[1:]):
        return 'PLANAR'
    return span, fsum(widths)
