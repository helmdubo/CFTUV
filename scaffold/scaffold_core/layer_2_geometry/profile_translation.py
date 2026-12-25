"""
Layer: 2 - Geometry

Rules:
- Compare ordered profile stations in the mesh metric, without classifying a bevel.
- Return evidence for one ladder reading, without deciding attachment or pins.
- Measure only: every comparison is a dimensionless (residual, error) pair that
  Layer 4 decides by the structural tolerance (rule C). Name only a degenerate reading.
- Measure each quantity on its own base: a change of the profile over the
  profile length, a drift of the rail over the rail span, a straight profile
  or a rail over its chord; the tilt of a profile segment is an angle of that segment.
  A longer base never dilutes a local feature.
"""

from dataclasses import dataclass
from math import dist, fsum

from scaffold_core.layer_2_geometry.measures import (
    EPSILON, cross, direction_roundoff, dot, float32_radius, length, max_line_distance, normalize, scale, subtract,
)


@dataclass(frozen=True)
class ProfileTranslation:
    """One ladder reading measured against a translation of its first profile along the rail."""

    rail_length: float
    profile_length: float
    # Every profile vertex of a later row against the translated first profile: its change over the profile
    # length, and its drift off the rail axis over the rail span.
    stations: tuple[tuple[float, float], ...]
    # Every first-profile segment: the sine of its tilt along the rail axis.
    obliquity: tuple[tuple[float, float], ...]
    # The first profile against its chord: every vertex off the chord over the chord, and its length over the chord.
    bends: tuple[tuple[float, float], ...]
    # Each rail against its own chord: the largest distance of a vertex over the chord. And the sine between the chords.
    rails: tuple[tuple[float, float], ...]
    spread: tuple[tuple[float, float], ...]


def profile_translation(source, ids) -> str | ProfileTranslation:
    """Measure the developed rail and profile lengths, or name a degenerate reading."""
    vertices = [v for row in ids for v in row]
    rows = tuple(tuple(source.vertices[v].position for v in row) for row in ids)
    radii = {p: float32_radius(p) for row in rows for p in row}
    base = rows[0]
    axis = subtract(rows[-1][0], base[0])
    span = length(axis)
    widths = [dist(a, b) for a, b in zip(base, base[1:])]
    chord = subtract(base[-1], base[0])
    size = length(chord)
    if (span <= EPSILON or len(set(vertices)) != len(vertices)
            or min(widths, default=0.) <= EPSILON or size <= EPSILON):
        return 'DEGENERATE'
    axis = normalize(axis)
    profile = fsum(widths)
    angle_error = direction_roundoff(span, radii[rows[-1][0]] + radii[base[0]])
    along, stations = 0., []
    for row in rows[1:]:
        offset = subtract(row[0], base[0])
        step = dot(offset, axis)
        if step <= along + EPSILON:
            return 'NON_MONOTONE'
        # Only propose a development here. G5 checks every quad, including
        # both diagonals. This never promotes a noisy rail to a rigid hinge.
        for p, q in zip(base, row):
            delta = subtract(q, p)
            error = radii[p] + radii[q] + radii[base[0]] + radii[row[0]]
            stations.append((dist(offset, delta) / profile, error / profile))
            stations.append((length(cross(axis, delta)) / span, error / span + angle_error))
        along = step
    rails = [(rail, subtract(rail[-1], rail[0])) for rail in tuple(zip(*rows))[::len(base) - 1]]
    reach = [2. * max(map(radii.get, rail)) / max(length(way), EPSILON) for rail, way in rails]
    first, last = radii[base[0]], radii[base[-1]]
    direction = scale(chord, 1. / size)
    # A point off the chord moves by its own radius and by the turn of the chord, at most first + last.
    return ProfileTranslation(
        rail_length=span,
        profile_length=profile,
        stations=tuple(stations),
        obliquity=tuple((abs(dot(subtract(b, a), axis)) / width, (radii[a] + radii[b]) / width + angle_error)
                        for a, b, width in zip(base, base[1:], widths)),
        bends=tuple((length(cross(subtract(p, base[0]), direction)) / size, (radii[p] + 2. * (first + last)) / size)
                    for p in base[1:-1]) + (((profile - size) / profile, sum(radii[p] for p in base) / profile),),
        rails=tuple((max_line_distance(rail, rail[0], rail[-1]) / max(length(way), EPSILON), error)
                    for (rail, way), error in zip(rails, reach)),
        spread=((length(cross(*(normalize(way) for _, way in rails))), sum(reach)),),
    )
