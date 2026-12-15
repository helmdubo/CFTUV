"""
Layer: 3 - Relations

Rules:
- Use the precision of the measured source points, never a global mesh scale.
- A large uncertainty cannot justify a correction.
"""

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.layer_2_geometry.measures import direction_roundoff, float32_radius, length, subtract


def roundoff_match(residual, error):
    """Radians or relative length. Limit a correction to 0.1 mm/m.

    The actual uncertainty, not this ceiling, bounds the correction.
    """
    if residual <= DEFAULT_FLOAT_EPSILON:
        return True
    if residual > error:
        return False
    return True if error <= 1.e-4 else None


def segment_error(segment):
    radius = float32_radius(segment.start_position) + float32_radius(segment.end_position)
    return direction_roundoff(segment.length, radius)


def straight_chord_error(facts):
    """Return the chord's angular error only for a complete, forward 3D line."""
    if not facts.segments or not facts.chord_length:
        return None
    radius = float32_radius(facts.segments[0].start_position) + float32_radius(facts.segments[-1].end_position)
    error = direction_roundoff(facts.chord_length, radius)
    for s in facts.segments:
        residual = length(subtract(s.direction, facts.chord_direction))
        if residual > DEFAULT_FLOAT_EPSILON and not roundoff_match(residual, error + segment_error(s)):
            return None
    return error
