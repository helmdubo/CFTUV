"""
Layer: 3 - Relations

Rules:
- Use the precision of the measured source points, never a global mesh scale.
- A large uncertainty cannot justify a correction.
"""

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.layer_2_geometry.measures import EPSILON, direction_roundoff, dot, float32_radius

# Dimensionless shape budget. It never relaxes a winding or contact certificate.
STRUCTURAL_TOLERANCE = 1.e-4


def structural_match(residual, error):
    """Shape evidence in radians or relative lengths. Uncertainty never enlarges the budget."""
    if residual <= DEFAULT_FLOAT_EPSILON:
        return True
    if residual > STRUCTURAL_TOLERANCE + error:
        return False
    if residual + error <= STRUCTURAL_TOLERANCE:
        return True
    return None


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
    if not facts.segments or facts.chord_length <= EPSILON:
        return None
    budget = STRUCTURAL_TOLERANCE * facts.chord_length
    if (facts.chord_deviation > budget or abs(facts.length - facts.chord_length) > budget
            or any(dot(s.direction, facts.chord_direction) <= 0. for s in facts.segments)):
        return None
    radius = float32_radius(facts.segments[0].start_position) + float32_radius(facts.segments[-1].end_position)
    return direction_roundoff(facts.chord_length, radius)
