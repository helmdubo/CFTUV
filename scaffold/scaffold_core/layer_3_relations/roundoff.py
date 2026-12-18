"""
Layer: 3 - Relations

Rules:
- Use the precision of the measured source points, never a global mesh scale.
- Rule C: the tolerance of a concept decides its structure; the measurement
  error only marks a verdict UNCERTAIN and never widens or narrows the tolerance.
- No decision reads the UNCERTAIN mark (test_rule_c_mark).
- A large uncertainty cannot justify a correction.
"""

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_2_geometry.measures import EPSILON, direction_roundoff, dot, interval_chord

# Dimensionless shape budget. It never relaxes a winding or contact certificate.
STRUCTURAL_TOLERANCE = 1.e-4
UNCERTAIN_CODE = "STRUCTURAL_UNCERTAIN"


def structural_match(residual, error):
    """Rule C: shape evidence in radians or relative lengths matches when it lies within the tolerance.

    The error is the caller's measure for uncertain_near; it never decides.
    """
    return residual <= STRUCTURAL_TOLERANCE


def uncertain_near(residual, error, tolerance=STRUCTURAL_TOLERANCE):
    """The UNCERTAIN mark of rule C: the error reaches across the tolerance. Only records read it."""
    return abs(residual - tolerance) <= error


def uncertain_within(measures):
    """The mark of "every residual lies within its tolerance" over (residual, error, tolerance) measures.

    The conjunction can flip by rounding only when every residual can lie within its tolerance and one lies
    within its error of it. It decides nothing.
    """
    measures = tuple(measures)
    return (any(uncertain_near(residual, error, tolerance) for residual, error, tolerance in measures)
            and all(residual - error <= tolerance for residual, error, tolerance in measures))


def uncertain_reached(groups, passed):
    """The mark of groups of (residual, error) decided in order until one fails; passed are the decisions."""
    marks = []
    for group, decided in zip(groups, passed):
        marks.append(uncertain_within((residual, error, STRUCTURAL_TOLERANCE) for residual, error in group))
        if not decided:
            break
    return any(marks)


def uncertain_count(kind, marks):
    """One INFO counter of the entities whose verdicts of one kind are UNCERTAIN; marks are (entity, mark) pairs."""
    ids = tuple(sorted({str(entity) for entity, mark in marks if mark}))
    if not ids:
        return ()
    return (Diagnostic(UNCERTAIN_CODE, DiagnosticSeverity.INFO, f"{kind} {len(ids)}", "layer_3_relations.roundoff",
                       ids, {"kind": kind, "count": len(ids)}),)


def roundoff_match(residual, error):
    """Radians or relative length. Limit a correction to 0.1 mm/m.

    The actual uncertainty, not this ceiling, bounds the correction.
    """
    if residual <= DEFAULT_FLOAT_EPSILON:
        return True
    if residual > error:
        return False
    return True if error <= STRUCTURAL_TOLERANCE else None


def straight_chord_error(facts):
    """Return the chord's angular error only for a complete, forward 3D line."""
    if not facts.segments or facts.chord_length <= EPSILON:
        return None
    budget = STRUCTURAL_TOLERANCE * facts.chord_length
    if (facts.chord_deviation > budget or abs(facts.length - facts.chord_length) > budget
            or any(dot(s.direction, facts.chord_direction) <= 0. for s in facts.segments)):
        return None
    _, radius = interval_chord(facts.segments[0], facts.segments[-1])
    return direction_roundoff(facts.chord_length, radius)
