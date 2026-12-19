"""
Layer: 3 - Relations

Rules:
- Use the precision of the measured source points, never a global mesh scale.
- Rule C: the tolerance of a concept decides its structure; the measurement
  error only marks a verdict UNCERTAIN and never widens or narrows the tolerance.
- No decision reads the UNCERTAIN mark (test_rule_c_mark).
- A large uncertainty cannot justify a correction.
- One tolerance and one predicate per concept (LAT-4): equality by tau
  (structural_match, relative_match), an angle by tau_angle (angle_kind:
  straight, right, parallel, the same angle), a line by tau_angle per vertex
  and tau_line in total (is_line). The tolerance names are read only here, the
  right angles only by nearest_right and tau_line only by line_measures
  (test_lattice_budget, the owners test).
"""

from math import acos, asin, atan2, pi, radians

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_2_geometry.measures import EPSILON, cross, direction_roundoff, dot, interval_chord, length
from scaffold_core.layer_3_relations.model import DihedralKind, EndpointDirectionRelationKind, RunCornerKind

# tau, equality: a residual in radians or a relative length that is zero. It never relaxes a winding or contact
# certificate.
STRUCTURAL_TOLERANCE = 1.e-4
# tau_angle, radians: an angle is straight (pi), right (pi/2, 3 pi/2) or parallel within it (DD-45, DD-49).
ANGLE_TOLERANCE = 0.1
# tau_line, radians: a line is also straight in total: the largest |partial sum| of its signed vertex surface turns
# (a zigzag stays small, a slow arc grows; DD-48). Over every line piece of the captures and buildings that sum is
# at most 1.9 degrees on the buildings and 5.5 on Main_wall (its hole rims, two inner vertices each), and next comes
# the bottom ring of collumn|f1 at 36.5 (16 segments, at most 3.9 per vertex) and the rail of u_rounded|f111 at 90.
# 15 sits in that gap.
LINE_TURN_TOLERANCE = radians(15.)
# A right corner is convex (pi/2) or reflex (3 pi/2).
RIGHT_CORNER_ANGLES = (pi / 2., 3. * pi / 2.)
# A shape piece ends at a surface corner (the per-side shape of DD-48). Surface turns on real meshes cluster at 0-3, 6-30
# and 80-100 degrees. 42 sits between a regular 9-gon (40) and an 8-gon (45): an 8-gon is cornered, a 9-gon and
# finer is a curve.
SURFACE_CORNER_MIN_TURN = radians(42.)
UNCERTAIN_CODE = "STRUCTURAL_UNCERTAIN"


def structural_match(residual, error):
    """Rule C: shape evidence in radians or relative lengths matches when it lies within the tolerance.

    The error is the caller's measure for uncertain_near; it never decides.
    """
    return residual <= STRUCTURAL_TOLERANCE


def relative_match(difference, scale):
    """Equality relative to a scale: a difference within tau of the scale (lengths of one tier, a side's
    deviation against its span, an area against a span squared)."""
    return difference <= STRUCTURAL_TOLERANCE * scale


def relative_uncertain(difference, error, scale, reach=1):
    """The rule C mark of relative_match: the difference lies within its error of tau times the scale.

    reach 2 marks the band from tau to 2 tau, widened by the error: what a scale that may itself move by tau
    could still match (a tier top of line_lattice._snap whose tier is marked).
    """
    tau = STRUCTURAL_TOLERANCE * scale
    return uncertain_near(difference, error + (reach - 1) * tau / 2, (reach + 1) * tau / 2)


def order_uncertain(difference, error, scale):
    """The rule C mark of an order by tiers: two lengths this far apart may come in either order, since both may
    cross a tier top and that top may move by tau (line_lattice._snap)."""
    tau = STRUCTURAL_TOLERANCE * scale
    return uncertain_near(difference, error + tau, tau)


def keeps_projected_length(along_normal, step_length):
    """A step keeps its length in projection within tau, (1 - tau) of it at least: its component along the
    normal squared is at most tau (2 - tau) of its length squared (the lattice's flat patch, DD-56)."""
    return along_normal ** 2 <= STRUCTURAL_TOLERANCE * (2 - STRUCTURAL_TOLERANCE) * step_length ** 2


def projection_measure(along_normal, step_length, error):
    """The (residual, error, tolerance) measure of keeps_projected_length for uncertain_within: the angle of the
    step to the plane against the one whose cosine is 1 - tau."""
    return asin(min(1., abs(along_normal) / step_length)), error, acos(1. - STRUCTURAL_TOLERANCE)


def in_tau(residual):
    """A residual in units of tau, for a report."""
    return residual / STRUCTURAL_TOLERANCE


def classify_dihedral(signed_angle, error):
    """The class of a signed dihedral (convex > 0), the one the PatchAdjacency and the SAME_CHAIN pairs of the
    lattice (DD-56) read: coplanar within tau, else convex or concave by its sign."""
    if structural_match(abs(signed_angle), error):
        return DihedralKind.COPLANAR
    return DihedralKind.CONVEX if signed_angle > 0. else DihedralKind.CONCAVE


def structural_measures(pairs):
    """The (residual, error, tolerance) measures of structural_match over (residual, error) pairs, for
    uncertain_within."""
    return [(residual, error, STRUCTURAL_TOLERANCE) for residual, error in pairs]


def uncertain_near(residual, error, tolerance=STRUCTURAL_TOLERANCE):
    """The UNCERTAIN mark of rule C: the error reaches across the tolerance. Only records read it."""
    return abs(residual - tolerance) <= error


# =========================================================================== the angle and the line


def angle_match(residual):
    """Rule C: an angle (radians) lies within tau_angle of its target; the one comparison with tau_angle."""
    return residual <= ANGLE_TOLERANCE


def angle_kind(angle):
    """The one predicate of the straight and the right angle (DD-45, DD-49, DD-52, DD-56).

    An interior angle (radians, a fan sum or a development) is STRAIGHT within
    tau_angle of pi, RIGHT within tau_angle of pi/2 or 3 pi/2, else OTHER. The
    error only marks it (angle_uncertain).
    """
    if angle_match(abs(angle - pi)):
        return RunCornerKind.STRAIGHT
    if angle_match(abs(angle - nearest_right(angle))):
        return RunCornerKind.RIGHT
    return RunCornerKind.OTHER


def nearest_right(*angles):
    """The right angle, convex (pi/2) or reflex (3 pi/2), nearest to all the given angles: the one reader of
    RIGHT_CORNER_ANGLES."""
    if len(angles) == 1:  # the common case, read without a generator per target
        angle = angles[0]
        return min(RIGHT_CORNER_ANGLES, key=lambda right: abs(angle - right))
    return min(RIGHT_CORNER_ANGLES, key=lambda right: max(abs(angle - right) for angle in angles))


def corner_residual(angle):
    """How far an angle lies from the nearest corner target, straight or right: angle_kind compares it with
    tau_angle, and rule C marks it within its error of tau_angle."""
    return min(abs(angle - pi), abs(angle - nearest_right(angle)))


def development_residual(angle, kind):
    """How far a developed angle lies from the target of its class: pi for STRAIGHT, the nearest right angle
    otherwise (a closure on a long base: structural_match decides it by tau, the error marks it)."""
    return abs(angle - pi) if kind is RunCornerKind.STRAIGHT else abs(angle - nearest_right(angle))


def angle_uncertain(residual, error):
    """The rule C mark of an angle decision: its residual from the target lies within its error of tau_angle."""
    return uncertain_near(residual, error, ANGLE_TOLERANCE)


def beyond_angle(residual, error):
    """The (residual, error, tolerance) measure of "the angle exceeds tau_angle" for uncertain_within."""
    return ANGLE_TOLERANCE - residual, error, 0.


def vector_angle(u, v):
    """The angle between two 3D vectors in [0, pi]; None when either is the zero vector."""
    if not any(u) or not any(v):
        return None
    return atan2(length(cross(u, v)), dot(u, v))


def is_same_direction(u, v):
    """Two directions agree within tau_angle (a zero vector agrees with every direction)."""
    angle = vector_angle(u, v)
    return angle is None or angle_match(angle)


def is_parallel(u, v):
    """Two lines are parallel within tau_angle, either way (a zero vector is parallel to every line)."""
    angle = vector_angle(u, v)
    return angle is None or angle_match(min(angle, pi - angle))


def is_perpendicular(u, v):
    """Two directions are at a right angle within tau_angle (a zero vector is perpendicular to every one)."""
    angle = vector_angle(u, v)
    return angle is None or angle_kind(angle) is RunCornerKind.RIGHT


def direction_kind(direction_dot):
    """The relation of two outward unit rays at a vertex by the angle predicate (formerly cos 0.996 and |cos| 0.2):
    the angle between them STRAIGHT is OPPOSITE_COLLINEAR, RIGHT is ORTHOGONAL, within tau_angle of 0 SAME_RAY."""
    angle = acos(max(-1., min(1., direction_dot)))
    kind = angle_kind(angle)
    if kind is RunCornerKind.STRAIGHT:
        return EndpointDirectionRelationKind.OPPOSITE_COLLINEAR
    if angle_match(angle):
        return EndpointDirectionRelationKind.SAME_RAY_COLLINEAR
    if kind is RunCornerKind.RIGHT:
        return EndpointDirectionRelationKind.ORTHOGONAL
    return EndpointDirectionRelationKind.OBLIQUE


def is_surface_corner(turn):
    """A vertex surface turn that ends a shape piece: |turn| reaches SURFACE_CORNER_MIN_TURN."""
    return abs(turn) >= SURFACE_CORNER_MIN_TURN


def surface_corner_uncertain(turn, error):
    """The rule C mark of is_surface_corner: |turn| lies within its error of SURFACE_CORNER_MIN_TURN."""
    return uncertain_near(abs(turn), error, SURFACE_CORNER_MIN_TURN)


def accumulated_turn(turns):
    """The largest |partial sum| of signed vertex turns, walked along a piece."""
    total = largest = 0.
    for turn in turns:
        total += turn
        largest = max(largest, abs(total))
    return largest


def is_line(turns, accumulated=None):
    """The one predicate of the line (DD-48): every vertex turn within tau_angle and the accumulated turn within
    tau_line (line_measures). A piece and any interval of it are read alike; a 3D walk, whose turns have no
    sign, passes its accumulated turn (is_direction_line)."""
    *steps, (total, _, limit) = line_measures(((turn, 0.) for turn in turns),
                                              None if accumulated is None else (accumulated, 0.))
    return all(angle_match(residual) for residual, _, _ in steps) and total <= limit


def is_direction_line(directions):
    """The line predicate on the 3D directions of a walk (directional runs, DD-48): every step within tau_angle
    and no two directions more than tau_line apart, the accumulated turn of a walk whose turns have no sign."""
    directions = tuple(directions)
    steps = [vector_angle(a, b) or 0. for a, b in zip(directions, directions[1:])]
    spread = max((vector_angle(a, b) or 0. for i, a in enumerate(directions) for b in directions[i + 1:]),
                 default=0.)
    return is_line(steps, spread)


def line_measures(measured, accumulated=None):
    """The (residual, error, tolerance) measures of a line over (turn, error) pairs, the one reader of tau_line:
    each turn against tau_angle and the accumulated turn (by default the largest |partial sum| of the turns,
    with the sum of their errors) against tau_line. is_line decides them; uncertain_within marks them."""
    measured = tuple(measured)
    if accumulated is None:
        accumulated = accumulated_turn(tuple(turn for turn, _ in measured)), sum(error for _, error in measured)
    return [(abs(turn), error, ANGLE_TOLERANCE) for turn, error in measured] + [(*accumulated, LINE_TURN_TOLERANCE)]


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
