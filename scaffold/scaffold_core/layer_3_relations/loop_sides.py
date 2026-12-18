"""
Layer: 3 - Relations

Rules:
- Preserve every oriented BoundaryLoop and its original PatchChain occurrences.
- Measure corners at each use's START on the owning patch, including reflex turns.
- Report structural evidence only. A tolerant line or right corner alone proves no rectangle.
"""

from dataclasses import dataclass
from math import isfinite

from scaffold_core.layer_1_topology.model import BoundaryLoop, BoundaryLoopKind, PatchChain
from scaffold_core.layer_3_relations.chain_refinement import side_status_index
from scaffold_core.layer_3_relations.roundoff import structural_match, uncertain_reached
from scaffold_core.layer_3_relations.run_corners import RIGHT_CORNER_ANGLES


@dataclass(frozen=True)
class LoopSides:
    loop: BoundaryLoop
    uses: tuple[PatchChain, ...]
    opposites: tuple[tuple[PatchChain, PatchChain], ...]
    angles: tuple[float | None, ...]
    lengths: tuple[float | None, ...]
    side_status: tuple[str, ...]
    status: str
    rectangular: bool
    reason: str
    angle_errors: tuple[float, ...]
    length_errors: tuple[float, ...]
    # Rule C mark: an opposite length or a corner that decided the reason lies
    # within its error of the tolerance. No decision reads it.
    uncertain: bool = False

    @property
    def surface_lines(self) -> tuple[bool, ...]:
        """A whole G3 line on this use can have measurable interior turns."""
        # G3 certifies a rail even if accumulated roundoff cannot certify an exact line.
        return tuple(self.status != "UNRESOLVED" and side in ("LINE", "SIDE_TURNS")
                     for side in self.side_status)


def _groups(angles, lengths, angle_errors, length_errors):
    """The (residual, error) groups of a rectangle in the order they are decided: two opposite pairs, all corners."""
    groups = []
    for i in (0, 1):
        scale = max(lengths[i], lengths[i + 2])
        groups.append(((abs(lengths[i] - lengths[i + 2]) / scale, (length_errors[i] + length_errors[i + 2]) / scale),))
    # G3 tolerates small bends and shear. Test the entire opposing pair within the structural budget.
    right = min(RIGHT_CORNER_ANGLES, key=lambda r: max(abs(a - r) for a in angles))
    groups.append(tuple((abs(a - right), e) for a, e in zip(angles, angle_errors)))
    return groups


def _rectangle(side_status, passed):
    """The reason of a four-sided loop from the decisions of its groups (_groups) in order."""
    if "NOT_ONE_SURFACE_LINE" in side_status:
        return "NOT_ONE_SURFACE_LINE"
    for reason, decided in zip(("OPPOSITE_LENGTH_MISMATCH",) * 2 + ("NOT_ALL_RIGHT",), passed):
        if not decided:
            return reason
    if "SIDE_TURNS" in side_status:
        return "SIDE_TURNS"
    return "SURFACE_RECTANGLE"


def _measure(context, loop, fans, shapes):
    top = context.topology_snapshot
    uses = tuple(top.patch_chains[k] for k in loop.patch_chain_ids if k in top.patch_chains)
    facts = tuple(context.geometry_facts.chain_facts.get(u.chain_id) for u in uses)
    lengths = tuple(f.length if f and isfinite(f.length) else None for f in facts)
    corners = tuple(fans.get((u.patch_id, u.start_vertex_id)) for u in uses)
    angles = tuple(f.interior_angle_sum if f else None for f in corners)
    angle_errors = tuple(f.angle_error_radians if f else 0.0 for f in corners)
    length_errors = tuple(sum(s.length_error for s in f.segments) if f else 0.0 for f in facts)
    status = tuple(shapes.get(u.id, "SHAPE_UNRESOLVED") for u in uses)

    def unresolved(reason):
        return LoopSides(loop, uses, (), angles, lengths, status, "UNRESOLVED", False, reason,
                         angle_errors, length_errors)

    if (loop.kind is BoundaryLoopKind.DEGRADED or not uses or len(uses) != len(loop.patch_chain_ids)
            or any(u.patch_id != loop.patch_id or u.loop_id != loop.id or u.position_in_loop != i
                   or u.start_vertex_id is None or u.start_vertex_id != uses[i - 1].end_vertex_id
                   for i, u in enumerate(uses))):
        return unresolved("LOOP_INCOMPLETE")
    if len(uses) != 4:
        return LoopSides(loop, uses, (), angles, lengths, status, "OTHER_ARITY", False, "NOT_FOUR_USES",
                         angle_errors, length_errors)
    if len({u.start_vertex_id for u in uses}) != 4:
        return unresolved("REPEATED_CORNER")
    for side in status:
        if side not in ("LINE", "NOT_ONE_SURFACE_LINE", "SIDE_TURNS"):
            return unresolved(side)
    if None in angles:
        return unresolved("FAN_UNRESOLVED")
    pairs = ((uses[0], uses[2]), (uses[1], uses[3]))
    groups = _groups(angles, lengths, angle_errors, length_errors)
    passed = [all(structural_match(residual, error) for residual, error in group) for group in groups]
    reason = _rectangle(status, passed)
    # Rule C mark of the groups the reason reached; a loop that is not one line on every side reached none.
    uncertain = "NOT_ONE_SURFACE_LINE" not in status and uncertain_reached(groups, passed)
    return LoopSides(loop, uses, pairs, angles, lengths, status, "FOUR_SIDED", reason == "SURFACE_RECTANGLE", reason,
                     angle_errors, length_errors, uncertain)


def loop_sides(context) -> tuple[LoopSides, ...]:
    """One reading per G1 loop, retaining measurements even at other arities."""
    if context.topology_snapshot is None or context.geometry_facts is None:
        raise ValueError("LOOP_SIDES_REQUIRES_TOPOLOGY_AND_GEOMETRY")
    fans = {}
    for fan in context.geometry_facts.local_face_fan_facts.values():
        key = fan.patch_id, fan.vertex_id
        angle = fan.interior_angle_sum
        fans[key] = fan if key not in fans and isfinite(angle) and angle > 0 else None
    shapes = side_status_index(context)
    return tuple(_measure(context, loop, fans, shapes) for loop in context.topology_snapshot.loops.values())
