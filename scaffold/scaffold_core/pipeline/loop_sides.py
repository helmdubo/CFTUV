"""
Layer: pipeline

Rules:
- Preserve every oriented BoundaryLoop and its original PatchChain occurrences.
- Measure corners at each use's START on the owning patch, including reflex turns.
- Report structural evidence only. A tolerant line or right corner alone proves no rectangle.
"""

from collections import defaultdict
from dataclasses import dataclass
from math import isclose, isfinite

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.layer_1_topology.model import BoundaryLoop, BoundaryLoopKind, PatchChain
from scaffold_core.layer_2_geometry.measures import float32_radius
from scaffold_core.layer_3_relations.model import PatchChainShapeKind
from scaffold_core.layer_3_relations.roundoff import roundoff_match
from scaffold_core.layer_3_relations.run_corners import RIGHT_CORNER_ANGLES
from scaffold_core.pipeline.chain_plane import chain_geometry_problem
from scaffold_core.pipeline.context import PipelineContext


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

    @property
    def surface_lines(self) -> tuple[bool, ...]:
        """A whole G3 line on this use can have measurable interior turns."""
        # G3 certifies a rail even if accumulated roundoff cannot certify an exact line.
        return tuple(self.status != "UNRESOLVED" and side in ("LINE", "SIDE_TURNS", "UNCERTAIN")
                     for side in self.side_status)


def _side_status(chain, facts, use, pieces):
    problem = chain_geometry_problem(chain, facts, use)
    if problem:
        return "SIDE_DEGENERATE" if problem == "DEGENERATE_SEGMENT" else "SIDE_INCOMPLETE"
    if (not isfinite(facts.length) or facts.length <= 0
            or any(not any(s.direction)
                   or not all(map(isfinite, s.direction)) for s in facts.segments)):
        return "SIDE_DEGENERATE"
    indices = sorted(i for piece in pieces for i in piece.segment_indices)
    if (indices != list(range(len(facts.segments)))
            or not isclose(sum(p.length for p in pieces), facts.length, rel_tol=DEFAULT_FLOAT_EPSILON)
            or any(piece.chain_id != use.chain_id or piece.patch_id != use.patch_id
                   or not piece.segment_indices or piece.kind is PatchChainShapeKind.UNRESOLVED
                   for piece in pieces)):
        return "SHAPE_UNRESOLVED"
    if len(pieces) != 1 or pieces[0].kind is not PatchChainShapeKind.SURFACE_LINE:
        return "NOT_ONE_SURFACE_LINE"
    piece = pieces[0]
    if len(piece.measured_turns) != len(facts.segments) - 1:
        return "SHAPE_UNRESOLVED"
    return line_precision(piece.measured_turns, piece.surface_turning_total)


def line_precision(turns, total):
    if (all(abs(a) <= DEFAULT_FLOAT_EPSILON for a, _ in turns)
            and abs(total) <= DEFAULT_FLOAT_EPSILON):
        return "LINE"
    matches = [roundoff_match(abs(a), e) for a, e in turns]
    matches.append(roundoff_match(abs(total), sum(e for _, e in turns)))
    if False in matches:
        return "SIDE_TURNS"
    return "UNCERTAIN" if None in matches else "LINE"


def _rectangle(side_status, angles, lengths, angle_errors, length_errors):
    if "UNCERTAIN" in side_status:
        return "UNCERTAIN"
    if "NOT_ONE_SURFACE_LINE" in side_status:
        return "NOT_ONE_SURFACE_LINE"
    for i in (0, 1):
        scale = max(lengths[i], lengths[i + 2])
        match = roundoff_match(abs(lengths[i] - lengths[i + 2]) / scale,
                               (length_errors[i] + length_errors[i + 2]) / scale)
        if not match:
            return "UNCERTAIN" if match is None else "OPPOSITE_LENGTH_MISMATCH"
    # G3 tolerates small bends and shear. Only roundoff is admissible here.
    right = min(RIGHT_CORNER_ANGLES, key=lambda r: max(abs(a - r) for a in angles))
    matches = tuple(roundoff_match(abs(a - right), e) for a, e in zip(angles, angle_errors))
    if False in matches:
        return "NOT_ALL_RIGHT"
    if None in matches:
        return "UNCERTAIN"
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
    length_errors = tuple(sum(float32_radius(s.start_position) + float32_radius(s.end_position)
                              for s in f.segments) if f else 0.0 for f in facts)
    status = tuple(_side_status(top.chains.get(u.chain_id), f, u, shapes.get(u.id, ()))
                   for u, f in zip(uses, facts))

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
        if side not in ("LINE", "NOT_ONE_SURFACE_LINE", "SIDE_TURNS", "UNCERTAIN"):
            return unresolved(side)
    if None in angles:
        return unresolved("FAN_UNRESOLVED")
    pairs = ((uses[0], uses[2]), (uses[1], uses[3]))
    reason = _rectangle(status, angles, lengths, angle_errors, length_errors)
    return LoopSides(loop, uses, pairs, angles, lengths, status, "FOUR_SIDED", reason == "SURFACE_RECTANGLE", reason,
                     angle_errors, length_errors)


def loop_sides(context: PipelineContext) -> tuple[LoopSides, ...]:
    """One reading per G1 loop, retaining measurements even at other arities."""
    if context.topology_snapshot is None or context.geometry_facts is None:
        raise ValueError("LOOP_SIDES_REQUIRES_TOPOLOGY_AND_GEOMETRY")
    fans = {}
    for fan in context.geometry_facts.local_face_fan_facts.values():
        key = fan.patch_id, fan.vertex_id
        angle = fan.interior_angle_sum
        fans[key] = fan if key not in fans and isfinite(angle) and angle > 0 else None
    shapes = defaultdict(list)
    if context.relation_snapshot is not None:
        for piece in context.relation_snapshot.patch_chain_shape_relations:
            shapes[piece.patch_chain_id].append(piece)
    return tuple(_measure(context, loop, fans, shapes) for loop in context.topology_snapshot.loops.values())
