"""
Layer: 3 - Relations

Rules:
- Build evidence-only PatchChainShapeRelation records per PatchChain use and piece.
- Judge a piece on its own patch side only: no world axis, no H/V, no patch types.
- Leave the use identity intact. Chain refinement reads its measured intervals.
- Report a disagreement between the face angle sum and the turn law as a diagnostic, never as a silent choice.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import pi, radians, sin

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.core.evidence import Evidence
from scaffold_core.ids import PatchId, SourceVertexId
from scaffold_core.layer_1_topology.model import PatchChain, SurfaceModel
from scaffold_core.layer_2_geometry.facts import (
    ChainGeometryFacts,
    ChainSegmentGeometryFacts,
    GeometryFactSnapshot,
    LocalFaceFanGeometryFacts,
    PatchChainGeometryFacts,
    Vector3,
)
from scaffold_core.layer_2_geometry.measures import (
    COLLINEAR_SINE,
    EPSILON,
    angle_between,
    cross,
    direction_roundoff,
    dot,
    float32_radius,
    length,
    max_plane_distance,
    normalize,
    plane_tilt,
    polyline_plane_normal,
    scale,
    subtract,
)
from scaffold_core.layer_3_relations.direction_families import GEODESIC_STRAIGHT_TOLERANCE
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, PatchChainShapeRelation
from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE, roundoff_match, segment_error, structural_match


POLICY_NAME = "patch_chain_shape_v0"
SOURCE = "layer_3_relations.patch_chain_shape"
# Surface turns on real meshes cluster at 0-3, 6-30 and 80-100 degrees. 42
# sits between a regular 9-gon (40) and an 8-gon (45): an 8-gon is cornered,
# a 9-gon and finer is a curve.
SURFACE_CORNER_MIN_TURN = radians(42.0)
# A surface line is also straight in total: the largest |partial sum| of its
# signed vertex surface turns (a zigzag stays small, a slow arc grows). Over
# every line piece of the captures and buildings that sum is at most 1.9
# degrees on the buildings and 5.5 on Main_wall (its hole rims, two inner
# vertices each), and next comes the bottom ring of collumn|f1 at 36.5
# (16 segments, at most 3.9 per vertex) and the rail of u_rounded|f111 at 90.
# 15 sits in that gap.
SURFACE_LINE_MAX_ACCUMULATED_TURN = radians(15.0)
LAW_ERROR_MAX = radians(5.0)
PLANAR_RELATIVE_DEVIATION = 0.01
LAW_MISMATCH_CODE = "PATCH_CHAIN_SHAPE_LAW_MISMATCH"
UNRESOLVED_OCCURRENCE_CODE = "PATCH_CHAIN_SHAPE_OCCURRENCE_UNRESOLVED"


@dataclass(frozen=True)
class _VertexTurn:
    """Surface turn at one interior chain vertex on one PatchChain side."""

    source_vertex_id: SourceVertexId
    surface_turn: float | None
    law_error: float | None
    angle_error: float = 0.0

    @property
    def corner(self):
        # Do not fuse adjacent pieces if the measured turn can be a corner.
        # An unresolved fan cannot supply that evidence.
        return (self.surface_turn is not None and
                (abs(self.surface_turn) >= SURFACE_CORNER_MIN_TURN or self.uncertain_corner))

    @property
    def uncertain_corner(self):
        return (self.surface_turn is not None and self.angle_error > 0
                and roundoff_match(abs(abs(self.surface_turn) - SURFACE_CORNER_MIN_TURN), self.angle_error) is True)


def build_patch_chain_shape_relations(
    topology: SurfaceModel,
    geometry: GeometryFactSnapshot,
) -> tuple[tuple[PatchChainShapeRelation, ...], tuple[Diagnostic, ...]]:
    """Build shape evidence for every PatchChain use, cut at surface corners."""

    fans_by_patch_source_vertex = _fans_by_patch_source_vertex(geometry)
    relations: list[PatchChainShapeRelation] = []
    diagnostics: list[Diagnostic] = []
    for patch_chain in sorted(topology.patch_chains.values(), key=lambda item: str(item.id)):
        chain_fact = geometry.chain_facts.get(patch_chain.chain_id)
        if chain_fact is None or not chain_fact.segments:
            continue
        side = geometry.patch_chain_facts.get(patch_chain.id)
        start_vertex = topology.vertices.get(patch_chain.start_vertex_id) if patch_chain.start_vertex_id else None
        records, use_diagnostics = _patch_chain_shape(
            patch_chain,
            chain_fact,
            side,
            fans_by_patch_source_vertex,
            start_vertex.source_vertex_ids if start_vertex is not None else (),
        )
        relations.extend(records)
        diagnostics.extend(use_diagnostics)
    return tuple(relations), tuple(diagnostics)


def _fans_by_patch_source_vertex(
    geometry: GeometryFactSnapshot,
) -> dict[tuple[PatchId, SourceVertexId], tuple[LocalFaceFanGeometryFacts, ...]]:
    fans: dict[tuple[PatchId, SourceVertexId], list[LocalFaceFanGeometryFacts]] = {}
    for fan in geometry.local_face_fan_facts.values():
        fans.setdefault((fan.patch_id, fan.source_vertex_id), []).append(fan)
    return {key: tuple(sorted(values, key=lambda item: item.id)) for key, values in fans.items()}


def _tangent_arcs(segments, turns, closed, use, diagnostics):
    """Identify a circular profile from its tangent at both ends and all chords.

    Reflecting the incoming tangent in a chord gives the outgoing tangent.
    The cross product divided by chord length is the oriented inverse diameter.
    No condition on the relative lengths of the arc and its supports.
    """
    n = len(segments)
    limit = STRUCTURAL_TOLERANCE * sum(s.length for s in segments)
    for start in range(n) if closed else range(1, n - 2):
        tangent = segments[start-1].direction
        origin = segments[start].start_position
        chords = []
        interior = []
        for i in range(start, start + n - 2 if closed else n - 1):
            chord = subtract(segments[i % n].end_position, origin)
            span = length(chord)
            # A returning arc (more than half a circle) reverses progress
            # along the entry tangent. It cannot be an intervening side.
            if span <= EPSILON or dot(tangent, chord) < -STRUCTURAL_TOLERANCE * span:
                break
            normal = cross(tangent, chord)
            if i == start and length(normal) <= STRUCTURAL_TOLERANCE * span:
                break
            curvature = scale(normal, 1. / span**2)
            # Stop if even the entire chain cannot cover the discrepancy
            # between two successive estimates of the inverse diameter.
            if chords and length(subtract(chords[-1][0], scale(curvature, chords[-1][1]))) > (
                    1 + chords[-1][1] / span**2) * limit:
                break
            reflected = subtract(scale(chord, 2 * dot(tangent, chord) / span**2), tangent)
            end = (i + 1) % n
            mismatch = length(subtract(reflected, segments[end].direction))
            if interior:
                # A rotation of the reflecting chord doubles the angular
                # error. Propagate both measured support directions too.
                radius = float32_radius(origin) + float32_radius(segments[end].start_position)
                error = segment_error(segments[start-1]) + segment_error(segments[end]) + 2*direction_roundoff(span, radius)
                if mismatch <= STRUCTURAL_TOLERANCE + error and not is_surface_line(interior):
                    drift = max(length(subtract(v, scale(curvature, d))) for v, d in chords) / span
                    residual = max(mismatch, drift)
                    verdict = structural_match(residual, error)
                    if verdict:
                        yield start, end, tuple(j % n for j in range(start + 1, i + 1))
                    elif verdict is None:
                        diagnostics.append(Diagnostic(
                            "PATCH_CHAIN_ARC_UNCERTAIN", DiagnosticSeverity.INFO,
                            "Insufficient precision to distinguish a tangent arc", SOURCE,
                            (use, segments[start].start_source_vertex_id, segments[end].start_source_vertex_id),
                            {"residual": residual, "error": error, "budget": STRUCTURAL_TOLERANCE},
                        ))
                    break
            turn = turns[end].surface_turn
            if turn is None or (interior and interior[0] * turn <= 0.):
                break
            interior.append(turn)
            chords.append((normal, span**2))


def _patch_chain_shape(
    patch_chain: PatchChain,
    chain_fact: ChainGeometryFacts,
    side: PatchChainGeometryFacts | None,
    fans_by_patch_source_vertex,
    use_start_source_vertex_ids: tuple[SourceVertexId, ...] = (),
) -> tuple[list[PatchChainShapeRelation], list[Diagnostic]]:
    face_ids = side.segment_side_face_ids if side is not None else ()
    normals = side.segment_side_normals if side is not None else ()
    ordered = [
        (segment, _item(face_ids, position), _item(normals, position))
        for position, segment in enumerate(chain_fact.segments)
    ]
    ordered = _rotated_to_use_start(ordered, use_start_source_vertex_ids)
    segments = tuple(item[0] for item in ordered)
    side_face_ids = tuple(item[1] for item in ordered)
    side_normals = tuple(item[2] for item in ordered)

    # Interior vertex k sits between segments k-1 and k. A closed chain is
    # rotated to start at this use's own start vertex, so that vertex is a piece
    # end and the Chain's closing vertex is judged like any interior vertex.
    def turn_before(index: int) -> _VertexTurn:
        fan = _side_fan(
            fans_by_patch_source_vertex.get((patch_chain.patch_id, segments[index].start_source_vertex_id), ()),
            side_face_ids[index - 1],
            side_face_ids[index],
        )
        return _vertex_turn(segments[index - 1], segments[index], fan)

    closed = (patch_chain.start_vertex_id == patch_chain.end_vertex_id
              and segments[0].start_source_vertex_id == segments[-1].end_source_vertex_id)
    turns = [turn_before(0) if closed else None] + [turn_before(i) for i in range(1, len(segments))]
    # On an uncut loop the arbitrary first edge may bisect a real arc.
    # Even one real corner supplies the start and end of the whole arc.
    # A cut ring instead has two occurrences, so its start stays fixed.
    corners = {i for i, t in enumerate(turns) if t and t.corner}
    ambiguous = [t for t in turns if t and t.uncertain_corner]
    # A solitary turn can separate two measured lines even below the
    # polygon corner threshold. Require a straight station on both sides.
    for index in range(len(turns)) if closed else range(2, len(turns)-1):
        turn = turns[index]
        if (turn.surface_turn is not None and abs(turn.surface_turn) > GEODESIC_STRAIGHT_TOLERANCE
                and all(t.surface_turn is not None and structural_match(abs(t.surface_turn), t.angle_error)
                        for t in (turns[index-1], turns[(index+1) % len(turns)]))):
            corners.add(index)
    arcs = set()
    diagnostics = []
    for start, end, interior in _tangent_arcs(segments, turns, closed, patch_chain.id, diagnostics):
        arcs.add(tuple(segments[i].segment_index for i in (start, *interior)))
        corners.difference_update(interior)
        corners.update((start, end))
    if closed and corners and turns[0].surface_turn is not None:
        first = min(corners)
        segments = segments[first:] + segments[:first]
        side_normals = side_normals[first:] + side_normals[:first]
        turns = turns[first:] + turns[:first]
        corners = {i - first for i in corners}
    breaks = sorted({0, *corners, len(segments)})
    pieces = [(a, b - 1) for a, b in zip(breaks, breaks[1:])]

    records: list[PatchChainShapeRelation] = []
    diagnostics.extend(Diagnostic(
        code="PATCH_CHAIN_CORNER_UNCERTAIN", severity=DiagnosticSeverity.INFO,
        message="Kept the span boundary inside the measured angular uncertainty",
        source=SOURCE, entity_ids=(str(patch_chain.id), str(t.source_vertex_id)),
        evidence={"angle": t.surface_turn, "error": t.angle_error},
    ) for t in ambiguous)
    for piece_index, (first, last) in enumerate(pieces):
        interior = tuple(turns[first + 1:last + 1])
        record = _piece_record(
            patch_chain,
            piece_index,
            segments[first:last + 1],
            tuple(side_normals[first:last + 1]),
            interior,
            tuple(s.segment_index for s in segments[first:last + 1]) in arcs,
        )
        records.append(record)
        diagnostics.extend(_piece_diagnostics(record, interior))
    return records, diagnostics


def _rotated_to_use_start(ordered: list, use_start_source_vertex_ids: tuple[SourceVertexId, ...]) -> list:
    """Rotate a closed chain's segments to start at the use's own start vertex."""

    if len(ordered) < 2 or ordered[0][0].start_source_vertex_id != ordered[-1][0].end_source_vertex_id:
        return ordered
    for position, item in enumerate(ordered):
        if item[0].start_source_vertex_id in use_start_source_vertex_ids:
            return ordered[position:] + ordered[:position]
    return ordered


def _item(values: tuple, index: int):
    return values[index] if index < len(values) else None


def _side_fan(
    fans: tuple[LocalFaceFanGeometryFacts, ...],
    previous_side_face_id,
    next_side_face_id,
) -> LocalFaceFanGeometryFacts | None:
    """The face fan at this vertex occurrence that holds the side faces of both chain edges."""

    if len(fans) == 1:
        return fans[0]
    if previous_side_face_id is None or next_side_face_id is None:
        return None
    holding = tuple(
        fan
        for fan in fans
        if previous_side_face_id in fan.source_face_ids and next_side_face_id in fan.source_face_ids
    )
    return holding[0] if len(holding) == 1 else None


def _vertex_turn(
    previous: ChainSegmentGeometryFacts,
    following: ChainSegmentGeometryFacts,
    fan: LocalFaceFanGeometryFacts | None,
) -> _VertexTurn:
    source_vertex_id = following.start_source_vertex_id
    if fan is None:
        return _VertexTurn(source_vertex_id, None, None)
    surface_turn = fan.interior_angle_sum - pi
    return _VertexTurn(source_vertex_id, surface_turn, _law_error(previous, following, fan, surface_turn),
                       fan.angle_error_radians)


def _law_error(
    previous: ChainSegmentGeometryFacts,
    following: ChainSegmentGeometryFacts,
    fan: LocalFaceFanGeometryFacts,
    surface_turn: float,
) -> float | None:
    """|3D turn x sin(local tilt) - |surface turn||, or None without a local plane."""

    normal = cross(previous.vector, following.vector)
    if length(normal) <= COLLINEAR_SINE * previous.length * following.length:
        return None
    local_tilt = plane_tilt(normalize(normal), fan.normal)
    if local_tilt is None:
        return None
    predicted = angle_between(previous.vector, following.vector) * sin(local_tilt)
    return abs(predicted - abs(surface_turn))


def _piece_record(
    patch_chain: PatchChain,
    piece_index: int,
    segments: tuple[ChainSegmentGeometryFacts, ...],
    side_normals: tuple[Vector3 | None, ...],
    interior: tuple[_VertexTurn, ...],
    tangent_arc: bool = False,
) -> PatchChainShapeRelation:
    piece_length = sum(segment.length for segment in segments)
    points = (segments[0].start_position,) + tuple(segment.end_position for segment in segments)
    plane_normal = polyline_plane_normal(points) if len(points) >= 3 else None
    is_planar = plane_normal is None or (
        max_plane_distance(_distinct_closed_points(points), plane_normal)
        <= PLANAR_RELATIVE_DEVIATION * piece_length
    )
    tilts = (
        tuple(
            tilt
            for normal in side_normals
            if normal is not None
            for tilt in (plane_tilt(plane_normal, normal),)
            if tilt is not None
        )
        if plane_normal is not None
        else ()
    )
    resolved_turns = tuple(turn.surface_turn for turn in interior if turn.surface_turn is not None)
    law_errors = tuple(turn.law_error for turn in interior if turn.law_error is not None)
    law_error_max = max(law_errors, default=0.0)
    occurrence_unresolved = len(resolved_turns) != len(interior)
    law_mismatch = law_error_max > LAW_ERROR_MAX
    if occurrence_unresolved or law_mismatch:
        kind = PatchChainShapeKind.UNRESOLVED
    elif is_surface_line(resolved_turns):
        kind = PatchChainShapeKind.SURFACE_LINE
    else:
        kind = PatchChainShapeKind.SURFACE_CURVE
    return PatchChainShapeRelation(
        id=f"patch_chain_shape:{patch_chain.id}:{piece_index}",
        patch_chain_id=patch_chain.id,
        chain_id=patch_chain.chain_id,
        patch_id=patch_chain.patch_id,
        kind=kind,
        segment_indices=tuple(segment.segment_index for segment in segments),
        start_source_vertex_id=segments[0].start_source_vertex_id,
        end_source_vertex_id=segments[-1].end_source_vertex_id,
        length=piece_length,
        surface_turn_max=max((abs(turn) for turn in resolved_turns), default=0.0),
        surface_turning_total=sum(resolved_turns),
        measured_turns=tuple((t.surface_turn, t.angle_error) for t in interior if t.surface_turn is not None),
        tangent_arc=tangent_arc and kind is PatchChainShapeKind.SURFACE_CURVE,
        tilt_min=min(tilts) if tilts else None,
        tilt_max=max(tilts) if tilts else None,
        is_planar=is_planar,
        law_error_max=law_error_max,
        confidence=0.0 if kind is PatchChainShapeKind.UNRESOLVED else 1.0,
        evidence=(
            Evidence(
                source=SOURCE,
                summary="per-side shape of one PatchChain piece between surface corners",
                data={
                    "policy": POLICY_NAME,
                    "surface_corner_min_turn": SURFACE_CORNER_MIN_TURN,
                    "surface_line_tolerance": GEODESIC_STRAIGHT_TOLERANCE,
                    "surface_line_max_accumulated_turn": SURFACE_LINE_MAX_ACCUMULATED_TURN,
                    "accumulated_turn": _accumulated_turn(resolved_turns),
                    "law_error_max_allowed": LAW_ERROR_MAX,
                    "interior_source_vertex_ids": tuple(str(turn.source_vertex_id) for turn in interior),
                    "surface_turns": tuple(turn.surface_turn for turn in interior),
                    "law_errors": tuple(turn.law_error for turn in interior),
                    "occurrence_unresolved": occurrence_unresolved,
                    "law_mismatch": law_mismatch,
                },
            ),
        ),
    )


def is_surface_line(turns):
    """Use the same local and accumulated evidence for a piece or a subinterval."""
    return (all(abs(turn) <= GEODESIC_STRAIGHT_TOLERANCE for turn in turns)
            and _accumulated_turn(turns) <= SURFACE_LINE_MAX_ACCUMULATED_TURN)


def _accumulated_turn(turns: tuple[float, ...]) -> float:
    """Largest |partial sum| of the signed vertex turns, walked along the piece."""

    total = 0.0
    largest = 0.0
    for turn in turns:
        total += turn
        largest = max(largest, abs(total))
    return largest


def _distinct_closed_points(points: tuple[Vector3, ...]) -> tuple[Vector3, ...]:
    # A closed piece repeats its first vertex at the end; count it once.
    if len(points) > 1 and length(subtract(points[-1], points[0])) <= EPSILON:
        return points[:-1]
    return points


def _piece_diagnostics(
    record: PatchChainShapeRelation,
    interior: tuple[_VertexTurn, ...],
) -> list[Diagnostic]:
    diagnostics: list[Diagnostic] = []
    for turn in interior:
        if turn.surface_turn is None:
            diagnostics.append(Diagnostic(
                code=UNRESOLVED_OCCURRENCE_CODE,
                severity=DiagnosticSeverity.DEGRADED,
                message=(
                    f"{record.patch_chain_id}: no single face fan of {record.patch_id} holds the chain "
                    f"edges at {turn.source_vertex_id}; piece shape is UNRESOLVED"
                ),
                source=SOURCE,
                entity_ids=(str(record.patch_chain_id), str(turn.source_vertex_id), record.id),
                evidence={"patch_id": str(record.patch_id)},
            ))
        elif turn.law_error is not None and turn.law_error > LAW_ERROR_MAX:
            diagnostics.append(Diagnostic(
                code=LAW_MISMATCH_CODE,
                severity=DiagnosticSeverity.DEGRADED,
                message=(
                    f"{record.patch_chain_id}: surface turn at {turn.source_vertex_id} disagrees with "
                    f"3D turn x sin(tilt) by {turn.law_error:.4f} rad; piece shape is UNRESOLVED"
                ),
                source=SOURCE,
                entity_ids=(str(record.patch_chain_id), str(turn.source_vertex_id), record.id),
                evidence={
                    "patch_id": str(record.patch_id),
                    "surface_turn": turn.surface_turn,
                    "law_error": turn.law_error,
                    "law_error_max_allowed": LAW_ERROR_MAX,
                },
            ))
    return diagnostics
