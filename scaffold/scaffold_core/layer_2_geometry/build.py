"""
Layer: 2 - Geometry

Rules:
- Build raw geometry facts from Layer 0 source and Layer 1 topology.
- Do not build or mutate topology.
- Do not derive relations, semantic roles, features, or solve data.
"""

from __future__ import annotations

from collections import defaultdict
from math import pi

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity

from scaffold_core.ids import ChainId, PatchChainId, PatchId, SourceEdgeId, SourceFaceId, SourceVertexId, VertexId
from scaffold_core.layer_0_source.marks import SourceMarkKind
from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import Chain, Patch, SurfaceModel, Vertex
from scaffold_core.layer_2_geometry.facts import (
    ChainGeometryFacts,
    ChainSegmentGeometryFacts,
    ChainShapeHint,
    GeometryFactSnapshot,
    PatchChainGeometryFacts,
    PatchGeometryFacts,
    Vector3,
    LocalFaceFanGeometryFacts,
    VertexGeometryFacts,
)
from scaffold_core.layer_2_geometry.measures import (
    EPSILON,
    add,
    angle_between,
    average,
    cross,
    direction_roundoff,
    dot,
    float32_half_widths,
    is_across_the_face,
    keeps_lengths,
    length,
    max_line_distance,
    normalize,
    polygon_vector_error,
    segment_points,
    polyline_chord_area_vector,
    scale,
    single_fold,
    subtract,
    triangle_area_normal_centroid,
)


SAWTOOTH_DETOUR_RATIO = 1.02
# A face whose area is below this fraction of its perimeter squared has no
# width at its own scale (a square has 1/16); the absolute EPSILON on the
# patch area does not see a 0.5 m long face that is 6e-8 m wide.
FACE_NEAR_ZERO_AREA_RATIO = 1.0e-6


def build_geometry_facts(
    source: SourceMeshSnapshot,
    topology: SurfaceModel,
) -> GeometryFactSnapshot:
    """Build raw G2 geometry facts for a topology snapshot."""

    diagnostics: list[Diagnostic] = []
    widths = {v: float32_half_widths(p.position) for v, p in source.vertices.items()}
    patch_facts = {
        patch.id: _build_patch_geometry_facts(source, patch, diagnostics, widths)
        for patch in topology.patches.values()
    }
    chain_facts = {
        chain.id: _build_chain_geometry_facts(source, topology, chain, diagnostics)
        for chain in topology.chains.values()
    }
    selected_face_ids = _selected_face_ids(source)
    corners = {f: _face_corner_angles(source, f) for f in selected_face_ids if len(source.faces[f].vertex_ids) >= 3}
    corner_angles = {f: angles for f, (angles, _) in corners.items()}
    corner_errors = {f: errors for f, (_, errors) in corners.items()}
    source_vertex_angle_sums = _source_vertex_angle_sums(source, corner_angles)
    source_vertex_boundary_flags = _source_vertex_boundary_flags(source, selected_face_ids)
    vertex_facts = {
        vertex.id: _build_vertex_geometry_facts(
            source,
            vertex,
            diagnostics,
            source_vertex_angle_sums,
            source_vertex_boundary_flags,
        )
        for vertex in topology.vertices.values()
    }
    local_face_fan_facts = _build_local_face_fan_geometry_facts(source, topology, corner_angles, corner_errors)
    patch_chain_facts = _build_patch_chain_geometry_facts(source, topology, chain_facts, patch_facts)
    return GeometryFactSnapshot(
        patch_facts=patch_facts,
        chain_facts=chain_facts,
        vertex_facts=vertex_facts,
        local_face_fan_facts=local_face_fan_facts,
        patch_chain_facts=patch_chain_facts,
        diagnostics=tuple(diagnostics),
    )


def _build_patch_chain_geometry_facts(
    source: SourceMeshSnapshot,
    topology: SurfaceModel,
    chain_facts: dict[ChainId, ChainGeometryFacts],
    patch_facts: dict[PatchId, PatchGeometryFacts],
) -> dict[PatchChainId, PatchChainGeometryFacts]:
    face_to_patch_id = {
        source_face_id: patch.id
        for patch in topology.patches.values()
        for source_face_id in patch.source_face_ids
    }
    edge_incidence = _selected_edge_incidence(source, tuple(face_to_patch_id))
    boundary_mark_edge_ids = _marked_patch_boundary_edge_ids(source)
    face_normals = {f: item for p in topology.patches.values()
                    for f, item in zip(p.source_face_ids, patch_facts[p.id].face_normals)}
    facts: dict[PatchChainId, PatchChainGeometryFacts] = {}
    for patch_chain in topology.patch_chains.values():
        chain = topology.chains.get(patch_chain.chain_id)
        chain_fact = chain_facts.get(patch_chain.chain_id)
        if chain is None or chain_fact is None:
            continue
        use_follows_segments = (
            _segments_follow_chain(topology, chain, chain_fact) == (patch_chain.orientation_sign == 1)
        )
        run = chain_fact.source_vertex_run
        is_closed = len(run) > 1 and run[0] == run[-1]
        side_face_ids: list[SourceFaceId | None] = []
        side_normals: list[Vector3 | None] = []
        for segment in chain_fact.segments:
            side_face_id = _side_face_id(
                source,
                segment,
                patch_chain.patch_id,
                edge_incidence.get(segment.source_edge_id, ()),
                face_to_patch_id,
                use_follows_segments,
            )
            side_face_ids.append(side_face_id)
            if side_face_id is None:
                side_normals.append(None)
                continue
            normal, _ = face_normals[side_face_id]
            side_normals.append(normal if length(normal) > EPSILON else None)
        facts[patch_chain.id] = PatchChainGeometryFacts(
            patch_chain_id=patch_chain.id,
            chain_id=patch_chain.chain_id,
            patch_id=patch_chain.patch_id,
            segment_side_face_ids=tuple(side_face_ids),
            segment_side_normals=tuple(side_normals),
            segment_side_normal_errors=tuple(face_normals[f][1] if f is not None else pi for f in side_face_ids),
            segment_fan_normals=tuple(
                _fan_normals(source, segment, first, last, edge_incidence, boundary_mark_edge_ids, face_normals)
                for segment, first, last in zip(
                    chain_fact.segments, side_face_ids, side_face_ids[1:] + side_face_ids[:1 if is_closed else 0])
            ),
        )
    return facts


def _fan_normals(
    source: SourceMeshSnapshot,
    segment: ChainSegmentGeometryFacts,
    first_face_id: SourceFaceId | None,
    last_face_id: SourceFaceId | None,
    edge_incidence: dict[SourceEdgeId, tuple[SourceFaceId, ...]],
    boundary_mark_edge_ids: set[SourceEdgeId],
    face_normals: dict[SourceFaceId, tuple[Vector3, float]],
) -> tuple[tuple[Vector3, float], ...] | None:
    """The normals of the faces between two side faces around the end vertex of a segment, walked edge by edge."""

    if first_face_id == last_face_id:
        return ()
    if first_face_id is None or last_face_id is None:
        return None
    vertex_id = segment.end_source_vertex_id
    face_id, edge_id, between = first_face_id, segment.source_edge_id, []
    for _ in range(len(face_normals)):
        across = [e for e in source.faces[face_id].edge_ids
                  if e != edge_id and vertex_id in source.edges[e].vertex_ids]
        if len(across) != 1:
            return None
        edge_id, = across
        incident = edge_incidence[edge_id]
        if _is_patch_boundary_edge(edge_id, incident, boundary_mark_edge_ids):
            return None
        face_id = incident[0] if incident[1] == face_id else incident[1]
        if face_id == last_face_id:
            return tuple(between)
        if not any(face_normals[face_id][0]):
            return None
        between.append(face_normals[face_id])
    return None


def _segments_follow_chain(
    topology: SurfaceModel,
    chain: Chain,
    chain_fact: ChainGeometryFacts,
) -> bool:
    """Whether the measured segment order runs from the Chain start to its end."""

    if not chain_fact.source_vertex_run or chain.start_vertex_id == chain.end_vertex_id:
        return True
    start_vertex = topology.vertices.get(chain.start_vertex_id)
    if start_vertex is None:
        return True
    return chain_fact.source_vertex_run[0] in start_vertex.source_vertex_ids


def _side_face_id(
    source: SourceMeshSnapshot,
    segment: ChainSegmentGeometryFacts,
    patch_id: PatchId,
    incident_face_ids: tuple[SourceFaceId, ...],
    face_to_patch_id: dict[SourceFaceId, PatchId],
    use_follows_segment: bool,
) -> SourceFaceId | None:
    candidates = tuple(
        source_face_id
        for source_face_id in incident_face_ids
        if face_to_patch_id.get(source_face_id) == patch_id
    )
    if len(candidates) == 1:
        return candidates[0]
    # Both sides of the edge lie in this patch (a seam inside the patch): the
    # face on this side winds the edge in the direction this use runs.
    if use_follows_segment:
        first, second = segment.start_source_vertex_id, segment.end_source_vertex_id
    else:
        first, second = segment.end_source_vertex_id, segment.start_source_vertex_id
    winding = tuple(
        source_face_id
        for source_face_id in candidates
        if _face_winds(source, source_face_id, first, second)
    )
    return winding[0] if len(winding) == 1 else None


def _face_winds(
    source: SourceMeshSnapshot,
    source_face_id: SourceFaceId,
    first: SourceVertexId,
    second: SourceVertexId,
) -> bool:
    vertex_ids = source.faces[source_face_id].vertex_ids
    count = len(vertex_ids)
    return any(
        vertex_ids[index] == first and vertex_ids[(index + 1) % count] == second
        for index in range(count)
    )


def _build_patch_geometry_facts(
    source: SourceMeshSnapshot,
    patch: Patch,
    diagnostics: list[Diagnostic],
    widths: dict[SourceVertexId, Vector3],
) -> PatchGeometryFacts:
    total_area = 0.0
    normal_accumulator = (0.0, 0.0, 0.0)
    centroid_accumulator = (0.0, 0.0, 0.0)
    fallback_points: list[Vector3] = []
    face_normals = []
    face_areas = []
    error = (0.0, 0.0, 0.0)

    for source_face_id in patch.source_face_ids:
        face_points = _face_points(source, source_face_id)
        fallback_points.extend(face_points)
        if len(face_points) < 3:
            face_normals.append(((0.0, 0.0, 0.0), pi))
            face_areas.append(0.)
            continue
        first = face_points[0]
        face_area = 0.0
        face_vector = (0.0, 0.0, 0.0)
        for index in range(1, len(face_points) - 1):
            area, area_vector, triangle_centroid = triangle_area_normal_centroid(
                first,
                face_points[index],
                face_points[index + 1],
            )
            face_area += area
            face_vector = add(face_vector, area_vector)
            total_area += area
            normal_accumulator = add(normal_accumulator, area_vector)
            centroid_accumulator = add(centroid_accumulator, scale(triangle_centroid, area))
        perimeter = sum(
            length(subtract(face_points[(index + 1) % len(face_points)], face_points[index]))
            for index in range(len(face_points))
        )
        ids = source.faces[source_face_id].vertex_ids
        face_error = polygon_vector_error(face_points, tuple(widths[v] for v in ids))
        error = add(error, face_error)
        face_normals.append((normalize(face_vector), direction_roundoff(length(face_vector), length(face_error))))
        face_areas.append(.5 * length(face_vector))
        if perimeter > EPSILON and face_area <= FACE_NEAR_ZERO_AREA_RATIO * perimeter * perimeter:
            diagnostics.append(
                Diagnostic(
                    code="GEOMETRY_FACE_NEAR_ZERO_AREA",
                    severity=DiagnosticSeverity.DEGRADED,
                    message="Face has near-zero area for its perimeter (no width at its own scale).",
                    source="layer_2_geometry.build.build_geometry_facts",
                    entity_ids=(str(patch.id), str(source_face_id)),
                    evidence={"area": face_area, "perimeter": perimeter},
                )
            )

    if total_area <= EPSILON:
        diagnostics.append(
            Diagnostic(
                code="GEOMETRY_PATCH_DEGENERATE_AREA",
                severity=DiagnosticSeverity.DEGRADED,
                message="Patch has zero or near-zero measured area.",
                source="layer_2_geometry.build.build_geometry_facts",
                entity_ids=(str(patch.id),),
                evidence={"area": total_area},
            )
        )
        return PatchGeometryFacts(
            patch_id=patch.id,
            area=0.0,
            normal=(0.0, 0.0, 0.0),
            centroid=average(tuple(fallback_points)),
            area_vector_length=0.0,
            normal_error_radians=pi,
            face_normals=tuple(face_normals),
            face_areas=tuple(face_areas),
        )

    return PatchGeometryFacts(
        patch_id=patch.id,
        area=total_area,
        normal=normalize(normal_accumulator),
        centroid=scale(centroid_accumulator, 1.0 / total_area),
        area_vector_length=0.5 * length(normal_accumulator),  # the cross products are twice the areas
        normal_error_radians=direction_roundoff(length(normal_accumulator), length(error)),
        area_vector_error=scale(error, 0.5),
        face_normals=tuple(face_normals),
        face_areas=tuple(face_areas),
    )


def _build_chain_geometry_facts(
    source: SourceMeshSnapshot,
    topology: SurfaceModel,
    chain: Chain,
    diagnostics: list[Diagnostic],
) -> ChainGeometryFacts:
    source_vertex_run, source_segment_vertex_ids = _source_vertex_run_for_chain(
        source,
        topology,
        chain,
        diagnostics,
    )
    segments = tuple(
        _build_chain_segment_geometry_facts(
            source,
            chain,
            segment_index,
            source_edge_id,
            start_source_vertex_id,
            end_source_vertex_id,
        )
        for segment_index, (source_edge_id, start_source_vertex_id, end_source_vertex_id)
        in enumerate(source_segment_vertex_ids)
    )
    length_total = sum(segment.length for segment in segments)
    segment_vectors = [segment.vector for segment in segments]

    start_point = _topology_vertex_point(source, topology.vertices[chain.start_vertex_id])
    end_point = _topology_vertex_point(source, topology.vertices[chain.end_vertex_id])
    chord = subtract(end_point, start_point)
    chord_length = length(chord)
    chord_direction = normalize(chord)
    straightness = chord_length / length_total if length_total > EPSILON else 0.0
    detour_ratio = length_total / chord_length if chord_length > EPSILON else 0.0
    shape_hint = _chain_shape_hint(
        length_total,
        chord_length,
        detour_ratio,
        segment_vectors,
        chord_direction,
    )

    if length_total <= EPSILON:
        diagnostics.append(
            Diagnostic(
                code="GEOMETRY_CHAIN_ZERO_LENGTH",
                severity=DiagnosticSeverity.DEGRADED,
                message="Chain has zero or near-zero measured length.",
                source="layer_2_geometry.build.build_geometry_facts",
                entity_ids=(str(chain.id),),
                evidence={"length": length_total},
            )
        )

    points = segment_points(segments)

    return ChainGeometryFacts(
        chain_id=chain.id,
        length=length_total,
        chord_length=chord_length,
        chord_direction=chord_direction,
        straightness=straightness,
        shape_hint=shape_hint,
        source_vertex_run=source_vertex_run,
        segments=segments,
        chord_deviation=max_line_distance(points, start_point, end_point),
        chord_area_vector=polyline_chord_area_vector(points),
    )


def _source_vertex_run_for_chain(
    source: SourceMeshSnapshot,
    topology: SurfaceModel,
    chain: Chain,
    diagnostics: list[Diagnostic],
) -> tuple[tuple[SourceVertexId, ...], tuple[tuple[SourceEdgeId, SourceVertexId, SourceVertexId], ...]]:
    if not chain.source_edge_ids:
        return (), ()

    first_edge = source.edges[chain.source_edge_ids[0]]
    attempts = (
        (first_edge.vertex_ids[0], first_edge.vertex_ids[1]),
        (first_edge.vertex_ids[1], first_edge.vertex_ids[0]),
    )
    # The run follows the Chain from its start vertex. A one-edge Chain fits
    # both attempts, so the edge's own vertex order must not decide.
    start_vertex = topology.vertices.get(chain.start_vertex_id)
    if start_vertex is not None and attempts[0][0] not in start_vertex.source_vertex_ids:
        attempts = (attempts[1], attempts[0])
    for first_start_vertex_id, first_end_vertex_id in attempts:
        run = [first_start_vertex_id, first_end_vertex_id]
        segment_vertex_ids = [
            (chain.source_edge_ids[0], first_start_vertex_id, first_end_vertex_id)
        ]
        for source_edge_id in chain.source_edge_ids[1:]:
            edge = source.edges[source_edge_id]
            if edge.vertex_ids[0] == run[-1]:
                start_vertex_id = edge.vertex_ids[0]
                end_vertex_id = edge.vertex_ids[1]
            elif edge.vertex_ids[1] == run[-1]:
                start_vertex_id = edge.vertex_ids[1]
                end_vertex_id = edge.vertex_ids[0]
            else:
                break
            run.append(end_vertex_id)
            segment_vertex_ids.append((source_edge_id, start_vertex_id, end_vertex_id))
        else:
            return tuple(run), tuple(segment_vertex_ids)

    diagnostics.append(
        Diagnostic(
            code="GEOMETRY_CHAIN_SEGMENT_ORDER_DEGRADED",
            severity=DiagnosticSeverity.DEGRADED,
            message="Chain source edges could not be reconstructed as one continuous vertex run.",
            source="layer_2_geometry.build.build_geometry_facts",
            entity_ids=(str(chain.id),),
            evidence={
                "source_edge_ids": tuple(str(source_edge_id) for source_edge_id in chain.source_edge_ids),
            },
        )
    )
    fallback_segments = tuple(
        (
            source_edge_id,
            source.edges[source_edge_id].vertex_ids[0],
            source.edges[source_edge_id].vertex_ids[1],
        )
        for source_edge_id in chain.source_edge_ids
    )
    fallback_run: list[SourceVertexId] = []
    for _, start_vertex_id, end_vertex_id in fallback_segments:
        fallback_run.extend((start_vertex_id, end_vertex_id))
    return tuple(fallback_run), fallback_segments


def _build_chain_segment_geometry_facts(
    source: SourceMeshSnapshot,
    chain: Chain,
    segment_index: int,
    source_edge_id: SourceEdgeId,
    start_source_vertex_id: SourceVertexId,
    end_source_vertex_id: SourceVertexId,
) -> ChainSegmentGeometryFacts:
    start = _source_vertex_point(source, start_source_vertex_id)
    end = _source_vertex_point(source, end_source_vertex_id)
    segment = subtract(end, start)
    segment_length = length(segment)
    return ChainSegmentGeometryFacts(
        chain_id=chain.id,
        source_edge_id=source_edge_id,
        segment_index=segment_index,
        start_source_vertex_id=start_source_vertex_id,
        end_source_vertex_id=end_source_vertex_id,
        start_position=start,
        end_position=end,
        vector=segment,
        length=segment_length,
        direction=normalize(segment),
    )


def _chain_shape_hint(
    length_total: float,
    chord_length: float,
    detour_ratio: float,
    segment_vectors: list[Vector3],
    chord_direction: Vector3,
) -> ChainShapeHint:
    # A straight chain is decided in Layer 3 (roundoff.straight_chord_error, tau): Layer 2 measures the detour only.
    if length_total <= EPSILON or chord_length <= EPSILON:
        return ChainShapeHint.UNKNOWN
    if detour_ratio >= SAWTOOTH_DETOUR_RATIO and _segments_advance_along_chord(
        segment_vectors,
        chord_direction,
    ):
        return ChainShapeHint.SAWTOOTH_STRAIGHT
    return ChainShapeHint.UNKNOWN


def _segments_advance_along_chord(
    segment_vectors: list[Vector3],
    chord_direction: Vector3,
) -> bool:
    return all(dot(segment, chord_direction) > EPSILON for segment in segment_vectors)


def _build_vertex_geometry_facts(
    source: SourceMeshSnapshot,
    vertex: Vertex,
    diagnostics: list[Diagnostic],
    source_vertex_angle_sums: dict[SourceVertexId, float],
    source_vertex_boundary_flags: dict[SourceVertexId, bool],
) -> VertexGeometryFacts:
    points = tuple(_source_vertex_point(source, source_vertex_id) for source_vertex_id in vertex.source_vertex_ids)
    if not points:
        diagnostics.append(
            Diagnostic(
                code="GEOMETRY_VERTEX_MISSING_SOURCE",
                severity=DiagnosticSeverity.DEGRADED,
                message="Topology Vertex has no source vertex reference.",
                source="layer_2_geometry.build.build_geometry_facts",
                entity_ids=(str(vertex.id),),
            )
        )
    interior_angle_sum = sum(
        source_vertex_angle_sums.get(source_vertex_id, 0.0)
        for source_vertex_id in vertex.source_vertex_ids
    )
    is_boundary = any(
        source_vertex_boundary_flags.get(source_vertex_id, True)
        for source_vertex_id in vertex.source_vertex_ids
    )
    angle_defect = (pi if is_boundary else 2.0 * pi) - interior_angle_sum if points else 0.0
    return VertexGeometryFacts(
        vertex_id=vertex.id,
        position=average(points),
        interior_angle_sum=interior_angle_sum,
        angle_defect=angle_defect,
        is_boundary=is_boundary,
    )


def _selected_face_ids(source: SourceMeshSnapshot) -> tuple[SourceFaceId, ...]:
    return tuple(source.selected_face_ids) if source.selected_face_ids else tuple(source.faces)


def _source_vertex_angle_sums(
    source: SourceMeshSnapshot,
    corner_angles: dict[SourceFaceId, tuple[float, ...]],
) -> dict[SourceVertexId, float]:
    angle_sums: dict[SourceVertexId, float] = defaultdict(float)
    for face, angles in corner_angles.items():
        for vid, angle in zip(source.faces[face].vertex_ids, angles):
            angle_sums[vid] += angle
    return dict(angle_sums)


def _face_corner_angles(
    source: SourceMeshSnapshot, source_face_id: SourceFaceId
) -> tuple[tuple[float, ...], tuple[float, ...]]:
    """Interior angles of a face at its corners on its own surface, in corner order, and their errors.

    A bent face with a single fold (single_fold) is measured: a corner is the
    sum of its angles in the two flat parts.

    Any other face is read. The angle between the two edges alone reads a
    reflex corner of an n-gon as its complement to a full turn. The winding
    of the face gives one of three readings, the nearest one: the plain angle
    where the corner turns with the face, its complement (reflex) where it
    turns against it, and pi where the plane of the corner is square to the
    face. The corners of a simple polygon sum to (n - 2) * pi: when the plain
    reading is closer to that sum (a self-crossing or strongly folded face,
    where the winding says nothing), the face keeps the plain reading.

    "Nearest" is a threshold, is_across_the_face: the reading jumps there by
    the turn of the corner in space. The error of a corner read straight, and
    of one that its error can carry over the threshold, holds all of that turn.
    """

    vertex_ids = source.faces[source_face_id].vertex_ids
    count = len(vertex_ids)
    points = tuple(_source_vertex_point(source, vertex_id) for vertex_id in vertex_ids)
    edges = tuple(subtract(points[(index + 1) % count], points[index]) for index in range(count))
    radii = tuple(length(float32_half_widths(point)) for point in points)
    edge_errors = tuple(direction_roundoff(length(edge), radii[index] + radii[(index + 1) % count])
                        for index, edge in enumerate(edges))
    errors = tuple(edge_errors[index - 1] + error for index, error in enumerate(edge_errors))
    plain = tuple(
        angle_between(subtract(points[index - 1], points[index]), subtract(points[(index + 1) % count], points[index]))
        for index in range(count)
    )
    if count <= 3:
        return plain, errors
    face_normal = _face_fan_normal(source, (source_face_id,))
    corner_normals = [cross(edges[index - 1], edge) for index, edge in enumerate(edges)]
    windings = [dot(normal, face_normal) for normal in corner_normals]  # of the length of the normal: 1, 0 or -1
    spans = tuple(map(length, corner_normals))
    wound = tuple(
        pi if is_across_the_face(winding, span) else 2.0 * pi - angle if winding < 0.0 else angle
        for winding, span, angle in zip(windings, spans, plain)
    )
    simple_sum = (count - 2) * pi
    read = wound if abs(sum(wound) - simple_sum) <= abs(sum(plain) - simple_sum) else plain
    positions = dict(zip(vertex_ids, points))
    flat = {v: subtract(point, scale(face_normal, dot(point, face_normal))) for v, point in positions.items()}
    fold = None if keeps_lengths(vertex_ids, positions, flat) else single_fold(vertex_ids, positions)
    if fold:
        parts = defaultdict(float)
        for side in fold[0]:
            rim = [positions[v] for v in side]
            for index, v in enumerate(side):
                parts[v] += angle_between(subtract(rim[index - 1], rim[index]),
                                          subtract(rim[(index + 1) % len(rim)], rim[index]))
        return tuple(parts[v] for v in vertex_ids), errors
    # The corner normal is off by its error over the sine of the turn, which its length holds: so much less may wind.
    reach = (error * length(edges[index - 1]) * length(edges[index]) for index, error in enumerate(errors))
    return read, tuple(
        error + pi - angle if is_across_the_face(max(abs(winding) - off, 0.0), span) else error
        for error, angle, winding, off, span in zip(errors, plain, windings, reach, spans)
    )


def _source_vertex_boundary_flags(
    source: SourceMeshSnapshot,
    source_face_ids: tuple[SourceFaceId, ...],
) -> dict[SourceVertexId, bool]:
    boundary_flags = {
        source_vertex_id: False
        for source_vertex_id in source.vertices
    }
    edge_incidence = _selected_edge_incidence(source, source_face_ids)
    for source_edge_id, incident_face_ids in edge_incidence.items():
        if len(incident_face_ids) == 2:
            continue
        for source_vertex_id in source.edges[source_edge_id].vertex_ids:
            boundary_flags[source_vertex_id] = True
    return boundary_flags


def _build_local_face_fan_geometry_facts(
    source: SourceMeshSnapshot,
    topology: SurfaceModel,
    corner_angles: dict[SourceFaceId, tuple[float, ...]],
    corner_errors: dict[SourceFaceId, tuple[float, ...]],
) -> dict[str, LocalFaceFanGeometryFacts]:
    face_to_patch_id = {
        source_face_id: patch.id
        for patch in topology.patches.values()
        for source_face_id in patch.source_face_ids
    }
    selected_face_ids = tuple(face_to_patch_id)
    edge_incidence = _selected_edge_incidence(source, selected_face_ids)
    boundary_mark_edge_ids = _marked_patch_boundary_edge_ids(source)
    edge_ids_by_vertex: dict[SourceVertexId, list[SourceEdgeId]] = defaultdict(list)
    for source_edge_id, source_edge in source.edges.items():
        for edge_vertex_id in dict.fromkeys(source_edge.vertex_ids):
            edge_ids_by_vertex[edge_vertex_id].append(source_edge_id)

    facts: dict[str, LocalFaceFanGeometryFacts] = {}
    for patch in topology.patches.values():
        faces_by_vertex: dict[SourceVertexId, list[SourceFaceId]] = defaultdict(list)
        for source_face_id in patch.source_face_ids:
            for source_vertex_id in source.faces[source_face_id].vertex_ids:
                faces_by_vertex[source_vertex_id].append(source_face_id)

        for source_vertex_id, source_face_ids in faces_by_vertex.items():
            components = _source_vertex_face_components(
                source,
                patch.id,
                source_vertex_id,
                tuple(source_face_ids),
                face_to_patch_id,
                edge_incidence,
                boundary_mark_edge_ids,
                edge_ids_by_vertex,
            )
            for component_index, component_face_ids in enumerate(components):
                vertex_id = _vertex_id_for_fan_component(
                    topology,
                    patch.id,
                    source_vertex_id,
                    component_index,
                    len(components),
                )
                fan_id = f"local_face_fan:{patch.id}:{vertex_id}"
                facts[fan_id] = LocalFaceFanGeometryFacts(
                    id=fan_id,
                    patch_id=patch.id,
                    vertex_id=vertex_id,
                    source_vertex_id=source_vertex_id,
                    source_face_ids=component_face_ids,
                    normal=_face_fan_normal(source, component_face_ids),
                    interior_angle_sum=_source_vertex_angle_sum(
                        source,
                        source_vertex_id,
                        component_face_ids,
                        corner_angles,
                    ),
                    angle_error_radians=_source_vertex_angle_sum(
                        source, source_vertex_id, component_face_ids, corner_errors,
                    ),
                )

    return facts


def _source_vertex_face_components(
    source: SourceMeshSnapshot,
    patch_id: PatchId,
    source_vertex_id: SourceVertexId,
    source_face_ids: tuple[SourceFaceId, ...],
    face_to_patch_id: dict[SourceFaceId, PatchId],
    edge_incidence: dict[SourceEdgeId, tuple[SourceFaceId, ...]],
    boundary_mark_edge_ids: set[SourceEdgeId],
    edge_ids_by_vertex: dict[SourceVertexId, list[SourceEdgeId]],
) -> tuple[tuple[SourceFaceId, ...], ...]:
    face_set = dict.fromkeys(source_face_ids)  # in source order, as Layer 1 numbers the occurrences
    if len(face_set) <= 1:
        return (tuple(face_set),)

    parents = {source_face_id: source_face_id for source_face_id in face_set}

    def find(source_face_id: SourceFaceId) -> SourceFaceId:
        while parents[source_face_id] != source_face_id:
            parents[source_face_id] = parents[parents[source_face_id]]
            source_face_id = parents[source_face_id]
        return source_face_id

    def union(first: SourceFaceId, second: SourceFaceId) -> None:
        first_root = find(first)
        second_root = find(second)
        if first_root != second_root:
            parents[second_root] = first_root

    for source_edge_id in edge_ids_by_vertex.get(source_vertex_id, ()):
        if _is_patch_boundary_edge(
            source_edge_id,
            edge_incidence.get(source_edge_id, ()),
            boundary_mark_edge_ids,
        ):
            continue
        incident_patch_face_ids = [
            incident_face_id
            for incident_face_id in edge_incidence.get(source_edge_id, ())
            if incident_face_id in face_set
            and face_to_patch_id[incident_face_id] == patch_id
        ]
        for incident_face_id in incident_patch_face_ids[1:]:
            union(incident_patch_face_ids[0], incident_face_id)

    components: dict[SourceFaceId, list[SourceFaceId]] = defaultdict(list)
    for source_face_id in face_set:
        components[find(source_face_id)].append(source_face_id)
    return tuple(map(tuple, components.values()))


def _vertex_id_for_fan_component(
    topology: SurfaceModel,
    patch_id: PatchId,
    source_vertex_id: SourceVertexId,
    component_index: int,
    component_count: int,
) -> VertexId:
    vertex_id = (
        VertexId(f"vertex:{source_vertex_id}")
        if component_count == 1
        else VertexId(f"vertex:{source_vertex_id}:patch_chain:{patch_id}:{component_index}")
    )
    if vertex_id in topology.vertices:
        return vertex_id
    for topology_vertex in sorted(topology.vertices.values(), key=lambda item: str(item.id)):
        if source_vertex_id in topology_vertex.source_vertex_ids:
            return topology_vertex.id
    return vertex_id


def _face_fan_normal(
    source: SourceMeshSnapshot,
    source_face_ids: tuple[SourceFaceId, ...],
) -> Vector3:
    normal_accumulator = (0.0, 0.0, 0.0)
    for source_face_id in source_face_ids:
        face_points = _face_points(source, source_face_id)
        if len(face_points) < 3:
            continue
        first = face_points[0]
        for index in range(1, len(face_points) - 1):
            _area, area_vector, _triangle_centroid = triangle_area_normal_centroid(
                first,
                face_points[index],
                face_points[index + 1],
            )
            normal_accumulator = add(normal_accumulator, area_vector)
    return normalize(normal_accumulator)


def _source_vertex_angle_sum(
    source: SourceMeshSnapshot,
    source_vertex_id: SourceVertexId,
    source_face_ids: tuple[SourceFaceId, ...],
    corner_angles: dict[SourceFaceId, tuple[float, ...]],
) -> float:
    total = 0.0
    for source_face_id in source_face_ids:
        vertex_ids = source.faces[source_face_id].vertex_ids
        if len(vertex_ids) < 3:
            continue
        for index, face_source_vertex_id in enumerate(vertex_ids):
            if face_source_vertex_id != source_vertex_id:
                continue
            total += corner_angles[source_face_id][index]
    return total


def _selected_edge_incidence(
    source: SourceMeshSnapshot,
    source_face_ids: tuple[SourceFaceId, ...],
) -> dict[SourceEdgeId, tuple[SourceFaceId, ...]]:
    incidence: dict[SourceEdgeId, list[SourceFaceId]] = defaultdict(list)
    for source_face_id in source_face_ids:
        for source_edge_id in source.faces[source_face_id].edge_ids:
            incidence[source_edge_id].append(source_face_id)
    return {
        source_edge_id: tuple(source_face_ids)
        for source_edge_id, source_face_ids in incidence.items()
    }


def _marked_patch_boundary_edge_ids(source: SourceMeshSnapshot) -> set[SourceEdgeId]:
    source_edge_ids = set(source.edges)
    return {
        SourceEdgeId(mark.target_id)
        for mark in source.marks
        if mark.target_id in source_edge_ids
        and mark.value
        and mark.kind in (SourceMarkKind.SEAM, SourceMarkKind.USER)
    }


def _is_patch_boundary_edge(
    source_edge_id: SourceEdgeId,
    selected_incident_face_ids: tuple[SourceFaceId, ...],
    boundary_mark_edge_ids: set[SourceEdgeId],
) -> bool:
    if len(selected_incident_face_ids) != 2:
        return True
    return source_edge_id in boundary_mark_edge_ids


def _face_points(source: SourceMeshSnapshot, source_face_id: SourceFaceId) -> tuple[Vector3, ...]:
    return tuple(_source_vertex_point(source, vertex_id) for vertex_id in source.faces[source_face_id].vertex_ids)


def _topology_vertex_point(source: SourceMeshSnapshot, vertex: Vertex) -> Vector3:
    return average(tuple(_source_vertex_point(source, source_vertex_id) for source_vertex_id in vertex.source_vertex_ids))


def _source_vertex_point(source: SourceMeshSnapshot, source_vertex_id: SourceVertexId) -> Vector3:
    return source.vertices[source_vertex_id].position
