"""
Layer: 3 - Relations

Rules:
- Build RunCornerRelation v0 evidence: the patch's own interior angle where
  two directional-run ends meet in one patch-use view.
- Build RunBridgedCornerRelation evidence from the complete signed turn
  between supports, retaining every tangent of a curved bridge.
- A corner is the END of a run and the START of the next run in the walk of their loop: one corner for each
  time the boundary passes a vertex. Its angle is the Layer 2 face fan that holds the faces beside the two runs;
  its kind is roundoff.angle_kind, the one predicate of the straight and the right angle.
- Evidence only: create no family, crossing, rail, node or Layer 1 identity.
- Do not use world directions, UV, solve, feature, API, UI or runtime semantics.
"""

from __future__ import annotations

from collections import defaultdict
from math import fsum, pi
from types import MappingProxyType
from typing import Mapping

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot
from scaffold_core.layer_3_relations.roundoff import angle_kind, angle_uncertain, corner_residual
from scaffold_core.layer_3_relations.model import (
    PatchChainDirectionalEvidence,
    PatchChainEndpointRole,
    PatchChainShapeKind,
    RunBridgedCornerRelation,
    RunCornerKind,
    RunCornerRelation,
)


def build_run_corner_relations(
    geometry: GeometryFactSnapshot,
    runs: tuple[PatchChainDirectionalEvidence, ...],
    declared: Mapping[tuple[str, str], float] = MappingProxyType({}),
) -> tuple[tuple[RunCornerRelation, ...], tuple[Diagnostic, ...]]:
    """The corners of every loop, in source order: runs come so, in the walk of each use.

    declared: the angle a declared form (Layer 4) gives a pair (arriving, leaving) in place of the measured one.
    """
    loops = defaultdict(list)
    for run in sorted(runs, key=lambda e: e.position_in_loop):
        loops[run.patch_id, run.loop_id].append(run)
    fans = {(fan.source_vertex_id, face): fan
            for fan in geometry.local_face_fan_facts.values() for face in fan.source_face_ids}
    side_faces = {(use_id, segment.segment_index): face for use_id, use in geometry.patch_chain_facts.items()
                  for segment, face in zip(geometry.chain_facts[use.chain_id].segments, use.segment_side_face_ids)}

    def fan_at(run, vertex, segment):
        """The patch has one fan at a vertex for each pass of its boundary: the one with the face beside the run."""
        return fans.get((vertex, side_faces.get((run.patch_chain_id, segment))))

    records, unmeasured = [], []
    for walk in loops.values():
        for arriving, leaving in zip(walk, walk[1:] + walk[:1]):
            vertex = arriving.end_source_vertex_id
            if leaving.start_source_vertex_id != vertex:
                continue  # an edge without a length, so without a run, lies between the two: no corner
            fan = fan_at(arriving, vertex, arriving.segment_indices[-1 if arriving.orientation_sign > 0 else 0])
            if fan is None or fan is not fan_at(
                    leaving, vertex, leaving.segment_indices[0 if leaving.orientation_sign > 0 else -1]):
                unmeasured.append(f"{arriving.id}:{leaving.id}")
                continue
            angle = declared.get((arriving.id, leaving.id), fan.interior_angle_sum)
            records.append(RunCornerRelation(
                id=f"run_corner:{vertex}:{arriving.id}:{leaving.id}",
                kind=angle_kind(angle),
                patch_id=fan.patch_id,
                source_vertex_id=vertex,
                first_directional_evidence_id=arriving.id,
                first_endpoint_role=PatchChainEndpointRole.END,
                second_directional_evidence_id=leaving.id,
                second_endpoint_role=PatchChainEndpointRole.START,
                interior_angle_sum=angle,
                angle_error_radians=fan.angle_error_radians,
                confidence=min(arriving.confidence, leaving.confidence),
                uncertain=angle_uncertain(corner_residual(angle), fan.angle_error_radians),
            ))
    return tuple(records), () if not unmeasured else (Diagnostic(
        "RUN_CORNER_UNMEASURED", DiagnosticSeverity.WARNING,
        f"{len(unmeasured)} pair(s) of runs meet at a vertex without one fan of faces between them (an edge with more "
        "than two faces of the patch): no corner", "layer_3_relations.run_corners", tuple(unmeasured)),)


def turns(corners: tuple[RunCornerRelation, ...]) -> dict[tuple[str, str], RunCornerRelation]:
    """The corner of each pair (arriving run, leaving run)."""
    return {_arriving_leaving(corner): corner for corner in corners}


def build_run_bridged_corner_relations(
    run_corner_relations: tuple[RunCornerRelation, ...],
    patch_chain_spans=None,
    rounded=(),
) -> tuple[RunBridgedCornerRelation, ...]:
    """Right corners over a curved span or a single chamfer.

    A directional run is straight on the surface, so along it the boundary
    does not turn; it turns only at corners, by pi - interior angle. For
    arriving run A, bridge C and leaving run B of one loop, with A.END-C.START
    and C.END-B.START both OTHER corners, the turn from A to B is the sum of
    the two turns: the corners together make the angle first + second - pi.
    A curve adds its own interior turns. Its outer contacts may approach
    tangency as the sampling density increases. A path has no length limit.
    """

    paths, lines, arcs = {}, set(), set()
    if rounded:
        for use, spans in patch_chain_spans.items():
            for span in spans:
                ids = span.directional_evidence_ids
                if span.kind is PatchChainShapeKind.SURFACE_LINE:
                    lines.update(ids)
                elif ids and (use, frozenset(span.segment_indices)) in rounded:
                    arcs.update(ids)
                    paths[ids[0]] = span
    other_corners: list[tuple[str, str, RunCornerRelation]] = []
    for corner in run_corner_relations:
        pair = _arriving_leaving(corner)
        if pair is not None and (corner.kind is RunCornerKind.OTHER or paths):
            other_corners.append((pair[0], pair[1], corner))
    corners_by_arriving_run: dict[str, list[tuple[str, RunCornerRelation]]] = {}
    for arriving, leaving, corner in other_corners:
        corners_by_arriving_run.setdefault(arriving, []).append((leaving, corner))
    records: dict[str, RunBridgedCornerRelation] = {}
    for arriving, bridge, first in other_corners:
        span = paths.get(bridge)
        path = span.directional_evidence_ids if span else ()
        for leaving, second in corners_by_arriving_run.get(path[-1] if path else bridge, ()):
            if len({arriving, bridge, leaving}) != 3 or first.patch_id != second.patch_id:
                continue
            angle = first.interior_angle_sum + second.interior_angle_sum - pi
            if path:
                if arriving not in lines or leaving not in lines:
                    continue
                angle += fsum(t for t, _ in span.measured_turns)
            elif (first.kind is not RunCornerKind.OTHER or second.kind is not RunCornerKind.OTHER
                  or arcs.intersection((arriving, bridge, leaving))):
                continue
            if angle_kind(angle) is not RunCornerKind.RIGHT:
                continue
            record_id = f"run_bridged_corner:{first.id}+{second.id}"
            records[record_id] = RunBridgedCornerRelation(
                id=record_id,
                patch_id=first.patch_id,
                arriving_directional_evidence_id=arriving,
                bridge_directional_evidence_id=None if path else bridge,
                bridge_path=path,
                leaving_directional_evidence_id=leaving,
                arriving_corner_id=first.id,
                leaving_corner_id=second.id,
                arriving_interior_angle_sum=first.interior_angle_sum,
                leaving_interior_angle_sum=second.interior_angle_sum,
                interior_angle_sum=angle,
                confidence=min(first.confidence, second.confidence),
            )
    return tuple(records.values())  # in the order of the corners: source order


def _arriving_leaving(corner: RunCornerRelation) -> tuple[str, str] | None:
    """(run whose END arrives, run whose START leaves), or None for another role pair."""

    run_by_role = {
        corner.first_endpoint_role: corner.first_directional_evidence_id,
        corner.second_endpoint_role: corner.second_directional_evidence_id,
    }
    arriving = run_by_role.get(PatchChainEndpointRole.END)
    leaving = run_by_role.get(PatchChainEndpointRole.START)
    if arriving is None or leaving is None:
        return None
    return arriving, leaving
