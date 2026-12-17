"""
Layer: 3 - Relations

Rules:
- Build derived ChainDirectionalRun data from Layer 2 segment geometry.
- Refine each use within its own shape pieces, preserving their phase and walk.
- Share a run only between uses of the same segment interval.
- Do not mutate Layer 1 Chain identity.
- Do not derive features, runtime solve data, UV data, API data, UI data, or Blender logic.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
from itertools import groupby
from math import isclose, isfinite
from typing import Iterator

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.layer_3_relations.chain_plane import chain_geometry_problem
from scaffold_core.layer_3_relations.roundoff import roundoff_match

from scaffold_core.core.evidence import Evidence
from scaffold_core.ids import ChainId, PatchChainId
from scaffold_core.layer_1_topology.model import PatchChain, SurfaceModel
from scaffold_core.layer_2_geometry.facts import (
    ChainGeometryFacts,
    ChainSegmentGeometryFacts,
    ChainShapeHint,
    GeometryFactSnapshot,
    Vector3,
)
from scaffold_core.layer_2_geometry.measures import EPSILON, dot, normalize
from scaffold_core.layer_3_relations.model import (
    ChainDirectionalRun,
    PatchChainDirectionalEvidence,
    PatchChainShapeKind,
    PatchChainShapeRelation,
    PatchChainSpan,
    RunCornerKind,
)
from scaffold_core.layer_3_relations.patch_chain_shape import is_surface_line
from scaffold_core.layer_3_relations.run_corners import _arriving_leaving


DIRECTION_RUN_COS_TOLERANCE = 0.996
# Split runs of a Chain that also keeps its chord run for another use are
# "directional_run:{chain}:split:{index}"; the chord run stays ":0".
SPLIT_BESIDE_CHORD_RUN_ID_PART = "split"
# A succession of small turns can still deviate from the common chord.
RUN_TURN_TOLERANCE = DIRECTION_RUN_COS_TOLERANCE
POLICY_NAME = "g3c0_directional_runs"


def build_chain_directional_runs(
    topology: SurfaceModel,
    geometry: GeometryFactSnapshot,
    patch_chain_shape_relations: tuple[PatchChainShapeRelation, ...],
) -> tuple[ChainDirectionalRun, ...]:
    """Build direction-ready derived runs for topology Chains."""

    shape_by_use = _shape_relations_by_patch_chain(patch_chain_shape_relations)
    uses_by_chain: dict[ChainId, list[PatchChain]] = {}
    for patch_chain in topology.patch_chains.values():
        uses_by_chain.setdefault(patch_chain.chain_id, []).append(patch_chain)

    runs: list[ChainDirectionalRun] = []
    for chain_id in sorted(topology.chains, key=str):
        chain_facts = geometry.chain_facts.get(chain_id)
        if chain_facts is None:
            continue
        runs.extend(_runs_for_chain(chain_id, chain_facts, uses_by_chain.get(chain_id, ()), shape_by_use))
    return tuple(runs)


def build_patch_chain_directional_evidence(
    topology: SurfaceModel,
    directional_runs: tuple[ChainDirectionalRun, ...],
    patch_chain_shape_relations: tuple[PatchChainShapeRelation, ...],
) -> tuple[PatchChainDirectionalEvidence, ...]:
    """Build patch-local directional evidence for final PatchChains."""

    shape_by_use = _shape_relations_by_patch_chain(patch_chain_shape_relations)
    runs_by_chain: dict[ChainId, list[ChainDirectionalRun]] = {}
    for run in directional_runs:
        runs_by_chain.setdefault(run.parent_chain_id, []).append(run)

    directional_evidence_items: list[PatchChainDirectionalEvidence] = []
    for patch_chain in sorted(topology.patch_chains.values(), key=lambda item: str(item.id)):
        pieces = shape_by_use.get(patch_chain.id, ())
        piece_at = {index: piece for piece in pieces for index in piece.segment_indices}
        chain_runs = [
            run for run in runs_by_chain.get(patch_chain.chain_id, ())
            if patch_chain.id in run.patch_chain_ids
        ]
        items = [
            _directional_evidence_from_patch_chain(patch_chain, i, run, piece_at.get(run.segment_indices[0]))
            for i, run in enumerate(chain_runs)
        ]
        # Run IDs follow the underlying Chain. Visit the intervals from this
        # side's start, including the wrap on a ring cut by a self seam.
        if patch_chain.orientation_sign == -1:
            items.reverse()
        start = topology.vertices.get(patch_chain.start_vertex_id)
        if start and items and items[0].start_source_vertex_id == items[-1].end_source_vertex_id:
            first = next((i for i, e in enumerate(items) if e.start_source_vertex_id in start.source_vertex_ids), 0)
            items = items[first:] + items[:first]
        directional_evidence_items.extend(items)
    return tuple(directional_evidence_items)


def build_patch_chain_spans(topology, evidence, corners, pieces):
    """Read the surface intervals in walk order without losing their local tangents."""
    # The banks of a returning slit can have different Chain IDs. Count
    # physical occurrences, including a second visit in the same walk.
    visits = Counter(edge for u in topology.patch_chains.values()
                     for edge in topology.chains[u.chain_id].source_edge_ids)
    after = {}
    for corner in corners:
        pair = _arriving_leaving(corner)
        if pair:
            after[pair[0]] = corner.kind if pair[0] not in after else None

    turns = {piece.id: piece.measured_turns for piece in pieces}
    spans = {}
    for uid, items in groupby(evidence, key=lambda e: e.patch_chain_id):
        use = topology.patch_chains[uid]
        chain = topology.chains[use.chain_id]
        # The evidence builder walks each use. Only a genuine uncut loop
        # can have its first surface piece straddling the arbitrary origin.
        parts = [list(group) for _, group in groupby(items, key=lambda e: e.shape_relation_id)]
        if (len(parts) > 1 and use.start_vertex_id == use.end_vertex_id
                and parts[0][0].shape_relation_id == parts[-1][-1].shape_relation_id
                and parts[0][0].start_source_vertex_id == parts[-1][-1].end_source_vertex_id):
            parts[0] = parts.pop() + parts[0]
        single = all(visits[edge] == 1 for edge in chain.source_edge_ids)
        ordered = []
        for runs in parts:
            indices = tuple(i for e in runs for i in e.segment_indices[::use.orientation_sign])
            ordered.append(PatchChainSpan(indices, tuple(e.id for e in runs),
                                           runs[0].shape_kind, after.get(runs[-1].id), single,
                                           (runs[0].start_source_vertex_id, runs[-1].end_source_vertex_id),
                                           (runs[0].source_edge_ids[::use.orientation_sign][0],
                                            runs[-1].source_edge_ids[::use.orientation_sign][-1]),
                                           turns.get(runs[0].shape_relation_id, ())))
        # Zero-length source edges have no directional evidence. Never
        # join two disjoint intervals over such a gap or drop the edge.
        if sum(len(s.segment_indices) for s in ordered) != len(chain.source_edge_ids):
            indices = tuple(range(len(chain.source_edge_ids)))[::use.orientation_sign]
            ordered = [PatchChainSpan(indices, (), PatchChainShapeKind.UNRESOLVED, None, single)]
        spans[uid] = tuple(ordered)
    return spans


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


def side_status_index(context):
    """Read raw pieces here, exposing only the validated whole-use precision."""
    top, relations = context.topology_snapshot, context.relation_snapshot
    groups = _shape_relations_by_patch_chain(relations.patch_chain_shape_relations) if relations else {}
    return {u.id: _side_status(top.chains.get(u.chain_id), context.geometry_facts.chain_facts.get(u.chain_id),
                               u, groups.get(u.id, ())) for u in top.patch_chains.values()}


class BoundaryLines:
    """Local line witnesses on true borders, indexed by the end of a use."""

    def __init__(self, relations, runs):
        self.spans = relations.patch_chain_spans
        self.runs = runs
        self.pieces = {p.id: p for p in relations.patch_chain_shape_relations}
        self.corners = {}
        for corner in relations.run_corner_relations:
            key = _arriving_leaving(corner)
            if key:
                self.corners[key] = corner.kind if key not in self.corners else None

    def measured_turns(self, use_ids):
        return {p.patch_chain_id: p.measured_turns for p in self.pieces.values()
                if p.patch_chain_id in use_ids and p.measured_turns}

    def terminal(self, use, end, crossing):
        spans = self.spans.get(use.id)
        if not spans or not spans[0].one_sided or use.start_vertex_id == use.end_vertex_id:
            return None
        span = spans[end]
        if len(spans) == 1 and span.kind is PatchChainShapeKind.SURFACE_LINE:
            return None
        run_id = span.directional_evidence_ids[end] if span.directional_evidence_ids else None
        if crossing and run_id not in (crossing.first_directional_evidence_id, crossing.second_directional_evidence_id):
            return None
        return self._line(use, span, end, crossing is not None)

    def _line(self, use, span, end, supported):
        if span.kind == PatchChainShapeKind.UNRESOLVED or not span.directional_evidence_ids:
            return None
        run = self.runs.get(span.directional_evidence_ids[end])
        if not run or not run.segment_indices or run.patch_chain_id != use.id:
            return None
        piece = self.pieces.get(run.shape_relation_id)
        if not piece or len(piece.measured_turns) + 1 != len(piece.segment_indices):
            return None
        if span.kind == PatchChainShapeKind.SURFACE_LINE:
            return span, piece.measured_turns

        # A crossing may reach a short straight end even when the shape
        # classifier groups it with a bend. Do not extend along the bend.
        ids = span.directional_evidence_ids
        if not supported or len(ids) < 2 or run.segment_indices[0] not in piece.segment_indices:
            return None
        boundary = self.corners.get(ids[-2:] if end == -1 else ids[:2])
        if boundary not in (RunCornerKind.RIGHT, RunCornerKind.OTHER):
            return None
        first = piece.segment_indices.index(run.segment_indices[0])
        last = first + len(run.segment_indices)
        turns = piece.measured_turns[first:last - 1]
        if (piece.segment_indices[first:last] != run.segment_indices
                or not is_surface_line(tuple(a for a, _ in turns))):
            return None
        edges = run.source_edge_ids[::use.orientation_sign]
        line = PatchChainSpan(run.segment_indices[::use.orientation_sign], (run.id,),
                              PatchChainShapeKind.SURFACE_LINE, span.turn_after if end == -1 else boundary,
                              True, (run.start_source_vertex_id, run.end_source_vertex_id), (edges[0], edges[-1]))
        return line, turns

    def perpendicular(self, use, span):
        """Only adjacent measured intervals can form a rib inside one border."""
        spans = self.spans[use.id]
        for a, b in zip(spans, spans[1:]):
            if a.turn_after != RunCornerKind.RIGHT:
                continue
            if a.directional_evidence_ids[-1] == span.directional_evidence_ids[-1]:
                other = self._line(use, b, 0, True)
            elif b.directional_evidence_ids[0] == span.directional_evidence_ids[0]:
                other = self._line(use, a, -1, True)
            else:
                continue
            if other:
                yield other[0]


def _runs_for_chain(
    chain_id: ChainId,
    chain_facts: ChainGeometryFacts,
    uses: tuple[PatchChain, ...] | list[PatchChain],
    shape_by_use: dict[PatchChainId, tuple[PatchChainShapeRelation, ...]],
) -> tuple[ChainDirectionalRun, ...]:
    segments = tuple(segment for segment in chain_facts.segments if segment.length > EPSILON)
    if not segments:
        return ()
    if not uses:
        return tuple(
            _run_from_segments(chain_id, chain_facts, i, group)
            for i, group in enumerate(_split_intervals(segments))
        )

    by_index = {s.segment_index: s for s in segments}
    chord_run = None
    if (chain_facts.chord_length > EPSILON
            and chain_facts.shape_hint in (ChainShapeHint.STRAIGHT, ChainShapeHint.SAWTOOTH_STRAIGHT)
            and not _is_monotone_turning(segments)
            and not _gradual_bend(segments)):
        chord_run = _run_from_segments(chain_id, chain_facts, 0, segments, chain_facts.chord_direction)

    # The two sides may cut the same intervals, or one side may have
    # corners where the other sees a single surface line.
    owners: dict[tuple[int, ...], list[PatchChainId]] = {}
    for use in sorted(uses, key=lambda u: str(u.id)):
        pieces = shape_by_use.get(use.id, ())
        if chord_run and _use_keeps_chord_run(pieces, chord_run):
            owners.setdefault(chord_run.segment_indices, []).append(use.id)
            continue
        spans = [piece.segment_indices for piece in pieces] or [tuple(by_index)]
        for indices in spans:
            span = tuple(by_index[i] for i in indices if i in by_index)
            for group in _split_intervals(span):
                owners.setdefault(tuple(s.segment_index for s in group), []).append(use.id)

    result = []
    if chord_run and chord_run.segment_indices in owners:
        result.append(replace(chord_run, patch_chain_ids=tuple(owners.pop(chord_run.segment_indices))))
    id_part = SPLIT_BESIDE_CHORD_RUN_ID_PART if result else ""
    order = {s.segment_index: i for i, s in enumerate(segments)}
    for i, indices in enumerate(sorted(owners, key=lambda span: (order[span[0]], len(span)))):
        run = _run_from_segments(chain_id, chain_facts, i, tuple(by_index[j] for j in indices), id_part=id_part)
        result.append(replace(run, patch_chain_ids=tuple(owners[indices])))
    return tuple(result)


def _gradual_bend(segments: tuple[ChainSegmentGeometryFacts, ...]) -> bool:
    """Local steps below the split angle can still turn through a full circle."""

    if len(segments) < 2 or any(
        dot(a.direction, b.direction) < RUN_TURN_TOLERANCE for a, b in zip(segments, segments[1:])
    ):
        return False
    chord = _aggregate_direction(segments)
    return any(dot(s.direction, chord) < RUN_TURN_TOLERANCE for s in segments)


def _shape_relations_by_patch_chain(
    patch_chain_shape_relations: tuple[PatchChainShapeRelation, ...],
) -> dict[PatchChainId, tuple[PatchChainShapeRelation, ...]]:
    pieces: dict[PatchChainId, list[PatchChainShapeRelation]] = {}
    for relation in patch_chain_shape_relations:
        pieces.setdefault(relation.patch_chain_id, []).append(relation)
    return {key: tuple(value) for key, value in pieces.items()}


def _use_keeps_chord_run(
    pieces: tuple[PatchChainShapeRelation, ...],
    chord_run: ChainDirectionalRun,
) -> bool:
    """A use keeps the chord run only where the whole Chain is one surface line on its side."""

    return (
        len(pieces) == 1
        and pieces[0].kind is PatchChainShapeKind.SURFACE_LINE
        and set(chord_run.segment_indices) <= set(pieces[0].segment_indices)
    )


def _is_monotone_turning(segments: tuple[ChainSegmentGeometryFacts, ...]) -> bool:
    """Return whether all significant turns bend the same way (an arc)."""

    reference_axis: Vector3 | None = None
    significant_turns = 0
    for previous, current in zip(segments, segments[1:]):
        if dot(previous.direction, current.direction) >= RUN_TURN_TOLERANCE:
            continue
        axis = normalize(_cross(previous.direction, current.direction))
        if axis == (0.0, 0.0, 0.0):
            continue
        significant_turns += 1
        if reference_axis is None:
            reference_axis = axis
        elif dot(reference_axis, axis) < 0.0:
            return False
    return significant_turns >= 1


def _cross(left: Vector3, right: Vector3) -> Vector3:
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def _split_intervals(
    segments: tuple[ChainSegmentGeometryFacts, ...],
) -> Iterator[tuple[ChainSegmentGeometryFacts, ...]]:
    """Cut a piece at physical turns, retaining local tangents on finely sampled arcs."""

    start = 0
    for i, segment in enumerate(segments, 1):
        if i < len(segments) and dot(segment.direction, segments[i].direction) >= DIRECTION_RUN_COS_TOLERANCE:
            continue
        group = segments[start:i]
        if _gradual_bend(group):
            for part in group:
                yield (part,)
        else:
            yield group
        start = i


def _run_from_segments(
    chain_id: ChainId,
    chain_facts: ChainGeometryFacts,
    run_index: int,
    segments: tuple[ChainSegmentGeometryFacts, ...],
    direction: Vector3 | None = None,
    id_part: str = "",
) -> ChainDirectionalRun:
    run_direction = direction if direction is not None else _aggregate_direction(segments)
    run_key = f"{id_part}:{run_index}" if id_part else str(run_index)
    return ChainDirectionalRun(
        id=f"directional_run:{chain_id}:{run_key}",
        parent_chain_id=chain_id,
        source_edge_ids=tuple(segment.source_edge_id for segment in segments),
        segment_indices=tuple(segment.segment_index for segment in segments),
        start_source_vertex_id=segments[0].start_source_vertex_id,
        end_source_vertex_id=segments[-1].end_source_vertex_id,
        length=sum(segment.length for segment in segments),
        direction=run_direction,
        is_closed=chain_facts.chord_length <= EPSILON,
        confidence=1.0,
        evidence=(_evidence(chain_facts, segments),),
    )


def _aggregate_direction(segments: tuple[ChainSegmentGeometryFacts, ...]) -> Vector3:
    vector = (0.0, 0.0, 0.0)
    for segment in segments:
        vector = (
            vector[0] + segment.vector[0],
            vector[1] + segment.vector[1],
            vector[2] + segment.vector[2],
        )
    return normalize(vector)


def _directional_evidence_from_patch_chain(
    patch_chain: PatchChain,
    run_index: int,
    run: ChainDirectionalRun,
    piece: PatchChainShapeRelation | None,
) -> PatchChainDirectionalEvidence:
    if patch_chain.orientation_sign == -1:
        direction = (-run.direction[0], -run.direction[1], -run.direction[2])
        start_source_vertex_id = run.end_source_vertex_id
        end_source_vertex_id = run.start_source_vertex_id
    else:
        direction = run.direction
        start_source_vertex_id = run.start_source_vertex_id
        end_source_vertex_id = run.end_source_vertex_id

    return PatchChainDirectionalEvidence(
        id=f"patch_chain_directional_evidence:{patch_chain.id}:{run_index}",
        directional_run_id=run.id,
        parent_chain_id=run.parent_chain_id,
        patch_chain_id=patch_chain.id,
        patch_id=patch_chain.patch_id,
        loop_id=patch_chain.loop_id,
        position_in_loop=patch_chain.position_in_loop,
        orientation_sign=patch_chain.orientation_sign,
        source_edge_ids=run.source_edge_ids,
        segment_indices=run.segment_indices,
        start_source_vertex_id=start_source_vertex_id,
        end_source_vertex_id=end_source_vertex_id,
        length=run.length,
        direction=direction,
        confidence=run.confidence,
        evidence=(_directional_evidence_evidence(run),),
        shape_kind=piece.kind if piece is not None else PatchChainShapeKind.UNRESOLVED,
        shape_relation_id=piece.id if piece is not None else None,
    )


def _evidence(
    chain_facts: ChainGeometryFacts,
    segments: tuple[ChainSegmentGeometryFacts, ...],
) -> Evidence:
    return Evidence(
        source="layer_3_relations.chain_refinement",
        summary="directional Chain run derived from segment geometry",
        data={
            "policy": POLICY_NAME,
            "parent_shape_hint": chain_facts.shape_hint.value,
            "segment_count": len(segments),
            "cos_tolerance": DIRECTION_RUN_COS_TOLERANCE,
        },
    )


def _directional_evidence_evidence(run: ChainDirectionalRun) -> Evidence:
    return Evidence(
        source="layer_3_relations.chain_refinement",
        summary="patch-local directional run occurrence derived from PatchChain",
        data={
            "policy": "g3c1_patch_chain_directional_evidences",
            "directional_run_id": run.id,
        },
    )
