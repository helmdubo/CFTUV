"""
Layer: pipeline

Rules:
- The answer to a question of the user about the seams: which edges are outer or inner corners, upright or level.
  Read from Layers 1-3 for a command that selects them; stored in no record.
- No cut, quilt, pin or UV depends on it: no module of the core imports this one.
- Each edge of a seam answers for itself: what is not measured says so; an edge of three or more faces is the command's
  to name.
"""

from __future__ import annotations

from collections.abc import Sequence
from itertools import groupby

from scaffold_core.layer_0_source.marks import SourceMarkKind
from scaffold_core.layer_2_geometry.measures import Vector3, dot
from scaffold_core.layer_3_relations.model import DihedralKind, PatchAdjacency, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import angle_kind, classify_dihedral, vector_angle
from scaffold_core.pipeline.context import PipelineContext


def _lean(direction: Vector3, to_scene: Sequence[Vector3]) -> RunCornerKind | None:
    x, y, z = (dot(row, direction) for row in to_scene)
    angle = vector_angle((x, y, -abs(z)), (0., 0., 1.))  # pi / 2 to pi
    return None if angle is None else angle_kind(angle)


def seam_corners(
    context: PipelineContext, to_scene: Sequence[Vector3],
) -> tuple[tuple[DihedralKind | None, RunCornerKind | None, PatchAdjacency, tuple[int, ...]], ...]:
    """The rows of edges with one answer at every seam of two patches, in the order of Layer 1: (fold, lean, seam, the
    segment indices of its Chain).

    fold, in the space of the mesh: CONVEX is an outer corner, CONCAVE an inner one, COPLANAR a flat seam, UNDEFINED not
    measured, None no seam of the user: a border the program laid around a bevel. lean, in the scene (`to_scene`: the
    three rows that turn a direction of the mesh into one of the scene, z up): STRAIGHT is upright, RIGHT level, OTHER
    inclined, None an edge without length. A closed seam has no first edge: its last row goes on in its first.
    """
    seams = {mark.target_id for mark in context.source_snapshot.marks if mark.value and mark.kind is SourceMarkKind.SEAM}
    found = []
    for seam in context.relation_snapshot.patch_adjacencies.values():
        chain = context.geometry_facts.chain_facts[seam.chain_id]
        answers = []
        for fold, segment in zip(seam.segment_dihedrals or (None,) * len(chain.segments), chain.segments, strict=True):
            if segment.source_edge_id not in seams:
                answers.append((None, None))
                continue
            angle = fold and fold.signed_angle_radians  # an UNPAIRED seam has no folds, a face without area no angle
            answers.append((DihedralKind.UNDEFINED if angle is None
                            else classify_dihedral(angle, fold.angle_error_radians), _lean(segment.direction, to_scene)))
        rows = [(answer, tuple(row)) for answer, row in groupby(range(len(answers)), answers.__getitem__)]
        closed = chain.source_vertex_run[0] == chain.source_vertex_run[-1]
        if closed and len(rows) > 1 and rows[0][0] == rows[-1][0]:
            answer, last = rows.pop()
            rows[0] = answer, last + rows[0][1]
        found += [(*answer, seam, row) for answer, row in rows]
    return tuple(found)
