"""
Layer: pipeline

Rules:
- The answer to a question of the user about the seams: which edges are outer or inner corners, upright or level.
  Read from Layers 1-3 for a command that selects them; stored in no record.
- No cut, quilt, pin or UV depends on it: no module of the core imports this one.
- Each edge of a seam answers for itself, and none is left out: what is not measured says so.
"""

from __future__ import annotations

from itertools import groupby

from scaffold_core.layer_2_geometry.measures import Vector3, dot, scale
from scaffold_core.layer_3_relations.model import DihedralKind, PatchAdjacency, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import angle_kind, classify_dihedral, vector_angle
from scaffold_core.pipeline.context import PipelineContext


def _lean(direction: Vector3, up: Vector3) -> RunCornerKind | None:
    angle = vector_angle(scale(direction, -1. if dot(direction, up) > 0. else 1.), up)  # pi / 2 to pi
    return None if angle is None else angle_kind(angle)


def seam_corners(
    context: PipelineContext, up: Vector3,
) -> tuple[tuple[DihedralKind, RunCornerKind | None, PatchAdjacency, tuple[int, ...]], ...]:
    """The rows of edges with one answer at every seam of two patches, in the order of Layer 1: (fold, lean, seam, the
    segment indices of its Chain).

    fold: CONVEX is an outer corner, CONCAVE an inner one, COPLANAR a flat seam, UNDEFINED not measured. lean, against
    up (a direction in the space of the mesh, DD-55): STRAIGHT is upright, RIGHT level, OTHER inclined, None an edge
    without length. A closed seam has no first edge: its last row goes on in its first.
    """
    found = []
    for seam in context.relation_snapshot.patch_adjacencies.values():
        chain = context.geometry_facts.chain_facts[seam.chain_id]
        answers = []
        for fold, segment in zip(seam.segment_dihedrals or (None,) * len(chain.segments), chain.segments, strict=True):
            angle = fold and fold.signed_angle_radians  # an UNPAIRED seam has no folds, a face without area no angle
            answers.append((DihedralKind.UNDEFINED if angle is None
                            else classify_dihedral(angle, fold.angle_error_radians), _lean(segment.direction, up)))
        rows = [(answer, tuple(row)) for answer, row in groupby(range(len(answers)), answers.__getitem__)]
        closed = chain.source_vertex_run[0] == chain.source_vertex_run[-1]
        if closed and len(rows) > 1 and rows[0][0] == rows[-1][0]:
            answer, last = rows.pop()
            rows[0] = answer, last + rows[0][1]
        found += [(*answer, seam, row) for answer, row in rows]
    return tuple(found)
