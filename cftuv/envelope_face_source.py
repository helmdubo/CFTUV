"""The small part of a native face analysis needed by Blender's bevel split policy."""

from __future__ import annotations

from array import array
from collections.abc import Mapping
from dataclasses import dataclass, replace
from itertools import chain
from typing import NamedTuple

from .bevel_faces import BOTH, OUTWARD
from .bevel_faces_blender import FaceBuildV1, face_side_of
from .envelope_alpha_preview import PreviewUnavailable


class _Patch(NamedTuple):
    face_indices: tuple[int, ...]


class _Triangle(NamedTuple):
    triangle_id: int
    source_face_id: int


@dataclass(frozen=True, slots=True)
class _Nodes(Mapping):
    rows: dict[int, tuple[int, ...]]

    def __getitem__(self, patch_id):
        return _Patch(self.rows[patch_id])

    def __iter__(self):
        return iter(self.rows)

    def __len__(self):
        return len(self.rows)


@dataclass(frozen=True, slots=True)
class _Graph:
    nodes: _Nodes

    @property
    def face_to_patch(self):
        return {face: patch for patch, faces in self.nodes.rows.items() for face in faces}


@dataclass(frozen=True, slots=True)
class _Surface:
    rows: array

    @property
    def triangles(self):
        # Only isolation refusals consult the triangle-to-face table.
        ids = iter(self.rows)
        return (_Triangle(triangle, face) for triangle, face in zip(ids, ids, strict=True))


@dataclass(frozen=True, slots=True)
class FaceSource:
    build: FaceBuildV1
    sources: frozenset[int]
    patch_graph: _Graph
    patch_surface: _Surface

    @property
    def copy_patch(self):
        return max(self.patch_graph.nodes, default=-1) + 1


def host_meta(face_build, faces) -> FaceSource:
    """Retain source IDs for the final scope. Project records only on demand."""

    sources, patches, triangles = faces
    nodes = _Nodes({patch: tuple(indices) for patch, indices in patches})
    surface = _Surface(array("q", chain.from_iterable(triangles)))
    if face_build.buffers is not None:
        face_build = replace(face_build, buffers=None)
    return FaceSource(face_build, frozenset(sources), _Graph(nodes), surface)


def check_face_history(context, source, face, *, selected_faces=None):
    """Recheck the face selection and Face Strength, neither of which is a mesh revision column."""

    from .bevel_native import face_plan

    options = context.scene.hotspotuv_decal_mesh
    plan = face.build.plan
    edit = source.mode == "EDIT"
    side = face_side_of(context, options) if edit else options.face_side
    if side != plan.side or options.strip_sides_only != plan.strip_sides_only:
        raise PreviewUnavailable("WIDTH_HISTORY_POLICY_CHANGED")
    try:
        current, _, _ = face_plan(source, side, strip_sides_only=plan.strip_sides_only, selected_faces=selected_faces)
    except (RuntimeError, ValueError) as exc:
        raise PreviewUnavailable("WIDTH_HISTORY_FACE_PLAN_CHANGED") from exc
    if current.selected != plan.selected:
        raise PreviewUnavailable("WIDTH_HISTORY_SELECTION_CHANGED")
    if side == BOTH or (side == OUTWARD and plan.strip_sides_only):
        # Native replay checks the final scope including retry cuts.
        current = replace(current, cut_edges=plan.cut_edges)
    if current != plan:
        raise PreviewUnavailable("WIDTH_HISTORY_FACE_PLAN_CHANGED")
