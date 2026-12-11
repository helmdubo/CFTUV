"""Flat Blender Mesh inputs for SourceRevision. Rows use Blender Mesh indices."""

from __future__ import annotations

from dataclasses import dataclass
from threading import current_thread, main_thread

import numpy as np

from .surface_ir import AnalysisSchemaError


@dataclass(frozen=True, slots=True, eq=False)
class SourceBuffers:
    source_name: str
    positions: np.ndarray
    edge_vertices: np.ndarray
    edge_seams: np.ndarray
    loop_vertices: np.ndarray
    face_starts: np.ndarray
    face_sizes: np.ndarray


def _read(collection, name, dtype, width=1):
    values = np.empty(len(collection) * width, dtype=dtype)
    try:
        collection.foreach_get(name, values)
    except (RuntimeError, TypeError, ValueError) as exc:
        raise AnalysisSchemaError("SOURCE_BUFFERS_READ_FAILED", name) from exc
    values.flags.writeable = False
    return values


def _check_edit_indices(mesh):
    # Synchronization can renumber elements. Inspect only IDs in storage order,
    # before the first sync, without building lookup tables or fixing indices.
    import bmesh

    try:
        bm = bmesh.from_edit_mesh(mesh)
    except (ValueError, RuntimeError) as exc:
        raise AnalysisSchemaError("SOURCE_BUFFERS_EDIT_ACCESS_FAILED") from exc
    for kind, rows in (("verts", bm.verts), ("edges", bm.edges), ("faces", bm.faces)):
        for row, item in enumerate(rows):
            if item.index != row:
                raise AnalysisSchemaError(
                    "SOURCE_BUFFERS_EDIT_INDEX_MISMATCH", f"{kind}[{row}].index={item.index}"
                )


def read_source_buffers(obj) -> SourceBuffers:
    """Read the original mesh on the main thread, including pending Edit Mode changes."""

    if current_thread() is not main_thread():
        raise AnalysisSchemaError("SOURCE_BUFFERS_MAIN_THREAD_REQUIRED")
    if obj.type != "MESH" or obj.mode not in {"OBJECT", "EDIT"}:
        raise AnalysisSchemaError("SOURCE_BUFFERS_UNSUPPORTED_OBJECT")
    if obj.mode == "EDIT":
        _check_edit_indices(obj.data)
        try:
            synced = obj.update_from_editmode()
        except RuntimeError as exc:
            raise AnalysisSchemaError("SOURCE_BUFFERS_EDIT_SYNC_FAILED") from exc
        if not synced:
            raise AnalysisSchemaError("SOURCE_BUFFERS_EDIT_SYNC_FAILED")
    mesh = obj.data
    return SourceBuffers(
        source_name=str(obj.name or ""),
        positions=_read(mesh.vertices, "co", np.float32, 3),
        edge_vertices=_read(mesh.edges, "vertices", np.int32, 2),
        edge_seams=_read(mesh.edges, "use_seam", np.bool_),
        loop_vertices=_read(mesh.loops, "vertex_index", np.int32),
        face_starts=_read(mesh.polygons, "loop_start", np.int32),
        face_sizes=_read(mesh.polygons, "loop_total", np.int32),
    )
