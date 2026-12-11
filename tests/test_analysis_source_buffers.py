from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace

import numpy as np
import pytest

from cftuv.analysis_source_buffers import read_source_buffers
from cftuv.surface_ir import AnalysisSchemaError


class _Rows:
    """Deliberately no Python iteration or item access."""

    def __init__(self, size, events, **attributes):
        self.size = size
        self.events = events
        self.attributes = attributes

    def __len__(self):
        return self.size

    def foreach_get(self, name, output):
        self.events.append(name)
        output[:] = self.attributes[name]


def _source(mode, events):
    mesh = SimpleNamespace(
        vertices=_Rows(4, events, co=[-0., 0., 1., 1., 0.1, -0.25, 0., 2., 0., 2., -0.5, 0.]),
        edges=_Rows(5, events, vertices=[1, 0, 1, 2, 2, 0, 1, 3, 3, 2], use_seam=[0, 1, 0, 1, 1]),
        loops=_Rows(6, events, vertex_index=[2, 0, 1, 1, 3, 2]),
        polygons=_Rows(2, events, loop_start=[0, 3], loop_total=[3, 3]),
    )
    obj = SimpleNamespace(name="Source", type="MESH", mode=mode, data=mesh if mode == "OBJECT" else None)

    def sync():
        events.append("sync")
        obj.data = mesh
        return True

    obj.update_from_editmode = sync
    return obj


@pytest.fixture
def edit_mesh(monkeypatch):
    import bmesh

    def indexed(size):
        return [SimpleNamespace(index=i) for i in range(size)]

    bm = SimpleNamespace(verts=indexed(4), edges=indexed(5), faces=indexed(2))
    monkeypatch.setattr(bmesh, "from_edit_mesh", lambda mesh: bm, raising=False)
    return bm


@pytest.mark.parametrize("mode", ["OBJECT", "EDIT"])
def test_six_bulk_reads_in_mesh_order_after_sync_only_for_edit(mode, edit_mesh):
    events = []
    obj = _source(mode, events)
    if mode == "OBJECT":
        edit_mesh.verts[0].index = -1  # Object Mode never consults the Edit BMesh
    arrays = read_source_buffers(obj)
    expected = ["co", "vertices", "use_seam", "vertex_index", "loop_start", "loop_total"]
    assert events == (["sync"] if mode == "EDIT" else []) + expected
    assert arrays.source_name == "Source"
    for values, dtype, source in (
        (arrays.positions, np.float32, obj.data.vertices.attributes["co"]),
        (arrays.edge_vertices, np.int32, obj.data.edges.attributes["vertices"]),
        (arrays.edge_seams, np.bool_, obj.data.edges.attributes["use_seam"]),
        (arrays.loop_vertices, np.int32, obj.data.loops.attributes["vertex_index"]),
        (arrays.face_starts, np.int32, obj.data.polygons.attributes["loop_start"]),
        (arrays.face_sizes, np.int32, obj.data.polygons.attributes["loop_total"]),
    ):
        assert values.ndim == 1 and values.dtype == dtype
        assert values.flags.owndata and values.flags.c_contiguous and not values.flags.writeable
        assert values.tobytes() == np.asarray(source, dtype=dtype).tobytes()
    obj.data.edges.attributes["use_seam"][0] = 1
    assert not arrays.edge_seams[0]


@pytest.mark.parametrize("raises", [False, True])
def test_failed_edit_sync_never_reads_stale_arrays(raises, edit_mesh):
    events = []
    obj = _source("OBJECT", events)
    obj.mode = "EDIT"

    def failed():
        if raises:
            raise RuntimeError("failed")
        return False

    obj.update_from_editmode = failed
    with pytest.raises(AnalysisSchemaError, match="SOURCE_BUFFERS_EDIT_SYNC_FAILED"):
        read_source_buffers(obj)
    assert events == []


@pytest.mark.parametrize("kind", ["verts", "edges", "faces"])
@pytest.mark.parametrize("indices", [(0, -1), (1, 0), (0, 0), (0, 7)])
def test_dirty_or_reordered_indices_refuse_before_sync(kind, indices, edit_mesh):
    events = []
    rows = getattr(edit_mesh, kind)
    rows[0].index, rows[1].index = indices
    with pytest.raises(AnalysisSchemaError) as exc:
        read_source_buffers(_source("EDIT", events))
    assert exc.value.reason == "SOURCE_BUFFERS_EDIT_INDEX_MISMATCH"
    assert exc.value.details.startswith(kind + "[")
    assert (rows[0].index, rows[1].index) == indices
    assert events == []


def test_unavailable_edit_mesh_refuses_before_sync(monkeypatch):
    import bmesh

    def unavailable(mesh):
        raise ValueError("not in edit mode")

    events = []
    monkeypatch.setattr(bmesh, "from_edit_mesh", unavailable, raising=False)
    with pytest.raises(AnalysisSchemaError, match="SOURCE_BUFFERS_EDIT_ACCESS_FAILED"):
        read_source_buffers(_source("EDIT", events))
    assert events == []


def test_no_background_rna_access():
    with ThreadPoolExecutor(max_workers=1) as pool:
        pending = pool.submit(read_source_buffers, object())
        with pytest.raises(AnalysisSchemaError, match="SOURCE_BUFFERS_MAIN_THREAD_REQUIRED"):
            pending.result()


@pytest.mark.parametrize("kind,mode", [("CURVE", "EDIT"), ("MESH", "SCULPT")])
def test_only_mesh_object_and_edit_are_supported(kind, mode):
    with pytest.raises(AnalysisSchemaError, match="SOURCE_BUFFERS_UNSUPPORTED_OBJECT"):
        read_source_buffers(SimpleNamespace(type=kind, mode=mode))


def test_failed_bulk_read_names_the_attribute():
    obj = _source("OBJECT", [])
    obj.data.edges.attributes["use_seam"] = [1, 0]
    with pytest.raises(AnalysisSchemaError, match="SOURCE_BUFFERS_READ_FAILED: use_seam"):
        read_source_buffers(obj)
