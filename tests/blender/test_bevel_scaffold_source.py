"""Object and Edit Mode must agree with Select Bevel then Seam Bevel without touching the mesh."""

import sys
from pathlib import Path
from unittest.mock import patch

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_bevel_faces_build import _clean, _cube, _enter_face_selection, _object  # noqa: E402
from test_bevel_select_faces import _modifier_bevel, _modifier_bevel_bm, _truth  # noqa: E402

import cftuv  # noqa: E402
from cftuv import analysis_source_buffers, bevel_faces as bf, bevel_native as native, envelope_tick_domain  # noqa: E402


def _state(obj):
    mesh = obj.data
    return (
        obj.mode, tuple((e.select, e.use_seam) for e in mesh.edges),
        tuple((f.select, f.hide) for f in mesh.polygons), tuple(mesh.attributes.keys()),
    )


def _compare(strength, expected):
    _clean()
    obj = _modifier_bevel("Profile", "cube", 3, strength)
    before = _state(obj)
    with patch.object(analysis_source_buffers, "read_source_buffers",
                      wraps=analysis_source_buffers.read_source_buffers) as read:
        result = native.whole_mesh_roles(obj)
        read.assert_called_once_with(obj)
    assert _state(obj) == before
    assert result.source == expected, result.source
    assert result.split.strip | result.split.node == _truth(obj)
    assert not result.ambiguous and not result.overrides
    assert len(result.split.topology.chains) == 12 and len(result.split.topology.junctions) == 8
    for f in obj.data.polygons:
        f.select = f.index % 2 == 0
    changed = _state(obj)
    assert native.whole_mesh_roles(obj) == result and _state(obj) == changed

    some = {min(result.split.strip), min(result.split.node)}
    for faces in (some, set()):  # Edit Mode answers the same, whatever part of the mesh is selected.
        _enter_face_selection(obj, faces)
        assert native.whole_mesh_roles(obj) == result
        assert obj.mode == "EDIT" and {f.index for f in bmesh.from_edit_mesh(obj.data).faces if f.select} == faces
    _enter_face_selection(obj, some)
    bpy.ops.mesh.hide()  # or hidden: Object Mode leaves these faces out, as Unwrap does
    assert native.whole_mesh_roles(obj) == result
    bpy.ops.object.mode_set(mode="OBJECT")
    assert not native.whole_mesh_roles(obj).split.strip & some
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.reveal(select=False)
    assert bpy.ops.hotspotuv.select_bevel_faces() == {"FINISHED"}
    split, selected, boundary, cuts, *_ = native.roles(obj)
    assert (split, boundary, cuts) == (result.split, result.boundary, result.cuts)
    assert selected == result.split.strip | result.split.node
    assert bpy.ops.hotspotuv.seam_bevel() == {"FINISHED"}
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    assert {e.index for e in obj.data.edges if e.use_seam} == result.boundary | result.cuts


def _seam_across():
    """A seam of the artist across the bevels parts them for SCAFFOLD; for a decal and for Seam Bevel they run on over it."""
    _clean()
    box = _cube()
    cut = bmesh.ops.bisect_plane(box, geom=[*box.verts, *box.edges, *box.faces], plane_co=(0., 0., 0.), plane_no=(0., 0., 1.))
    assert sum(isinstance(row, bmesh.types.BMEdge) for row in cut["geom_cut"]) == 4
    obj = _modifier_bevel_bm("Level", box, 2, "FSTR_NONE")
    mesh = obj.data
    level = {e.index for e in mesh.edges if all(abs(mesh.vertices[v].co.z) < 1e-6 for v in e.vertices)}
    whole = native.whole_mesh_roles(obj)
    for index in level:
        mesh.edges[index].use_seam = True
    parted = native.whole_mesh_roles(obj)
    assert (parted.split.strip, parted.split.node) == (whole.split.strip, whole.split.node) and not parted.split.unresolved
    beside = {e for f in whole.split.strip for i in mesh.polygons[f].loop_indices if (e := mesh.loops[i].edge_index) in level}
    assert len(beside) == 8 and (parted.boundary, parted.cuts) == (whole.boundary | beside, whole.cuts)
    rows, runs = parted.split.topology, whole.split.topology
    assert (len(runs.chains), len(rows.chains), len(rows.junctions)) == (12, 16, 8)
    assert {kind for kind, *_ in rows.rails} == {"OPEN"}
    assert sum(set(end) <= level for _, _, _, *ends in rows.rails for end in ends) == 8
    _enter_face_selection(obj, whole.split.strip | whole.split.node)
    assert native.roles(obj)[0].topology == runs


def _empty_query(obj):
    module = envelope_tick_domain._module()
    with patch.object(module, "bevel_faces_v1", wraps=module.bevel_faces_v1) as query:
        result = native.whole_mesh_roles(obj)
    assert query.call_count == 1 and query.call_args.args[1] == "SELECT"
    assert not (result.split.strip or result.split.node or result.split.unresolved or result.boundary or result.cuts)
    assert not result.split.topology.chains and not result.split.topology.junctions
    return result


def _overrides():
    _clean()
    obj = _object("Manual", _cube())
    assert not _empty_query(obj).ambiguous
    for index, role in enumerate(("STRIP", "JUNCTION", "EXCLUDE")):
        _enter_face_selection(obj, {index})
        assert bpy.ops.hotspotuv.bevel_role(role=role) == {"FINISHED"}
        assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    result = native.whole_mesh_roles(obj)
    assert result.overrides == {0: 1, 1: 2, 2: -1}
    assert result.split.strip == {0} and result.split.node == {1}
    obj.data.polygons[0].hide = True
    hidden = native.whole_mesh_roles(obj)
    assert not hidden.split.strip and hidden.split.node == {1}
    obj.data.attributes[native.ROLE_ATTRIBUTE].data[1].value = 0
    try:
        native.whole_mesh_roles(obj)
    except ValueError as exc:
        assert "BEVEL_ROLE_STALE" in str(exc), exc
    else:
        raise AssertionError("Unsigned change to a face override was accepted")


def _ambiguous():
    _clean()
    mesh = bpy.data.meshes.new("NonManifold")
    mesh.from_pydata([(0, 0, 0), (1, 0, 0), (1, 1, 0), (1, 0, 1), (1, -1, 0)],
                     [], [(0, 1, 2), (1, 0, 3), (0, 1, 4)])
    obj = bpy.data.objects.new("Ambiguous", mesh)
    bpy.context.scene.collection.objects.link(obj)
    result = _empty_query(obj)
    assert result.ambiguous == {0, 1, 2}
    assert dict(result.split.events)["BEVEL_NON_MANIFOLD"] == 3


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    cftuv.register()
    try:
        _compare("FSTR_NONE", bf.BEVEL_SELECT_GEOMETRIC)
        _compare("FSTR_NEW", bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS)
        _compare("FSTR_ALL", bf.BEVEL_SELECT_FACE_STRENGTH)
        _seam_across()
        _overrides()
        _ambiguous()
    finally:
        _clean()
        cftuv.unregister()
    print("BEVEL_SCAFFOLD_SOURCE_OK")
