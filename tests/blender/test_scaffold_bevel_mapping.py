"""Real Seam Bevel and temporary boundaries must yield the same Object Mode UVs."""

import sys
from collections import Counter
from inspect import getmodule
from pathlib import Path
from unittest.mock import patch

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_scaffold_panel import _maps  # noqa: E402
from test_bevel_faces_build import _clean, _enter_face_selection  # noqa: E402
from test_bevel_scaffold_source import _state  # noqa: E402
from test_bevel_select_faces import _modifier_bevel  # noqa: E402

import cftuv  # noqa: E402
from cftuv import bevel_faces, bevel_native, envelope_wall_cut as bridge  # noqa: E402


def _cube(segments, strength):
    _clean()
    obj = _modifier_bevel("Beveled", "cube", segments, strength)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    layer = obj.data.uv_layers.new(name="Artist")
    layer.uv[0].vector = (0.375, -0.625)
    layer.pin[0].value = True
    settings = bpy.context.scene.hotspotuv_decal_mesh
    settings.uv_mapping_mode = "SCAFFOLD"
    settings.uv_height_mode = "NEAREST"
    settings.uv_respect_bevels = True
    settings.uv_join_bevels = False
    return obj


def _source(obj):
    mesh = obj.data
    strength = mesh.attributes.get(bevel_faces.FACE_STRENGTH_ATTRIBUTE)
    return (_state(obj)[:3], None if strength is None else tuple(item.value for item in strength.data),
            tuple(tuple(v.co) for v in mesh.vertices), tuple(tuple(e.vertices) for e in mesh.edges),
            tuple(tuple(f.vertices) for f in mesh.polygons))


def _unwrap(obj):
    before, maps = _source(obj), _maps(obj.data)
    assert bpy.ops.hotspotuv.unwrap_scaffold() == {"FINISHED"}
    after = _maps(obj.data)
    assert _source(obj) == before and after[:-1] == maps
    assert obj.data.uv_layers.active_index == len(maps)
    return after[-1][2]


def _physical_seams(segments):
    obj = _cube(segments, "FSTR_NONE")
    _enter_face_selection(obj, set())
    assert bpy.ops.hotspotuv.select_bevel_faces() == {"FINISHED"}
    assert bpy.ops.hotspotuv.seam_bevel() == {"FINISHED"}
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    assert any(edge.use_seam for edge in obj.data.edges)
    bpy.context.scene.hotspotuv_decal_mesh.uv_respect_bevels = False
    with patch.object(bevel_native, "whole_mesh_roles") as read:
        result = _unwrap(obj)
        read.assert_not_called()
    return result


def _artist_cut():
    obj = _cube(3, "FSTR_ALL")
    mesh = obj.data
    strip = bevel_native.whole_mesh_roles(obj).split.topology.chains[0]
    edges = Counter(mesh.loops[i].edge_index for f in strip for i in mesh.polygons[f].loop_indices)
    mesh.edges[next(i for i, n in edges.items() if n == 2)].use_seam = True
    before = _source(obj), _maps(mesh), mesh.uv_layers.active_index
    try:
        bpy.ops.hotspotuv.unwrap_scaffold()
    except RuntimeError as exc:
        assert "BEVEL_BIND_PATCH_SPLIT" in str(exc), exc
    else:
        raise AssertionError("A strip spanning different artist patches must not bind")
    assert (_source(obj), _maps(mesh), mesh.uv_layers.active_index) == before


def _joined_roles(api, context, binding, result):
    # Read the exact binding supplied by the operator, with no second mesh analysis.
    roles = getmodule(api.bind_bevels).bevel_chain_roles(context, binding)
    assert Counter(r.role.value for r in roles) == {"STRIP_SIDE": 24, "STRIP_END": 24, "JUNCTION_CONTACT": 24}
    assert {(r.strip_index, r.slot, r.edge_ids) for r in roles if r.role.value == "STRIP_SIDE"} == {
        (i, slot, tuple(s.edge_id for s in rail)) for i, strip in enumerate(binding.strips)
        for slot, rail in (("RAIL_A", strip.rail_a), ("RAIL_B", strip.rail_b))
    }
    contacts = {r.use.id: r for r in roles if r.role.value == "JUNCTION_CONTACT"}
    sewn = Counter()
    for end in (r for r in roles if r.role.value == "STRIP_END"):
        node = contacts.pop(end.opposite.id)
        assert node.opposite is end.use and end.opposite is node.use
        assert end.use.patch_id == binding.strips[end.strip_index].patch.id
        assert node.use.patch_id == binding.junctions[node.junction_index].id
        assert (node.strip_index, node.junction_index, node.slot) == (end.strip_index, end.junction_index, end.slot)
        assert len(end.edge_ids) == 3 and set(end.edge_ids) == set(node.edge_ids)
        stitched = end.use.chain_id in result.stitched_chain_ids
        assert all((edge not in result.uv_cut_source_edge_ids) == stitched for edge in end.edge_ids)
        if stitched:
            sewn[node.use.patch_id] += 1
    assert not contacts and sewn == Counter(p.id for p in binding.junctions)
    assert len(result.assembly.islands) == 3


def _joined_and_rejected():
    obj = _cube(3, "FSTR_ALL")
    baseline = _unwrap(obj)
    settings = bpy.context.scene.hotspotuv_decal_mesh
    settings.uv_join_bevels = True
    api = bridge._scaffold(bevels=True, join_bevels=True)
    with patch.object(bridge, "_scaffold", return_value=api):
        with (patch.object(api, "prepare_quilts", wraps=api.prepare_quilts) as planner,
              patch.object(api, "measure", wraps=api.measure) as readback):
            joined = _unwrap(obj)
            assert joined != baseline
            planner.assert_called_once()
            readback.assert_called_once()
            assert len(readback.call_args.args[2]) == 3
            _joined_roles(api, *planner.call_args.args, readback.call_args.args[1])
        # A late rejection must abort without another solve or map.
        mesh = obj.data
        before = _source(obj), _maps(mesh), mesh.uv_layers.active_index
        for reason in ("BEVEL_JOIN_BROKEN_EDGE", "UNRELATED_FAILURE"):
            with (patch.object(api, "measure", side_effect=ValueError(reason)) as readback,
                  patch.object(api, "solve_quilts", wraps=api.solve_quilts) as solve,
                  patch.object(api, "stage", wraps=api.stage) as stage):
                try:
                    bpy.ops.hotspotuv.unwrap_scaffold()
                except RuntimeError as exc:
                    assert reason in str(exc)
                else:
                    raise AssertionError("Validation errors must abort the transaction")
                assert readback.call_count == solve.call_count == stage.call_count == 1
            assert (_source(obj), _maps(mesh), mesh.uv_layers.active_index) == before
        assert obj.mode == "OBJECT"
        assert (_source(obj), _maps(mesh), mesh.uv_layers.active_index) == before


def _joined_guide_switches():
    obj = _cube(3, "FSTR_ALL")
    scene = bpy.context.scene
    settings = scene.hotspotuv_decal_mesh
    settings.uv_join_bevels = True
    api = bridge._scaffold(bevels=True, join_bevels=True)
    with patch.object(bridge, "_scaffold", return_value=api):
        with patch.object(api, "guides", wraps=api.guides) as proposals, patch.object(api, "refine_joined") as refine:
            for straight, constrained in ((True, False), (False, True), (True, True)):
                scene.hotspotuv_settings.straighten_strips = straight
                settings.uv_constrained_fill = constrained
                settings.uv_strip_rows = False
                _unwrap(obj)
                assert proposals.call_count == int(straight and constrained)
                # No ordinary curved strip owner exists on this bevelled cube.
                refine.assert_not_called()


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    cftuv.register()
    try:
        for segments in (1, 3):
            expected = _physical_seams(segments)
            for mode in ("FSTR_NONE", "FSTR_NEW", "FSTR_ALL"):
                assert _unwrap(_cube(segments, mode)) == expected, (segments, mode)
        _artist_cut()
        _joined_and_rejected()
        _joined_guide_switches()
    finally:
        _clean()
        cftuv.unregister()
    print("SCAFFOLD_BEVEL_MAPPING_OK")
