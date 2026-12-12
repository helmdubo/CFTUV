"""Corner assignments are opt-in on new bevel face builds, including a first pick after an untextured build."""

import sys
from dataclasses import replace
from importlib.util import find_spec, module_from_spec
from types import SimpleNamespace

import numpy as np
import pytest

from cftuv import bevel_wings, envelope_production_mesh as writer, hotspot_blender as hotspot, hotspot_islands as islands
from cftuv.hotspot_mapping import segment_atlas_uvs
from cftuv.hotspot_markup import HotspotMarkupV1
from test_bevel_both_hotspot import COPY, _Both, _BothMesh, _mapping, _marks
from test_bevel_wings import ALPHA, H, _strip


TRIM, CORNER = _marks()
OTHER = replace(CORNER, id=2, y=384)
SHEET = HotspotMarkupV1(1024, 512, "sheet", (TRIM, CORNER, OTHER))


def _record():
    return replace(islands.record_of(_mapping(CORNER)), corner_only=True, segments=True)


def test_build_refuses_trim_and_unverified_half_wings_only_for_hotspot_face_presses(monkeypatch):
    monkeypatch.setattr(hotspot, "read_material_markup", lambda _: ("Sheet", SHEET, ()))
    settings = SimpleNamespace(enabled=False, mark_id=TRIM.id, swap_wings=True)
    scene = SimpleNamespace(hotspotuv_hotspot=settings)
    for side in ("BOTH", "INWARD", "OUTWARD", None):
        assert hotspot.press_record(scene, face_side=side) == (None, "", "")
    settings.enabled = True
    text, refusal, _ = hotspot.press_record(scene)
    assert not refusal and text == islands.record_to_json(islands.record_of(_mapping(TRIM)))
    assert hotspot.press_record(scene, "BOTH")[1] == "HOTSPOT_BEVEL_CORNER_REQUIRED"
    settings.mark_id = 999
    assert hotspot.press_record(scene, "BOTH")[1] == "HOTSPOT_MARK_NOT_FOUND"
    settings.mark_id = CORNER.id
    for side in ("INWARD", "OUTWARD"):
        assert hotspot.press_record(scene, side)[1] == "HOTSPOT_BEVEL_SIDE_UNSUPPORTED"
    text, refusal, _ = hotspot.press_record(scene, "BOTH")
    record = islands.record_from_json(text)
    assert not refusal and record.corner_only and record.default == islands.code_for(CORNER, True)
    assert not islands.record_from_json(hotspot.press_record(scene)[0]).corner_only


@pytest.mark.parametrize("marks", [(), (TRIM,), (replace(TRIM, id=CORNER.id), OTHER)])
def test_removed_or_retyped_corner_preserves_previous_mark_without_trim_or_whole_texture_fallback(marks):
    record = _record()
    markup = replace(SHEET, marks=marks)
    for operation in (islands.refresh_marks, lambda old, new: islands.refresh_record(old, new, [3], [record.default])):
        with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_CORNER_REQUIRED"):
            operation(record, markup)
    legacy = replace(record, corner_only=False)
    text = islands.record_to_json(legacy)
    assert "corner_only" not in text and islands.record_to_json(islands.record_from_json(text)) == text
    fresh, _, _ = islands.refresh_record(legacy, markup, [3], [record.default])
    assert fresh.mapping(fresh.default).mark.kind == "trim" and not fresh.corner_only


def test_corner_protection_survives_refresh_swap_and_rebuild_but_rejects_stale_or_legacy_trim_overrides():
    record = _record()
    moved = replace(CORNER, y=200)
    fresh, codes, _ = islands.refresh_record(record, replace(SHEET, marks=(moved,)), [3], [record.default])
    assert fresh.corner_only and fresh.mapping(codes[0]).mark == moved
    override = islands.IslandMarkV1(COPY, islands.code_for(OTHER, True), ((0., 0., 0.),))
    old = replace(record.with_marks([OTHER]), islands=(override,))
    carried, dropped = islands.carry_islands(old, fresh, SHEET.marks)
    assert not dropped and carried.islands == (override,) and carried.corner_only
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_MARK_CONFLICT"):
        islands.carry_islands(old, fresh, (CORNER, TRIM))
    legacy = replace(old.with_marks([TRIM]), corner_only=False, islands=(replace(override, code=islands.code_for(TRIM, False)),))
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_MARK_CONFLICT"):
        islands.carry_islands(legacy, fresh, SHEET.marks)
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_SEGMENT_LOST"):
        islands.island_codes(carried, [COPY * islands.GROUP_DOMAIN_SCALE], None, np.ones((1, 3)), np.array([COPY * islands.GROUP_DOMAIN_SCALE]))
    ambiguous = COPY * islands.GROUP_DOMAIN_SCALE + np.arange(2)
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_MARK_CONFLICT"):
        islands.island_codes(carried, ambiguous, None, np.zeros((2, 3)), ambiguous)


def _mesh():
    mesh = _BothMesh(_Both())
    mesh[writer.BEVEL_HOTSPOT_SIDE_PROPERTY] = "BOTH"
    mesh[bevel_wings.MESH_PROPERTY] = bevel_wings.wings_to_json(bevel_wings.WingsRecordV3(COPY))
    mesh.uv_layers["UVMap"].name = "UVMap"
    mesh.update = lambda: None
    writer._map_hotspot(mesh)
    return mesh


@pytest.fixture
def operators(monkeypatch):
    # Load the real operator paths without registering Blender classes or retaining mock modules.
    monkeypatch.setattr(hotspot.bpy, "types", SimpleNamespace(Operator=object, Menu=object), raising=False)
    monkeypatch.setitem(sys.modules, "bpy.props", SimpleNamespace(IntProperty=int, StringProperty=str))
    monkeypatch.setitem(sys.modules, "bpy.app.handlers", SimpleNamespace(persistent=lambda callback: callback))
    modules = []
    for name in ("cftuv.hotspot_island_ops", "cftuv.hotspot_refresh"):
        spec = find_spec(name)
        module = module_from_spec(spec)
        monkeypatch.setitem(sys.modules, name, module)
        spec.loader.exec_module(module)
        modules.append(module)
    return modules


def _assigned():
    mesh = _mesh()
    record = _record().with_marks([OTHER])
    group = hotspot.mesh_arrays(mesh)[2]
    codes = np.where(group == group[0], islands.code_for(OTHER, False), record.default)
    hotspot.map_with_codes(mesh, record, mesh.uvs(), codes)
    record = hotspot.remembered_record(mesh, record)
    mesh[hotspot.MESH_PROPERTY] = islands.record_to_json(record)
    assert len(record.islands) == 1 and set(codes) == {2, 4}
    return mesh, hotspot.mesh_record(mesh)[0], codes


def test_missing_codes_recover_from_the_copy_before_refresh_or_partial_reassignment(operators):
    ops, refresh = operators
    mesh, record, codes = _assigned()
    del mesh.attributes[islands.MARK_ATTRIBUTE]
    moved = SHEET.with_marks((TRIM, replace(CORNER, y=208), replace(OTHER, y=352)))
    assert refresh.refresh_mesh(mesh, record, moved) is not None
    assert np.array_equal(hotspot.face_codes(mesh, len(codes)), codes)
    fresh, error = hotspot.mesh_record(mesh)
    assert not error and fresh.islands == record.islands
    del mesh.attributes[islands.MARK_ATTRIBUTE]
    before = mesh.uvs()
    selected = codes == record.default
    changed, _ = ops.apply_to_selection(mesh, fresh, moved, moved.mark(CORNER.id), True, faces=selected)
    assert np.array_equal(changed, selected)
    untouched = np.repeat(~selected, hotspot.mesh_arrays(mesh)[1])
    assert np.array_equal(before[untouched], mesh.uvs()[untouched])
    assert np.array_equal(hotspot.face_codes(mesh, len(codes)), np.where(selected, 3, 4))


def test_lost_anchors_refuse_refresh_and_reassignment_before_write(operators):
    ops, refresh = operators
    mesh, record, codes = _assigned()
    del mesh.attributes[islands.MARK_ATTRIBUTE]
    mesh.attributes["position"].data.values += 10
    before = mesh.uvs(), mesh[hotspot.MESH_PROPERTY]
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_SEGMENT_LOST"):
        refresh.refresh_mesh(mesh, record, SHEET.with_marks((replace(CORNER, y=208), OTHER)))
    changed, refusal = ops.apply_to_selection(mesh, record, SHEET, CORNER, True, faces=codes == record.default)
    assert changed is None and refusal[0] == "HOTSPOT_BEVEL_SEGMENT_LOST"
    assert np.array_equal(before[0], mesh.uvs()) and mesh[hotspot.MESH_PROPERTY] == before[1]
    assert islands.MARK_ATTRIBUTE not in mesh.attributes


def test_unmapped_first_pick_maps_only_the_chosen_segment(operators):
    ops, _ = operators
    mesh = _mesh()
    empty = islands.unmapped_record("Sheet", 1024, 512)
    group = hotspot.mesh_arrays(mesh)[2]
    selected = group == group[0]
    changed, _ = ops.apply_to_selection(mesh, empty, SHEET, CORNER, False, faces=selected)
    assert np.array_equal(changed, selected)
    assert np.array_equal(hotspot.face_codes(mesh, len(group)), np.where(selected, 2, islands.NO_MARK))


def test_edge_trim_preflight_needs_no_geometry_or_attribute_reads():
    mesh = {hotspot.MESH_PROPERTY: islands.record_to_json(islands.record_of(_mapping(TRIM)))}
    hotspot.check_bevel_mapping(mesh)


def test_wing_assigned_to_another_valid_strip_cannot_split_the_rail_on_apply_or_refresh(operators):
    ops, refresh = operators
    mesh = _mesh()
    record = _record()
    mesh[hotspot.MESH_PROPERTY] = islands.record_to_json(record)
    hotspot.map_mesh_uvs(mesh)
    segments = mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE].data.values
    assert segments[0] == 0 and 1 in segments
    assert mesh.attributes["cftuv_domain"].data.values[0] != COPY
    segments[0] = 1
    before = mesh.uvs(), mesh[hotspot.MESH_PROPERTY]
    changed, refusal = ops.apply_to_selection(mesh, record, SHEET, OTHER, False, faces=segments == 1)
    assert changed is None and refusal[0] == "HOTSPOT_BEVEL_SEGMENT_LOST"
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_SEGMENT_LOST"):
        refresh.refresh_mesh(mesh, record, SHEET.with_marks((replace(CORNER, y=208), OTHER)))
    assert np.array_equal(before[0], mesh.uvs()) and before[1] == mesh[hotspot.MESH_PROPERTY]
    assert set(hotspot.face_codes(mesh, len(segments))) == {record.default}


@pytest.mark.parametrize("damage,reason", [("mixed", "HOTSPOT_BEVEL_MARK_CONFLICT"), ("layout", "HOTSPOT_BEVEL_SEGMENT_LOST"),
                                           ("record", "HOTSPOT_MAPPING_RECORD_INVALID")])
def test_preview_refuses_conflicts_before_writing_positions_uvs_or_owners(damage, reason):
    mesh, _, _ = _assigned()
    if damage == "mixed":
        mesh.attributes[islands.MARK_ATTRIBUTE].data.values[0] = 2
    elif damage == "layout":
        del mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE]
    else:
        mesh[hotspot.MESH_PROPERTY] = "{"
    before = {name: attr.data.values.tobytes() for name, attr in mesh.attributes.items()}
    with pytest.raises(writer.ProductionWriteError, match=reason):
        writer.write_preview_geometry(mesh, mesh.attributes["position"].data.values + 1, mesh.uvs().reshape(-1) + 2,
                                      mesh.attributes["cftuv_owner"].data.values + 3)
    assert before == {name: attr.data.values.tobytes() for name, attr in mesh.attributes.items()}


def test_first_assignment_after_build_without_hotspot_is_protected_only_on_new_bevel_meshes():
    mesh = _mesh()
    empty = islands.unmapped_record("Sheet", 1024, 512)
    record = hotspot.with_mesh_islands(mesh, empty)
    assert record.corner_only and record.segments
    hotspot.require_bevel_segments(mesh, record)
    mesh[writer.BEVEL_HOTSPOT_SIDE_PROPERTY] = "OUTWARD"
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_SIDE_UNSUPPORTED"):
        hotspot.require_bevel_segments(mesh, record)
    del mesh[writer.BEVEL_HOTSPOT_SIDE_PROPERTY]
    legacy = hotspot.with_mesh_islands(mesh, empty)
    assert legacy.segments and not legacy.corner_only


@pytest.mark.parametrize("damage", ["absent", "negative", "orphan", "wrong_owner", "mixed", "trim"])
def test_bad_segment_or_mark_is_refused_before_any_atlas_write(damage):
    mesh = _mesh()
    record = _record()
    refusal = "HOTSPOT_BEVEL_SEGMENT_LOST"
    if damage == "absent":
        del mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE]
    elif damage in ("negative", "orphan"):
        mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE].data.values[0] = -1 if damage == "negative" else 123
    elif damage == "wrong_owner":
        copy = np.flatnonzero(mesh.attributes["cftuv_domain"].data.values == COPY)
        mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE].data.values[copy[0]] = 1
    elif damage == "mixed":
        attribute = mesh.attributes.new(islands.MARK_ATTRIBUTE, "INT", "FACE")
        attribute.data.values[:] = record.default
        attribute.data.values[0] = islands.code_for(CORNER, True)
        refusal = "HOTSPOT_BEVEL_MARK_CONFLICT"
    else:
        record = islands.record_of(_mapping(TRIM))
        refusal = "HOTSPOT_BEVEL_CORNER_REQUIRED"
    mesh[hotspot.MESH_PROPERTY] = islands.record_to_json(record)
    before = mesh.uvs()
    with pytest.raises(writer.ProductionWriteError, match=refusal):
        hotspot.map_mesh_uvs(mesh)
    assert np.array_equal(before, mesh.uvs())


@pytest.mark.parametrize("swap", [False, True])
def test_width_changes_bevel_footprint_not_the_centre_or_density_ratio_and_band_is_advisory(swap):
    uv, vertex, starts, domain, owner, points, position = _strip()
    for width in (ALPHA, 2 * ALPHA):
        outer = np.repeat(domain != COPY, np.diff(starts))
        chart = uv.copy()
        chart[outer, 0] *= ALPHA / width
        xyz = position.copy()
        xyz[xyz[:, 1] < 0, 1] = -width
        xyz[xyz[:, 1] > 2 * H, 1] = 2 * H + width
        wings, _, _ = bevel_wings.wing_uvs(chart, vertex, starts, domain, owner, COPY, xyz)
        atlas = segment_atlas_uvs(wings, _mapping(CORNER, swap))
        assert np.array_equal(atlas, segment_atlas_uvs(wings, _mapping(replace(CORNER, band=0), swap)))
        pixels = atlas * [1024, 512]
        centre = CORNER.y + CORNER.h / 2
        assert np.allclose(pixels[points[:, 1] == H, 1], centre)
        assert np.isclose(np.ptp(pixels[~outer, 1]), CORNER.h * H / (H + width))
        assert np.isclose(np.ptp(pixels[:, 0]) / np.ptp(points[:, 0]), CORNER.h / (2 * (H + width)))
        assert set(np.unique(np.round(pixels[:, 1], 8))[[0, -1]]) == {CORNER.y, CORNER.y + CORNER.h}
