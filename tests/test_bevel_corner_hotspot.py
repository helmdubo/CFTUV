"""Trim and Corner share the same assignment rules. Both decals must keep each bevel segment intact."""

import json
import sys
from dataclasses import replace
from importlib.util import find_spec, module_from_spec
from types import SimpleNamespace

import numpy as np
import pytest

from cftuv import bevel_wings, envelope_production_mesh as writer, hotspot_blender as hotspot, hotspot_islands as islands
from cftuv.hotspot_mapping import segment_atlas_uvs
from cftuv.hotspot_markup import HotspotMarkupV1, whole_texture_mark
from test_bevel_both_hotspot import COPY, _Both, _BothMesh, _mapping, _marks
from test_bevel_wings import ALPHA, H, _strip


TRIM, CORNER = _marks()
OTHER = replace(CORNER, id=2, y=384)
SHEET = HotspotMarkupV1(1024, 512, "sheet", (TRIM, CORNER, OTHER))


def _record(mark=CORNER, swap=False):
    return replace(islands.record_of(_mapping(mark, swap)), segments=True)


@pytest.mark.parametrize("side", ["BOTH", "INWARD", "OUTWARD", "STRIP_BOUNDARIES", None])
def test_build_accepts_either_kind_and_preserves_the_missing_mark_refusal(monkeypatch, side):
    monkeypatch.setattr(hotspot, "read_material_markup", lambda _: ("Sheet", SHEET, ()))
    settings = SimpleNamespace(enabled=False, mark_id=TRIM.id, swap_wings=True)
    scene = SimpleNamespace(hotspotuv_hotspot=settings)
    assert hotspot.press_record(scene, face_side=side) == (None, "", "")
    settings.enabled = True
    for mark in (TRIM, CORNER):
        settings.mark_id = mark.id
        text, refusal, _ = hotspot.press_record(scene, side)
        assert not refusal and text == islands.record_to_json(_record(mark, True))
        assert "corner_only" not in text
    settings.mark_id = 999
    assert hotspot.press_record(scene, side)[1] == "HOTSPOT_MARK_NOT_FOUND"


@pytest.mark.parametrize("start,marks,target,counter", [
    (CORNER, (), whole_texture_mark(1024, 512), islands.COUNTER_FALLBACK_WHOLE),
    (CORNER, (TRIM,), TRIM, islands.COUNTER_FALLBACK_CORNER_TO_TRIM),
    (CORNER, (TRIM, OTHER), OTHER, islands.COUNTER_FALLBACK_SAME_KIND),
    (TRIM, (CORNER,), CORNER, islands.COUNTER_FALLBACK_TRIM_TO_WING),
    (CORNER, (replace(TRIM, id=CORNER.id), OTHER), replace(TRIM, id=CORNER.id), islands.COUNTER_MARKS_CHANGED),
    (TRIM, (replace(CORNER, id=TRIM.id),), replace(CORNER, id=TRIM.id), islands.COUNTER_MARKS_CHANGED),
])
def test_old_corner_only_flag_does_not_block_kind_changes_or_fallback(start, marks, target, counter):
    text = islands.record_to_json(_record(start, True))
    legacy = json.dumps(dict(json.loads(text), corner_only=True))
    record = replace(islands.record_from_json(legacy), segments=True)
    assert islands.record_to_json(record) == text
    fresh, codes, counts = islands.refresh_record(record, replace(SHEET, marks=marks), [3, 3], [record.default] * 2)
    assert fresh.segments and fresh.mapping(fresh.default).mark == target
    assert fresh.default == islands.code_for(target, start == CORNER)
    assert codes.tolist() == [fresh.default] * 2 and counts[counter] == 1


@pytest.mark.parametrize("mark", [TRIM, OTHER])
def test_rebuild_preserves_segment_overrides_and_rejects_lost_or_ambiguous_anchors(mark):
    record = _record()
    moved = replace(CORNER, y=200)
    fresh, codes, _ = islands.refresh_record(record, replace(SHEET, marks=(moved,)), [3], [record.default])
    assert fresh.segments and fresh.mapping(codes[0]).mark == moved
    override = islands.IslandMarkV1(COPY, islands.code_for(mark, True), ((0., 0., 0.),))
    old = replace(record.with_marks([mark]), islands=(override,))
    carried, dropped = islands.carry_islands(old, fresh, SHEET.marks)
    assert not dropped and carried.islands == (override,) and carried.mark(mark.id) == mark
    assert islands.carry_islands(old, fresh, (CORNER,)) == (carried, 0)
    retyped = replace(TRIM if mark == OTHER else OTHER, id=mark.id)
    updated, dropped = islands.carry_islands(old, fresh, (retyped,))
    assert not dropped and updated.mark(mark.id) == retyped
    assert updated.islands == (replace(override, code=islands.code_for(retyped, False)),)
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


def test_apply_trim_to_old_corner_record_and_refresh_the_remaining_segment(operators):
    ops, refresh = operators
    mesh, _, codes = _assigned()
    mesh[hotspot.MESH_PROPERTY] = json.dumps(dict(json.loads(mesh[hotspot.MESH_PROPERTY]), corner_only=True))
    record, error = hotspot.mesh_record(mesh)
    assert not error and record.segments
    selected = codes == record.default
    retyped = replace(TRIM, id=OTHER.id, y=352)
    changed, _ = ops.apply_to_selection(mesh, record, SHEET.with_marks((TRIM, retyped)), TRIM, True, faces=selected)
    assert np.array_equal(changed, selected)
    fresh, error = hotspot.mesh_record(mesh)
    assert not error and "corner_only" not in mesh[hotspot.MESH_PROPERTY]
    assert np.array_equal(hotspot.face_codes(mesh, len(codes)), np.where(selected, 0, 4))
    assert fresh.mark(OTHER.id) == retyped and fresh.islands[0].code == islands.code_for(retyped, False)
    counters = refresh.refresh_mesh(mesh, fresh, SHEET.with_marks(()))
    whole = whole_texture_mark(SHEET.width, SHEET.height)
    assert counters[islands.COUNTER_FALLBACK_WHOLE] == 2
    assert set(hotspot.face_codes(mesh, len(codes))) == {islands.code_for(whole, False)}
    assert np.allclose(mesh.uvs(), segment_atlas_uvs(_Both().wings, _mapping(whole)), atol=1e-6)


def test_unknown_override_is_refused_before_apply_or_refresh(operators):
    ops, refresh = operators
    mesh, record, codes = _assigned()
    broken = replace(record, islands=(replace(record.islands[0], code=islands.encode(999, False)),))
    before = mesh.uvs()
    changed, refusal = ops.apply_to_selection(mesh, broken, SHEET, TRIM, False, faces=codes == record.default)
    assert changed is None and refusal[0] == "HOTSPOT_BEVEL_MARK_CONFLICT"
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_MARK_CONFLICT"):
        refresh.refresh_mesh(mesh, broken, SHEET)
    assert np.array_equal(mesh.uvs(), before) and np.array_equal(hotspot.face_codes(mesh, len(codes)), codes)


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


@pytest.mark.parametrize("mark", [TRIM, CORNER])
def test_unmapped_first_pick_maps_only_the_chosen_segment(operators, mark):
    ops, _ = operators
    mesh = _mesh()
    empty = islands.unmapped_record("Sheet", 1024, 512)
    group = hotspot.mesh_arrays(mesh)[2]
    selected = group == group[0]
    before = mesh.uvs()
    changed, _ = ops.apply_to_selection(mesh, empty, SHEET, mark, True, faces=selected)
    assert np.array_equal(changed, selected)
    assert np.array_equal(hotspot.face_codes(mesh, len(group)), np.where(selected, islands.code_for(mark, True), islands.NO_MARK))
    loops = np.repeat(selected, hotspot.mesh_arrays(mesh)[1])
    assert np.array_equal(mesh.uvs()[~loops], before[~loops])
    assert np.allclose(mesh.uvs()[loops], segment_atlas_uvs(before[loops], _mapping(mark, True)))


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


def test_both_meshes_with_and_without_side_metadata_use_segments_on_first_assignment():
    mesh = _mesh()
    empty = islands.unmapped_record("Sheet", 1024, 512)
    record = hotspot.with_mesh_islands(mesh, empty)
    assert record.segments
    hotspot.require_bevel_segments(mesh, record)
    mesh[writer.BEVEL_HOTSPOT_SIDE_PROPERTY] = "OUTWARD"
    with pytest.raises(islands.CornerRefused, match="HOTSPOT_BEVEL_SEGMENT_LOST"):
        hotspot.require_bevel_segments(mesh, hotspot.with_mesh_islands(mesh, empty))
    del mesh[writer.BEVEL_HOTSPOT_SIDE_PROPERTY]
    legacy = hotspot.with_mesh_islands(mesh, empty)
    assert legacy.segments
    hotspot.require_bevel_segments(mesh, legacy)


@pytest.mark.parametrize("side", ["INWARD", "OUTWARD", "STRIP_BOUNDARIES"])
def test_bevel_without_wings_uses_regular_islands(side):
    mesh = {writer.BEVEL_HOTSPOT_SIDE_PROPERTY: side}
    record = hotspot.with_mesh_islands(mesh, _record())
    assert not record.segments
    hotspot.require_bevel_segments(mesh, record)


@pytest.mark.parametrize("mark", [TRIM, CORNER])
@pytest.mark.parametrize("damage", ["absent", "negative", "orphan", "wrong_owner", "mixed", "unknown"])
def test_bad_segment_or_mark_is_refused_before_any_atlas_write(damage, mark):
    mesh = _mesh()
    record = _record(mark).with_marks([OTHER])
    refusal = "HOTSPOT_BEVEL_SEGMENT_LOST"
    if damage == "absent":
        del mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE]
    elif damage in ("negative", "orphan"):
        mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE].data.values[0] = -1 if damage == "negative" else 123
    elif damage == "wrong_owner":
        copy = np.flatnonzero(mesh.attributes["cftuv_domain"].data.values == COPY)
        mesh.attributes[bevel_wings.SEGMENT_ATTRIBUTE].data.values[copy[0]] = 1
    else:
        attribute = mesh.attributes.new(islands.MARK_ATTRIBUTE, "INT", "FACE")
        attribute.data.values[:] = record.default
        if damage == "mixed":
            attribute.data.values[0] = islands.code_for(OTHER, True)
        else:
            attribute.data.values[:] = islands.encode(999, False)
        refusal = "HOTSPOT_BEVEL_MARK_CONFLICT"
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
