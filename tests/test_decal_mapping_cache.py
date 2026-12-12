"""Repeated Blender writes share only immutable property values, never mesh state."""

import json
from collections import Counter
from dataclasses import fields, is_dataclass, replace

import numpy as np
import pytest

from cftuv import bevel_wings as wings, bevel_wings_blender, envelope_production_mesh as writer
from cftuv import hotspot_blender as hotspot, hotspot_islands as islands
from cftuv.hotspot_mapping import mapping_to_json
from test_bevel_both_hotspot import COPY, _Both, _BothMesh, _mapping, _marks


@pytest.fixture(autouse=True)
def _clear_records():
    readers = wings.wings_from_json, islands.record_from_json
    for read in readers:
        read.cache_clear()
    yield
    for read in readers:
        read.cache_clear()


def test_both_and_hotspot_decode_each_property_once_across_preview_writes(monkeypatch):
    both = _Both()
    mesh = _BothMesh(both)
    # Preview starts from an existing Both mesh. Keep the JSON caches cold.
    segments = mesh.attributes.new(wings.SEGMENT_ATTRIBUTE, "INT", "FACE")
    segments.data.foreach_set("value", both.plan.face_segment)
    mesh.uv_layers["UVMap"].name = "UVMap"
    mesh.update = lambda: None
    positions = both.positions.astype(np.float32).reshape(-1)
    uvs = both.uvs.astype(np.float32).reshape(-1)
    trim = _marks()[0]
    first, second = (islands.record_to_json(islands.record_of(_mapping(mark))) for mark in (trim, replace(trim, y=128)))
    copy = wings.wings_to_json(wings.WingsRecordV3(COPY))
    calls = Counter()
    loads = json.loads

    def count(text, *args, **kwargs):
        calls[text] += 1
        return loads(text, *args, **kwargs)

    monkeypatch.setattr(json, "loads", count)

    def frame(text):
        mesh[wings.MESH_PROPERTY] = copy.encode().decode()
        mesh[hotspot.MESH_PROPERTY] = text.encode().decode()
        writer.write_preview_geometry(mesh, positions, uvs)
        return mesh.uvs().tobytes(), mesh.edges.seam.tobytes()

    original = frame(first)
    assert all(frame(first) == original for _ in range(10))
    assert calls == {copy: 1, first: 1}
    changed = frame(second)
    assert changed[0] != original[0] and changed[1] == original[1]
    assert frame(first) == original
    assert calls == {copy: 1, first: 1, second: 1}

    mesh[wings.MESH_PROPERTY] = wings.wings_to_json(wings.WingsRecordV3(COPY + 1))
    assert hotspot.segment_layout(mesh)[0] == COPY + 1
    mesh[wings.MESH_PROPERTY] = "[]"
    assert bevel_wings_blender.map_mesh_wings(mesh) == {bevel_wings_blender.BEVEL_WINGS_RECORD_INVALID: 1}
    assert hotspot.segment_layout(mesh) is None
    assert hotspot.mesh_record(mesh)[0].segments
    with pytest.raises(writer.ProductionWriteError, match=islands.HOTSPOT_BEVEL_SEGMENT_LOST):
        writer.write_preview_geometry(mesh, positions, uvs)
    del mesh[wings.MESH_PROPERTY]
    assert not hotspot.mesh_record(mesh)[0].segments
    mesh[hotspot.MESH_PROPERTY] = "{"
    assert hotspot.mesh_record(mesh)[0] is None
    assert frame(first) == original


def _immutable(value):
    if type(value) in (int, float, str, bool, type(None)):
        return
    if isinstance(value, tuple):
        for item in value:
            _immutable(item)
        return
    assert is_dataclass(value) and value.__dataclass_params__.frozen
    for field in fields(value):
        _immutable(getattr(value, field.name))


def test_cached_records_are_deeply_immutable_and_retention_is_bounded():
    old = mapping_to_json(_mapping(_marks()[1]))
    record = islands.record_from_json(old)
    _immutable(record)
    anchor = islands.IslandMarkV1(3, record.default, ((1., 2., 3.),))
    for domain in range(16):
        text = islands.record_to_json(replace(record, islands=(replace(anchor, domain=domain),)))
        _immutable(islands.record_from_json(text))
        _immutable(wings.wings_from_json(wings.wings_to_json(wings.WingsRecordV3(domain))))
    for reader in (islands.record_from_json, wings.wings_from_json):
        info = reader.cache_info()
        assert info.currsize == info.maxsize == 2


@pytest.mark.parametrize("mutable", [[], {"bad": True}])
def test_a_malformed_v1_mark_cannot_insert_mutable_fields_into_the_cache(mutable):
    data = json.loads(mapping_to_json(_mapping(_marks()[0])))
    data["mark"]["name"] = mutable
    with pytest.raises(ValueError, match="scalars"):
        islands.record_from_json(json.dumps(data))
    assert islands.record_from_json.cache_info().currsize == 0
