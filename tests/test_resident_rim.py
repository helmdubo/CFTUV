"""An opted-in build changes the final display only. Lean requests use the original model."""
from types import SimpleNamespace

import pytest

from cftuv import envelope_resident as resident
from cftuv import envelope_width_mesh_preview as preview
from cftuv import envelope_width_playback as playback
from cftuv.envelope_playback_seed import FrameSeed
from test_envelope_width_playback import scene as playback_scene  # noqa: F401


def _record(mode):
    return SimpleNamespace(source_name="src", source_digest="digest", kernel_backend="NATIVE",
                           skeleton_backend="NATIVE", embedding_backend="NATIVE", uv_policy_id="UV_DIRECT_STRIP_V1",
                           density="1", stretch_percent=42, dissolve_percent=.390625, invalidation_count=9,
                           analysis_bundle=resident.HostAnalysis(None, None, "request", rim_cleanup=mode))


@pytest.mark.parametrize("mode", ["OFF", "STRICT", "MODERATE", "STRONG", "LIMIT"])
@pytest.mark.parametrize("offset", [.005, .008])
def test_commit_uses_build_policy_even_when_offset_changes(mode, offset):
    record = _record(mode)
    key = preview.sample_key(record, offset)
    assert key[-2:] == (offset, 9)
    assert (key == preview.sample_key(_record("OFF"), offset)) == (mode == "OFF")
    calls = []
    handle = SimpleNamespace(commit_v1=lambda *args, **kwargs: calls.append((args, kwargs)))
    engine = resident.Session(None, "revision", (), 1)
    seed = FrameSeed(engine, handle, "layout", .25, .005, 2)
    sample = playback.Display(preview.sample_key(record, .005), "revision", .25, "layout",
                              None, None, None, seed, {"event": 7})
    controller = SimpleNamespace(width_displayed=sample, width_engine=engine, width_mesh_owner=object())
    resident.commit(controller, .30, key, SimpleNamespace(record=record))
    (args, kwargs), = calls
    assert args[:2] == (8, .30)
    assert (len(args) == 3) == (offset != seed.offset)
    assert kwargs == ({} if mode == "OFF" else {"rim_cleanup": mode})


def test_commit_without_candidates_and_lean_tick_are_unchanged(playback_scene):  # noqa: F811
    handle, _, _ = playback_scene
    original = handle.commit_v1(1, .25).poll_v1(True)
    candidate = handle.commit_v1(1, .25, rim_cleanup="MODERATE").poll_v1(True)
    assert candidate[1]["rim_removed"] == 0
    assert "rim_removed" not in original[1]
    assert candidate[2:] == original[2:]
    assert candidate[1]["layout_digest"] == original[1]["layout_digest"]
    _, job = candidate[0].advance_v1(.26, True, (2, False, 0, True))
    lean = job.poll_v1(True)
    assert "rim_removed" not in lean[1] and "receipt" not in lean[1]
    with pytest.raises(RuntimeError, match="INPUT:RIM_MODE"):
        handle.commit_v1(2, .25, rim_cleanup="unknown").poll_v1(True)


def test_cleanup_checks_active_island_marks_including_ones_carried_from_a_previous_build():
    from cftuv.envelope_production_mesh import ProductionWriteError, _require_rim_mapping
    from cftuv.hotspot_islands import HotspotRecordV2, IslandMarkV1, record_to_json
    from cftuv.hotspot_markup import HotspotMarkV1

    trim = HotspotMarkV1(0, "strip", "trim", 0, 0, 1024, 128, "+y", 0)
    corner = HotspotMarkV1(1, "fold", "corner", 0, 128, 1024, 128, "+y", 16)
    table = (trim, corner)
    _require_rim_mapping(record_to_json(HotspotRecordV2("test", 1024, 1024, 0, table)))
    override = IslandMarkV1(10, 2, ((1., 0., 0.),))
    _require_rim_mapping(record_to_json(HotspotRecordV2("test", 1024, 1024, 0, table, (override,))))
    _require_rim_mapping(record_to_json(HotspotRecordV2("test", 1024, 1024, 2, table)))
    with pytest.raises(ProductionWriteError, match="RIM_MAPPING_INVALID"):
        _require_rim_mapping(record_to_json(HotspotRecordV2("test", 1024, 1024, 0, (trim,), (override,))))
