"""Контуры с того же нативного события, что и позиции меша. Сравнение с binary64-эталоном."""

from struct import pack

import pytest

from cftuv import envelope_tick_domain as tick
from cftuv.envelope_width_contour import from_native, seed_contour
from cftuv.envelope_width_preview import (
    OUTCOME_CLIPPED,
    OUTCOME_MITRE_LIMITED,
    OUTCOME_NO_FACE,
    build_preview_inputs,
    compute_width_preview,
)
from test_envelope_width_preview import _bottom, _grid, _load_wall


def _segments(preview):
    for line in preview.polylines:
        for left, right in zip(line, line[1:]):
            yield pack("<6f", *left, *right)


def test_the_line_buffer_is_lazy_and_segments_do_not_connect_successive_lines():
    pytest.importorskip("numpy")
    starts = pack("<3Q", 0, 3, 5)
    points = pack("<15d", *[i / 11 for i in range(15)])
    counts = [2, 1, 0, 0, 0]
    original = [(OUTCOME_NO_FACE, 1)]
    frame = from_native((0.2, 0.01, starts, points, counts, original, 0.0))
    assert (frame.lines, frame.points) == (2, 5)
    assert frame.outcomes == ((OUTCOME_CLIPPED, 2), (OUTCOME_MITRE_LIMITED, 1), *original)
    assert frame.polylines[-1] == frame.polylines[:][1]
    assert frame.polylines.segments().tobytes() == b"".join(_segments(frame))
    with pytest.raises(IndexError):
        _ = frame.polylines[-3]
    empty = from_native((1., 0., pack("<Q", 0), b"", [0] * 5, original, 0.0))
    assert empty.polylines == ()
    assert empty.polylines.segments().shape == (0, 3)
    assert empty.outcomes == tuple(original)
    assert seed_contour(None) is None


@pytest.fixture
def playback(monkeypatch):
    module = tick._module()
    if not hasattr(getattr(module, "PlaybackV1", None), "with_contour_v1"):
        pytest.skip("requires native playback with contours")
    from cftuv.envelope_production_view import build_domain_view, structure_token
    from cftuv.envelope_production_weld import WELD_LAW_MEAN_LEVEL
    from cftuv.envelope_view_bytes import encode_view
    from test_native_commit_result import _native_inputs

    monkeypatch.setenv("CFTUV_PARAMETRIC", "1")
    run, item, row, _ = _native_inputs(0, 0.0, "0.25")
    engine = module.EngineSessionV1(run.revision, 1)
    engine.open_v1([("main", item.prepared.wire)])
    view = build_domain_view(row)
    sources = [("main", None, row, encode_view(view, structure_token(view)))]
    policy = run.uv_policy_id, run.topology_law, tick.lift_law(), run.decal_offset or ""
    frame, *_ = module.PlaybackV1.seed_v1(engine, sources, 0.25, 0.001, WELD_LAW_MEAN_LEVEL, policy, 1)
    yield frame
    engine.release()


def test_one_event_keeps_the_reference_lines_caps_and_diagnostics(playback):
    mesh, ids = _grid(12, 8, 0.5)
    bottom = _bottom(mesh, ids, 12)
    grid = build_preview_inputs(mesh.surface(), [(0, bottom), (7, bottom)])
    wall = build_preview_inputs(*_load_wall())
    for inputs in (grid, wall):
        preset = seed_contour(inputs)
        with pytest.raises(ValueError, match="PREVIEW_CONTOUR_SEED_TRUNCATED"):
            playback.with_contour_v1((preset[0][:-1], *preset[1:]))
        seeded = playback.with_contour_v1(preset)
        for width in (0.25, 0.4, 1.5, 50., 0.25):
            rendered, job = seeded.advance_v1(width, False)
            assert job is None
            live, held, _, refusal, *_ = rendered[2]
            skipped = frozenset({0}) if live and not held and not refusal else frozenset()
            expected = compute_width_preview(inputs, width, lift=0.001, skip_patches=skipped)
            actual = from_native(rendered[3])
            assert (actual.method, actual.width, actual.lift) == (expected.method, width, 0.001)
            assert actual.outcomes == expected.outcomes
            assert actual.polylines == expected.polylines
            assert rendered[3][3] == b"".join(pack("<3d", *p) for line in expected.polylines for p in line)
    assert playback.advance_v1(0.25, False)[0][3] is None
