"""DRAG_FRAME_FAST_LANE_V1 (DRAG-FULL part 2b): a steady lean drag tick is one Rust call over the handles a full lean run left in the session.

What is executable here (synthetic fixtures only; the field sweep and `tools/native_tick_gate.py` are the gates on real scenes):
* a drag (lean ticks at moving widths, in the parent and through a pool) answers on the fast lane EXACTLY as the full path (the hook
  `CFTUV_DRAG_FRAME=0`): every result field, the backend record and placement, every counter of the run but the frame's own, the panel line;
  the first tick after the press takes the full path and captures the frame, the later ones take the frame;
* the fast lane writes nothing into the session (DRAG_FRAME_WRITES_NOTHING_V1): the generation of its caches and the result cache keys stay
  as they were;
* a write into the session's caches, other laws, a width whose result the session's cache holds, the hook `0` and an extension without the frame
  each take the full path, by name (`DRAG_FRAME_DECLINED_<reason>` and the panel's `drag frame declined: <reason>`), and the full path captures
  the frame anew;
* a cancelled fast tick is the full path's `ProductionCancelled`, never a mixed frame.

The fast lane exists on the native route of the drag tick only: without the extension's frame the module is skipped by name.
"""

from __future__ import annotations

import sys
import threading
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src", ROOT / "tests"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv import envelope_drag_frame as drag  # noqa: E402
from cftuv.envelope_debug_session import EnvelopeDebugSessionController  # noqa: E402
from cftuv.envelope_kernel_backend import TICK_DOMAIN_ENVIRONMENT  # noqa: E402
from cftuv.envelope_production_export import _run_counters, production_timing_text, run_production  # noqa: E402
from cftuv.envelope_production_result import PLACEMENT_CACHED, ProductionCancelled  # noqa: E402
from content_fixtures import InProcessPool, with_revision  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402
from tick_routes import skip_without_tick  # noqa: E402

ROW = 5
EDGES = frozenset(range(ROW))
ALPHA = 0.25
WIDTHS = (0.2262, 0.231, 0.2405, 0.2201)
OFFSET = 0.001
#: The fields of a domain's result that must agree (the seconds are a clock, not an answer).
ANSWER = (
    "patch_id", "domain_id", "outcome", "detail", "counters", "normal", "diagnostics", "source_normal", "chart_orientation", "offset_normal_law",
    "offset_normals_digest", "decal_topology_law", "structure_digest", "alpha_interval", "placement", "backend_record", "lean", "is_materialized",
)


@pytest.fixture(autouse=True)
def _native_frame(monkeypatch):
    """The native route of the tick (no hook) with the extension's frame; the frame's own hook unset."""

    monkeypatch.delenv(TICK_DOMAIN_ENVIRONMENT, raising=False)
    monkeypatch.delenv(drag.DRAG_FRAME_ENV, raising=False)
    skip_without_tick()
    if drag._native() is None:
        pytest.skip(f"the fast lane needs the extension's drag frame (DRAG_FRAME_SCHEMA {drag.DRAG_FRAME_SCHEMA})")


@pytest.fixture(scope="module", params=[0.0, 1.0], ids=["flat", "unfolded"])
def row(request):
    return with_revision(quad_row_bundle(ROW, lifted_corner=request.param), f"row{request.param}")


def _press(controller, bundle, alpha, *, lean=True, pool=None, offset=OFFSET, cancel=None):
    return run_production(
        controller, bundle, EDGES, alpha, source_object_key="object", source_data_key="mesh", density=None, workers=0 if pool is None else 2,
        domain_pool=pool, lean=lean, decal_offset=offset, cancel=cancel,
    )


def _warm(bundle, pool=None):
    controller = EnvelopeDebugSessionController()
    _press(controller, bundle, ALPHA, lean=False, pool=pool)
    return controller


def _answers(run) -> list:
    return [tuple(repr(getattr(result, name)) for name in ANSWER) for result in run.results]


def _counters(run) -> dict:
    return {name: value for name, value in _run_counters(run.profile).items() if not name.startswith("DRAG_FRAME_")}


def _line(run) -> str:
    """The panel line without its seconds and without the frame's own segment."""

    text = production_timing_text(run).split(" | drag frame", 1)[0]
    return text.split(" s | ", 1)[1]


def _fast(run) -> bool:
    return bool(_run_counters(run.profile).get(drag.COUNTER_FAST))


def _declined(run) -> dict:
    return {name[len(drag.COUNTER_DECLINED):]: value for name, value in _run_counters(run.profile).items() if name.startswith(drag.COUNTER_DECLINED)}


@pytest.mark.parametrize("pooled", [False, True], ids=["parent", "pool"])
def test_a_drag_on_the_fast_lane_answers_exactly_as_the_full_path(row, pooled, monkeypatch):
    # the preparations of the press are the parent's (a wire each: the tick answers every domain), the drag runs with or without a pool (its
    # counters are written either way); a preparation the in-process pool built has no wire, its tick declines and no frame is captured (below)
    pool = InProcessPool() if pooled else None
    frame, full = _warm(row), _warm(row)
    for number, width in enumerate(WIDTHS):
        fast = _press(frame, row, width, pool=pool)
        monkeypatch.setenv(drag.DRAG_FRAME_ENV, "0")
        reference = _press(full, row, width, pool=pool)
        monkeypatch.delenv(drag.DRAG_FRAME_ENV)
        assert _fast(fast) == (number > 0) and not _fast(reference) and not _declined(fast)
        assert _answers(fast) == _answers(reference)
        assert _counters(fast) == _counters(reference)
        assert _line(fast) == _line(reference)
        assert (fast.revision, fast.selected_by_patch, fast.refresh, fast.decal_offset) == (
            reference.revision, reference.selected_by_patch, reference.refresh, reference.decal_offset,
        )
        assert ("drag frame: fast lane" in production_timing_text(fast)) == (number > 0)
    assert full.drag_frame is None and frame.drag_frame is not None


def test_a_frame_whose_tick_declines_a_domain_is_not_captured(row):
    pool = InProcessPool()
    controller = _warm(row, pool)  # the pool's preparations carry no wire: the tick declines them by name, the workers compute them
    for width in WIDTHS[:2]:
        run = _press(controller, row, width, pool=pool)
        assert controller.drag_frame is None and not _fast(run) and not _declined(run)
        assert any(name.startswith("TICK_DOMAIN_DECLINED_") for name in _run_counters(run.profile))


def test_the_fast_lane_writes_nothing_into_the_session(row):
    controller = _warm(row)
    _press(controller, row, WIDTHS[0])
    captured = controller.drag_frame
    before = (controller.generation, controller.production_result_keys())
    run = _press(controller, row, WIDTHS[1])
    assert _fast(run) and controller.drag_frame is captured
    assert (controller.generation, controller.production_result_keys()) == before


def test_a_write_into_the_session_declines_the_frame_by_name_and_the_full_path_takes_it_anew(row):
    controller = _warm(row)
    _press(controller, row, WIDTHS[0])
    controller._moved()  # any write into the session's caches moves the generation
    run = _press(controller, row, WIDTHS[1])
    assert not _fast(run) and _declined(run) == {drag.SESSION_MOVED: 1}
    assert "drag frame declined: SESSION_MOVED" in production_timing_text(run)
    assert _fast(_press(controller, row, WIDTHS[2]))


def test_other_laws_and_a_width_the_cache_holds_decline_the_frame_by_name(row):
    controller = _warm(row)
    _press(controller, row, WIDTHS[0])
    assert _declined(_press(controller, row, WIDTHS[1], offset=0.002)) == {drag.LAWS_MOVED: 1}
    _press(controller, row, WIDTHS[2])  # captured anew at the press's offset
    # the press at ALPHA left its committed results in the session's cache: the full path takes them from there
    cached = _press(controller, row, ALPHA)
    assert _declined(cached) == {drag.RESULT_CACHED: 1} and {result.placement for result in cached.results} == {PLACEMENT_CACHED}


def test_without_the_hook_or_the_extensions_frame_there_is_no_frame(row, monkeypatch):
    controller = _warm(row)
    monkeypatch.setenv(drag.DRAG_FRAME_ENV, "0")
    for width in WIDTHS[:2]:
        run = _press(controller, row, width)
        assert controller.drag_frame is None and not _fast(run) and not _declined(run)
    monkeypatch.delenv(drag.DRAG_FRAME_ENV)
    monkeypatch.setattr(drag, "_native", lambda: None)
    for width in WIDTHS[:2]:
        run = _press(controller, row, width)
        assert controller.drag_frame is None and not _fast(run) and not _declined(run)


def test_the_frame_holds_the_prologue_while_the_prologue_memo_holds_its_entry(row):
    """DRAG_FRAME_PROLOGUE_HELD_V1: from the second fast tick on the prologue is the held one (one hit of the prologue memo, the same records);
    the memo letting its entry go is no write into the session's caches, so the frame stays, the prologue runs in full, and it is held anew
    only after a tick whose prologue hit the memo again."""

    controller = _warm(row)
    _press(controller, row, WIDTHS[0])
    _press(controller, row, WIDTHS[1])
    held = controller.drag_frame.held["prologue"]
    hits = controller.stage_inputs_memo.hits
    run = _press(controller, row, WIDTHS[2])
    assert _fast(run) and controller.drag_frame.held["prologue"] is held and controller.stage_inputs_memo.hits == hits + 1
    assert run.counter("PRODUCTION_STAGE_INPUTS_MEMO_HIT") == 1
    controller.stage_inputs_memo.clear()
    run = _press(controller, row, WIDTHS[3])
    assert _fast(run) and "prologue" not in controller.drag_frame.held and run.counter("PRODUCTION_STAGE_INPUTS_MEMO_HIT") == 0
    run = _press(controller, row, WIDTHS[0])
    assert _fast(run) and controller.drag_frame.held["prologue"] is not held


def test_the_held_export_is_the_prologues_export_at_the_ticks_width(row):
    """`at_band_alpha` is the prologue's chain over the same export (value equality) and carries the host chains' indexes."""

    from cftuv.envelope_chart_band import policy_alpha

    controller = _warm(row)
    _press(controller, row, WIDTHS[0])
    _press(controller, row, WIDTHS[1])
    held = controller.drag_frame.held["prologue"]
    held.export.patch_chains(0)
    moved = held.export.at_band_alpha(policy_alpha(WIDTHS[2]), held.export.snapshot_byte_check)
    chain = held.base_export.with_chart_band(held.export.chart_band.reach_cap, EDGES, policy_alpha(WIDTHS[2]))
    assert moved == chain.with_snapshot_byte_check(held.export.snapshot_byte_check) and moved.chart_band == chain.chart_band
    assert moved.patch_chains(0) is held.export.patch_chains(0)


def test_a_cancelled_fast_tick_is_the_full_paths_cancel(row):
    controller = _warm(row)
    _press(controller, row, WIDTHS[0])
    stop = threading.Event()
    stop.set()
    with pytest.raises(ProductionCancelled):
        _press(controller, row, WIDTHS[1], cancel=stop)
    assert _fast(_press(controller, row, WIDTHS[2]))  # the frame stays: a cancel writes nothing
