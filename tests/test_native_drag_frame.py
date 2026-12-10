"""DRAG-FULL, part 1: the per-domain Python loops of a drag frame that run in Rust, each against the reference it mirrors.

What is executable here (synthetic fixtures only: the answers are the TICK_BUFFERS_V1 the reference's lean results encode to, the records and
results of the tallies are plain objects):
* TICK_SETTLE_NATIVE_V1 - `tick_settle_v1` reads a frame's kept answers as `_read_answer` reads each: the same result (its state in the same
  order, every value, the certificate bit for bit, the kept answer carried), the same named reasons (a view of another patch, an answer whose
  fields were taken, a host class that raises a `ValueError` or another exception), `(None, "")` for no answer; the batch of a frame reads
  through it and never calls `_read_answer`, and a call that raises is named (`TICK_SETTLE_RAISED`) with the reference reading the rest;
* FRAME_TALLY_NATIVE_V1 - `lean_counter_totals_v1` and `backend_groups_v1` are `lean_counter_walk` and `backend_walk`; the backend summary over
  the groups is the summary of one domain at a time.
"""

from __future__ import annotations

import dataclasses
import sys
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src", ROOT / "kernel" / "tests", ROOT / "tests"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv import envelope_frame_tally as tally  # noqa: E402
from cftuv import envelope_kernel_backend as backend  # noqa: E402
from cftuv import envelope_production_result as production_result  # noqa: E402
from cftuv import envelope_tick_domain as shim  # noqa: E402
from cftuv.envelope_production_result import PLACEMENT_CACHED, PLACEMENT_REBASED  # noqa: E402
from cftuv.envelope_tick_buffers import encode_tick_buffers  # noqa: E402
from test_native_frame_mesh import FRAME, lean_results, routed_results  # noqa: E402,F401 - m2: both routes of the tick

ALPHA = "0.2262"
LAWS = FRAME[1:]


def _native(name: str, schema: str, version: int):
    native = pytest.importorskip("cftuv_native")
    if getattr(native, schema, 0) != version or getattr(native, name, None) is None:
        pytest.skip(f"requires {name} ({schema} {version})")
    return native


def _settle_native():
    native = _native("tick_settle_v1", "TICK_SETTLE_SCHEMA", shim.TICK_SETTLE_SCHEMA)
    if getattr(native, "TICK_FRAME_SCHEMA", 0) != shim.TICK_FRAME_SCHEMA:
        pytest.skip("requires the kept tick answers (TICK_FRAME_SCHEMA 2)")
    return native


def _kinds(result_class=None) -> tuple:
    from array import array

    from cftuv_envelope.materialize.interval import AlphaIntervalV1
    from cftuv_envelope.materialize.parametric import ParametricCertificateV1

    result_class = production_result.ProductionDomainResultV1 if result_class is None else result_class
    return (result_class, AlphaIntervalV1, ParametricCertificateV1, Fraction, array, shim.TICK_ANSWER_FIELD, shim.UNREADABLE, shim.PATCH_MISMATCH)


def _answer(native, data: bytes):
    return native.TickAnswerV1(data, 7, ALPHA, *LAWS)


def _same(one, other, name: str) -> None:
    assert type(one) is type(other), name
    if hasattr(one, "tobytes") or isinstance(one, (bytes, bytearray)):
        assert bytes(one) == bytes(other), name
    elif dataclasses.is_dataclass(one) and name == "parametric":
        for field in dataclasses.fields(one):
            _same(getattr(one, field.name), getattr(other, field.name), f"parametric.{field.name}")
    else:
        assert one == other, name


def _same_read(native_read, reference_read) -> None:
    (one, why), (other, because) = native_read, reference_read
    assert why == because
    if other is None:
        assert one is None
        return
    assert list(one.__dict__) == list(other.__dict__)  # the same state in the same order
    for name, value in other.__dict__.items():
        if name == shim.TICK_ANSWER_FIELD:
            mine = one.__dict__[name]
            assert (mine.view_bytes(), mine.laws, mine.frame_id, mine.nbytes) == (value.view_bytes(), value.laws, value.frame_id, value.nbytes)
        else:
            _same(one.__dict__[name], value, name)


def test_the_settle_of_a_frame_reads_each_answer_as_the_reference(lean_results):
    native = _settle_native()
    from cftuv.envelope_production_result import _refusal

    items = [*lean_results, _refusal(9, "d9", "UNSUPPORTED", "NOT_PORTED")]
    wrong = next(item for item in items if item.is_materialized)
    # every answer, one of another patch's view, one whose fields were taken already (it does not read again)
    rows = [(encode_tick_buffers(item), int(item.patch_id), item.domain_id, False) for item in items]
    rows += [(encode_tick_buffers(wrong), int(wrong.patch_id) + 1000, wrong.domain_id, False), (encode_tick_buffers(items[0]), int(items[0].patch_id), "taken", True)]

    def answers():
        made = []
        for data, _patch_id, _domain_id, taken in rows:
            made.append(_answer(native, data))
            if taken:
                made[-1].take_fields()
        return made

    mine = native.tick_settle_v1([*answers(), None], [row[1] for row in rows] + [0], [row[2] for row in rows] + ["none"], _kinds())
    references = [shim._read_answer(answer, row[1], row[2]) for answer, row in zip(answers(), rows)]
    assert len(mine) == len(references) + 1 and mine[-1] == (None, "")
    for read, reference in zip(mine, references):
        _same_read(read, reference)
    assert references[-2][1].startswith(shim.PATCH_MISMATCH + ": a view of patch") and references[-1] == (None, shim.UNREADABLE)
    assert sum(1 for result, _why in mine if result is not None and shim.tick_entry(result) is not None) == sum(item.is_materialized for item in items)


def test_the_materialized_results_of_one_call_share_the_width_and_keep_their_own_values(lean_results):
    """RESULT_TEMPLATE_V1: the second and later materialized results of a call are written over the first one's state, and the call builds one
    `Fraction` per width: each result is still its own reference read (a value of one domain never shows in another), and the frame's
    certificates hold one width object."""

    native = _settle_native()
    items = [item for item in lean_results if item.is_materialized and getattr(item, "parametric", None) is not None]
    assert len(items) >= 2, "the fixture has several materialized domains with a certificate"
    data = [encode_tick_buffers(item) for item in items]
    mine = native.tick_settle_v1([_answer(native, one) for one in data * 2], [int(item.patch_id) for item in items * 2], [item.domain_id for item in items * 2], _kinds())
    for read, (one, item) in zip(mine, zip(data * 2, items * 2)):
        _same_read(read, shim._read_answer(_answer(native, one), int(item.patch_id), item.domain_id))
    widths = {id(result.parametric.alpha) for result, _why in mine}
    assert len(widths) == len({result.parametric.alpha for result, _why in mine}) == 1
    assert len({id(result.__dict__) for result, _why in mine}) == len(mine)  # every result owns its state


@pytest.mark.parametrize("error", [ValueError, TypeError])
def test_a_host_class_that_raises_is_named_as_the_reference_names_it(lean_results, monkeypatch, error):
    native = _settle_native()
    item = next(result for result in lean_results if result.is_materialized)
    data = encode_tick_buffers(item)

    class Raising(production_result.ProductionDomainResultV1):
        def __init__(self, *args, **kwargs):
            raise error("a host class refused " + "x" * 300)

    mine = native.tick_settle_v1([_answer(native, data)], [int(item.patch_id)], [item.domain_id], _kinds(Raising))
    monkeypatch.setattr(production_result, "ProductionDomainResultV1", Raising)
    reference = shim._read_answer(_answer(native, data), item.patch_id, item.domain_id)
    assert mine == [reference]
    assert reference[1] == (shim.UNREADABLE if error is ValueError else f"{shim.UNREADABLE}: TypeError: a host class refused {'x' * 179}")


def test_the_batch_of_a_frame_reads_its_answers_in_one_call(lean_results, monkeypatch):
    native = _settle_native()
    from test_native_tick_answers_kept import _KeptModule
    from test_native_tick_batch import _frame as batch_run
    from test_native_tick_batch import _item, _lazy

    from cftuv import envelope_production_export as export

    pending = [item for item in lean_results if item.is_materialized][:3]
    wires = {f"w{at}".encode(): encode_tick_buffers(item) for at, item in enumerate(pending)}

    class Settling(_KeptModule):
        TICK_SETTLE_SCHEMA = shim.TICK_SETTLE_SCHEMA

        def __init__(self, answers):
            super().__init__(answers)
            self.calls = 0

        def tick_settle_v1(self, *args):
            self.calls += 1
            return native.tick_settle_v1(*args)

    module = Settling(wires)
    run = batch_run(monkeypatch, module)
    run.alpha_text, run.uv_policy_id, run.topology_law, run.decal_offset = ALPHA, *FRAME[1:3], LAWS[3]
    ready = [_item(f"d{item.patch_id}", _lazy(wire)) for item, wire in zip(pending, wires)]
    monkeypatch.setattr(shim, "_read_answer", pytest.fail)  # the frame's answers are read by the one call
    done, refused = export._dispatch(run, ready, [], None)
    assert not refused and module.calls == 1
    for item, entry in zip(pending, ready):
        thin = done[entry.domain_id]
        assert shim.view_data(thin) == item.view_bytes and thin.alpha_interval == item.alpha_interval and thin.lean
    assert run.profile.counters[shim.COUNTER_KEPT] == 3 and run.profile.counters[shim.COUNTER_ANSWERED] == 3
    assert shim.COUNTER_SETTLE_RAISED not in run.profile.counters


def test_a_settle_call_that_raises_is_named_and_the_reference_reads(lean_results, monkeypatch):
    _settle_native()
    from test_native_tick_answers_kept import _KeptModule
    from test_native_tick_batch import _frame as batch_run
    from test_native_tick_batch import _item, _lazy

    from cftuv import envelope_production_export as export

    pending = [item for item in lean_results if item.is_materialized][:2]
    wires = {f"w{at}".encode(): encode_tick_buffers(item) for at, item in enumerate(pending)}

    class Raising(_KeptModule):
        TICK_SETTLE_SCHEMA = shim.TICK_SETTLE_SCHEMA

        def tick_settle_v1(self, *args):
            raise TypeError("TICK_SETTLE: refused")

    run = batch_run(monkeypatch, Raising(wires))
    run.alpha_text, run.uv_policy_id, run.topology_law, run.decal_offset = ALPHA, *FRAME[1:3], LAWS[3]
    ready = [_item(f"d{item.patch_id}", _lazy(wire)) for item, wire in zip(pending, wires)]
    done, _refused = export._dispatch(run, ready, [], None)
    assert run.profile.counters[shim.COUNTER_SETTLE_RAISED] == 1 and run.profile.counters[shim.COUNTER_ANSWERED] == 2
    assert all(shim.view_data(done[entry.domain_id]) == item.view_bytes for item, entry in zip(pending, ready))


# ---- FRAME_TALLY_NATIVE_V1 -----------------------------------------------------------------------------------------------------------------------


class _Result(SimpleNamespace):
    @property
    def is_materialized(self) -> bool:
        return self.outcome == "MATERIALIZED"


def _results() -> list:
    counters = (("LEAN_TICK_CHECKS_DEFERRED", 3), (7, 1), ("LEAN_TICK_CHECKS_SAMPLED", 2**70), ("OTHER", 5), ("LEAN_TICK_CHECKS_DEFERRED", -1))
    rows = []
    for at in range(40):
        rows.append(_Result(
            patch_id=at, lean=at % 3 != 0, outcome="MATERIALIZED" if at % 5 else "REFUSED",
            placement=(PLACEMENT_REBASED, PLACEMENT_CACHED, "WORKER", "PARENT")[at % 4], counters=counters[: at % 6],
        ))
    return rows


def test_the_lean_counter_totals_are_the_reference_walk():
    native = _native("lean_counter_totals_v1", "FRAME_TALLY_SCHEMA", tally.FRAME_TALLY_SCHEMA)
    results = _results()
    reference = tally.lean_counter_walk(results, PLACEMENT_REBASED)
    lean, materialized, totals = native.lean_counter_totals_v1(results, PLACEMENT_REBASED, list(tally.LEAN_CHECK_NAMES))
    assert (lean, materialized, tuple(totals)) == reference and reference[2][1] % 2**70 == 0 and reference[2][1] > 0
    assert tally.lean_counter_totals(tuple(results), PLACEMENT_REBASED) == reference
    with pytest.raises(TypeError):
        native.lean_counter_totals_v1([_Result(lean=True, placement="WORKER", outcome="MATERIALIZED", counters=(("A", 1, 2),))], PLACEMENT_REBASED, ["A"])


def _run_results() -> tuple[list, list]:
    """Results and their `computes` flags with every value the run's counters read: clip memo labels, parametric memo labels (none, missing,
    empty, odd), width step paths (fast, fallback reasons, verify mismatch, empty), interval statuses (and none)."""

    class _Certificate(SimpleNamespace):
        pass

    rows, computes = [], []
    memos = ("HIT", "MISS", "", "OTHER")
    paths = ("FAST_HIT", "FALLBACK:A", "FALLBACK:B", "VERIFY_MISMATCH:x", "", "FALLBACK:", "SLOW")
    for at in range(53):
        certificate = None if at % 4 == 0 else (_Certificate() if at % 4 == 1 else _Certificate(memo=("HIT", "MISS", "", "Q")[(at // 4) % 4]))
        interval = None if at % 5 == 0 else SimpleNamespace(status=("CERTIFIED", "AT_EVENT", "NOT_CERTIFIED", "OTHER")[at % 4])
        rows.append(_Result(
            patch_id=at, outcome="MATERIALIZED" if at % 6 else "REFUSED", clip_memo=memos[at % 4], parametric=certificate,
            step_path=paths[at % 7], alpha_interval=interval,
        ))
        computes.append(at % 9 != 4)
    return rows, computes


def test_the_run_counter_totals_are_the_reference_walk():
    """RUN_TALLY_NATIVE_V1: `run_counter_totals_v1` is `run_counter_walk` (the run's counters of `_record_run_counters` over its results)."""

    native = _native("run_counter_totals_v1", "FRAME_TALLY_SCHEMA", tally.FRAME_TALLY_SCHEMA)
    results, computes = _run_results()
    reference = tally.run_counter_walk(results, computes)
    clip_hits, clip_misses, labels, fast, reasons, mismatch, statuses, materialized = native.run_counter_totals_v1(results, computes, list(tally.INTERVAL_STATUSES))
    assert (clip_hits, clip_misses, labels, fast, reasons, mismatch, tuple(statuses), materialized) == reference
    assert reference[0] and reference[1] and set(reference[2]) == {"", "HIT", "MISS", "Q"} and reference[3] and set(reference[4]) == {"A", "B", ""}
    assert reference[5] and all(reference[6]) and 0 < reference[7] < len(results)
    assert tally.run_counter_totals(tuple(results), computes) == reference
    with pytest.raises(AttributeError):  # a step path that is not text has no `startswith`, as for the reference
        tally.run_counter_walk([_Result(outcome="MATERIALIZED", clip_memo="", step_path=7, alpha_interval=None)], [True])
    with pytest.raises(AttributeError):
        native.run_counter_totals_v1([_Result(outcome="MATERIALIZED", clip_memo="", step_path=7, alpha_interval=None)], [True], [])


def test_a_run_tally_that_raises_is_named_and_the_reference_walks(monkeypatch):
    results, computes = _run_results()

    def raising(*_args):
        raise TypeError("RUN_TALLY: refused")

    monkeypatch.setattr(tally, "_native", lambda name: raising if name == "run_counter_totals_v1" else None)
    monkeypatch.setattr(tally, "FALLBACKS", {})
    profile = SimpleNamespace(counters={}, add_counter=lambda name, value: profile.counters.__setitem__(name, profile.counters.get(name, 0) + value))
    assert tally.run_counter_totals(results, computes, profile) == tally.run_counter_walk(results, computes)
    assert profile.counters == {tally.TALLY_RAISED + "RUN_COUNTERS": 1} and tally.FALLBACKS["run_counters"][0] == 1


def _record(at: int) -> SimpleNamespace:
    names = ("ran", "skeleton_ran", "embedding_ran", "effective_alpha_ran", "materialize_ran", "snapshot_check_ran", "frame_ran", "angular_ran",
             "chain_station_ran", "density_ran")
    record = SimpleNamespace(**{name: ("native", "python", "")[(at + number) % 3] for number, name in enumerate(names)})
    for number, name in enumerate(names):
        outcomes = ((), (backend._NOT_REACHED,), ("NATIVE_PORT_STALE", "NATIVE_UNAVAILABLE"))[(at * 2 + number) % 3]
        setattr(record, name.replace("_ran", "_outcomes") if name != "ran" else "outcomes", outcomes)
    record.domain_topology_native_calls = at % 2
    record.domain_topology_refusals = (("TOPOLOGY_REFUSED", "detail"),) if at == 2 else ()
    record.embedding_cache_hits, record.domain_plan_native_calls = at + 1, 2 * at
    for name in ("requested", "skeleton_requested", "embedding_requested", "effective_alpha_requested", "materialize_requested",
                 "snapshot_check_requested", "frame_requested", "density_requested", "angular_requested", "chain_station_requested",
                 "domain_topology_requested"):
        setattr(record, name, backend.KERNEL_BACKEND_NATIVE)
    return record


def test_the_backend_groups_are_the_reference_walk_and_the_summary_is_per_domain(monkeypatch):
    native = _native("backend_groups_v1", "FRAME_TALLY_SCHEMA", tally.FRAME_TALLY_SCHEMA)
    records = [_record(at) for at in range(4)]
    results = _results()
    for at, item in enumerate(results):
        if at % 7:
            item.backend_record = records[at % 3]
    reference = tally.backend_walk(results, PLACEMENT_CACHED)
    groups, cached = native.backend_groups_v1(results, PLACEMENT_CACHED)
    assert cached == reference[1] and [(record, fresh, list(ids)) for record, fresh, ids in groups] == reference[0]
    assert all(record is mine[0] for (record, _fresh, _ids), mine in zip(reference[0], groups)) and len(groups) == 6
    summary = backend.backend_summary(results, backend.KERNEL_BACKEND_NATIVE)

    def one_by_one(rows, placed):  # the summary as it was: one domain at a time
        walked, hits = tally.backend_walk(rows, placed)
        singles = [(record, fresh, [patch_id]) for record, fresh, ids in walked for patch_id in ids]
        return sorted(singles, key=lambda row: [item.patch_id for item in rows].index(row[2][0])), hits

    monkeypatch.setattr(tally, "backend_groups", one_by_one)
    assert backend.backend_summary(results, backend.KERNEL_BACKEND_NATIVE) == summary
    assert summary.stage("domain_topology").outcomes and any(item.not_reached for item in summary.stages)
