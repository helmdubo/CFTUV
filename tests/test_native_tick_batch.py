"""TICK_BATCH_THREADS_V1 (THREAD-1a): the drag tick of every domain of a frame as ONE call of the extension, on threads.

What is executable here:
* the switch first: without `CFTUV_TICK_DOMAIN=1` (and on a run that is not lean) the frame is untouched and nothing of the run is read;
* under the switch the lean frame (`_dispatch`) ticks every domain whose tick side is live in ONE `tick_batch_v1` call, with the thread count of
  `CFTUV_TICK_THREADS`; the answered domains never reach the pool, the others keep the existing path (pool or the parent's reference);
* every lean domain of the frame is counted ONCE by name, whoever computes it afterwards: the parent takes the frame's decision and never asks the
  tick again; a kept decline is not asked again in the next frame (`TICK_DOMAIN_REFERENCE_STICKY`), the relabel and no-wire rules are the single
  tick's;
* a batch call that raises is the named sticky decline of each of its domains (`TICK_BATCH_RAISED`); an interrupt is not caught; an extension
  without the batch ticks the frame one domain at a time (`TICK_BATCH_UNAVAILABLE`);
* the thread count reads `CFTUV_TICK_THREADS` and names a text it cannot read;
* the real extension: the batch answers the same at 1 and N threads and the same as the single tick; the coverage seam's batch is the single seam.
Synthetic kernel fixtures only.
"""

from __future__ import annotations

import functools
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv import envelope_tick_domain as shim  # noqa: E402

FIXTURE = ("building_002_weighted_normals_v1", "decal_request.json")
NOT_PORTED = "UNSUPPORTED:NOT_PORTED:MATERIALIZE"


class _Profile:
    def __init__(self) -> None:
        self.counters: dict = {}
        self.timings: list = []

    def add_counter(self, name, value) -> None:
        self.counters[name] = self.counters.get(name, 0) + value

    def set_counter(self, name, value) -> None:
        self.counters[name] = value

    def add_timing(self, name, seconds) -> None:
        self.timings.append(name)


class _Handle:
    """A stand-in of `cftuv_native.TickDomain`: answers `answer` at every tick, keeps a decline as the extension does (all but `RUN:`)."""

    def __init__(self, answer) -> None:
        self.answer = answer
        self.declined = ""
        self.calls = 0
        self.batched = 0

    def tick(self, alpha_text, uv_policy_id, topology_law, decal_offset, uv_context):
        self.calls += 1
        if self.declined:
            return None, self.declined
        data, reason = self.answer
        if data is None and not reason.startswith("RUN:"):
            self.declined = reason
        return data, reason


class _Module:
    """The extension: opens a handle per wire, and ticks a frame as the real batch does (the single tick of each handle, in order)."""

    TICK_DOMAIN_SCHEMA = 1
    TICK_BATCH_SCHEMA = 1

    def __init__(self, handles: dict, raises=None) -> None:
        self.handles = handles
        self.raises = raises
        self.calls: list = []

    def tick_domain_open_v1(self, wire):
        return self.handles[wire]

    def tick_batch_v1(self, handles, alpha_text, uv_policy_id, topology_law, decal_offset, uv_context, threads):
        self.calls.append(([handle for handle in handles], alpha_text, threads))
        if self.raises is not None:
            raise self.raises
        answers = []
        for handle in handles:
            handle.batched += 1
            handle.calls -= 1  # a batch tick is not a single tick
            data, reason = handle.tick(alpha_text, uv_policy_id, topology_law, decal_offset, uv_context)
            answers.append((data, reason, handle.declined if data is None else ""))
        return answers


def _result(outcome="COVERAGE_IS_NOT_EXACT", detail="reference"):
    from cftuv.envelope_production_result import ProductionDomainResultV1

    return ProductionDomainResultV1(patch_id=3, domain_id="d", outcome=outcome, batch=None, detail=detail)


def _answer(outcome="EXACT") -> bytes:
    from cftuv.envelope_tick_buffers import encode_tick_buffers

    return encode_tick_buffers(_result(outcome, "native"))


class _Prep:
    """A picklable preparation for the real session controller."""


def _lazy(wire):
    import pickle

    from cftuv.envelope_lazy_preparation import LazyPreparationV1

    return LazyPreparationV1(pickle.dumps(_Prep(), protocol=5), "key", None, wire)


def _item(domain_id, prepared, labeling=None):
    return SimpleNamespace(
        patch_id=int(domain_id[1:]), domain_id=domain_id, labeling=labeling, prepared=prepared, carried=None, reuse="", content_key=None,
        result_key=None,
    )


def _frame(monkeypatch, module, *, threads="3"):
    """The run of a lean frame over the REAL session controller, the extension replaced by `module`."""

    from cftuv import envelope_production_export as export
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController

    monkeypatch.setattr(shim, "_module", lambda: module)
    monkeypatch.setattr(export, "produce_domain", lambda *args, **kwargs: _result())
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    monkeypatch.setenv(shim.TICK_THREADS_ENV, threads)
    return SimpleNamespace(
        lean=True, controller=EnvelopeDebugSessionController(), alpha_text="0.25", uv_policy_id="UV_DIRECT_STRIP_V1", uv_context=None,
        decal_offset="", topology_law="SILHOUETTE_TOPOLOGY_V1", backend="NATIVE", skeleton_backend=None, embedding_backend=None,
        density_backend=None, profile=_Profile(), revision="rev-1", request_id="request", cancel=None, tick_frame={}, served={},
        skipped=frozenset(), scan_records={},
    )


def _domains():
    """Four domains: `d1` answered by the tick, `d2` declined by it (kept), `d3` a live preparation that never was a handle (no wire),
    `d4` relabelled (`RELABEL_NEEDED`)."""

    handles = {b"w1": _Handle((_answer(), "")), b"w2": _Handle((None, NOT_PORTED)), b"w4": _Handle((_answer(), ""))}
    ready = [
        _item("d1", _lazy(b"w1")),
        _item("d2", _lazy(b"w2")),
        _item("d3", _Prep()),
        _item("d4", _lazy(b"w4"), labeling=SimpleNamespace(domain_id=lambda: "d4")),
    ]
    return handles, ready


def test_without_the_switch_the_frame_is_untouched_and_nothing_is_read(monkeypatch):
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
    monkeypatch.setattr(shim, "_module", pytest.fail)
    ready = [object(), object()]
    assert shim.tick_frame(object(), ready) is ready
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    run = SimpleNamespace(lean=False, cancel=None)
    assert shim.tick_frame(run, ready) is ready


def test_a_frame_ticks_every_live_domain_in_one_call_and_counts_each_domain_once(monkeypatch):
    from cftuv import envelope_production_export as export

    handles, ready = _domains()
    module = _Module(handles)
    run = _frame(monkeypatch, module)

    done, refused = export._dispatch(run, ready, [], None)
    assert not refused and [len(call[0]) for call in module.calls] == [2]  # ONE call: the two live sides (d1, d2)
    assert module.calls[0][0] == [handles[b"w1"], handles[b"w2"]] and module.calls[0][1:] == ("0.25", 3)
    assert done["d1"].outcome == "EXACT" and done["d1"].detail == "native"
    assert all(done[domain].detail == "reference" for domain in ("d2", "d3", "d4"))
    # the parent took the frame's decisions: no single tick, and each domain counted once
    assert all(handle.calls == 0 for handle in handles.values()) and handles[b"w4"].batched == 0
    assert run.profile.counters == {
        shim.COUNTER_ANSWERED: 1,
        "TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_MATERIALIZE": 1,
        "TICK_DOMAIN_DECLINED_INPUT_PREPARED_WIRE_MISSING": 1,
        "TICK_DOMAIN_DECLINED_UNSUPPORTED_RELABEL_NEEDED": 1,
        shim.COUNTER_BATCH_CALLS: 1,
        shim.COUNTER_BATCH_DOMAINS: 2,
        shim.COUNTER_BATCH_THREADS: 3,
    }
    assert run.profile.timings == [shim.BATCH_WALL]

    # the next frame: the kept declines are not asked again, the live domain is
    run.profile = _Profile()
    done, _ = export._dispatch(run, ready, [], None)
    assert [len(call[0]) for call in module.calls] == [2, 1] and module.calls[1][0] == [handles[b"w1"]]
    assert done["d1"].detail == "native" and done["d2"].detail == "reference"
    assert run.profile.counters == {
        shim.COUNTER_ANSWERED: 1,
        shim.COUNTER_STICKY: 2,  # d2 (the tick's decline) and d4 (the relabel)
        "TICK_DOMAIN_DECLINED_INPUT_PREPARED_WIRE_MISSING": 1,  # a preparation that never was a handle is named at every width, as before
        shim.COUNTER_BATCH_CALLS: 1,
        shim.COUNTER_BATCH_DOMAINS: 1,
        shim.COUNTER_BATCH_THREADS: 3,
    }


def test_the_answered_domains_never_reach_the_pool(monkeypatch):
    from cftuv import envelope_production_export as export
    from cftuv import envelope_queue_pool as queue_pool

    handles, ready = _domains()
    run = _frame(monkeypatch, _Module(handles))
    shipped = []

    class _Stop(Exception):
        pass

    def ship(triples, blobs, of):
        shipped.extend(domain for _patch, domain, _prepared in triples)
        raise _Stop

    monkeypatch.setattr(queue_pool, "_ship_preparations", ship)
    with pytest.raises(_Stop):
        export._dispatch(run, ready, [], object())
    assert shipped == ["d2", "d3", "d4"]  # the existing path, in the order of the frame


def test_a_batch_that_raises_declines_each_of_its_domains_by_name_and_an_interrupt_is_not_caught(monkeypatch):
    from cftuv import envelope_production_export as export

    class _Panic(BaseException):
        """What pyo3 raises for a Rust panic (`pyo3_runtime.PanicException` derives from `BaseException`)."""

    for raised, name in ((RuntimeError("boom"), shim.RAISED), (_Panic("boom"), shim.PANIC)):
        handles, ready = _domains()
        module = _Module(handles, raises=raised)
        run = _frame(monkeypatch, module)
        done, _ = export._dispatch(run, ready, [], None)
        assert done["d1"].detail == "reference" and ready[0].prepared.tick.declined.startswith(name)
        assert run.profile.counters[shim.COUNTER_BATCH_RAISED] == 1
        assert run.profile.counters[shim.counter_of(ready[0].prepared.tick.declined)] == 2
        run.profile = _Profile()
        export._dispatch(run, ready, [], None)
        assert len(module.calls) == 1 and run.profile.counters[shim.COUNTER_STICKY] == 3  # kept: never asked again
    handles, ready = _domains()
    run = _frame(monkeypatch, _Module(handles, raises=KeyboardInterrupt()))
    with pytest.raises(KeyboardInterrupt):
        export._dispatch(run, ready, [], None)


def test_an_extension_without_the_batch_ticks_the_frame_one_domain_at_a_time(monkeypatch):
    from cftuv import envelope_production_export as export

    handles, ready = _domains()
    module = _Module(handles)
    module.TICK_BATCH_SCHEMA = 0
    run = _frame(monkeypatch, module)
    done, _ = export._dispatch(run, ready, [], None)
    assert not module.calls and handles[b"w1"].calls == 1 and handles[b"w2"].calls == 1
    assert done["d1"].detail == "native" and done["d2"].detail == "reference"
    assert run.profile.counters[shim.COUNTER_BATCH_UNAVAILABLE] == 1 and run.profile.counters[shim.COUNTER_ANSWERED] == 1


def test_the_thread_count_reads_the_environment_and_names_what_it_cannot_read(monkeypatch):
    profile = _Profile()
    monkeypatch.setenv(shim.TICK_THREADS_ENV, " 7 ")
    assert shim.tick_threads(profile) == 7
    for text in ("0", "abc", "-3", "257", "2.5"):
        monkeypatch.setenv(shim.TICK_THREADS_ENV, text)
        assert shim.tick_threads(profile) == shim.physical_cores()
    assert profile.counters == {shim.COUNTER_THREADS_UNREAD: 5}
    monkeypatch.delenv(shim.TICK_THREADS_ENV)
    assert shim.tick_threads(profile) == shim.physical_cores() and 1 <= shim.physical_cores() <= shim.MAX_TICK_THREADS


# ---- the real extension ------------------------------------------------------------------------------------------


def _native():
    pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "TICK_BATCH_SCHEMA", 0) != shim.TICK_BATCH_SCHEMA:
        pytest.skip("requires the batch tick of a frame (TICK_BATCH_SCHEMA 1)")
    return native


@functools.lru_cache(maxsize=1)
def _wire() -> bytes:
    from cftuv.envelope_prepared_wire import wire_of
    from cftuv.envelope_production_task import prepare_for_production_recorded
    from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1

    fixture = ROOT / "kernel/fixtures" / FIXTURE[0]
    snapshot = AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = DecalRequestCodecV1.loads((fixture / FIXTURE[1]).read_bytes())
    return wire_of(prepare_for_production_recorded(snapshot, request)[0])


def test_a_real_frame_answers_the_same_at_one_and_many_threads_and_as_the_single_tick():
    native = _native()
    wires = [_wire()] * 6 + [b"not a wire"]
    frames = (("0.25", ""), ("0", ""), ("0.3", "3/4"), ("0.27", "1/200"))

    def drag(threads):
        handles = [native.tick_domain_open_v1(wire) for wire in wires]
        return [
            native.tick_batch_v1(handles, alpha, "UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", offset, False, threads) for alpha, offset in frames
        ]

    serial = drag(1)
    assert drag(4) == serial and drag(12) == serial
    handles = [native.tick_domain_open_v1(wire) for wire in wires]
    single = []
    for alpha, offset in frames:
        row = []
        for handle in handles:
            data, reason = handle.tick(alpha, "UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", offset, False)
            row.append((data, reason, handle.declined if data is None else ""))
        single.append(row)
    assert serial == single
    assert serial[0][-1][1].startswith("INPUT:PREPARED_WIRE_") and serial[0][-1][2] == serial[0][-1][1]
    with pytest.raises(ValueError):
        native.tick_batch_v1(handles, "0.25", "UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", "", False, 0)


def test_the_coverage_batch_is_the_single_seam_at_any_number_of_threads():
    native = _native()
    widths = ("0.25", "0.3", "0.27", "0.125", "0")

    def covered(threads):
        handles = [native.tick_domain_open_v1(_wire()) for _ in range(4)]
        return native.tick_coverage_batch_v1([(handle, width) for width in widths for handle in handles], threads)

    serial = covered(1)
    assert covered(4) == serial
    handle = native.tick_domain_open_v1(_wire())
    assert serial[: len(serial) : 4] == [handle.coverage_v1(width) for width in widths]
    assert serial[0][0] is not None and serial[-1][0] is None and serial[-1][1].startswith("RUN:ALPHA")
    assert handle.stats() == (0, 1, 0)  # the seam keeps nothing on the handle but the replayed program
