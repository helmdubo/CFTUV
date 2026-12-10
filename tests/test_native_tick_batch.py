"""TICK_BATCH_THREADS_V1 (THREAD-1a, review fixes THREAD-1a2, THREAD-1a3): the drag tick of every domain of a frame as ONE call of the extension.

What is executable here:
* the route first (TICK_DOMAIN_NATIVE_DEFAULT_V1): on the reference's route (the hook `0`, the master `PYTHON`) the frame is untouched and the
  extension never asked, its lean domains counted by the route's name; on a run that is not lean only `run.lean` is read;
* THREAD-1a3: an answer or decline of a handle the side did not adopt (two overlapping batches) never touches the side (N1); single ticks in
  place of the batch stop between domains on a cancel (N2); a plain `threading.Event` as the run's cancel is named (N3); an answer of the
  batch that does not parse fails the whole call (N4); a policy question that raises is named (N5);
* under the switch the lean frame (`_dispatch`) ticks every domain whose tick side is live in ONE `tick_batch_v1` call, with the thread count of
  `CFTUV_TICK_THREADS`; a wire is opened by the batch (L1); the answered domains never reach the pool, the others keep the existing path;
* every lean domain of the frame is counted ONCE by name, whoever computes it afterwards: the parent takes (and consumes) the frame's decision; the
  decisions end with the dispatch (L5); a kept decline is not asked again (`TICK_DOMAIN_REFERENCE_STICKY`) and releases the handle and the wire (M4);
* a batch call that fails as a whole is NOT a decline of any domain: the frame is ticked one domain at a time, by name (M1); an interrupt is not
  caught; an extension without the batch ticks one domain at a time too;
* the run's policy the tick does not port is declined before anything is opened (M4);
* a cancelled run stops the entries that have not started (`RUN:CANCELLED`, not kept, the handle untouched) and the frame raises (M2);
* a tick side changes under its lock: opened once, a decline never erased by a decline of a run (M3); a run without a profile is ticked (L2);
* the thread count reads `CFTUV_TICK_THREADS` and names a text it cannot read;
* the real extension: the batch answers the same at 1 and N threads, the same as the single tick, the same from a wire as from a handle; a cancel
  flag stops it without touching a handle; a batch that raises after ticking leaves the host consistent; the coverage seam's batch is the single seam.
Synthetic kernel fixtures only.
"""

from __future__ import annotations

import functools
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv import envelope_tick_domain as shim  # noqa: E402

FIXTURE = ("building_002_weighted_normals_v1", "decal_request.json")
NOT_PORTED = "UNSUPPORTED:NOT_PORTED:CERTIFICATE"
LAWS = ("UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1")
#: The product's near-planar lift law (`HOST_NEAR_PLANAR_LIFT_POLICY`), and the laws in the order the extension's entries take them.
LIFT = "SOURCE_FACES_CLIPPED_V1"
ENTRY_LAWS = (*LAWS, LIFT)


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

    def tick(self, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset):
        self.calls += 1
        self.lift_law = lift_law
        if self.declined:
            return None, self.declined
        data, reason = self.answer
        if data is None and not reason.startswith("RUN:"):
            self.declined = reason
        return data, reason


class _Flag:
    """A stand-in of `cftuv_native.TickCancelV1`."""

    def __init__(self) -> None:
        self.flag = False

    def set(self) -> None:
        self.flag = True

    def is_set(self) -> bool:
        return self.flag


class _Module:
    """The extension: opens a handle per wire, and ticks a frame as the real batch does (the single tick of each entry, in order; a wire is opened
    in the batch and its handle comes back while the domain is the tick's; an entry after the cancel flag answers `RUN:CANCELLED`)."""

    TICK_DOMAIN_SCHEMA = shim.TICK_DOMAIN_SCHEMA
    TICK_BATCH_SCHEMA = 2
    TickCancelV1 = _Flag

    def __init__(self, handles: dict, raises=None, fresh=False) -> None:
        self.handles = handles
        self.raises = raises
        self.calls: list = []
        self.opened: list = []
        self.on_entry = None
        #: `fresh`: every open of a wire makes a NEW handle (as the extension does), answering as `handles[wire]`; they are kept in `made`
        self.fresh = fresh
        self.made: list = []

    def _handle_of(self, wire):
        if not self.fresh:
            return self.handles[wire]
        self.made.append(_Handle(self.handles[wire].answer))
        return self.made[-1]

    def tick_domain_open_v1(self, wire):
        self.opened.append(("single", wire))
        return self._handle_of(wire)

    def tick_policy_decline_v1(self, uv_policy_id, topology_law, lift_law, decal_offset):
        if uv_policy_id != LAWS[0]:
            return f"UNSUPPORTED:{uv_policy_id}"
        return "" if lift_law == LIFT else f"UNSUPPORTED:LIFT_LAW:{lift_law}"

    def tick_batch_v1(self, entries, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset, threads, cancel):
        self.calls.append((list(entries), alpha_text, threads))
        if self.raises is not None:
            raise self.raises
        answers = []
        for index, entry in enumerate(entries):
            if self.on_entry is not None:
                self.on_entry(index)
            if cancel is not None and cancel.is_set():
                answers.append((None, None, "RUN:CANCELLED", ""))
                continue
            handle = entry
            if isinstance(entry, bytes):
                handle = self._handle_of(entry)
                self.opened.append(("batch", entry))
            handle.batched += 1
            handle.calls -= 1  # a batch tick is not a single tick
            data, reason = handle.tick(alpha_text, uv_policy_id, topology_law, lift_law, decal_offset)
            kept = handle.declined if data is None else ""
            answers.append((handle if isinstance(entry, bytes) and not kept else None, data, reason, kept))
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
        lean=True, controller=EnvelopeDebugSessionController(), alpha_text="0.25", uv_policy_id=LAWS[0],
        decal_offset="", topology_law=LAWS[1], backend="NATIVE", skeleton_backend=None, embedding_backend=None,
        density_backend=None, profile=_Profile(), revision="rev-1", request_id="request", cancel=None, tick_frame={}, served={},
        skipped=frozenset(), scan_records={}, frame_id=5,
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


LEAN_REFUSALS = "PRODUCTION_LEAN_REFUSALS_UNCACHED"
FIRST_FRAME = {
    shim.COUNTER_ANSWERED: 1,
    "TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_CERTIFICATE": 1,
    "TICK_DOMAIN_DECLINED_UNSUPPORTED_PARENT_PREPARED_NO_WIRE": 1,
    "TICK_DOMAIN_DECLINED_UNSUPPORTED_RELABEL_NEEDED": 1,
    shim.COUNTER_BATCH_CALLS: 1,
    shim.COUNTER_BATCH_DOMAINS: 2,
    shim.COUNTER_BATCH_THREADS: 3,
    shim.COUNTER_ROUTE_DECIDED: 1,  # n2: once for the frame, the parent takes the frame's route
    # LEAN_REFUSAL_UNCACHED_V1: the four results of the lean frame are refusals on the revision's preparations - stored nowhere, by name
    LEAN_REFUSALS: 4,
}


def test_on_the_references_route_the_frame_is_untouched_and_a_run_that_is_not_lean_is_read_for_lean_only(monkeypatch):
    """TICK_DOMAIN_NATIVE_DEFAULT_V1: the hook `0` and the master `PYTHON` are the reference's route - the frame is returned as is, the extension is
    never asked, its lean domains are counted by the route's name; a run that is not lean is read for `lean` only, whatever the route."""

    monkeypatch.setattr(shim, "_module", pytest.fail)
    ready = [object(), object()]
    run = SimpleNamespace(lean=False)
    for hook in (None, "1", "0"):
        if hook is None:
            monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
        else:
            monkeypatch.setenv(shim.TICK_DOMAIN_ENV, hook)
        assert shim.tick_frame(run, ready) is ready
    for backend, hook, why in (("NATIVE", "0", "ENVIRONMENT"), ("PYTHON", "1", "KERNEL_BACKEND_PYTHON")):
        monkeypatch.setenv(shim.TICK_DOMAIN_ENV, hook)
        run = SimpleNamespace(lean=True, backend=backend, cancel=None, profile=_Profile(), tick_frame={})
        items = [_item("d1", _lazy(b"w1")), _item("d2", None)]
        assert shim.tick_frame(run, items) is items
        # n2: the route is decided once for the frame and kept with its decisions (no domain decided), counted by its own counter
        assert run.profile.counters == {shim.COUNTER_ROUTE_REFERENCE + why: 1, shim.COUNTER_ROUTE_DECIDED: 1} and items[0].prepared.tick is None
        assert run.tick_frame == {shim._ROUTE_KEY: why} and shim.frame_route(run) == why and run.profile.counters[shim.COUNTER_ROUTE_DECIDED] == 1


def test_a_frame_ticks_every_live_domain_in_one_call_and_counts_each_domain_once(monkeypatch):
    from cftuv import envelope_production_export as export

    handles, ready = _domains()
    module = _Module(handles)
    run = _frame(monkeypatch, module)

    done, refused = export._dispatch(run, ready, [], None)
    assert not refused and [len(call[0]) for call in module.calls] == [2]  # ONE call: the two live sides (d1, d2)
    # L1: the wires are opened by the batch, never one by one before it
    assert module.calls[0][0] == [b"w1", b"w2"] and module.calls[0][1:] == ("0.25", 3)
    assert module.opened == [("batch", b"w1"), ("batch", b"w2")]
    assert done["d1"].outcome == "EXACT" and done["d1"].detail == "native"
    assert all(done[domain].detail == "reference" for domain in ("d2", "d3", "d4"))
    # the parent took the frame's decisions: no single tick, and each domain counted once
    assert all(handle.calls == 0 for handle in handles.values()) and handles[b"w4"].batched == 0
    assert run.profile.counters == FIRST_FRAME
    assert run.profile.timings == [shim.BATCH_WALL]
    # L5: the decisions end with the dispatch; M4: the answered side holds the handle the batch opened, a kept decline released handle and wire
    assert run.tick_frame == {}
    d1, d2, d4 = ready[0].prepared, ready[1].prepared, ready[3].prepared
    assert d1.tick.handle is handles[b"w1"] and d1.wire == b"w1"
    assert (d2.tick.declined, d2.tick.handle, d2.tick.wire, d2.wire) == (NOT_PORTED, None, None, None)
    assert (d4.tick.declined, d4.tick.handle, d4.wire) == (shim.RELABEL_NEEDED, None, None)

    # the next frame: the kept declines are not asked again, the live domain is, by its open handle
    run.profile = _Profile()
    done, _ = export._dispatch(run, ready, [], None)
    assert [len(call[0]) for call in module.calls] == [2, 1] and module.calls[1][0] == [handles[b"w1"]]
    assert done["d1"].detail == "native" and done["d2"].detail == "reference"
    assert run.profile.counters == {
        shim.COUNTER_ANSWERED: 1,
        shim.COUNTER_STICKY: 2,  # d2 (the tick's decline) and d4 (the relabel)
        "TICK_DOMAIN_DECLINED_UNSUPPORTED_PARENT_PREPARED_NO_WIRE": 1,  # a preparation that never was a handle is named at every width, as before
        shim.COUNTER_BATCH_CALLS: 1,
        shim.COUNTER_BATCH_DOMAINS: 1,
        shim.COUNTER_BATCH_THREADS: 3,
        shim.COUNTER_ROUTE_DECIDED: 1,
        LEAN_REFUSALS: 4,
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


def test_a_batch_that_fails_as_a_whole_declines_no_domain_and_the_frame_is_ticked_one_domain_at_a_time(monkeypatch):
    """M1: a pool that does not start (`ValueError` TICK_BATCH_POOL_UNAVAILABLE), any exception or panic of the call itself is the batch's, not a
    domain's: the same frame is answered by single ticks, by name, and the domains stay the tick's."""

    from cftuv import envelope_production_export as export

    class _Panic(BaseException):
        """What pyo3 raises for a Rust panic (`pyo3_runtime.PanicException` derives from `BaseException`)."""

    for raised in (ValueError("TICK_BATCH_POOL_UNAVAILABLE: no thread"), RuntimeError("boom"), _Panic("boom")):
        handles, ready = _domains()
        module = _Module(handles, raises=raised)
        run = _frame(monkeypatch, module)
        done, _ = export._dispatch(run, ready, [], None)
        assert done["d1"].detail == "native" and done["d2"].detail == "reference"
        assert ready[0].prepared.tick.declined == "" and ready[1].prepared.tick.declined == NOT_PORTED  # only the domain's own decline
        assert handles[b"w1"].calls == 1 and handles[b"w2"].calls == 1 and module.opened == [("single", b"w1"), ("single", b"w2")]
        assert run.profile.counters == {**FIRST_FRAME, shim.COUNTER_BATCH_RAISED: 1, shim.COUNTER_BATCH_SINGLE: 2}
        module.raises = None
        run.profile = _Profile()
        done, _ = export._dispatch(run, ready, [], None)
        assert module.calls[-1][0] == [handles[b"w1"]] and done["d1"].detail == "native"  # the next frame is a batch again
    handles, ready = _domains()
    run = _frame(monkeypatch, _Module(handles, raises=KeyboardInterrupt()))
    with pytest.raises(KeyboardInterrupt):
        export._dispatch(run, ready, [], None)


def test_an_extension_without_the_batch_ticks_the_frame_one_domain_at_a_time(monkeypatch):
    from cftuv import envelope_production_export as export

    handles, ready = _domains()
    module = _Module(handles)
    module.TICK_BATCH_SCHEMA = 1
    run = _frame(monkeypatch, module)
    done, _ = export._dispatch(run, ready, [], None)
    assert not module.calls and handles[b"w1"].calls == 1 and handles[b"w2"].calls == 1
    assert done["d1"].detail == "native" and done["d2"].detail == "reference"
    assert run.profile.counters[shim.COUNTER_BATCH_UNAVAILABLE] == 1 and run.profile.counters[shim.COUNTER_ANSWERED] == 1
    assert run.profile.counters[shim.COUNTER_BATCH_SINGLE] == 2


def test_a_policy_the_tick_does_not_port_opens_nothing_and_keeps_nothing(monkeypatch):
    """M4: a policy off the wire is a decline of the run, asked before any handle is opened."""

    from cftuv import envelope_production_export as export

    handles, ready = _domains()
    module = _Module(handles)
    run = _frame(monkeypatch, module)
    run.uv_policy_id = "UV_ANOTHER_LAW_V1"
    done, _ = export._dispatch(run, ready, [], None)
    assert not module.calls and not module.opened and all(handle.calls == 0 for handle in handles.values())
    assert all(done[domain].detail == "reference" for domain in ("d1", "d2", "d3", "d4"))
    assert run.profile.counters == {
        "TICK_DOMAIN_DECLINED_UNSUPPORTED_UV_ANOTHER_LAW_V1": 2,
        "TICK_DOMAIN_DECLINED_UNSUPPORTED_PARENT_PREPARED_NO_WIRE": 1,
        "TICK_DOMAIN_DECLINED_UNSUPPORTED_RELABEL_NEEDED": 1,
        shim.COUNTER_ROUTE_DECIDED: 1,
        LEAN_REFUSALS: 4,
    }
    assert ready[0].prepared.tick.declined == "" and ready[0].prepared.wire == b"w1"  # not kept: the domain is still the tick's
    run.uv_policy_id, run.profile = LAWS[0], _Profile()
    done, _ = export._dispatch(run, ready, [], None)
    assert module.calls[0][0] == [b"w1", b"w2"] and done["d1"].detail == "native"
    # the single tick asks the policy before it opens too
    side = shim.DomainTickV1(b"w1")
    assert side.tick(1, "d1", "0.25", uv_policy_id="UV_ANOTHER_LAW_V1", topology_law=LAWS[1]) == (None, "UNSUPPORTED:UV_ANOTHER_LAW_V1")
    assert side.handle is None and side.declined == "" and module.opened == [("batch", b"w1"), ("batch", b"w2")]


def test_the_run_passes_the_product_lift_law_and_another_is_declined_before_any_open(monkeypatch):
    """LIFT_LAW_IN_TICK_POLICY_V1 (M2): the shim passes the lift law the worker's reference reads (`envelope_production_task.
    HOST_NEAR_PLANAR_LIFT_POLICY`, at the call); another law is the run's decline by name before any handle opens, never kept."""

    from cftuv import envelope_production_export as export
    from cftuv import envelope_production_task as task
    from cftuv.surface_ir import HostNearPlanarLiftPolicy

    assert shim.lift_law() == LIFT == task.HOST_NEAR_PLANAR_LIFT_POLICY.value
    handles, ready = _domains()
    module = _Module(handles)
    run = _frame(monkeypatch, module)
    done, _ = export._dispatch(run, ready, [], None)
    assert done["d1"].detail == "native" and handles[b"w1"].lift_law == LIFT
    other = next(item for item in HostNearPlanarLiftPolicy if item.value != LIFT)
    monkeypatch.setattr(task, "HOST_NEAR_PLANAR_LIFT_POLICY", other)
    assert shim.lift_law() == other.value
    assert shim.policy_decline(*LAWS, "") == f"UNSUPPORTED:LIFT_LAW:{other.value}"
    side = shim.DomainTickV1(b"w3")
    assert side.tick(1, "d3", "0.25", uv_policy_id=LAWS[0], topology_law=LAWS[1]) == (None, f"UNSUPPORTED:LIFT_LAW:{other.value}")
    assert side.handle is None and side.declined == "" and ("single", b"w3") not in module.opened


def test_a_cancelled_run_stops_the_entries_not_started_touches_nothing_of_them_and_raises(monkeypatch):
    """M2: the order to stop the run (`CancelOrderV1`) sets the batch's flag; the entries after it answer `RUN:CANCELLED`, counted in the run that
    asked, not kept, their handles untouched; the frame raises `ProductionCancelled` and its decisions are gone."""

    from cftuv import envelope_production_export as export
    from cftuv.envelope_alpha_preview import CancelOrderV1
    from cftuv.envelope_production_result import ProductionCancelled

    handles, ready = _domains()
    module = _Module(handles)
    run = _frame(monkeypatch, module)
    run.cancel = CancelOrderV1()
    module.on_entry = lambda index: run.cancel.set() if index == 1 else None  # the main thread supersedes the tick between two entries
    with pytest.raises(ProductionCancelled):
        export._dispatch(run, ready, [], None)
    assert handles[b"w1"].batched == 1 and handles[b"w2"].batched == 0 and handles[b"w2"].calls == 0
    assert ready[1].prepared.tick.declined == "" and ready[1].prepared.wire == b"w2"  # the cancelled domain is still the tick's
    assert run.profile.counters["TICK_DOMAIN_DECLINED_RUN_CANCELLED"] == 1 and run.profile.counters[shim.COUNTER_ANSWERED] == 1
    assert run.tick_frame == {} and run.cancel._linked == []  # the flag is unlinked after the call
    # an order already set before the frame: nothing is asked at all
    run.profile = _Profile()
    assert shim.tick_frame(run, ready) is ready and len(module.calls) == 1 and not run.profile.counters


def test_a_tick_side_opens_once_and_a_decline_of_a_run_never_erases_its_decline(monkeypatch):
    """M3: two threads at one side open one handle; a decline the host keeps (RELABEL_NEEDED, UNREADABLE, RAISED, NO_WIRE) is never erased by an
    answer of a run (`RUN:`), a later decline, or a handle the batch opened."""

    opened = []

    def slow_open(wire):
        opened.append(wire)
        time.sleep(0.05)
        return _Handle((_answer(), ""))

    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_domain_open_v1=slow_open))
    side = shim.DomainTickV1(b"w")
    handles = []
    threads = [threading.Thread(target=lambda: handles.append(side._open())) for _ in range(6)]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    assert opened == [b"w"] and len(handles) == 6 and all(handle is side.handle for handle in handles)

    side.keep(shim.RELABEL_NEEDED)
    late = handles[0]  # the handle the side held before its decline
    assert side.settle(None, "RUN:ALPHA: 0 is not positive", "", 3, "d", late) == (None, "RUN:ALPHA: 0 is not positive")
    assert side.settle(None, NOT_PORTED, NOT_PORTED, 3, "d", late) == (None, shim.STALE_ANSWER)
    assert side.settle(_answer(), "", "", 3, "d", late) == (None, shim.STALE_ANSWER) and side.answered == 0
    side.adopt(_Handle((_answer(), "")))
    assert (side.declined, side.handle, side.wire) == (shim.RELABEL_NEEDED, None, None)


def test_a_run_without_a_profile_is_ticked(monkeypatch):
    """L2: nothing of the frame needs the profile."""

    handles, ready = _domains()
    run = _frame(monkeypatch, _Module(handles))
    run.profile = None
    left = shim.tick_frame(run, ready)
    assert [item.domain_id for item in left] == ["d2", "d3", "d4"] and run.tick_frame["d1"][1].detail == "native"


STALE = shim.counter_of(shim.STALE_ANSWER)


def test_an_answer_of_a_handle_the_side_did_not_adopt_never_touches_the_side(monkeypatch):
    """N1: two batches overlap at the same sides, each opening its own handle from the wire. The side keeps what it adopted first (the handle of
    the batch that settled first, or its decline); the other batch's answer and decline touch nothing, are not counted as answers, and are named
    `RUN:TICK_SIDE_STALE_ANSWER` in the run that asked (those domains take the existing path in that run)."""

    handles, ready = _domains()
    module = _Module(handles, fresh=True)
    first, second = _frame(monkeypatch, module), _frame(monkeypatch, module)

    def overlap(index):
        if index == 0:  # the second batch runs whole while the first is between its call and its first entry
            module.on_entry = None
            assert [item.domain_id for item in shim.tick_frame(second, ready)] == ["d2", "d3", "d4"]

    module.on_entry = overlap
    assert shim.tick_frame(first, ready) is ready  # nothing of the first batch was answered for the frame
    d1, d2 = ready[0].prepared.tick, ready[1].prepared.tick
    assert module.opened == [("batch", b"w1"), ("batch", b"w2")] * 2 and len(module.made) == 4
    assert (d1.handle, d1.answered, d1.declined) == (module.made[0], 1, "")  # the second batch's handle, its one answer
    assert (d2.handle, d2.declined) == (None, NOT_PORTED)
    assert second.profile.counters == {
        shim.COUNTER_ANSWERED: 1, "TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_CERTIFICATE": 1, "TICK_DOMAIN_DECLINED_UNSUPPORTED_PARENT_PREPARED_NO_WIRE": 1,
        shim.COUNTER_STICKY: 1, shim.COUNTER_BATCH_CALLS: 1, shim.COUNTER_BATCH_DOMAINS: 2, shim.COUNTER_BATCH_THREADS: 3, shim.COUNTER_ROUTE_DECIDED: 1,
    }
    assert first.profile.counters == {
        STALE: 2, "TICK_DOMAIN_DECLINED_UNSUPPORTED_PARENT_PREPARED_NO_WIRE": 1, "TICK_DOMAIN_DECLINED_UNSUPPORTED_RELABEL_NEEDED": 1,
        shim.COUNTER_BATCH_CALLS: 1, shim.COUNTER_BATCH_DOMAINS: 2, shim.COUNTER_BATCH_THREADS: 3, shim.COUNTER_ROUTE_DECIDED: 1,
    }
    assert first.tick_frame["d1"][1] is None and first.tick_frame["d2"][1] is None

    # the side's own rule, one call at a time: only the adopted handle's answer counts; a dropped wire's decline counts only on a side with none
    side = shim.DomainTickV1(b"w")
    mine, other = _Handle((_answer(), "")), _Handle((_answer(), ""))
    side.adopt(mine)
    assert side.settle(_answer(), "", "", 3, "d", other) == (None, shim.STALE_ANSWER)
    assert side.settle(None, NOT_PORTED, NOT_PORTED, 3, "d", other) == (None, shim.STALE_ANSWER)
    assert side.settle(None, NOT_PORTED, NOT_PORTED, 3, "d", None) == (None, shim.STALE_ANSWER)
    assert (side.handle, side.declined, side.answered) == (mine, "", 0)
    assert side.settle(_answer(), "", "", 3, "d", mine)[1] == "" and side.answered == 1
    fresh = shim.DomainTickV1(b"w")
    assert fresh.settle(None, NOT_PORTED, NOT_PORTED, 3, "d", None) == (None, NOT_PORTED) and fresh.declined == NOT_PORTED


def test_single_ticks_in_place_of_the_batch_stop_between_domains_as_the_batch_does(monkeypatch):
    """N2: the frame answered one domain at a time (no batch in the extension, or a batch call that failed whole) stops at the cancel between two
    domains: the rest answer `RUN:CANCELLED` (nothing opened, nothing kept, counted in the run that asked) and the frame raises."""

    from cftuv import envelope_production_export as export
    from cftuv.envelope_alpha_preview import CancelOrderV1
    from cftuv.envelope_production_result import ProductionCancelled

    for schema, raises in ((1, None), (2, ValueError("TICK_BATCH_POOL_UNAVAILABLE: no thread"))):
        handles, ready = _domains()
        module = _Module(handles, raises=raises)
        module.TICK_BATCH_SCHEMA = schema
        run = _frame(monkeypatch, module)
        run.cancel = CancelOrderV1()
        first = handles[b"w1"]

        def tick_then_stop(*args, _tick=first.tick, _order=run.cancel):
            _order.set()  # the main thread supersedes the frame while the first domain is ticked
            return _tick(*args)

        first.tick = tick_then_stop
        with pytest.raises(ProductionCancelled):
            export._dispatch(run, ready, [], None)
        assert first.calls == 1 and handles[b"w2"].calls == 0 and module.opened == [("single", b"w1")]
        assert ready[1].prepared.tick.declined == "" and ready[1].prepared.wire == b"w2"  # the cancelled domain is still the tick's
        counters = run.profile.counters
        assert counters[shim.COUNTER_BATCH_SINGLE] == 1 and counters["TICK_DOMAIN_DECLINED_RUN_CANCELLED"] == 1
        assert counters[shim.COUNTER_ANSWERED] == 1 and run.tick_frame == {}


def test_a_plain_event_as_the_runs_cancel_is_named_and_changes_nothing(monkeypatch):
    """N3: a plain `threading.Event` cannot set the batch's flag mid-call (only `CancelOrderV1` links it): named once per batch call, the frame
    is ticked as before; the order that links its flag is not named."""

    from cftuv import envelope_production_export as export
    from cftuv.envelope_alpha_preview import CancelOrderV1

    for cancel, named in ((threading.Event(), {shim.COUNTER_CANCEL_UNLINKED: 1}), (CancelOrderV1(), {})):
        handles, ready = _domains()
        run = _frame(monkeypatch, _Module(handles))
        run.cancel = cancel
        done, _ = export._dispatch(run, ready, [], None)
        assert done["d1"].detail == "native" and done["d2"].detail == "reference"
        assert run.profile.counters == {**FIRST_FRAME, **named}


def test_an_answer_of_the_batch_that_does_not_parse_fails_the_whole_call(monkeypatch):
    """N4: the rows of the answer are read under the same guard as the call: a row that is not `(handle|None, bytes|None, str, str)` is the call's
    failure (`TICK_BATCH_RAISED`, the frame by single ticks), never a domain's decline."""

    from cftuv import envelope_production_export as export

    for row in (("too", "short"), (None, None, 5, ""), (None, "not bytes", "", ""), 7):
        handles, ready = _domains()
        module = _Module(handles)
        module.tick_batch_v1 = lambda entries, *args, _row=row, **kwargs: [_row] * len(entries)
        run = _frame(monkeypatch, module)
        done, _ = export._dispatch(run, ready, [], None)
        assert done["d1"].detail == "native" and ready[0].prepared.tick.declined == ""
        assert ready[1].prepared.tick.declined == NOT_PORTED  # the domain's own decline, from its single tick
        assert run.profile.counters == {**FIRST_FRAME, shim.COUNTER_BATCH_RAISED: 1, shim.COUNTER_BATCH_SINGLE: 2}


def test_a_policy_question_that_raises_is_named_and_the_handle_decides(monkeypatch):
    """N5: the question asked before opening is a filter; when it raises, the handle decides after its open, as without the question, and the
    raise is named (`TICK_POLICY_DECLINE_RAISED`, once per frame)."""

    from cftuv import envelope_production_export as export

    def raising(*args):
        raise RuntimeError("boom")

    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_policy_decline_v1=raising))
    profile = _Profile()
    assert shim.policy_decline(*LAWS, "", profile) == "" and shim.policy_decline(*LAWS, "") == ""
    assert profile.counters == {shim.COUNTER_POLICY_RAISED: 1}
    handles, ready = _domains()
    module = _Module(handles)
    module.tick_policy_decline_v1 = raising
    run = _frame(monkeypatch, module)
    done, _ = export._dispatch(run, ready, [], None)
    assert done["d1"].detail == "native" and run.profile.counters == {**FIRST_FRAME, shim.COUNTER_POLICY_RAISED: 1}


def test_a_station_law_off_its_pins_declines_the_run_by_name(monkeypatch):
    """TICK_STATION_PIN_CHECKED_V1: the tick links the chain station law (`cftuv-station`); the reference computes the plans natively only under
    the approved pins and by the Python law otherwise, so a status other than `available` declines the run by name before any handle opens (a
    law the extension refuses first keeps its own name); a status that raises is named by its type; a module without the stage is not asked."""

    def module(status, refused=""):
        return SimpleNamespace(tick_policy_decline_v1=lambda *args: refused, chain_station_op=SimpleNamespace(status=status))

    monkeypatch.setattr(shim, "_module", lambda: module(lambda: "available"))
    assert shim.policy_decline(*LAWS, "") == ""
    monkeypatch.setattr(shim, "_module", lambda: module(lambda: "stale(_chain_station.py)"))
    assert shim.policy_decline(*LAWS, "") == "UNSUPPORTED:CHAIN_STATION_PIN: stale(_chain_station.py)" == f"{shim.STATION_PIN}: stale(_chain_station.py)"
    monkeypatch.setattr(shim, "_module", lambda: module(lambda: "unavailable", "UNSUPPORTED:LIFT_LAW:X"))
    assert shim.policy_decline(*LAWS, "") == "UNSUPPORTED:LIFT_LAW:X"

    def raising():
        raise OSError("no kernel")

    monkeypatch.setattr(shim, "_module", lambda: module(raising))
    assert shim.policy_decline(*LAWS, "") == "UNSUPPORTED:CHAIN_STATION_PIN: OSError"
    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_policy_decline_v1=lambda *args: ""))
    assert shim.policy_decline(*LAWS, "") == ""


def test_the_installed_station_law_is_on_its_pins():
    """With the extension: the tree under test is on the approved station pins, so no run is declined by TICK_STATION_PIN_CHECKED_V1."""

    native = pytest.importorskip("cftuv_native")
    if getattr(native, "chain_station_op", None) is None:
        pytest.skip("requires the native chain station stage")
    assert shim._station_pin(native) == ""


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
        pytest.skip(f"requires the batch tick of a frame (TICK_BATCH_SCHEMA {shim.TICK_BATCH_SCHEMA})")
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


def _plain(answers) -> list:
    return [(data, reason, kept) for _opened, data, reason, kept in answers]


def test_a_real_frame_answers_the_same_at_one_and_many_threads_from_a_wire_and_as_the_single_tick():
    native = _native()
    wires = [_wire()] * 6 + [b"not a wire"]
    frames = (("0.25", ""), ("0", ""), ("0.3", "3/4"), ("0.27", "1/200"))

    def drag(threads, entries=None):
        entries = entries or [native.tick_domain_open_v1(wire) for wire in wires]
        return [_plain(native.tick_batch_v1(entries, alpha, *ENTRY_LAWS, offset, threads)) for alpha, offset in frames]

    serial = drag(1)
    assert drag(4) == serial and drag(12) == serial
    handles = [native.tick_domain_open_v1(wire) for wire in wires]
    single = []
    for alpha, offset in frames:
        row = []
        for handle in handles:
            data, reason = handle.tick(alpha, *ENTRY_LAWS, offset)
            row.append((data, reason, handle.declined if data is None else ""))
        single.append(row)
    assert serial == single
    assert serial[0][-1][1].startswith("INPUT:PREPARED_WIRE_") and serial[0][-1][2] == serial[0][-1][1]
    # L1 + M4: the wires opened by the batch answer as opened handles; a handle comes back only while the domain is the tick's
    from_wires = native.tick_batch_v1(list(wires), "0.25", *ENTRY_LAWS, "", 4)
    assert _plain(from_wires) == serial[0] and all((opened is None) == bool(kept) for opened, _data, _reason, kept in from_wires)
    with pytest.raises(ValueError):
        native.tick_batch_v1(handles, "0.25", *ENTRY_LAWS, "", 0)
    with pytest.raises(TypeError):
        native.tick_batch_v1([object()], "0.25", *ENTRY_LAWS, "", 1)


def test_a_real_cancel_flag_stops_the_batch_and_touches_no_handle():
    native = _native()
    from cftuv.envelope_alpha_preview import CancelOrderV1

    order, flag = CancelOrderV1(), native.TickCancelV1()
    order.link(flag)
    assert not flag.is_set()
    order.set()
    assert flag.is_set()
    handles = [native.tick_domain_open_v1(_wire()) for _ in range(3)]
    answers = native.tick_batch_v1([*handles, _wire()], "0.25", *ENTRY_LAWS, "", 4, flag)
    assert answers == [(None, None, "RUN:CANCELLED", "")] * 4
    assert all(handle.stats() == (0, 0, 0) and handle.declined == "" for handle in handles)
    assert native.tick_policy_decline_v1("UV_ANOTHER_LAW_V1", LAWS[1], LIFT) == "UNSUPPORTED:UV_ANOTHER_LAW_V1"
    assert native.tick_policy_decline_v1(*LAWS, "CERTIFIED_PLANE_V1") == "UNSUPPORTED:LIFT_LAW:CERTIFIED_PLANE_V1"
    assert native.tick_policy_decline_v1("UV_ANOTHER_LAW_V1", LAWS[1], "CERTIFIED_PLANE_V1") == "UNSUPPORTED:UV_ANOTHER_LAW_V1"
    assert native.tick_policy_decline_v1(*ENTRY_LAWS) == ""
    with pytest.raises(TypeError):  # UNIFORM_UV_CUT_V1: the run has no UV context any more
        native.tick_policy_decline_v1(*ENTRY_LAWS, "", True)


def test_a_real_batch_that_raises_after_ticking_leaves_the_host_consistent(monkeypatch):
    """L3: the call ticked every domain and then failed (a conversion after the batch, say): the host answers the frame with single ticks; every
    domain gets its own decline, none the raise's."""

    native = _native()
    from cftuv import envelope_production_export as export

    class _Raising:
        TICK_DOMAIN_SCHEMA = native.TICK_DOMAIN_SCHEMA
        TICK_BATCH_SCHEMA = native.TICK_BATCH_SCHEMA
        TickCancelV1 = native.TickCancelV1
        tick_domain_open_v1 = staticmethod(native.tick_domain_open_v1)
        tick_policy_decline_v1 = staticmethod(native.tick_policy_decline_v1)

        @staticmethod
        def tick_batch_v1(*args, **kwargs):
            native.tick_batch_v1(*args, **kwargs)
            raise MemoryError("after the batch")

    # TICK_CERTIFICATE_FLAT_V1: the verification of a step hit is the order the tick declines before any work (the decline this test reads)
    monkeypatch.setenv("CFTUV_INTERVAL_VERIFY", "1")
    ready = [_item(f"d{index}", _lazy(_wire())) for index in range(1, 5)]
    run = _frame(monkeypatch, _Raising)
    done, _ = export._dispatch(run, ready, [], None)
    assert all(done[item.domain_id].detail == "reference" for item in ready)
    assert all(item.prepared.tick.declined == NOT_PORTED and item.prepared.wire is None for item in ready)
    assert run.profile.counters[shim.COUNTER_BATCH_RAISED] == 1 and run.profile.counters[shim.COUNTER_BATCH_SINGLE] == 4
    assert run.profile.counters["TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_CERTIFICATE"] == 4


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
