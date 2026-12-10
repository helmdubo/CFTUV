"""TICK_DOMAIN_NATIVE_V1, slice B2: the shim of the native domain tick over the prepared wire.

What is executable here:
* a decline is STICKY: the first decline hands the whole domain to the reference, and the later widths of the domain do not reach Rust again, so a
  domain never comes back to the tick during a drag and the structure token of its view never flips (it is the reference's token at every width);
* a decline after an answered width is the named ONE-WAY transition (`AT_WIDTH:<reason>`); a decline of the run (`RUN:`, the width or the offset
  the tick does not read) is not kept; a panic or an exception of the extension is a named sticky decline, an interrupt is not caught;
* every tick is counted by its name (`TICK_DOMAIN_ANSWERED`, `TICK_DOMAIN_DECLINED_<reason>`, `TICK_DOMAIN_REFERENCE_STICKY`);
* a policy off the wire (`UV_ANOTHER_LAW_V1`) is declined by its name on every call and not kept; no wire and no extension are named;
* a native answer is the lean result decoded from TICK_BUFFERS_V1, answered with the backend `NATIVE`;
* TICK_DOMAIN_NATIVE_DEFAULT_V1: the parent's lean tick takes the shim by default (the master `NATIVE`), the master `PYTHON` and the hook's `0`
  are the reference's route, no extension is a named fallback, a reference off its pin declines the run by name; without unpickling the
  preparation; the domain's tick side is the
  domain's, not the handle's: the real session controller develops the handle (`.live`) and the side follows the live object, so a native domain
  never goes to the reference silently;
* the host's offset text (`p/q`) is read, and an offset outside the law is answered natively as the reference names it;
* a relabelled lean domain (`item.labeling`, CONTENT_LEAN_RELABEL_V1) is declined by name (`RELABEL_NEEDED`, sticky): the native answer carries
  the wire's host identities and is never returned unmoved;
* the names the tick reads off the wire are spelled as the kernel's enums spell them;
* the law matrix (TICK_TOPOLOGY_LAW_DECLINED_V1): every topology law of the host is the reference's bytes or a named decline of that call;
* a request chord that is not the reference's is materialized byte for byte as the reference does (TICK_CHORD_OFFSET_V1), on the station
  law the wire carries (MATERIALIZE schema 4);
* slice B3a: the tick's coverage at the width (`TickDomain.coverage_v1`) is the reference's `conveyor_coverage` (outcome, strip instance
  names, contours and areas as exact texts), and a reach-limited band chart writes no wire.
Synthetic kernel fixtures only.
"""

from __future__ import annotations

import os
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
WIDTHS = ("0.25", "0.3", "0.27", "0.25")
NOT_PORTED = "UNSUPPORTED:NOT_PORTED:CERTIFICATE"
VERIFY_SWITCH = "CFTUV_INTERVAL_VERIFY"  # TICK_CERTIFICATE_FLAT_V1: on, the tick declines NOT_PORTED before any work


class _Profile:
    def __init__(self) -> None:
        self.counters: dict = {}

    def add_counter(self, name, value) -> None:
        self.counters[name] = self.counters.get(name, 0) + value


class _Handle:
    """A stand-in of `cftuv_native.TickDomain`: answers `answers` in turn (an exception is raised), keeps a decline as the extension does
    (every decline but one of the run, `RUN:`)."""

    def __init__(self, answers) -> None:
        self.answers = list(answers)
        self.declined = ""
        self.calls = 0

    def tick(self, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset):
        self.calls += 1
        if self.declined:
            return None, self.declined
        answer = self.answers.pop(0)
        if isinstance(answer, BaseException):
            raise answer
        data, reason = answer
        if data is None and not reason.startswith("RUN:"):
            self.declined = reason
        return data, reason


class _Panic(BaseException):
    """What pyo3 raises for a Rust panic (`pyo3_runtime.PanicException` derives from `BaseException`)."""


def _holder(handle) -> shim.DomainTickV1:
    holder = shim.DomainTickV1(b"wire")
    holder.handle = handle
    return holder


def _result(outcome="COVERAGE_IS_NOT_EXACT"):
    from cftuv.envelope_production_result import ProductionDomainResultV1

    return ProductionDomainResultV1(patch_id=3, domain_id="d", outcome=outcome, batch=None, detail="reference")


def _answer(outcome="COVERAGE_IS_NOT_EXACT") -> bytes:
    from cftuv.envelope_tick_buffers import encode_tick_buffers

    return encode_tick_buffers(_result(outcome))


def _tick(holder, reference, width="0.25", uv_policy_id="UV_DIRECT_STRIP_V1", profile=None, decal_offset="", patch_id=3):
    return shim.ticked(
        holder, reference, patch_id, "d", width, uv_policy_id=uv_policy_id, topology_law="SILHOUETTE_TOPOLOGY_V1", decal_offset=decal_offset,
        profile=profile,
    )


def test_a_decline_is_sticky_and_the_reference_answers_every_later_width():
    handle = _Handle([(None, NOT_PORTED)])
    holder = _holder(handle)
    asked = []
    profile = _Profile()

    for width in WIDTHS:
        result, backend = _tick(holder, lambda width=width: asked.append(width) or _result(), width, profile=profile)
        assert (backend, result.detail) == (shim.DECLINED + NOT_PORTED, "reference")

    assert asked == list(WIDTHS)
    assert handle.calls == 1  # the later widths never reach Rust
    # every tick is counted by its name: the decline of the call once, then the kept decline
    assert profile.counters == {"TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_CERTIFICATE": 1, shim.COUNTER_STICKY: len(WIDTHS) - 1}
    assert shim.counter_of(NOT_PORTED) == "TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_CERTIFICATE"
    assert shim.counter_of("INPUT:PREPARED_WIRE_PROGRAM_REFUSED: bind_geometry: 3 faces") == "TICK_DOMAIN_DECLINED_INPUT_PREPARED_WIRE_PROGRAM_REFUSED"


def test_a_native_answer_is_the_decoded_lean_result_tagged_native():
    data = _answer()
    handle = _Handle([(data, ""), (data, "")])
    holder = _holder(handle)
    profile = _Profile()

    for width in WIDTHS[:2]:
        result, backend = _tick(holder, lambda: pytest.fail("the reference ran for a native answer"), width, profile=profile)
        assert (backend, result.outcome, result.detail) == (shim.NATIVE, "COVERAGE_IS_NOT_EXACT", "reference")

    assert profile.counters == {shim.COUNTER_ANSWERED: 2} and holder.answered == 2
    handle.answers.append((b"CFTK not the bytes", ""))
    assert _tick(holder, _result, profile=profile)[1] == shim.DECLINED + shim.UNREADABLE
    assert _tick(holder, _result, profile=profile)[1] == shim.DECLINED + shim.UNREADABLE  # an unreadable answer is kept too
    assert handle.calls == 3
    assert profile.counters == {shim.COUNTER_ANSWERED: 2, "TICK_DOMAIN_DECLINED_INTERNAL_TICK_BUFFERS_UNREADABLE": 1, shim.COUNTER_STICKY: 1}


def test_no_wire_and_no_extension_are_named(monkeypatch):
    assert _tick(shim.DomainTickV1(None), _result)[1] == shim.DECLINED + shim.NO_WIRE
    monkeypatch.setattr(shim, "_module", lambda: None)
    assert _tick(shim.DomainTickV1(b"wire"), _result)[1] == shim.DECLINED + shim.NO_EXTENSION


def test_a_decline_of_the_run_is_not_kept_and_the_domain_stays_the_ticks():
    handle = _Handle([(None, "RUN:ALPHA: 0 is not positive"), (None, "RUN:DECAL_OFFSET: two cm is not a rational number"), (_answer(), "")])
    holder = _holder(handle)
    profile = _Profile()

    assert _tick(holder, _result, "0", profile=profile)[1] == shim.DECLINED + "RUN:ALPHA: 0 is not positive"
    assert _tick(holder, _result, decal_offset="two cm", profile=profile)[1].startswith(shim.DECLINED + "RUN:DECAL_OFFSET")
    assert holder.declined == ""
    assert _tick(holder, _result, profile=profile)[1] == shim.NATIVE
    assert profile.counters == {"TICK_DOMAIN_DECLINED_RUN_ALPHA": 1, "TICK_DOMAIN_DECLINED_RUN_DECAL_OFFSET": 1, shim.COUNTER_ANSWERED: 1}


def test_a_decline_at_a_width_is_the_named_one_way_transition_to_the_reference():
    moved = "AT_WIDTH:UNSUPPORTED:RESOLVE_ALPHAS:DEFER: a contact with a non-positive side"
    handle = _Handle([(_answer(), ""), (None, moved)])
    holder = _holder(handle)
    profile = _Profile()

    backends = [_tick(holder, _result, width, profile=profile)[1] for width in WIDTHS]

    assert backends == [shim.NATIVE, *[shim.DECLINED + moved] * 3] and holder.declined == moved and holder.answered == 1
    assert handle.calls == 2
    assert profile.counters == {shim.COUNTER_ANSWERED: 1, "TICK_DOMAIN_DECLINED_AT_WIDTH_UNSUPPORTED_RESOLVE_ALPHAS_DEFER": 1, shim.COUNTER_STICKY: 2}


def test_a_panic_of_the_extension_is_a_named_sticky_decline_and_an_interrupt_is_not(monkeypatch):
    profile = _Profile()
    handle = _Handle([(_answer(), ""), _Panic("index out of bounds")])
    holder = _holder(handle)
    assert _tick(holder, _result, profile=profile)[1] == shim.NATIVE
    backend = _tick(holder, _result, profile=profile)[1]
    assert backend == shim.DECLINED + shim.PANIC + ": _Panic: index out of bounds" and holder.declined == backend[len(shim.DECLINED):]
    assert _tick(holder, _result, profile=profile)[1] == backend and handle.calls == 2
    assert profile.counters == {shim.COUNTER_ANSWERED: 1, "TICK_DOMAIN_DECLINED_INTERNAL_TICK_DOMAIN_PANIC": 1, shim.COUNTER_STICKY: 1}

    holder = _holder(_Handle([TypeError("tick() takes 5 arguments")]))
    assert _tick(holder, _result)[1].startswith(shim.DECLINED + shim.RAISED + ": TypeError")

    def opened(wire):
        raise _Panic("the wire decoder panicked")

    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_domain_open_v1=opened))
    holder = shim.DomainTickV1(b"wire")
    assert _tick(holder, _result)[1].startswith(shim.DECLINED + shim.PANIC) and holder.handle is None

    for stop in (KeyboardInterrupt(), SystemExit(3)):
        holder = _holder(_Handle([stop]))
        with pytest.raises(type(stop)):
            _tick(holder, _result)
        assert holder.declined == ""


class _Prep:
    """A picklable preparation for the real session controller (`live_preparation` unpickles the handle's blob)."""


def _lazy():
    import pickle

    from cftuv.envelope_lazy_preparation import LazyPreparationV1

    return LazyPreparationV1(pickle.dumps(_Prep(), protocol=5), "key", None, b"wire")


def _parent_run(monkeypatch, handles, controller=None):
    """The parent's run over the REAL session controller (it develops a handle and swaps it for the live object, `.live`)."""

    from cftuv import envelope_production_export as export
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController

    opened = iter(handles)
    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_domain_open_v1=lambda wire: next(opened)))
    monkeypatch.setattr(export, "produce_domain", lambda *args, **kwargs: _result())
    return SimpleNamespace(
        lean=True, controller=controller or EnvelopeDebugSessionController(), alpha_text="0.25", uv_policy_id="UV_DIRECT_STRIP_V1",
        decal_offset="", topology_law="SILHOUETTE_TOPOLOGY_V1", backend="NATIVE", skeleton_backend=None,
        embedding_backend=None, density_backend=None, profile=_Profile(), revision="rev-1", request_id="request",
    )


def test_the_parent_takes_the_shim_by_default_and_without_unpickling(monkeypatch):
    """TICK_DOMAIN_NATIVE_DEFAULT_V1: the master `NATIVE` ticks natively with no hook; the master `PYTHON` and the hook's `0` are the reference's
    path, untouched (the hook never raises the tick above the master `PYTHON`)."""

    from cftuv import envelope_production_export as export

    handle = _Handle([(None, NOT_PORTED)])
    run = _parent_run(monkeypatch, [handle])
    item = SimpleNamespace(patch_id=3, domain_id="d", labeling=None, prepared=None, carried=None, reuse="")

    for unpickled, (backend, hook) in enumerate((("NATIVE", "0"), ("PYTHON", "1"), ("PYTHON", None)), start=1):
        run.backend = backend
        if hook is None:
            monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
        else:
            monkeypatch.setenv(shim.TICK_DOMAIN_ENV, hook)
        lazy = item.prepared = _lazy()
        assert export._produced_by_parent(run, item).detail == "reference"
        assert lazy.tick is not None and lazy.tick.handle is None and handle.calls == 0 and not run.profile.counters  # the unpickle gave it a side
        assert lazy.live is not None and run.controller.lazy_unpickled[0] == unpickled

    run.backend = "NATIVE"
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)  # the product: no hook
    lazy = _lazy()
    item.prepared = lazy
    for _ in range(3):
        assert export._produced_by_parent(run, item).detail == "reference"
    # the first decline developed the handle (`.live`): the later widths are still the domain's kept decline, counted, and never reach Rust
    assert handle.calls == 1 and lazy.live is not None and lazy.tick.declined == NOT_PORTED
    item.prepared = lazy.live  # the next run finds the live object in the session tables
    assert export._produced_by_parent(run, item).detail == "reference" and handle.calls == 1
    assert run.profile.counters == {"TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_CERTIFICATE": 1, shim.COUNTER_STICKY: 3}
    run.lean = False
    export._produced_by_parent(run, item)
    assert run.profile.counters == {"TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED_CERTIFICATE": 1, shim.COUNTER_STICKY: 3}


def test_the_drag_tick_follows_the_master_switch_and_names_every_reference_route(monkeypatch):
    """TICK_DOMAIN_NATIVE_DEFAULT_V1: one law (`envelope_kernel_backend.tick_domain_order`) - the master `NATIVE` (the product's default) with an
    extension that carries the tick is the native tick; the master `PYTHON` is the reference whatever the hook says; the hook `CFTUV_TICK_DOMAIN`
    isolates (`0`, `PYTHON`, a word it does not know) or confirms (`1`, `NATIVE`); no extension with the tick is a named fallback of the run. A frame
    on the reference's route is returned as is, its lean domains counted by the route's name, no side touched."""

    from cftuv import envelope_kernel_backend as kernel_backend

    real = shim._module
    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace())  # an extension with the tick
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
    assert kernel_backend.DEFAULT_KERNEL_BACKEND == "NATIVE" and shim.TICK_DOMAIN_ENV == kernel_backend.TICK_DOMAIN_ENVIRONMENT
    assert shim.tick_route(SimpleNamespace(backend="NATIVE")) == "" and shim.tick_route(SimpleNamespace()) == ""  # no master: the product's
    for backend, hook, why in (
        ("NATIVE", "1", ""), ("NATIVE", " native ", ""), ("NATIVE", "0", "ENVIRONMENT"), ("NATIVE", "PYTHON", "ENVIRONMENT"),
        ("NATIVE", "yes", "ENVIRONMENT"), ("PYTHON", None, "KERNEL_BACKEND_PYTHON"), ("PYTHON", "1", "KERNEL_BACKEND_PYTHON"),
    ):
        if hook is None:
            monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
        else:
            monkeypatch.setenv(shim.TICK_DOMAIN_ENV, hook)
        assert shim.tick_route(SimpleNamespace(backend=backend)) == why, (backend, hook)
        assert kernel_backend.tick_domain_order(backend) == ("NATIVE" if not why else "PYTHON", why)

    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
    monkeypatch.setattr(shim, "_module", lambda: None)
    run = SimpleNamespace(backend="NATIVE", lean=True, cancel=None, profile=_Profile(), tick_frame={})
    assert shim.tick_route(run) == shim.ROUTE_NATIVE_UNAVAILABLE
    ready = [
        SimpleNamespace(domain_id="lean", prepared=_lazy(), carried=None, labeling=None),
        SimpleNamespace(domain_id="cold", prepared=None, carried=None, labeling=None),
    ]
    assert shim.tick_frame(run, ready) is ready
    assert run.profile.counters == {"TICK_ROUTE_REFERENCE_NATIVE_UNAVAILABLE": 1, shim.COUNTER_ROUTE_DECIDED: 1} and ready[0].prepared.tick is None
    assert run.tick_frame == {shim._ROUTE_KEY: shim.ROUTE_NATIVE_UNAVAILABLE}  # the frame's route, no domain decided
    # n2: the parent takes the frame's route (decided once for the frame, its own counter), however many of its domains it computes
    for item in ready:
        assert shim.parent_tick(run, SimpleNamespace(**vars(item), patch_id=0, reuse=""), lambda: "reference") == "reference"
    assert run.profile.counters[shim.COUNTER_ROUTE_DECIDED] == 1
    run.backend = "PYTHON"
    shim.tick_frame(run, ready)  # a new frame decides its route anew
    assert run.profile.counters["TICK_ROUTE_REFERENCE_KERNEL_BACKEND_PYTHON"] == 1 and run.profile.counters[shim.COUNTER_ROUTE_DECIDED] == 2

    # the installed extension, no hook: native when it carries the tick of this version, otherwise the named fallback
    monkeypatch.setattr(shim, "_module", real)
    assert shim.tick_route(SimpleNamespace(backend="NATIVE")) == ("" if shim.tick_available() else shim.ROUTE_NATIVE_UNAVAILABLE)


def test_the_panel_line_names_the_route_of_the_drag_tick():
    """TICK_DOMAIN_NATIVE_DEFAULT_V1: no silent change - the run's panel line says whether the frame ticked natively (answers, and how many went to the
    reference by a named decline) or by the reference, and why; a run without a lean frame says nothing."""

    from cftuv.envelope_production_report import _tick_timing_suffix

    def run(**counters):
        rows = [SimpleNamespace(patch_domain_id=None, name=name, value=value) for name, value in counters.items()]
        return SimpleNamespace(profile=SimpleNamespace(counters=rows))

    assert _tick_timing_suffix(run(PRODUCTION_REFRESH_LEAN_DOMAINS=4)) == ""
    native = run(TICK_DOMAIN_ANSWERED=5, TICK_DOMAIN_DECLINED_UNSUPPORTED_NOT_PORTED=1, TICK_DOMAIN_REFERENCE_STICKY=2)
    assert _tick_timing_suffix(native) == " | drag tick NATIVE 5 answered, 3 to the reference"
    assert _tick_timing_suffix(run(TICK_ROUTE_REFERENCE_KERNEL_BACKEND_PYTHON=7)) == " | drag tick reference 7 (KERNEL_BACKEND_PYTHON)"
    assert _tick_timing_suffix(run(TICK_ROUTE_REFERENCE_NATIVE_UNAVAILABLE=2)) == " | drag tick reference 2 (NATIVE_UNAVAILABLE)"
    # n1: the snap retry's ticks are its own (its domains are already counted by the run): 1051 domains are never "1052 answered"
    retried = run(TICK_DOMAIN_ANSWERED=1051, TICK_SNAP_RETRY_TICK_DOMAIN_ANSWERED=1, TICK_SNAP_RETRY_TICK_DOMAIN_DECLINED_INPUT_X=2, TICK_ROUTE_DECIDED=3)
    assert _tick_timing_suffix(retried) == " | drag tick NATIVE 1051 answered, 0 to the reference | snap retry ticks: 1 answered, 2 to the reference"


def test_a_view_of_another_patch_declines_the_domain_by_name(monkeypatch):
    """TICK_PATCH_CHECKED_V1 (m1): the patch id of the answer's view (VIEW_BYTES_V1 header, `int64` after magic, version and flags; the tick
    derives it from the wire's `owner_patch_id`) is the domain's; another is a sticky decline by name (`INPUT:TICK_PATCH_MISMATCH`), the reference
    answers. A refusal carries no view and is not checked."""

    import struct

    from cftuv.envelope_tick_buffers import encode_tick_buffers

    view = struct.pack("<4sHHq", b"CFTV", 1, 0, 9) + bytes(84)
    result = _result("MATERIALIZED")
    result.__dict__["view_bytes"] = view
    assert shim.patch_mismatch(result, 9) == ""
    assert shim.patch_mismatch(result, 3) == f"{shim.PATCH_MISMATCH}: a view of patch 9 answered for patch 3"
    assert shim.patch_mismatch(_result(), 3) == ""
    short = _result("MATERIALIZED")
    short.__dict__["view_bytes"] = b"CFTV"
    assert shim.patch_mismatch(short, 3).startswith(f"{shim.PATCH_MISMATCH}: the view header does not read")
    handle = _Handle([(encode_tick_buffers(result), "")] * 2)
    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_domain_open_v1=lambda wire: handle))
    holder, profile = shim.DomainTickV1(b"wire"), _Profile()
    for _ in range(2):
        assert _tick(holder, lambda: "reference", profile=profile)[0] == "reference"
    assert holder.declined == f"{shim.PATCH_MISMATCH}: a view of patch 9 answered for patch 3" and handle.calls == 1 and holder.answered == 0
    assert profile.counters == {"TICK_DOMAIN_DECLINED_INPUT_TICK_PATCH_MISMATCH": 1, shim.COUNTER_STICKY: 1}


def test_the_snap_retry_counts_its_ticks_under_its_own_prefix():
    """n1: the run of the snap retry (the export under `PLANE_PRESERVING_V1`) counts its ticks under `TICK_SNAP_RETRY_`; the run itself does not."""

    from cftuv.envelope_topology_export import GRID_SCALE_LAW_PLANE_PRESERVING

    assert shim.counter_prefix(SimpleNamespace(grid_scale_law=None)) == ""
    assert shim.counter_prefix(SimpleNamespace()) == ""
    assert shim.counter_prefix(SimpleNamespace(grid_scale_law=GRID_SCALE_LAW_PLANE_PRESERVING)) == shim.COUNTER_SNAP_RETRY
    run = SimpleNamespace(grid_scale_law=GRID_SCALE_LAW_PLANE_PRESERVING, profile=_Profile(), tick_frame={})
    side = shim.DomainTickV1(b"wire")
    side.keep(shim.RELABEL_NEEDED)
    shim._decided(run, SimpleNamespace(domain_id="d", prepared=object()), side, None, side.declined, True)
    assert run.profile.counters == {shim.COUNTER_SNAP_RETRY + shim.COUNTER_STICKY: 1}


def test_a_tick_reference_off_its_pin_declines_the_run_by_name(monkeypatch):
    """TICK_DOMAIN_PINNED_V1: the pin of the reference the tick mirrors (`cftuv_native.tick_pin`) is asked with the run's laws, before any handle
    opens: a moved reference (or a pin that cannot be read) is a decline of the run by name, never the tick's former law."""

    pinned = SimpleNamespace(status=lambda package: "tick_domain: stale(materialize/domain.py); materialize_hot.shaped_tail: stale(materialize/domain.py:_shaped)")
    module = SimpleNamespace(tick_policy_decline_v1=lambda *args: "", tick_pin=pinned)
    monkeypatch.setattr(shim, "_module", lambda: module)
    laws = ("UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", "")
    declined = shim.policy_decline(*laws)
    assert declined == f"{shim.TICK_PORT_STALE}: tick_domain: stale(materialize/domain.py); materialize_hot.shaped_tail: stale(materialize/domain.py:_shaped)"
    assert shim.counter_of(declined) == "TICK_DOMAIN_DECLINED_UNSUPPORTED_TICK_PORT_STALE"
    # n3: an extension that cannot ask the run's law ahead still has its pins asked
    module_without_question = SimpleNamespace(tick_pin=pinned)
    monkeypatch.setattr(shim, "_module", lambda: module_without_question)
    assert shim.policy_decline(*laws) == declined
    monkeypatch.setattr(shim, "_module", lambda: module)
    module.tick_pin = SimpleNamespace(status=lambda package: "available")
    assert shim.policy_decline(*laws) == ""

    def unreadable(package):
        raise RuntimeError(package)

    module.tick_pin = SimpleNamespace(status=unreadable)
    assert shim.policy_decline(*laws) == f"{shim.TICK_PORT_STALE}: RuntimeError"
    del module.tick_pin  # a stand-in of the extension without the pin is not asked
    assert shim.policy_decline(*laws) == ""


def test_a_domain_the_tick_answers_stays_native_after_the_session_develops_its_preparation(monkeypatch):
    """The review of B2 + B3a: the developed handle (`.live`) silently sent a native domain to the reference. The tick side follows the live object."""

    from cftuv import envelope_production_export as export

    handle = _Handle([(_answer("EXACT"), "")] * 3)
    run = _parent_run(monkeypatch, [handle])
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    lazy = _lazy()
    item = SimpleNamespace(patch_id=3, domain_id="d", labeling=None, prepared=lazy, carried=None, reuse="")

    assert export._produced_by_parent(run, item).outcome == "EXACT" and lazy.live is None
    live = run.controller.live_preparation(lazy)  # anything of the session may develop the handle (a coverage view, the facts)
    assert lazy.live is live and run.controller.preparation_blobs.tick_of(live) is lazy.tick
    assert export._produced_by_parent(run, item).outcome == "EXACT"
    item.prepared = live
    assert export._produced_by_parent(run, item).outcome == "EXACT"
    assert handle.calls == 3 and run.profile.counters == {shim.COUNTER_ANSWERED: 3}

    # a preparation that was never a handle and was given no wire by the parent: named by its own name (not a lost wire), and its later widths
    # are named the same
    item.prepared = _Prep()
    assert export._produced_by_parent(run, item).detail == "reference"
    assert run.profile.counters["TICK_DOMAIN_DECLINED_UNSUPPORTED_PARENT_PREPARED_NO_WIRE"] == 1
    assert "TICK_DOMAIN_DECLINED_INPUT_PREPARED_WIRE_MISSING" not in run.profile.counters


def test_a_preparation_the_parent_computed_that_cannot_have_a_wire_declines_by_its_own_name(monkeypatch):
    """PARENT_PREPARED_WIRE_V1: the parent gives the preparation it computed the wire the worker's writer writes; a writer that refuses names
    why (the same `PREPARED_WIRE_*` outcome, counted `PRODUCTION_PARENT_*`), and the domain declines `UNSUPPORTED:PARENT_PREPARED_NO_WIRE: <that
    name>`, sticky, never `INPUT:PREPARED_WIRE_MISSING`. Runs without the extension."""

    from cftuv import envelope_prepared_wire as writer
    from cftuv import envelope_production_export as export

    run = _parent_run(monkeypatch, [])
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    for module, name in ((None, "PREPARED_WIRE_NATIVE_UNAVAILABLE"), (SimpleNamespace(), "PREPARED_WIRE_NOT_NATIVE")):
        monkeypatch.setattr(writer, "_module", lambda module=module: module)
        # the route stays native (TICK_DOMAIN_NATIVE_DEFAULT_V1: without a tick extension the reference ticks the run by name, no side is touched):
        # the writer's own module decides the wire
        monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace())
        prepared = _Prep()
        shim.attach_parent_wire(run, prepared)
        side = run.controller.preparation_blobs.tick_of(prepared)
        assert side is not None and side.wire is None and side.lacking == f"{shim.PARENT_NO_WIRE}: {name}" and side.declined == ""
        item = SimpleNamespace(patch_id=3, domain_id="d", labeling=None, prepared=prepared, carried=None, reuse="")
        for _ in range(2):
            assert export._produced_by_parent(run, item).detail == "reference"
        assert side.declined == side.lacking
        assert run.profile.counters[f"PRODUCTION_PARENT_{name}"] == 1
    assert run.profile.counters[shim.COUNTER_STICKY] == 2 and run.profile.counters["TICK_DOMAIN_DECLINED_UNSUPPORTED_PARENT_PREPARED_NO_WIRE"] == 2
    assert not any(key.startswith("TICK_DOMAIN_DECLINED_INPUT_") for key in run.profile.counters)


def test_a_preparation_the_parent_computed_ticks_natively(monkeypatch):
    """PARENT_PREPARED_WIRE_V1: a domain prepared in the parent (no pool, a small batch, a failed task) is given a wire at preparation and ticks
    in Rust, the reference's bytes; before, it declined `INPUT:PREPARED_WIRE_MISSING` for the life of the preparation. The registry keeps the
    side with the preparation, and the pickle of a registry record made for the side alone is taken at the first send."""

    _native()
    from cftuv import envelope_production_export as export
    from cftuv import envelope_queue_pool
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController
    from cftuv.envelope_production_task import produce_domain

    prepared = _prepared()
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    controller = EnvelopeDebugSessionController()
    run = SimpleNamespace(
        lean=True, controller=controller, alpha_text="0.3", uv_policy_id="UV_DIRECT_STRIP_V1", decal_offset="", topology_law="SILHOUETTE_TOPOLOGY_V1",
        backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None, profile=_Profile(), revision="rev-1", request_id="request",
    )
    shim.attach_parent_wire(run, prepared)
    side = controller.preparation_blobs.tick_of(prepared)
    assert side is not None and side.wire is not None and side.declined == ""
    assert run.profile.counters == {"PRODUCTION_PARENT_PREPARED_WIRE_WRITTEN": 1}
    # m1: the domain's patch is its owner's (`host-patch:<revision>:<n>`, the id the tick reads off the wire); another is a named decline
    patch = int(str(prepared.compilation.owner_patch_id.value).rsplit(":", 1)[1])
    item = SimpleNamespace(patch_id=patch, domain_id=domain_id, labeling=None, prepared=prepared, carried=None, reuse="")
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)  # TICK_DOMAIN_NATIVE_DEFAULT_V1: the product's default, no hook
    for width in ("0.3", "0.27", "0.3"):
        run.alpha_text = width
        result = export._produced_by_parent(run, item)
        alone = produce_domain(patch, domain_id, prepared, width, lean=True, backend="NATIVE")
        assert (result.outcome, _token(result)) == (alone.outcome, _token(alone)), width
        # m1: the whole view bytes (VIEW_BYTES_V1: the patch id of the header included), not the structure token alone
        assert shim.view_data(result) is not None and shim.view_data(result) == shim.view_data(alone), width
    assert run.profile.counters == {"PRODUCTION_PARENT_PREPARED_WIRE_WRITTEN": 1, shim.COUNTER_ANSWERED: 3}, run.profile.counters
    assert side.declined == "" and side.answered == 3
    if patch != 0:  # the same domain asked as another patch: its view names the wire's patch, the side declines by name and stays declined
        wrong = SimpleNamespace(**{**vars(item), "patch_id": 0})
        assert export._produced_by_parent(run, wrong).patch_id == 0
        assert side.declined == f"{shim.PATCH_MISMATCH}: a view of patch {patch} answered for patch 0"
        assert run.profile.counters["TICK_DOMAIN_DECLINED_INPUT_TICK_PATCH_MISMATCH"] == 1
    # the record made for the side alone has no pickle yet: the first send takes it (and keeps the side)
    blobs = controller.preparation_blobs
    assert isinstance(blobs, envelope_queue_pool.PreparationBlobsV1) and blobs.blob_of(prepared) and blobs.tick_of(prepared) is side


def test_a_relabelled_lean_domain_never_reaches_the_native_answer_unmoved(monkeypatch):
    from cftuv import envelope_production_export as export
    from cftuv.envelope_lazy_preparation import LazyPreparationV1
    from cftuv.envelope_tick_buffers import encode_tick_buffers

    data = encode_tick_buffers(_result("EXACT"))
    handle = _Handle([(data, "")] * 4)
    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_domain_open_v1=lambda wire: handle))
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    profile = _Profile()
    controller = SimpleNamespace(live_preparation=lambda lazy: "live")
    run = SimpleNamespace(
        lean=True, controller=controller, alpha_text="0.25", uv_policy_id="UV_DIRECT_STRIP_V1", decal_offset="",
        topology_law="SILHOUETTE_TOPOLOGY_V1", backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None,
        profile=profile, revision="rev-2", request_id="request",  # the reference of a relabelled domain carries its `RelabelV1`
    )
    monkeypatch.setattr(export, "produce_domain", lambda *args, **kwargs: _result())
    labeling = SimpleNamespace(domain_id=lambda: "moved")

    # cold: the labelled domain never opens the native tick
    cold = LazyPreparationV1(b"blob", "key", None, b"wire")
    item = SimpleNamespace(patch_id=3, domain_id="d", labeling=labeling, prepared=cold, carried=None, reuse="")
    for _ in range(2):
        assert export._produced_by_parent(run, item).detail == "reference"
    assert handle.calls == 0 and cold.tick.declined == shim.RELABEL_NEEDED and cold.tick.handle is None

    # warm: a tick that answered for the wire's identities stops answering once the domain is relabelled, and stays with the reference
    warm = LazyPreparationV1(b"blob", "key", None, b"wire")
    item = SimpleNamespace(patch_id=3, domain_id="d", labeling=None, prepared=warm, carried=None, reuse="")
    assert export._produced_by_parent(run, item).outcome == "EXACT" and handle.calls == 1
    item.labeling = labeling
    assert export._produced_by_parent(run, item).detail == "reference"
    item.labeling = None
    assert export._produced_by_parent(run, item).detail == "reference"
    assert handle.calls == 1 and warm.tick.declined == shim.RELABEL_NEEDED
    assert profile.counters == {shim.COUNTER_ANSWERED: 1, "TICK_DOMAIN_DECLINED_UNSUPPORTED_RELABEL_NEEDED": 2, shim.COUNTER_STICKY: 2}


# ---- the real extension ------------------------------------------------------------------------------------------


def _native():
    pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "TICK_DOMAIN_SCHEMA", 0) != shim.TICK_DOMAIN_SCHEMA:
        pytest.skip(f"requires the native domain tick (TICK_DOMAIN_SCHEMA {shim.TICK_DOMAIN_SCHEMA})")
    return native


def _prepared():
    from cftuv.envelope_production_task import prepare_for_production_recorded
    from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1

    fixture = ROOT / "kernel/fixtures" / FIXTURE[0]
    snapshot = AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = DecalRequestCodecV1.loads((fixture / FIXTURE[1]).read_bytes())
    return prepare_for_production_recorded(snapshot, request)[0]


def _token(result):
    from cftuv.envelope_view_bytes import decode_view

    data = result.__dict__.get("view_bytes")
    return None if data is None else decode_view(bytes(data)).token


def test_the_names_the_tick_reads_are_the_kernel_enums():
    native = _native()
    from cftuv.envelope_request_policy import ENVELOPE_UV_POLICY_DIRECT_STRIP
    from cftuv_envelope.contracts.metric import AffineChartOrientationV1
    from cftuv_envelope.exact_sqrt_sum import ExactWorkBudgetModeV1
    from cftuv_envelope.wavefront.faces import FaceOutcome

    from cftuv.surface_ir import HOST_NEAR_PLANAR_LIFT_POLICY
    from cftuv_envelope.materialize.admit import PlanarityKind

    known = native.tick_domain_known_values()
    assert known["FACE_OUTCOMES"] == [item.value for item in FaceOutcome]
    assert known["CHART_ORIENTATIONS"] == [item.value for item in AffineChartOrientationV1]
    assert known["BUDGET_MODES"] == [item.name for item in ExactWorkBudgetModeV1]
    assert known["UV_POLICY"] == ENVELOPE_UV_POLICY_DIRECT_STRIP
    admission = native.tick_admit_known_values()
    assert admission["PLANARITY_KINDS"] == [item.value for item in PlanarityKind]
    assert admission["LIFT_LAW"] == HOST_NEAR_PLANAR_LIFT_POLICY.value  # the law the tick judges a near-planar frame under is the product's


def test_a_real_wire_opens_and_the_declined_domain_keeps_the_reference_token_at_every_width(monkeypatch):
    native = _native()
    # TICK_CERTIFICATE_FLAT_V1: the verification of a step hit is the order the tick declines before any work (the decline this test keeps)
    monkeypatch.setenv(VERIFY_SWITCH, "1")
    from cftuv.envelope_prepared_wire import wire_of
    from cftuv.envelope_production_task import produce_domain

    prepared = _prepared()
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    holder = shim.DomainTickV1(wire_of(prepared))

    def reference(width):
        return produce_domain(0, domain_id, prepared, width, lean=True, backend="NATIVE")

    # a policy off the wire is named and not kept: the domain is still the tick's afterwards, and nothing was opened for it (THREAD-1a2, M4)
    _, backend = _tick(holder, lambda: reference(WIDTHS[0]), WIDTHS[0], uv_policy_id="UV_ANOTHER_LAW_V1")
    assert backend == shim.DECLINED + "UNSUPPORTED:UV_ANOTHER_LAW_V1"
    assert holder.declined == "" and holder.handle is None and holder.wire is not None
    tokens = []
    for width in WIDTHS:
        result, backend = _tick(holder, lambda width=width: reference(width), width)
        assert backend == shim.DECLINED + NOT_PORTED
        alone = reference(width)
        assert (result.outcome, _token(result)) == (alone.outcome, _token(alone))
        tokens.append(_token(result))
    assert holder.declined == NOT_PORTED and holder.handle is None and holder.wire is None  # M4: the kept decline released the handle and the wire
    probe = native.tick_domain_open_v1(wire_of(prepared))
    assert probe.tick(WIDTHS[0], "UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", shim.lift_law(), "") == (None, NOT_PORTED)
    assert probe.stats() == (1, 1, 0)  # one tick reached Rust, the program replayed once, no native answer yet
    assert tokens[0] == tokens[-1] and tokens[0] is not None
    assert isinstance(native.tick_domain_open_v1(b"not a wire").declined, str)
    assert native.tick_domain_open_v1(b"not a wire").declined.startswith("INPUT:PREPARED_WIRE_")
    assert probe.coverage_v1(WIDTHS[0]) == (None, NOT_PORTED)  # the test seam answers the kept decline too


def test_a_real_wire_reads_the_hosts_offset_and_a_decline_of_the_run_is_not_kept():
    _native()
    from cftuv.envelope_prepared_wire import wire_of
    from cftuv.envelope_production_task import produce_domain

    prepared = _prepared()
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    patch = int(prepared.compilation.owner_patch_id.value.rsplit(":", 1)[1])  # the view's patch number is the wire owner's (TICK_PATCH_CHECKED_V1)
    holder = shim.DomainTickV1(wire_of(prepared))

    def reference(width, offset):
        return produce_domain(patch, domain_id, prepared, width, lean=True, backend="NATIVE", decal_offset=offset)

    # a width or an offset the tick does not read: that call only
    assert _tick(holder, _result, "0")[1].startswith(shim.DECLINED + "RUN:ALPHA")
    assert _tick(holder, _result, decal_offset="two cm")[1].startswith(shim.DECLINED + "RUN:DECAL_OFFSET")
    assert holder.declined == "" and holder.handle.stats() == (2, 0, 0)
    # an offset outside the law is the domain's own outcome, answered by the tick as the reference names it
    result, backend = _tick(holder, pytest.fail, "0.25", decal_offset="3/4")
    alone = reference("0.25", "3/4")
    assert backend == shim.NATIVE and (result.outcome, result.detail) == (alone.outcome, alone.detail) == (
        "DECAL_OFFSET_OUT_OF_RANGE", "decal_offset 3/4 m outside (0, 1/2] m")
    # the host's `p/q` offset is read: lawful, the domain is materialized at its chord (TICK_CHORD_OFFSET_V1), as the reference names it
    result, backend = _tick(holder, pytest.fail, "0.3", decal_offset="1/200", patch_id=patch)
    alone = reference("0.3", "1/200")
    assert backend == shim.NATIVE and (result.outcome, _token(result)) == (alone.outcome, _token(alone))
    assert shim.view_data(result) == shim.view_data(alone)
    assert holder.declined == ""


def test_a_request_chord_is_materialized_byte_for_byte_as_the_reference_materializes_it():
    """TICK_CHORD_OFFSET_V1: at an offset whose chord is not the reference's the tick reads the chain station plans under that chord (the
    snapshot facts and the station law on the wire) and answers the reference's tick bytes (TICK_BYTES_NORMALIZED_V1), its chord counters
    among them; one handle and one preparation take the same sequence of widths and offsets, so the certificates share their history."""

    native = _native()
    from cftuv.envelope_prepared_wire import wire_of
    from cftuv.envelope_production_task import produce_domain
    from cftuv.envelope_tick_buffers import encode_tick_buffers

    from tools import native_tick_gate as gate

    prepared = _prepared()
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    patch_id = int(prepared.compilation.owner_patch_id.value.rsplit(":", 1)[1])  # the view's patch number is the wire owner's
    handle = native.tick_domain_open_v1(wire_of(prepared))
    chord_counters = {}
    for width, offset in (("0.25", "1/200"), ("0.3", "1/200"), ("0.25", ""), ("0.27", "1/2"), ("0.25", "1/80"), ("0.3", "1/50"), ("0.25", "1/200")):
        data, reason = handle.tick(width, "UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", shim.lift_law(), offset)
        alone = produce_domain(patch_id, domain_id, prepared, width, lean=True, backend="NATIVE", decal_offset=offset)
        assert data is not None, (width, offset, reason)
        assert gate.tick_bytes_difference(encode_tick_buffers(alone), bytes(data)) == "", (width, offset)
        chord_counters[offset] = {name: value for name, value in alone.counters if name in ("MATERIALIZE_CHORD_BUDGET_NM", "MATERIALIZE_STATION_PLANS_AT_REQUEST_BUDGET")}
    assert chord_counters[""] == chord_counters["1/50"] == {}
    assert chord_counters["1/200"]["MATERIALIZE_CHORD_BUDGET_NM"] == 1_250_000 and chord_counters["1/2"]["MATERIALIZE_CHORD_BUDGET_NM"] == 125_000_000
    assert all("MATERIALIZE_STATION_PLANS_AT_REQUEST_BUDGET" in chord_counters[offset] for offset in ("1/200", "1/2", "1/80"))
    assert handle.declined == ""


def test_every_topology_law_of_the_host_is_the_references_bytes_or_a_named_decline():
    """TICK_TOPOLOGY_LAW_DECLINED_V1, the law matrix: on a PLANAR_EXACT fixture the tick answers a law of the host
    (`HostDecalTopologyPolicy`) byte for byte as the reference answers it (TICK_BYTES_NORMALIZED_V1), or declines it by name for that call
    only (`UNSUPPORTED:TOPOLOGY_LAW:<law>`); it never answers one law with another's mesh. Today it ports the silhouette law only."""

    native = _native()
    from cftuv.envelope_prepared_wire import wire_of
    from cftuv.envelope_production_task import produce_domain
    from cftuv.envelope_tick_buffers import encode_tick_buffers
    from cftuv.surface_ir import HostDecalTopologyPolicy

    from tools import native_tick_gate as gate

    prepared = _prepared()
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    # the view's patch number is the wire owner's (`host-patch:<revision>:<n>`, TICK_PLANAR_ANSWER_V1), as the gate passes the task's patch id
    patch_id = int(prepared.compilation.owner_patch_id.value.rsplit(":", 1)[1])
    handle = native.tick_domain_open_v1(wire_of(prepared))
    answered = {}
    for law in HostDecalTopologyPolicy:
        assert native.tick_policy_decline_v1("UV_DIRECT_STRIP_V1", law.value, shim.lift_law(), "") == (
            "" if law is HostDecalTopologyPolicy.SILHOUETTE_TOPOLOGY_V1 else f"UNSUPPORTED:TOPOLOGY_LAW:{law.value}"
        )
        data, reason = handle.tick(WIDTHS[0], "UV_DIRECT_STRIP_V1", law.value, shim.lift_law(), "")
        if data is None:
            assert reason == f"UNSUPPORTED:TOPOLOGY_LAW:{law.value}", reason
            assert handle.declined == ""  # a law of the run: that call only, the domain stays the tick's
            continue
        alone = produce_domain(patch_id, domain_id, prepared, WIDTHS[0], lean=True, backend="NATIVE", topology_law=law.value)
        assert alone.decal_topology_law == law.value
        assert gate.tick_bytes_difference(encode_tick_buffers(alone), bytes(data)) == "", law
        answered[law] = True
    assert set(answered) == {HostDecalTopologyPolicy.SILHOUETTE_TOPOLOGY_V1}, "the tick answers the silhouette law and names every other"


# ---- slice B3a: the coverage at the width ------------------------------------------------------------------------


def _sum_text(value) -> str:
    """`cftuv_tick::coverage::sum_text` of a `SqrtSumV1`."""

    return " ".join(f"{radicand}:{coef.numerator}/{coef.denominator}" for radicand, coef in value.terms)


def coverage_rows(coverage) -> tuple:
    """The reference's `ConveyorCoverageV1` as `(outcome, regions)`, a region `(id, outcome, area, polygon area, faces)` in the texts of
    `TickDomain.coverage_v1` (the details are free)."""

    regions = []
    for region in coverage.regions:
        faces = [
            (list(face.owner), face.envelope_spec_id, face.envelope_instance_id, _sum_text(face.doubled_area),
             [(_sum_text(x), _sum_text(y)) for x, y in contour.points])
            for face, contour in zip(region.faces, region.contours, strict=True)
        ]
        regions.append((region.region_id, region.outcome.value, _sum_text(region.doubled_area), str(region.polygon_doubled_area), faces))
    return coverage.outcome.value, regions


def native_rows(rows) -> tuple:
    outcome, _detail, regions = rows
    return outcome, [(region_id, region_outcome, area, polygon, [(list(face[0]), *face[1:4], list(face[4])) for face in faces])
                     for region_id, region_outcome, _region_detail, area, polygon, faces in regions]


def reference_coverage(prepared, alpha_text: str):
    from cftuv.envelope_kernel_backend import entered_backend
    from cftuv_envelope.backend import reset_exact_memory
    from cftuv_envelope.domain_preparation import evaluating
    from cftuv_envelope.wavefront.conveyor import conveyor_coverage

    with entered_backend("NATIVE", None, None, density_backend=None), evaluating(prepared):
        reset_exact_memory()
        return conveyor_coverage(prepared, alpha_text)


def test_the_coverage_at_the_width_is_the_references_on_a_real_wire():
    _native()
    from cftuv.envelope_prepared_wire import wire_of

    prepared = _prepared()
    handle = shim._module().tick_domain_open_v1(wire_of(prepared))
    for width in ("0.25", "0.01", "0.3", "0.07", "2.5"):
        rows, reason = handle.coverage_v1(width)
        assert reason == "", reason
        assert native_rows(rows) == coverage_rows(reference_coverage(prepared, width)), width
    assert handle.stats()[1] == 1  # the program replayed once for every width
    assert handle.declined == ""  # the seam keeps nothing on the handle


# ---- slice B3w: the MATERIALIZE section (admission facts, the station table and its price) -----------------------------


def _record(cls, **values):
    """A frozen certificate record with only the fields the judges read (the rest of the record never reaches them)."""

    item = object.__new__(cls)
    for name, value in values.items():
        object.__setattr__(item, name, value)
    return item


def _frames():
    """Frames whose admission covers every branch past the offset: each kind of certificate, each judge's refusal and the texts' numbers
    (a period that does not terminate, a value past 2^53, the threshold's tie of `<` and `>=`)."""

    from cftuv_envelope.contracts.metric import (
        DevelopableStretchCertificateV1,
        DevelopableStretchLawV1,
        DevelopableUnfoldCertificateV1,
        ExactRationalV1,
        ExactSourcePlaneCertificateV1,
        NearPlanarProjectionCertificateV1,
        NearPlanarWidthDistortionCertificateV1,
        NearPlanarWidthDistortionLawV1,
        RationalAffinePlanarMetricV2,
    )
    from cftuv_envelope.ids import SourceFaceId, SurfaceTriangleId

    def q(numerator, denominator=1):
        return ExactRationalV1(numerator, denominator)

    def stretch(**changes):
        values = dict(
            law=next(iter(DevelopableStretchLawV1)), stretch_budget=q(1, 10), triangles_measured=12, triangles_outside_budget=0,
            first_outside_triangle_id=None, worst_triangle_id=SurfaceTriangleId("tri:a"), worst_band_squared_upper=q(6, 5),
            chart_degenerate_triangle_count=0, chart_flipped_triangle_count=0, first_flipped_triangle_id=None,
        )
        values.update(changes)
        return _record(DevelopableStretchCertificateV1, **values)

    def width(**changes):
        values = dict(
            law=next(iter(NearPlanarWidthDistortionLawV1)), width_budget=q(1, 20), min_cos_squared=q(99, 100),
            worst_triangle_id=SurfaceTriangleId("tri:b"), worst_face_id=SourceFaceId("face:7"), triangles_measured=4, degenerate_triangle_count=0,
            first_degenerate_triangle_id=None, folded_triangle_count=0, first_folded_triangle_id=None, first_folded_face_id=None,
        )
        values.update(changes)
        return _record(NearPlanarWidthDistortionCertificateV1, **values)

    def unfolded(record, overlaps=0):
        return _record(DevelopableUnfoldCertificateV1, stretch=record, chart_boundary_overlap_count=overlaps)

    def near(record):
        return _record(NearPlanarProjectionCertificateV1, width_distortion=record)

    certificates = [
        _record(ExactSourcePlaneCertificateV1),
        object(),
        unfolded(stretch()),
        unfolded(stretch(), overlaps=2),
        unfolded(stretch(triangles_outside_budget=3, first_outside_triangle_id=SurfaceTriangleId("tri:c"), chart_flipped_triangle_count=1,
                         stretch_budget=q(1, 3), worst_band_squared_upper=q(10**30 + 1, 3 * 10**29))),
        unfolded(stretch(chart_flipped_triangle_count=2, first_flipped_triangle_id=SurfaceTriangleId("tri:f"), chart_degenerate_triangle_count=1,
                         worst_triangle_id=None)),
        near(None),
        near(width()),
        near(width(min_cos_squared=q(9, 10))),
        near(width(min_cos_squared=q(400, 441), width_budget=q(1, 20))),  # exactly the threshold: admitted, the text would say `>=`
        near(width(degenerate_triangle_count=1, first_degenerate_triangle_id=SurfaceTriangleId("tri:d"), folded_triangle_count=1,
                   first_folded_triangle_id=SurfaceTriangleId("tri:e"), first_folded_face_id=SourceFaceId("face:9"))),
        near(width(folded_triangle_count=1, first_folded_triangle_id=SurfaceTriangleId("tri:e"), first_folded_face_id=SourceFaceId("face:9"),
                   triangles_measured=0, worst_triangle_id=None, worst_face_id=None, min_cos_squared=q(1, 7))),
    ]
    frames = [_record(RationalAffinePlanarMetricV2, planarity_certificate=item) for item in certificates]
    frames.append(SimpleNamespace(planarity_certificate=certificates[0]))  # not the planar metric: named by the frame's type
    return frames


def test_the_admission_on_the_wire_is_judged_as_admit_domain_judges_it(monkeypatch):
    """`admit_domain` past the offset under the product's lift law, against the tick's judges over `admission_row`: the same outcome, the
    same detail byte for byte, the same planarity kind and effective lift law (the corpora carry no admission refusal, so the frames here are
    synthetic records)."""

    native = _native()
    from fractions import Fraction

    from cftuv.envelope_prepared_wire import admission_row
    from cftuv.surface_ir import HOST_NEAR_PLANAR_LIFT_POLICY
    from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1
    from cftuv_envelope.materialize import admit as admit_module
    from cftuv_envelope.materialize.uv_law import SUPPORTED_UV_POLICIES

    monkeypatch.setattr(admit_module, "request_mismatch", lambda prepared, coverage, request: "")
    exact = SimpleNamespace(value="EXACT")
    request = SimpleNamespace(decal_offset=None, uv_policy_id=next(iter(SUPPORTED_UV_POLICIES)))
    law = NearPlanarLiftLawV1(HOST_NEAR_PLANAR_LIFT_POLICY.value)
    seen = set()
    for frame in _frames():
        prepared = SimpleNamespace(outcome=exact, context=SimpleNamespace(frame=frame))
        reference = admit_module.admit_domain(prepared, SimpleNamespace(outcome=exact), request, law)
        outcome, detail, planarity, lift_law = native.tick_admit_v1(type(frame).__name__, admission_row(prepared), Fraction, SqrtSumV1)
        if reference.outcome is None:
            assert (outcome, detail, planarity, lift_law) == ("", "", reference.planarity.value, reference.lift_law.value)
        else:
            assert (outcome, detail, planarity, lift_law) == (reference.outcome.value, reference.detail, "", "")
        seen.add(outcome or planarity)
    assert seen == {
        "PLANAR_EXACT", "NEAR_PLANAR", "DEVELOPABLE_UNFOLDED", "DOMAIN_IS_NOT_PLANAR_ADMITTED", "DEVELOPABLE_CHART_SELF_OVERLAP",
        "DEVELOPABLE_STRETCH_BUDGET_EXCEEDED", "DEVELOPABLE_CHART_TRIANGLE_FLIPPED", "SURFACE_LIFT_UNAVAILABLE",
        "NEAR_PLANAR_WIDTH_DISTORTION_BUDGET_EXCEEDED", "NEAR_PLANAR_OWNER_TRIANGLE_DEGENERATE", "NEAR_PLANAR_SOURCE_TRIANGLE_FOLDED",
    }


def test_a_width_record_the_text_cannot_name_writes_no_wire():
    from cftuv.envelope_prepared_wire import WireRefused, admission_row

    frame = _frames()[7]
    object.__setattr__(frame.planarity_certificate.width_distortion, "worst_face_id", None)
    with pytest.raises(WireRefused) as refused:
        admission_row(SimpleNamespace(context=SimpleNamespace(frame=frame)))
    assert refused.value.name == "PREPARED_WIRE_ADMISSION_UNSUPPORTED"


def test_a_wire_without_the_materialize_section_is_declined_by_its_schema():
    """An older writer (no MATERIALIZE section) is a named, kept decline at open, not a guess."""

    native = _native()
    from fractions import Fraction

    from cftuv.envelope_prepared_wire import _supports, prepared_rows
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    prepared = _prepared()
    rows = prepared_rows(prepared)[:7] + (None,)
    older = native.prepared_wire_encode_v1(prepared.native_owner, _supports(prepared), Fraction, SqrtSumV1, rows)
    assert native.tick_domain_open_v1(older).declined.startswith("INPUT:PREPARED_WIRE_SCHEMA: ")


def test_a_materialize_section_without_its_station_table_is_not_written():
    """MATERIALIZE schema 2 (M4): every section carries the station table; facts without it are the encoder's named refusal, so the worker
    writes no wire (`PREPARED_WIRE_*`) and an admitted domain never meets a wire without its table."""

    native = _native()
    from fractions import Fraction

    from cftuv.envelope_prepared_wire import _supports, admission_row, chord_row, grid_row, prepared_rows, station_law_row
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    prepared = _prepared()
    rows = prepared_rows(prepared)[:7] + ((admission_row(prepared), None, grid_row(prepared), chord_row(prepared), station_law_row(prepared), None, ()),)
    with pytest.raises(ValueError, match="PREPARED_WIRE_ENCODE_REFUSED: stations: the MATERIALIZE facts carry no station table"):
        native.prepared_wire_encode_v1(prepared.native_owner, _supports(prepared), Fraction, SqrtSumV1, rows)


def test_the_source_grid_and_the_chord_binding_travel_on_the_wire():
    """MATERIALIZE schema 3: the window step with the snap notes (`grid_row`) and what the chord stations read of the straight-chain binding
    (`chord_row`) come back from the wire as written; a binding the plan could not order the same way twice is the encoder's named refusal."""

    native = _native()
    from fractions import Fraction

    from cftuv.envelope_prepared_wire import _supports, materialize_row, prepared_rows
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    prepared = _prepared()
    rows = prepared_rows(prepared)
    assert rows[7] == materialize_row(prepared)

    def round_trip(grid, chords):
        written = rows[:7] + (rows[7][:2] + (grid, chords, *rows[7][4:]),)
        wire = native.prepared_wire_encode_v1(prepared.native_owner, _supports(prepared), Fraction, SqrtSumV1, written)
        return native.prepared_wire_decode_v1(wire).rows(Fraction, SqrtSumV1)[7][2:4]

    assert round_trip(*rows[7][2:4]) == rows[7][2:4]
    chain = ("chain:a", 8, (0, -2), (1, 0), ((0, "v0", Fraction(5, 2), 3, (3, -8)), (1, "v1", Fraction(6), 6, (6, -8))))
    grid, chords = (Fraction(1, 1024), ("CFTUV_SNAP_SCALE: note",)), (2, (chain, ("chain:b", 4, (1, 1), (0, 1), ())))
    assert round_trip(grid, chords) == (grid, chords) and round_trip((None, ()), None) == ((None, ()), None)
    for bad, named in (
        ((grid, (2, (chords[1][1], chain))), "the chain chain:a is not after chain:b"),
        ((grid, (63, (chain,))), "the refinement power 63 is beyond 62"),
        (((Fraction(0), ()), None), "the window step is not positive"),
    ):
        with pytest.raises(ValueError, match=f"PREPARED_WIRE_SECTION_MALFORMED.*{named}"):
            round_trip(*bad)


def test_the_station_law_travels_on_the_wire_as_the_law_reads_the_snapshot():
    """MATERIALIZE schema 4 (TICK_CHORD_OFFSET_V1): what `chain_station_plans` reads of the snapshot beyond the snapshot section (`station_law_row`:
    the payload mode, the bend limit, a kind per physical chain in the snapshot row's order, the relation vertices as a set, the seam neighbour
    faces by id) comes back from the wire as written; a law the reader cannot hold to its structure is a named refusal."""

    native = _native()
    from fractions import Fraction

    from cftuv.envelope_prepared_wire import _supports, prepared_rows, station_law_row
    from cftuv_envelope._chain_station import BEND_LIMIT
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    prepared = _prepared()
    snapshot = prepared.context.snapshot
    rows = prepared_rows(prepared)
    law = rows[7][4]
    full, bend, kinds, corners, neighbours = law
    assert law == station_law_row(prepared) and bend == BEND_LIMIT and isinstance(full, bool)
    assert kinds == tuple(item.kind.name for item in sorted(snapshot.physical_chains, key=lambda item: item.physical_chain_id.value))
    relations = (snapshot.corner_relations, snapshot.junction_relations)
    assert corners == tuple(sorted({item.source_vertex_id.value for found in relations for item in found}))
    assert len(neighbours) == len(snapshot.seam_neighbour_faces)

    def round_trip(value):
        written = rows[:7] + (rows[7][:4] + (value, *rows[7][5:]),)
        wire = native.prepared_wire_encode_v1(prepared.native_owner, _supports(prepared), Fraction, SqrtSumV1, written)
        return native.prepared_wire_decode_v1(wire).rows(Fraction, SqrtSumV1)[7][4]

    assert round_trip(law) == law
    other = (False, Fraction(1, 7), ("PHYSICAL_SEAM", "SEAM_SELF"), ("v0", "v1"), (("f:1", "p:1", ("v0", "v1"), ((0.0, -0.0, 1.5), None)),))
    assert round_trip(other) == other
    for bad, named in (
        ((full, Fraction(0), kinds, corners, neighbours), "the bend limit is not positive"),
        ((full, bend, kinds, ("v1", "v0"), neighbours), "the corner vertices are not a sorted set"),
        ((full, bend, kinds, corners, (("f:2", "p", (), ()), ("f:1", "p", (), ()))), "the neighbour faces are not by face id"),
    ):
        with pytest.raises(ValueError, match=f"PREPARED_WIRE_SECTION_MALFORMED.*{named}"):
            round_trip(bad)


def _synthetic_lift():
    """A developable `SurfaceLiftV1` of two kept triangles (one degenerate dropped by `from_triangles`) with a tolerated opposition."""

    from fractions import Fraction

    from cftuv_envelope.materialize.lift_surface import SurfaceLiftV1
    from cftuv_envelope.materialize.offset_normal import OppositionV1

    normals = ((0.0, 0.0, 1.0), (-0.0, 0.1, 0.99498743710662), (1e-300, -0.5, 0.8660254037844386))
    items = (
        ("tri:1", ((64, 0), (64, 64), (0, 0)), ((1, 0, Fraction(1, 1000)), (1, 1, 0), (0, 0, 0)), (), ""),
        ("tri:0", ((0, 0), (64, 0), (0, Fraction(-129, 2))), ((0, 0, 0), (1, 0, Fraction(1, 1000)), (0, 1, Fraction(-3, 7))), normals, "face:0"),
        ("tri:2", ((0, 0), (1, 1), (2, 2)), ((0, 0, 0), (1, 0, 0), (0, 1, 0)), (), "face:2"),
    )
    # tolerated at the reference offset: a reach of 2^-9 under a floor of 0.5, its depth bound as `opposition_bound` computes it
    opposition = (OppositionV1("tri:0", "v7", -(2.0**-9), 0.02 * 2.0**-9 / 0.5),)
    return SurfaceLiftV1.from_triangles(items, 64, 2, Fraction(1, 3), 1, opposition)


def test_the_surface_row_is_the_lift_or_names_why_not(monkeypatch):
    """SURFACE_LIFT_ON_WIRE_V1 (MATERIALIZE schema 8), the writer alone (no extension): a frame lifted onto its source triangles writes
    `surface_lift_of` field by field with the opposition judge's facts (OPPOSITION_FACTS_ON_WIRE_V1), at the largest offset not above the
    reference where every bounded opposition is tolerated; the lift's own refusal is `("REFUSED", outcome, detail)` and any other failure, or a
    reference that disagrees with the facts, `("UNAVAILABLE", name)` without facts - the wire is written either way; a frame on its exact plane
    writes `None`."""

    pytest.importorskip("cftuv_envelope")
    from fractions import Fraction
    from types import SimpleNamespace

    from cftuv import envelope_prepared_wire as writer
    from cftuv_envelope.contracts import metric
    from cftuv_envelope.materialize import lift_surface
    from cftuv_envelope.materialize.admit import MaterializationOutcome
    from cftuv_envelope.materialize.frames import MaterializationRefusal

    prepared = SimpleNamespace(
        context=SimpleNamespace(frame=SimpleNamespace(planarity_certificate=None), snapshot="snapshot"), compilation=SimpleNamespace(owner_patch_id="owner"),
    )
    assert writer.surface_row(prepared, 64) == (None, ())  # not a planar metric
    monkeypatch.setattr(metric, "RationalAffinePlanarMetricV2", SimpleNamespace)
    assert writer.surface_row(prepared, 64) == (None, ())  # a metric whose certificate is the exact plane
    monkeypatch.setattr(metric, "is_unfolded_certificate", lambda certificate: True)
    asked = []

    def built(frame, snapshot, owner, scale, *offset):
        asked.append((frame, snapshot, owner, scale, offset))
        return _synthetic_lift()

    # the synthetic lift tolerates `tri:0` at the reference offset: its facts
    facts = (("tri:0", "v7", -(2.0**-9), 0.5),)
    monkeypatch.setattr(writer, "opposition_facts", lambda frame, snapshot, owner: (facts, None))
    monkeypatch.setattr(lift_surface, "surface_lift_of", built)
    notes = ("DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES", "numbers ", (), (0, "SURFACE_OFFSET_OPPOSITION_TOLERATED", "domain"))
    monkeypatch.setattr(writer, "surface_notes_row", lambda certificate, near, lift: notes)
    row, opposed = writer.surface_row(prepared, 64)
    assert asked == [(prepared.context.frame, "snapshot", "owner", 64, ())]  # the reference offset: no offset argument
    normals = ((0.0, 0.0, 1.0), (-0.0, 0.1, 0.99498743710662), (1e-300, -0.5, 0.8660254037844386))
    assert row == (
        "LIFT", 64,
        (
            ("tri:0", ((0, 0), (64, 0), (0, Fraction(-129, 2))), ((0, 0, 0), (1, 0, Fraction(1, 1000)), (0, 1, Fraction(-3, 7))), normals, "face:0"),
            ("tri:1", ((64, 0), (64, 64), (0, 0)), ((1, 0, Fraction(1, 1000)), (1, 1, 0), (0, 0, 0)), None, ""),
        ),
        1, 2, Fraction(1, 3), 1, notes,
    )
    assert opposed == facts
    assert all(type(value) is Fraction for triangle in row[2] for point in (*triangle[1], *triangle[2]) for value in point)
    # facts the reference does not tolerate as they say (another depth) are named, without facts
    monkeypatch.setattr(writer, "opposition_facts", lambda frame, snapshot, owner: ((facts[0][:3] + (0.75,),), None))
    assert writer.surface_row(prepared, 64) == (("UNAVAILABLE", "OPPOSITION_FACTS_DIFFER: 1 oppositions tolerated, the judge tolerates 1"), ())
    # a reach the reference offset does not tolerate: the lift is written at the offset that tolerates it exactly
    deep = (("tri:0", "v7", -0.25, 0.5),)
    monkeypatch.setattr(writer, "opposition_facts", lambda frame, snapshot, owner: (deep, None))
    assert writer.judged_offset(deep) == Fraction(1, 5000)
    asked.clear()
    assert writer.surface_row(prepared, 64)[0][0] == "UNAVAILABLE"  # the synthetic lift's opposition was not judged at 1/5000
    assert asked == [(prepared.context.frame, "snapshot", "owner", 64, (Fraction(1, 5000),))]

    def refusing(*_args):
        raise MaterializationRefusal(MaterializationOutcome.SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE, "the offset normal of vertex v opposes")

    # a refusal of the normals is the row's only where the facts give it (before the judge, or an unbounded triangle)
    monkeypatch.setattr(lift_surface, "surface_lift_of", refusing)
    monkeypatch.setattr(writer, "opposition_facts", lambda frame, snapshot, owner: ((), "the offset normal of vertex v opposes"))
    assert writer.surface_row(prepared, 64) == (("REFUSED", "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE", "the offset normal of vertex v opposes"), ())
    monkeypatch.setattr(writer, "opposition_facts", lambda frame, snapshot, owner: ((), None))
    assert writer.surface_row(prepared, 64)[0][1].startswith("OPPOSITION_FACTS_DIFFER: the reference refuses SURFACE_OFFSET_NORMAL_OPPOSES")
    unbounded = (("t", "v", -0.5, None),)
    monkeypatch.setattr(writer, "opposition_facts", lambda frame, snapshot, owner: (unbounded, None))
    monkeypatch.setattr(lift_surface, "surface_lift_of", lambda *_args: (_ for _ in ()).throw(MaterializationRefusal(
        MaterializationOutcome.SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE, "the offset normal of vertex v opposes the normal of its triangle t")))
    assert writer.surface_row(prepared, 64) == (
        ("REFUSED", "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE", "the offset normal of vertex v opposes the normal of its triangle t"), unbounded,
    )

    def failing(*_args):
        raise ValueError("a surface lift needs the width-distortion certificate")

    monkeypatch.setattr(lift_surface, "surface_lift_of", failing)
    assert writer.surface_row(prepared, 64) == (("UNAVAILABLE", "ValueError: a surface lift needs the width-distortion certificate"), ())
    # the plan memo's entry at the reference offset is read, not computed again; another scale's entry is not the lift of this one
    monkeypatch.setattr(writer, "opposition_facts", lambda frame, snapshot, owner: (facts, None))
    fetched = []
    prepared.materialize_memo = SimpleNamespace(fetch=lambda key: fetched.append(key) or (_synthetic_lift() if key == ("surface_lift", 64) else None))
    assert writer.surface_row(prepared, 64) == (row, facts) and fetched == [("surface_lift", 64)]
    assert writer.surface_row(prepared, 32)[0][0] == "UNAVAILABLE"


def test_the_surface_notes_are_the_references_diagnostics_without_the_lift_note(monkeypatch):
    """SURFACE_NOTES_ON_WIRE_V1, the writer alone (no extension): the notes are what `domain._diagnostics` writes from the frame's certificate
    under the product's lift law, by the reference's own functions - the planarity line with an empty lift note (the reader appends its own),
    then on a developable domain the offset gap; the tolerated opposition's line is its place only (OPPOSITION_FACTS_ON_WIRE_V1)."""

    pytest.importorskip("cftuv_envelope")
    import dataclasses

    from cftuv import envelope_prepared_wire as writer
    from cftuv_envelope.materialize import domain

    asked = []
    monkeypatch.setattr(domain, "_near_planar_numbers", lambda certificate, onto, note: asked.append((certificate, onto, note)) or "near ")
    monkeypatch.setattr(domain, "_developable_numbers", lambda certificate, note: asked.append((certificate, note)) or "unfolded ")
    lift = _synthetic_lift()
    assert writer.surface_notes_row("certificate", True, lift) == ("NEAR_PLANAR_LIFT_ONTO_SOURCE_TRIANGLES", "near ", (), None)
    outcome, head, after, opposition = writer.surface_notes_row("certificate", False, lift)
    assert (outcome, head) == ("DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES", "unfolded ")
    assert asked == [("certificate", True, ""), ("certificate", "")]
    bound = lift.bind(None)
    assert after == (("DEVELOPABLE_OFFSET_MIN_GAP_COSINE", "domain", bound.gap_note()),)
    assert opposition == (1, "SURFACE_OFFSET_OPPOSITION_TOLERATED", "domain")
    assert writer.surface_notes_row("certificate", False, dataclasses.replace(lift, opposition=()))[2:] == (after, None)


def _fan(seed: int):
    """A synthetic fan of source triangles about one vertex with random heights: the owner's triangles of one patch, their positions."""

    import random
    from collections import namedtuple
    from fractions import Fraction
    from types import SimpleNamespace

    ident = namedtuple("Id", "value")
    rng = random.Random(seed)
    count = rng.randint(3, 7)
    ring = [(Fraction(rng.randint(-1000, 1000), 1000), Fraction(rng.randint(-1000, 1000), 1000), Fraction(rng.randint(-600, 600), 1000))
            for _ in range(count)]
    points = [(Fraction(0), Fraction(0), Fraction(rng.randint(-50, 50), 1000)), *ring]
    vertices = [ident(f"v:{index}") for index in range(len(points))]
    triangles = [
        SimpleNamespace(triangle_id=ident(f"t:{index:02d}"), source_face_id=ident("f:0"), vertex_ids=(vertices[0], vertices[1 + index], vertices[1 + (index + 1) % count]))
        for index in range(count)
    ]
    rng.shuffle(triangles)
    position = dict(zip(vertices, points))
    recorded = tuple(
        SimpleNamespace(source_vertex_id=vertex, position=SimpleNamespace(x=point[0], y=point[1], z=point[2])) for vertex, point in position.items()
    )
    frame = SimpleNamespace(planarity_certificate=SimpleNamespace(snapped_source_positions=recorded))
    snapshot = SimpleNamespace(surface_ir=SimpleNamespace(source_faces=(SimpleNamespace(face_id=ident("f:0"), patch_id="p"),), surface_triangles=tuple(triangles)))
    return frame, snapshot, sorted(triangles, key=lambda item: item.triangle_id.value), position


def test_the_opposition_facts_decide_the_judge_at_every_offset_as_the_reference(monkeypatch):
    """OPPOSITION_FACTS_ON_WIRE_V1, the writer alone (no extension): on synthetic fans the facts (`opposition_facts`) decide what the
    reference's `source_vertex_normals` answers at any offset - the tolerated oppositions bit for bit, or the refusal's detail - by the law the
    tick runs over them (`offset_normal.opposition_bound` without the normals); the fans reach every kind (tolerated, beyond the tolerance,
    unbounded, none)."""

    pytest.importorskip("cftuv_envelope")
    from fractions import Fraction

    from cftuv import envelope_prepared_wire as writer
    from cftuv_envelope.contracts import metric
    from cftuv_envelope.materialize.frames import MaterializationRefusal
    from cftuv_envelope.materialize.offset_normal import OFFSET_OPPOSITION_DEPTH_TOLERANCE as TOLERANCE
    from cftuv_envelope.materialize.offset_normal import OFFSET_REFERENCE_METRES, source_vertex_normals

    monkeypatch.setattr(metric, "is_unfolded_certificate", lambda certificate: True)

    def judged(facts, before, offset):
        if before is not None:
            return before
        tolerated = []
        for triangle, vertex, worst, floor in facts:
            if floor is None:
                return f"the offset normal of vertex {vertex} opposes the normal of its triangle {triangle}"
            reach = max(0.0, -worst)
            depth = float(offset) * reach / floor
            if not offset * Fraction(reach) <= TOLERANCE * Fraction(floor):
                name = "reference" if offset == OFFSET_REFERENCE_METRES else "request's"
                return (
                    f"the offset normal of vertex {vertex} opposes the normal of its triangle {triangle} (depth bound {depth:.6g} m at the {name} "
                    f"offset {float(offset):g} m against the tolerance {float(TOLERANCE):g} m)"
                )
            tolerated.append((triangle, vertex, worst.hex(), depth.hex(), offset))
        return tuple(tolerated)

    kinds = set()
    for seed in range(200):
        frame, snapshot, owned, position = _fan(seed)
        facts, before = writer.opposition_facts(frame, snapshot, "p")
        for offset in (OFFSET_REFERENCE_METRES, Fraction(1, 80), Fraction(1, 200), Fraction(1, 5000), writer.judged_offset(facts)):
            tolerated = []
            try:
                source_vertex_normals(owned, position, tolerated, offset)
                found = tuple((item.triangle, item.vertex, item.cosine.hex(), item.depth.hex(), item.offset) for item in tolerated)
            except MaterializationRefusal as refusal:
                found = refusal.detail
            assert judged(facts, before, offset) == found, (seed, offset)
            kinds.add("refused" if isinstance(found, str) and "depth bound" in found else "unbounded" if isinstance(found, str) else
                      "tolerated" if found else "none")
    assert kinds == {"refused", "unbounded", "tolerated", "none"}, kinds


def test_the_rust_opposition_judge_is_the_references_on_the_synthetic_fans_at_every_offset(monkeypatch):
    """OPPOSITION_FACTS_ON_WIRE_V1, the judge the tick runs (through the extension): on the 200 synthetic fans of the test above, at the same five
    offsets, the facts of the writer judged in Rust are what the reference's `source_vertex_normals` answers at `min(offset, reference)` - the
    tolerated oppositions and the note bit for bit, or the refusal's detail text for text, the unbounded branch (no floor) and the refusal with its
    depth bound included. The judge's own wording of the reference offset and of the request's is held at both."""

    native = _native()
    judge = getattr(native, "tick_opposition_judge_v1", None)
    if judge is None:
        pytest.skip("the wheel predates the opposition judge's test seam")
    from fractions import Fraction

    from cftuv import envelope_prepared_wire as writer
    from cftuv_envelope.contracts import metric
    from cftuv_envelope.materialize.frames import MaterializationRefusal
    from cftuv_envelope.materialize.offset_normal import OFFSET_REFERENCE_METRES, opposition_note, source_vertex_normals

    monkeypatch.setattr(metric, "is_unfolded_certificate", lambda certificate: True)

    kinds = set()
    wordings = set()
    for seed in range(200):
        frame, snapshot, owned, position = _fan(seed)
        facts, before = writer.opposition_facts(frame, snapshot, "p")
        if before is not None:  # a refusal before the judge is the row's, at every offset: the judge is not asked
            continue
        for offset in (OFFSET_REFERENCE_METRES, Fraction(1, 80), Fraction(1, 200), Fraction(1, 5000), writer.judged_offset(facts)):
            tolerated = []
            try:
                source_vertex_normals(owned, position, tolerated, min(offset, OFFSET_REFERENCE_METRES))
                expected = ("TOLERATED", tuple((item.triangle, item.vertex, item.cosine.hex(), item.depth.hex()) for item in tolerated), opposition_note(tolerated))
            except MaterializationRefusal as refusal:
                expected = ("REFUSED", (), refusal.detail)
            kind, found, text = judge([tuple(row) for row in facts], f"{offset.numerator}/{offset.denominator}")
            assert (kind, tuple((a, b, c.hex(), d.hex()) for a, b, c, d in found), text) == expected, (seed, offset)
            kinds.add("refused" if kind == "REFUSED" and "depth bound" in text else "unbounded" if kind == "REFUSED" else "tolerated" if found else "none")
            wordings.update(name for name in ("reference", "request's") if f"the {name} offset" in text)
    assert kinds == {"refused", "unbounded", "tolerated", "none"}, kinds
    assert wordings == {"reference", "request's"}, wordings
    # the reference offset by its empty text, and an offset the tick does not read: a named decline, not an answer
    assert judge([], "")[0] == "TOLERATED"
    with pytest.raises(ValueError, match="DECAL_OFFSET"):
        judge([], "two cm")


def test_the_surface_lift_travels_on_the_wire_bit_for_bit():
    """SURFACE_LIFT_ON_WIRE_V1: every kind of the surface row comes back from the wire as written (a negative zero, a subnormal normal and the
    opposition's offset included); a lift the reader cannot hold to its structure is a named refusal of the encoder."""

    native = _native()
    from fractions import Fraction

    from cftuv.envelope_prepared_wire import _supports, prepared_rows, surface_lift_row
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    prepared = _prepared()
    rows = prepared_rows(prepared)
    assert rows[7][5:] == (None, ())  # the fixture's frame is the exact plane

    def round_trip(value, opposed=()):
        written = rows[:7] + (rows[7][:5] + (value, opposed),)
        wire = native.prepared_wire_encode_v1(prepared.native_owner, _supports(prepared), Fraction, SqrtSumV1, written)
        return native.prepared_wire_decode_v1(wire).rows(Fraction, SqrtSumV1)[7][5:]

    line = (1, "SURFACE_OFFSET_OPPOSITION_TOLERATED", "domain")
    notes = ("DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES", "numbers ", (("DEVELOPABLE_OFFSET_MIN_GAP_COSINE", "domain", "gap"),), line)
    lift = surface_lift_row(_synthetic_lift(), notes)
    opposed = (("tri:0", "v7", -0.0, 0.5), ("tri:1", "v1", -0.25, None))
    refused = ("REFUSED", "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE", "the offset normal of vertex v1 opposes the normal of its triangle tri:1")
    back = round_trip(lift, opposed[:1])
    assert back == (lift, opposed[:1]) and str(back[0][2][0][3][1][0]) == "-0.0" and back[0][2][0][3][2][0] == 1e-300 and str(back[1][0][2]) == "-0.0"
    for value, facts in ((refused, opposed), (("REFUSED", "SURFACE_LIFT_CHART_SNAP_FLIPPED_TRIANGLE", "2 triangles"), ()), (("UNAVAILABLE", "ValueError: no"), ()), (None, ())):
        assert round_trip(value, facts) == (value, facts)
    swapped = lift[:2] + ((lift[2][1], lift[2][0]),) + lift[3:]
    flat = lift[:2] + ((lift[2][0][:1] + (((0, 0), (1, 1), (2, 2)),) + lift[2][0][2:], lift[2][1]),) + lift[3:]
    for bad, facts, named in (
        (lift[:1] + (0,) + lift[2:], (), "surface: the scale 0 is not positive"),
        (swapped, (), "surface: the triangle tri:0 is not after tri:1"),
        (flat, (), "surface: the projection of the triangle tri:0 has no area"),
        (lift[:5] + (Fraction(-1, 2),) + lift[6:], (), "surface: the snap residual is negative"),
        (lift[:7] + (notes[:2] + ((("", "domain", "gap"),), line),), (), "surface: a diagnostic of the notes without its outcome"),
        (lift[:7] + (notes[:3] + ((2,) + line[1:],),), (), "surface: the opposition line at 2 of 1 lines"),
        (lift, (("tri:0", "v7", -0.25, 0.0),), "surface: the opposed triangle tri:0 has the floor 0"),
        (lift, (("tri:0", "v7", 0.25, 0.5),), "surface: the opposed triangle tri:0 has the worst cosine 0.25"),
        (lift, opposed[::-1], "surface: the unbounded triangle tri:1 is not the last the judge reaches"),
        (lift, opposed, "surface: the unbounded triangle tri:1 under a lift, not its refusal"),
        (refused, (("tri:1", "v1", -0.0, 0.5), ("tri:0", "v7", -0.0, 0.5)), "surface: the opposed triangle tri:0 is not after tri:1"),
        (("REFUSED", "", "why"), (), "surface: a refusal without its outcome"),
    ):
        with pytest.raises(ValueError, match=f"PREPARED_WIRE_SECTION_MALFORMED.*{named}"):
            round_trip(bad, facts)
    # facts without a lift the judge reaches have no place on the wire: the encoder refuses them rather than drop them
    with pytest.raises(ValueError, match="PREPARED_WIRE_SECTION_MALFORMED.*surface: opposition facts without a lift the judge reaches"):
        round_trip(("UNAVAILABLE", "ValueError: no"), opposed[:1])
    with pytest.raises(ValueError, match="PREPARED_WIRE_ENCODE_REFUSED: surface: a row of the kind CURVED with 2 fields"):
        round_trip(("CURVED", 1))


def test_the_station_table_on_the_wire_is_the_materializations_at_its_price():
    """The station table, its price and what its count left in the canonicalization memory, written before any materialization (counted by the
    writer on a cold memory), equal the priced memo entry the first materialization records: the tick charges the price and replays the
    memory the reference would (STATIONS_MEMORY_ON_WIRE_V1)."""

    _native()
    from cftuv.envelope_prepared_wire import _stations_counted, _station_rows, materialize_row, stations_memory_row
    from cftuv.envelope_production_task import produce_domain
    from cftuv_envelope.materialize.memo import memo_of

    prepared = _prepared()
    counted = materialize_row(prepared)
    table, spans, spent, memory = _stations_counted(prepared)
    assert sum(spent) > 0 and counted[1][0] == spent and counted[1][1] == ()
    assert counted[1][4] == stations_memory_row(memory) and memory.primes  # the count proves primes the later stages strip by division
    assert produce_domain(0, prepared.compilation.plan_key.patch_domain_id.value, prepared, "0.25", backend="NATIVE").outcome == "MATERIALIZED"
    entry = memo_of(prepared).fetch(("stations",))
    assert entry is not None and stations_memory_row(entry[2]) == counted[1][4]
    remembered = materialize_row(prepared)  # now the memo's entry
    assert remembered == counted
    assert _station_rows(table) == counted[1][2]


def test_the_station_tables_memory_travels_on_the_wire():
    """STATIONS_MEMORY_ON_WIRE_V1 (MATERIALIZE schema 7): the memory row comes back from the wire as written (integers past 64 bits, every
    table in its order), and an entry the count could not have written is the encoder's named refusal."""

    native = _native()
    from fractions import Fraction

    from cftuv.envelope_prepared_wire import _supports, prepared_rows
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    prepared = _prepared()
    rows = prepared_rows(prepared)

    def round_trip(memory):
        stations = rows[7][1][:4] + (memory,)
        written = rows[:7] + (rows[7][:1] + (stations,) + rows[7][2:],)
        wire = native.prepared_wire_encode_v1(prepared.native_owner, _supports(prepared), Fraction, SqrtSumV1, written)
        return native.prepared_wire_decode_v1(wire).rows(Fraction, SqrtSumV1)[7][1][4]

    assert round_trip(rows[7][1][4]) == rows[7][1][4]
    small, large = 35184372088891, 2**61 - 1
    memory = (
        ((small * large * 12, ((2, 2), (3, 1), (small, 1), (large, 1))), (10, ((2, 1), (5, 1)))),
        ((small * large * 12, (2, small * large * 3)),),
        ((small * large * 3, (3, small, large)),),
        (2, 3, 5, small, large),
    )
    assert round_trip(memory) == memory and round_trip(((), (), (), ())) == ((), (), (), ())
    for bad, named in (
        ((((10, ((2, 1), (7, 1))),), (), (), ()), "the memory's factorization of 10 does not multiply back to it"),
        (((), ((12, (1, 6)),), (), ()), "the memory's squarefree split of 12 does not multiply back to it"),
        (((), (), ((30, (2, 3)),), ()), "the memory's support of 30 is not the set of its prime divisors"),
        (((), (), (), (5, 3)), "the memory's proven primes are not primes ascending"),
    ):
        with pytest.raises(ValueError, match=f"PREPARED_WIRE_SECTION_MALFORMED.*{named}"):
            round_trip(bad)
    with pytest.raises(TypeError, match="a negative number where a radicand or a denominator is expected"):
        round_trip(((), (), (), (-3,)))


def test_a_reach_limited_band_chart_writes_no_wire():
    from cftuv.envelope_prepared_wire import WireRefused, frame_row
    from cftuv_envelope.contracts.metric import DevelopableBandChartCertificateV1

    certificate = object.__new__(DevelopableBandChartCertificateV1)
    object.__setattr__(certificate, "excluded_triangle_count", 3)
    prepared = SimpleNamespace(context=SimpleNamespace(frame=SimpleNamespace(planarity_certificate=certificate)))
    with pytest.raises(WireRefused) as refused:
        frame_row(prepared)
    assert refused.value.name == "PREPARED_WIRE_REACH_LIMITED"


@pytest.mark.parametrize(
    "value", [None, "", "1", "yes", "garbage", "0", "off", " OFF\t", "False", "no", "\u00a0No\u3000", "\x1f0\x1c", "0 0", "n\u00f6"],
)
def test_the_tick_reads_the_certificate_order_as_parametric_enabled(monkeypatch, value):
    """TICK_CERTIFICATE_ORDER_V1: the tick declines an ordered certificate before any work, so it must never read the switch as OFF where
    `parametric_enabled()` reads it as ON; both read the same process environment, and they agree on every value."""

    native = _native()
    ordered = getattr(native, "tick_certificate_ordered_v1", None)
    if ordered is None:
        pytest.skip("the wheel predates TICK_CERTIFICATE_ORDER_V1")
    from cftuv_envelope.materialize.parametric import ENVIRONMENT_SWITCH, parametric_enabled

    if value is None:
        monkeypatch.delenv(ENVIRONMENT_SWITCH, raising=False)
    else:
        monkeypatch.setenv(ENVIRONMENT_SWITCH, value)
    assert ordered() == parametric_enabled()

_SWITCH_VALUES = (None, "", "1", "yes", "garbage", "0", "off", " OFF\t", "False", "no", "\u00a0No\u3000", "\x1f0\x1c", "0 0", "n\u00f6", " on ", "TRUE", "\x1c1")


@pytest.mark.parametrize("switch", ["CFTUV_PARAMETRIC", "CFTUV_INTERVAL_STEP", "CFTUV_MATERIALIZE_MEMO", "CFTUV_PARAMETRIC_MEMO", "CFTUV_INTERVAL_VERIFY"])
@pytest.mark.parametrize("value", _SWITCH_VALUES)
def test_the_tick_reads_the_order_of_the_certificate_as_the_reference_does(monkeypatch, switch, value):
    """TICK_CERTIFICATE_FLAT_V1: the tick answers a certificate only in the order it ports (ordered, the step memo on, no verification of a hit) and
    declines the rest by name, so it reads every switch of `_step_domain` as the reference reads it: `parametric_enabled()`, `memo_enabled() and
    step_enabled()` (the memo switch is read once, at import: `memo._ENABLED`), `parametric_memo_enabled()` (only the label of the slope memory),
    `verify_enabled()`."""

    native = _native()
    order = getattr(native, "tick_certificate_order_v1", None)
    if order is None:
        pytest.skip("the wheel predates TICK_CERTIFICATE_FLAT_V1")
    from cftuv_envelope.materialize import memo, parametric, step

    for name in ("CFTUV_PARAMETRIC", "CFTUV_INTERVAL_STEP", "CFTUV_MATERIALIZE_MEMO", "CFTUV_PARAMETRIC_MEMO", "CFTUV_INTERVAL_VERIFY"):
        monkeypatch.delenv(name, raising=False)
    if value is not None:
        monkeypatch.setenv(switch, value)
    # `memo_enabled()` as the module would read it if imported now
    memo_on = os.environ.get(memo.ENVIRONMENT_SWITCH, "1").strip().lower() not in ("0", "off", "false", "no")
    expected = (parametric.parametric_enabled(), memo_on and step.step_enabled(), parametric.parametric_memo_enabled(), step.verify_enabled())
    assert order() == expected
