"""TICK_DOMAIN_NATIVE_V1, slice B2: the shim of the native domain tick over the prepared wire.

What is executable here:
* a decline is STICKY: the first decline hands the whole domain to the reference, and the later widths of the domain do not reach Rust again, so a
  domain never changes its backend during a drag and the structure token of its view never flips (it is the reference's token at every width);
* a policy off the wire (`UV_UNIFORM_TRIM_FAN_V1`) is declined by its name on every call and not kept; no wire and no extension are named;
* a native answer is the lean result decoded from TICK_BUFFERS_V1, answered with the backend `NATIVE`;
* the parent's lean tick takes the shim only under `CFTUV_TICK_DOMAIN=1`, without unpickling the preparation, and counts the backends by name;
* a relabelled lean domain (`item.labeling`, CONTENT_LEAN_RELABEL_V1) is declined by name (`RELABEL_NEEDED`, sticky): the native answer carries
  the wire's host identities and is never returned unmoved;
* the names the tick reads off the wire are spelled as the kernel's enums spell them;
* slice B3a: the tick's coverage at the width (`TickDomain.coverage_v1`) is the reference's `conveyor_coverage` (outcome, strip instance
  names, contours and areas as exact texts), and a reach-limited band chart writes no wire.
Synthetic kernel fixtures only.
"""

from __future__ import annotations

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
NOT_PORTED = "UNSUPPORTED:NOT_PORTED:MATERIALIZE"


class _Profile:
    def __init__(self) -> None:
        self.counters: dict = {}

    def add_counter(self, name, value) -> None:
        self.counters[name] = self.counters.get(name, 0) + value


class _Handle:
    """A stand-in of `cftuv_native.TickDomain`: answers `answers` in turn, keeps a decline as the extension does."""

    def __init__(self, answers) -> None:
        self.answers = list(answers)
        self.declined = ""
        self.calls = 0

    def tick(self, alpha_text, uv_policy_id, topology_law, decal_offset, uv_context):
        self.calls += 1
        if self.declined:
            return None, self.declined
        data, reason = self.answers.pop(0)
        if data is None:
            self.declined = reason
        return data, reason


def _holder(handle) -> shim.DomainTickV1:
    holder = shim.DomainTickV1(b"wire")
    holder.handle = handle
    return holder


def _result(outcome="COVERAGE_IS_NOT_EXACT"):
    from cftuv.envelope_production_result import ProductionDomainResultV1

    return ProductionDomainResultV1(patch_id=3, domain_id="d", outcome=outcome, batch=None, detail="reference")


def _tick(holder, reference, width="0.25", uv_policy_id="UV_DIRECT_STRIP_V1", profile=None):
    return shim.ticked(holder, reference, 3, "d", width, uv_policy_id=uv_policy_id, topology_law="SILHOUETTE_TOPOLOGY_V1", profile=profile)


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
    assert profile.counters == {shim.COUNTER_DECLINED + "UNSUPPORTED": len(WIDTHS)}


def test_a_native_answer_is_the_decoded_lean_result_tagged_native():
    from cftuv.envelope_tick_buffers import encode_tick_buffers

    data = encode_tick_buffers(_result())
    handle = _Handle([(data, ""), (data, "")])
    holder = _holder(handle)
    profile = _Profile()

    for width in WIDTHS[:2]:
        result, backend = _tick(holder, lambda: pytest.fail("the reference ran for a native answer"), width, profile=profile)
        assert (backend, result.outcome, result.detail) == (shim.NATIVE, "COVERAGE_IS_NOT_EXACT", "reference")

    assert profile.counters == {shim.COUNTER_NATIVE: 2}
    handle.answers.append((b"CFTK not the bytes", ""))
    assert _tick(holder, _result)[1] == shim.DECLINED + shim.UNREADABLE
    assert _tick(holder, _result)[1] == shim.DECLINED + shim.UNREADABLE  # an unreadable answer is kept too
    assert handle.calls == 3


def test_no_wire_and_no_extension_are_named(monkeypatch):
    assert _tick(shim.DomainTickV1(None), _result)[1] == shim.DECLINED + shim.NO_WIRE
    monkeypatch.setattr(shim, "_module", lambda: None)
    assert _tick(shim.DomainTickV1(b"wire"), _result)[1] == shim.DECLINED + shim.NO_EXTENSION


def test_the_parent_takes_the_shim_only_when_asked_and_without_unpickling(monkeypatch):
    from cftuv import envelope_production_export as export
    from cftuv.envelope_lazy_preparation import LazyPreparationV1

    handle = _Handle([(None, NOT_PORTED)])
    monkeypatch.setattr(shim, "_module", lambda: SimpleNamespace(tick_domain_open_v1=lambda wire: handle))
    unpickled = []
    profile = _Profile()
    controller = SimpleNamespace(live_preparation=lambda lazy: unpickled.append(lazy) or "live")
    run = SimpleNamespace(
        lean=True, controller=controller, alpha_text="0.25", uv_policy_id="UV_DIRECT_STRIP_V1", uv_context=None, decal_offset="",
        topology_law="SILHOUETTE_TOPOLOGY_V1", backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None,
        profile=profile,
    )
    lazy = LazyPreparationV1(b"blob", "key", None, b"wire")
    item = SimpleNamespace(patch_id=3, domain_id="d", labeling=None, prepared=lazy, carried=None, reuse="")
    monkeypatch.setattr(export, "produce_domain", lambda *args, **kwargs: _result())

    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
    assert export._produced_by_parent(run, item).detail == "reference"
    assert lazy.tick is None and handle.calls == 0 and not profile.counters
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    for _ in range(3):
        assert export._produced_by_parent(run, item).detail == "reference"
    assert handle.calls == 1 and len(unpickled) == 4 and lazy.tick.declined == NOT_PORTED
    assert profile.counters == {shim.COUNTER_DECLINED + "UNSUPPORTED": 3}
    run.lean = False
    export._produced_by_parent(run, item)
    assert profile.counters == {shim.COUNTER_DECLINED + "UNSUPPORTED": 3}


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
        lean=True, controller=controller, alpha_text="0.25", uv_policy_id="UV_DIRECT_STRIP_V1", uv_context=None, decal_offset="",
        topology_law="SILHOUETTE_TOPOLOGY_V1", backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None,
        profile=profile,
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
    assert profile.counters == {shim.COUNTER_NATIVE: 1, shim.COUNTER_DECLINED + "UNSUPPORTED": 4}


# ---- the real extension ------------------------------------------------------------------------------------------


def _native():
    pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "TICK_DOMAIN_SCHEMA", 0) != shim.TICK_DOMAIN_SCHEMA:
        pytest.skip("requires the native domain tick (TICK_DOMAIN_SCHEMA 1)")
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

    known = native.tick_domain_known_values()
    assert known["FACE_OUTCOMES"] == [item.value for item in FaceOutcome]
    assert known["CHART_ORIENTATIONS"] == [item.value for item in AffineChartOrientationV1]
    assert known["BUDGET_MODES"] == [item.name for item in ExactWorkBudgetModeV1]
    assert known["UV_POLICY"] == ENVELOPE_UV_POLICY_DIRECT_STRIP


def test_a_real_wire_opens_and_the_declined_domain_keeps_the_reference_token_at_every_width():
    native = _native()
    from cftuv.envelope_prepared_wire import wire_of
    from cftuv.envelope_production_task import produce_domain

    prepared = _prepared()
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    holder = shim.DomainTickV1(wire_of(prepared))

    def reference(width):
        return produce_domain(0, domain_id, prepared, width, lean=True, backend="NATIVE")

    # a policy off the wire is named and not kept: the domain is still the tick's afterwards
    _, backend = _tick(holder, lambda: reference(WIDTHS[0]), WIDTHS[0], uv_policy_id="UV_UNIFORM_TRIM_FAN_V1")
    assert backend == shim.DECLINED + "UNSUPPORTED:UV_UNIFORM_TRIM_FAN_V1"
    assert holder.declined == "" and holder.handle.stats() == (0, 0, 0)
    tokens = []
    for width in WIDTHS:
        result, backend = _tick(holder, lambda width=width: reference(width), width)
        assert backend == shim.DECLINED + NOT_PORTED
        alone = reference(width)
        assert (result.outcome, _token(result)) == (alone.outcome, _token(alone))
        tokens.append(_token(result))
    assert holder.declined == NOT_PORTED
    assert holder.handle.stats() == (1, 1, 0)  # one tick reached Rust, the program replayed once, no native answer yet
    assert tokens[0] == tokens[-1] and tokens[0] is not None
    assert isinstance(native.tick_domain_open_v1(b"not a wire").declined, str)
    assert native.tick_domain_open_v1(b"not a wire").declined.startswith("INPUT:PREPARED_WIRE_")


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


def test_a_reach_limited_band_chart_writes_no_wire():
    from cftuv.envelope_prepared_wire import WireRefused, frame_row
    from cftuv_envelope.contracts.metric import DevelopableBandChartCertificateV1

    certificate = object.__new__(DevelopableBandChartCertificateV1)
    object.__setattr__(certificate, "excluded_triangle_count", 3)
    prepared = SimpleNamespace(context=SimpleNamespace(frame=SimpleNamespace(planarity_certificate=certificate)))
    with pytest.raises(WireRefused) as refused:
        frame_row(prepared)
    assert refused.value.name == "PREPARED_WIRE_REACH_LIMITED"
