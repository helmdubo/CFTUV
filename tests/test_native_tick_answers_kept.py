"""TICK_ANSWERS_KEPT_V1 (THREAD-1b, slice 1b-2): the tick answers of a lean drag frame stay in Rust, the host's results are thin.

What is executable here (synthetic fixtures only: the answers are the TICK_BUFFERS_V1 the reference's lean results encode to - the bytes the tick
is pinned to write - so every check holds without a prepared domain; the native tick on real domains is `tests/test_native_tick_domain.py` and the
gate `tools/native_tick_gate.py`):
* a thin result (`thin_result`: the fields read by Rust in one call, the view left in the kept answer) carries the very values
  `decode_tick_buffers` decodes from the same bytes - every field, the interval, the certificate and its slopes bit for bit, the view;
* the mesh of a frame that holds kept answers takes them (`frame_mesh`, the view read in place) with the same bytes as
  `mesh_assemble` over the views; an answer of another width, other laws or another frame refuses the frame by name (`TickAnswerStale`,
  TICK_ANSWER_STALE_NAMED_V1), never rerouted to the views' assembly;
* the preview sample and model of thin results are the reference's bit for bit (no Python decode of the tick bytes on the frame path:
  `decode_tick_buffers` is not called), and the composite sample of the stream tick over thin results (recomputed and served domains) is the
  composite over the reference's results; a stale answer refuses the composite (`TICK_ANSWER_STALE`) before any view is read, and the splice
  refuses one by name;
* the batch of a frame with a kept-answer extension hands thin results to the parent, their tags made of the batch's own arguments (M3; one
  kept answer per domain whose thin result settled, counted after the settle); bytes that do not read are the kept decline `UNREADABLE`;
* a thin result keeps ONLY its own answer, and of it only the view once the fields are taken (M6); a path that drops the view drops the answer
  and the view's parts; a pickle carries the view's bytes instead.
"""

from __future__ import annotations

import dataclasses
import gc
import pickle
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src", ROOT / "kernel" / "tests", ROOT / "tests"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv import envelope_mesh_assembly  # noqa: E402
from cftuv import envelope_production_mesh as mesh  # noqa: E402
from cftuv import envelope_tick_buffers as codec  # noqa: E402
from cftuv import envelope_tick_domain as shim  # noqa: E402
from cftuv import envelope_width_preview_model as model  # noqa: E402
from cftuv.envelope_production_result import PLACEMENT_REBASED  # noqa: E402
from cftuv.envelope_tick_buffers import decode_tick_buffers, encode_tick_buffers  # noqa: E402
from test_envelope_width_incremental import _no_wall_split_in_the_composite_path, _press, _quarantine, _Session, clipped, flat, unfolded  # noqa: E402,F401
from test_native_composite_splice import _same_bits  # noqa: E402
from test_native_frame_mesh import FRAME, OFFSET, _geometry, lean_results, routed_results  # noqa: E402,F401 - m2: both routes of the tick

ALPHA = "0.2262"
#: The laws of the lean run's tags: uv policy, topology law, lift law, the decal offset the assembly applies.
LAWS = FRAME[1:]


def _native():
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "TICK_FRAME_SCHEMA", 0) != shim.TICK_FRAME_SCHEMA or getattr(native, "FRAME_MESH_SCHEMA", 0) != mesh.FRAME_MESH_SCHEMA:
        pytest.skip("requires the kept tick answers (TICK_FRAME_SCHEMA 2, FRAME_MESH_SCHEMA 3)")
    return native


def _frame(alpha_text: str = ALPHA) -> tuple:
    """The width and laws of a frame (`frame_laws`) - what an assembly checks the kept answers against."""

    return (alpha_text, *LAWS)


def _answer(data: bytes, alpha_text: str = ALPHA, frame_id: int = 7):
    return _native().TickAnswerV1(data, frame_id, alpha_text, *LAWS)


def _thin(result, alpha_text: str = ALPHA, frame_id: int = 7):
    """The thin result of a lean result as the batch of a frame would hand it over (its TICK_BUFFERS_V1 kept in Rust); a refusal, a rebased
    copy (no view bytes) and the bevel copy stay as they are."""

    if result.__dict__.get("view_bytes") is None or result.placement == PLACEMENT_REBASED:
        return result
    return shim.thin_result(_answer(encode_tick_buffers(result), alpha_text, frame_id), result.patch_id, result.domain_id)


def _same_value(one, other, name) -> None:
    if isinstance(one, (bytes, bytearray, memoryview)) or hasattr(one, "tobytes"):
        assert bytes(one) == bytes(other), name
    else:
        assert one == other, name


def test_a_thin_result_carries_the_values_the_decoder_decodes(lean_results):
    _native()
    from cftuv.envelope_production_result import _refusal

    for item in (*lean_results, _refusal(9, "d9", "UNSUPPORTED", "NOT_PORTED")):
        data = encode_tick_buffers(item)
        decoded = decode_tick_buffers(data, item.patch_id, item.domain_id)
        thin = shim.thin_result(_answer(data), item.patch_id, item.domain_id)
        for field in dataclasses.fields(decoded):
            if field.name not in ("view", "view_bytes", "batch", "vertex_normals", "content_digest", "heavy", "parametric"):
                assert getattr(thin, field.name) == getattr(decoded, field.name), field.name
        assert (thin.is_materialized, thin.lean) == (decoded.is_materialized, decoded.lean)
        if decoded.parametric is None:
            assert thin.parametric is None
        else:
            for field in dataclasses.fields(decoded.parametric):
                one, other = getattr(thin.parametric, field.name), getattr(decoded.parametric, field.name)
                assert type(one) is type(other), field.name
                _same_value(one, other, field.name)  # bits (a NaN width limit is not equal to itself: `==` of the two certificates is no test)
        if decoded.is_materialized:
            assert "view_bytes" not in thin.__dict__ and shim.tick_entry(thin) is not None
            assert shim.view_data(thin) == decoded.view_bytes and thin.view == decoded.view
        else:
            assert shim.TICK_ANSWER_FIELD not in thin.__dict__ and shim.view_entry(thin) is None


def test_a_thin_result_keeps_only_its_own_answer_and_drops_it_with_its_view(lean_results):
    native = _native()
    item = next(result for result in lean_results if result.is_materialized)
    thin = _thin(item)
    answer = shim.tick_entry(thin)
    # M6: once the fields are taken the answer holds its view alone (the slopes live once, in the thin result's certificate)
    assert isinstance(answer, native.TickAnswerV1) and answer.nbytes == len(item.view_bytes) < len(encode_tick_buffers(item))
    assert (answer.frame_id, answer.alpha_text, answer.laws) == (7, ALPHA, (ALPHA, *LAWS))
    with pytest.raises(ValueError, match="taken already"):
        answer.take_fields()
    with pytest.raises(ValueError, match="TICK_ANSWER_TAG_MISMATCH"):  # a tag the bytes contradict is never kept
        _answer(encode_tick_buffers(item), "0.25")
    assert shim.tick_entry(thin.with_changes(placement="WORKER")) is answer  # a launch label keeps the view and the answer
    thin.__dict__["view_parts"] = "parts"  # what the composite remembers of the view (`fresh_view_of`)
    moved = thin.with_changes(patch_id=thin.patch_id + 100)  # a changed view input drops the answer and every part of its view
    assert shim.view_entry(moved) is None and "view_parts" not in moved.__dict__
    del thin.__dict__["view_parts"]
    back = pickle.loads(pickle.dumps(thin, protocol=5))  # the answer lives in this process's Rust: a pickle carries the view's bytes
    assert shim.TICK_ANSWER_FIELD not in back.__dict__ and back.view_bytes == item.view_bytes and back.view == item.view
    from cftuv.envelope_width_rebase import rebase_result

    rebased, _why = rebase_result(thin, str(float(thin.parametric.alpha) * 1.0001))
    if rebased is not None:
        assert shim.view_entry(rebased) is None and rebased.view is not None  # the rebased copy carries its own view, not the old answer
    # one answer per result, held by that result only (the frame holds its tag, never the answers)
    del back, moved
    gc.collect()
    assert sys.getrefcount(answer) == 3  # the result's field, the local name, the argument of getrefcount


def test_the_frame_mesh_takes_the_kept_answers_with_the_bytes_of_the_views(lean_results, monkeypatch):
    _native()
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
    off = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    thin = [_thin(item) for item in lean_results]
    monkeypatch.setattr(envelope_mesh_assembly, "FALLBACKS", {})
    monkeypatch.setattr(codec, "decode_tick_buffers", pytest.fail)  # the frame path never decodes a tick answer in Python
    on = mesh.build_mesh_arrays(thin, OFFSET, reports=False, digest=False, frame=_frame())
    materialized = sum(1 for item in lean_results if item.is_materialized)
    assert (on.assembly, on.tick_entries) == (mesh.FRAME_MESH_OPERATION, materialized) and envelope_mesh_assembly.FALLBACKS == {}
    assert _geometry(on) == _geometry(off)
    reported = mesh.build_mesh_arrays(thin, OFFSET, reports=True, digest=True, frame=_frame())
    assert reported.digest == mesh.build_mesh_arrays(lean_results, OFFSET, reports=True, digest=True).digest != ""
    # M1 (TICK_ANSWER_STALE_NAMED_V1): an answer of another width than the frame's refuses the frame by name, with its own journal (M2); the
    # views' assembly never takes it (no fallback, no arrays)
    monkeypatch.setattr(shim, "STALE_ANSWERS", {})
    with pytest.raises(shim.TickAnswerStale, match="TICK_ANSWER_STALE: a tick answer of the width"):
        mesh.build_mesh_arrays(thin, OFFSET, reports=False, digest=False, frame=_frame("0.25"))
    assert envelope_mesh_assembly.FALLBACKS == {} and shim.STALE_ANSWERS[mesh.FRAME_MESH_OPERATION][0] == 1
    native = _native()
    pending = [item for item in thin if item.is_materialized]
    second = next(item for item in lean_results if item.is_materialized and item.patch_id == pending[1].patch_id)
    two_frames = [shim.tick_entry(pending[0]), _answer(encode_tick_buffers(second), frame_id=8), *map(shim.tick_entry, pending[2:])]
    with pytest.raises(native.NativePortUnsupported, match="TICK_ANSWER_STALE: tick answers of two frames"):
        native.frame_mesh(two_frames, [item.patch_id for item in pending], OFFSET, mesh.weld_law_of(pending), False, True, True, _frame())


def _sample_rows(sample) -> list:
    rows = []
    for domain in sample.domains:
        row = []
        for name in model.DomainSampleV1.__slots__:
            value = getattr(domain, name)
            row.append((value.dtype.str, value.shape, value.tobytes()) if isinstance(value, np.ndarray) else value)
        rows.append(row)
    return rows


def test_the_sample_and_the_model_of_thin_results_are_the_references_bit_for_bit(lean_results, monkeypatch):
    _native()
    reference_arrays = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
    expected = model.sample_of(lean_results, reference_arrays, key=("k",), alpha_text=ALPHA)
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    thin = [_thin(item) for item in lean_results]
    monkeypatch.setattr(codec, "decode_tick_buffers", pytest.fail)
    arrays = mesh.build_mesh_arrays(thin, OFFSET, reports=False, digest=False, frame=_frame())
    found = model.sample_of(thin, arrays, key=("k",), alpha_text=ALPHA)
    assert found.positions.tobytes() == expected.positions.tobytes() and found.uvs.tobytes() == expected.uvs.tobytes()
    assert found.layout_digest == expected.layout_digest and sorted(found.origins) == sorted(expected.origins)
    assert _sample_rows(found) == _sample_rows(expected)
    assert any(domain.slopes is not None for domain in found.domains), "the fixture serves domains by their certificates"
    built, wanted = model.build_model(found), model.build_model(expected)
    assert type(built) is type(wanted)
    for name in ("a1", "e1", "vlow", "vhigh", "dlow", "dhigh"):
        assert getattr(built, name).tobytes() == getattr(wanted, name).tobytes(), name
    assert built.rows == wanted.rows


@pytest.mark.parametrize("case", ["clipped 0.2502 plain", "unfolded 0.27 weld", "flat quarantined 2 weld"])
def test_the_composite_sample_over_thin_results_is_the_composite_over_the_reference(unfolded, clipped, flat, case, monkeypatch):
    """The stream tick's composite (COMPOSITE_SPLICE_NATIVE_V1) with the recomputed domains AND the served origins as thin results: the splice
    reads their views in place (and the served ones' widths against their certificates), the answer is the reference's bit for bit."""

    _native()
    from cftuv import envelope_width_composite as composite

    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "0")  # the reference's lean results (TICK_DOMAIN_NATIVE_DEFAULT_V1: the product ticks natively); thinned below
    words = case.split()
    bundle = {"unfolded": unfolded, "clipped": clipped, "flat": flat}[words[0]]
    session = _Session(bundle)
    alpha = 0.2502
    if words[1] == "quarantined":
        _quarantine(session, int(words[2]))
    else:
        alpha = float(words[1])
    if words[-1] == "weld":
        monkeypatch.setattr(composite, "_same_partition", lambda first, second: False)
    c = session.controller
    plan = dataclasses.replace(session.plan(alpha), splice=words[-1] != "plain")
    run = _press(c, bundle, alpha, lean=True, skipped=plan.served)
    monkeypatch.setenv(envelope_mesh_assembly.MESH_ASSEMBLY_ENVIRONMENT, "NATIVE")
    monkeypatch.setattr(envelope_mesh_assembly, "FALLBACKS", {})
    displayed = c.width_displayed
    expected = composite.compose_sample(displayed, c.width_model, run.results, alpha=alpha, offset=OFFSET, splice=plan.splice)
    origins = {
        patch: _thin(origin, str(float(origin.parametric.alpha)), 1) if origin.parametric is not None else origin
        for patch, origin in displayed.origins.items()
    }
    thin_displayed = dataclasses.replace(displayed, origins=origins, cache={})
    fresh = [_thin(item, str(float(alpha)), 2) for item in run.results]
    assert any(shim.tick_entry(item) is not None for item in fresh) and any(shim.tick_entry(item) is not None for item in origins.values())
    monkeypatch.setattr(codec, "decode_tick_buffers", pytest.fail)
    # M1: a frame of another width (or other laws) refuses the composite by name before any view is read
    monkeypatch.setattr(shim, "STALE_ANSWERS", {})
    for frame in (_frame("0.25"), (str(float(alpha)), "UV_OTHER_V1", *LAWS[1:])):
        outcome = composite.compose_sample(thin_displayed, c.width_model, fresh, alpha=alpha, offset=OFFSET, splice=plan.splice, frame=frame)
        assert outcome == shim.TICK_ANSWER_STALE
    assert shim.STALE_ANSWERS[composite.COMPOSE_OPERATION][0] == 2 and not any("view_parts" in item.__dict__ for item in fresh)
    frame = _frame(str(float(alpha)))
    found = composite.compose_sample(thin_displayed, c.width_model, fresh, alpha=alpha, offset=OFFSET, splice=plan.splice, frame=frame)
    assert not isinstance(expected, str) and not isinstance(found, str), (expected, found)
    assert (found.spliced, found.recomputed, found.group, found.adopted_vertices) == (expected.spliced, expected.recomputed, expected.group, expected.adopted_vertices)
    _same_bits(found.sample, expected.sample)
    assert _sample_rows(found.sample) == _sample_rows(expected.sample)
    assert envelope_mesh_assembly.FALLBACKS == {}


def test_the_splice_refuses_a_kept_answer_of_another_width_by_name(lean_results):
    native = _native()
    item = next(result for result in lean_results if result.is_materialized and result.parametric is not None)
    data = encode_tick_buffers(item)
    law = (*mesh.weld_law_of([item]),)
    answer = _answer(data)
    weld = native.mesh_splice_weld
    assert weld([answer], [None], float(ALPHA), OFFSET, law, frame=_frame()) == weld([item.view_bytes], [None], float(ALPHA), OFFSET, law)
    for alpha, frame, why in (
        (float(ALPHA), None, "does not state its frame's laws"),  # M4: a kept answer needs the frame stated
        (0.25, _frame(), "the frame's width"),  # the frame and the tick disagree
        (0.25, _frame("0.25"), "where the view is taken at"),  # the answer is not of the tick's width
        (float(ALPHA), (ALPHA, "UV_OTHER_V1", *LAWS[1:]), "a tick answer of the laws"),
    ):
        with pytest.raises(native.NativePortUnsupported, match=f"TICK_ANSWER_STALE: .*{why}"):
            weld([answer], [None], alpha, OFFSET, law, frame=frame)
    with pytest.raises(native.NativePortUnsupported, match="TICK_ANSWER_UNTAGGED"):  # raw tick bytes carry no tag: never spliced
        weld([data], [None], float(ALPHA), OFFSET, law, frame=_frame())
    slopes = item.parametric.position_slopes.tobytes(), item.parametric.loop_slopes.tobytes()
    with pytest.raises(native.NativePortUnsupported, match="TICK_ANSWER_STALE"):  # a moved view is taken at its certificate's width
        weld([answer], [(*slopes, 0.25)], 0.3, OFFSET, law, frame=_frame("0.3"))
    moved = weld([answer], [(*slopes, float(ALPHA))], 0.3, OFFSET, law, frame=_frame("0.3"))
    assert moved == weld([item.view_bytes], [(*slopes, float(ALPHA))], 0.3, OFFSET, law)


class _Unread:
    """A kept answer whose bytes did not read where the batch kept them: every read names why (as `TickAnswerV1` does)."""

    def take_fields(self):
        raise ValueError("the tick bytes carry a tail")


class _KeptModule:
    """The extension with kept answers: the batch answers each live entry with the kept TICK_BUFFERS_V1 of `answers[wire]`, tagged from the
    batch's own arguments and the frame's id (M3)."""

    TICK_DOMAIN_SCHEMA = shim.TICK_DOMAIN_SCHEMA
    TICK_BATCH_SCHEMA = 2
    TICK_FRAME_SCHEMA = shim.TICK_FRAME_SCHEMA

    def __init__(self, answers: dict) -> None:
        native = _native()
        self.TickFrameV1, self.kept, self.answers, self.frames = native.TickFrameV1, native.TickAnswerV1, answers, []
        # the type the shim checks each answer against: the real one's constructor refuses bytes that do not read, the batch keeps them unread
        self.TickAnswerV1 = (native.TickAnswerV1, _Unread)

    def tick_policy_decline_v1(self, *_laws):
        return ""

    def tick_batch_v1(self, entries, alpha_text, uv_policy_id, topology_law, lift_law, decal_offset, threads, cancel, frame=None):
        self.frames.append(frame)
        laws = (alpha_text, uv_policy_id, topology_law, lift_law, decal_offset)
        return [(None, _Unread() if wire == b"bad" else self.kept(self.answers[wire], frame.frame_id, *laws), "", "") for wire in entries]


def test_the_batch_of_a_frame_hands_thin_results_to_the_parent(lean_results, monkeypatch):
    from test_native_tick_batch import _frame as batch_run
    from test_native_tick_batch import _item, _lazy

    from cftuv import envelope_production_export as export

    pending = [item for item in lean_results if item.is_materialized][:2]
    wires = {f"w{at}".encode(): encode_tick_buffers(item) for at, item in enumerate(pending)}
    wires[b"bad"] = encode_tick_buffers(pending[0]) + b"\0"
    module = _KeptModule(wires)
    run = batch_run(monkeypatch, module)
    run.alpha_text, run.uv_policy_id, run.topology_law, run.decal_offset = ALPHA, *FRAME[1:3], LAWS[3]
    ready = [_item(f"d{item.patch_id}", _lazy(wire)) for item, wire in zip(pending, wires)] + [_item("d99", _lazy(b"bad"))]
    monkeypatch.setattr(codec, "decode_tick_buffers", pytest.fail)
    done, refused = export._dispatch(run, ready, [], None)
    assert not refused and len(module.frames) == 1 and module.frames[0].frame_id == run.frame_id  # the frame carries the run's id only
    for item, entry in zip(pending, ready):
        thin = done[entry.domain_id]
        answer = shim.tick_entry(thin)
        assert answer.frame_id == run.frame_id and answer.laws == (ALPHA, *LAWS) and shim.view_data(thin, _frame()) == item.view_bytes
        assert thin.alpha_interval == item.alpha_interval and thin.structure_digest == item.structure_digest
    with pytest.raises(shim.TickAnswerStale):  # M1: a copy for Python is refused where the frame does not match
        shim.view_data(done[ready[0].domain_id], _frame("0.25"))
    # counted after the settle: the answer that did not read is not kept
    assert run.profile.counters[shim.COUNTER_KEPT] == 2 and run.profile.counters[shim.COUNTER_ANSWERED] == 2
    assert ready[2].prepared.tick.declined == shim.UNREADABLE and done["d99"].detail == "reference"
    assert run.tick_frame == {}
