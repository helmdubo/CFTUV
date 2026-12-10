"""FRAME_MESH_V1 (THREAD-1b, slice 1b-1): the mesh arrays of a lean drag frame in one Rust call from the answers of its domains as they arrived.

What is executable here:
* the entry answers the very tuple of `mesh_assemble` over the same views, whether a domain comes as its VIEW_BYTES_V1, as the TICK_BUFFERS_V1 of a
  tick answer or as that answer kept in Rust (`TickAnswerV1`, TICK_ANSWERS_KEPT_V1): Rust reads the view inside the tick bytes, Python never
  decodes them for the mesh;
* a frame that holds kept tick answers is assembled by `frame_mesh` (named on the arrays), a domain the tick answered goes as its kept answer,
  the others as views; views alone are `mesh_assemble`'s; the six mesh arrays, the composition and the Blender buffers are the same bytes;
* a tick answer that does not read, a wheel without the entry or of another entry version, is a named fallback to `mesh_assemble` with the
  same arrays; a kept answer of another width, other laws or another frame (or with no frame stated) refuses the frame by name
  (`TickAnswerStale`, TICK_ANSWER_STALE_NAMED_V1) - never a fallback, never assembled by any path.
(The thin results themselves - their fields, their identity with the view, a pickle - are `tests/test_native_tick_answers_kept.py`.)
Synthetic fixtures only (`quad_row_bundle`).
"""

from __future__ import annotations

import pickle
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src", ROOT / "tests"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv import envelope_production_mesh as mesh  # noqa: E402
from cftuv import envelope_tick_domain as shim  # noqa: E402
from cftuv.envelope_debug_session import EnvelopeDebugSessionController  # noqa: E402
from cftuv.envelope_production_export import run_production  # noqa: E402
from cftuv.envelope_content_key import decal_offset_text  # noqa: E402
from cftuv.envelope_tick_buffers import encode_tick_buffers  # noqa: E402
from content_fixtures import with_revision  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402
from tick_routes import ROUTES, route_environment, stated_frame  # noqa: E402

ROW = 5
OFFSET = 0.001
#: The arrays that go to Blender and the composition of the frame.
GEOMETRY = ("positions", "faces", "uvs", "face_domain", "face_owner", "seam_edges", "domains", "skipped", "domain_keys", "domain_vertex_index",
            "domain_loop_counts", "domain_tokens", "source_revision", "decal_topology_law", "weld_counters", "domain_partners", "wall_means")
POLICY = ("UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1")
#: The frame of the lean run below: its width, its laws and the offset the assembly applies.
FRAME = shim.frame_laws("0.2262", *POLICY, decal_offset_text(OFFSET))


def _native():
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FRAME_MESH_SCHEMA", 0) != mesh.FRAME_MESH_SCHEMA or getattr(native, "TICK_FRAME_SCHEMA", 0) != shim.TICK_FRAME_SCHEMA:
        pytest.skip("requires the frame entry with kept tick answers (FRAME_MESH_SCHEMA 3, TICK_FRAME_SCHEMA 2)")
    return native


@pytest.fixture(scope="module", params=ROUTES)
def routed_results(request):
    """m2: the lean results of a warm session at a new width on both routes of the drag tick (`tick_routes`): the reference's (the hook `0`: the
    views as VIEW_BYTES_V1) and the product's default, native (TICK_DOMAIN_NATIVE_DEFAULT_V1: the answers kept in Rust under the run's frame; the
    presses state the offset `OFFSET` the arrays are built at, as the live drag does)."""

    bundle = with_revision(quad_row_bundle(ROW), "row")
    controller = EnvelopeDebugSessionController()
    offset = OFFSET if request.param == "native" else None

    def press(alpha, lean):
        return run_production(controller, bundle, frozenset(range(ROW)), alpha, source_object_key="object", source_data_key="mesh", density=None,
                              workers=0, domain_pool=None, lean=lean, decal_offset=offset)

    with route_environment(request.param):
        press(0.25, False)
        results = press(0.2262, True).results
    assert sum(1 for item in results if item.is_materialized) >= 3
    kept = [shim.tick_entry(item) is not None for item in results if item.is_materialized]
    assert all(kept) if request.param == "native" else not any(kept)
    return request.param, results


@pytest.fixture(scope="module")
def lean_results(routed_results):
    """The lean results of the route with their views as VIEW_BYTES_V1: a kept answer of the native route as a pickle carries it (the bytes of its
    view, `ProductionDomainResultV1.__getstate__`); the reference's as they are."""

    return [item if shim.tick_entry(item) is None else pickle.loads(pickle.dumps(item, protocol=5)) for item in routed_results[1]]


def _as_tick_answers(results, alpha_text: str = "0.2262", frame_id: int = 1) -> list:
    """The same domains as the batch of a frame would answer them: the TICK_BUFFERS_V1 of each lean result kept in Rust under the tag of the run
    (`TickAnswerV1`), the result thin (`thin_result`: no Python decode)."""

    native = _native()
    answers = []
    for item in results:
        if not item.is_materialized:
            answers.append(item)
            continue
        answer = native.TickAnswerV1(encode_tick_buffers(item), frame_id, alpha_text, *FRAME[1:])
        answers.append(shim.thin_result(answer, item.patch_id, item.domain_id))
    return answers


def _geometry(arrays) -> tuple:
    buffers = arrays.buffers
    return tuple(repr(getattr(arrays, name)) for name in GEOMETRY) + tuple(bytes(part) for part in buffers.write_arrays)


def test_the_entry_answers_mesh_assembles_tuple_from_views_and_from_tick_answers(lean_results):
    native = _native()
    pending = [item for item in lean_results if item.is_materialized]
    views = [item.view_bytes for item in pending]
    ids = [item.patch_id for item in pending]
    law = mesh.weld_law_of(pending)
    for reports in (False, True):
        expected = native.mesh_assemble(views, ids, OFFSET, law, reports, True, True)
        assert native.frame_mesh(views, ids, OFFSET, law, reports, True, True) == expected
        ticks = [encode_tick_buffers(item) for item in pending]
        assert native.frame_mesh(ticks, ids, OFFSET, law, reports, True, True) == expected  # the view read inside the tick bytes
        mixed = [tick if number % 2 else view for number, (tick, view) in enumerate(zip(ticks, views))]
        assert native.frame_mesh(mixed, ids, OFFSET, law, reports, True, True) == expected
        kept = [shim.tick_entry(item) for item in _as_tick_answers(pending)]  # the answers kept in Rust: read in place, no copy
        assert native.frame_mesh(kept, ids, OFFSET, law, reports, True, True, FRAME) == expected
        mixed = [answer if number % 2 else view for number, (answer, view) in enumerate(zip(kept, views))]
        assert native.frame_mesh(mixed, ids, OFFSET, law, reports, True, True, FRAME) == expected
    # the raw bytes of a tick carry no tag: a single tick's only (no frame), declined by name in a frame; kept answers need the frame stated
    with pytest.raises(native.NativePortUnsupported, match="TICK_ANSWER_UNTAGGED"):
        native.frame_mesh([kept[0], *ticks[1:]], ids, OFFSET, law, False, True, True, FRAME)
    with pytest.raises(native.NativePortUnsupported, match="TICK_ANSWER_STALE: kept tick answers in an assembly that does not state"):
        native.frame_mesh(kept, ids, OFFSET, law, False, True, True)
    refusal = [item for item in lean_results if not item.is_materialized]
    from cftuv.envelope_production_result import _refusal

    no_view = encode_tick_buffers(refusal[0] if refusal else _refusal(1, "d", "UNSUPPORTED", "NOT_PORTED"))
    with pytest.raises(native.NativePortUnsupported, match="a tick answer without a view"):
        native.frame_mesh([no_view, *views[1:]], ids, OFFSET, law, False, True, True)
    with pytest.raises(native.NativePortUnsupported, match="a tick answer does not read: the tick bytes carry a tail"):
        native.frame_mesh([ticks[0] + b"\0", *views[1:]], ids, OFFSET, law, False, True, True)


def test_a_frame_with_kept_answers_is_assembled_by_the_frame_entry_with_the_bytes_of_the_views(routed_results, lean_results, monkeypatch):
    """TICK_DOMAIN_NATIVE_DEFAULT_V1: the frame entry is taken when the frame holds kept tick answers, whatever the hook says (what the tick
    answered is assembled as answered); the views alone are `mesh_assemble`'s; the bytes are the same. On the native route the answers the
    press itself kept (under the run's frame) are assembled too: the same bytes."""

    _native()
    route, pressed = routed_results
    if route == "native":
        assert stated_frame(pressed) == FRAME
        own = mesh.build_mesh_arrays(pressed, OFFSET, reports=False, digest=False, frame=FRAME)
        expected = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
        assert (own.assembly, own.tick_entries) == (mesh.FRAME_MESH_OPERATION, sum(1 for item in pressed if item.is_materialized))
        assert _geometry(own) == _geometry(expected)
    ticks = _as_tick_answers(lean_results)
    materialized = sum(1 for item in lean_results if item.is_materialized)
    geometries = []
    for hook in (None, "0", "1"):
        if hook is None:
            monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
        else:
            monkeypatch.setenv(shim.TICK_DOMAIN_ENV, hook)
        views = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
        assert (views.assembly, views.tick_entries) == (mesh.MESH_ASSEMBLE_OPERATION, 0)  # the reference's views: none came from the tick
        ticked = mesh.build_mesh_arrays(ticks, OFFSET, reports=False, digest=False, frame=FRAME)
        assert (ticked.assembly, ticked.tick_entries) == (mesh.FRAME_MESH_OPERATION, materialized)
        geometries += [_geometry(views), _geometry(ticked)]
    assert all(item == geometries[0] for item in geometries)
    reported = mesh.build_mesh_arrays(ticks, OFFSET, reports=True, digest=True, frame=FRAME)
    assert reported.digest == mesh.build_mesh_arrays(lean_results, OFFSET, reports=True, digest=True).digest != ""


def test_the_frame_entry_shares_the_assembly_and_reads_the_tick_format_it_does_not_own():
    """The two entries answer one tuple by construction (one answer builder); the reader of TICK_BUFFERS_V1 lives on the host's side of the
    extension and is pinned by a round trip against the tick crate's writer (the format is the tick's: this side never writes it)."""

    import re

    source = ROOT / "native" / "cftuv-python" / "src"
    assembly = (source / "mesh_assembly.rs").read_text(encoding="utf-8")
    frame = (source / "frame_mesh.rs").read_text(encoding="utf-8")
    body = assembly[assembly.index("pub fn mesh_assemble<"): assembly.index("pub(crate) fn assembled_answer<")]
    assert "assembled_answer(py, &slices" in body and "assembled_answer(py, &views" in frame
    assert "assemble(" not in re.sub(r"assembled_answer\(", "", frame), "the frame entry assembles only through the shared builder"
    reader = re.sub(r"//[^\n]*", "", (source / "tick_answer.rs").read_text(encoding="utf-8"))
    tests = (source / "tick_answer_tests.rs").read_text(encoding="utf-8")
    assert "to_bytes" not in reader and "DomainTickBuffers" in tests and ".to_bytes()" in tests
    assert not (ROOT / "native" / "cftuv-tick" / "src" / "tick_answer.rs").exists()


def _stale_frame(ticks, refused: str, monkeypatch, fallbacks: tuple = (), frame: tuple = FRAME) -> None:
    """The frame `frame` of `ticks` (one of them stale) is refused by name, under `refused`; nothing is rerouted (no fallback recorded but
    `fallbacks`, the operations named before the stale answer was met)."""

    from cftuv import envelope_mesh_assembly

    monkeypatch.setattr(envelope_mesh_assembly, "FALLBACKS", {})
    monkeypatch.setattr(shim, "STALE_ANSWERS", {})
    with pytest.raises(shim.TickAnswerStale, match=shim.TICK_ANSWER_STALE):
        mesh.build_mesh_arrays(ticks, OFFSET, reports=False, digest=False, frame=frame)
    assert [operation for _outcome, operation in envelope_mesh_assembly.FALLBACKS] == list(fallbacks)
    assert list(shim.STALE_ANSWERS) == [refused] and shim.STALE_ANSWERS[refused][0] == 1


def test_a_stale_kept_answer_refuses_the_frame_by_name_and_is_never_rerouted(lean_results, monkeypatch):
    """M1 (TICK_ANSWER_STALE_NAMED_V1): a kept answer of another width, of other laws, of another frame - or kept answers where no frame is
    stated - refuse the frame by name with its own journal (`STALE_ANSWERS`); the views' assembly never takes that answer, switch on or off,
    old wheel or new."""

    _native()
    import cftuv_native

    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    ticks = _as_tick_answers(lean_results)
    # a kept answer's tag is what its bytes say (a tag of another width is never kept: `TICK_ANSWER_TAG_MISMATCH`), so a stale width is the
    # frame's: answers of 0.2262 in a frame of 0.25
    wider = shim.frame_laws("0.25", *POLICY, decal_offset_text(OFFSET))
    with pytest.raises(ValueError, match="TICK_ANSWER_TAG_MISMATCH"):
        _as_tick_answers(lean_results, alpha_text="0.25")
    _stale_frame(ticks, mesh.FRAME_MESH_OPERATION, monkeypatch, frame=wider)
    stale = next(at for at, item in enumerate(lean_results) if item.is_materialized and at)
    other = _as_tick_answers([lean_results[stale]], frame_id=2)[0]
    _stale_frame([*ticks[:stale], other, *ticks[stale + 1 :]], mesh.FRAME_MESH_OPERATION, monkeypatch)  # tick answers of two frames
    item = lean_results[stale]
    laws = shim.thin_result(_native().TickAnswerV1(encode_tick_buffers(item), 1, "0.2262", *FRAME[1:4], "1/7"), item.patch_id, item.domain_id)
    _stale_frame([*ticks[:stale], laws, *ticks[stale + 1 :]], mesh.FRAME_MESH_OPERATION, monkeypatch)  # an answer of another decal offset
    with pytest.raises(shim.TickAnswerStale, match="does not state"):
        mesh.build_mesh_arrays(ticks, OFFSET, reports=False, digest=False)
    monkeypatch.setattr(cftuv_native, "FRAME_MESH_SCHEMA", 2)  # M5: an older frame entry is a named fallback, the stale answer still refused
    _stale_frame(ticks, mesh.MESH_ASSEMBLE_OPERATION, monkeypatch, (mesh.FRAME_MESH_OPERATION,), wider)
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "0")  # TICK_DOMAIN_NATIVE_DEFAULT_V1: the hook orders the tick, not the assembly of what it answered
    _stale_frame(ticks, mesh.MESH_ASSEMBLE_OPERATION, monkeypatch, (mesh.FRAME_MESH_OPERATION,), wider)
    from cftuv import envelope_mesh_assembly

    monkeypatch.setenv(envelope_mesh_assembly.MESH_ASSEMBLY_ENVIRONMENT, "PYTHON")
    _stale_frame(ticks, mesh.REFERENCE_OPERATION, monkeypatch, frame=wider)


def test_an_entry_the_frame_declines_or_a_wheel_without_the_entry_is_a_named_fallback(lean_results, monkeypatch):
    """Bytes of a kept answer that do not read never reach the frame (`thin_result` read them at the settle: `UNREADABLE`); an entry that does
    not read (the bytes case: the first test), a wheel without the entry and a wheel of another entry version (M5) are named fallbacks to the
    views' assembly with the same arrays - never a `TypeError`."""

    _native()
    from cftuv import envelope_mesh_assembly

    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    expected = _geometry(mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False))
    import cftuv_native

    ticks = _as_tick_answers(lean_results)
    for name, change in (("frame_mesh", lambda: monkeypatch.delattr(cftuv_native, "frame_mesh")),
                         ("FRAME_MESH_SCHEMA", lambda: monkeypatch.setattr(cftuv_native, "FRAME_MESH_SCHEMA", 2))):
        change()
        monkeypatch.setattr(envelope_mesh_assembly, "FALLBACKS", {})
        arrays = mesh.build_mesh_arrays(ticks, OFFSET, reports=False, digest=False, frame=FRAME)
        assert arrays.assembly == mesh.MESH_ASSEMBLE_OPERATION and _geometry(arrays) == expected, name
        assert [operation for _outcome, operation in envelope_mesh_assembly.FALLBACKS] == [mesh.FRAME_MESH_OPERATION], name
