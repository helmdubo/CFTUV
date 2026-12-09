"""FRAME_MESH_V1 (THREAD-1b, slice 1b-1): the mesh arrays of a lean drag frame in one Rust call from the answers of its domains as they arrived.

What is executable here:
* the entry answers the very tuple of `mesh_assemble` over the same views, whether a domain comes as its VIEW_BYTES_V1, as the TICK_BUFFERS_V1 of a
  tick answer or as that answer kept in Rust (`TickAnswerV1`, TICK_ANSWERS_KEPT_V1): Rust reads the view inside the tick bytes, Python never
  decodes them for the mesh;
* under `CFTUV_TICK_DOMAIN=1` the host assembles the frame by `frame_mesh` (named on the arrays), a domain the tick answered goes as its kept
  answer, the others as views; the six mesh arrays, the composition and the Blender buffers are the same bytes as `mesh_assemble`'s, switch on or off;
* a tick answer that does not read, or a wheel without the entry, is a named fallback to `mesh_assemble` with the same arrays.
(The thin results themselves - their fields, their identity with the view, a pickle - are `tests/test_native_tick_answers_kept.py`.)
Synthetic fixtures only (`quad_row_bundle`).
"""

from __future__ import annotations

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
from cftuv.envelope_tick_buffers import encode_tick_buffers  # noqa: E402
from content_fixtures import with_revision  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402

ROW = 5
OFFSET = 0.001
#: The arrays that go to Blender and the composition of the frame.
GEOMETRY = ("positions", "faces", "uvs", "face_domain", "face_owner", "seam_edges", "domains", "skipped", "domain_keys", "domain_vertex_index",
            "domain_loop_counts", "domain_tokens", "source_revision", "decal_topology_law", "weld_counters", "domain_partners", "wall_means")


def _native():
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FRAME_MESH_SCHEMA", 0) != 2 or getattr(native, "TICK_FRAME_SCHEMA", 0) != shim.TICK_FRAME_SCHEMA:
        pytest.skip("requires the frame entry with kept tick answers (FRAME_MESH_SCHEMA 2, TICK_FRAME_SCHEMA 1)")
    return native


@pytest.fixture(scope="module")
def lean_results():
    """The lean results of a warm session at a new width: materialized domains with their views as VIEW_BYTES_V1."""

    bundle = with_revision(quad_row_bundle(ROW), "row")
    controller = EnvelopeDebugSessionController()

    def press(alpha, lean):
        return run_production(controller, bundle, frozenset(range(ROW)), alpha, source_object_key="object", source_data_key="mesh", density=None,
                              workers=0, domain_pool=None, lean=lean)

    press(0.25, False)
    results = press(0.2262, True).results
    assert sum(1 for item in results if item.is_materialized) >= 3
    return results


def _as_tick_answers(results, alpha_text: str = "0.2262") -> list:
    """The same domains as the batch of a frame would answer them: the TICK_BUFFERS_V1 of each lean result kept in Rust under a frame of the run
    (`TickAnswerV1`), the result thin (`thin_result`: no Python decode)."""

    native = _native()
    frame = native.TickFrameV1(1, alpha_text, "UV_DIRECT_STRIP_V1", "SILHOUETTE_TOPOLOGY_V1", "SOURCE_FACES_CLIPPED_V1", "")
    answers = []
    for item in results:
        if not item.is_materialized:
            answers.append(item)
            continue
        answer = native.TickAnswerV1(encode_tick_buffers(item), frame)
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
        assert native.frame_mesh(kept, ids, OFFSET, law, reports, True, True, "0.2262") == expected
        mixed = [answer if number % 2 else view for number, (answer, view) in enumerate(zip(kept, ticks))]
        assert native.frame_mesh(mixed, ids, OFFSET, law, reports, True, True, "0.2262") == expected
    refusal = [item for item in lean_results if not item.is_materialized]
    from cftuv.envelope_production_result import _refusal

    no_view = encode_tick_buffers(refusal[0] if refusal else _refusal(1, "d", "UNSUPPORTED", "NOT_PORTED"))
    with pytest.raises(native.NativePortUnsupported, match="a tick answer without a view"):
        native.frame_mesh([no_view, *views[1:]], ids, OFFSET, law, False, True, True)
    with pytest.raises(native.NativePortUnsupported, match="a tick answer does not read: the tick bytes carry a tail"):
        native.frame_mesh([ticks[0] + b"\0", *views[1:]], ids, OFFSET, law, False, True, True)


def test_under_the_switch_the_frame_is_assembled_from_kept_answers_and_views_with_the_same_bytes(lean_results, monkeypatch):
    _native()
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
    off = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
    assert (off.assembly, off.tick_entries) == (mesh.MESH_ASSEMBLE_OPERATION, 0)
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    on = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
    assert (on.assembly, on.tick_entries) == (mesh.FRAME_MESH_OPERATION, 0)  # the reference's views: none came from the tick
    ticks = _as_tick_answers(lean_results)
    ticked = mesh.build_mesh_arrays(ticks, OFFSET, reports=False, digest=False, alpha_text="0.2262")
    materialized = sum(1 for item in lean_results if item.is_materialized)
    assert (ticked.assembly, ticked.tick_entries) == (mesh.FRAME_MESH_OPERATION, materialized)
    assert _geometry(on) == _geometry(off) == _geometry(ticked)
    reported = mesh.build_mesh_arrays(ticks, OFFSET, reports=True, digest=True)
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV)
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


def test_an_entry_the_frame_declines_or_a_wheel_without_the_entry_is_a_named_fallback(lean_results, monkeypatch):
    """Bytes of a kept answer that do not read never reach the frame (`thin_result` read them at the settle: `UNREADABLE`); the frame declines
    a kept answer of another run (TICK_ANSWERS_KEPT_V1) and an entry that does not read (the bytes case: the first test) by name."""

    _native()
    from cftuv import envelope_mesh_assembly

    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    expected = _geometry(mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False))
    ticks = _as_tick_answers(lean_results)
    stale = next(item for item in ticks if shim.tick_entry(item) is not None)
    answer = shim.tick_entry(stale)
    stale.__dict__[shim.TICK_ANSWER_FIELD] = type(answer)(answer.data(), _native().TickFrameV1(0, "0.25", *answer.laws[1:]))
    monkeypatch.setattr(envelope_mesh_assembly, "FALLBACKS", {})
    arrays = mesh.build_mesh_arrays(ticks, OFFSET, reports=False, digest=False)
    assert (arrays.assembly, arrays.tick_entries) == (mesh.MESH_ASSEMBLE_OPERATION, 0) and _geometry(arrays) == expected
    assert any(operation == mesh.FRAME_MESH_OPERATION for _outcome, operation in envelope_mesh_assembly.FALLBACKS)

    import cftuv_native

    monkeypatch.delattr(cftuv_native, "frame_mesh")
    monkeypatch.setattr(envelope_mesh_assembly, "FALLBACKS", {})
    arrays = mesh.build_mesh_arrays(_as_tick_answers(lean_results), OFFSET, reports=False, digest=False)
    assert arrays.assembly == mesh.MESH_ASSEMBLE_OPERATION and _geometry(arrays) == expected
    assert [operation for _outcome, operation in envelope_mesh_assembly.FALLBACKS] == [mesh.FRAME_MESH_OPERATION]
