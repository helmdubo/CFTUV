"""FRAME_MESH_V1 (THREAD-1b, slice 1b-1): the mesh arrays of a lean drag frame in one Rust call from the answers of its domains as they arrived.

What is executable here:
* the entry answers the very tuple of `mesh_assemble` over the same views, whether a domain comes as its VIEW_BYTES_V1 or as the TICK_BUFFERS_V1 of a
  tick answer (Rust reads the view inside the tick bytes; Python never decodes them for the mesh);
* under `CFTUV_TICK_DOMAIN=1` the host assembles the frame by `frame_mesh` (named on the arrays), a domain the tick answered goes as its raw tick
  bytes, the others as views; the six mesh arrays, the composition and the Blender buffers are the same bytes as `mesh_assemble`'s, switch on or off;
* a result keeps its tick bytes only together with the view they were decoded into: a path that replaced or dropped the view (a rebase, a relabel,
  a changed view input) breaks the identity and the frame takes the view, never a stale tick answer; the identity survives a pickle;
* a tick answer that does not read, or a wheel without the entry, is a named fallback to `mesh_assemble` with the same arrays.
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
from cftuv.envelope_tick_buffers import decode_tick_buffers, encode_tick_buffers  # noqa: E402
from content_fixtures import with_revision  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402

ROW = 5
OFFSET = 0.001
#: The arrays that go to Blender and the composition of the frame.
GEOMETRY = ("positions", "faces", "uvs", "face_domain", "face_owner", "seam_edges", "domains", "skipped", "domain_keys", "domain_vertex_index",
            "domain_loop_counts", "domain_tokens", "source_revision", "decal_topology_law", "weld_counters", "domain_partners", "wall_means")


def _native():
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FRAME_MESH_SCHEMA", 0) != 1:
        pytest.skip("requires the frame entry (FRAME_MESH_SCHEMA 1)")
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


def _as_tick_answers(results) -> list:
    """The same domains as the native tick would answer them: the TICK_BUFFERS_V1 of each lean result, decoded as the shim decodes them, the raw
    bytes kept beside (`keep_tick_answer`)."""

    answers = []
    for item in results:
        if not item.is_materialized:
            answers.append(item)
            continue
        data = encode_tick_buffers(item)
        decoded = decode_tick_buffers(data, item.patch_id, item.domain_id)
        decoded.__dict__["uv_policy_id"] = item.uv_policy_id
        shim.keep_tick_answer(decoded, data)
        answers.append(decoded)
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
    refusal = [item for item in lean_results if not item.is_materialized]
    from cftuv.envelope_production_result import _refusal

    no_view = encode_tick_buffers(refusal[0] if refusal else _refusal(1, "d", "UNSUPPORTED", "NOT_PORTED"))
    with pytest.raises(native.NativePortUnsupported, match="a tick answer without a view"):
        native.frame_mesh([no_view, *views[1:]], ids, OFFSET, law, False, True, True)
    with pytest.raises(native.NativePortUnsupported, match="a tick answer does not read: the tick bytes carry a tail"):
        native.frame_mesh([ticks[0] + b"\0", *views[1:]], ids, OFFSET, law, False, True, True)


def test_under_the_switch_the_frame_is_assembled_from_tick_bytes_and_views_with_the_same_bytes(lean_results, monkeypatch):
    _native()
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV, raising=False)
    off = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
    assert (off.assembly, off.tick_entries) == (mesh.MESH_ASSEMBLE_OPERATION, 0)
    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    on = mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False)
    assert (on.assembly, on.tick_entries) == (mesh.FRAME_MESH_OPERATION, 0)  # the reference's views: none came from the tick
    ticks = _as_tick_answers(lean_results)
    ticked = mesh.build_mesh_arrays(ticks, OFFSET, reports=False, digest=False)
    materialized = sum(1 for item in lean_results if item.is_materialized)
    assert (ticked.assembly, ticked.tick_entries) == (mesh.FRAME_MESH_OPERATION, materialized)
    assert _geometry(on) == _geometry(off) == _geometry(ticked)
    reported = mesh.build_mesh_arrays(ticks, OFFSET, reports=True, digest=True)
    monkeypatch.delenv(shim.TICK_DOMAIN_ENV)
    assert reported.digest == mesh.build_mesh_arrays(lean_results, OFFSET, reports=True, digest=True).digest != ""


def test_a_result_keeps_its_tick_bytes_only_with_the_view_they_were_decoded_into(lean_results):
    item = next(item for item in lean_results if item.is_materialized)
    data = encode_tick_buffers(item)
    decoded = decode_tick_buffers(data, item.patch_id, item.domain_id)
    assert shim.tick_entry(decoded) is None
    shim.keep_tick_answer(decoded, data)
    assert shim.tick_entry(decoded) is data
    # a pickle keeps the identity (one object pickled once), so a result that crossed a pipe still answers its tick bytes
    back = pickle.loads(pickle.dumps(decoded, protocol=5))
    assert shim.tick_entry(back) == data and back.__dict__["view_bytes"] is back.__dict__[shim.TICK_ANSWER_FIELD][1]
    # a changed view input drops the view: the tick bytes are not taken any more
    moved = decoded.with_changes(patch_id=decoded.patch_id + 100)
    assert "view_bytes" not in moved.__dict__ and shim.tick_entry(moved) is None
    # a view replaced by another object (a relabel writes new bytes): the old tick answer is not the view any more
    relabeled = decoded.with_changes(detail=decoded.detail)
    relabeled.__dict__["view_bytes"] = bytes(bytearray(decoded.view_bytes))
    assert shim.tick_entry(relabeled) is None
    # a refusal or a non-bytes answer keeps nothing
    refusal = next((other for other in lean_results if not other.is_materialized), None)
    if refusal is not None:
        shim.keep_tick_answer(refusal, encode_tick_buffers(refusal))
        assert shim.TICK_ANSWER_FIELD not in refusal.__dict__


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


def test_a_tick_answer_that_does_not_read_or_a_wheel_without_the_entry_is_a_named_fallback(lean_results, monkeypatch):
    _native()
    from cftuv import envelope_mesh_assembly

    monkeypatch.setenv(shim.TICK_DOMAIN_ENV, "1")
    expected = _geometry(mesh.build_mesh_arrays(lean_results, OFFSET, reports=False, digest=False))
    ticks = _as_tick_answers(lean_results)
    broken = next(item for item in ticks if shim.tick_entry(item) is not None)
    data, view = broken.__dict__[shim.TICK_ANSWER_FIELD]
    broken.__dict__[shim.TICK_ANSWER_FIELD] = (data + b"\0", view)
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
