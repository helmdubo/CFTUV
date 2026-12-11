"""Full COMMIT through the worker and its wire, compared with the eager Python answer."""

from __future__ import annotations

import io
import os
import pickle
import struct
import subprocess
import sys
from dataclasses import fields, replace
from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import pytest

KERNEL_SRC = Path(__file__).resolve().parents[1] / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

from cftuv.envelope_domain_pool import DomainTaskV1, encode_frame, read_frame, solve_task  # noqa: E402
from cftuv.envelope_production_result import PLACEMENT_WORKER, ProductionInputV1  # noqa: E402
from cftuv.envelope_production_task import produce_domain  # noqa: E402
from cftuv.envelope_production_view import build_domain_view, structure_token  # noqa: E402
from cftuv.envelope_view_bytes import encode_view  # noqa: E402
from cftuv_envelope.canonical import PENDING_SEMANTIC_DIGEST  # noqa: E402
from cftuv_envelope.codec import canonical_json_bytes  # noqa: E402
from content_fixtures import cold_domain, with_revision  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402

ROW = 5
EDGES = frozenset(range(ROW))
DEFERRED_FIELDS = {"batch", "vertex_normals", "content_digest"}


def _production_task(patch_id, lifted_corner, width, backend="PYTHON"):
    source = with_revision(quad_row_bundle(ROW, lifted_corner=lifted_corner), "commit-row")
    cold_result, prepared, _, _ = cold_domain(source, patch_id, EDGES)
    assert cold_result.is_materialized, cold_result.detail
    return DomainTaskV1(
        19, patch_id, cold_result.domain_id, None, None, width, EDGES,
        production=ProductionInputV1(pickle.dumps(prepared)), backend=backend,
    )


def _full_python(task):
    return produce_domain(
        task.patch_id, task.domain_id, pickle.loads(task.production.blob), task.alpha_text,
        uv_policy_id=task.production.uv_policy_id,
        topology_law=task.production.topology_law,
        decal_offset=task.production.decal_offset,
        backend="PYTHON",
    )


def _worker_result(task):
    sent = solve_task(task)
    received = read_frame(io.BytesIO(encode_frame(sent)))
    assert received.task_id == task.task_id
    assert received.ok, received.error
    result = received.production
    assert result.placement == PLACEMENT_WORKER and not result.lean
    return result


def _assert_full_commit(result, oracle):
    assert result.is_materialized, (result.outcome, result.detail)
    assert oracle.is_materialized, (oracle.outcome, oracle.detail)
    assert not result.lean and DEFERRED_FIELDS.isdisjoint(vars(result))

    expected_view = build_domain_view(oracle)
    assert expected_view.failure is None
    assert result.view_bytes == encode_view(expected_view, structure_token(expected_view))
    assert result.view == expected_view
    assert DEFERRED_FIELDS.isdisjoint(vars(result))

    assert result.alpha_interval == oracle.alpha_interval
    assert result.structure_digest == oracle.structure_digest
    assert result.uv_policy_id == oracle.uv_policy_id
    assert result.parametric is not None and oracle.parametric is not None
    for field in fields(oracle.parametric):
        if field.name == "memo":
            continue
        left, right = (getattr(cert, field.name) for cert in (result.parametric, oracle.parametric))
        if field.name in ("position_slopes", "loop_slopes", "vertex_limit_widths", "vertex_floor_widths"):
            assert bytes(left) == bytes(right), field.name
        elif isinstance(right, float):
            assert struct.pack("!d", left) == struct.pack("!d", right), field.name
        else:
            assert left == right, field.name

    # Read the digest first so the production reader has to thaw and seal the batch.
    expected_bytes = canonical_json_bytes(oracle.batch)
    assert result.content_digest == oracle.content_digest == sha256(expected_bytes).hexdigest()
    assert result.batch.semantic_digest == oracle.batch.semantic_digest
    assert result.batch.semantic_digest.value != PENDING_SEMANTIC_DIGEST
    assert canonical_json_bytes(result.batch) == expected_bytes
    normals = (result.normal, result.source_normal, result.vertex_normals)
    expected_normals = (oracle.normal, oracle.source_normal, oracle.vertex_normals)
    assert repr(normals) == repr(expected_normals)
    assert result == oracle


def _native_inputs(patch_id, lifted, width, *, density="1"):
    from cftuv import envelope_tick_domain as tick
    from cftuv.envelope_lazy_preparation import LazyPreparationV1
    from cftuv.envelope_prepared_wire import cold_preparation_fields
    from cftuv.envelope_production_scan import _DomainEntryV1
    from cftuv.envelope_production_task import prepare_for_production
    from cftuv.envelope_slots_pickle import dumps

    native = tick._module()
    if not hasattr(native, "tick_commit_batch_v1"):
        pytest.skip("requires the full-check native COMMIT batch")
    source = with_revision(quad_row_bundle(ROW, lifted_corner=lifted), "commit-row")
    cold, prepared, revision, request_id = cold_domain(source, patch_id, EDGES, density=density)
    assert cold.is_materialized, cold.detail
    payload = cold_preparation_fields(prepared)
    blob = dumps(prepared)
    holder = LazyPreparationV1(blob, "", payload["prepared_facts"], payload["prepared_wire"],
                               commit_material=payload["commit_material"])
    assert holder.wire and holder.commit_material
    holder.cache_key = (revision, cold.domain_id, EDGES, "policy", "native")
    request = prepared.compilation.decal_request
    item = _DomainEntryV1(patch_id, cold.domain_id, EDGES, prepared=holder,
                          inputs=(prepared.context.snapshot, request), result_key=(holder.cache_key,))
    if density is not None:
        assert request.decal_request_id.value != request_id
    options = ProductionInputV1(blob)
    run = SimpleNamespace(
        profile=None, cancel=None, controller=None, lean=False, backend="NATIVE", skeleton_backend="NATIVE",
        embedding_backend="NATIVE", density_backend="NATIVE", revision=revision, alpha_text=width,
        request_id=request_id, density=density, topology_export=None, uv_policy_id=options.uv_policy_id, topology_law=options.topology_law,
        decal_offset=options.decal_offset, frame_id=31, tick_frame={}, grid_scale_law=None,
    )
    reference = prepare_for_production(prepared.context.snapshot, prepared.compilation.decal_request, backend="PYTHON")
    oracle = produce_domain(patch_id, cold.domain_id, reference, width, backend="PYTHON")
    return run, item, oracle, cold.labels


def _native_commit(patch_id, lifted, width):
    from cftuv.envelope_commit_tick import commit_frame

    run, item, oracle, labels = _native_inputs(patch_id, lifted, width)
    assert commit_frame(run, [item]) == []
    holder, result = run.tick_frame[item.domain_id]
    assert holder is item.prepared
    assert type(result.heavy) is bytes and DEFERRED_FIELDS.isdisjoint(vars(result))
    return result, oracle, holder, labels, run.request_id


@pytest.mark.parametrize(("patch_id", "lifted", "width"), [(0, 0.0, "0.25"), (ROW - 1, 1.0, "0.4")])
def test_native_commit_matches_the_full_python_oracle(monkeypatch, patch_id, lifted, width):
    from cftuv import envelope_production_task

    monkeypatch.setenv("CFTUV_PARAMETRIC", "1")
    result, oracle, holder, _, _ = _native_commit(patch_id, lifted, width)
    holder.blob = holder.wire = holder.live = holder.commit_material = None
    monkeypatch.setenv("CFTUV_PARAMETRIC", "0")

    def forbidden(*args, **kwargs):
        pytest.fail("reading a full COMMIT ran a computation on its preparation")

    monkeypatch.setattr(envelope_production_task, "prepare_for_production", forbidden)
    monkeypatch.setattr(envelope_production_task, "produce_domain", forbidden)
    _assert_full_commit(result, oracle)


def test_warm_product_commit_uses_the_owned_rows_and_caches_them():
    from cftuv import envelope_domain_pool as pool
    from cftuv import envelope_tick_domain as tick
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController
    from cftuv.envelope_production_export import run_production

    if not hasattr(tick._module(), "tick_commit_batch_v1"):
        pytest.skip("requires the full-check native COMMIT batch")

    class ColdPool:
        requested = 2

        def run(self, tasks):
            replies = {}
            for task in tasks:
                packed = pool._packed_cold_reply(task, solve_task(task))
                assert packed.prepared_wire and packed.commit_material
                replies[task.task_id] = read_frame(io.BytesIO(encode_frame(packed)))
            return pool.DomainPoolRunV1(replies, self.requested)

    source = with_revision(quad_row_bundle(ROW), "commit-row")
    controller = EnvelopeDebugSessionController()
    press = dict(source_object_key="object", source_data_key="mesh", density=None)
    try:
        run_production(controller, source, EDGES, 0.25, workers=2, domain_pool=ColdPool(), **press)
        warm = run_production(controller, source, EDGES, 0.4, workers=0, **press)
        cached = run_production(controller, source, EDGES, 0.4, workers=0, **press)
    finally:
        pool.STORE.clear()
    assert warm.counter("TICK_COMMIT_ANSWERED") == len(warm.results) == ROW
    assert cached.counter("PRODUCTION_RESULT_CACHE_HIT") == ROW
    expected = run_production(EnvelopeDebugSessionController(), source, EDGES, 0.4, kernel_backend="PYTHON", workers=0, **press)
    assert tuple(warm.results) == tuple(expected.results) == tuple(cached.results)


def test_native_commit_refusal_returns_to_full_production():
    from cftuv.envelope_commit_tick import commit_frame

    run, item, oracle, _ = _native_inputs(0, 0.0, "0")
    assert commit_frame(run, [item]) == [item]
    assert run.tick_frame == {}
    assert oracle.outcome == "PRODUCTION_EMPTY_BATCH"


def test_native_commit_cache_relabel_and_portable_worker_pickle():
    from cftuv.envelope_content_store import ContentStoreV1, relabel_result

    result, oracle, holder, labels, request_id = _native_commit(0, 0.0, "0.25")
    store = ContentStoreV1()
    store.register_preparation("key", holder, labels)
    result = result.with_changes(labels=labels)
    store.register_result("key", ("width",), result)
    cached = store.result("key", ("width",))
    assert cached is result and cached.view_bytes and DEFERRED_FIELDS.isdisjoint(vars(cached))
    data = pickle.dumps(cached)
    assert DEFERRED_FIELDS.isdisjoint(vars(cached))
    portable = pickle.loads(data)
    assert type(portable.heavy) is bytes and DEFERRED_FIELDS.isdisjoint(vars(portable))
    moved = relabel_result(portable, "host-source:changed:commit-row", request_id, 13)
    expected = relabel_result(oracle.with_changes(labels=labels), "host-source:changed:commit-row", request_id, 13)
    assert moved == expected
    assert canonical_json_bytes(moved.batch) == canonical_json_bytes(expected.batch)

    child = """
import pickle
import sys

class WithoutWheel:
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] == 'cftuv_native':
            raise ModuleNotFoundError(fullname)
sys.meta_path.insert(0, WithoutWheel())
result = pickle.loads(sys.stdin.buffer.read())
assert result.view_bytes and result.batch and result.vertex_normals == ()
print(result.content_digest)
"""
    env = dict(os.environ, PYTHONPATH=os.pathsep.join((str(KERNEL_SRC), str(KERNEL_SRC.parents[1]))))
    process = subprocess.run([sys.executable, "-c", child], input=data, capture_output=True, env=env, check=True)
    assert process.stdout.decode().splitlines()[-1] == oracle.content_digest


def test_commit_requires_the_current_selection_request_and_material():
    from cftuv.envelope_commit_tick import commit_frame

    run, item, _, _ = _native_inputs(0, 0.0, "0.25", density="2")
    assert commit_frame(run, [item]) == []
    run.tick_frame.clear()
    request = item.inputs[1]
    other_material = replace(request, material_policy_id=type(request.material_policy_id)("other-material"))
    mismatched = replace(item, inputs=(item.inputs[0], other_material))
    assert commit_frame(run, [mismatched]) == [mismatched]
    unbound = replace(item, inputs=None)
    assert commit_frame(run, [unbound]) == [unbound]
    run.request_id = "different-global-selection"
    assert commit_frame(run, [item]) == [item]
    assert run.tick_frame == {}


def test_commit_rejects_swapped_identity_laws_or_missing_records(monkeypatch):
    from cftuv import envelope_tick_domain as tick
    from cftuv.envelope_commit_tick import commit_frame

    run, item, _, _ = _native_inputs(0, 0.0, "0.25")
    original_answers = tick._batch_answers
    wrong_run, wrong_item, _, _ = _native_inputs(ROW - 1, 1.0, "0.4")
    wrong_frame = tick._frame_of(tick._batch_module(), wrong_run)
    wrong = original_answers(tick._batch_module(), wrong_run, [(wrong_item, None, wrong_item.prepared.wire)],
                             1, wrong_frame, operation=tick._batch_module().tick_commit_batch_v1)
    assert wrong[0][4]

    for substitute in (None, b"", wrong[0][4], "wrong width", "truncated"):
        def crossed(*args, **kwargs):
            opened, answer, reason, kept, heavy = original_answers(*args, **kwargs)[0]
            if substitute == "wrong width":
                # Replace the width field of an otherwise intact row, retaining byte lengths.
                head = struct.pack("<I", 4) + b"0.25"
                assert head in heavy
                replacement = heavy.replace(head, struct.pack("<I", 4) + b"1.25", 1)
            else:
                replacement = heavy[:-1] if substitute == "truncated" else substitute
            return [(opened, answer, reason, kept, replacement)]

        monkeypatch.setattr(tick, "_batch_answers", crossed)
        assert commit_frame(run, [item]) == [item]
        assert run.tick_frame == {}


@pytest.mark.parametrize(
    ("patch_id", "lifted_corner", "width", "has_vertex_normals"),
    [(0, 0.0, "0.25", False), (ROW - 1, 1.0, "0.4", True)],
    ids=["planar", "developed"],
)
def test_commit_worker_wire_thaws_to_the_eager_python_batch(
    monkeypatch, patch_id, lifted_corner, width, has_vertex_normals,
):
    monkeypatch.setenv("CFTUV_PARAMETRIC", "1")
    task = _production_task(patch_id, lifted_corner, width)
    oracle = _full_python(task)
    assert bool(oracle.vertex_normals) is has_vertex_normals
    _assert_full_commit(_worker_result(task), oracle)


def test_commit_worker_wire_carries_the_named_empty_batch_refusal():
    task = _production_task(0, 0.0, "0")
    oracle = _full_python(task)
    result = _worker_result(task)

    assert result == oracle
    assert result.outcome == "PRODUCTION_EMPTY_BATCH"
    assert "no faces or no vertices" in result.detail
    assert not result.is_materialized and result.batch is None and result.heavy is None
    assert result.content_digest == "" and result.vertex_normals == ()
