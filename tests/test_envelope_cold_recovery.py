"""The same cold reply can feed a worker again or be recovered by the host."""

from collections import deque
from io import BytesIO
from pathlib import Path
import sys

import pytest

KERNEL_SRC = str(Path(__file__).resolve().parents[1] / "kernel" / "src")
if KERNEL_SRC not in sys.path:
    sys.path.insert(0, KERNEL_SRC)

from cftuv import envelope_cold_reply, envelope_domain_pool as pool_module  # noqa: E402
from cftuv import envelope_queue_pool, envelope_worker_store  # noqa: E402
from cftuv.envelope_debug_session import EnvelopeDebugSessionController  # noqa: E402
from cftuv.envelope_lazy_preparation import LazyPreparationV1  # noqa: E402
from cftuv.envelope_production_export import run_production  # noqa: E402
from cftuv.envelope_production_result import PLACEMENT_FALLBACK, PLACEMENT_WORKER  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402


class _LoopbackWorker:
    def __init__(self, index):
        self.index = index
        self.dead = False
        self.held = envelope_worker_store.PreparationLruV1()
        self.store = envelope_worker_store.PreparationStoreV1()
        self.receipts = deque()
        self.inputs = []
        self.received_bytes = 0
        self.drop_reply = False

    def send(self, frame):
        value, *_ = pool_module.read_frame_sized(BytesIO(frame))
        task = pool_module.decode_task(value)
        self.inputs.append(task)
        if not self.drop_reply:
            self.receipts.append(pool_module.serve_task(task))

    def receive(self):
        if self.drop_reply:
            raise pool_module._WorkerGone("lost while computing a ready task")
        frame = self.receipts.popleft()
        self.received_bytes += len(frame)
        return pool_module.read_frame_sized(BytesIO(frame))[0]


class _LoopbackPool:
    requested = 2

    def __init__(self, monkeypatch):
        self.monkeypatch = monkeypatch
        self.worker = _LoopbackWorker(0)
        self.owners = {}

    def run(self, tasks):
        with self.monkeypatch.context() as patch:
            patch.setattr(pool_module, "STORE", self.worker.store)
            patch.setattr(envelope_worker_store, "STORE", self.worker.store)
            transfer = pool_module._Run(self.owners, [self.worker], tasks, None)
            assert transfer.execute() is None
        self.replies = transfer.results
        self.stats = transfer.counted.stats(self.worker.received_bytes, 0.0, 0.0)
        return pool_module.DomainPoolRunV1(self.replies, 1, stats=self.stats)


@pytest.mark.parametrize("backend", ["PYTHON", "NATIVE"])
def test_a_cold_reply_survives_worker_migration_and_loss_with_its_original_blob(monkeypatch, backend):
    # This exercises the worker and its parent fallback when the full tick is bypassed.
    monkeypatch.setenv("CFTUV_COMMIT_TICK", "0")
    if backend == "NATIVE":
        native = pytest.importorskip("cftuv_native")
        codec = envelope_cold_reply.native_codec()
        if getattr(native, "PREPARED_WIRE_SCHEMA", 0) != 9 or codec is None:
            pytest.skip("requires native prepared wire and LZ4 transport")
        # Keep the synthetic domain small while exercising the compressed reply.
        monkeypatch.setattr(envelope_cold_reply, "_MIN_COLD_REPLY", 1)
        monkeypatch.setattr(pool_module, "_worker_cold_codec", codec)

    monkeypatch.setattr(envelope_queue_pool, "COVERAGE_POOL_MIN_BYTES", 0)
    bundle = quad_row_bundle(1)
    controller = EnvelopeDebugSessionController()
    pool = _LoopbackPool(monkeypatch)

    def produce(session, width, domain_pool=None):
        run = run_production(
            session, bundle, frozenset({0}), width, source_object_key="source",
            source_data_key="mesh", density=None, kernel_backend=backend,
            domain_pool=domain_pool,
        )
        result, = run.results
        assert result.is_materialized, (result.outcome, result.detail)
        return result

    references = {
        width: produce(EnvelopeDebugSessionController(), width)
        for width in (0.4, 0.5, 0.6, 0.7)
    }
    cold = produce(controller, 0.25, pool)
    reply, = pool.replies.values()
    assert cold.placement == PLACEMENT_WORKER and reply.prepared is None
    assert reply.prepared_blob and reply.prepared_key
    lazy, = controller._conveyor_preparation_cache.values()
    assert type(lazy) is LazyPreparationV1 and lazy.live is None
    assert lazy.blob is reply.prepared_blob and lazy.wire is reply.prepared_wire
    if backend == "NATIVE":
        assert lazy.wire and native.prepared_wire_decode_v1(lazy.wire) is not None
        assert pool.stats.bytes_received < len(pool_module.encode_frame(reply))
    else:
        from cftuv.envelope_prepared_wire import _module

        expected = "PREPARED_WIRE_NATIVE_UNAVAILABLE" if _module() is None else "PREPARED_WIRE_NOT_NATIVE"
        assert lazy.wire is None and reply.prepared_wire_outcome == expected

    same_worker = produce(controller, 0.4, pool)
    assert same_worker.placement == PLACEMENT_WORKER and same_worker == references[0.4]
    reused = pool.worker.inputs[-1].production
    assert reused.key == lazy.key and reused.blob is None and pool.stats.blob_hits == 1

    pool.worker = _LoopbackWorker(1)
    migrated = produce(controller, 0.5, pool)
    assert migrated.placement == PLACEMENT_WORKER and migrated == references[0.5]
    shipped = pool.worker.inputs[-1].production
    assert shipped.key == lazy.key and shipped.blob == lazy.blob
    assert pool.stats.blobs_shipped == 1 and pool.stats.blob_misses == 0
    assert controller.lazy_unpickled[0] == 0 and lazy.live is None

    pool.worker.drop_reply = True
    recovered = produce(controller, 0.6, pool)
    assert recovered.placement == PLACEMENT_FALLBACK and recovered == references[0.6]
    assert pool.worker.dead and "lost while computing" in next(iter(pool.replies.values())).error
    live, = controller._conveyor_preparation_cache.values()
    assert live is lazy.live and controller.lazy_unpickled[0] == 1
    assert controller.preparation_blobs.blob_of(live) is reply.prepared_blob
    if backend == "NATIVE":
        assert controller.preparation_blobs.tick_of(live) is lazy.tick
        assert lazy.tick.wire is reply.prepared_wire

    assert produce(controller, 0.7) == references[0.7]
    assert controller.lazy_unpickled[0] == 1
