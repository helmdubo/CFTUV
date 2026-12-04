"""Native preparations are owned by a worker until eviction or process loss."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from cftuv import envelope_domain_pool as pool
from cftuv.envelope_production_result import ProductionInputV1
from cftuv.envelope_worker_store import PreparationLruV1


def tasks():
    return [
        pool.DomainTaskV1(i, i, str(i), None, None, "0.25", frozenset(), backend="NATIVE",
                          affinity=f"domain{i}", production=ProductionInputV1(bytes(size), key=f"k{i}"))
        for i, size in enumerate((9000, 8000, 300, 200))
    ]


def workers(*held):
    lanes = []
    for i, keys in enumerate(held):
        store = PreparationLruV1()
        for key in keys:
            store.add(key, 1)
        lanes.append(SimpleNamespace(index=i, held=store, dead=False, send=lambda frame: None))
    return lanes


def test_first_round_matches_live_owners_even_when_last_worker_is_stale():
    items = pool.order_by_cost(tasks())
    lanes = workers(("k1",), ("k0",))
    old = {"domain0": 0, "domain1": 1}
    slots, _ = pool.plan_resident_round(items, lanes, old)
    assert slots == {0: 1, 1: 0}
    counted = pool._PoolCounter()
    for i, rank in slots.items():
        task, frame = items[rank]
        kind = pool._ship(lanes[i], task, frame, counted)
        assert not pool._needs_the_blob(lanes[i], task, kind, pool.DomainTaskResultV1(task.task_id), counted)
    stats = counted.stats(0, 0, 0)
    assert (stats.blob_hits, stats.blobs_shipped, stats.blob_bytes_shipped) == (2, 0, 0)
    assert pool.plan_resident_round(items, workers(("k0", "k1"), ("k0",)), old)[0] == {1: 0, 0: 1}


def test_a_conflicting_heavy_head_stays_for_its_owner_only_while_other_work_is_local():
    lanes = workers(("k0", "k1"), ("k2", "k3"))
    run = pool._Run({}, lanes, tasks(), None)
    assert {i: task.task_id for i, (task, _) in run.started.items()} == {0: 0, 1: 2}
    assert run.pending.take(lanes[1])[0].task_id == 3
    assert run.pending.take(lanes[1])[0].task_id == 1  # no local work left, take immediately
    assert run.pending.take(lanes[0]) is None
    items = pool.order_by_cost(tasks())
    for evicted in (False, True):
        lanes = workers(("k0",), ("k2",))
        if evicted:
            lanes[0].held.discard("k0")
        else:
            lanes[0].dead = True
        pending = pool._PendingTasks(items, 1.0, resident_workers=lanes)
        assert pending.take(lanes[1])[0].task_id == 0


@pytest.mark.parametrize("variant", ("carried", "no-key", "no-blob", "python", "cold"))
def test_mixed_or_nonresident_batches_keep_existing_placement(variant):
    batch = tasks()
    first = batch[0]
    if variant == "cold":
        batch[0] = replace(first, production=None)
    elif variant == "python":
        batch[0] = replace(first, backend="PYTHON")
    else:
        changed = {"carried": {"carried": True}, "no-key": {"key": ""}, "no-blob": {"blob": None}}[variant]
        batch[0] = replace(first, production=replace(first.production, **changed))
    ordered = pool.order_by_cost(batch)
    lanes = workers(("k1",), ("k0",))
    old = {"domain0": 0, "domain1": 1}
    planned, resident = pool.plan_resident_round(ordered, lanes, old)
    assert resident == ()
    assert planned == pool.plan_first_round(ordered, [0, 1], old)
