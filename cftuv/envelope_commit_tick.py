"""Full width confirmation for domains with a frozen worker preparation."""

import os
from collections import Counter

from . import envelope_tick_domain as tick
from .envelope_kernel_backend import KERNEL_BACKEND_NATIVE, stage_orders
from .envelope_lazy_preparation import LazyPreparationV1


def _input_refusal(item, run):
    holder = item.prepared
    if holder.wire is None:
        return "MISSING_WIRE"
    if not isinstance(holder.commit_material, str) or not holder.commit_material.strip():
        return "MISSING_MATERIAL"
    if item.labeling is not None or item.reuse:
        return "RELABEL_NEEDED"
    if not item.inputs or not item.result_key or item.result_key[0] != holder.cache_key:
        return "FULL_INPUTS_MOVED"
    if holder.cache_key is None or holder.cache_key[:3] != (run.revision, item.domain_id, item.selected):
        return "PREPARATION_KEY_MOVED"
    return ""


def _declined(run, reason, count=1):
    tick._count(run.profile, tick.counter_prefix(run) + "TICK_COMMIT_" + tick.counter_of(reason).removeprefix("TICK_DOMAIN_"), count)


def commit_frame(run, ready):
    """Offer each eligible frozen preparation once. All other entries follow normal full dispatch."""
    if not ready or os.environ.get("CFTUV_COMMIT_TICK", "1") == "0":
        return ready
    frozen = [item for item in ready if type(getattr(item, "prepared", None)) is LazyPreparationV1 and item.carried is None]
    if not frozen or tick.tick_route(run):
        return ready
    batch, refusals = [], Counter()
    for item in frozen:
        reason = _input_refusal(item, run)
        if reason:
            refusals[reason] += 1
        else:
            batch.append((item, None, item.prepared.wire))
    for reason, count in refusals.items():
        _declined(run, reason, count)
    if not batch:
        return ready
    orders = stage_orders(run.backend, run.skeleton_backend, run.embedding_backend, density_backend=run.density_backend)
    if any(order != KERNEL_BACKEND_NATIVE for order in (*orders.as_arguments(), *orders.as_keywords().values())):
        _declined(run, "RUN:STAGE_ORDER", len(batch))
        return ready
    module = tick._batch_module()
    operation = getattr(module, "tick_commit_batch_v1", None)
    if operation is None:
        _declined(run, tick.ROUTE_NATIVE_UNAVAILABLE, len(batch))
        return ready
    reason = tick.policy_decline(run.uv_policy_id, run.topology_law, run.decal_offset, run.profile)
    if reason:
        _declined(run, reason, len(batch))
        return ready
    from .envelope_production_scan import _check_cancel
    from .envelope_commit_result import committed_result

    _check_cancel(run)
    frame = tick._frame_of(module, run)
    if frame is None:
        _declined(run, "RUN:COMMIT_FRAME_UNAVAILABLE", len(batch))
        return ready
    answers = tick._batch_answers(module, run, batch, tick.tick_threads(run.profile), frame, operation=operation)
    _check_cancel(run)
    if answers is None:
        _declined(run, tick.COUNTER_BATCH_RAISED, len(batch))
        return ready
    reads = tick._settled(module, run, batch, answers)
    laws = tick.frame_laws(run.alpha_text, run.uv_policy_id, run.topology_law, run.decal_offset or "")
    accepted = {}
    for index, ((item, _, _), (_, data, reason, _, heavy)) in enumerate(zip(batch, answers)):
        if data is not None:
            if data.frame_id != run.frame_id or data.laws != laws:
                _declined(run, tick.STALE_ANSWER)
                continue
            result, reason = reads[index] if reads is not None else tick._read_answer(data, item.patch_id, item.domain_id)
            if result is not None and not result.is_materialized:
                reason = "REFERENCE_REFUSAL"
            elif result is not None:
                try:
                    full = committed_result(result, item, run, heavy, frame)
                except Exception as exc:
                    reason = f"INPUT:COMMIT_RESULT: {type(exc).__name__}: {exc}"
                else:
                    accepted[item.domain_id] = (item.prepared, full)
                    continue
        _declined(run, reason or tick.UNREADABLE)
    _check_cancel(run)
    run.tick_frame.update(accepted)
    engine = getattr(getattr(run, "controller", None), "width_engine", None)
    if accepted and engine is not None and os.environ.get("CFTUV_RESIDENT_RESULTS", "1") != "0":
        engine.submitted = run.frame_id
    tick._count(run.profile, tick.counter_prefix(run) + "TICK_COMMIT_ANSWERED", len(accepted))
    return [item for item in ready if item.domain_id not in accepted]
