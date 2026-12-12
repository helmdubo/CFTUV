"""Seed a Rust playback at a complete production result, before the first move."""

import os
from dataclasses import dataclass

from .envelope_tick_domain import _module, lift_law, policy_decline, tick_route, tick_side, tick_threads
from .envelope_engine_session import bind_resident
from .envelope_production_result import ProductionCancelled


@dataclass(frozen=True, slots=True)
class FrameSeed:
    engine: object
    native: object
    layout: str
    width: float
    offset: float
    count: int

    @property
    def failures(self):
        return self.native.failures_v1()


def _prepare(run, entries, batch):
    sides = {}
    for entry in entries:
        prepared = entry.prepared
        if entry.reuse:
            from .envelope_publication import result_caches

            local = result_caches(run).content_store.find(entry.content_key)
            if local is None or (local.labeling.revision, local.labeling.patch_id) != (run.revision, entry.patch_id):
                raise ValueError("PLAYBACK_RELABEL_REQUIRED")
            prepared = local.prepared
        if prepared is None:
            inputs = entry.inputs or (entry.built_inputs[0] if entry.built_inputs else None)
            if inputs:
                prepared = run.controller.peek_conveyor_item(
                    run.revision, entry.domain_id, entry.selected, inputs[1],
                    skeleton_id=run.skeleton_id, grid_scale_law=run.grid_scale_law,
                )
        if prepared is None:
            continue
        side = tick_side(run, prepared)
        data = side.entry()
        if data is None:
            raise ValueError(side.declined or "PLAYBACK_NO_PREPARATION")
        sides[entry.patch_id] = side
        batch.append((entry, side, data))
    return sides


def _seed(module, run, entries, retries, results, offset):
    from .envelope_production_mesh import weld_law_of
    from .envelope_view_bytes import native_view_bytes

    batch = []
    main = _prepare(run, entries, batch)
    retry = {}
    for attempt, rows in retries:
        retry.update(_prepare(attempt, rows, batch))
    threads = tick_threads(run.profile)
    engine = bind_resident(module, run, batch, threads, None)
    if engine is None:
        return None

    def key(sides, patch):
        return engine.key_of(sides[patch]) if patch in sides else None

    sources = []
    for row in results:
        data = vars(row).get("view_bytes")
        if row.outcome == "MATERIALIZED" and data is None:
            data = native_view_bytes(row)
            if data is None:
                raise ValueError("PLAYBACK_VIEW_UNAVAILABLE")
        sources.append((key(main, row.patch_id), key(retry, row.patch_id), row, data))
    policy = run.uv_policy_id, run.topology_law, lift_law(), run.decal_offset or ""
    answer = module.PlaybackV1.seed_v1(engine.native, sources, float(run.alpha), float(offset), weld_law_of(results), policy, threads)
    native, layout, count = answer
    if engine.released or (run.cancel is not None and run.cancel.is_set()):
        raise ProductionCancelled("PLAYBACK_SEED_SUPERSEDED")
    return FrameSeed(engine, native, layout, float(run.alpha), float(offset), count)


def enabled():
    return os.environ.get("CFTUV_PLAYBACK") != "0" and os.environ.get("CFTUV_ENGINE_SESSION") != "0"


def capture(run, entries, retries, results, offset):
    if run.lean or offset is None or not enabled():
        return None
    if not hasattr(run.controller, "width_engine_generation") or tick_route(run):
        return None
    module = _module()
    if getattr(module, "PlaybackV1", None) is None:
        return None
    try:
        why = policy_decline(run.uv_policy_id, run.topology_law, run.decal_offset, run.profile)
        if why or run.controller.byte_check_refused_patches(run.revision):
            raise ValueError(why or "PLAYBACK_SNAPSHOT_CHECK_FAILED")
        with run.profile.measure("PLAYBACK_CAPTURE"):
            return _seed(module, run, entries, retries, results, offset)
    except ProductionCancelled:
        raise
    except Exception as exc:  # noqa: BLE001 - a preview refusal cannot invalidate a completed build
        print(f"[CFTUV][WidthLive] PLAYBACK_DECLINED {type(exc).__name__} {exc}", flush=True)
        run.profile.add_counter("PLAYBACK_DECLINED", 1)
        return None


def attach(sample, run):
    seed = getattr(run, "playback", None)
    if seed is None or sample is None:
        return
    if (sample.alpha, sample.offset, sample.layout_digest, len(sample.domains)) != (seed.width, seed.offset, seed.layout, seed.count):
        print(f"[CFTUV][WidthLive] PLAYBACK_SEED_MISMATCH {sample.alpha, sample.offset, sample.layout_digest, len(sample.domains)} vs {seed.width, seed.offset, seed.layout, seed.count}", flush=True)
        return
    sample.cache["playback"] = seed
