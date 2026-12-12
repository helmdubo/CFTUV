"""Привязка резидентных доменов одного окна к ревизии и сроку жизни подготовок."""

from __future__ import annotations

import itertools
import os
import weakref
from collections import deque
from dataclasses import dataclass

from .envelope_production_result import ProductionCancelled


@dataclass(slots=True)
class Binding:
    key: str
    handle: object = None
    finalizer: object = None


class ResidentDomains:
    """Открытая подготовка живёт до вытеснения её тиковой стороны или до смены сессии."""

    def __init__(self, module, revision, generation):
        self.revision = revision
        self.native = module.EngineSessionV1(revision, generation)
        self._keys = itertools.count(1)
        self._sides = weakref.WeakKeyDictionary()
        self._evicted = deque()
        self.released = False

    def bind(self, run, batch, threads, token):
        from .envelope_tick_domain import tick_side

        if self._evicted:
            self.native.drop_v1([self._evicted.popleft() for _ in range(len(self._evicted))])
        missing = []
        for index, (item, side, entry) in enumerate(batch):
            if side is None:  # COMMIT
                side = tick_side(run, item.prepared)
            binding = self._sides.get(side)
            if binding is None:
                binding = Binding(f"{item.domain_id}/{next(self._keys)}")
                self._sides[side] = binding
                binding.finalizer = weakref.finalize(side, self._evicted.append, binding.key)
            if binding.handle is None:
                # entry may already be a standalone handle or belong to the retired generation.
                wire = entry if isinstance(entry, bytes) else side.wire
                if wire is None:
                    raise RuntimeError("ENGINE_SESSION_WIRE_UNAVAILABLE")
                missing.append((index, item, side, binding, wire))
            else:
                batch[index] = item, side, binding.handle
        if not missing:
            return
        wires = [(binding.key, wire) for _, _, _, binding, wire in missing]
        handles = self.native.open_v1(wires, threads=threads, cancel=token)
        if self.released or len(handles) != len(missing) or (run.cancel is not None and run.cancel.is_set()):
            raise ProductionCancelled("ENGINE_SESSION_OPEN_SUPERSEDED")
        for (index, item, side, binding, _), handle in zip(missing, handles):
            with side.lock:
                if self.released:
                    raise ProductionCancelled("ENGINE_SESSION_BINDING_SUPERSEDED")
                binding.handle = handle
                if not side.declined:
                    side.handle = handle
            batch[index] = item, side, handle
        if run.profile is not None:
            run.profile.add_counter("ENGINE_SESSION_OPENED", len(missing))
            run.profile.add_counter("ENGINE_SESSION_WIRE_BYTES", sum(len(wire) for _, wire in wires))

    def key_of(self, side):
        return self._sides[side].key

    def release(self):
        self.released = True
        self.native.cancel()
        for side, binding in list(self._sides.items()):
            binding.finalizer.detach()
            with side.lock:
                if side.handle is binding.handle:
                    side.handle = None
        self._sides.clear()
        self._evicted.clear()
        self.native.release()


def release_engine(controller):
    engine = getattr(controller, "width_engine", None)
    if engine is not None:
        if getattr(controller, "width_playback", None) is not None:
            from .envelope_width_playback import end

            end(controller)
        controller.width_engine = controller.drag_frame = None
        engine.release()


def bind_resident(module, run, batch, threads, token):
    if getattr(module, "ENGINE_SESSION_SCHEMA", 0) != 1 or os.environ.get("CFTUV_ENGINE_SESSION", "1") == "0":
        return None
    controller = run.controller
    if not hasattr(controller, "width_engine_generation"):
        return None
    if run.cancel is not None and run.cancel.is_set():
        raise ProductionCancelled("ENGINE_SESSION_CANCELLED")
    engine = getattr(controller, "width_engine", None)
    if not isinstance(engine, ResidentDomains) or engine.revision != run.revision:
        release_engine(controller)
        controller.width_engine_generation += 1
        engine = ResidentDomains(module, run.revision, controller.width_engine_generation)
        controller.width_engine = engine
    try:
        engine.bind(run, batch, threads, token)
    except RuntimeError as exc:
        if engine.released or (run.cancel is not None and run.cancel.is_set()):
            raise ProductionCancelled("ENGINE_SESSION_CANCELLED") from exc
        raise
    return engine


def publish_results(controller, run):
    from .envelope_commit_result import result_leases

    engine = getattr(controller, "width_engine", None)
    if engine is None:
        return
    if engine.revision != getattr(run, "revision", engine.revision):
        release_engine(controller)
        return
    if getattr(run, "frame_id", None) is None:
        return
    results = getattr(run, "results", None)
    if results is None:  # a single direct dispatch without a production scan
        results = (result for _, result in run.tick_frame.values())
    engine.native.publish_results(run.frame_id, result_leases(results))
