"""Blender adapter for immutable Rust frames. Publication stays on the UI thread."""

from __future__ import annotations

import time
from dataclasses import dataclass, replace

import numpy as np

from . import envelope_width_mesh_preview as mesh
from .envelope_alpha_preview import PreviewCancelled, PreviewUnavailable
from .envelope_production_result import REFRESH_INCREMENTAL, REFRESH_LEAN
from .envelope_width_incremental import IncrementalStateV1, incremental_enabled


@dataclass(slots=True)
class Display:
    key: tuple
    source_revision: str
    alpha: float
    layout_digest: str
    positions: object
    uvs: object
    image: object
    seed: object
    info: dict

    @property
    def vertex_count(self):
        return len(self.positions)

    @property
    def loop_count(self):
        return len(self.uvs)


@dataclass(slots=True)
class AppliedFrame:
    sample: Display
    run: object = None
    plan: object = None


def _f32(data):
    return np.frombuffer(data, dtype=np.float32)


def _i32(data):
    return np.frombuffer(data, dtype=np.int32)


def _image(info, owners, topology):
    starts, vertices, domains, seams = topology
    return mesh.MeshImageV1(_i32(starts), _i32(vertices), _i32(domains), _i32(owners),
                            _i32(seams).reshape(-1, 2), info.get("edge_buffers"), info.get("strip_groups"))


def complete_display(seed, data, key):
    _, info, positions, uvs, owners, topology = data
    image = _image(info, owners, topology)
    return Display(key, seed.engine.revision, seed.width, seed.layout,
                   _f32(positions).reshape(-1, 3), _f32(uvs).reshape(-1, 2), image, seed, info)


def _result(base, seed, data):
    handle, info, positions, uvs, owners, topology = data
    if topology is not None:
        image = _image(info, owners, topology)
    else:
        image = replace(base.image, face_owner=_i32(owners))
        # The layout digest covers the cuts, but ownership can change independently.
        if image.strip_groups is not None and not np.array_equal(image.face_owner, base.image.face_owner):
            from .hotspot_islands import face_groups, strip_border_groups

            _, corners, seams, _ = image.edge_buffers
            totals = np.diff(image.face_starts, append=len(image.face_vertices))
            groups = strip_border_groups(face_groups(image.face_domain, image.face_owner), totals,
                                         _i32(corners), np.frombuffer(seams, np.uint8))
            image = replace(image, strip_groups=groups.tobytes())
    updated = replace(seed, native=handle, layout=info["layout_digest"], width=info["alpha"], count=info["domains"])
    return AppliedFrame(Display(base.key, base.source_revision, updated.width, updated.layout,
                                _f32(positions).reshape(-1, 3), _f32(uvs).reshape(-1, 2), image, updated, info))


class NativeJob:
    """The scheduler polls a Rust job. No Python thread or bpy access in the worker."""

    def __init__(self, ticket, base, seed, event):
        self.ticket, self.base, self.seed, self.event = ticket, base, seed, event
        self.started_at = time.perf_counter()
        self.seconds = self.finished_at = 0.0
        self.context = self.value = self.error = None
        self.stopped = False

    def _poll(self, wait):
        if not self.finished_at:
            try:
                answer = self.ticket.poll_v1(wait)
                if answer is None:
                    return False
                self.value = self.decode(answer)
            except Exception as exc:  # noqa: BLE001 - named rejection through the scheduler
                self.error = str(exc)
                if "INTERNAL:TICK_DOMAIN_PANIC:" in self.error and hasattr(self.seed.engine, "failure"):
                    self.seed.engine.failure = self.error
            self.finished_at = time.perf_counter()
            self.seconds = self.finished_at - self.started_at
        return True

    @property
    def finished(self):
        return self._poll(False)

    def result(self):
        if self.stopped:
            raise PreviewCancelled("PLAYBACK_CANCELLED")
        if self.error:
            raise PreviewUnavailable(self.error)
        return self.value

    def cancel(self):
        self.stopped = True
        self.ticket.cancel()

    def join(self, timeout=None):
        if timeout is None:
            self._poll(True)
        else:
            deadline = time.perf_counter() + timeout
            while not self.finished and time.perf_counter() < deadline:
                time.sleep(0.001)


class FrameJob(NativeJob):
    drag = None

    def decode(self, answer):
        value = _result(self.base, self.seed, answer)
        if self.drag is not None:
            self.drag.exact_seconds = time.perf_counter() - self.started_at
        return value


def seed_of(base):
    return base.seed if isinstance(base, Display) else getattr(base, "cache", {}).get("playback")


class Drag:
    def __init__(self, base, seed, coherent):
        self.base, self.seed, self.coherent = base, seed, coherent
        self.offered = None
        self.serial = base.info["event"] if isinstance(base, Display) else 0
        self.moved = self.started = self.published = 0
        self.exact_seconds = None

    def discard(self):
        if self.offered is not None:
            self.offered[1].cancel()
            self.offered = None

    def advance(self, width, request, render):
        self.discard()
        order = None
        if request is not None:
            self.serial += 1
            target = request.payload
            batch = max(1, int(target.workers) // 2) if target.stream else 0
            order = (self.serial, target.stream, batch, not incremental_enabled())
        frame, job = self.seed.native.advance_v1(width, self.coherent, order, render)
        if render:
            self.moved += 1
        if job is not None:
            self.started += 1
            self.offered = request.sequence, FrameJob(job, self.base, self.seed, self.serial)
        return frame

    def take(self, request, context):
        if self.offered is None or self.offered[0] != request.sequence:
            self.advance(request.alpha, request, False)
        _, job = self.offered
        self.offered = None
        job.context = context
        job.drag = self
        return job


def current(controller):
    drag = getattr(controller, "width_playback", None)
    if drag is None or drag.base is not controller.width_displayed:
        return None
    if drag.seed.engine.released or drag.seed.engine is not controller.width_engine or getattr(drag.seed.engine, "failure", ""):
        return None
    return drag


def model_counts(controller):
    base = controller.width_displayed
    seed = seed_of(base)
    if seed and seed.engine is controller.width_engine and not seed.engine.released:
        return seed.native.model_counts_v1()
    return None


def begin(controller, offset):
    from .envelope_width_live import resolved_preview_inputs

    controller.width_playback = None
    base = getattr(controller, "width_displayed", None)
    seed = seed_of(base)
    if seed is None or seed.engine.released or seed.engine is not controller.width_engine or getattr(seed.engine, "failure", ""):
        return False
    if mesh.gpu_drag_active(controller) or seed.offset != offset or base.key != mesh.sample_key(controller.width_build, offset):
        return False
    if controller.byte_check_refused_patches(seed.engine.revision):
        return False
    live = controller.width_live_drag
    if live is None:
        from .envelope_width_contour import seed_contour

        inputs = resolved_preview_inputs(controller, controller.width_build)
        if hasattr(inputs, "lines_v1"):
            seed = replace(seed, native=seed.native.with_lines_v1(inputs))
        elif inputs is not None and (packed := seed_contour(inputs)) is not None:
            seed = replace(seed, native=seed.native.with_contour_v1(packed))
    controller.width_playback = Drag(base, seed, bool(controller.width_coherent_drag))
    mesh.log_of(controller).models += 1
    return True


def _origin(controller, base):
    if controller.width_drag_origin is None and controller.width_drag_active:
        controller.width_drag_origin = mesh.DragOriginV1(base, controller.width_model, controller.width_model_refusal,
                                                        controller.width_trust, controller.width_incremental)


def coalesce_motion(controller, log, request):
    """Only coherent resident frames can skip work on widths that cannot be published yet."""
    from .envelope_width_stream import PREEMPT_REST_SECONDS, SETTLE_PAUSE_SECONDS

    if not log.coherent or not hasattr(getattr(controller.width_build, "analysis_bundle", None), "contours"):
        return
    if log.last_step_at is None or request.requested_at - log.last_step_at >= SETTLE_PAUSE_SECONDS:
        return
    drag = current(controller)
    if drag is None or not isinstance(drag.base, Display) or drag.exact_seconds is None:
        return
    # Leave room for a complete refresh and another UI turn before the existing settle deadline.
    if drag.exact_seconds + 2 * PREEMPT_REST_SECONDS <= SETTLE_PAUSE_SECONDS:
        controller.width_live.defer_pending_stream(request, PREEMPT_REST_SECONDS)


def motion_buffers(controller, drag, width):
    scheduler = controller.width_live
    request = None
    if controller.width_drag_active and scheduler is not None and not scheduler.in_flight:
        latest = scheduler.due_stream()
        if latest is not None and latest.alpha == width:
            request = latest
    xyz, uv, summary, lines = drag.advance(width, request, True)
    _origin(controller, drag.base)
    return _f32(xyz), _f32(uv), summary, lines


def initial_contour(controller, drag, width):
    _lines(controller, drag.advance(width, None, True)[3])


def _lines(controller, lines):
    from .envelope_width_live import set_preview

    if lines is not None:
        from .envelope_width_contour import from_native

        set_preview(controller, from_native(lines), controller.width_build.source_name)
    elif controller.width_preview is not None:
        set_preview(controller, None)


def note_motion(controller, drag, width, summary, lines, started):
    _lines(controller, lines)
    live, held, patches, refusal, approximate, extrapolated, estimated, clamped, reasons, structure = summary
    if controller.width_live_drag is not None:
        controller.width_live_drag.native_structure = (width, *structure)
    log = mesh.log_of(controller)
    elapsed = time.perf_counter() - started
    log.frames += 1
    log.frame_seconds_total += elapsed
    log.frame_seconds_max = max(log.frame_seconds_max, elapsed)
    if drag.coherent:
        log.coherent_frames += 1
        log.coherent_extrapolated_max = max(log.coherent_extrapolated_max, extrapolated)
        log.coherent_estimated_max = max(log.coherent_estimated_max, estimated)
        log.coherent_standing_max = max(log.coherent_standing_max, held)
        log.coherent_reasons = tuple(reasons)
        log.coherent_clamped_max = max(log.coherent_clamped_max, clamped)
    name = refusal or (mesh.LIVE_DRAG_COHERENT_V1 if drag.coherent else mesh.PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1)
    previous = controller.width_mesh_preview
    state = mesh.PreviewMeshStateV1(width, live, held, tuple(patches[:mesh.HELD_NAMES_SHOWN]), name, elapsed,
                                    1 if previous is None else previous.serial + 1, approximate=approximate,
                                    extrapolated=extrapolated, estimated=estimated, clamped=clamped)
    controller.width_mesh_preview = state
    return state


def _note(log, request, job, info, same, applying):
    from .envelope_width_stream import EVENT_EXACT

    log.layout_changes += int(not same)
    log.native_structure = (request.alpha, *info["structure_as_of"])
    for field, group in (("deferred", log.deferred), ("reason", log.full_ticks), ("spliced", log.spliced), ("fallback", log.fallbacks)):
        if info[field]:
            log.count(group, info[field])
    for name, count in info["checks"].items():
        log.verify_domains += count
        log.verify_outcomes[name] = log.verify_outcomes.get(name, 0) + count
    log.structure_changes += info["checks"].get("STRUCTURE_CHANGED", 0)
    log.weld_changes += int("WELD_CHANGED" in (info["spliced"] or info["fallback"]))
    log.events.append((EVENT_EXACT, request.sequence, request.alpha, time.perf_counter(), request.requested_at,
                       job.started_at, job.finished_at, applying))
    if log.cursor is None or log.cursor == request.alpha:
        log.exact_at_cursor += 1
    else:
        log.exact_nearest += 1
        log.reframes += 1


def valid(controller, request, job):
    drag = current(controller)
    if drag is None or job.base is not drag.base or job.seed is not drag.seed:
        return "PLAYBACK_BASE_CHANGED"
    if getattr(job.seed.engine.native, "generation", None) != getattr(controller, "width_engine_generation", None):
        return "WIDTH_GENERATION_CHANGED"
    if job.value is None or job.value.sample.info["event"] != job.event or job.value.sample.alpha != request.alpha:
        return "PLAYBACK_EVENT_CHANGED"
    if controller.byte_check_refused_patches(job.seed.engine.revision):
        return "PLAYBACK_SNAPSHOT_CHECK_FAILED"
    return None


def apply(controller, request, job, value):
    import bpy
    from .envelope_width_live import set_preview, tag_view3d_redraw, width_event_preview

    applying = time.perf_counter()
    issue = valid(controller, request, job)
    if issue:
        raise PreviewUnavailable(issue)
    drag = current(controller)
    sample = value.sample
    info = sample.info
    same = mesh.same_layout_of(drag.base, sample)
    stream = controller.width_live_drag if request.payload.stream else None
    pointer = stream.cursor if stream and stream.cursor != request.alpha else None
    reason = mesh.lean_exact_now(controller, value, reframe_to=pointer)
    if reason:
        raise PreviewUnavailable(reason)
    controller.width_displayed = drag.base = sample
    drag.seed = sample.seed
    drag.published += 1
    controller.width_model = controller.width_trust = controller.width_coherent = None
    controller.width_incremental = IncrementalStateV1(*info["verification"])
    log = mesh.log_of(controller)
    log.lean_frames += 1
    log.lean_rebuilds += int(not same)
    log.lean_frame_seconds_total += time.perf_counter() - applying
    for name, count in info["trust_events"].items():
        log.trust_events[name] = log.trust_events.get(name, 0) + count
    if info["reason"]:
        log.incremental_full[info["reason"]] = log.incremental_full.get(info["reason"], 0) + 1
        grade, live, held = REFRESH_LEAN, info["domains"], 0
    else:
        grade, live, held = REFRESH_INCREMENTAL, info["served"], info["recomputed"]
        log.incremental_ticks += 1
        log.incremental_served += live
        log.incremental_recomputed += held
        log.incremental_composite += int(not info["fallback"])
        log.incremental_edge += int(info["edge"])
    previous = controller.width_mesh_preview
    controller.width_mesh_preview = mesh.PreviewMeshStateV1(sample.alpha, live, held, (), grade, time.perf_counter() - applying,
                                                          1 if previous is None else previous.serial + 1)
    settings = getattr(bpy.context.scene, "hotspotuv_decal_mesh", None)
    if settings is not None:
        settings.status = (
            f"{grade}: exact geometry at width {sample.alpha:.4g} (the commit follows on confirm)" if grade == REFRESH_LEAN else
            f"{grade}: {info['served']} certified, {info['recomputed']} recomputed at {sample.alpha:.4g}"
        )
        settings.timing = f"{grade} | Rust FrameUpdate {job.seconds * 1000:.1f} ms"
    if stream:
        _note(stream, request, job, info, same, applying)
    if pointer is not None:
        width_event_preview(controller, pointer, sample.seed.offset, owners=sample.image.face_owner if same else None)
    elif controller.width_preview is not None:
        set_preview(controller, None)
    tag_view3d_redraw()


def end(controller):
    drag = getattr(controller, "width_playback", None)
    if drag is not None:
        drag.discard()
        controller.width_playback = None
        controller.width_playback_stats = (drag.moved, drag.started, drag.published)
