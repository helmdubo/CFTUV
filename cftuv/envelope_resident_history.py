"""Recover a native width session only from a verified Blender history step."""

from __future__ import annotations

import hashlib
import time
from collections import deque
from dataclasses import dataclass, field, replace

import numpy as np

from . import envelope_production_mesh as mesh
from . import envelope_resident as resident
from . import envelope_width_mesh_preview as preview
from .envelope_alpha_preview import PreviewRequestV1, PreviewUnavailable
from .envelope_engine_session import release_engine


@dataclass(frozen=True, slots=True)
class _Step:
    key: tuple
    width: float
    digest: bytes
    native: bytes
    pending: float | None = None


@dataclass(slots=True)
class _History:
    identities: tuple
    revision: str
    selected: frozenset
    # Bound the receipt log even when a slider publishes many frames per Undo.
    steps: deque = field(default_factory=lambda: deque(maxlen=512))


def _identities(source, decal):
    return (
        source.session_uid, source.data.session_uid, decal.session_uid, decal.data.session_uid,
        tuple((material.name, material.session_uid) for material in decal.data.materials),
    )


def _digest(columns, mapping):
    digest = hashlib.sha256()
    for column in columns:
        data = memoryview(column)
        digest.update(data.nbytes.to_bytes(8, "little"))
        if data.nbytes:
            digest.update(data)
    digest.update(mapping.encode("utf-8"))
    return digest.digest()


def _mapped(data):
    return mesh.HOTSPOT_MESH_PROPERTY in data.keys() or mesh.WINGS_MESH_PROPERTY in data.keys()


def _actual(decal):
    # The same immutable columns prove ownership and restore the Blender
    # history step if a later in-place write fails.
    return mesh.capture_history_mesh(decal, preview.MeshImageV1)


def _expected(sample, *, image=None):
    image = sample.image if image is None else image
    columns = (sample.positions, sample.uvs, image.face_starts, image.face_vertices,
               image.face_domain, image.face_owner, *image.edge_buffers[:3])
    if getattr(sample, "marks", None) is not None:
        columns += (b"marks", sample.marks)
    if getattr(sample, "wings", None) is not None:
        columns += (b"wings", sample.wings.encode("utf-8"))
    if getattr(sample, "segments", None) is not None:
        columns += (b"segments", sample.segments)
    return _digest(columns, getattr(sample, "mapping", "") or "")


def remember_exact(controller, decal, sample):
    """Keep proof of a completed write. Never retain a frame handle across Undo."""

    record = getattr(controller, "width_build", None)
    analysis = getattr(record, "analysis_bundle", None)
    if not isinstance(analysis, resident.HostAnalysis) or "receipt" not in sample.info:
        return
    identities = _identities(decal.parent, decal)
    if analysis.history is None:
        selected = record.selected if analysis.face is None else analysis.face.build.plan.selected
        analysis.history = _History(identities, sample.source_revision, selected)
    history = analysis.history
    if history.identities != identities or history.revision != sample.source_revision:
        return
    native = _expected(sample)
    # Wings and Hotspot transform UVs in Blender after the native write.
    actual = _expected(_actual(decal)) if _mapped(decal.data) else native
    step = _Step(sample.key, sample.alpha, actual, native)
    if step not in history.steps:
        history.steps.append(step)


def remember_confirmation(controller, width):
    """A modal Undo step can be pushed before the COMMIT timer writes its result."""

    record = getattr(controller, "width_build", None)
    history = getattr(getattr(record, "analysis_bundle", None), "history", None)
    if not isinstance(history, _History):
        return
    sample = controller.width_displayed
    owner = controller.width_mesh_owner
    frame = controller.width_mesh_preview
    if sample is None or owner is None or owner.sample is not sample or frame is None or frame.alpha != width:
        return
    try:
        decal = preview._decal_of(controller)
        if preview._mesh_problem(controller, sample, decal) or _identities(decal.parent, decal) != history.identities:
            return
        # The preview changes positions and UVs. Wings also updates seam
        # flags, while edge endpoints and corner indices stay unchanged.
        image = sample.image
        if _mapped(decal.data):
            shown = _actual(decal)
            if shown.wings is not None:
                image = replace(image, edge_buffers=(*image.edge_buffers[:2], *shown.image.edge_buffers[2:]))
        elif not sample.vertex_count and not sample.loop_count:
            shown = sample
        else:
            shown = replace(sample, positions=mesh._read(decal.data.vertices, "co", np.float32, 3),
                            uvs=mesh._read(decal.data.uv_layers[mesh.DECAL_UV_LAYER].data, "uv", np.float32, 2))
        digest = _expected(shown, image=image)
        history.steps.append(_Step(sample.key, sample.alpha, digest, b"", width))
    except Exception as exc:  # The operator has already applied its RNA edit.
        print(f"[CFTUV][WidthLive] WIDTH_HISTORY_CAPTURE_FAILED: {exc}", flush=True)


def detach(controller, *, forget=False):
    """Leave no native handles or editable target during the post-history timer delay."""

    record = controller.width_build
    analysis = getattr(record, "analysis_bundle", None)
    release_engine(controller)
    if not isinstance(analysis, resident.HostAnalysis):
        return
    controller.width_build = None if forget else replace(
        record, analysis_bundle=replace(analysis, contours=None), preview_inputs=None,
    )
    controller.width_preview = controller.width_drag_origin = controller.width_live_drag = None
    controller.width_source_check = controller.width_confirm_event = None
    controller.width_drag_active = controller.width_confirm_live = controller.width_coherent_drag = False
    preview.note_history(controller)


def _target(context, controller, record):
    from . import envelope_width_live as live
    from .envelope_kernel_backend import kernel_backend_of
    from .envelope_request_policy import stored_uv_policy

    settings = context.scene.hotspotuv_settings
    options = context.scene.hotspotuv_decal_mesh
    target = live.target_of(settings, options, record)
    if (live.target_problem(controller, target) or stored_uv_policy(options)[0] != record.uv_policy_id
            or kernel_backend_of(options) != record.kernel_backend):
        raise PreviewUnavailable("WIDTH_HISTORY_POLICY_CHANGED")
    width = float(settings.envelope_debug_alpha)
    if live.width_refusal(width):
        raise PreviewUnavailable("WIDTH_HISTORY_INVALID_WIDTH")
    return target, width


def _source(context, controller, record, target):
    import bpy

    from . import envelope_width_live as live

    history = record.analysis_bundle.history
    source = live._active_source(context)
    if history is None or source is None or source.name != record.source_name:
        raise PreviewUnavailable("WIDTH_HISTORY_NO_TARGET")
    decal = mesh.decal_for_build(source, record)
    reopened = getattr(record, "reopened", None)
    if (decal is None or decal.parent != source or decal.mode != "OBJECT" or decal.data.users != 1
            or context.active_object not in (source, decal) or bpy.data.objects.get(source.name) != source
            or (decal.get(mesh.DECAL_SOURCE_PROPERTY), decal.get(mesh.DECAL_REVISION_PROPERTY))
            not in ((source.name, history.revision), reopened)
            or _identities(source, decal) != history.identities):
        raise PreviewUnavailable("WIDTH_HISTORY_OWNERSHIP_LOST")
    if not history.identities[-1] or history.identities[-1][0][0] != target.material_name:
        raise PreviewUnavailable("WIDTH_HISTORY_MATERIAL_CHANGED")
    if live._source_digest(controller, source) != (record.mesh_digest or record.source_digest):
        raise PreviewUnavailable("WIDTH_HISTORY_SOURCE_CHANGED")
    face = record.analysis_bundle.face
    restored = None
    if reopened is not None:
        from .envelope_decal_reopen import RECIPE, _decode
        from .mesh_identity import resolve

        try:
            restored = frozenset(resolve(source, _decode(decal.get(RECIPE))["binding"]))
        except ValueError as exc:
            raise PreviewUnavailable("WIDTH_HISTORY_SELECTION_CHANGED") from exc
        if restored != history.selected:
            raise PreviewUnavailable("WIDTH_HISTORY_SELECTION_CHANGED")
    wings = None
    if face is not None:
        from .bevel_wings_blender import press_record
        from .envelope_face_source import check_face_history

        if record.selected != face.sources or history.selected != face.build.plan.selected:
            raise PreviewUnavailable("WIDTH_HISTORY_SELECTION_CHANGED")
        if decal.data.get(mesh.BEVEL_HOTSPOT_SIDE_PROPERTY) != face.build.plan.side:
            raise PreviewUnavailable("WIDTH_HISTORY_POLICY_CHANGED")
        check_face_history(context, source, face, selected_faces=restored)
        wings, _ = press_record(face.build, face.copy_patch)
    if decal.data.get(mesh.WINGS_MESH_PROPERTY) != wings:
        raise PreviewUnavailable("WIDTH_HISTORY_WINGS_CHANGED")
    if face is not None or restored is not None:
        return source, decal
    if source.mode == "EDIT":
        import bmesh

        selected = frozenset(edge.index for edge in bmesh.from_edit_mesh(source.data).edges if edge.select)
    else:
        selected = frozenset(np.flatnonzero(mesh._read(source.data.edges, "select", np.bool_)))
    if selected != record.selected or selected != history.selected:
        raise PreviewUnavailable("WIDTH_HISTORY_SELECTION_CHANGED")
    return source, decal


def _step(record, decal, target, width):
    history = record.analysis_bundle.history
    key = preview.sample_key(record, target.offset)
    if not any(step.key == key for step in history.steps):
        raise PreviewUnavailable("WIDTH_HISTORY_POLICY_CHANGED")
    stored = decal.data.get(mesh.DECAL_WIDTH_PROPERTY)
    try:
        snapshot = _actual(decal)
        digest = _expected(snapshot)
    except (AttributeError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        raise PreviewUnavailable("WIDTH_HISTORY_MESH_CHANGED") from exc
    for step in reversed(history.steps):
        if (step.width == stored and step.key == key and step.digest == digest
                and step.pending in (None, width)):
            return step, snapshot
    raise PreviewUnavailable("WIDTH_HISTORY_MESH_CHANGED")


@dataclass(slots=True)
class _Recovery:
    context: object
    record: object
    generation: int
    target: object
    step: _Step
    seconds: float
    rollback: object = None

    def current(self, controller):
        return (controller.width_build is self.record and controller.width_engine is None
                and self.generation == controller.width_engine_generation + 1)

    def valid(self, controller, alpha):
        if not self.current(controller):
            return "WIDTH_HISTORY_SUPERSEDED"
        if _target(self.context, controller, self.record) != (self.target, alpha):
            return "WIDTH_HISTORY_POLICY_CHANGED"
        _, decal = _source(self.context, controller, self.record, self.target)
        if _step(self.record, decal, self.target, alpha)[0] != self.step:
            return "WIDTH_HISTORY_MESH_CHANGED"
        return None


def _restore(context, controller, record):
    from . import envelope_width_live as live

    target, width = _target(context, controller, record)
    source, decal = _source(context, controller, record, target)
    step, snapshot = _step(record, decal, target, width)
    previous = record.analysis_bundle
    scene = context.scene
    bundle, run = resident.from_mesh(
        controller, source, sorted(record.selected), scene.hotspotuv_settings, scene.hotspotuv_decal_mesh,
        classifications=previous.classifications, face_build=None if previous.face is None else previous.face.build,
        **({"rim_cleanup": previous.rim_cleanup} if previous.rim_cleanup != "OFF" else {}),
    )
    candidate = run.resident
    engine = candidate.seed.engine
    try:
        if (bundle.source_revision != previous.source_revision or bundle.request_id != previous.request_id
                or bundle.classifications != previous.classifications or run.revision != previous.history.revision
                or bundle.face != previous.face
                or run.uv_policy_id != record.uv_policy_id or candidate.seed.width != width
                or candidate.seed.offset != target.offset):
            raise PreviewUnavailable("WIDTH_HISTORY_REQUEST_CHANGED")
        if bundle.face is not None and bundle.face.build.copy is not None:
            from .bevel_copy import copy_result
            from .envelope_resident_faces import attach

            attach(candidate, copy_result(bundle.face.build.copy, bundle.face.copy_patch, bundle.source_revision))
        job = _Recovery(context, record, engine.native.generation, target, step, run.wall_seconds)
        sample = candidate.display(step.key)
        if step.pending is None and step.width == width:
            if _expected(sample) != step.native:
                raise PreviewUnavailable("WIDTH_HISTORY_FRAME_CHANGED")
            if issue := job.valid(controller, width):
                raise PreviewUnavailable(issue)
            preview.note_accepted_display(controller, sample)
            # job.valid just rechecked the stored mesh and step. No new
            # write occurred, so the same history proof remains current.
            owner = preview.capture_ownership(controller, decal, sample, record_history=False)
            if owner is not None:
                owner.own_writes = 0  # No write. Even the first external depsgraph update invalidates the frame.
        else:
            job.rollback = snapshot
            request = PreviewRequestV1(0, width, target, time.perf_counter())
            live._apply(controller, request, job, resident.Confirmation(sample, candidate.arrays(), candidate))
        if not job.current(controller):
            raise PreviewUnavailable("WIDTH_HISTORY_SUPERSEDED")
        if controller.width_mesh_owner is None or controller.width_mesh_owner.sample is not sample:
            raise PreviewUnavailable("WIDTH_HISTORY_OWNERSHIP_LOST")
        bundle.history = previous.history
        restored = replace(record, source_object_key=source.as_pointer(), source_data_key=source.data.as_pointer(),
                           analysis_bundle=bundle, preview_inputs=bundle.contours)
        resident.publish(controller, candidate)
        controller.width_build = restored
        controller.width_target = restored.source_name
    finally:
        if controller.width_engine is not engine:
            engine.release()
            if controller.width_build is record:
                preview.note_history(controller)


def recover(context, controller, record):
    from .envelope_width_live import scheduler_of

    try:
        _restore(context, controller, record)
    except Exception as exc:
        reason = str(exc) if isinstance(exc, PreviewUnavailable) else f"WIDTH_HISTORY_RESTORE_FAILED:{type(exc).__name__}:{exc}"
        if controller.width_build is record:
            scheduler_of(controller).note_unavailable(reason)
        print(f"[CFTUV][WidthLive] {reason}", flush=True)
