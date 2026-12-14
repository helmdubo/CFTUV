"""Blender lifetime and publication of complete native frames."""

from __future__ import annotations

import os
import time
from contextlib import contextmanager
from dataclasses import dataclass, replace

from . import envelope_tick_domain as tick
from . import envelope_width_playback as playback
from .envelope_alpha_preview import PreviewUnavailable
from .envelope_playback_seed import FrameSeed, enabled


def reference_reason(backend):
    if backend != "NATIVE":
        return "REFERENCE_REQUESTED"
    if not enabled() or os.environ.get("CFTUV_RESIDENT") == "0":
        return "RESIDENT_DISABLED"
    if not hasattr(getattr(tick._module(), "PlaybackV1", None), "from_mesh_v1"):
        return "NATIVE_SESSION_UNAVAILABLE"
    return ""


def direct(backend):
    return not reference_reason(backend)


@dataclass(slots=True)
class Session:
    native: object
    revision: str
    weld: tuple
    threads: int
    released: bool = False
    committed: object = None
    failure: str = ""
    bevel_copy: object = None

    def release(self):
        self.released = True
        self.committed = self.bevel_copy = None
        self.native.release()


@dataclass(slots=True)
class Complete:
    seed: FrameSeed
    answer: tuple

    def arrays(self):
        from .envelope_production_mesh import resident_mesh_arrays

        arrays = resident_mesh_arrays(self.answer, self.seed.offset, self.seed.engine.weld, revision=self.seed.engine.revision)
        if getattr(self.seed.engine, "bevel_copy", None) is not None:
            from .envelope_resident_faces import complete_arrays

            return complete_arrays(self, arrays)
        return arrays

    def display(self, key):
        return playback.complete_display(self.seed, self.answer, key)

    def rim_status(self):
        info = self.answer[1]
        return f" | Rim: {info['rim_removed']} vertices removed" if "rim_removed" in info else ""

    def lines(self):
        from .envelope_scan_memo import patch_domain_id
        from .envelope_stretch_lines import format_stretches, stretch_rows

        info = self.answer[1]
        yield (f"[CFTUV][Production] Rust session {self.seed.engine.native.session_id}, "
               f"{self.seed.engine.threads} threads, {info['domains']} materialized, {info['failure_count']} refused")
        if "bevel_turns" in info:
            yield f"[CFTUV][BevelFaces] BEVEL_JUNCTION_DIRECT_TRIANGLE={info['bevel_turns']}"
        if "rim_removed" in info:
            yield f"[CFTUV][Rim] RIM_NODE_REMOVED={info['rim_removed']} kept={info['rim_kept']}"
        for name, patches in info["diagnostics"].items():
            shown = sorted(set(patches))
            tail = ", ".join(str(item) for item in shown[:12])
            more = f", ... (+{len(shown) - 12})" if len(shown) > 12 else ""
            yield f"[CFTUV][Production] DIAGNOSTIC {name}: {len(patches)} in {len(shown)} domains (patch {tail}{more})"
        yield from format_stretches(stretch_rows(
            (patch, patch_domain_id(self.seed.engine.revision, patch), line)
            for patch, line in info.get("stretches", ())
        ))
        for budget, count in sorted(info["budgets"].items()):
            yield f"[CFTUV][Production] CHORD: budget {budget / 1e6:.4f} mm in effect on {count} domains"


@contextmanager
def _cold_token(cancel):
    from .envelope_production_result import ProductionCancelled

    if cancel is None:
        yield None
        return
    flag = tick._module().TickCancelV1()
    cancel.link(flag)
    try:
        yield flag
    except RuntimeError as exc:
        if flag.is_set() and str(exc).startswith("RUN:COLD_CANCELLED"):
            raise ProductionCancelled("RUN:COLD_CANCELLED") from exc
        raise
    finally:
        cancel.unlink(flag)


def cold(run, offset, started):
    from .envelope_analysis_packet import analysis_packet, request_facts
    from .envelope_production_export import ProductionRunV1
    from .envelope_production_mesh import WELD_LAW, WELD_LAW_MEAN_LEVEL, ENVELOPE_UV_POLICY_DIRECT_STRIP
    from .envelope_production_result import ProductionCancelled

    controller = run.controller
    generation = controller.width_engine_generation + 1
    threads = tick.tick_threads(run.profile)
    selected = []
    with run.profile.measure("RESIDENT_ANALYSIS_PACKET"):
        packet = analysis_packet(run, selected)
        facts = request_facts(run)
    policy = run.uv_policy_id, run.topology_law, tick.lift_law(), run.decal_offset or ""
    weld = WELD_LAW_MEAN_LEVEL if run.uv_policy_id == ENVELOPE_UV_POLICY_DIRECT_STRIP else WELD_LAW
    if run.cancel is not None and run.cancel.is_set():
        raise ProductionCancelled("RUN:COLD_CANCELLED")
    linked = run.cancel if hasattr(run.cancel, "link") else None
    with run.profile.measure("RESIDENT_COLD"), _cold_token(linked) as flag:
        native, answer = tick._module().PlaybackV1.cold_v1(packet, facts, policy, offset, weld, threads, generation, flag)
    if controller.width_engine_generation + 1 != generation or (run.cancel is not None and run.cancel.is_set()):
        native.release()
        raise ProductionCancelled("RUN:COLD_SUPERSEDED")
    engine = Session(native, run.revision, weld, threads)
    handle, info = answer[:2]
    seed = FrameSeed(engine, handle, info["layout_digest"], info["alpha"], offset, info["domains"])
    for name, value in info.get("conveyor", {}).items():
        run.profile.set_counter(name, value)
    run.profile.set_counter("RESIDENT_INPUT_BYTES", sum(map(len, packet)))
    run.profile.set_counter("RESIDENT_THREADS", threads)
    run.profile.set_counter("RESIDENT_PATCHES", len(selected))
    return ProductionRunV1(
        results=(), resident=Complete(seed, answer), revision=run.revision, cold=True, profile=run.profile.snapshot(),
        wall_seconds=time.perf_counter() - started, selected_by_patch=tuple(selected), kernel_backend=run.backend,
        skeleton_backend=run.skeleton_backend, embedding_backend=run.embedding_backend, density_backend=run.density_backend,
        uv_policy_id=run.uv_policy_id, decal_offset=run.decal_offset, topology_law=run.topology_law,
    )


def publish(controller, candidate):
    from .envelope_engine_session import release_engine

    engine = candidate.seed.engine
    if engine is not controller.width_engine:
        release_engine(controller)
        controller.width_engine_generation = engine.native.generation
        controller.width_engine = engine


@dataclass(slots=True)
class Confirmation:
    sample: playback.Display
    arrays: object
    resident: Complete
    run: object = None
    plan: object = None


class CommitJob(playback.NativeJob):
    def decode(self, answer):
        info = answer[1]
        if info["event"] != self.event or info["reason"] != "COMMIT":
            raise PreviewUnavailable("PLAYBACK_EVENT_CHANGED")
        seed = replace(self.seed, native=answer[0], width=info["alpha"], layout=info["layout_digest"], count=info["domains"], offset=self.offset)
        candidate = Complete(seed, answer)
        return Confirmation(candidate.display(self.key), candidate.arrays(), candidate)

    def valid(self, controller, alpha):
        engine = self.seed.engine
        if engine is not controller.width_engine or engine.released or engine.native.generation != controller.width_engine_generation:
            return "WIDTH_GENERATION_CHANGED"
        if self.displayed is not controller.width_displayed or self.owner is not controller.width_mesh_owner:
            return "WIDTH_DISPLAY_CHANGED"
        if self.error:
            return None
        if self.value is None or self.value.sample.alpha != alpha:
            return "PLAYBACK_EVENT_CHANGED"
        return None


def commit(controller, alpha, key, context):
    base = controller.width_displayed
    if base is None:
        base = getattr(controller.width_engine, "committed", None)
    seed = playback.seed_of(base)
    if not isinstance(getattr(seed, "engine", None), Session):
        return None
    if seed.engine.released or seed.engine is not controller.width_engine:
        raise PreviewUnavailable("WIDTH_GENERATION_CHANGED")
    if seed.engine.failure:
        raise PreviewUnavailable(seed.engine.failure)
    from .envelope_content_key import decal_offset_text

    event = base.info["event"] + 1
    offset = float(key[-2])
    rim = getattr(getattr(context.record, "analysis_bundle", None), "rim_cleanup", "OFF")
    options = {"rim_cleanup": rim} if rim != "OFF" else {}
    if base.key != key:
        from .envelope_width_mesh_preview import sample_key

        if base.key != sample_key(context.record, seed.offset):
            raise PreviewUnavailable("WIDTH_POLICY_CHANGED")
        ticket = seed.native.commit_v1(event, alpha, (offset, decal_offset_text(offset) or ""), **options)
    else:
        ticket = seed.native.commit_v1(event, alpha, **options)
    job = CommitJob(ticket, base, seed, event)
    job.key, job.offset, job.owner = key, offset, controller.width_mesh_owner
    job.displayed = controller.width_displayed
    job.context = context
    return job


@dataclass(slots=True)
class HostAnalysis:
    source_revision: object
    contours: object
    request_id: str
    classifications: tuple = ()
    history: object = None
    face: object = None
    rim_cleanup: str = "OFF"
    legacy_output: tuple | None = None

    @property
    def patch_graph(self):
        return self.face.patch_graph

    @property
    def patch_surface(self):
        return self.face.patch_surface


def from_mesh(controller, source_obj, selected, settings, mesh_settings, *, classifications=None, face_build=None,
              cancel=None, rim_cleanup="OFF", cover_cuts=False):
    from .analysis_source_buffers import read_source_buffers
    from .bevel_faces import STRIP_BOUNDARIES
    from .envelope_content_key import decal_offset_text, preparation_identity
    from .envelope_debug_profile import EnvelopeDebugProfileBuilderV1
    from .envelope_production_export import ProductionRunV1
    from .envelope_production_mesh import WELD_LAW, WELD_LAW_MEAN_LEVEL, ENVELOPE_UV_POLICY_DIRECT_STRIP
    from .envelope_production_result import PRODUCTION_BUILD_KIND, PRODUCTION_TOPOLOGY_LAW
    from .envelope_request_policy import (
        envelope_dissolve_uv_slide, envelope_stretch_budget, normalize_envelope_fan_density, stored_uv_policy,
    )
    from .surface_ir import SourceRevision

    def ratio(value):
        return None if value is None else (value.numerator, value.denominator)

    controller.quiesce_preview("Build Decal Mesh")
    started = time.perf_counter()
    generation = controller.width_engine_generation + 1
    profile = EnvelopeDebugProfileBuilderV1(source_obj.name, PRODUCTION_BUILD_KIND)
    with profile.measure("RESIDENT_SOURCE_READ"):
        mesh = getattr(face_build, "buffers", None) or read_source_buffers(source_obj)
        data = tuple(column.tobytes() for column in (
            mesh.positions, mesh.edge_vertices, mesh.edge_seams, mesh.loop_vertices, mesh.face_starts, mesh.face_sizes,
        ))
    threads = tick.tick_threads(profile)
    offset = float(mesh_settings.offset)
    uv = stored_uv_policy(mesh_settings)[0]
    offset_text = decal_offset_text(offset)
    policy = uv, PRODUCTION_TOPOLOGY_LAW, tick.lift_law(), offset_text or ""
    refusal = tick.policy_decline(uv, PRODUCTION_TOPOLOGY_LAW, offset_text, profile)
    if refusal:
        raise PreviewUnavailable(refusal)
    weld = WELD_LAW_MEAN_LEVEL if uv == ENVELOPE_UV_POLICY_DIRECT_STRIP else WELD_LAW
    orders = ("NATIVE",) * 4
    facts = (
        repr(preparation_identity(orders)), orders, str(float(settings.envelope_debug_alpha)),
        normalize_envelope_fan_density(settings.envelope_debug_fan_density),
        ratio(envelope_stretch_budget(settings.envelope_debug_max_stretch)), None,
        ratio(envelope_dissolve_uv_slide(settings.envelope_debug_dissolve_uv_tolerance)),
    )
    depths = []

    def classify(pending):
        if classifications is not None:
            saved = dict(classifications)
            if sorted(saved) != sorted(row[0] for row in pending):
                raise PreviewUnavailable("WIDTH_LOOP_CLASSIFICATION_CHANGED")
            values = [saved[row[0]] for row in pending]
        else:
            values = _classify(source_obj, pending)
        depths.extend((row[0], tuple(value)) for row, value in zip(pending, values, strict=True))
        return values

    options = {}
    if rim_cleanup != "OFF":
        if (face_build is not None and face_build.plan.side != STRIP_BOUNDARIES) or uv != ENVELOPE_UV_POLICY_DIRECT_STRIP:
            raise PreviewUnavailable("RIM_REQUIRES_EDGE_STRIP")
        options["rim_cleanup"] = rim_cleanup
    if face_build is not None:
        plan = face_build.plan
        options["face"] = plan.native_side, sorted(plan.cut_edges)
        if cover_cuts:
            from .bevel_native import passive_cuts

            def read_cuts(_patch, faces):
                # The first scope was rejected. The new scope may need no conformal callback.
                depths.clear()
                return sorted(passive_cuts(source_obj, plan, set(faces)))

            options["cover_cuts"] = read_cuts
        if plan.side != STRIP_BOUNDARIES:
            options["scope"] = plan.scope
        elif plan.split is not None:
            topology = plan.split.topology
            options["strip_turns"] = topology.opened, topology.bisected
        selected = sorted(plan.outward_sources)
    with profile.measure("RESIDENT_COLD"), _cold_token(cancel) as flag:
        native, answer, contours, metadata = tick._module().PlaybackV1.from_mesh_v1(
            mesh.source_name, data, selected, facts, policy, offset, weld, threads, generation,
            classify=classify, cancel=flag, **options,
        )
    if controller.width_engine_generation + 1 != generation or (cancel is not None and cancel.is_set()):
        native.release()
        raise PreviewUnavailable("RUN:COLD_SUPERSEDED")
    digest, request_id, added, completed = metadata
    bundle = HostAnalysis(SourceRevision(mesh.source_name, digest), contours, request_id, tuple(depths), rim_cleanup=rim_cleanup)
    if face_build is not None:
        from .envelope_face_source import host_meta

        try:
            if retry := answer[1].get("cover_retry"):
                face_build = face_build.with_cuts(retry[1])
            if bundle.source_revision != face_build.revision:
                raise PreviewUnavailable("BEVEL_SOURCE_REVISION_CHANGED")
            bundle.face = host_meta(face_build, answer[1].pop("faces"))
            if retry and bundle.face.sources != face_build.plan.outward_sources:
                raise PreviewUnavailable("BEVEL_COVER_VIRTUAL_SEAMS_REFUSED: sources changed")
        except Exception:
            native.release()
            raise
    engine = Session(native, native.source_revision, weld, threads)
    handle, info = answer[:2]
    seed = FrameSeed(engine, handle, info["layout_digest"], info["alpha"], offset, info["domains"])
    for name, value in info.get("conveyor", {}).items():
        profile.set_counter(name, value)
    profile.set_counter("SELECTION_COMPLETED_CHAINS", completed)
    profile.set_counter("SELECTION_COMPLETED_EDGES", added)
    profile.set_counter("RESIDENT_INPUT_BYTES", sum(map(len, data)))
    profile.set_counter("RESIDENT_THREADS", threads)
    profile.set_counter("RESIDENT_PATCHES", info["domains"] + info["failure_count"])
    run = ProductionRunV1(
        results=(), resident=Complete(seed, answer), revision=engine.revision, cold=True, profile=profile.snapshot(),
        wall_seconds=time.perf_counter() - started, kernel_backend=orders[0], skeleton_backend=orders[1],
        embedding_backend=orders[2], density_backend=orders[3], uv_policy_id=uv, decal_offset=offset_text, topology_law=policy[1],
    )
    return bundle, run


def _classify(source, pending):
    import bmesh
    from mathutils import Vector
    from .analysis_classification import _classify_multi_loop_patches_via_uv
    from .analysis_records import _RawBoundaryLoop, _RawPatchBoundaryData

    if source.mode != "EDIT":
        raise PreviewUnavailable("CONFORMAL_CLASSIFICATION_REQUIRES_EDIT_MODE")
    bm = bmesh.from_edit_mesh(source.data)
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    inputs = []
    for patch, faces, loops, u, v in pending:
        boundaries = [
            _RawBoundaryLoop(vert_indices=ids, edge_indices=edges, side_face_indices=sides,
                             vert_cos=[bm.verts[i].co.copy() for i in ids], closed=True)
            for ids, edges, sides in loops
        ]
        inputs.append((patch, _RawPatchBoundaryData(face_indices=faces, raw_loops=boundaries, basis_u=Vector(u), basis_v=Vector(v))))
    _classify_multi_loop_patches_via_uv(bm, inputs, source)
    return [[loop.depth for loop in data.raw_loops] for _, data in inputs]


def external_snapshot(decal, revision):
    from .envelope_resident_history import _actual

    if decal.mode != "OBJECT" or decal.data.users != 1:
        raise PreviewUnavailable("WIDTH_EXTERNAL_TARGET_NOT_WRITABLE")
    try:
        image = _actual(decal)
    except Exception as exc:
        raise PreviewUnavailable(f"WIDTH_EXTERNAL_SNAPSHOT_FAILED: {exc}") from exc
    if image.source_revision != revision:
        raise PreviewUnavailable("WIDTH_EXTERNAL_REVISION_CHANGED")
    return image


def check_external(source, before, record=None):
    from .envelope_production_mesh import decal_for_build
    from .envelope_resident_history import _expected

    decal = decal_for_build(source, record)
    if decal is None or decal.parent != source:
        raise PreviewUnavailable("WIDTH_TARGET_REPLACED")
    now = external_snapshot(decal, before.source_revision)
    if before.alpha != now.alpha or _expected(before) != _expected(now):
        raise PreviewUnavailable("WIDTH_EXTERNAL_MESH_CHANGED")
