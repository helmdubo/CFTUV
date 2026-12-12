"""Face presses share the normal resident request. Only Both adds a fixed mesh to the final assembly."""

import re
from dataclasses import dataclass, replace

from .bevel_copy import BEVEL_COPY_RAIL_SPLIT, BEVEL_COPY_RAIL_SPLIT_MITER_FALLBACK, BEVEL_COPY_RAIL_SPLIT_REFUSED
from .bevel_faces_blender import split_refused_patches


@dataclass(frozen=True, slots=True)
class _Failure:
    patch_id: int
    outcome: str
    detail: str
    is_materialized: bool = False


def _failures(run):
    # The split policy reads only refusals. Leave materialized domains in the session.
    failed = run.resident.seed.failures
    return replace(run, results=tuple(_Failure(patch, *result) for patch, result in failed.items()))


def analyse_cover_faces(face_build, obj, analyse):
    """A partial selection can leave one wrapped receiving patch with several holes."""
    from .bevel_native import passive_cuts

    pending = {}
    try:
        bundle, sources, run = analyse(face_build, classification_faces=pending)
    except RuntimeError as exc:
        # No session exists yet. Limit the retry to the actual conformal callback's failed patch.
        match = re.fullmatch(r"ANALYSIS_SOURCE_INVALID:InvalidLoopClassification\((\d+)\)", str(exc))
        if not match or not (faces := pending.get(int(match[1]))):
            raise
        cuts = passive_cuts(obj, face_build.plan, set(faces))
        if not cuts:
            raise
        candidate = face_build.with_cuts(cuts)
        print(f"[CFTUV][BevelFaces] BEVEL_COVER_VIRTUAL_SEAMS {len(cuts)} after {exc}", flush=True)
        other, edges, retry = analyse(candidate)
        seed = retry.resident.seed
        failures = seed.failures
        if edges != face_build.plan.outward_sources or not seed.count or failures:
            seed.engine.release()
            raise RuntimeError(f"BEVEL_COVER_VIRTUAL_SEAMS_REFUSED after {exc}: {failures or 'incomplete wings'}") from exc
        return candidate, other, edges, retry

    seed = run.resident.seed
    failures = {reason for reason, _ in seed.failures.values()}
    if face_build.plan.strip_sides_only or (not seed.count and failures and failures <= {
        "DEVELOPABLE_SUPPORT_NOT_A_DISK", "DEVELOPABLE_STRETCH_BUDGET_EXCEEDED",
        "DEVELOPABLE_BAND_SUPPORT_DISCONNECTED", "PERIODIC_CUT_BISECTOR_DEVIATION_EXCEEDED",
    }):
        return retry_strip_sides(face_build, obj, bundle, sources, run, analyse)
    return face_build, bundle, sources, run


def retry_strip_sides(face_build, obj, bundle, selected, run, analyse):
    """When no wing could be built, try the neighbouring bevels as passive seams once."""
    from .bevel_native import passive_cuts

    original = face_build, bundle, selected, run
    seed = run.resident.seed
    if seed.count:
        return original
    failed = seed.failures
    if not failed:
        return original
    faces = {i for patch in failed for i in bundle.patch_graph.nodes[patch].face_indices}
    try:
        cuts = passive_cuts(obj, face_build.plan, faces)
        if not cuts:
            return original
        candidate = face_build.with_cuts(cuts)
        other, sources, retry = analyse(candidate)
    except (RuntimeError, ValueError) as exc:
        if "COLD_SUPERSEDED" in str(exc):
            seed.engine.release()
            raise
        print(f"[CFTUV][BevelFaces] BEVEL_STRIP_VIRTUAL_SEAMS_REFUSED {exc}", flush=True)
        return original
    if not retry.resident.seed.count or retry.resident.seed.failures or sources != selected:
        retry.resident.seed.engine.release()
        print("[CFTUV][BevelFaces] BEVEL_STRIP_VIRTUAL_SEAMS_REFUSED incomplete wings", flush=True)
        return original
    seed.engine.release()
    reasons = sorted({value[0] for value in failed.values()})
    print(f"[CFTUV][BevelFaces] BEVEL_STRIP_VIRTUAL_SEAMS {len(cuts)} after {reasons}", flush=True)
    return candidate, other, sources, retry


def split_refused_faces(face_build, bm, obj, bundle, selected, run, analyse):
    """Use the same split policy, preserving the final session and retiring rejected rounds."""

    if getattr(run, "resident", None) is None:
        return split_refused_patches(face_build, bm, obj, bundle, selected, run, analyse)

    current = run

    def retry(item):
        nonlocal current
        current.resident.seed.engine.release()
        other, edges, current = analyse(item)
        return other, edges, _failures(current)

    try:
        face_build, bundle, selected, _, split = split_refused_patches(face_build, bm, obj, bundle, selected, _failures(run), retry)
    except Exception:
        if not current.resident.seed.engine.released:
            current.resident.seed.engine.release()
        raise
    return face_build, bundle, selected, current, split


def attach(complete, copy):
    """Pass the fixed view once, after all cuts have finalized the source revision."""

    from .envelope_production_mesh import ProductionWriteError

    seed = complete.seed
    if not hasattr(seed.native, "with_bevel_v1"):
        raise ProductionWriteError("RESIDENT_BEVEL_COPY_UNAVAILABLE", "Both requires a native session with bevel copy support")
    if copy.view_bytes is None:
        raise ProductionWriteError("BEVEL_COPY_VIEW_UNAVAILABLE", "the bevel copy has no exact byte view")
    try:
        answer = seed.native.with_bevel_v1(copy.patch_id, copy.domain_id, copy.view_bytes, sorted(copy.spec.boundary), copy.source_normal)
    except (RuntimeError, TypeError, ValueError, OverflowError) as exc:
        raise ProductionWriteError("BEVEL_COPY_ASSEMBLY_FAILED", str(exc)) from exc
    handle, info = answer[:2]
    complete.seed = replace(seed, native=handle, layout=info["layout_digest"], count=info["domains"])
    complete.answer = answer
    seed.engine.bevel_copy = copy


def complete_arrays(complete, arrays):
    """The fixed copy is a mesh domain for welding and wings, outside the kernel domain count."""

    from .envelope_production_mesh import ProductionWriteError

    copy = complete.seed.engine.bevel_copy
    stats = complete.answer[1].get("bevel")
    if stats is None or arrays.domains[-1:] != (copy.patch_id,):
        raise ProductionWriteError("BEVEL_COPY_DOMAIN_MISSING", "the assembled frame is missing its bevel copy")
    object.__setattr__(arrays, "bevel_copy", copy)
    object.__setattr__(arrays, "domains", arrays.domains[:-1])
    object.__setattr__(arrays, "tick_entries", len(arrays.domains))
    if not arrays.domains:
        object.__setattr__(arrays, "source_revision", complete.seed.engine.revision)
    if any(stats):
        names = (BEVEL_COPY_RAIL_SPLIT, BEVEL_COPY_RAIL_SPLIT_REFUSED, BEVEL_COPY_RAIL_SPLIT_MITER_FALLBACK)
        object.__setattr__(arrays, "weld_counters", (*arrays.weld_counters, *zip(names, stats, strict=True)))
    return arrays
