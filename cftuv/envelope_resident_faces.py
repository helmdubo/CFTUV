"""Face presses share the normal resident request. Only Both adds a fixed mesh to the final assembly."""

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
