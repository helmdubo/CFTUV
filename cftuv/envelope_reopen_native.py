"""Prepare native frames for saved decals without editing Blender data or publishing a session."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import dataclass, replace

import numpy as np

from .bevel_faces import BOTH, OUTWARD, STRIP_BOUNDARIES
from .bevel_faces_blender import plan_face_build


@contextmanager
def _edit_view(source):
    """The Conformal callback restores faces, but may disturb an edge selection."""
    import bmesh

    bm = bmesh.from_edit_mesh(source.data)
    groups = bm.faces, bm.edges, bm.verts
    selection = [bytes(element.select for element in group) for group in groups]
    active, history = bm.faces.active, tuple(bm.select_history)
    try:
        yield bm
    finally:
        dirty = False
        for group, flags in zip(groups, selection, strict=True):
            for element, selected in zip(group, flags, strict=True):
                if element.select != selected:
                    element.select = bool(selected)
                    dirty = True
        if bm.faces.active != active:
            bm.faces.active = active
            dirty = True
        if tuple(bm.select_history) != history:
            bm.select_history.clear()
            for element in history:
                bm.select_history.add(element)
            dirty = True
        if dirty:
            bmesh.update_edit_mesh(source.data, loop_triangles=False, destructive=False)


@contextmanager
def _mesh_view(source, *, needed=True):
    import bmesh

    if not needed:
        yield None
        return
    bm = bmesh.new(use_operators=False)
    try:
        bm.from_mesh(source.data)
        yield bm
    finally:
        bm.free()


def _plan(bm, source, selected, options):
    # Face recognition reads the original mesh with a private selection mask.
    return plan_face_build(
        bm, source, options.face_side, strip_sides_only=options.strip_sides_only, selected_faces=selected,
    )


def _face_build(source, selected, options, cuts, role_signature):
    side = options.face_side
    try:
        with _mesh_view(source, needed=side == BOTH) as bm:
            build = _plan(bm, source, selected, options)
    except (RuntimeError, ValueError, IndexError) as exc:
        raise ValueError(f"REOPEN_SOURCE_CHANGED {exc}") from exc
    plan = build.plan
    if plan.selected != frozenset(selected) or plan.role_signature.hex() != role_signature:
        raise ValueError("REOPEN_SOURCE_CHANGED bevel roles or visible faces")
    # The saved depths describe the final scope, after any virtual cuts and split rounds.
    if cuts != plan.cut_edges:
        retry = side == BOTH or (side == OUTWARD and plan.strip_sides_only)
        if not retry or not plan.cut_edges <= cuts:
            raise ValueError("REOPEN_SOURCE_CHANGED bevel cuts")
        build = build.with_cuts(cuts)
    return build


def _check_columns(decal, arrays, wings, width):
    from .envelope_decal_reopen import check_mapping
    from .envelope_resident_history import _actual

    try:
        actual = _actual(decal)
    except (AttributeError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        raise ValueError(f"REOPEN_DECAL_CHANGED {exc}") from exc
    check_mapping(decal.data, actual)
    if actual.alpha != width or actual.wings != wings:
        raise ValueError("REOPEN_DECAL_CHANGED width or wings")
    image, buffers = actual.image, arrays.buffers
    xyz, uv, domains, owners = buffers.write_arrays
    for column, observed, expected in (
        ("positions", actual.positions.ravel(), xyz),
        ("face starts", image.face_starts, buffers.face_starts[:-1]),
        ("loop vertices", image.face_vertices, buffers.face_vertices),
        ("domains", image.face_domain, domains),
        ("owners", image.face_owner, owners),
    ):
        if not np.array_equal(observed, expected):
            raise ValueError(f"REOPEN_DECAL_CHANGED {column}")
    # Wings replaces seams as well as UVs. Hotspot changes only UVs. The saved
    # Blender image is checked separately against the last mapped write.
    columns = 2 if wings is not None else 3
    if image.edge_buffers[:columns] != buffers.edge_buffers[:columns]:
        raise ValueError("REOPEN_DECAL_CHANGED edges")
    if wings is None and not actual.mapping and not np.array_equal(actual.uvs.ravel(), uv):
        raise ValueError("REOPEN_DECAL_CHANGED UVs")


def prepare(controller, source, decal, selected, settings, mesh_settings, *,
            faces, mesh_digest, classifications=(), cut_edges=(), role_signature=""):
    """Return an unpublished candidate. On success the caller owns its native engine."""
    from . import envelope_production_mesh as mesh
    from .envelope_production_operator import _note_both, _resident_press
    from .envelope_request_export import _revision_value
    from .envelope_resident import reference_reason

    if source.mode != "OBJECT" or decal.mode != "OBJECT" or decal.parent != source:
        raise ValueError("REOPEN_DECAL_CHANGED target or mode")
    if decal.data.users != 1:
        raise ValueError("REOPEN_SHARED_DATA")
    if reason := reference_reason(mesh_settings.kernel_backend):
        raise ValueError(f"REOPEN_NATIVE_UNAVAILABLE {reason}")
    count = len(source.data.polygons if faces else source.data.edges)
    if not selected or min(selected) < 0 or max(selected) >= count:
        raise ValueError("REOPEN_SOURCE_CHANGED selection")
    build = _face_build(source, selected, mesh_settings, frozenset(cut_edges), role_signature) if faces else None
    if build and build.mesh_revision.digest != mesh_digest:
        raise ValueError("REOPEN_SOURCE_CHANGED mesh revision")
    side = build.plan.side if build else None
    if (decal.get(mesh.DECAL_SELECTION_PROPERTY) != mesh.selection_key(selected, build)
            or decal.data.get(mesh.BEVEL_HOTSPOT_SIDE_PROPERTY) != side):
        raise ValueError("REOPEN_DECAL_CHANGED selection or face mode")
    depths = tuple((patch, tuple(values)) for patch, values in classifications)
    rim = mesh_settings.rim_cleanup if side in (None, STRIP_BOUNDARIES) else "OFF"
    try:
        build, bundle, sources, run, _ = _resident_press(
            controller, source, () if faces else selected, settings, mesh_settings, build, rim, classifications=depths,
        )
    except (RuntimeError, ValueError) as exc:
        # If edited seams prevent analysis, the edge path never returns a revision.
        # Only this failure path needs the slower independent host read.
        from .envelope_width_live import _current_digest

        if not faces and _current_digest(source) != mesh_digest:
            raise ValueError("REOPEN_SOURCE_CHANGED mesh revision") from exc
        raise
    try:
        revision = bundle.source_revision
        mesh_revision = build.mesh_revision if build else revision
        if mesh_revision.digest != mesh_digest or bundle.classifications != depths:
            raise ValueError("REOPEN_SOURCE_CHANGED mesh revision or loop classification")
        # Renaming the parent changes the revision label, never the geometric digest.
        original = decal.get(mesh.DECAL_SOURCE_PROPERTY)
        if (not isinstance(original, str) or not original.strip()
                or decal.get(mesh.DECAL_REVISION_PROPERTY) != _revision_value(replace(revision, source_name=original))):
            raise ValueError("REOPEN_DECAL_CHANGED source revision")
        wings = _note_both(build, bundle, run, mesh_settings)[0] if side == BOTH else None
        arrays = run.resident.arrays()
        if arrays.source_revision != run.revision or run.revision != _revision_value(revision):
            raise ValueError("REOPEN_SOURCE_CHANGED native revision")
        _check_columns(decal, arrays, wings, run.resident.seed.width)
        return bundle, sources, mesh_revision, run, arrays
    except Exception:
        run.resident.seed.engine.release()
        raise


@dataclass(frozen=True, slots=True)
class _CandidateController:
    """A cold run can observe supersession, but cannot restore a previous decal's preview."""

    controller: object

    @property
    def width_engine_generation(self):
        return self.controller.width_engine_generation

    def quiesce_preview(self, reason):
        self.controller.quiesce_preview(reason, restore=False)


def _rebind_plan(bm, source, selected, options, faces):
    from .envelope_source_preflight import zero_length_edge_refusal, zero_length_refusal_in_faces

    if faces:
        build = _plan(bm, source, selected, options)
        if build.plan.selected != frozenset(selected):
            raise ValueError("REBIND_SELECTION_INCOMPLETE hidden or missing faces")
        if dict(build.plan.events).get("BEVEL_STRIP_NO_RECEIVING_FACE"):
            raise ValueError("REBIND_WINGS_INCOMPLETE BEVEL_STRIP_NO_RECEIVING_FACE")
        refusal = zero_length_refusal_in_faces(bm, build.plan.scope)
    else:
        build = None
        bm.edges.ensure_lookup_table()
        if any(bm.edges[i].hide for i in selected):
            raise ValueError("REBIND_SELECTION_INCOMPLETE hidden edges")
        refusal = zero_length_edge_refusal(bm, selected)
    if refusal:
        raise ValueError(f"REBIND_SOURCE_INVALID {refusal.message}")
    return build


def _rebind_arrays(build, bundle, sources, run, options, selected):
    from .bevel_copy import BEVEL_COPY_RAIL_SPLIT_REFUSED, rail_unpaired
    from .envelope_production_operator import _note_both
    from .envelope_request_export import _revision_value

    seed = run.resident.seed
    if failed := seed.failures:
        patch, (outcome, detail) = next(iter(failed.items()))
        raise ValueError(f"REBIND_DOMAIN_REFUSED {len(failed)} refused, patch {patch} {outcome} {detail}")
    if not seed.count:
        raise ValueError("REBIND_EMPTY_RESULT")
    expected_sources = build.plan.outward_sources if build else frozenset(selected)
    if not sources or (expected_sources and expected_sources != frozenset(sources)):
        raise ValueError("REBIND_SELECTION_INCOMPLETE missing source edges")
    # A face request selects faces. Its active rails may deliberately cover only part of a physical chain.
    if not build and (run.counter("SELECTION_COMPLETED_EDGES") or run.counter("SELECTION_COMPLETED_CHAINS")):
        raise ValueError("REBIND_SELECTION_INCOMPLETE partial physical chain")
    wings = None
    if build and build.plan.side == BOTH:
        if build.copy is None or frozenset(build.copy.face_ids) != build.plan.selected:
            raise ValueError("REBIND_WINGS_INCOMPLETE missing bevel faces")
        wings, reason = _note_both(build, bundle, run, options)
        if not wings or reason:
            raise ValueError(f"REBIND_WINGS_INCOMPLETE {reason}")
    arrays = run.resident.arrays()
    if arrays.source_revision != run.revision or run.revision != _revision_value(bundle.source_revision):
        raise ValueError("REBIND_SOURCE_CHANGED native revision")
    if arrays.skipped:
        patch, _, outcome, detail = arrays.skipped[0]
        raise ValueError(f"REBIND_DOMAIN_REFUSED patch {patch} {outcome} {detail}")
    if not arrays.face_count or not arrays.vertex_count or not arrays.domains:
        raise ValueError("REBIND_EMPTY_RESULT")
    expected = set(arrays.domains)
    if wings:
        if (arrays.bevel_copy is None or dict(arrays.weld_counters).get(BEVEL_COPY_RAIL_SPLIT_REFUSED)
                or rail_unpaired(arrays)):
            raise ValueError("REBIND_WINGS_INCOMPLETE unpaired bevel rails")
        expected.add(arrays.bevel_copy.patch_id)
    if len(arrays.domains) != seed.count or set(np.unique(arrays.buffers.write_arrays[2])) != expected:
        raise ValueError("REBIND_DOMAIN_INCOMPLETE missing geometry")
    return arrays, wings


def prepare_rebind(controller, source, selected, settings, mesh_settings, *, faces, edit_edges=False):
    """Recompute the full current scope. On success only the caller owns the final engine."""
    from .envelope_production_operator import _resident_press
    from .envelope_resident import reference_reason
    from .envelope_resident_faces import split_refused_faces

    run = None
    try:
        if edit_edges and (faces or source.mode != "EDIT"):
            raise ValueError("REBIND_EDIT_EDGES_REQUIRED")
        if not edit_edges and source.mode != "OBJECT":
            raise ValueError("REBIND_OBJECT_MODE_REQUIRED")
        if reason := reference_reason(mesh_settings.kernel_backend):
            raise ValueError(f"REBIND_NATIVE_UNAVAILABLE {reason}")
        selected = tuple(selected)
        if (not selected or any(type(i) is not int or i < 0 for i in selected)
                or (not edit_edges and max(selected) >= len(source.data.polygons if faces else source.data.edges))
                or len(set(selected)) != len(selected)):
            raise ValueError("REBIND_SELECTION_INCOMPLETE invalid indices")
        with (_edit_view(source) if edit_edges else _mesh_view(source)) as bm:
            if edit_edges and max(selected) >= len(bm.edges):
                raise ValueError("REBIND_SELECTION_INCOMPLETE invalid indices")
            build = _rebind_plan(bm, source, selected, mesh_settings, faces)
            side = build.plan.side if build else None
            rim = mesh_settings.rim_cleanup if side in (None, STRIP_BOUNDARIES) else "OFF"
            build, bundle, sources, run, analyse = _resident_press(
                _CandidateController(controller), source, () if faces else selected, settings, mesh_settings, build, rim,
            )
            if side == BOTH:
                build, bundle, sources, run, _ = split_refused_faces(build, bm, source, bundle, sources, run, analyse)
        arrays, wings = _rebind_arrays(build, bundle, sources, run, mesh_settings, selected)
        return bundle, sources, build.mesh_revision if build else bundle.source_revision, run, arrays, wings
    except Exception as exc:
        if run is not None and not run.resident.seed.engine.released:
            run.resident.seed.engine.release()
        if str(exc).startswith("REBIND_"):
            raise
        if "CONFORMAL_CLASSIFICATION_REQUIRES_EDIT_MODE" in str(exc):
            raise ValueError("REBIND_CONFORMAL_REQUIRES_EDIT_MODE") from exc
        raise ValueError(f"REBIND_CALCULATION_FAILED {exc}") from exc
