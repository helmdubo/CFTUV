"""Blender rows in, native bevel selection and isolated patch boundaries out."""

from __future__ import annotations

from dataclasses import dataclass, replace
from hashlib import blake2s

import numpy as np

from . import bevel_faces as bf

ROLE_ATTRIBUTE = "cftuv_bevel_role"


def _attributes(obj):
    import bmesh

    from .analysis_source_buffers import _read as column

    mesh = obj.data
    bm = bmesh.from_edit_mesh(mesh) if obj.mode == "EDIT" else None

    def attribute(name):
        layer = mesh.attributes.get(name)
        if layer is not None and (layer.domain != "FACE" or layer.data_type != "INT"):
            raise ValueError(f"BEVEL_INVALID_ATTRIBUTE {name}")
        if obj.mode == "EDIT":
            # Blender hides the RNA attribute rows for custom Edit Mode data.
            handle = bm.faces.layers.int.get(name)
            if handle is None:
                return b""
            return np.fromiter((f[handle] for f in bm.faces), np.int32, len(bm.faces)).tobytes()
        if layer is None:
            return b""
        return column(layer.data, "value", np.int32).tobytes()

    return attribute(bf.FACE_STRENGTH_ATTRIBUTE), attribute(ROLE_ATTRIBUTE)


def _signature(mesh, linear, hidden, strength, overrides):
    from .bevel_provenance import saved_proof

    digest = blake2s(digest_size=16)
    digest.update(linear)
    digest.update(hidden)
    digest.update(bytes((bool(strength), bool(overrides))))
    digest.update(strength)
    digest.update(overrides)
    if overrides:
        digest.update(repr(saved_proof(mesh)).encode("ascii"))
    return digest.digest()


def roles_unchanged(obj, plan):
    import bmesh

    from .analysis_source_buffers import _read as column

    if not plan.role_signature:
        return True
    try:
        if obj.mode == "EDIT":
            faces = bmesh.from_edit_mesh(obj.data).faces
            hidden = np.fromiter((f.hide for f in faces), np.bool_, len(faces))
        else:
            hidden = column(obj.data.polygons, "hide", np.bool_)
        linear = np.asarray(obj.matrix_world.to_3x3(), dtype=np.float64)
        return _signature(obj.data, linear, hidden, *_attributes(obj)) == plan.role_signature
    except (ValueError, RuntimeError):
        return False


def _columns(obj, selected_faces):
    import bmesh

    from .analysis_source_buffers import _read as column, read_source_buffers
    from .envelope_tick_domain import _module

    native = getattr(_module(), "bevel_faces_v1", None)
    if native is None:
        raise RuntimeError("BEVEL_NATIVE_UNAVAILABLE")
    if obj.mode == "EDIT":
        bm = bmesh.from_edit_mesh(obj.data)
        for rows in (bm.verts, bm.edges, bm.faces):
            rows.index_update()
    source = read_source_buffers(obj)
    mesh = obj.data
    hidden = column(mesh.polygons, "hide", np.bool_)
    if selected_faces is None:
        selected = column(mesh.polygons, "select", np.bool_)
    else:
        # Reopened decals and whole-mesh queries do not use Blender's current selection.
        selected = np.zeros(len(hidden), dtype=np.bool_)
        selected[list(selected_faces)] = True
    flags = selected.astype(np.uint8) | (hidden.astype(np.uint8) << 1)
    # Translation cancels on all measurements. Keep local float32 precision
    # on large architectural objects placed far from the world origin.
    linear = np.asarray(obj.matrix_world.to_3x3(), dtype=np.float64)
    xyz = source.positions.reshape(-1, 3) @ linear.T

    from .bevel_provenance import valid_roles

    strength, overrides = _attributes(obj)
    if not valid_roles(mesh, source, overrides):
        raise ValueError("BEVEL_ROLE_STALE Select visible faces and use Auto to reset the old bevel roles")
    data = (
        xyz.tobytes(), source.edge_vertices.tobytes(), source.loop_vertices.tobytes(),
        source.face_sizes.tobytes(), flags.tobytes(), strength, overrides,
    )
    return native, data, flags, source.edge_seams.tobytes(), source, _signature(mesh, linear, hidden, strength, overrides)


def _with_selection(data, flags, faces):
    # Only this query's private flags change. Keep visibility and reuse every mesh column.
    flags &= 2
    flags[list(faces)] |= 1
    return (*data[:4], flags.tobytes(), *data[5:])


def _read(obj, mode, width, revision=False, *, adjacent=None, selected_faces=None):
    native, data, flags, seams, source, signature = _columns(obj, selected_faces)
    extra = (source.source_name, source.positions.tobytes(), seams, source.face_starts.tobytes()) if revision else None
    if adjacent is not None:
        # Retry only a refused receiving patch. Reuse the mesh columns and
        # change the temporary role mask, never the user's Edit Mode selection.
        original, failed_faces = adjacent
        strips, nodes, *_ = native(data, "SELECT", width, None, seams)
        expanded = original | (failed_faces & (set(strips) | set(nodes)))
        data = _with_selection(data, flags, expanded)
    answer = native(data, mode, width, extra, seams)
    return answer, frozenset(np.flatnonzero(flags == 1).tolist()), bool(data[5]), source, signature


def _selection_source(has_strength, trusted):
    if not has_strength:
        return bf.BEVEL_SELECT_GEOMETRIC
    return bf.BEVEL_SELECT_FACE_STRENGTH if trusted else bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS


def select_proposal(obj, grow, max_width, *, selected_profiles=False):
    mode = "GROW" if grow else "SELECT_PROFILES" if selected_profiles else "SELECT"
    (strip, node, unknown, _, _, events, trusted, *_), selected, has_strength, _, _ = _read(
        obj, mode, max_width
    )
    source = _selection_source(has_strength, trusted)
    outcome = bf.BEVEL_SELECT_FROM_SEED if grow else source
    if not strip and not node:
        outcome = bf.BEVEL_SEED_NOT_BEVEL if grow else bf.BEVEL_SELECT_NONE_FOUND
    if unknown:
        events.append(("BEVEL_REVIEW_NEEDED", len(unknown)))
    return bf.BevelSelectionV1(outcome, source, frozenset(strip), frozenset(node), tuple(events), selected if grow else frozenset())


def _outdated(name):
    """The Rust module that Blender loaded at its start is older than this file."""
    return RuntimeError(f"{name} Restart Blender with the updated Rust module")


def _decode_roles(answer, strip_borders=False):
    strip, node, unknown, boundary, cuts, events, trusted, topology, digest, *_ = answer
    chains, junctions, contacts, interrupted, rails, *turns = topology
    if strip_borders and not turns:
        raise _outdated("BEVEL_TURNS_NATIVE_REQUIRED")
    opened, bisected = turns or ((), ())
    split = bf.BevelSplitV1(
        frozenset(strip), frozenset(node), frozenset(unknown),
        bf.BEVEL_SPLIT_FACE_STRENGTH if trusted else bf.BEVEL_SPLIT_GEOMETRIC, tuple(events),
        bf.BevelTopology(tuple(map(frozenset, chains)), tuple(map(frozenset, junctions)),
                         tuple((s, j, tuple(edges)) for s, j, edges in contacts), tuple(interrupted),
                         tuple((kind, tuple(a), tuple(b), tuple(start), tuple(end)) for kind, a, b, start, end in rails),
                         tuple(opened), tuple(bisected)),
    )
    return split, frozenset(boundary), frozenset(cuts), digest


def roles(obj, *, revision=False, adjacent=None, strip_borders=False, selected_faces=None):
    answer, selected, _, source, signature = _read(
        obj, bf.STRIP_BOUNDARIES if strip_borders else "ROLES", bf.BEVEL_SELECT_MAX_WIDTH, revision,
        adjacent=adjacent, selected_faces=selected_faces,
    )
    split, boundary, cuts, digest = _decode_roles(answer, strip_borders)
    return split, selected, boundary, cuts, source, signature, digest


@dataclass(frozen=True, slots=True)
class WholeMeshRoles:
    split: bf.BevelSplitV1
    boundary: frozenset[int]
    cuts: frozenset[int]
    ambiguous: frozenset[int]
    source: str
    overrides: dict[int, int]
    marked: frozenset[int] = frozenset()  # the faces that Face Strength proves, by the word of Rust


def whole_mesh_roles(obj) -> WholeMeshRoles:
    """Select without seeds, then evaluate Seam Bevel on that selection without writing to Blender.

    A strip ends at a seam of the artist, as a patch does (G0 DD-54); for Seam Bevel and the decals it runs on over the seam.
    In Edit Mode it answers the selection (G0 DD-59): what the user hid for a while is still a part of the mesh.
    """
    native, data, flags, seams, _, _ = _columns(obj, ())
    if obj.mode == "EDIT":
        flags[:] = 0
        data = _with_selection(data, flags, ())
    width = bf.BEVEL_SELECT_MAX_WIDTH
    proposal = native(data, "SELECT", width, None, seams)
    strip, node, unknown, _, _, _, trusted, _, _, *marked = proposal
    if not marked:
        raise _outdated("BEVEL_MARKS_NATIVE_REQUIRED")
    if strip or node:
        data = _with_selection(data, flags, (*strip, *node))
        try:
            answer = native(data, "PATCHES", width, None, seams)
        except ValueError as exc:
            # The same mesh and width have just passed SELECT: the mode alone can be unknown.
            raise _outdated("BEVEL_PATCHES_NATIVE_REQUIRED") if str(exc) == "BEVEL_INVALID_REQUEST" else exc
    else:
        # SELECT already has empty topology and cuts. Keep its diagnostics,
        # but unselected candidates belong to review only.
        answer = (strip, node, (), *proposal[3:])
    split, boundary, cuts, _ = _decode_roles(answer)
    values = np.frombuffer(data[6], np.int32)
    overrides = {i: int(values[i]) for i in np.flatnonzero(values).tolist()}
    return WholeMeshRoles(split, boundary, cuts, frozenset(unknown) - split.strip - split.node,
                          _selection_source(bool(data[5]), trusted), overrides, frozenset(*marked))


def passive_cuts(obj, plan, failed_faces):
    split, expanded, boundary, cuts, *_ = roles(obj, adjacent=(plan.selected, failed_faces))
    if expanded == plan.selected or selection_problem(split):
        return frozenset()
    if any(row[0] not in ("OPEN", "RING") for row in split.topology.rails):
        return frozenset()
    sides = {e for _, a, b, _, _ in split.topology.rails for rail in (a, b) for e in rail}
    if not plan.outward_sources <= sides:
        return frozenset()
    return (boundary | cuts) - plan.outward_sources - plan.cut_edges


def review(obj):
    split = roles(obj)[0]
    # Ambiguous candidates were intentionally left out by Select. Review is
    # the one explicit command that can show them without changing selection.
    proposal, *_ = _read(obj, "SELECT", bf.BEVEL_SELECT_MAX_WIDTH)
    candidates = frozenset(proposal[2]) - split.strip - split.node
    return replace(split, unresolved=split.unresolved | candidates)


def face_plan(obj, side, *, revision=False, strip_sides_only=False, selected_faces=None):
    borders = side == bf.STRIP_BOUNDARIES
    split, selected, boundary, cuts, source, signature, digest = roles(
        obj, revision=revision, strip_borders=borders, selected_faces=selected_faces,
    )
    if side in (bf.BOTH, bf.OUTWARD):
        # The two ends of an open chain are cross sections, not longitudinal sources.
        ends = {e for kind, _, _, start, end in split.topology.rails if kind == "OPEN" for e in (*start, *end)}
        boundary = boundary.difference(ends)
    plan = bf.plan_from_roles(side, selected, range(len(source.face_sizes)), boundary, cuts, split)
    if not plan.refusal or (borders and selected):
        if problem := selection_problem(split):
            return bf.BevelFacesPlanV1(side, selected, (), refusal=problem[0], detail=problem[1]), source, digest
        if (side == bf.BOTH or strip_sides_only) and any(pair[0] not in ("OPEN", "RING") for pair in split.topology.rails):
            detail = "Review the strip ends and junctions or restore quad strips"
            return replace(plan, refusal="BEVEL_CHAIN_RAILS_UNRESOLVED", detail=detail), source, digest
        if strip_sides_only:
            # Keep every cut, including the passive end caps of Strip Borders.
            # The two rails from Rust restrict the sources, never the receiving faces.
            rails = frozenset(edge for _, a, b, _, _ in split.topology.rails for rail in (a, b) for edge in rail)
            sources = (rails if side == bf.INWARD else rails & boundary) - cuts
            if not sources:
                return replace(plan, refusal="BEVEL_STRIP_NO_SOURCE", detail="Select a complete bevel strip with exposed sides"), source, digest
            events = (*plan.events, ("BEVEL_STRIP_SIDES_ONLY", len(sources)))
            if missing := len(rails - sources):
                events = (*events, ("BEVEL_STRIP_NO_RECEIVING_FACE", missing))
            plan = replace(plan, strip_sides_only=True, outward_sources=sources, events=events)
    return replace(plan, role_signature=signature), source, digest


def selection_problem(split):
    if any(name == "BEVEL_PROFILE_CONFLICT" for name, _ in split.events):
        return "BEVEL_PROFILE_CONFLICT", "The selection includes a supporting panel. Select one bevel face and use Grow Bevel"
    if split.unresolved:
        return "BEVEL_SPLIT_UNRESOLVED", f"Review {len(split.unresolved)} unresolved or excluded faces before applying"
    if split.topology.interrupted:
        return "BEVEL_INTERRUPTED_STRIP", "The selection cuts through a bevel strip. Grow the strip or review the adjacent faces"
    if any(kind == "BRANCHED" for kind, *_ in split.topology.rails):
        return "BEVEL_CHAIN_RAILS_UNRESOLVED", "A strip branches at a junction. Review strip and junction roles before applying"
    return None
