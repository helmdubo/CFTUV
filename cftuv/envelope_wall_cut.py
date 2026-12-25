"""Coordinate a local Scaffold quilt and its explicitly linked CFTUV edge decal in one Edit Mode operation."""

from __future__ import annotations

from contextlib import contextmanager
from dataclasses import replace
from types import SimpleNamespace
import math
import uuid

from . import envelope_decal_reopen as saved
from . import envelope_production_mesh as mesh
from . import envelope_wall_records as records
from . import mesh_identity


def _source(context):
    import bmesh
    from .envelope_decal_rebind import local_editable

    obj = context.active_object
    if (obj is None or obj.type != "MESH" or obj.mode != "EDIT" or not context.tool_settings.mesh_select_mode[1]
            or mesh.DECAL_REVISION_PROPERTY in obj.keys() or len(context.objects_in_mode) != 1):
        raise ValueError("WALL_CUT_EDIT_ONE_SOURCE")
    if obj.data.users != 1 or not local_editable(obj) or not local_editable(obj.data):
        raise ValueError("WALL_CUT_SHARED_DATA")
    bm = bmesh.from_edit_mesh(obj.data)
    for items in (bm.verts, bm.edges, bm.faces):
        items.index_update()
        items.ensure_lookup_table()
    indices = tuple(e.index for e in bm.edges if e.select)
    if not indices or any(bm.edges[i].hide or not bm.edges[i].seam for i in indices):
        raise ValueError("WALL_CUT_SELECT_SEAM")
    return obj, bm, indices


def _scaffold(*, bevels=False, inspection=False, graph=False, bands=False):
    """Keep optional Scaffold entry points behind one guarded loader."""
    inspection = inspection or graph
    try:
        from scaffold_core.layer_0_source.blender_io import read_source_mesh_from_blender, straight_edge_indices
        from scaffold_core.pipeline.structural_identity import build_structural_identity
        from scaffold_core.pipeline.wall_cut import plan_wall_cut
        from scaffold_core.pipeline import passes
        from scaffold_core.pipeline.height_layout import make_height_layout, resolve_height_axis
        from scaffold_core.layer_4_features.model import FeatureOptions
        from scaffold_core.user_filters.model import FilterOptions
        from scaffold_core.layer_5_runtime.uv_transfer import line_names, staged_quilt_uvs
        from scaffold_core.layer_5_runtime.uv_quality import measure_uv_quality
        api = SimpleNamespace(read=read_source_mesh_from_blender, identify=build_structural_identity,
                              plan=plan_wall_cut, stage=staged_quilt_uvs, passes=passes,
                              features=FeatureOptions, filters=FilterOptions, layout=make_height_layout,
                              axis=resolve_height_axis, quality=measure_uv_quality, line_names=line_names)
        if not (bands or bevels or inspection):
            return api
        from scaffold_core.pipeline.quilt_place import place_quilts
        from scaffold_core.pipeline.quilt_plan import assemble_quilts, prepare_quilts, solve_quilts
        from scaffold_core.layer_5_runtime.uv_transfer import measure_quilt_uvs, check_wall_uvs, read_self_seams, retain_quilt_uvs
        from scaffold_core.layer_5_runtime.uv_transfer import read_lines
        from scaffold_core.layer_0_source.marks import STRAIGHT_ATTRIBUTE
        api.read_lines, api.straight, api.said_straight = read_lines, STRAIGHT_ATTRIBUTE, straight_edge_indices
        api.retain, api.place = retain_quilt_uvs, place_quilts
        api.read_self_seams = read_self_seams
        api.prepare_quilts, api.assemble_quilts, api.solve_quilts = prepare_quilts, assemble_quilts, solve_quilts
        api.measure, api.check_walls = measure_quilt_uvs, check_wall_uvs
        if not (bevels or inspection):
            return api
        from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
        from scaffold_core.layer_0_source.marks import APART_ATTRIBUTE
        from scaffold_core.pipeline.bevel_binding import bevel_index, bind_bevels
        from scaffold_core.pipeline.bevel_joins import bevel_proposals
        from scaffold_core.layer_5_runtime.islands import seam_rigidity
        from scaffold_core.layer_3_relations.build import build_patch_adjacencies
        from scaffold_core.layer_3_relations.quad_ladders import build_patch_quad_ladder_relations
        from scaffold_core.pipeline.selection import bevel_corners, bevel_turns, face_sides, free_borders, seam_corners
        from scaffold_core.pipeline.selection import opening_edges, patch_corners, reveals
        api.apart_attribute = APART_ATTRIBUTE
        api.corners, api.bevel_corners = seam_corners, bevel_corners
        api.face_sides, api.free_borders, api.reveals, api.opening_edges = face_sides, free_borders, reveals, opening_edges
        api.patch_corners = patch_corners
        api.adjacencies, api.ladders = build_patch_adjacencies, build_patch_quad_ladder_relations
        api.bevel_index, api.check_bevel_scope, api.rigidity = bevel_index, bevel_proposals, seam_rigidity
        api.mark, api.mark_kind, api.bind_bevels = SourceMark, SourceMarkKind, bind_bevels
        if not graph:
            return api
        from scaffold_core.pipeline.display.chain_relations import patch_chain_roles
        from scaffold_core.pipeline.display.inspection import (
            inspect_joints, inspect_lattice, inspect_nodes, inspect_uncertain,
        )
        from scaffold_core.pipeline.display.openings import through_openings
        from scaffold_core.pipeline.display.patch_traits import patch_traits
        from scaffold_core.pipeline.display.uv_graph import build_uv_graph, patch_chain_labels
        api.patch_chain_roles, api.patch_traits = patch_chain_roles, patch_traits
        api.openings = through_openings
        api.uv_graph, api.chain_labels = build_uv_graph, patch_chain_labels
        # The lattice the relation snapshot stores (G0 DD-56): the spines read it, the overlay draws it.
        api.lattice = inspect_lattice
        # What rule C marks UNCERTAIN: corners, pieces, lattice pairs and surface links (display only).
        api.uncertain = inspect_uncertain
        # Every node of the lattice, the border nodes with the turn of the border (display only).
        api.nodes = inspect_nodes
        # The seam decisions of the accepted plan: sewn, or what cuts it (display only).
        api.joints, api.bevel_turns = inspect_joints, bevel_turns
        return api
    except ImportError as exc:
        if graph:
            raise ValueError("SCAFFOLD_UV_GRAPH_UNAVAILABLE") from exc
        if inspection:
            raise ValueError("SCAFFOLD_INSPECTION_UNAVAILABLE") from exc
        raise ValueError("SCAFFOLD_BEVEL_JOIN_UNAVAILABLE" if bevels else "WALL_CUT_SCAFFOLD_UNAVAILABLE") from exc


def solve_rows(api, plan):
    result, notes = api.solve_quilts(plan, structural_rows=True)
    return result, result.row_diagnostics, notes


def rows_status(notes):
    codes = [note.partition(" ")[0] for note in notes]
    aligned = codes.count("ROW_ALIGNED")
    straight = codes.count("ROW_ALREADY_ALIGNED")
    skipped = len(notes) - aligned - straight
    for note in notes:
        print(f"[CFTUV][Scaffold] {note}")
    if not notes:
        return " | No rows to adjust"
    return f" | Rows: {aligned} adjusted, {straight} already straight, {skipped} skipped"


def height_settings(context):
    from .model import UVSettings

    mode = context.scene.hotspotuv_decal_mesh.uv_height_mode
    settings = UVSettings.from_blender_settings(context.scene.hotspotuv_settings)
    return mode, settings.final_scale


def _metric_source(obj):
    from mathutils import Vector

    scaffold = _scaffold()

    linear = obj.matrix_world.to_3x3()
    if not math.isfinite(linear.determinant()) or not linear.determinant():
        raise ValueError("WALL_CUT_INVALID_TRANSFORM")
    source = scaffold.read(SimpleNamespace(object=obj))
    # Use one metric for the wall angles and lengths, even with non-uniform
    # scale. World translation cannot affect either and loses local precision.
    vertices = {key: replace(v, position=tuple(linear @ Vector(v.position))) for key, v in source.vertices.items()}
    return replace(source, vertices=vertices, selected_face_ids=tuple(source.faces), checksum=None)


_IDENTITY = ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))


def _plan(obj, bm, indices, *, mode="OFF", source=None):
    scaffold = _scaffold()
    source = source if source is not None else _metric_source(obj)
    up = (0., 0., 1.) if mode == "OFF" else scaffold.axis(source, mode=mode, matrix_world=_IDENTITY)
    plan = scaffold.plan(source, [f"e{i}" for i in indices], world_up=up)
    identity = mesh_identity._identity(obj.data, bm, create=True)
    namespace, column, _ = identity
    index = scaffold.identify(source, plan.context.topology_snapshot, namespace,
                              {f"v{i}": vid for i, vid in enumerate(column.tolist())})
    wall = records.describe(plan, index)
    if (not set(indices).issubset(wall.cut) or set(plan.result.patch_by_source_face) != {f"f{i}" for i in wall.faces}
            or any(bm.faces[i].hide for i in wall.faces)):
        raise ValueError("WALL_CUT_INCOMPLETE_SCOPE")
    return plan, wall, identity


def _follower(source, previous):
    token = previous and previous["token"]
    if not token:
        return None
    matches = [o for o in source.children if o.get(records.FOLLOW) == token]
    if len(matches) != 1:
        raise ValueError("WALL_CUT_FOLLOWER_MISSING_OR_DUPLICATED")
    obj = matches[0]
    if (obj.parent_type != "OBJECT" or obj.constraints or obj.animation_data is not None
            or not obj.matrix_basis.is_identity or not obj.matrix_parent_inverse.is_identity):
        raise ValueError("WALL_CUT_FOLLOWER_TRANSFORMED")
    binding = saved._decode(obj.get(saved.RECIPE))["binding"]
    if (binding["domain"] != "EDGE" or sorted(binding["keys"]) != previous["edges"]
            or binding["mesh_id"] != source.data.get(mesh_identity.MESH_ID)):
        raise ValueError("WALL_CUT_FOLLOWER_CHANGED")
    return obj


def _check_destination(source, wall, existing, binding):
    import bpy

    marker = mesh.element_selection_key(wall.cut, faces=False)
    for obj in bpy.data.objects:
        if obj == existing or not mesh._belongs_to(obj, source):
            continue
        current = obj.get(mesh.DECAL_SELECTION_PROPERTY)
        if isinstance(current, str) and current.startswith("faces:"):
            continue
        if current == marker:
            raise ValueError("WALL_CUT_SELECTION_OCCUPIED")
        if saved.RECIPE in obj.keys():
            try:
                other = saved._decode(obj[saved.RECIPE])["binding"]
            except ValueError as exc:
                raise ValueError("WALL_CUT_DESTINATION_UNVERIFIED") from exc
            if other["domain"] == "EDGE" and sorted(other["keys"]) == sorted(binding["keys"]):
                raise ValueError("WALL_CUT_SELECTION_OCCUPIED")


def _verify_uv(bm, wall, *, check_border=False):
    layer = bm.loops.layers.uv.active
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    # The placement gate precedes free fill and float32 storage. Measure the
    # actual chart while both the UV and decal transactions can still abort.
    report = _scaffold().quality(
        (0, tri[0].face.index, tuple(tuple(loop.vert.co) for loop in tri),
         tuple(tuple(loop[layer].uv) for loop in tri))
        for tri in bm.calc_loop_triangles() if tri[0].face.index in wall.faces
    ).get(0)
    if (report is None or report.source_degenerate or report.collapsed
            or report.triangle_count != sum(len(bm.faces[i].loops) - 2 for i in wall.faces)):
        raise ValueError("WALL_CUT_COLLAPSED_FACE")
    if report.flipped or report.overlaps:
        raise ValueError("WALL_CUT_UV_FOLDED" if report.flipped else "WALL_CUT_UV_OVERLAP")
    if check_border:
        scope = set(wall.faces)
        for fid in scope:
            for loop in bm.faces[fid].loops:
                for other in loop.edge.link_loops:
                    if other.face.index in scope:
                        continue
                    a, b = other, other.link_loop_next
                    if a.vert != loop.vert:
                        a, b = b, a
                    if (tuple(loop[layer].uv) == tuple(a[layer].uv)
                            and tuple(loop.link_loop_next[layer].uv) == tuple(b[layer].uv)):
                        raise ValueError("WALL_CUT_OUTER_EDGE_JOINED")
    for chain in wall.chains:
        for i in chain:
            edge = bm.edges[i]
            if not edge.seam or len(edge.link_faces) != 2:
                raise ValueError("WALL_CUT_SEAM_CHANGED")
            for vertex in edge.verts:
                a, b = [loop[layer].uv for f in edge.link_faces for loop in f.loops if loop.vert == vertex]
                if not math.isfinite((a - b).length) or ((a - b).length > 1e-6) != (chain == wall.cut):
                    raise ValueError("WALL_CUT_UV_MISMATCH")


def _write_records(data, namespace, rows):
    value = records.encoded(namespace, rows)
    data[records.RECORDS] = value
    if data.get(records.RECORDS) != value:
        raise ValueError("WALL_CUT_SAVE_FAILED")


@contextmanager
def _editing(obj, bm, identity, faces):
    import bmesh
    from .scaffold_uv_operator import home_name

    data = obj.data
    groups = {bmesh.types.BMVert: bm.verts, bmesh.types.BMEdge: bm.edges, bmesh.types.BMFace: bm.faces}
    history = [(groups[type(v)], v.index) for v in bm.select_history]
    active = bm.faces.active.index if bm.faces.active else None
    old = data.get(records.RECORDS)
    layers = bm.loops.layers
    home = layers.float_vector.get(home_name(layers.uv.active.name)) if layers.uv.active else None
    homes = [(loop, loop[home].copy()) for i in faces for loop in bm.faces[i].loops] if home else ()
    namespace, column, fresh = identity
    if fresh:
        mesh_identity._install(data, bm, namespace, column)

    def write_home(scale):
        for loop, _ in homes:
            loop[home] = (*loop[layers.uv.active].uv, scale)

    def restore_selection():
        bm.select_history.clear()
        for group, index in history:
            group.ensure_lookup_table()
            bm.select_history.add(group[index])
        bm.faces.ensure_lookup_table()
        bm.faces.active = bm.faces[active] if active is not None else None
        bmesh.update_edit_mesh(data, destructive=False)

    try:
        yield restore_selection, write_home
    except BaseException:
        for loop, row in homes:
            loop[home] = row
        if old is None and records.RECORDS in data:
            del data[records.RECORDS]
        elif old is not None and data.get(records.RECORDS) != old:
            data[records.RECORDS] = old
        if fresh:
            layers = bm.verts.layers.int
            layers.remove(layers[mesh_identity.VERTEX_ID])
            del data[mesh_identity.MESH_ID]
            del data[mesh_identity.HIGH_WATER]
        restore_selection()
        raise


def _include_mesh_record_in_undo():
    # A BMesh undo step alone restores UVs but not Mesh ID properties. A new
    # datablock makes Blender include a memfile in that same step, as it does
    # when publishing a decal. Never retain the temporary ID or push twice.
    import bpy

    bpy.data.meshes.remove(bpy.data.meshes.new(".cftuv_wall_undo"))


def _commit(context, source, bm, plan, wall, identity, create_decal, layout=None):
    from .envelope_wall_decal import prepare_wall_decal
    from .scaffold_uv_operator import _lines

    result = plan.result
    ids = identity[1].tolist()
    rows = records.read_records(source.data, wall.namespace)
    previous = records.previous_wall(rows, wall, bm, ids)
    existing = _follower(source, previous)
    token = previous["token"] if previous else ""
    stage = None
    try:
        with _editing(source, bm, identity, wall.faces) as (restore_selection, write_home):
            binding = mesh_identity.capture(source, wall.cut, None)
            if existing or create_decal:
                _check_destination(source, wall, existing, binding)
                token = token or uuid.uuid4().hex
                stage = prepare_wall_decal(context, source, wall.cut, existing, binding)
            with _scaffold().stage(context, result, preserve_flags=True, layout=layout) as info:
                _verify_uv(bm, wall, check_border=layout is not None)
                # Nothing after the solve moves a pin of this map, so a line lies as solved.
                names = _scaffold().line_names(result, info)
                said = _lines([(line, name, ()) for line, name in zip(result.line_outcomes, names)], source.data, plan, result, ())
                write_home(info["layout"]["scale"] if layout else 1.)  # As a button does. Without a height the wall has its own size.
                if stage:
                    child = stage.publish()
                    if existing is None:
                        child[records.FOLLOW] = token
                    if child.get(records.FOLLOW) != token:
                        raise ValueError("WALL_CUT_LINK_FAILED")
                rows = records.updated(rows, wall, bm, ids, binding, token)
                _write_records(source.data, wall.namespace, rows)
                restore_selection()
                if not stage:
                    _include_mesh_record_in_undo()
    except BaseException:
        if stage:
            stage.rollback()
        raise
    if stage:
        stage.finish()
    return stage, info.get("layout"), said


def move(context, *, create_decal):
    from .envelope_production_operator import _session
    from .envelope_resident_history import detach

    source, bm, indices = _source(context)
    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    mode, scale = height_settings(context)
    metric = _metric_source(source)
    plan, wall, identity = _plan(source, bm, indices, mode=mode, source=metric)
    layout = _scaffold().layout(metric, plan.result, mode=mode, matrix_world=_IDENTITY, scale=scale)
    stage, info, (laid, named) = _commit(context, source, bm, plan, wall, identity, create_decal, layout)

    warnings = stage.warnings if stage else []
    current = controller.width_build
    if stage and current and current.decal_binding and current.decal_binding[1] == mesh_identity._token(stage.decal):
        try:
            detach(controller, forget=True)
        except Exception as exc:
            warnings.append(f"WALL_CUT_SESSION_RELEASE {exc}")
        finally:
            controller.width_build = None
    status = f"Wall UV updated on {len(wall.faces)} faces, linked decals updated: {int(stage is not None)}"
    return status + laid + layout_status(info), warnings + named


def layout_status(info):
    if not info:
        return ""
    fallback = next((d for d in info["diagnostics"] if d.startswith("HEIGHT_AXIS_")), None)
    axis = f"WORLD ({fallback})" if fallback else info["mode"]
    summary = f" | {axis} | {info['aligned']} aligned, {info['unsupported']} centered"
    turned = sum(note.startswith("HEIGHT_STRIP_TURNED ") for note in info["diagnostics"])
    if turned:
        summary += f", {turned} turned upright"
    if info["aligned"]:
        summary += f" | largest V offset {info['max_error']:.5g}"
    return summary

