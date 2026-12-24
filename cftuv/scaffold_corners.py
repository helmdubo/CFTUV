"""Select Corners: select the edges where two patches meet at a seam in an outer or an inner corner (G0 DD-59).

Only the selection and the select mode change. The core answers for the whole mesh, this file picks what was asked and names the rest.
"""

from collections import Counter
from dataclasses import replace
from types import SimpleNamespace

import bmesh
import bpy

from . import envelope_wall_cut as bridge
from .scaffold_bevel import RoleReview
from .scaffold_uv_operator import _relations, with_bevel_roles

_FOLDS = {"OUTER": "CONVEX", "INNER": "CONCAVE"}
_LEANS = {"VERTICAL": "STRAIGHT", "HORIZONTAL": "RIGHT"}


def _read(api, obj):
    """The rows of edges with one answer at the seams of the mesh, (fold, lean, the indices of the edges), and the notes.

    Hidden faces belong to their patches. A closed part without seams blocks Unwrap, not this: the seams of the other parts
    still answer. The bevels are read as Unwrap reads them, before it asks what can be sewn. The seams of the user answer
    where a bevel is refused.
    """
    to_scene = obj.matrix_world.to_3x3()
    if not to_scene.determinant():
        raise ValueError("SCAFFOLD_UV_INVALID_TRANSFORM zero scale: the object has no vertical")
    source = api.read(SimpleNamespace(object=obj), include_face_strength=False)
    source = replace(source, selected_face_ids=tuple(source.faces))  # In Edit Mode the reader takes the selected faces alone.
    owner, notes = SimpleNamespace(active_object=obj), []

    def read(roles, _inferred, warnings):
        review = roles and RoleReview(obj.data, roles)
        context, _, binding = _relations(owner, api, roles, warnings, review, source, joins=False)
        if review:
            review.finish()  # read again without the borders laid around the refused bevels
        return context, binding

    try:
        context, _ = with_bevel_roles(owner, read)
    except ValueError as exc:  # a bevel the user marked is refused with all the others
        context, _ = read(None, False, [])
        notes.append(f"{obj.name}: no bevel is read, {exc}")
    borders = [bool(patch.loop_ids) for patch in context.topology_snapshot.patches.values()]
    if any(borders) and not all(borders):
        notes.append(f"{obj.name}: closed parts without seams: {borders.count(False)}")
    facts = context.geometry_facts.chain_facts
    return [(fold, lean, [int(facts[seam.chain_id].segments[i].source_edge_id[1:]) for i in row])
            for fold, lean, seam, row in api.corners(context, to_scene)], notes


def _select(context, side, direction, extend):
    """Select the corners of this kind in every mesh of this Edit Mode: what is said of it, and the level.

    A mesh that cannot be read keeps its selected edges and is named, the others go on.
    """
    api, asked, count = bridge._scaffold(bevels=True), (_FOLDS[side], _LEANS[direction]), Counter()
    read, notes, inclined = [], [], f"inclined {side.lower()}"
    for obj in context.objects_in_mode_unique_data:
        try:
            rows, said = _read(api, obj)
        except Exception as exc:
            notes.append(f"{obj.name} keeps its selected edges: {exc}")
        else:
            read.append((obj, rows))
            notes += said
    if not read:
        raise ValueError(" | ".join(notes))
    bpy.ops.mesh.select_mode(type="EDGE")  # in every object of this Edit Mode, the setting alone reaches the active one
    for obj, rows in read:
        bm = bmesh.from_edit_mesh(obj.data)
        bm.edges.ensure_lookup_table()
        if not extend:
            for element in (*bm.faces, *bm.edges, *bm.verts):
                element.select = False
            bm.select_history.clear()
        rest = {edge for edge in bm.edges if edge.seam and len(edge.link_faces) > 1}
        for fold, lean, row in rows:
            row = [bm.edges[i] for i in row if bm.edges[i].is_manifold]  # of three or more faces no two are the sides
            rest.difference_update(row)
            seen = [edge for edge in row if not edge.hide]
            if (fold, lean) == asked:
                for edge in seen:
                    edge.select_set(True)
                count.update(corners=int(bool(seen)), edges=len(seen), hidden=len(row) - len(seen))
            elif fold == "UNDEFINED":
                count["not measured"] += len(row)
            elif (fold, lean) == (asked[0], "OTHER"):
                count[inclined] += len(row)
        for edge in rest:
            count["inside one patch" if edge.is_manifold else "not measured"] += 1
        if not any(edge.seam for edge in bm.edges):
            notes.append(f"{obj.name} has no seams")
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
    status = (f"{count['corners']} {side.lower()} {direction.lower()} corner{'s' * (count['corners'] != 1)}, "
              f"{count['edges']} edge{'s' * (count['edges'] != 1)}")
    left = [f"{count[name]} {name}" for name in (inclined, "not measured", "inside one patch", "hidden") if count[name]]
    said = [status] + ["Edges not selected: " + ", ".join(left)] * bool(left) + notes
    return " | ".join(said), "WARNING" if notes or not count["edges"] else "INFO"


class HOTSPOTUV_OT_SelectCorners(bpy.types.Operator):
    bl_idname = "hotspotuv.select_corners"
    bl_label = "Select Corners"
    bl_description = ("Select the edges of all corners of one kind, at the seams where two patches meet. Shift adds to the "
                      "selection. UVs and seams stay. Not measured: a face beside the edge is turned over or has no area, "
                      "or more than two faces meet there")
    bl_options = {"REGISTER", "UNDO"}

    side: bpy.props.EnumProperty(name="Side", default="OUTER", items=(
        ("OUTER", "Outer", "Like the edge of a cube"), ("INNER", "Inner", "Like the edge of a cube turned inside out")))
    direction: bpy.props.EnumProperty(name="Direction", default="VERTICAL", items=(
        ("VERTICAL", "Vertical", "Along the vertical of the scene"), ("HORIZONTAL", "Horizontal", "Across the vertical of the scene")))
    extend: bpy.props.BoolProperty(name="Extend", description="Add to the selection instead of replacing it",
                                   options={"SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "EDIT"

    def invoke(self, context, event):
        self.extend |= event.shift
        return self.execute(context)

    def execute(self, context):
        try:
            status, level = _select(context, self.side, self.direction, self.extend)
        except Exception as exc:
            self.report({"ERROR"}, f"Select Corners failed. {exc}")
            return {"CANCELLED"}
        self.report({level}, status)
        return {"FINISHED"}
