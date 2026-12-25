"""Select Corners: select the edges where two patches meet at a seam in an outer or an inner corner, or the faces of the
bevel that stands there instead (G0 DD-59).

Only the selection and the select mode change. The core answers for the whole mesh, this file picks what was asked and names the rest.
"""

from collections import Counter
from dataclasses import replace
from types import SimpleNamespace

import bmesh
import bpy

from . import envelope_wall_cut as bridge
from .scaffold_bevel import RoleReview, UVTrace
from .scaffold_uv_operator import _relations, with_bevel_roles

_FOLDS = {"OUTER": "CONVEX", "INNER": "CONCAVE"}
_LEANS = {"VERTICAL": "STRAIGHT", "HORIZONTAL": "RIGHT"}


def _read(api, obj):
    """The corners of the mesh, how many bevels are refused, and the notes. A corner is (fold, lean, the indices of its
    edges, the indices of the faces of its bevel): one of the two is empty.

    Hidden faces belong to their patches. A closed part without seams blocks Unwrap, not this: the seams of the other parts
    still answer. The bevels are read as Unwrap reads them, before it asks what can be sewn. Where a bevel is refused, the
    seams of the user answer.
    """
    to_scene = obj.matrix_world.to_3x3()
    if not to_scene.determinant():
        raise ValueError("SCAFFOLD_UV_INVALID_TRANSFORM zero scale: the object has no vertical")
    source = api.read(SimpleNamespace(object=obj), include_face_strength=False)
    source = replace(source, selected_face_ids=tuple(source.faces))  # In Edit Mode the reader takes the selected faces alone.
    owner, trace, notes = SimpleNamespace(active_object=obj), UVTrace({}), []

    def read(roles, _inferred, warnings):
        review = roles and RoleReview(obj.data, roles)
        context, _, binding = _relations(owner, api, roles, warnings, review, source, joins=False)
        if review:
            review.finish()  # read again without the borders laid around the refused bevels
        return context, () if binding is None else (binding,)

    try:
        context, bevels = with_bevel_roles(owner, read, trace=trace)
    except ValueError as exc:  # a bevel the user marked is refused with all the others
        context, bevels = read(None, False, [])
        notes.append(f"{obj.name}: no bevel is read, {exc}")
    if trace.found is None and not notes:
        notes.append("Bevel detection unavailable")
    borders = [bool(patch.loop_ids) for patch in context.topology_snapshot.patches.values()]
    if any(borders) and not all(borders):
        notes.append(f"{obj.name}: closed parts without seams: {borders.count(False)}")
    facts = context.geometry_facts.chain_facts
    sharp = [(fold, lean, [int(facts[seam.chain_id].segments[i].source_edge_id[1:]) for i in row], ())
             for fold, lean, seam, row in api.corners(context, to_scene, *bevels)]
    beveled = [(fold, lean, (), [int(face[1:]) for face in faces])
               for fold, lean, _, faces in api.bevel_corners(context, to_scene, *bevels)]
    known = {face for *_, faces in beveled for face in faces}
    return sharp + beveled, sum(not strip <= known for strip in trace.found or ()), notes


def _select(context, side, direction, edges, extend):
    """Select the corners of this kind in every mesh of this Edit Mode: what is said of it, and the level.

    A mesh that cannot be read keeps what is selected and is named, the others go on.
    """
    api, asked, count = bridge._scaffold(bevels=True), (_FOLDS[side], _LEANS[direction]), Counter()
    read, notes, inclined, beveled = [], [], f"inclined {side.lower()}", edges == "BEVELED"
    for obj in context.objects_in_mode_unique_data:
        try:
            corners, refused, said = _read(api, obj)
        except Exception as exc:
            notes.append(f"{obj.name} keeps its selected {'faces' if beveled else 'edges'}: {exc}")
        else:
            read.append((obj, corners))
            count["refused"] += refused
            count["unread"] += refused + sum(fold == "UNDEFINED" and bool(faces) for fold, *_, faces in corners)
            notes += said
    if not read:
        raise ValueError(" | ".join(notes))
    # In every object of this Edit Mode, the setting alone reaches the active one. Edges selected before stay beside faces.
    bpy.ops.mesh.select_mode(type="FACE" if beveled else "EDGE",
                             **dict(use_extend=True, action="ENABLE") if beveled and extend else {})
    for obj, corners in read:
        bm = bmesh.from_edit_mesh(obj.data)
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        if not extend:
            for element in (*bm.faces, *bm.edges, *bm.verts):
                element.select = False
            bm.select_history.clear()
        rest = {edge for edge in bm.edges if edge.seam and len(edge.link_faces) > 1}
        for fold, lean, row, faces in corners:
            row = [bm.edges[i] for i in row if bm.edges[i].is_manifold]  # of three or more faces no two are the sides
            rest.difference_update(row)
            row += [bm.faces[i] for i in faces]
            seen = [element for element in row if not element.hide]
            if bool(faces) != beveled:
                count["other"] += (fold, lean) == asked and bool(seen)
            elif (fold, lean) == asked:
                for element in seen:
                    element.select_set(True)
                count.update(corners=int(bool(seen)), selected=len(seen), hidden=len(row) - len(seen))
            elif fold == "UNDEFINED" and not beveled:
                count["not measured"] += len(row)
            elif (fold, lean) == (asked[0], "OTHER"):
                count[inclined] += len(row)
        for edge in rest if not beveled else ():
            count["inside one patch" if edge.is_manifold else "not measured"] += 1
        if not (beveled or any(edge.seam for edge in bm.edges)):
            notes.append(f"{obj.name} has no seams")
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
    said = [f"{count['corners']} {side.lower()} {direction.lower()} corner{'s' * (count['corners'] != 1)}, "
            f"{count['selected']} {'face' if beveled else 'edge'}{'s' * (count['selected'] != 1)}"]
    if count["other"]:
        said.append(f"{count['other']} more with Edges: {'Sharp' if beveled else 'Beveled'}")
    if count["unread"]:
        s, their = ("", "its") if count["unread"] == 1 else ("s", "their")  # but not those of a bevel without two walls
        said.append(f"{count['unread']} bevel{s} not read"
                    + f": {their} seams answer as Sharp" * (count["refused"] == count["unread"]))
    left = [f"{count[name]} {name}" for name in (inclined, "not measured", "inside one patch", "hidden") if count[name]]
    if left:
        said.append(f"{'Faces' if beveled else 'Edges'} not selected: " + ", ".join(left))
    return " | ".join(said + [*dict.fromkeys(notes)]), "WARNING" if notes or not count["selected"] else "INFO"


class HOTSPOTUV_OT_SelectCorners(bpy.types.Operator):
    bl_idname = "hotspotuv.select_corners"
    bl_label = "Select Corners"
    bl_description = ("Select the edges of all corners of one kind, at the seams where two patches meet, or the faces of the "
                      "bevels between two walls. Shift adds to the selection. UVs and seams stay. Not measured: a face beside "
                      "the edge is turned over or has no area, or more than two faces meet there")
    bl_options = {"REGISTER", "UNDO"}

    side: bpy.props.EnumProperty(name="Side", default="OUTER", items=(
        ("OUTER", "Outer", "Like the edge of a cube"), ("INNER", "Inner", "Like the edge of a cube turned inside out")))
    direction: bpy.props.EnumProperty(name="Direction", default="VERTICAL", items=(
        ("VERTICAL", "Vertical", "Along the vertical of the scene"), ("HORIZONTAL", "Horizontal", "Across the vertical of the scene")))
    edges: bpy.props.EnumProperty(name="Edges", default="SHARP", items=(
        ("SHARP", "Sharp", "The two walls meet at one seam. A bevel that was refused or not found answers here, by each of its seams"),
        ("BEVELED", "Beveled", "A bevel stands between the two walls: its faces are selected")))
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
            status, level = _select(context, self.side, self.direction, self.edges, self.extend)
        except Exception as exc:
            self.report({"ERROR"}, f"Select Corners failed. {exc}")
            return {"CANCELLED"}
        self.report({level}, status)
        return {"FINISHED"}
