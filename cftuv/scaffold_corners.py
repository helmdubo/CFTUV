"""Select Corners: select the edges where two patches meet at a seam in an outer or an inner corner, or the faces of the
bevel that stands there instead. Select Faces: the faces that look one way (G0 DD-59).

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
_FACES = {"UP": ("STRAIGHT", True), "DOWN": ("STRAIGHT", False), "VERTICAL": ("RIGHT", None),
          "SLOPE_UP": ("OTHER", True), "SLOPE_DOWN": ("OTHER", False)}


def _read_mesh(api, obj):
    """What the core is asked about, the mesh, its scene and its bevels; the faces of every bevel that is found; the notes.

    Hidden faces belong to their patches. The bevels are read as Unwrap reads them, before it asks what can be sewn. Where a
    bevel is refused, the seams of the user answer.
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
    return (context, to_scene, *bevels), trace.found or (), notes


def _read(api, obj):
    """The corners of the mesh, how many bevels are not among them, and the notes. A corner is (fold, lean, the indices of its
    edges, the indices of the faces of its bevel): one of the two is empty. A closed part without seams blocks Unwrap, not
    this: the seams of the other parts still answer.
    """
    mesh, found, notes = _read_mesh(api, obj)
    context = mesh[0]
    borders = [bool(patch.loop_ids) for patch in context.topology_snapshot.patches.values()]
    if any(borders) and not all(borders):
        notes.append(f"{obj.name}: closed parts without seams: {borders.count(False)}")
    facts = context.geometry_facts.chain_facts
    sharp = [(fold, lean, [int(facts[seam.chain_id].segments[i].source_edge_id[1:]) for i in row], ())
             for fold, lean, seam, row in api.corners(*mesh)]
    beveled = [(fold, lean, (), [int(face[1:]) for face in faces])
               for fold, lean, _, faces in api.bevel_corners(*mesh)]
    known = {face for *_, faces in beveled for face in faces}
    unread = sum(not strip <= known for strip in found) + sum(fold == "UNDEFINED" for fold, *_ in beveled)
    return sharp + beveled, unread, notes


def _read_faces(api, obj):
    """The faces of the mesh as (lean, up, index), how many bevels are among them, and the notes."""
    mesh, found, notes = _read_mesh(api, obj)
    faces = [(lean, up, int(face[1:])) for lean, up, face in api.face_sides(*mesh)]
    known = {face for *_, face in faces}
    return faces, sum(not known.isdisjoint(strip) for strip in found), notes


def _meshes(context, kind, extend, read, count, notes):
    """Every mesh of this Edit Mode with its answers, ready to be selected in.

    A mesh that cannot be read keeps what is selected and is named, the others go on.
    """
    api, found = bridge._scaffold(bevels=True), []
    for obj in context.objects_in_mode_unique_data:
        try:
            answers, unread, said = read(api, obj)
        except Exception as exc:
            notes.append(f"{obj.name} keeps its selected {kind}s: {exc}")
        else:
            found.append((obj, answers))
            count["unread"] += unread
            notes += said
    if not found:
        raise ValueError(" | ".join(notes))
    # In every object of this Edit Mode, the setting alone reaches the active one. Edges selected before stay beside faces.
    bpy.ops.mesh.select_mode(type=kind.upper(), **dict(use_extend=True, action="ENABLE") if kind == "face" and extend else {})
    for obj, answers in found:
        bm = bmesh.from_edit_mesh(obj.data)
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        if not extend:
            for element in (*bm.faces, *bm.edges, *bm.verts):
                element.select = False
            bm.select_history.clear()
        yield obj, bm, answers
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)


def _report(said, kind, count, left, notes):
    """What is said of a press, in one line, and the level."""
    if count["unread"]:
        said.append(f"{count['unread']} bevel{'s' * (count['unread'] != 1)} not read")
    left = [f"{count[name]} {name}" for name in left if count[name]]
    if left:
        said.append(f"{kind.capitalize()}s not selected: " + ", ".join(left))
    return " | ".join(said + [*dict.fromkeys(notes)]), "WARNING" if notes or not count["selected"] else "INFO"


def _select(context, side, direction, edges, extend):
    """Select the corners of this kind in every mesh of this Edit Mode: what is said of it, and the level."""
    asked, inclined, beveled = (_FOLDS[side], _LEANS[direction]), f"inclined {side.lower()}", edges == "BEVELED"
    kind, count, notes = "face" if beveled else "edge", Counter(), []
    for obj, bm, corners in _meshes(context, kind, extend, _read, count, notes):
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
    said = [f"{count['corners']} {side.lower()} {direction.lower()} corner{'s' * (count['corners'] != 1)}, "
            f"{count['selected']} {kind}{'s' * (count['selected'] != 1)}"]
    if count["other"]:
        said.append(f"{count['other']} more with Edges: {'Sharp' if beveled else 'Beveled'}")
    return _report(said, kind, count, (inclined, "not measured", "inside one patch", "hidden"), notes)


def _select_faces(context, facing, extend):
    """Select the faces that look this way in every mesh of this Edit Mode: what is said of it, and the level."""
    count, notes = Counter(), []
    for _, bm, faces in _meshes(context, "face", extend, _read_faces, count, notes):
        count["of bevels"] += len(bm.faces) - len(faces)
        for lean, up, face in faces:
            if (lean, up) == _FACES[facing]:
                count["hidden" if bm.faces[face].hide else "selected"] += 1
                bm.faces[face].select_set(not bm.faces[face].hide)
            count["not measured"] += lean is None
    said = [f"{facing.capitalize().replace('_', ' ')}: {count['selected']} face{'s' * (count['selected'] != 1)}"]
    return _report(said, "face", count, ("of bevels", "not measured", "hidden"), notes)


_EXTEND = bpy.props.BoolProperty(name="Extend", description="Add to the selection instead of replacing it", options={"SKIP_SAVE"})


class _Press:
    """What the buttons of the row Select have in common."""
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "EDIT"

    def invoke(self, context, event):
        self.extend |= event.shift
        return self.execute(context)

    def execute(self, context):
        try:
            status, level = self.select(context)
        except Exception as exc:
            self.report({"ERROR"}, f"{self.bl_label} failed. {exc}")
            return {"CANCELLED"}
        self.report({level}, status)
        return {"FINISHED"}


class HOTSPOTUV_OT_SelectCorners(_Press, bpy.types.Operator):
    bl_idname = "hotspotuv.select_corners"
    bl_label = "Select Corners"
    bl_description = ("Select the edges of all corners of one kind, at the seams where two patches meet, or the faces of the "
                      "bevels between two walls. Shift adds to the selection. UVs and seams stay. Not measured: a face beside "
                      "the edge is turned over or has no area, or more than two faces meet there")

    side: bpy.props.EnumProperty(name="Side", default="OUTER", items=(
        ("OUTER", "Outer", "Like the edge of a cube"), ("INNER", "Inner", "Like the edge of a cube turned inside out")))
    direction: bpy.props.EnumProperty(name="Direction", default="VERTICAL", items=(
        ("VERTICAL", "Vertical", "Along the vertical of the scene"), ("HORIZONTAL", "Horizontal", "Across the vertical of the scene")))
    edges: bpy.props.EnumProperty(name="Edges", default="SHARP", items=(
        ("SHARP", "Sharp", "The two walls meet at one seam. A bevel that was not read answers here, by each of its seams"),
        ("BEVELED", "Beveled", "A bevel stands between the two walls: its faces are selected")))
    extend: _EXTEND

    def select(self, context):
        return _select(context, self.side, self.direction, self.edges, self.extend)


class HOTSPOTUV_OT_SelectFaces(_Press, bpy.types.Operator):
    bl_idname = "hotspotuv.select_faces"
    bl_label = "Select Faces"
    bl_description = ("Select all faces that look one way in the scene: floors, ceilings, walls or slopes. Each face answers by "
                      "its own normal. The faces of the bevels that were read are left out, they belong to a corner. Shift adds "
                      "to the selection. UVs and seams stay. Not measured: a face without area")

    facing: bpy.props.EnumProperty(name="Facing", default="UP", items=(
        ("UP", "Up", "Floors, window sills, the tops of walls"),
        ("DOWN", "Down", "Ceilings, the tops of openings as seen from below"),
        ("VERTICAL", "Vertical", "Walls and the sides of openings"),
        ("SLOPE_UP", "Slope Up", "Inclined and seen from above, as a roof. A bevel that was not read answers here too"),
        ("SLOPE_DOWN", "Slope Down", "Inclined and seen from below, as the underside of a stair")))
    extend: _EXTEND

    def select(self, context):
        return _select_faces(context, self.facing, self.extend)
