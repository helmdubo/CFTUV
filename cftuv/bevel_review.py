"""Edit Mode preview and explicit face roles for Bevel."""

from collections import Counter

import bmesh
import bpy
import numpy as np
from bpy.props import EnumProperty

from .analysis_source_buffers import read_source_buffers
from .bevel_native import ROLE_ATTRIBUTE, review
from .bevel_provenance import PROOF, stamp_roles, valid_roles

_ROLES = {"AUTO": 0, "STRIP": 1, "JUNCTION": 2, "EXCLUDE": -1}
_ITEMS = (
    ("AUTO", "Auto", "Clear selected overrides, or reset all overrides on a stale mesh"),
    ("STRIP", "Strip", "Confirm selected faces as bevel strips"),
    ("JUNCTION", "Junction", "Confirm selected faces as bevel junctions"),
    ("EXCLUDE", "Exclude", "Mark selected faces as ordinary geometry"),
)
_COLORS = ((0.03, 0.65, 1.0, 0.75), (0.65, 0.12, 1.0, 0.8), (1.0, 0.12, 0.02, 0.9))
_active = None


def draw_bevel_review(layout):
    layout.operator("hotspotuv.review_bevel", icon="HIDE_OFF")
    row = layout.row(align=True)
    for role, label, _ in _ITEMS:
        row.operator("hotspotuv.bevel_role", text=label).role = role


def _objects(context):
    return [obj for obj in context.objects_in_mode_unique_data if obj.type == "MESH"]


def _role_layer(obj, bm):
    layer = bm.faces.layers.int.get(ROLE_ATTRIBUTE)
    if layer is None and obj.data.attributes.get(ROLE_ATTRIBUTE) is not None:
        raise ValueError(f"{obj.name} needs an integer face attribute named {ROLE_ATTRIBUTE}")
    return layer


def _role_change(obj, value):
    bm = bmesh.from_edit_mesh(obj.data)
    selected = [i for i, face in enumerate(bm.faces) if face.select and not face.hide]
    if not selected:
        return None
    layer = _role_layer(obj, bm)
    if layer is None and value == 0:
        return None
    for rows in (bm.verts, bm.edges, bm.faces):
        rows.index_update()
    source = read_source_buffers(obj)
    roles = (np.zeros(len(bm.faces), np.int32) if layer is None else
             np.fromiter((face[layer] for face in bm.faces), np.int32, len(bm.faces)))
    stale = not valid_roles(obj.data, source, roles.tobytes())
    if stale and value:
        raise ValueError(f"{obj.name} has stale bevel roles. Use Auto to reset all overrides on this mesh first")
    indices = np.flatnonzero(roles) if stale else [i for i in selected if roles[i] != value]
    if not len(indices):
        return None
    roles[indices] = value
    if roles.any() and bm.verts.layers.int.get(PROOF) is None and obj.data.attributes.get(PROOF) is not None:
        raise ValueError(f"{obj.name} needs an integer vertex attribute named {PROOF}")
    return obj, bm, layer, indices, source, roles, stale


class HOTSPOTUV_OT_BevelRole(bpy.types.Operator):
    bl_idname = "hotspotuv.bevel_role"
    bl_label = "Set Bevel Role"
    bl_description = "Set a role on selected visible faces. Auto resets all overrides on a stale mesh, including hidden faces"
    bl_options = {"REGISTER", "UNDO"}

    role: EnumProperty(name="Bevel role", items=_ITEMS, default="AUTO")

    @classmethod
    def poll(cls, context):
        return context.mode == "EDIT_MESH"

    def execute(self, context):
        value = _ROLES[self.role]
        try:
            changes = [change for obj in _objects(context) if (change := _role_change(obj, value))]
        except (ValueError, RuntimeError) as exc:
            self.report({"WARNING"}, str(exc))
            return {"CANCELLED"}
        if not changes:
            self.report({"INFO"}, "No changes. Select visible faces with a different bevel role")
            return {"CANCELLED"}
        close_review()
        total = 0
        for obj, bm, layer, indices, source, roles, stale in changes:
            if layer is None:
                layer = bm.faces.layers.int.new(ROLE_ATTRIBUTE)
            bm.faces.ensure_lookup_table()
            for index in indices:
                bm.faces[int(index)][layer] = value
            if roles.any():
                stamp_roles(bm, source, roles.tobytes())
            elif (proof := bm.verts.layers.int.get(PROOF)) is not None:
                bm.verts.layers.int.remove(proof)
            bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
            if stale:
                self.report({"WARNING"}, f"{obj.name} reset all {len(indices)} stale bevel roles")
            total += len(indices)
        self.report({"INFO"}, f"Bevel role {self.role.lower()} applied to {total} faces")
        return {"FINISHED"}


def _preview(context):
    points = ([], [], [])
    counts = [0, 0, 0]
    events = Counter()
    for obj in _objects(context):
        bm = bmesh.from_edit_mesh(obj.data)
        _role_layer(obj, bm)
        split = review(obj)
        events.update(dict(split.events))
        role = {index: i for i, group in enumerate((split.strip, split.node, split.unresolved)) for index in group}
        for face in bm.faces:
            if not face.hide and face.index in role:
                counts[role[face.index]] += 1
        for tri in bm.calc_loop_triangles():
            face = tri[0].face
            if not face.hide and face.index in role:
                points[role[face.index]].extend(tuple(obj.matrix_world @ loop.vert.co) for loop in tri)
    if not any(points):
        raise ValueError("Select visible bevel faces to review")
    strip, node, unknown = counts
    text = f"Blue strip {strip}   Purple junction {node}   Red unresolved {unknown}"
    if events:
        text += f" | {events['BEVEL_STRIP_CHAINS']} chains, {events['BEVEL_JUNCTIONS']} junctions"
        if events["BEVEL_MANUAL_ROLE"]:
            text += f" | BEVEL_MANUAL_ROLE {events['BEVEL_MANUAL_ROLE']}"
        if events["BEVEL_INTERRUPTED_STRIP"]:
            text += " | Incomplete strip"
        if events["BEVEL_CHAIN_BRANCH"]:
            text += " | Branched strip"
        if events["BEVEL_PROFILE_CONFLICT"]:
            text += " | Supporting panel selected"
        if events["BEVEL_INTERNAL_SEAM_PRESERVED"]:
            text += f" | Internal seams kept {events['BEVEL_INTERNAL_SEAM_PRESERVED']}"
    return points, text


def close_review():
    global _active
    overlay, _active = _active, None
    if overlay is not None:
        bpy.types.SpaceView3D.draw_handler_remove(overlay.handle, "WINDOW")
        try:
            overlay.area.header_text_set(None)
            overlay.area.tag_redraw()
        except ReferenceError:
            pass  # The viewport was closed.


class _Overlay:
    def __init__(self, context, points):
        self.obj, self.area = context.active_object, context.area
        self.points = points
        self.shader = None
        self.error = ""
        self.handle = bpy.types.SpaceView3D.draw_handler_add(self.draw, (), "WINDOW", "POST_VIEW")

    def current(self, context):
        return (context.mode == "EDIT_MESH" and context.active_object == self.obj and
                context.area == self.area and context.area is not None and context.area.type == "VIEW_3D")

    def draw(self):
        if self.error or not self.current(bpy.context):
            return
        try:
            self._draw_batches()
        except Exception as exc:  # GPU errors are reported and the preview closes on the next event.
            self.error = f"Bevel preview failed: {exc}"
            print(self.error, flush=True)

    def _draw_batches(self):
        import gpu
        from gpu_extras.batch import batch_for_shader

        if self.shader is None:
            self.shader = gpu.shader.from_builtin("UNIFORM_COLOR")
            self.batches = [(color, batch_for_shader(self.shader, "TRIS", {"pos": coords}))
                            for color, coords in zip(_COLORS, self.points) if coords]
        depth, blend, mask = gpu.state.depth_test_get(), gpu.state.blend_get(), gpu.state.depth_mask_get()
        try:
            gpu.state.depth_test_set("LESS_EQUAL")
            gpu.state.depth_mask_set(False)
            gpu.state.blend_set("ALPHA")
            self.shader.bind()
            for color, batch in self.batches:
                self.shader.uniform_float("color", color)
                batch.draw(self.shader)
        finally:
            gpu.state.depth_mask_set(mask)
            gpu.state.depth_test_set(depth)
            gpu.state.blend_set(blend)


class HOTSPOTUV_OT_ReviewBevel(bpy.types.Operator):
    bl_idname = "hotspotuv.review_bevel"
    bl_label = "Review Bevel"
    bl_description = "Preview selected face roles. Navigate the view, then press Enter or Esc to close"

    @classmethod
    def poll(cls, context):
        return context.mode == "EDIT_MESH" and context.area is not None and context.area.type == "VIEW_3D"

    def execute(self, context):
        global _active
        close_review()
        try:
            points, text = _preview(context)
        except (ValueError, RuntimeError) as exc:
            self.report({"WARNING"}, f"Cannot review bevel: {exc}")
            return {"CANCELLED"}
        self.report({"INFO"}, text)
        self._overlay = _active = _Overlay(context, points)
        context.area.header_text_set("Esc / Enter to close   |   " + text)
        context.area.tag_redraw()
        context.window_manager.modal_handler_add(self)
        return {"RUNNING_MODAL"}

    def modal(self, context, event):
        if _active is not self._overlay:
            return {"CANCELLED", "PASS_THROUGH"}
        if _active.error or not _active.current(context):
            if _active.error:
                self.report({"WARNING"}, _active.error)
            close_review()
            return {"CANCELLED", "PASS_THROUGH"}
        if event.value != "PRESS" or event.type.startswith(("WHEEL", "TRACKPAD", "NDOF")) or event.type in {
            "MIDDLEMOUSE", "LEFT_CTRL", "RIGHT_CTRL", "LEFT_SHIFT", "RIGHT_SHIFT", "LEFT_ALT", "RIGHT_ALT",
        }:
            return {"PASS_THROUGH"}
        close_review()
        if event.type in {"ESC", "RIGHTMOUSE"}:
            return {"CANCELLED"}
        return {"FINISHED"} if event.type in {"RET", "NUMPAD_ENTER"} else {"FINISHED", "PASS_THROUGH"}

    def cancel(self, context):
        if _active is self._overlay:
            close_review()
