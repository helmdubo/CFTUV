"""Pick a patch or a quilt in the 3D viewport: the one under the cursor is lit, a click selects it whole. Only the selection
changes. The mesh is read on entry, and again if another window changes it; a move of the mouse casts one ray."""

import bmesh
import bpy
from mathutils import Vector
from mathutils.bvhtree import BVHTree

from .scaffold_bevel import asked

_FILL = (.1, .75, 1., .35)
# The events that turn the view go on to Blender. With Ctrl three of them change the selection or the camera.
_VIEW = ("MIDDLEMOUSE", "WHEEL", "TRACKPAD", "MOUSEROTATE", "MOUSESMARTZOOM", "NDOF_", "NUMPAD_")
_NO_VIEW_WITH_CTRL = {"NUMPAD_PLUS", "NUMPAD_MINUS", "NUMPAD_0"}
_active = None


def _flood(bm, joined):
    """The number of the piece of every face, by face index: a piece goes on over an edge of two faces that joined accepts."""
    labels, count = [-1] * len(bm.faces), 0
    for start in bm.faces:
        if labels[start.index] < 0:
            labels[start.index], stack = count, [start]
            while stack:
                for edge in stack.pop().edges:
                    for face in edge.link_faces if len(edge.link_faces) == 2 and joined(edge) else ():
                        if labels[face.index] < 0:
                            labels[face.index] = count
                            stack.append(face)
            count += 1
    return labels


def patch_labels(bm, bevels):
    """The number of the patch of every face, by face index: faces lie together up to seams, edges without two faces and the
    borders of these strips and junctions."""
    part = {face: i for i, faces in enumerate(bevels) for face in faces}
    return _flood(bm, lambda edge: not edge.seam and len({part.get(face.index) for face in edge.link_faces}) == 1)


def quilt_labels(bm, uv):
    """The same by the map uv, whatever the seams: an edge joins if both faces have both its ends at the same UV."""
    def ends(loop):  # tuples compare exactly: two Vectors one float32 step apart are equal
        return {corner.vert: corner[uv].uv[:] for corner in (loop, loop.link_loop_next)}

    return _flood(bm, lambda edge: ends(edge.link_loops[0]) == ends(edge.link_loops[1]))


class _Pick:
    """One run of the mode: the pieces of the mesh, the ray and the fill of the piece under the cursor."""

    def __init__(self, context):
        self.area, self.obj, self.mesh = context.area, context.active_object, context.active_object.data
        self.level, self.error = "patch", ""
        self.read()
        self.handle = bpy.types.SpaceView3D.draw_handler_add(self.draw, (), "WINDOW", "POST_VIEW")

    def count(self):
        bm = bmesh.from_edit_mesh(self.mesh)
        return len(bm.verts), len(bm.edges), len(bm.faces)

    def read(self):
        """All that goes by the number of a face, and so nothing is lit."""
        self.lit = self.batch = None
        self.size, bm = self.count(), bmesh.from_edit_mesh(self.mesh)
        bm.verts.index_update()
        bm.faces.index_update()
        self.points = [vert.co[:] for vert in bm.verts]
        # Hidden faces belong to their patch, but the ray and the fill do not see them.
        triangles = [t for t in bm.calc_loop_triangles() if not t[0].face.hide]
        self.corners = [[loop.vert.index for loop in t] for t in triangles]
        self.faces = [t[0].face.index for t in triangles]
        self.tree = BVHTree.FromPolygons(self.points, self.corners, all_triangles=True)
        self.labels = {"patch": patch_labels(bm, asked(self.obj))}
        if (uv := bm.loops.layers.uv.active) is not None:
            self.labels["quilt"] = quilt_labels(bm, uv)

    def header(self):
        self.area.header_text_set(f"Pick {self.level}   |   LMB: select   |   Shift+LMB: add   |   Tab: patch / quilt   |   Esc, RMB: done")

    def face_at(self, region, view, x, y):
        """The nearest visible face under a point of the region: the ray starts at the near clip, in the space of the mesh."""
        if self.count() != self.size:  # Another window added or removed a part of the mesh: the numbers are of other faces now.
            self.read()
        eye, x, y = view.window_matrix.inverted(), 2 * x / region.width - 1, 2 * y / region.height - 1
        near, ahead = (p.xyz / p.w for p in (eye @ Vector((x, y, depth, 1)) for depth in (-1, 0)))
        back = (view.view_matrix @ self.obj.matrix_world).inverted()
        hit = self.tree.ray_cast(back @ near, back.to_3x3() @ (ahead - near))[2]
        return None if hit is None else self.faces[hit]

    def light(self, face):
        """Light the piece of this face. What is drawn is built again only for another piece."""
        lit = None if face is None else (self.level, self.labels[self.level][face])
        if lit != self.lit:
            self.lit, self.batch = lit, None
            self.area.tag_redraw()

    def select(self, extend):
        if not extend:
            bpy.ops.mesh.select_all(action="DESELECT")  # in every object of this Edit Mode
        level, piece = self.lit
        for face, label in zip(bmesh.from_edit_mesh(self.mesh).faces, self.labels[level]):
            if label == piece:
                face.select_set(True)
        bmesh.update_edit_mesh(self.mesh, loop_triangles=False, destructive=False)

    def draw(self):
        if self.error or self.lit is None or bpy.context.area != self.area:
            return
        import gpu
        from gpu_extras.batch import batch_for_shader

        state, view = gpu.state, gpu.matrix.get_projection_matrix()
        depth, mask, blend = state.depth_test_get(), state.depth_mask_get(), state.blend_get()
        try:
            shader = gpu.shader.from_builtin("UNIFORM_COLOR")
            if self.batch is None:
                labels, piece = self.labels[self.lit[0]], self.lit[1]
                self.batch = batch_for_shader(shader, "TRIS", {"pos": [
                    self.points[v] for face, corners in zip(self.faces, self.corners) if labels[face] == piece for v in corners]})
            # On the surface itself the fill would flicker: Blender's own offset of edit overlays (GPU_polygon_offset_calc).
            if view[3][3]:  # orthographic
                view[2][3] += view[2][2] * .005 / max(abs(view[0][0]), abs(view[1][1]))
            else:
                view[2][3] *= 1.00125
            state.depth_test_set("LESS_EQUAL")
            state.depth_mask_set(False)
            state.blend_set("ALPHA")
            with gpu.matrix.push_pop(), gpu.matrix.push_pop_projection():
                gpu.matrix.multiply_matrix(self.obj.matrix_world)
                gpu.matrix.load_projection_matrix(view)
                shader.bind()
                shader.uniform_float("color", _FILL)
                self.batch.draw(shader)
        except Exception as exc:  # the next event ends the mode: a callback is not removed while it runs
            self.error = f"{type(exc).__name__}: {exc}"
        finally:
            state.blend_set(blend)
            state.depth_mask_set(mask)
            state.depth_test_set(depth)


def close(*_args):
    """The mode ends, whoever ends it: no draw handler, no watcher and no header are left."""
    global _active
    pick, _active = _active, None
    for hooks, watcher in _watchers():
        if watcher in hooks:
            hooks.remove(watcher)
    if pick is not None:
        bpy.types.SpaceView3D.draw_handler_remove(pick.handle, "WINDOW")
        for area in (area for window in bpy.context.window_manager.windows for area in window.screen.areas):
            if area == pick.area:  # it may be gone
                area.header_text_set(None)
                area.tag_redraw()


def _updated(*_args):
    obj = bpy.context.view_layer.objects.active
    if _active and (obj != _active.obj or obj.mode != "EDIT"):
        close()


def _watchers():
    h = bpy.app.handlers  # another window can undo or leave Edit Mode; the load of a file cancels the operator
    return (h.undo_pre, close), (h.redo_pre, close), (h.depsgraph_update_post, _updated)


def _under(area, event):
    """The window region of the viewport under the cursor and its view; two None over a panel, a header, another editor."""
    under = [r for r in area.regions if 0 <= event.mouse_x - r.x < r.width and 0 <= event.mouse_y - r.y < r.height]
    if [region.type for region in under] != ["WINDOW"]:
        return None, None
    space, windows = area.spaces.active, [region for region in area.regions if region.type == "WINDOW"]
    return under[0], (space.region_quadviews if len(windows) > 1 else [space.region_3d])[windows.index(under[0])]


def _navigates(event, inputs):
    if event.type == "LEFTMOUSE":
        return event.alt and inputs.use_mouse_emulate_3_button
    return event.type.startswith(_VIEW) and not (event.ctrl and event.type in _NO_VIEW_WITH_CTRL)


class HOTSPOTUV_OT_PickPatch(bpy.types.Operator):
    bl_idname = "hotspotuv.pick_patch"
    bl_label = "Pick Patch"
    bl_description = "Click a patch to select it whole, Shift adds. Tab switches to quilts of the active UV map, Esc ends. UVs stay"
    bl_options = {"UNDO"}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode in {"OBJECT", "EDIT"} and getattr(context.area, "type", "") == "VIEW_3D"

    def invoke(self, context, _event):
        global _active
        close()
        self.pick, self.changes, tools = None, [], context.tool_settings
        try:
            if context.mode != "EDIT_MESH":
                bpy.ops.object.mode_set(mode="EDIT")
                self.changes.append("Edit Mode")
            if tuple(tools.mesh_select_mode) != (False, False, True):
                bpy.ops.mesh.select_mode(type="FACE")
                self.changes.append("face select")
            if not tools.use_uv_select_sync:
                tools.use_uv_select_sync = True
                self.changes.append("UV Sync Selection")
            self.pick = _active = _Pick(context)
            for hooks, watcher in _watchers():
                hooks.append(watcher)
            self.pick.header()
            context.window_manager.modal_handler_add(self)
        except Exception as exc:
            return self._leave(exc)
        if self.changes:
            self.report({"INFO"}, f"Pick turned on {', '.join(self.changes)}")
        return {"RUNNING_MODAL"}

    def modal(self, context, event):
        pick, kind, press = self.pick, event.type, event.value == "PRESS"
        try:
            _updated()
            if pick is not _active or pick.error or context.area != pick.area:  # ended from outside
                return self._leave(pick.error) | {"PASS_THROUGH"}
            if _navigates(event, context.preferences.inputs):
                return {"PASS_THROUGH"}
            region, view = _under(pick.area, event)
            if press and kind in {"LEFTMOUSE", "RIGHTMOUSE"} and region is None:
                return self._leave() | {"PASS_THROUGH"}
            if press and kind in {"ESC", "RIGHTMOUSE"}:
                return self._leave()
            if press and kind == "TAB" and "quilt" not in pick.labels:
                self.report({"WARNING"}, "No active UV map: there are no quilts to pick")
            elif press and kind == "TAB":
                pick.level = "quilt" if pick.level == "patch" else "patch"
                pick.header()
            if kind == "MOUSEMOVE" or press and kind in {"TAB", "LEFTMOUSE"}:
                pick.light(region and pick.face_at(region, view, event.mouse_x - region.x, event.mouse_y - region.y))
            if press and kind == "LEFTMOUSE" and pick.lit is not None:
                self.changes.append("selection")
                pick.select(event.shift)
        except Exception as exc:
            return self._leave(exc)
        # A button of a panel answers a click only if it has seen the cursor come.
        return {"PASS_THROUGH"} if kind == "MOUSEMOVE" else {"RUNNING_MODAL"}

    def cancel(self, _context):
        self._leave()

    def _leave(self, error=None):
        """One undo step for the whole run, and none if it changed nothing."""
        if error:
            self.report({"ERROR"}, f"Pick failed: {error}")
        if self.pick is _active:
            close()
        return {"FINISHED"} if self.changes else {"CANCELLED"}
