"""Select, grow and mark seams from the same native bevel analysis."""

from __future__ import annotations

import bmesh
import bpy
from bpy.props import BoolProperty, FloatProperty

from .bevel_faces import (
    BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS,
    BEVEL_SELECT_MAX_WIDTH,
    BEVEL_SELECT_NONE_FOUND,
    selection_console_lines,
    selection_line,
)
from .bevel_faces_blender import apply_face_selection
from .bevel_seed import BEVEL_SEED_NOT_BEVEL
from . import bevel_native


class HOTSPOTUV_OT_SelectBevelFaces(bpy.types.Operator):
    """BEVEL_SELECT_FACES_V1: предложение выделения граней бевела перед нажатием по граням; владелец правит его руками, нажатие считает выделение правдой."""

    bl_idname = "hotspotuv.select_bevel_faces"
    bl_label = "Select Bevel Faces"
    bl_description = (
        "Select the bevel faces (strips and nodes) of every mesh in Edit Mode: using local geometry and Face Strength. "
        "The whole mesh is scanned, the current selection is ignored; Shift-click extends it. "
        "Grow (the Grow Bevel button) instead takes the selected faces as seeds: only their bevel group is selected"
    )
    bl_options = {"REGISTER", "UNDO"}

    extend: BoolProperty(
        name="Extend",
        description="Add the bevel faces to the selection instead of replacing it",
        default=False, options={"SKIP_SAVE"},
    )
    grow: BoolProperty(
        name="Grow From Selection",
        description="BEVEL_SELECT_GROW_EXPLICIT_V1: the selected faces are seeds and only their bevel group is selected (the seeds stay "
                    "selected); off - the whole mesh is scanned and the selection is ignored",
        default=False, options={"SKIP_SAVE"},
    )
    max_width: FloatProperty(
        name="Max Bevel Width",
        description="Whole-mesh search limit in scene units. Symmetric multi-segment profiles use the setback from the original edge. "
                    "Other rows use band width. Grow Bevel measures from the selected faces",
        default=BEVEL_SELECT_MAX_WIDTH, min=1e-4, soft_max=1.0, subtype="DISTANCE",
    )

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "EDIT"

    def invoke(self, context, event):
        if event.shift:
            self.extend = True
        return self.execute(context)

    def _select(self, obj):
        """Предложение для объекта: «Grow» - от выделенных граней (семян), иначе весь меш; режим явный (BEVEL_SELECT_GROW_EXPLICIT_V1)."""

        return bevel_native.select_proposal(obj, self.grow, self.max_width)

    def execute(self, context):
        objects = [obj for obj in getattr(context, "objects_in_mode_unique_data", ()) if obj.type == "MESH"] or [context.active_object]
        try:
            found = [(obj, self._select(obj)) for obj in objects]
        except (RuntimeError, ValueError) as exc:
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}
        total = [selection for _obj, selection in found if selection.faces]
        if total:
            context.tool_settings.mesh_select_mode = (False, False, True)
            for obj, selection in found:
                if selection.faces:  # BEVEL_SELECT_NONE_FOUND / BEVEL_SEED_NOT_BEVEL: выделение этого объекта не тронуто
                    apply_face_selection(bmesh.from_edit_mesh(obj.data), selection.faces | selection.seeds, self.extend)
                    bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
        for obj, selection in found:
            for line in selection_console_lines(obj.name, selection):
                print(line, flush=True)
        strips = sum(len(selection.strip) for selection in total)
        nodes = sum(len(selection.node) for selection in total)
        seeds = sum(len(selection.seeds) for _obj, selection in found)
        line = (
            f"Select Bevel Faces{' (extend)' if self.extend and not self.grow else ''}{f' grown from {seeds} seeds' if self.grow else ''}: "
            f"{strips + nodes} faces ({strips} strip / {nodes} node) | "
            + "; ".join(selection_line(obj.name, selection) for obj, selection in found)
        )
        print(f"[CFTUV][BevelSelect] {line}", flush=True)
        guessed = any(
            selection.outcome in (BEVEL_SELECT_NONE_FOUND, BEVEL_SEED_NOT_BEVEL) or selection.source == BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS
            or any(name in (BEVEL_SEED_NOT_BEVEL, "BEVEL_REVIEW_NEEDED") for name, _count in selection.events)
            for _obj, selection in found
        )
        self.report({"WARNING" if guessed else "INFO"}, line)
        return {"FINISHED"} if total else {"CANCELLED"}


class HOTSPOTUV_OT_SeamBevel(bpy.types.Operator):
    """BEVEL_SEAM_MARK_V1: швы разметки по выделенным граням бевела - граница выделения и разрез «узел | полоса»."""

    bl_idname = "hotspotuv.seam_bevel"
    bl_label = "Seam Bevel"
    bl_description = (
        "Mark UV seams around the selected bevel faces: the selection boundary (rails, node edges to the original faces) and every "
        "node | strip edge, so each node becomes its own patch and the rail seams meet the node seams at junction points. "
        "Inspect the shared strip and junction roles with Review Bevel before marking. "
        "Existing seams are kept. If the selection cuts a strip or includes a detected support, start from one bevel face and use Grow Bevel"
    )
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "EDIT"

    def execute(self, context):
        objects = [obj for obj in getattr(context, "objects_in_mode_unique_data", ()) if obj.type == "MESH"] or [context.active_object]
        parts, marked = [], 0
        try:
            plans = [(obj, bevel_native.roles(obj)) for obj in objects]
        except (RuntimeError, ValueError) as exc:
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}
        for obj, (split, *_) in plans:
            problem = bevel_native.selection_problem(split)
            if problem:
                self.report({"WARNING"}, f"{obj.name} {problem[0]} - {problem[1]}")
                return {"CANCELLED"}
        for obj, (split, selected, boundary, cuts, _, _, _) in plans:
            if not selected:
                continue
            bm = bmesh.from_edit_mesh(obj.data)
            edges = boundary | cuts
            bm.edges.ensure_lookup_table()
            added = [bm.edges[index] for index in sorted(edges) if not bm.edges[index].seam]
            for edge in added:
                edge.seam = True
            if added:
                bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
            marked += len(added)
            events = ", ".join(f"{name} {count}" for name, count in split.events)
            parts.append(
                f"{obj.name}: {len(edges)} seam edges ({len(added)} new), {len(split.strip)} strip / {len(split.node)} node"
                f"{f', {len(split.unresolved)} unresolved' if split.unresolved else ''} ({split.source}{f'; {events}' if events else ''})"
            )
        if not parts:
            self.report({"WARNING"}, "Seam Bevel: BEVEL_FACES_EMPTY_SELECTION - select the bevel faces (or a node) first")
            return {"CANCELLED"}
        line = f"Seam Bevel: {marked} new seam edges | " + "; ".join(parts)
        print(f"[CFTUV][BevelSeam] {line}", flush=True)
        self.report({"INFO"}, line)
        return {"FINISHED"}


def draw_bevel_linked_menu(self, _context):
    layout = self.layout
    layout.separator()
    layout.operator_context = "INVOKE_REGION_WIN"
    operator = HOTSPOTUV_OT_SelectBevelFaces.bl_idname
    layout.operator(operator, text="Select Bevel", icon="FACESEL").grow = False
    layout.operator(operator, text="Grow Bevel", icon="SELECT_EXTEND").grow = True


__all__ = ("HOTSPOTUV_OT_SeamBevel", "HOTSPOTUV_OT_SelectBevelFaces", "draw_bevel_linked_menu")
