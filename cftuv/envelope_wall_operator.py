"""Explicit UV cut placement on a closed belt of walls."""

from __future__ import annotations

import bpy
from bpy.props import BoolProperty

from . import envelope_wall_cut as action
from . import envelope_wall_records as records
from . import mesh_identity


_HINTS = {
    "WALL_CUT_SCAFFOLD_UNAVAILABLE": "Load the matching Scaffold package for this command.",
    "WALL_CUT_SELECT_SEAM": "Select a vertical seam between two wall patches.",
    "WALL_CUT_MULTIPLE_CHAINS": "Choose edges from one vertical seam chain.",
    "WALL_CUT_NOT_BETWEEN_WALLS": "The seam must separate two vertical wall patches. If one is detached, use Attach Patch first.",
    "WALL_CUT_NOT_A_CLOSED_BELT": "Choose a wall belt with a single closed path. If one of its walls is detached, use Attach Patch first.",
    "WALL_CUT_NOT_ON_CYCLE": "Choose a seam on the closed path. This seam is on a branch.",
    "MESH_IDENTITY_NAMESPACE_COLLISION": "Use Separate Wall Copy on the duplicate in Object Mode.",
    "WALL_CUT_STITCH_REFUSED": "The remaining seams cannot form a single UV island.",
    "WALL_CUT_UV_EDITED": "The active UV map, pins or wall UVs changed. Saved edits were protected.",
    "WALL_CUT_SELECTION_OCCUPIED": "Another decal already uses this chain.",
    "WALL_CUT_SCOPE_CHANGED": "The saved belt changed. Check its topology before moving the cut.",
    "WALL_CUT_FOLLOWER_MISSING_OR_DUPLICATED": "Restore the single linked decal on this mesh.",
}


class HOTSPOTUV_OT_SeparateWallCopy(bpy.types.Operator):
    bl_idname = "hotspotuv.separate_wall_copy"
    bl_label = "Separate Wall Copy"
    bl_description = "Give this local mesh copy, its wall cuts and child decals independent saved IDs"
    bl_options = {"UNDO"}

    confirmed: BoolProperty(default=False, options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (obj is not None and obj.type == "MESH" and obj.mode == "OBJECT"
                and records.RECORDS in obj.data)

    def invoke(self, context, event):
        obj = context.active_object
        self._state = (mesh_identity._token(obj), mesh_identity._token(obj.data), obj.data[records.RECORDS])
        self.confirmed = True
        return context.window_manager.invoke_confirm(self, event)

    def execute(self, context):
        from .envelope_wall_copy import separate

        try:
            if not self.confirmed:
                raise ValueError("WALL_COPY_CONFIRM_REQUIRED")
            obj = context.active_object
            if hasattr(self, "_state") and self._state != (
                mesh_identity._token(obj), mesh_identity._token(obj.data), obj.data.get(records.RECORDS)
            ):
                raise ValueError("WALL_CUT_TARGET_CHANGED")
            status, warnings = separate(context)
        except Exception as exc:
            self.report({"ERROR"}, f"Separate Wall Copy failed. {exc}")
            return {"CANCELLED"}
        self.report({"WARNING" if warnings else "INFO"}, " | ".join([status, *warnings]))
        return {"FINISHED"}


def _message(error):
    code = str(error)
    hint = _HINTS.get(code)
    return f"{hint} ({code})" if hint else f"Move Wall UV Cut failed. {code}"


def _snapshot(obj, bm, indices, wall):
    namespace = obj.data.get(mesh_identity.MESH_ID)
    layer = bm.loops.layers.uv.active
    _, column, _ = mesh_identity._identity(obj.data, bm, create=True)
    uv = records.uv_digest(bm, wall, column.tolist()) if layer else None
    return (mesh_identity._guard(obj, namespace or ""), tuple(map(tuple, obj.matrix_world)), column.tobytes(), uv,
            indices, namespace, obj.data.get(records.RECORDS), layer.name if layer else None)


class HOTSPOTUV_OT_MoveWallCut(bpy.types.Operator):
    bl_idname = "hotspotuv.move_wall_cut"
    bl_label = "Move Wall UV Cut"
    bl_description = "Open a closed wall belt along the selected vertical seam chain and update its linked decal"
    bl_options = {"UNDO"}

    confirmed: BoolProperty(default=False, options={"HIDDEN", "SKIP_SAVE"})
    create_decal: BoolProperty(name="Create a decal that follows the cut", options={"SKIP_SAVE"},
                               description="Use current decal settings if this wall has no linked decal yet")

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "EDIT" and context.tool_settings.mesh_select_mode[1]

    def invoke(self, context, event):
        try:
            obj, bm, selected = action._source(context)
            self._height = action.height_settings(context)
            _, wall, identity = action._plan(obj, bm, selected, mode=self._height[0])
            rows = records.read_records(obj.data, wall.namespace)
            row = records.previous_wall(rows, wall, bm, identity[1].tolist())
            self._linked = bool(row and row["token"])
            self._wall = wall
            self._state = _snapshot(obj, bm, selected, wall)
            self._summary = f"{len(wall.faces)} wall faces, {len(wall.cut)} seam edges"
            self.confirmed = True
        except Exception as exc:
            self.report({"ERROR"}, _message(exc))
            return {"CANCELLED"}
        return context.window_manager.invoke_props_dialog(self, width=410)

    def draw(self, context):
        self.layout.label(text=self._summary)
        self.layout.label(text="Replace this wall's UVs on the active map.")
        if self._height[0] != "OFF":
            self.layout.label(text=f"Height in V: {self._height[0]} at {self._height[1]:g} UV/unit")
        if self._linked:
            self.layout.label(text="The linked decal will follow the cut.", icon="LINKED")
        else:
            self.layout.prop(self, "create_decal")

    def execute(self, context):
        try:
            if not self.confirmed:
                raise ValueError("WALL_CUT_CONFIRM_REQUIRED")
            if hasattr(self, "_state") and (
                self._height != action.height_settings(context)
                or self._state != _snapshot(*action._source(context), self._wall)
            ):
                raise ValueError("WALL_CUT_TARGET_CHANGED")
            status, warnings = action.move(context, create_decal=self.create_decal)
        except Exception as exc:
            self.report({"ERROR"}, _message(exc))
            return {"CANCELLED"}
        status = " | ".join([status, *warnings])
        context.scene.hotspotuv_decal_mesh.status = status
        self.report({"WARNING" if warnings else "INFO"}, status)
        return {"FINISHED"}

