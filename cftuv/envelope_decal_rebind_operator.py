"""Explicit confirmation for rebuilding a saved decal after editing its parent."""

from __future__ import annotations

import bpy
from bpy.props import BoolProperty

from . import mesh_identity
from .envelope_decal_reopen import MAPPING, OUTPUT, RECIPE, _decode


def _target_state(obj, src):
    stamp = mesh_identity._stamp(src.data)
    return (obj.session_uid, obj.data.session_uid, obj[RECIPE], obj.data.get(OUTPUT), obj.data.get(MAPPING),
            stamp, mesh_identity._guard(src, stamp.namespace))


def _explain(exc):
    hints = {
        "MESH_IDENTITY_KEYS_MISSING": "Select replacement elements on the source and enable Replace with source selection.",
        "MESH_IDENTITY_KEYS_AMBIGUOUS": "Select the intended source elements and enable Replace with source selection.",
        "MESH_IDENTITY_NAMESPACE_COLLISION": "Choose the copy and enable Separate duplicate IDs.",
        "WALL_CUT_FORK_UNSUPPORTED": "Use Separate Wall Copy on the parent in Object Mode.",
        "MESH_IDENTITY_NAMESPACE_MISMATCH": "For a new parent, confirm it and select replacement elements.",
        "REBIND_SELECTION_CONFLICT": "Another decal already owns this selection.",
        "REBIND_LOCAL_MARKS": "Local island marks cannot be transferred safely.",
        "REBIND_CONFORMAL_REQUIRES_EDIT_MODE": "This surface needs a new loop classification in Edit Mode.",
        "REOPEN_DECAL_CHANGED": "The decal contains changes that rebuilding could overwrite.",
        "REOPEN_SHARED_DATA": "Use local single-user mesh data for the source and decal.",
    }
    message = str(exc) or type(exc).__name__
    return " ".join(filter(None, (message, hints.get(message.partition(" ")[0]))))


class HOTSPOTUV_OT_RebindDecal(bpy.types.Operator):
    bl_idname = "hotspotuv.rebind_decal"
    bl_label = "Rebind Decal"
    bl_description = "Rebuild the active saved decal on its edited parent mesh and keep its width and material"
    bl_options = {"UNDO"}

    confirmed: BoolProperty(default=False, options={"HIDDEN", "SKIP_SAVE"})
    use_selection: BoolProperty(name="Replace with source selection", options={"SKIP_SAVE"},
                                description="Use the parent's last Edit Mode selection instead of saved elements")
    fork: BoolProperty(name="Separate duplicate IDs or confirm new parent", options={"SKIP_SAVE"},
                       description="Separate this mesh copy from its original, or accept a different parent with a new selection")

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "OBJECT" and RECIPE in obj.keys()

    def invoke(self, context, event):
        obj = context.active_object
        src = obj.parent
        if src is None or src.type != "MESH" or src.mode != "OBJECT":
            self.report({"ERROR"}, "REBIND_SOURCE_MISSING")
            return {"CANCELLED"}
        try:
            binding = _decode(obj[RECIPE])["binding"]
            self._target = _target_state(obj, src)
            self._count = len(binding["keys"])
        except (KeyError, TypeError, RuntimeError, ValueError) as exc:
            self.report({"ERROR"}, _explain(exc))
            return {"CANCELLED"}
        self._faces = binding["domain"] == "FACE"
        rows = src.data.polygons if self._faces else src.data.edges
        self._indices = tuple(row.index for row in rows if row.select and not row.hide)
        self.confirmed = True
        return context.window_manager.invoke_props_dialog(self, width=420)

    def draw(self, context):
        obj = context.active_object
        if obj is None or obj.parent is None:
            self.layout.label(text="Source missing", icon="ERROR")
            return
        self.layout.label(text=f"Replace {obj.name} on {obj.parent.name}")
        kind = "faces" if self._faces else "edges"
        self.layout.label(text=f"Saved {kind}: {self._count}    Selected {kind}: {len(self._indices)}")
        self.layout.prop(self, "use_selection")
        if self.use_selection and not self._indices:
            self.layout.label(text=f"First select {kind} on the source in Edit Mode.", icon="ERROR")
        self.layout.prop(self, "fork")
        if self.fork:
            self.layout.label(text="Updates saved references of all decals on this copy.")

    def execute(self, context):
        from . import envelope_decal_rebind as action

        obj = context.active_object
        src = getattr(obj, "parent", None)
        try:
            if not self.confirmed:
                raise ValueError("REBIND_CONFIRM_REQUIRED")
            if hasattr(self, "_target"):
                if (src is None or self._target != _target_state(obj, src)
                        or self.use_selection and action._selected(src, self._faces) != self._indices):
                    raise ValueError("REBIND_TARGET_CHANGED")
            status, warnings = action.rebind(context, use_selection=self.use_selection, fork=self.fork)
        except Exception as exc:
            self.report({"ERROR"}, f"Rebind failed. {_explain(exc)}")
            return {"CANCELLED"}
        status = " | ".join([status, *warnings])
        context.scene.hotspotuv_decal_mesh.status = status
        self.report({"WARNING" if warnings else "INFO"}, status)
        return {"FINISHED"}
