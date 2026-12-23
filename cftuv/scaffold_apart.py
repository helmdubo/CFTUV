"""Detach Patch and Attach Patch: write the word that patches lie apart, and press the button of the working map again."""

import bmesh
import bpy

from . import envelope_wall_cut as bridge, scaffold_uv_operator as uv


def patch_labels(bm):
    """The patch of every face by its index: the first face of the patch. A seam or an edge without exactly two faces ends it."""
    bm.faces.index_update()
    labels = [None] * len(bm.faces)
    for first in bm.faces:
        if labels[first.index] is not None:
            continue
        labels[first.index], stack = first.index, [first]
        while stack:
            for edge in stack.pop().edges:
                beside = [f for f in edge.link_faces if labels[f.index] is None]
                if beside and not edge.seam and len(edge.link_faces) == 2:
                    labels[beside[0].index] = first.index
                    stack += beside
    return labels


def _write(mesh, name, numbers):
    """The number of these faces in Edit Mode. None takes the attribute off."""
    active = mesh.attributes.active.name if mesh.attributes.active else ""
    bm = bmesh.from_edit_mesh(mesh)
    layers = bm.faces.layers.int
    if numbers is None:
        if name in layers:
            layers.remove(layers[name])
    else:
        layer = layers.get(name) or layers.new(name)
        bm.faces.ensure_lookup_table()
        for index, number in numbers.items():
            bm.faces[index][layer] = number
    uv._show(mesh, None, None, active)


def _press(context, said):
    """The button of the working map, in Object Mode and back. Without such a map there is nothing to press."""
    obj = context.active_object
    others = [o for o in context.view_layer.objects if o != obj and o.select_get()]
    try:
        bpy.ops.object.mode_set(mode="OBJECT")
        if uv._working(obj.data) is None:
            return "Unwrap will show it in the UVs", "INFO"
        return uv._build(context, uv.inspection_mode(obj.data), said=[f"f{index}" for index in said])
    finally:
        for other in others:  # Blender takes every selected mesh into Edit Mode.
            other.select_set(False)
        bpy.ops.object.mode_set(mode="EDIT")
        for other in others:
            other.select_set(True)


def _say(context, attach):
    """The word of the selected patches, all or nothing: what is said of it, and None for the level if nothing changed."""
    mesh, tools = context.active_object.data, context.tool_settings
    if len(context.objects_in_mode) != 1:
        raise ValueError("APART_EDIT_ONE_OBJECT Leave Edit Mode on the other objects")
    bm = bmesh.from_edit_mesh(mesh)
    labels = patch_labels(bm)
    picked = {labels[face.index] for face in bm.faces if face.select}
    if not picked:
        raise ValueError("APART_NOTHING_SELECTED Select at least one face of the patch")
    api = bridge._scaffold(bevels=True)
    marks = api.read(context, include_face_strength=False).marks
    numbers = {int(m.target_id[1:]): m.value for m in marks if m.kind is api.mark_kind.APART}
    number = 0 if attach else 1 + max((0, *numbers.values()))
    said = {index: number for index, label in enumerate(labels) if label in picked and numbers.get(index, 0) != number}
    if not said:
        return "Nothing to attach: no selected patch was detached", None
    name, before = api.apart_attribute, {index: numbers.get(index, 0) for index in said}
    if name not in mesh.attributes:
        before = None
    try:
        _write(mesh, name, said)
        status, level = _press(context, said)
    except BaseException:
        _write(mesh, name, before)
        raise
    changed = []
    if not attach:
        if tuple(tools.mesh_select_mode) != (False, False, True):
            tools.mesh_select_mode = (False, False, True)
            changed.append("face select mode is on")
        if not tools.use_uv_select_sync:
            tools.use_uv_select_sync = True
            changed.append("UV Sync Selection is on")
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(mesh)
    for face, label in zip(bm.faces, labels):
        if label in picked:
            face.select_set(True)
    bm.select_flush_mode()
    bmesh.update_edit_mesh(mesh, loop_triangles=False, destructive=False)
    bridge._include_mesh_record_in_undo()
    done = f"{'Attached' if attach else 'Detached'} {len(picked)} patch" + ("es" if len(picked) != 1 else "")
    return " | ".join((done, *changed, status)), level


class HOTSPOTUV_OT_ApartPatch(bpy.types.Operator):
    bl_idname = "hotspotuv.apart_patch"
    bl_label = "Detach or Attach Patch"
    bl_options = {"UNDO"}

    attach: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def description(cls, context, properties):
        if properties.attach:
            return "Sew the selected patches to their neighbours again. The island goes where its largest part lies in the UVs"
        return ("Cut the selected patches out into an island of their own. The UVs stay in place, G moves the island, "
                "and Unwrap does not sew it back")

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "EDIT"

    def execute(self, context):
        try:
            status, level = _say(context, self.attach)
        except Exception as exc:
            hint = " Review bevel roles and seams." if str(exc).startswith("BEVEL_BIND_") else ""
            self.report({"ERROR"}, f"Scaffold UV failed. {exc}{hint}")
            return {"CANCELLED"}
        self.report({level or "INFO"}, status)
        return {"FINISHED"} if level else {"CANCELLED"}
