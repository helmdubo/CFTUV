"""Detach Patch and Attach Patch: write the word that patches lie apart, and press the button of the working map again."""

from dataclasses import replace

import bmesh
import bpy

from . import envelope_wall_cut as bridge
from .scaffold_bevel import asked
from .scaffold_pick import patch_labels
from .scaffold_word import press_word


def _whole(plan, numbers, said, alone):
    """The number of every face that has one, with those just said on whole patches of Unwrap: a wall goes with the bevels that
    Unwrap leaves in it. The faces in alone are of selected bevels: one that is left in its wall is refused."""
    word, number = {**numbers, **said}, next(iter(said.values()))
    for patch in plan.topology_snapshot.patches.values():
        faces = {int(face[1:]) for face in patch.source_face_ids}
        if faces.isdisjoint(said) or len({word.get(face, 0) for face in faces}) == 1:
            continue
        if not faces.isdisjoint(alone):
            raise ValueError("APART_BEVEL_SEWN Unwrap does not cut this bevel out yet. Draw a seam around it")
        word.update(dict.fromkeys(faces, number))
    return word


def _say(context, attach):
    """The word of the selected patches, all or nothing: what is said of it, and None for the level if nothing changed."""
    mesh, tools = context.active_object.data, context.tool_settings
    if len(context.objects_in_mode) != 1:
        raise ValueError("APART_EDIT_ONE_OBJECT Leave Edit Mode on the other objects")
    bm = bmesh.from_edit_mesh(mesh)
    bm.faces.index_update()
    chosen = {face.index for face in bm.faces if face.select}
    if not chosen:
        raise ValueError("APART_NOTHING_SELECTED Select at least one face of the patch")
    if not attach and (hidden := sum(face.hide for face in bm.faces)):  # Unwrap would read other bevels and refuse those.
        raise ValueError(f"{hidden} solved faces are hidden; reveal them and retry")
    api = bridge._scaffold(bevels=True)
    marks = api.read(context, include_face_strength=False).marks
    numbers = {int(m.target_id[1:]): m.value for m in marks if m.kind is api.mark_kind.APART}
    number = 0 if attach else 1 + max((0, *numbers.values()))
    # The word may be older than the borders of the bevels: Attach takes it off all the faces that lie together under it.
    parts = [{i for i in numbers if numbers[i] == n} for n in {*numbers.values()}] if attach else asked(context.active_object)
    labels = patch_labels(bm, parts)
    picked = {labels[index] for index in chosen}
    said = {index: number for index, label in enumerate(labels) if label in picked and numbers.get(index, 0) != number}
    if not said:
        return "Nothing to attach: no selected patch was detached", None
    alone, heard = {i for part in parts for i in part if i in chosen and not attach}, []

    def grow(plan):
        """The plan and the mesh with the word on whole patches, for every plan anew. The rest of the press reads heard."""
        word, source = _whole(plan, numbers, said, alone), plan.source_snapshot
        mesh.attributes[api.apart_attribute].data.foreach_set("value", [word.get(i, 0) for i in range(len(labels))])
        heard[:] = [f"f{i}" for i, n in word.items() if n != numbers.get(i, 0)]
        rest = [m for m in source.marks if m.kind is not api.mark_kind.APART]
        marks = (*rest, *(api.mark(api.mark_kind.APART, f"f{i}", n) for i, n in word.items() if n))
        return replace(plan, source_snapshot=replace(source, marks=marks))

    status, level = press_word(context, api.apart_attribute, "INT", "FACE", said, said=heard, grow=grow)
    for face in heard:  # The patches of Unwrap may be larger.
        labels[int(face[1:])] = min(picked)
    changed = []
    if not attach:
        if tuple(tools.mesh_select_mode) != (False, False, True):
            tools.mesh_select_mode = (False, False, True)
            changed.append("face select mode is on")
        if not tools.use_uv_select_sync:
            tools.use_uv_select_sync = True
            changed.append("UV Sync Selection is on")
        if tools.uv_sticky_select_mode != "DISABLED":
            tools.uv_sticky_select_mode = "DISABLED"
            changed.append("Sticky Selection is off")
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(mesh)
    for face, label in zip(bm.faces, labels):
        if label in picked:
            face.select_set(True)
    bm.select_flush_mode()
    bmesh.update_edit_mesh(mesh, loop_triangles=False, destructive=False)
    done = f"{'Attached' if attach else 'Detached'} {len(picked)} patch" + ("es" if len(picked) != 1 else "")
    whole = sum(label in picked for label in labels)
    if whole > len(chosen):
        done += f" | {whole} faces, {len(chosen)} {'was' if len(chosen) == 1 else 'were'} selected"
        done += ": Unwrap does not cut its bevels out yet" * (len(heard) > len(said) and not attach)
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
