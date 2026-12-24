"""Select Corners: select the edges where two patches meet at a seam in an outer or an inner corner (G0 DD-59).

Only the selection and the select mode change. The core answers for the whole mesh, this file picks what was asked and names the rest.
"""

from collections import Counter
from dataclasses import replace
from types import SimpleNamespace

import bmesh
import bpy

from . import envelope_wall_cut as bridge
from .scaffold_uv_operator import scene_vertical

_FOLDS = {"OUTER": "CONVEX", "INNER": "CONCAVE"}
_LEANS = {"VERTICAL": "STRAIGHT", "HORIZONTAL": "RIGHT"}


def _read(api, obj):
    """The rows of edges with one answer at the seams of the mesh, and the edges of the seams inside one patch.

    In the space of the mesh, where a mirrored object keeps its outer corners. Hidden faces belong to their patches. A closed
    part without seams blocks Unwrap, not this: the seams of the other parts still answer.
    """
    source = api.read(SimpleNamespace(object=obj), include_face_strength=False)
    # In Edit Mode the reader takes the selected faces alone.
    context = api.passes.run_pass_0(replace(source, selected_face_ids=tuple(source.faces)))
    context = api.passes.run_pass_1_relations(context)
    chains, facts = context.topology_snapshot.chains, context.geometry_facts.chain_facts
    rows = [(fold, lean, [int(facts[seam.chain_id].segments[i].source_edge_id[1:]) for i in row])
            for fold, lean, seam, row in api.corners(context, scene_vertical(obj))]
    return rows, {edge for chain in api.self_seams(context.topology_snapshot) for edge in chains[chain].source_edge_ids}


def _select(context, side, direction, extend):
    """Select the corners of this kind in every mesh of this Edit Mode: what is said of it, and the level.

    A mesh that cannot be read keeps its selection and is named, the others go on.
    """
    api, asked, count = bridge._scaffold(bevels=True), (_FOLDS[side], _LEANS[direction]), Counter()
    read, notes = [], []
    for obj in context.objects_in_mode_unique_data:
        try:
            read.append((obj, *_read(api, obj)))
        except Exception as exc:
            notes.append(f"{obj.name} is left as it was: {exc}")
    if not read:
        raise ValueError(" | ".join(notes))
    bpy.ops.mesh.select_mode(type="EDGE")  # in every object of this Edit Mode, the setting alone reaches the active one
    for obj, rows, inside in read:
        bm = bmesh.from_edit_mesh(obj.data)
        bm.edges.ensure_lookup_table()
        if not extend:
            for element in (*bm.faces, *bm.edges, *bm.verts):
                element.select = False
            bm.select_history.clear()
        for fold, lean, row in rows:
            seen = [bm.edges[i] for i in row if not bm.edges[i].hide]
            if (fold, lean) == asked:
                for edge in seen:
                    edge.select_set(True)
                count.update(corners=bool(seen), edges=len(seen), hidden=len(row) - len(seen))
            elif fold == "UNDEFINED":
                count["not measured"] += len(row)
            elif (fold, lean) == (asked[0], "OTHER"):
                count["inclined"] += len(row)
        count["inside one patch"] += len(inside)
        if not any(edge.seam for edge in bm.edges):
            notes.append(f"{obj.name} has no seams")
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)
    status = (f"{count['corners']} {side.lower()} {direction.lower()} corner{'s' * (count['corners'] != 1)}, "
              f"{count['edges']} edge{'s' * (count['edges'] != 1)}")
    left = [f"{count[name]} {name}" for name in ("inclined", "not measured", "inside one patch", "hidden") if count[name]]
    said = [status] + ["Edges not selected: " + ", ".join(left)] * bool(left) + notes
    return " | ".join(said), "WARNING" if notes or not count["edges"] else "INFO"


class HOTSPOTUV_OT_SelectCorners(bpy.types.Operator):
    bl_idname = "hotspotuv.select_corners"
    bl_label = "Select Corners"
    bl_description = ("Select the edges of all corners of one kind, at the seams where two patches meet. Shift adds to the "
                      "selection. UVs and seams stay")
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
