"""Edit the active map with cumulative constraints on the selected UV charts."""

import hashlib
from array import array

import bmesh
import bpy

from . import envelope_wall_cut as bridge
from .envelope_decal_rebind import local_editable


_ACTIONS = (
    ("U", "Vertical", "Give selected edges one U coordinate per connected set"),
    ("V", "Horizontal", "Give selected edges one V coordinate per connected set"),
    ("LINE", "Straight", "Straighten chains of selected edges at a free angle"),
    ("BREAK", "Break", "Allow straight chains to bend at the selected vertices, keeping the UV sewn"),
    ("ANCHOR", "Anchor", "Hold selected vertices at their current UV coordinates"),
    ("CLEAR", "Unmark", "Clear marks in the current selection mode and solve with the remaining marks"),
    ("RESET", "Revert", "Restore the original UVs and generated grid of selected islands"),
    ("FINISH", "Finish", "Keep the current UVs of selected islands and clear their marks"),
    ("DISCARD", "Discard Stale Marks", "Remove only orphaned marks after a UV map was renamed, moved or deleted"),
)


# Two hidden corner attributes follow Blender's edit mesh and its undo history.
# The first holds the reference UV and flags, the second the last written UV
# and side signature. A layer edit outside this transaction invalidates replay.
_TAG = 625504


def _names(name, slot):
    # A renamed map can immediately be copied to its old name. Include the
    # layer slot so appending another chart never lends it the original marks.
    digest = hashlib.blake2s(f"{slot}/{name}".encode("utf8"), digest_size=12).hexdigest()
    return ".cftuv_ref_" + digest, ".cftuv_last_" + digest


def _orphaned(mesh):
    live = {_names(layer.name, i) for i, layer in enumerate(mesh.uv_layers)}
    names = set(mesh.attributes.keys())
    for name in sorted(names):
        token = name.removeprefix(".cftuv_ref_")
        pair = name, ".cftuv_last_" + token
        if (token != name and len(token) == 24 and all(c in "0123456789abcdef" for c in token)
                and pair[1] in names and pair not in live):
            yield pair


def ensure_fresh_name(mesh, target):
    """Reserve a new map identity even if Blender reused an orphan's slot."""
    layers = mesh.uv_layers
    slot = layers.find(target.name)
    attrs = set(mesh.attributes.keys())
    if not attrs.intersection(_names(target.name, slot)):
        return
    # Each rejected candidate consumes at least one existing name or column.
    for i in range(1, len(attrs) + len(layers) + 2):
        candidate = f"Scaffold.{i:03d}"
        if candidate not in attrs and not attrs.intersection(_names(candidate, slot)):
            target.name = candidate
            if target.name == candidate:
                return
            break
    raise ValueError("MARK_NO_FREE_UV_NAME")


def _flat(bm):
    return tuple(loop for face in bm.faces for loop in face.loops)


def seed_grid(mesh, assignments):
    """Attach the accepted automatic grid to a newly generated UV map."""
    if not assignments:
        return
    layer = mesh.uv_layers.active
    if mesh.is_editmode or layer is None:
        raise ValueError("MARK_GRID_NEEDS_OBJECT_MODE")
    names = _names(layer.name, mesh.uv_layers.active_index)
    attrs = mesh.attributes
    if any(name in attrs for name in names):
        raise ValueError("MARK_ATTRIBUTE_COLLISION")
    state = bridge._scaffold(marks=True).marks.seed_map(
        tuple(tuple(face.vertices) for face in mesh.polygons),
        tuple(tuple(point.vector) for point in layer.uv), assignments,
    )
    reference, current = array("f"), array("f")
    for value in state:
        reference.extend((*value.original, _TAG + value.marks) if value else (0, 0, 0))
        current.extend((*value.written, value.side) if value else (0, 0, 0))
    active = attrs.active.name if attrs.active else None
    created = []
    try:
        for name, data in zip(names, (reference, current)):
            attr = attrs.new(name, "FLOAT_VECTOR", "CORNER")
            created.append(attr.name)
            if attr.name != name:
                raise ValueError("MARK_ATTRIBUTE_COLLISION")
            attr.data.foreach_set("vector", data)
        if active and attrs.active != attrs[active]:
            attrs.active_index = attrs.find(active)
    except Exception:
        for name in reversed(created):
            attrs.remove(attrs[name])
        if active:
            attrs.active_index = attrs.find(active)
        raise


def _read_state(mesh, bm, names, marks):
    layers = bm.loops.layers.float_vector
    if not any(name in mesh.attributes for name in names):
        return None
    a, b = (layers.get(name) for name in names)
    if a is None or b is None:
        raise ValueError("MARK_ATTRIBUTE_COLLISION")
    result = []
    for loop in _flat(bm):
        x, y, code = loop[a]
        u, v, side = loop[b]
        if not any((x, y, code, u, v, side)):
            result.append(None)
        elif _TAG <= code < _TAG + 48 and code.is_integer() and side.is_integer() and side > 0:
            result.append(marks.Corner((x, y), (u, v), int(side), int(code) - _TAG))
        elif 0 <= code < _TAG + 48 and 0 <= side <= 2 ** 24:
            # Subdivision can interpolate both metadata channels. This side
            # cannot be replayed but Finish can still retire the transaction.
            result.append(marks.Corner((x, y), (u, v), 0, 0))
        else:
            raise ValueError("MARK_INVALID_ATTRIBUTE")
    if not any(c and c.side for c in result):
        raise ValueError("MARK_ATTRIBUTE_COLLISION")
    return tuple(result)


def _write(mesh, bm, api, names, before, previous, edit):
    layers = bm.loops.layers.float_vector
    key = bm.loops.layers.uv.active.name

    def store(uv, state):
        active = state is not None and any(state)
        if active:
            for name in names:
                if name not in layers:
                    if layers.new(name).name != name:
                        raise ValueError("MARK_ATTRIBUTE_COLLISION")
        else:
            for name in reversed(names):
                if name in layers:
                    layers.remove(layers[name])

        # Any edit of the custom data layout invalidates old BMLoop handles.
        loops = _flat(bm)
        layer = bm.loops.layers.uv[key]
        if active:
            ref, last = (layers[n] for n in names)
            for loop, value in zip(loops, state, strict=True):
                if value is None:
                    loop[ref] = loop[last] = (0, 0, 0)
                elif value.side:
                    loop[ref] = (*value.original, _TAG + value.marks)
                    loop[last] = (*value.written, value.side)
        api.write_marks(layer, ((loops[i], uv[i]) for i in changed))
        bmesh.update_edit_mesh(mesh, loop_triangles=False, destructive=False)

    changed = tuple(i for i, (x, y) in enumerate(zip(before, edit.uv, strict=True)) if x != y)
    try:
        store(edit.uv, edit.state)
    except Exception:
        store(before, previous)
        raise


def _selection(context, action, loops, layer):
    tools = context.tool_settings
    local = getattr(context.area, "type", None) == "IMAGE_EDITOR" and not tools.use_uv_select_sync
    mode = tools.uv_select_mode == "VERTEX" if local else tools.mesh_select_mode[0]
    edges, points = [], []
    for i, loop in enumerate(loops):
        if loop.face.hide or (local and not loop.face.select):
            continue
        edge, point = ((loop[layer].select_edge, loop[layer].select) if local
                       else (loop.edge.select, loop.vert.select))
        if edge:
            edges.append(i)
        if point:
            points.append(i)
    if action in ("CLEAR", "RESET", "FINISH"):
        return ((), points, local) if mode else (edges, (), local)
    return edges, points, local


def _apply(context, action):
    from .envelope_production_operator import _session

    obj = context.edit_object
    mesh = obj.data
    if len(context.objects_in_mode) != 1 or mesh.users != 1 or not local_editable(obj) or not local_editable(mesh):
        raise ValueError("MARK_SINGLE_EDITABLE_MESH")
    controller = _session(context)
    if controller.width_drag_active or (controller.width_live is not None and controller.width_live.busy):
        raise ValueError("REOPEN_WIDTH_BUSY")
    api = bridge._scaffold(marks=True)
    bm = bmesh.from_edit_mesh(mesh)
    layer = bm.loops.layers.uv.active
    if layer is None:
        raise ValueError("MARK_NEEDS_ACTIVE_UV")
    names = _names(layer.name, mesh.uv_layers.active_index)
    stale = list(_orphaned(mesh))
    if action == "DISCARD":
        if not stale:
            raise ValueError("MARK_NO_STALE_DATA")
        for pair in stale:
            _read_state(mesh, bm, pair, api.marks)
        layers = bm.loops.layers.float_vector
        for pair in stale:
            for name in pair:
                layers.remove(layers[name])
        bmesh.update_edit_mesh(mesh, loop_triangles=False, destructive=False)
        return f"Discarded orphaned marks from {len(stale)} UV maps"
    state = _read_state(mesh, bm, names, api.marks)
    bm.verts.index_update()
    loops = _flat(bm)
    edges, points, local = _selection(context, action, loops, layer)
    ids = {loop: i for i, loop in enumerate(loops)}
    triangles = tuple(tuple(ids[loop] for loop in tri) for tri in bm.calc_loop_triangles())
    faces = tuple(tuple(loop.vert.index for loop in f.loops) for f in bm.faces)
    uv = tuple(tuple(loop[layer].uv) for loop in loops)
    edit = api.marks.edit_map(
        tuple(tuple(v.co) for v in bm.verts), faces, triangles, uv, action,
        points=points, edges=edges, previous=state, mesh_selection=not local,
        hidden=(i for i, loop in enumerate(loops) if loop.face.hide),
        pins=(i for i, loop in enumerate(loops) if loop[layer].pin_uv),
    )
    _write(mesh, bm, api, names, uv, state, edit)
    return f"Refined {edit.charts} islands | {edit.edges} marked edges, {edit.points} marked vertices"


def draw_marks(layout, context):
    if context.mode != "EDIT_MESH":
        return
    box = layout.box()
    box.label(text="Refine Active UV", icon="UV")
    for actions in (_ACTIONS[:3], _ACTIONS[3:6], _ACTIONS[6:8]):
        row = box.row(align=True)
        for action, label, _ in actions:
            row.operator("hotspotuv.scaffold_mark", text=label).action = action
    if any(_orphaned(context.edit_object.data)):
        box.operator("hotspotuv.scaffold_mark", text=_ACTIONS[-1][1], icon="ERROR").action = "DISCARD"


class HOTSPOTUV_PT_ScaffoldRefine(bpy.types.Panel):
    bl_space_type = "IMAGE_EDITOR"
    bl_region_type = "UI"
    bl_category = "Hotspot UV"
    bl_label = "Scaffold UV"

    @classmethod
    def poll(cls, context):
        return (context.mode == "EDIT_MESH" and context.space_data.mode == "UV"
                and context.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD")

    def draw(self, context):
        draw_marks(self.layout, context)


class HOTSPOTUV_OT_ScaffoldMark(bpy.types.Operator):
    bl_idname = "hotspotuv.scaffold_mark"
    bl_label = "Refine Scaffold UV"
    bl_options = {"UNDO"}

    action: bpy.props.EnumProperty(items=_ACTIONS, name="Mark")

    @classmethod
    def description(cls, context, properties):
        return next((tip for key, _, tip in _ACTIONS if key == properties.action), cls.bl_label)

    @classmethod
    def poll(cls, context):
        return context.mode == "EDIT_MESH" and context.edit_object is not None

    def execute(self, context):
        try:
            status = _apply(context, self.action)
        except Exception as exc:
            self.report({"ERROR"}, f"UV refinement failed. {exc}")
            return {"CANCELLED"}
        self.report({"INFO"}, status)
        return {"FINISHED"}
