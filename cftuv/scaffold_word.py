"""A word of the user on the mesh and the press that answers it, in one step: both or neither."""

import bpy

from . import envelope_wall_cut as bridge, scaffold_uv_operator as uv


def press_word(context, name, kind, domain, values, **options):
    """From Edit Mode: write the word, a value by index, and press the button of the working map. Returns what the press says.

    The options go to the build as they are. A refusal leaves the word, the map, its home and the mode as they were."""
    obj = context.active_object
    attributes = obj.data.attributes
    # Blender takes every selected mesh into Edit Mode.
    others = [o for o in context.view_layer.objects if o != obj and o.select_get()]
    active = ""
    bridge._include_mesh_record_in_undo()  # First, while there is nothing to take back.
    try:
        bpy.ops.object.mode_set(mode="OBJECT")
        # Its name is read and set in Object Mode: Blender keeps the number, and Edit Mode counts other layers.
        active = attributes.active.name if attributes.active else ""
        found = attributes.get(name)
        # Another attribute under this name is not touched: the press reads the mesh and refuses it by name.
        taken = found is not None and (found.data_type, found.domain) != (kind, domain)
        before = None if found is None or taken else [item.value for item in found.data]
        try:
            if before is not None or not taken and any(values.values()):
                word = found or attributes.new(name, kind, domain)
                if word is None:
                    raise ValueError(f"WORD_NAME_TAKEN {name} is a vertex group. Rename the group")
                for index, value in values.items():
                    word.data[index].value = value
            said = uv._build(context, uv.inspection_mode(obj.data), **options)
        except BaseException:  # By name: a reference is stale once another attribute comes or goes.
            if before is not None:
                attributes[name].data.foreach_set("value", before)
            elif not taken and name in attributes:
                attributes.remove(attributes[name])
            raise
    finally:
        uv._show(obj.data, None, None, active)
        for other in others:
            other.select_set(False)
        bpy.ops.object.mode_set(mode="EDIT")
        for other in others:
            other.select_set(True)
    return said
