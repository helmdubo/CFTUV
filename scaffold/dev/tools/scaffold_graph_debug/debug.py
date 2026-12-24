"""Grease Pencil and text-label primitives for the Scaffold debug overlay.

This module may import Blender APIs because it lives outside scaffold_core.
It draws what it is given and computes no Scaffold semantics. Strokes are
Grease Pencil v3 (Blender 4.5, frame.drawing).
"""

from __future__ import annotations

from typing import Any, Sequence

import bpy
from mathutils import Vector


GP_OBJECT_PREFIX = "ScaffoldGraph_Overlay__"
LABEL_COLLECTION_PREFIX = "Scaffold_Debug_Labels__"
LABEL_OBJECT_PREFIX = "Scaffold_Label__"
LABEL_MATERIAL_PREFIX = "ScaffoldDebug_Label_"
MATERIAL_PREFIX = "ScaffoldDebug_"
LEGACY_MATERIAL_PREFIXES = ("ScaffoldGraphV2_", "ScaffoldGraph_")
LABEL_SIZE = 0.12
V3_RADIUS_PER_WIDTH = 0.00075


def _safe_object_suffix(name: str) -> str:
    safe = "".join(ch if ch.isalnum() or ch in {"_", "-", "."} else "_" for ch in name)
    return safe or "mesh"


def color_hex(color: Sequence[float]) -> str:
    """RGBA as 8 hex digits: materials shared by several overlays are named by their colour."""

    return "".join(f"{max(0, min(255, round(float(value) * 255))):02x}" for value in tuple(color)[:4])


def overlay_object_name(source_name: str) -> str:
    return GP_OBJECT_PREFIX + _safe_object_suffix(source_name)


def label_collection_name(source_name: str) -> str:
    return LABEL_COLLECTION_PREFIX + _safe_object_suffix(source_name)


def is_graph_debug_object(obj: Any) -> bool:
    return obj is not None and obj.type == "GREASEPENCIL" and obj.name.startswith(GP_OBJECT_PREFIX)


def _find_layer(gp_data: Any, layer_name: str) -> Any | None:
    for layer in gp_data.layers:
        if layer.name == layer_name:
            return layer
    return None


def _clear_layer(layer: Any) -> None:
    frames = layer.frames
    for frame in list(frames):
        frames.remove(frame.frame_number)


def _ensure_layer(gp_data: Any, layer_name: str, visible: bool) -> Any:
    layer = _find_layer(gp_data, layer_name)
    if layer is None:
        layer = gp_data.layers.new(layer_name, set_active=False)
    else:
        _clear_layer(layer)
    layer.hide = not visible
    layer.use_lights = False  # flat debug colours, independent of scene lights
    return layer


def _ensure_frame(layer: Any) -> Any:
    frames = layer.frames
    if len(frames) > 0:
        return frames[0]
    return frames.new(0)


def _ensure_material(
    gp_data: Any,
    material_name: str,
    color: tuple[float, float, float, float],
    *,
    fill: bool = False,
) -> int:
    material = bpy.data.materials.get(material_name)
    if material is None:
        material = bpy.data.materials.new(material_name)
    if not material.grease_pencil:
        bpy.data.materials.create_gpencil_data(material)
    material.grease_pencil.color = color
    material.grease_pencil.show_fill = fill
    material.grease_pencil.show_stroke = not fill
    if fill:
        material.grease_pencil.fill_color = color

    for index, slot in enumerate(gp_data.materials):
        if slot is not None and slot.name == material_name:
            return index
    gp_data.materials.append(material)
    return len(gp_data.materials) - 1


def set_layer_thickness(layer: Any, base_width: int, multiplier: float, radius_scale: float) -> bool:
    """Scale a layer's strokes live through its layer-level thickness property.

    radius_offset (world units) is added to every point radius, so
    offset = (multiplier - 1) x the radius the layer's thinnest stroke was
    built with (base_width x V3_RADIUS_PER_WIDTH x radius_scale).
    """

    multiplier = max(0.0, float(multiplier))
    base_radius = max(0.001, float(base_width) * V3_RADIUS_PER_WIDTH * float(radius_scale))
    layer.radius_offset = (multiplier - 1.0) * base_radius
    return True


def write_strokes(
    frame: Any,
    rows: Sequence[tuple[Sequence[Sequence[float]], int, int, bool]],
    *,
    radius_scale: float = 1.0,
) -> int:
    """Write (points, material_index, line_width, cyclic) rows into one frame.

    One add_strokes call per frame (fast for thousands of fill triangles).
    """

    rows = [row for row in rows if len(row[0]) >= 2]
    if not rows:
        return 0
    drawing = frame.drawing
    if drawing is None:
        raise RuntimeError("Grease Pencil frame has no drawing.")
    start = len(drawing.strokes)
    drawing.add_strokes(sizes=[len(points) for points, _m, _w, _c in rows])
    strokes = drawing.strokes
    for offset, (points, material_index, line_width, cyclic) in enumerate(rows):
        stroke = strokes[start + offset]
        stroke.material_index = material_index
        stroke.cyclic = cyclic
        stroke_points = stroke.points
        radius = max(0.001, float(line_width) * V3_RADIUS_PER_WIDTH * radius_scale)
        for index, coords in enumerate(points):
            point = stroke_points[index]
            point.position = (float(coords[0]), float(coords[1]), float(coords[2]))
            point.opacity = 1.0
            point.radius = radius
    return len(rows)


def _get_or_create_grease_pencil_object(source_object: Any) -> Any:
    gp_name = overlay_object_name(source_object.name)
    existing = bpy.data.objects.get(gp_name)
    if existing is not None:
        if is_graph_debug_object(existing):
            existing.matrix_world = source_object.matrix_world.copy()
            return existing
        bpy.data.objects.remove(existing, do_unlink=True)

    gp_data = bpy.data.grease_pencils_v3.new(gp_name)
    gp_object = bpy.data.objects.new(gp_name, gp_data)
    bpy.context.scene.collection.objects.link(gp_object)
    gp_object.matrix_world = source_object.matrix_world.copy()
    gp_data.stroke_depth_order = "3D"
    return gp_object


def _matches(name: str, exact: str | None, prefix: str) -> bool:
    """One source: its exact name only (Arc never clears ArcX); no source: every debug item."""

    return name == exact if exact is not None else name.startswith(prefix)


def remove_labels(source_name: str | None = None) -> None:
    exact = label_collection_name(source_name) if source_name else None
    for collection in list(bpy.data.collections):
        if _matches(collection.name, exact, LABEL_COLLECTION_PREFIX):
            for obj in list(collection.objects):
                data = obj.data
                bpy.data.objects.remove(obj, do_unlink=True)
                if data and data.users == 0:
                    bpy.data.curves.remove(data)
            bpy.data.collections.remove(collection)


def draw_labels(source_object: Any, labels: Sequence[dict[str, Any]]) -> int:
    """Create one text object per label; positions are mesh-local."""

    remove_labels(source_object.name)
    collection = bpy.data.collections.new(label_collection_name(source_object.name))
    bpy.context.scene.collection.children.link(collection)
    materials: dict[tuple[float, ...], Any] = {}
    count = 0
    for label in labels:
        text = str(label.get("text") or "")
        position = label.get("position") or ()
        if not text or len(position) != 3:
            continue
        color = tuple(float(value) for value in label.get("color", (1.0, 1.0, 1.0, 1.0)))
        material = materials.get(color)
        if material is None:
            name = f"{LABEL_MATERIAL_PREFIX}{color_hex(color)}"  # the name fixes the colour
            material = bpy.data.materials.get(name) or bpy.data.materials.new(name)
            material.diffuse_color = color
            materials[color] = material
        curve_name = f"{LABEL_OBJECT_PREFIX}{_safe_object_suffix(text)}"
        curve_data = bpy.data.curves.new(curve_name, type="FONT")
        curve_data.body = text
        curve_data.size = float(label.get("size", LABEL_SIZE))
        curve_data.align_x = "CENTER"
        curve_data.align_y = "CENTER"
        curve_data.materials.append(material)
        label_object = bpy.data.objects.new(curve_name, curve_data)
        label_object.location = source_object.matrix_world @ Vector(tuple(float(value) for value in position))
        label_object.hide_select = True
        collection.objects.link(label_object)
        count += 1
    return count


def clear_overlay(source_name: str | None = None) -> None:
    exact = overlay_object_name(source_name) if source_name else None
    for obj in list(bpy.data.objects):
        if _matches(obj.name, exact, GP_OBJECT_PREFIX):
            data_name = getattr(obj.data, "name", "")
            bpy.data.objects.remove(obj, do_unlink=True)
            collection = bpy.data.grease_pencils_v3
            if data_name in collection:
                data = collection[data_name]
                if data.users == 0:
                    collection.remove(data)

    remove_labels(source_name)

    for material in list(bpy.data.materials):
        if material.users != 0:
            continue
        if material.name.startswith((MATERIAL_PREFIX,) + LEGACY_MATERIAL_PREFIXES):
            bpy.data.materials.remove(material)
