"""Envelope Debug panel layout, isolated from operator execution."""

from __future__ import annotations

from .bevel_faces import BOTH, STRIP_BOUNDARIES
from .envelope_alpha_preview_gp import draw_alpha_preview_row
from .envelope_kernel_backend import draw_kernel_backend_row
from .envelope_width_live import draw_decal_width_rows
from .envelope_worker_python import draw_worker_python_row


def draw_decal_mesh_rows(layout) -> None:
    """Продуктовый меш: кнопка, настройки и строки статуса (они лежат в сцене).

    Сцена берётся из `bpy.context`: у `draw_envelope_debug_box` контекста нет, а
    группа настроек оператора (`envelope_production_operator`) — свойство сцены,
    не `hotspotuv_settings`.
    """

    import bpy

    mesh_settings = getattr(bpy.context.scene, "hotspotuv_decal_mesh", None)
    if mesh_settings is None:
        return
    layout.separator()
    layout.operator(
        "hotspotuv.build_envelope_decal_mesh",
        text="Build Decal Mesh",
        icon="MESH_DATA",
    )
    active = getattr(bpy.context, "active_object", None)
    select_mode = tuple(getattr(getattr(bpy.context, "tool_settings", None), "mesh_select_mode", (False, True, False)))
    face_mode = getattr(active, "mode", "") == "EDIT" and select_mode[2] and not select_mode[1]
    if getattr(active, "mode", "") == "EDIT":
        row = layout.row(align=True)
        if face_mode:
            row.prop_enum(mesh_settings, "face_side", BOTH)
            row.prop_enum(mesh_settings, "face_side", STRIP_BOUNDARIES)
            if mesh_settings.face_side not in (BOTH, STRIP_BOUNDARIES):
                layout.label(text=f"Legacy mode — {mesh_settings.face_side.title()}", icon="INFO")
            layout.prop(mesh_settings, "strip_sides_only")
            row = layout.row(align=True)
        row.operator("hotspotuv.select_bevel_faces", text="Select Bevel", icon="FACESEL")  # BEVEL_SELECT_FACES_V1: в любом режиме выделения
        row.operator("hotspotuv.select_bevel_faces", text="Grow Bevel", icon="SELECT_EXTEND").grow = True  # BEVEL_SELECT_GROW_EXPLICIT_V1
        row.operator("hotspotuv.seam_bevel", text="Seam Bevel", icon="EDGESEL")  # BEVEL_SEAM_MARK_V1
        if face_mode:
            from .bevel_review import draw_bevel_review

            draw_bevel_review(layout)
        if select_mode[1]:
            cut = layout.row()
            cut.operator_context = "INVOKE_DEFAULT"
            cut.operator("hotspotuv.move_wall_cut", text="Move Wall UV Cut…", icon="UV")
    elif getattr(active, "mode", "") == "OBJECT" and getattr(active, "type", "") == "MESH":
        from .envelope_wall_records import RECORDS

        if RECORDS in active.data:
            row = layout.row()
            row.operator_context = "INVOKE_DEFAULT"
            row.operator("hotspotuv.separate_wall_copy", text="Separate Wall Copy…", icon="DUPLICATE")
    draw_decal_width_rows(layout)
    row = layout.row(align=True)
    row.prop(mesh_settings, "offset")
    from .hotspot_blender import draw_hotspot_rows, selected_decal

    hotspot = getattr(bpy.context.scene, "hotspotuv_hotspot", None)
    if not getattr(hotspot, "enabled", False) and selected_decal(bpy.context) is None:  # Hotspot включён - материал выбирается в его строках (HOTSPOT_PANEL_EDITOR_V1)
        row.prop_search(
            mesh_settings, "material_name", bpy.data, "materials",
            text="", results_are_suggestions=True,
        )
    layout.prop(mesh_settings, "uv_policy_id")
    edge_build = not face_mode or mesh_settings.face_side == STRIP_BOUNDARIES
    if edge_build:
        layout.prop(mesh_settings, "rim_cleanup", text="Rim Cleanup (Exp.)")
    if not edge_build and getattr(mesh_settings, "rim_cleanup", "OFF") != "OFF":
        layout.label(text="Rim Cleanup applies to edges and Strip Borders", icon="INFO")
    elif getattr(mesh_settings, "rim_cleanup", "OFF") != "OFF":
        layout.label(text="Applies on Build and width confirmation", icon="INFO")
        if mesh_settings.rim_cleanup == "LIMIT":
            layout.label(text="Large silhouette and UV changes possible", icon="ERROR")
    draw_hotspot_rows(layout, bpy.context)  # HOTSPOT_MARKUP_V1: необязательный режим разметки
    draw_kernel_backend_row(layout, mesh_settings)
    if mesh_settings.status:
        layout.label(text=mesh_settings.status)
    if mesh_settings.timing:
        layout.label(text=mesh_settings.timing)


def draw_envelope_debug_box(layout, settings) -> None:
    """Рисует диагностическую панель без владения геометрией и исполнением."""

    layout.separator()
    envelope_box = layout.box()
    envelope_box.label(
        text="Envelope Debug (Staged)",
        icon="GREASEPENCIL",
    )
    envelope_box.label(
        text="Edit Mode / Edge Select / whole chain",
        icon="INFO",
    )
    envelope_box.prop(settings, "envelope_debug_engine")
    envelope_box.prop(settings, "envelope_debug_fan_density")
    envelope_box.prop(settings, "envelope_debug_max_stretch")
    envelope_box.prop(settings, "envelope_debug_dissolve_uv_tolerance")
    envelope_box.prop(settings, "envelope_debug_workers")
    draw_worker_python_row(envelope_box)
    envelope_box.prop(settings, "envelope_debug_alpha")
    draw_alpha_preview_row(envelope_box)
    envelope_box.operator(
        "hotspotuv.build_envelope_topology_debug",
        text="Build Topology Debug",
        icon="OUTLINER_DATA_MESH",
    )
    envelope_box.operator(
        "hotspotuv.build_exact_reference_envelope_debug",
        text="Build Exact Reference Envelope Debug",
        icon="PLAY",
    )
    row = envelope_box.row(align=True)
    row.operator(
        "hotspotuv.clear_envelope_debug",
        text="Clear Envelope Debug",
        icon="X",
    )
    envelope_box.label(text=settings.envelope_debug_status)
    if settings.envelope_debug_stage_summary:
        envelope_box.label(text=settings.envelope_debug_stage_summary)
    if settings.envelope_debug_domain_status:
        envelope_box.label(text=settings.envelope_debug_domain_status)
    if settings.envelope_debug_queue_timing:
        envelope_box.label(text=settings.envelope_debug_queue_timing)
    if settings.envelope_debug_outcome:
        envelope_box.label(
            text=f"Outcome: {settings.envelope_debug_outcome}",
        )
    visibility = envelope_box.grid_flow(
        row_major=True,
        columns=2,
        even_columns=True,
        align=True,
    )
    for property_name in (
        "envelope_debug_show_domains",
        "envelope_debug_show_chains",
        "envelope_debug_show_supports",
        "envelope_debug_show_envelopes",
        "envelope_debug_show_raw",
        "envelope_debug_show_readings",
        "envelope_debug_show_equality",
        "envelope_debug_show_resolved",
        "envelope_debug_show_diagnostics",
        "envelope_debug_show_refused",
        "envelope_debug_show_labels",
        "envelope_debug_show_queue",
    ):
        visibility.prop(settings, property_name)
    draw_decal_mesh_rows(envelope_box)


__all__ = ("draw_decal_mesh_rows", "draw_envelope_debug_box")
