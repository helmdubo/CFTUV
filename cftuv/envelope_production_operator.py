"""Оператор «Build Decal Mesh»: продуктовый путь Envelope до объекта Blender.

Тонкая обёртка. Что считается, решает `envelope_production_export`
(`run_production`: тёплая сессия, пул воркеров, названные исходы), что
пишется — `envelope_production_mesh` (`write_decal_object`: один объект,
UV, атрибуты граней). Здесь только Blender: выделение, настройки, регистрация и
строки статуса.

ВЫДЕЛЕНИЕ, ПЛОТНОСТЬ, ДОПУСК РАСТЯЖЕНИЯ, ALPHA, ВОРКЕРЫ — те же настройки панели Envelope Debug
(`envelope_debug_alpha`, `envelope_debug_fan_density`, `envelope_debug_max_stretch`,
`envelope_debug_workers`),
и та же сессия контроллера на окне: нажатие сразу после отладочной кнопки
берёт готовые подготовки из её кэша, не собирая ни одной. Движок отладки
(LEGACY/QUEUE) не читается: продуктовый путь — очередь.

Регистрация живёт ЗДЕСЬ, а не в `operators.py` (тот стоит на потолке размера):
`register_production_operator` зовётся из хука регистрации сессии, рядом с
настройкой «Worker Python».

ПОЧЕМУ ФЛАГ UNDO ОБЯЗАТЕЛЕН (`UNDO_REQUIRED_REASON`). Оператор работает, пока
источник в EDIT-режиме, и создаёт датаблоки (объект, меш, материал). Без шага отмены
после него следующий Ctrl+Z декодирует последний MEMFILE-шаг (Blender записал его при
входе в EDIT) с повторным использованием «неизменившихся» ID: сцена и коллекция
берутся как есть и всё ещё ссылаются на декаль, а объекта декали в том memfile нет —
он освобождается, и Blender падает на висячем указателе в депсграфе
(`DepsgraphNodeBuilder::build_materials`) либо в аутлайнере. Шаг отмены оператора —
даже BMesh-шаг в EDIT-режиме — лечит это: `BKE_undosys_step_push` видит, что Main
менялся после последней записи memfile (`is_memfile_undo_written`), и кладёт перед
BMesh-шагом внутренний memfile-шаг с декалью; один Ctrl+Z убирает декаль, Ctrl+Shift+Z
возвращает. Прежняя причина снятия флага («шаг BMesh не отслеживает создание
объекта») была проверена только фоновым Blender из OBJECT-режима и была неверна:
воспроизведение в UI Blender 4.5 — падение без флага, чистая отмена с флагом
(DECISIONS, 2026-10-03). То же правило — у кнопок отладки Envelope (`operators.py`).
"""

from __future__ import annotations

import sys

import bmesh
import bpy
from bpy.app.handlers import persistent
from bpy.props import BoolProperty, EnumProperty, FloatProperty, PointerProperty, StringProperty

from .analysis import build_analysis_bundle
from .analysis_surface import source_revision_from_bmesh
from .bevel_faces import BOTH, OUTWARD, STRIP_BOUNDARIES, plan_console_lines, plan_summary
from .bevel_faces_blender import FACE_SIDE_ITEMS, BevelFacesRefused, face_side_of, plan_face_build, restore_face_selection
from .bevel_patch_split import split_summary
from .bevel_select_operator import HOTSPOTUV_OT_SeamBevel, HOTSPOTUV_OT_SelectBevelFaces, draw_bevel_linked_menu
from .bevel_review import HOTSPOTUV_OT_ReviewBevel, HOTSPOTUV_OT_BevelRole, close_review
from .bevel_copy import (
    BEVEL_COPY_RAIL_SPLIT,
    BEVEL_COPY_RAIL_SPLIT_MITER_FALLBACK,
    BEVEL_COPY_RAIL_SPLIT_REFUSED,
    BEVEL_COPY_RAIL_UNPAIRED,
    copy_result,
    note_copy,
    rail_unpaired,
)
from .bevel_wings import parts_summary
from .bevel_wings_blender import counter_lines as wing_counter_lines
from .bevel_wings_blender import press_record as wings_press_record
from .envelope_decal_rebind_operator import HOTSPOTUV_OT_RebindDecal
from .envelope_gc_pause import gc_paused_call
from .envelope_kernel_backend import (
    DEFAULT_KERNEL_BACKEND,
    KERNEL_BACKEND_ITEMS,
    backend_console_lines,
    drop_legacy_skeleton_setting,
    fold_legacy_skeleton_setting,
    kernel_backend_of,
)
from .envelope_production_mesh import (
    DECAL_OFFSET_MAX,
    DECAL_OFFSET_MIN,
    DEFAULT_DECAL_MATERIAL,
    DEFAULT_DECAL_OFFSET,
    ProductionWriteError,
    build_mesh_arrays,
    decal_binding,
    resolve_decal_material_name,
    selection_key,
    write_decal_object,
)
from .envelope_request_policy import ENVELOPE_PRODUCT_UV_POLICY_ITEMS, ENVELOPE_UV_POLICY_DIRECT_STRIP
from .envelope_source_preflight import reject_source, zero_length_edge_refusal, zero_length_refusal_in_faces
from .envelope_wall_operator import HOTSPOTUV_OT_MoveWallCut, HOTSPOTUV_OT_SeparateWallCopy
from .scaffold_uv_operator import HOTSPOTUV_OT_UnwrapScaffold
from .scaffold_uv_operator import HOTSPOTUV_OT_ScaffoldStraight
from .scaffold_apart import HOTSPOTUV_OT_ApartPatch
from .scaffold_corners import HOTSPOTUV_OT_SelectBorders, HOTSPOTUV_OT_SelectCorners, HOTSPOTUV_OT_SelectFaces
from .scaffold_graph import HOTSPOTUV_OT_InspectUVGraph
from .scaffold_pick import HOTSPOTUV_OT_PickPatch, close as close_pick
from .scaffold_overlay import HOTSPOTUV_OT_StructureOverlay, close as close_structure_overlay, recovery_handlers
from .envelope_width_adjust import WIDTH_NOT_POSITIVE, width_refusal
from .envelope_width_live import remember_build, schedule_idle_preparation, tag_view3d_redraw
from .envelope_width_mesh_preview import build_sample, capture_ownership, note_button_display, sample_key
from .hotspot_blender import counter_lines, press_record

SETTINGS_ATTRIBUTE = "hotspotuv_decal_mesh"
UNDO_REQUIRED_REASON = (
    "the operator creates datablocks while the source is in EDIT mode; without an "
    "undo step the next undo reuses the scene unchanged and frees the decal object "
    "(dangling pointer, crash in the depsgraph); the pushed step makes Blender write "
    "the memfile that holds the decal"
)


def _kernel_backend_changed(self, _context) -> None:
    """Владелец выбрал переключатель: прежний ключ настройки скелета больше не говорит за него (иначе старый `PYTHON` перебил бы выбор)."""

    drop_legacy_skeleton_setting(self)


def _uv_mapping_changed(self, _context):
    if self.uv_mapping_mode != "SCAFFOLD":
        close_structure_overlay()


def _filter_changed(self, _context):
    """The open Structure Overlay shows the seams of the old switch."""
    close_structure_overlay()


class HOTSPOTUV_DecalMeshSettings(bpy.types.PropertyGroup):
    uv_mapping_mode: EnumProperty(
        name="UV Mapping",
        description="Choose the UV mapping command shown in Hotspot UV",
        items=(
            ("LEGACY", "Legacy", "Solve Phase 1 Preview on the active UV map"),
            ("SCAFFOLD", "Scaffold", "Unwrap the active mesh with the shared island skeleton into the working map the "
                                     "button made; another active map is left alone and a new one is created"),
        ),
        default="LEGACY",
        update=_uv_mapping_changed,
    )
    keep_texel_density: BoolProperty(
        name="Keep Texel Density",
        description="On: every island is unwrapped at the scale of the settings, a scale set by hand is erased. "
                    "Off: a scale set by hand is kept",
        default=False,
    )
    walls_apart: BoolProperty(
        name="Walls Apart",
        description="On: a straight seam of a wall with a horizontal patch is a cut. "
                    "Off: it may be sewn, a roof lies with its walls. Stored in the scene",
        default=True,
        update=_filter_changed,
    )
    cut_inner_corners: BoolProperty(
        name="Cut Inner Corners",
        description="On: every upright joint of two walls at an inner corner is a cut. "
                    "Off: it may be sewn. Stored in the scene",
        default=False,
        update=_filter_changed,
    )
    uv_height_mode: EnumProperty(
        name="Height in V",
        description="Place Scaffold islands using one height datum and the current texel density",
        items=(
            ("OFF", "Off", "Keep the Scaffold layout"),
            ("WORLD", "World Z", "Align V to world height from the bottom of this mesh"),
            ("NEAREST", "Nearest Axis", "Use the dominant mesh direction closest to world Z for tilted assets"),
        ),
        default="OFF",
    )
    offset: FloatProperty(
        name="Decal Offset",
        default=DEFAULT_DECAL_OFFSET,
        # Жёсткие границы (CHORD_BUDGET_FROM_OFFSET_V1): панель не даёт смещения вне законного (0, 0.5] м ядра; отказ ядра остаётся защитой.
        min=DECAL_OFFSET_MIN,
        max=DECAL_OFFSET_MAX,
        unit="LENGTH",
        description=(
            "Lift of the decal mesh above the surface along the patch normal "
            "(z-fighting policy of the host; the mesh itself lies on the "
            "certified plane of every patch)"
        ),
    )
    material_name: StringProperty(
        name="Decal Material",
        default=DEFAULT_DECAL_MATERIAL,
        description=(
            "Material of the single slot; created when missing and never "
            "overwritten when it exists"
        ),
    )
    kernel_backend: EnumProperty(
        name="Kernel backend",
        items=KERNEL_BACKEND_ITEMS,
        default=DEFAULT_KERNEL_BACKEND,
        update=_kernel_backend_changed,
        description=(
            "One switch for every stage the kernel has in Rust (coverage/clip, skeleton, embedding): the native (Rust) "
            "implementation (default) or the frozen Python reference. The answer is bitwise the same; a stage the native "
            "kernel cannot compute is computed in Python and named in the console. A scene that chose Python keeps it. "
            "Applies to the next Build Decal Mesh"
        ),
    )
    uv_policy_id: EnumProperty(
        name="UV layout",
        items=ENVELOPE_PRODUCT_UV_POLICY_ITEMS,
        default=ENVELOPE_UV_POLICY_DIRECT_STRIP,
        description=(
            "UV mapping of the decal strips and corner fans. Applies to the next Build Decal Mesh; "
            "Adjust Decal Width keeps the UV layout used by that Build"
        ),
    )
    rim_cleanup: EnumProperty(
        name="Rim Cleanup",
        items=(
            ("OFF", "Off", "Keep the original strip boundary"),
            ("STRICT", "Strict", "Small corrections up to 0.5% of strip width"),
            ("MODERATE", "Moderate", "Allow contour changes up to 2% of strip width"),
            ("STRONG", "Strong", "Allow contour changes up to 5% of strip width"),
            ("LIMIT", "Limit", "Test only. Allow up to 20% of strip width. Can visibly distort the silhouette and trim"),
        ),
        default="OFF",
        description="Experimental. Remove redundant outer vertices on straight strips. "
                    "Applies on Build and width confirmation. Live previews may show the original topology",
    )
    drag_exact_ticks: BoolProperty(
        name="Exact ticks while dragging",
        default=False,
        description=(
            "Refresh the exact preview when movement pauses. Live exact mesh takes priority when enabled."
        ),
    )
    drag_live_mesh: BoolProperty(
        name="Live exact mesh while dragging",
        default=False,
        description=(
            "Move the preview with the pointer and refresh the exact mesh in the background. Intermediate widths may be "
            "skipped. Confirm applies a verified result. Esc restores the original mesh."
        ),
    )
    drag_settle_on_pause: BoolProperty(
        name="Settle topology on pause",
        default=True,
        description=(
            "Keep topology stable during movement. Apply the latest exact mesh when the pointer rests. Coherent drag "
            "always includes this behavior."
        ),
    )
    drag_gpu_affine: BoolProperty(
        name="GPU affine drag",
        default=False,
        description=(
            "Move the preview with a temporary Geometry Nodes modifier. Inactive when the resident Rust session supplies "
            "the frame."
        ),
    )
    drag_coherent: BoolProperty(
        name="Coherent drag",
        default=True,
        description=(
            "With Live exact mesh, move all domains together. The preview may approximate collisions. After a 120 ms "
            "pause the whole frame is replaced once the exact mesh is ready."
        ),
    )
    strip_sides_only: BoolProperty(
        name="Strip Sides Only",
        default=False,
        description=(
            "Start fronts only along the two long sides of each strip. Strip Borders grows both onto the bevel "
            "and onto adjacent faces. Cover Faces keeps the selected junctions covered. Rebuild after changing this option"
        ),
    )
    face_side: EnumProperty(
        name="Faces",
        items=FACE_SIDE_ITEMS,
        default=BOTH,
        description=(
            "Cover Faces copies the selected bevel and grows outward. Strip Borders grows from the rails "
            "of each strip and turns across junction corners. Rebuild after switching modes"
        ),
    )
    status: StringProperty(name="Decal Mesh Status", default="")
    timing: StringProperty(name="Decal Mesh Timing", default="")


def _session(context):
    from .envelope_debug_session import (
        WINDOW_MANAGER_SESSION_ATTRIBUTE,
        EnvelopeDebugSessionController,
    )

    window_manager = context.window_manager
    controller = getattr(window_manager, WINDOW_MANAGER_SESSION_ATTRIBUTE, None)
    if not isinstance(controller, EnvelopeDebugSessionController):
        controller = EnvelopeDebugSessionController()
        setattr(window_manager, WINDOW_MANAGER_SESSION_ATTRIBUTE, controller)
    return controller


def _runtime_key(value):
    as_pointer = getattr(value, "as_pointer", None)
    return int(as_pointer()) if callable(as_pointer) else id(value)


def _restore_edge_selection(obj, indices) -> None:
    if obj is None or obj.name not in bpy.data.objects or obj.mode != "EDIT":
        return
    wanted = {int(index) for index in indices}
    bm = bmesh.from_edit_mesh(obj.data)
    bm.edges.ensure_lookup_table()
    for edge in bm.edges:
        edge.select = edge.index in wanted
    bmesh.update_edit_mesh(obj.data)


#: Как часто таймер главного потока спрашивает фоновую проверку первого нажатия (SNAPSHOT_BYTE_CHECK_FIRST_PRESS_IN_BACKGROUND_V1), пока она идёт.
BYTE_CHECK_POLL_SECONDS = 0.5


def _watch_byte_check(controller, scene_name: str) -> None:
    """Итог фоновой проверки первого нажатия - в строки панели (потоку воркеров свойства Blender трогать нельзя, поэтому таймер главного потока).

    Чистый итог дописывается к строке времени, найденное и оборванное заменяют статус и называют исход (`job.text()`); строки, которые нажатие или другое действие уже переписали, не трогаются.
    Сам отказ найденного домена от строки не зависит: следующее действие отказывает его (`_scan`).
    """

    job = controller.byte_check_job
    settings = getattr(bpy.data.scenes.get(scene_name), SETTINGS_ATTRIBUTE, None)
    if job is None or settings is None:
        return
    shown = (str(settings.status), str(settings.timing))

    def poll():
        if controller.byte_check_job is not job:
            return None
        if not job.finished:
            return BYTE_CHECK_POLL_SECONDS
        scene = bpy.data.scenes.get(scene_name)
        current = getattr(scene, SETTINGS_ATTRIBUTE, None)
        if current is not None and (str(current.status), str(current.timing)) == shown:
            if job.state == "CLEAN":
                current.timing = f"{current.timing} | snapshot byte check: {job.checked} verified"
            else:
                current.status = job.text()
            tag_view3d_redraw()
        return None

    bpy.app.timers.register(poll, first_interval=BYTE_CHECK_POLL_SECONDS)


class HOTSPOTUV_OT_BuildEnvelopeDecalMesh(bpy.types.Operator):
    bl_idname = "hotspotuv.build_envelope_decal_mesh"
    bl_label = "Build Decal Mesh"
    bl_description = (
        "Materialize the exact Envelope coverage of the selected seams into "
        "one decal mesh object with UVs; every refused domain is named"
    )
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return (
            obj is not None
            and obj.type == "MESH"
            and obj.mode == "EDIT"
            and (bool(context.tool_settings.mesh_select_mode[1]) or bool(context.tool_settings.mesh_select_mode[2]))
        )

    # GC_PAUSED_DURING_BUTTON_V1: циклический сборщик стоит на паузе, пока идёт кнопка (прежнее состояние возвращается в `finally`).
    @gc_paused_call
    def execute(self, context):
        settings = context.scene.hotspotuv_settings
        mesh_settings = getattr(context.scene, SETTINGS_ATTRIBUTE)
        source_obj = context.active_object
        mesh_settings.status = "Building decal mesh..."
        mesh_settings.timing = ""
        fold_legacy_skeleton_setting(mesh_settings)
        kernel_backend = kernel_backend_of(mesh_settings)
        # WIDTH_NOT_POSITIVE_REFUSED_AT_PRESS_V1: ширина <= 0 - отказ по имени до анализа и пула; прежний меш декали не тронут (огибающая пуста, каждый батч пуст).
        refusal = width_refusal(settings.envelope_debug_alpha)
        if refusal:
            mesh_settings.status = f"Failed: {WIDTH_NOT_POSITIVE}"
            print(f"[CFTUV][DecalMesh] {refusal}", flush=True)
            self.report({"ERROR"}, refusal)
            return {"CANCELLED"}
        from .envelope_resident import reference_reason

        spawn = None
        reason = reference_reason(kernel_backend)
        face_side = face_side_of(context, mesh_settings)
        if reason and face_side is not None and (face_side == STRIP_BOUNDARIES or mesh_settings.strip_sides_only):
            option = "Strip Borders" if face_side == STRIP_BOUNDARIES else "Strip Sides Only"
            mesh_settings.status = f"BEVEL_STRIP_NATIVE_REQUIRED: {option} requires the Rust session"
            self.report({"ERROR"}, mesh_settings.status)
            return {"CANCELLED"}
        if reason:
            from .envelope_worker_python import reference_refusal

            failure = reference_refusal(reason)
            if failure:
                mesh_settings.status = f"Failed: {failure}"
                self.report({"ERROR"}, failure)
                return {"CANCELLED"}
            from .envelope_press_pool import settle_press_spawn, spawn_for_press

            print(f"[CFTUV][Production] {reason}: reference conveyor", flush=True)
            spawn = spawn_for_press(settings.envelope_debug_workers)  # POOL_SPAWNED_AT_PRESS_V1: до метки, отпечатка меша, плана граней и анализа; один исход на нажатие (SPAWN_OUTCOME_NAMED_V1)
        try:
            # HOTSPOT_MARKUP_V1: метка разрешается до анализа и пула; отказ (непрочитанный режим UV, нет разметки, метки, непринятая разметка) - по имени, меш не тронут.
            hotspot, refusal, detail = press_record(context.scene, face_side=face_side)
            if refusal:
                mesh_settings.status = f"Failed: {refusal}"
                print(f"[CFTUV][Hotspot] {refusal}: {detail}", flush=True)
                self.report({"ERROR"}, f"{refusal}: {detail}")
                return {"CANCELLED"}
            source_bm = bmesh.from_edit_mesh(source_obj.data)
            source_bm.edges.ensure_lookup_table()
            face = None
            if face_side is None:
                selected = [edge.index for edge in source_bm.edges if edge.select]
                if not selected:
                    mesh_settings.status = "Failed: select a whole PhysicalChain"
                    self.report({"WARNING"}, "ENVELOPE_DEBUG_EMPTY_SELECTION")
                    return {"CANCELLED"}
                # Предполёт источника: ребро нулевой длины называется здесь, до анализа и
                # расчёта, и остаётся выделенным; хост ничего не сваривает молча.
                refusal = zero_length_edge_refusal(source_bm, selected)
            else:
                face = self._plan_faces(mesh_settings, source_obj, source_bm, face_side)
                if face is None:
                    return {"CANCELLED"}
                selected, refusal = (), zero_length_refusal_in_faces(source_bm, face.plan.scope)
            if refusal is not None:
                mesh_settings.status = f"Failed: {refusal.message}"
                return reject_source(self, context, source_obj, source_bm, refusal)
            controller = _session(context)
            try:
                result = self._build_and_write(context, controller, source_obj, source_bm, selected, kernel_backend, hotspot, face)
            finally:
                # SNAPSHOT_BYTE_CHECK_LAUNCH_AFTER_BUTTON_V1: фоновая проверка первого нажатия стартует ПОСЛЕ хвоста кнопки (она занимает первичные ядра и замедляла хвост); в `finally`, чтобы отказ хвоста её не терял.
                controller.launch_pending_byte_check()
            if "FINISHED" in result:
                _watch_byte_check(controller, context.scene.name)
            return result
        finally:
            if spawn is not None:
                settle_press_spawn(spawn)  # SPAWNED_POOL_SETTLED_AT_PRESS_END_V1: невзятые процессы - по политике тёплого пула

    def _plan_faces(self, mesh_settings, source_obj, source_bm, side):
        """План нажатия по граням бевела (BEVEL_FACES_INWARD_OUTWARD_V1) либо `None`: отказ плана назван в статусе и консоли."""

        try:
            face_build = plan_face_build(source_bm, source_obj, side, strip_sides_only=mesh_settings.strip_sides_only)
        except BevelFacesRefused as exc:
            mesh_settings.status = f"Failed: {exc.outcome}"
            print(f"[CFTUV][BevelFaces] REFUSED {exc}", flush=True)
            self.report({"ERROR"}, str(exc))
            return None
        for line in plan_console_lines(face_build.plan):
            print(line, flush=True)
        if face_build.copy is not None:  # BEVEL_FACES_BOTH_V2: решения UV копии - строкой с числами (правило 4)
            print(f"[CFTUV][BevelCopy] {len(face_build.copy.faces)} faces, {len(face_build.copy.vertex_ids)} vertices" + "".join(f", {name} {count}" for name, count in face_build.copy.events), flush=True)
        return face_build

    def _build_and_write(self, context, controller, source_obj, source_bm, selected, kernel_backend, hotspot=None, face_build=None):
        """Прогон, массивы, запись объекта, запись для живой ширины, строки и отчёт; итог оператора. Фоновую проверку запускает вызывающий (`execute`).

        `face_build` (`FaceBuildV1`) - нажатие по граням бевела: анализ его граней, источники из его пакета, выделение граней возвращается.
        """

        from .envelope_production_export import (
            production_timing_text,
            receipt_console_lines,
            receipt_report_level,
            receipt_status_text,
        )

        settings = context.scene.hotspotuv_settings
        mesh_settings = getattr(context.scene, SETTINGS_ATTRIBUTE)
        source_object_key = _runtime_key(source_obj)
        source_data_key = _runtime_key(source_obj.data)
        from .envelope_resident import direct
        source_bm.faces.ensure_lookup_table()
        use_mesh = direct(kernel_backend)
        rim = getattr(mesh_settings, "rim_cleanup", "OFF") if face_build is None or face_build.plan.side == STRIP_BOUNDARIES else "OFF"
        if rim != "OFF":
            from .envelope_request_policy import stored_uv_policy

            if not use_mesh or stored_uv_policy(mesh_settings)[0] != ENVELOPE_UV_POLICY_DIRECT_STRIP:
                mesh_settings.status = "Rim Cleanup requires Rust and Straight strips with edges or Strip Borders"
                self.report({"WARNING"}, mesh_settings.status)
                return {"CANCELLED"}
        if use_mesh:
            source_revision = build = None
        elif face_build is None:
            face_indices = tuple(face.index for face in source_bm.faces)
            source_revision = mesh_revision = source_revision_from_bmesh(source_bm, source_obj, face_indices)
            build = lambda: build_analysis_bundle(source_bm, face_indices, source_obj, source_revision)  # noqa: E731 - отпечаток уже взят выше: второй раз его не берут
        else:
            source_revision, mesh_revision = face_build.revision, face_build.mesh_revision
            build = lambda: face_build.build_bundle(source_bm, source_obj)  # noqa: E731
        split = None
        try:
            press = lambda item, revision, make: self._press_run(context, controller, (source_object_key, source_data_key), kernel_backend, selected, item, revision, make)  # noqa: E731
            if use_mesh:
                face_build, bundle, selected, run, analyse = _resident_press(
                    controller, source_obj, selected, settings, mesh_settings, face_build, rim
                )
                mesh_revision = bundle.source_revision if face_build is None else face_build.mesh_revision
            else:
                bundle, selected, run = press(face_build, source_revision, build)
                analyse = lambda item: press(item, item.revision, lambda: item.build_bundle(source_bm, source_obj))  # noqa: E731
            if face_build is not None and face_build.plan.side == BOTH:  # BOTH_PATCH_SPLIT_V1: отказанный патч внешней части - куски
                from .envelope_resident_faces import split_refused_faces

                face_build, bundle, selected, run, split = split_refused_faces(face_build, source_bm, source_obj, bundle, selected, run, analyse)
        except Exception as exc:  # noqa: BLE001 - причина идёт владельцу
            outcome = getattr(exc, "outcome", None)  # отказ хоста или граней - по имени исхода, иное исключение - по типу
            mesh_settings.status = f"Failed: {getattr(outcome, 'value', outcome)}" if outcome else f"Decal mesh failed: {type(exc).__name__}"
            self.report({"ERROR"}, f"Envelope decal mesh failed: {exc}")
            return {"CANCELLED"}
        finally:
            if face_build is None:
                _restore_edge_selection(source_obj, selected)
            else:
                restore_face_selection(source_obj, face_build.plan.selected)
        both = face_build is not None and face_build.plan.side == BOTH and face_build.copy is not None
        resident = getattr(run, "resident", None)
        try:
            wings, wings_off = _note_both(face_build, bundle, run, mesh_settings) if both else (None, "")
            offset = float(mesh_settings.offset)
            arrays = resident.arrays() if resident else build_mesh_arrays(run.results, offset)
            receipt = write_decal_object(
                source_obj,
                run.results,
                offset=offset,
                material_name=resolve_decal_material_name(mesh_settings.material_name, bpy.data.materials),
                width=float(settings.envelope_debug_alpha),
                arrays=arrays,
                selection=selection_key(selected, face_build),
                hotspot=hotspot,
                wings=wings,
                **({"bevel_side": face_build.plan.side} if face_build is not None else {}),
                **({"rim_cleanup": True} if rim != "OFF" else {}),
                digest=False,  # MESH_DIGEST_OFF_BUTTON_V1: отпечаток записанного меша в продукте никто не читает
            )
        except ProductionWriteError as exc:
            if resident:
                resident.seed.engine.release()
            mesh_settings.status = f"Decal mesh not written: {exc.outcome}"
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}
        warning = _remember_press(controller, settings, source_obj, source_object_key, source_data_key, bundle,
                                  selected, mesh_revision, run, offset, arrays, receipt, use_mesh)
        # Строка и уровень отчёта — по КВИТАНЦИИ: пропуск писателя (`ADAPTER_*`) и мягкая находка стоят в них наравне с отказом продуктового пути.
        mesh_settings.status = receipt_status_text(receipt) + ("" if face_build is None else f" | {plan_summary(face_build.plan)}") + warning
        if resident and rim != "OFF":
            mesh_settings.status += resident.rim_status()
        if both:  # BEVEL_FACES_BOTH_V3: копия и внешняя часть, отказ внешней части по имени, деления рёбер рельса, вершины рельса без пары, крылья не строятся - всё названо
            mesh_settings.status += _both_status(face_build, arrays, receipt, wings_off, split)
        retired = _retired_uv_mode(mesh_settings)
        mesh_settings.timing = (
            f"{production_timing_text(run)} | "
            f"{receipt.faces} faces, {receipt.vertices} vertices"
        )
        backend_lines = resident.lines() if resident else backend_console_lines(run.results, run.kernel_backend, run.skeleton_backend, run.embedding_backend)
        for line in (*backend_lines, *receipt_console_lines(receipt, run.results), *counter_lines(receipt.object_name), *wing_counter_lines(receipt.object_name)):
            print(line, flush=True)
        unresolved = face_build is not None and face_build.plan.split is not None and face_build.plan.split.unresolved
        self.report(
            {"WARNING" if warning or unresolved or retired else receipt_report_level(receipt)},
            f"Decal mesh: {mesh_settings.status}",
        )
        return {"FINISHED"}

    def _press_run(self, context, controller, keys, kernel_backend, selected, face_build, revision, build) -> tuple:
        """Пакет анализа (из кэша сессии по ревизии) и прогон продуктового пути одного нажатия: `(пакет, рёбра-источники, прогон)`."""

        from .envelope_production_export import run_production
        from .envelope_request_policy import envelope_dissolve_uv_slide, envelope_stretch_budget, stored_uv_policy

        settings = context.scene.hotspotuv_settings
        mesh_settings = getattr(context.scene, SETTINGS_ATTRIBUTE)
        bundle = controller.get_analysis_bundle(keys[0], keys[1], revision, build)
        selected = selected if face_build is None else face_build.sources(bundle)
        run = run_production(
            controller,
            bundle,
            frozenset(selected),
            float(settings.envelope_debug_alpha),
            source_object_key=keys[0],
            source_data_key=keys[1],
            density=settings.envelope_debug_fan_density,
            uv_policy_id=stored_uv_policy(mesh_settings)[0],  # UNIFORM_UV_CUT_V1: вырезанный режим сцены - Straight strips, исход назван после прогона
            developable_stretch_budget=envelope_stretch_budget(settings.envelope_debug_max_stretch),
            silhouette_uv_slide=envelope_dissolve_uv_slide(settings.envelope_debug_dissolve_uv_tolerance),
            workers=settings.envelope_debug_workers,
            kernel_backend=kernel_backend,
            defer_byte_check=True,
            # CHORD_BUDGET_FROM_OFFSET_V1: смещение меша декали - и бюджет хорды материализации (ключ результата, не подготовки)
            decal_offset=getattr(mesh_settings, "offset", None),
            prepare_playback=True,
        )
        return bundle, selected, run


def _resident_press(controller, source_obj, selected, settings, mesh_settings, face_build, rim, *, classifications=None):
    from .envelope_resident import from_mesh

    options = {"rim_cleanup": rim} if rim != "OFF" else {}

    def analyse(item, **extra):
        bundle, run = from_mesh(controller, source_obj, selected, settings, mesh_settings, face_build=item, **options, **extra)
        return bundle, selected if item is None else bundle.face.sources, run

    if classifications is not None:
        # Replay the verified final scope, including cuts found on retries.
        return face_build, *analyse(face_build, classifications=classifications), analyse
    if face_build is not None and face_build.plan.side == BOTH:
        from .envelope_resident_faces import analyse_cover_faces

        return (*analyse_cover_faces(face_build, source_obj, analyse), analyse)
    bundle, sources, run = analyse(face_build)
    if face_build is not None and face_build.plan.strip_sides_only and face_build.plan.side == OUTWARD:
        from .envelope_resident_faces import retry_strip_sides

        face_build, bundle, sources, run = retry_strip_sides(face_build, source_obj, bundle, sources, run, analyse)
    return face_build, bundle, sources, run, analyse


def _remember_press(controller, settings, source_obj, source_object_key, source_data_key, bundle,
                    selected, mesh_revision, run, offset, arrays, receipt, use_mesh):
    from .envelope_decal_reopen import clear_recipe, save_recipe

    decal = bpy.data.objects.get(receipt.object_name or "")
    clear_recipe(decal)
    try:
        _remember_written(controller, settings, source_obj, source_object_key, source_data_key, bundle,
                          selected, mesh_revision, run, offset, arrays, receipt.object_name)
    except Exception as exc:  # The Blender write has already succeeded.
        controller.width_build = None
        print(f"[CFTUV][WidthLive] the build was not remembered: {type(exc).__name__}: {exc}", flush=True)
        return " | WIDTH_SESSION_UNAVAILABLE"
    if use_mesh and run.resident and receipt.faces:
        return save_recipe(source_obj, decal, controller.width_build, offset)
    return ""


def _remember_written(controller, settings, source_obj, source_object_key, source_data_key, bundle,
                      selected, mesh_revision, run, offset, arrays, object_name, *, reopened=None):
    resident = getattr(run, "resident", None)
    record = remember_build(
        controller,
        source_obj.name,
        bundle,
        run,
        source_object_key=source_object_key,
        source_data_key=source_data_key,
        selected=selected,
        density=settings.envelope_debug_fan_density,
        stretch_percent=int(settings.envelope_debug_max_stretch),
        dissolve_percent=float(settings.envelope_debug_dissolve_uv_tolerance),
        width=float(settings.envelope_debug_alpha),
        kernel_backend=run.kernel_backend,
        skeleton_backend=run.skeleton_backend,
        embedding_backend=run.embedding_backend,
        mesh_digest=mesh_revision.digest,
        decal_binding=decal_binding(object_name),
        reopened=reopened,
    )
    key = sample_key(record, offset)
    if resident:
        sample = resident.display(key)
    else:
        from .envelope_playback_seed import attach

        sample = build_sample(run.results, arrays, key, float(settings.envelope_debug_alpha))
        attach(sample, run)
    note_button_display(controller, sample)
    # Владение мешем (тождество, размеры, поколение раскладки, её отпечаток) — тут же после записи: превью меша принадлежит только ему.
    owner = capture_ownership(controller, bpy.data.objects.get(object_name or ""), sample)
    if reopened is not None:
        if owner is None:
            raise ValueError("REOPEN_OWNERSHIP_LOST")
        owner.own_writes = 0
    schedule_idle_preparation(controller, record)  # WIDTH_PREVIEW_INPUTS_DEFERRED_V1: пути линий превью строит простой после нажатия, а не кнопка


def _retired_uv_mode(mesh_settings) -> str:
    """UNIFORM_UV_CUT_V1: исход `UV_MODE_RETIRED:UNIFORM`, если сцена хранит вырезанный режим UV (прогон уже шёл как Straight strips), иначе пусто;
    исход назван в сохраняемой строке статуса, строкой консоли и уровнем отчёта WARNING - режим не меняется молча."""

    from .envelope_request_policy import stored_uv_policy

    retired = stored_uv_policy(mesh_settings)[1]
    if retired:
        mesh_settings.status += f" | {retired}"
        print(f"[CFTUV][DecalMesh] {retired}: the scene stores the cut UV layout 'Uniform trim'; built as Straight strips (UNIFORM_UV_CUT_V1)", flush=True)
    return retired


def _note_both(face_build, bundle, run, mesh_settings) -> tuple:
    """BEVEL_FACES_BOTH_V2: копия граней бевела - домен сборки меша этого нажатия (номер патча за пакетом), до первых массивов; `(запись крыльев, исход отказа крыльев)`."""

    copy_patch = 1 + max((int(patch) for patch in bundle.patch_graph.nodes), default=-1)
    copy = copy_result(face_build.copy, copy_patch, bundle.source_revision)
    if getattr(run, "resident", None):
        from .envelope_resident_faces import attach

        attach(run.resident, copy)
    else:
        note_copy(copy, (result.domain_id for result in run.results))
    return wings_press_record(face_build, copy_patch)


def _both_status(face_build, arrays, receipt, wings_off: str, split=None) -> str:
    """Хвост строки статуса нажатия Both: части (копия, внешняя часть и её отказы), вершины рельса копии, вставшие в рёбра внешней части
    (BEVEL_COPY_RAIL_SPLIT_V3), и отказы деления, вершины рельса без пары, разрез отказанных патчей (BOTH_PATCH_SPLIT_V1), отказ крыльев."""

    unpaired = rail_unpaired(arrays)
    counters = dict(getattr(arrays, "weld_counters", ()) or ())
    text = f" | {parts_summary(len(face_build.copy.faces), receipt.domains, receipt.skipped)}"
    for name in (BEVEL_COPY_RAIL_SPLIT, BEVEL_COPY_RAIL_SPLIT_REFUSED, BEVEL_COPY_RAIL_SPLIT_MITER_FALLBACK):
        text += f", {name} {counters[name]}" if counters.get(name) else ""
    text += f", {BEVEL_COPY_RAIL_UNPAIRED} {unpaired}" if unpaired else ""
    if split is not None:
        text += " | " + split_summary(split.patches, split.pieces, split.rounds, dict(split.refused), split.no_cut)
    return text + (f" | {wings_off}" if wings_off else "")


_CLASSES = (HOTSPOTUV_DecalMeshSettings, HOTSPOTUV_OT_BuildEnvelopeDecalMesh, HOTSPOTUV_OT_RebindDecal, HOTSPOTUV_OT_MoveWallCut,
            HOTSPOTUV_OT_SeparateWallCopy,
            HOTSPOTUV_OT_ScaffoldStraight,
            HOTSPOTUV_OT_UnwrapScaffold, HOTSPOTUV_OT_InspectUVGraph, HOTSPOTUV_OT_StructureOverlay,
            HOTSPOTUV_OT_PickPatch,
            HOTSPOTUV_OT_ApartPatch, HOTSPOTUV_OT_SelectCorners, HOTSPOTUV_OT_SelectFaces, HOTSPOTUV_OT_SelectBorders,
            HOTSPOTUV_OT_SelectBevelFaces, HOTSPOTUV_OT_SeamBevel, HOTSPOTUV_OT_ReviewBevel, HOTSPOTUV_OT_BevelRole)


def fold_scene_settings() -> int:
    """Переносит выбор прежней настройки скелета в главный переключатель во всех сценах файла (`fold_legacy_skeleton_setting`); число сцен, где она лежала."""

    folded = 0
    for scene in bpy.data.scenes:
        settings = getattr(scene, SETTINGS_ATTRIBUTE, None)
        if settings is not None and fold_legacy_skeleton_setting(settings) is not None:
            folded += 1
    return folded


@persistent
def _fold_after_load(*_args) -> None:
    """Загрузка файла: сцены, сохранённые с прежней настройкой скелета, получают главный переключатель (панель показывает то, что считает кнопка)."""

    try:
        fold_scene_settings()
    except Exception as exc:  # noqa: BLE001 - миграция не ломает загрузку: чтение `kernel_backend_of` и так учитывает прежний ключ
        print(f"[CFTUV][Backend] legacy skeleton setting was not folded: {type(exc).__name__}: {exc}", flush=True)


def _fold_once():
    """Таймер регистрации: аддон включён в открытой сцене (у `load_post` повода нет), а в ограниченном контексте регистрации `bpy.data` не читается."""

    _fold_after_load()
    return None


def _draw_decal_mesh_menu(self, _context):
    layout = self.layout
    layout.separator()
    layout.operator_context = "INVOKE_REGION_WIN"
    layout.operator(HOTSPOTUV_OT_BuildEnvelopeDecalMesh.bl_idname, icon="MESH_DATA")
    layout.operator("hotspotuv.adjust_decal_width", icon="ARROW_LEFTRIGHT")


def register_production_operator() -> None:
    """Регистрация настроек, оператора и свойства сцены. Повтор безопасен."""

    from .envelope_width_modal import register_width_tools
    from .hotspot_panel import register_hotspot

    for cls in _CLASSES:
        if getattr(cls, "is_registered", False):
            bpy.utils.unregister_class(cls)
        bpy.utils.register_class(cls)
    setattr(
        bpy.types.Scene,
        SETTINGS_ATTRIBUTE,
        PointerProperty(type=HOTSPOTUV_DecalMeshSettings),
    )
    register_width_tools()
    recovery_handlers(True)
    bpy.types.VIEW3D_MT_edit_mesh.remove(_draw_decal_mesh_menu)
    bpy.types.VIEW3D_MT_edit_mesh.append(_draw_decal_mesh_menu)
    bpy.types.VIEW3D_MT_edit_mesh_select_linked.remove(draw_bevel_linked_menu)
    bpy.types.VIEW3D_MT_edit_mesh_select_linked.append(draw_bevel_linked_menu)
    register_hotspot()  # HOTSPOT_MARKUP_V1: режим Hotspot панели декали
    if _fold_after_load not in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.append(_fold_after_load)
    if not bpy.app.timers.is_registered(_fold_once):
        bpy.app.timers.register(_fold_once, first_interval=0.0)
    from .envelope_resident import reference_reason
    from .envelope_worker_python import transport_available

    if reference_reason(DEFAULT_KERNEL_BACKEND) in {"RESIDENT_DISABLED", "REFERENCE_REQUESTED"} and transport_available():
        from .envelope_pool_prewarm import schedule_pool_prewarm

        schedule_pool_prewarm()


def unregister_production_operator() -> None:
    """Снятие в обратном порядке; без регистрации не делает ничего."""

    from .envelope_width_modal import unregister_width_tools
    from .hotspot_panel import unregister_hotspot

    close_review()
    close_structure_overlay()
    close_pick()
    recovery_handlers(False)
    prewarm = sys.modules.get(f"{__package__}.envelope_pool_prewarm")
    if prewarm is not None:
        prewarm.cancel_pool_prewarm()
    bpy.types.VIEW3D_MT_edit_mesh_select_linked.remove(draw_bevel_linked_menu)
    bpy.types.VIEW3D_MT_edit_mesh.remove(_draw_decal_mesh_menu)
    unregister_width_tools()
    unregister_hotspot()
    while _fold_after_load in bpy.app.handlers.load_post:
        bpy.app.handlers.load_post.remove(_fold_after_load)
    if bpy.app.timers.is_registered(_fold_once):
        bpy.app.timers.unregister(_fold_once)
    if hasattr(bpy.types.Scene, SETTINGS_ATTRIBUTE):
        delattr(bpy.types.Scene, SETTINGS_ATTRIBUTE)
    for cls in reversed(_CLASSES):
        if getattr(cls, "is_registered", False):
            bpy.utils.unregister_class(cls)


__all__ = (
    "HOTSPOTUV_DecalMeshSettings",
    "HOTSPOTUV_OT_BuildEnvelopeDecalMesh",
    "SETTINGS_ATTRIBUTE",
    "UNDO_REQUIRED_REASON",
    "fold_scene_settings",
    "register_production_operator",
    "unregister_production_operator",
)
