"""Исполнение модального инструмента ширины: всё, что оператор делает с Blender, кроме самого класса.

`envelope_width_modal` — тонкая оболочка (класс оператора, перевод событий Blender, регистрация). Всё,
что имеет смысл проверить без интерфейса, лежит здесь функциями, и смок вызывает ТЕ ЖЕ функции, что оператор:

- `view_scale_of` — ось (точка выбранных цепей на экране) и метры на пиксель в глубине цепей;
- `begin_adjust` — запись, с которой начинается перетаскивание (стартовая ширина, автомат, смещение декали);
- `apply_step` — итог события: мгновенное превью на новой ширине и заголовок области;
- `finish_adjust` — подтверждение (ширина уходит в ползунок один раз, дальше работает путь ползунка:
  заказ точного пересчёта планировщиком, `envelope_width_live`) либо отмена (превью снято, ничего не менялось).

В течение перетаскивания в свойство ширины НИЧЕГО не пишется: меняются линии превью, заголовок и — когда у сессии есть модель —
позиции и UV настоящего меша декали (`envelope_width_mesh_preview`, `PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`: аффинный сертификат одного точного прогона; структуру проверяет следующий прогон).
Линии при живой модели остаются только там, где меш не движется (`envelope_width_live.width_event_preview`, `PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1`).
Меш при этом тот же объект и тот же датаблок (`foreach_set`, ни одного нового датаблока), поэтому отмена возвращает прежний меш ПОБИТОВО
(`restore_base_mesh`: кадр на ширине базы — сама база), а подтверждение — единственная запись в свойство, один заказ точного счёта и
один шаг отмены на всё перетаскивание (его кладёт Blender при завершении оператора с флагом UNDO). Вход в инструмент ничего не заказывает и не ждёт:
модель строится из образца на экране при первом кадре (`envelope_width_mesh_preview.ensure_model`, миллисекунды numpy).
"""

from __future__ import annotations

from dataclasses import dataclass

from .envelope_gc_pause import gc_paused_function
from .envelope_width_adjust import PHASE_ACTIVE, PHASE_CONFIRMED, WidthAdjustSessionV1, WidthStepV1, canonical_rna_width
from .envelope_width_live import (
    begin_coherent_drag,
    begin_gpu_drag,
    begin_live_drag,
    drop_width_preparation,
    end_live_drag,
    prepare_width_commit,
    preview_now,
    queue_event_frame,
    request_drag_tick,
    resume_width_commit,
    resolved_preview_inputs,
    set_preview,
    settle_at_confirm,
    width_event_preview,
    width_problem,
)
from .envelope_width_mesh_preview import begin_drag, finish_drag, moving_now

NO_VIEW = "Adjust Decal Width needs a 3D View"


@dataclass(frozen=True, slots=True)
class ViewScaleV1:
    """Ось и масштаб экрана: точка в пикселях региона и единицы длины сцены на пиксель."""

    pivot: tuple[float, float]
    metres_per_pixel: float


@dataclass(slots=True)
class AdjustRuntimeV1:
    """Состояние одного перетаскивания: автомат и то, что нужно его исполнению."""

    session: WidthAdjustSessionV1
    controller: object
    offset: float
    start_width: float
    last_step: WidthStepV1 | None = None


def _controller_of(context):
    manager = getattr(context, "window_manager", None)
    return None if manager is None else getattr(manager, "_cftuv_envelope_debug_session", None)


def poll_problem(context, *, restore=False) -> str:
    """Only invoking the tool may rebuild a saved session. UI polling stays read-only."""
    problem = width_problem(context)
    if not problem:
        return ""
    from .envelope_decal_reopen import can_reopen, reopen_problem

    if not can_reopen(context, _controller_of(context)):
        return problem
    if not restore:
        return ""
    return reopen_problem(context) or width_problem(context)


def window_region(area):
    """Регион WINDOW области 3D View и его `region_3d`, либо `(None, None)`."""

    if area is None or area.type != "VIEW_3D":
        return None, None
    region = next((item for item in area.regions if item.type == "WINDOW"), None)
    space = area.spaces.active
    return region, getattr(space, "region_3d", None)


def view_scale_of(context) -> ViewScaleV1 | None:
    """Ось и метры на пиксель по текущему виду; `None` — вида нет (фоновый Blender, нет 3D View)."""

    import bpy
    from bpy_extras import view3d_utils
    from mathutils import Vector

    from .envelope_width_preview import chain_centroid

    region, rv3d = window_region(getattr(context, "area", None))
    controller = _controller_of(context)
    record = None if controller is None else controller.width_build
    if region is None or rv3d is None or record is None:
        return None
    source = bpy.data.objects.get(record.source_name)
    inputs = resolved_preview_inputs(controller, record)
    centre = inputs.centroid_v1() if hasattr(inputs, "centroid_v1") else (None if inputs is None else chain_centroid(inputs))
    if source is None or centre is None:
        return None
    world = source.matrix_world @ Vector(centre)
    pivot = view3d_utils.location_3d_to_region_2d(region, rv3d, world)
    if pivot is None:
        return None
    here = view3d_utils.region_2d_to_location_3d(region, rv3d, pivot, world)
    there = view3d_utils.region_2d_to_location_3d(region, rv3d, (pivot[0] + 1.0, pivot[1]), world)
    scale = max(float(source.matrix_world.median_scale), 1e-12)
    per_pixel = (there - here).length / scale
    if not per_pixel > 0.0:
        return None
    return ViewScaleV1((float(pivot[0]), float(pivot[1])), per_pixel)


def begin_adjust(context, mouse, view: ViewScaleV1) -> AdjustRuntimeV1 | str:
    """Запись перетаскивания либо строка причины отказа (инструмент недоступен)."""

    problem = poll_problem(context, restore=True)
    if problem:
        return problem
    controller = _controller_of(context)
    record = getattr(controller, "width_build", None)
    if getattr(record, "reopened", None):
        from .envelope_decal_reopen import check_resumed
        from .envelope_production_mesh import decal_for_build
        from .envelope_width_live import _active_source

        source = _active_source(context)
        try:
            check_resumed(record, source, decal_for_build(source, record))
        except Exception as exc:
            return f"REOPEN_VALIDATION_FAILED {exc}"
    settings = context.scene.hotspotuv_settings
    mesh_settings = context.scene.hotspotuv_decal_mesh
    start = float(settings.envelope_debug_alpha)
    session = WidthAdjustSessionV1(
        start,
        pivot=view.pivot,
        start_mouse=mouse,
        metres_per_pixel=view.metres_per_pixel,
    )
    runtime = AdjustRuntimeV1(session, controller, float(mesh_settings.offset), start)
    begin_drag(controller)  # пока идёт перетаскивание, действуют точные lean-кадры (`request_drag_tick`, WIDTH_REFRESH_LEAN_V1); запомнено, к чему вернёт отмена
    begin_gpu_drag(controller, mesh_settings)  # GPU_AFFINE_DRAG_V1: кадры модели этого перетаскивания показывают узлы Blender (настройка выключена - как прежде)
    begin_coherent_drag(controller, mesh_settings)  # LIVE_DRAG_COHERENT_V1: за рукой идёт каждый домен, точный меш - одним кадром на остановке (настройка выключена - как прежде)
    live = begin_live_drag(controller, mesh_settings)  # LIVE_DRAG_STREAM_V1: журнал живого точного меша этого перетаскивания (настройка выключена - `None`)
    from . import envelope_width_playback as playback

    use_native = playback.begin(controller, runtime.offset)
    if live is None and use_native:
        playback.initial_contour(controller, controller.width_playback, start)
    elif live is None:
        # Начальное превью на стартовой ширине: линии видны сразу, ещё до первого движения, и только там, где меш модели не движется.
        preview_now(controller, start, runtime.offset, moving_now(controller, start))
    else:
        set_preview(controller, None)  # LIVE_DRAG_MESH_ONLY_V1: при живом точном меше линий нет - виден только меш
    return runtime


def set_header(context, text: str | None) -> None:
    """Заголовок области 3D View (`None` возвращает прежний); без области — ничего."""

    area = getattr(context, "area", None)
    if area is not None:
        area.header_text_set(text)


def apply_step(context, runtime: AdjustRuntimeV1, step: WidthStepV1) -> None:
    """Итог события: превью на новой ширине (только если она изменилась) и заголовок."""

    previous = runtime.start_width if runtime.last_step is None else runtime.last_step.width
    runtime.last_step = step
    width = canonical_rna_width(step.width)
    if step.phase == PHASE_ACTIVE and step.changed and width != canonical_rna_width(previous):
        drop_width_preparation(runtime.controller, "WIDTH_CHANGED")
        # LIVE_DRAG_WRITE_COALESCED_V1: в обоих режимах таймер пишет последнюю ширину такта.
        if not queue_event_frame(runtime.controller, width, runtime.offset):
            width_event_preview(runtime.controller, width, runtime.offset)
        request_drag_tick(context, runtime.controller, width)
        prepare_width_commit(runtime.controller, width)
    set_header(context, step.header)


@gc_paused_function
def finish_adjust(context, runtime: AdjustRuntimeV1, *, confirmed: bool) -> str:
    """Подтверждение либо отмена: `FINISHED` (ширина записана, заказан точный счёт) или `CANCELLED`.

    Подтверждение без перемены ширины — `CANCELLED` (шага отмены нет, нечего откатывать). Единственная запись
    в свойство ширины стоит здесь: её калбэк (`schedule_width_live`) пересчитает превью и закажет точный
    результат планировщиком.

    GC_PAUSED_DURING_WIDTH_TICK_V1: тело (отмена: меш возвращается на базу; подтверждение: запись свойства и заказ) идёт при выключенном сборщике. Подтверждённый ответ - COMMIT-заказ
    того же планировщика: его счёт в потоке и применение держат паузу сами (`envelope_width_live`), здесь она нужна только телу, и кончается она с возвратом: ожидание счёта - простой.
    """

    set_header(context, None)
    width = canonical_rna_width(runtime.session.width)
    commit = confirmed and runtime.session.phase == PHASE_CONFIRMED and width != canonical_rna_width(runtime.start_width)
    controller = runtime.controller
    if commit:
        settle_at_confirm(controller)  # LIVE_DRAG_SETTLE_AT_CONFIRM_V1: посчитанный и ждавший остановки руки такт ложится до COMMIT, пока перетаскивание ещё идёт
    controller.width_frame_pending = None  # LIVE_DRAG_WRITE_COALESCED_V1: ждавший кадр события не пишется после конца перетаскивания (подтверждение пишет кадр ширины отпускания само)
    # До записи ширины: lean-заказ, что ещё в пути, подтверждением снимается, а его результат отбрасывается. Отмена возвращает меш на то, что показывали к началу перетаскивания, побитово.
    try:
        finish_drag(controller, restore=not commit)
        end_live_drag(controller, runtime.session.floor_hits)  # LIVE_DRAG_STREAM_V1: строка журнала перетаскивания в консоль (настройка выключена и пол не держал ширину - ничего)
        if commit:
            controller.width_resume = None
            # LIVE_DRAG_NO_LINES_AFTER_CONFIRM_V1: калбэк этой записи пишет кадр меша на ширине отпускания и линий не считает, если перетаскивание шло с живым точным мешем.
            # LIVE_DRAG_COHERENT_V1: кадр отпускания - тоже связный (домены за окном не прыгают назад до COMMIT).
            controller.width_confirm_live = getattr(controller, "width_live_drag", None) is not None
            controller.width_confirm_event = getattr(controller, "width_drag_event", None)
            try:
                context.scene.hotspotuv_settings.envelope_debug_alpha = width
            finally:
                controller.width_confirm_event = None
                controller.width_confirm_live = False
            from .envelope_resident_history import remember_confirmation

            remember_confirmation(controller, width)
            return "FINISHED"
        set_preview(runtime.controller, None)
        resume_width_commit(context, controller)
        return "CANCELLED"
    finally:
        controller.width_coherent_drag = False  # LIVE_DRAG_COHERENT_V1 заканчивается с перетаскиванием
        from .envelope_width_playback import end

        end(controller)
        drop_width_preparation(controller, "UNCLAIMED" if commit else "CANCELLED")


__all__ = (
    "AdjustRuntimeV1",
    "NO_VIEW",
    "ViewScaleV1",
    "apply_step",
    "begin_adjust",
    "finish_adjust",
    "poll_problem",
    "set_header",
    "view_scale_of",
    "window_region",
)
