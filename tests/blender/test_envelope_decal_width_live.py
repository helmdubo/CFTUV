"""Blender 4.5 background smoke: живая ширина декали (DECAL-WIDTH-LIVE).

В фоновом Blender таймеры `bpy.app.timers` не срабатывают, а обработчики отрисовки не вызываются, поэтому
смок ШАГАЕТ таймер сам (как смок превью alpha) и проверяет геометрию превью чистой функцией; рисование (`gpu`)
проверяют глаза владельца. Утверждения стоят на числах и содержимом меша (`mesh_content_digest`):

1. ПЯТЬ ИЗМЕНЕНИЙ ШИРИНЫ через путь `update` ползунка после «Build Decal Mesh»: каждое сразу даёт превью
   `PREVIEW_BINARY64_V1` и кадр модели (`PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`: модель из сертификата образца кнопки
   строится на первом же событии и двигает оба патча шва, поэтому линий нет, `PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1`
   назван на каждом пропущенном пути; без модели у шва линия с каждой стороны); точный путь до паузы меш НЕ тронул
   (датаблоки, указатели и свойство ширины те же), таймер взведён; шаги
   таймера считают ОДНО значение — последнее; результат применён НА МЕСТЕ (тот же объект, тот же датаблок
   меша, число датаблоков не изменилось) и ПОБИТОВО равен прямому нажатию кнопки на последней ширине — в
   тёплой сессии и в холодной; превью и кадр модели после применения сняты, ширина записана в свойство объекта;
2. ТО ЖЕ НА ДВУХ ВОРКЕРАХ: живой пул берёт точный пересчёт из потока планировщика, ответ тот же;
3. МОДАЛЬНЫЙ ИНСТРУМЕНТ (автомат и исполнение, те же функции, что у оператора): перетаскивание меняет ТОЛЬКО
   превью и кадр модели в меше (счётчики планировщика те же, свойство ширины то же); подтверждение пишет ширину в ползунок один
   раз, заказывает точный пересчёт (до него меш — кадр модели на итоговой ширине), итоговый меш равен прямой кнопке; отмена
   оставляет ширину и меш побитово прежними и снимает превью;
4. ОТМЕНА (Undo): применение таймером не создаёт и не освобождает датаблоков; после шага отмены, поставленного
   ДО точного результата (как у модального оператора), `ed.undo`/`ed.redo` оставляют сцену целой, а расхождение
   ползунка и записанной в меш ширины (`cftuv_decal_width`; кадр модели её не пишет) после Redo сверяет
   `reconcile_after_history` и заказывает пересчёт;
5. РЕГИСТРАЦИЯ: оператор `hotspotuv.adjust_decal_width` объявлен с UNDO, оверлей и обработчики (история, загрузка,
   depsgraph) стоят;
6. ЦЕЛЬ — СОБСТВЕННАЯ ДЕКАЛЬ АКТИВНОГО ОБЪЕКТА (ошибка владельца: «аджастмент есть, а сетки для аджастмента нет»):
   сборка на меше A, переход на меш B без декали — инструмент недоступен с причиной «Build Decal Mesh first for B»
   (`poll` оператора, `begin_adjust` клавиши, путь ползунка ничего не заказывает и не рисует); сборка на B открывает
   его, возврат к A закрывает (запись кнопки одна на окно); смена активного снимает превью, но принятый заказ
   доезжает до декали прежнего объекта; поле подтягивается к ширине меша без пересчёта; активная декаль ведёт к своему
   источнику; удаление декали закрывает инструмент и снимает линии;
7. КОЛЬЦО КУПОЛА ПОД СУЖЕННОЙ ДОСЯГАЕМОСТЬЮ: карта купола при умолчании досягаемости отказывает швом, кнопка строит её под
   `alpha * (1 + b)` (0.3 м при ширине 0.25); ширина 0.3 через путь ползунка пересобирает карту под 0.36 м (своя
   карта, а не прежняя 0.3 м), меш применён на месте и ПОБИТОВО равен прямому нажатию в холодной сессии;
8. ПРЕВЬЮ МЕША (`PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`, `envelope_width_mesh_preview`): модель строится из аффинного сертификата образца кнопки при входе инструмента (затравочных
   прогонов нет), настоящий меш двигается каждый кадр перетаскивания (позиции и UV; датаблоки, указатели и свойство ширины
   меша те же, заказа точного счёта нет), на ширине базы он побитово база, отмена возвращает его побитово, подтверждение даёт точный меш,
   равный холодной кнопке (отклонение превью от него названо числом), а меш чужого состава снимает модель с названной причиной;
9. ВЛАДЕНИЕ МЕШЕМ (аудит ad6074f, F2): превью пишется только в меш, который записал точный путь. Свои записи (кнопка, кадры, точный результат)
   обработчик depsgraph не принимает за чужие; подмена датаблока с теми же счётчиками и свойствами, правка раскладки при тех же счётчиках
   (в Object и через Edit с правкой UV), обновление геометрии декали мимо нас и шаг Undo/Redo снимают модель с названной причиной, ничего
   не записав в меш, а точный путь после этого работает как прежде (меш равен холодной кнопке) и заводит владение и модель заново.

10. ТОЧНЫЕ LEAN-КАДРЫ ВО ВРЕМЯ ПЕРЕТАСКИВАНИЯ (WIDTH_REFRESH_LEAN_V1, настройка `drag_exact_ticks`): кадр от паузы руки ложится в меш и заменяет образец на экране, кадры
    не пополняют кэши, меш кадра равен мешу зафиксированного ответа на той же ширине (по месту и пересборкой по образу), отмена
    возвращает меш, образец и модель побитово.

10a. ИНКРЕМЕНТАЛЬНЫЕ ТАКТЫ (WIDTH_REFRESH_INCREMENTAL_V1, `drag_exact_ticks` по умолчанию заказывает именно их): такт считает заново только домены вне сертификата, образец складывается из образца на экране; меш такта равен
    мешу зафиксированного ответа на той же ширине с точностью float32, кэши не пополняются, сверку делает полный lean-такт под названной причиной, а подтверждение - зафиксированный ответ; отмена возвращает меш побитово.

11. ОТПЕЧАТОК МЕША ИСТОЧНИКА (S5, `envelope_source_check`): запись отвечает, пока байты массивов меша те же; правка вершины даёт полный путь и `SOURCE_CHANGED`.

Прогон (без `--factory-startup`: sympy в 4.5 живёт в профиле пользователя):
blender --background --python-exit-code 1 --python <этот файл>
Последняя строка при успехе: ENVELOPE_DECAL_WIDTH_LIVE_BLENDER_SMOKE_OK
"""

from __future__ import annotations

import dataclasses
from pathlib import Path
import sys
import time

import bpy


REPO_ROOT = Path(__file__).resolve().parents[2]
for path in (REPO_ROOT, REPO_ROOT / "kernel" / "src"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))


def _retire_the_profile_addon_copy() -> None:
    """Профиль Blender держит включённой УСТАНОВЛЕННУЮ копию `cftuv`: её обработчики depsgraph/история/загрузка уже стоят.

    Смок чистит `sys.modules` и ставит рядом обработчики рабочего дерева, но обработчик установленной копии остаётся в
    `bpy.app.handlers` и разделяет с деревом сессию окна. Метка `pending_own_update` (F2) гаснет от первого же обработчика, и второй
    читает собственную запись кнопки как чужую: модель снята `PREVIEW_DECAL_CHANGED_EXTERNALLY`, смок падает на «затравке». Установленную копию
    выключаем её же `unregister` ДО чистки модулей: в процессе остаётся одна копия аддона, как у владельца в Blender.
    """

    installed = sys.modules.get("cftuv")
    origin = getattr(installed, "__file__", None)
    if installed is None or origin is None or Path(origin).resolve().is_relative_to(REPO_ROOT):
        return
    try:
        installed.unregister()
    except Exception as exc:  # noqa: BLE001 - назван и не скрыт: остаток поймает проверка обработчиков в _main
        print(f"WIDTH_LIVE_SMOKE installed addon copy did not unregister cleanly: {type(exc).__name__}: {exc}")


_retire_the_profile_addon_copy()
for module_name in tuple(sys.modules):
    if module_name == "cftuv" or module_name.startswith("cftuv."):
        del sys.modules[module_name]

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import _enter_edge_selection  # noqa: E402
from test_envelope_production_mesh import (  # noqa: E402
    DECAL,
    DOME,
    SOURCE,
    _assert_scene_links_only_live_objects,
    _build_dome_ring,
    _decal_objects,
    _decal_settings,
    _enable_background_undo,
    _fresh_scene,
    _redo_and_check,
    _rim_edges,
    _settings,
    _assert_reaches,
    _walk_every_datablock,
)


DRAG = (0.30, 0.31, 0.32, 0.33, 0.34)
#: Заказ вместе с превью обязан вернуться быстро: превью на шве из одного ребра стоит доли миллисекунды.
ORDER_BUDGET_SECONDS = 0.05


def _controller():
    return bpy.context.window_manager._cftuv_envelope_debug_session


def _scheduler():
    scheduler = _controller().width_live
    assert scheduler is not None
    return scheduler


def _digest():
    from cftuv.envelope_production_mesh import mesh_content_digest

    return mesh_content_digest(bpy.data.objects[DECAL].data)


def _datablock_counts():
    return {
        name: len(getattr(bpy.data, name))
        for name in ("objects", "meshes", "materials", "texts", "grease_pencils", "collections")
        if hasattr(bpy.data, name)
    }


def _fresh(*, workers=0):
    source = _fresh_scene(workers=workers, alpha=0.25)
    controller = _controller()
    if controller is not None:
        old = controller.width_live
        if old is not None and bpy.app.timers.is_registered(old._callback):
            bpy.app.timers.unregister(old._callback)
        controller.width_live = None  # счётчики каждого сценария свои
        old = controller.alpha_preview
        if old is not None and bpy.app.timers.is_registered(old._callback):
            bpy.app.timers.unregister(old._callback)
        controller.alpha_preview = None
    return source


def _press(source):
    seam = [edge.index for edge in source.data.edges if edge.use_seam]
    assert seam
    if bpy.context.mode != "EDIT_MESH":
        bpy.context.view_layer.objects.active = source
        _enter_edge_selection(source, seam)
    assert bpy.ops.hotspotuv.build_envelope_decal_mesh() == {"FINISHED"}
    return bpy.data.objects[DECAL]


def _pump(*, timeout=120.0):
    """Таймер без главного цикла: вызывает зарегистрированную функцию и спит, сколько она просит."""

    scheduler = _scheduler()
    callback = scheduler._callback
    end = time.perf_counter() + timeout
    steps = []
    while True:
        started = time.perf_counter()
        delay = callback()
        steps.append(time.perf_counter() - started)
        if delay is None:
            if bpy.app.timers.is_registered(callback):
                bpy.app.timers.unregister(callback)
            return steps
        assert time.perf_counter() < end, "width live did not settle"
        time.sleep(delay)


def _drag(values, *, pause=0.01):
    """Значения через путь `update`; возвращает секунды главного потока на каждое изменение."""

    settings = _settings()
    spent = []
    for value in values:
        started = time.perf_counter()
        settings.envelope_debug_alpha = value
        spent.append(time.perf_counter() - started)
        time.sleep(pause)
    return spent


def _direct_digest_at(width, *, cold):
    """Прямое нажатие кнопки на `width` (тёплая либо холодная сессия) и дайджест меша, который она оставила."""

    settings = _settings()
    controller = _controller()
    if cold:
        controller.clear()
        controller.width_live = None
    settings.envelope_debug_alpha = width
    controller.supersede_preview("direct press")
    source = bpy.data.objects[SOURCE]
    seam = [edge.index for edge in source.data.edges if edge.use_seam]
    bpy.context.view_layer.objects.active = source
    _enter_edge_selection(source, seam)
    assert bpy.ops.hotspotuv.build_envelope_decal_mesh() == {"FINISHED"}
    return _digest()


def _run_five_changes(*, workers):
    from cftuv.envelope_width_preview import (
        PREVIEW_BINARY64_V1,
        PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1,
        compute_width_preview,
    )
    from cftuv.envelope_width_preview_model import PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1

    source = _fresh(workers=workers)
    decal = _press(source)
    controller = _controller()
    settings = _settings()
    record = controller.width_build
    from cftuv.envelope_width_live import has_preview_runs, resolved_preview_inputs

    assert record is not None and has_preview_runs(record.preview_inputs), "the button must remember the build"
    assert controller.width_preview is None
    assert controller.width_displayed is not None and controller.width_model is None  # модель строит первое событие, не кнопка
    before = _digest()
    start = float(settings.envelope_debug_alpha)
    mesh_pointer, object_pointer = decal.data.as_pointer(), decal.as_pointer()
    blocks = _datablock_counts()

    spent = _drag(DRAG)
    scheduler = _scheduler()
    # 1. Заказ: быстро (превью и кадр модели внутри), превью есть, таймер взведён, счёт не стартовал.
    assert max(spent) < ORDER_BUDGET_SECONDS, spent
    state = controller.width_preview
    width = float(settings.envelope_debug_alpha)
    assert state is not None and state.preview.method == PREVIEW_BINARY64_V1
    assert state.preview.width == width
    assert state.source_name == SOURCE and state.serial == 5
    # Модель из сертификата образца кнопки (AFFINE_DRAG_CERTIFICATE_V1) построена первым событием ползунка: каждое событие — кадр
    # настоящего меша, и оба патча шва движутся, поэтому линий нет, а каждый пропущенный путь назван (PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1).
    frame = controller.width_mesh_preview
    assert controller.width_model is not None, controller.width_model_refusal
    assert frame is not None and frame.outcome == PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1 and frame.serial == 5, frame
    assert frame.alpha == width and frame.held == 0 and len(frame.moving) == frame.live == 2, frame
    assert state.preview.lines == 0 and state.preview.outcome(PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1) == 2, state.preview.outcomes
    # Без модели тот же шов на той же ширине — линия с каждой стороны: пропуск не теряет путей, которые надо рисовать.
    full = compute_width_preview(resolved_preview_inputs(controller, record), width, lift=float(_decal_settings().offset))
    assert full.lines >= 2 and full.points >= 4 and full.outcome(PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1) == 0
    # Меш показывает кадр модели, а точный путь его не трогал: датаблоки, указатели и свойство ширины те же.
    assert _digest() != before
    assert (decal.data.as_pointer(), decal.as_pointer()) == (mesh_pointer, object_pointer)
    assert _datablock_counts() == blocks and decal.data["cftuv_decal_width"] == start
    counters = scheduler.counters
    assert (counters.requested, counters.started, counters.applied) == (5, 0, 0), counters
    assert bpy.app.timers.is_registered(scheduler._callback)
    assert scheduler.status_text == "computing width=0.34... | superseded 4", scheduler.status_text
    assert any("PREVIEW_BINARY64_V1 preview, not final" in line for line in _status_lines())

    # 2. Шаги таймера: ОДНО значение, последнее; применено на месте.
    steps = _pump()
    counters = scheduler.counters
    assert (counters.started, counters.applied, counters.coalesced, counters.stale) == (1, 1, 4, 0), counters
    assert counters.failed == 0 and counters.invalid == 0, counters
    assert scheduler.status_text.startswith("ready width=0.34"), scheduler.status_text
    decal = bpy.data.objects[DECAL]
    assert (decal.data.as_pointer(), decal.as_pointer()) == (mesh_pointer, object_pointer)
    assert _datablock_counts() == blocks, (blocks, _datablock_counts())
    assert decal.data["cftuv_decal_width"] == float(settings.envelope_debug_alpha)
    assert controller.width_preview is None, "the exact result for the latest width clears the overlay"
    assert controller.width_mesh_preview is None, "the exact result replaces the model frame"
    live_digest = _digest()
    assert live_digest != before
    assert len(_decal_objects()) == 1

    # 3. Побитово тот же меш, что у кнопки: тёплая сессия и холодная.
    last = float(settings.envelope_debug_alpha)
    assert _direct_digest_at(last, cold=False) == live_digest
    assert _direct_digest_at(last, cold=True) == live_digest
    latency = scheduler.last_applied
    print(
        f"FIVE_CHANGES workers={workers}: change max {max(spent) * 1000:.3f} ms (preview "
        f"{state.preview.seconds * 1000:.3f} ms, {state.preview.lines} lines; model frame {frame.seconds * 1000:.3f} ms, "
        f"{frame.live} domains moving; no-model contour {full.lines} lines), steps {len(steps)} "
        f"max {max(steps) * 1000:.1f} ms, exact latency {latency.latency_seconds * 1000:.0f} ms "
        f"(compute {latency.compute_seconds * 1000:.0f}, apply {latency.apply_seconds * 1000:.0f})"
    )
    return source


def _run_the_width_tool_rebuilds_a_tightened_dome_ring_for_the_new_width():
    from cftuv.envelope_production_mesh import mesh_content_digest

    source = _build_dome_ring()
    controller = _controller()
    for name in ("width_live", "alpha_preview"):
        old = getattr(controller, name)
        if old is not None and bpy.app.timers.is_registered(old._callback):
            bpy.app.timers.unregister(old._callback)
        setattr(controller, name, None)
    settings = _settings()

    def press():
        bpy.context.view_layer.objects.active = source
        _enter_edge_selection(source, _rim_edges(source))
        assert bpy.ops.hotspotuv.build_envelope_decal_mesh() == {"FINISHED"}
        return _decal_settings().status, mesh_content_digest(bpy.data.objects[DOME + ".CFTUV_Decal"].data)

    settings.envelope_debug_alpha = 0.25
    status, narrow = press()
    assert status == "MATERIALIZED 1 / refused 0", status
    _assert_reaches(controller, [0.3])
    _drag((0.3,))
    _pump()
    scheduler = _scheduler()
    counters = scheduler.counters
    assert (counters.started, counters.applied, counters.stale, counters.failed, counters.invalid) == (1, 1, 0, 0, 0), counters
    assert scheduler.status_text.startswith("ready width=0.3"), scheduler.status_text
    _assert_reaches(controller, [0.3, 0.36])
    live = mesh_content_digest(bpy.data.objects[DOME + ".CFTUV_Decal"].data)
    assert live != narrow
    # Побитово то же, что у кнопки на холодной сессии при ширине 0.3.
    controller.clear()
    controller.width_live = None
    settings.envelope_debug_alpha = 0.3
    controller.supersede_preview("direct press")
    status, direct = press()
    assert status == "MATERIALIZED 1 / refused 0", status
    assert direct == live
    print("DOME RING width tool: tightened reach rebuilt for 0.3, same mesh as a cold button press")


def _status_lines():
    from cftuv.envelope_width_live import status_lines

    return status_lines(_controller())


def _modal(width_events, *, confirm):
    """Модальный инструмент без интерфейса: автомат и исполнение те же, что у оператора."""

    from cftuv.envelope_width_adjust import KIND_CANCEL, KIND_CONFIRM, KIND_MOVE, WidthEventV1, canonical_rna_width
    from cftuv.envelope_width_live import flush_event_frame
    from cftuv.envelope_width_session import ViewScaleV1, apply_step, begin_adjust, finish_adjust

    view = ViewScaleV1(pivot=(100.0, 100.0), metres_per_pixel=0.002)
    runtime = begin_adjust(bpy.context, (200.0, 100.0), view)
    assert not isinstance(runtime, str), runtime
    controller = _controller()
    assert controller.width_preview is not None  # превью есть ещё до первого движения (линии — где модель не двигает меш)
    widths = []
    for x in width_events:
        step = runtime.session.handle(WidthEventV1(KIND_MOVE, x, 100.0))
        apply_step(bpy.context, runtime, step)
        flush_event_frame(controller)  # в фоновом Blender таймеры не срабатывают
        widths.append(step.width)
        assert controller.width_preview.preview.width == canonical_rna_width(step.width)
    closing = runtime.session.handle(WidthEventV1(KIND_CONFIRM if confirm else KIND_CANCEL))
    apply_step(bpy.context, runtime, closing)
    return runtime, widths, finish_adjust(bpy.context, runtime, confirmed=confirm)


def _run_the_modal_tool_drags_the_preview_and_the_buttons_answer_follows_only_a_confirm():
    from cftuv.envelope_width_adjust import canonical_rna_width
    from cftuv.envelope_width_preview_model import PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1

    source = _fresh()
    _press(source)
    controller = _controller()
    settings = _settings()
    scheduler_before = controller.width_live
    before = _digest()
    start = float(settings.envelope_debug_alpha)

    # Отмена: ширина и меш прежние побитово, превью снято, ни одного заказа точного счёта.
    runtime, widths, result = _modal((220.0, 260.0, 300.0, 240.0), confirm=False)
    assert result == "CANCELLED" and len(set(widths)) == 4
    assert float(settings.envelope_debug_alpha) == start
    assert _digest() == before
    assert controller.width_preview is None
    assert scheduler_before is None or scheduler_before.counters.requested == 0
    assert runtime.session.width == start
    assert controller.width_live is None or not controller.width_live.busy

    # Подтверждение: во время перетаскивания счётчики те же (меш двигает только модель); потом ОДИН заказ и точный меш.
    runtime, widths, result = _modal((220.0, 260.0, 300.0, 340.0), confirm=True)
    final = runtime.session.width
    assert result == "FINISHED" and final == widths[-1] and final > start
    assert float(settings.envelope_debug_alpha) == canonical_rna_width(final)
    scheduler = _scheduler()
    assert scheduler.counters.requested == 1, scheduler.counters
    # Точный счёт ещё не применён: меш — кадр модели на итоговой ширине, запись ширины меша — кнопки.
    frame = controller.width_mesh_preview
    assert frame is not None and frame.outcome == PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1 and frame.alpha == float(settings.envelope_debug_alpha), frame
    assert _digest() != before and _width_property(DECAL) == start
    assert controller.width_preview is not None
    _pump()
    assert scheduler.counters.applied == 1 and scheduler.counters.failed == 0
    assert controller.width_preview is None and controller.width_mesh_preview is None
    live = _digest()
    assert live != before
    assert _direct_digest_at(float(settings.envelope_debug_alpha), cold=False) == live
    print(f"MODAL widths {[round(item, 4) for item in widths]} -> exact apply ok")

    # Загрузка файла: запись кнопки и превью старой сцены забыты, счёт остановлен.
    from cftuv.envelope_width_modal import _after_load

    settings.envelope_debug_alpha = 0.5
    assert controller.width_preview is not None and controller.width_live.busy
    _after_load()
    assert controller.width_preview is None and controller.width_build is None
    assert not controller.width_live.busy


def _width_property(decal):
    return bpy.data.objects[decal].data["cftuv_decal_width"]


def _pump_all(*, timeout=120.0):
    """Таймер планировщика точного счёта шагает, пока он не опустеет."""

    controller = _controller()
    end = time.perf_counter() + timeout
    while True:
        busy = [item for item in (controller.width_live,) if item is not None and item.busy]
        if not busy:
            return
        assert time.perf_counter() < end, "the schedulers did not settle"
        for scheduler in busy:
            scheduler._callback()
        time.sleep(0.01)


def _mesh_arrays(name):
    import numpy as np

    mesh = bpy.data.objects[name].data
    co = np.empty(len(mesh.vertices) * 3, dtype=np.float32)
    mesh.vertices.foreach_get("co", co)
    uv = np.empty(len(mesh.uv_layers["UVMap"].data) * 2, dtype=np.float32)
    mesh.uv_layers["UVMap"].data.foreach_get("uv", uv)
    return co, uv


def _model_counts(controller):
    from cftuv import envelope_width_playback

    if controller.width_model is not None:
        return controller.width_model.modelled_domains, controller.width_model.domain_count
    return envelope_width_playback.model_counts(controller)


def _run_coalesced_frames_and_canonical_widths():
    from unittest.mock import patch

    from cftuv import envelope_production_mesh as mesh, envelope_width_live as live
    from cftuv.envelope_width_adjust import KIND_CANCEL, KIND_CONFIRM, KIND_DIGIT, KIND_MOVE, KIND_POINT, WidthEventV1, canonical_rna_width
    from cftuv.envelope_width_preview_model import build_model, evaluate
    from cftuv.envelope_width_session import ViewScaleV1, apply_step, begin_adjust, finish_adjust

    view = ViewScaleV1((0.0, 0.0), 0.001)
    _press(_fresh())
    runtime = begin_adjust(bpy.context, (0.0, 0.0), view)
    controller = runtime.controller
    before = _digest()
    oracle = build_model(controller.width_displayed)
    timers = []
    with patch.object(live.FRAME_TIMERS, "register", side_effect=lambda callback, delay: timers.append(callback)), \
            patch.object(mesh, "write_preview_geometry", wraps=mesh.write_preview_geometry) as writer:
        for tick in range(3):
            for x in range(4 * tick + 1, 4 * tick + 5):
                apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, x)))
            assert len(timers) == 1 and writer.call_count == tick
            width = canonical_rna_width(runtime.session.width)
            direct = evaluate(oracle, width)
            assert timers.pop()() is None and writer.call_count == tick + 1
            assert controller.width_mesh_preview.alpha == controller.width_preview.preview.width == width
            co, uv = _mesh_arrays(DECAL)
            assert co.tobytes() == direct.positions.tobytes() and uv.tobytes() == direct.uvs.tobytes(), tick
        apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, 13)))
        apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_CANCEL)))
        assert len(timers) == 1 and writer.call_count == 3
        assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
        assert writer.call_count == 4 and _digest() == before  # только восстановление базы
        assert timers.pop()() is None and writer.call_count == 4 and _digest() == before
    print("COALESCED: 12 movements, 3 mesh writes, positions and UVs bitwise equal to direct frames, one restore")

    for mode, events, expected in (
        ("Ctrl", [WidthEventV1(KIND_MOVE, 7, ctrl=True)], 0.26),
        ("Shift", [WidthEventV1(KIND_MOVE, 7, shift=True)], 0.2507),
        (".121", [WidthEventV1(KIND_POINT), *(WidthEventV1(KIND_DIGIT, char=d) for d in "121")], 0.121),
    ):
        _press(_fresh())
        runtime = begin_adjust(bpy.context, (0.0, 0.0), view)
        controller = runtime.controller
        for event in events:
            apply_step(bpy.context, runtime, runtime.session.handle(event))
        live.flush_event_frame(controller)
        shown = controller.width_mesh_preview.alpha
        assert controller.width_preview.preview.width == shown == canonical_rna_width(expected), mode
        apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_CONFIRM)))
        assert finish_adjust(bpy.context, runtime, confirmed=True) == "FINISHED"
        assert float(_settings().envelope_debug_alpha) == shown == controller.width_mesh_preview.alpha, mode
        _pump()
        assert controller.width_displayed.alpha == _width_property(DECAL) == shown, mode
        print(f"CANONICAL {mode}: preview, RNA and exact mesh agree at {shown!r}")


def _run_the_preview_mesh_follows_the_hand_inside_the_model_and_the_exact_result_replaces_it():
    """ПРЕВЬЮ МЕША (`PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`): настоящий меш двигается между точными пересчётами, и точный меш потом тот же, что у кнопки.

    1. кнопка кладёт образец и владение мешем, модели нет; вход инструмента строит модель из сертификата образца (ни одного прогона), а меш и датаблоки те же;
    2. перетаскивание теми же функциями, что у оператора: меш двигается КАЖДЫЙ кадр (позиции и UV), датаблоки, указатели и свойство
       ширины меша те же, строка статуса называет превью; кадр в пределах интервала близок к точному (отклонение названо числом);
    3. отмена возвращает меш побитово; подтверждение даёт точный меш, равный холодной кнопке, и новую модель;
    4. отказ назван: после правки состава меша (чужой меш) модель снята именем и кадров нет.
    """

    import numpy as np

    from cftuv.envelope_width_adjust import KIND_CANCEL, KIND_CONFIRM, KIND_MOVE, WidthEventV1, canonical_rna_width
    from cftuv.envelope_width_live import flush_event_frame
    from cftuv.envelope_width_session import ViewScaleV1, apply_step, begin_adjust, finish_adjust

    source = _fresh()
    _press(source)
    controller = _controller()
    settings = _settings()
    start = float(settings.envelope_debug_alpha)
    assert controller.width_displayed is not None and controller.width_model is None
    assert controller.width_mesh_owner is not None and controller.width_mesh_owner.sample is controller.width_displayed
    assert controller.width_displayed.alpha == start and controller.width_displayed.arrays_digest

    mesh_pointer, object_pointer = bpy.data.objects[DECAL].data.as_pointer(), bpy.data.objects[DECAL].as_pointer()
    blocks = _datablock_counts()
    before = _digest()
    still = _mesh_arrays(DECAL)

    # 1. Вход инструмента: модель есть сразу (сертификат образца), ни одного прогона, меш не тронут.
    view = ViewScaleV1(pivot=(0.0, 0.0), metres_per_pixel=1.0)
    entered = time.perf_counter()
    runtime = begin_adjust(bpy.context, (0.0, 0.0), view)
    entry_seconds = time.perf_counter() - entered
    assert not isinstance(runtime, str), runtime
    counts = _model_counts(controller)
    assert counts is not None, controller.width_model_refusal
    assert counts[0] >= 1
    assert controller.width_live is None or (controller.width_live.counters.requested == 0 and not controller.width_live.busy), "the tool entry orders nothing"
    assert _digest() == before and _datablock_counts() == blocks
    assert _width_property(DECAL) == start
    assert any(line.startswith("Preview model (affine certificate") for line in _status_lines())
    print(
        f"PREVIEW MODEL {counts[0]}/{counts[1]} domains, tool entry {entry_seconds * 1000:.1f} ms"
    )

    # 2. Перетаскивание: каждый кадр двигает меш; всё остальное на месте.
    frames = []
    for offset in (0.002, 0.004, 0.006, 0.008, 0.004, 0.0):
        step = runtime.session.handle(WidthEventV1(KIND_MOVE, offset, 0.0))
        apply_step(bpy.context, runtime, step)
        flush_event_frame(controller)
        assert controller.width_preview_log.frames == len(frames) + 1
        state = controller.width_mesh_preview
        assert state is not None and state.outcome == "PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1", state
        assert state.alpha == canonical_rna_width(step.width)
        frames.append((state.alpha, _mesh_arrays(DECAL)))
    assert frames[0][0] == canonical_rna_width(start + 0.002) and frames[-1][0] == start
    moving = [width for width, (co, _uv) in frames[:-1] if not np.array_equal(co, still[0])]
    assert len(moving) == 5, "every frame of the drag moves the real mesh"
    assert np.array_equal(frames[-1][1][0], still[0]) and np.array_equal(frames[-1][1][1], still[1]), "the base width is the base mesh, bitwise"
    assert _datablock_counts() == blocks
    decal = bpy.data.objects[DECAL]
    assert (decal.data.as_pointer(), decal.as_pointer()) == (mesh_pointer, object_pointer)
    assert _width_property(DECAL) == start and float(settings.envelope_debug_alpha) == start
    assert (controller.width_live is None or controller.width_live.counters.requested == 0), "no exact order during the drag"
    step = runtime.session.handle(WidthEventV1(KIND_MOVE, 0.006, 0.0))
    apply_step(bpy.context, runtime, step)
    flush_event_frame(controller)
    assert any("PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1 preview (exact affine certificate" in line for line in _status_lines())
    preview_co, preview_uv = _mesh_arrays(DECAL)
    assert controller.width_mesh_preview.seconds < 0.03, controller.width_mesh_preview.seconds

    # 3. Отмена: побитово. Затем настоящее подтверждение: меш точный и равен холодной кнопке; превью против точного — числом.
    closing = runtime.session.handle(WidthEventV1(KIND_CANCEL))
    apply_step(bpy.context, runtime, closing)
    assert controller.width_preview_log.frames == 7  # шесть движений и ещё одно после возврата к базе
    assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
    assert controller.width_frame_pending is None and controller.width_preview_log.frames == 7  # базу восстанавливает отмена, без дополнительного кадра
    assert _digest() == before and controller.width_mesh_preview is None
    runtime = begin_adjust(bpy.context, (0.0, 0.0), view)
    for offset in (0.002, 0.004, 0.006):
        step = runtime.session.handle(WidthEventV1(KIND_MOVE, offset, 0.0))
        apply_step(bpy.context, runtime, step)
        flush_event_frame(controller)
    again = _mesh_arrays(DECAL)
    assert controller.width_preview_log.frames == 10
    assert np.array_equal(again[0], preview_co) and np.array_equal(again[1], preview_uv), "the same width gives the same frame"
    closing = runtime.session.handle(WidthEventV1(KIND_CONFIRM))
    apply_step(bpy.context, runtime, closing)
    assert finish_adjust(bpy.context, runtime, confirmed=True) == "FINISHED"
    assert controller.width_live.busy and controller.width_mesh_preview is not None  # точного ещё нет: меш показывает превью
    _pump_all()
    exact_co, exact_uv = _mesh_arrays(DECAL)
    final = float(settings.envelope_debug_alpha)
    assert final == canonical_rna_width(start + 0.006)
    deviation = float(np.max(np.abs(exact_co - preview_co))), float(np.max(np.abs(exact_uv - preview_uv)))
    print(f"PREVIEW vs EXACT at width {final:.4f}: max position {deviation[0]:.3e} m, max uv {deviation[1]:.3e}")
    assert deviation[0] < 1e-4 and deviation[1] < 1e-4, deviation
    assert controller.width_mesh_preview is None and controller.width_displayed.alpha == final
    assert _datablock_counts() == blocks
    assert controller.width_live.counters.failed == 0 and controller.width_live.counters.applied == 1
    earlier = dataclasses.asdict(controller.width_preview_log)  # прямое нажатие ниже сбрасывает сессию вместе с журналом
    live = _digest()
    assert live != before
    assert _direct_digest_at(final, cold=False) == live and _direct_digest_at(final, cold=True) == live

    # 4. Меш чужого состава: модель снята с названной причиной, кадров нет.
    _pump_all()
    runtime = begin_adjust(bpy.context, (0.0, 0.0), view)
    _pump_all()
    assert _model_counts(controller) is not None
    decal = bpy.data.objects[DECAL]
    decal["cftuv_source_revision"] = str(decal["cftuv_source_revision"]) + "-edited"
    step = runtime.session.handle(WidthEventV1(KIND_MOVE, 0.002, 0.0))
    apply_step(bpy.context, runtime, step)
    flush_event_frame(controller)
    assert controller.width_model is None and controller.width_mesh_preview is None
    assert any("PREVIEW_MODEL_DROPPED:PREVIEW_MESH_NOT_THE_BASE" in line for line in _status_lines()), _status_lines()
    log = controller.width_preview_log
    assert log.dropped == {"PREVIEW_MODEL_DROPPED:PREVIEW_MESH_NOT_THE_BASE": 1}, log.dropped
    # Моделей две, затравок нет: образец кнопки на входе инструмента и подтверждённый точный результат.
    assert earlier["frames"] == 11 and earlier["models"] >= 2 and earlier["checks"] >= 1, earlier  # 7 + 3 движения + калбэк подтверждения
    assert earlier["max_position_error"] < 1e-4 and earlier["domains_refuted"] == 0, earlier
    closing = runtime.session.handle(WidthEventV1(KIND_CANCEL))
    apply_step(bpy.context, runtime, closing)
    finish_adjust(bpy.context, runtime, confirmed=False)
    print(
        f"PREVIEW MESH: {earlier['frames']} frames, max {earlier['frame_seconds_max'] * 1000:.2f} ms; models {earlier['models']}; "
        f"self-check max {earlier['max_position_error']:.3e} m over {earlier['domains_checked']} domains; dropped {dict(log.dropped)}"
    )


def _lean_tool(*, view=None):
    """Свежая сцена, кнопка, вход инструмента (модель строится из сертификата образца): `(контроллер, автомат перетаскивания)`; настройка точных кадров включена."""

    from cftuv.envelope_width_session import ViewScaleV1, begin_adjust

    source = _fresh()
    _press(source)
    _decal_settings().drag_exact_ticks = True
    runtime = begin_adjust(bpy.context, (0.0, 0.0), view or ViewScaleV1(pivot=(0.0, 0.0), metres_per_pixel=1.0))
    assert not isinstance(runtime, str), runtime
    _pump_all()
    return _controller(), runtime


def _lean_tick(width, *, forced):
    """Точный кадр на `width` заказан инструментом и досчитан; `forced` объявляет раскладку сменившейся (меш пересобран на месте по образу)."""

    from cftuv import envelope_width_live as live_module

    from contextlib import nullcontext
    from unittest.mock import patch
    from cftuv import envelope_width_mesh_preview as mesh

    with patch.object(mesh, "same_layout_of", return_value=False) if forced else nullcontext():
        assert live_module.request_drag_tick(bpy.context, _controller(), width)
        _pump_all()


def _run_exact_ticks_while_dragging_replace_the_mesh_and_the_cancel_returns_it():
    """ТОЧНЫЕ LEAN-КАДРЫ ВО ВРЕМЯ ПЕРЕТАСКИВАНИЯ (WIDTH_REFRESH_LEAN_V1, настройка `drag_exact_ticks`), на настоящем меше и настоящем планировщике.

    1. образец кнопки несёт дайджест массивов, модель его вход инструмента построил без единого прогона;
    2. кадр, заказанный движением руки (`apply_step`), ложится в меш и заменяет образец на экране; ширина записи меша - ширина кадра; зафиксированной записи нет (кэши
       результатов не пополняются, датаблоки те же);
    3. меш lean-кадра РАВЕН мешу, который даёт зафиксированный ответ на той же ширине (`mesh_content_digest` и массивы float32) - и когда меш записан по месту, и когда раскладка
       принудительно объявлена сменившейся и меш пересобран на месте по образу (`rebuild_mesh_from_image`);
    4. отмена после кадров возвращает меш, образец и модель, какими они были к началу перетаскивания, побитово (в обоих случаях).
    """

    import os

    import numpy as np

    from cftuv.envelope_width_adjust import KIND_MOVE, WidthEventV1, canonical_rna_width
    from cftuv.envelope_width_live import flush_event_frame
    from cftuv.envelope_width_mesh_preview import finish_drag
    from cftuv.envelope_width_session import apply_step, finish_adjust

    # Эта секция держит класс WIDTH_REFRESH_LEAN_V1 (тик по умолчанию - инкрементальный, `CFTUV_INCREMENTAL=0` возвращает lean): инкрементальный - в следующей секции.
    os.environ["CFTUV_INCREMENTAL"] = "0"
    # 1-2. Кадр от паузы руки.
    controller, runtime = _lean_tool()
    settings = _settings()
    start = float(settings.envelope_debug_alpha)
    assert _model_counts(controller) is not None, "the tool entry built the model from the certificate of the button's sample"
    assert controller.width_displayed.arrays_digest, "the button's sample carries the arrays digest"
    origin = controller.width_displayed
    blocks, cached = _datablock_counts(), controller.production_result_count
    step = runtime.session.handle(WidthEventV1(KIND_MOVE, 0.004, 0.0))
    apply_step(bpy.context, runtime, step)
    flush_event_frame(controller)
    assert controller.width_live is not None and controller.width_live.counters.requested == 1, "the pause of the hand orders an exact tick"
    _pump_all()
    assert controller.width_live.counters.applied == 1 and controller.width_live.counters.failed == 0
    assert controller.width_displayed is not origin and controller.width_displayed.alpha == canonical_rna_width(step.width)
    assert controller.width_mesh_preview is not None and controller.width_mesh_preview.outcome == "WIDTH_REFRESH_LEAN_V1"
    assert _width_property(DECAL) == canonical_rna_width(step.width) and _datablock_counts() == blocks
    assert controller.production_result_count == cached, "a lean result is stored in no cache"
    assert any(line.startswith("Mesh WIDTH_REFRESH_LEAN_V1: exact geometry at width") for line in _status_lines()), _status_lines()
    assert _decal_settings().status.startswith("WIDTH_REFRESH_LEAN_V1: exact geometry at width"), _decal_settings().status
    assert "WIDTH_REFRESH_LEAN_V1" in _decal_settings().timing
    finish_adjust(bpy.context, runtime, confirmed=False)

    for forced in (False, True):
        how = "rebuilt in place from the image" if forced else "positions, UV and owners written in place"
        # 3. Тот же float32, что у ползунка: зафиксированный ответ и lean-кадр считают на ОДНОМ числе.
        controller, runtime = _lean_tool()
        settings = _settings()
        width = float(np.float32(float(settings.envelope_debug_alpha) + 0.005))
        _lean_tick(width, forced=forced)
        assert controller.width_displayed.alpha == width and _width_property(DECAL) == width
        assert (controller.width_preview_log.lean_rebuilds >= 1) is forced
        lean_digest, lean_arrays = _digest(), _mesh_arrays(DECAL)
        finish_drag(controller, restore=False)  # так подтверждение снимает lean-заказы до записи ширины
        settings.envelope_debug_alpha = width
        _pump_all()
        assert controller.width_live.counters.failed == 0
        committed = _mesh_arrays(DECAL)
        assert _digest() == lean_digest, ("the lean frame is not the committed mesh", forced)
        assert np.array_equal(committed[0], lean_arrays[0]) and np.array_equal(committed[1], lean_arrays[1]), forced
        print(f"LEAN FRAME == COMMITTED MESH at width {width:.6f} ({how})")

        # 4. Отмена после кадра того же вида.
        controller, runtime = _lean_tool()
        settings = _settings()
        entered = controller.width_displayed
        entered_model = controller.width_model
        before, still = _digest(), _mesh_arrays(DECAL)
        _lean_tick(float(np.float32(float(settings.envelope_debug_alpha) + 0.004)), forced=forced)
        assert controller.width_displayed is not entered and _digest() != before, "the tick replaced the mesh"
        assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
        assert controller.width_displayed is entered and controller.width_model is entered_model
        assert controller.width_mesh_preview is None and not controller.width_drag_active and controller.width_drag_origin is None
        assert _digest() == before, ("cancel does not return the mesh", forced)
        returned = _mesh_arrays(DECAL)
        assert np.array_equal(returned[0], still[0]) and np.array_equal(returned[1], still[1]), forced
        assert _width_property(DECAL) == entered.alpha and controller.width_mesh_owner.sample is entered
        print(f"CANCEL AFTER A LEAN FRAME returned the mesh bit for bit ({how})")
        # Меш после отмены принимает кадры модели как прежде: владение снято под образцом начала.
        from cftuv.envelope_width_mesh_preview import preview_mesh_now

        assert preview_mesh_now(controller, entered.alpha * 1.001) is not None
    log = dataclasses.asdict(controller.width_preview_log)
    print(f"LEAN FRAMES (last session): {log['lean_frames']} frames, {log['lean_rebuilds']} rebuilds in place, {log['lean_origin_restores']} origin restores; refusals {log['refusals']}")
    _decal_settings().drag_exact_ticks = False
    os.environ.pop("CFTUV_INCREMENTAL", None)


def _run_incremental_ticks_serve_by_the_certificate_and_the_confirm_is_the_commit():
    """ИНКРЕМЕНТАЛЬНЫЕ ТАКТЫ (WIDTH_REFRESH_INCREMENTAL_V1) на настоящем меше и настоящем планировщике.

    1. такт, заказанный инструментом после кнопки, - инкрементальный (запись сверки пишет кнопка), если сертификат обслуживает домены сцены, иначе полный lean-такт под названной причиной; кэши не пополняются, датаблоки те же;
    2. меш такта равен мешу зафиксированного ответа на той же ширине с точностью float32, а подтверждение - зафиксированный ответ (его считает полный путь, ничего из тактов в нём нет);
    3. сверка: после `INCREMENTAL_VERIFY_AFTER_TICKS` тактов следующий - полный lean-такт под именем `INCREMENTAL_VERIFY_PERIOD_TICKS`, и он стирает счёт;
    4. отмена после тактов возвращает меш и образец к началу перетаскивания побитово.
    """

    import numpy as np

    from cftuv import envelope_width_incremental as policy
    from cftuv.envelope_width_mesh_preview import finish_drag
    from cftuv.envelope_width_session import finish_adjust

    INCREMENTAL, LEAN = "WIDTH_REFRESH_INCREMENTAL_V1", "WIDTH_REFRESH_LEAN_V1"
    default_minimum = policy.INCREMENTAL_MIN_DOMAINS
    policy.INCREMENTAL_MIN_DOMAINS = 0  # сцена теста мала (правило малого выделения вернуло бы полные lean-такты): реальный путь инкрементального такта проверяется на ней
    # 1-2. Один такт: он равен зафиксированному ответу той же ширины.
    controller, runtime = _lean_tool()
    settings = _settings()
    start = float(settings.envelope_debug_alpha)
    assert controller.width_incremental == policy.IncrementalStateV1(0, start), "the button writes the verification record"
    blocks, cached = _datablock_counts(), controller.production_result_count
    width = float(np.float32(start * 1.004))
    _lean_tick(width, forced=False)
    first = controller.width_mesh_preview.outcome
    assert first in (INCREMENTAL, LEAN), first
    assert controller.width_displayed.alpha == width and _width_property(DECAL) == width and _datablock_counts() == blocks
    assert controller.production_result_count == cached, "a tick is stored in no cache"
    log = dataclasses.asdict(controller.width_preview_log)
    if first == INCREMENTAL:
        assert log["incremental_ticks"] == 1 and any("Incremental ticks" in line for line in _status_lines()), _status_lines()
    else:
        assert log["incremental_full"], "a full tick under a name"
    tick_arrays = _mesh_arrays(DECAL)
    finish_drag(controller, restore=False)
    settings.envelope_debug_alpha = width
    _pump_all()
    assert controller.width_live.counters.failed == 0
    committed = _mesh_arrays(DECAL)
    assert np.max(np.abs(committed[0] - tick_arrays[0])) <= 2e-6 and np.max(np.abs(committed[1] - tick_arrays[1])) <= 2e-6, ("the tick is not the committed mesh", first)
    print(f"INCREMENTAL TICK ({first}) == COMMITTED MESH at width {width:.6f} within float32; the confirm is the commit")
    # 3. Сверка по числу тактов.
    controller, runtime = _lean_tool()
    start = float(_settings().envelope_debug_alpha)
    entered, before, still = controller.width_displayed, _digest(), _mesh_arrays(DECAL)
    outcomes = []
    for index in range(policy.INCREMENTAL_VERIFY_AFTER_TICKS + 1):
        _lean_tick(float(np.float32(start * (1.0 + 0.001 * (index + 1)))), forced=False)
        outcomes.append(controller.width_mesh_preview.outcome)
    log = dataclasses.asdict(controller.width_preview_log)
    print(f"INCREMENTAL TICKS: outcomes {outcomes}; incremental {log['incremental_ticks']}, composite {log['incremental_composite']}, fallbacks {log['incremental_fallback']}, full {log['incremental_full']}")
    if INCREMENTAL in outcomes[:-1]:
        assert outcomes[:-1] == [INCREMENTAL] * policy.INCREMENTAL_VERIFY_AFTER_TICKS and outcomes[-1] == LEAN, outcomes
        assert log["incremental_full"] == {policy.REASON_PERIOD_TICKS: 1}, log["incremental_full"]
        assert controller.width_incremental.ticks == 0, "the verification clears the count"
    # 4. Отмена.
    assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
    assert controller.width_displayed is entered and _digest() == before and np.array_equal(_mesh_arrays(DECAL)[0], still[0])
    print("CANCEL AFTER INCREMENTAL TICKS returned the mesh bit for bit")
    policy.INCREMENTAL_MIN_DOMAINS = default_minimum
    _decal_settings().drag_exact_ticks = False


def _run_the_source_check_follows_the_bytes_of_the_mesh():
    """ОТПЕЧАТОК МЕША ИСТОЧНИКА (S5, `envelope_source_check`) на настоящем меше: первый шаг считает полным путём и тот же отпечаток, что записала кнопка; пока байты массивов меша
    те же, запись отвечает без обхода bmesh; правка вершины даёт другие байты, полный путь и `SOURCE_CHANGED`. В режиме Edit запись не заводится (данные Edit ещё не в массивах меша)."""

    import time

    from cftuv import envelope_width_live as live_module
    from cftuv.envelope_alpha_preview import PreviewRequestV1, PreviewUnavailable
    from cftuv.envelope_source_check import mesh_fingerprint

    controller, runtime = _lean_tool()
    source = bpy.data.objects[SOURCE]
    record = controller.width_build
    if bpy.context.mode != "OBJECT":
        assert mesh_fingerprint(source) is None, "the edit mode has no record: its data is not in the mesh arrays yet"
        bpy.ops.object.mode_set(mode="OBJECT")
    controller.width_source_check = None
    real = live_module._current_digest
    calls = []
    live_module._current_digest = lambda target: calls.append(1) or real(target)
    try:
        full = real(source)
        assert full == record.source_digest, "the full path gives the digest the button recorded"
        assert live_module._source_digest(controller, source) == full and calls == [1] and controller.width_source_check.digest == full
        assert live_module._source_digest(controller, source) == full and calls == [1], "unchanged bytes: the record answers, no bmesh walk"
        original = tuple(source.data.vertices[0].co)
        source.data.vertices[0].co.x += 0.01
        changed = live_module._source_digest(controller, source)
        assert calls == [1, 1] and changed != full and changed == real(source), "a moved vertex: other bytes, the full path"
        settings, mesh_settings = _settings(), _decal_settings()
        request = PreviewRequestV1(1, float(settings.envelope_debug_alpha), live_module.target_of(settings, mesh_settings, record), time.monotonic())
        try:
            live_module._begin(controller, request)
        except PreviewUnavailable as exc:
            assert str(exc) == live_module.SOURCE_CHANGED, str(exc)
        else:
            raise AssertionError("the step did not name the changed source")
        source.data.vertices[0].co = original
        assert live_module._source_digest(controller, source) == full
    finally:
        live_module._current_digest = real
    print("SOURCE CHECK: the record answers for the same bytes, a moved vertex and the SOURCE_CHANGED step are named on the real mesh")


def _layout_of(mesh):
    """Отпечаток раскладки меша теми же функциями, что и кадр (`_read_layout`): индексы вершин петель и начала граней."""

    import numpy as np

    from cftuv.envelope_width_mesh_preview import _read_layout

    return _read_layout(mesh, np.empty(len(mesh.loops), dtype=np.int32), np.empty(len(mesh.polygons), dtype=np.int32))


def _manual_layout_change(mesh):
    """Ручная правка раскладки в режиме Object: те же вершины, петли, грани и свойства, но порядок вершин одной грани обратный."""

    import bmesh

    bm = bmesh.new()
    try:
        bm.from_mesh(mesh)
        bm.faces.ensure_lookup_table()
        bmesh.ops.reverse_faces(bm, faces=[bm.faces[0]])
        bm.to_mesh(mesh)
    finally:
        bm.free()


def _tool_ready(*, undo=False):
    """Кнопка и вход инструмента: у сессии есть модель и владение мешем; depsgraph доложил о нашей записи и ничего не снял."""

    from cftuv.envelope_width_session import ViewScaleV1, begin_adjust

    source = _fresh()
    if undo:
        _enable_background_undo(source)
        assert bpy.ops.hotspotuv.build_envelope_decal_mesh(True) == {"FINISHED"}
    else:
        _press(source)
    bpy.ops.object.mode_set(mode="OBJECT")
    if undo:
        bpy.ops.ed.undo_push(message="Decal built")
    controller = _controller()
    runtime = begin_adjust(bpy.context, (0.0, 0.0), ViewScaleV1(pivot=(0.0, 0.0), metres_per_pixel=1.0))
    assert not isinstance(runtime, str), runtime
    _pump_all()
    assert _model_counts(controller) is not None and controller.width_mesh_owner is not None, controller.width_model_refusal
    bpy.context.view_layer.update()
    assert _model_counts(controller) is not None, "the depsgraph report of our own write must not drop the model"
    return controller, runtime


def _drag_frame(runtime, offset):
    from cftuv.envelope_width_adjust import KIND_MOVE, WidthEventV1
    from cftuv.envelope_width_live import flush_event_frame
    from cftuv.envelope_width_session import apply_step

    apply_step(bpy.context, runtime, runtime.session.handle(WidthEventV1(KIND_MOVE, offset, 0.0)))
    flush_event_frame(runtime.controller)


def _dropped_names(controller):
    return set(controller.width_preview_log.dropped)


def _the_exact_path_recovers_and_owns_the_mesh_again(controller, runtime, start):
    """После снятия модели точный путь работает как прежде: меш равен холодной кнопке, владение и модель заведены заново, кадры снова идут."""

    settings = _settings()
    _pump_all()
    generation = controller.width_layout_generation
    width = start + 0.01
    for item in bpy.context.view_layer.objects:
        item.select_set(item == bpy.data.objects[SOURCE])
    bpy.context.view_layer.objects.active = bpy.data.objects[SOURCE]
    settings.envelope_debug_alpha = width
    _pump_all()
    assert controller.width_live.counters.failed == 0
    live = _digest()
    assert controller.width_layout_generation == generation + 1 and controller.width_mesh_owner is not None
    assert controller.width_mesh_owner.sample is controller.width_displayed
    assert controller.width_model is not None, controller.width_model_refusal  # точный результат завёл модель заново (в потоке счёта)
    bpy.context.view_layer.update()
    assert controller.width_model is not None
    _drag_frame(runtime, 0.007)  # другая ширина, чем на прежних кадрах: автомат не двигает кадр на той же
    assert controller.width_mesh_preview is not None and controller.width_model is not None
    assert _direct_digest_at(float(settings.envelope_debug_alpha), cold=True) == live, "the exact result equals the cold button"


def _run_the_preview_mesh_belongs_only_to_the_mesh_the_exact_path_wrote():
    import bmesh
    import numpy as np

    from cftuv.envelope_width_adjust import KIND_CANCEL, WidthEventV1
    from cftuv.envelope_width_session import apply_step, finish_adjust

    drop = "PREVIEW_MODEL_DROPPED:"

    # a. Свои записи (кнопка, кадры, возврат базы) обработчик depsgraph не принимает за чужие.
    controller, runtime = _tool_ready()
    start = float(_settings().envelope_debug_alpha)
    for offset in (0.002, 0.004, 0.006):
        _drag_frame(runtime, offset)
        bpy.context.view_layer.update()
    assert _model_counts(controller) is not None and controller.width_preview_log.dropped == {} and controller.width_preview_log.frames == 3
    closing = runtime.session.handle(WidthEventV1(KIND_CANCEL))
    apply_step(bpy.context, runtime, closing)
    assert finish_adjust(bpy.context, runtime, confirmed=False) == "CANCELLED"
    bpy.context.view_layer.update()
    assert _model_counts(controller) is not None and controller.width_preview_log.dropped == {}
    assert controller.width_layout_generation >= 1 and controller.width_preview_log.layout_generation == controller.width_layout_generation

    # b. Другой датаблок с теми же счётчиками, раскладкой и пользовательскими свойствами (копия): тождество его не признаёт, записи нет.
    controller, runtime = _tool_ready()
    decal = bpy.data.objects[DECAL]
    original = decal.data
    twin = original.copy()
    assert twin["cftuv_decal_width"] == original["cftuv_decal_width"] and _layout_of(twin) == _layout_of(original)
    assert twin.as_pointer() != original.as_pointer() and twin.session_uid != original.session_uid
    decal.data = twin
    still = _mesh_arrays(DECAL)
    _drag_frame(runtime, 0.004)
    assert controller.width_model is None and controller.width_mesh_preview is None
    assert controller.width_preview_log.dropped == {drop + "PREVIEW_MESH_DATABLOCK_REPLACED": 1}, controller.width_preview_log.dropped
    moved = _mesh_arrays(DECAL)
    assert np.array_equal(moved[0], still[0]) and np.array_equal(moved[1], still[1]), "nothing was written into a mesh we do not own"
    _the_exact_path_recovers_and_owns_the_mesh_again(controller, runtime, start)

    # c. Раскладку изменили на месте при тех же счётчиках (порядок вершин грани), сигнала depsgraph нет: сеть (перепроверка отпечатка) видит.
    controller, runtime = _tool_ready()
    decal = bpy.data.objects[DECAL]
    owner = controller.width_mesh_owner
    counts = (len(decal.data.vertices), len(decal.data.loops), len(decal.data.polygons), len(decal.data.edges))
    _manual_layout_change(decal.data)
    assert (len(decal.data.vertices), len(decal.data.loops), len(decal.data.polygons), len(decal.data.edges)) == counts
    assert _layout_of(decal.data) != owner.layout, "the same counts, another loop-to-vertex order"
    still = _mesh_arrays(DECAL)
    owner.verified_at -= 10.0
    _drag_frame(runtime, 0.004)
    assert controller.width_model is None
    assert controller.width_preview_log.dropped == {drop + "PREVIEW_MESH_LAYOUT_CHANGED": 1}, controller.width_preview_log.dropped
    assert controller.width_preview_log.layout_checks == 1
    moved = _mesh_arrays(DECAL)
    assert np.array_equal(moved[0], still[0]) and np.array_equal(moved[1], still[1])
    _the_exact_path_recovers_and_owns_the_mesh_again(controller, runtime, start)

    # d. То же, но depsgraph докладывает об обновлении геометрии: настоящий обработчик снимает модель сразу, до любого кадра.
    controller, runtime = _tool_ready()
    _manual_layout_change(bpy.data.objects[DECAL].data)
    bpy.context.view_layer.update()
    assert controller.width_model is None and controller.width_mesh_owner is None
    assert controller.width_preview_log.dropped == {drop + "PREVIEW_DECAL_CHANGED_EXTERNALLY": 1}, controller.width_preview_log.dropped
    still = _mesh_arrays(DECAL)
    _drag_frame(runtime, 0.004)
    assert controller.width_mesh_preview is None and np.array_equal(_mesh_arrays(DECAL)[0], still[0])
    _the_exact_path_recovers_and_owns_the_mesh_again(controller, runtime, start)

    # e. Edit декали с ручной правкой раскладки и UV и выход из Edit: модель снята (сигналом либо режимом), меш не перезаписан превью.
    controller, runtime = _tool_ready()
    decal = bpy.data.objects[DECAL]
    for item in bpy.context.view_layer.objects:
        item.select_set(item == decal)
    bpy.context.view_layer.objects.active = decal
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.context.view_layer.update()
    _drag_frame(runtime, 0.002)
    assert controller.width_model is None and controller.width_mesh_preview is None
    first = _dropped_names(controller)
    assert first and first <= {drop + "PREVIEW_DECAL_CHANGED_EXTERNALLY", drop + "PREVIEW_DECAL_IN_EDIT_MODE"}, first
    bm = bmesh.from_edit_mesh(decal.data)
    bm.faces.ensure_lookup_table()
    bmesh.ops.reverse_faces(bm, faces=[bm.faces[0]])
    uv_layer = bm.loops.layers.uv.verify()
    bm.faces[0].loops[0][uv_layer].uv.x += 0.05
    bmesh.update_edit_mesh(decal.data)
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.context.view_layer.update()
    manual = _mesh_arrays(DECAL)
    _drag_frame(runtime, 0.004)
    assert controller.width_model is None and np.array_equal(_mesh_arrays(DECAL)[0], manual[0]) and np.array_equal(_mesh_arrays(DECAL)[1], manual[1])
    print(f"EDIT ROUND TRIP: the model was dropped by {sorted(first)}")
    _the_exact_path_recovers_and_owns_the_mesh_again(controller, runtime, start)

    # f. Undo/Redo: шаг истории снимает модель (строго), сцена целая, точный путь заводит всё заново.
    from cftuv.envelope_width_live import queue_event_frame
    from cftuv.envelope_width_modal import _reconcile_once

    controller, runtime = _tool_ready(undo=True)
    bpy.ops.ed.undo_push(message="Adjust Decal Width")
    _drag_frame(runtime, 0.004)
    assert controller.width_mesh_preview is not None
    assert queue_event_frame(controller, start + 0.005, runtime.offset)
    assert bpy.ops.ed.undo() == {"FINISHED"}
    assert controller.width_frame_pending is None  # до отложенной сверки истории
    _assert_scene_links_only_live_objects()
    bpy.context.view_layer.update()
    _walk_every_datablock()
    handler_ran = bpy.app.timers.is_registered(_reconcile_once)
    if handler_ran:
        bpy.app.timers.unregister(_reconcile_once)
    _reconcile_once()  # то, что делает таймер обработчика undo_post
    controller = _controller()
    assert controller.width_model is None and controller.width_mesh_owner is None and controller.width_mesh_preview is None
    names = _dropped_names(controller)
    assert names and names <= {drop + "PREVIEW_HISTORY_STEP", drop + "PREVIEW_DECAL_CHANGED_EXTERNALLY"}, names
    _drag_frame(runtime, 0.006)
    assert controller.width_mesh_preview is None, "no frame without a model"
    _pump_all()
    _redo_and_check()
    _reconcile_once()
    _pump_all()
    assert _controller().width_model is None
    print(f"UNDO/REDO: handler timer registered by undo_post: {handler_ran}; model dropped by {sorted(names)}")
    _the_exact_path_recovers_and_owns_the_mesh_again(_controller(), runtime, start)
    print("OWNERSHIP: own writes pass; replaced datablock, other loop order, foreign geometry update, Edit round trip and Undo/Redo drop the preview by name")


def _run_timer_writes_keep_the_scene_and_the_undo_history_consistent():
    from cftuv.envelope_width_adjust import canonical_rna_width
    from cftuv.envelope_width_live import reconcile_after_history

    source = _fresh()
    _enable_background_undo(source)
    assert bpy.ops.hotspotuv.build_envelope_decal_mesh(True) == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.ed.undo_push(message="Decal built")  # состояние Build: ширина 0.25, меш прежний
    controller = _controller()
    settings = _settings()
    blocks = _datablock_counts()
    initial = _digest()

    # Как модальный оператор: подтверждение, шаг отмены ДО точного результата, потом таймер применяет меш.
    settings.envelope_debug_alpha = 0.31
    bpy.ops.ed.undo_push(message="Adjust Decal Width")
    _pump()
    assert _scheduler().counters.applied == 1
    assert _datablock_counts() == blocks, "the timer must not create or free datablocks"
    applied = _digest()
    assert applied != initial

    # Ctrl+Z владельца: возврат к состоянию кнопки, сцена целая.
    assert bpy.ops.ed.undo() == {"FINISHED"}
    _assert_scene_links_only_live_objects()
    bpy.context.view_layer.update()
    _walk_every_datablock()
    settings = _settings()
    print(
        f"AFTER UNDO: slider {float(settings.envelope_debug_alpha)}, mesh width {_width_property(DECAL)}, "
        f"mesh is the button's {_digest() == initial}"
    )
    assert _digest() == initial and float(settings.envelope_debug_alpha) == 0.25
    reconcile_after_history()
    assert _controller().width_preview is None
    assert not _scheduler().busy  # ползунок и меш равны: пересчитывать нечего

    # Ctrl+Shift+Z: ползунок вернулся на 0.31, а меш — тот, что был при записи шага (до точного результата): кадр модели
    # на 0.31 либо прежний меш, и в обоих случаях свойство ширины меша — кнопки. Сверка идёт по этому свойству, а не по геометрии:
    # кадр модели может совпасть с точным мешем побитово, но точным он от этого не становится.
    _redo_and_check()
    settings = _settings()
    stale = float(_width_property(DECAL)) != float(settings.envelope_debug_alpha)
    print(
        f"AFTER REDO: slider {float(settings.envelope_debug_alpha)}, mesh width {_width_property(DECAL)}, "
        f"mesh width is stale {stale}, geometry is the applied one {_digest() == applied}"
    )
    assert float(settings.envelope_debug_alpha) == canonical_rna_width(0.31)
    reconcile_after_history()
    assert _controller().width_preview is None and _controller().width_model is None  # шаг истории снимает модель
    assert _scheduler().busy == stale  # расхождение заказывает точный пересчёт, равенство — нет
    _pump()
    _walk_every_datablock()
    assert _digest() == applied
    assert _width_property(DECAL) == float(settings.envelope_debug_alpha)
    assert _scheduler().counters.failed == 0
    # Дальше ползунок снова работает: ещё один заказ применяется.
    settings.envelope_debug_alpha = 0.36
    _pump()
    assert _width_property(DECAL) == float(settings.envelope_debug_alpha)
    _walk_every_datablock()
    print("UNDO timer-applied width writes: datablocks unchanged, undo/redo clean, history reconciled")


def _twin(source, name):
    """Второй меш: копия источника (те же швы) под другим именем, без декали."""

    twin = source.copy()
    twin.data = source.data.copy()
    twin.name = name
    bpy.context.scene.collection.objects.link(twin)
    return twin


def _activate(obj):
    """Активным становится `obj` в режиме Object (как щелчок в 3D View)."""

    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    for item in bpy.context.view_layer.objects:
        item.select_set(item == obj)
    bpy.context.view_layer.objects.active = obj


def _build_on(obj):
    seam = [edge.index for edge in obj.data.edges if edge.use_seam]
    assert seam
    _activate(obj)
    _enter_edge_selection(obj, seam)
    assert bpy.ops.hotspotuv.build_envelope_decal_mesh() == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")
    return bpy.data.objects[f"{obj.name}.CFTUV_Decal"]


def _drop_sync_timer():
    from cftuv.envelope_width_modal import _sync_once

    if bpy.app.timers.is_registered(_sync_once):
        bpy.app.timers.unregister(_sync_once)


def _view_context():
    """Контекст с областью 3D View: у фонового Blender её нет, а `poll` оператора спрашивает о ней первой."""

    from types import SimpleNamespace

    return SimpleNamespace(
        area=SimpleNamespace(type="VIEW_3D"),
        active_object=bpy.context.view_layer.objects.active,
        window_manager=bpy.context.window_manager,
        scene=bpy.context.scene,
    )


def _run_the_tool_belongs_to_the_active_objects_own_decal():
    from cftuv.envelope_width_adjust import canonical_rna_width
    from cftuv.envelope_width_live import follow_active_object, preview_now, sync_width_field, width_problem
    from cftuv.envelope_width_modal import HOTSPOTUV_OT_AdjustDecalWidth, _after_depsgraph, _sync_once
    from cftuv.envelope_width_session import ViewScaleV1, begin_adjust, poll_problem

    source = _fresh()
    _press(source)
    bpy.ops.object.mode_set(mode="OBJECT")
    controller, settings = _controller(), _settings()
    name_a, name_b = source.name, source.name + "B"
    view = ViewScaleV1(pivot=(100.0, 100.0), metres_per_pixel=0.002)
    poll = HOTSPOTUV_OT_AdjustDecalWidth.poll

    # A построен: инструмент доступен, ширина живая.
    assert width_problem(bpy.context) == "" and poll(_view_context())
    settings.envelope_debug_alpha = 0.33
    _pump()
    assert _width_property(DECAL) == canonical_rna_width(0.33)

    # Новая ширина на A ещё в пути, а активным становится B без декали: превью снято, заказ A не пропал.
    settings.envelope_debug_alpha = 0.36
    assert controller.width_preview is not None and _scheduler().busy
    twin = _twin(source, name_b)
    _activate(twin)
    _after_depsgraph()  # то, что делает обработчик depsgraph при смене активного
    assert controller.width_target == name_b and controller.width_preview is None
    assert bpy.app.timers.is_registered(_sync_once)
    _drop_sync_timer()
    assert _scheduler().busy, "the order accepted for A is not dropped silently"

    # B без своей декали: причина названа, кнопка (poll) закрыта, клавиша (invoke) называет ту же причину.
    reason = f"Build Decal Mesh first for {name_b}"
    assert poll_problem(bpy.context) == reason == width_problem(bpy.context)
    assert not poll(_view_context())
    refusal = begin_adjust(bpy.context, (200.0, 100.0), view)
    assert refusal == reason, refusal
    requested = _scheduler().counters.requested
    settings.envelope_debug_alpha = 0.5  # поле чужого объекта: ничего не заказывается, чужих линий нет
    assert _scheduler().counters.requested == requested and controller.width_preview is None
    _pump()  # заказ A (0.36) доехал до ЕГО декали, а 0.5 на B никуда не ушло
    assert _width_property(DECAL) == canonical_rna_width(0.36), _width_property(DECAL)
    digest_a = _digest()
    assert name_b + ".CFTUV_Decal" not in bpy.data.objects
    assert _scheduler().counters.applied == 2 and _scheduler().counters.requested == requested
    print(f"TARGET: B without a decal -> {reason!r}; the order for A applied, none for B")

    # Сборка на B открывает инструмент для B и закрывает для A (запись кнопки одна на окно).
    decal_b = _build_on(twin)
    assert width_problem(bpy.context) == "" and poll(_view_context())
    assert _width_property(decal_b.name) == 0.5
    _activate(source)
    _after_depsgraph()
    _drop_sync_timer()
    problem_a = width_problem(bpy.context)
    assert problem_a == (
        f"Build Decal Mesh first for {name_a}: the build session of this window belongs to {name_b}"
    ), problem_a
    assert not poll(_view_context()) and begin_adjust(bpy.context, (200.0, 100.0), view) == problem_a
    assert _width_property(DECAL) == canonical_rna_width(0.36)

    # Вернулись к B: поле подтягивается к ширине ЕГО меша (ползунок ушёл, пока был A), пересчёт не заказан.
    settings.envelope_debug_alpha = 0.9
    _activate(twin)
    _after_depsgraph()
    assert controller.width_target == name_b
    before = (controller.width_live.counters.requested, _width_property(decal_b.name))
    assert sync_width_field(bpy.context) is True
    assert float(settings.envelope_debug_alpha) == 0.5
    assert (controller.width_live.counters.requested, _width_property(decal_b.name)) == before
    _drop_sync_timer()

    # Активна сама декаль B: цель — её источник.
    _activate(decal_b)
    assert width_problem(bpy.context) == ""
    _activate(twin)

    # Декаль B удалена: инструмент снова недоступен, линии под ней сняты, ползунок ничего не заказывает.
    preview_now(controller, 0.4, 0.02)
    assert controller.width_preview is not None
    mesh_b = decal_b.data
    bpy.data.objects.remove(decal_b)
    bpy.data.meshes.remove(mesh_b)
    assert follow_active_object(bpy.context) is False  # активный тот же, но цели под линиями нет
    assert controller.width_preview is None
    assert width_problem(bpy.context) == reason and not poll(_view_context())
    requested = controller.width_live.counters.requested
    settings.envelope_debug_alpha = 0.7
    assert controller.width_live.counters.requested == requested and controller.width_preview is None
    print(f"TARGET: decal of B deleted -> {width_problem(bpy.context)!r}")

    # Перестроили B: снова доступен.
    _build_on(twin)
    assert width_problem(bpy.context) == "" and poll(_view_context())
    assert _digest() == digest_a, "the decal of A is not touched by anything done for B"
    print("TARGET: A -> B without decal -> build B -> A closed -> decal deleted -> rebuilt: availability follows the active object")


def _run_blender_events_become_the_events_of_the_automaton():
    """Перевод событий оператора: те же правила, что исполняет `modal`; события здесь — подставные."""

    from types import SimpleNamespace

    from cftuv import envelope_width_adjust as adjust
    from cftuv.envelope_width_modal import translate_event

    def event(kind, value="PRESS", *, x=300.0, y=250.0, ctrl=False, shift=False):
        return SimpleNamespace(type=kind, value=value, mouse_x=x, mouse_y=y, ctrl=ctrl, shift=shift)

    origin, last = (100.0, 50.0), (10.0, 20.0)
    moved = translate_event(event("MOUSEMOVE", "NOTHING", ctrl=True), origin, last)
    assert (moved.kind, moved.x, moved.y, moved.ctrl, moved.shift) == (adjust.KIND_MOVE, 200.0, 200.0, True, False)
    # Модификаторы пересчитывают ширину в ТОЙ ЖЕ точке: привязка и точность видны сразу.
    modifier = translate_event(event("LEFT_CTRL", ctrl=True), origin, last)
    assert (modifier.kind, modifier.x, modifier.y, modifier.ctrl) == (adjust.KIND_MOVE, 10.0, 20.0, True)
    for kind in ("LEFTMOUSE", "RET", "NUMPAD_ENTER"):
        assert translate_event(event(kind), origin, last).kind == adjust.KIND_CONFIRM, kind
    for kind in ("ESC", "RIGHTMOUSE"):
        assert translate_event(event(kind), origin, last).kind == adjust.KIND_CANCEL, kind
    assert translate_event(event("LEFTMOUSE", "RELEASE"), origin, last) is None
    digits = [translate_event(event(name), origin, last) for name in ("ZERO", "NINE", "NUMPAD_7")]
    assert [(item.kind, item.char) for item in digits] == [(adjust.KIND_DIGIT, "0"), (adjust.KIND_DIGIT, "9"), (adjust.KIND_DIGIT, "7")]
    assert translate_event(event("PERIOD"), origin, last).kind == adjust.KIND_POINT
    assert translate_event(event("BACK_SPACE"), origin, last).kind == adjust.KIND_BACKSPACE
    for kind in ("WHEELUPMOUSE", "WHEELDOWNMOUSE", "MIDDLEMOUSE"):
        assert translate_event(event(kind, "NOTHING"), origin, last) == "PASS", kind  # навигация вида
    assert translate_event(event("A"), origin, last) is None  # чужая клавиша проглочена


def _run_the_tool_is_registered_with_undo_and_the_overlay_and_history_handlers_stand():
    from cftuv.envelope_width_modal import (
        HOTSPOTUV_OT_AdjustDecalWidth,
        _after_depsgraph,
        _after_history,
        _after_load,
    )
    from cftuv.envelope_width_overlay import line_segments, overlay_registered

    assert hasattr(bpy.ops.hotspotuv, "adjust_decal_width")
    assert set(HOTSPOTUV_OT_AdjustDecalWidth.bl_options) == {"UNDO", "BLOCKING"}
    assert overlay_registered()
    for name, handler in (
        ("undo_post", _after_history),
        ("redo_post", _after_history),
        ("load_post", _after_load),
        ("depsgraph_update_post", _after_depsgraph),
    ):
        assert handler in getattr(bpy.app.handlers, name), name
        foreign = [
            item
            for item in getattr(bpy.app.handlers, name)
            if getattr(item, "__module__", "").startswith("cftuv")
            and not Path(item.__code__.co_filename).resolve().is_relative_to(REPO_ROOT)
        ]
        assert not foreign, f"{name}: a second copy of the addon handles the same events: {foreign}"
    assert line_segments([((0, 0, 0), (1, 0, 0), (1, 1, 0))]) == [(0, 0, 0), (1, 0, 0), (1, 0, 0), (1, 1, 0)]
    assert not bpy.ops.hotspotuv.adjust_decal_width.poll()  # фоновый Blender: нет области 3D View


def _main():
    import cftuv
    from cftuv import envelope_queue_pool

    try:
        cftuv.register()
    except Exception:  # уже зарегистрирован установленной копией
        pass
    assert hasattr(bpy.ops.hotspotuv, "build_envelope_decal_mesh")
    _run_the_tool_is_registered_with_undo_and_the_overlay_and_history_handlers_stand()
    _run_blender_events_become_the_events_of_the_automaton()
    _run_five_changes(workers=0)
    # Живой пул: точный пересчёт уходит воркерам из потока планировщика (порог малой партии на время снят).
    original = envelope_queue_pool.COVERAGE_POOL_MIN_BYTES
    envelope_queue_pool.COVERAGE_POOL_MIN_BYTES = 0
    try:
        _run_five_changes(workers=2)
    finally:
        envelope_queue_pool.COVERAGE_POOL_MIN_BYTES = original
    _run_the_modal_tool_drags_the_preview_and_the_buttons_answer_follows_only_a_confirm()
    _run_coalesced_frames_and_canonical_widths()
    _run_the_preview_mesh_follows_the_hand_inside_the_model_and_the_exact_result_replaces_it()
    _run_the_preview_mesh_belongs_only_to_the_mesh_the_exact_path_wrote()
    _run_exact_ticks_while_dragging_replace_the_mesh_and_the_cancel_returns_it()
    _run_incremental_ticks_serve_by_the_certificate_and_the_confirm_is_the_commit()
    _run_the_source_check_follows_the_bytes_of_the_mesh()
    _run_timer_writes_keep_the_scene_and_the_undo_history_consistent()
    _run_the_tool_belongs_to_the_active_objects_own_decal()
    _run_the_width_tool_rebuilds_a_tightened_dome_ring_for_the_new_width()
    from cftuv.envelope_domain_pool import shutdown_domain_pool

    shutdown_domain_pool()
    print("ENVELOPE_DECAL_WIDTH_LIVE_BLENDER_SMOKE_OK")


if __name__ == "__main__":
    _main()
