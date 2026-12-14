"""Живая ширина декали: точный пересчёт продуктового меша в фоне и мгновенное превью до него.

ЧТО ДЕЛАЕТ ШИРИНА. Ширина — это `envelope_debug_alpha` (тот же ползунок, что в отладочной панели; в
продуктовой секции он показан как «Decal width»). После «Build Decal Mesh» её изменение заказывает ДВЕ
вещи, обе на главном потоке дёшево:

1. ПРЕВЬЮ (`envelope_width_preview`, `PREVIEW_BINARY64_V1`): линии отступа на новой ширине считаются тут же,
   в калбэке (чистая функция, единицы миллисекунд), и рисуются поверх вьюпорта (`envelope_width_overlay`).
   Оно названо превью и не пишется в меш.
2. ТОЧНЫЙ РЕЗУЛЬТАТ: тот же планировщик, что у превью alpha (`envelope_alpha_preview.AlphaPreviewScheduler`:
   пауза, слияние, один полёт, устаревшее не применяется), считает продуктовый прогон в потоке и пишет меш.

ЧТО ГДЕ ИСПОЛНЯЕТСЯ (как у `envelope_alpha_preview_gp`). Калбэк (`schedule_width_live`) читает настройки,
считает превью и записывает заказ. `_begin` (главный поток) проверяет цель, берёт живой пул
(`peek_domain_pool`: воркеров посреди перетаскивания не стартуем) и отдаёт потоку замкнутую функцию
`compute`. `compute` (ПОТОК) — `run_production` на готовых кэшах сессии с заказом остановки `cancel`: ни `bpy`,
ни настроек, ни объектов. `_validity` и `_apply` (главный поток) проверяют цель и пишут меш.

ТОТ ЖЕ ОТВЕТ, ЧТО У КНОПКИ. Счёт — тот же `run_production` с теми же выделением, плотностью и допуском, что
сохранила кнопка (`LastProductionBuildV1`); запись — `rewrite_decal_mesh`, общий с `write_decal_object` код
(`_fill_mesh`, `build_mesh_arrays`). Равенство побитово держит смок (`mesh_content_digest` живого результата и
прямого нажатия на последней ширине, в тёплой и холодной сессии), а не слово.

ОТМЕНА (UNDO) — ВЫБРАНО И ЗАПИСАНО. Таймер шага отмены НЕ кладёт: применение переписывает геометрию СУЩЕСТВУЮЩЕГО
меша на месте (`rewrite_decal_mesh`: ни `meshes.new`/`remove`, ни `materials.new`), то есть не повторяет причину
падения из `envelope_production_operator.UNDO_REQUIRED_REASON` (создание и освобождение датаблоков без шага).
Шаг у изменения ширины есть: его кладёт модальный инструмент при подтверждении (один шаг на всё
перетаскивание) либо интерфейс при отпускании ползунка. Цена, названная прямо: этот шаг записан ДО точного
результата, поэтому Redo возвращает значение ширины при меше прежней ширины. Расхождение ловит
`reconcile_after_history` (после Undo/Redo сравнивает `cftuv_decal_width` меша с ползунком) и заказывает
точный пересчёт заново; превью при Undo/Redo снимается.

ЦЕЛЬ — СОБСТВЕННАЯ ДЕКАЛЬ АКТИВНОГО ОБЪЕКТА (`availability_problem`). Запись кнопки одна на окно (последний «Build
Decal Mesh»), а активный объект меняется. Инструмент, кнопка панели, поле «Decal width» и путь калбэка ползунка
доступны только тогда, когда у АКТИВНОГО объекта есть своя построенная декаль (`<источник>.CFTUV_Decal`, найденная
по метке и записанному источнику, как при пересборке) и запись кнопки этого окна — про него и свежая (сессия не
сброшена). Иначе — причина строкой «Build Decal Mesh first for <объект>» (подсказка отключённой кнопки через
`poll_message_set` и строка панели), ни заказа, ни линий превью. Смена активного объекта (обработчик depsgraph,
`follow_active_object`) снимает превью и подтягивает поле к ширине меша нового объекта (`sync_width_field`); заказы,
уже принятые планировщиком для прежнего объекта, не отбрасываются молча: они про ЕГО декаль и завершаются либо
получают названный исход (`BUILD_REPLACED`, `DECAL_GONE`). Удалённая декаль снова делает инструмент недоступным.

НИЧЕГО НЕ ПРОПАДАЕТ МОЛЧА: нет сборки, смена плотности/допуска, правка меша, исчезнувший объект — строки статуса
и счётчики планировщика (`status_lines`); ошибка потока — консоль и статус.

ПРЕВЬЮ МЕША (`envelope_width_mesh_preview`, `PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`). Между точными
пересчётами калбэк ползунка и модальный инструмент двигают НАСТОЯЩИЙ меш декали из модели (`preview_mesh_now`), а линии превью остаются
только там, где меш не движется (`width_event_preview`, `PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1`: придержанные, карантинные и не вошедшие
в меш патчи; без модели — линии всех путей, как были). Модель строится из АФФИННОГО СЕРТИФИКАТА одного точного прогона (ядро выпускает его вместе с результатом: наклон по ширине каждой вершины и петли UV):
точный результат (хвост `compute`: массивы меша, образец, модель, сверка с прежней моделью и журнал доверия) заводит её сам, а образец кнопки получает модель при первом кадре (`ensure_model`).
Затравочных прогонов нет: вход в инструмент ничего не ждёт. Меш принадлежит модели, только пока его владение (`capture_ownership`) цело: точная запись фиксирует
его тут же после себя (`_apply`), а любое внешнее изменение (история, правка геометрии декали мимо нас — `note_depsgraph`) снимает модель
с названной причиной, и точный путь продолжает работать без превью меша.

КЛАССЫ ТОЧНОГО ОБНОВЛЕНИЯ (WIDTH_REFRESH_LEAN_V1, `WidthLiveTargetV1.grade`). `COMMIT` - полный путь (проверки, дайджесты, отчёты, кэши, квитанция, консоль): так считают подтверждение
инструмента, ползунок и кнопка, и это зафиксированный ответ. `WIDTH_REFRESH_LEAN_V1` - то же обновление БЕЗ работы, нужной только фиксации (воркер не пакует батч, массивы меша без
дайджеста и отчётов, результат не ложится ни в какой кэш): геометрия, исходы доменов и счётчики те же побитово. Lean — у точных кадров во
время перетаскивания (`request_drag_tick`, настройка «Exact ticks while dragging», по умолчанию выключена): такой кадр заменяет меш и образец на экране (`lean_exact_now`), кормит модель,
а подтверждение пересчитывает и записывает зафиксированный ответ, отмена возвращает меш и образцы, какими они были перед первым кадром.

ИНКРЕМЕНТАЛЬНЫЙ ТАКТ (WIDTH_REFRESH_INCREMENTAL_V1, `envelope_width_incremental`). Такты перетаскивания (`request_drag_tick`) заказываются как инкрементальные: lean-такт, который считает заново только домены, чей аффинный сертификат ширину не
обслуживает (интервал ядра кончился, карантин, нет сертификата), а остальные не считает вовсе: образец такта складывается из образца на экране (`envelope_width_composite`: обслуженные двигает кадр модели, посчитанные ложатся поверх точными;
не сложился - название причины и путь из сдвинутых результатов всех доменов, `envelope_width_rebase`). Структура обслуженных доменов не заверена, поэтому политика сверки (путь ширины от сверки, число тактов, мало обслуженных) делает такт ПОЛНЫМ
lean-тактом, а подтверждение всегда COMMIT; сверку, которую рука прервала, `_begin` отмечает, и тики не запираются. `CFTUV_INCREMENTAL=0` возвращает прежние lean-такты.

ЖИВОЙ ТОЧНЫЙ МЕШ (LIVE_DRAG_STREAM_V1, `envelope_width_stream`, настройка «Live exact mesh while dragging», по умолчанию выключена). Такты того же класса заказываются ПОТОКОМ: без паузы, полёт не
отменяется, последнее значение побеждает, такт ближайшей ширины ложится и меш сдвигается к курсору кадром новой модели. Срок сверки не делает такт полным: сверка идёт фоном партиями доменов внутри
тактов (DRAG_VERIFY_BACKGROUND_V1), а когда рука стоит, простой планировщика заказывает такты сверки на ширине курсора; рука их не отменяет. Подтверждение - тот же COMMIT, отмена - тот же возврат.
Выключенная настройка не меняет ничего.

ПАУЗА СБОРЩИКА (GC_PAUSED_DURING_WIDTH_TICK_V1, `envelope_gc_pause`). Циклический сборщик родителя стоит на паузе ровно на работе тика, а не на простое между ними: счёт в потоке (`compute`:
тот же для точного заказа и подтверждения), применение на главном потоке (`_apply`) и подтверждение инструмента (`envelope_width_session.finish_adjust`). Сборщик общий
на процесс, поэтому пока поток внутри `compute`, он выключен и для главного потока (тот в это время опрашивает таймер; тик длится секунды), а когда `compute` вернулся, включён: и пауза
планировщика, и опрос, и рука на месте идут при включённом. Блоки потоков СЧИТАЮТСЯ (см. `envelope_gc_pause`), поэтому кнопка, вошедшая, пока счёт ещё летит, не получает сборщик обратно от счёта.
"""

from __future__ import annotations

import os
import threading

from dataclasses import dataclass, field, replace

from .envelope_alpha_preview import (
    AlphaPreviewScheduler,
    PreviewCancelled,
    PreviewRequestV1,
    PreviewUnavailable,
    ThreadedPreviewJob,
)
from .envelope_gc_pause import GC_IDLE_COLLECT_OUTCOME, collect_frozen_when_idle, gc_paused, gc_paused_function
from .envelope_engine_session import publish_results
from .envelope_width_adjust import DEFAULT_MIN_WIDTH, WIDTH_CLAMPED_AT_FLOOR, WIDTH_NOT_POSITIVE, width_refusal
from .envelope_width_incremental import REASON_MODEL_FOREIGN, REASON_PERIOD_DISTANCE, REASON_PERIOD_TICKS, StreamPolicyV1, full_plan, mark_attempt, verification_reason
from .envelope_width_stream import STEP_NO_SAMPLE, LiveDragLogV1, idle_answer, note_applied, note_step, pointer_after, preempt_stale, seed_verified, settle_hold
from .envelope_width_stream import COHERENT_DROPPED_AT_CONFIRM, SETTLE_APPLIED_AT_CONFIRM, SETTLE_PENDING, settle_defer
from .envelope_width_stream import status_line as live_drag_status_line
from .envelope_kernel_backend import DEFAULT_KERNEL_BACKEND, resolve_density_backend, settle_stage_orders
from .envelope_production_result import PRODUCTION_UV_POLICY, REFRESH_COMMIT, REFRESH_INCREMENTAL, REFRESH_LEAN
from .envelope_width_gpu_drag import REMOVED_STALE
from .envelope_width_mesh_preview import (
    DRAG_GRADES,
    capture_ownership,
    ensure_model,
    finish_live_run,
    gpu_drag_active,
    lay_exact_now,
    lean_exact_now,
    log_of,
    note_decal_updates,
    note_exact_display,
    same_layout_of,
    note_history,
    plan_tick,
    preview_mesh_now,
    sample_key,
)
from .envelope_width_mesh_preview import status_lines as mesh_preview_status_lines
from .envelope_width_preview import (
    PREVIEW_BINARY64_V1,
    PendingPreviewInputsV1,
    WidthPreviewV1,
    compute_width_preview,
    prepare_preview_inputs,
)

NO_BUILD = "no decal built yet: press Build Decal Mesh"
SOURCE_CHANGED = "source mesh changed since Build Decal Mesh: press Build Decal Mesh"
SOURCE_GONE = "source object is gone"
DECAL_GONE = "decal object is gone: press Build Decal Mesh"
BUILD_REPLACED = "Build Decal Mesh ran while computing"
POLICY_CHANGED = "{name} changed since Build Decal Mesh: press Build Decal Mesh"
NO_ACTIVE = "select a mesh object: the width tool adjusts the decal of the active object"
NEED_BUILD = "Build Decal Mesh first for {name}"
NO_PREVIEW = "the last Build Decal Mesh has no chain to draw"
#: Точное lean-обновление (WIDTH_REFRESH_LEAN_V1) досчиталось, когда перетаскивание уже кончилось: подтверждение заказало зафиксированный ответ, и lean-кадр ему не нужен.
LEAN_DRAG_ENDED = "WIDTH_REFRESH_LEAN_DRAG_ENDED"
#: LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: прогон и хвост такта - один за раз: такт, стартовавший мимо вытесненного, ждёт его конца здесь.
_TICK_LOCK = threading.Lock()


@dataclass(frozen=True, slots=True)
class LastProductionBuildV1:
    """Что последняя кнопка «Build Decal Mesh» знала и построила: основа точного пересчёта и превью."""

    source_name: str
    source_object_key: object
    source_data_key: object
    source_digest: str
    analysis_bundle: object
    selected: frozenset
    density: object
    stretch_percent: int
    invalidation_count: int
    #: `PreviewInputsV1` либо `PendingPreviewInputsV1` (WIDTH_PREVIEW_INPUTS_DEFERRED_V1: кнопка готовит грани и стороны, пути строит простой после неё либо первое чтение): читать через `resolved_preview_inputs`.
    preview_inputs: object
    #: Ширина (alpha), с которой кнопка записала меш.
    width: float
    #: «Dissolve UV tolerance» (проценты ширины), с которой кнопка записала меш.
    dissolve_percent: float = 0.390625
    #: Главный переключатель ядра кнопки: живая ширина считает тем же (смена настройки действует с ближайшей кнопки).
    kernel_backend: str = DEFAULT_KERNEL_BACKEND
    #: Порядки стадий кнопки (`None` — как `kernel_backend`, `__post_init__` приводит их к именам): живая ширина считает ТЕМИ ЖЕ порядками и берёт подготовки из кэша сессии
    #: под ключом стадии скелета (подготовки Python и Rust не смешиваются).
    skeleton_backend: str | None = None
    embedding_backend: str | None = None
    density_backend: str | None = field(default=None, kw_only=True)
    #: Закон UV фактического прогона кнопки: настройка сцены не переопределяет запомненную сборку.
    uv_policy_id: str = field(default=PRODUCTION_UV_POLICY, kw_only=True)
    #: Отпечаток МЕША источника при кнопке (с ним шаг сверяет меш сейчас). Пусто - тот же, что `source_digest`; у нажатия по граням бевела
    #: отпечаток анализа другой (BEVEL_FACES_INWARD_OUTWARD_V1: грани и разрез в нём), а меш - тот же.
    mesh_digest: str = field(default="", kw_only=True)
    decal_binding: tuple | None = field(default=None, kw_only=True)
    # Exact saved labels validated by reopen. Renames keep the original Build labels until rebuild.
    reopened: tuple | None = field(default=None, kw_only=True)

    def __post_init__(self) -> None:
        settle_stage_orders(self, "kernel_backend")
        object.__setattr__(self, "density_backend", resolve_density_backend(self.kernel_backend, self.density_backend))


@dataclass(frozen=True, slots=True)
class WidthLiveTargetV1:
    """Что нужно цели из настроек на момент заказа (значения, не ссылки на RNA)."""

    source_name: str
    workers: int
    density: object
    stretch_percent: int
    offset: float
    material_name: str
    dissolve_percent: float = 0.390625
    #: Класс обновления (WIDTH_REFRESH_LEAN_V1): `COMMIT` - полный путь, зафиксированный ответ (умолчание: подтверждение инструмента, ползунок, кнопка);
    #: `WIDTH_REFRESH_LEAN_V1` - без работы, нужной только фиксации.
    grade: str = REFRESH_COMMIT
    #: LIVE_DRAG_STREAM_V1 (`envelope_width_stream`): потоковый такт живого точного меша (срок сверки не делает его полным, сверка идёт фоном: DRAG_VERIFY_BACKGROUND_V1).
    stream: bool = False
    destination: tuple | None = field(default=None, kw_only=True, compare=False, repr=False)


@dataclass(frozen=True, slots=True)
class DecalProbeV1:
    """Что записала сборка на объекте декали: имя, источник (`cftuv_source_object`) и ревизия (`cftuv_source_revision`)."""

    object_name: str
    source_name: str
    revision: str


@dataclass(frozen=True, slots=True)
class WidthPreviewStateV1:
    """Текущее мгновенное превью: чей это источник, линии и порядковый номер (кэш батча отрисовки)."""

    source_name: str
    preview: WidthPreviewV1
    serial: int


@dataclass(frozen=True, slots=True)
class _JobContextV1:
    record: LastProductionBuildV1
    pooled: bool
    pause: _PauseV1 | None = None
    objects: tuple | None = None


@dataclass(frozen=True, slots=True)
class _PauseV1:
    """Полный ответ до отпускания. Только поток расчёта заполняет журнал и поколение его входов."""

    event: tuple
    target: WidthLiveTargetV1
    objects: tuple
    revision: str
    refused: frozenset
    basis: tuple
    journal: object


def _identities(source, decal, material_name):
    import bpy

    material = bpy.data.materials.get(material_name) if material_name else None
    return tuple(None if item is None else (item.as_pointer(), item.session_uid)
                 for item in (source, getattr(source, "data", None), decal, decal.data, material))


def _bind_target(record, target, source, decal):
    return replace(target, destination=(record, _identities(source, decal, target.material_name)))


def _destination_problem(record, target, source, decal):
    if target.destination is None:
        return None
    build, objects = target.destination
    if build is not record:
        return BUILD_REPLACED
    if objects != _identities(source, decal, target.material_name)[:len(objects)]:
        return "WIDTH_TARGET_REPLACED"
    return None


def _basis(controller):
    return controller.width_displayed, controller.width_model, controller.width_trust, controller.width_mesh_owner


def _pause_inputs(controller, record, event, target, source, decal):
    from .envelope_production_export import PublicationJournal
    from .envelope_request_export import _revision_value

    if source.as_pointer() != record.source_object_key or source.data.as_pointer() != record.source_data_key:
        raise PreviewUnavailable(SOURCE_CHANGED)
    revision = _revision_value(record.analysis_bundle.source_revision)
    return _PauseV1(event, target, _identities(source, decal, target.material_name), revision,
                    controller.byte_check_refused_patches(revision), _basis(controller),
                    None if hasattr(record.analysis_bundle, "contours") else PublicationJournal())


def _pause_problem(controller, job, target, source, decal):
    pause = job.context.pause
    if controller.width_drag_event is not pause.event or controller.width_build is not job.context.record:
        return BUILD_REPLACED
    objects = _identities(source, decal, target.material_name)
    if objects[:4] != pause.objects[:4]:
        return "WIDTH_TARGET_REPLACED"
    if _source_digest(controller, source) != (job.context.record.mesh_digest or job.context.record.source_digest):
        return SOURCE_CHANGED
    if target_problem(controller, target) or pause.target != target or objects[4] != pause.objects[4]:
        return "WIDTH_TARGET_CHANGED"
    if any(now is not old for now, old in zip(_basis(controller), pause.basis)):
        return "WIDTH_DISPLAY_CHANGED"
    if controller.byte_check_refused_patches(pause.revision) != pause.refused:
        return "WIDTH_BYTE_CHECK_CHANGED"
    if pause.journal is not None and pause.journal.generation is not None and controller.generation != pause.journal.generation:
        return "WIDTH_GENERATION_CHANGED"
    return None


def drop_width_preparation(controller, reason):
    scheduler = getattr(controller, "width_live", None)
    if scheduler is not None and hasattr(scheduler, "drop_preparation"):
        scheduler.drop_preparation(reason)


def prepare_width_commit(controller, width):
    previous = getattr(controller, "width_drag_event", None)
    if previous is None or not controller.width_drag_active or os.environ.get("CFTUV_PAUSE_COMMIT") == "0":
        return
    event = controller.width_drag_event = (previous[0], previous[1] + 1)
    record = controller.width_build

    def start():
        import bpy

        if not controller.width_drag_active or controller.width_drag_event is not event or controller.width_build is not record:
            raise PreviewUnavailable(BUILD_REPLACED)
        context = bpy.context
        problem = width_problem(context)
        if problem:
            raise PreviewUnavailable(problem)
        target = target_of(context.scene.hotspotuv_settings, context.scene.hotspotuv_decal_mesh, record)
        return _begin(controller, PreviewRequestV1(event[1], width, target, 0.0), event=event)

    scheduler_of(controller).prepare(width, start)


# --------------------------------------------------------------------------
# Запись кнопки и превью
# --------------------------------------------------------------------------


def remember_build(
    controller,
    source_name: str,
    bundle,
    run,
    *,
    source_object_key,
    source_data_key,
    selected,
    density,
    stretch_percent: int,
    width: float,
    dissolve_percent: float = 0.390625,
    kernel_backend: str = DEFAULT_KERNEL_BACKEND,
    skeleton_backend: str | None = None,
    embedding_backend: str | None = None,
    density_backend: str | None = None,
    mesh_digest: str = "",
    decal_binding=None,
    reopened=None,
) -> LastProductionBuildV1:
    """Кнопка отработала: запись для живой ширины. Старое превью снимается (оно про прежний прогон)."""

    drop_width_preparation(controller, BUILD_REPLACED)
    if getattr(run, "resident", None) is not None:
        from .envelope_resident import publish

        publish(controller, run.resident)
    else:
        from .envelope_engine_session import release_engine
        from .envelope_resident import Session

        if isinstance(getattr(controller, "width_engine", None), Session):
            release_engine(controller)
        publish_results(controller, run)
    controller.width_frame_pending = None
    record = LastProductionBuildV1(
        source_name=str(source_name),
        source_object_key=source_object_key,
        source_data_key=source_data_key,
        source_digest=bundle.source_revision.digest,
        analysis_bundle=bundle,
        selected=frozenset(int(item) for item in selected),
        density=density,
        stretch_percent=int(stretch_percent),
        invalidation_count=controller.invalidation_count,
        preview_inputs=bundle.contours if hasattr(bundle, "contours") else prepare_preview_inputs(bundle.patch_surface, run.selected_by_patch),
        width=float(width),
        dissolve_percent=float(dissolve_percent),
        kernel_backend=str(kernel_backend),
        skeleton_backend=None if skeleton_backend is None else str(skeleton_backend),
        embedding_backend=None if embedding_backend is None else str(embedding_backend),
        density_backend=run.density_backend if density_backend is None else density_backend,
        uv_policy_id=run.uv_policy_id,
        decal_binding=decal_binding,
        reopened=reopened,
        mesh_digest="" if str(mesh_digest) == bundle.source_revision.digest else str(mesh_digest),
    )
    controller.width_build = record
    controller.width_target = record.source_name
    set_preview(controller, None)
    return record


# WIDTH_PREVIEW_INPUTS_DEFERRED_V1. Кнопка готовит грани и стороны линий превью (`prepare_preview_inputs`), а пути и углы (`PendingPreviewInputsV1.complete`, 73 % цены) строит простой главного потока
# сразу после нажатия (`schedule_idle_preparation`) либо то, что прочтёт их раньше (событие ползунка, ось инструмента): тот же вызов, те же значения побитово. Кто построил, назван в журнале превью (`inputs_built`).
INPUTS_BUILT_IDLE = "idle"
INPUTS_BUILT_EVENT = "event"
INPUTS_BUILD_FAILED = "WIDTH_PREVIEW_INPUTS_BUILD_FAILED"
#: Исходы `run_idle_preparation`.
IDLE_BUILT = "WIDTH_PREVIEW_INPUTS_IDLE_BUILT"
IDLE_ALREADY_BUILT = "WIDTH_PREVIEW_INPUTS_IDLE_ALREADY_BUILT"
IDLE_SUPERSEDED = "WIDTH_PREVIEW_INPUTS_IDLE_SUPERSEDED"
IDLE_NOT_DEFERRED = "WIDTH_PREVIEW_INPUTS_IDLE_NOT_DEFERRED"
#: Через сколько секунд после нажатия простой считает пути: перерисовка окон после оператора успевает раньше, а рука, которая начала тянуть раньше, платит за сборку сама (событие строит синхронно).
IDLE_PREPARE_SECONDS = 0.1


def resolved_preview_inputs(controller, record, built_by: str = INPUTS_BUILT_EVENT):
    """`PreviewInputsV1` записи кнопки: готовые - как есть, отложенные - построены здесь (один раз), и первое построение записано в журнал на `built_by`.

    Построение, которое не вышло, называется (`INPUTS_BUILD_FAILED`) и значит то же, что прежде значил сбой записи на кнопке: запись снята («не запомнено»), ширина не живая до следующего нажатия; результат `None`.
    """

    inputs = record.preview_inputs
    if type(inputs) is not PendingPreviewInputsV1:
        return inputs
    try:
        value = inputs.complete(built_by)
    except Exception as exc:  # noqa: BLE001 - сбой построения называется и снимает запись, как прежде снимал сбой `remember_build`
        print(f"[CFTUV][WidthLive] {INPUTS_BUILD_FAILED}: the build was not remembered: {type(exc).__name__}: {exc}", flush=True)
        if controller is not None and controller.width_build is record:
            controller.width_frame_pending = None
            controller.width_build = None
        return None
    builder = inputs.take_builder()
    if builder and controller is not None:
        counts = log_of(controller).inputs_built
        counts[builder] = counts.get(builder, 0) + 1
    return value


def has_preview_runs(inputs) -> bool:
    """Есть ли что рисовать: путь есть ровно тогда, когда есть хоть одна сторона, и отложенные входы отвечают без построения путей."""

    return bool(inputs.has_runs) if type(inputs) is PendingPreviewInputsV1 else bool(inputs.runs)


def run_idle_preparation(controller, record=None) -> str:
    """Простой после нажатия: пути линий превью записи кнопки построены (главный поток). Названный исход; запись, которую успели заменить или снять, не трогается."""

    record = controller.width_build if record is None else record
    if record is None or controller.width_build is not record:
        return IDLE_SUPERSEDED
    inputs = record.preview_inputs
    if type(inputs) is not PendingPreviewInputsV1:
        return IDLE_NOT_DEFERRED
    if inputs.built:
        return IDLE_ALREADY_BUILT
    with gc_paused(freeze=True):  # как кнопка (GC_FROZEN_AFTER_BUTTON_V1): тысячи долгоживущих объектов путей не обходят сборки поколений, а первый кадр после простоя не платит за их обход
        resolved_preview_inputs(controller, record, INPUTS_BUILT_IDLE)
    return IDLE_BUILT


def schedule_idle_preparation(controller, record) -> None:
    """Таймер главного потока (`bpy.app.timers`): простой сборки путей после кнопки. Сбой простого называется и снимает запись так же, как сбой события."""

    import bpy

    def prepare():
        try:
            run_idle_preparation(controller, record)
        except Exception as exc:  # noqa: BLE001 - таймер не роняет цикл Blender: исход назван
            print(f"[CFTUV][WidthLive] {INPUTS_BUILD_FAILED}: the idle preparation failed: {type(exc).__name__}: {exc}", flush=True)
        return None

    bpy.app.timers.register(prepare, first_interval=IDLE_PREPARE_SECONDS)


#: GC_FROZEN_DURING_DRAG_COLLECTED_AT_IDLE_V1: шаг таймера простоя и тишина после последнего выхода из паузы, после которой замороженное кнопкой и тиками возвращается сборщику.
GC_IDLE_POLL_SECONDS = 0.5
GC_IDLE_QUIET_SECONDS = 1.0


def gc_idle_busy(controller) -> bool:
    """Не простой: идёт перетаскивание ширины, либо заказ ширины или alpha ещё не применён и не назван (фиксация после отпускания - тоже заказ)."""

    if controller is None:
        return False
    return bool(controller.width_drag_active) or any(scheduler is not None and scheduler.busy for scheduler in (controller.width_live, controller.alpha_preview))


def collect_frozen_at_idle():
    """Таймер главного потока (`bpy.app.timers`, живёт с аддоном): в простое замороженное кнопкой и тиками возвращается сборщику, полная сборка идёт здесь (GC_FROZEN_DURING_DRAG_COLLECTED_AT_IDLE_V1)."""

    try:
        import bpy

        collect_frozen_when_idle(GC_IDLE_QUIET_SECONDS, busy=gc_idle_busy(_controller_of(bpy.context)))
    except Exception as exc:  # noqa: BLE001 - таймер не роняет цикл Blender: исход назван
        print(f"[CFTUV][WidthLive] {GC_IDLE_COLLECT_OUTCOME}: the idle collection failed: {type(exc).__name__}: {exc}", flush=True)
    return GC_IDLE_POLL_SECONDS


def tag_view3d_redraw() -> None:
    """Строки статуса и оверлей — не свойства RNA: перерисовка вьюпортов по явному заказу."""

    try:
        import bpy

        manager = bpy.context.window_manager
        for window in manager.windows:
            for area in window.screen.areas:
                if area.type == "VIEW_3D":
                    area.tag_redraw()
    except (AttributeError, ImportError, RuntimeError):
        return  # без главного цикла (фоновый Blender, тесты) перерисовывать нечего


def set_preview(controller, preview: WidthPreviewV1 | None, source_name: str = "") -> None:
    """Превью в состояние контроллера и заказ перерисовки; `None` снимает оверлей."""

    if preview is None:
        controller.width_preview = None
    else:
        previous = controller.width_preview
        serial = 1 if previous is None else previous.serial + 1
        controller.width_preview = WidthPreviewStateV1(source_name, preview, serial)
    tag_view3d_redraw()


def preview_now(controller, width: float, offset: float, skip_patches: frozenset = frozenset()) -> WidthPreviewV1 | None:
    """Мгновенное превью на `width` по записи кнопки; кладёт его в состояние. `None` — превью нет.

    `skip_patches` — патчи, которые уже двигает настоящий меш: их линии не считаются (`PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1`).
    """

    record = controller.width_build
    if record is None or record.preview_inputs is None:
        return None
    inputs = resolved_preview_inputs(controller, record)
    if inputs is None:
        return None
    if hasattr(inputs, "lines_v1"):
        from .envelope_width_contour import from_native

        preview = from_native(inputs.lines_v1(width, offset, tuple(skip_patches)))
    else:
        preview = compute_width_preview(inputs, width, lift=offset, skip_patches=skip_patches)
    set_preview(controller, preview, record.source_name)
    return preview


def width_event_preview(controller, width: float, offset: float, owners=None):
    """Превью одного события (калбэк ползунка и перетаскивание): кадр настоящего меша, а линии — только там, где меш не движется.

    PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1. Пока модель двигает меш (`preview_mesh_now`), линии каждого события считались зря: на `building`
    4.9 мс, на `cover.008` 34 мс (до 480) против 0.6 и 3.1 мс кадра меша, а видны они поверх самого меша. Теперь линии считаются только для путей патчей,
    которых кадр НЕ двигает целиком: придержанных (интервал ядра кончился либо за досягаемостью), в карантине журнала доверия и тех, что не вошли
    в меш. Нет модели либо кадр отказан (имя в статусе) — линии всех путей, как прежде. Число пропущенных путей названо в статусе линий
    (`WidthPreviewV1.outcomes`). Возвращает состояние кадра меша либо `None` (кадра нет).

    LIVE_DRAG_MESH_ONLY_V1: при живом точном меше (`live_drag_mesh_only`) линий нет вовсе - меш виден всё время, придержанные домены стоят на последней точной геометрии, пока такт их
    не заменит. Единственный откат на линии - кадр меша не записан (модели нет, меш не наш, запись отказана): тогда меш не двигается, и линии - единственный ответ руке; откат назван
    в журнале перетаскивания (`LIVE_DRAG_LINES_FALLBACK_NO_MESH_FRAME`).
    """

    pending = getattr(controller, "width_frame_pending", None)
    if pending is not None and pending[0] == width:
        controller.width_frame_pending = None  # LIVE_DRAG_WRITE_COALESCED_V1: кадр ждавшей ширины пишется сейчас - второй записи таймером не будет
    from .envelope_width_playback import current

    drag = current(controller)
    if drag is not None and drag.seed.offset == offset:
        state = preview_mesh_now(controller, width, owners, playback=drag)
        if state is not None and not live_drag_mesh_only(controller):
            return state
    else:
        state = preview_mesh_now(controller, width, owners)
    if live_drag_mesh_only(controller):
        log = controller.width_live_drag
        if state is not None:
            if getattr(controller, "width_confirm_live", False):
                log.count(log.outcomes, NO_LINES_AFTER_CONFIRM)  # LIVE_DRAG_NO_LINES_AFTER_CONFIRM_V1: меш остаётся, линий нет, пока COMMIT не перепишет его
            if controller.width_preview is not None:
                set_preview(controller, None)
            return state
        log.count(log.refused, LINES_FALLBACK_NO_MESH_FRAME)
    preview_now(controller, width, offset, frozenset() if state is None else state.moving)
    return state


#: LIVE_DRAG_MESH_ONLY_V1: кадр меша не записан при живом точном меше - линии превью показаны как откат (назван в журнале).
LINES_FALLBACK_NO_MESH_FRAME = "LIVE_DRAG_LINES_FALLBACK_NO_MESH_FRAME"
#: LIVE_DRAG_NO_LINES_AFTER_CONFIRM_V1: подтверждение живого перетаскивания - калбэк ширины пишет кадр меша и НЕ считает линий (иначе линии придержанных патчей вспыхивали на отпускании
#: и стояли до применения COMMIT - секунды на `cover.008`, а при отказе COMMIT - дольше).
NO_LINES_AFTER_CONFIRM = "LIVE_DRAG_NO_LINES_AFTER_CONFIRM"


def live_drag_mesh_only(controller) -> bool:
    """LIVE_DRAG_MESH_ONLY_V1: идёт перетаскивание с живым точным мешем - линии превью (оверлей) не показываются, виден только настоящий меш.

    То же на подтверждении такого перетаскивания (`width_confirm_live`, LIVE_DRAG_NO_LINES_AFTER_CONFIRM_V1): запись ширины и её калбэк идут уже после конца перетаскивания.
    """

    if getattr(controller, "width_live_drag", None) is None:
        return False
    return bool(getattr(controller, "width_drag_active", False)) or bool(getattr(controller, "width_confirm_live", False))


# --------------------------------------------------------------------------
# Кадр меша события руки (LIVE_DRAG_WRITE_COALESCED_V1)
# --------------------------------------------------------------------------


class _FrameTimers:
    """Keep the same Blender timer until the first idle turn. Tickets still belong to individual controllers."""

    def __init__(self):
        self.pending = []
        self.pulse = None

    def register(self, function, first_interval):
        import bpy

        timers = bpy.app.timers
        if self.pulse is None or not timers.is_registered(self.pulse):
            self.pending.clear()  # Blender drops nonpersistent timers on file load.

            def pulse():
                if pulse is self.pulse:
                    return self._pulse()
                return None

            timers.register(pulse, first_interval=first_interval)
            self.pulse = pulse
        self.pending.append(function)
        registered = self.pulse
        return lambda: registered is self.pulse and timers.is_registered(registered)

    def _pulse(self):
        if not self.pending:
            return None
        pending, self.pending = self.pending, []
        for function in pending:
            try:
                function()
            except Exception as exc:  # noqa: BLE001 - one controller must not starve other windows
                print(f"[CFTUV][WidthLive] WIDTH_FRAME_WRITE_FAILED: {type(exc).__name__}: {exc}", flush=True)
        return 0.0


FRAME_TIMERS = _FrameTimers()


def queue_event_frame(controller, width: float, offset: float) -> bool:
    """LIVE_DRAG_WRITE_COALESCED_V1: при перетаскивании кадр меша и его контуры пишет таймер (`flush_event_frame`) на следующем такте главного
    цикла, ОДИН раз на сколько угодно событий между тактами и по самой поздней ширине. В GUI каждая запись меша (`mesh.update()`) - копия COW, нормали и пересборка батча GPU за O(вершин)
    на главном потоке; мышь с частым опросом присылает несколько событий на такт. `True` - кадр отложен (иначе событие пишет само, как прежде)."""

    if not getattr(controller, "width_drag_active", False) or getattr(controller, "width_confirm_live", False):
        return False
    log = getattr(controller, "width_live_drag", None)
    if log is not None:
        log.frame_events += 1
    pending = getattr(controller, "width_frame_pending", None)
    frame = (float(width), float(offset))
    scheduled = getattr(controller, "width_frame_scheduled", None)
    if pending is not None and (scheduled is None or scheduled()):
        controller.width_frame_pending = frame
        if log is not None:
            log.frames_coalesced += 1  # кадр прежней ширины не писался: его заменила эта
        return True
    # После отмены или синхронной записи старый таймер может дожить до следующей очереди той же ширины.
    ticket = controller.width_frame_ticket = object()
    controller.width_frame_pending = None
    controller.width_frame_scheduled = FRAME_TIMERS.register(lambda: flush_event_frame(controller, ticket), 0.0)
    controller.width_frame_pending = frame
    return True


def flush_event_frame(controller, ticket=None):
    """Таймер LIVE_DRAG_WRITE_COALESCED_V1: кадр самой поздней ширины событий - в меш (одна запись). Перетаскивание кончилось - ничего. `None` (таймер не повторяется)."""

    if ticket is not None and ticket is not controller.width_frame_ticket:
        return None
    pending = getattr(controller, "width_frame_pending", None)
    controller.width_frame_pending = None
    if pending is None or not getattr(controller, "width_drag_active", False):
        return None
    log = getattr(controller, "width_live_drag", None)
    if log is not None:
        log.frame_writes += 1
    width_event_preview(controller, *pending)
    return None


def settle_at_confirm(controller) -> bool:
    """LIVE_DRAG_SETTLE_AT_CONFIRM_V1: подтверждение, а точный такт уже посчитан и ждёт остановки руки - он ложится СЕЙЧАС (пока перетаскивание ещё идёт: тем же применением,
    сдвинутый кадром модели к ширине отпускания), а не выбрасывается: иначе до COMMIT экран держал бы кадр модели старой структуры. Отмена так не делает (возврат). `True` - лёг."""

    scheduler, log = getattr(controller, "width_live", None), getattr(controller, "width_live_drag", None)
    if scheduler is None or log is None or getattr(scheduler, "settling", None) is None:
        return False
    if log.coherent and scheduler.settling.alpha != log.cursor:
        log.count(log.outcomes, COHERENT_DROPPED_AT_CONFIRM)  # LIVE_DRAG_COHERENT_V1: такт другой ширины не ложится перед COMMIT (второй кадр отпускания); его снимает конец перетаскивания
        return False
    applied = scheduler.release_settled_now()
    if applied:
        log.count(log.outcomes, SETTLE_APPLIED_AT_CONFIRM)
    return applied


# --------------------------------------------------------------------------
# Проверки цели
# --------------------------------------------------------------------------


def _normalized_density(value):
    from .envelope_request_policy import normalize_envelope_fan_density

    return normalize_envelope_fan_density(value)


def target_problem(controller, target: WidthLiveTargetV1) -> str:
    """Почему точного пересчёта не будет (пусто — будет): запись кнопки и настройки, что с ней расходятся."""

    record = controller.width_build
    if record is None:
        return NO_BUILD
    if controller.invalidation_count != record.invalidation_count:
        return SOURCE_CHANGED
    if _normalized_density(target.density) != _normalized_density(record.density):
        return POLICY_CHANGED.format(name="Fan Density")
    if int(target.stretch_percent) != record.stretch_percent:
        return POLICY_CHANGED.format(name="Max stretch")
    if float(target.dissolve_percent) != record.dissolve_percent:
        return POLICY_CHANGED.format(name="Dissolve UV tolerance")
    return ""


# --------------------------------------------------------------------------
# Цель: собственная декаль активного объекта
# --------------------------------------------------------------------------

#: Поле «Decal width» подтягивается к ширине меша (`sync_width_field`): калбэк ползунка в этот момент не заказывает
#: пересчёт ширины, которая в меше уже есть.
_field_sync = False


def availability_problem(controller, active_name, decal) -> str:
    """Почему ширина недоступна АКТИВНОМУ объекту (пусто — доступна). Чистая: всё приходит параметрами.

    `active_name` — имя исходного меша (`None`: активного меша нет), `decal` — `DecalProbeV1` его собственной декали
    либо `None`. Достаточно, чтобы пересчёт был возможен и про этот объект: у объекта есть декаль, записанная для
    него, а запись кнопки этого окна — про него, не сброшена и той же ревизии.
    """

    if not active_name:
        return NO_ACTIVE
    need = NEED_BUILD.format(name=active_name)
    if decal is None:
        return need
    if decal.source_name != active_name:
        return f"{need}: its decal was built for {decal.source_name or 'another object'}"
    record = None if controller is None else controller.width_build
    if record is None:
        return f"{need}: this window holds no build session"
    if record.source_name != active_name:
        return f"{need}: the build session of this window belongs to {record.source_name}"
    if controller.invalidation_count != record.invalidation_count:
        return f"{need}: the source changed since the last build"
    if decal.revision and record.source_digest not in decal.revision:
        return f"{need}: its decal is from another revision of the source"
    if record.preview_inputs is None or not has_preview_runs(record.preview_inputs):
        return NO_PREVIEW
    return ""


def _active_source(context):
    """Исходный меш активного объекта: сам меш либо, если активна декаль CFTUV, её источник; иначе `None`."""

    import bpy

    from .envelope_production_mesh import DECAL_REVISION_PROPERTY, DECAL_SOURCE_PROPERTY

    active = getattr(context, "active_object", None)
    if active is None or active.type != "MESH":
        return None
    if DECAL_REVISION_PROPERTY not in active.keys():
        return active
    source = active.parent
    if source is None:
        source = bpy.data.objects.get(str(active.get(DECAL_SOURCE_PROPERTY, "")))
    return source if source is not None and source.type == "MESH" else None


def active_target(context):
    """`(имя источника, DecalProbeV1 | None)` активного объекта; `(None, None)` — активного меша нет."""

    from .envelope_production_mesh import (
        DECAL_REVISION_PROPERTY,
        DECAL_SOURCE_PROPERTY,
        ProductionWriteError,
        decal_for_build,
    )

    source = _active_source(context)
    if source is None:
        return None, None
    record = getattr(_controller_of(context), "width_build", None)
    try:
        decal = decal_for_build(source, record if record and record.source_name == source.name else None)
    except ProductionWriteError:
        return source.name, None  # чужой объект занял имя декали: отказ назовёт сама кнопка сборки
    if decal is None or getattr(context, "active_object", source) not in (source, decal):
        return source.name, None
    keys = decal.keys()
    label = str(decal[DECAL_SOURCE_PROPERTY]) if DECAL_SOURCE_PROPERTY in keys else ""
    revision = str(decal[DECAL_REVISION_PROPERTY]) if DECAL_REVISION_PROPERTY in keys else ""
    if getattr(record, "reopened", None) == (label, revision) and record.source_name == source.name:
        label = source.name
    return source.name, DecalProbeV1(decal.name, label, revision)


def _strip_policy_problem(record, mesh_settings):
    face = getattr(getattr(record, "analysis_bundle", None), "face", None)
    if face is None:
        return ""
    plan = face.build.plan
    if plan.side != getattr(mesh_settings, "face_side", plan.side):
        return POLICY_CHANGED.format(name="Face mode")
    if plan.strip_sides_only != getattr(mesh_settings, "strip_sides_only", False):
        return POLICY_CHANGED.format(name="Strip Sides Only")
    return ""


def width_problem(context) -> str:
    """Почему ширина недоступна активному объекту контекста (пусто — доступна): единый вопрос кнопки, поля, клавиши."""

    name, decal = active_target(context)
    controller = _controller_of(context)
    problem = availability_problem(controller, name, decal)
    if problem:
        return problem
    return _strip_policy_problem(controller.width_build, getattr(getattr(context, "scene", None), "hotspotuv_decal_mesh", None))


def retarget(controller, target_name) -> bool:
    """Активной стала другая цель: превью снято, цель запомнена. `True` — цель сменилась.

    Заказы планировщика не трогаются: принятый заказ — про декаль прежнего объекта и завершится ею либо
    получит названный исход. Чужим становится только мгновенное состояние (линии превью).
    """

    if controller.width_target == target_name:
        return False
    drop_width_preparation(controller, "TARGET_CHANGED")
    controller.width_frame_pending = None
    controller.width_target = target_name
    set_preview(controller, None)
    return True


def follow_active_object(context) -> bool:
    """Обработчик depsgraph: сменился активный объект (`True`) либо исчезла цель под линиями превью (линии сняты)."""

    controller = _controller_of(context)
    if controller is None:
        return False
    if getattr(controller, "width_engine", None) is not None and controller.width_build is not None:
        _release_missing_source(controller)
    source = _active_source(context)
    changed = retarget(controller, None if source is None else source.name)
    if not changed and controller.width_preview is not None and width_problem(context):
        controller.width_frame_pending = None
        set_preview(controller, None)  # декаль удалена (или запись сброшена) под линиями: цели нет, линий не остаётся
    return changed


def _release_missing_source(controller):
    import bpy

    from .envelope_production_mesh import ProductionWriteError
    from .envelope_width_mesh_preview import _decal_of

    record = controller.width_build
    source = bpy.data.objects.get(record.source_name)
    if source is not None and source.as_pointer() == record.source_object_key and source.data.as_pointer() == record.source_data_key:
        try:
            if _decal_of(controller) is not None:
                return
        except ProductionWriteError:
            pass
    controller.supersede_preview(SOURCE_GONE)
    from .envelope_resident_history import detach

    detach(controller, forget=True)


def note_depsgraph(context, depsgraph) -> str:
    """Обработчик depsgraph: геометрию декали изменили не мы — модель снята. Пусто либо причина (`note_decal_updates`).

    Дёшево: пока у сессии нет владения мешем, обновления не просматриваются вовсе. Запись в Blender обработчик не делает.
    """

    controller = _controller_of(context)
    if controller is None or controller.width_mesh_owner is None or depsgraph is None:
        return ""
    return note_decal_updates(controller, depsgraph.updates, _depsgraph_key(depsgraph))


def _depsgraph_key(depsgraph):
    """Ключ depsgraph для поколения своей записи (OWN_WRITE_GENERATION_V1): адрес - у каждого слоя вида свой и постоянный."""

    pointer = getattr(depsgraph, "as_pointer", None)
    try:
        return pointer() if pointer is not None else id(depsgraph)
    except (ReferenceError, RuntimeError):
        return id(depsgraph)


def sync_width_field(context=None) -> bool:
    """Поле «Decal width» показывает ширину меша активного объекта. `True` — поле подтянуто.

    Только когда ширина доступна, нет заказа в пути (иначе меш вот-вот станет шириной ползунка, а не наоборот) и у
    меша записана ширина. Запись идёт под `_field_sync`: калбэк ползунка не заказывает пересчёт ширины, которая в меше
    уже есть.
    """

    import bpy

    from .envelope_production_mesh import DECAL_WIDTH_PROPERTY, decal_for_build

    global _field_sync
    context = bpy.context if context is None else context
    controller = _controller_of(context)
    settings = getattr(getattr(context, "scene", None), "hotspotuv_settings", None)
    if controller is None or settings is None or width_problem(context):
        return False
    scheduler = controller.width_live
    if scheduler is not None and scheduler.busy:
        return False
    decal = decal_for_build(_active_source(context), controller.width_build)
    mesh = None if decal is None else decal.data
    if mesh is None or DECAL_WIDTH_PROPERTY not in mesh.keys():
        return False
    width = float(mesh[DECAL_WIDTH_PROPERTY])
    if float(settings.envelope_debug_alpha) == width:
        return False
    _field_sync = True
    try:
        settings.envelope_debug_alpha = width
    finally:
        _field_sync = False
    tag_view3d_redraw()
    return True


def _current_digest(source_obj) -> str:
    """Отпечаток меша источника СЕЙЧАС (тот же, что считает кнопка): правка после кнопки меняет его."""

    import bmesh

    from .analysis_surface import source_revision_from_bmesh

    own = source_obj.mode != "EDIT"
    bm = bmesh.new() if own else bmesh.from_edit_mesh(source_obj.data)
    try:
        if own:
            bm.from_mesh(source_obj.data)
        bm.verts.ensure_lookup_table()
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        indices = tuple(face.index for face in bm.faces)
        return source_revision_from_bmesh(bm, source_obj, indices).digest
    finally:
        if own:
            bm.free()


def _source_digest(controller, source_obj) -> str:
    """Отпечаток меша источника СЕЙЧАС для проверки шага: из записи сессии, пока байты массивов меша те же (`envelope_source_check`), иначе полным путём `_current_digest`."""

    from .envelope_source_check import source_digest_now

    record = getattr(controller, "width_build", None)
    face = getattr(getattr(record, "analysis_bundle", None), "face", None)
    if face is not None:
        from .bevel_native import roles_unchanged

        if not roles_unchanged(source_obj, face.build.plan):
            raise PreviewUnavailable("BEVEL_ROLES_CHANGED_REBUILD")
    return source_digest_now(controller, source_obj, _current_digest)


def _checked_objects(controller, target):
    import bpy

    from .envelope_production_mesh import decal_for_build

    problem = target_problem(controller, target)
    if problem:
        raise PreviewUnavailable(problem)
    record = controller.width_build
    source = bpy.data.objects.get(record.source_name)
    if source is None:
        raise PreviewUnavailable(SOURCE_GONE)
    decal = decal_for_build(source, record)
    if decal is None:
        raise PreviewUnavailable(DECAL_GONE)
    problem = _destination_problem(record, target, source, decal)
    if problem:
        raise PreviewUnavailable(problem)
    if _source_digest(controller, source) != (record.mesh_digest or record.source_digest):
        raise PreviewUnavailable(SOURCE_CHANGED)
    return record, source, decal


def _resident_job(controller, request, event, record, source, decal):
    from . import envelope_resident as resident
    from . import envelope_width_playback as playback

    target = request.payload
    display = controller.width_displayed
    rollback = None
    if not isinstance(display, playback.Display):
        if (display is not None or target.grade in DRAG_GRADES or controller.width_mesh_owner is not None
                or not getattr(controller, "width_model_refusal", None) or not getattr(controller.width_engine, "committed", None)):
            raise PreviewUnavailable("WIDTH_NATIVE_FRAME_UNAVAILABLE")
        if getattr(record, "reopened", None):
            from .envelope_decal_reopen import check_resumed

            try:
                check_resumed(record, source, decal)
            except Exception as exc:
                raise PreviewUnavailable(f"REOPEN_VALIDATION_FAILED {exc}") from exc
        rollback = resident.external_snapshot(decal, controller.width_engine.revision)
    key = sample_key(record, float(target.offset))
    objects = _identities(source, decal, "")[:4]
    if target.grade in DRAG_GRADES:
        drag = playback.current(controller)
        if drag is None or drag.base.key != key:
            raise PreviewUnavailable("WIDTH_NATIVE_FRAME_UNAVAILABLE")
        return drag.take(request, _JobContextV1(record, False, objects=objects))
    pause = None if event is None else _pause_inputs(controller, record, event, target, source, decal)
    job = resident.commit(controller, float(request.alpha), key, _JobContextV1(record, False, pause, objects))
    if job is None:
        raise PreviewUnavailable("WIDTH_GENERATION_CHANGED")
    job.rollback = rollback
    return job


def _begin(controller, request, *, event=None):
    target = request.payload
    refusal = width_refusal(request.alpha)
    if refusal:
        print(f"[CFTUV][WidthLive] {refusal}", flush=True)
        if target.stream and controller.width_live_drag is not None:
            controller.width_live_drag.count(controller.width_live_drag.refused, WIDTH_NOT_POSITIVE)
        raise PreviewUnavailable(WIDTH_NOT_POSITIVE)
    record, source, decal = _checked_objects(controller, target)
    if hasattr(record.analysis_bundle, "contours"):
        return _resident_job(controller, request, event, record, source, decal)

    from .envelope_worker_python import transport_available

    if not transport_available():
        raise PreviewUnavailable("DIAGNOSTIC_TRANSPORT_UNAVAILABLE")
    from .envelope_domain_pool import peek_domain_pool
    from .envelope_production_export import ProductionCancelled, run_production
    from .envelope_request_policy import envelope_dissolve_uv_slide, envelope_stretch_budget

    pool = None if getattr(controller.width_displayed, "seed", None) is not None else peek_domain_pool(int(target.workers))
    bundle, selected, alpha = record.analysis_bundle, record.selected, float(request.alpha)
    object_key, data_key = record.source_object_key, record.source_data_key
    density = record.density
    budget = envelope_stretch_budget(record.stretch_percent)
    slide = envelope_dissolve_uv_slide(record.dissolve_percent)
    kernel_backend = record.kernel_backend
    skeleton_backend = record.skeleton_backend
    embedding_backend = record.embedding_backend
    density_backend = record.density_backend
    uv_policy_id = record.uv_policy_id
    # Образец на экране, прежняя модель, журнал доверия и ключ читает главный поток; поток счёта получает их значениями (образцы, модели и журналы неизменяемы).
    grade = target.grade
    lean = grade in DRAG_GRADES  # WIDTH_REFRESH_LEAN_V1; инкрементальный такт (WIDTH_REFRESH_INCREMENTAL_V1) - тоже lean-прогон
    from . import envelope_width_playback as playback

    drag = playback.current(controller)
    if lean and drag is not None and drag.base.key == sample_key(record, float(target.offset)):
        return drag.take(request, _JobContextV1(record, pool is not None, objects=_identities(source, decal, "")[:4]))
    if drag is None and not isinstance(controller.width_displayed, playback.Display):
        ensure_model(controller)
    pause = None if event is None else _pause_inputs(controller, record, event, target, source, decal)
    journal = None if pause is None else pause.journal
    displayed, previous = controller.width_displayed, controller.width_model
    if lean and isinstance(displayed, playback.Display):
        displayed, previous = None, None
    trust = controller.width_trust
    state = controller.width_incremental  # запись сверки читает главный поток: поток счёта получает её значением
    # LIVE_DRAG_STREAM_V1: срок сверки не делает потоковый такт полным, а партия доменов (половина воркеров) сверяется внутри такта (DRAG_VERIFY_BACKGROUND_V1); `None` - прежнее решение.
    stream = None
    if target.stream:
        log = controller.width_live_drag
        stream = StreamPolicyV1(verified=None if log is None else dict(log.verified), batch=max(1, int(target.workers) // 2))
    if stream is None and grade == REFRESH_INCREMENTAL and state is not None and verification_reason(state, alpha) in (REASON_PERIOD_TICKS, REASON_PERIOD_DISTANCE):
        controller.width_incremental = mark_attempt(state)  # сверку начали: прервёт её рука - повтор не раньше чем через `INCREMENTAL_RETRY_AFTER_TICKS` тактов (поток считает по записи ДО отметки)
    offset = float(target.offset)
    key = sample_key(record, offset)
    if not lean and isinstance(displayed, playback.Display):
        from .envelope_resident import commit

        job = commit(controller, alpha, key, _JobContextV1(record, False, pause, _identities(source, decal, "")[:4]))
        if job is not None:
            return job
    foreign = (
        (displayed is not None and displayed.key != key)
        or (previous is not None and previous.base.key != key)
        or (trust is not None and trust.key != key)
    )
    if foreign:
        displayed, previous, trust = None, None, None  # чужие образцы, исходные результаты и доверие не входят в новый прогон; меш на экране не трогаем

    @gc_paused_function  # GC_PAUSED_DURING_WIDTH_TICK_V1: пауза сборщика стоит ровно на счёте тика (поток живёт секунды), а не на простое между тиками; сборщик общий на процесс
    def compute(cancel):
        plan = full_plan(REASON_MODEL_FOREIGN) if foreign and grade == REFRESH_INCREMENTAL else plan_tick(grade, displayed, previous, state, alpha, stream)
        # LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: планировщик не ждёт вытесненный такт - прогон и хвост ждут его здесь (один счёт за раз), без захода главного потока.
        with _TICK_LOCK:
            try:
                run = run_production(
                    controller,
                    bundle,
                    selected,
                    alpha,
                    source_object_key=object_key,
                    source_data_key=data_key,
                    density=density,
                    uv_policy_id=uv_policy_id,
                    developable_stretch_budget=budget,
                    silhouette_uv_slide=slide,
                    domain_pool=pool,
                    cancel=cancel,
                    quiesce=False,
                    kernel_backend=kernel_backend,
                    skeleton_backend=skeleton_backend,
                    embedding_backend=embedding_backend,
                    density_backend=density_backend,
                    lean=lean,
                    journal=journal,
                    prepare_playback=not lean,
                    skipped=None if plan is None else plan.served,
                    decal_offset=offset,  # CHORD_BUDGET_FROM_OFFSET_V1: бюджет хорды - от смещения меша цели (ключ образца его уже несёт)
                )
            except ProductionCancelled as exc:
                raise PreviewCancelled(str(exc)) from exc
            # LIVE_DRAG_STALE_TICK_PREEMPTED_V1: отмена (такт вытеснен шагом руки другой ширины) пришла, пока пул дочитывал ушедшие задачи - хвост сборки (образец, раскладка группы, модель)
            # ради выброшенного результата не считается.
            if cancel is not None and cancel.is_set():
                raise PreviewCancelled("PRODUCTION_CANCELLED: the order was superseded after the pool")
            return finish_live_run(
                run,
                alpha=alpha,
                offset=offset,
                key=key,
                displayed=displayed,
                previous=previous,
                trust=trust,
                lean=lean,
                plan=plan,
            )

    return ThreadedPreviewJob(compute, context=_JobContextV1(record, pool is not None, pause))


def _validity(controller, request, job) -> str | None:
    import bpy

    from .envelope_production_mesh import decal_for_build

    from .envelope_resident import CommitJob

    if controller.width_build is not job.context.record:
        return BUILD_REPLACED
    if issue := _strip_policy_problem(controller.width_build, getattr(bpy.context.scene, "hotspotuv_decal_mesh", None)):
        return issue
    if isinstance(job, CommitJob) and (issue := job.valid(controller, request.alpha)):
        return issue
    source = bpy.data.objects.get(request.payload.source_name)
    if source is None:
        return SOURCE_GONE
    decal = decal_for_build(source, controller.width_build)
    if decal is None:
        return DECAL_GONE
    pause = getattr(job.context, "pause", None)
    if pause is not None or request.payload.destination is not None:
        scene = bpy.context.scene
        settings = scene.hotspotuv_settings
        if float(settings.envelope_debug_alpha) != request.alpha:
            return "WIDTH_RNA_CHANGED"
        target = target_of(settings, scene.hotspotuv_decal_mesh, controller.width_build)
        if pause is not None:
            issue = _pause_problem(controller, job, target, source, decal)
        else:
            record = controller.width_build
            issue = _destination_problem(record, request.payload, source, decal) or target_problem(controller, target)
            if not issue and _source_digest(controller, source) != (record.mesh_digest or record.source_digest):
                return SOURCE_CHANGED
            if not issue and target != request.payload:
                issue = "WIDTH_TARGET_CHANGED"
        if issue == "WIDTH_TARGET_CHANGED" and not target_problem(controller, target):
            scheduler_of(controller).request(request.alpha, _bind_target(controller.width_build, target, source, decal))
        if issue in ("WIDTH_GENERATION_CHANGED", "WIDTH_BYTE_CHECK_CHANGED", "WIDTH_DISPLAY_CHANGED"):
            raise PreviewUnavailable(issue)
        return issue
    if request.payload.grade in DRAG_GRADES and not controller.width_drag_active:
        return LEAN_DRAG_ENDED
    from . import envelope_width_playback as playback

    if isinstance(job, playback.NativeJob):
        record = controller.width_build
        if _source_digest(controller, source) != (record.mesh_digest or record.source_digest):
            return SOURCE_CHANGED
        if job.context.objects != _identities(source, decal, "")[:4]:
            return "WIDTH_TARGET_REPLACED"
        return playback.valid(controller, request, job) if isinstance(job, playback.FrameJob) else None
    return None


def _apply_lean(controller, request, job, live) -> None:
    """Точное lean-обновление (WIDTH_REFRESH_LEAN_V1) посчитано во время перетаскивания: меш и образец на экране заменены им (`lean_exact_now`), класс назван в статусе.

    Ни квитанции, ни дайджеста меша, ни консоли: это не зафиксированный ответ, его даёт подтверждение (COMMIT). Отмена инструмента возвращает то, что показывали перед
    первым кадром. Меш, который кадр не вправе писать (чужой, в Edit), - названный отказ (`lean_exact_now`), меш не тронут.
    """

    import bpy

    import time

    applying = time.perf_counter()
    before = controller.width_displayed
    log = controller.width_live_drag
    # LIVE_DRAG_ONE_WRITE_V1: курсор ушёл дальше ширины такта - при той же раскладке меш пишет один раз кадр модели нового образца на ширине курсора (с номерами владельцев образца), а не образец и следом кадр.
    pointer = pointer_after(log, request) if request.payload.stream else None
    # GPU_AFFINE_DRAG_V1: узлы берут геометрию меша за базу - образец такта ложится своими числами, а к курсору его двигают узлы (одно число), не запись кадра.
    one_write = pointer is not None and same_layout_of(before, live.sample) and not gpu_drag_active(controller)
    reason = lean_exact_now(controller, live, reframe_to=pointer) if one_write else lean_exact_now(controller, live)
    if reason:
        if request.payload.stream and log is not None:
            log.count(log.refused, reason)
        raise PreviewUnavailable(reason)
    mesh_settings = getattr(bpy.context.scene, "hotspotuv_decal_mesh", None)
    if mesh_settings is not None:
        incremental = live.plan is not None and live.plan.incremental
        mesh_settings.status = (
            f"{REFRESH_INCREMENTAL}: {len(live.plan.served)} domains moved by the affine certificate (structure verified afterwards), the rest exact at width {float(request.alpha):.4g} (the commit follows on confirm)"
            if incremental
            else f"{REFRESH_LEAN}: exact geometry at width {float(request.alpha):.4g} (the commit follows on confirm)"
        )
        timing = live.timing
        if not timing:  # a live run built off the worker (a tool, a test): the line is built here
            from .envelope_production_export import production_timing_text

            timing = production_timing_text(live.run)
        mesh_settings.timing = f"{timing} | live width {float(request.alpha):.4g}"
    set_preview(controller, None)  # точный кадр на ширине курсора: линии превью этой ширины не нужны
    if request.payload.stream and log is not None:
        # LIVE_DRAG_STREAM_V1: точный такт ближайшей ширины лёг, а курсор ушёл дальше - меш сдвинут к курсору кадром модели НОВОГО образца (линии - только где модель не двигает).
        moments = (float(getattr(job, "started_at", 0.0)), float(getattr(job, "finished_at", 0.0)), applying, time.perf_counter())
        pointer = note_applied(log, request, live, before, moments)
        if pointer is not None:
            state = width_event_preview(controller, pointer, float(request.payload.offset), owners=live.sample.image.face_owner if one_write else None)
            if one_write and state is None:  # кадра к курсору нет (модель снята с именем): образец ложится своими числами - меш не остаётся прежним
                problem = lay_exact_now(controller, live.sample)
                if problem:
                    log.count(log.refused, problem)
    tag_view3d_redraw()


def _committed_image(arrays, sample):
    """Prove the two columns used by ownership against this write, even after a layout change."""

    if getattr(arrays, "assembly", None) != "playback" or arrays.buffers is None:
        return None
    import numpy as np

    buffers, image = arrays.buffers, sample.image
    # _fill_mesh_buffers writes these int32 views. The last start is the
    # exclusive end added by the writer and is never sent to Blender.
    if (arrays.vertex_count != sample.vertex_count or arrays.loop_count != sample.loop_count
            or not np.array_equal(buffers.face_starts[:-1].view(np.int32), image.face_starts)
            or not np.array_equal(buffers.face_vertices.view(np.int32), image.face_vertices)):
        return None
    return image


@gc_paused_function  # точное применение на главном потоке (COMMIT и lean-кадр): GC_PAUSED_DURING_WIDTH_TICK_V1
def _apply(controller, request, job, live) -> None:
    from . import envelope_width_playback as playback

    if isinstance(job, playback.FrameJob):
        return playback.apply(controller, request, job, live)
    if request.payload.grade in DRAG_GRADES:
        return _apply_lean(controller, request, job, live)
    import bpy

    from .envelope_production_export import (
        production_timing_text,
        receipt_console_lines,
        receipt_status_text,
    )
    from .envelope_production_mesh import ProductionWriteError, rewrite_decal_mesh

    run = live.run
    resident = getattr(live, "resident", None)
    if resident and (issue := job.valid(controller, request.alpha)):
        raise PreviewUnavailable(issue)
    results = () if resident else run.results
    target = request.payload
    source = bpy.data.objects.get(target.source_name)
    if source is None:
        raise PreviewUnavailable(SOURCE_GONE)
    rollback = getattr(job, "rollback", None)
    if resident and hasattr(job, "seed"):
        if rollback is None:
            rollback = job.seed.engine.committed
        else:
            from .envelope_resident import check_external

            check_external(source, rollback, controller.width_build)
    try:
        receipt = rewrite_decal_mesh(
            source,
            results,
            offset=float(target.offset),
            material_name=target.material_name,
            width=float(request.alpha),
            arrays=live.arrays,
            record=controller.width_build,
            **({"rollback": rollback} if rollback is not None else {}),
            **({"rim_cleanup": True} if resident and "rim_removed" in live.sample.info else {}),
        )
    except ProductionWriteError as exc:
        if isinstance(rollback, playback.Display) and exc.restored:
            from .envelope_production_mesh import decal_for_build
            from .envelope_width_mesh_preview import note_accepted_display

            note_accepted_display(controller, rollback)
            capture_ownership(controller, decal_for_build(source, controller.width_build), rollback)
        raise PreviewUnavailable(str(exc)) from exc
    if not resident:
        if getattr(job.context, "pause", None) is not None:
            job.context.pause.journal.publish()
        publish_results(controller, run)
        from .envelope_playback_seed import attach

        attach(live.sample, run)
    if resident and isinstance(job, playback.NativeJob) and getattr(job, "rollback", None) is not None:
        job.context.record.analysis_bundle.history = None
    note_exact_display(controller, live)
    # Точная запись только что переписала раскладку: владение (тождество, размеры, поколение, отпечаток раскладки) — тут же, пока меш не тронул никто.
    written = _committed_image(live.arrays, live.sample) if resident else None
    decal = bpy.data.objects.get(receipt.object_name or "")
    capture_ownership(controller, decal, live.sample, written=written)
    if resident and decal is not None:
        from .envelope_decal_reopen import RECIPE, note_commit

        if RECIPE in decal.keys():
            note_commit(decal.data, target.offset)
    mesh_settings = getattr(bpy.context.scene, "hotspotuv_decal_mesh", None)
    if mesh_settings is not None:
        mesh_settings.status = receipt_status_text(receipt)
        if resident and "rim_removed" in live.sample.info:
            mesh_settings.status += resident.rim_status()
        timing = f"Rust COMMIT {job.seconds:.3f} s" if resident else production_timing_text(run)
        mesh_settings.timing = (
            f"{timing} | {receipt.faces} faces, {receipt.vertices} vertices"
            f" | live width {float(request.alpha):.4g}"
        )
    if resident:
        for line in resident.lines():
            print(line, flush=True)
    for line in receipt_console_lines(receipt, results, profile=None if resident else run.profile):
        print(line, flush=True)
    set_preview(controller, None)  # точный результат на последней ширине применён: превью не нужно


# --------------------------------------------------------------------------
# Планировщик и калбэк ползунка
# --------------------------------------------------------------------------


class _BpyTimers:
    """`bpy.app.timers`, взятый лениво: сам планировщик `bpy` не импортирует."""

    def register(self, function, first_interval):
        import bpy

        bpy.app.timers.register(function, first_interval=first_interval)

    def unregister(self, function):
        import bpy

        bpy.app.timers.unregister(function)

    def is_registered(self, function):
        import bpy

        return bpy.app.timers.is_registered(function)


def _in_flight(scheduler) -> bool:
    return scheduler is not None and scheduler.in_flight


def _width_status(controller):
    scheduler = controller.width_live
    if scheduler is not None and scheduler.rejected and not scheduler.busy and not controller.width_drag_active:
        from .envelope_width_mesh_preview import restore_committed

        restore_committed(controller)
    tag_view3d_redraw()


def scheduler_of(controller) -> AlphaPreviewScheduler:
    """Планировщик живой ширины контроллера; заводится при первом заказе и живёт с контроллером."""

    scheduler = controller.width_live
    if scheduler is None:
        scheduler = AlphaPreviewScheduler(
            begin=lambda request: _begin(controller, request),
            apply=lambda request, job, live: _apply(controller, request, job, live),
            valid=lambda request, job: _validity(controller, request, job),
            timers=_BpyTimers(),
            on_change=lambda _status: _width_status(controller),
            label="width",
            hold=lambda: _in_flight(controller.alpha_preview),
            idle=lambda: _live_drag_idle(controller),
            settle=lambda request, now: settle_hold(controller.width_live_drag, request, now, drag_active=controller.width_drag_active),
            defer=lambda request, live: settle_defer(controller.width_live_drag, request, same_layout_of(controller.width_displayed, live.sample)),
            preempt=lambda running, waiting, now: preempt_stale(controller.width_live_drag, running, waiting, now, drag_active=controller.width_drag_active),
            start_past_preempted=True,
        )
        controller.width_live = scheduler
    return scheduler


def _live_drag_idle(controller):
    """DRAG_VERIFY_BACKGROUND_V1: простой после потокового такта - `(ширина курсора, заказ такта сверки)` либо `None` (`envelope_width_stream.idle_answer`)."""

    log = controller.width_live_drag
    width = idle_answer(log, controller.width_displayed, drag_active=controller.width_drag_active)
    return None if width is None else (width, log.target)


def begin_gpu_drag(controller, mesh_settings) -> bool:
    """GPU_AFFINE_DRAG_V1: перетаскивание началось с настройкой «GPU affine drag» (`True`) - кадры модели покажут узлы Blender. Остаток узлов от прошлого (сбой, снятие извне)
    снимается здесь же под именем `GPU_DRAG_REMOVED_STALE`: узлы существуют только внутри своего перетаскивания."""

    strip_gpu_everywhere(controller, REMOVED_STALE)
    enabled = bool(getattr(mesh_settings, "drag_gpu_affine", False))
    if enabled and hasattr(getattr(controller, "width_displayed", None), "seed"):
        print("[CFTUV][WidthLive] GPU_DRAG_RESIDENT_FRAME: Rust supplies the live frame", flush=True)
        enabled = False
    if enabled and _decal_maps_hotspot(controller):
        # Узлы двигают UV ядра (`uv0 + e1 * dt / alpha`), а в меше под Hotspot - UV атласа (у Both - крылья): кадры идут путём Python, который отображает каждый.
        print(f"[CFTUV][WidthLive] {GPU_DRAG_OFF_UNDER_HOTSPOT}: the decal maps its UVs (hotspot mark or bevel wings); frames are written by Python", flush=True)
        enabled = False
    controller.width_gpu_drag = enabled
    return enabled


GPU_DRAG_OFF_UNDER_HOTSPOT = "GPU_DRAG_OFF_UNDER_HOTSPOT"


def _decal_maps_hotspot(controller) -> bool:
    """Меш декали последней кнопки несёт запись отображения Hotspot (HOTSPOT_ATLAS_MAPPING_V1) либо крыльев UV Both (BEVEL_WINGS_V2): UV меша - не UV ядра."""

    import bpy

    from .bevel_wings import MESH_PROPERTY as WINGS_PROPERTY
    from .envelope_production_mesh import decal_for_build
    from .hotspot_mapping import MESH_PROPERTY

    record = getattr(controller, "width_build", None)
    source = None if record is None else bpy.data.objects.get(record.source_name)
    decal = None if source is None else decal_for_build(source, record)
    data = None if decal is None else decal.data
    return data is not None and (data.get(MESH_PROPERTY) is not None or data.get(WINGS_PROPERTY) is not None)


def strip_gpu_everywhere(controller, reason: str) -> int:
    """Узлы GPU_AFFINE_DRAG_V1 сняты со всего файла (запись, загрузка, шаг истории, начало перетаскивания, снятие аддона), путь назван в журнале превью меша. Число снятых объектов и мешей."""

    import bpy

    from .envelope_width_gpu_drag import GROUP_NAME, MODIFIER_NAME, strip_everywhere

    data = getattr(bpy, "data", None)
    groups = getattr(data, "node_groups", None)
    if groups is None:
        return 0  # ограниченный контекст регистрации: данных нет, снимать нечего
    leftover = groups.get(GROUP_NAME) is not None or any(item.modifiers.get(MODIFIER_NAME) is not None for item in data.objects if hasattr(item, "modifiers"))
    if not leftover:
        return 0
    if controller is not None:
        controller.width_gpu_rig = None
    count = strip_everywhere()
    if controller is not None:
        log = log_of(controller)
        log.gpu_removed[reason] = log.gpu_removed.get(reason, 0) + 1
        owner = getattr(controller, "width_mesh_owner", None)
        if owner is not None:
            owner.note_own_write()
    print(f"[CFTUV][WidthLive] {reason}: GPU affine drag nodes removed from {count} objects and meshes", flush=True)
    return count


def begin_coherent_drag(controller, mesh_settings) -> bool:
    """LIVE_DRAG_COHERENT_V1: перетаскивание началось с настройкой «Coherent drag» и с живым точным мешем (`True`) - кадр модели двигает каждый домен (`envelope_width_mesh_preview.coherent_now`), а живой точный меш
    ложится только на остановке руки одним кадром ширины покоя (`envelope_width_stream`). Действует до записи ширины подтверждения (`finish_adjust`).

    LIVE_DRAG_COHERENT_DEFAULT_ON_V1: настройка включена по умолчанию, но действует только при «Live exact mesh while dragging»; без живого меша перетаскивание - как прежде побитово.
    """

    enabled = bool(getattr(mesh_settings, "drag_coherent", True)) and bool(getattr(mesh_settings, "drag_live_mesh", False))
    controller.width_coherent_drag = enabled
    return enabled


def _suspend_commit(controller):
    """Если первый COMMIT ещё не записан, второе перетаскивание должно уметь отмениться именно к нему."""

    controller.width_resume = None
    scheduler = getattr(controller, "width_live", None)
    request = getattr(scheduler, "latest_request", None)
    if request is None or request.payload.grade != REFRESH_COMMIT:
        return
    scheduler.supersede("NEW_DRAG")
    try:
        record, source, decal = _checked_objects(controller, request.payload)
    except PreviewUnavailable as exc:
        scheduler.note_unavailable(str(exc))
        return
    controller.width_resume = record, request.alpha, _identities(source, decal, "")[:4]


def resume_width_commit(context, controller):
    saved, controller.width_resume = getattr(controller, "width_resume", None), None
    if saved is None:
        return
    record, width, objects = saved
    settings = context.scene.hotspotuv_settings
    if controller.width_build is not record or float(settings.envelope_debug_alpha) != width or width_problem(context):
        return
    target = target_of(settings, context.scene.hotspotuv_decal_mesh, record)
    scheduler = scheduler_of(controller)
    try:
        _, source, decal = _checked_objects(controller, target)
        if objects != _identities(source, decal, "")[:4]:
            raise PreviewUnavailable("WIDTH_TARGET_REPLACED")
    except PreviewUnavailable as exc:
        scheduler.note_unavailable(str(exc))
        return
    scheduler.request(width, _bind_target(record, target, source, decal))


def begin_live_drag(controller, mesh_settings) -> LiveDragLogV1 | None:
    """Перетаскивание началось: журнал живого точного меша заведён заново, если настройка «Live exact mesh while dragging» включена (иначе `None`)."""

    drop_width_preparation(controller, "NEW_DRAG")
    _suspend_commit(controller)
    controller.width_drag_event = (object(), 0)
    controller.width_frame_pending = None
    log = LiveDragLogV1() if getattr(mesh_settings, "drag_live_mesh", False) else None
    if log is not None and controller.width_live is not None:
        log.baseline = controller.width_live.counters
    if log is not None:
        seed_verified(log, controller.width_displayed, controller.width_incremental)
        log.settle = bool(getattr(mesh_settings, "drag_settle_on_pause", True))  # LIVE_DRAG_SETTLE_ON_PAUSE_V1
        log.coherent = bool(getattr(controller, "width_coherent_drag", False))  # LIVE_DRAG_COHERENT_V1
    controller.width_live_drag = log
    return log


def end_live_drag(controller, floor_hits: int = 0) -> str:
    """Перетаскивание кончилось: строка журнала в консоль (журнал остаётся до следующего перетаскивания: его показывает панель). Пусто - живого точного меша не было и пол не держал ширину.

    `floor_hits` - сколько событий поднял пол ширины (WIDTH_FLOOR_POSITIVE_V1): исход `WIDTH_CLAMPED_AT_FLOOR` строки, а без журнала - своя строка.
    """

    log = controller.width_live_drag
    if log is None:
        if not floor_hits:
            return ""
        line = f"Drag {WIDTH_CLAMPED_AT_FLOOR} {floor_hits}: the width was held at the floor {DEFAULT_MIN_WIDTH:g}"
        print(f"[CFTUV][WidthLive] {line}", flush=True)
        return line
    if floor_hits:
        log.outcomes[WIDTH_CLAMPED_AT_FLOOR] = int(floor_hits)
    scheduler = controller.width_live
    line = live_drag_status_line(log, None if scheduler is None else scheduler.counters)
    print(f"[CFTUV][WidthLive] {line}", flush=True)
    return line


def request_drag_tick(context, controller, width: float) -> bool:
    """Точное lean-обновление (WIDTH_REFRESH_LEAN_V1) на ширине курсора, пока идёт перетаскивание: заказ тем же планировщиком, что и точный пересчёт. `True` - заказано.

    Включается настройкой «Exact ticks while dragging» (`drag_exact_ticks`, по умолчанию выключена: пул занят и пока рука стоит). Заказ живёт, пока идёт перетаскивание
    (`width_drag_active`), и тот же планировщик отменяет его подтверждением: подтверждение заказывает зафиксированный ответ (COMMIT, полный путь), а меш lean-кадра
    он переписывает целиком. Пока на экране нет образца точной записи, обновлять нечего.
    """

    scene = getattr(context, "scene", None)
    settings = getattr(scene, "hotspotuv_settings", None)
    mesh_settings = getattr(scene, "hotspotuv_decal_mesh", None)
    if controller is None or settings is None or mesh_settings is None or controller.width_build is None:
        return False
    # LIVE_DRAG_STREAM_V1: «Live exact mesh while dragging» - потоковый заказ (промежуточные ширины могут объединяться); иначе прежний заказ «Exact ticks while dragging».
    live_mesh = bool(getattr(mesh_settings, "drag_live_mesh", False))
    # Дешёвое - первым: событие мыши приходит десятки раз в секунду, а вопрос «есть ли у активного объекта своя декаль» обходит объекты сцены.
    if not (live_mesh or getattr(mesh_settings, "drag_exact_ticks", False)) or not controller.width_drag_active:
        return False
    if controller.width_displayed is None:
        if live_mesh and controller.width_live_drag is not None:
            controller.width_live_drag.count(controller.width_live_drag.refused, STEP_NO_SAMPLE)
        return False
    if width_problem(context):
        return False
    target = replace(target_of(settings, mesh_settings, controller.width_build), grade=REFRESH_INCREMENTAL, stream=live_mesh)
    if target_problem(controller, target):
        return False
    request = scheduler_of(controller).request(float(width), target, stream=live_mesh)
    if live_mesh:
        log = controller.width_live_drag
        if log is None:  # настройку включили посреди перетаскивания: журнал с этого шага
            log = controller.width_live_drag = LiveDragLogV1()
            seed_verified(log, controller.width_displayed, controller.width_incremental)
        if log.coherent:
            from .envelope_width_playback import coalesce_motion

            coalesce_motion(controller, log, request)
        note_step(log, request, target)
    return True


def target_of(settings, mesh_settings, record: LastProductionBuildV1) -> WidthLiveTargetV1:
    import bpy

    from .envelope_production_mesh import resolve_decal_material_name

    return WidthLiveTargetV1(
        record.source_name,
        int(getattr(settings, "envelope_debug_workers", 0) or 0),
        settings.envelope_debug_fan_density,
        int(settings.envelope_debug_max_stretch),
        float(mesh_settings.offset),
        resolve_decal_material_name(mesh_settings.material_name, bpy.data.materials),
        float(settings.envelope_debug_dissolve_uv_tolerance),
    )


def _controller_of(context):
    manager = getattr(context, "window_manager", None)
    return None if manager is None else getattr(manager, "_cftuv_envelope_debug_session", None)


def schedule_width_live(settings, context) -> None:
    """Калбэк ширины: превью сразу, точный пересчёт — заказом. Без записи кнопки либо когда активный объект не
    цель записи — ничего (нечего менять, причина в `width_problem`).

    Расхождение плотности или допуска с записью кнопки не считает ничего и называет причину строкой:
    тот же закон, что у `_request_policy_update` («press Build»).
    """

    controller = _controller_of(context)
    scene = getattr(context, "scene", None)
    mesh_settings = getattr(scene, "hotspotuv_decal_mesh", None)
    if controller is None or mesh_settings is None or controller.width_build is None:
        return
    if _field_sync:
        return  # поле подтянуто к ширине меша: пересчитывать то, что в меше уже есть, незачем
    confirming = getattr(controller, "width_confirm_event", None)
    if confirming is None:
        drop_width_preparation(controller, "EXTERNAL_WIDTH")
    if width_problem(context):
        set_preview(controller, None)  # активный объект — не цель записи кнопки: ни заказа, ни чужих линий
        return
    record = controller.width_build
    width = float(settings.envelope_debug_alpha)
    target = target_of(settings, mesh_settings, record)
    problem = target_problem(controller, target)
    scheduler = scheduler_of(controller)
    if problem:
        set_preview(controller, None)
        controller.supersede_preview(problem)
        scheduler.note_unavailable(problem)
        return
    width_event_preview(controller, width, float(mesh_settings.offset))
    if confirming is not None or hasattr(getattr(record, "analysis_bundle", None), "contours"):
        from .envelope_production_mesh import decal_for_build

        source = _active_source(context)
        decal = decal_for_build(source, record)
        target = _bind_target(record, target, source, decal)
    if confirming is not None:
        def check(job):
            return _pause_problem(controller, job, target, source, decal)

        if scheduler.adopt(width, target, check) is not None:
            return
        if scheduler.preparation_outcome in (BUILD_REPLACED, SOURCE_CHANGED, "WIDTH_TARGET_REPLACED"):
            scheduler.note_unavailable(scheduler.preparation_outcome)
            return
        if hasattr(record.analysis_bundle, "contours"):
            # The modal confirm is final. Only a changing RNA slider needs the quiet interval.
            scheduler.request(width, target, immediate=True)
            return
    scheduler.request(width, target)


def settle_width_live(controller) -> None:
    """Слив заказа без паузы (смоки, пакетные инструменты): после возврата точный результат применён."""

    if controller is not None and controller.width_live is not None:
        controller.width_live.settle()


def status_lines(controller) -> tuple[str, ...]:
    """Строки панели: статус точного пересчёта и, пока оно есть, имя и итог превью."""

    lines = []
    if controller is None:
        return ()
    scheduler = controller.width_live
    if scheduler is not None and scheduler.status_text:
        lines.append(f"Width: {scheduler.status_text}")
    waiting = None if scheduler is None else scheduler.settling
    if waiting is not None:
        lines.append(f"{SETTLE_PENDING}: the exact mesh of width {waiting.alpha:.4g} is swapped in when the hand rests")
    state = controller.width_preview
    if state is not None:
        lines.append(state.preview.status_text())
    lines.extend(mesh_preview_status_lines(controller))
    log = getattr(controller, "width_live_drag", None)
    if log is not None:
        lines.append(live_drag_status_line(log, None if scheduler is None else scheduler.counters))
    return tuple(lines)


def _draw_drag_options(layout, options, controller):
    live = bool(getattr(options, "drag_live_mesh", False))
    coherent = live and getattr(options, "drag_coherent", True)
    row = layout.row()
    row.enabled = not live
    row.prop(options, "drag_exact_ticks")
    layout.prop(options, "drag_live_mesh")
    if coherent:
        layout.label(text="Settle on pause is included in Coherent drag", icon="CHECKMARK")
    elif live:
        layout.prop(options, "drag_settle_on_pause")
    if hasattr(options, "drag_gpu_affine"):
        row = layout.row()
        resident = hasattr(getattr(controller, "width_displayed", None), "seed")
        row.enabled = not resident
        row.prop(options, "drag_gpu_affine", text="GPU affine drag (inactive in Rust)" if resident else "GPU affine drag")
    if hasattr(options, "drag_coherent"):
        row = layout.row()
        row.enabled = live
        row.prop(options, "drag_coherent")


def draw_decal_width_rows(layout) -> None:
    """Строки ширины в продуктовой секции: поле «Decal width», инструмент и статус.

    Без собственной декали у активного объекта поле и кнопка отключены, а вместо статуса — причина.
    """

    import bpy

    context = bpy.context
    problem = width_problem(context)
    settings = getattr(getattr(context, "scene", None), "hotspotuv_settings", None)
    if settings is not None:
        row = layout.row()
        row.enabled = not problem
        row.prop(settings, "envelope_debug_alpha", text="Decal width")
    manager = getattr(context, "window_manager", None)
    configs = getattr(manager, "keyconfigs", None)
    keymap = configs.user.keymaps.get("3D View") if configs and configs.user else None
    operator = "hotspotuv.adjust_decal_width"
    label = "Adjust Decal Width"
    if keymap:
        for item in keymap.keymap_items:
            if item.active and item.idname == operator:
                label += f" ({item.to_string()})"
                break
    layout.operator(operator, text=label, icon="ARROW_LEFTRIGHT")
    from .envelope_decal_reopen import RECIPE

    obj = getattr(context, "active_object", None)
    if obj is not None and obj.mode == "OBJECT" and RECIPE in obj.keys():
        row = layout.row()
        row.operator_context = "INVOKE_DEFAULT"
        row.operator("hotspotuv.rebind_decal", text="Rebind Decal…", icon="LINKED")
    mesh_settings = getattr(getattr(context, "scene", None), "hotspotuv_decal_mesh", None)
    controller = _controller_of(context)
    if mesh_settings is not None:
        _draw_drag_options(layout, mesh_settings, controller)
    if problem:
        from .envelope_decal_reopen import can_reopen

        message = "Adjust Decal Width to resume this saved decal" if can_reopen(context, controller) else problem
        layout.label(text=message, icon="INFO")
        return
    for line in status_lines(controller):
        layout.label(text=line)


def reconcile_after_history(context=None) -> None:
    """После Undo/Redo/Reload: превью снято, а меш и ползунок сверены (см. «ОТМЕНА» в шапке).

    Шаг истории записан ДО точного результата, поэтому после Redo ползунок может стоять на ширине, которой в
    меше нет. Сверка — по свойству МЕША `cftuv_decal_width` (оно восстанавливается вместе с геометрией);
    расхождение заказывает точный пересчёт.
    """

    import bpy

    from .envelope_production_mesh import DECAL_WIDTH_PROPERTY, decal_for_build

    context = bpy.context if context is None else context
    controller = _controller_of(context)
    if controller is None:
        return
    set_preview(controller, None)
    drop_width_preparation(controller, "HISTORY_CHANGED")
    note_history(controller)  # что показывает меш, неизвестно: модель снята (`PREVIEW_HISTORY_STEP`), точный путь заведёт её заново
    record = controller.width_build
    from .envelope_resident import HostAnalysis

    if isinstance(getattr(record, "analysis_bundle", None), HostAnalysis):
        from .envelope_resident_history import detach, recover

        if controller.width_engine is not None or record.preview_inputs is not None:
            detach(controller)
        recover(context, controller, controller.width_build)
        return
    scene = getattr(context, "scene", None)
    settings = None if scene is None else getattr(scene, "hotspotuv_settings", None)
    mesh_settings = None if scene is None else getattr(scene, "hotspotuv_decal_mesh", None)
    if record is None or settings is None or mesh_settings is None or width_problem(context):
        return
    source = bpy.data.objects.get(record.source_name)
    decal = None if source is None else decal_for_build(source, record)
    mesh = None if decal is None else decal.data
    if mesh is None or DECAL_WIDTH_PROPERTY not in mesh.keys():
        return
    width = float(settings.envelope_debug_alpha)
    if float(mesh[DECAL_WIDTH_PROPERTY]) == width:
        return
    target = target_of(settings, mesh_settings, record)
    scheduler = scheduler_of(controller)
    problem = target_problem(controller, target)
    if problem:
        scheduler.note_unavailable(problem)
        return
    scheduler.request(width, target)


__all__ = (
    "BUILD_REPLACED",
    "DECAL_GONE",
    "DecalProbeV1",
    "IDLE_ALREADY_BUILT",
    "IDLE_BUILT",
    "IDLE_NOT_DEFERRED",
    "IDLE_SUPERSEDED",
    "INPUTS_BUILD_FAILED",
    "INPUTS_BUILT_EVENT",
    "INPUTS_BUILT_IDLE",
    "LastProductionBuildV1",
    "NEED_BUILD",
    "NO_ACTIVE",
    "NO_BUILD",
    "NO_PREVIEW",
    "PREVIEW_BINARY64_V1",
    "POLICY_CHANGED",
    "SOURCE_CHANGED",
    "SOURCE_GONE",
    "WidthLiveTargetV1",
    "WidthPreviewStateV1",
    "active_target",
    "availability_problem",
    "begin_coherent_drag",
    "begin_gpu_drag",
    "begin_live_drag",
    "collect_frozen_at_idle",
    "draw_decal_width_rows",
    "end_live_drag",
    "follow_active_object",
    "gc_idle_busy",
    "has_preview_runs",
    "note_depsgraph",
    "flush_event_frame",
    "preview_now",
    "queue_event_frame",
    "reconcile_after_history",
    "request_drag_tick",
    "remember_build",
    "resolved_preview_inputs",
    "retarget",
    "run_idle_preparation",
    "schedule_idle_preparation",
    "scheduler_of",
    "schedule_width_live",
    "set_preview",
    "settle_at_confirm",
    "settle_width_live",
    "status_lines",
    "strip_gpu_everywhere",
    "sync_width_field",
    "tag_view3d_redraw",
    "target_of",
    "target_problem",
    "width_event_preview",
    "width_problem",
)
