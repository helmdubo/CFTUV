"""DRAG_FRAME_FAST_LANE_V1 (DRAG-FULL, часть 2b): run-половина устоявшегося lean-кадра перетаскивания - ОДИН вызов Rust вместо скана и диспетчеризации.

ЗАЧЕМ. Шаг ширины, у которого всё готово (подготовки в кэше, записи сборки, ручки тика открыты), каждый раз обходил домены питоном: скан по
кэшам сессии, решение кадра о каждом домене, приём ответа стороной, доводка до прогона, слияние записей бэкенда - 60-70 мс питона на шаг
`cover.008` при 166 мс нативного пакета. Всё это - функция того, что сессия знает о доменах, а оно между шагами не меняется.

КАДР. Полный lean-прогон, в котором тик ответил каждому посчитанному домену и ничего не строилось, оставляет сессии кадр (`capture_drag_frame`):
записи доменов прогона, их открытые ручки тика в расширении (`DragFrameV1`, порядок доменов прогона), запись бэкенда, ручки повтора лотереи
привязки по патчам, которые повтор уже видел, ширины, чей результат лежит в кэше результатов, и ПОКОЛЕНИЕ кэшей сессии (`generation`), снятое
до сверки. Следующий lean-прогон с теми же законами (`DragLawsV1`) берёт кадр (`drag_frame_production`): пролог прогона тот же (`inputs`),
скан - только доменов с отказом входа (они могут зависеть от ширины), а пакет, чтение ответов и поля, которые родитель пишет поверх
результата (`_placed`, `with_preparation_record`), - один вызов `DragFrameV1.tick`. Счётчики тика, пула и скана пишутся теми же именами и
значениями, что у полного пути; повтор лотереи, итог прогона и проверка снапшота - те же функции (`retry_snap_lottery`, `_production_run`,
`_start_byte_check`).

ЧЕГО КАДР НЕ ДЕЛАЕТ (DRAG_FRAME_WRITES_NOTHING_V1). Кадр ничего не пишет в сессию: ни кэш результатов, ни хранилище по содержимому, ни тиковые
стороны. Отказ lean-тика (его результат не lean) и полный путь больше не кладёт ни в кэш результатов, ни в хранилище (LEAN_REFUSAL_UNCACHED_V1:
на перетаскивании они вытесняли холодные результаты); у кадра он доведён так же (`_finished_refusal`: метки идентичностей из хранилища, тот
же счётчик).

ЧТО КАДР СКЛАДЫВАЕТ ОДИН РАЗ. Пролог шага (DRAG_FRAME_PROLOGUE_HELD_V1, `HeldPrologueV1`): после первого шага кадра с попаданием памяти пролога
следующие шаги начинают профиль копией его записей и берут экспорт прошлого шага под своей alpha, без выгрузки сессии и повтора записей
памяти. Счёт записей доменов (RUN_TALLY_NATIVE_V1): записи кадра между шагами те же объекты - их счёт для итога прогона сложен один раз, а
результаты шага считает один обход (`run_counter_totals_v1`).

ОТКАЗ. Любое расхождение - названный отказ кадра (`DRAG_FRAME_DECLINED_<причина>` в профиле прогона), и прогон идёт полным путём, который
снимает кадр заново: поколение сдвинуто (`SESSION_MOVED`), законы другие (`LAWS_MOVED`), пролог дал другое (`INPUTS_MOVED`), результат этой
ширины в кэше (`RESULT_CACHED_AT_WIDTH`), маршрут эталона, отказ закона прогона, домен без ответа тика, новый домен повтора лотереи и т.д.
Отмена прогона - та же `ProductionCancelled`, что у полного пути, смешанного кадра не бывает. Крюк `CFTUV_DRAG_FRAME=0` - полный путь без кадра.
"""

from __future__ import annotations

import functools
import os
import time
from dataclasses import dataclass, field, replace

#: Переменная окружения процесса: `0` - кадр не снимается и не берётся (эталон полного пути).
DRAG_FRAME_ENV = "CFTUV_DRAG_FRAME"
#: Версия `DragFrameV1` расширения (`DRAG_FRAME_SCHEMA` модуля `cftuv_native`), под которую написан шим.
DRAG_FRAME_SCHEMA = 1
#: Счётчик прогона, который дал кадр, и приставка счётчика отказа кадра (полный путь).
COUNTER_FAST = "DRAG_FRAME_FAST_LANE"
COUNTER_DECLINED = "DRAG_FRAME_DECLINED_"

SESSION_MOVED = "SESSION_MOVED"
LAWS_MOVED = "LAWS_MOVED"
INPUTS_MOVED = "INPUTS_MOVED"
WIDTH_UNREAD = "WIDTH_UNREAD"
RESULT_CACHED = "RESULT_CACHED_AT_WIDTH"
NATIVE_UNAVAILABLE = "NATIVE_UNAVAILABLE"
ROUTE_REFERENCE = "ROUTE_REFERENCE"
POLICY_DECLINED = "POLICY_DECLINED"
FAILURE_MOVED = "FAILURE_MOVED"
DOMAIN_DECLINED = "DOMAIN_DECLINED"
BATCH_RAISED = "BATCH_RAISED"
RETRY_UNKNOWN = "SNAP_RETRY_TARGET_UNKNOWN"
RAISED = "FAST_LANE_RAISED"


class _Declined(Exception):
    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


def frame_enabled() -> bool:
    """Крюк `CFTUV_DRAG_FRAME`: `0` - без кадра."""

    return os.environ.get(DRAG_FRAME_ENV, "").strip() != "0"


def _native():
    """Расширение с кадром этой версии (и пакетом, хранимыми ответами и чтением кадра тех версий, под которые написан тик) либо `None`."""

    from .envelope_tick_domain import TICK_FRAME_SCHEMA, TICK_SETTLE_SCHEMA, _batch_module

    module = _batch_module()
    if (
        module is None
        or getattr(module, "DRAG_FRAME_SCHEMA", None) != DRAG_FRAME_SCHEMA
        or getattr(module, "TICK_FRAME_SCHEMA", None) != TICK_FRAME_SCHEMA
        or getattr(module, "TICK_SETTLE_SCHEMA", None) != TICK_SETTLE_SCHEMA
    ):
        return None
    return module


@functools.cache
def _kinds() -> tuple:
    """Классы и имена чтения ответов - те же, что у `tick_settle_v1` полного пути (`envelope_tick_domain._settled`)."""

    from array import array
    from fractions import Fraction

    from cftuv_envelope.materialize.interval import AlphaIntervalV1
    from cftuv_envelope.materialize.parametric import ParametricCertificateV1

    from .envelope_production_result import ProductionDomainResultV1
    from .envelope_tick_domain import PATCH_MISMATCH, UNREADABLE
    from .envelope_view_bytes import TICK_ANSWER_FIELD

    return (ProductionDomainResultV1, AlphaIntervalV1, ParametricCertificateV1, Fraction, array, TICK_ANSWER_FIELD, UNREADABLE, PATCH_MISMATCH)


@dataclass(frozen=True, slots=True)
class DragLawsV1:
    """Всё, чем lean-прогон задан, кроме ширины: пакет анализа и пул - тождеством, остальное - значением."""

    bundle: object
    pool: object
    values: tuple

    def same(self, other: "DragLawsV1") -> bool:
        return self.bundle is other.bundle and self.pool is other.pool and self.values == other.values


def drag_laws(bundle, pool, values: tuple) -> DragLawsV1:
    return DragLawsV1(bundle, pool, values)


@dataclass(frozen=True, slots=True)
class DragFrameCaptureV1:
    """Кадр сессии: что полный lean-прогон знал о доменах при поколении `generation` (описание - в шапке модуля)."""

    generation: int
    laws: DragLawsV1
    base_export: object
    revision: str
    patch_ids: tuple
    request_id: str
    selected_by_domain: dict
    #: Записи доменов полного прогона в его порядке; `failures` - `(позиция, патч)` доменов с отказом входа (их скан повторяется на шаге).
    entries: tuple
    failures: tuple
    #: Позиции доменов кадра (`native` - их ручки в том же порядке) и запись бэкенда их результатов (одна на скан, как `_Scan._reused`).
    steady: tuple
    native: object
    record: object
    #: `{патч: (позиция в retry_native, запись домена повтора)}` и ручки повтора (`None` - повтора кадр не знает).
    retry: dict
    retry_native: object
    #: Тексты ширины, под которыми кэш результатов держит результат домена кадра (полный путь взял бы его из кэша).
    cached_widths: frozenset
    #: То, что шаги кадра складывают ОДИН раз (DRAG_FRAME_PROLOGUE_HELD_V1, RUN_TALLY_NATIVE_V1): `"prologue"` - `HeldPrologueV1`,
    #: `"tally"` - `(EntryTallyV1 записей кадра без отказов входа, флаги «домен считает» всех позиций)`, `"selected_by_patch"`.
    held: dict = field(default_factory=dict)


@dataclass(frozen=True, slots=True)
class HeldPrologueV1:
    """DRAG_FRAME_PROLOGUE_HELD_V1: пролог шага кадра (`inputs` полного пути), который кадр держит после первого шага с попаданием памяти
    пролога: записи профиля пролога (`profile` - сборщик, который шаг продолжает копией), выгрузка сессии, экспорт запроса прошлого шага
    (`export`: полоса, план проверки байтов, индексы цепочек), входы стадии и попадание памяти пролога (`memo`, `StageInputsMemoV1.last_hit`).
    Шаг берёт его, пока поколение сессии то же (выгрузка, отказы проверки байтов и сброс ревизии его двигают) и память пролога держит ту же
    запись (`hit_again`); иначе пролог идёт полностью и снимается заново."""

    profile: object
    base_export: object
    export: object
    revision: str
    patch_ids: tuple
    request_id: str
    selected_by_domain: dict
    memo: tuple

    @property
    def staged(self) -> tuple:
        """Входы стадии пролога: `(ревизия, патчи, id запроса, выделенные рёбра по доменам)`."""

        return self.revision, self.patch_ids, self.request_id, self.selected_by_domain

    def at(self, alpha, plan):
        """Экспорт запроса шага: экспорт прошлого шага под alpha полосы `alpha` и планом проверки байтов `plan` (`at_band_alpha`)."""

        return self.export.at_band_alpha(alpha, plan)


def forget_drag_frame(controller) -> None:
    controller.drag_frame = None


def note_frame_declined(profile, reason: str) -> None:
    """Отказ кадра - счётчик полного пути по имени (пустая причина - кадра не было)."""

    if reason:
        profile.add_counter(COUNTER_DECLINED + reason, 1)


def drag_frame_production(controller, laws: DragLawsV1, inputs, alpha, source_name, before: tuple, pool, defer_byte_check):
    """`(ProductionRunV1 кадра, "")` либо `(None, причина отказа)`; без кадра - `(None, "")`. Отмена прогона - `ProductionCancelled`.

    `inputs(profile)` - пролог прогона (`run_production`), `before` - `(начало прогона, сборки до него, ленивые распаковки до него)`."""

    from .envelope_production_result import ProductionCancelled
    from .envelope_scan_memo import request_alpha

    frame = getattr(controller, "drag_frame", None)
    if frame is None or not frame_enabled():
        return None, ""
    if controller.generation != frame.generation:
        return None, SESSION_MOVED
    if not frame.laws.same(laws):
        return None, LAWS_MOVED
    if request_alpha(alpha) is None:
        return None, WIDTH_UNREAD
    if str(float(alpha)) in frame.cached_widths:
        return None, RESULT_CACHED
    try:
        return _fast(controller, frame, inputs, source_name, before, pool, defer_byte_check), ""
    except _Declined as declined:
        return None, declined.reason
    except ProductionCancelled:
        raise
    except Exception as exc:  # noqa: BLE001 - дефект кадра не роняет шаг: полный путь, по имени
        print(f"[CFTUV][DragFrame] {RAISED}: {type(exc).__name__}: {str(exc)[:200]}; the frame takes the full path", flush=True)
        return None, RAISED


def _fast(controller, frame: DragFrameCaptureV1, inputs, source_name, before: tuple, pool, defer_byte_check):
    from .envelope_debug_profile import EnvelopeDebugProfileBuilderV1
    from .envelope_production_export import _domain_results, _production_run, _start_byte_check
    from .envelope_production_result import PRODUCTION_BUILD_KIND, PRODUCTION_SCAN_RECORDS_REUSED
    from .envelope_production_scan import _check_cancel, _Scan
    from .envelope_snap_retry import retry_snap_lottery
    from .envelope_tick_domain import tick_route

    module = _native()
    if module is None:
        raise _Declined(NATIVE_UNAVAILABLE)
    run = _held_inputs(controller, frame, inputs)
    if run is None:
        profile = EnvelopeDebugProfileBuilderV1(source_name, PRODUCTION_BUILD_KIND)
        run, base_export = inputs(profile)
        if (
            base_export is not frame.base_export
            or run.served
            or run.skipped
            or run.revision != frame.revision
            or run.request_id != frame.request_id
            or run.patch_ids != frame.patch_ids
            or not (run.selected_by_domain is frame.selected_by_domain or run.selected_by_domain == frame.selected_by_domain)
        ):
            raise _Declined(INPUTS_MOVED)
        _hold_prologue(controller, frame, run, base_export)
    profile = run.profile
    if tick_route(run):
        raise _Declined(ROUTE_REFERENCE)
    entries = frame.entries
    if frame.failures:
        # отказ входа может зависеть от ширины (досягаемость полосы): его скан - тот же `_Scan.entry`, что у полного пути
        scan = _Scan(run)
        entries = list(entries)
        for position, patch_id in frame.failures:
            entry = scan.entry(patch_id)
            if entry is None or entry.failure is None:
                raise _Declined(FAILURE_MOVED)
            entries[position] = entry
        if controller.generation != frame.generation:
            raise _Declined(SESSION_MOVED)
    profile.add_counter(PRODUCTION_SCAN_RECORDS_REUSED, len(frame.steady))
    _check_cancel(run)
    with profile.measure("PRODUCTION_DOMAINS_WALL"):
        results, refused = _dispatch_main(controller, run, module, frame, entries, pool)
    results = retry_snap_lottery(
        run, entries, results, pool, scan=_retry_scan(frame, profile), dispatch=_retry_dispatch(controller, module, frame), collect=_domain_results,
        refused=refused,
    )
    profile.set_counter(COUNTER_FAST, 1)
    produced = _production_run(run, entries, results, False, *before, held=_held_tally(frame, run, entries))
    _start_byte_check(controller, run, pool, entries, defer_byte_check)
    return produced


def _held_inputs(controller, frame: DragFrameCaptureV1, inputs):
    """Прогон шага по прологу, который кадр держит (DRAG_FRAME_PROLOGUE_HELD_V1), либо `None` - пролог идёт полностью."""

    held = frame.held.get("prologue")
    if held is None or not controller.stage_inputs_memo.hit_again(held.memo):
        frame.held.pop("prologue", None)
        return None
    run, _base_export = inputs(held.profile.fork(), held)
    return run


def _hold_prologue(controller, frame: DragFrameCaptureV1, run, base_export) -> None:
    """Пролог шага, который попал в память пролога, - кадру: записи его профиля (до любой записи шага), экспорт и входы стадии."""

    memo = controller.stage_inputs_memo.last_hit
    if memo is None or run.topology_export.chart_band is None:
        return
    frame.held["prologue"] = HeldPrologueV1(
        run.profile.fork(), base_export, run.topology_export, run.revision, run.patch_ids, run.request_id, run.selected_by_domain, memo,
    )


def _held_tally(frame: DragFrameCaptureV1, run, entries) -> tuple:
    """`(EntryTallyV1 записей шага, selected_by_patch)` для `_production_run` (RUN_TALLY_NATIVE_V1): записи кадра без отказов входа между шагами
    те же объекты, их счёт сложен один раз; записи отказов входа шаг сканирует заново, их счёт - каждый шаг."""

    from .envelope_frame_tally import entry_tally
    from .envelope_production_export import selected_by_patch_of

    held = frame.held.get("tally")
    if held is None:
        failed = {position for position, _patch_id in frame.failures}
        steady = entry_tally([entry for position, entry in enumerate(frame.entries) if position not in failed])
        flags = iter(steady.computes)
        computes = tuple(False if position in failed else next(flags) for position in range(len(frame.entries)))
        held = frame.held["tally"] = (steady, computes, selected_by_patch_of(run, entries))
    steady, computes, selected_by_patch = held
    if not frame.failures:
        return steady, selected_by_patch
    scanned = entry_tally([entries[position] for position, _patch_id in frame.failures])
    if any(scanned.computes):
        patched = list(computes)
        for (position, _patch_id), flag in zip(frame.failures, scanned.computes):
            patched[position] = flag
        computes = tuple(patched)
    return steady.plus(scanned, computes), selected_by_patch


def _dispatch_main(controller, run, module, frame: DragFrameCaptureV1, entries, pool):
    """`_dispatch` устоявшегося кадра: `(результаты в порядке доменов, позиции непостроенных по возрастанию)`."""

    from .envelope_production_export import _host_refusal
    from .envelope_production_result import PLACEMENT_PARENT

    ticked, refused_at = _frame_tick(run, module, frame.native, {"placement": PLACEMENT_PARENT, "backend_record": frame.record}, None)
    steady = frame.steady
    refused = [steady[at] for at in refused_at]
    for at, position in zip(refused_at, refused):
        ticked[at] = _finished_refusal(controller, run, entries[position], ticked[at])
    if frame.failures:
        for position, _patch_id in frame.failures:  # по возрастанию позиций: вставка ставит отказ входа на его место в порядке доменов
            ticked.insert(position, _host_refusal(entries[position]))
        refused = sorted({*refused, *(position for position, _patch_id in frame.failures)})
    _pool_counters(run, pool)
    return ticked, refused


def _retry_scan(frame: DragFrameCaptureV1, profile):
    """Скан повтора лотереи по записям кадра (`_scan` повтора): домен, которого кадр не знает, - отказ кадра."""

    from .envelope_production_result import PRODUCTION_SCAN_RECORDS_REUSED

    def scan(retry):
        found = []
        for patch_id in retry.patch_ids:
            held = frame.retry.get(patch_id)
            if held is None:
                raise _Declined(RETRY_UNKNOWN)
            found.append(held[1])
        profile.add_counter(PRODUCTION_SCAN_RECORDS_REUSED, len(found))
        return found

    return scan


def _retry_dispatch(controller, module, frame: DragFrameCaptureV1):
    """`_dispatch` повтора лотереи по ручкам повтора кадра: результаты без записи бэкенда (её сливает `_domain_results`, как у полного пути)."""

    from .envelope_production_result import PLACEMENT_PARENT

    def dispatch(retry, ready, cold, pool):
        if cold or frame.retry_native is None:
            raise _Declined(RETRY_UNKNOWN)
        select = [frame.retry[item.patch_id][0] for item in ready]
        ticked, refused_at = _frame_tick(retry, module, frame.retry_native, {"placement": PLACEMENT_PARENT}, select)
        for at in refused_at:
            ticked[at] = _finished_refusal(controller, retry, ready[at], ticked[at])
        _pool_counters(retry, pool)
        return {item.domain_id: result for item, result in zip(ready, ticked)}, {}

    return dispatch


def _frame_tick(run, module, native, extras: dict, select):
    """Тик кадра (`tick_frame` и `_tick_batch` полного пути) одним вызовом: те же счётчики, тот же флаг отмены, та же метка ответов."""

    from .envelope_production_scan import _check_cancel
    from .envelope_tick_domain import (
        _PROPAGATED,
        _ROUTE_KEY,
        BATCH_WALL,
        COUNTER_ANSWERED,
        COUNTER_BATCH_CALLS,
        COUNTER_BATCH_DOMAINS,
        COUNTER_BATCH_THREADS,
        COUNTER_KEPT,
        _count,
        _linked_token,
        _stopped,
        counter_prefix,
        frame_route,
        lift_law,
        policy_decline,
        tick_threads,
    )

    _check_cancel(run)
    profile = run.profile
    run.tick_frame.pop(_ROUTE_KEY, None)  # a new frame decides its route anew
    if frame_route(run):
        raise _Declined(ROUTE_REFERENCE)
    if policy_decline(run.uv_policy_id, run.topology_law, run.decal_offset, profile):
        raise _Declined(POLICY_DECLINED)
    count = len(native) if select is None else len(select)
    started = time.perf_counter()
    try:
        threads = tick_threads(profile)
        _count(profile, COUNTER_BATCH_CALLS)
        _count(profile, COUNTER_BATCH_DOMAINS, count)
        profile.set_counter(COUNTER_BATCH_THREADS, threads)
        token = _linked_token(module, run)
        try:
            ticked, declined, refused_at, kept = native.tick(
                run.alpha_text, run.uv_policy_id, run.topology_law, lift_law(), run.decal_offset or "", _kinds(), extras,
                threads=threads, frame=module.TickFrameV1(run.frame_id), cancel=token, select=select,
            )
        except _PROPAGATED:
            raise
        except BaseException as exc:  # noqa: BLE001 - вызов целиком (паника вне записей, пул не поднялся): полный путь, по имени
            raise _Declined(BATCH_RAISED) from exc
        finally:
            unlink = None if token is None else getattr(run.cancel, "unlink", None)
            if unlink is not None:
                unlink(token)
        if _stopped(run):
            run.tick_frame.clear()
            _check_cancel(run)
        if declined:
            raise _Declined(DOMAIN_DECLINED)
        _count(profile, counter_prefix(run) + COUNTER_ANSWERED, count)
        if kept:
            _count(profile, COUNTER_KEPT, kept)
    finally:
        profile.add_timing(BATCH_WALL, time.perf_counter() - started)
    _check_cancel(run)  # `settle_dispatch`: the stopped pool handed back only what it did
    run.tick_frame.clear()  # L5 (`frame_settled`)
    return ticked, refused_at


def _finished_refusal(controller, run, entry, result):
    """`_finish_ready` отказа lean-тика домена на подготовке этой ревизии: как у полного пути (LEAN_REFUSAL_UNCACHED_V1), без записей в кэш
    результатов и хранилище (DRAG_FRAME_WRITES_NOTHING_V1), счётчик тот же; метки идентичностей подготовки из хранилища по содержимому, если
    она там есть."""

    from .envelope_production_export import PRODUCTION_LEAN_REFUSALS_UNCACHED
    from .envelope_production_result import OUTCOME_DOMAIN_RAISED

    if result.lean or result.outcome == OUTCOME_DOMAIN_RAISED:
        return result
    run.profile.add_counter(PRODUCTION_LEAN_REFUSALS_UNCACHED, 1)
    if result.labels is not None:
        return result
    held = controller.content_store.key_of(entry.prepared)
    return result if held is None else result.with_changes(labels=held[1].labeling)


def _pool_counters(run, pool) -> None:
    """Счётчики пула `settle_dispatch` прогона без задач (пул есть - нули накоплением, как у полного пути)."""

    if pool is None:
        return
    from .envelope_prepared_wire import record_wire_outcomes
    from .envelope_production_export import _record_transfer_counters
    from .envelope_queue_pool import _record_pool_counters

    _record_pool_counters(run.profile, None, "", 0, 0, 0, accumulate=True)
    _record_transfer_counters(run.profile, None)
    record_wire_outcomes(run.profile, ())


# ---- capture ----------------------------------------------------------------------------------------------------------------------------------

#: Счётчики полного прогона, при которых кадр не снимается: домен ушёл эталону, пакет не прошёл целиком, ответ не прочитан одним вызовом.
_NOT_STEADY_PREFIXES = (
    "TICK_DOMAIN_DECLINED_",
    "TICK_SNAP_RETRY_TICK_DOMAIN_DECLINED_",
    "TICK_DOMAIN_REFERENCE_STICKY",
    "TICK_SNAP_RETRY_TICK_DOMAIN_REFERENCE_STICKY",
    "TICK_ROUTE_REFERENCE_",
    "TICK_SNAP_RETRY_TICK_ROUTE_REFERENCE_",
    "TICK_BATCH_RAISED",
    "TICK_BATCH_UNAVAILABLE",
    "TICK_BATCH_SINGLE_TICKS",
    "TICK_SETTLE_RAISED",
)
_BUILDS = ("PRODUCTION_PREPARATION_BUILDS", "PRODUCTION_PATCH_METRIC_BUILDS", "PRODUCTION_DOMAIN_GEOMETRY_BUILDS", "PRODUCTION_COLD_FILL")


def capture_drag_frame(controller, run, base_export, laws: DragLawsV1, entries, seen, produced) -> None:
    """Кадр по итогу полного lean-прогона (`controller.drag_frame`), если прогон устоявшийся: каждый посчитанный домен взят из записи сборки на
    подготовке из кэша сессии и отвечен тиком, ничего не строилось. Иначе кадра нет (его уже снял `forget_drag_frame`)."""

    from .envelope_production_export import _run_counters
    from .envelope_tick_domain import COUNTER_ANSWERED, COUNTER_SNAP_RETRY, tick_route

    if not run.lean or run.served or run.skipped or not frame_enabled():
        return
    module = _native()
    if module is None or tick_route(run):
        return
    generation = controller.generation  # до сверки: запись после неё сдвинет поколение, и кадр не возьмётся
    counters = _run_counters(produced.profile)
    if any(counters.get(name) for name in _BUILDS) or any(name.startswith(_NOT_STEADY_PREFIXES) for name in counters):
        return
    records = run.scan_records.get("records")
    if records is None:
        return
    plain = run.topology_export.without_chart_band()
    empty = _empty_record(run)
    failures, steady, handles, prep_keys, content_keys = [], [], [], set(), set()
    for position, entry in enumerate(entries):
        if entry.failure is not None:
            failures.append((position, entry.patch_id))
            continue
        held = _steady(controller, run, records, plain, entry)
        if held is None or entry.result_key[1] != run.alpha_text or entry.export_record != empty:
            return
        steady.append(position)
        handles.append(held[0])
        prep_keys.add(held[1])
        if held[2] is not None:
            content_keys.add(held[2])
    if not steady or counters.get(COUNTER_ANSWERED, 0) != len(steady):
        return
    retried = [entry for _retry, retry_entries in seen for entry in retry_entries]
    if counters.get(COUNTER_SNAP_RETRY + COUNTER_ANSWERED, 0) != len(retried):
        return
    retry, retry_native = _capture_retry(controller, run, module, retried, prep_keys, content_keys)
    controller.drag_frame = DragFrameCaptureV1(
        generation=generation,
        laws=laws,
        base_export=base_export,
        revision=run.revision,
        patch_ids=run.patch_ids,
        request_id=run.request_id,
        selected_by_domain=run.selected_by_domain,
        entries=tuple(_slim(entry) if entry.failure is None else entry for entry in entries),
        failures=tuple(failures),
        steady=tuple(steady),
        native=module.DragFrameV1(handles, [int(entries[position].patch_id) for position in steady], [entries[position].domain_id for position in steady]),
        record=empty,
        retry=retry,
        retry_native=retry_native,
        cached_widths=_cached_widths(controller, run, entries[steady[0]].result_key[2:], prep_keys, content_keys),
    )


def _slim(entry):
    """DRAG_FRAME_ENTRIES_SLIM_V1: запись домена кадра без входа выгрузки (снапшот и запрос ширины снятия) и входов, построенных родителем:
    шаги кадра их не читают (подготовка, идентичности и флаги записи - те же), а кадр держал бы запросы тысячи доменов до следующего полного
    пути."""

    if entry.inputs is None and not entry.built_inputs:
        return entry
    return replace(entry, inputs=None, built_inputs=[])


def _steady(controller, run, records, plain, entry):
    """`(ручка тика, ключ подготовки, ключ содержимого | None)` домена, которого следующий скан отдаст тем же путём (`_Scan._reused`: запись
    сборки при том же снапшоте, подготовка из кэша, ни привязки к готовому результату, ни выгрузки), с открытой ручкой; иначе `None`."""

    if (
        entry.prepared is None
        or entry.cached is not None
        or entry.carried is not None
        or entry.rebased
        or entry.labeling is not None
        or entry.reuse
        or entry.content_key is not None
        or entry.result_key is None
    ):
        return None
    record = records.get(entry.patch_id)
    if record is None or record.selected != entry.selected or entry.result_key[0] != record.prep_key:
        return None
    return _held(controller, run, plain, record, entry.patch_id, entry.prepared)


def _held(controller, run, plain, record, patch_id, prepared):
    from .envelope_tick_domain import tick_side

    if controller.peek_conveyor_item_by_key(record.prep_key) is not prepared:
        return None
    snapshot = controller.peek_domain_snapshot(plain, patch_id)
    if snapshot is None or record.snapshot is not snapshot:
        return None
    side = tick_side(run, prepared)
    handle = side.handle
    if handle is None or side.declined:
        return None
    return handle, record.prep_key, None if record.binding is None else controller.content_binding(record.binding)


def _capture_retry(controller, run, module, retried, prep_keys: set, content_keys: set):
    """`({патч: (позиция, запись домена повтора)}, ручки повтора | None)`: домены повтора лотереи, которые повтор уже видел за эту ревизию и
    которые его скан отдал бы из записей сборки с открытой ручкой (как основные домены кадра)."""

    from .envelope_production_scan import _DomainEntryV1
    from .envelope_scan_memo import patch_domain_id, scan_key
    from .envelope_snap_retry import retry_run

    patches = frozenset({*controller.drag_frame_retry_patches, *(int(entry.patch_id) for entry in retried)})
    controller.drag_frame_retry_patches = patches
    if not patches:
        return {}, None
    retry = retry_run(run, sorted(patches))
    key = scan_key(retry)
    records = None if key is None else controller.scan_memo.peek(key)
    if not records:
        return {}, None
    record = _empty_record(retry)
    plain = retry.topology_export.without_chart_band()
    found, handles, patch_ids, domain_ids = {}, [], [], []
    for patch_id in sorted(patches):
        domain_id = patch_domain_id(run.revision, patch_id)
        selected = run.selected_by_domain.get(domain_id)
        held_record = records.get(patch_id)
        if selected is None or held_record is None or held_record.selected != frozenset(selected) or controller.byte_check_refusal(domain_id) is not None:
            continue
        prepared = controller.peek_conveyor_item_by_key(held_record.prep_key)
        held = None if prepared is None else _held(controller, retry, plain, held_record, patch_id, prepared)
        if held is None:
            continue
        entry = _DomainEntryV1(patch_id, domain_id, held_record.selected, prepared=prepared)
        entry.export_records.append(record)
        found[patch_id] = (len(handles), entry)
        handles.append(held[0])
        patch_ids.append(patch_id)
        domain_ids.append(domain_id)
        prep_keys.add(held[1])
        if held[2] is not None:
            content_keys.add(held[2])
    if not found:
        return {}, None
    return found, module.DragFrameV1(handles, patch_ids, domain_ids)


def _empty_record(run):
    """Запись бэкенда пустого блока порядков прогона - та, что `_Scan._reused` берёт раз на обход и ставит каждому домену из записи сборки."""

    from .envelope_kernel_backend import entered_backend, ledger_record
    from .envelope_request_export import _load_kernel

    _load_kernel(sympy_module=False)
    with entered_backend(run.backend, run.skeleton_backend, run.embedding_backend, density_backend=run.density_backend) as ledger:
        return ledger_record(ledger)


def _cached_widths(controller, run, tail: tuple, prep_keys: set, content_keys: set) -> frozenset:
    """Ширины, под которыми кэш результатов держит результат домена кадра - по ключу записи (`_entry_from_record`) либо по привязке к ключу
    содержимого (`_bound_entry`): на такой ширине скан полного пути отдал бы домен из кэша, и кадр её не берёт."""

    from .envelope_production_scan import _slot

    slot_tail = _slot(run)[1:]
    widths = set()
    for key in controller.production_result_keys():
        if type(key) is not tuple:
            continue
        if len(key) == 2 + len(tail) and key[2:] == tail and key[0] in prep_keys:
            widths.add(key[1])
        elif len(key) == 4 and key[0] == "content" and key[2] == run.revision and key[1] in content_keys and type(key[3]) is tuple and key[3][1:] == slot_tail:
            widths.add(key[3][0])
    return frozenset(widths)


__all__ = (
    "COUNTER_DECLINED",
    "COUNTER_FAST",
    "DRAG_FRAME_ENV",
    "DRAG_FRAME_SCHEMA",
    "DragFrameCaptureV1",
    "DragLawsV1",
    "capture_drag_frame",
    "drag_frame_production",
    "drag_laws",
    "forget_drag_frame",
    "frame_enabled",
    "note_frame_declined",
)
