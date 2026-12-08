"""TICK_DOMAIN_NATIVE_V1: шим тика домена - lean-тик одной ширины ОДНИМ вызовом Rust по проводу подготовки, иначе весь домен считает эталон.

ЗАЧЕМ. Тик домена на перетаскивании (`produce_domain(lean=True)`) - это ~22 перехода Python-Rust и ~2 с склейки под GIL на `cover.008`. Нативный
тик (`cftuv_native.tick_domain_open_v1`, крейт `cftuv-tick`) читает провод подготовки (PREPARED_DOMAIN_WIRE_V1) без Python и отвечает байтами
TICK_BUFFERS_V1, которые `decode_tick_buffers` превращает в тот же lean-результат. Приёмка - проекция продукта (NATIVE_PATH_PRODUCT_CONTRACT_V1,
`tools/native_tick_gate.py`), а не равенство байтов эталону.

ОТКАЗ ЛИПКИЙ. Отказ тика (`DECLINED:<вид>:<причина>`) отдаёт эталону ВЕСЬ домен, и тиковая сторона домена (`DomainTickV1`) его помнит: следующие
ширины того же домена считает эталон без захода в Rust. Отказ после ширины, на которую тик ответил, - ОДНОСТОРОННИЙ переход домена к эталону
(`AT_WIDTH:<причина>`, его называет расширение); обратного перехода нет. Закон прогона, которого тик не переносит (`UV_UNIFORM_TRIM_FAN_V1`,
отладочный без UV, контекст UV), и ширина либо смещение, которые тик не читает (`RUN:`), отказываются на этом вызове по имени и не запоминаются:
они свойство прогона, а не домена. Провода нет либо нет расширения, паника либо исключение расширения (`TICK_DOMAIN_PANIC`, `TICK_DOMAIN_RAISED`;
`KeyboardInterrupt` и `SystemExit` идут дальше), ответ, который не читается, - тоже названные липкие отказы.

СОСТОЯНИЕ ДОМЕНА, НЕ РУЧКИ. Тиковая сторона живёт столько же, сколько подготовка в сессии, и не зависит от разворота ручки: ручка
(`LazyPreparationV1.tick`) отдаёт её живому объекту при развороте (`live_preparation` кладёт её в `PreparationBlobsV1` рядом с пиклом), поэтому
домен, на который тик отвечал, не перескакивает к эталону молча, когда родитель развернул его подготовку.

СЧЁТ. Каждый тик домена считается одним счётчиком по имени: `TICK_DOMAIN_ANSWERED` (ответил тик), `TICK_DOMAIN_DECLINED_<причина>` (отказ этого
вызова, имя причины до первого `: `), `TICK_DOMAIN_REFERENCE_STICKY` (домен уже у эталона, Rust не звали).

ВКЛЮЧЕНИЕ. Продукт по умолчанию считает эталоном (`CFTUV_TICK_DOMAIN` не `1`): путь включится по умолчанию, когда ворота на обоих корпусах
дадут ноль отказов. Кто ответил (`NATIVE` либо `DECLINED:<причина>`) шим возвращает рядом с результатом (`ticked`); сам результат - тот же тип,
что у эталона.

КАДР ОДНИМ ВЫЗОВОМ (TICK_BATCH_THREADS_V1, THREAD-1a). Под `CFTUV_TICK_DOMAIN=1` lean-кадр перетаскивания (`_dispatch`) решает тик ВСЕХ своих
доменов на готовой подготовке до пула: домены, чья тиковая сторона жива, идут ОДНИМ вызовом `tick_batch_v1` (потоки Rust без GIL, их число -
`CFTUV_TICK_THREADS`, по умолчанию физические ядра, `1` - по порядку в вызывающем потоке); отвеченные тиком домены пулу не уходят, остальные
(отказ этого кадра, липкий отказ, переразметка, нет провода) идут прежним путём - пул либо эталон родителя. Решение кадра лежит в прогоне
(`run.tick_frame`), и `parent_tick` берёт его, не спрашивая тик второй раз: каждый lean-домен кадра считается ОДНИМ счётчиком по имени, кто бы его
потом ни досчитал. Вызов пакета, который упал целиком, - названный липкий отказ каждого его домена (`TICK_BATCH_RAISED` на кадр).
"""

from __future__ import annotations

import functools
import os
import re
import time

#: Версия входа расширения (`TICK_DOMAIN_SCHEMA` модуля `cftuv_native`), под которую написан шим.
TICK_DOMAIN_SCHEMA = 1
#: Переменная окружения процесса: `1` - lean-тик домена с проводом идёт через нативный тик.
TICK_DOMAIN_ENV = "CFTUV_TICK_DOMAIN"
NATIVE = "NATIVE"
DECLINED = "DECLINED:"
#: Причины отказа, которые называет шим (остальные называет расширение: `INPUT:PREPARED_WIRE_*`, `UNSUPPORTED:*`, `INTERNAL:*`, `AT_WIDTH:*`, `RUN:*`).
NO_WIRE = "INPUT:PREPARED_WIRE_MISSING"
NO_EXTENSION = "INPUT:TICK_DOMAIN_NATIVE_UNAVAILABLE"
#: Ответ тика, который не читается как TICK_BUFFERS_V1 (`TickBuffersUnsupported`): дефект порта, домен уходит эталону.
UNREADABLE = "INTERNAL:TICK_BUFFERS_UNREADABLE"
#: Паника Rust (`pyo3_runtime.PanicException` - `BaseException`) либо исключение вызова расширения: дефект порта, домен уходит эталону.
PANIC = "INTERNAL:TICK_DOMAIN_PANIC"
RAISED = "INTERNAL:TICK_DOMAIN_RAISED"
#: Домен с переразметкой (`item.labeling`, CONTENT_LEAN_RELABEL_V1): ответ тика несёт идентичности хоста провода, а перенос на новые
#: (`RelabelV1`) у шима не написан - домен до конца сеанса подготовки у эталона, отказ липкий и от ширины не зависит.
RELABEL_NEEDED = "UNSUPPORTED:RELABEL_NEEDED"
#: Префикс отказа, который зависит от ширины: односторонний переход домена от тика к эталону.
AT_WIDTH = "AT_WIDTH:"
#: Счётчики прогона, по одному на тик домена.
COUNTER_ANSWERED = "TICK_DOMAIN_ANSWERED"
COUNTER_DECLINED = "TICK_DOMAIN_DECLINED_"
COUNTER_STICKY = "TICK_DOMAIN_REFERENCE_STICKY"
#: Исключения, которые шим не превращает в отказ домена: их ждёт тот, кто остановил процесс.
_PROPAGATED = (KeyboardInterrupt, SystemExit, GeneratorExit)


def tick_enabled() -> bool:
    """Нативный тик домена включён в этом процессе (`CFTUV_TICK_DOMAIN=1`)."""

    return os.environ.get(TICK_DOMAIN_ENV, "") == "1"


def _module():
    from cftuv_envelope.backend import _native

    module, _ = _native()
    return module if getattr(module, "TICK_DOMAIN_SCHEMA", None) == TICK_DOMAIN_SCHEMA else None


def tick_available() -> bool:
    """Установленное расширение несёт нативный тик этой версии."""

    return _module() is not None


def counter_of(reason: str) -> str:
    """Счётчик отказа этого вызова: `TICK_DOMAIN_DECLINED_` и имя причины до первого `: ` (вид и имя через `_`, без свободного текста)."""

    name = re.sub(r"[^A-Z0-9_]", "_", reason.split(": ", 1)[0].upper())[:96]
    return COUNTER_DECLINED + name


class DomainTickV1:
    """Тиковая сторона ОДНОЙ подготовки: провод, нативная ручка (открывается на первом тике), запомненный отказ и число ответов тика."""

    __slots__ = ("wire", "handle", "declined", "answered")

    def __init__(self, wire: bytes | None) -> None:
        self.wire = wire
        self.handle = None
        #: Запомненный отказ (`<вид>:<причина>`); пусто, пока домен у тика.
        self.declined = ""
        #: Ширины, на которые ответил тик.
        self.answered = 0

    def _failed(self, exc: BaseException) -> str:
        """Паника либо исключение расширения: липкий названный отказ (`KeyboardInterrupt`, `SystemExit` сюда не попадают)."""

        name = PANIC if not isinstance(exc, Exception) else RAISED
        self.declined = f"{name}: {type(exc).__name__}: {str(exc)[:200]}"
        return self.declined

    def _open(self):
        if self.handle is None and not self.declined:
            module = None if self.wire is None else _module()
            if self.wire is None:
                self.declined = NO_WIRE
            elif module is None:
                self.declined = NO_EXTENSION
            else:
                try:
                    self.handle = module.tick_domain_open_v1(self.wire)
                    self.declined = self.handle.declined
                except _PROPAGATED:
                    raise
                except BaseException as exc:  # noqa: BLE001 - паника Rust - BaseException: дефект порта, домен уходит эталону по имени
                    self.handle = None
                    self._failed(exc)
        return None if self.declined else self.handle

    def tick(self, patch_id: int, domain_id: str, alpha_text: str, *, uv_policy_id: str, topology_law: str, decal_offset: str = "", uv_context=None):
        """`(lean-результат нативного тика, "")` либо `(None, причина)` - тогда домен считает эталон."""

        handle = self._open()
        if handle is None:
            return None, self.declined
        try:
            data, reason = handle.tick(alpha_text, uv_policy_id, topology_law, decal_offset or "", uv_context is not None)
            declined = handle.declined if data is None else ""
        except _PROPAGATED:
            raise
        except BaseException as exc:  # noqa: BLE001 - паника Rust - BaseException: дефект порта, домен уходит эталону по имени
            return None, self._failed(exc)
        return self.settle(data, reason, declined, patch_id, domain_id)

    def settle(self, data, reason: str, declined: str, patch_id: int, domain_id: str):
        """Ответ расширения на один тик (одиночный либо из пакета кадра): `(lean-результат, "")` либо `(None, причина)`; `declined` - отказ, который
        ручка запомнила после этого тика (пусто у отказа закона прогона)."""

        from .envelope_tick_buffers import TickBuffersUnsupported, decode_tick_buffers

        if data is None:
            self.declined = declined  # пусто у отказа закона прогона: он не запоминается
            return None, reason
        try:
            result = decode_tick_buffers(data, patch_id, domain_id)
        except TickBuffersUnsupported:
            self.declined = UNREADABLE
            return None, UNREADABLE
        except Exception as exc:  # noqa: BLE001 - нечитаемый ответ - дефект порта, не исключение прогона
            self.declined = f"{UNREADABLE}: {type(exc).__name__}: {str(exc)[:200]}"
            return None, self.declined
        self.answered += 1
        return result, ""


def ticked(holder: DomainTickV1, reference, patch_id: int, domain_id: str, alpha_text: str, *, uv_policy_id: str, topology_law: str,
           decal_offset: str = "", uv_context=None, profile=None) -> tuple:
    """Lean-тик домена: `(ответ нативного тика, NATIVE)` либо `(ответ эталона reference(), DECLINED:<причина>)`; один счётчик на тик - в `profile`."""

    kept = bool(holder.declined)
    result, reason = holder.tick(
        patch_id, domain_id, alpha_text, uv_policy_id=uv_policy_id, topology_law=topology_law, decal_offset=decal_offset, uv_context=uv_context,
    )
    if profile is not None:
        profile.add_counter(COUNTER_ANSWERED if result is not None else COUNTER_STICKY if kept else counter_of(reason), 1)
    if result is not None:
        return result, NATIVE
    return reference(), DECLINED + reason


def tick_side(run, holder):
    """Тиковая сторона подготовки домена: у ручки - её собственная (ставится на первом тике либо при развороте); у живого объекта - та, что
    ручка отдала ему при развороте (`preparation_blobs.tick_of`); у подготовки, которая ручкой не была, - сторона без провода (`NO_WIRE`)."""

    from .envelope_lazy_preparation import LazyPreparationV1

    if type(holder) is LazyPreparationV1:
        if holder.tick is None:
            holder.tick = DomainTickV1(holder.wire)
        return holder.tick
    blobs = getattr(run.controller, "preparation_blobs", None)
    side = None if blobs is None else blobs.tick_of(holder)
    return DomainTickV1(None) if side is None else side


def parent_tick(run, item, reference):
    """Домен, который считает родитель: lean-тик по проводу подготовки (без её разворота) под `CFTUV_TICK_DOMAIN=1`, иначе и при отказе - `reference()`.

    Шим живёт только здесь, в родителе. Воркер переносит домены из хранилища сам (`envelope_content_store._lean_moved`, склейка) и шима не
    зовёт; если шим когда-нибудь пойдёт в воркер, правило `RELABEL_NEEDED` идёт вместе с ним.
    """

    from .envelope_production_scan import lean_ready

    # the switch first: without it the parent's path is the reference's, untouched (nothing of the run is read)
    if not (tick_enabled() and lean_ready(run, item)):
        return reference()
    decided = getattr(run, "tick_frame", {}).get(item.domain_id)
    if decided is not None and decided[0] is item.prepared:
        # TICK_BATCH_THREADS_V1: the frame already ticked this domain and counted it; the tick is not asked twice
        return reference() if decided[1] is None else decided[1]
    side = tick_side(run, item.prepared)
    if item.labeling is not None and not side.declined:
        side.declined = RELABEL_NEEDED  # a native answer would keep the wire's host identities: never unmoved, sticky like any decline
        if run.profile is not None:
            run.profile.add_counter(counter_of(RELABEL_NEEDED), 1)
        return reference()
    return ticked(
        side, reference, item.patch_id, item.domain_id, run.alpha_text, uv_policy_id=run.uv_policy_id, topology_law=run.topology_law,
        decal_offset=run.decal_offset, uv_context=run.uv_context, profile=run.profile,
    )[0]


# ---- TICK_BATCH_THREADS_V1: the frame as one call ---------------------------------------------------------------------------------------------

#: Версия пакетного входа расширения (`TICK_BATCH_SCHEMA` модуля `cftuv_native`), под которую написан шим.
TICK_BATCH_SCHEMA = 1
#: Переменная окружения процесса: потоки пакетного тика кадра (целое `1..256`); пусто - физические ядра, `1` - по порядку в вызывающем потоке.
TICK_THREADS_ENV = "CFTUV_TICK_THREADS"
MAX_TICK_THREADS = 256
#: Счётчики кадра: вызовы пакета, домены в них, потоки, вызов, упавший целиком, расширение без пакета (домены тикаются по одному), нечитаемое
#: число потоков (взяты физические ядра); стена пакета - тайминг `TICK_BATCH_WALL`.
COUNTER_BATCH_CALLS = "TICK_BATCH_CALLS"
COUNTER_BATCH_DOMAINS = "TICK_BATCH_DOMAINS"
COUNTER_BATCH_THREADS = "TICK_BATCH_THREADS"
COUNTER_BATCH_RAISED = "TICK_BATCH_RAISED"
COUNTER_BATCH_UNAVAILABLE = "TICK_BATCH_UNAVAILABLE"
COUNTER_THREADS_UNREAD = "TICK_BATCH_THREADS_UNREAD"
BATCH_WALL = "TICK_BATCH_WALL"


def _batch_module():
    module = _module()
    return module if module is not None and getattr(module, "TICK_BATCH_SCHEMA", None) == TICK_BATCH_SCHEMA else None


@functools.lru_cache(maxsize=1)
def physical_cores() -> int:
    """Физические ядра машины (`GetLogicalProcessorInformationEx`), иначе логические процессоры; не больше `MAX_TICK_THREADS`."""

    from .envelope_pool_affinity import physical_core_masks

    cores = physical_core_masks()
    return max(1, min(MAX_TICK_THREADS, len(cores) if cores else (os.cpu_count() or 1)))


def tick_threads(profile=None) -> int:
    """Потоки пакетного тика: `CFTUV_TICK_THREADS` (`1..256`), иначе физические ядра; текст, который не читается, назван счётчиком."""

    text = os.environ.get(TICK_THREADS_ENV, "").strip()
    if text:
        value = int(text) if text.isdigit() else 0
        if 1 <= value <= MAX_TICK_THREADS:
            return value
        if profile is not None:
            profile.add_counter(COUNTER_THREADS_UNREAD, 1)
    return physical_cores()


def _decided(run, item, side, result, reason: str, kept: bool) -> None:
    """Решение кадра о домене: в прогон (`run.tick_frame`, `parent_tick` его берёт) и один счётчик по имени, как у `ticked`."""

    run.tick_frame[item.domain_id] = (item.prepared, result)
    if run.profile is not None:
        run.profile.add_counter(COUNTER_ANSWERED if result is not None else COUNTER_STICKY if kept else counter_of(reason), 1)


def tick_frame(run, ready) -> list:
    """TICK_BATCH_THREADS_V1: тик lean-кадра по всем доменам `ready` до пула; возвращает домены, которым нужен прежний путь (пул либо эталон).

    Без `CFTUV_TICK_DOMAIN=1` и у прогона не lean - `ready` как есть (ничего из прогона не читается). Иначе каждый lean-домен кадра решён здесь
    ровно один раз и посчитан: домены с живой тиковой стороной - одним вызовом `tick_batch_v1` (потоки - `tick_threads`), остальные - по
    правилам `parent_tick` (липкий отказ, переразметка, нет провода либо расширения). Отвеченные тиком домены из возврата убраны: их результат
    отдаёт `parent_tick` из решения кадра. Порядок `ready` сохранён.
    """

    from .envelope_production_scan import lean_ready

    if not (tick_enabled() and run.lean) or (run.cancel is not None and run.cancel.is_set()):
        return ready
    batch = []
    for item in ready:
        run.tick_frame.pop(item.domain_id, None)
        if not lean_ready(run, item):
            continue
        side = tick_side(run, item.prepared)
        if side.declined:
            _decided(run, item, side, None, side.declined, True)
        elif item.labeling is not None:
            side.declined = RELABEL_NEEDED  # as `parent_tick`: a native answer would keep the wire's host identities
            _decided(run, item, side, None, RELABEL_NEEDED, False)
        elif side._open() is None:
            _decided(run, item, side, None, side.declined, False)
        else:
            batch.append((item, side))
    if batch:
        _tick_batch(run, batch)
    answered = {item.domain_id for item, _side in batch if run.tick_frame[item.domain_id][1] is not None}
    return [item for item in ready if item.domain_id not in answered] if answered else ready


def _tick_batch(run, batch) -> None:
    """Один вызов `tick_batch_v1` на домены кадра с живой тиковой стороной; расширение без пакета - те же тики по одному."""

    profile = run.profile
    module = _batch_module()
    started = time.perf_counter()
    if module is None:
        profile.add_counter(COUNTER_BATCH_UNAVAILABLE, 1)
        for item, side in batch:
            result, reason = side.tick(
                item.patch_id, item.domain_id, run.alpha_text, uv_policy_id=run.uv_policy_id, topology_law=run.topology_law,
                decal_offset=run.decal_offset, uv_context=run.uv_context,
            )
            _decided(run, item, side, result, reason, False)
        return
    threads = tick_threads(profile)
    try:
        answers = module.tick_batch_v1(
            [side.handle for _item, side in batch], run.alpha_text, run.uv_policy_id, run.topology_law, run.decal_offset or "",
            run.uv_context is not None, threads,
        )
        if len(answers) != len(batch):
            raise RuntimeError(f"TICK_BATCH_ANSWERS: {len(answers)} answers for {len(batch)} domains")
        failure = None
    except _PROPAGATED:
        raise
    except BaseException as exc:  # noqa: BLE001 - паника либо исключение пакета: дефект порта, каждый его домен уходит эталону по имени
        answers, failure = None, exc
        profile.add_counter(COUNTER_BATCH_RAISED, 1)
    for index, (item, side) in enumerate(batch):
        if failure is not None:
            result, reason = None, side._failed(failure)
        else:
            data, reason, kept = answers[index]
            result, reason = side.settle(data, reason, kept, item.patch_id, item.domain_id)
        _decided(run, item, side, result, reason, False)
    profile.add_counter(COUNTER_BATCH_CALLS, 1)
    profile.add_counter(COUNTER_BATCH_DOMAINS, len(batch))
    profile.set_counter(COUNTER_BATCH_THREADS, threads)
    profile.add_timing(BATCH_WALL, time.perf_counter() - started)


__all__ = (
    "AT_WIDTH",
    "BATCH_WALL",
    "COUNTER_ANSWERED",
    "COUNTER_BATCH_CALLS",
    "COUNTER_BATCH_DOMAINS",
    "COUNTER_BATCH_RAISED",
    "COUNTER_BATCH_THREADS",
    "COUNTER_BATCH_UNAVAILABLE",
    "COUNTER_DECLINED",
    "COUNTER_STICKY",
    "COUNTER_THREADS_UNREAD",
    "DECLINED",
    "DomainTickV1",
    "MAX_TICK_THREADS",
    "NATIVE",
    "NO_EXTENSION",
    "NO_WIRE",
    "PANIC",
    "RAISED",
    "RELABEL_NEEDED",
    "TICK_BATCH_SCHEMA",
    "TICK_DOMAIN_ENV",
    "TICK_DOMAIN_SCHEMA",
    "TICK_THREADS_ENV",
    "UNREADABLE",
    "counter_of",
    "parent_tick",
    "physical_cores",
    "tick_available",
    "tick_enabled",
    "tick_frame",
    "tick_side",
    "tick_threads",
    "ticked",
)
