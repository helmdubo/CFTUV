"""TICK_DOMAIN_NATIVE_V1: шим тика домена - lean-тик одной ширины ОДНИМ вызовом Rust по проводу подготовки, иначе весь домен считает эталон.

ЗАЧЕМ. Тик домена на перетаскивании (`produce_domain(lean=True)`) - это ~22 перехода Python-Rust и ~2 с склейки под GIL на `cover.008`. Нативный
тик (`cftuv_native.tick_domain_open_v1`, крейт `cftuv-tick`) читает провод подготовки (PREPARED_DOMAIN_WIRE_V1) без Python и отвечает байтами
TICK_BUFFERS_V1, которые `decode_tick_buffers` превращает в тот же lean-результат. Приёмка - проекция продукта (NATIVE_PATH_PRODUCT_CONTRACT_V1,
`tools/native_tick_gate.py`), а не равенство байтов эталону.

ОТКАЗ ЛИПКИЙ. Отказ тика (`DECLINED:<вид>:<причина>`) отдаёт эталону ВЕСЬ домен, и тиковая сторона домена (`DomainTickV1`) его помнит: следующие
ширины того же домена считает эталон без захода в Rust. Отказ после ширины, на которую тик ответил, - ОДНОСТОРОННИЙ переход домена к эталону
(`AT_WIDTH:<причина>`, его называет расширение); обратного перехода нет. Закон прогона, которого тик не переносит (отладочный без UV,
`UNSUPPORTED:<политика>`; закон подъёма near-planar не продукта, `UNSUPPORTED:LIFT_LAW:<закон>`, `lift_law`), и ширина либо смещение,
которые тик не читает (`RUN:`), отказываются на этом вызове по имени и не запоминаются: они свойство прогона, а не домена. Провода нет
либо нет расширения, паника либо исключение расширения (`TICK_DOMAIN_PANIC`, `TICK_DOMAIN_RAISED`; `KeyboardInterrupt` и `SystemExit` идут
дальше), ответ, который не читается, - тоже названные липкие отказы.

СОСТОЯНИЕ ДОМЕНА, НЕ РУЧКИ. Тиковая сторона живёт столько же, сколько подготовка в сессии, и не зависит от разворота ручки: ручка
(`LazyPreparationV1.tick`) отдаёт её живому объекту при развороте (`live_preparation` кладёт её в `PreparationBlobsV1` рядом с пиклом), поэтому
домен, на который тик отвечал, не перескакивает к эталону молча, когда родитель развернул его подготовку.

СЧЁТ. Каждый тик домена считается одним счётчиком по имени: `TICK_DOMAIN_ANSWERED` (ответил тик), `TICK_DOMAIN_DECLINED_<причина>` (отказ этого
вызова, имя причины до первого `: `), `TICK_DOMAIN_REFERENCE_STICKY` (домен уже у эталона, Rust не звали). У прогона повтора лотереи привязки те же
счётчики - под префиксом `TICK_SNAP_RETRY_` (`counter_prefix`): его домены уже посчитаны своим прогоном. Маршрут решается один раз на кадр
(`frame_route`, `TICK_ROUTE_DECIDED`). Вид ответа, названный другим патчем, чем домен, - липкий отказ `INPUT:TICK_PATCH_MISMATCH`
(TICK_PATCH_CHECKED_V1).

ВКЛЮЧЕНИЕ (TICK_DOMAIN_NATIVE_DEFAULT_V1). Продукт тикает нативно по умолчанию: порядок выводит `envelope_kernel_backend.tick_domain_order` из
главного переключателя прогона (`run.backend`): `NATIVE` - нативный тик, `PYTHON` - эталон; крюк A/B и тестов `CFTUV_TICK_DOMAIN` (`0` изолирует, `1`
подтверждает) не поднимает тик над `PYTHON`. Расширения с тиком этой версии нет - эталон по имени прогона (`NATIVE_UNAVAILABLE`), провода и стороны
не трогаются. Маршрут называет `tick_route`; lean-домены кадра, которые тик не спрашивал, считаются `TICK_ROUTE_REFERENCE_<почему>`, строка панели
называет маршрут (`envelope_production_report`). Эталон тика (замыкания функций ядра и хоста, которые зеркалит `cftuv-tick`, и вердикты операций,
чей Rust крейт связывает) закреплён (`cftuv_native.tick_pin`): ушедший от пина эталон - отказ прогона по имени (`UNSUPPORTED:TICK_PORT_STALE:
<операция>: <статус>`), а не тихое расхождение. Кто ответил
(`NATIVE` либо `DECLINED:<причина>`) шим возвращает рядом с результатом (`ticked`); сам результат - тот же тип, что у эталона.

КАДР ОДНИМ ВЫЗОВОМ (TICK_BATCH_THREADS_V1, THREAD-1a). На нативном маршруте lean-кадр перетаскивания (`_dispatch`) решает тик ВСЕХ своих
доменов на готовой подготовке до пула: домены, чья тиковая сторона жива, идут ОДНИМ вызовом `tick_batch_v1` (потоки Rust без GIL, их число -
`CFTUV_TICK_THREADS`, по умолчанию физические ядра, `1` - по порядку в вызывающем потоке); отвеченные тиком домены пулу не уходят, остальные
(отказ этого кадра, липкий отказ, переразметка, нет провода) идут прежним путём - пул либо эталон родителя. Решение кадра лежит в прогоне
(`run.tick_frame`), и `parent_tick` берёт его, не спрашивая тик второй раз: каждый lean-домен кадра считается ОДНИМ счётчиком по имени, кто бы его
потом ни досчитал (решения снимаются, когда диспетчеризация кадра закончилась, `frame_settled`).

ПРАВКИ РЕВЬЮ (THREAD-1a2). Вызов пакета, который упал целиком, - не отказ ни одного домена: кадр досчитывают одиночные тики (`TICK_BATCH_RAISED`,
`TICK_BATCH_SINGLE_TICKS`). Отмена прогона (`CancelOrderV1`, флаг `TickCancelV1` читают потоки Rust без GIL) останавливает записи, которые ещё не
начались: `RUN:CANCELLED` - отказ этого вызова, ручки не тронуты, счётчики - в прогон, который спросил. Сторона меняется под своим замком, отказ
стороны не стирается. Запомненный отказ отпускает ручку и провод; закон прогона, которого тик не переносит, отказывается до открытия любой ручки.
Провода кадра открывает сам пакет на своих потоках (стена `TICK_BATCH_WALL` включает открытие).

THREAD-1a3. Ответ (и отказ) ручки, которую сторона не приняла, - два пересекающихся пакета на одной стороне - выброшен: сторону не трогает и
ответом не считается (`RUN:TICK_SIDE_STALE_ANSWER`, домен этого вызова идёт прежним путём). Одиночные тики вместо пакета останавливаются между
доменами, как пакет (`RUN:CANCELLED`). Ответ пакета, который не разбирается, - отказ вызова целиком (`TICK_BATCH_RAISED`). Заказ остановки без
связи с флагом (простой `threading.Event`) и вопрос о законе прогона, который поднял исключение, названы счётчиками.

ОТВЕТЫ КАДРА В RUST (TICK_ANSWERS_KEPT_V1, THREAD-1b 1b-2). Пакет кадра получает кадр (`TickFrameV1`: только номер прогона; ширину и законы метки
ответа пакет берёт из СВОИХ аргументов, TICK_ANSWER_STALE_NAMED_V1) и отвечает хранимыми ответами (`TickAnswerV1`: байты тика перенесены, не
скопированы, вид отделён от головы там, где ответ сохранён). Результат домена - тонкий (`thin_result`): поля читает Rust одним вызовом из головы и
отпускает её, вида байтами нет, вид в ответе читают на месте сборка кадра и перекладка составного образца, сверяя метку с кадром (`frame_laws`).
Ответ другой ширины, других законов либо другого кадра - `TICK_ANSWER_STALE`: кадр с ним отказан по имени (`TickAnswerStale`, журнал
`STALE_ANSWERS`), такой ответ никогда не собирается и не уходит в откат. `decode_tick_buffers` на пути кадра не зовётся. Одиночный тик (откат
пакета, ворота `tools/native_tick_gate.py`) по-прежнему отвечает байтами и разбирается питоном. Каждый тонкий результат держит только СВОЙ ответ.
"""

from __future__ import annotations

import functools
import itertools
import os
from array import array
import re
import threading
import time

from .envelope_kernel_backend import DEFAULT_KERNEL_BACKEND, TICK_DOMAIN_ENVIRONMENT, tick_domain_order
from .envelope_view_bytes import TICK_ANSWER_FIELD

#: Версия входа расширения (`TICK_DOMAIN_SCHEMA` модуля `cftuv_native`), под которую написан шим: 2 - прогон передаёт закон подъёма near-planar
#: (`lift_law` после `topology_law`).
TICK_DOMAIN_SCHEMA = 2
#: Крюк A/B и тестов (`envelope_kernel_backend.TICK_DOMAIN_ENVIRONMENT`): `0` - эталон, `1` - нативный тик, пусто - главный переключатель.
TICK_DOMAIN_ENV = TICK_DOMAIN_ENVIRONMENT
#: TICK_DOMAIN_NATIVE_DEFAULT_V1: почему lean-кадр тикает эталон (кроме порядка `tick_domain_order`): нет расширения с тиком этой версии.
ROUTE_NATIVE_UNAVAILABLE = "NATIVE_UNAVAILABLE"
#: Счётчик прогона на lean-домен кадра, который тик не спрашивал, по имени маршрута (`tick_route`).
COUNTER_ROUTE_REFERENCE = "TICK_ROUTE_REFERENCE_"
NATIVE = "NATIVE"
DECLINED = "DECLINED:"
#: Причины отказа, которые называет шим (остальные называет расширение: `INPUT:PREPARED_WIRE_*`, `UNSUPPORTED:*`, `INTERNAL:*`, `AT_WIDTH:*`, `RUN:*`).
NO_WIRE = "INPUT:PREPARED_WIRE_MISSING"
NO_EXTENSION = "INPUT:TICK_DOMAIN_NATIVE_UNAVAILABLE"
#: Подготовка, которую посчитал родитель и которой провода нет (PARENT_PREPARED_WIRE_V1): писатель отказал по имени (оно после `: `) либо стороны
#: у подготовки нет вовсе. Отказ липкий и от ширины не зависит.
PARENT_NO_WIRE = "UNSUPPORTED:PARENT_PREPARED_NO_WIRE"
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
#: Ответ ручки, которую сторона не приняла (N1: другой пакет либо тик успел поставить свою ручку или отказ): отказ этого вызова, сторону не
#: трогает; счётчик - `counter_of(STALE_ANSWER)`.
STALE_ANSWER = "RUN:TICK_SIDE_STALE_ANSWER"
#: Вопрос о законе прогона заранее поднял исключение (N5): решает ручка после открытия, как без вопроса.
COUNTER_POLICY_RAISED = "TICK_POLICY_DECLINE_RAISED"
#: Отказ прогона: эталон закона станций цепей, который связывает тик, ушёл от утверждённых пинов (TICK_STATION_PIN_CHECKED_V1).
STATION_PIN = "UNSUPPORTED:CHAIN_STATION_PIN"
#: Отказ прогона: эталон, от которого зависит ответ тика, ушёл от пина `cftuv_native.tick_pin` (TICK_DOMAIN_PINNED_V1, TICK_PIN_CLOSURE_V1,
#: TICK_PIN_LINKED_V1); после `: ` - какая операция и её статус.
TICK_PORT_STALE = "UNSUPPORTED:TICK_PORT_STALE"
#: TICK_PATCH_CHECKED_V1: вид ответа тика назван другим патчем, чем домен, за который тик спрошен (patch_id заголовка VIEW_BYTES_V1 выводит тик
#: из `owner_patch_id` провода). Липкий отказ: провод стороны - не провод этого домена. Ответ-отказ вида не несёт, сверять нечего.
PATCH_MISMATCH = "INPUT:TICK_PATCH_MISMATCH"
#: Счётчик: маршрут тика решён (`tick_route`) - один раз на кадр (`tick_frame`; `parent_tick` берёт решение кадра, n2).
COUNTER_ROUTE_DECIDED = "TICK_ROUTE_DECIDED"
#: Префикс счётчиков тика прогона повтора лотереи привязки (`envelope_snap_retry`: тот же конвейер на экспорте с законом масштаба): его домены уже
#: посчитаны своим прогоном, и панель называет их ответы отдельно (`TICK_SNAP_RETRY_TICK_DOMAIN_ANSWERED`, n1).
COUNTER_SNAP_RETRY = "TICK_SNAP_RETRY_"
#: Исключения, которые шим не превращает в отказ домена: их ждёт тот, кто остановил процесс.
_PROPAGATED = (KeyboardInterrupt, SystemExit, GeneratorExit)


def tick_route(run) -> str:
    """Маршрут lean-тика прогона (TICK_DOMAIN_NATIVE_DEFAULT_V1): пусто - нативный тик; иначе почему эталон: `KERNEL_BACKEND_PYTHON` (главный
    переключатель прогона), `ENVIRONMENT` (крюк `CFTUV_TICK_DOMAIN` изолирует), `NATIVE_UNAVAILABLE` (нет расширения с тиком этой версии)."""

    _order, why = tick_domain_order(getattr(run, "backend", None) or DEFAULT_KERNEL_BACKEND)
    if why:
        return why
    return "" if _module() is not None else ROUTE_NATIVE_UNAVAILABLE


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


def _failure(exc: BaseException) -> str:
    """Имя паники либо исключения расширения (`KeyboardInterrupt`, `SystemExit` сюда не попадают)."""

    return f"{PANIC if not isinstance(exc, Exception) else RAISED}: {type(exc).__name__}: {str(exc)[:200]}"


def _count(profile, name: str, value: int = 1) -> None:
    if profile is not None:
        profile.add_counter(name, value)


def counter_prefix(run) -> str:
    """Префикс счётчиков тика прогона: `TICK_SNAP_RETRY_` у повтора лотереи привязки (экспорт под законом `PLANE_PRESERVING_V1`), иначе пусто."""

    from .envelope_topology_export import GRID_SCALE_LAW_PLANE_PRESERVING

    return COUNTER_SNAP_RETRY if getattr(run, "grid_scale_law", None) == GRID_SCALE_LAW_PLANE_PRESERVING else ""


#: Ключ решения о маршруте в решениях кадра (`run.tick_frame`): не имя домена (имена доменов - строки).
_ROUTE_KEY = ("tick_route",)


def frame_route(run) -> str:
    """Маршрут lean-тика кадра (`tick_route`), решённый один раз на кадр: решение лежит в решениях кадра (`run.tick_frame`, снимается с ними,
    `frame_settled`) и считается `TICK_ROUTE_DECIDED` один раз; у прогона без решений кадра (подделка теста) - решается на вызов, без счёта."""

    frame = getattr(run, "tick_frame", None)
    if frame is None:
        return tick_route(run)
    if _ROUTE_KEY not in frame:
        frame[_ROUTE_KEY] = tick_route(run)
        _count(getattr(run, "profile", None), counter_prefix(run) + COUNTER_ROUTE_DECIDED)
    return frame[_ROUTE_KEY]


def lift_law() -> str:
    """Закон подъёма near-planar прогона (`NearPlanarLiftLawV1`), как его читает эталон воркера: `HOST_NEAR_PLANAR_LIFT_POLICY` модуля задачи в
    момент вызова (тесты подменяют его там). Тик переносит один закон; иной - отказ прогона по имени (`UNSUPPORTED:LIFT_LAW:<закон>`,
    LIFT_LAW_IN_TICK_POLICY_V1)."""

    from . import envelope_production_task

    return envelope_production_task.HOST_NEAR_PLANAR_LIFT_POLICY.value


def _station_pin(module) -> str:
    """TICK_STATION_PIN_CHECKED_V1: тик связывает закон станций цепей (`native/cftuv-station`: планы под хордой запроса), а эталон считает их
    нативно только при утверждённых пинах (`chain_station_op`, CHAIN_STATION_PINS_APPROVED_V1), иначе - Python-законом. Эталон, ушедший от
    пинов, - отказ прогона по имени (`UNSUPPORTED:CHAIN_STATION_PIN: <статус>`), а не ответ прежним законом. Расширение без стадии (подделка
    теста) не спрашивается."""

    stage = getattr(module, "chain_station_op", None)
    if stage is None:
        return ""
    try:
        status = stage.status()
    except Exception as exc:  # noqa: BLE001 - пин, который не прочитан, - не пин: отказ по имени
        status = type(exc).__name__
    return "" if status == "available" else f"{STATION_PIN}: {status}"


def policy_decline(uv_policy_id: str, topology_law: str, decal_offset: str, profile=None) -> str:
    """Отказ закона прогона, которого тик не переносит (`UNSUPPORTED:<политика>`, `UNSUPPORTED:LIFT_LAW:<закон>`,
    `UNSUPPORTED:TOPOLOGY_LAW:<закон>` - тик переносит только закон силуэта, TICK_TOPOLOGY_LAW_DECLINED_V1), ДО открытия любой ручки
    (THREAD-1a2, M4); затем пин закона станций цепей, который тик связывает (`_station_pin`, TICK_STATION_PIN_CHECKED_V1), и пин эталона тика
    (`_tick_pin`, TICK_DOMAIN_PINNED_V1); пусто - тик читает
    закон, либо расширение не умеет спросить заранее (тогда закон, как и прежде, откажет сама ручка после открытия); вопрос, который поднял
    исключение, назван счётчиком `TICK_POLICY_DECLINE_RAISED` (N5)."""

    module = _module()
    if module is None:
        return ""  # нет расширения с тиком этой версии: ни одна ручка не откроется (маршрут эталона, `tick_route`)
    check = getattr(module, "tick_policy_decline_v1", None)
    refused = ""
    if check is not None:  # расширение без вопроса заранее не проходит схему (`_module`); пины спрашиваются и тогда (n3)
        try:
            refused = check(uv_policy_id, topology_law, lift_law(), decal_offset or "")
        except Exception:  # noqa: BLE001 - вопрос заранее - фильтр: без ответа решает ручка, как прежде; по имени
            _count(profile, COUNTER_POLICY_RAISED)
            refused = ""
    return refused or _station_pin(module) or _tick_pin(module)


def _tick_pin(module) -> str:
    """TICK_DOMAIN_PINNED_V1: эталон, от которого зависит ответ тика, ушедший от пина, - отказ прогона по имени (`UNSUPPORTED:TICK_PORT_STALE:
    <операция>: <статус>`): холодное нажатие и откат считает эталон, и тик прежним законом смешал бы законы в одном меше. Вердикт
    (`cftuv_native.tick_pin.status`) - И замыканий ядра и хоста, которые зеркалит крейт (TICK_PIN_CLOSURE_V1), и вердиктов каждой операции, чей Rust
    крейт связывает (TICK_PIN_LINKED_V1); один раз на процесс. Расширение без пина тика (подделка теста) не спрашивается."""

    stage = getattr(module, "tick_pin", None)
    if stage is None:
        return ""
    try:
        status = stage.status(__package__)
    except Exception as exc:  # noqa: BLE001 - пин, который не прочитан, - не пин: отказ по имени
        status = type(exc).__name__
    return "" if status == "available" else f"{TICK_PORT_STALE}: {status}"


class DomainTickV1:
    """Тиковая сторона ОДНОЙ подготовки: провод, нативная ручка (открывается на первом тике), запомненный отказ и число ответов тика.

    АТОМАРНО (THREAD-1a2, M3). Состояние стороны меняется под её замком: ручка открывается и ставится один раз, отказ запоминается один раз (первый
    названный остаётся) и НИКОГДА не стирается - ни ответом, ни отказом прогона. Замок не держится через тик в Rust (у ручки свой замок), только
    через открытие. Запомненный отказ отпускает ручку и провод (M4): домен у эталона до конца сеанса подготовки, тику они больше не нужны.
    """

    __slots__ = ("wire", "handle", "declined", "answered", "lock", "lacking", "__weakref__")

    def __init__(self, wire: bytes | None, lacking: str = NO_WIRE) -> None:
        self.wire = wire
        #: Отказ, которым названа сторона без провода при первом тике (подготовка родителя называет, почему провода нет: `PARENT_NO_WIRE`).
        self.lacking = lacking
        self.handle = None
        #: Запомненный отказ (`<вид>:<причина>`); пусто, пока домен у тика.
        self.declined = ""
        #: Ширины, на которые ответил тик.
        self.answered = 0
        self.lock = threading.Lock()

    def _keep(self, reason: str) -> None:
        """Под замком: первый названный отказ остаётся; ручка и провод отпускаются."""

        if not self.declined:
            self.declined = reason
        self.handle = None
        self.wire = None

    def keep(self, reason: str) -> str:
        """Запоминает отказ стороны (если она ещё у тика) и отпускает ручку и провод; возвращает `reason`."""

        with self.lock:
            self._keep(reason)
        return reason

    def _failed(self, exc: BaseException) -> str:
        """Паника либо исключение расширения: липкий названный отказ (`KeyboardInterrupt`, `SystemExit` сюда не попадают)."""

        return self.keep(_failure(exc))

    def _open(self):
        with self.lock:
            if self.handle is None and not self.declined:
                module = None if self.wire is None else _module()
                if self.wire is None:
                    self._keep(self.lacking)
                elif module is None:
                    self._keep(NO_EXTENSION)
                else:
                    try:
                        handle = module.tick_domain_open_v1(self.wire)
                        declined = handle.declined
                    except _PROPAGATED:
                        raise
                    except BaseException as exc:  # noqa: BLE001 - паника Rust - BaseException: дефект порта, домен уходит эталону по имени
                        self._keep(_failure(exc))
                    else:
                        if declined:
                            self._keep(declined)
                        else:
                            self.handle = handle
            return None if self.declined else self.handle

    def entry(self):
        """Вход пакета кадра (TICK_BATCH_THREADS_V1): открытая ручка либо провод (его откроет пакет на своих потоках, L1); `None` - сторона
        отказана (провода нет, расширения нет: названо и запомнено, как у `_open`). Сам ничего не открывает."""

        with self.lock:
            if not self.declined and self.handle is None:
                if self.wire is None:
                    self._keep(self.lacking)
                elif _module() is None:
                    self._keep(NO_EXTENSION)
            if self.declined:
                return None
            return self.handle if self.handle is not None else self.wire

    def adopt(self, handle) -> None:
        """Ручка, которую открыл пакет: ставится, если сторона всё ещё у тика и ручки у неё нет (первая остаётся)."""

        with self.lock:
            if self.handle is None and not self.declined:
                self.handle = handle

    def tick(self, patch_id: int, domain_id: str, alpha_text: str, *, uv_policy_id: str, topology_law: str, decal_offset: str = "", profile=None):
        """`(lean-результат нативного тика, "")` либо `(None, причина)` - тогда домен считает эталон."""

        if not self.declined and self.handle is None and self.wire is not None:
            refused = policy_decline(uv_policy_id, topology_law, decal_offset, profile)
            if refused:
                return None, refused  # M4: закон прогона отказан до открытия - ручка не открывается, отказ не запоминается
        handle = self._open()
        if handle is None:
            return None, self.declined
        try:
            data, reason = handle.tick(alpha_text, uv_policy_id, topology_law, lift_law(), decal_offset or "")
            declined = handle.declined if data is None else ""
        except _PROPAGATED:
            raise
        except BaseException as exc:  # noqa: BLE001 - паника Rust - BaseException: дефект порта, домен уходит эталону по имени
            return None, self._failed(exc)
        return self.settle(data, reason, declined, patch_id, domain_id, handle)

    def _current(self, source) -> bool:
        """Под замком: ответ дала ручка, которую сторона приняла (`source`; `None` - провод, который пакет открыл и бросил при запомненном отказе:
        тогда у стороны ещё нет ни ручки, ни отказа). Иначе ответ чужой (N1: другой пакет либо тик на этой стороне успел раньше)."""

        return self.handle is source and not self.declined

    def _keep_from(self, source, reason: str) -> str:
        with self.lock:
            if not self._current(source):
                return STALE_ANSWER
            self._keep(reason)
        return reason

    def settle(self, data, reason: str, declined: str, patch_id: int, domain_id: str, source, read: tuple | None = None):
        """Ответ расширения на один тик (одиночный либо из пакета кадра): `(lean-результат, "")` либо `(None, причина)`; `declined` - отказ, который
        ручка запомнила после этого тика (пусто у отказа закона прогона и у отменённого тика: они ничего не меняют и НИКОГДА не стирают отказ
        стороны, M3); `source` - ручка, которая ответила. Ответ и отказ ручки, которую сторона не приняла, выброшены (N1): сторона не тронута,
        ответом не считается, причина вызова - `STALE_ANSWER`. `read` - ответ, уже прочитанный пакетом кадра (`tick_settle_v1`, TICK_SETTLE_NATIVE_V1:
        то же, что `_read_answer`); без него ответ читает `_read_answer`."""

        if data is None:
            if declined and self._keep_from(source, declined) == STALE_ANSWER:
                return None, STALE_ANSWER
            return None, reason
        with self.lock:
            if not self._current(source):
                return None, STALE_ANSWER
        result, refused = _read_answer(data, patch_id, domain_id) if read is None else read
        if refused:
            return None, self._keep_from(source, refused)
        with self.lock:
            if not self._current(source):
                return None, STALE_ANSWER
            self.answered += 1
        return result, ""


def _read_answer(data, patch_id: int, domain_id: str) -> tuple:
    """`(lean-результат, "")` ответа тика домена либо `(None, причина)`: хранимый ответ (пакет кадра) читает `thin_result` (`ValueError` - байты,
    которые не читаются), байты (одиночный тик) - разбор питона; ответ вида другого патча - `patch_mismatch`. Эталон чтения пакетом кадра
    (`tick_settle_v1`, TICK_SETTLE_NATIVE_V1): те же результаты и причины."""

    from .envelope_tick_buffers import TickBuffersUnsupported, decode_tick_buffers

    kept = _kept(data)
    try:
        result = thin_result(data, patch_id, domain_id) if kept else decode_tick_buffers(data, patch_id, domain_id)
    except ValueError if kept else TickBuffersUnsupported:
        return None, UNREADABLE
    except Exception as exc:  # noqa: BLE001 - нечитаемый ответ - дефект порта, не исключение прогона
        return None, f"{UNREADABLE}: {type(exc).__name__}: {str(exc)[:200]}"
    mismatch = patch_mismatch(result, patch_id)
    return (None, mismatch) if mismatch else (result, "")


def patch_mismatch(result, patch_id: int) -> str:
    """TICK_PATCH_CHECKED_V1: пусто либо `INPUT:TICK_PATCH_MISMATCH: ...` - patch_id заголовка вида ответа (VIEW_BYTES_V1, `int64` после магии,
    версии и флагов) не домен `patch_id`. Вид - в хранимом ответе (`view_head`, без копии вида) либо байтами результата (одиночный тик);
    у результата без вида (отказ) сверять нечего."""

    import struct

    answer = tick_entry(result)
    try:
        head = answer.view_head() if answer is not None else result.__dict__.get("view_bytes")
        if head is None:
            return ""
        (viewed,) = struct.unpack_from("<q", head, 8)
    except Exception as exc:  # noqa: BLE001 - заголовок, который не читается, - тоже не тот вид: по имени
        return f"{PATCH_MISMATCH}: the view header does not read ({type(exc).__name__})"
    return "" if viewed == int(patch_id) else f"{PATCH_MISMATCH}: a view of patch {viewed} answered for patch {int(patch_id)}"


# ---- TICK_ANSWERS_KEPT_V1 (THREAD-1b, slice 1b-2): the frame's tick answers stay in Rust ---------------------------------------------------------

#: Версия хранимых ответов (`TICK_FRAME_SCHEMA` модуля `cftuv_native`), под которую написан шим; иное - пакет отвечает байтами, как прежде.
#: 2: кадр - только номер прогона, метка ответа - аргументы пакета, голова ответа отпускается после чтения полей (TICK_ANSWER_STALE_NAMED_V1).
TICK_FRAME_SCHEMA = 2
#: Счётчик кадра: ответы тика, оставленные в Rust (по одному на домен, на который тик ответил и чей тонкий результат принят).
COUNTER_KEPT = "TICK_FRAME_KEPT_ANSWERS"
#: Имя отказа: хранимый ответ тика не той ширины, не тех законов либо не того кадра, что сборка, в которую он пришёл (TICK_ANSWER_STALE_NAMED_V1).
TICK_ANSWER_STALE = "TICK_ANSWER_STALE"
#: `{операция: [число, текст первого]}` - ответы, которые сборка отказала как чужие (свой журнал, не откат сборки: такой ответ не собирается никак).
STALE_ANSWERS: dict = {}


class TickAnswerStale(ValueError):
    """Кадр отказан по имени: в его сборку пришёл хранимый ответ тика другой ширины, других законов либо другого кадра (`TICK_ANSWER_STALE`)."""


def record_stale(operation: str, detail: str) -> str:
    """Отказ `TICK_ANSWER_STALE` сборки `operation` в журнал `STALE_ANSWERS` (первый на операцию напечатан); возвращает `detail`."""

    slot = STALE_ANSWERS.get(operation)
    if slot is None:
        STALE_ANSWERS[operation] = [1, detail]
        print(f"[CFTUV][Production] {TICK_ANSWER_STALE}: {operation} refused ({detail})")
    else:
        slot[0] += 1
    return detail


def frame_laws(alpha_text: str, uv_policy_id: str, topology_law: str, decal_offset: str = "") -> tuple:
    """`(текст ширины, политика UV, закон топологии, закон подъёма, смещение декали)` кадра - то, чем помечен каждый его хранимый ответ
    (`TickAnswerV1.laws`; смещение - текст `decal_offset_text`)."""

    return (str(alpha_text), str(uv_policy_id), str(topology_law), lift_law(), decal_offset or "")


def stale_reason(answer, frame, width: float | None = None) -> str:
    """Пусто либо `TICK_ANSWER_STALE: ...`: хранимый ответ не того кадра `frame` (`frame_laws`; `None` - кадр не назван, ответ сверить не с чем)
    по законам либо по ширине (`width` - ширина, на которой взят вид, если она не ширина кадра: у сдвигаемого вида - ширина его сертификата)."""

    if frame is None:
        return f"{TICK_ANSWER_STALE}: a kept tick answer read where the frame does not state its width and laws"
    laws = answer.laws
    if laws[1:] != tuple(frame[1:]):
        return f"{TICK_ANSWER_STALE}: a tick answer of the laws {laws} in a frame of {tuple(frame)}"
    expected = float(frame[0]) if width is None else float(width)
    if float(laws[0]) != expected:
        return f"{TICK_ANSWER_STALE}: a tick answer of the width {laws[0]!r} where the view is taken at {expected!r}"
    return ""


def stale_results(results, frame, operation: str, width_of=None) -> str:
    """Первая причина `TICK_ANSWER_STALE` среди хранимых ответов материализованных `results` (записана в журнал под `operation`) либо пусто;
    `width_of(result)` - ширина вида результата, если она не ширина кадра (вид, сдвигаемый сертификатом: ответ прежнего кадра). Посчитанные этим
    кадром (`width_of` нет) - ответы одного номера кадра."""

    frames = set()
    for result in results:
        answer = tick_entry(result) if result.is_materialized else None
        if answer is None:
            continue
        reason = stale_reason(answer, frame, None if width_of is None else width_of(result))
        if reason:
            return record_stale(operation, reason)
        frames.add(answer.frame_id)
    if width_of is None and len(frames) > 1:
        return record_stale(operation, f"{TICK_ANSWER_STALE}: tick answers of {len(frames)} frames in one assembly")
    return ""


def thin_result(answer, patch_id: int, domain_id: str):
    """Lean-результат домена из хранимого ответа тика БЕЗ разбора байтов питоном: поля читает Rust одним вызовом из головы ответа и отпускает
    её (`answer.take_fields()`: наклоны сертификата не лежат дважды - в ответе и в `array("d")`, M6), наклоны приходят байтами float64 и
    кладутся в `array("d")` копией памяти; вид остаётся в ответе (`TICK_ANSWER_FIELD`). Те же значения полей, что `decode_tick_buffers` даёт из
    тех же байтов (`tests/test_native_tick_answers_kept.py`). Байты, которые не читаются, - `ValueError` с причиной (как `TickBuffersUnsupported`)."""

    from fractions import Fraction

    from cftuv_envelope.materialize.interval import AlphaIntervalV1
    from cftuv_envelope.materialize.parametric import ParametricCertificateV1

    from .envelope_production_result import ProductionDomainResultV1

    texts, normal, source_normal, counters, diagnostics, interval, certificate = answer.take_fields()
    outcome, detail, step_path, clip_memo, chart_orientation, offset_normal_law, offset_normals_digest, topology_law, structure_digest, uv_policy_id = texts
    if interval is not None:
        interval = AlphaIntervalV1(*interval)
    if certificate is not None:
        law, numerator, denominator, scale, markers, note, vertices, loops, positions, uvs, numbers, approximate, rate, memo, limits, floors = certificate
        certificate = ParametricCertificateV1(
            law, Fraction(int(numerator), int(denominator)), int(scale), markers, note, vertices, loops, _reals(positions), _reals(uvs),
            counters=numbers, approximate=approximate, approximate_rate=rate, memo=memo, vertex_limit_widths=_reals(limits),
            vertex_floor_widths=_reals(floors),
        )
    result = ProductionDomainResultV1(
        patch_id=int(patch_id), domain_id=str(domain_id), outcome=outcome, batch=None, detail=detail, counters=counters, normal=normal,
        diagnostics=diagnostics, source_normal=source_normal, chart_orientation=chart_orientation, offset_normal_law=offset_normal_law,
        offset_normals_digest=offset_normals_digest, decal_topology_law=topology_law, clip_memo=clip_memo, alpha_interval=interval,
        structure_digest=structure_digest, step_path=step_path, parametric=certificate, uv_policy_id=uv_policy_id,
    )
    if outcome != "MATERIALIZED":
        return result
    state = dict(result.__dict__)
    for name in ("batch", "vertex_normals", "content_digest", "view"):
        state.pop(name, None)
    state[TICK_ANSWER_FIELD] = answer
    state["lean"] = True
    copy = object.__new__(ProductionDomainResultV1)
    copy.__dict__.update(state)
    return copy


def _reals(data: bytes) -> array:
    """float64 байтами - `array("d")`, тот же тип, что даёт разбор питона (`envelope_tick_buffers`): копия памяти, без чисел в питоне."""

    values = array("d")
    values.frombytes(data)
    return values


def _kept(entry) -> bool:
    return entry is not None and not isinstance(entry, _WIRES)


def view_entry(result):
    """Вид домена для сборки в Rust: байты вида (VIEW_BYTES_V1) либо хранимый ответ тика (вид в нём читает Rust); `None` - вида нет."""

    state = result.__dict__
    data = state.get("view_bytes")
    return data if data is not None else state.get(TICK_ANSWER_FIELD)


def view_data(result, frame=None, width: float | None = None):
    """Байты вида для путей питона: свои либо КОПИЯ вида хранимого ответа тика; `None` - вида нет. С кадром (`frame`, `frame_laws`; `width` -
    ширина вида, если не кадра) хранимый ответ сверяется с ним: чужой - `TickAnswerStale`, его вид не отдаётся (никакой откат его не соберёт).
    Без кадра - вид самого результата (ширина ответа сверена с его интервалом там, где ответ сохранён)."""

    entry = view_entry(result)
    if not _kept(entry):
        return entry
    reason = "" if frame is None else stale_reason(entry, frame, width)
    if reason:
        raise TickAnswerStale(reason)
    return entry.view_bytes()


def tick_entry(result):
    """Хранимый ответ тика результата (вид в нём - вид результата), иначе `None`."""

    entry = view_entry(result)
    return entry if _kept(entry) else None


def _frame_of(module, run):
    """Кадр ответов пакета (TICK_ANSWERS_KEPT_V1): номер прогона (`run.frame_id`: повтор лотереи привязки - тот же прогон, тот же номер); ширину и
    законы метки пакет берёт из своих аргументов (M3). `None` - расширение отвечает байтами."""

    if getattr(module, "TICK_FRAME_SCHEMA", 0) != TICK_FRAME_SCHEMA or getattr(module, "TickFrameV1", None) is None:
        return None
    return module.TickFrameV1(run.frame_id)


def ticked(holder: DomainTickV1, reference, patch_id: int, domain_id: str, alpha_text: str, *, uv_policy_id: str, topology_law: str,
           decal_offset: str = "", profile=None, prefix: str = "") -> tuple:
    """Lean-тик домена: `(ответ нативного тика, NATIVE)` либо `(ответ эталона reference(), DECLINED:<причина>)`; один счётчик на тик - в `profile`
    (под префиксом `prefix`, `counter_prefix`)."""

    kept = bool(holder.declined)
    result, reason = holder.tick(
        patch_id, domain_id, alpha_text, uv_policy_id=uv_policy_id, topology_law=topology_law, decal_offset=decal_offset, profile=profile,
    )
    if profile is not None:
        profile.add_counter(prefix + (COUNTER_ANSWERED if result is not None else COUNTER_STICKY if kept else counter_of(reason)), 1)
    if result is not None:
        return result, NATIVE
    return reference(), DECLINED + reason


def tick_side(run, holder):
    """Тиковая сторона подготовки домена: у ручки - её собственная (ставится на первом тике либо при развороте); у живого объекта - та, что
    ручка отдала ему при развороте либо та, что родитель поставил подготовке, посчитанной у себя (`preparation_blobs.tick_of`, PARENT_PREPARED_WIRE_V1);
    у подготовки, которой нет ни ручки, ни стороны, - сторона с отказом `PARENT_NO_WIRE` (не `NO_WIRE`: провод не потерян, его никто не писал)."""

    from .envelope_lazy_preparation import LazyPreparationV1

    if type(holder) is LazyPreparationV1:
        return side_of(holder)
    blobs = getattr(run.controller, "preparation_blobs", None)
    side = None if blobs is None else blobs.tick_of(holder)
    return DomainTickV1(None, PARENT_NO_WIRE) if side is None else side


def parent_side_of(prepared, profile=None) -> DomainTickV1:
    """PARENT_PREPARED_WIRE_V1: тиковая сторона подготовки, которую посчитал родитель (нет пула, малая партия, упавшая задача): провод пишет тот же писатель, что
    у воркера (`wire_and_outcome`), с теми же именованными исходами (счётчик `PRODUCTION_PARENT_<исход>` в `profile`). Провода нет - сторона с
    отказом `PARENT_NO_WIRE: <исход писателя>`: домен у эталона, и счётчик называет, почему."""

    from .envelope_prepared_wire import record_parent_wire_outcome, wire_and_outcome

    wire, outcome = wire_and_outcome(prepared)
    record_parent_wire_outcome(profile, outcome)
    return DomainTickV1(wire) if wire is not None else DomainTickV1(None, f"{PARENT_NO_WIRE}: {outcome}")


def attach_parent_wire(run, prepared) -> None:
    """PARENT_PREPARED_WIRE_V1: подготовка, которую родитель только что посчитал (не взял из кэша), получает провод тем же писателем, что у воркера (и в тот
    же момент: после первого расчёта домена), и ставит свою сторону в реестр подготовок сессии: без неё тик такого домена был бы вечным отказом.
    Сбой писателя - названный исход (`parent_side_of`), не сбой домена."""

    blobs = getattr(run.controller, "preparation_blobs", None)
    if blobs is not None:
        blobs.adopt_tick(prepared, parent_side_of(prepared, run.profile))


#: Замок постановки тиковой стороны ручки (`side_of`): тик кадра и разворот подготовки в сессии (`live_preparation`) ставят ОДНУ сторону.
_SIDE_LOCK = threading.Lock()


def side_of(holder):
    """Тиковая сторона ручки `LazyPreparationV1`: одна на ручку, ставится один раз под замком (THREAD-1a2, M3)."""

    with _SIDE_LOCK:
        if holder.tick is None:
            holder.tick = DomainTickV1(holder.wire)
        return holder.tick


def _release_wire(holder, side) -> None:
    """M4: отказ стороны запомнен - провод ручки больше никому не нужен (сторона уже стоит на ручке, тик к домену не вернётся)."""

    from .envelope_lazy_preparation import LazyPreparationV1

    if side.declined and type(holder) is LazyPreparationV1 and holder.tick is side:
        holder.wire = None


def parent_tick(run, item, reference):
    """Домен, который считает родитель: lean-тик по проводу подготовки (без её разворота) на нативном маршруте (`tick_route`), иначе и при отказе -
    `reference()`.

    Шим живёт только здесь, в родителе. Воркер переносит домены из хранилища сам (`envelope_content_store._lean_moved`, склейка) и шима не
    зовёт; если шим когда-нибудь пойдёт в воркер, правило `RELABEL_NEEDED` идёт вместе с ним.
    """

    from .envelope_production_scan import lean_ready

    if not run.lean:
        full = getattr(run, "tick_frame", {}).pop(item.domain_id, None)
        return full[1] if full is not None and full[0] is item.prepared else reference()
    # on the reference's route the parent's path is the reference's, untouched (the frame counted the route, `tick_frame`); the route is the
    # frame's, decided once (`frame_route`, n2)
    if not lean_ready(run, item) or frame_route(run):
        return reference()
    frame = getattr(run, "tick_frame", None)
    decided = None if frame is None else frame.pop(item.domain_id, None)
    if decided is not None and decided[0] is item.prepared:
        # TICK_BATCH_THREADS_V1: the frame already ticked this domain and counted it; the tick is not asked twice (the decision is consumed)
        return reference() if decided[1] is None else decided[1]
    side = tick_side(run, item.prepared)
    if item.labeling is not None and not side.declined:
        side.keep(RELABEL_NEEDED)  # a native answer would keep the wire's host identities: never unmoved, sticky like any decline
        _release_wire(item.prepared, side)
        if run.profile is not None:
            run.profile.add_counter(counter_prefix(run) + counter_of(RELABEL_NEEDED), 1)
        return reference()
    result = ticked(
        side, reference, item.patch_id, item.domain_id, run.alpha_text, uv_policy_id=run.uv_policy_id, topology_law=run.topology_law,
        decal_offset=run.decal_offset, profile=run.profile, prefix=counter_prefix(run),
    )[0]
    _release_wire(item.prepared, side)
    return result


# ---- TICK_BATCH_THREADS_V1: the frame as one call ---------------------------------------------------------------------------------------------

#: Версия пакетного входа расширения (`TICK_BATCH_SCHEMA` модуля `cftuv_native`), под которую написан шим. 2 (THREAD-1a2): провод открывает
#: пакет, флаг отмены прогона, закон прогона спрашивается до открытия.
TICK_BATCH_SCHEMA = 2
#: Переменная окружения процесса: потоки пакетного тика кадра (целое `1..256`); пусто - физические ядра, `1` - по порядку в вызывающем потоке.
TICK_THREADS_ENV = "CFTUV_TICK_THREADS"
MAX_TICK_THREADS = 256
#: Счётчики кадра: вызовы пакета, домены в них, потоки; вызов, упавший целиком (M1: ни один его домен не отказан - кадр досчитан одиночными
#: тиками), расширение без пакета (тоже одиночные тики), домены, досчитанные одиночными тиками вместо пакета; нечитаемое число потоков
#: (взяты физические ядра). Стена тика кадра (с открытием проводов, L1) - тайминг `TICK_BATCH_WALL`.
COUNTER_BATCH_CALLS = "TICK_BATCH_CALLS"
COUNTER_BATCH_DOMAINS = "TICK_BATCH_DOMAINS"
COUNTER_BATCH_THREADS = "TICK_BATCH_THREADS"
COUNTER_BATCH_RAISED = "TICK_BATCH_RAISED"
COUNTER_BATCH_UNAVAILABLE = "TICK_BATCH_UNAVAILABLE"
COUNTER_BATCH_SINGLE = "TICK_BATCH_SINGLE_TICKS"
COUNTER_THREADS_UNREAD = "TICK_BATCH_THREADS_UNREAD"
#: N3: заказ остановки прогона - простой `threading.Event` (не `CancelOrderV1`): флаг пакета не связан, отмена посреди пакета недоступна
#: (поставленный заранее заказ флаг всё равно ставит); по одному на вызов пакета, поведение не меняется.
COUNTER_CANCEL_UNLINKED = "TICK_BATCH_CANCEL_UNLINKED"
BATCH_WALL = "TICK_BATCH_WALL"
#: Отказ записи пакета, начатой после отмены прогона (M2): отказ этого вызова, ничего не меняет и не запоминается.
CANCELLED = "RUN:CANCELLED"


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


def _stopped(run) -> bool:
    return run.cancel is not None and run.cancel.is_set()


def _decided(run, item, side, result, reason: str, kept: bool) -> None:
    """Решение кадра о домене: в прогон (`run.tick_frame`, `parent_tick` его берёт) и один счётчик по имени, как у `ticked`; запомненный отказ
    отпускает провод ручки (M4)."""

    run.tick_frame[item.domain_id] = (item.prepared, result)
    _release_wire(item.prepared, side)
    _count(run.profile, counter_prefix(run) + (COUNTER_ANSWERED if result is not None else COUNTER_STICKY if kept else counter_of(reason)))


def tick_frame(run, ready) -> list:
    """TICK_BATCH_THREADS_V1: тик lean-кадра по всем доменам `ready` до пула; возвращает домены, которым нужен прежний путь (пул либо эталон).

    У прогона не lean - `ready` как есть (прочитан только `run.lean`; `frame_settled` после диспетчеризации снимает `run.tick_frame` всегда - вне
    нативного маршрута в нём только решение о маршруте, `frame_route`). На маршруте эталона (`tick_route`: главный `PYTHON`, крюк среды, нет расширения) - тоже `ready` как есть, и
    lean-домены кадра посчитаны по имени маршрута (`TICK_ROUTE_REFERENCE_<почему>`), ни одна сторона не тронута. Иначе каждый lean-домен
    кадра решён здесь ровно один раз и посчитан: липкий отказ, переразметка, нет провода либо расширения - по правилам `parent_tick`; закон
    прогона, которого тик не переносит, - отказ прогона ДО открытия любой ручки (M4); остальные - одним вызовом `tick_batch_v1` (потоки -
    `tick_threads`, провода открывает пакет, L1). Отвеченные тиком домены из возврата убраны: их результат отдаёт `parent_tick` из решения
    кадра. Порядок `ready` сохранён. Прогон, отменённый во время пакета (либо одиночных тиков вместо него, N2), - `ProductionCancelled` сразу
    после него (решения кадра сняты).
    """

    from .envelope_production_scan import _check_cancel, lean_ready

    if not run.lean:
        from .envelope_commit_tick import commit_frame

        return commit_frame(run, ready)
    if _stopped(run):
        return ready
    run.tick_frame.pop(_ROUTE_KEY, None)  # a new frame decides its route anew
    route = frame_route(run)
    if route:  # TICK_DOMAIN_NATIVE_DEFAULT_V1: the reference ticks the frame, by name
        routed = sum(1 for item in ready if lean_ready(run, item))
        if routed:
            _count(run.profile, counter_prefix(run) + COUNTER_ROUTE_REFERENCE + route, routed)
        return ready
    refused = None
    batch = []
    for item in ready:
        run.tick_frame.pop(item.domain_id, None)
        if not lean_ready(run, item):
            continue
        side = tick_side(run, item.prepared)
        if side.declined:
            _decided(run, item, side, None, side.declined, True)
            continue
        if item.labeling is not None:  # as `parent_tick`: a native answer would keep the wire's host identities
            _decided(run, item, side, None, side.keep(RELABEL_NEEDED), False)
            continue
        entry = side.entry()
        if entry is None:  # no wire, no extension: named and kept, as the single tick names them
            _decided(run, item, side, None, side.declined, False)
            continue
        if refused is None:
            refused = policy_decline(run.uv_policy_id, run.topology_law, run.decal_offset, run.profile)
        if refused:  # the run's policy: a decline of the run, nothing opened, nothing kept
            _decided(run, item, side, None, refused, False)
            continue
        batch.append((item, side, entry))
    if batch:
        _tick_batch(run, batch)
    if _stopped(run):
        run.tick_frame.clear()
        _check_cancel(run)
    answered = {item.domain_id for item, _side, _entry in batch if run.tick_frame[item.domain_id][1] is not None}
    return [item for item in ready if item.domain_id not in answered] if answered else ready


def _tick_batch(run, batch) -> None:
    """Один вызов `tick_batch_v1` на домены кадра с живой тиковой стороной. Расширение без пакета и вызов, упавший целиком (M1), - те же тики по
    одному, по имени: отказ домена бывает только от его собственного тика."""

    profile = run.profile
    started = time.perf_counter()
    try:
        module = _batch_module()
        if module is None:
            _count(profile, COUNTER_BATCH_UNAVAILABLE)
            _single_ticks(run, batch)
            return
        threads = tick_threads(profile)
        _count(profile, COUNTER_BATCH_CALLS)
        _count(profile, COUNTER_BATCH_DOMAINS, len(batch))
        if profile is not None:
            profile.set_counter(COUNTER_BATCH_THREADS, threads)
        frame = _frame_of(module, run)  # TICK_ANSWERS_KEPT_V1: the answers of this dispatch stay in Rust under its tag
        answers = _batch_answers(module, run, batch, threads, frame)
        if answers is None:
            _count(profile, COUNTER_BATCH_RAISED)
            _single_ticks(run, batch)
            return
        reads = None if frame is None else _settled(module, run, batch, answers)
        kept_answers = 0
        for number, ((item, side, entry), (opened, data, reason, kept)) in enumerate(zip(batch, answers)):
            if opened is not None:
                side.adopt(opened)
            # the handle that answered: the one the batch opened, the entry's own, or none (a wire the batch opened and dropped on a kept decline)
            source = opened if opened is not None else None if isinstance(entry, _WIRES) else entry
            result, reason = side.settle(data, reason, kept, item.patch_id, item.domain_id, source, None if reads is None else reads[number])
            # counted once settled: an answer that did not read, and a refusal (its result keeps no answer), are not kept
            kept_answers += frame is not None and result is not None and tick_entry(result) is not None
            _decided(run, item, side, result, reason, False)
        if kept_answers:
            _count(profile, COUNTER_KEPT, kept_answers)
    finally:
        if profile is not None:
            profile.add_timing(BATCH_WALL, time.perf_counter() - started)


#: Вход пакета, который откроет сам пакет (провод подготовки), а не открытая ручка.
_WIRES = (bytes, bytearray, memoryview)
#: TICK_SETTLE_NATIVE_V1: версия чтения ответов кадра одним вызовом (`TICK_SETTLE_SCHEMA` модуля `cftuv_native`), под которую написан шим; иное -
#: каждый ответ читает `_read_answer`. Счётчик: вызов, упавший целиком (ответы кадра читает `_read_answer`, ответ, голову которого вызов уже
#: взял, - `UNREADABLE` по имени).
TICK_SETTLE_SCHEMA = 1
COUNTER_SETTLE_RAISED = "TICK_SETTLE_RAISED"


def _settled(module, run, batch, answers):
    """TICK_SETTLE_NATIVE_V1: `[(lean-результат | None, причина)]` хранимых ответов кадра (`answers` пакета, порядок `batch`) одним вызовом Rust -
    те же результаты и причины, что `_read_answer` даёт каждому; `None` - расширение без этого вызова либо вызов упал целиком (назван
    `TICK_SETTLE_RAISED`): тогда каждый ответ читает `_read_answer`."""

    settle = getattr(module, "tick_settle_v1", None)
    if settle is None or getattr(module, "TICK_SETTLE_SCHEMA", 0) != TICK_SETTLE_SCHEMA:
        return None
    from fractions import Fraction

    from cftuv_envelope.materialize.interval import AlphaIntervalV1
    from cftuv_envelope.materialize.parametric import ParametricCertificateV1

    from .envelope_production_result import ProductionDomainResultV1

    kinds = (ProductionDomainResultV1, AlphaIntervalV1, ParametricCertificateV1, Fraction, array, TICK_ANSWER_FIELD, UNREADABLE, PATCH_MISMATCH)
    try:
        reads = settle(
            [row[1] for row in answers], [int(item.patch_id) for item, _side, _entry in batch], [item.domain_id for item, _side, _entry in batch], kinds,
        )
    except _PROPAGATED:
        raise
    except BaseException:  # noqa: BLE001 - вызов целиком: ответы читает эталон, по имени
        _count(run.profile, COUNTER_SETTLE_RAISED)
        return None
    return reads if len(reads) == len(batch) else None


def _answer_of(row, kept_type=None) -> tuple:
    """Одна строка ответа пакета: `(открытая ручка|None, байты|хранимый ответ (`kept_type`, кадр TICK_ANSWERS_KEPT_V1)|None, причина,
    запомненный отказ)`; иное - ошибка вызова целиком (N4)."""

    opened, data, reason, kept = row
    answer = data is None or (isinstance(data, kept_type) if kept_type is not None else isinstance(data, _WIRES))
    if not (isinstance(reason, str) and isinstance(kept, str) and answer):
        raise TypeError("TICK_BATCH_ANSWER_MALFORMED")
    return opened, data, reason, kept


def _batch_answers(module, run, batch, threads, frame=None, *, operation=None):
    """Ответы одного вызова пакета в порядке `batch`, разобранные; `None` - вызов упал целиком (пул не поднялся, паника вне записей, не то число
    ответов, ответ, который не разбирается - N4): это не отказ ни одного домена (M1). Флаг отмены пакета связан с заказом остановки прогона на
    время вызова (M2). С кадром (`frame`, TICK_ANSWERS_KEPT_V1) ответ - хранимый `TickAnswerV1`, а не байты."""

    from .envelope_engine_session import bind_resident
    from .envelope_production_result import ProductionCancelled

    token = _linked_token(module, run)
    try:
        engine = bind_resident(module, run, batch, threads, token)
        options = {} if frame is None else {"frame": frame}
        if operation is not None and engine is not None:
            options.update(engine=engine.native, resident_results=os.environ.get("CFTUV_RESIDENT_RESULTS", "1") != "0")
        # число потоков и флаг - по имени (UNIFORM_UV_CUT_V1 убрал позиционный параметр контекста UV перед ними: прежнее расширение отвечает так же)
        tick = module.tick_batch_v1 if operation is None else operation
        answers = tick(
            [entry for _item, _side, entry in batch], run.alpha_text, run.uv_policy_id, run.topology_law, lift_law(), run.decal_offset or "",
            threads=threads,
            cancel=token,
            **options,
        )
        kept_type = None if frame is None else module.TickAnswerV1
        if operation is None:
            rows = [_answer_of(row, kept_type) for row in answers]
        else:
            rows = [(*_answer_of(row[:4], kept_type), row[4]) for row in answers]
        return rows if len(rows) == len(batch) else None
    except ProductionCancelled:
        raise
    except _PROPAGATED:
        raise
    except BaseException:  # noqa: BLE001 - вызов целиком (ValueError TICK_BATCH_POOL_UNAVAILABLE, паника вне записей) - кадр досчитают одиночные тики
        return None
    finally:
        unlink = None if token is None else getattr(run.cancel, "unlink", None)
        if unlink is not None:
            unlink(token)


def _linked_token(module, run):
    """Флаг отмены пакета (`TickCancelV1`), который Rust читает без GIL: связан с заказом остановки (`CancelOrderV1.link` - его `set` ставит и
    флаг); у простого `threading.Event` связи нет - флаг поставлен сейчас, если заказ уже стоит, а отмена посреди пакета недоступна и названа
    (`TICK_BATCH_CANCEL_UNLINKED`, N3)."""

    cancel = run.cancel
    factory = getattr(module, "TickCancelV1", None)
    if factory is None or cancel is None:
        return None
    token = factory()
    link = getattr(cancel, "link", None)
    if link is not None:
        link(token)
        return token
    _count(run.profile, COUNTER_CANCEL_UNLINKED)
    if cancel.is_set():
        token.set()
    return token


def _single_ticks(run, batch) -> None:
    """Те же тики по одному (`TICK_BATCH_SINGLE_TICKS` на тик); заказ остановки между доменами останавливает остальные, как пакет (N2):
    `RUN:CANCELLED`, ничего не открыто и не запомнено, счёт - прогону, который просил; кадр затем поднимает `ProductionCancelled`."""

    for item, side, _entry in batch:
        if _stopped(run):
            _decided(run, item, side, None, CANCELLED, False)
            continue
        _count(run.profile, COUNTER_BATCH_SINGLE)
        result, reason = side.tick(
            item.patch_id, item.domain_id, run.alpha_text, uv_policy_id=run.uv_policy_id, topology_law=run.topology_law,
            decal_offset=run.decal_offset, profile=run.profile,
        )
        _decided(run, item, side, result, reason, False)


def frame_settled(run, settle):
    """L5: решения кадра (`run.tick_frame`) живут ровно столько, сколько диспетчеризация, которая их приняла: `settle()` и снятие решений -
    прогон, который держат дольше кадра (`PendingByteCheckV1`, повтор лотереи), не держит ни подготовок, ни результатов тика."""

    try:
        return settle()
    finally:
        frame = getattr(run, "tick_frame", None)
        if frame:
            frame.clear()


__all__ = (
    "AT_WIDTH",
    "BATCH_WALL",
    "CANCELLED",
    "COUNTER_ANSWERED",
    "COUNTER_BATCH_CALLS",
    "COUNTER_BATCH_DOMAINS",
    "COUNTER_BATCH_RAISED",
    "COUNTER_BATCH_SINGLE",
    "COUNTER_BATCH_THREADS",
    "COUNTER_BATCH_UNAVAILABLE",
    "COUNTER_CANCEL_UNLINKED",
    "COUNTER_DECLINED",
    "COUNTER_POLICY_RAISED",
    "COUNTER_ROUTE_DECIDED",
    "COUNTER_ROUTE_REFERENCE",
    "COUNTER_SNAP_RETRY",
    "COUNTER_STICKY",
    "COUNTER_THREADS_UNREAD",
    "DECLINED",
    "DomainTickV1",
    "MAX_TICK_THREADS",
    "NATIVE",
    "NO_EXTENSION",
    "NO_WIRE",
    "PANIC",
    "PARENT_NO_WIRE",
    "PATCH_MISMATCH",
    "RAISED",
    "RELABEL_NEEDED",
    "ROUTE_NATIVE_UNAVAILABLE",
    "STALE_ANSWER",
    "TICK_PORT_STALE",
    "STALE_ANSWERS",
    "STATION_PIN",
    "TICK_ANSWER_FIELD",
    "TICK_ANSWER_STALE",
    "TickAnswerStale",
    "TICK_BATCH_SCHEMA",
    "TICK_DOMAIN_ENV",
    "TICK_DOMAIN_SCHEMA",
    "TICK_FRAME_SCHEMA",
    "COUNTER_KEPT",
    "TICK_THREADS_ENV",
    "UNREADABLE",
    "counter_of",
    "counter_prefix",
    "frame_laws",
    "frame_route",
    "frame_settled",
    "lift_law",
    "attach_parent_wire",
    "parent_side_of",
    "parent_tick",
    "patch_mismatch",
    "physical_cores",
    "policy_decline",
    "record_stale",
    "side_of",
    "stale_reason",
    "stale_results",
    "tick_available",
    "tick_entry",
    "tick_frame",
    "tick_route",
    "tick_side",
    "tick_threads",
    "ticked",
    "thin_result",
    "view_data",
    "view_entry",
)
