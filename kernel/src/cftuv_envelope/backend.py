"""Выбор бэкенда вычисления ядра: Python-эталон (умолчание) либо нативное ядро `cftuv_native`.

Единственный импортёр `cftuv_native` по правилу `tests/test_architecture.py`.
Штатный NATIVE требует бинарные операции компиляции источников и построения топологии PatchDomain.
Счётчики плана и геометрии, а также отдельно выбранного скелета хранятся в `BackendRecordV1`.

Ключ кэша хоста включает backend_identity с отпечатком бинарника и Python-обвязки. Новая сборка получает собственный кэш.

BackendRecordV1 хранит причины отката и отказа по каждой операции.

* `NATIVE_UNAVAILABLE` — `cftuv_native` не импортируется (колесо не установлено, чужой интерпретатор воркера, сломанное
  расширение) либо не даёт того, что хост требует от него (`_REQUIRED`: `NATIVE_REFUSALS`, `native_build_id`, ...); текст причины лежит в записи;
* `NATIVE_PORT_STALE` — эталон ушёл дальше версии, с которой сверен порт (`cftuv_native.NativePortStale`); у стадий, где продукт — Rust (`cftuv_native.pin.RUST_PRODUCT_OPERATIONS`), так бывает только при
  структурном изменении классов ответа: дрейф эталона там не отказ, а запись `NativeStatusV1.reference_drift` (REFERENCE_DRIFT_NOT_A_REFUSAL_V1);
* `NATIVE_UNSUPPORTED_PYTHON` — интерпретатор младше порога порта (`cftuv_native.NativeUnsupportedPython`);
* `NATIVE_PORT_UNSUPPORTED` — порт отказывает на ЭТОМ входе по имени (`cftuv_native.NativePortUnsupported`; эталон его считает);
* `NATIVE_TRACES_UNSUPPORTED` — покрытие вызвано с `traces` (запись шаблона шага ширины), а колесо такой записи не даёт (старое колесо:
  у `cftuv_native.coverage_at` нет параметра `traces`);
* `NATIVE_INTERNAL_ERROR` — вход, который расширение не умеет нести (`TypeError("cftuv_native: ...")`), либо паника Rust, пойманная
  расширением (`RuntimeError` с «native panic»). Оба случая до любого эффекта, но это НЕ отказ порта (их нет в `NATIVE_REFUSALS`), а дефект:
  домен считает эталон (владелец получает результат), а дефект виден — имя и текст исключения в записи и в строке BACKEND;
* `NATIVE_DIVISION_DIVERGED` — ОТКАЗ ДОМЕНА, а не откат: `cftuv_native.NativeDivisionDiverged` (обобщённое деление порта не закончилось). Делением эталона
  на этом входе был бы бесконечный цикл, поэтому эталону домен не отдаётся; домен получает ЭТОТ исход (`NativeDomainRefused`; `with_kernel_backend` называет им домен);
* `NATIVE_PARTIAL_EFFECTS_REFUSED` — страховочный пояс: порт отказал, а видимое из Python состояние (бюджет, память канонизации, счётчики знаков,
  нормали плоскости, `traces`, `store`) сдвинулось. По контракту порта (`cftuv_native.NATIVE_REFUSALS`) этого не бывает: отказ порта оставляет состояние
  как до вызова. Если пояс всё же сработал, считать эталоном по грязному состоянию нельзя, и домен получает ЭТОТ исход отказом, а не тихий откат;
* `NATIVE_NOT_REACHED` — заказан нативный бэкенд, а домен закончился, ни разу не позвав ни одну нативную операцию (отказ до
  покрытия, попадание резки в память стадии, покрытие из шаблона шага ширины).

ЧТО ОТКАТ, А ЧТО ОТВЕТ. Откат на эталон безопасен ТОЛЬКО для `cftuv_native.NATIVE_REFUSALS` (`NativePortStale`, `NativeUnsupportedPython`,
`NativePortUnsupported`, `NativeDivisionDiverged`): каждый из них оставляет состояние как до вызова, и эталон на том же бюджете, плоскости и таблицах отвечает
как чистый прогон эталона (кроме `NativeDivisionDiverged`, см. выше). Исход ЭТАЛОНА (`MaterializationRefusal`, `ExactCanonicalizationWorkBudgetExhausted`,
`OverflowError`, `ValueError`, `KeyError`, `ZeroDivisionError`, ...) нативное ядро применяет с теми частичными эффектами, какие оставило бы исключение эталона:
он И ЕСТЬ ответ и уходит вызывающему как есть (имя отказа домена остаётся тем же; исключение, которого эталон не бросает, называется выше как
`PRODUCTION_DOMAIN_RAISED`, а не прячется откатом). Так же уходит всё прочее, чего этот модуль не знает по имени (в том числе `NativeMirrorError` и сбой
журнала памяти: их состояние могло быть тронуто).

ГДЕ СЧИТАЕТ ЗАКАЗАННЫЙ БЭКЕНД. Заказ — контекст вычисления (`use_backend`, `ContextVar`): поток, начатый внутри блока, его не
наследует и считает эталоном. Вне блока и в блоке `PYTHON` точки диспетчеризации зовут эталон напрямую, без журнала: этот путь
побитово совпадает с вызовом эталона (тест `test_backend_dispatch.py`).

Нативный порт закрепляет по дайджесту файлы эталона, которые зеркалит (`cftuv_native.pin.OPERATION_FILES`: покрытие — `wavefront/coverage.py`,
`wavefront/event_time.py` и основа точной арифметики; резка — `materialize/clip*.py`, `coalesce`, `frames`, `lift*`, `offset_normal`, `tessellate`,
`numeric`, `_cpython311` и та же основа): правка любого из них делает операцию `stale` до перевыпуска закреплений, а тест архитектуры требует нового закрепления
в том же слиянии с диспетчером в закреплённом файле. `clip.py` закреплён, поэтому правка `cut_domain` идёт вместе с перевыпуском закрепления резки; покрытие
стоит в незакреплённых файлах. Повтор покрытия в `coalesce.py` (контуры региона, без цены) стоит в закреплённом файле и считает эталон под любым бэкендом (ответ тот же).

Модуль не импортирует ничего из ядра на уровне модуля: эталон берётся при вызове, поэтому точки диспетчеризации можно
ставить в модули самого ядра без цикла импорта.
"""

from __future__ import annotations

import importlib
import inspect
import threading
from fractions import Fraction
from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import dataclass, field, fields
from enum import Enum
from operator import attrgetter

COVERAGE = "coverage"
CLIP = "clip"
DOMAIN_TOPOLOGY = "build_domain_topology_v1"
DOMAIN_PLAN = "compile_domain_sources_v1"
DOMAIN_GEOMETRY = "bind_geometry"
DOMAIN_PLAN_SCHEMA = 2
#: Третья целая операция: `wavefront.skeleton.build_skeleton` (стадия SKELETON подготовки; своя настройка, см. `use_backend`).
SKELETON = "skeleton"
EMBEDDING = "snap_embedding"
#: Пятая целая операция: чистый лист контактов резолвера эффективной alpha (`reference.boundary._native_contacts`).
EFFECTIVE_ALPHA = "effective_alpha"
#: Шестая целая операция: W1 материализации (`materialize.mesh.exact_mesh` и `materialize.mesh.canonical_triangles`). `STATION_RADICALS` (STATION_RADICALS_NATIVE_V1): радикалы таблицы станций под заказом W1 - свой счёт вызовов, откаты в откатах W1.
MATERIALIZE_W1 = "materialize_w1"
STATION_RADICALS = "station_radicals"
#: SHAPED_TAIL_DECLINE_TRACED_V1: ключ откатов слитого хвоста `_assemble` (`materialize.domain._native_tail`): его отказ - не вызов эталона W1 (стадии пишут себя сами), он только в откатах W1 записи (`note_decline`).
SHAPED_TAIL = "materialize_w1.shaped_tail"
#: COVERED_REGIONS_NATIVE_V1: `materialize.domain._covered_regions` под заказом W1 (`domain._native_covered`) - как `STATION_RADICALS`, свой счёт вызовов (вызовом W1 он не
#: считается: до порта слияние вызовом W1 не было), откаты - в откатах W1.
COVERED_REGIONS = "materialize_w1.covered_regions"
#: STATION_FLOWS_NATIVE_V1: `materialize.stations._flow_tables` под заказом W1 (`stations._native_flows`) - как `COVERED_REGIONS`: свой счёт вызовов, откаты - в откатах W1.
STATION_FLOWS = "materialize_w1.station_flows"
#: Седьмая целая операция: проверка снапшота анализа (`validation_snapshot.validate_analysis_snapshot` и `reference.validation.validate_reference_geometry_payload`), чисто или отказ.
SNAPSHOT_CHECK = "snapshot_check"
#: `scope` операции `snapshot_check`: только `validate_analysis_snapshot` (замечания под допуском запроса) либо ещё и `validate_reference_geometry_payload` каждого домена (проверка объекта на выгрузке).
SNAPSHOT_CHECK_ANALYSIS = 0
SNAPSHOT_CHECK_EXPORT = 1
#: Восьмая целая операция: допуск плоской рамки домена (`planar_metric.build_rational_affine_planar_metric`, первая ступень на источнике, привязанном к решётке), принять или отказать.
FRAME = "frame"
DENSITY = "density"
#: ANGULAR до приёмки включается только явным keyword-заказом.
ANGULAR = "angular"
#: `CHAIN_STATION_PLAN_V1` (`_chain_station.chain_station_plans`): пины утверждены гейтами (CHAIN_STATION_PINS_APPROVED_V1), продукт заказывает NATIVE по умолчанию; откат в Python назван.
CHAIN_STATION = "chain_station"
#: Ключ `native_status()` шима: дрейф замороженного эталона стадий, где продукт — Rust (CONTRACT_PARITY_V1; стадия остаётся `available`).
REFERENCE_DRIFT = "reference_drift"
#: Статус операции нативного ядра, когда `cftuv_native` не импортируется.
UNAVAILABLE = "unavailable"
#: Сколько символов текста исключения несёт запись об откате.
DETAIL_LIMIT = 240
#: Как начинается текст `TypeError` расширения о входе, который оно не умеет нести (`pyobj.rs`, `cost.py`).
SHIM_TEXT_PREFIX = "cftuv_native:"
#: Что есть в тексте `RuntimeError`, в который расширение превращает пойманную панику Rust (`clip.rs`, `coverage.rs`).
PANIC_TEXT_MARK = "native panic"


class KernelBackendV1(str, Enum):
    PYTHON = "PYTHON"
    NATIVE = "NATIVE"


class BackendOutcomeV1(str, Enum):
    """Именованные причины, по которым заказанный нативный бэкенд не посчитал (считал эталон либо домен отказан)."""

    NATIVE_UNAVAILABLE = "NATIVE_UNAVAILABLE"
    NATIVE_PORT_STALE = "NATIVE_PORT_STALE"
    NATIVE_UNSUPPORTED_PYTHON = "NATIVE_UNSUPPORTED_PYTHON"
    NATIVE_PORT_UNSUPPORTED = "NATIVE_PORT_UNSUPPORTED"
    NATIVE_TRACES_UNSUPPORTED = "NATIVE_TRACES_UNSUPPORTED"
    NATIVE_INTERNAL_ERROR = "NATIVE_INTERNAL_ERROR"
    NATIVE_DIVISION_DIVERGED = "NATIVE_DIVISION_DIVERGED"
    NATIVE_PARTIAL_EFFECTS_REFUSED = "NATIVE_PARTIAL_EFFECTS_REFUSED"
    NATIVE_NOT_REACHED = "NATIVE_NOT_REACHED"


#: Имена классов отказа порта (все члены `cftuv_native.NATIVE_REFUSALS`) и исход, которым каждый записывается. `NativeDivisionDiverged` — отказ ДОМЕНА.
_NAMED_REFUSALS = (
    ("NativePortStale", BackendOutcomeV1.NATIVE_PORT_STALE),
    ("NativeUnsupportedPython", BackendOutcomeV1.NATIVE_UNSUPPORTED_PYTHON),
    ("NativePortUnsupported", BackendOutcomeV1.NATIVE_PORT_UNSUPPORTED),
    ("NativeDivisionDiverged", BackendOutcomeV1.NATIVE_DIVISION_DIVERGED),
)
#: Что обязан экспортировать шим, чтобы им можно было пользоваться; без этого он `NATIVE_UNAVAILABLE`. `NATIVE_REFUSALS` — перечень отказов, после
#: которых откат на эталон безопасен; без него хост не знает, какие исключения порта оставляют состояние нетронутым.
_REQUIRED = ("coverage_at", "clip_geometry", "native_status", "native_build_id", "NATIVE_REFUSALS", *(name for name, _ in _NAMED_REFUSALS))


def normalize_backend(value) -> KernelBackendV1:
    """`KernelBackendV1` по имени либо члену; неизвестное имя — `ValueError`, а не молчаливый Python."""

    try:
        return value if isinstance(value, KernelBackendV1) else KernelBackendV1(str(value).strip().upper())
    except ValueError as exc:
        names = ", ".join(item.value for item in KernelBackendV1)
        raise ValueError(f"unknown kernel backend {value!r}: expected one of {names}") from exc


# --------------------------------------------------------------------------
# Нативное ядро: загрузка и статус
# --------------------------------------------------------------------------

_LOAD_LOCK = threading.Lock()
_LOADED: list = []
#: `{id(модуль): у его coverage_at есть параметр traces}`.
_TRACES: dict = {}


def _import_native() -> tuple:
    try:
        import cftuv_native as module
    except Exception as exc:  # noqa: BLE001 - любой отказ загрузки расширения — тот же именованный исход
        return None, f"{type(exc).__name__}: {exc}"[:DETAIL_LIMIT]
    missing = [name for name in _REQUIRED if not hasattr(module, name)]
    if missing:
        return None, f"cftuv_native lacks {', '.join(missing)}"
    refusals = module.NATIVE_REFUSALS
    if not (isinstance(refusals, tuple) and all(isinstance(item, type) and issubclass(item, BaseException) for item in refusals)):
        return None, "cftuv_native.NATIVE_REFUSALS is not a tuple of exception classes"
    unlisted = [name for name, _ in _NAMED_REFUSALS if getattr(module, name) not in refusals]
    if unlisted:
        return None, f"cftuv_native.NATIVE_REFUSALS does not list {', '.join(unlisted)}"
    return module, ""


def _takes_traces(module) -> bool:
    """У `cftuv_native.coverage_at` есть параметр `traces` (колесо с записью знаков шаблона шага ширины)."""

    found = _TRACES.get(id(module))
    if found is None:
        try:
            found = "traces" in inspect.signature(module.coverage_at).parameters
        except (TypeError, ValueError):  # подпись не читается: считаем, что записи нет, и называем это откатом
            found = False
        _TRACES[id(module)] = found
    return found


def _native() -> tuple:
    """`(модуль | None, текст причины)`: вердикт загрузки, один на процесс (`refresh_native` его забывает)."""

    if _LOADED:  # the verdict is one per process: the hot paths (a call per contact pair) do not take the lock to read it
        return _LOADED[0]
    with _LOAD_LOCK:
        if not _LOADED:
            _LOADED.append(_import_native())
        return _LOADED[0]


def refresh_native() -> None:
    """Забывает вердикт загрузки: следующий вызов импортирует заново (колесо установили, а процесс живёт)."""

    with _LOAD_LOCK:
        _LOADED.clear()
        _TRACES.clear()
    importlib.invalidate_caches()


@dataclass(frozen=True, slots=True)
class NativeStatusV1:
    """Статус нативных операций: `available`, `stale(<файлы>)`, `unsupported_python` либо `unavailable`.

    `version` — номер колеса (для панели), `build_id` — содержательный отпечаток сборки (`native_build_id()`, то, что входит в идентичность бэкенда).
    `skeleton` — статус третьей операции: колесо без ключа `skeleton` в `native_status()` (старое колесо) — именованный `unavailable`.
    `available` говорит о покрытии и резке (стадиях, которые продукт уже считает нативно); готовность скелета — `skeleton_available`.
    """

    coverage: str
    clip: str
    version: str = ""
    detail: str = ""
    build_id: str = ""
    skeleton: str = UNAVAILABLE
    embedding: str = UNAVAILABLE
    effective_alpha: str = UNAVAILABLE
    materialize_w1: str = UNAVAILABLE
    snapshot_check: str = UNAVAILABLE
    frame: str = UNAVAILABLE
    density: str = field(default=UNAVAILABLE, kw_only=True)
    angular: str = field(default=UNAVAILABLE, kw_only=True)
    chain_station: str = field(default=UNAVAILABLE, kw_only=True)
    domain_topology: str = field(default=UNAVAILABLE, kw_only=True)
    #: CONTRACT_PARITY_V1: the frozen Python reference of a Rust-product stage moved past its pin (`cftuv_native.pin.REFERENCE_DRIFT_KEY`): reported, the stage stays `available`; "" — no drift.
    reference_drift: str = field(default="", kw_only=True)

    @property
    def available(self) -> bool:
        return self.coverage == "available" and self.clip == "available"

    @property
    def skeleton_available(self) -> bool:
        return self.skeleton == "available"

    @property
    def embedding_available(self) -> bool:
        return self.embedding == "available"

    @property
    def effective_alpha_available(self) -> bool:
        return self.effective_alpha == "available"

    @property
    def materialize_w1_available(self) -> bool:
        return self.materialize_w1 == "available"

    @property
    def snapshot_check_available(self) -> bool:
        return self.snapshot_check == "available"

    @property
    def frame_available(self) -> bool:
        return self.frame == "available"

    @property
    def density_available(self) -> bool:
        return self.density == "available"

    @property
    def angular_available(self) -> bool:
        return self.angular == "available"

    @property
    def domain_topology_available(self) -> bool:
        return self.domain_topology == "available"

    @property
    def chain_station_available(self) -> bool:
        return self.chain_station == "available"

    def as_record(self) -> dict:
        return {
            "angular": self.angular,
            "chain_station": self.chain_station,
            "domain_topology": self.domain_topology,
            "density": self.density,
            "snap_embedding": self.embedding,
            "effective_alpha": self.effective_alpha,
            "materialize_w1": self.materialize_w1,
            "snapshot_check": self.snapshot_check,
            "frame": self.frame,
            "coverage": self.coverage,
            "clip": self.clip,
            "skeleton": self.skeleton,
            "version": self.version,
            "detail": self.detail,
            "build_id": self.build_id,
            "reference_drift": self.reference_drift,
        }


def native_status() -> NativeStatusV1:
    """Статус нативного ядра; без `cftuv_native` — именованный `unavailable` с причиной, а не исключение."""

    from .domain_preparation import has_domain_preparation

    module, detail = _native()
    if module is None:
        return NativeStatusV1(UNAVAILABLE, UNAVAILABLE, "", detail)
    try:
        raw = dict(module.native_status())
        if not callable(getattr(module, DOMAIN_PLAN, None)) or getattr(module, "DOMAIN_SOURCE_PLAN_SCHEMA", None) != DOMAIN_PLAN_SCHEMA or not has_domain_preparation(module):
            raw["domain_topology"] = UNAVAILABLE
        version = str(module.native_version()) if hasattr(module, "native_version") else ""
        build_id = str(module.native_build_id())
    except Exception as exc:  # noqa: BLE001 - статус, который не удалось снять, назван, а не брошен
        return NativeStatusV1(UNAVAILABLE, UNAVAILABLE, "", f"native_status failed: {type(exc).__name__}: {exc}"[:DETAIL_LIMIT])
    return NativeStatusV1(str(raw.get(COVERAGE, UNAVAILABLE)), str(raw.get(CLIP, UNAVAILABLE)), version, "", build_id, str(raw.get(SKELETON, UNAVAILABLE)), str(raw.get(EMBEDDING, UNAVAILABLE)), str(raw.get(EFFECTIVE_ALPHA, UNAVAILABLE)), str(raw.get(MATERIALIZE_W1, UNAVAILABLE)), str(raw.get(SNAPSHOT_CHECK, UNAVAILABLE)), str(raw.get(FRAME, UNAVAILABLE)), density=str(raw.get(DENSITY, UNAVAILABLE)), angular=str(raw.get(ANGULAR, UNAVAILABLE)), chain_station=str(raw.get(CHAIN_STATION, UNAVAILABLE)), domain_topology=str(raw.get("domain_topology", UNAVAILABLE)), reference_drift=str(raw.get(REFERENCE_DRIFT, "")))


def stage_identity(backend) -> str:
    """Идентичность стадии для ключей кэшей: `PYTHON`, `NATIVE:<native_build_id()>` либо `NATIVE:unavailable`."""

    if normalize_backend(backend) is KernelBackendV1.PYTHON:
        return KernelBackendV1.PYTHON.value
    module, _detail = _native()
    build_id = ""
    if module is not None:
        try:
            build_id = str(module.native_build_id())
        except Exception:  # noqa: BLE001 - отпечаток, который не снять, совпадает с отсутствующим
            build_id = ""
    return f"{KernelBackendV1.NATIVE.value}:{build_id or UNAVAILABLE}"


def backend_identity(
    backend,
    skeleton_backend=KernelBackendV1.PYTHON,
    embedding_backend=KernelBackendV1.PYTHON,
    effective_alpha_backend=KernelBackendV1.PYTHON,
    materialize_backend=KernelBackendV1.PYTHON,
    snapshot_check_backend=KernelBackendV1.PYTHON,
    *, frame_backend=KernelBackendV1.PYTHON, density_backend=KernelBackendV1.PYTHON, angular_backend=KernelBackendV1.PYTHON, chain_station_backend=KernelBackendV1.PYTHON, domain_topology_backend=None,
) -> str:
    """Идентичность исполнения для ключей кэшей: стадия покрытия и резки (`stage_identity(backend)`) и, если скелет считает нативное ядро, его стадия.

    Скелет на `PYTHON` (умолчание) не меняет строку: ключи прогона без нативного скелета те же, что и были. Нативный скелет добавляет `|skeleton=NATIVE:<id>`,
    и результат (подготовка, ответ домена), посчитанный одним составом бэкендов, не читается как результат другого. Так же стадии `effective_alpha`, `materialize_w1`, `snapshot_check`, `frame`, `density` и `angular`: `|effective_alpha=NATIVE:<id>`.
    """

    base = stage_identity(backend)
    if domain_topology_backend is not None and normalize_backend(domain_topology_backend) != normalize_backend(backend):
        base += f"|domain_topology={stage_identity(domain_topology_backend)}"
    for stage, choice in ((SKELETON, skeleton_backend), (EMBEDDING, embedding_backend), (EFFECTIVE_ALPHA, effective_alpha_backend), (MATERIALIZE_W1, materialize_backend), (SNAPSHOT_CHECK, snapshot_check_backend), (FRAME, frame_backend), (DENSITY, density_backend), (ANGULAR, angular_backend), (CHAIN_STATION, chain_station_backend)):
        if normalize_backend(choice) is KernelBackendV1.NATIVE:
            base += f"|{stage}={stage_identity(choice)}"
    return base


# --------------------------------------------------------------------------
# Журнал домена
# --------------------------------------------------------------------------


@dataclass(frozen=True, slots=True)
class BackendRecordV1:
    """Что заказанный нативный бэкенд сделал с ОДНИМ доменом: сколько операций посчитал он, сколько эталон, почему.

    `fallbacks` — `((исход, операция, сколько раз, текст первой причины), ...)` по порядку имён. Запись плоская (строки и числа):
    она едет из воркера пула ответом домена.

    `requested`, `native_calls`, `python_calls`, `fallbacks` — ПОКРЫТИЕ И РЕЗКА (стадии материализации); СКЕЛЕТ (стадия подготовки) — отдельными
    полями `skeleton_*`: у него свой заказ (`skeleton_requested`), свои счёты и свои исходы, и они не смешиваются с первыми. Подготовка и материализация
    домена считаются под РАЗНЫМИ блоками `use_backend`, и запись домена — их слияние (`merged`).
    """

    requested: str
    native_calls: int
    python_calls: int
    fallbacks: tuple = ()
    skeleton_requested: str = KernelBackendV1.PYTHON.value
    skeleton_native_calls: int = 0
    skeleton_python_calls: int = 0
    skeleton_fallbacks: tuple = ()
    embedding_requested: str = KernelBackendV1.PYTHON.value
    embedding_native_calls: int = 0
    embedding_python_calls: int = 0
    embedding_fallbacks: tuple = ()
    embedding_cache_hits: int = 0
    effective_alpha_requested: str = KernelBackendV1.PYTHON.value
    effective_alpha_native_calls: int = 0
    effective_alpha_python_calls: int = 0
    effective_alpha_fallbacks: tuple = ()
    materialize_requested: str = KernelBackendV1.PYTHON.value
    materialize_native_calls: int = 0
    materialize_python_calls: int = 0
    materialize_fallbacks: tuple = ()
    snapshot_check_requested: str = KernelBackendV1.PYTHON.value
    snapshot_check_native_calls: int = 0
    snapshot_check_python_calls: int = 0
    snapshot_check_fallbacks: tuple = ()
    frame_requested: str = KernelBackendV1.PYTHON.value
    frame_native_calls: int = 0
    frame_python_calls: int = 0
    frame_fallbacks: tuple = ()
    density_requested: str = field(default=KernelBackendV1.PYTHON.value, kw_only=True)
    density_native_calls: int = field(default=0, kw_only=True)
    density_python_calls: int = field(default=0, kw_only=True)
    density_fallbacks: tuple = field(default=(), kw_only=True)
    angular_requested: str = field(default=KernelBackendV1.PYTHON.value, kw_only=True)
    angular_native_calls: int = field(default=0, kw_only=True)
    angular_python_calls: int = field(default=0, kw_only=True)
    angular_fallbacks: tuple = field(default=(), kw_only=True)
    chain_station_requested: str = field(default=KernelBackendV1.PYTHON.value, kw_only=True)
    chain_station_native_calls: int = field(default=0, kw_only=True)
    chain_station_python_calls: int = field(default=0, kw_only=True)
    chain_station_fallbacks: tuple = field(default=(), kw_only=True)
    domain_topology_requested: str = field(default=KernelBackendV1.PYTHON.value, kw_only=True)
    domain_topology_native_calls: int = field(default=0, kw_only=True)
    domain_topology_refusals: tuple = field(default=(), kw_only=True)
    domain_plan_native_calls: int = field(default=0, kw_only=True)
    domain_geometry_native_calls: int = field(default=0, kw_only=True)

    @property
    def ran(self) -> str:
        """`native` (все операции домена посчитало нативное ядро), `python` (ни одной) либо `mixed`."""

        if not self.native_calls:
            return "python"
        return "native" if not self.python_calls else "mixed"

    @property
    def outcomes(self) -> tuple:
        """Имена исходов отката домена по порядку; заказ нативного бэкенда без единой нативной операции — `NATIVE_NOT_REACHED`."""

        names = sorted({item[0] for item in self.fallbacks})
        reached = self.native_calls or self.python_calls or self.fallbacks
        if self.requested == KernelBackendV1.NATIVE.value and not reached:
            names.append(BackendOutcomeV1.NATIVE_NOT_REACHED.value)
        return tuple(names)

    @property
    def skeleton_ran(self) -> str:
        """`native` / `python` / `mixed` по счёту скелета этого домена; пусто — скелет в этом прогоне не считался (подготовка из кэша, отказ до скелета)."""

        if not (self.skeleton_native_calls or self.skeleton_python_calls):
            return ""
        if not self.skeleton_native_calls:
            return "python"
        return "native" if not self.skeleton_python_calls else "mixed"

    @property
    def skeleton_outcomes(self) -> tuple:
        """Имена исходов отката скелета по порядку. Домен, до скелета не дошедший, не откат: `NATIVE_NOT_REACHED` у скелета нет (кэш подготовки — не отказ)."""

        return tuple(sorted({item[0] for item in self.skeleton_fallbacks}))

    @property
    def embedding_ran(self) -> str:
        if not (self.embedding_native_calls or self.embedding_python_calls):
            return ""
        if not self.embedding_native_calls:
            return "python"
        return "native" if not self.embedding_python_calls else "mixed"

    @property
    def embedding_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.embedding_fallbacks}))

    @property
    def effective_alpha_ran(self) -> str:
        """`native` / `python` / `mixed` по парам этого домена, посчитанным стадией; пусто — стадия не считала (память подготовки ответила на все пары, заказ `PYTHON`)."""

        if not (self.effective_alpha_native_calls or self.effective_alpha_python_calls):
            return ""
        if not self.effective_alpha_native_calls:
            return "python"
        return "native" if not self.effective_alpha_python_calls else "mixed"

    @property
    def effective_alpha_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.effective_alpha_fallbacks}))

    @property
    def materialize_ran(self) -> str:
        """`native` / `python` / `mixed` по вызовам W1 этого домена (`exact_mesh` и `canonical_triangles`); пусто — стадия не считала (заказ `PYTHON`, домен отказан до неё)."""

        if not (self.materialize_native_calls or self.materialize_python_calls):
            return ""
        if not self.materialize_native_calls:
            return "python"
        return "native" if not self.materialize_python_calls else "mixed"

    @property
    def materialize_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.materialize_fallbacks}))

    @property
    def snapshot_check_ran(self) -> str:
        """`native` / `python` / `mixed` по проверкам снапшота этого домена (две на домен: объект на выгрузке и замечания под допуском запроса); пусто — стадия не считала (заказ `PYTHON`, домен из кэша)."""

        if not (self.snapshot_check_native_calls or self.snapshot_check_python_calls):
            return ""
        if not self.snapshot_check_native_calls:
            return "python"
        return "native" if not self.snapshot_check_python_calls else "mixed"

    @property
    def snapshot_check_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.snapshot_check_fallbacks}))

    @property
    def frame_ran(self) -> str:
        """`native` / `python` / `mixed` по допускам рамки этого домена (один на патч выгрузки); пусто — стадия не считала (заказ `PYTHON`, домен из кэша)."""

        if not (self.frame_native_calls or self.frame_python_calls):
            return ""
        if not self.frame_native_calls:
            return "python"
        return "native" if not self.frame_python_calls else "mixed"

    @property
    def frame_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.frame_fallbacks}))

    @property
    def density_ran(self) -> str:
        if not (self.density_native_calls or self.density_python_calls):
            return ""
        if not self.density_native_calls:
            return "python"
        return "native" if not self.density_python_calls else "mixed"

    @property
    def density_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.density_fallbacks}))

    @property
    def angular_ran(self) -> str:
        if not (self.angular_native_calls or self.angular_python_calls):
            return ""
        if not self.angular_native_calls:
            return "python"
        return "native" if not self.angular_python_calls else "mixed"

    @property
    def angular_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.angular_fallbacks}))

    @property
    def chain_station_ran(self) -> str:
        if not (self.chain_station_native_calls or self.chain_station_python_calls):
            return ""
        if not self.chain_station_native_calls:
            return "python"
        return "native" if not self.chain_station_python_calls else "mixed"

    @property
    def chain_station_outcomes(self) -> tuple:
        return tuple(sorted({item[0] for item in self.chain_station_fallbacks}))

    def merged(self, other: "BackendRecordV1 | None") -> "BackendRecordV1":
        """Запись домена из двух блоков (`other` — второй по времени, обычно материализация): счёты складываются, откаты сливаются по `(исход, операция)`.

        Заказ (`requested`, `skeleton_requested`) берётся у этой записи: обе записи одного домена заказаны одним прогоном.
        """

        if other is None:
            return self
        return BackendRecordV1(
            self.requested,
            self.native_calls + other.native_calls,
            self.python_calls + other.python_calls,
            _merged_fallbacks(self.fallbacks, other.fallbacks),
            self.skeleton_requested,
            self.skeleton_native_calls + other.skeleton_native_calls,
            self.skeleton_python_calls + other.skeleton_python_calls,
            _merged_fallbacks(self.skeleton_fallbacks, other.skeleton_fallbacks),
            self.embedding_requested,
            self.embedding_native_calls + other.embedding_native_calls,
            self.embedding_python_calls + other.embedding_python_calls,
            _merged_fallbacks(self.embedding_fallbacks, other.embedding_fallbacks),
            self.embedding_cache_hits + other.embedding_cache_hits,
            self.effective_alpha_requested,
            self.effective_alpha_native_calls + other.effective_alpha_native_calls,
            self.effective_alpha_python_calls + other.effective_alpha_python_calls,
            _merged_fallbacks(self.effective_alpha_fallbacks, other.effective_alpha_fallbacks),
            self.materialize_requested,
            self.materialize_native_calls + other.materialize_native_calls,
            self.materialize_python_calls + other.materialize_python_calls,
            _merged_fallbacks(self.materialize_fallbacks, other.materialize_fallbacks),
            self.snapshot_check_requested,
            self.snapshot_check_native_calls + other.snapshot_check_native_calls,
            self.snapshot_check_python_calls + other.snapshot_check_python_calls,
            _merged_fallbacks(self.snapshot_check_fallbacks, other.snapshot_check_fallbacks),
            self.frame_requested,
            self.frame_native_calls + other.frame_native_calls,
            self.frame_python_calls + other.frame_python_calls,
            _merged_fallbacks(self.frame_fallbacks, other.frame_fallbacks),
            density_requested=self.density_requested,
            density_native_calls=self.density_native_calls + other.density_native_calls,
            density_python_calls=self.density_python_calls + other.density_python_calls,
            density_fallbacks=_merged_fallbacks(self.density_fallbacks, other.density_fallbacks),
            angular_requested=self.angular_requested,
            angular_native_calls=self.angular_native_calls + other.angular_native_calls,
            angular_python_calls=self.angular_python_calls + other.angular_python_calls,
            angular_fallbacks=_merged_fallbacks(self.angular_fallbacks, other.angular_fallbacks),
            chain_station_requested=self.chain_station_requested,
            chain_station_native_calls=self.chain_station_native_calls + other.chain_station_native_calls,
            chain_station_python_calls=self.chain_station_python_calls + other.chain_station_python_calls,
            chain_station_fallbacks=_merged_fallbacks(self.chain_station_fallbacks, other.chain_station_fallbacks),
            domain_topology_requested=self.domain_topology_requested,
            domain_topology_native_calls=self.domain_topology_native_calls + other.domain_topology_native_calls,
            domain_plan_native_calls=self.domain_plan_native_calls + other.domain_plan_native_calls,
            domain_geometry_native_calls=self.domain_geometry_native_calls + other.domain_geometry_native_calls,
            domain_topology_refusals=_merged_fallbacks(self.domain_topology_refusals, other.domain_topology_refusals),
        )

    def as_record(self) -> dict:
        return {
            "domain_topology_requested": self.domain_topology_requested,
            "domain_topology_native_calls": self.domain_topology_native_calls,
            "domain_plan_native_calls": self.domain_plan_native_calls,
            "domain_geometry_native_calls": self.domain_geometry_native_calls,
            "domain_topology_refusals": [list(item) for item in self.domain_topology_refusals],
            "requested": self.requested,
            "ran": self.ran,
            "native_calls": self.native_calls,
            "python_calls": self.python_calls,
            "outcomes": list(self.outcomes),
            "fallbacks": [list(item) for item in self.fallbacks],
            "embedding_requested": self.embedding_requested,
            "embedding_ran": self.embedding_ran,
            "embedding_native_calls": self.embedding_native_calls,
            "embedding_python_calls": self.embedding_python_calls,
            "embedding_fallbacks": [list(item) for item in self.embedding_fallbacks],
            "embedding_outcomes": list(self.embedding_outcomes),
            "embedding_cache_hits": self.embedding_cache_hits,
            "skeleton_requested": self.skeleton_requested,
            "skeleton_ran": self.skeleton_ran,
            "skeleton_native_calls": self.skeleton_native_calls,
            "skeleton_python_calls": self.skeleton_python_calls,
            "skeleton_outcomes": list(self.skeleton_outcomes),
            "skeleton_fallbacks": [list(item) for item in self.skeleton_fallbacks],
            "density_requested": self.density_requested,
            "density_ran": self.density_ran,
            "density_native_calls": self.density_native_calls,
            "density_python_calls": self.density_python_calls,
            "density_outcomes": list(self.density_outcomes),
            "density_fallbacks": [list(item) for item in self.density_fallbacks],
            "angular_requested": self.angular_requested,
            "angular_ran": self.angular_ran,
            "angular_native_calls": self.angular_native_calls,
            "angular_python_calls": self.angular_python_calls,
            "angular_outcomes": list(self.angular_outcomes),
            "angular_fallbacks": [list(item) for item in self.angular_fallbacks],
            "chain_station_requested": self.chain_station_requested,
            "chain_station_ran": self.chain_station_ran,
            "chain_station_native_calls": self.chain_station_native_calls,
            "chain_station_python_calls": self.chain_station_python_calls,
            "chain_station_outcomes": list(self.chain_station_outcomes),
            "chain_station_fallbacks": [list(item) for item in self.chain_station_fallbacks],
            "effective_alpha_requested": self.effective_alpha_requested,
            "effective_alpha_ran": self.effective_alpha_ran,
            "effective_alpha_native_calls": self.effective_alpha_native_calls,
            "effective_alpha_python_calls": self.effective_alpha_python_calls,
            "effective_alpha_outcomes": list(self.effective_alpha_outcomes),
            "effective_alpha_fallbacks": [list(item) for item in self.effective_alpha_fallbacks],
            "materialize_requested": self.materialize_requested,
            "materialize_ran": self.materialize_ran,
            "materialize_native_calls": self.materialize_native_calls,
            "materialize_python_calls": self.materialize_python_calls,
            "materialize_outcomes": list(self.materialize_outcomes),
            "materialize_fallbacks": [list(item) for item in self.materialize_fallbacks],
            "snapshot_check_requested": self.snapshot_check_requested,
            "snapshot_check_ran": self.snapshot_check_ran,
            "snapshot_check_native_calls": self.snapshot_check_native_calls,
            "snapshot_check_python_calls": self.snapshot_check_python_calls,
            "snapshot_check_outcomes": list(self.snapshot_check_outcomes),
            "snapshot_check_fallbacks": [list(item) for item in self.snapshot_check_fallbacks],
            "frame_requested": self.frame_requested,
            "frame_ran": self.frame_ran,
            "frame_native_calls": self.frame_native_calls,
            "frame_python_calls": self.frame_python_calls,
            "frame_outcomes": list(self.frame_outcomes),
            "frame_fallbacks": [list(item) for item in self.frame_fallbacks],
        }


#: SLOTS_STATE_TUPLE_V1: запись едет из воркера в каждом ответе домена, а пикл `dataclass(slots=True)` зовёт `dataclasses.fields` на КАЖДОМ объекте;
#: здесь состояние - кортеж значений полей в порядке `fields`, имена посчитаны раз на класс.
_BACKEND_RECORD_FIELDS = tuple(item.name for item in fields(BackendRecordV1))
_BACKEND_RECORD_STATE = attrgetter(*_BACKEND_RECORD_FIELDS)


def _backend_record_getstate(self) -> tuple:
    return _BACKEND_RECORD_STATE(self)


def _backend_record_setstate(self, state) -> None:
    # Persisted preparation records from before the topology port have no topology calls.
    object.__setattr__(self, "domain_topology_requested", KernelBackendV1.PYTHON.value)
    object.__setattr__(self, "domain_topology_native_calls", 0)
    object.__setattr__(self, "domain_plan_native_calls", 0)
    object.__setattr__(self, "domain_geometry_native_calls", 0)
    object.__setattr__(self, "domain_topology_refusals", ())
    for name, value in zip(_BACKEND_RECORD_FIELDS, state):
        object.__setattr__(self, name, value)


#: После класса, а не в его теле: `dataclass(slots=True)` в Python 3.10 ставит свои `__getstate__`/`__setstate__` поверх объявленных в теле.
BackendRecordV1.__getstate__ = _backend_record_getstate
BackendRecordV1.__setstate__ = _backend_record_setstate


def _merged_fallbacks(first: tuple, second: tuple) -> tuple:
    """Откаты двух записей: `(исход, операция)` один раз, счёт складывается, текст — первой причины."""

    if not first and not second:
        return ()  # обычный домен: откатов нет ни в одной записи (родитель сливает записи каждого домена на каждом нажатии)
    slots: dict = {}
    for outcome, operation, count, detail in (*first, *second):
        slot = slots.setdefault((outcome, operation), [0, detail])
        slot[0] += count
    return tuple((outcome, operation, slot[0], slot[1]) for (outcome, operation), slot in sorted(slots.items()))


class BackendLedgerV1:
    """Журнал ОДНОГО домена, пока идёт блок `use_backend`: считает операции и откаты (домен считается в одном потоке).

    `requested` заказывает покрытие и резку, `skeleton_requested` — скелет; точка диспетчеризации стадии, чей заказ `PYTHON`, зовёт эталон напрямую и журнала не пишет.
    """

    __slots__ = ("requested", "skeleton_requested", "embedding_requested", "effective_alpha_requested", "materialize_requested", "snapshot_check_requested", "frame_requested", "density_requested", "angular_requested", "chain_station_requested", "domain_topology_requested", "embedding_cache_hits", "native", "python", "fallbacks", "refusal")

    def __init__(
        self,
        requested: str,
        skeleton_requested: str = KernelBackendV1.PYTHON.value,
        embedding_requested: str = KernelBackendV1.PYTHON.value,
        effective_alpha_requested: str = KernelBackendV1.PYTHON.value,
        materialize_requested: str = KernelBackendV1.PYTHON.value,
        snapshot_check_requested: str = KernelBackendV1.PYTHON.value,
        frame_requested: str = KernelBackendV1.PYTHON.value,
        *, density_requested: str = KernelBackendV1.PYTHON.value, angular_requested: str = KernelBackendV1.PYTHON.value, chain_station_requested: str = KernelBackendV1.PYTHON.value,
        domain_topology_requested: str = KernelBackendV1.PYTHON.value,
    ) -> None:
        self.requested = requested
        self.skeleton_requested = skeleton_requested
        self.embedding_requested = embedding_requested
        self.effective_alpha_requested = effective_alpha_requested
        self.materialize_requested = materialize_requested
        self.snapshot_check_requested = snapshot_check_requested
        self.frame_requested = frame_requested
        self.density_requested = density_requested
        self.angular_requested = angular_requested
        self.chain_station_requested = chain_station_requested
        self.domain_topology_requested = domain_topology_requested
        self.embedding_cache_hits = 0
        self.native: dict = {}
        self.python: dict = {}
        self.fallbacks: dict = {}
        #: `(исход, текст)` первого отказа ДОМЕНА (`NATIVE_DIVISION_DIVERGED`, `NATIVE_PARTIAL_EFFECTS_REFUSED`) либо `None`: ответ домена после него недействителен.
        self.refusal = None

    @property
    def coverage_clip_native(self) -> bool:
        return self.requested == KernelBackendV1.NATIVE.value

    @property
    def skeleton_native(self) -> bool:
        return self.skeleton_requested == KernelBackendV1.NATIVE.value

    @property
    def embedding_native(self) -> bool:
        return self.embedding_requested == KernelBackendV1.NATIVE.value

    @property
    def effective_alpha_native(self) -> bool:
        return self.effective_alpha_requested == KernelBackendV1.NATIVE.value

    @property
    def materialize_native(self) -> bool:
        return self.materialize_requested == KernelBackendV1.NATIVE.value

    @property
    def snapshot_check_native(self) -> bool:
        return self.snapshot_check_requested == KernelBackendV1.NATIVE.value

    @property
    def frame_native(self) -> bool:
        return self.frame_requested == KernelBackendV1.NATIVE.value

    @property
    def density_native(self) -> bool:
        return self.density_requested == KernelBackendV1.NATIVE.value

    @property
    def angular_native(self) -> bool:
        return self.angular_requested == KernelBackendV1.NATIVE.value

    @property
    def chain_station_native(self) -> bool:
        return self.chain_station_requested == KernelBackendV1.NATIVE.value

    def note_native(self, operation: str) -> None:
        self.native[operation] = self.native.get(operation, 0) + 1

    def note_python(self, operation: str, outcome: BackendOutcomeV1, detail: str = "") -> None:
        self.python[operation] = self.python.get(operation, 0) + 1
        self.note_decline(operation, outcome, detail)

    def note_decline(self, operation: str, outcome: BackendOutcomeV1, detail: str = "") -> None:
        """Исход, названный в откатах без счёта вызовов: отказ `SHAPED_TAIL` (его вызовы - свои у стадий, ответивших вместо него), общая часть `note_python` и `note_refusal`."""
        self.fallbacks.setdefault((outcome.value, operation), [0, detail[:DETAIL_LIMIT]])[0] += 1

    def note_refusal(self, operation: str, outcome: BackendOutcomeV1, detail: str) -> None:
        """Отказ домена: считал не эталон и не порт, а домен отказан именем (`NATIVE_DIVISION_DIVERGED`, `NATIVE_PARTIAL_EFFECTS_REFUSED`)."""

        self.note_decline(operation, outcome, detail)
        if self.refusal is None:
            self.refusal = (outcome.value, f"{operation}: {detail}"[:DETAIL_LIMIT])

    def record(self) -> BackendRecordV1:
        def fallbacks(operations: tuple) -> tuple:
            return tuple((outcome, operation, slot[0], slot[1]) for (outcome, operation), slot in sorted(self.fallbacks.items()) if operation in operations)

        return BackendRecordV1(
            self.requested,
            sum(count for operation, count in self.native.items() if operation in (COVERAGE, CLIP)),
            sum(count for operation, count in self.python.items() if operation in (COVERAGE, CLIP)),
            fallbacks((COVERAGE, CLIP)),
            self.skeleton_requested,
            self.native.get(SKELETON, 0),
            self.python.get(SKELETON, 0),
            fallbacks((SKELETON,)),
            self.embedding_requested,
            self.native.get(EMBEDDING, 0),
            self.python.get(EMBEDDING, 0),
            fallbacks((EMBEDDING,)),
            self.embedding_cache_hits,
            self.effective_alpha_requested,
            self.native.get(EFFECTIVE_ALPHA, 0),
            self.python.get(EFFECTIVE_ALPHA, 0),
            fallbacks((EFFECTIVE_ALPHA,)),
            self.materialize_requested,
            self.native.get(MATERIALIZE_W1, 0),
            self.python.get(MATERIALIZE_W1, 0),
            fallbacks((MATERIALIZE_W1, STATION_RADICALS, SHAPED_TAIL, COVERED_REGIONS, STATION_FLOWS)),
            self.snapshot_check_requested,
            self.native.get(SNAPSHOT_CHECK, 0),
            self.python.get(SNAPSHOT_CHECK, 0),
            fallbacks((SNAPSHOT_CHECK,)),
            self.frame_requested,
            self.native.get(FRAME, 0),
            self.python.get(FRAME, 0),
            fallbacks((FRAME,)),
            density_requested=self.density_requested,
            density_native_calls=self.native.get(DENSITY, 0),
            density_python_calls=self.python.get(DENSITY, 0),
            density_fallbacks=fallbacks((DENSITY,)),
            angular_requested=self.angular_requested,
            angular_native_calls=self.native.get(ANGULAR, 0),
            angular_python_calls=self.python.get(ANGULAR, 0),
            angular_fallbacks=fallbacks((ANGULAR,)),
            chain_station_requested=self.chain_station_requested,
            chain_station_native_calls=self.native.get(CHAIN_STATION, 0),
            chain_station_python_calls=self.python.get(CHAIN_STATION, 0),
            chain_station_fallbacks=fallbacks((CHAIN_STATION,)),
            domain_topology_requested=self.domain_topology_requested,
            domain_topology_native_calls=self.native.get(DOMAIN_TOPOLOGY, 0),
            domain_plan_native_calls=self.native.get(DOMAIN_PLAN, 0),
            domain_geometry_native_calls=self.native.get(DOMAIN_GEOMETRY, 0),
            domain_topology_refusals=fallbacks((DOMAIN_PLAN, DOMAIN_GEOMETRY, DOMAIN_TOPOLOGY)),
        )


#: Журнал домена, пока идёт блок `use_backend` с нативным бэкендом (хоть одной стадии); `None` — считает эталон, без журнала.
_SCOPE: ContextVar = ContextVar("cftuv_kernel_backend", default=None)


@contextmanager
def use_backend(
    backend,
    skeleton_backend=KernelBackendV1.PYTHON,
    embedding_backend=KernelBackendV1.PYTHON,
    effective_alpha_backend=KernelBackendV1.PYTHON,
    materialize_backend=KernelBackendV1.PYTHON,
    snapshot_check_backend=KernelBackendV1.PYTHON,
    *,
    frame_backend=KernelBackendV1.PYTHON,
    density_backend=KernelBackendV1.PYTHON,
    angular_backend=KernelBackendV1.PYTHON,
    chain_station_backend=KernelBackendV1.PYTHON,
    domain_topology_backend=KernelBackendV1.PYTHON,
    borrowed_ledger=None,
):
    """Внутри блока вычисление идёт заказанными бэкендами: покрытие/резка, скелет, B1 (`embedding_backend`) лист резолвера эффективной alpha (`effective_alpha_backend`) и W1 материализации (`materialize_backend`), проверка снапшота (`snapshot_check_backend`) допуск плоской рамки (`frame_backend`), Density (`density_backend`) и ANGULAR (`angular_backend`, opt-in до приёмки).

    `borrowed_ledger` допустим только внутри scope владельца с тем же выбором: вложенная подготовка не заводит второй журнал.

    Отдаёт журнал домена, если нативным заказана хоть одна стадия, и `None`, если все стадии `PYTHON` (тогда точки диспетчеризации зовут эталон напрямую).
    Стадия с заказом `PYTHON` в журнал не пишет и в блоке с нативной другой стадией: она считает эталон тем же путём, что вне блока.
    """

    choice, skeleton = normalize_backend(backend), normalize_backend(skeleton_backend)
    embedding = normalize_backend(embedding_backend)
    effective_alpha = normalize_backend(effective_alpha_backend)
    materialize = normalize_backend(materialize_backend)
    snapshot_check = normalize_backend(snapshot_check_backend)
    frame = normalize_backend(frame_backend)
    density = normalize_backend(density_backend)
    angular = normalize_backend(angular_backend)
    chain_station = normalize_backend(chain_station_backend)
    topology = normalize_backend(domain_topology_backend)
    if borrowed_ledger is not None:
        requested = (choice.value, skeleton.value, embedding.value, effective_alpha.value, materialize.value, snapshot_check.value, frame.value, density.value, angular.value, chain_station.value, topology.value)
        actual = (
            borrowed_ledger.requested,
            borrowed_ledger.skeleton_requested,
            borrowed_ledger.embedding_requested,
            borrowed_ledger.effective_alpha_requested,
            borrowed_ledger.materialize_requested,
            borrowed_ledger.snapshot_check_requested,
            borrowed_ledger.frame_requested,
            borrowed_ledger.density_requested,
            borrowed_ledger.angular_requested,
            borrowed_ledger.chain_station_requested,
            borrowed_ledger.domain_topology_requested,
        )
        if _SCOPE.get() is not borrowed_ledger or actual != requested:
            raise ValueError("BACKEND_BORROW_SCOPE_MISMATCH: preparation must borrow its active owner ledger")
        yield borrowed_ledger
        return
    native = KernelBackendV1.NATIVE
    ledger = (
        BackendLedgerV1(choice.value, skeleton.value, embedding.value, effective_alpha.value, materialize.value, snapshot_check.value, frame.value, density_requested=density.value, angular_requested=angular.value, chain_station_requested=chain_station.value, domain_topology_requested=topology.value)
        if native in (choice, skeleton, embedding, effective_alpha, materialize, snapshot_check, frame, density, angular, chain_station, topology)
        else None
    )
    token = _SCOPE.set(ledger)
    try:
        yield ledger
    finally:
        _SCOPE.reset(token)


def active_backend() -> KernelBackendV1:
    """Бэкенд покрытия и резки, заказанный в этом потоке (вне блока — `PYTHON`)."""

    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.coverage_clip_native else KernelBackendV1.PYTHON


def active_skeleton_backend() -> KernelBackendV1:
    """Бэкенд скелета, заказанный в этом потоке (вне блока — `PYTHON`)."""

    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.skeleton_native else KernelBackendV1.PYTHON


def active_embedding_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.embedding_native else KernelBackendV1.PYTHON


def active_effective_alpha_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.effective_alpha_native else KernelBackendV1.PYTHON


def active_materialize_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.materialize_native else KernelBackendV1.PYTHON


def active_snapshot_check_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.snapshot_check_native else KernelBackendV1.PYTHON


def active_frame_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.frame_native else KernelBackendV1.PYTHON


def active_density_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.density_native else KernelBackendV1.PYTHON


def active_angular_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.angular_native else KernelBackendV1.PYTHON


def active_chain_station_backend() -> KernelBackendV1:
    ledger = _SCOPE.get()
    return KernelBackendV1.NATIVE if ledger is not None and ledger.chain_station_native else KernelBackendV1.PYTHON


def note_embedding_cache_hit() -> None:
    """Только наблюдение уже состоявшегося попадания: ключ и значение памяти не меняются."""

    ledger = _SCOPE.get()
    if ledger is not None and ledger.embedding_native:
        ledger.embedding_cache_hits += 1


# --------------------------------------------------------------------------
# Точки диспетчеризации
# --------------------------------------------------------------------------


def _python_coverage():
    """Эталон покрытия, `wavefront.coverage._coverage_at` (имя в модуле ядра не подменяется: диспетчер стоит у вызывающего)."""

    from .wavefront.coverage import _coverage_at

    return _coverage_at


def _python_clip():
    """Эталон резки, `materialize.clip.clip_geometry` (имя в модуле ядра не подменяется: диспетчер стоит у вызывающего)."""

    from .materialize.clip import clip_geometry

    return clip_geometry


def _python_skeleton():
    """Эталон скелета, `wavefront.skeleton.build_skeleton` (имя в модуле ядра не подменяется: диспетчер стоит у вызывающего)."""

    from .wavefront.skeleton import build_skeleton

    return build_skeleton


class NativeDomainRefused(RuntimeError):
    """Домен отказан по имени (`.outcome`): эталону его не отдать (`NATIVE_DIVISION_DIVERGED`) либо состояние грязное (`NATIVE_PARTIAL_EFFECTS_REFUSED`)."""

    def __init__(self, outcome: BackendOutcomeV1, message: str) -> None:
        super().__init__(message)
        self.outcome = outcome


def _effects_snapshot(budget, plane=None, *sized) -> tuple:
    """Всё, что нативная операция меняет до отказа: статьи бюджета, память канонизации, счётчики знаков, нормали плоскости, размеры `traces`/`store`.

    Страховочный пояс: по контракту порта отказ из `NATIVE_REFUSALS` ничего из этого не двигает. Дёшево (длины и короткие кортежи; нормали плоскости копируются
    раз на резку). Сравнение до и после отказа решает, можно ли считать эталоном.
    """

    from . import exact_sqrt_sum as exact

    normals = getattr(plane, "_normal_by_position", None)
    return (
        # строка `superlevel` бюджета пишется скелетом на месте (`build_skeleton`); у покрытия и резки она неподвижна
        None if budget is None else (tuple(budget.spent_by_article()), getattr(budget, "superlevel", None)),
        tuple(
            len(table)
            for table in (exact._KNOWN_PRIMES, exact._KNOWN_PRIME_SET, exact._FACTORIZATION_MEMO, exact._SQUAREFREE_MEMO, exact._PRIME_SUPPORT_MEMO)
        ),
        tuple(exact.SIGN_COUNTS.items()),
        tuple(exact.UNBUDGETED_WORK.spent_by_article()),
        None if normals is None else dict(normals),
        tuple(None if item is None else len(item) for item in sized),
    )


class _TracesUnsupported(RuntimeError):
    """Внутренний отказ диспетчера (не исключение шима): колесо не умеет `traces`; записывается как `NATIVE_TRACES_UNSUPPORTED`."""


class _OperationAbsent(RuntimeError):
    """Внутренний отказ диспетчера (не исключение шима): колесо не даёт самой операции (старое колесо без `build_skeleton`); записывается как `NATIVE_UNAVAILABLE`."""


def _port_outcome(module, exc) -> BackendOutcomeV1:
    """Исход, которым записывается отказ порта; член `NATIVE_REFUSALS`, которого хост по имени не знает, — `NATIVE_INTERNAL_ERROR` (виден как дефект)."""

    for name, outcome in _NAMED_REFUSALS:
        if isinstance(exc, getattr(module, name)):
            return outcome
    return BackendOutcomeV1.NATIVE_INTERNAL_ERROR


def _is_native_defect(exc) -> bool:
    """Дефект порта, поднятый до любого эффекта, но не отказ из `NATIVE_REFUSALS`: вход, который расширение не несёт, либо пойманная паника Rust.

    Только эти два вида: исход эталона и всё остальное (`NativeMirrorError`, сбой журнала памяти, `ValueError` буфера) здесь не дефект порта и уходят как есть.
    """

    if type(exc) is TypeError:
        return str(exc).startswith(SHIM_TEXT_PREFIX)
    return type(exc) is RuntimeError and PANIC_TEXT_MARK in str(exc)


def _declined(ledger: BackendLedgerV1, operation: str, outcome: BackendOutcomeV1, text: str, effects, before, cause) -> tuple:
    """Откат на эталон, названный `outcome`; `(False, None)`. Страховочный пояс: если видимое состояние сдвинулось, отката нет — домен отказан `NATIVE_PARTIAL_EFFECTS_REFUSED`."""

    if effects is not None and effects() != before:
        refused = BackendOutcomeV1.NATIVE_PARTIAL_EFFECTS_REFUSED
        ledger.note_refusal(operation, refused, text)
        raise NativeDomainRefused(refused, f"{operation}: the native port declined after partial effects ({text})") from cause
    ledger.note_python(operation, outcome, text)
    return False, None


def _attempt(ledger: BackendLedgerV1, operation: str, call, effects=None, *, internal_fallback=True, effects_started=None) -> tuple:
    """`(True, ответ)`, когда посчитало нативное ядро; `(False, None)` — откат назван и записан, считает эталон.

    Три рода исключений нативного вызова:

    * отказ порта (`module.NATIVE_REFUSALS`): состояние как до вызова, откат на эталон назван (`NativeDivisionDiverged` — исключение: эталон на нём не завершится,
      домен отказан `NATIVE_DIVISION_DIVERGED`);
    * дефект порта до эффектов (`TypeError("cftuv_native: ...")`, паника Rust): откат на эталон назван `NATIVE_INTERNAL_ERROR`;
    * всё остальное — исход эталона (его частичные эффекты оставлены нативным вызовом так, как оставило бы исключение эталона) и чужие исключения: как есть.

    `effects()` — снимок побочных эффектов операции (`_effects_snapshot`), страховочный пояс отката: если после отказа он сдвинулся, откат запрещён.
    `effects_started()` запрещает любые откаты после входа в assembly: исходное исключение уходит как есть.
    `internal_fallback=False` оставляет откат только известным отказам порта; дефекты чистой density операции уходят вызывающему.
    """

    module, detail = _native()
    if module is None:
        ledger.note_python(operation, BackendOutcomeV1.NATIVE_UNAVAILABLE, detail)
        return False, None
    before = None if effects is None else effects()
    try:
        answer = call(module)
    except _TracesUnsupported as exc:
        if effects_started is not None and effects_started():
            raise
        return _declined(ledger, operation, BackendOutcomeV1.NATIVE_TRACES_UNSUPPORTED, str(exc), effects, before, exc)
    except _OperationAbsent as exc:
        if effects_started is not None and effects_started():
            raise
        return _declined(ledger, operation, BackendOutcomeV1.NATIVE_UNAVAILABLE, str(exc), effects, before, exc)
    except module.NATIVE_REFUSALS as exc:
        if effects_started is not None and effects_started():
            raise
        text = f"{type(exc).__name__}: {exc}"
        outcome = _port_outcome(module, exc)
        if not internal_fallback and outcome is BackendOutcomeV1.NATIVE_INTERNAL_ERROR:
            raise
        if outcome is BackendOutcomeV1.NATIVE_DIVISION_DIVERGED:
            ledger.note_refusal(operation, outcome, text)
            raise NativeDomainRefused(outcome, f"{operation}: the native division did not finish, and the oracle would not either ({text})") from exc
        return _declined(ledger, operation, outcome, text, effects, before, exc)
    except Exception as exc:
        if effects_started is not None and effects_started():
            raise
        if not internal_fallback or not _is_native_defect(exc):
            raise
        return _declined(ledger, operation, BackendOutcomeV1.NATIVE_INTERNAL_ERROR, f"{type(exc).__name__}: {exc}", effects, before, exc)
    ledger.note_native(operation)
    return True, answer


def coverage_compute(partition, alpha, work_budget=None, store=None, traces=None):
    """`wavefront.coverage._coverage_at(partition, alpha, work_budget, store, traces)`, посчитанное заказанным бэкендом."""

    ledger = _SCOPE.get()
    oracle = _python_coverage()
    if ledger is None or not ledger.coverage_clip_native:
        return oracle(partition, alpha, work_budget, store, traces)

    def call(module):
        if traces is None:
            return module.coverage_at(partition, alpha, work_budget, store)
        if not _takes_traces(module):
            raise _TracesUnsupported("this cftuv_native wheel has no `traces` in coverage_at (the template recording pass needs it)")
        return module.coverage_at(partition, alpha, work_budget, store, traces)

    done, answer = _attempt(ledger, COVERAGE, call, lambda: _effects_snapshot(work_budget, None, store, traces))
    return answer if done else oracle(partition, alpha, work_budget, store, traces)


def covered_at(partition, alpha, work_budget=None, store=None):
    """`wavefront.coverage.coverage_at(partition, alpha, work_budget, store)` с диспетчером вместо `_coverage_at`.

    Обёртка эталона — источник покрытия шага ширины (`current_coverage_source`: покрытие из шаблона либо запись шаблона), затем сам счёт —
    повторена здесь дословно, потому что стоит в закреплённом файле (`coverage.py`), а закреплённые файлы не правятся. Тест
    `test_covered_at_mirrors_the_coverage_at_wrapper` держит её по поведению и по тексту: правка обёртки в эталоне красит его.
    """

    from .wavefront.coverage import current_coverage_source

    alpha = Fraction(alpha)
    source = current_coverage_source()
    if source is not None:
        produced = source.coverage(partition, alpha, work_budget, store)
        if produced is not None:
            return produced
    return coverage_compute(partition, alpha, work_budget, store)


def clip_compute(plane, budget, **inputs):
    """`materialize.clip.clip_geometry(plane, budget, **inputs)`, посчитанное заказанным бэкендом.

    Подходит как `compute` для `clip_memo.run_clip(compute, plane, budget, policy, **inputs)`: стадия получает ровно именованные
    аргументы ключа памяти.
    """

    ledger = _SCOPE.get()
    oracle = _python_clip()
    if ledger is None or not ledger.coverage_clip_native:
        return oracle(plane, budget, **inputs)
    done, answer = _attempt(ledger, CLIP, lambda module: module.clip_geometry(plane, budget, **inputs), lambda: _effects_snapshot(budget, plane))
    return answer if done else oracle(plane, budget, **inputs)


def skeleton_compute(polygon, *, split_search=None, work_budget=None, dense_hydration=False, reference_polygon=None):
    """`wavefront.skeleton.build_skeleton(polygon, split_search=..., work_budget=..., dense_hydration=...)`, посчитанное заказанным бэкендом скелета.

    Сигнатура и ответ эталона; `split_search=None` — умолчание эталона (поиск мотоциклом), его эталону не передают. Вне блока и в блоке, где скелет заказан `PYTHON`,
    вызов побитово равен вызову эталона и журнала не пишет. Заказан `NATIVE`: колесо без `build_skeleton` — откат `NATIVE_UNAVAILABLE`; отказ порта
    (`NativePortStale`: файлы скелета ушли от пина, в том числе `python -O`; `NativeUnsupportedPython`; `NativePortUnsupported`) оставляет состояние как до вызова и откатывается
    на эталон с именем; `NativeDivisionDiverged` — отказ домена (эталон на этом входе не закончил бы), `NativeDomainRefused`; дефект порта до эффектов — `NATIVE_INTERNAL_ERROR`.
    Исход эталона (исключение с его текстом, статья бюджета, строка `superlevel`, память канонизации, `SIGN_COUNTS`, `UNBUDGETED_WORK`) нативный вызов оставляет так, как оставило бы
    исключение эталона, и оно уходит вызывающему как есть.
    """

    ledger = _SCOPE.get()
    oracle = _python_skeleton()
    keywords = {"work_budget": work_budget, "dense_hydration": dense_hydration}
    if split_search is not None:
        keywords["split_search"] = split_search
    if ledger is None or not ledger.skeleton_native:
        return oracle(reference_polygon() if reference_polygon is not None else polygon, **keywords)

    def call(module):
        if not hasattr(module, "build_skeleton"):
            raise _OperationAbsent("this cftuv_native wheel has no `build_skeleton` (it predates the skeleton operation)")
        return module.build_skeleton(polygon, split_search=split_search, work_budget=work_budget, dense_hydration=dense_hydration)

    done, answer = _attempt(ledger, SKELETON, call, lambda: _effects_snapshot(work_budget))
    return answer if done else oracle(reference_polygon() if reference_polygon is not None else polygon, **keywords)


def embedding_compute(before, after, faces, intended_corners, unclassifiable_corners, snapping_law):
    """Чистый лист B1; именованный отказ порта повторяет ТОТ ЖЕ вызов эталона без сброса памяти/бюджета."""

    from ._embedding import _compute_source_snap_embedding_certificate as oracle

    args = before, after, faces, intended_corners, unclassifiable_corners, snapping_law
    ledger = _SCOPE.get()
    if ledger is None or not ledger.embedding_native:
        return oracle(*args)

    def call(module):
        if not hasattr(module, "snap_embedding_certificate"):
            raise _OperationAbsent("this cftuv_native wheel has no `snap_embedding_certificate`")
        return module.snap_embedding_certificate(*args)

    done, answer = _attempt(ledger, EMBEDDING, call)
    return answer if done else oracle(*args)


def effective_alpha_compute(oracle, context, source, boundary, frame, counts):
    """`oracle(context, source, boundary, frame, counts)` (`reference.boundary._native_contacts`), посчитанное заказанным бэкендом листа резолвера эффективной alpha.

    Ответ эталона — кортеж контактов `(alpha, station, point)`; приращение `BACKEND_COUNTS` пары (`prefilter_rejected`, `prefilter_passed`) эталон кладёт в `counts` (`ContactCountsV1`) — нативный путь кладёт в него те
    же числа из ответа. Без кадра источника (прямой вызов) предфильтра нет, и считает эталон. Пару, которую порт не несёт (`NativePortUnsupported`: иррациональный конец отрезка, отказ родной арифметики,
    контакт с иррациональным параметром), эталон считает на месте, и `counts` при этом нативным вызовом не тронут. Исход эталона (`ValueError` нулевого вектора источника) нативный путь поднимает с тем же текстом.
    """

    ledger = _SCOPE.get()
    if ledger is None or not ledger.effective_alpha_native or frame is None:
        return oracle(context, source, boundary, frame, counts)

    def call(module):
        if not hasattr(module, "effective_alpha_contacts"):
            raise _OperationAbsent("this cftuv_native wheel has no `effective_alpha_contacts`")
        return module.effective_alpha_contacts(source, boundary, frame)

    done, answer = _attempt(ledger, EFFECTIVE_ALPHA, call)
    if not done:
        return oracle(context, source, boundary, frame, counts)
    counts.rejected += answer[0]
    counts.passed += answer[1]
    return answer[2]


def exact_mesh_compute(oracle, frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap, consumed_piece=True):
    """`oracle(...)` (`materialize.mesh.exact_mesh`), посчитанное заказанным бэкендом W1 материализации: вершины, факты `(s, r)` и грани слитых граней домена.

    Ответ эталона — `ExactMeshV1`; побочные эффекты (бюджет, память канонизации, `SIGN_COUNTS`, строки `notes`) нативный вызов оставляет так, как оставил бы эталон, и исход эталона
    (`MaterializationRefusal`, исчерпание бюджета) уходит вызывающему как есть. Вне блока и в блоке, где стадия не заказана, вызов побитово равен вызову эталона и журнала не пишет. Вход, который порт не несёт,
    откатывается на эталон по имени (`NATIVE_PORT_UNSUPPORTED`); состояние при этом как до вызова.
    """

    arguments = (frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap, consumed_piece)
    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(*arguments)

    def call(module):
        if not hasattr(module, "exact_mesh"):
            raise _OperationAbsent("this cftuv_native wheel has no `exact_mesh` (it predates the W1 operation)")
        return module.exact_mesh(*arguments)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call, lambda: _effects_snapshot(budget, None, notes))
    return answer if done else oracle(*arguments)


def canonical_triangles_compute(oracle, frame_faces, cycles, budget, reverse):
    """`oracle(frame_faces, cycles, budget, reverse)` (`materialize.mesh.canonical_triangles`), посчитанное заказанным бэкендом W1: второй, канонический проход, который платит заново."""

    arguments = (frame_faces, cycles, budget, reverse)
    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(*arguments)

    def call(module):
        if not hasattr(module, "canonical_triangles"):
            raise _OperationAbsent("this cftuv_native wheel has no `canonical_triangles` (it predates the W1 operation)")
        return module.canonical_triangles(*arguments)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call, lambda: _effects_snapshot(budget))
    return answer if done else oracle(*arguments)


def side_inputs_compute(oracle, points_before, cycles_before, facts_before, key_slope, fact_slope, shift):
    """`oracle(points_before, cycles_before, facts_before, key_slope, fact_slope, shift)` (`materialize.parametric._side_inputs`), посчитанное заказанным бэкендом W1
    (SIDE_CUT_NATIVE_V1): те же точки, контуры и факты боковой резки сертификата. Ни бюджета, ни памяти; вход, который порт не несёт, - эталон по имени."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(points_before, cycles_before, facts_before, key_slope, fact_slope, shift)

    def call(module):
        if not hasattr(module, "side_inputs"):
            raise _OperationAbsent("this cftuv_native wheel has no `side_inputs` (it predates SIDE_CUT_NATIVE_V1)")
        return module.side_inputs(points_before, cycles_before, facts_before, key_slope, fact_slope, shift)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(points_before, cycles_before, facts_before, key_slope, fact_slope, shift)


def clip_slope_values_compute(oracle, cut, up, down, facts_before, facts_after, facts_up, facts_down, delta):
    """`oracle(cut, up, down, facts_before, facts_after, facts_up, facts_down, delta)` (`materialize.parametric._clip_slope_values`), посчитанное заказанным бэкендом W1
    (SIDE_CUT_NATIVE_V1): те же наклоны узлов и фактов резки по вторым разностям трёх резок; ненулевая вторая разность - `ParametricRefusal` эталона с его именем. Ни бюджета,
    ни памяти; вход, который порт не несёт, - эталон по имени."""

    arguments = (cut, up, down, facts_before, facts_after, facts_up, facts_down, delta)
    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(*arguments)

    def call(module):
        if not hasattr(module, "clip_slope_values"):
            raise _OperationAbsent("this cftuv_native wheel has no `clip_slope_values` (it predates SIDE_CUT_NATIVE_V1)")
        return module.clip_slope_values(*arguments)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(*arguments)


def _on_bound_surface(inputs, flat=False):
    """The certificate's port reads the triangles of a bound surface and, with `flat` (CERTIFICATE_FLAT_NATIVE_V1), a flat domain (`PlaneLiftV1` without a cut) on a wheel with `CERTIFICATE_FLAT_SCHEMA`; any other lift (an older wheel's flat domain too) is the oracle's by rule, not a named refusal per domain."""

    from .materialize import lift, lift_surface
    return type(inputs.plane) is lift_surface.BoundSurfaceLiftV1 or (flat and type(inputs.plane) is lift.PlaneLiftV1 and inputs.cut is None and getattr(_native()[0], "CERTIFICATE_FLAT_SCHEMA", 0) == 1)


def certificate_side_slopes_compute(oracle, inputs, step, key_slope, fact_slope):
    """`oracle(inputs, step, key_slope, fact_slope)` (`materialize.parametric._clip_slopes_at`), посчитанное заказанным бэкендом (CERTIFICATE_SIDE_CUTS_NATIVE_V1):
    боковые резки, проверка структуры и вторые разности сертификата одним нативным вызовом (`certificate.rs`), промежуточное в Python не выходит. Те же наклоны
    узлов и фактов резки (порядок словарей не часть ответа) либо тот же отказ `ParametricRefusal` по имени; память канонизации и `SIGN_COUNTS` - как у эталона,
    нормали боковых подъёмов и статьи одноразовых бюджетов не воспроизводятся (их никто не читает). Нужны и резка, и W1 нативные; вход, который порт не несёт, -
    эталон по имени, на нетронутом состоянии."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native or not ledger.coverage_clip_native or not _on_bound_surface(inputs):
        return oracle(inputs, step, key_slope, fact_slope)

    def call(module):
        if not hasattr(module, "certificate_side_slopes"):
            raise _OperationAbsent("this cftuv_native wheel has no `certificate_side_slopes` (it predates CERTIFICATE_SIDE_CUTS_NATIVE_V1)")
        return module.certificate_side_slopes(inputs, step, key_slope, fact_slope)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(inputs, step, key_slope, fact_slope)


def certificate_core_compute(oracle, inputs, batch, interval, request, key_slope, fact_slope, fact_floats, source, developable):
    """`oracle(inputs, batch, interval, request, key_slope, fact_slope, fact_floats, source, developable)` (`materialize.parametric._certificate_tail`), посчитанное
    заказанным бэкендом (CERTIFICATE_CORE_NATIVE_V1): боковые резки, наклоны узлов и фактов резки и массивы сертификата по батчу одним нативным вызовом. Тот же
    `ParametricCertificateV1` (числа, пределы, скорость нормали, счётчики) либо тот же `ParametricRefusal` по имени; `source` нативная дорога ведёт как цикл позиций эталона
    (CERTIFICATE_FLAT_NATIVE_V1, CERTIFICATE_SURFACE_MEMO_V1; поверхность колеса без схемы - без `source` по правилу). Точный режим, иной подъём, вход, который порт не несёт, - эталон по имени."""

    arguments = (inputs, batch, interval, request, key_slope, fact_slope, fact_floats, source, developable)
    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native or not ledger.coverage_clip_native or request.exact or not _on_bound_surface(inputs, flat=True):
        return oracle(*arguments)

    def call(module):
        if not hasattr(module, "certificate_core"):
            raise _OperationAbsent("this cftuv_native wheel has no `certificate_core` (it predates CERTIFICATE_CORE_NATIVE_V1)")
        return module.certificate_core(inputs, batch, interval, request, key_slope, fact_slope, fact_floats, developable, **({"source": source} if getattr(module, "CERTIFICATE_SURFACE_MEMO_SCHEMA", 0) == 1 or not _on_bound_surface(inputs) else {}))

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(*arguments)


def seam_edges_compute(oracle, frame_faces, polygons, facts, layout, lattice_alpha):
    """`oracle(frame_faces, polygons, facts, layout, lattice_alpha)` (`materialize.clip.seam_edges`), посчитанное заказанным бэкендом W1 (CLIP_STAGE_NATIVE_V1): то же
    множество пар ключей граничных рёбер, которые не фронт. Ни бюджета, ни памяти; вход, который порт не несёт (нет факта - `KeyError` эталона), - эталон по имени."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(frame_faces, polygons, facts, layout, lattice_alpha)

    def call(module):
        if not hasattr(module, "seam_edges"):
            raise _OperationAbsent("this cftuv_native wheel has no `seam_edges` (it predates CLIP_STAGE_NATIVE_V1)")
        return module.seam_edges(frame_faces, polygons, facts, layout, lattice_alpha)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(frame_faces, polygons, facts, layout, lattice_alpha)


def piece_triangles_compute(oracle, polygons, points, budget):
    """`oracle(polygons, points, budget)` (`materialize.clip.piece_triangles`), посчитанное заказанным бэкендом W1 (CLIP_STAGE_NATIVE_V1): те же треугольники выпущенных
    кусков; бюджет, память канонизации и `SIGN_COUNTS` - как у эталона, многоугольник без триангуляции - `MaterializationRefusal` эталона с его текстом."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(polygons, points, budget)

    def call(module):
        if not hasattr(module, "piece_triangles"):
            raise _OperationAbsent("this cftuv_native wheel has no `piece_triangles` (it predates CLIP_STAGE_NATIVE_V1)")
        return module.piece_triangles(polygons, points, budget)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call, lambda: _effects_snapshot(budget))
    return answer if done else oracle(polygons, points, budget)


def clip_key_compute(oracle, inputs, triangles, policy):
    """`oracle(inputs, triangles, policy)` (`materialize.clip_memo.clip_key`), посчитанное заказанным бэкендом W1 (CLIP_MEMO_KEY_NATIVE_V1): тот же sha256 той же канонической
    записи. Ни точной работы, ни памяти; значение, которое порт не обходит, - эталон по имени (он и поднимет `ClipKeyUnsupported`, если не умеет сам)."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(inputs, triangles, policy)

    def call(module):
        if not hasattr(module, "clip_memo_key"):
            raise _OperationAbsent("this cftuv_native wheel has no `clip_memo_key` (it predates CLIP_MEMO_KEY_NATIVE_V1)")
        return module.clip_memo_key(inputs, triangles, policy)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(inputs, triangles, policy)


def chord_stations_compute(oracle, frame_faces, lists, layout, table, lattice_alpha, budget, tally, *, chords, anchors):
    """`oracle(frame_faces, lists, layout, table, lattice_alpha, budget, tally, chords=chords, anchors=anchors)` (`materialize.mesh.station_values` стадии резки, `clip.cut_domain`),
    посчитанное заказанным бэкендом W1 (CHORD_STATIONS_NATIVE_V1): факты `(s, r)` новых вершин резки тем же словарём и в том же порядке, приращения `tally` на месте, бюджет, память
    канонизации и `SIGN_COUNTS` - как у эталона; `STATION_VALUE_CONFLICT` - `MaterializationRefusal` эталона с его текстом. Вход, который порт не несёт, - эталон по имени."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(frame_faces, lists, layout, table, lattice_alpha, budget, tally, chords=chords, anchors=anchors)

    def call(module):
        if not hasattr(module, "chord_station_values"):
            raise _OperationAbsent("this cftuv_native wheel has no `chord_station_values` (it predates CHORD_STATIONS_NATIVE_V1)")
        return module.chord_station_values(frame_faces, lists, layout, table, budget, tally, chords, anchors)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call, lambda: _effects_snapshot(budget, None, tally))
    return answer if done else oracle(frame_faces, lists, layout, table, lattice_alpha, budget, tally, chords=chords, anchors=anchors)


def silhouette_compute(oracle, source, budget):
    """`oracle(source, budget)` (`materialize.silhouette.apply_silhouette`), посчитанное заказанным бэкендом W1 (MATERIALIZE_HOT_UNDER_W1_SWITCH_V1): проход силуэта и его проверка.

    Ответ эталона — `SilhouetteV1`; бюджет (внутренний отрезок прохода), память канонизации и `SIGN_COUNTS` нативный вызов оставляет так, как оставил бы эталон, нарушение закона —
    `MaterializationRefusal` эталона с его текстом. Вход, который порт не несёт, откатывается на эталон по имени (`NATIVE_PORT_UNSUPPORTED`); состояние при этом как до вызова.
    """

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(source, budget)

    def call(module):
        if not hasattr(module, "apply_silhouette"):
            raise _OperationAbsent("this cftuv_native wheel has no `apply_silhouette` (it predates the materialize_hot operation)")
        return module.apply_silhouette(source, budget)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call, lambda: _effects_snapshot(budget))
    return answer if done else oracle(source, budget)


def source_lift_compute(oracle, plane, positions, triangles, host_positions, step, polygons, points, budget, reverse):
    """`oracle(...)` (`materialize.domain._sourced`: `source_lift.lift_source_vertices`, `rebind_offset_normals`, `settle_emitted_faces`), посчитанное заказанным бэкендом W1.

    Ответ эталона — `(грани, SourceLiftV1, SourceFacesV1)`; нормали смещения переставляются так же (эталонной функцией), бюджет, память и `SIGN_COUNTS` — как у эталона, исход эталона
    (исчерпание бюджета в точной триангуляции) уходит вызывающему как есть. Вход, который порт не несёт, откатывается на эталон по имени; состояние при этом как до вызова.
    """

    arguments = (plane, positions, triangles, host_positions, step, polygons, points, budget, reverse)
    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(*arguments)

    def call(module):
        if not hasattr(module, "source_lift"):
            raise _OperationAbsent("this cftuv_native wheel has no `source_lift` (it predates the materialize_hot operation)")
        return module.source_lift(*arguments)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call, lambda: _effects_snapshot(budget, plane))
    return answer if done else oracle(*arguments)


def unfold_compute(oracle, data):
    """`oracle(data)` (`materialize.uv_unfold.unfold`), посчитанное заказанным бэкендом W1 (UNFOLD_ALONG_U_V1): `u` островов Straight strips. Ни бюджета, ни памяти;
    ответ порта равен эталону в пределах `UNFOLD_NATIVE_EQUALITY_V1` (реестр допусков), вход, который порт не несёт, - эталон по имени."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(data)

    def call(module):
        if not hasattr(module, "unfold_u"):
            raise _OperationAbsent("this cftuv_native wheel has no `unfold_u` (it predates UNFOLD_ALONG_U_V1)")
        return module.unfold_u(data)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(data)


def assemble_compute(oracle, **arguments):
    """`oracle(**arguments)` (`materialize.assemble.assemble_batch`), посчитанное заказанным бэкендом W1 (MATERIALIZE_HOT_UNDER_W1_SWITCH_V1): записи батча — нативно, диагностики,
    версии контрактов и сам батч — как у эталона. Ни точной работы, ни памяти; вход, который порт не несёт, — эталон по имени (`NATIVE_PORT_UNSUPPORTED`)."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(**arguments)

    def call(module):
        if not hasattr(module, "assemble_batch"):
            raise _OperationAbsent("this cftuv_native wheel has no `assemble_batch` (it predates the ASSEMBLE port)")
        return module.assemble_batch(**arguments)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(**arguments)


def canonical_bytes_compute(oracle, value):
    """`oracle(value)` (`codec.canonical_json_bytes`), посчитанное заказанным бэкендом W1 (MATERIALIZE_DIGEST_NATIVE_V1): те же байты; значение, которое порт не
    обходит, — эталон по имени (`NATIVE_PORT_UNSUPPORTED`). Ни точной работы, ни памяти: состояние не меняется."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(value)

    def call(module):
        if not hasattr(module, "canonical_json_bytes"):
            raise _OperationAbsent("this cftuv_native wheel has no `canonical_json_bytes` (it predates the DIGEST port)")
        return module.canonical_json_bytes(value)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(value)


def batch_checks_compute(oracle, adopt, arguments):
    """`oracle()` (`materialize.batch_readers`: проверка, аудит и подпись структуры батча), посчитанное заказанным бэкендом W1 (BATCH_READERS_NATIVE_V1): ответ порта
    `cftuv_native.batch_checks(*arguments)` читает `adopt` (недоказанную чистоту он сам отдаёт эталону); вход, который порт не несёт, — эталон по имени (`NATIVE_PORT_UNSUPPORTED`).
    Ни точной работы, ни памяти: состояние не меняется."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle()

    def call(module):
        if not hasattr(module, "batch_checks"):
            raise _OperationAbsent("this cftuv_native wheel has no `batch_checks` (it predates BATCH_READERS_NATIVE_V1)")
        return module.batch_checks(*arguments)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return adopt(answer) if done else oracle()


def instantiate_compute(oracle, template, partition, alpha, work_budget):
    """`oracle(template, partition, alpha, work_budget)` (`coverage_template.instantiate`), посчитанное заказанным бэкендом W1 (MATERIALIZE_INSTANTIATE_NATIVE_V1): то же
    покрытие либо `None`; вход, который порт не несёт, — эталон по имени (`NATIVE_PORT_UNSUPPORTED`). Цену шаблона платит прослойка последней, как эталон."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(template, partition, alpha, work_budget)

    def call(module):
        if not hasattr(module, "instantiate"):
            raise _OperationAbsent("this cftuv_native wheel has no `instantiate` (it predates the template port)")
        return module.instantiate(template, partition, alpha, work_budget)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(template, partition, alpha, work_budget)


def key_slopes_compute(oracle, prepared, coverage, templates, points):
    """`oracle(prepared, coverage, templates, points)` (`parametric.key_slopes_of`), посчитанное заказанным бэкендом W1 (MATERIALIZE_CERTIFICATE_NATIVE_V1): тот же
    словарь; вход, который порт не несёт, и любой отказ сертификата (`ParametricRefusal` называет эталон) — эталон по имени (`NATIVE_PORT_UNSUPPORTED`)."""

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return oracle(prepared, coverage, templates, points)

    def call(module):
        if not hasattr(module, "key_slopes"):
            raise _OperationAbsent("this cftuv_native wheel has no `key_slopes` (it predates the CERTIFY port)")
        return module.key_slopes(prepared, coverage, templates, points)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(prepared, coverage, templates, points)


def surface_vertex_compute(oracle, plane, items, floats):
    """`oracle(plane, items, floats)` (`parametric._surface_vertex_facts_of`), посчитанное заказанным бэкендом W1 (SURFACE_LIFT_NATIVE_V1): тот же список
    `(уходит ли с ребра, числа)` движущихся вершин сертификата; подъём не на треугольники источника и вход, который порт не несёт, — эталон по имени."""

    from .materialize.lift_surface import BoundSurfaceLiftV1

    ledger = _SCOPE.get()
    if ledger is None or not ledger.materialize_native or type(plane) is not BoundSurfaceLiftV1 or not items:
        return oracle(plane, items, floats)

    def call(module):
        if not hasattr(module, "surface_vertex_facts"):
            raise _OperationAbsent("this cftuv_native wheel has no `surface_vertex_facts` (it predates SURFACE_LIFT_NATIVE_V1)")
        return module.surface_vertex_facts(plane, items, floats)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(plane, items, floats)


def lift_vertices_compute(oracle, points, plane):
    """`oracle(points, plane)` (`materialize.assemble.lift_vertices`), посчитанное заказанным бэкендом W1 на точной плоскости (`PlaneLiftV1`) либо на треугольниках
    источника (`BoundSurfaceLiftV1`, SURFACE_LIFT_NATIVE_V1: нахождение и подъём каждой точки, счётчики, нормали и цена знаков - как у эталона); иной подъём — эталон по имени."""

    from .materialize.lift import PlaneLiftV1
    from .materialize.lift_surface import BoundSurfaceLiftV1

    ledger = _SCOPE.get()
    surface = type(plane) is BoundSurfaceLiftV1
    if ledger is None or not ledger.materialize_native or not (surface or type(plane) is PlaneLiftV1):
        return oracle(points, plane)

    def call(module):
        if not hasattr(module, "lift_vertices"):
            raise _OperationAbsent("this cftuv_native wheel has no `lift_vertices` (it predates the materialize_hot operation)")
        if surface and not hasattr(module, "surface_vertex_facts"):
            raise _OperationAbsent("this cftuv_native wheel lifts no bound surface (it predates SURFACE_LIFT_NATIVE_V1)")
        return module.lift_vertices(points, plane)

    done, answer = _attempt(ledger, MATERIALIZE_W1, call)
    return answer if done else oracle(points, plane)


def warm_snapshot_check() -> bool:
    """Привязывает нативное чтение снапшота к живому ядру ДО первого домена (разовая цена процесса: дайджесты зеркалируемых функций и таблица классов); `False` - расширения или операции нет, либо пин ушёл.

    Воркер пула зовёт это в своём старте (`warm_worker_identities`), так что первая задача не платит. Откат порта (`NATIVE_REFUSALS`) здесь не ошибка: первый домен назовёт его сам (`NATIVE_PORT_STALE`).
    """

    return _warm("warm_snapshot_check")


def _warm(name: str, **arguments) -> bool:
    """Общая часть `warm_*`: `module.<name>(**arguments)` загруженного ядра; `False` - расширения или операции нет либо порт отказал по имени (`NATIVE_REFUSALS`)."""
    module, _detail = _native()
    if module is None or not hasattr(module, name):
        return False
    try:
        return bool(getattr(module, name)(**arguments))
    except module.NATIVE_REFUSALS:
        return False


def reset_exact_memory() -> None:
    """`exact_sqrt_sum.reset_factorization_memory()` (граница домена) и вместе с ним память сессии нативного ядра, если ядро загружено (EXACT_MEMORY_RESET_TOGETHER_V1):
    следующий вызов порта синхронизирует только записанное после сброса, а не разницу с таблицами прошлого домена. Память сессии после синхронизации та же, ответы и цена те же."""
    from . import exact_sqrt_sum

    exact_sqrt_sum.reset_factorization_memory()
    module = _LOADED[0][0] if _LOADED else None
    if module is not None and hasattr(module, "reset_exact_memory"):
        module.reset_exact_memory()


def snapshot_check_compute(snapshot, scope):
    """`True`, когда нативная проверка ДОКАЗАЛА, что валидаторы Python области `scope` ничего не нашли бы в `snapshot`; `False` - вызывающий гонит валидаторы Python как раньше.

    `scope`: `SNAPSHOT_CHECK_ANALYSIS` (`validate_analysis_snapshot` под допуском запроса) или `SNAPSHOT_CHECK_EXPORT` (ещё и `validate_reference_geometry_payload` каждого домена, проверка объекта на
    выгрузке). Чисто-или-отказ: порт не отказывает снапшот сам - непонятое он называет (`NATIVE_PORT_UNSUPPORTED`, текст причины в журнале домена), и отказ с его текстом выдаёт эталон. Вне блока и в блоке, где
    стадия не заказана, вызов ничего не делает и журнала не пишет. Чистый ответ оставляет на `symbolic_backend.BACKEND_COUNTS` те же приращения, что оставили бы валидаторы
    (`angle_certificate_sign.certified`, `angle_certificate_sign.exact_fallback.straddles_zero`): счётчики процесса не расходятся с эталоном. Эталон остаётся независимым судьёй фоновой проверки байтов:
    её проверка декодированного объекта этот диспетчер не зовёт.
    """

    ledger = _SCOPE.get()
    if ledger is None or not ledger.snapshot_check_native:
        return False

    def call(module):
        if not hasattr(module, "snapshot_check"):
            raise _OperationAbsent("this cftuv_native wheel has no `snapshot_check` (it predates the EXPORT operation)")
        return module.snapshot_check(snapshot, scope)

    done, answer = _attempt(ledger, SNAPSHOT_CHECK, call)
    if not done:
        return False
    if answer.certified or answer.straddled:
        from .reference import symbolic_backend

        if answer.certified:
            symbolic_backend.count("angle_certificate_sign", "certified", answer.certified)
        if answer.straddled:
            symbolic_backend.count("angle_certificate_sign", "exact_fallback.straddles_zero", answer.straddled)
    return True


def domain_topology_is_native() -> bool:
    ledger = _SCOPE.get()
    return ledger is not None and ledger.domain_topology_requested == KernelBackendV1.NATIVE.value


def _required_domain_operation(operation, request, geometry=None):
    from .domain_preparation import compute

    return compute(operation, request, _SCOPE.get(), *_native(), geometry=geometry)


def bind_domain_partitions(owner, regions, snapshot, request):
    from .domain_preparation import bind_partitions

    return bind_partitions(_SCOPE.get(), _native()[0], owner, regions, snapshot, request)


def domain_coverage_scope(binding):
    module, _ = _native()
    return module.domain_coverage_scope(binding)


def domain_topology_compute(request: bytes, geometry=None):
    return _required_domain_operation(DOMAIN_TOPOLOGY, request, geometry)


def domain_geometry_compute(request: bytes):
    return _required_domain_operation(DOMAIN_GEOMETRY, request)


def domain_plan_compute(request: bytes) -> bytes:
    return _required_domain_operation(DOMAIN_PLAN, request)


def mesh_assembly_compute(operation: str, *arguments) -> tuple:
    """`(ответ порта | None, откаты)`: операция сборки меша `cftuv_native.<operation>` (`mesh_off_plane`, `mesh_cross_seams`, `mesh_half_edges`, `mesh_weld`, `mesh_reports`) над массивами главного процесса.

    Сборка меша — не стадия воркера (MESH_ASSEMBLY_NATIVE_V1): заказ — среда хоста, журнал свой у каждого вызова. `None` — откат назван и записан в `откаты` (`{(исход, операция): [число, текст]}`, как `BackendLedgerV1.fallbacks`): расширения или операции нет, пин ушёл, порт отказал вход;
    вызывающий считает эталон `mesh_checks` на тех же массивах. Состояния у операций нет.
    """
    ledger = BackendLedgerV1(KernelBackendV1.NATIVE.value)

    def call(module):
        if operation == "mesh_assemble" and len(arguments) == 7 and getattr(module, "MESH_MATERIALIZATION_SCHEMA", 0) != 1:
            raise _OperationAbsent("Blender write buffers require mesh materialization schema 1")
        function = getattr(module, operation, None)
        if function is None:
            raise _OperationAbsent(f"this cftuv_native wheel has no `{operation}` (it predates MESH_ASSEMBLY_NATIVE_V1)")
        return function(*arguments)

    done, answer = _attempt(ledger, operation, call)
    return (answer if done else None), ledger.fallbacks


#: the decision that brought each operation of the graph_pack family the wheel may lack (the rest came with COMMIT_BATCH_PACK_V1)
_GRAPH_PACK_FAMILY = {"snapshot_pack": "SNAPSHOT_HANDLE_V1", "graph_facts": "SNAPSHOT_HANDLE_V1", "content_key_digest": "CONTENT_KEY_NATIVE_V1"}


def graph_pack_compute(operation: str, *arguments) -> tuple:
    """`(посчитал ли порт, ответ, откаты)`: упаковка графа объектов `cftuv_native.<operation>` (`graph_pack`, `graph_unpack`; COMMIT_BATCH_PACK_V1) - батч домена, который воркер шлёт на COMMIT; его семья: снапшот байтами и его факты (`snapshot_pack`, `graph_facts`; SNAPSHOT_HANDLE_V1) и ключ содержимого (`content_key_digest`; CONTENT_KEY_NATIVE_V1).

    Эталон - pickle: `False` значит, что откат назван и записан в `откаты` (расширения или операции нет, порт отказал граф по имени), и вызывающий пиклит (распаковывает эталоном формата) сам.
    """

    ledger = BackendLedgerV1(KernelBackendV1.NATIVE.value)
    introduced = _GRAPH_PACK_FAMILY.get(operation, "COMMIT_BATCH_PACK_V1")

    def call(module):
        function = getattr(module, operation, None)
        if function is None:
            raise _OperationAbsent(f"this cftuv_native wheel has no `{operation}` (it predates {introduced})")
        return function(*arguments)

    done, answer = _attempt(ledger, operation, call)
    return done, answer, ledger.fallbacks


def warm_frame() -> bool:
    """Привязывает нативное чтение/построение рамки к живому ядру ДО первого домена (разовая цена процесса: дайджесты зеркалируемых функций и таблица классов); `False` - расширения или операции нет, либо пин ушёл.

    Воркер пула зовёт это в своём старте (`warm_worker_identities`), так что первая задача не платит. Откат порта (`NATIVE_REFUSALS`) здесь не ошибка: первый домен назовёт его сам (`NATIVE_PORT_STALE`).
    """

    return _warm("warm_frame")


def frame_compute(**arguments):
    """`RationalAffinePlanarMetricV2` владельца, когда нативный допуск рамки ПОСТРОИЛ его; `None` - вызывающий гонит построитель Python (`planar_metric.build_rational_affine_planar_metric`) как раньше.

    Аргументы - именованные: `source_vertices`, `source_faces`, `owner_patch_id`, `source_revision`, `patch_domain_id`, `source_lineage`, `grid_policy`, `grid_scale_law`. Вне блока и в блоке, где стадия не заказана, вызов
    ничего не делает и журнала не пишет. Заказ вложения на `PYTHON` при заказе рамки на `NATIVE` - отказ по имени: порт считает сертификат вложения привязки сам, и тихо нарушить заказ стадии он не вправе.
    Отказ порта (патч не плоский после привязки, закон без привязки, повторная попытка закона масштаба, окно без шага, ...) назван в журнале домена (`NATIVE_PORT_UNSUPPORTED`, текст причины), состояние процесса как до
    вызова. Нативный путь не заполняет память сертификата вложения (`_embedding._memo`): её содержимое - скорость повторов, ответ она не меняет.
    """

    ledger = _SCOPE.get()
    if ledger is None or not ledger.frame_native:
        return None
    if not ledger.embedding_native:

        def call(module):
            raise module.NativePortUnsupported("frame declined: the embedding stage is ordered on PYTHON, and the port computes the embedding certificate of the snap itself")

    else:

        def call(module):
            if not hasattr(module, "frame_metric"):
                raise _OperationAbsent("this cftuv_native wheel has no `frame_metric` (it predates the EXPORT frame operation)")
            return module.frame_metric(**arguments)

    done, answer = _attempt(ledger, FRAME, call)
    return answer if done else None


def warm_angular(*, binding_inputs, dependencies) -> bool:
    """Привязывает нативный ANGULAR (связка wire.bind + freeze: дайджесты исходников и отпечатки кода эталона) ДО первого домена; разовая цена процесса.

    Воркер пула зовёт это в своём старте (`warm_worker_identities`), когда стадия заказана NATIVE (ANGULAR_BIND_AT_WORKER_START_V1). `False` - расширения или операции
    нет, профиль не утверждён (пустая таблица пинов) либо пин ушёл: это не ошибка, первый домен назовёт откат сам. Аргументы opaque для ядра, как у `angular_compute`.
    """

    return _warm("warm_angular", binding_inputs=binding_inputs, dependencies=dependencies)


def angular_compute(**arguments):
    """(done, answer): только True разрешает использовать ответ, включая три пустых frozenset.

    False означает именованный pre-effect откат: независимый oracle вызывает хост.
    Заказ PYTHON/вне scope ничего не исполняет и не пишет в журнал. После входа
    в assembly любые исключения сохраняют класс, объект и достигнутые эффекты;
    диспетчер не повторяет oracle. Хост передаёт plain binding_inputs/dependencies/raw/symbolic_mode;
    approved bindings/cache строит shim facade, а не хост. Аргументы opaque для ядра.
    """
    ledger = _SCOPE.get()
    if ledger is None or not ledger.angular_native:
        return False, None
    if "before_assemble" in arguments:
        raise TypeError("before_assemble is reserved for the backend phase boundary")
    started = [False]

    def before_assemble():
        started[0] = True

    def call(module):
        if not hasattr(module, "angular_compute"):
            raise _OperationAbsent("this cftuv_native wheel has no `angular_compute`")
        return module.angular_compute(**arguments, before_assemble=before_assemble)

    return _attempt(ledger, ANGULAR, call, internal_fallback=False,
                    effects_started=lambda: started[0])


def warm_chain_station() -> bool:
    """Привязывает нативный `CHAIN_STATION_PLAN_V1` к живому ядру ДО первого домена (разовая цена процесса: дайджесты файлов закона и таблица классов); `False` - расширения или
    операции нет, пины не утверждены либо ушли. Воркер пула зовёт это в своём старте, когда стадия заказана `NATIVE`; первый домен назовёт откат сам."""

    return _warm("warm_chain_station")


def warm_materialize_hot() -> bool:
    """Привязывает нативный горячий путь материализации (силуэт, подъём к хосту, подъём на плоскость) к живому ядру ДО первого домена; `False` - расширения или операции нет,
    пины не утверждены либо ушли. Воркер пула зовёт это в своём старте, когда W1 материализации заказан `NATIVE`; первый домен назовёт откат сам."""

    return _warm("warm_materialize_hot")


def chain_station_compute(snapshot, patch_domain_id, oracle):
    """`oracle(snapshot, patch_domain_id)` (`_chain_station.chain_station_plans`), посчитанное заказанным бэкендом: те же планы (frozenset `ChainStationPlanV1`).

    Вне блока и в блоке, где стадия не заказана, - вызов эталона, журнала нет. Порт без состояния: вход, который он не несёт (а также вход, на котором эталон бросил бы),
    он отказывает по имени (`NativePortUnsupported`) до любого эффекта, и считает эталон - с его ответом или его исключением.
    """

    ledger = _SCOPE.get()
    if ledger is None or not ledger.chain_station_native:
        return oracle(snapshot, patch_domain_id)

    def call(module):
        if not hasattr(module, "chain_station_plans"):
            raise _OperationAbsent("this cftuv_native wheel has no `chain_station_plans`")
        return module.chain_station_plans(snapshot, patch_domain_id)

    done, answer = _attempt(ledger, CHAIN_STATION, call)
    return answer if done else oracle(snapshot, patch_domain_id)


def density_compute(batch, *, memo_snapshot=None):
    """Чистый raw batch: именованные отказы порта допускают эталон; дефекты уходят как есть."""

    from .reference.density_resident_v1 import evaluate_reference_batch
    from .reference.density_attempt_memo_v1 import DensityAttemptMemoSnapshotV1

    if memo_snapshot is not None and type(memo_snapshot) is not DensityAttemptMemoSnapshotV1:
        raise TypeError("Density memo operation requires DensityAttemptMemoSnapshotV1")

    def oracle():
        return evaluate_reference_batch(batch, memo_snapshot)

    ledger = _SCOPE.get()
    if ledger is None or not ledger.density_native:
        return oracle()

    def call(module):
        operation = "density_compute" if memo_snapshot is None else "density_compute_with_memo"
        if not hasattr(module, operation):
            raise _OperationAbsent(f"this cftuv_native wheel has no `{operation}`")
        return (module.density_compute(batch) if memo_snapshot is None
                else module.density_compute_with_memo(batch, memo_snapshot))

    done, answer = _attempt(ledger, DENSITY, call, internal_fallback=False)
    return answer if done else oracle()


__all__ = (
    "ANGULAR",
    "CHAIN_STATION",
    "active_chain_station_backend",
    "chain_station_compute",
    "warm_chain_station",
    "active_angular_backend",
    "angular_compute",
    "warm_angular",
    "DENSITY",
    "active_density_backend",
    "density_compute",
    "BackendLedgerV1",
    "BackendOutcomeV1",
    "BackendRecordV1",
    "COVERAGE",
    "CLIP",
    "SKELETON",
    "EMBEDDING",
    "EFFECTIVE_ALPHA",
    "MATERIALIZE_W1",
    "SNAPSHOT_CHECK",
    "SNAPSHOT_CHECK_ANALYSIS",
    "SNAPSHOT_CHECK_EXPORT",
    "FRAME",
    "mesh_assembly_compute",
    "active_effective_alpha_backend",
    "active_materialize_backend",
    "active_snapshot_check_backend",
    "active_frame_backend",
    "frame_compute",
    "warm_frame",
    "canonical_triangles_compute",
    "active_embedding_backend",
    "effective_alpha_compute",
    "embedding_compute",
    "exact_mesh_compute",
    "note_embedding_cache_hit",
    "KernelBackendV1",
    "NativeDomainRefused",
    "NativeStatusV1",
    "PANIC_TEXT_MARK",
    "SHIM_TEXT_PREFIX",
    "UNAVAILABLE",
    "active_backend",
    "active_skeleton_backend",
    "backend_identity",
    "clip_compute",
    "coverage_compute",
    "covered_at",
    "native_status",
    "normalize_backend",
    "refresh_native",
    "reset_exact_memory",
    "skeleton_compute",
    "snapshot_check_compute",
    "warm_snapshot_check",
    "assemble_compute",
    "lift_vertices_compute",
    "silhouette_compute",
    "source_lift_compute",
    "warm_materialize_hot",
    "stage_identity",
    "use_backend",
)
