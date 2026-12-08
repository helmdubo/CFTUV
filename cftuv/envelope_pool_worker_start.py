"""Старт воркера пула: модули до «готов» и прогрев отпечатков и привязок до первой задачи (WORKER_IDENTITY_PREWARM_V1, WORKER_READY_BEFORE_WARM_V1).

Воркер (`envelope_domain_pool.worker_main`) пишет «готов» сразу после `load_worker_modules` с исходом `WORKER_IDENTITY_PREWARM_DEFERRED`, затем
`warm_worker_identities` и кадр `WORKER_WARMED_FRAME` с итогом прогрева - до чтения первой задачи; поток-читатель родителя кладёт итог в `_Worker.prewarm`.
Родитель тем временем раздаёт первые задачи (они ждут в трубе воркера) и упорядочивает остаток очереди: прогрев (~1 с на воркер холодного пула)
идёт вместе с его работой, а не перед ней.
"""

from __future__ import annotations

import importlib
import sys
import time

from .envelope_kernel_backend import DEFAULT_KERNEL_BACKEND

#: SYMPY_PARENT_IMPORT_NAMED_V1: строка консоли нажатия, которое импортировало SymPy в ГЛАВНОМ процессе (`name_parent_sympy`).
PARENT_SYMPY_IMPORTED = "ENVELOPE_PARENT_SYMPY_IMPORTED"

#: Исход прогрева воркера: отпечатки кода и бэкенды считаются ДО «готов», а не на первой задаче (WORKER_IDENTITY_PREWARM_V1).
WORKER_IDENTITY_PREWARMED = "ENVELOPE_DOMAIN_POOL_WORKER_IDENTITY_PREWARMED"
WORKER_IDENTITY_PREWARM_UNAVAILABLE = "ENVELOPE_DOMAIN_POOL_WORKER_IDENTITY_PREWARM_UNAVAILABLE"
#: WORKER_READY_BEFORE_WARM_V1: исход в кадре «готов» (прогрев ещё идёт) и голова кадра, которым воркер называет итог прогрева до первой задачи.
WORKER_IDENTITY_PREWARM_DEFERRED = "ENVELOPE_DOMAIN_POOL_WORKER_IDENTITY_PREWARM_DEFERRED"
WORKER_WARMED_FRAME = "ENVELOPE_DOMAIN_POOL_WORKER_WARMED"


def warm_worker_identities() -> dict:
    """Отпечатки кода и идентичность бэкендов ЭТОГО процесса, посчитанные заранее; `{"outcome": ..., "seconds": ...}` уходит кадром `WORKER_WARMED_FRAME` до первой задачи.

    ЗАЧЕМ. Первая задача каждого воркера платила ~0.2-0.3 с одноразовой работы, которая не зависит от домена: отпечаток кода хоста и ядра
    (`envelope_content_key.code_identity`, sha256 по ~290 файлам: его берёт проверка снапшота и ключ пикла), отпечаток ядра для памяти резки
    (`materialize.clip_memo.kernel_code_identity`, тот же закон, но свой кэш) и импорт модулей нативного расширения (идентичность бэкенда).
    На холодной кнопке первые задачи - самые тяжёлые домены, поэтому это лежало на критическом пути стены `building` (12 x 0.2 с процессорных). Теперь это
    считается в старте воркера, который прячет прогрев пула при регистрации аддона. Значения те же: кэши процесса, результат от порядка не зависит.

    Сбой - названный исход в кадре и строка в stderr воркера, а не падение: первая задача посчитает недостающее сама (ответ тот же).
    """

    started = time.perf_counter()
    try:
        from .envelope_content_key import execution_identity

        execution_identity(DEFAULT_KERNEL_BACKEND)  # отпечаток ядра и хоста (кэш процесса) и идентичность бэкенда: нативное расширение импортируется здесь
        from cftuv_envelope.backend import native_status
        from cftuv_envelope.materialize.clip_memo import kernel_code_identity

        kernel_code_identity()
        native_status()  # расширение и проверка закреплённых файлов: кэш процесса, как у первой задачи
        from .envelope_kernel_backend import stage_orders

        if stage_orders(DEFAULT_KERNEL_BACKEND).snapshot_check == "NATIVE":
            from cftuv_envelope.backend import warm_snapshot_check

            warm_snapshot_check()  # привязка нативной проверки снапшота (дайджесты функций эталона, таблица классов): разовые десятки мс, не на первом домене
        if stage_orders(DEFAULT_KERNEL_BACKEND).frame == "NATIVE":
            from cftuv_envelope.backend import warm_frame

            warm_frame()  # привязка нативного допуска рамки (дайджесты функций контрактов, таблица классов): разовые десятки мс, не на первом домене
        if stage_orders(DEFAULT_KERNEL_BACKEND).chain_station == "NATIVE":
            from cftuv_envelope.backend import warm_chain_station

            warm_chain_station()  # CHAIN_STATION_BIND_AT_WORKER_START_V1: дайджесты файлов закона и таблица классов один раз на процесс, не на первом домене
        if stage_orders(DEFAULT_KERNEL_BACKEND).materialize_w1 == "NATIVE":
            from cftuv_envelope.backend import warm_materialize_hot

            warm_materialize_hot()  # MATERIALIZE_HOT_UNDER_W1_SWITCH_V1: дайджесты закреплённых файлов силуэта и подъёма один раз на процесс, не на первом домене
        if stage_orders(DEFAULT_KERNEL_BACKEND).angular == "NATIVE":
            from cftuv_envelope.backend import warm_angular
            from .envelope_angular_binding import build_binding_inputs, build_dependencies
            from .envelope_request_export import _load_kernel

            kernel, sympy = _load_kernel()  # те же модули, что получит ANGULAR в экспорте домена

            # ANGULAR_BIND_AT_WORKER_START_V1: привязка ANGULAR (дайджесты исходников и отпечатки кода эталона, ~0.2 с) в старте воркера, не на первом домене;
            # без утверждённого профиля - False, ничего не привязано
            warm_angular(binding_inputs=build_binding_inputs(kernel), dependencies=build_dependencies(kernel, sympy))
        outcome = WORKER_IDENTITY_PREWARMED
    except Exception as exc:  # noqa: BLE001 - прогрев не ломает воркера: именованный исход и строка в stderr
        outcome = WORKER_IDENTITY_PREWARM_UNAVAILABLE
        print(f"[CFTUV][EnvelopeDomainPool] {outcome}: {type(exc).__name__}: {exc}; the first task computes it", flush=True)
    return {"outcome": outcome, "seconds": time.perf_counter() - started}


#: WORKER_WARM_UP_BOUNDED_V1: воркер сказал «готов», но итога прогрева не прислал за `READY_TIMEOUT_SECONDS` (завис импорт расширения, стоит диск) - он закрыт и назван.
WORKER_WARM_UP_TIMEOUT = "ENVELOPE_DOMAIN_POOL_WORKER_WARM_UP_TIMEOUT"


def worker_warmed(worker, seconds: float) -> bool:
    """WORKER_WARM_UP_BOUNDED_V1: прогрев воркера кончился (итог прочитан либо поток ответов оборвался) не позже чем через `seconds`; до «готов» прогрев покрывала граница
    старта, после него - эта. Прогон зовёт её перед каждой отправкой (`_Run._send`): задача не уходит воркеру, который её не прочтёт, и `False` называет каждую задачу звена."""

    warmed = getattr(worker, "warmed", None)  # подставные воркеры тестов прогрева не знают
    return warmed is None or warmed.is_set() or warmed.wait(seconds)


def drop_unwarmed(workers, seconds: float) -> list:
    """WORKER_WARM_UP_BOUNDED_V1: прогрев заранее (`DomainPool.warm`) ждёт итога прогрева всех воркеров ОДНОЙ границей `seconds` (не `seconds` на каждого по очереди); не
    прогревшийся воркер назван строкой консоли (`WORKER_WARM_UP_TIMEOUT`) и закрыт, остальные возвращаются."""

    deadline = time.perf_counter() + seconds
    kept = []
    for worker in workers:
        if worker.warmed.wait(max(0.0, deadline - time.perf_counter())):
            kept.append(worker)
            continue
        print(f"[CFTUV][EnvelopeDomainPool] {WORKER_WARM_UP_TIMEOUT}: {worker.describe()} (no warm-up in {seconds:g} s); the worker is closed", flush=True)
        worker.close(grace=0.0)
    return kept


def alive_spawned(spawned, failures: list) -> list:
    """SPAWNED_WORKER_DEAD_NAMED_V1: живые процессы раннего старта (`DomainPool.spawn`); умерший до того, как прогон его взял, закрыт, а причина - строка в `failures`."""

    alive = []
    for worker in spawned:
        if worker.process.poll() is None and not worker._stdout_closed:
            alive.append(worker)
            continue
        failures.append(f"spawned worker died before the run took it: {worker.describe()}")
        worker.close(grace=0.0)
    return alive


def load_reply_modules() -> None:
    """Модули, из которых состоит ответ воркера (ядро по файлам, выгрузка, покрытие, продукт): их поднимает и воркер до «готов», и родитель (`warm_parent_for_replies`).

    Без SymPy (SYMPY_LAZY_IMPORT_V1): ядро берёт его при первом обращении, а ответ воркера объектов SymPy не несёт, поэтому родитель пула его не импортирует.
    """

    importlib.import_module(".envelope_queue_export", __package__).load_queue_kernel()
    importlib.import_module(".envelope_export_input", __package__).load_export_modules()
    importlib.import_module(".envelope_queue_pool", __package__)
    importlib.import_module(".envelope_production_export", __package__)


def warm_worker_sympy() -> None:
    """SymPy воркера до «готов» (SYMPY_WORKER_WARM_V1), там же, где он поднимался прежде.

    Ядро импортирует SymPy при первом обращении (`cftuv_envelope._lazy_sympy`), но перепись 2026-12-08 нашла его в воркерах на каждой полевой сцене
    (`building`, `cover008`): мера угла `atan2/pi` (`reference/angle_measure.py`) и мост ANGULAR (`cftuv_native.angular_assemble`), проверка интервала угла
    `cos(pi*r)` (`reference/validation.py`), проекция веера (`reference/angular_fan_native.py`), эталоны плотности. Без прогрева импорт (~0.6 с) и первое
    сложение выражений (`Add.flatten` подгружает `sympy.tensor.tensor` и ещё 16 модулей, ~0.35 с) легли бы на первую задачу, то есть на критический путь
    стены (первые задачи - самые тяжёлые домены).
    """

    sympy = importlib.import_module("sympy")
    sympy.Symbol("warm") + 1


def load_worker_modules() -> None:
    """Модули воркера до «готов»: модули ответа (`load_reply_modules`) и SymPy (`warm_worker_sympy`)."""

    load_reply_modules()
    warm_worker_sympy()


def name_parent_sympy(loaded_before: bool) -> bool:
    """Называет выгрузку метрики патча, которая импортировала SymPy в процессе (SYMPY_PARENT_IMPORT_NAMED_V1): одна строка консоли, `True` - эта.

    Зовёт `envelope_metric_export.build_envelope_patch_metric_export`: выгрузка точна в SymPy. Воркер пула греет его до «готов» и здесь молчит; главный
    процесс пула SymPy не импортирует (перепись 2026-12-08: кнопка, шаги и тики `building`, `cover008`, малых сцен) и выгружает метрику сам только в
    последовательном режиме (Workers 0/1) и на названных откатах пула (`ENVELOPE_DOMAIN_POOL_UNAVAILABLE`, `..._TASK_FALLBACK`). Один раз на процесс,
    ~0.65 с того нажатия (`building`, Workers 0: холодное 6.37 -> 7.02 с); прежде это платили первая отрисовка панели (статус нативного ядра) и старт
    пула. Не счётчик профиля: ответ и счётчики нажатия не зависят от истории процесса.
    """

    if loaded_before or "sympy" not in sys.modules:
        return False
    print(
        f"[CFTUV][EnvelopeDomainPool] {PARENT_SYMPY_IMPORTED}: a patch metric was exported in this process (the main process: Workers 0/1 or a "
        "named pool fallback) and imported SymPy here (once per process)",
        flush=True,
    )
    return True


__all__ = (
    "PARENT_SYMPY_IMPORTED",
    "WORKER_IDENTITY_PREWARMED",
    "WORKER_IDENTITY_PREWARM_DEFERRED",
    "WORKER_IDENTITY_PREWARM_UNAVAILABLE",
    "WORKER_WARMED_FRAME",
    "WORKER_WARM_UP_TIMEOUT",
    "alive_spawned",
    "drop_unwarmed",
    "load_reply_modules",
    "load_worker_modules",
    "name_parent_sympy",
    "warm_worker_identities",
    "warm_worker_sympy",
    "worker_warmed",
)
