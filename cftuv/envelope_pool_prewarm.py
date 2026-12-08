"""Прогрев пула доменов: воркеры стартуют вскоре после регистрации аддона, а не на первом нажатии кнопки.

ЗАЧЕМ. Старт воркеров (интерпретатор, импорт ядра и `sympy`, `ready` каждого) стоит ~2 с СТЕНЫ на первом нажатии сеанса
(`cover.008`, 8 воркеров: 2.0-2.3 с в `pool_start`) и ни на что, кроме ожидания, не расходуется. Кнопка, нажатая через несколько секунд
после запуска Blender, находит пул готовым.

БЕЗОПАСНОСТЬ.
* Данные Blender читает ТОЛЬКО таймер на главном потоке (число воркеров сцены и путь «Worker Python»); поток, поднимающий воркеров, получает
  два простых значения и `bpy` не касается. Ни датаблока, ни операции отмены, ни записи в сцену.
* Старт идёт под замком прогона пула (`DomainPool.warm`): кнопка, нажатая во время прогрева, ждёт его конца, а не заводит вторую партию.
* Тот же пул, что у кнопки (`get_domain_pool` с теми же числом воркеров и интерпретатором): иное число воркеров на сцене к моменту нажатия
  кнопка обслужит прежним путём (пул пересоздаётся), только без выигрыша.
* В фоновом Blender (`-b`: смоки, полевые прогоны, тесты) не делает ничего, если не заказано явно (`force`).
* Отказ старта - не ошибка аддона: строка консоли с именем, а кнопка на первом нажатии назовёт тот же отказ сама (`ENVELOPE_DOMAIN_POOL_UNAVAILABLE`).
* Выключатель на машине: переменная окружения `CFTUV_POOL_PREWARM=0` (бездействующие воркеры держат около 100 МБ каждый).

ОТПЕЧАТОК КОДА. Старт воркеров (любой: этот прогрев, `DomainPool.warm`, кнопка, поднимающая пул сама) считает отпечаток кода процесса
(`envelope_content_key.code_identity`: sha256 по ~290 файлам ядра и хоста, 0.1-0.2 с родителя), пока воркеры поднимаются: ключ содержимого домена и
память пролога несут его, и первое нажатие сеанса иначе платило бы им до первой задачи пула. Это кэш на процесс (`lru_cache`, новый код аддона - новый
модуль и новый кэш), результат тот же, что считало бы нажатие; отказ - строка с именем, нажатие посчитает отпечаток само. Там же родитель поднимает
модули ответа воркера (`warm_reply_modules`).
"""

from __future__ import annotations

import os
import threading

#: Через сколько секунд после регистрации таймер читает настройки и заказывает старт: интерфейс успел отрисоваться.
PREWARM_DELAY_SECONDS = 2.0
PREWARM_SWITCH = "CFTUV_POOL_PREWARM"
PREWARM_UNAVAILABLE = "ENVELOPE_DOMAIN_POOL_PREWARM_UNAVAILABLE"
IDENTITY_PREWARM_UNAVAILABLE = "ENVELOPE_CODE_IDENTITY_PREWARM_UNAVAILABLE"
REPLY_MODULES_PREWARM_UNAVAILABLE = "ENVELOPE_POOL_REPLY_MODULES_PREWARM_UNAVAILABLE"


def warm_code_identity() -> None:
    """Считает отпечаток кода процесса заранее (кэш на процесс): нажатие кнопки берёт готовое. Отказ - строка с именем, не падение."""

    try:
        from .envelope_content_key import code_identity

        code_identity()
    except Exception as exc:  # noqa: BLE001 - прогрев не ломает регистрацию: нажатие посчитает отпечаток само
        print(f"[CFTUV][EnvelopeDomainPool] {IDENTITY_PREWARM_UNAVAILABLE}: {type(exc).__name__}: {exc}; the first press computes it", flush=True)


def warm_reply_modules() -> None:
    """Поднимает в РОДИТЕЛЕ модули, из которых состоит ответ воркера (`envelope_pool_worker_start.load_reply_modules`, тот же список, что у воркера до «готов»).

    ЗАЧЕМ (POOL_REPLY_MODULES_PREIMPORTED_V1). Первый ответ, который родитель разбирает (`pickle.loads` в потоке-читателе воркера), импортировал ~67
    модулей ядра (`materialize.*`, `wavefront.*`, `interactions.*`) под замком импорта, и остальные потоки-читатели (они же шлют воркеру следующую задачу)
    ждали его ~0.65 с: воркеры простаивали. Отказ - строка с именем: разбор ответа импортирует недостающее сам (ответ тот же). SymPy родителю не нужен
    (SYMPY_LAZY_IMPORT_V1): его поднимает только воркер (`warm_worker_sympy`).
    """

    try:
        from .envelope_pool_worker_start import load_reply_modules

        load_reply_modules()
    except Exception as exc:  # noqa: BLE001 - прогрев не ломает старт пула: первый ответ импортирует модули сам
        print(f"[CFTUV][EnvelopeDomainPool] {REPLY_MODULES_PREWARM_UNAVAILABLE}: {type(exc).__name__}: {exc}; the first reply imports them", flush=True)


def warm_parent_for_replies() -> None:
    """Работа родителя, не зависящая от домена, в старте воркеров пула (`DomainPool._launch`, пока воркеры поднимаются): модули ответа и отпечаток кода
    (COLD_PRESS_FINGERPRINT_AT_WARM_V1). Прогрев при регистрации аддона делает это в своём потоке, кнопка, стартующая пул сама, - пока ждёт «готов».
    Повтор (докомплектация пула) берёт оба из кэшей процесса."""

    warm_reply_modules()
    warm_code_identity()


def prewarm_pool(workers: int, external_python: str = "") -> float:
    """Поднимает общий пул кнопки (`get_domain_pool`) и возвращает секунды старта; 0.0 - пула нет (меньше двух воркеров) либо он не поднялся."""

    from .envelope_domain_pool import DomainPoolUnavailable, get_domain_pool

    pool = get_domain_pool(workers, external_python)
    if pool is None:
        return 0.0
    try:
        seconds = pool.warm()
    except DomainPoolUnavailable as exc:
        print(f"[CFTUV][EnvelopeDomainPool] {PREWARM_UNAVAILABLE}: {exc}; the first press starts the workers", flush=True)
        return 0.0
    return seconds  # модули ответа и отпечаток кода родитель поднял в старте воркеров (`warm_parent_for_replies`)


def _timer():
    """Таймер на главном потоке: читает настройки и отдаёт старт воркеров потоку. Однократный (`None` - не повторять)."""

    try:
        import bpy

        from .envelope_worker_python import read_worker_python

        settings = getattr(bpy.context.scene, "hotspotuv_settings", None)
        workers = int(getattr(settings, "envelope_debug_workers", 0))
        external_python = read_worker_python()
    except Exception as exc:  # noqa: BLE001 - прогрев не ломает регистрацию: кнопка стартует воркеров сама
        print(f"[CFTUV][EnvelopeDomainPool] {PREWARM_UNAVAILABLE}: settings were not read: {type(exc).__name__}: {exc}", flush=True)
        return None
    if workers >= 2:
        threading.Thread(target=prewarm_pool, args=(workers, external_python), name="cftuv-pool-prewarm", daemon=True).start()
    return None


def idle_pool_kept() -> bool:
    """SPAWNED_POOL_SETTLED_AT_PRESS_END_V1: держит ли этот Blender тёплый пул между нажатиями сам (прогрев при регистрации: интерфейс, а не `-b`, и `CFTUV_POOL_PREWARM` не `0`)."""

    import bpy

    return os.environ.get(PREWARM_SWITCH, "1") != "0" and not bpy.app.background


def schedule_pool_prewarm(*, force: bool = False) -> bool:
    """Заказывает прогрев таймером Blender; `True` - заказан. Фоновый режим без `force` и `CFTUV_POOL_PREWARM=0` не заказывают ничего."""

    import bpy

    if os.environ.get(PREWARM_SWITCH, "1") == "0" or (bpy.app.background and not force):
        return False
    if bpy.app.timers.is_registered(_timer):
        return False
    bpy.app.timers.register(_timer, first_interval=PREWARM_DELAY_SECONDS)
    return True


def cancel_pool_prewarm() -> None:
    """Снимает заказанный, но не сработавший прогрев (снятие аддона); воркеров, что уже стартовали, останавливает `shutdown_domain_pool`."""

    import bpy

    if bpy.app.timers.is_registered(_timer):
        bpy.app.timers.unregister(_timer)


__all__ = (
    "IDENTITY_PREWARM_UNAVAILABLE",
    "PREWARM_DELAY_SECONDS",
    "PREWARM_SWITCH",
    "PREWARM_UNAVAILABLE",
    "REPLY_MODULES_PREWARM_UNAVAILABLE",
    "cancel_pool_prewarm",
    "idle_pool_kept",
    "prewarm_pool",
    "schedule_pool_prewarm",
    "warm_code_identity",
    "warm_parent_for_replies",
    "warm_reply_modules",
)
