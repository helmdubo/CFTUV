"""Память alpha-НЕЗАВИСИМОЙ работы материализатора: живёт вместе с подготовкой и не меняет ответа.

ЗАЧЕМ. Подготовка очереди alpha-независима, и воркер пула держит её развёрнутой между шагами ширины
(`envelope_worker_store`), но материализатор на каждом шаге заново считал то, что от alpha не зависит: таблицу
станций цепей (`stations.chain_station_table`, 0.18 с из 3.2 с CPU `building`) и карту отрезков к цепям
(`source_chain_by_span`), подъём домена на треугольники источника (`lift_surface.surface_lift_of`) и таблицу
событий alpha (`interval`). Здесь они считаются один раз на подготовку и лежат в ней же.

ЭТО НЕ ЭВРИСТИКА. Запись — значение чистой функции подготовки (и названных параметров в ключе), поэтому попадание
равно промаху побитово. Цена домена остаётся ценой домена, как у памяти резки (`clip_memo`): стадия записывает разность
шести статей бюджета (`ExactWorkBudgetV1.replay`) и записи, которые положила в память канонизации
(`replay_factorization_memory`), а попадание их воспроизводит, поэтому `EXACT_WORK_*` и все стадии после неё платят
столько же, сколько заплатили бы после настоящего счёта. Потолок бюджета остаётся авторитетом отказа: записанная цена,
не влезающая в остаток, не повторяется, и стадия считается заново. Стадия, которой нечего записать при тёплой памяти
канонизации (повторный круг `_build` после снятого стыка), в память не ходит вовсе: её цена зависит от истории круга.

ГДЕ ЖИВЁТ. Поле подготовки (`ConveyorPreparationV1.materialize_memo`), вне равенства и представления, как контакты
источников. Пикл несёт её ПУСТОЙ (`__reduce__`): ключ пикла подготовки в памяти воркера (`envelope_worker_store.blob_key`)
остаётся хешем самой подготовки и не зависит от того, что процесс успел посчитать, а воркер заполняет память на первой
задаче и держит её, пока держит подготовку. Запись ограничена числом (`MEMO_ENTRY_LIMIT`) и ключуется отпечатком
кода ядра (`clip_memo.kernel_code_identity`): подготовка, пережившая смену кода в процессе, не отдаёт записи прежнего кода.
`CFTUV_MATERIALIZE_MEMO=0` в окружении процесса выключает память (замер «до», сверка «с памятью и без»).
"""

from __future__ import annotations

import os
import threading
import weakref
from contextlib import contextmanager

from ..exact_sqrt_sum import (
    factorization_memory_delta,
    factorization_memory_marker,
    replay_factorization_memory,
)
from .clip_memo import kernel_code_identity

ENVIRONMENT_SWITCH = "CFTUV_MATERIALIZE_MEMO"
#: Записей на подготовку: таблица станций, подъём домена и таблицы событий по законам укладки; запас на вариации.
MEMO_ENTRY_LIMIT = 12

_ENABLED = [os.environ.get(ENVIRONMENT_SWITCH, "1").strip().lower() not in ("0", "off", "false", "no")]
_LOCK = threading.Lock()
#: Все живые записи процесса: сброс разом (`clear_live_memos`) нужен тестам, которые подменяют стадию материализатора, а подготовку
#: берут из общего кэша фикстур (память подготовки пережила бы тест и отдала бы значение мимо подмены). Продуктовый путь им не пользуется.
_LIVE: "weakref.WeakSet[MaterializeMemoV1]" = weakref.WeakSet()


def memo_enabled() -> bool:
    return _ENABLED[0]


@contextmanager
def memo_disabled():
    """Материализация без памяти внутри блока (сверка «с памятью и без», замер «до»)."""

    before = _ENABLED[0]
    _ENABLED[0] = False
    try:
        yield
    finally:
        _ENABLED[0] = before


class MaterializeMemoV1:
    """Записи alpha-независимой работы ОДНОЙ подготовки: `ключ -> значение`, ключ несёт отпечаток кода ядра.

    Счётчики `hits` и `misses` — свойство процесса, а не ответ: с пиклом они не едут (копия в воркере выдавала бы
    чужие числа за свои), как у памяти контактов источников.
    """

    __slots__ = ("entries", "slots", "hits", "misses", "parametric", "__weakref__")

    def __init__(self) -> None:
        self.entries: dict = {}
        #: Записи под допуском запроса, отличным от опорного (CHORD_BUDGET_FROM_OFFSET_V1: планы станций, подъём): ОДНО заменяемое место на вид
        #: (`вид -> (ключ, значение)`), вне очереди `entries`. Смена смещения декали заменяет место, а не вытесняет из очереди опорные записи и
        #: сертификаты шага ширины (иначе пятое новое смещение давало `FALLBACK:NO_CERTIFICATE`).
        self.slots: dict = {}
        self.hits = 0
        self.misses = 0
        #: Память наклонов сертификата перетаскивания (`parametric.SlopeMemoV1`, PARAMETRIC_SLOPE_MEMO_V1) либо `None`: СВОЁ место, а не запись `entries`, поэтому
        #: она не вытесняет записи подготовки (шаг ширины, таблицу станций, подъём) и они не вытесняют её.
        self.parametric = None
        _LIVE.add(self)

    def __reduce__(self):
        return (type(self), ())

    def __len__(self) -> int:
        return len(self.entries)

    def remembered(self, key: tuple, compute, *, replaceable: bool = False):
        """`compute()` один раз на ключ: чистое значение без цены (подъём домена, таблица событий).

        `replaceable` - запись живёт в заменяемом месте своего вида (`slots`, вид - `key[0]`), а не в очереди `entries`."""

        if not _ENABLED[0]:
            return compute()
        full = (kernel_code_identity(), *key)
        found = self._slot(full) if replaceable else self.entries.get(full)
        if found is None:
            found = compute()
            if replaceable:
                with _LOCK:
                    self.slots[key[0]] = (full, found)
            else:
                self._store(full, found)
            self.misses += 1
        else:
            self.hits += 1
        return found

    def _slot(self, full: tuple):
        held = self.slots.get(full[1])
        return held[1] if held is not None and held[0] == full else None

    def priced(self, key: tuple, budget, compute):
        """`compute()` через память С ЦЕНОЙ: попадание воспроизводит записанные статьи бюджета и записи памяти канонизации.

        Память записывает только промах, посчитанный при ХОЛОДНОЙ памяти канонизации и без траты на вызов, который
        вызывающий проверил сам (`cold`); здесь цена записывается как разность до и после и повторяется как есть.
        """

        if not _ENABLED[0]:
            return compute()
        full = (kernel_code_identity(), *key)
        found = self.entries.get(full)
        if found is not None:
            value, spent, memory = found
            if budget.replay(spent):
                replay_factorization_memory(memory)
                self.hits += 1
                return value
        marker = factorization_memory_marker()
        before = budget.spent_by_article()
        value = compute()
        spent = tuple(after - was for after, was in zip(budget.spent_by_article(), before))
        self._store(full, (value, spent, factorization_memory_delta(marker)))
        self.misses += 1
        return value

    def fetch(self, key: tuple):
        """Запись под ключом либо `None` (без счёта попаданий): записи шага ширины (`step`) читаются не как значение подготовки."""

        if not _ENABLED[0]:
            return None
        full = (kernel_code_identity(), *key)
        found = self.entries.get(full)
        return self._slot(full) if found is None else found

    def put(self, key: tuple, value) -> None:
        """Записать (заменить) значение под ключом: запись шага ширины заменяется новой, а не сохраняется первой."""

        if not _ENABLED[0]:
            return
        full = (kernel_code_identity(), *key)
        with _LOCK:
            self.entries.pop(full, None)
        self._store(full, value)

    def _store(self, key: tuple, entry) -> None:
        with _LOCK:
            if key in self.entries:
                return
            while len(self.entries) >= MEMO_ENTRY_LIMIT:
                del self.entries[next(iter(self.entries))]
            self.entries[key] = entry


def clear_live_memos() -> None:
    """Сбросить память ВСЕХ живых подготовок процесса (тесты: стадию подменили, подготовка общая)."""

    for memo in tuple(_LIVE):
        memo.entries.clear()
        memo.slots.clear()
        memo.hits = memo.misses = 0
        memo.parametric = None


def memo_of(prepared) -> MaterializeMemoV1 | None:
    """Память подготовки либо `None` (подготовка без неё: собрана мимо `prepare_conveyor` либо пикл старого кода)."""

    return getattr(prepared, "materialize_memo", None)
