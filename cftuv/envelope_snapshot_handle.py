"""Снапшот холодного домена едет от воркера байтами `graph_pack` и разворачивается у родителя, только когда его читают (SNAPSHOT_HANDLE_V1).

Зачем. Ответ холодного домена пула несёт снапшот выгрузки (`DomainTaskResultV1.snapshot`): родитель кладёт его в метрику сессии. Распикливание ответов
идёт в потоках чтения родителя под GIL, и снапшот - 1.5-1.6 с из 2.7 с распикливания всех ответов `cover.008` (замер по 1052 настоящим ответам): питоновский
`_dataclass_setstate` на каждой записи. А холодная кнопка читает в снапшоте только слепок проверки воркера (`envelope_snapshot_check.snapshot_witness`) и
наличие карты-полосы (`envelope_scan_memo.carries_band`); остальное читают позже и не всегда.

Как. Воркер пакует снапшот портом (`cftuv_native.snapshot_pack` - это `graph_pack`, COMMIT_BATCH_PACK_V1, на колесе с `graph_facts`) и кладёт в ответ
`PackedSnapshotV1`; при распикливании он становится `AnalysisSnapshotV1` этого модуля - подклассом снапшота ядра с тем же именем, у которого поля не заданы,
а есть байты. Факты (`facts_of`) читаются из байтов портом (`graph_facts`, `graph_facts.rs`) по путям (`evaluate_path` - эталон и смысл пути), ничего не
строя. Любое другое чтение поля разворачивает снапшот целиком (`graph_unpack`: тот же граф, что дал бы `pickle.loads`) и дальше это обычный снапшот. Пикл,
копия и сравнение дают и видят обычный `AnalysisSnapshotV1`, поэтому подкласс не покидает процесса.

Отказ всегда назван. Заказ (`CFTUV_SNAPSHOT_HANDLE` = `NATIVE` | `PICKLE`, по умолчанию `NATIVE`), бэкенд задачи `PYTHON`, колесо без `graph_facts` и граф,
которого порт не несёт (`int` шире 64 бит), - снапшот едет пиклом, как раньше, и домен несёт счётчик причины (`HANDLE_COUNTERS`). Отказ чтения фактов у
родителя (`FALLBACKS`, строка консоли раз на причину) - факты читаются на развёрнутом снапшоте. Счёт процесса (`COUNTS`): сколько снапшотов пришло байтами,
сколько раз факты прочитаны портом и сколько снапшотов развернуто.
"""

from __future__ import annotations

import copyreg
import os
import threading

HANDLE_ENVIRONMENT = "CFTUV_SNAPSHOT_HANDLE"
HANDLE_NATIVE = "NATIVE"
HANDLE_PICKLE = "PICKLE"
DEFAULT_HANDLE = HANDLE_NATIVE

#: Исход упаковки снапшота холодного домена в воркере -> счётчик профиля под доменом.
HANDLE_PACKED = "PRODUCTION_SNAPSHOT_HANDLE_PACKED"
HANDLE_DECLINED = "PRODUCTION_SNAPSHOT_HANDLE_DECLINED"
HANDLE_PICKLED = "PRODUCTION_SNAPSHOT_HANDLE_PICKLED"
HANDLE_COUNTERS = (HANDLE_PACKED, HANDLE_DECLINED, HANDLE_PICKLED)

#: Счёт процесса: `received` - снапшотов пришло байтами, `facts` - чтений фактов портом, `facts_declined` - чтений на развёрнутом снапшоте после отказа порта,
#: `materialized` - снапшотов развернуто.
COUNTS = {"received": 0, "facts": 0, "facts_declined": 0, "materialized": 0}
#: `{(исход, операция): [число, текст первой причины]}` откатов порта за процесс.
FALLBACKS: dict = {}

_CLASS: list = []
_LOCK = threading.Lock()


def handle_order() -> str:
    """Заказ среды процесса; неизвестное имя - `ValueError`."""

    text = os.environ.get(HANDLE_ENVIRONMENT, "").strip().upper() or DEFAULT_HANDLE
    if text not in (HANDLE_NATIVE, HANDLE_PICKLE):
        raise ValueError(f"unknown {HANDLE_ENVIRONMENT} {text!r}: expected NATIVE or PICKLE")
    return text


def _native(operation: str, *arguments) -> tuple:
    from cftuv_envelope.backend import graph_pack_compute

    done, answer, fallbacks = graph_pack_compute(operation, *arguments)
    for key, (count, detail) in fallbacks.items():
        slot = FALLBACKS.get(key)
        if slot is None:
            FALLBACKS[key] = [count, detail]
            print(f"[CFTUV][Production] SNAPSHOT HANDLE: {key[1]} declined ({key[0]}: {detail})")
        else:
            slot[0] += count
    return done, answer


# --------------------------------------------------------------------------
# Пути фактов: эталон чтения из байтов (`graph_facts.rs` повторяет его; тест закрепляет исходник)
# --------------------------------------------------------------------------


def _field_names(value):
    import dataclasses

    if isinstance(value, type) or not dataclasses.is_dataclass(value):
        return None
    return tuple(item.name for item in dataclasses.fields(value))


def _absent_class(rest: tuple):
    if rest == ("@",):
        return None
    raise ValueError(f"SNAPSHOT_HANDLE_V1: the step {rest[0]!r} after a field the record does not have" if rest else "SNAPSHOT_HANDLE_V1: a path ends at a field the record does not have")


def evaluate_path(value, path: tuple):
    """Ответ пути `path` на графе `value` (графе `graph_unpack`: записи - замороженные slots-датаклассы, члены перечислений, кортежи, `frozenset`, скаляры).

    Шаг - имя поля записи; `"*"` - каждый элемент кортежа либо `frozenset` (ответ - список; у `frozenset` порядок не задан, читать как мультимножество);
    последний шаг `"#"` - длина кортежа, `frozenset`, `str` либо `bytes`; `"?"` - длины полей записи, которые `frozenset`, в порядке полей; `"@"` -
    `(модуль, qualname)` записи либо члена перечисления, `None` у любого другого значения и у поля, которого у записи нет. Без последнего шага лист -
    `None`, `bool`, `int`, `float` либо `str`. Иное - `ValueError`.
    """

    from enum import Enum

    if not path:
        if value is None or type(value) in (bool, int, float, str):
            return value
        raise ValueError(f"SNAPSHOT_HANDLE_V1: a path ends at a {type(value).__name__}, not a scalar")
    step, rest = path[0], tuple(path[1:])
    names = _field_names(value)
    if step == "@" and not rest:
        return (type(value).__module__, type(value).__qualname__) if names is not None or isinstance(value, Enum) else None
    if step == "#" and not rest and type(value) in (tuple, frozenset, str, bytes):
        return len(value)
    if step == "?" and not rest and names is not None:
        return tuple(len(found) for name in names if isinstance(found := getattr(value, name), frozenset))
    if step == "*" and type(value) in (tuple, frozenset):
        return [evaluate_path(item, rest) for item in value]
    if step in ("@", "#", "?", "*") or names is None:
        raise ValueError(f"SNAPSHOT_HANDLE_V1: the step {step!r} at a {type(value).__name__}")
    if step not in names:
        return _absent_class(rest)
    return evaluate_path(getattr(value, step), rest)


# --------------------------------------------------------------------------
# Снапшот байтами
# --------------------------------------------------------------------------


def lazy_class():
    """Подкласс `AnalysisSnapshotV1` ядра с тем же именем: поля - из байтов при первом чтении (один на процесс, от живого класса ядра)."""

    if _CLASS:
        return _CLASS[0]
    with _LOCK:
        if _CLASS:
            return _CLASS[0]
        import dataclasses

        from cftuv_envelope.contracts.analysis import AnalysisSnapshotV1 as Plain

        names = tuple(item.name for item in dataclasses.fields(Plain))
        known = frozenset(names)

        class AnalysisSnapshotV1(Plain):
            __slots__ = ("_packed",)

            def __getattr__(self, name):
                if name in known:  # поле не задано: снапшот ещё байты
                    _materialize(self, Plain, names)
                    return object.__getattribute__(self, name)
                raise AttributeError(f"'AnalysisSnapshotV1' object has no attribute {name!r}")

            def __eq__(self, other):
                if isinstance(other, Plain):
                    return tuple(getattr(self, name) for name in names) == tuple(getattr(other, name) for name in names)
                return NotImplemented

            __hash__ = Plain.__hash__

            def plain(self):
                """Обычный `AnalysisSnapshotV1` тех же полей (тех же объектов)."""

                found = object.__new__(Plain)
                for name in names:
                    object.__setattr__(found, name, getattr(self, name))
                return found

            def __reduce_ex__(self, protocol):
                # то, что развернёт обычный снапшот: `object.__new__(AnalysisSnapshotV1)` ядра и его `_dataclass_setstate` над значениями полей
                return (copyreg._reconstructor, (Plain, object, None), tuple(getattr(self, name) for name in names))

            def __copy__(self):
                return self.plain()

            def __deepcopy__(self, memo):
                import copy

                return copy.deepcopy(self.plain(), memo)

        AnalysisSnapshotV1.__qualname__ = Plain.__qualname__
        _CLASS.append(AnalysisSnapshotV1)
    return _CLASS[0]


def _materialize(snapshot, plain_class, names) -> None:
    from .envelope_batch_pack import unpack

    blob = object.__getattribute__(snapshot, "_packed")
    found = unpack(blob)
    if type(found) is not plain_class:
        raise TypeError(f"SNAPSHOT_HANDLE_V1: the bytes of a snapshot hold a {type(found).__qualname__}")
    for name in names:
        object.__setattr__(snapshot, name, object.__getattribute__(found, name))
    object.__setattr__(snapshot, "_packed", None)
    COUNTS["materialized"] += 1


def lazy_snapshot(blob: bytes):
    """Снапшот байтами `blob` (`graph_pack`): так распикливается `PackedSnapshotV1`.

    Распикливает поток чтения ответов: класса снапшота байтами нет (ядро не импортируется) - снапшот разворачивается сразу (`materialized`), а не роняет ответ.
    """

    try:
        kind = lazy_class()
    except ImportError:
        from .envelope_batch_pack import unpack

        with _LOCK:
            COUNTS["materialized"] += 1
        return unpack(blob)
    found = object.__new__(kind)
    object.__setattr__(found, "_packed", blob)
    with _LOCK:  # распикливают потоки чтения ответов, по одному на воркер
        COUNTS["received"] += 1
    return found


def packed_bytes(value) -> bytes | None:
    """Байты снапшота, который ещё не развернут; `None` - любое другое значение."""

    if not _CLASS or type(value) is not _CLASS[0]:
        return None
    try:
        return object.__getattribute__(value, "_packed")
    except AttributeError:
        return None


def facts_of(value, paths: tuple) -> list:
    """`[evaluate_path(value, path) for path in paths]`: у снапшота байтами - портом из байтов, ничего не разворачивая; иначе (и после отказа порта) - на объектах."""

    blob = packed_bytes(value)
    if blob is not None:
        done, answer = _native("graph_facts", blob, paths)
        if done:
            COUNTS["facts"] += 1
            return answer
        COUNTS["facts_declined"] += 1
    return [evaluate_path(value, path) for path in paths]


class PackedSnapshotV1:
    """Снапшот воркера байтами `graph_pack` на пути к родителю: распикливается в снапшот байтами (`lazy_snapshot`)."""

    __slots__ = ("blob",)

    def __init__(self, blob: bytes) -> None:
        self.blob = blob

    def __reduce__(self):
        return (lazy_snapshot, (self.blob,))


def reply_fields(task, result) -> dict:
    """Поля ответа холодного домена со снапшотом байтами (`snapshot`, счётчик исхода в `export_counters`); `{}` - снапшота в ответе нет."""

    snapshot = result.snapshot
    if snapshot is None:
        return {}
    from .envelope_debug_profile import EnvelopeDebugCounterV1

    if handle_order() != HANDLE_NATIVE or getattr(task.backend, "value", task.backend) != HANDLE_NATIVE:
        outcome, changes = HANDLE_PICKLED, {}
    else:
        done, blob = _native("snapshot_pack", snapshot)
        outcome, changes = (HANDLE_PACKED, {"snapshot": PackedSnapshotV1(blob)}) if done else (HANDLE_DECLINED, {})
    changes["export_counters"] = (*result.export_counters, EnvelopeDebugCounterV1(outcome, 1, task.domain_id))
    return changes


__all__ = (
    "COUNTS",
    "DEFAULT_HANDLE",
    "FALLBACKS",
    "HANDLE_COUNTERS",
    "HANDLE_DECLINED",
    "HANDLE_ENVIRONMENT",
    "HANDLE_NATIVE",
    "HANDLE_PACKED",
    "HANDLE_PICKLE",
    "HANDLE_PICKLED",
    "PackedSnapshotV1",
    "evaluate_path",
    "facts_of",
    "handle_order",
    "lazy_class",
    "lazy_snapshot",
    "packed_bytes",
    "reply_fields",
)
