"""FRAME_TALLY_NATIVE_V1 (DRAG-FULL, часть 1): обходы хвоста прогона по результатам КАЖДОГО домена - в Rust, когда расширение их несёт.

`lean_counter_walk` (lean-счётчики `_record_lean_counters`) и `backend_walk` (группы записей бэкенда, которые считает `backend_summary`) - эталоны;
`lean_counter_totals_v1` и `backend_groups_v1` модуля `cftuv_native` (`native/cftuv-python/src/frame_tally.rs`) их зеркалят и дают те же значения.
Без них (старое колесо, нет расширения) и когда такой вызов падает (назван: счётчик `FRAME_TALLY_RAISED_<обход>` в профиле прогона, если он есть,
и журнал `FALLBACKS`, первый на обход напечатан) обходит эталон.
"""

from __future__ import annotations

#: Версия обходов расширения (`FRAME_TALLY_SCHEMA` модуля `cftuv_native`), под которую написан шим; иное - обходит эталон.
FRAME_TALLY_SCHEMA = 1
#: Счётчики домена, которые lean-прогон суммирует (LEAN_TICK_DIAGNOSTICS_DEFERRED_V1), в порядке ответа.
LEAN_CHECK_NAMES = ("LEAN_TICK_CHECKS_DEFERRED", "LEAN_TICK_CHECKS_SAMPLED")
#: Префикс счётчика обхода, отданного эталону потому, что вызов расширения упал.
TALLY_RAISED = "FRAME_TALLY_RAISED_"
#: `{обход: [число, текст первого]}` - вызовы расширения, которые упали (обходил эталон).
FALLBACKS: dict = {}
_PROPAGATED = (KeyboardInterrupt, SystemExit, GeneratorExit)


def _native(name: str):
    from cftuv_envelope.backend import _native as loaded

    module, _ = loaded()
    if module is None or getattr(module, "FRAME_TALLY_SCHEMA", 0) != FRAME_TALLY_SCHEMA:
        return None
    return getattr(module, name, None)


def _sequence(results):
    """Обход расширения читает список либо кортеж; иное (обходы эталона читают результаты не раз, значит это последовательность) - кортежем."""

    return results if isinstance(results, (list, tuple)) else tuple(results)


def _fallen(walk: str, exc: BaseException, profile=None) -> None:
    if profile is not None:
        profile.add_counter(TALLY_RAISED + walk.upper(), 1)
    slot = FALLBACKS.get(walk)
    if slot is None:
        FALLBACKS[walk] = [1, f"{type(exc).__name__}: {str(exc)[:200]}"]
        print(f"[CFTUV][Production] {TALLY_RAISED}{walk.upper()}: the reference walks ({FALLBACKS[walk][1]})")
    else:
        slot[0] += 1


def lean_counter_walk(results, rebased) -> tuple:
    """`(lean, материализованные, (сумма LEAN_TICK_CHECKS_DEFERRED, сумма LEAN_TICK_CHECKS_SAMPLED))` по результатам, которые не перенесены
    (`placement != rebased`): lean-результаты, материализованные, и суммы двух счётчиков домена по lean-результатам (один проход по счётчикам домена
    на оба имени: их сотни на домен, а доменов на тике тысяча)."""

    lean = sum(1 for item in results if item.lean and item.placement != rebased)
    materialized = sum(1 for item in results if item.is_materialized and item.placement != rebased)
    totals = dict.fromkeys(LEAN_CHECK_NAMES, 0)
    for item in results:
        if item.lean and item.placement != rebased:
            for key, value in item.counters:
                if key in totals:
                    totals[key] += value
    return lean, materialized, tuple(totals[name] for name in LEAN_CHECK_NAMES)


def lean_counter_totals(results, rebased, profile=None) -> tuple:
    """`lean_counter_walk` - обходом расширения (`lean_counter_totals_v1`), иначе эталоном."""

    walk = _native("lean_counter_totals_v1")
    if walk is not None:
        try:
            lean, materialized, totals = walk(_sequence(results), rebased, list(LEAN_CHECK_NAMES))
            return lean, materialized, tuple(totals)
        except _PROPAGATED:
            raise
        except BaseException as exc:  # noqa: BLE001 - вызов целиком: обходит эталон, по имени
            _fallen("lean_counters", exc, profile)
    return lean_counter_walk(results, rebased)


def backend_walk(results, cached) -> tuple:
    """`(группы, из кэша)`: `из кэша` - результаты с `placement == cached` (с записью бэкенда и без); `группы` - `[(запись, свежий, [patch_id, ...])]`
    результатов с записью (`getattr(item, "backend_record", None)`), по группе на объект записи и свежесть (`placement != cached`) в порядке их
    первого результата, номера патчей (`int(item.patch_id)`) в порядке результатов. Записи прогона неизменяемы и общие у сотен доменов: сводка
    читает запись раз на группу."""

    groups, index, hits = [], {}, 0
    for item in results:
        record = getattr(item, "backend_record", None)
        fresh = item.placement != cached
        hits += not fresh
        if record is None:
            continue
        key = (id(record), bool(fresh))
        slot = index.get(key)
        if slot is None:
            index[key] = slot = (record, bool(fresh), [])
            groups.append(slot)
        slot[2].append(int(item.patch_id))
    return groups, hits


def backend_groups(results, cached) -> tuple:
    """`backend_walk` - обходом расширения (`backend_groups_v1`), иначе эталоном."""

    walk = _native("backend_groups_v1")
    if walk is not None:
        try:
            return walk(_sequence(results), cached)
        except _PROPAGATED:
            raise
        except BaseException as exc:  # noqa: BLE001 - вызов целиком: обходит эталон, по имени
            _fallen("backend_groups", exc)
    return backend_walk(results, cached)


__all__ = (
    "FALLBACKS",
    "FRAME_TALLY_SCHEMA",
    "LEAN_CHECK_NAMES",
    "TALLY_RAISED",
    "backend_groups",
    "backend_walk",
    "lean_counter_totals",
    "lean_counter_walk",
)
