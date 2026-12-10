"""FRAME_TALLY_NATIVE_V1 (DRAG-FULL, часть 1): обходы хвоста прогона по результатам КАЖДОГО домена - в Rust, когда расширение их несёт.

`lean_counter_walk` (lean-счётчики `_record_lean_counters`), `backend_walk` (группы записей бэкенда, которые считает `backend_summary`) и
`run_counter_walk` (счётчики прогона по результатам, `_record_run_counters`; RUN_TALLY_NATIVE_V1, часть 2c) - эталоны; `lean_counter_totals_v1`,
`backend_groups_v1` и `run_counter_totals_v1` модуля `cftuv_native` (`native/cftuv-python/src/frame_tally.rs`) их зеркалят и дают те же значения.
Без них (старое колесо, нет расширения) и когда такой вызов падает (назван: счётчик `FRAME_TALLY_RAISED_<обход>` в профиле прогона, если он есть,
и журнал `FALLBACKS`, первый на обход напечатан) обходит эталон.
"""

from __future__ import annotations

from dataclasses import dataclass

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


@dataclass(frozen=True, slots=True)
class EntryTallyV1:
    """RUN_TALLY_NATIVE_V1: счётчики прогона по ЗАПИСЯМ доменов (не по результатам) и флаг «домен считает» каждой записи (`computes`, в их порядке).

    Записи устоявшегося кадра перетаскивания между шагами - те же объекты (DRAG_FRAME_FAST_LANE_V1): кадр складывает их счёт один раз и
    прибавляет к нему счёт записей, которые шаг сканирует заново (`plus`)."""

    prepared: int
    cache_hit: int
    cache_miss: int
    content_keyed: int
    content_result_reused: int
    content_preparation_reused: int
    content_unkeyed: int
    rebased: int
    computes: tuple

    def plus(self, other: "EntryTallyV1", computes: tuple) -> "EntryTallyV1":
        """Сумма счётов двух частей записей прогона; `computes` - флаги всех записей в порядке прогона (части перемежаются)."""

        return EntryTallyV1(
            self.prepared + other.prepared, self.cache_hit + other.cache_hit, self.cache_miss + other.cache_miss,
            self.content_keyed + other.content_keyed, self.content_result_reused + other.content_result_reused,
            self.content_preparation_reused + other.content_preparation_reused, self.content_unkeyed + other.content_unkeyed,
            self.rebased + other.rebased, computes,
        )


def entry_tally(entries) -> EntryTallyV1:
    """Один проход по записям доменов прогона: то, что `_record_run_counters` и `_record_content_counters` считали по записям каждый своим обходом."""

    prepared = hit = miss = keyed = result_reused = preparation_reused = unkeyed = rebased = 0
    computes = []
    for item in entries:
        prepared += item.prepared is not None
        hit += item.failure is None and (item.cached is not None or item.carried is not None) and not item.rebased
        computed = item.computes
        miss += computed
        computes.append(computed)
        keyed += item.content_key is not None
        reuse = item.reuse
        result_reused += reuse == "result"
        preparation_reused += reuse == "preparation"
        unkeyed += item.export is not None and item.content_key is None
        rebased += bool(item.rebased)
    return EntryTallyV1(prepared, hit, miss, keyed, result_reused, preparation_reused, unkeyed, rebased, tuple(computes))


#: Статусы заверенного интервала, которые прогон считает (`_record_run_counters`), в порядке ответа `run_counter_walk`.
INTERVAL_STATUSES = ("CERTIFIED", "AT_EVENT", "NOT_CERTIFIED")
_FALLBACK = "FALLBACK:"


def run_counter_walk(results, computes) -> tuple:
    """RUN_TALLY_NATIVE_V1: счётчики прогона по результатам (`_record_run_counters`) одним проходом: `(попадания памяти обрезки, промахи,
    {метка памяти наклонов: число}, быстрые шаги, {причина полного счёта шага: число}, расхождения сверки шага, (числа статусов
    INTERVAL_STATUSES), построенные)`. Память обрезки, метки, шаги - по ПОСЧИТАННЫМ доменам (`computes` - флаг записи домена в порядке
    результатов, как `zip` записей и результатов), статусы и построенные - по всем результатам."""

    clip_hits = clip_misses = fast = mismatch = materialized = 0
    labels: dict = {}
    reasons: dict = {}
    statuses = [0] * len(INTERVAL_STATUSES)
    for item, computed in zip(results, computes):
        if computed:
            memo = item.clip_memo
            if memo == "HIT":
                clip_hits += 1
            elif memo == "MISS":
                clip_misses += 1
            if getattr(item, "parametric", None) is not None:
                label = getattr(item.parametric, "memo", "")
                labels[label] = labels.get(label, 0) + 1
            path = item.step_path
            if path:
                if path == "FAST_HIT":
                    fast += 1
                if path.startswith(_FALLBACK):
                    reason = path[len(_FALLBACK) :]
                    reasons[reason] = reasons.get(reason, 0) + 1
                if path.startswith("VERIFY_MISMATCH"):
                    mismatch += 1
    for item in results:
        interval = item.alpha_interval
        if interval is not None:
            for at, status in enumerate(INTERVAL_STATUSES):
                if interval.status == status:
                    statuses[at] += 1
        if item.is_materialized:
            materialized += 1
    return clip_hits, clip_misses, labels, fast, reasons, mismatch, tuple(statuses), materialized


def run_counter_totals(results, computes, profile=None) -> tuple:
    """`run_counter_walk` - обходом расширения (`run_counter_totals_v1`), иначе эталоном."""

    walk = _native("run_counter_totals_v1")
    if walk is not None:
        try:
            clip_hits, clip_misses, labels, fast, reasons, mismatch, statuses, materialized = walk(
                _sequence(results), [bool(item) for item in computes], list(INTERVAL_STATUSES)
            )
            return clip_hits, clip_misses, labels, fast, reasons, mismatch, tuple(statuses), materialized
        except _PROPAGATED:
            raise
        except BaseException as exc:  # noqa: BLE001 - вызов целиком: обходит эталон, по имени
            _fallen("run_counters", exc, profile)
    return run_counter_walk(results, computes)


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
    "EntryTallyV1",
    "FALLBACKS",
    "FRAME_TALLY_SCHEMA",
    "INTERVAL_STATUSES",
    "LEAN_CHECK_NAMES",
    "TALLY_RAISED",
    "backend_groups",
    "backend_walk",
    "entry_tally",
    "lean_counter_totals",
    "lean_counter_walk",
    "run_counter_totals",
    "run_counter_walk",
)
