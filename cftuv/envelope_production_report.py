"""Строки владельцу и свидетельства продуктового прогона: статус, консоль, квитанция, JSON-свидетельство.

Чистый текст по результатам домена (`ProductionDomainResultV1`) и квитанции записи меша: ни кэшей сессии, ни пула, ни ядра. Вынесено из
`envelope_production_export.py` ради бюджета размера модуля (поведение и имена прежние: `envelope_production_export` их переэкспортирует).
Строка времени прогона (`production_timing_text`) переехала сюда же (PARENT_SERIAL_TRIM_V1): счётчики прогона называет `envelope_production_result`.
"""

from __future__ import annotations

import json
from pathlib import Path

from .envelope_mesh_assembly import COUNTER_FACES_OFF_PLANE_AFTER_OFFSET, COUNTER_MAX_OFF_PLANE_AFTER_OFFSET
from .envelope_production_weld import weld_console_lines
from .envelope_kernel_backend import backend_timing_suffix
from .envelope_production_result import (
    PRODUCTION_CLIP_MEMO_HITS,
    PRODUCTION_CLIP_MEMO_MISSES,
    PRODUCTION_CONTENT_PREPARATION_REUSED,
    PRODUCTION_CONTENT_RESULT_REUSED,
    PRODUCTION_LEAN_CHECKS_DEFERRED,
    PRODUCTION_LEAN_CHECKS_SAMPLED,
    PRODUCTION_PREPARATION_BUILDS,
    PRODUCTION_PREPARATION_REUSED,
    PRODUCTION_REFRESH_INCREMENTAL_RECOMPUTED,
    PRODUCTION_REFRESH_INCREMENTAL_SERVED,
    PRODUCTION_REFRESH_LEAN_DOMAINS,
    PRODUCTION_REFRESH_LEAN_FULL_DOMAINS,
    PRODUCTION_RESULT_CACHE_HIT,
    PRODUCTION_RESULT_CACHE_MISS,
    REFRESH_INCREMENTAL,
    REFRESH_LEAN,
)
from .envelope_stretch_lines import developable_stretch_lines


def refused_outcome_counts(results) -> dict[str, int]:
    """`{исход: сколько доменов}` по отказам, порядок — по имени исхода."""

    counts: dict[str, int] = {}
    for item in results:
        if not item.is_materialized:
            counts[item.outcome] = counts.get(item.outcome, 0) + 1
    return dict(sorted(counts.items()))


def _outcome_counts(rows) -> dict[str, int]:
    counts: dict[str, int] = {}
    for _patch, _domain, outcome, _detail in rows:
        counts[outcome] = counts.get(outcome, 0) + 1
    return dict(sorted(counts.items()))


def _status_text(written: int, rows, warnings=()) -> str:
    """`MATERIALIZED n / refused m (OUTCOME x2, OTHER)` и, если есть, `| warnings`."""

    rows = tuple(rows)
    text = f"MATERIALIZED {written} / refused {len(rows)}"
    counts = _outcome_counts(rows)
    if counts:
        text += " (" + ", ".join(
            name if count == 1 else f"{name} x{count}"
            for name, count in counts.items()
        ) + ")"
    names: dict[str, int] = {}
    for _patch, outcome, _detail in warnings:
        names[outcome] = names.get(outcome, 0) + 1
    if names:
        text += " | warnings: " + ", ".join(
            name if count == 1 else f"{name} x{count}"
            for name, count in sorted(names.items())
        )
    return text


def _refused_rows(results):
    return [
        (item.patch_id, item.domain_id, item.outcome, item.detail)
        for item in results
        if not item.is_materialized
    ]


def production_status_text(results) -> str:
    """Строка по результатам ПРОДУКТОВОГО пути (до записи меша)."""

    results = tuple(results)
    return _status_text(
        sum(1 for item in results if item.is_materialized), _refused_rows(results)
    )


def receipt_status_text(receipt) -> str:
    """Строка панели по КВИТАНЦИИ записи: сколько домен лежит в меше, а остальное названо.

    Пропуск писателя (`ADAPTER_*`) стоит в ней наравне с отказом продуктового
    пути: домен, которого нет в меше, не может молчать по любой из причин.
    """

    return _status_text(len(receipt.domains), receipt.skipped, receipt.warnings)


def receipt_report_level(receipt) -> str:
    """`WARNING`, если хоть один домен не в меше (по любой причине) либо есть находка; иначе `INFO`."""

    return "WARNING" if receipt.skipped or receipt.warnings else "INFO"


#: Предел детали отказа в строке консоли (знаков). Деталь отказа - первая строка (исход, счёт, первая находка), после неё
#: до конца текста идёт полная запись (`record: ...`): JSON-свидетельство и квитанция несут текст целиком, консоль - строку.
#: Тот же предел у ядра (`cftuv_envelope.embedding_refusal.COMPACT_LINE_LIMIT`); равенство держит тест.
CONSOLE_DETAIL_LIMIT = 240


def console_detail(detail, outcome="") -> str:
    """Деталь для консоли: первая строка текста отказа без повтора исхода, который строка уже называет, не длиннее `CONSOLE_DETAIL_LIMIT`.

    Текст отказа начинается с имени исхода (так он самодостаточен в JSON и квитанции); в строке консоли имя стоит перед ним, и второй раз его не печатают.
    """

    first = str(detail).split("\n", 1)[0]
    if outcome and first.startswith(f"{outcome}: "):
        first = first[len(outcome) + 2 :]
    return first if len(first) <= CONSOLE_DETAIL_LIMIT else first[: CONSOLE_DETAIL_LIMIT - 1] + "\u2026"


def _row_line(kind, patch_id, domain_id, outcome, detail) -> str:
    return (
        f"[CFTUV][Production] {kind} patch {patch_id} "
        f"(domain ...{str(domain_id)[-6:]}): {outcome}"
        + (f": {console_detail(detail, outcome)}" if detail else "")
    )


def production_console_lines(results) -> list[str]:
    """Каждый отказанный домен — строкой с исходом и деталью; затем итог."""

    results = tuple(results)
    lines = [
        _row_line("REFUSED", *row) for row in _refused_rows(results)
    ]
    lines.append(f"[CFTUV][Production] {production_status_text(results)}")
    return lines


def diagnostic_summary_lines(results) -> list[str]:
    """Диагностики батчей (`NEAR_PLANAR_...`, `U_RESTARTS_...`) по именам: сколько доменов и каких."""

    found: dict[str, list[int]] = {}
    for item in results:
        for line in item.diagnostics:
            found.setdefault(line.split(":", 1)[0], []).append(item.patch_id)
    lines = []
    for name, patches in sorted(found.items()):
        shown = sorted(set(patches))
        tail = ", ".join(str(item) for item in shown[:12])
        more = f", ... (+{len(shown) - 12})" if len(shown) > 12 else ""
        lines.append(
            f"[CFTUV][Production] DIAGNOSTIC {name}: {len(patches)} in "
            f"{len(shown)} domains (patch {tail}{more})"
        )
    return lines


#: CHORD_BUDGET_FROM_OFFSET_V1: счётчик материализатора у запроса с не опорным смещением декали (`materialize.domain`).
CHORD_BUDGET_NM = "MATERIALIZE_CHORD_BUDGET_NM"


def chord_budget_lines(results) -> list[str]:
    """Строка `CHORD` квитанции: бюджет хорды, действующий у доменов прогона (смещение декали не опорное), и сколько доменов пересчитали планы
    станций под ним либо взяли их из памяти подготовки (метка запуска `station_memo`: `MISS` и `HIT`; счётчик ответа об этом молчит).

    У опорного смещения счётчиков нет, и строки нет: квитанция прежняя.
    """

    budgets, domains, memo = set(), 0, {"MISS": 0, "HIT": 0}
    for item in results:
        counters = dict(getattr(item, "counters", ()) or ())
        if CHORD_BUDGET_NM not in counters:
            continue
        domains += 1
        budgets.add(int(counters[CHORD_BUDGET_NM]))
        label = getattr(item, "station_memo", "")
        memo[label] = memo.get(label, 0) + 1
    if not domains:
        return []
    shown = ", ".join(f"{value / 1e6:.4f} mm" for value in sorted(budgets))
    return [f"[CFTUV][Production] CHORD: budget {shown} in effect on {domains} domains (decal offset x 1/4), plans recomputed {memo['MISS']}, from memory {memo['HIT']}"]


def receipt_console_lines(receipt, results, *, profile=None) -> list[str]:
    """Консольная сводка квитанции: каждый пропущенный домен, предупреждения, диагностики, итог."""

    lines = [_row_line("REFUSED", *row) for row in receipt.skipped]
    for patch_id, outcome, detail in receipt.warnings:
        where = "mesh" if patch_id is None else f"patch {patch_id}"
        lines.append(
            f"[CFTUV][Production] WARNING {where}: {outcome}"
            + (f": {detail}" if detail else "")
        )
    lines.extend(diagnostic_summary_lines(results))
    lines.extend(developable_stretch_lines(results))
    lines.extend(weld_console_lines(getattr(receipt, "weld_counters", ())))
    lines.extend(chord_budget_lines(results))
    lines.extend(f"[CFTUV][Production] {line}" for line in _commit_tick_reports(profile, reasons=True))
    offset = dict(getattr(receipt, "offset_counters", ()) or ())
    if offset.get(COUNTER_FACES_OFF_PLANE_AFTER_OFFSET):
        lines.append(
            f"[CFTUV][Production] OFFSET: {offset[COUNTER_FACES_OFF_PLANE_AFTER_OFFSET]} faces of 4+ vertices "
            f"leave their plane after the offset, at most {offset[COUNTER_MAX_OFF_PLANE_AFTER_OFFSET] / 1e6:.3f} mm "
            "(recorded, not judged)"
        )
    lines.append(f"[CFTUV][Production] {receipt_status_text(receipt)}")
    return lines


def export_production_json(results, directory, *, label: str = "production") -> Path:
    """Батчи MATERIALIZED-доменов и сводка в `directory`: свидетельство для зонда.

    Батч идёт кодеком ядра (`GeometryBatchCodecV1`): канонические байты, их же
    читает `GeometryBatchCodecV1.loads`. Сводка — исход, детали и дайджесты
    каждого домена, всё без секунд (сравнимо между прогонами и воркерами).
    """

    from cftuv_envelope import GeometryBatchCodecV1

    folder = Path(directory)
    folder.mkdir(parents=True, exist_ok=True)
    rows = []
    for item in results:
        row = {
            "patch_id": item.patch_id,
            "domain_id": item.domain_id,
            "outcome": item.outcome,
            "detail": item.detail,
            "content_digest": item.content_digest,
            "counters": dict(item.counters),
            "diagnostics": list(item.diagnostics),
            "normal": None if item.normal is None else list(item.normal),
            "offset_normal_law": item.offset_normal_law,
            "offset_normals_digest": item.offset_normals_digest,
            "decal_topology_law": item.decal_topology_law,
            "alpha_interval": None if item.alpha_interval is None else item.alpha_interval.as_record(),
            "structure_digest": item.structure_digest,
        }
        if item.is_materialized:
            name = f"{label}_patch{item.patch_id:04d}.geometry_batch.json"
            (folder / name).write_bytes(GeometryBatchCodecV1.dumps(item.batch))
            row["batch_file"] = name
            row["semantic_digest"] = item.batch.semantic_digest.value
        rows.append(row)
    summary = folder / f"{label}_summary.json"
    summary.write_text(
        json.dumps(
            {"label": label, "domains": rows, "status": production_status_text(results)},
            ensure_ascii=False,
            indent=1,
            sort_keys=True,
        ),
        encoding="utf-8",
    )
    return summary


def production_timing_text(run) -> str:
    """Секунды прогона и работа пула в одну строку панели."""

    from .envelope_queue_export import _pool_timing_suffix

    if getattr(run, "resident", None) is not None:
        return f"Decal cold {run.wall_seconds:.2f} s | Rust {run.resident.seed.engine.threads} threads"
    kind = "cold" if run.cold else "warm"
    reused = run.counter(PRODUCTION_PREPARATION_REUSED)
    builds = run.counter(PRODUCTION_PREPARATION_BUILDS)
    cached = run.counter(PRODUCTION_RESULT_CACHE_HIT)
    computed = run.counter(PRODUCTION_RESULT_CACHE_MISS)
    content = (run.counter(PRODUCTION_CONTENT_RESULT_REUSED) or 0) + (
        run.counter(PRODUCTION_CONTENT_PREPARATION_REUSED) or 0
    )
    commit = "".join(f" | {line}" for line in _commit_tick_reports(run.profile, reasons=False))
    return (
        f"Decal {kind} {run.wall_seconds:.2f} s | preparations reused {reused}, "
        f"built {builds} | results cached {cached}, computed {computed}"
        f"{_content_timing_suffix(run, content)}"
        f"{_clip_memo_timing_suffix(run)}"
        f"{_lean_timing_suffix(run)}"
        f"{_tick_timing_suffix(run)}"
        f"{commit}"
        f"{backend_timing_suffix(run.results, run.kernel_backend, run.skeleton_backend, run.embedding_backend, density_backend=run.density_backend)}"
        f"{_pool_timing_suffix(run.profile)}"
        f"{_drag_frame_timing_suffix(run)}"
    )


def _commit_tick_reports(profile, *, reasons: bool):
    """Ответы объединённого COMMIT и домены, переданные обычному полному пути."""

    if profile is None:
        return
    from .envelope_production_export import _run_counters
    from .envelope_tick_domain import COUNTER_SNAP_RETRY

    counters = _run_counters(profile)
    for prefix, label in (("", "COMMIT native route"), (COUNTER_SNAP_RETRY, "snap retry COMMIT native route")):
        answered = counters.get(prefix + "TICK_COMMIT_ANSWERED", 0)
        decline_prefix = prefix + "TICK_COMMIT_DECLINED_"
        declined = {name.removeprefix(decline_prefix): value for name, value in counters.items() if name.startswith(decline_prefix) and value}
        if answered or declined:
            text = f"{label}: {answered} answered, {sum(declined.values())} to the regular full path"
            if reasons and declined:
                text += " (" + ", ".join(f"{name} x{value}" for name, value in sorted(declined.items())) + ")"
            yield text


def _drag_frame_timing_suffix(run) -> str:
    """DRAG_FRAME_FAST_LANE_V1: ` | drag frame: fast lane` у прогона, который дал кадр, ` | drag frame declined: <причина>` у полного пути после отказа
    кадра; пусто, когда кадра не было (строка маршрута тика та же)."""

    from .envelope_drag_frame import COUNTER_DECLINED, COUNTER_FAST
    from .envelope_production_export import _run_counters

    counters = _run_counters(run.profile)
    if counters.get(COUNTER_FAST):
        return " | drag frame: fast lane"
    declined = sorted(name[len(COUNTER_DECLINED):] for name, value in counters.items() if name.startswith(COUNTER_DECLINED) and value)
    return f" | drag frame declined: {', '.join(declined)}" if declined else ""


def _lean_timing_suffix(run) -> str:
    """` | WIDTH_REFRESH_LEAN_V1 L lean, F full`: класс обновления назван в строке панели (у COMMIT строки нет, она прежняя)."""

    if run.refresh == REFRESH_INCREMENTAL:
        return f" | {REFRESH_INCREMENTAL} {run.counter(PRODUCTION_REFRESH_INCREMENTAL_SERVED)} served by the certificate, {run.counter(PRODUCTION_REFRESH_INCREMENTAL_RECOMPUTED)} recomputed"
    if run.refresh != REFRESH_LEAN:
        return ""
    return f" | {REFRESH_LEAN} {run.counter(PRODUCTION_REFRESH_LEAN_DOMAINS)} lean, {run.counter(PRODUCTION_REFRESH_LEAN_FULL_DOMAINS)} full | LEAN_TICK_DIAGNOSTICS_DEFERRED_V1 {run.counter(PRODUCTION_LEAN_CHECKS_DEFERRED)} deferred, {run.counter(PRODUCTION_LEAN_CHECKS_SAMPLED)} sampled"


def _tick_timing_suffix(run) -> str:
    """TICK_DOMAIN_NATIVE_DEFAULT_V1: маршрут тика перетаскивания в строке панели - ` | drag tick NATIVE A answered, R to the reference` (тик спрошен:
    домены прогона, ответы и отказы по имени в счётчиках) и/или ` | drag tick reference N (<почему>)` (тик не спрошен: `TICK_ROUTE_REFERENCE_<почему>`);
    тики повтора лотереи привязки - отдельно (` | snap retry ticks: A answered, R to the reference`, префикс `TICK_SNAP_RETRY_`: его домены уже
    посчитаны, n1); пусто у прогона без lean-кадра."""

    from .envelope_production_export import _run_counters
    from .envelope_tick_domain import COUNTER_SNAP_RETRY

    counters = _run_counters(run.profile)
    answered, declined, routed = _tick_counts(counters, "")
    text = f" | drag tick NATIVE {answered} answered, {declined} to the reference" if answered or declined else ""
    if routed:
        text += " | drag tick reference " + ", ".join(f"{value} ({why})" for why, value in routed)
    answered, declined, routed = _tick_counts(counters, COUNTER_SNAP_RETRY)
    if answered or declined or routed:
        text += f" | snap retry ticks: {answered} answered, {declined + sum(value for _why, value in routed)} to the reference"
    return text


def _tick_counts(counters: dict, prefix: str) -> tuple:
    """`(ответы, отказы, [(почему, домены маршрута эталона)])` тика по счётчикам под префиксом `prefix`."""

    from .envelope_tick_domain import COUNTER_ANSWERED, COUNTER_DECLINED, COUNTER_ROUTE_REFERENCE, COUNTER_STICKY

    answered = counters.get(prefix + COUNTER_ANSWERED) or 0
    declined = (counters.get(prefix + COUNTER_STICKY) or 0) + sum(
        value or 0 for name, value in counters.items() if name.startswith(prefix + COUNTER_DECLINED)
    )
    route = prefix + COUNTER_ROUTE_REFERENCE
    return answered, declined, sorted((name[len(route):], value) for name, value in counters.items() if name.startswith(route) and value)


def _clip_memo_timing_suffix(run) -> str:
    """` | clip memo H hits, M misses`, когда у посчитанных доменов была резка с памятью стадии."""

    hits, misses = run.counter(PRODUCTION_CLIP_MEMO_HITS), run.counter(PRODUCTION_CLIP_MEMO_MISSES)
    return f" | clip memo {hits} hits, {misses} misses" if hits or misses else ""


def _content_timing_suffix(run, content: int) -> str:
    """` | content reused R results, P preparations`, когда хранилище по содержимому что-то отдало."""

    if not content:
        return ""
    return (
        f" | content reused {run.counter(PRODUCTION_CONTENT_RESULT_REUSED)} results, "
        f"{run.counter(PRODUCTION_CONTENT_PREPARATION_REUSED)} preparations"
    )


__all__ = (
    "CONSOLE_DETAIL_LIMIT",
    "console_detail",
    "diagnostic_summary_lines",
    "export_production_json",
    "production_console_lines",
    "production_status_text",
    "production_timing_text",
    "receipt_console_lines",
    "receipt_report_level",
    "receipt_status_text",
    "refused_outcome_counts",
)
