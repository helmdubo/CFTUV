"""Сверка тика домена (TICK_DOMAIN_NATIVE_V1): sha256 байтов тика (`cftuv.envelope_tick_buffers`) и имя исхода у КАЖДОГО домена корпуса на нескольких ширинах.

Каждый домен корпуса готовится один раз (как держит подготовку воркер), затем считается lean-тиком (`produce_domain(lean=True)`) на ширинах подряд:
холодная ширина задачи, x1.005, x1.01, x0.99 и три ширины из зерна домена. Порядок один и тот же, поэтому память шага (сертификаты, шаблоны,
попытки записи) у прогона та же: вторая ширина проверяет состояние памяти шага, а не только холодный счёт.

`--mode reference` - эталон: lean-результат питона кодирует `encode_tick_buffers`. `--mode native` - тот же вызов продукта с нативным тиком
(`CFTUV_TICK_DOMAIN`): байты дал тик либо, при отказе тика по имени, эталон целого домена (`TICK_DOMAIN_DECLINED:<причина>`), и отказы сосчитаны.
Ответ - JSON-строка на домен (`--out`); `compare` сверяет два файла: равенство байтов и исходов по каждой ширине, отказы тика перечислены.

    python tools/native_tick_gate.py run <tasks.xz> --out ref.jsonl [--mode reference|native] [--limit N] [--start K]
    python tools/native_tick_gate.py compare ref.jsonl native.jsonl
"""

from __future__ import annotations

import argparse
import hashlib
import json
import sys
import time
from decimal import Decimal
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
#: Множители ширины тика после холодной ширины: шаг внутрь интервала, шаг дальше, шаг вниз; потом три ширины из зерна домена.
TICK_FACTORS = ("1.005", "1.01", "0.99")
SEEDED_WIDTHS = 3


def seeded_factors(domain_id: str) -> tuple[str, ...]:
    """Три множителя ширины домена из sha256 его имени: от 0.600 до 1.400 с шагом 0.001 (детерминированно, без генератора процесса)."""

    digest = hashlib.sha256(domain_id.encode("utf-8")).digest()
    return tuple(str(Decimal(600 + int.from_bytes(digest[2 * i:2 * i + 2], "big") % 801) / Decimal(1000)) for i in range(SEEDED_WIDTHS))


def widths_of(alpha_text: str, domain_id: str) -> list[tuple[str, str]]:
    """`(метка, ширина)` прогона домена: холодная, тики и зерно; ширина - десятичная строка (как у задачи)."""

    base = Decimal(alpha_text)
    found = [("cold", alpha_text)]
    found += [(f"x{factor}", str(base * Decimal(factor))) for factor in TICK_FACTORS]
    found += [(f"s{factor}", str(base * Decimal(factor))) for factor in seeded_factors(domain_id)]
    return found


def _laws(task) -> dict:
    cold = task.cold
    return {name: getattr(cold, name) for name in ("uv_policy_id", "uv_context", "topology_law") if getattr(cold, name, None) is not None}


def run_domain(task, inputs, mode: str) -> dict:
    """Подготовка домена и его тики на всех ширинах: `{"domain", "widths": [[метка, исход, sha256, путь шага] ...]}`."""

    from cftuv import envelope_production_task as task_module
    from cftuv.envelope_tick_buffers import TickBuffersUnsupported, encode_tick_buffers, tick_buffers_digest

    record = {"domain": task.domain_id, "widths": []}
    try:
        prepared, _ = task_module.prepare_for_production_recorded(
            inputs.snapshot, inputs.request, backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None, checker=inputs.checker,
        )
    except Exception as exc:  # noqa: BLE001 - подготовка отказала: домена у тика нет
        record["prepare"] = f"{type(exc).__name__}: {getattr(exc, 'outcome', '')}"
        return record
    for label, alpha in widths_of(task.alpha_text, task.domain_id):
        result = task_module.produce_domain(
            task.patch_id, task.domain_id, prepared, alpha, lean=True, backend="NATIVE", skeleton_backend=None, embedding_backend=None,
            density_backend=None, **_laws(task),
        )
        try:
            digest = tick_buffers_digest(encode_tick_buffers(result))
        except TickBuffersUnsupported as exc:
            digest = f"UNSUPPORTED:{exc}"
        record["widths"].append([label, result.outcome, digest, result.step_path])
    if mode == "native":
        from cftuv_envelope import backend

        record["tick"] = dict(getattr(backend, "TICK_DOMAIN_COUNTS", {}))
    return record


def run(argv) -> int:
    parser = argparse.ArgumentParser(prog="native_tick_gate run")
    parser.add_argument("tasks")
    parser.add_argument("--out", required=True)
    parser.add_argument("--mode", choices=("reference", "native"), default="reference")
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--start", type=int, default=0)
    args = parser.parse_args(argv)
    sys.path[:0] = [str(ROOT / "kernel" / "src"), str(ROOT)]
    from cftuv.envelope_export_input import task_inputs
    from cftuv.envelope_kernel_backend import entered_backend

    from tools import native_snapshot_check_corpus as corpus

    tasks = [task for _, task in corpus.read_tasks(args.tasks)][args.start:]
    if args.limit:
        tasks = tasks[: args.limit]
    started = time.perf_counter()
    with open(args.out, "w", encoding="utf-8") as out:
        for task in tasks:
            with entered_backend("NATIVE", None, None, density_backend=None):
                inputs = task_inputs(task)
            if getattr(inputs, "snapshot", None) is None or getattr(inputs, "request", None) is None:
                out.write(json.dumps({"domain": task.domain_id, "skipped": True}) + "\n")
                continue
            out.write(json.dumps(run_domain(task, inputs, args.mode)) + "\n")
    print(json.dumps({"tasks": len(tasks), "mode": args.mode, "seconds": round(time.perf_counter() - started, 1)}))
    return 0


def _records(path: str) -> dict:
    """`{(номер задачи, домен): запись}`: задача корпуса может повторять домен, поэтому ключ - и номер строки."""

    with open(path, encoding="utf-8") as lines:
        return {(number, record["domain"]): record for number, record in enumerate(map(json.loads, lines))}


def compare(argv) -> int:
    """Сверка двух прогонов: домены, ширины, равные байты и исходы; расхождения перечислены (первые 20). Код возврата 1 - есть расхождение."""

    first, second = (_records(path) for path in argv[:2])
    widths = same = 0
    differing = []
    for domain in sorted(set(first) | set(second)):
        a, b = first.get(domain), second.get(domain)
        if a is None or b is None:
            differing.append((domain, "MISSING", a is None, b is None))
            continue
        if a.get("prepare") != b.get("prepare") or len(a.get("widths", ())) != len(b.get("widths", ())):
            differing.append((domain, "PREPARE", a.get("prepare"), b.get("prepare")))
            continue
        for (label, outcome_a, digest_a, _path_a), (_label, outcome_b, digest_b, _path_b) in zip(a.get("widths", ()), b.get("widths", ())):
            widths += 1
            if outcome_a == outcome_b and digest_a == digest_b:
                same += 1
            else:
                differing.append((domain, label, outcome_a, outcome_b, digest_a[:16], digest_b[:16]))
    print(json.dumps({"domains": len(set(first) | set(second)), "widths": widths, "same": same, "differing": len(differing)}))
    for item in differing[:20]:
        print("DIFF", json.dumps(item))
    return 1 if differing else 0


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] not in ("run", "compare"):
        print(__doc__)
        return 2
    return run(argv[1:]) if argv[0] == "run" else compare(argv[1:])


if __name__ == "__main__":
    raise SystemExit(main())
