"""PREPARED_DOMAIN_WIRE_V1 on a recorded corpus: the wire's measurement and its completeness proof, domain by domain.

    python tools/native_prepared_wire_corpus.py <каталог или файл .tasks.xz> [--limit N] [--widths 0.25,0.3] [--no-proof] [--out FILE.jsonl]

Per domain (the worker's path: PREPARE, the first production, then the cold reply): the product wire (`wire_of`, no recipe) and its encode time, the
rows read back from it against the rows of the live preparation (`==`), the wire with the recipe (`recovery=True`), a byte flip and a truncation of it
(each must be a named refusal), and - unless `--no-proof` - the completeness proof: the preparation rebuilt from the wire only (`rebuild_at_edge`)
produces at every width what the live one produces, by the semantic comparator (`tools/semantic_decal_equivalence.py`: EQUAL or EQUIVALENT).

At the end, over all domains: the batch decode in Rust with no Python object (`prepared_wire_decode_all_v1`, with and without the program replay)
against unpickling the same preparations (`pickle.loads` of the worker's blob, which re-runs PREPARE), and the sizes per section. The last line is
the summary record. The corpus is read only.
"""

from __future__ import annotations

import argparse
import json
import pickle
import statistics
import struct
import sys
import time
from collections import Counter
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT / "kernel" / "src", ROOT):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

SECTIONS = {1: "IDENTITY", 2: "COVERAGE_PROGRAM", 3: "REGIONS", 4: "FRAME", 5: "PLAN_FACTS", 6: "SNAPSHOT_FACTS", 7: "RECOVERY"}


def section_sizes(wire: bytes) -> dict:
    """`{section: stored bytes}` of a wire (header 24 bytes, section headers 20): read here so the measurement does not trust the decoder."""

    count = struct.unpack_from("<I", wire, 12)[0]
    at, sizes = 24, {}
    for _ in range(count):
        tag, _flags, stored, _raw = struct.unpack_from("<HHII", wire, at)
        sizes[SECTIONS.get(tag, str(tag))] = stored
        at += 20 + stored
    return sizes


def _stats(values) -> dict:
    values = sorted(values)
    if not values:
        return {}
    return {
        "n": len(values), "mean": round(statistics.fmean(values), 1), "median": values[len(values) // 2],
        "p95": values[min(len(values) - 1, int(len(values) * 0.95))], "max": values[-1], "total": round(sum(values), 1),
    }


def _named(module, data: bytes) -> str:
    try:
        module.prepared_wire_decode_v1(data)
    except ValueError as refusal:
        return str(refusal).split(":", 1)[0]
    return "DECODED"


def _press(results):
    from cftuv.envelope_production_view import build_domain_view
    from tools import semantic_decal_equivalence as semantic

    return semantic.press_record(results, None, build_domain_view)


def prove(prepared, wire: bytes, task, widths) -> dict:
    """The completeness proof of one domain: production of the live preparation (A) and of the one rebuilt from the wire (B) at every width."""

    from cftuv.envelope_prepared_wire import rebuild_at_edge
    from cftuv.envelope_production_task import produce_domain
    from tools import semantic_decal_equivalence as semantic

    started = time.perf_counter()
    rebuilt = rebuild_at_edge(wire)
    rebuild_s = time.perf_counter() - started
    verdicts = {}
    for width in widths:
        first = produce_domain(task.patch_id, task.domain_id, prepared, width, backend="NATIVE")
        second = produce_domain(task.patch_id, task.domain_id, rebuilt, width, backend="NATIVE")
        report = semantic.compare_press_records(_press([first]), _press([second]))
        verdicts[width] = (report.verdict, [item.line() for item in report.findings][:4], first.outcome)
    return {"rebuild_s": round(rebuild_s, 4), "verdicts": verdicts}


def measure(task, module, widths, proof: bool):
    """One domain's record and its product wire (or `None`) and pickled blob (or `None`)."""

    from cftuv.envelope_export_input import task_inputs
    from cftuv.envelope_kernel_backend import entered_backend
    from cftuv.envelope_prepared_wire import WireRefused, prepared_rows, wire_of
    from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
    from cftuv.envelope_slots_pickle import dumps as slots_dumps
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    row = {"domain": task.domain_id}
    with entered_backend("NATIVE", None, None, density_backend=None):
        inputs = task_inputs(task)
    if getattr(inputs, "snapshot", None) is None:
        row["skipped"] = "NO_SNAPSHOT"
        return row, None, None
    try:
        prepared, _ = prepare_for_production_recorded(inputs.snapshot, inputs.request, backend="NATIVE", checker=inputs.checker)
    except Exception as exc:  # noqa: BLE001 - a refused preparation has no wire: its name is the record
        row["skipped"] = f"PREPARE_REFUSED: {type(exc).__name__}"
        return row, None, None
    first = produce_domain(task.patch_id, task.domain_id, prepared, task.alpha_text, lean=True, backend="NATIVE")
    row["produced"] = first.outcome
    try:
        started = time.perf_counter()
        wire = wire_of(prepared)
        row["encode_ms"] = round((time.perf_counter() - started) * 1e3, 3)
        full = wire_of(prepared, recovery=True)
    except WireRefused as refusal:
        row["refused"] = refusal.name
        return row, None, None
    row["bytes"], row["bytes_with_recovery"] = len(wire), len(full)
    row["sections"] = section_sizes(full)
    rows = module.prepared_wire_decode_v1(wire).rows(Fraction, SqrtSumV1)
    row["rows_equal"] = rows == prepared_rows(prepared)
    middle = bytearray(full)
    middle[len(full) // 2] ^= 0x80
    row["corrupt"] = [_named(module, bytes(middle)), _named(module, full[:-1]), _named(module, full[:24])]
    if proof:
        row["proof"] = prove(prepared, full, task, widths or (task.alpha_text,))
    return row, wire, slots_dumps(prepared)


def batch(module, wires, blobs) -> dict:
    from cftuv.envelope_kernel_backend import entered_backend

    out = {}
    for replay in (False, True):
        decoded, replayed, refusals, decode_ns, replay_ns = module.prepared_wire_decode_all_v1(wires, replay)
        out["replay" if replay else "decode"] = {
            "decoded": decoded, "replayed": replayed, "refusals": refusals[:5], "decode_ms": round(decode_ns / 1e6, 2), "replay_ms": round(replay_ns / 1e6, 2),
        }
    started = time.perf_counter()
    with entered_backend("NATIVE", None, None, density_backend=None):
        for blob in blobs:
            pickle.loads(blob)
    out["unpickle_ms"] = round((time.perf_counter() - started) * 1e3, 1)
    out["pickle_bytes"] = _stats([len(blob) for blob in blobs])
    return out


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("corpus")
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--widths", default="")
    parser.add_argument("--no-proof", action="store_true")
    parser.add_argument("--out", default="")
    args = parser.parse_args(argv)

    from cftuv.envelope_prepared_wire import WIRE_SCHEMA, _module
    from tools import native_snapshot_check_corpus as corpus

    module = _module()
    if module is None:
        print(f"PREPARED_WIRE_NATIVE_UNAVAILABLE: the installed extension has no PREPARED_WIRE_SCHEMA {WIRE_SCHEMA}", file=sys.stderr)
        return 2
    path = Path(args.corpus)
    files = sorted(path.glob("*" + corpus.TASK_SUFFIX)) if path.is_dir() else [path]
    widths = tuple(item for item in args.widths.split(",") if item)
    out = open(args.out, "w", encoding="utf-8") if args.out else sys.stdout  # noqa: SIM115 - closed below
    wires, blobs, records = [], [], []
    for file in files:
        tasks = [task for _, task in corpus.read_tasks(file)]
        for task in tasks[: args.limit or None]:
            row, wire, blob = measure(task, module, widths, not args.no_proof)
            row["case"] = file.name
            records.append(row)
            print(json.dumps(row, default=str), file=out, flush=True)
            if wire is not None:
                wires.append(wire)
                blobs.append(blob)
    summary = {"summary": True, "domains": len(records), "written": len(wires)}
    summary["skipped"] = dict(Counter(row["skipped"] for row in records if "skipped" in row))
    summary["refused"] = dict(Counter(row["refused"] for row in records if "refused" in row))
    written = [row for row in records if "bytes" in row]
    summary["bytes"] = _stats([row["bytes"] for row in written])
    summary["bytes_with_recovery"] = _stats([row["bytes_with_recovery"] for row in written])
    summary["sections"] = {name: _stats([row["sections"].get(name, 0) for row in written]) for name in SECTIONS.values()}
    summary["encode_ms"] = _stats([row["encode_ms"] for row in written])
    summary["rows_equal"] = dict(Counter(row["rows_equal"] for row in written))
    summary["corrupt"] = dict(Counter(name for row in written for name in row["corrupt"]))
    verdicts = Counter(verdict for row in written for verdict, _lines, _outcome in row.get("proof", {}).get("verdicts", {}).values())
    summary["proof"] = dict(verdicts)
    summary["batch"] = batch(module, wires, blobs) if wires else {}
    print(json.dumps(summary, default=str), file=out, flush=True)
    if out is not sys.stdout:
        out.close()
        print(json.dumps(summary, default=str))
    failed = verdicts.keys() - {"EQUAL", "EQUIVALENT"} or set(summary["rows_equal"]) - {True} or set(summary["corrupt"]) & {"DECODED"}
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
