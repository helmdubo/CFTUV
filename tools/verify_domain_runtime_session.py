"""Replay width changes against the DEV oracle and measure the two Windows transports."""
from __future__ import annotations

import argparse
from contextlib import contextmanager
from copy import deepcopy
import hashlib
import json
import math
import os
from pathlib import Path
import statistics
import subprocess
import tempfile
import threading
import time
from zipfile import ZipFile

from binary_kernel_oracle.oracle import compare, DecalTopologyLawV1, run_reference
from package_domain_runtime import EXECUTABLE


FIXTURES = Path(__file__).parent / "binary_kernel_oracle/fixtures"


def encode(message):
    return json.dumps(message, allow_nan=False, separators=(",", ":")).encode() + b"\n"


@contextmanager
def open_session(binary, topology, env):
    with subprocess.Popen([str(binary), "--session", "--topology", topology], cwd=binary.parent,
                          env=env, stdin=subprocess.PIPE, stdout=subprocess.PIPE) as child:
        watchdog = threading.Timer(120, child.kill)
        watchdog.start()
        try:
            def exchange(command):
                message = encode(command)
                started = time.perf_counter_ns()
                child.stdin.write(message)
                child.stdin.flush()
                answer = child.stdout.readline()
                elapsed = (time.perf_counter_ns() - started) / 1e6
                if not answer:
                    raise RuntimeError(f"domain session closed during {command['op']}")
                return json.loads(answer), elapsed

            yield exchange
        finally:
            child.stdin.close()
            try:
                child.wait(timeout=5)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
            watchdog.cancel()
        if child.returncode:
            raise RuntimeError(f"domain session failed with {child.returncode}")


def verify_lifecycle(binary, topology, env):
    law = DecalTopologyLawV1(topology)
    first = json.loads((FIXTURES / "host_straight.json").read_bytes())
    opposed = json.loads((FIXTURES / "host_opposed_before.json").read_bytes())
    widths = ("0.058868885040283203125", "1", "1.9999847412109375", "2", "2.25")
    previous = None
    steps = 0
    with open_session(binary, topology, env) as send:
        for generation, wire in enumerate((first, opposed), 1):
            reply, _ = send({"op": "prepare", "generation": generation, **wire})
            assert reply["status"] == "PREPARED", reply
            compare(run_reference(wire, topology=law), reply["initial"])
            handle = reply["handle"]
            assert isinstance(handle["session_id"], str) and handle["session_id"]
            assert handle == {"generation": generation, "session_id": handle["session_id"],
                              "request_id": wire["request"]["decal_request_id"]["value"],
                              "domain_id": wire["snapshot"]["patch_domains"][0]["patch_domain_id"]["value"],
                              "source_revision": wire["snapshot"]["source_revision"]["value"]}, handle
            if previous:
                assert previous["session_id"] == handle["session_id"]
                stale, _ = send({"op": "width", "handle": previous, "alpha": "1"})
                assert stale["outcome"] == "SESSION_HANDLE_STALE", stale
            invalid = deepcopy(wire)
            invalid["snapshot"]["surface_ir"]["source_revision"]["value"] = "unrelated"
            failed, _ = send({"op": "prepare", "generation": generation + 1, **invalid})
            assert failed["status"] == "REFUSED", failed
            for width in widths:
                current = deepcopy(wire)
                current["request"]["requested_alpha"]["value"] = width
                result, _ = send({"op": "width", "handle": handle, "alpha": width})
                compare(run_reference(current, topology=law), result)
                steps += 1
            previous = handle
        closed, _ = send({"op": "close", "handle": previous})
        assert closed["status"] == "CLOSED", closed
        denied, _ = send({"op": "width", "handle": previous, "alpha": "1"})
        assert denied["outcome"] == "SESSION_HANDLE_CLOSED", denied
    with open_session(binary, topology, env) as restarted:
        fresh, _ = restarted({"op": "prepare", "generation": 2, **opposed})
        assert fresh["handle"]["session_id"] != previous["session_id"]
        denied, _ = restarted({"op": "width", "handle": previous, "alpha": "1"})
        assert denied["outcome"] == "SESSION_HANDLE_STALE", denied
    return steps


def timing(binary, env):
    topology = "SILHOUETTE_TOPOLOGY_V1"
    wire = json.loads((FIXTURES / "host_opposed_before.json").read_bytes())
    samples = {"new_process_full_input_ms": [], "resident_width_only_ms": []}
    with open_session(binary, topology, env) as send:
        prepared, prepare_ms = send({"op": "prepare", "generation": 1, **wire})
        for i in range(33):
            width = str((i + 16) / 16)
            wire["request"]["requested_alpha"]["value"] = width
            payload = encode(wire)
            started = time.perf_counter_ns()
            cold = subprocess.run([str(binary)], cwd=binary.parent, env=env, input=payload,
                                  stdout=subprocess.PIPE, timeout=30, check=True)
            cold_ms = (time.perf_counter_ns() - started) / 1e6
            warm, warm_ms = send({"op": "width", "handle": prepared["handle"], "alpha": width})
            compare(json.loads(cold.stdout), warm)
            if i:
                samples["new_process_full_input_ms"].append(cold_ms)
                samples["resident_width_only_ms"].append(warm_ms)
    return {"sample_size": 32, "resident_prepare_ms": prepare_ms,
            "measurements": {k: {"p50": statistics.median(v), "p90": sorted(v)[math.ceil(.9 * len(v)) - 1],
                                 "samples": v} for k, v in samples.items()}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("report", type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as work, ZipFile(args.archive) as archive:
        if archive.namelist() != [EXECUTABLE]:
            raise ValueError("unexpected runtime package contents")
        binary = Path(work) / EXECUTABLE
        binary.write_bytes(archive.read(EXECUTABLE))
        system = os.environ["SystemRoot"]
        env = {"SystemRoot": system, "PATH": str(Path(system) / "System32"), "TEMP": work, "TMP": work}
        checks = {t: verify_lifecycle(binary, t, env) for t in ("TRIANGLES_V1", "SILHOUETTE_TOPOLOGY_V1")}
        report = {"binary_sha256": hashlib.sha256(binary.read_bytes()).hexdigest(), "width_oracle_checks": checks,
                  "scope": "one constructed rectangular domain; no Blender UI",
                  "timing": timing(binary, env)}
    args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print({k: round(v["p50"], 3) for k, v in report["timing"]["measurements"].items()})
