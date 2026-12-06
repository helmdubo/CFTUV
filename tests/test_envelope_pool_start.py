"""Старт пула и труба ответов воркера: REPLY_PIPE_WIDE_V1, WORKER_READY_BEFORE_WARM_V1, POOL_SPAWNED_AT_PRESS_V1.

Ответ от всех трёх не зависит ни в одном байте (равенство пула последовательному пути держат `test_envelope_domain_pool.py` и
`test_envelope_pool_dynamics.py`, которые теперь идут через широкую трубу и ранний «готов»); здесь - кто кого ждёт и что каждый исход назван.
"""

from __future__ import annotations

import ast
import io
import os
import queue
import subprocess
import sys
import threading
from pathlib import Path

import pytest

KERNEL_SRC = Path(__file__).resolve().parents[1] / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

from cftuv import envelope_domain_pool as pool_module  # noqa: E402
from cftuv import envelope_pool_pipes as pipes  # noqa: E402
from cftuv.envelope_domain_pool import DomainPool, encode_frame, get_domain_pool, shutdown_domain_pool  # noqa: E402

HOST = Path(__file__).resolve().parents[1] / "cftuv"
WINDOWS = os.name == "nt"


@pytest.fixture(autouse=True)
def _no_pool_outlives_a_test():
    yield
    shutdown_domain_pool()


def _refuse(size):
    raise OSError(f"no pipe of {size} bytes")


# --------------------------------------------------------------------------
# REPLY_PIPE_WIDE_V1
# --------------------------------------------------------------------------


@pytest.mark.skipif(not WINDOWS, reason="the wide pipe is a Windows pipe; elsewhere the system pipe is named")
def test_a_wide_reply_pipe_takes_a_whole_reply_before_the_parent_reads_it():
    stdout, stream, outcome, reason = pipes.open_reply_pipe()
    payload = b"x" * (200 * 1024)  # больше наибольшего ответа `cover.008` (~165 КБ): труба по умолчанию (4 КБ) держала бы запись до чтения
    written = []
    writer = threading.Thread(target=lambda: written.append(os.write(stdout, payload)), daemon=True)
    try:
        assert (outcome, reason) == (pipes.REPLY_PIPE_WIDE, "")
        writer.start()
        writer.join(timeout=10.0)
        assert not writer.is_alive() and written == [len(payload)], "the reply waited for the reader"
    finally:
        pipes.close_child_end(stdout)
    try:
        assert stream.read() == payload  # конец записи закрыт: чтение доходит до конца потока
    finally:
        stream.close()


@pytest.mark.skipif(not WINDOWS, reason="the wide pipe is a Windows pipe")
def test_a_pipe_that_cannot_be_made_wide_is_named_and_the_system_pipe_answers(capsys):
    stdout, stream, outcome, reason = pipes.open_reply_pipe(create=_refuse)

    assert stdout is subprocess.PIPE and stream is None
    assert outcome == pipes.REPLY_PIPE_WIDE_UNAVAILABLE and "no pipe" in reason
    assert pipes.REPLY_PIPE_WIDE_UNAVAILABLE in capsys.readouterr().out


def test_real_workers_reply_through_the_wide_pipe_or_name_why_not(monkeypatch):
    pool = get_domain_pool(2)
    pool.ensure_started()
    expected = (pipes.REPLY_PIPE_WIDE if WINDOWS else pipes.REPLY_PIPE_SYSTEM, "")
    assert pool.reply_pipes == (expected, expected)
    shutdown_domain_pool()

    monkeypatch.setattr(pool_module, "open_reply_pipe", lambda: pipes.open_reply_pipe(create=_refuse))
    fallback = get_domain_pool(2)
    fallback.ensure_started()
    assert fallback.worker_count == 2
    assert {item[0] for item in fallback.reply_pipes} == {pipes.REPLY_PIPE_WIDE_UNAVAILABLE if WINDOWS else pipes.REPLY_PIPE_SYSTEM}


# --------------------------------------------------------------------------
# WORKER_READY_BEFORE_WARM_V1
# --------------------------------------------------------------------------


def _worker_main_calls() -> list[str]:
    tree = ast.parse((HOST / "envelope_domain_pool.py").read_text(encoding="utf-8"))
    main = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "worker_main")
    calls = [node for node in ast.walk(main) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)]
    return [node.func.id for node in sorted(calls, key=lambda node: (node.lineno, node.col_offset))]


def test_the_worker_says_ready_after_its_modules_and_warms_before_its_first_task():
    calls = [name for name in _worker_main_calls() if name in {"load_worker_modules", "write_frame", "warm_worker_identities", "freeze_loaded_worker", "read_frame", "decode_task"}]
    calls = calls[calls.index("load_worker_modules"):]  # до модулей - только рукопожатие внешнего интерпретатора (`hello`)
    assert calls[:5] == ["load_worker_modules", "write_frame", "warm_worker_identities", "freeze_loaded_worker", "write_frame"], calls
    assert calls.index("decode_task") > 4  # прогрев и его кадр - до первой задачи


def _reader_of(frames):
    worker = object.__new__(pool_module._Worker)
    worker.prewarm, worker.received_bytes, worker.unpickle_cpu, worker.unpickle_wall = {}, 0, 0.0, 0.0
    worker._stdout_closed, worker._inbox, worker.warmed = False, queue.Queue(), threading.Event()
    worker._stdout = io.BytesIO(b"".join(encode_frame(item) for item in frames))
    return worker


def test_the_reader_takes_the_warm_up_frame_into_prewarm_and_never_into_the_replies():
    deferred = {"outcome": pool_module.WORKER_IDENTITY_PREWARM_DEFERRED}
    warmed = {"outcome": pool_module.WORKER_IDENTITY_PREWARMED, "seconds": 0.5}
    worker = _reader_of([("ready", 7, deferred), (pool_module.WORKER_WARMED_FRAME, warmed), "a reply"])

    worker._pump_frames()

    items = [worker._inbox.get_nowait() for _ in range(worker._inbox.qsize())]
    assert items[0] == ("ready", 7, deferred) and items[1:] == ["a reply", pool_module._GONE]
    assert worker.prewarm == warmed and worker.warmed.is_set()


def test_real_workers_name_the_deferred_warm_up_and_a_warm_pool_waits_for_its_outcome():
    pool = get_domain_pool(2)
    pool.ensure_started()  # прогон: «готов» достаточно, первые задачи ждут прогрева в трубе
    first = {item["outcome"] for item in pool.worker_prewarms}
    assert first <= {pool_module.WORKER_IDENTITY_PREWARM_DEFERRED, pool_module.WORKER_IDENTITY_PREWARMED}, first
    shutdown_domain_pool()

    warmed = get_domain_pool(2)
    warmed.warm()  # прогрев заранее: и «готов», и итог прогрева

    assert all(item["outcome"] == pool_module.WORKER_IDENTITY_PREWARMED and item["seconds"] >= 0.0 for item in warmed.worker_prewarms), warmed.worker_prewarms


# --------------------------------------------------------------------------
# POOL_SPAWNED_AT_PRESS_V1
# --------------------------------------------------------------------------


def test_workers_spawned_at_the_press_are_the_workers_the_run_takes():
    pool = get_domain_pool(2)

    assert pool.spawn() == pool_module.POOL_SPAWNED
    spawned = {item.process.pid for item in pool._spawned}
    assert pool.worker_count == 0 and len(spawned) == 2  # процессы идут, «готов» ещё не прочитан
    assert pool.spawn() == pool_module.POOL_SPAWN_NOT_NEEDED  # второй раз не стартует ничего

    pool.ensure_started()

    assert pool.worker_count == 2 and {item.process.pid for item in pool._workers} == spawned and not pool._spawned
    assert pool.spawn() == pool_module.POOL_SPAWN_NOT_NEEDED


def test_a_spawn_names_why_it_started_nothing():
    pool = DomainPool(2)
    with pool._run_lock:  # прогон или прогрев держат замок: они стартуют воркеров сами
        assert pool.spawn() == pool_module.POOL_SPAWN_BUSY
    assert not pool._spawned
    assert DomainPool(2, external_python=sys.executable).spawn() == pool_module.POOL_SPAWN_EXTERNAL

    from cftuv.envelope_production_export import spawn_production_pool

    assert spawn_production_pool(0) == pool_module.POOL_SPAWN_NOT_PARALLEL


def test_closing_a_pool_stops_the_workers_it_spawned_but_never_took():
    pool = DomainPool(2)
    assert pool.spawn() == pool_module.POOL_SPAWNED
    processes = [item.process for item in pool._spawned]

    pool.close()

    assert not pool._spawned and all(process.poll() is not None for process in processes)


def test_the_press_spawns_the_pool_before_its_analysis():
    tree = ast.parse((HOST / "envelope_production_operator.py").read_text(encoding="utf-8"))
    press = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == "_press_run")
    lines = {}
    for node in ast.walk(press):
        if isinstance(node, ast.Call):
            name = node.func.id if isinstance(node.func, ast.Name) else getattr(node.func, "attr", "")
            lines.setdefault(name, node.lineno)
    assert lines["spawn_production_pool"] < lines["get_analysis_bundle"] < lines["run_production"]
