"""Старт пула и труба ответов воркера: REPLY_PIPE_WIDE_V1, WORKER_READY_BEFORE_WARM_V1, WORKER_WARM_UP_BOUNDED_V1, POOL_SPAWNED_AT_PRESS_V1,
SPAWN_OUTCOME_NAMED_V1, SPAWNED_WORKER_DEAD_NAMED_V1, SPAWNED_POOL_SETTLED_AT_PRESS_END_V1.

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
import time
from pathlib import Path

import pytest

KERNEL_SRC = Path(__file__).resolve().parents[1] / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

from cftuv import envelope_domain_pool as pool_module  # noqa: E402
from cftuv import envelope_pool_pipes as pipes  # noqa: E402
from cftuv import envelope_press_pool as press_pool  # noqa: E402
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
    assert press_pool.spawn_for_press(0) == press_pool.PressSpawnV1(None, pool_module.POOL_SPAWN_NOT_PARALLEL)


def test_a_spawn_never_raises_and_names_a_failed_or_partial_start(monkeypatch):
    """SPAWN_OUTCOME_NAMED_V1: ранний старт - ускорение; любое исключение - `FAILED` с причиной, часть процессов - `PARTIAL` с причиной и числом."""

    pool = DomainPool(3)
    monkeypatch.setattr(pool, "_commands", lambda *, external: (_ for _ in ()).throw(RuntimeError("can't start new thread")))
    assert pool.spawn() == pool_module.POOL_SPAWN_FAILED and pool.spawn_reason == "RuntimeError: can't start new thread"
    assert not pool._run_lock.locked()

    monkeypatch.undo()
    real = pool_module._Worker
    made = []

    def second_fails(index, command, environment):
        if made:
            raise RuntimeError("can't start new thread")
        made.append(real(index, command, environment))
        return made[-1]

    monkeypatch.setattr(pool_module, "_Worker", second_fails)
    try:
        assert pool.spawn() == pool_module.POOL_SPAWN_PARTIAL
        assert "can't start new thread" in pool.spawn_reason and "(1 of 3 processes started)" in pool.spawn_reason
        assert pool.spawned_processes == 1
    finally:
        pool.close()


def _stuck_pool(workers: int, monkeypatch):
    """Пул, чьи воркеры говорят «готов» и не кончают прогрев (завис импорт расширения): `ready` с исходом DEFERRED, потом сон."""

    fake = (
        "import os,sys,pickle,struct,time\n"
        f"p=pickle.dumps(('ready',os.getpid(),{{'outcome':{pool_module.WORKER_IDENTITY_PREWARM_DEFERRED!r}}}),5)\n"
        "sys.stdout.buffer.write(struct.pack('>Q',len(p))+p);sys.stdout.buffer.flush()\n"
        "time.sleep(600)\n"
    )
    pool = DomainPool(workers)
    monkeypatch.setattr(pool, "_commands", lambda *, external: ([sys.executable, "-u", "-c", fake], dict(os.environ), {}))
    return pool


def test_a_run_names_and_closes_a_worker_whose_warm_up_never_ends(monkeypatch):
    """WORKER_WARM_UP_BOUNDED_V1: «готов» пришёл, прогрев - нет; задача не уходит в трубу, которую никто не прочтёт, а получает названный ответ (её досчитает родитель)."""

    monkeypatch.setattr(pool_module, "READY_TIMEOUT_SECONDS", 1.0)
    pool = _stuck_pool(1, monkeypatch)
    task = pool_module.DomainTaskV1(0, 0, "d", None, None, "1", frozenset())
    out = []
    try:
        runner = threading.Thread(target=lambda: out.append(pool.run([task])), daemon=True)
        runner.start()
        runner.join(timeout=30.0)
        assert not runner.is_alive(), "the run waits for a warm-up that never ends"
        error = out[0].results[0].error
        assert error.startswith("worker died: " + pool_module.WORKER_WARM_UP_TIMEOUT) and "no warm-up in 1 s" in error, error
        assert pool.worker_count == 0
    finally:
        pool.close()


def test_a_warm_pool_waits_for_all_warm_ups_with_one_deadline_and_closes_the_stuck(monkeypatch, capsys):
    """WORKER_WARM_UP_BOUNDED_V1: прогрев заранее ждёт всех ОДНОЙ границей (не граница на каждого по очереди под замком прогона), не прогревшийся назван и закрыт."""

    monkeypatch.setattr(pool_module, "READY_TIMEOUT_SECONDS", 1.5)
    pool = _stuck_pool(3, monkeypatch)
    try:
        pool.ensure_started()
        processes = [item.process for item in pool._workers]
        started = time.perf_counter()
        pool.warm()
        waited = time.perf_counter() - started
    finally:
        pool.close()
    assert waited < 3.0, f"{waited:.2f} s: one deadline is 1.5 s, three in a row 4.5 s"
    assert pool.worker_count == 0 and all(process.poll() is not None for process in processes)
    assert capsys.readouterr().out.count(pool_module.WORKER_WARM_UP_TIMEOUT) == 3


def test_closing_a_pool_stops_the_workers_it_spawned_but_never_took():
    pool = DomainPool(2)
    assert pool.spawn() == pool_module.POOL_SPAWNED
    processes = [item.process for item in pool._spawned]

    pool.close()

    assert not pool._spawned and all(process.poll() is not None for process in processes)


def test_a_spawned_worker_that_died_before_the_run_took_it_is_replaced_and_named(capsys):
    """SPAWNED_WORKER_DEAD_NAMED_V1: умерший невзятый процесс не считается воркером - ни повторным ранним стартом, ни стартом прогона; пул доведён до заказанного, смерть названа."""

    pool = get_domain_pool(2)
    assert pool.spawn() == pool_module.POOL_SPAWNED
    victim = pool._spawned[0]
    victim.process.kill()  # свой дочерний процесс
    assert victim.warmed.wait(10.0) and victim.process.wait(10.0) is not None

    assert pool.spawn() == pool_module.POOL_SPAWNED and "spawned worker died before the run took it" in pool.spawn_reason
    assert pool.spawned_processes == 2 and victim not in pool._spawned

    pool._spawned[0].process.kill()
    pool._spawned[0].process.wait(10.0)
    pool.ensure_started()

    assert pool.worker_count == 2
    assert pool_module.POOL_WORKER_START_FAILED in capsys.readouterr().out


# --------------------------------------------------------------------------
# POOL_SPAWNED_AT_PRESS_V1 / SPAWNED_POOL_SETTLED_AT_PRESS_END_V1 - нажатие
# --------------------------------------------------------------------------


def test_the_press_spawns_once_before_everything_and_settles_in_its_finally():
    """Ранний старт - первым делом нажатия (до метки, плана граней, отпечатка меша и анализа), один раз на нажатие: куски нажатия (`_press_run`) его не повторяют и не переписывают;
    `finally` нажатия решает судьбу невзятых процессов."""

    tree = ast.parse((HOST / "envelope_production_operator.py").read_text(encoding="utf-8"))
    functions = {node.name: node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)}

    def calls(function):
        found = {}
        for node in ast.walk(function):
            if isinstance(node, ast.Call):
                found.setdefault(node.func.id if isinstance(node.func, ast.Name) else getattr(node.func, "attr", ""), []).append(node.lineno)
        return found

    execute = calls(functions["execute"])
    assert len(execute["spawn_for_press"]) == 1
    assert execute["spawn_for_press"][0] < min(execute["press_record"] + execute["_plan_faces"] + execute["_build_and_write"])
    assert "spawn_for_press" not in calls(functions["_press_run"])
    settled = [
        node
        for node in ast.walk(functions["execute"])
        if isinstance(node, ast.Try) and any(isinstance(call, ast.Call) and getattr(call.func, "id", "") == "settle_press_spawn" for item in node.finalbody for call in ast.walk(item))
    ]
    assert settled and "_build_and_write" in {getattr(call.func, "attr", "") for item in settled[0].body for call in ast.walk(item) if isinstance(call, ast.Call)}


def test_the_press_names_its_spawn_and_the_fate_of_the_processes_it_did_not_take(capsys):
    pool = get_domain_pool(2)
    spawn = press_pool.spawn_for_press(2)
    assert spawn == press_pool.PressSpawnV1(pool, pool_module.POOL_SPAWNED, "")
    assert f"{pool_module.POOL_SPAWNED}: 2 worker processes starting" in capsys.readouterr().out

    assert press_pool.settle_press_spawn(spawn, keep_idle=True) == press_pool.POOL_SPAWN_KEPT  # Blender с тёплым пулом: их возьмёт следующий прогон
    processes = [item.process for item in pool._spawned]
    assert len(processes) == 2 and all(process.poll() is None for process in processes)
    assert press_pool.POOL_SPAWN_KEPT in capsys.readouterr().out

    assert press_pool.settle_press_spawn(spawn, keep_idle=False) == press_pool.POOL_SPAWN_RELEASED  # фоновый Blender либо прогрев выключен: закрыты
    assert pool.spawned_processes == 0 and all(process.poll() is not None for process in processes)
    assert "2 worker processes the press did not take are closed" in capsys.readouterr().out

    pool.ensure_started()
    assert press_pool.spawn_for_press(2).outcome == pool_module.POOL_SPAWN_NOT_NEEDED
    assert press_pool.settle_press_spawn(press_pool.spawn_for_press(2), keep_idle=False) == ""  # прогон взял всех: решать нечего
    assert capsys.readouterr().out == ""
