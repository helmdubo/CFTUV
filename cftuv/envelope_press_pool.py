"""Пул кнопки вокруг одного нажатия: ранний старт процессов воркеров и судьба тех, кого прогон нажатия не взял.

POOL_SPAWNED_AT_PRESS_V1 / SPAWN_OUTCOME_NAMED_V1. Оператор зовёт `spawn_for_press` ОДИН раз, первым делом нажатия (до метки разметки, отпечатка меша, плана граней и анализа): процессы
недостающих воркеров импортируют ядро, пока главный поток делает своё. Исход один на нажатие - деление нажатия на куски (`_press_run` на каждый кусок) его не переписывает - и
называется строкой консоли с причиной; молчат только обычные «пул уже поднят» (`NOT_NEEDED`) и «пула нет» (`NOT_PARALLEL`). Сбой раннего старта кнопку не роняет: прогон стартует
недостающих воркеров сам и называет свой отказ.

SPAWNED_POOL_SETTLED_AT_PRESS_END_V1. Нажатие, которое кончилось, не дойдя до прогона пула (отказ метки, выделения, плана, анализа; домены из памяти), оставило бы невзятые процессы
жить до следующего прогона. `settle_press_spawn` в `finally` нажатия решает их судьбу по политике тёплого пула (`envelope_pool_prewarm.idle_pool_kept`): Blender с интерфейсом и
включённым прогревом и так держит пул воркеров между нажатиями - процессы остаются (`POOL_SPAWN_KEPT`, их возьмёт следующий прогон); фоновый Blender (`-b`) либо прогрев выключен
(`CFTUV_POOL_PREWARM=0`) - процессы закрываются (`POOL_SPAWN_RELEASED`). Оба исхода - строка консоли с числом процессов.
"""

from __future__ import annotations

from dataclasses import dataclass

POOL_SPAWN_KEPT = "ENVELOPE_DOMAIN_POOL_SPAWN_KEPT"
POOL_SPAWN_RELEASED = "ENVELOPE_DOMAIN_POOL_SPAWN_RELEASED"


@dataclass(frozen=True)
class PressSpawnV1:
    """Исход раннего старта одного нажатия: пул кнопки (`None` - параллельность выключена), исход `DomainPool.spawn` и его причина."""

    pool: object | None
    outcome: str
    reason: str = ""


def spawn_for_press(workers) -> PressSpawnV1:
    """Ранний старт процессов пула кнопки (тот же пул, что возьмёт `run_production`: `get_domain_pool` с числом воркеров сцены и «Worker Python»); исход назван строкой консоли."""

    from .envelope_domain_pool import POOL_SPAWN_NOT_NEEDED, POOL_SPAWN_NOT_PARALLEL, get_domain_pool
    from .envelope_worker_python import read_worker_python

    try:
        pool = get_domain_pool(workers, read_worker_python())
    except Exception as exc:  # noqa: BLE001 - SPAWN_OUTCOME_NAMED_V1: ускорение не роняет кнопку, прогон назовёт свой отказ сам
        from .envelope_domain_pool import POOL_SPAWN_FAILED

        spawn = PressSpawnV1(None, POOL_SPAWN_FAILED, f"{type(exc).__name__}: {exc}")
    else:
        spawn = PressSpawnV1(None, POOL_SPAWN_NOT_PARALLEL) if pool is None else PressSpawnV1(pool, pool.spawn(), pool.spawn_reason)
    if spawn.outcome not in (POOL_SPAWN_NOT_NEEDED, POOL_SPAWN_NOT_PARALLEL):
        processes = 0 if spawn.pool is None else spawn.pool.spawned_processes
        print(f"[CFTUV][EnvelopeDomainPool] {spawn.outcome}: {processes} worker processes starting" + (f"; {spawn.reason}" if spawn.reason else ""), flush=True)
    return spawn


def settle_press_spawn(spawn: PressSpawnV1, *, keep_idle: bool | None = None) -> str:
    """Невзятые процессы раннего старта после нажатия: оставлены (`POOL_SPAWN_KEPT`) либо закрыты (`POOL_SPAWN_RELEASED`); пусто - невзятых нет. `keep_idle` - политика тёплого пула
    (`None` - `idle_pool_kept()` этого Blender)."""

    pool = spawn.pool
    if pool is None or not pool.spawned_processes:
        return ""
    if keep_idle is None:
        from .envelope_pool_prewarm import idle_pool_kept

        keep_idle = idle_pool_kept()
    count = None if keep_idle else pool.release_spawned()
    outcome = POOL_SPAWN_KEPT if count is None else POOL_SPAWN_RELEASED
    detail = (
        f"{pool.spawned_processes} worker processes the press did not take stay for the next run"
        + (" (the pool is busy: its run takes them)" if not keep_idle else " (this Blender keeps a warm pool)")
        if count is None
        else f"{count} worker processes the press did not take are closed (no warm pool is kept: background Blender or CFTUV_POOL_PREWARM=0)"
    )
    print(f"[CFTUV][EnvelopeDomainPool] {outcome}: {detail}", flush=True)
    return outcome


__all__ = ("POOL_SPAWN_KEPT", "POOL_SPAWN_RELEASED", "PressSpawnV1", "settle_press_spawn", "spawn_for_press")
