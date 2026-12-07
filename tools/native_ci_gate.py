"""Вердикт `native-gate` — единственной проверки `native.yml`, которую можно сделать обязательной (задача `native-gate`).

Проходит ТОЛЬКО если `changes` отработала И её выходы `native` и `host_wheel` — `true`/`false` (при `native=true` и `host_wheel=true`) И каждая задача, которую коммит требует,
закончилась `success`: при `native=true` — все тяжёлые (`HEAVY_JOBS`: `rust`, `wheel`, `corpus-clip`, `corpus-skeleton`, `differential`, `host-with-wheel`); при `native=false`,
`host_wheel=true` (правка хоста, HOST_WITH_WHEEL_CI_V1) — `wheel` и `host-with-wheel` (`HOST_WHEEL_JOBS`); при обоих `false` — ни одна. Всё остальное — провал с названной причиной:
`changes` упала либо отменена, её выход неизвестен, нужная задача упала, отменена либо ПРОПУЩЕНА (пропущенная задача не доказывает ничего).

    python tools/native_ci_gate.py     # среда: CHANGES_RESULT, NATIVE, HOST_WHEEL, <ЗАДАЧА>_RESULT на каждую тяжёлую задачу (`needs.<задача>.result`; дефис имени — подчёркивание: `CORPUS_CLIP_RESULT`)

Тяжёлые задачи в вердикт входят по именам `HEAVY_JOBS`; совещательная `interpreters-advisory` не входит намеренно (красная ножка там — сведение, не блок).
Корпус разделён на две задачи (`corpus-clip` ждёт колесо, `corpus-skeleton` — нет), и обе в вердикте. Результат задачи с матрицей — `success` только если успешна каждая её ножка.
"""

from __future__ import annotations

import os
import sys

HEAVY_JOBS = ("rust", "wheel", "corpus-clip", "corpus-skeleton", "differential", "host-with-wheel")
#: HOST_WITH_WHEEL_CI_V1: что требует правка хоста без нативных путей — колесо и хост-набор с ним.
HOST_WHEEL_JOBS = ("wheel", "host-with-wheel")


def result_variable(job: str) -> str:
    """Имя переменной среды с результатом задачи: `corpus-clip` -> `CORPUS_CLIP_RESULT` (дефиса в имени переменной оболочки не бывает)."""

    return f"{job.upper().replace('-', '_')}_RESULT"


def required_jobs(native: str, host_wheel: str) -> tuple:
    """Задачи, которые обязаны быть `success` при этих (уже проверенных) выходах `changes`."""

    if native == "true":
        return HEAVY_JOBS
    return HOST_WHEEL_JOBS if host_wheel == "true" else ()


def decide(changes: str, native: str, results: dict, host_wheel: str = "") -> tuple:
    """`(прошло, причина)` по результату `changes`, её выходам `native` и `host_wheel` и результатам тяжёлых задач `{имя: результат}`."""

    if changes != "success":
        return False, f"the `changes` job did not succeed (result {changes!r}): it is not known whether the native acceptance is required"
    if native not in ("true", "false"):
        return False, f"the `changes` job gave an unknown output native={native!r} (expected `true` or `false`)"
    if host_wheel not in ("true", "false"):
        return False, f"the `changes` job gave an unknown output host_wheel={host_wheel!r} (expected `true` or `false`)"
    if native == "true" and host_wheel != "true":
        return False, "the `changes` job said native=true but host_wheel=false: a native change always takes the host suite with the wheel (a broken wiring)"
    required = required_jobs(native, host_wheel)
    if not required:
        return True, "no native-relevant and no host path changed: the heavy jobs were not required (and were skipped)"
    what = "a native-relevant change" if native == "true" else "a host change (the host suite with the wheel)"
    bad = {name: results.get(name, "") for name in required if results.get(name, "") != "success"}
    if bad:
        return False, f"{what}, and the required jobs that are not `success`: " + ", ".join(f"{name}={result or 'missing'}" for name, result in bad.items())
    return True, f"{what}, and every required job succeeded: " + ", ".join(f"{name}={results[name]}" for name in required)


def main(environment: dict | None = None) -> int:
    environment = dict(os.environ if environment is None else environment)
    results = {name: environment.get(result_variable(name), "") for name in HEAVY_JOBS}
    changes, native, host_wheel = environment.get("CHANGES_RESULT", ""), environment.get("NATIVE", ""), environment.get("HOST_WHEEL", "")
    passed, why = decide(changes, native, results, host_wheel)
    print(f"changes={changes or 'missing'} native={native or 'missing'} host_wheel={host_wheel or 'missing'} " + " ".join(f"{name}={result or 'missing'}" for name, result in results.items()))
    print(("NATIVE_GATE_PASSED " if passed else "NATIVE_GATE_FAILED ") + why)
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
