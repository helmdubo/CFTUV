"""Сборка нативного ускорителя одной командой: колесо maturin -> установка в dev-venv.

    python tools/native_build.py            # release-колесо и `pip install --force-reinstall --no-deps`
    python tools/native_build.py --test     # плюс `cargo test` ядра (профиль test уже оптимизирован)

После установки сборка проверяет свои пины ТОЧНЫМ путём (PIN_BUILD_PROVES_EXACT_V1): дочерний процесс с `CFTUV_NATIVE_PINS=exact` и ядром этого
дерева снимает `native_status()`, и любой `stale(...)` либо дрейф эталона (`reference_drift`) - отказ сборки по имени. Иначе колесо грязного дерева с
ушедшими пинами функций прошло бы быстрым путём (`pin.certified`: отпечаток дерева совпал бы, а функции никто не сверил).

Запускается ЛЮБЫМ Python: собирает и ставит интерпретатором venv (`CFTUV_NATIVE_VENV`, по умолчанию
`~/.cftuv-native/venv`, вне репозитория и вне AppData: пути MSIX-Python туда не перенаправляются). `maturin develop`
не используется намеренно: он копирует `.pyd` в дерево исходников. Колёса лежат в `native/target/wheels`
(каталог в `.gitignore`).
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NATIVE = ROOT / "native"
WHEELS = NATIVE / "target" / "wheels"


def venv_python() -> Path:
    base = Path(os.environ.get("CFTUV_NATIVE_VENV", Path.home() / ".cftuv-native" / "venv"))
    candidate = base / ("Scripts/python.exe" if os.name == "nt" else "bin/python")
    if not candidate.exists():
        raise SystemExit(f"нет интерпретатора dev-venv: {candidate} (задайте CFTUV_NATIVE_VENV)")
    return candidate


def cargo_environment() -> dict:
    environment = dict(os.environ)
    cargo_bin = Path.home() / ".cargo" / "bin"
    environment["PATH"] = f"{cargo_bin}{os.pathsep}{environment.get('PATH', '')}"
    return environment


def run(command: list, *, cwd: Path, environment: dict) -> None:
    print("+", " ".join(str(part) for part in command), flush=True)
    subprocess.run([str(part) for part in command], cwd=cwd, env=environment, check=True)


def newest_wheel() -> Path:
    wheels = sorted(WHEELS.glob("cftuv_native-*.whl"), key=lambda path: path.stat().st_mtime)
    if not wheels:
        raise SystemExit(f"maturin не оставил колеса в {WHEELS}")
    return wheels[-1]


#: Что снимает дочерний процесс проверки пинов: `native_status()` точным путём, одной строкой JSON.
EXACT_STATUS_SCRIPT = "import json, cftuv_native; print('NATIVE_STATUS ' + json.dumps(cftuv_native.native_status(), sort_keys=True))"


def pin_problems(status: dict) -> list:
    """PIN_BUILD_PROVES_EXACT_V1: что в точном `native_status()` запрещает считать сборку годной: устаревшие операции и дрейф эталона."""

    problems = [f"{name}: {value}" for name, value in sorted(status.items()) if str(value).startswith("stale(")]
    if status.get("reference_drift"):
        problems.append(f"reference_drift: {status['reference_drift']}")
    return problems


def exact_pin_check(python: Path, environment: dict) -> None:
    """Точные вердикты пинов установленного колеса против ядра ЭТОГО дерева, в дочернем процессе; отказ сборки, если они не чисты."""

    child = dict(environment, CFTUV_NATIVE_PINS="exact", PYTHONPATH=os.pathsep.join([str(ROOT / "kernel" / "src"), str(ROOT)]))
    found = subprocess.run([str(python), "-c", EXACT_STATUS_SCRIPT], cwd=ROOT, env=child, check=True, capture_output=True, text=True)
    line = next((item for item in found.stdout.splitlines() if item.startswith("NATIVE_STATUS ")), None)
    if line is None:
        raise SystemExit(f"PIN_BUILD_PROVES_EXACT_V1: точный native_status() не снят: {found.stdout[-400:]} {found.stderr[-400:]}")
    problems = pin_problems(json.loads(line[len("NATIVE_STATUS "):]))
    if problems:
        raise SystemExit("PIN_BUILD_PROVES_EXACT_V1: пины сборки не сходятся с ядром этого дерева точным путём: " + "; ".join(problems))
    print("точные пины чисты (CFTUV_NATIVE_PINS=exact)")


def main(argv: list | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--test", action="store_true", help="сначала `cargo test --workspace` (ядро и канонизация)")
    arguments = parser.parse_args(argv)
    python = venv_python()
    environment = cargo_environment()
    if arguments.test:
        run(["cargo", "test", "--workspace"], cwd=NATIVE, environment=environment)
    started = {path: path.stat().st_mtime for path in WHEELS.glob("cftuv_native-*.whl")}
    run([python, "-m", "maturin", "build", "--release", "-o", WHEELS], cwd=NATIVE / "cftuv-python", environment=environment)
    wheel = newest_wheel()
    if started.get(wheel) == wheel.stat().st_mtime:
        raise SystemExit(f"колесо {wheel.name} не обновилось: сборка ничего не произвела")
    run([python, "-m", "pip", "install", "-q", "--force-reinstall", "--no-deps", wheel], cwd=ROOT, environment=environment)
    print(f"установлено: {wheel.name}")
    # личность сборки (содержимое исходников Rust и шима, не байты `.pyd`): по ней видно, из какого кода собрано то, что установлено
    run([python, "-c", "import cftuv_native; print('native_build_id', cftuv_native.native_build_id())"], cwd=ROOT, environment=environment)
    exact_pin_check(python, environment)
    return 0


if __name__ == "__main__":
    sys.exit(main())
