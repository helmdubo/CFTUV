"""Аудит общих алгебраических зависимостей хоста, без требования хоста в extracted kernel."""
from __future__ import annotations

import ast
import os
import subprocess
import sys
from pathlib import Path

HOST = Path(__file__).resolve().parents[1] / "cftuv"

HOST_SYMPY_AUDIT = {
    "envelope_debug_renderer.py": (
        "A_LATER",
        "float(sympify(srepr)) при рисовании отладочных точек: холодный путь рендера, читается родным мостом",
    ),
    "envelope_pool_worker_start.py": (
        "WORKER_WARMUP",
        "прогрев SymPy воркера пула до «готов» (`warm_worker_sympy`, SYMPY_WORKER_WARM_V1): импорт ~0.6 с и ленивая подгрузка "
        "первого сложения (sympy.Symbol('warm') + 1) ~0.35 с; родитель пула SymPy не импортирует (SYMPY_LAZY_IMPORT_V1), "
        "пока в ядре остаётся класс (б)",
    ),
    "envelope_request_export.py": (
        "A_LATER",
        "Rational(str(float)) при выгрузке координат и factor в exact_rational: холодный экспорт хоста",
    ),
}


def _host_sympy_importers() -> set[str]:
    users = set()
    for path in sorted(HOST.rglob("*.py")):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8-sig"))):
            if isinstance(node, ast.Import) and any(
                item.name.split(".")[0] in {"sympy", "mpmath"} for item in node.names
            ):
                users.add(path.name)
            elif isinstance(node, ast.ImportFrom) and (node.module or "").split(".")[0] in {"sympy", "mpmath"}:
                users.add(path.name)
            elif (
                isinstance(node, ast.Call)
                and getattr(node.func, "attr", getattr(node.func, "id", "")) == "import_module"
                and node.args
                and isinstance(node.args[0], ast.Constant)
                and node.args[0].value in {"sympy", "mpmath"}
            ):
                users.add(path.name)
    return users


def test_host_sympy_users_are_the_audited_files():
    assert _host_sympy_importers() == set(HOST_SYMPY_AUDIT), sorted(
        _host_sympy_importers() ^ set(HOST_SYMPY_AUDIT)
    )

def _run_with_kernel(script: str) -> str:
    # SYMPY_LAZY_IMPORT_V1: the read of `sp` by a pinned function, through the host's `cftuv_native/pin.py` - a host test, the hermetic kernel has no pin.py
    environment = dict(os.environ)
    environment["PYTHONPATH"] = str(Path(__file__).resolve().parents[1] / "kernel" / "src")
    completed = subprocess.run([sys.executable, "-c", script], capture_output=True, env=environment, timeout=600, text=True)
    assert completed.returncode == 0, completed.stderr
    return completed.stdout.strip().splitlines()[-1]


def test_the_digest_of_a_read_of_sp_is_the_same_before_and_after_the_first_use():
    pin = Path(__file__).resolve().parents[1] / "native" / "cftuv-python" / "python" / "cftuv_native" / "pin.py"
    script = "\n".join(
        (
            "import importlib.util, sys",
            f"spec = importlib.util.spec_from_file_location('pin_probe', {str(pin)!r})",
            "pin = importlib.util.module_from_spec(spec)",
            "spec.loader.exec_module(pin)",
            "from cftuv_envelope.reference import angle_measure",
            "before = pin.definition_reads(angle_measure, 'angular_fraction_of_pi')",
            "loaded = 'sympy' in sys.modules",
            "angle_measure.sp.Integer(1)",
            "after = pin.definition_reads(angle_measure, 'angular_fraction_of_pi')",
            "read = '# reads sp\\nfrom .._lazy_sympy import sp\\n# = \"imported\"\\n' in before",
            "print('READS', loaded, read, before == after, 'sympy' in sys.modules)",
        )
    )
    assert _run_with_kernel(script) == "READS False True True True"
