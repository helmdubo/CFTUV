"""Тождество окружения процесса пула: что сверяют родитель и воркер на внешнем интерпретаторе (`envelope_domain_pool`, рукопожатие `hello`).

Версии `sympy` и `mpmath`, их числовой бэкенд и отпечаток исходников ядра. ПЕРЕНОС без изменения поведения из `envelope_domain_pool` (его потолок строк):
имена по-прежнему доступны оттуда (переэкспорт), сверка расхождения (`_identity_difference`) и план внешнего интерпретатора остались в пуле.
"""

from __future__ import annotations

import hashlib
import importlib
import importlib.util
import os
import sys


def kernel_fingerprint(directory: str) -> str:
    """SHA-256 исходников пакета ядра: относительные имена и байты файлов.

    `__pycache__` не входит: байт-код — следствие исходника и версии Python, а
    сверяется именно исходник. Читают оба конца по одному и тому же файлу на
    диске, поэтому окончания строк и права доступа от отпечатка не зависят.
    """

    digest = hashlib.sha256()
    for folder, subfolders, files in os.walk(directory):
        subfolders[:] = sorted(
            item for item in subfolders if item != "__pycache__"
        )
        for name in sorted(files):
            if name.endswith((".pyc", ".pyo")):
                continue
            path = os.path.join(folder, name)
            relative = os.path.relpath(path, directory).replace(os.sep, "/")
            digest.update(relative.encode("utf-8") + b"\0")
            with open(path, "rb") as handle:
                digest.update(handle.read())
            digest.update(b"\0")
    return digest.hexdigest()


def package_directory(name: str) -> str | None:
    """Каталог пакета на пути ЭТОГО процесса, не импортируя его; иначе `None`."""

    try:
        spec = importlib.util.find_spec(name)
    except (ImportError, ValueError):
        return None
    origin = None if spec is None else spec.origin
    if not origin or not os.path.isfile(origin):
        return None
    return os.path.dirname(os.path.abspath(origin))


def _module_version(name: str) -> str:
    try:
        return str(importlib.import_module(name).__version__)
    except Exception as exc:  # noqa: BLE001 - отсутствие пакета — тоже факт
        return f"missing: {type(exc).__name__}"


def _numeric_backend() -> str:
    """Бэкенд арифметики `sympy`/`mpmath` (`python` либо `gmpy`): ответ от него
    не зависит, а время зависит, и сверка не даёт одному концу быть быстрее
    другого по причине, о которой никто не знает."""

    names = []
    for module, attribute in (
        ("sympy.external.gmpy", "GROUND_TYPES"),
        ("mpmath.libmp", "BACKEND"),
    ):
        try:
            names.append(str(getattr(importlib.import_module(module), attribute)))
        except Exception:  # noqa: BLE001 - неизвестное совпадает с неизвестным
            names.append("unknown")
    return f"sympy:{names[0]}/mpmath:{names[1]}"


def describe_environment() -> dict:
    """Тождество окружения ЭТОГО процесса: версии, бэкенд, отпечаток ядра."""

    kernel = package_directory("cftuv_envelope")
    return {
        "python": tuple(sys.version_info[:3]),
        "executable": sys.executable,
        "sympy": _module_version("sympy"),
        "mpmath": _module_version("mpmath"),
        "numeric_backend": _numeric_backend(),
        "kernel_path": kernel or "",
        "kernel_fingerprint": "" if kernel is None else kernel_fingerprint(kernel),
        # Откуда загружены пакеты: диагностика, а не предмет сверки (версия не
        # отличает «те же файлы» от «такой же версии» из чужого каталога).
        "sympy_path": package_directory("sympy") or "",
        "mpmath_path": package_directory("mpmath") or "",
    }


__all__ = ("describe_environment", "kernel_fingerprint", "package_directory")
