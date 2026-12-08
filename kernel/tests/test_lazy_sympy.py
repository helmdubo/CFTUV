"""SYMPY_LAZY_IMPORT_V1: ядро импортирует SymPy при первом обращении, а не загрузкой своих модулей.

Перепись 2026-12-08 (`building`, `cover008`): родитель Blender импортировал SymPy (~0.7 с, ~435 модулей, +36 МБ) только потому, что его
импортировали модули ядра при загрузке, и ни разу им не считал. Модули ядра берут `sp` из `cftuv_envelope._lazy_sympy`; две константы модуля,
которые строились через `sp.Integer` (`interactions/arrival.py`), записаны своей строкой.
"""

from __future__ import annotations

import os
import subprocess
import sys
from pathlib import Path

import pytest

KERNEL_SRC = Path(__file__).resolve().parents[1] / "src"


def _run(script: str) -> str:
    environment = dict(os.environ)
    environment["PYTHONPATH"] = str(KERNEL_SRC)
    completed = subprocess.run([sys.executable, "-c", script], capture_output=True, env=environment, timeout=600, text=True)
    assert completed.returncode == 0, completed.stderr
    return completed.stdout.strip().splitlines()[-1]


def test_loading_every_kernel_module_does_not_import_sympy():
    script = "\n".join(
        (
            "import importlib, pkgutil, sys",
            "import cftuv_envelope",
            "names = [info.name for info in pkgutil.walk_packages(cftuv_envelope.__path__, 'cftuv_envelope.')]",
            "for name in names:",
            "    importlib.import_module(name)",
            "print('LOADED', len(names), 'sympy' in sys.modules)",
        )
    )
    line = _run(script)
    assert line.startswith("LOADED ") and line.endswith(" False"), line
    assert int(line.split()[1]) > 100, line


def test_the_lazy_alias_is_sympy_on_first_use():
    later = "cftuv_envelope.reference.density_raw_v1"
    script = "\n".join(
        (
            "import importlib, sys",
            "from cftuv_envelope import _lazy_sympy",
            "from cftuv_envelope.reference import angle_measure",
            f"before = ('sympy' in sys.modules, {later!r} in sys.modules)",
            "stand_in = angle_measure.sp",
            "half = stand_in.Rational(1, 2)",
            "import sympy",
            f"loaded_later = importlib.import_module({later!r})",
            "rebound = (angle_measure.sp is sympy, _lazy_sympy.sp is sympy, loaded_later.sp is sympy)",
            "kept = (stand_in.Rational is sympy.Rational, half == sympy.Rational(1, 2), type(half) is type(sympy.Rational(1, 2)))",
            "print('SAME', before, rebound, kept)",
        )
    )
    assert _run(script) == "SAME (False, False) (True, True, True) (True, True, True)"


def test_the_digest_of_a_read_of_sp_is_the_same_before_and_after_the_first_use():
    pin = Path(__file__).resolve().parents[2] / "native" / "cftuv-python" / "python" / "cftuv_native" / "pin.py"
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
    assert _run(script) == "READS False True True True"


def test_the_installed_versions_are_read_without_importing_and_equal_the_imported_ones():
    script = "\n".join(
        (
            "import importlib, sys",
            "from cftuv_envelope._lazy_sympy import installed_version",
            "read = {name: installed_version(name) for name in ('sympy', 'mpmath')}",
            "loaded = [name for name in ('sympy', 'mpmath') if name in sys.modules]",
            "imported = {name: importlib.import_module(name).__version__ for name in ('sympy', 'mpmath')}",
            "print('VERSIONS', read == imported, loaded, installed_version('sympy') == imported['sympy'])",
        )
    )
    assert _run(script) == "VERSIONS True [] True"


@pytest.mark.parametrize(
    ("source", "found"),
    (
        ("__version__ = '1.0'\n", ("literal", "1.0")),
        ("import sys\nfrom .release import __version__\n", ("release", None)),
        ("from fakepkg.release import __version__\n", ("release", None)),
        ("from other.release import __version__\n", None),
        ("from .release import __version__ as version\n", None),
        ("__version__ = '1'\n__version__ = '2'\n", None),
        ("from .core import *\n__version__ = '1'\n", None),
        ("__version__ = make()\n", None),
        ("def f():\n    global __version__\n    __version__ = 'x'\n__version__ = '1'\n", None),
        ("if True:\n    __version__ = '1'\n", None),
        ("VERSION = '1'\n", None),
    ),
)
def test_a_version_the_source_does_not_say_plainly_is_not_read(tmp_path, source, found):
    from cftuv_envelope._lazy_sympy import _version_binding

    path = tmp_path / "__init__.py"
    path.write_text(source, encoding="utf-8")
    assert _version_binding(path, "fakepkg") == found


def test_a_declared_version_follows_the_release_module_and_an_unclear_one_is_imported(tmp_path, monkeypatch):
    from cftuv_envelope import _lazy_sympy
    from cftuv_envelope._lazy_sympy import installed_version

    monkeypatch.setattr(_lazy_sympy, "_DECLARED", {})
    plain, unclear = tmp_path / "fakeplain", tmp_path / "fakeunclear"
    plain.mkdir()
    unclear.mkdir()
    (plain / "__init__.py").write_text("from fakeplain.release import __version__\n", encoding="utf-8")
    (plain / "release.py").write_text("__version__ = '9.9'\n", encoding="utf-8")
    (unclear / "__init__.py").write_text("__version__ = '.'.join(('4', '2'))\n", encoding="utf-8")
    monkeypatch.syspath_prepend(str(tmp_path))
    for name in ("fakeplain", "fakeunclear", "fakeplain.release"):
        monkeypatch.delitem(sys.modules, name, raising=False)
    assert installed_version("fakeplain") == "9.9" and "fakeplain" not in sys.modules
    (plain / "release.py").write_text("__version__ = '9.8'\n", encoding="utf-8")
    assert installed_version("fakeplain") == "9.9"  # read once per process, as an imported module is
    assert installed_version("fakeunclear") == "4.2" and "fakeunclear" in sys.modules
    sys.modules.pop("fakeunclear", None)
    with pytest.raises(ModuleNotFoundError):
        installed_version("fakemissing_package_for_the_test")


def test_the_constants_written_as_text_are_their_from_value():
    from cftuv_envelope.interactions import arrival
    from cftuv_envelope.reference.planar_types import ExactScalar

    assert arrival.STRIP_FRONT_NORMAL_SPEED == ExactScalar.from_value(1)
    assert arrival.ANGULAR_PROFILE_NORMAL_SPEED == ExactScalar.from_value(1)
