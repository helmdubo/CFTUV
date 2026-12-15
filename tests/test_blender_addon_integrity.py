"""Exercise the generated ZIP bootstrap before Blender can import the product."""

import importlib.util
import json
from pathlib import Path
import sys

import pytest

from tools import build_blender_addon as builder


def _package(version):
    entries = {
        "cftuv/__init__.py": (builder.HOST / "cftuv/__init__.py").read_bytes(),
        "cftuv/operators.py": (b"from . import events\nevents.append('import')\n"
                               b"def register(): events.append('register')\n"
                               b"def unregister(): events.append('unregister')\n"),
        "cftuv/envelope_domain_pool.py": b"pool = True\n",
        "cftuv/scaffold_core/pipeline/passes.py": version,
        "cftuv/uv_graph/viewer.js": b"export {}",
        "cftuv/uv_graph/viewer.css": b"body {}",
        "cftuv/_install_stamp.txt": version,
        "cftuv/_runtime/cftuv_envelope/__init__.py": b"",
        "cftuv/_runtime/cftuv_native/_core.pyd": b"native",
        "cftuv/_runtime/sympy/__init__.py": b"external",
        "cftuv/_runtime/mpmath/__init__.py": b"external",
    }
    builder.seal_addon(entries, dict(commit=version.decode()))
    return entries


@pytest.fixture
def addon(tmp_path, monkeypatch):
    entries = _package(b"new")
    for name, data in entries.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(data)
    spec = importlib.util.spec_from_file_location("_cftuv_zip_test", tmp_path / "cftuv/__init__.py")
    package = importlib.util.module_from_spec(spec)
    package.events = []
    monkeypatch.setitem(sys.modules, spec.name, package)
    monkeypatch.setattr(sys, "path", sys.path.copy())
    spec.loader.exec_module(package)
    try:
        yield package
    finally:
        sys.modules.pop(spec.name + ".operators", None)


def test_clean_zip_checks_its_own_files_and_detaches_runtime(addon, tmp_path, monkeypatch):
    manifest = json.loads((tmp_path / "cftuv/_build.json").read_bytes())
    read = Path.read_bytes
    checked = set()

    def record(path):
        checked.add(path.relative_to(tmp_path).as_posix())
        return read(path)

    monkeypatch.setattr(Path, "read_bytes", record)
    before = sys.path.copy()
    addon.register()
    assert sys.path[0] == str(tmp_path / "cftuv/_runtime")
    assert addon.events == ["import", "register"]
    addon.unregister()
    assert addon.events[-1] == "unregister" and sys.path == before
    external = {"cftuv/_runtime/sympy/__init__.py", "cftuv/_runtime/mpmath/__init__.py"}
    assert checked == (set(manifest["files"]) - external) | {"cftuv/_build.json"}


def _refused(addon, name):
    before = sys.path.copy()
    with pytest.raises(RuntimeError, match="CFTUV_INSTALL_INCOMPLETE") as failure:
        addon.register()
    assert name in str(failure.value) and "Close all Blender" in str(failure.value)
    assert not addon.events and sys.path == before


@pytest.mark.parametrize("name, content", [
    ("cftuv/envelope_domain_pool.py", b"pool = "),
    ("cftuv/operators.py", b""),
    ("cftuv/scaffold_core/pipeline/passes.py", b"old"),
    ("cftuv/_install_stamp.txt", b"old"),
    ("cftuv/_runtime/cftuv_native/_core.pyd", b"locked previous build"),
    ("cftuv/_runtime/cftuv_envelope/__init__.py", None),
    ("cftuv/uv_graph/viewer.js", None),
    ("cftuv/uv_graph/viewer.css", b""),
    ("cftuv/_build.json", b'{"files":'),
    ("cftuv/_build.json", None),
    ("cftuv/__init__.py", b"replaced after import"),
])
def test_incomplete_install_refuses_before_product_import(addon, tmp_path, name, content):
    path = tmp_path / name
    if content is None:
        path.unlink()
    else:
        path.write_bytes(content)
    _refused(addon, name)


def test_old_manifest_cannot_vouch_for_an_old_install_under_the_new_bootstrap(addon, tmp_path):
    for name, data in _package(b"old").items():
        if name != "cftuv/__init__.py":
            (tmp_path / name).write_bytes(data)
    _refused(addon, "cftuv/_build.json")


def test_locked_native_extension_is_reported_without_attempting_repair(addon, monkeypatch):
    read = Path.read_bytes

    def locked(path):
        if path.name == "_core.pyd":
            raise PermissionError("sharing violation")
        return read(path)

    monkeypatch.setattr(Path, "read_bytes", locked)
    _refused(addon, "cftuv/_runtime/cftuv_native/_core.pyd")
