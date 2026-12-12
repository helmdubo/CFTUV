"""The field package keeps the complete native reference and moves only the diagnostic transport."""

import hashlib
import json
from pathlib import Path
from zipfile import ZipFile

import pytest

from cftuv.envelope_worker_python import TRANSPORT_MODULES
from tools.split_resident_package import HOST, MANIFEST, split


ROOT = Path(__file__).resolve().parents[1]


def _full(tmp_path, problem=None):
    tick = "scripts/modules/cftuv_native/tick_pin.py"
    files = {HOST + p.name: p.read_bytes() for p in (ROOT / "cftuv").glob("*.py")}
    files[tick] = (ROOT / "native/cftuv-python/python/cftuv_native/tick_pin.py").read_bytes()
    files["scripts/modules/cftuv_envelope/reference.py"] = b"oracle"
    if problem == "missing":
        del files[HOST + TRANSPORT_MODULES[0]]
    if problem == "pinned":
        files[tick] = f"HOST_CLOSURE = {{'{TRANSPORT_MODULES[0]}': 'sha'}}".encode()
    meta = dict(commit="release", native_build_parts={"id": "native"},
                files={name: hashlib.sha256(data).hexdigest() for name, data in files.items()})
    if problem == "changed":
        files[HOST + TRANSPORT_MODULES[0]] += b"# changed"
    with ZipFile(tmp_path / "full.zip", "x") as full:
        full.writestr(MANIFEST, json.dumps(meta))
        for name, data in files.items():
            full.writestr(name, data)
    return files


def test_installable_and_diagnostic_modules_round_trip(tmp_path):
    files = _full(tmp_path)
    product, extra = tmp_path / "resident.zip", tmp_path / "transport.zip"
    split(tmp_path / "full.zip", product, extra)
    with ZipFile(product) as app, ZipFile(extra) as overlay:
        manifest = json.loads(app.read(MANIFEST))
        diagnostics = json.loads(overlay.read("transport_manifest.json"))
        assert diagnostics["commit"] == manifest["commit"] and diagnostics["native_id"] == "native"
        assert manifest["optional_transport_sha256"] == hashlib.sha256(extra.read_bytes()).hexdigest()
        assert set(diagnostics["files"]) == {HOST + m for m in TRANSPORT_MODULES}
        assert not set(app.namelist()).intersection(overlay.namelist())
        stamp = HOST + "_transport_sha256.txt"
        assert set(files) | {stamp} == set(manifest["files"]) | set(diagnostics["files"])
        hashes = b"".join(hashlib.sha256(files[HOST + name]).digest() for name in sorted(TRANSPORT_MODULES))
        assert app.read(stamp).decode().strip() == hashlib.sha256(hashes).hexdigest()
        for name, data in files.items():
            archive = overlay if name in diagnostics["files"] else app
            assert archive.read(name) == data


@pytest.mark.parametrize("problem", ["changed", "missing", "pinned"])
def test_unverified_split_is_refused_before_writing(tmp_path, problem):
    _full(tmp_path, problem)
    with pytest.raises(ValueError):
        split(tmp_path / "full.zip", tmp_path / "resident.zip", tmp_path / "transport.zip")
    assert sorted(p.name for p in tmp_path.iterdir()) == ["full.zip"]
