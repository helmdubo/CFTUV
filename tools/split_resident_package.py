"""Split a verified Blender field build into the resident add-on and its optional diagnostics."""

from __future__ import annotations

import argparse
import ast
import hashlib
import json
import re
from pathlib import Path, PurePosixPath
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

HOST = "scripts/addons/cftuv/"
MANIFEST = "gpack_manifest.json"


def _sha(data):
    return hashlib.sha256(data).hexdigest()


def _constant(data, name):
    for node in ast.parse(data).body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
            return ast.literal_eval(node.value)
        if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id == name:
            return ast.literal_eval(node.value)
    raise ValueError(f"missing {name}")


def _write(target, entries, manifest, meta):
    body = dict(meta, files={name: _sha(data) for name, data in entries.items()})
    files = {**entries, manifest: (json.dumps(body, sort_keys=True, indent=2) + "\n").encode()}
    with ZipFile(target, "x") as archive:
        for name, data in sorted(files.items()):
            archive.writestr(ZipInfo(name), data, compress_type=ZIP_DEFLATED, compresslevel=6)
    with ZipFile(target) as check:
        if check.namelist() != sorted(files) or any(check.read(k) != data for k, data in files.items()):
            raise ValueError(f"archive did not verify: {target}")


def split(full: Path, product: Path, diagnostics: Path) -> None:
    if product.exists() or diagnostics.exists() or product.resolve() == diagnostics.resolve():
        raise FileExistsError("choose two new archives")
    with ZipFile(full) as bundle:
        meta = json.loads(bundle.read(MANIFEST))
        hashes = meta.pop("files")
        if sorted(bundle.namelist()) != sorted([*hashes, MANIFEST]):
            raise ValueError("files differ from release manifest")
        files = {}
        for name, digest in hashes.items():
            path = PurePosixPath(name)
            if path.is_absolute() or ".." in path.parts or "\\" in name or ":" in name or str(path) != name:
                raise ValueError(f"unsafe entry {name}")
            data = bundle.read(name)
            if _sha(data) != digest:
                raise ValueError(f"changed release file {name}")
            files[name] = data

    modules = _constant(files[HOST + "envelope_worker_python.py"], "TRANSPORT_MODULES")
    pinned = _constant(files["scripts/modules/cftuv_native/tick_pin.py"], "HOST_CLOSURE")
    if not modules or len(set(modules)) != len(modules) or not all(re.fullmatch(r"envelope_\w+\.py", m) for m in modules):
        raise ValueError("invalid transport module list")
    if set(modules).intersection(pinned) or any(HOST + m not in files for m in (*modules, *pinned)):
        raise ValueError("missing or pinned transport dependency")
    optional = {HOST + name: files.pop(HOST + name) for name in modules}
    stamp = HOST + "_transport_sha256.txt"
    if stamp in files:
        raise ValueError("already split")
    digest = hashlib.sha256(b"".join(hashlib.sha256(optional[key]).digest() for key in sorted(optional)))
    files[stamp] = (digest.hexdigest() + "\n").encode("ascii")
    _write(diagnostics, optional, "transport_manifest.json", {
        "commit": meta["commit"], "native_id": meta["native_build_parts"]["id"],
    })
    _write(product, files, MANIFEST, dict(meta, optional_transport_sha256=_sha(diagnostics.read_bytes())))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ("full", "product", "diagnostics"):
        parser.add_argument(arg, type=Path)
    args = parser.parse_args()
    split(args.full, args.product, args.diagnostics)
