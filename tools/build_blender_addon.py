"""Build the Blender 4.5 add-on from one CFTUV checkout using Blender Python and the installed native wheel."""
from __future__ import annotations

import argparse
import ast
import base64
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import sys
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo

HOST = Path(__file__).resolve().parents[1]
SCAFFOLD = HOST / "scaffold"
EXCLUDED = {"tests", "test", "__pycache__", "example", "examples", "test-examples", "benchmarks", "testing", "dev"}
PREFIX = "cftuv/"
RUNTIME = PREFIX + "_runtime/"
BOOT = '''
import os as _os
import sys as _sys

_runtime = _os.path.join(_os.path.dirname(__file__), "_runtime")
_register_addon = register
_unregister_addon = unregister
_runtime_added = False


def _verify_installation():
    import hashlib
    import json
    from pathlib import Path

    root = Path(__file__).parent
    name = "cftuv/_build.json"
    try:
        manifest = json.loads((root / "_build.json").read_bytes())
        files = manifest["files"]
        if not isinstance(files, dict):
            raise ValueError("invalid file list")
        # The bootstrap contains this fingerprint, so its own file hash is added last.
        bootstrap = files.pop("cftuv/__init__.py")
        fingerprint = hashlib.sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest()
        if fingerprint != "__CFTUV_MANIFEST_SHA256__":
            raise ValueError("wrong build manifest")
        files["cftuv/__init__.py"] = bootstrap
        for name, expected in files.items():
            if name.startswith("cftuv/_runtime/") and not name.startswith("cftuv/_runtime/cftuv_"):
                continue
            data = (root / name.removeprefix("cftuv/")).read_bytes()
            if hashlib.sha256(data).hexdigest() != expected:
                raise ValueError("SHA-256 mismatch")
    except (KeyError, TypeError, ValueError, OSError) as exc:
        raise RuntimeError(
            f"CFTUV_INSTALL_INCOMPLETE: {name} ({exc}). "
            "Close all Blender instances and reinstall the ZIP into a clean add-on folder."
        ) from exc


def _detach_runtime():
    global _runtime_added
    if _runtime_added and _runtime in _sys.path:
        _sys.path.remove(_runtime)
    _runtime_added = False


def register():
    global _runtime_added
    _verify_installation()
    if _runtime not in _sys.path:
        _sys.path.insert(0, _runtime)
        _runtime_added = True
    try:
        return _register_addon()
    except Exception:
        _detach_runtime()
        raise


def unregister():
    try:
        return _unregister_addon()
    finally:
        _detach_runtime()
'''


def sha(data):
    return hashlib.sha256(data).hexdigest()


def seal_addon(entries, manifest):
    """Bind the ZIP bootstrap to exactly this build, including the list of packaged files."""
    init = PREFIX + "__init__.py"
    manifest["files"] = {k: sha(v) for k, v in entries.items() if k != init}
    fingerprint = sha(json.dumps(manifest, sort_keys=True).encode())
    entries[init] += BOOT.replace("__CFTUV_MANIFEST_SHA256__", fingerprint).encode()
    compile(entries[init], init, "exec")
    manifest["files"][init] = sha(entries[init])
    entries[PREFIX + "_build.json"] = json.dumps(manifest, sort_keys=True, indent=2).encode()


def git(root, *args):
    return subprocess.check_output(["git", "-C", str(root), *args], text=True).strip()


def files(root):
    for folder, names, basenames in os.walk(root):
        names[:] = sorted(name for name in names if name not in EXCLUDED and not name.startswith("."))
        for name in sorted(basenames):
            if name.endswith(".py") and not name.startswith("test_") and name not in ("conftest.py","pytest.py","runtests.py","randtest.py","testutil.py"):
                path = Path(folder) / name
                if path.is_symlink() or not path.resolve().is_relative_to(root.resolve()):
                    raise ValueError(f"source link: {path}")
                yield path.relative_to(root).as_posix(), path.read_bytes()


def private_scaffold(data, path):
    changed = re.sub(rb"(?m)^([ \t]*from[ \t]+)scaffold_core(?=[. \t])", rb"\1cftuv.scaffold_core", data)
    if b"scaffold_core" in data:
        for node in ast.walk(ast.parse(changed, path)):
            if isinstance(node, ast.ImportFrom) and (node.module or "").split(".")[0] == "scaffold_core":
                raise RuntimeError(f"bare import: {path}")
            if isinstance(node, ast.Import) and any(item.name.split(".")[0] == "scaffold_core" for item in node.names):
                raise RuntimeError(f"bare import: {path}")
    return changed


def dependencies(entries, modules):
    for package,version in (("sympy", "1.14.0"), ("mpmath", "1.3.0")):
        dist = modules / f"{package}-{version}.dist-info"
        with (dist / "RECORD").open(encoding="utf-8",newline="") as fp:
            pinned = {name:digest for name,digest,_ in csv.reader(fp)}
        extra = [dist / ("licenses/LICENSE" if package == "sympy" else "LICENSE")]
        if package == "sympy":
            extra += [modules / "sympy/parsing/latex/LICENSE.txt"]
        source = [(package+"/"+name, data) for name,data in files(modules / package)]
        source += [(path.relative_to(modules).as_posix(),path.read_bytes()) for path in extra]
        for name,data in source:
            value = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).decode("ascii").rstrip("=")
            if pinned.get(name) != "sha256=" + value:
                raise RuntimeError(f"unrecognized dependency source: {name}")
            dest = RUNTIME + name
            if dest in entries:
                raise ValueError(dest)
            entries[dest] = data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--modules", type=Path, help="Directory with cftuv_native, sympy and mpmath")
    args = parser.parse_args()
    if sys.version_info[:2] != (3, 11) or sys.platform != "win32":
        parser.error("Use the Python interpreter bundled with Blender 4.5 on Windows")
    modules = args.modules or Path(os.environ["APPDATA"]) / "Blender Foundation/Blender/4.5/scripts/modules"
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    package = output / "CFTUV-Blender45-win64.zip"
    if not (SCAFFOLD / "scaffold_core/pipeline/quilt_plan.py").is_file():
        raise RuntimeError("Missing SCAFFOLD source in this checkout")
    sys.path.insert(0, str(modules))
    spec = importlib.util.spec_from_file_location("native_build_id", HOST / "tools/native_build_id.py")
    identity = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(identity)
    expected = identity.tree_parts()
    got, binary = identity.installed_parts()
    if not all(got.get(k) == v for k,v in expected.items()):
        raise RuntimeError(f"native module not built for this source: {expected} != {got}")
    if binary.parent != (modules / "cftuv_native").resolve() or binary.name != "_core.pyd":
        raise RuntimeError(f"unexpected binary: {binary}")

    entries, workspace, rewritten = {}, {}, []
    for src,prefix in ((HOST/"cftuv", PREFIX), (SCAFFOLD/"scaffold_core", PREFIX+"scaffold_core/"),
                       (HOST/"kernel/src/cftuv_envelope", RUNTIME+"cftuv_envelope/"),
                       (HOST/"native/cftuv-python/python/cftuv_native", RUNTIME+"cftuv_native/")):
        for name,data in files(src):
            dest = prefix + name
            if dest in entries:
                raise ValueError(dest)
            workspace[dest] = sha(data)
            if prefix in (PREFIX, PREFIX+"scaffold_core/"):
                data = private_scaffold(data, dest)
            if dest == "cftuv/__init__.py" or sha(data) != workspace[dest]:
                rewritten.append(dest)
            compile(data, dest, "exec")
            entries[dest] = data

    entries[RUNTIME + "cftuv_native/" + binary.name] = binary.read_bytes()
    for asset in ("layout.js", "viewer.js", "viewer.css"):
        name = "cftuv/uv_graph/" + asset
        data = (HOST / name).read_bytes()
        assert name not in entries and len(data)>0
        entries[name] = data
        workspace[name] = sha(data)
    dependencies(entries, modules)
    source_hash = sha(json.dumps(workspace,sort_keys=True).encode())
    base = git(HOST,"rev-parse","HEAD")
    sc_tree = git(HOST, "rev-parse", "HEAD:scaffold")
    stamp = f"commit {base} (source {source_hash[:10]}), scaffold tree {sc_tree}, native {expected['id']}\n"
    entries[PREFIX + "_install_stamp.txt"] = stamp.encode()
    if any(len(k)>149 for k in entries):
        raise RuntimeError("unexpected archive path lengths")
    manifest = dict(target="Blender 4.5 / CPython 3.11 / Windows x64", source_hash=source_hash,
                    commit=base, scaffold_tree=sc_tree, inputs="working tree, see source_map for packaged bytes",
                    native=expected, source_map=workspace, adapted=rewritten)
    seal_addon(entries, manifest)
    temporary = output / (package.stem + ".temp.zip")
    with ZipFile(temporary, "w") as out:
        for key in sorted(entries):
            out.writestr(ZipInfo(key),entries[key],compress_type=ZIP_DEFLATED,compresslevel=6)
    with ZipFile(temporary) as z:
        if z.namelist() != sorted(entries) or any(z.read(name) != entries[name] for name in entries):
            raise RuntimeError("archive verification failed")
    temporary.replace(package)
    data = dict(manifest,zip=package.name,zip_sha256=sha(package.read_bytes()),entry_count=len(entries))
    (output / "build.json").write_text(json.dumps(data,indent=2,sort_keys=True), encoding="utf-8")
    print("BUILD_OK", package.name, data["zip_sha256"], len(entries), package.stat().st_size)
    print("NATIVE", expected['id'],flush=True)


if __name__ == "__main__":
    main()
