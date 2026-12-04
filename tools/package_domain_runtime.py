"""Pack and exercise the standalone Windows domain slice, outside its source checkout."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile, ZipInfo


EXECUTABLE = "cftuv-domain-runtime.exe"


def build(archive: Path, target: Path) -> None:
    native = Path(__file__).resolve().parents[1] / "native"
    # The desktop wheel retains debug information for developers. Build this client artifact separately.
    env = dict(os.environ)
    registry = Path(env.get("CARGO_HOME", Path.home() / ".cargo")) / "registry"
    env.update(CARGO_TARGET_DIR=str(target.resolve()), CARGO_PROFILE_RELEASE_DEBUG="0",
               CARGO_PROFILE_RELEASE_STRIP="symbols", CARGO_INCREMENTAL="0")
    flags = env.get("CARGO_ENCODED_RUSTFLAGS", "").split("\x1f") if env.get("CARGO_ENCODED_RUSTFLAGS") else []
    flags.extend([f"--remap-path-prefix={native.parent}=cftuv", f"--remap-path-prefix={registry}=registry",
                  "-C", "link-arg=/DEBUG:NONE"])
    env["CARGO_ENCODED_RUSTFLAGS"] = "\x1f".join(flags)
    subprocess.run(["cargo", "build", "--locked", "--release", "-p", "cftuv-domain-runtime"],
                   cwd=native, env=env, check=True)
    pack(target / "release" / EXECUTABLE, archive)


def pack(binary: Path, archive: Path) -> None:
    data = binary.read_bytes()
    if binary.name != EXECUTABLE or not data.startswith(b"MZ"):
        raise ValueError(f"expected a Windows build of {EXECUTABLE}")
    # Build the package from a positive list. Cargo target dirs also contain PDBs and source metadata.
    archive.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=archive.parent) as work:
        temporary = Path(work) / "package.zip"
        with ZipFile(temporary, "w") as bundle:
            bundle.writestr(ZipInfo(EXECUTABLE), data, compress_type=ZIP_DEFLATED)
        os.replace(temporary, archive)


def run(archive: Path, payload: bytes, topology: str | None = None) -> tuple[bytes, str]:
    with ZipFile(archive) as bundle, tempfile.TemporaryDirectory() as work:
        if bundle.namelist() != [EXECUTABLE]:
            raise ValueError(f"unexpected runtime package contents: {bundle.namelist()}")
        stage = Path(work)
        exe = stage / EXECUTABLE
        with bundle.open(EXECUTABLE) as source, exe.open("xb") as output:
            shutil.copyfileobj(source, output)
        # Only Windows runtime DLL lookup and a scratch directory are inherited by the child.
        system = os.environ["SystemRoot"]
        env = {"SystemRoot": system, "PATH": str(Path(system) / "System32"),
               "TEMP": work, "TMP": work}
        command = [str(exe)] if topology is None else [str(exe), "--topology", topology]
        proc = subprocess.run(command, input=payload, capture_output=True,
                              cwd=stage, env=env, timeout=30)
        if proc.returncode:
            raise RuntimeError(f"domain runtime exited {proc.returncode}: {proc.stderr.decode(errors='replace')}")
        json.loads(proc.stdout)
        return proc.stdout, hashlib.sha256(exe.read_bytes()).hexdigest()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    compile_release = commands.add_parser("build")
    compile_release.add_argument("archive", type=Path)
    compile_release.add_argument("--target", type=Path, required=True)
    package = commands.add_parser("pack")
    package.add_argument("binary", type=Path)
    package.add_argument("archive", type=Path)
    exercise = commands.add_parser("run")
    exercise.add_argument("archive", type=Path)
    exercise.add_argument("fixture", type=Path)
    exercise.add_argument("output", type=Path)
    exercise.add_argument("--topology", choices=("TRIANGLES_V1", "SILHOUETTE_TOPOLOGY_V1"))
    args = parser.parse_args()
    if args.command == "build":
        build(args.archive, args.target)
    elif args.command == "pack":
        pack(args.binary, args.archive)
    else:
        result, digest = run(args.archive, args.fixture.read_bytes(), args.topology)
        args.output.write_bytes(result)
        print(json.dumps({"binary_sha256": digest, "input": args.fixture.name}))


if __name__ == "__main__":
    main()
