"""Build and verify an unpacked interactive Blender scene and a portable ZIP from the release binary."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZIP_DEFLATED, ZipFile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from binary_kernel_oracle.oracle import DecalTopologyLawV1, run_reference
from package_domain_runtime import EXECUTABLE

FIXTURE = HERE.parents[1] / "kernel/fixtures/building_002_weighted_normals_v1"
SCENE = "building_002_weighted_normals.blend"
FILES = (EXECUTABLE, "controls.py", "Open in Blender.cmd", "domain.json", SCENE)


def blender(exe, blend, script, *args):
    command = [str(exe), "-b", "-t", "1", "--factory-startup"]
    if blend:
        command.append(str(blend))
    subprocess.run([*command, "--python-exit-code", "2", "--python", str(HERE / script),
                    "--", *map(str, args)], check=True)


def build_package(engine_zip, blender_exe, destination, receipt):
    archive = destination.with_name(destination.name + ".zip")
    if destination.exists() or archive.exists():
        raise FileExistsError("Choose a new destination so an existing Blender scene is preserved")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=destination.parent) as tmp:
        root = Path(tmp)
        bundle = root / "scene"
        bundle.mkdir()
        with ZipFile(engine_zip) as binary:
            if binary.namelist() != [EXECUTABLE]:
                raise ValueError("Unexpected binary release contents")
            (bundle / EXECUTABLE).write_bytes(binary.read(EXECUTABLE))
        for name in ("controls.py", "Open in Blender.cmd"):
            shutil.copyfile(HERE / name, bundle / name)
        wire = {"snapshot": json.loads((FIXTURE / "analysis_snapshot.json").read_bytes()),
                "request": json.loads((FIXTURE / "decal_request.json").read_bytes())}
        # The historical export has the debug UV policy. This is the Straight strips product selection.
        wire["request"]["uv_policy_id"]["value"] = "UV_DIRECT_STRIP_V1"
        (bundle / "domain.json").write_text(json.dumps(wire, separators=(",", ":")), encoding="utf-8")
        blender(blender_exe, None, "make_scene.py", bundle, FIXTURE / "host_mesh.json")
        expectations = {}
        for alpha in ("0.01", "0.125", "0.2", "0.25", "0.3137", "0.375", "0.49", "0.5", "0.51", "0.75", "1", "2", "5"):
            wire["request"]["requested_alpha"]["value"] = alpha
            expectations[alpha] = run_reference(wire, topology=DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1)
        reference = root / "oracle.json"
        reference.write_text(json.dumps(expectations), encoding="utf-8")
        blender(blender_exe, bundle / SCENE, "check_scene.py", bundle, reference, root / "readback.json")
        if {p.name for p in bundle.iterdir()} != set(FILES):
            raise ValueError(f"Unexpected files in scene package: {list(bundle.iterdir())}")
        packed = root / "field.zip"
        with ZipFile(packed, "w", ZIP_DEFLATED) as output:
            for name in FILES:
                output.write(bundle / name, destination.name + "/" + name)
        report = {"fixture": FIXTURE.name, "blender_readback": json.loads((root / "readback.json").read_bytes()),
                  "package_sha256": hashlib.sha256(packed.read_bytes()).hexdigest(),
                  "exe_sha256": hashlib.sha256((bundle / EXECUTABLE).read_bytes()).hexdigest()}
        bundle.rename(destination)
        packed.rename(archive)
        receipt.parent.mkdir(parents=True, exist_ok=True)
        receipt.write_text(json.dumps(report, indent=2), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for field in ("engine_zip", "blender_exe", "destination", "receipt"):
        parser.add_argument(field, type=Path)
    args = parser.parse_args()
    build_package(*(p.resolve() for p in (args.engine_zip, args.blender_exe, args.destination, args.receipt)))
