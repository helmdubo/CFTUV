"""DEV release gate: replay frozen domain inputs against an extracted executable and Blender."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
from zipfile import ZipFile

from binary_kernel_oracle.oracle import compare, run_reference, DecalTopologyLawV1
from package_domain_runtime import EXECUTABLE, run


TOOLS = Path(__file__).resolve().parent
FIXTURES = TOOLS / "binary_kernel_oracle" / "fixtures"


def check_modified_inputs(archive):
    checks = []
    for fixture in ("host_straight", "host_opposed_before"):
        for width in ("0.058868885040283203125", "1.9999847412109375", "2.0000152587890625"):
            wire = json.loads((FIXTURES / (fixture + ".json")).read_bytes())
            wire["request"]["requested_alpha"]["value"] = width
            output, _ = run(archive, json.dumps(wire).encode())
            expected = run_reference(wire, topology=DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1)
            compare(expected, json.loads(output))
            checks.append({"input": fixture, "width": width, "result": expected["status"]})
    for path, replacement in [
        (("schema_version",), "invalid"),
        (("surface_ir", "source_revision", "value"), "unrelated"),
        (("surface_metric_descriptors", 0, "exact_gram_matrix", "m00", "numerator"), 63),
        (("surface_metric_descriptors", 0, "exact_inverse_gram_matrix", "m00", "numerator"), 7),
        (("surface_metric_descriptors", 0, "planarity_certificate", "patch_domain_id", "value"), "wrong"),
    ]:
        wire = json.loads((FIXTURES / "host_straight.json").read_bytes())
        field = wire["snapshot"]
        for key in path[:-1]:
            field = field[key]
        field[path[-1]] = replacement
        expected = run_reference(wire)
        if expected["status"] != "REFUSED":
            raise AssertionError(expected)
        output, _ = run(archive, json.dumps(wire).encode())
        compare(expected, json.loads(output))
        checks.append({"mutated": list(path), "result": expected})
    return checks


def verify(archive, blender, opposed):
    cases = ["straight_cap", "straight_narrow", "straight_moved", "straight_permuted",
             "host_straight", "host_length", "host_width", "refused_uv"]
    if opposed:
        cases.extend(["host_opposed_before", "host_opposed_at", "host_opposed_after"])
    checks = []
    with tempfile.TemporaryDirectory() as temporary:
        stage = Path(temporary)
        with ZipFile(archive) as package:
            if package.namelist() != [EXECUTABLE]:
                raise ValueError(f"unexpected entries {package.namelist()}")
            binary = stage / EXECUTABLE
            binary.write_bytes(package.read(EXECUTABLE))
        probe = stage / "blender_binary_domain_smoke.py"
        shutil.copyfile(TOOLS / probe.name, probe)
        for case in cases:
            fixture = FIXTURES / (case + ".json")
            for topology in ("SILHOUETTE_TOPOLOGY_V1", "TRIANGLES_V1"):
                suffix = ".silhouette.expected.json" if topology.startswith("SILHOUETTE") else ".expected.json"
                expected_path = FIXTURES / (case + suffix)
                expected = json.loads(expected_path.read_bytes())
                # Exercise the default when testing the product's default topology.
                option = None if topology.startswith("SILHOUETTE") else topology
                output, digest = run(archive, fixture.read_bytes(), option)
                compare(expected, json.loads(output))
                checked = {"fixture": case, "topology": topology, "status": expected["status"]}
                if case.startswith("host_") and expected["status"] == "EXACT":
                    readback = stage / "readback.json"
                    command = [str(blender), "-b", "-t", "1", "--factory-startup", "--python-exit-code", "2",
                               "--python", str(probe), "--", str(binary), str(fixture), str(readback)]
                    if option:
                        command.extend(["--topology", option])
                    result = subprocess.run(command, cwd=stage, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                            text=True, errors="replace", timeout=120)
                    if result.returncode:
                        raise RuntimeError(result.stdout)
                    compare(expected, json.loads(readback.read_bytes()))
                    checked["blender"] = next(line for line in result.stdout.splitlines() if line.startswith("BINARY_BLENDER_READBACK"))
                checks.append(checked)
    return {"archive_sha256": hashlib.sha256(archive.read_bytes()).hexdigest(),
            "binary_sha256": digest, "checks": checks,
            "mutations": check_modified_inputs(archive) if opposed else []}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("archive", type=Path)
    parser.add_argument("blender", type=Path)
    parser.add_argument("report", type=Path)
    parser.add_argument("--single-source-only", action="store_true",
                        help="Replay the historical first slice without the opposed-source gate")
    args = parser.parse_args()
    report = verify(args.archive.resolve(), args.blender.resolve(), not args.single_source_only)
    args.report.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"Verified {len(report['checks'])} cases against {report['binary_sha256']}")
