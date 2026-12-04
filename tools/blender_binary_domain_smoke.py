"""Background Blender readback of the extracted Rust slice. Uses only bpy and the standard library."""
import argparse
from array import array
import json
import os
from pathlib import Path
import subprocess
import sys

import bpy


DENIED = {"cftuv_envelope", "cftuv_native", "sympy", "mpmath"}


class BlockOracle:
    def find_spec(self, fullname, path=None, target=None):
        if fullname.partition(".")[0] in DENIED:
            raise RuntimeError(f"DEV module requested during binary smoke: {fullname}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("binary", type=Path)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--topology", choices=["SILHOUETTE_TOPOLOGY_V1", "TRIANGLES_V1"])
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    if DENIED & {m.partition(".")[0] for m in sys.modules}:
        raise RuntimeError("Start Blender with a clean profile")
    sys.meta_path.insert(0, BlockOracle())
    binary = args.binary.resolve()
    command = [str(binary)]
    if args.topology:
        command.extend(["--topology", args.topology])
    system = os.environ["SystemRoot"]
    child_env = {"SystemRoot": system, "PATH": str(Path(system) / "System32"),
                 "TEMP": os.environ["TEMP"], "TMP": os.environ["TEMP"]}
    data = args.input.read_bytes()
    result = json.loads(subprocess.run(command, input=data, stdout=subprocess.PIPE, cwd=binary.parent,
                                       env=child_env, check=True, timeout=30).stdout)
    if result["status"] != "EXACT":
        raise ValueError(result)
    wire = json.loads(data)
    if result["request_id"] != wire["request"]["decal_request_id"]["value"]:
        raise ValueError("request identity changed")
    if result["source_revision"] != wire["snapshot"]["source_revision"]["value"]:
        raise ValueError("source revision changed")
    view = result["mesh"]
    mesh = bpy.data.meshes.new("CFTUV binary domain")
    mesh.from_pydata(view["positions"], [], view["faces"])
    obj = bpy.data.objects.new(mesh.name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    layer = mesh.uv_layers.new(name="UVMap")
    uv_values = array("f", (value for face in view["uvs"] for point in face for value in point))
    layer.data.foreach_set("uv", uv_values)
    seams = {tuple(sorted(pair)) for pair in view["seam_edges"]}
    for edge in mesh.edges:
        edge.use_seam = tuple(sorted(edge.vertices)) in seams
    mesh.update()
    if mesh.validate():
        raise ValueError("Blender repaired the emitted geometry")
    if [list(p.vertices) for p in mesh.polygons] != view["faces"]:
        raise ValueError("face winding or vertex sharing changed")
    positions = array("f", [0]) * (len(mesh.vertices) * 3)
    mesh.vertices.foreach_get("co", positions)
    if positions != array("f", (v for point in view["positions"] for v in point)):
        raise ValueError("vertex coordinates changed")
    read_uv = array("f", [0]) * len(uv_values)
    layer.data.foreach_get("uv", read_uv)
    if read_uv != uv_values or {tuple(sorted(e.vertices)) for e in mesh.edges if e.use_seam} != seams:
        raise ValueError("UV loops or seam flags changed")
    args.output.write_text(json.dumps(result, allow_nan=False), encoding="utf-8")
    print("BINARY_BLENDER_READBACK", bpy.app.version_string, len(mesh.vertices), len(mesh.polygons), len(seams))


if __name__ == "__main__":
    main()
