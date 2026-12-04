"""Exercise frozen host exports against the production mesh writer in background Blender."""

import argparse
import json
import os
from pathlib import Path
import struct
import sys

import bpy

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))


def f32(value):
    return struct.unpack("f", struct.pack("f", value))[0]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--dev-modules", type=Path)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1 :] if "--" in sys.argv else [])
    if args.dev_modules:
        sys.path.append(str(args.dev_modules.resolve()))
    os.environ["CFTUV_MESH_ASSEMBLY_BACKEND"] = "PYTHON"
    import oracle
    from cftuv.envelope_production_mesh import DECAL_UV_LAYER, _fill_mesh, build_mesh_arrays
    from cftuv.envelope_production_task import produce_domain
    from cftuv_envelope.wavefront import prepare_conveyor

    files = sorted((HERE / "fixtures").glob("host_*.json"))
    files = [p for p in files if ".expected." not in p.name]
    if not files:
        raise RuntimeError("Missing host corpus")
    for p in files:
        payload = json.loads(p.read_bytes())
        snapshot, req = oracle.decode_input(payload)
        prep = prepare_conveyor(snapshot, req)
        for suffix, topology in [("", "TRIANGLES_V1"), (".silhouette", "SILHOUETTE_TOPOLOGY_V1")]:
            domain_id = next(iter(snapshot.patch_domains)).patch_domain_id.value
            produced = produce_domain(
                0,
                domain_id,
                prep,
                str(req.requested_alpha.value),
                topology_law=topology,
                uv_policy_id=req.uv_policy_id.value,
            )
            if not produced.is_materialized:
                raise ValueError((p.name, produced.outcome, produced.detail))
            arrays = build_mesh_arrays((produced,), offset=0)
            expected = json.loads(p.with_name(p.stem + suffix + ".expected.json").read_bytes())["mesh"]
            actual = oracle.indexed_mesh(arrays.positions, arrays.faces, arrays.uvs, arrays.seam_edges)
            if oracle.canonical_mesh(actual) != oracle.canonical_mesh(expected):
                raise ValueError((p.name, topology, "mesh arrays differ", actual, expected))
            mesh = bpy.data.meshes.new("oracle-readback")
            try:
                marked = _fill_mesh(mesh, arrays)
                if marked != len(expected["seam_edges"]) or mesh.validate(
                    verbose=False, clean_customdata=False
                ):
                    raise ValueError(
                        (p.name, topology, "mesh required repairs or failed marking a seam")
                    )
                uvs = mesh.uv_layers[DECAL_UV_LAYER].data
                readback = oracle.indexed_mesh(
                    [tuple(v.co) for v in mesh.vertices],
                    [tuple(f.vertices) for f in mesh.polygons],
                    [tuple(uv.uv) for uv in uvs],
                    [tuple(e.vertices) for e in mesh.edges if e.use_seam],
                )
                expected["positions"] = [list(map(f32, p)) for p in expected["positions"]]
                expected["uvs"] = [[list(map(f32, p)) for p in ring] for ring in expected["uvs"]]
                if oracle.canonical_mesh(readback) != oracle.canonical_mesh(expected):
                    raise ValueError((p.name, topology, "Blender Mesh readback mismatch"))
                print("VERIFIED", p.name, topology, len(mesh.vertices), len(mesh.polygons), marked)
            finally:
                bpy.data.meshes.remove(mesh)


if __name__ == "__main__":
    main()
