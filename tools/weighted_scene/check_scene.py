"""Read actual Blender data after reopening the bundle, using independent reference projections."""
import json
from pathlib import Path
import struct
import sys

import bpy


def f32(point):
    return tuple(struct.unpack("f", struct.pack("f", x))[0] for x in point)


def ring(items):
    data = tuple(items)
    return min(data[i:] + data[:i] for i in range(len(data)))


def check(mesh, expected):
    view = expected["mesh"]
    vertices = [tuple(v.co) for v in mesh.vertices]
    positions = [f32(p) for p in view["positions"]]
    assert sorted(vertices) == sorted(positions) and len(set(vertices)) == len(vertices)
    owner_ids = json.loads(mesh["cftuv_owner_ids"])
    regions = json.loads(mesh["cftuv_region_ids"])
    provenance = json.loads(mesh["cftuv_provenance"])
    chains = json.loads(mesh["cftuv_chain_use_ids"])
    faces = {}
    uv = mesh.uv_layers["UVMap"].data
    for face in mesh.polygons:
        points = [vertices[j] for j in face.vertices]
        uvs = [tuple(uv[j].uv) for j in face.loop_indices]
        owner = owner_ids[mesh.attributes["cftuv_owner"].data[face.index].value]
        region = regions[mesh.attributes["cftuv_region"].data[face.index].value]
        source = chains[mesh.attributes["cftuv_source"].data[face.index].value]
        faces[ring(zip(points, uvs))] = (owner, region, source)
    assert len(faces) == len(mesh.polygons) == len(expected["faces"])
    for face in expected["faces"]:
        assert provenance[face["region_id"]] == {
            k: face[k] for k in ("owner_id", "source_face_ids", "physical_edge_ids", "chain_use_ids", "lineage_ids")
        }
        key = ring((f32(c["position"]), f32(c["uv"])) for c in face["corners"])
        assert faces.pop(key) == (face["owner_id"], face["region_id"], face["chain_use_ids"][0])
    assert not faces
    actual_seams = {tuple(sorted(vertices[j] for j in e.vertices)) for e in mesh.edges if e.use_seam}
    reference_seams = {tuple(sorted(positions[j] for j in pair)) for pair in view["seam_edges"]}
    assert actual_seams == reference_seams
    return {"vertices": len(vertices), "faces": len(mesh.polygons), "seams": len(actual_seams), "owners": len(owner_ids)}


def main():
    bundle, reference, report = map(Path, sys.argv[sys.argv.index("--") + 1:])
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(bundle))
    import controls

    forbidden = {"cftuv_envelope", "cftuv_native", "sympy", "mpmath"}
    assert not forbidden.intersection(m.partition(".")[0] for m in sys.modules)

    class NoOracle:
        def find_spec(self, name, path=None, target=None):
            if name.partition(".")[0] in forbidden:
                raise AssertionError(f"DEV-only import: {name}")

    sys.meta_path.insert(0, NoOracle())
    controls.register()
    scene = bpy.context.scene
    decal = controls.part(scene, "decal")
    oracle = json.loads(reference.read_bytes())
    results = {"saved_mesh": check(decal.data, oracle["0.25"])}
    assert bpy.ops.cftuv_field.rebuild() == {"FINISHED"}
    results["button"] = check(decal.data, oracle["0.25"])
    for width, expected in oracle.items():
        scene.cftuv_field_width = float(width)
        assert decal["cftuv_applied_width"] == width, scene.get("cftuv_field_status")
        results[width] = check(decal.data, expected)
    scene.cftuv_field_width = .25
    results["restored"] = check(decal.data, oracle["0.25"])
    scene.cftuv_field_colors = False
    assert all(p.material_index == 0 for p in decal.data.polygons)
    scene.cftuv_field_colors = True
    assert len({p.material_index for p in decal.data.polygons}) == 4
    scene.cftuv_field_context = True
    assert not controls.part(scene, "context").hide_get()
    scene.cftuv_field_context = False
    assert controls.part(scene, "context").hide_get()
    report.write_text(json.dumps(results, indent=2), encoding="utf-8")
    controls.ENGINE.stop()


if __name__ == "__main__":
    main()
