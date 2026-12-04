"""DEV-only differential oracle. Run from any directory with system Python."""

from __future__ import annotations

import argparse
import dataclasses
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel/src")]

import cftuv_envelope as kernel
from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
from cftuv_envelope.ids import PolicyId
from cftuv_envelope.materialize.domain import materialize_domain
from cftuv_envelope.wavefront import conveyor_coverage, prepare_conveyor


def encode(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False, sort_keys=True, separators=(",", ":"))


def save(path, data):
    path.write_text(
        json.dumps(data, ensure_ascii=False, allow_nan=False, sort_keys=True, indent=2) + "\n",
        encoding="utf-8",
    )


def decode_input(payload):
    return (
        kernel.AnalysisSnapshotCodecV1.loads(encode(payload["snapshot"])),
        kernel.DecalRequestCodecV1.loads(encode(payload["request"])),
    )


def ids(items):
    return sorted(item.value for item in items)


def decimal_text(value):
    result = format(value, "f")
    return result.rstrip("0").rstrip(".") if "." in result else result


def view_mesh(batch, prepared):
    from cftuv.envelope_production_result import ProductionDomainResultV1
    from cftuv.envelope_production_view import build_domain_view
    from cftuv_envelope.materialize.lift import plane_normal_binary64

    normal = plane_normal_binary64(prepared.context.frame)
    result = ProductionDomainResultV1(
        0, batch.patch_domain_id.value, "MATERIALIZED", batch, normal=(normal.x, normal.y, normal.z)
    )
    view = build_domain_view(result)
    if view.failure:
        raise ValueError(view.failure)
    return indexed_mesh(view.vertices.positions, view.faces, view.uvs, view.seams)


def indexed_mesh(positions, faces, uvs, seams):
    it = iter(uvs)
    result = {
        "positions": [list(p) for p in positions],
        "faces": [list(f) for f in faces],
        "uvs": [[list(next(it)) for _ in f] for f in faces],
        "seam_edges": [list(e) for e in seams],
    }
    if next(it, None) is not None:
        raise ValueError("Extra UV loop")
    return result


def project(batch, topology, prepared):
    positions = {
        vertex.vert_key: [vertex.position.x, vertex.position.y, vertex.position.z]
        for vertex in batch.vertices
    }
    stations = {(fact.semantic_region_id, fact.vert_key): fact for fact in batch.station_facts}
    faces = []
    for face in batch.faces:
        corners = []
        for uv in face.uv_facts:
            station = stations[face.semantic_region_id, uv.vert_key]
            corners.append(
                {
                    "position": positions[uv.vert_key],
                    "uv": [uv.uv.u, uv.uv.v],
                    "s": decimal_text(station.source_s.value),
                    "r": decimal_text(station.source_r.value),
                }
            )
        faces.append(
            {
                "corners": corners,
                "region_id": face.semantic_region_id.value,
                "owner_id": face.ownership_claim_id.value,
                "material_id": face.material_id.value,
                "source_face_ids": ids(face.provenance.source_face_ids),
                "physical_edge_ids": ids(face.provenance.physical_edge_ids),
                "chain_use_ids": ids(face.provenance.chain_use_ids),
                "lineage_ids": ids(face.provenance.lineage_ids),
            }
        )
    return {
        "status": "EXACT",
        "mesh": view_mesh(batch, prepared),
        "source_revision": batch.source_revision.value,
        "domain_id": batch.patch_domain_id.value,
        "request_id": batch.decal_request_id.value,
        "topology_law": topology.value,
        "faces": faces,
        "boundaries": [
            {
                "kind": chain.semantic_boundary_id.value.split(":")[1],
                "points": [positions[v] for v in chain.ordered_vert_keys],
            }
            for chain in sorted(batch.boundary_chains, key=lambda x: x.semantic_boundary_id.value)
        ],
    }


def run_reference(payload, batch_path=None, *, topology=DecalTopologyLawV1.TRIANGLES_V1):
    snapshot, request = decode_input(payload)
    issues = (
        *kernel.validate_analysis_snapshot(snapshot),
        *kernel.validate_decal_request(request),
        *kernel.validate_snapshot_request_references(snapshot, request),
    )
    if issues:
        compiled = kernel.compile_reference_envelopes(snapshot, request)
        if compiled.compilation is not None or not compiled.diagnostics:
            raise ValueError(f"Invalid input without a named compilation refusal: {issues}")
        return {
            "status": "REFUSED",
            "stage": "compile",
            "outcome": compiled.diagnostics[0].outcome.value,
        }
    prepared = prepare_conveyor(snapshot, request)
    if prepared.outcome.value != "EXACT":
        return {"status": "REFUSED", "stage": "prepare", "outcome": prepared.outcome.value}
    coverage = conveyor_coverage(prepared)
    if coverage.outcome.value != "EXACT":
        return {"status": "REFUSED", "stage": "coverage", "outcome": coverage.outcome.value}
    result = materialize_domain(prepared, coverage, request=request, decal_topology_law=topology)
    if result.outcome.value != "MATERIALIZED":
        return {"status": "REFUSED", "stage": "materialize", "outcome": result.outcome.value}
    issues = kernel.validate_geometry_batch(result.batch)
    if issues:
        raise ValueError(issues)
    if batch_path:
        batch_path.write_bytes(kernel.GeometryBatchCodecV1.dumps(result.batch))
    return project(result.batch, topology, prepared)


def canonical_mesh(mesh):
    # Co-located vertices are distinct. Preserve their original IDs if position cannot identify them.
    points = [tuple(p) for p in mesh["positions"]]
    order = (
        sorted(range(len(points)), key=points.__getitem__)
        if len(set(points)) == len(points)
        else list(range(len(points)))
    )
    new = {old: idx for idx, old in enumerate(order)}
    rings = []
    for face, uv in zip(mesh["faces"], mesh["uvs"], strict=True):
        if (
            any(type(i) is not int or i not in new for i in face)
            or len(face) != len(set(face))
            or len(face) < 3
        ):
            raise ValueError("Invalid indexed face")
        cycle = list(zip((new[i] for i in face), uv, strict=True))
        n = min(range(len(cycle)), key=lambda i: cycle[i][0])
        rings.append(cycle[n:] + cycle[:n])
    rings.sort(key=lambda ring: [i for i, _ in ring])
    seams = []
    for a, b in mesh["seam_edges"]:
        if type(a) is not int or type(b) is not int or a not in new or b not in new or a == b:
            raise ValueError("Invalid seam endpoints")
        seams.append(sorted([new[a], new[b]]))
    if set(mesh) != {"positions", "faces", "uvs", "seam_edges"}:
        raise ValueError("Unexpected mesh field")
    return {
        "positions": [list(points[i]) for i in order],
        "faces": [[i for i, _ in ring] for ring in rings],
        "uvs": [[v for _, v in ring] for ring in rings],
        "seam_edges": sorted(seams),
    }


def canonical(result):
    """Ordering of records and the first corner are free. Orientation and incidence are observable."""
    if result["status"] != "EXACT":
        return result
    result = dict(result)
    result["mesh"] = canonical_mesh(result["mesh"])
    faces = []
    for face in result["faces"]:
        face = dict(face)
        corners = face["corners"]
        if not corners:
            raise ValueError("Empty face")
        face["corners"] = min(
            (corners[i:] + corners[:i] for i in range(len(corners))),
            key=lambda ring: tuple(tuple(c["position"]) for c in ring),
        )
        for key in ("source_face_ids", "physical_edge_ids", "chain_use_ids", "lineage_ids"):
            face[key] = sorted(face[key])
        faces.append(face)
    result["faces"] = sorted(
        faces, key=lambda face: (face["region_id"], tuple(tuple(c["position"]) for c in face["corners"]))
    )
    result["boundaries"] = sorted(result["boundaries"], key=lambda b: (b["kind"], b["points"]))
    return result


def compare(expected, actual):
    expected, actual = canonical(expected), canonical(actual)

    def visit(a, b, path):
        if isinstance(a, dict) and isinstance(b, dict):
            if set(a) != set(b):
                raise ValueError(f"{path}: keys {sorted(a)} != {sorted(b)}")
            for k, v in a.items():
                visit(v, b[k], f"{path}.{k}")
        elif isinstance(a, list) and isinstance(b, list):
            if len(a) != len(b):
                raise ValueError(f"{path}: lengths {len(a)} != {len(b)}")
            for i, (av, bv) in enumerate(zip(a, b)):
                visit(av, bv, f"{path}[{i}]")
        elif type(a) in (float, int) and type(b) in (float, int) and a == b:
            return
        elif type(a) is not type(b) or a != b:
            raise ValueError(f"{path}: expected {a!r}, got {b!r}")

    visit(expected, actual, "$")


def synthetic(length=8.0, alpha="1", offset=(0.0, 0.0)):
    sys.path.insert(0, str(ROOT / "kernel/tests"))
    from materialize_factories import affine_domain

    x, y = offset
    face = ((x, y), (x + length, y), (x + length, y + 4), (x, y + 4))
    snapshot, request = affine_domain(
        faces=(face,), routes=({"name": "source", "points": face[:2]},), alpha=alpha
    )
    request = dataclasses.replace(request, uv_policy_id=PolicyId("UV_DIRECT_STRIP_V1"))
    return {
        "snapshot": json.loads(kernel.AnalysisSnapshotCodecV1.dumps(snapshot)),
        "request": json.loads(kernel.DecalRequestCodecV1.dumps(request)),
    }


def fixture_cases():
    base = synthetic()
    yield "straight_cap", base
    yield "straight_narrow", synthetic(alpha="0.5")
    yield "straight_moved", synthetic(length=16.0, offset=(2.0, 1.0))
    permuted = synthetic()
    for key in ("source_vertices", "boundary_constraints", "terminal_relations"):
        permuted["snapshot"][key].reverse()
    yield "straight_permuted", permuted
    refused = synthetic()
    refused["request"]["uv_policy_id"]["value"] = "ENVELOPE_DEBUG_NO_UV_V1"
    yield "refused_uv", refused


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", nargs="?", type=Path)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--batch", type=Path, help="Also save full GeometryBatchV1 on success")
    parser.add_argument(
        "--topology", choices=[law.value for law in DecalTopologyLawV1], default="SILHOUETTE_TOPOLOGY_V1"
    )
    parser.add_argument("--native", type=Path, help="Run native stdin/stdout executable and compare")
    parser.add_argument("--compare", type=Path, help="Compare an existing native projection")
    parser.add_argument("--generate-synthetic", action="store_true")
    args = parser.parse_args()
    if args.generate_synthetic:
        for name, payload in fixture_cases():
            save(HERE / "fixtures" / (name + ".json"), payload)
            for law, suffix in [(DecalTopologyLawV1.TRIANGLES_V1, ".expected.json"),
                                (DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1, ".silhouette.expected.json")]:
                result = run_reference(payload, topology=law)
                save(HERE / "fixtures" / (name + suffix), result)
                print(name, law.value, result["status"], result.get("outcome", ""))
        return
    if not args.input:
        parser.error("supply a snapshot/request file")
    data = args.input.read_bytes()
    result = run_reference(json.loads(data), args.batch, topology=DecalTopologyLawV1(args.topology))
    if args.output:
        save(args.output, result)
    if args.native:
        proc = subprocess.run(
            [str(args.native.resolve()), "--topology", args.topology],
            input=data,
            stdout=subprocess.PIPE,
            check=True,
        )
        compare(result, json.loads(proc.stdout))
    if args.compare:
        compare(result, json.loads(args.compare.read_bytes()))
    if not any((args.native, args.compare, args.output)):
        print(encode(result))


if __name__ == "__main__":
    main()
