"""DEV differential for the four-source building.002 domain, cold and resident."""

from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from copy import deepcopy
from dataclasses import replace
from fractions import Fraction
from hashlib import sha256
from importlib.machinery import EXTENSION_SUFFIXES
import json
import os
from pathlib import Path
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from binary_kernel_oracle import oracle
from verify_domain_runtime_session import open_session


FIXTURE = oracle.ROOT / "kernel/fixtures/building_002_weighted_normals_v1"
LAWS = (oracle.DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1, oracle.DecalTopologyLawV1.TRIANGLES_V1)
INITIAL = "0.25"
COLD_WIDTHS = ("0.01", "0.125", INITIAL, "0.3137", "0.35", "0.49")
WARM_WIDTHS = tuple(f"{n // 100}.{n % 100:02}" for n in range(1, 501)) + ("0.125", "0.3137", INITIAL)
EVENT_WIDTHS = ("0.49999", "0.5", "0.50001", "0.51", "0.75", "1", "1.26086", "1.26087", "2", "5")
RETURN_WIDTHS = ("2", "1", "0.51", "0.5", "0.49999", "0.49", INITIAL, "0.75", INITIAL)


def require(condition, message):
    if not condition:
        raise ValueError(message)


def field_input():
    manifest = json.loads((FIXTURE / "manifest.json").read_bytes())
    payload = {}
    for key, filename in (("snapshot", "analysis_snapshot.json"), ("request", "decal_request.json")):
        contents = (FIXTURE / filename).read_bytes()
        require(sha256(contents).hexdigest() == manifest["files"][filename], f"{filename}: fixture hash")
        payload[key] = json.loads(contents)
    return payload


def with_width(base, width):
    payload = deepcopy(base)
    payload["request"]["requested_alpha"]["value"] = width
    return payload


def permuted(base):
    payload = deepcopy(base)
    for key in ("source_vertices", "chain_uses", "physical_chains", "boundary_constraints", "terminal_relations"):
        payload["snapshot"][key].reverse()
    payload["request"]["selected_chain_use_ids"].reverse()
    return payload


def translated(base):
    payload = deepcopy(base)
    for vertex in payload["snapshot"]["source_vertices"]:
        vertex["position"]["x"] -= 1
    # Translation parallel to the field plane preserves its basis and certified extent.
    origin_x = payload["snapshot"]["surface_metric_descriptors"][0]["exact_origin"]["x"]
    origin_x["numerator"] -= origin_x["denominator"]
    return payload


def resized(base):
    payload = with_width(base, "0.75")
    for vertex in payload["snapshot"]["source_vertices"]:
        vertex["position"]["x"] *= 2
    snapshot, _ = oracle.decode_input(payload)
    domain, = snapshot.patch_domains
    kernel = oracle.kernel
    metric = kernel.build_rational_affine_planar_metric(
        source_revision=snapshot.source_revision, patch_domain_id=domain.patch_domain_id,
        owner_patch_id=domain.owner_patch_id, source_vertices=snapshot.source_vertices,
        source_faces=snapshot.surface_ir.source_faces, surface_triangles=snapshot.surface_ir.surface_triangles,
        grid_policy=kernel.GridSnappingLawV1.SOURCE_ONLY_GRID_SNAP_V1,
        planarity_policy=kernel.PlanarityAdmissionLawV1.EXACT_SOURCE_PLANE_V1,
    )
    snapshot = replace(snapshot, surface_metric_descriptors=frozenset({metric}))
    payload["snapshot"] = json.loads(kernel.AnalysisSnapshotCodecV1.dumps(snapshot))
    return payload


def cycle(corners):
    ring = tuple((tuple(point), tuple(uv)) for point, uv in corners)
    return min(ring[i:] + ring[:i] for i in range(len(ring)))


def check_owner_mesh(result, selected):
    """Bind semantic ownership and provenance to oriented, UV-bearing indexed mesh faces."""
    mesh = result["mesh"]
    by_cycle = {}
    owner_source = {}
    uses = set()
    for face in result["faces"]:
        ring = cycle((c["position"], c["uv"]) for c in face["corners"])
        require(ring not in by_cycle, "Duplicated semantic face")
        by_cycle[ring] = face["owner_id"]
        require(len(face["chain_use_ids"]) == 1, "Expected one owning source per face")
        owner = face["owner_id"]
        source, = face["chain_use_ids"]
        require(owner_source.setdefault(owner, source) == source, "A face assigned the owner a different source")
        require(face["source_face_ids"] and face["physical_edge_ids"] and face["lineage_ids"], "Missing provenance")
        uses.update(face["chain_use_ids"])
    require(uses == selected and len(set(by_cycle.values())) == 4, "Incomplete coverage by four physical sources")
    seen = Counter()
    edge_faces = defaultdict(list)
    for face, uv in zip(mesh["faces"], mesh["uvs"], strict=True):
        ring = cycle(zip((mesh["positions"][i] for i in face), uv, strict=True))
        require(ring in by_cycle, "Indexed mesh face has no matching oriented owner/UV face")
        seen[ring] += 1
        for a, b in zip(face, face[1:] + face[:1]):
            edge_faces[tuple(sorted((a, b)))].append(by_cycle[ring])
    require(seen == Counter(by_cycle.keys()), "Mesh and owned faces are not one-to-one")
    require(all(len(owners) in (1, 2) for owners in edge_faces.values()), "Non-manifold edge")
    interfaces = {e for e, owners in edge_faces.items() if len(set(owners)) == 2}
    seams = {tuple(sorted(e)) for e in mesh["seam_edges"]}
    require(len(mesh["seam_edges"]) == len(seams) and seams == interfaces, "Seam set differs from owner interfaces")
    return {tuple(sorted(owner_source[owner] for owner in edge_faces[e])) for e in interfaces}


def compare_case(name, expected, actual, selected):
    try:
        require(actual.get("status") == expected["status"],
                f"Expected {expected['status']}, received {actual.get('status')} ({actual.get('outcome')})")
        oracle.compare(expected, actual)
        if actual["status"] == "EXACT":
            check_owner_mesh(actual, selected)
    except (ValueError, KeyError, TypeError, IndexError) as exc:
        raise ValueError(f"{name}: {exc}") from exc


def detect_mutations(reference, selected):
    """Every corruption preserves the face or seam count of the reference."""
    def split_vertex(v):
        mesh = v["mesh"]
        old = mesh["faces"][0][0]
        mesh["faces"][0][0] = len(mesh["positions"])
        mesh["positions"].append(mesh["positions"][old])

    def replace_seam(v):
        mesh = v["mesh"]
        seams = {tuple(sorted(edge)) for edge in mesh["seam_edges"]}
        outer = next(sorted((a, b)) for ring in mesh["faces"] for a, b in zip(ring, ring[1:] + ring[:1])
                     if tuple(sorted((a, b))) not in seams)
        mesh["seam_edges"][0] = outer

    def swap_owners(v):
        a = v["faces"][0]
        b = next(f for f in v["faces"] if f["owner_id"] != a["owner_id"])
        a["owner_id"], b["owner_id"] = b["owner_id"], a["owner_id"]

    def perturb_uv(v):
        v["mesh"]["uvs"][0][0][0] += 0.0625

    def corrupt_lineage(v):
        v["faces"][0]["lineage_ids"][0] += "-different"

    def reverse_winding(v):
        v["mesh"]["faces"][0].reverse()
        v["mesh"]["uvs"][0].reverse()

    for change in (split_vertex, replace_seam, swap_owners, perturb_uv, corrupt_lineage, reverse_winding):
        mutated = deepcopy(reference)
        change(mutated)
        try:
            compare_case(change.__name__, reference, mutated, selected)
        except ValueError:
            continue
        raise AssertionError(f"Comparator accepted {change.__name__}")


def verify(binary):
    original = field_input()
    base = deepcopy(original)
    base["request"]["uv_policy_id"]["value"] = "UV_DIRECT_STRIP_V1"
    selected = {item["value"] for item in base["request"]["selected_chain_use_ids"]}
    mixed = permuted(base)
    relabeled = deepcopy(base)
    relabeled["request"]["decal_request_id"]["value"] = "request:independent-weighted"
    lineage = "lineage:independent-weighted"
    relabeled["snapshot"]["physical_chains"][0]["source_lineage"][0]["value"] = lineage
    invalid = deepcopy(base)
    invalid["request"]["selected_chain_use_ids"][0]["value"] = "missing:field-fixture"
    stale_metric = deepcopy(base)
    stale_metric["snapshot"]["source_vertices"][0]["position"]["x"] -= 1
    report = {"exe_sha256": sha256(binary.read_bytes()).hexdigest(), "fixture": FIXTURE.name, "topologies": {}}

    def cold(data, law):
        proc = subprocess.run([str(binary), "--topology", law.value], input=oracle.encode(data).encode(),
                              cwd=binary.parent, capture_output=True, timeout=30, check=True)
        return json.loads(proc.stdout)

    for law in LAWS:
        refs = {}

        def ref(width):
            if width not in refs:
                expected = oracle.run_reference(with_width(base, width), topology=law)
                require(expected["status"] == "EXACT", f"Unexpected reference refusal at {width}: {expected}")
                check_owner_mesh(expected, selected)
                refs[width] = expected
            return refs[width]

        def check(name, expected, actual):
            compare_case(f"{law.value}/{name}", expected, actual, selected)

        def check_event(width, actual):
            expected = ref(width)
            check("contact " + width, expected, actual)
            if Fraction(width) < Fraction(1, 2):
                return
            mesh = oracle.canonical_mesh(actual["mesh"])
            at_contact = oracle.canonical_mesh(ref("0.5")["mesh"])
            for key in ("positions", "faces", "seam_edges"):
                require(mesh[key] == at_contact[key], f"Saturated {key} changed at {width}")
            pairs = check_owner_mesh(actual, selected)
            pre = check_owner_mesh(ref("0.49"), selected)
            long_edges = {f["chain_use_ids"][0] for f in ref(INITIAL)["faces"]
                          if any(Fraction(c["s"]) > 1 for c in f["corners"])}
            require(len(long_edges) == 2 and pairs == pre | {tuple(sorted(long_edges))},
                    "The new interface does not join the two long-side owners")
            require(len(mesh["positions"]) == 6 and len(mesh["seam_edges"]) == 5, "Missing contact topology")
            max_v = max(uv[1] for ring in mesh["uvs"] for uv in ring)
            require(max_v == float(Fraction(1, 2) / Fraction(width)), f"Transverse UV failed to scale at {width}")

        detect_mutations(ref(INITIAL), selected)
        require(len(ref(INITIAL)["mesh"]["seam_edges"]) == 4, "Reference did not preserve the precontact interfaces")
        for width in COLD_WIDTHS:
            check("cold " + width, ref(width), cold(with_width(base, width), law))
        require(oracle.canonical_mesh(ref("0.125")["mesh"]) != oracle.canonical_mesh(ref("0.35")["mesh"]),
                "Reference failed to move under a width edit")
        mixed_ref = oracle.run_reference(mixed, topology=law)
        check("reference permutation", ref(INITIAL), mixed_ref)
        check("cold permutation", mixed_ref, cold(mixed, law))
        renamed_ref = oracle.run_reference(relabeled, topology=law)
        require(any(lineage in f["lineage_ids"] for f in renamed_ref["faces"]), "Edited input lineage was lost")
        check("relabeled request and lineage", renamed_ref, cold(relabeled, law))
        shifted = translated(base)
        shifted_ref = oracle.run_reference(shifted, topology=law)
        require(shifted_ref["mesh"]["positions"] != ref(INITIAL)["mesh"]["positions"], "Translation was lost")
        check("translated captured face", shifted_ref, cold(shifted, law))
        larger = resized(base)
        for width, seam_count in (("0.75", 4), ("0.9999", 4), ("1", 5), ("1.0001", 5)):
            variant = with_width(larger, width)
            larger_ref = oracle.run_reference(variant, topology=law)
            require(len(larger_ref["mesh"]["seam_edges"]) == seam_count, "Resized patch changed contact threshold")
            check("resized captured face " + width, larger_ref, cold(variant, law))
        for name, data, stage, outcome in (("archive", original, "materialize", "UV_POLICY_UNSUPPORTED"),
                                           ("invalid chain use", invalid, "compile", "REFERENCE_INPUT_CONTRACT_INVALID"),
                                           ("stale metric", stale_metric, "compile", "REFERENCE_INPUT_CONTRACT_INVALID")):
            rejected = oracle.run_reference(data, topology=law)
            check(name + " reference", {"status": "REFUSED", "stage": stage, "outcome": outcome}, rejected)
            check(name, rejected, cold(data, law))
        for width in EVENT_WIDTHS:
            check_event(width, cold(with_width(base, width), law))
        with open_session(binary, law.value, dict(os.environ)) as send:
            prepared, _ = send({"op": "prepare", "generation": 1, **mixed})
            require(prepared.get("status") == "PREPARED", f"Session failed to prepare: {prepared}")
            check("prepare", mixed_ref, prepared["initial"])
            handle = prepared["handle"]
            for width in WARM_WIDTHS:
                result, _ = send({"op": "width", "alpha": width, "handle": handle})
                check("resident " + width, ref(width), result)
            for width in (*EVENT_WIDTHS, *RETURN_WIDTHS):
                result, _ = send({"op": "width", "alpha": width, "handle": handle})
                check_event(width, result)
            closed, _ = send({"op": "close", "handle": handle})
            require(closed == {"status": "CLOSED"}, f"Close failed: {closed}")
        report["topologies"][law.value] = {"cold_widths": COLD_WIDTHS, "resident_widths": WARM_WIDTHS,
                                           "contact_widths": EVENT_WIDTHS, "return_widths": RETURN_WIDTHS,
                                           "archive": "UV_POLICY_UNSUPPORTED",
                                           "invalid_chain_use_and_stale_metric": "REFERENCE_INPUT_CONTRACT_INVALID",
                                           "mutation_checks": 6,
                                           "permuted_facts": True, "changed_request_and_lineage": True,
                                           "translated_source": True, "resized_source": True,
                                           "before_contact": {k: len(ref(INITIAL)["mesh"][k]) for k in
                                                              ("positions", "faces", "seam_edges")},
                                           "at_contact": {k: len(ref("0.5")["mesh"][k]) for k in
                                                          ("positions", "faces", "seam_edges")}}
    native_extensions = [
        name for name, module in sys.modules.copy().items()
        if name.partition(".")[0] == "cftuv_native"
        and str(getattr(module, "__file__", "")).endswith(tuple(EXTENSION_SUFFIXES))
    ]
    require(not native_extensions, f"Reference loaded native extensions: {native_extensions}")
    require(sha256(binary.read_bytes()).hexdigest() == report["exe_sha256"], "Binary changed during verification")
    report["accepted"] = True
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("exe", type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.exe.resolve()), indent=2))
