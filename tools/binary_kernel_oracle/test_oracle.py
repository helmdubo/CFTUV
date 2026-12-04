"""Independent invariants for the analytic rectangle, and mutation checks for the differential."""

from copy import deepcopy
from fractions import Fraction
import json

import pytest

import oracle


def read(name):
    return json.loads((oracle.HERE / "fixtures" / name).read_bytes())


@pytest.mark.parametrize(
    "case,x,y,length,width",
    [
        ("straight_cap", 0, 0, 8, 1),
        ("straight_narrow", 0, 0, 8, 0.5),
        ("straight_moved", 2, 1, 16, 1),
        ("straight_permuted", 0, 0, 8, 1),
    ],
)
def test_strip_geometry_and_stations(case, x, y, length, width):
    payload = read(case + ".json")
    actual = oracle.run_reference(payload)
    oracle.compare(read(case + ".expected.json"), actual)
    assert actual["status"] == "EXACT"
    faces = actual["faces"]
    assert len(faces) == 2
    corners = [c for face in faces for c in face["corners"]]
    assert {tuple(c["position"]) for c in corners} == {
        (x, y, 0),
        (x + length, y, 0),
        (x, y + width, 0),
        (x + length, y + width, 0),
    }
    area2 = 0
    for face in faces:
        a, b, c = [corner["position"] for corner in face["corners"]]
        cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        assert cross > 0
        area2 += cross
        assert face["chain_use_ids"] == ["use:source:use"]
        assert face["physical_edge_ids"] == ["e0"]
        assert face["source_face_ids"] == ["face-0"]
    assert area2 == 2 * length * width
    for corner in corners:
        px, py, _ = corner["position"]
        assert Fraction(corner["s"]) == px - x
        assert Fraction(corner["r"]) == py - y
        assert corner["uv"][1] == (py - y) / width
    walls = [b["points"] for b in actual["boundaries"] if b["kind"] == "WALL"]
    assert sorted((a[0], b[0], abs(a[1] - b[1])) for a, b in walls) == [
        (x, x, width),
        (x + length, x + length, width),
    ]


def test_permutation_does_not_change_answer():
    oracle.compare(read("straight_cap.expected.json"), read("straight_permuted.expected.json"))


def test_refusal_is_named_by_materialization():
    expected = {"stage": "materialize", "outcome": "UV_POLICY_UNSUPPORTED", "status": "REFUSED"}
    oracle.compare(expected, oracle.run_reference(read("refused_uv.json")))
    oracle.compare(expected, read("refused_uv.expected.json"))


def test_face_order_and_cycle_start_are_free():
    ref = read("straight_cap.expected.json")
    actual = deepcopy(ref)
    actual["faces"].reverse()
    actual["boundaries"].reverse()
    for face in actual["faces"]:
        ring = face["corners"]
        face["corners"] = ring[1:] + ring[:1]
    oracle.compare(ref, actual)


@pytest.mark.parametrize("mutation", ["direction", "uv", "r", "provenance", "owner", "missing_boundary"])
def test_real_differences_are_rejected(mutation):
    ref = read("straight_cap.expected.json")
    actual = deepcopy(ref)
    face = actual["faces"][0]
    if mutation == "direction":
        face["corners"].reverse()
    elif mutation == "uv":
        face["corners"][0]["uv"][0] += 1e-15
    elif mutation == "r":
        face["corners"][0]["r"] = "2"
    elif mutation == "provenance":
        face["lineage_ids"].clear()
    elif mutation == "owner":
        face["owner_id"] = "claim:1"
    else:
        actual["boundaries"].pop()
    with pytest.raises(ValueError):
        oracle.compare(ref, actual)


def test_response_matches_input_revision():
    snapshot, _ = oracle.decode_input(read("straight_cap.json"))
    expected = read("straight_cap.expected.json")
    assert expected["source_revision"] == snapshot.source_revision.value
    actual = dict(expected, source_revision="different_source")
    with pytest.raises(ValueError, match="source_revision"):
        oracle.compare(expected, actual)


@pytest.mark.parametrize(
    "case,vertex_count,seams",
    [
        ("host_straight", 4, 0),
        ("host_width", 4, 0),
        ("host_length", 4, 0),
        ("host_opposed_before", 8, 0),
        ("host_opposed_at", 6, 1),
        ("host_opposed_after", 6, 1),
    ],
)
@pytest.mark.parametrize(
    "topology,suffix,side_count",
    [
        (oracle.DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1, ".silhouette", 4),
        (oracle.DecalTopologyLawV1.TRIANGLES_V1, "", 3),
    ],
)
def test_frozen_blender_exports_match_validated_domains(
    case, vertex_count, seams, topology, suffix, side_count
):
    payload = read(case + ".json")
    expected = read(case + suffix + ".expected.json")
    oracle.compare(expected, oracle.run_reference(payload, topology=topology))
    mesh = expected["mesh"]
    assert len(mesh["positions"]) == vertex_count
    assert all(len(f) == side_count for f in mesh["faces"])
    assert len(mesh["seam_edges"]) == seams
    edges = []
    for face in mesh["faces"]:
        edges.extend(tuple(sorted(e)) for e in zip(face, face[1:] + face[:1]))
    for seam in mesh["seam_edges"]:
        assert edges.count(tuple(sorted(seam))) == 2


@pytest.mark.parametrize("mutation", ["seam", "vertex", "incidence", "mesh_uv"])
def test_indexed_mesh_mismatch_is_rejected(mutation):
    expected = read("host_opposed_at.silhouette.expected.json")
    actual = deepcopy(expected)
    mesh = actual["mesh"]
    if mutation == "seam":
        mesh["seam_edges"].clear()
    elif mutation == "vertex":
        mesh["positions"].append(mesh["positions"][0])
    elif mutation == "incidence":
        mesh["faces"][0].reverse()
    else:
        mesh["uvs"][0][0][1] += 0.001
    with pytest.raises(ValueError):
        oracle.compare(expected, actual)
