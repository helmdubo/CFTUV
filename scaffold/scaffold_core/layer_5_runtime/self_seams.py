"""
Layer: 5 - Runtime

Rules:
- Compare the same physical edge on the two walks of one patch only.
- Pins and readback are independent measurements. Never infer a missing
  station from the other bank or substitute skeleton coordinates for UVs.
- Report discrepancies without changing the solve or imposing a new gate.
"""

from collections import defaultdict
from dataclasses import dataclass
from math import dist, isclose, isfinite


@dataclass(frozen=True)
class SelfSeamEdge:
    chain_id: str
    source_edge_id: str
    patch_id: str
    vertices: tuple[str, str]
    faces: tuple[str | None, str | None]


@dataclass(frozen=True)
class SelfSeamMeasurement:
    chain_id: str
    source_edge_id: str
    first_length: float | None
    second_length: float | None
    status: str


def self_seam_edges(context) -> tuple[SelfSeamEdge, ...]:
    """G2 side faces follow the physical segment order on both walks."""
    uses = defaultdict(list)
    for side in context.topology_snapshot.patch_chains.values():
        uses[side.chain_id].append(side)
    geometry = context.geometry_facts
    edges = []
    for chain_id, pair in sorted(uses.items()):
        if len(pair) != 2 or pair[0].patch_id != pair[1].patch_id:
            continue
        pair.sort(key=lambda s: -s.orientation_sign)
        sides = [geometry.patch_chain_facts[s.id].segment_side_face_ids for s in pair]
        for index, segment in enumerate(geometry.chain_facts[chain_id].segments):
            faces = tuple(side[index] if index < len(side) else None for side in sides)
            vertices = segment.start_source_vertex_id, segment.end_source_vertex_id
            edges.append(SelfSeamEdge(chain_id, segment.source_edge_id, pair[0].patch_id, vertices, faces))
    return tuple(edges)


def measure_self_seams(result, uv_by_corner=None) -> tuple[SelfSeamMeasurement, ...]:
    """Compare final pins or explicit (face, source vertex) UV readback."""
    if not result.self_seam_edges:
        return ()
    pins = {} if uv_by_corner is not None else {
        (p.vertex_id, p.patch_id): p.uv for p in result.vertices if p.pinned
    }

    def uv(edge, face, vertex):
        if face is None:
            return None
        if uv_by_corner is not None:
            return uv_by_corner.get((face, vertex))
        site = result.vertex_by_face_corner.get((face, vertex))
        return pins.get((site, edge.patch_id))

    readings = []
    for edge in result.self_seam_edges:
        lengths = []
        invalid = edge.faces[0] is not None and edge.faces[0] == edge.faces[1]
        for face in edge.faces:
            a, b = (uv(edge, face, v) for v in edge.vertices)
            value = dist(a, b) if a is not None and b is not None else None
            if value is not None and (not isfinite(value) or value <= 0.):
                invalid = True
                value = None
            lengths.append(value)
        if invalid:
            status = "INVALID_UV"
        elif None in lengths:
            status = "PENDING_FILL" if uv_by_corner is None else "MISSING_UV"
        elif isclose(*lengths, rel_tol=1e-5):
            status = "MATCH"
        else:
            status = "MISMATCH"
        readings.append(SelfSeamMeasurement(edge.chain_id, edge.source_edge_id, *lengths, status))
    return tuple(readings)
