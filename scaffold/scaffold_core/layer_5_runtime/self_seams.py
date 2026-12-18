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

from scaffold_core.layer_1_topology.model import SelfSeamKind
from scaffold_core.layer_1_topology.queries import self_seam_kinds

SELF_SEAM_REL_TOLERANCE = 1e-5


@dataclass(frozen=True)
class SelfSeamEdge:
    chain_id: str
    source_edge_id: str
    patch_id: str
    vertices: tuple[str, str]
    faces: tuple[str | None, str | None]
    slit: bool = False


@dataclass(frozen=True)
class SelfSeamMeasurement:
    chain_id: str
    source_edge_id: str
    first_length: float | None
    second_length: float | None
    status: str

    @property
    def relative_error(self) -> float | None:
        a, b = self.first_length, self.second_length
        return abs(a - b) / max(a, b) if self.status in ("MATCH", "MISMATCH") else None


def self_seam_edges(context) -> tuple[SelfSeamEdge, ...]:
    """Pair physical edge uses of the SEAM_SELF Chains of Layer 1 (queries.self_seam_kinds): the two sides of a
    TWO_SIDES Chain, and a SLIT, a single pChain returning along its edges."""
    topology = context.topology_snapshot
    kinds = self_seam_kinds(topology)
    uses = defaultdict(list)
    for side in topology.patch_chains.values():
        uses[side.chain_id].append(side)
    geometry = context.geometry_facts
    edges = []
    for chain_id, pair in sorted(uses.items()):
        kind = kinds.get(chain_id)
        if kind is None or (kind is SelfSeamKind.TWO_SIDES and len(pair) != 2):
            continue
        pair.sort(key=lambda s: -s.orientation_sign)
        banks = defaultdict(list)
        for use in pair:
            side = geometry.patch_chain_facts[use.id].segment_side_face_ids
            for index, segment in enumerate(geometry.chain_facts[chain_id].segments):
                vertices = segment.start_source_vertex_id, segment.end_source_vertex_id
                banks[segment.source_edge_id].append((vertices, side[index] if index < len(side) else None))
        for edge_id, readings in banks.items():
            if len(readings) != 2:
                continue
            (vertices, first), (other, second) = readings
            if len(pair) == 1 and vertices != other[::-1]:
                continue
            edges.append(SelfSeamEdge(chain_id, edge_id, pair[0].patch_id, vertices, (first, second),
                                      slit=len(pair) == 1))
    return tuple(edges)


def slit_paths(edges, corners):
    """Return a common tip and ordered pairs from a single out-and-back walk.

    The first bank follows polygon winding away from the shared tip. Two
    independent pChains on a closed tube never qualify as a slit.
    """
    paths = defaultdict(list)
    for edge in edges:
        if edge.slit:
            paths[edge.chain_id].append(edge)
    for path in paths.values():
        banks, previous = [], None
        for edge in reversed(path):
            a, b = edge.vertices
            left, right = edge.faces
            if any((f, v) not in corners for f in edge.faces for v in edge.vertices):
                break
            if corners[left, b][1] != a:
                left, right = right, left
            if corners[left, b][1] != a or corners[right, a][1] != b:
                break
            start = corners[left, b][0], corners[right, b][0]
            if previous is None:
                if start[0] != start[1]:
                    break
                root = start[0]
            elif previous != start:
                break
            previous = corners[left, a][0], corners[right, a][0]
            if previous[0] == previous[1] or root in previous:
                break
            banks.append(previous)
        else:
            yield root, banks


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
        elif isclose(*lengths, rel_tol=SELF_SEAM_REL_TOLERANCE):
            status = "MATCH"
        else:
            status = "MISMATCH"
        readings.append(SelfSeamMeasurement(edge.chain_id, edge.source_edge_id, *lengths, status))
    return tuple(readings)
