"""
Layer: tests fixtures

Rules:
- Synthetic capped cylinder source fixture only (the lattice study of 2026-12-18).
- Fixtures build small explicit source data.
- No production logic here.
"""

from __future__ import annotations

from math import cos, pi, sin

from scaffold_core.ids import SourceEdgeId, SourceFaceId, SourceMeshId, SourceVertexId
from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_0_source.snapshot import (
    MeshEdgeRef,
    MeshFaceRef,
    MeshVertexRef,
    SourceMeshSnapshot,
)


def make_capped_cylinder_source(
    segments: int = 16, radius: float = 1.0, height: float = 2.0, cap_shift: int = 0, seams: tuple[int, ...] = (0,),
) -> SourceMeshSnapshot:
    """Return a tube of quads s{i} with an n-gon cap at each end: three patches.

    Every rim edge (et{i}, eb{i}) and the vertical edge ev0 carry UV seams, so
    the tube is one patch cut by one vertical seam (a SEAM_SELF Chain) and each
    cap is its own patch. The top cap lists its vertices t0, t1, ...; the
    bottom cap walks the other way from b{n-1}, so its first corner is not on
    the seam. cap_shift rotates the vertex cycle of the top cap: its first
    vertex becomes t{cap_shift} and its edges follow (the same face). seams
    names the vertical edges ev{i} cut: () leaves the tube one patch with two
    closed rims, two seams cut it into two patches.
    """

    def vertex(name):
        return SourceVertexId(name)

    def edge(name):
        return SourceEdgeId(name)

    vertices, edges, faces, marks = {}, {}, {}, []
    for i in range(segments):
        angle = 2 * pi * i / segments
        x, y = radius * cos(angle), radius * sin(angle)
        vertices[vertex(f"t{i}")] = MeshVertexRef(vertex(f"t{i}"), (x, y, height))
        vertices[vertex(f"b{i}")] = MeshVertexRef(vertex(f"b{i}"), (x, y, 0.0))
    for i in range(segments):
        j = (i + 1) % segments
        edges[edge(f"et{i}")] = MeshEdgeRef(edge(f"et{i}"), (vertex(f"t{i}"), vertex(f"t{j}")))
        edges[edge(f"eb{i}")] = MeshEdgeRef(edge(f"eb{i}"), (vertex(f"b{i}"), vertex(f"b{j}")))
        edges[edge(f"ev{i}")] = MeshEdgeRef(edge(f"ev{i}"), (vertex(f"t{i}"), vertex(f"b{i}")))
        marks += [SourceMark(kind=SourceMarkKind.SEAM, target_id=edge(f"et{i}")),
                  SourceMark(kind=SourceMarkKind.SEAM, target_id=edge(f"eb{i}"))]
    marks += [SourceMark(kind=SourceMarkKind.SEAM, target_id=edge(f"ev{i}")) for i in seams]
    for i in range(segments):
        j = (i + 1) % segments
        faces[SourceFaceId(f"s{i}")] = MeshFaceRef(
            SourceFaceId(f"s{i}"),
            (vertex(f"t{i}"), vertex(f"b{i}"), vertex(f"b{j}"), vertex(f"t{j}")),
            (edge(f"ev{i}"), edge(f"eb{i}"), edge(f"ev{j}"), edge(f"et{i}")),
        )
    top = [(segments + i + cap_shift) % segments for i in range(segments)]
    faces[SourceFaceId("top")] = MeshFaceRef(
        SourceFaceId("top"), tuple(vertex(f"t{i}") for i in top), tuple(edge(f"et{i}") for i in top))
    bottom = list(reversed(range(segments)))
    faces[SourceFaceId("bot")] = MeshFaceRef(
        SourceFaceId("bot"), tuple(vertex(f"b{i}") for i in bottom),
        tuple(edge(f"eb{(i - 1) % segments}") for i in bottom))
    return SourceMeshSnapshot(
        id=SourceMeshId("capped_cylinder"),
        vertices=vertices,
        edges=edges,
        faces=faces,
        selected_face_ids=tuple(faces),
        marks=tuple(marks),
    )
