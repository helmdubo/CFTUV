"""
Layer: tests fixtures

Rules:
- Small synthetic meshes for the Layer 4 bevel rule: an extruded corner
  profile with one bevel strip (convex or concave, marked or not, with or
  without seams), a marked quad among bevel faces, an open slab, a marked
  ladder strip of any rail shape and a marked ring cut by one seam.
- Seams are given as vertex pairs; Face Strength marks per face index.
- No production logic here.
"""

from __future__ import annotations

import math

from scaffold_core.ids import SourceEdgeId, SourceFaceId, SourceMeshId, SourceVertexId
from scaffold_core.layer_0_source.marks import SourceFaceStrength, SourceMark, SourceMarkKind
from scaffold_core.layer_0_source.snapshot import (
    MeshEdgeRef,
    MeshFaceRef,
    MeshVertexRef,
    SourceMeshSnapshot,
)

MEDIUM = SourceFaceStrength.MEDIUM
WEAK = SourceFaceStrength.WEAK
STRONG = SourceFaceStrength.STRONG


def _mesh(
    name: str,
    positions: dict[str, tuple[float, float, float]],
    faces: list[tuple[str, ...]],
    seams: tuple[tuple[str, str], ...] = (),
    strengths: dict[int, SourceFaceStrength] | None = None,
) -> SourceMeshSnapshot:
    used = {vertex for cycle in faces for vertex in cycle}
    vertices = {
        SourceVertexId(key): MeshVertexRef(SourceVertexId(key), value) for key, value in positions.items() if key in used
    }
    edges: dict[SourceEdgeId, MeshEdgeRef] = {}
    edge_by_ends: dict[frozenset, SourceEdgeId] = {}
    face_refs: dict[SourceFaceId, MeshFaceRef] = {}
    for index, cycle in enumerate(faces):
        edge_ids = []
        for position, first in enumerate(cycle):
            second = cycle[(position + 1) % len(cycle)]
            key = frozenset((first, second))
            if key not in edge_by_ends:
                edge_id = SourceEdgeId(f"e{len(edges)}")
                edge_by_ends[key] = edge_id
                edges[edge_id] = MeshEdgeRef(edge_id, (SourceVertexId(first), SourceVertexId(second)))
            edge_ids.append(edge_by_ends[key])
        face_id = SourceFaceId(f"f{index}")
        face_refs[face_id] = MeshFaceRef(
            face_id,
            tuple(SourceVertexId(v) for v in cycle),
            tuple(edge_ids),
            face_strength=(strengths or {}).get(index),
        )
    marks = tuple(
        SourceMark(kind=SourceMarkKind.SEAM, target_id=edge_by_ends[frozenset(pair)]) for pair in seams
    )
    return SourceMeshSnapshot(
        id=SourceMeshId(name),
        vertices=vertices,
        edges=edges,
        faces=face_refs,
        selected_face_ids=tuple(face_refs),
        marks=marks,
    )


def make_corner_bevel_source(
    *,
    concave: bool = False,
    marked: bool = True,
    seams: bool = True,
    rows: int = 1,
    strip_strengths: tuple[SourceFaceStrength, ...] | None = None,
) -> SourceMeshSnapshot:
    """A floor and a wall meeting at a 90-degree corner replaced by a one-segment bevel strip.

    The profile (x, z): floor (2, 0) -> (0.2, 0), bevel (0.2, 0) -> (0, 0.2),
    wall (0, 0.2) -> (0, 2), extruded along y over `rows` rows of faces.
    Faces f0..: per row floor, bevel, wall. By default the faces look away
    from the inside of the L (floor normal -z, wall normal -x), so the
    corner is convex; concave reverses every face (floor +z, wall +x), so
    the same corner is seen from inside. Seams on the two profile lines between the bevel and its
    neighbours; marks: bevel MEDIUM (or strip_strengths per row), others STRONG.
    """

    profile = [(2.0, 0.0), (0.2, 0.0), (0.0, 0.2), (0.0, 2.0)]
    positions = {
        f"p{i}_{j}": (x, float(j), z) for i, (x, z) in enumerate(profile) for j in range(rows + 1)
    }
    faces = []
    strengths: dict[int, SourceFaceStrength] = {}
    for j in range(rows):
        for i in range(3):
            cycle = (f"p{i}_{j}", f"p{i}_{j + 1}", f"p{i + 1}_{j + 1}", f"p{i + 1}_{j}")
            if not concave:
                cycle = tuple(reversed(cycle))
            if marked:
                if i == 1:
                    strengths[len(faces)] = strip_strengths[j] if strip_strengths else MEDIUM
                else:
                    strengths[len(faces)] = STRONG
            faces.append(cycle)
    seam_pairs = tuple(
        (f"p{i}_{j}", f"p{i}_{j + 1}") for i in (1, 2) for j in range(rows)
    ) if seams else ()
    name = f"corner_bevel_{'concave' if concave else 'convex'}"
    return _mesh(name, positions, faces, seam_pairs, strengths)


def make_single_quad_source(strength: SourceFaceStrength | None = MEDIUM) -> SourceMeshSnapshot:
    """One quad alone: both ladder readings have their rails and ends on the mesh border."""

    positions = {"a": (0.0, 0.0, 0.0), "b": (1.0, 0.0, 0.0), "c": (1.0, 1.0, 0.0), "d": (0.0, 1.0, 0.0)}
    return _mesh("single_quad", positions, [("a", "b", "c", "d")], (), {0: strength} if strength else None)


def make_quad_with_bevel_faces_on_both_readings_rails_source() -> SourceMeshSnapshot:
    """Marked: the MEDIUM quad q between WEAK triangles left and right, a MEDIUM quad above, border below.

    Read with its ends on the triangles, q has a MEDIUM face across its top
    rail; read with its ends top and bottom, it has WEAK faces across both
    rails. Only the rail clause of the mark rule rejects either reading.
    """

    faces = [("v11", "v21", "v22", "v12"), ("v22", "v21", "right2"), ("v11", "v12", "left2"), ("v12", "v22", "v23", "v13")]
    positions = {f"v{x}{y}": (float(x), float(y), 0.0) for x in (1, 2) for y in (1, 2, 3)}
    positions.update({"right2": (3.0, 1.5, 0.0), "left2": (0.0, 1.5, 0.0)})
    strengths = {0: MEDIUM, 1: WEAK, 2: WEAK, 3: MEDIUM}
    edges = (("v11", "v21"), ("v21", "v22"), ("v22", "v12"), ("v12", "v11"), ("v12", "v13"), ("v22", "v23"), ("v13", "v23"))
    return _mesh("quad_with_bevel_faces_on_rails", positions, faces, edges, strengths)


def make_open_slab_source() -> SourceMeshSnapshot:
    """A free-standing slab with an open bottom: outer, inner and top quads, two 5-gon end caps.

    Every patch is one face, every edge a seam. The top looks like a
    one-segment bevel between outer and inner with the caps as junctions.
    """

    positions = {f"v{x}{y}{z}": (4.0 * x, 0.3 * y, 2.0 * z) for x in (0, 1) for y in (0, 1) for z in (0, 1)}
    positions.update({"m0": (0.0, 0.15, 0.0), "m1": (4.0, 0.15, 0.0)})
    faces = [
        ("v000", "v100", "v101", "v001"),  # outer, y = 0
        ("v110", "v010", "v011", "v111"),  # inner, y = 0.3
        ("v001", "v101", "v111", "v011"),  # top
        ("v010", "m0", "v000", "v001", "v011"),  # cap, x = 0
        ("m1", "v110", "v111", "v101", "v100"),  # cap, x = 4
    ]
    seams = tuple({tuple(sorted((c[i], c[(i + 1) % len(c)]))) for c in faces for i in range(len(c))})
    return _mesh("open_slab", positions, faces, tuple(sorted(seams)))


def make_marked_ladder_strip_source(
    rail_a: list[tuple[float, float, float]],
    rail_b: list[tuple[float, float, float]],
    across: list[tuple[float, float, float]] | None = None,
    beyond_a: list[tuple[float, float, float]] | None = None,
    end_a_rise: float = 0.0,
) -> SourceMeshSnapshot:
    """A MEDIUM strip of len(rail_a) - 1 columns between two STRONG surfaces, WEAK junctions at both ends.

    Profile line i runs from rail_a[i] to rail_b[i]; across gives the inner
    points of every profile line as offsets from rail_a[i] (a strip of
    len(across) + 1 segments; default: one segment). The strip's faces wind
    rail A -> rail B like (+x, +y) in the plane. One STRONG quad row lies
    beyond each rail and one WEAK quad column beyond each end; every strip
    boundary edge is a seam. beyond_a gives the far side of the row beyond
    rail A (default: rail A mirrored over its first profile segment). Only
    the reading whose ends lie on the WEAK junctions fits the marks.
    end_a_rise lifts each end A quad's centre along Z, leaving its boundary intact.
    """

    columns = len(rail_a) - 1
    inner = across or []
    rows = len(inner) + 1

    def add(a, b, s=1.0):
        return tuple(x + s * y for x, y in zip(a, b))

    positions: dict[str, tuple[float, float, float]] = {}
    for i in range(columns + 1):
        line = [rail_a[i]] + [add(rail_a[i], offset) for offset in inner] + [rail_b[i]]
        for r, point in enumerate(line):
            positions[f"p{i}_{r}"] = point
        positions[f"oa{i}"] = beyond_a[i] if beyond_a else add(rail_a[i], add(rail_a[i], line[1], -1.0))
        positions[f"ob{i}"] = add(rail_b[i], add(rail_b[i], line[-2], -1.0))
    for r in range(rows + 1):
        positions[f"ea{r}"] = add(positions[f"p0_{r}"], add(positions[f"p0_{r}"], positions[f"p1_{r}"], -1.0))
        last, before = positions[f"p{columns}_{r}"], positions[f"p{columns - 1}_{r}"]
        positions[f"eb{r}"] = add(last, add(last, before, -1.0))
    faces = []
    strengths: dict[int, SourceFaceStrength] = {}
    seams = []
    for i in range(columns):
        for r in range(rows):
            strengths[len(faces)] = MEDIUM
            faces.append((f"p{i}_{r}", f"p{i + 1}_{r}", f"p{i + 1}_{r + 1}", f"p{i}_{r + 1}"))
        strengths[len(faces)] = STRONG
        faces.append((f"oa{i}", f"oa{i + 1}", f"p{i + 1}_0", f"p{i}_0"))
        strengths[len(faces)] = STRONG
        faces.append((f"p{i}_{rows}", f"p{i + 1}_{rows}", f"ob{i + 1}", f"ob{i}"))
        seams += [(f"p{i}_0", f"p{i + 1}_0"), (f"p{i}_{rows}", f"p{i + 1}_{rows}")]
    for r in range(rows):
        end = (f"ea{r}", f"p0_{r}", f"p0_{r + 1}", f"ea{r + 1}")
        if end_a_rise:
            centre = f"ea_centre_{r}"
            point = tuple(sum(positions[v][i] for v in end) / 4 for i in range(3))
            positions[centre] = add(point, (0.0, 0.0, end_a_rise))
            for a, b in zip(end, end[1:] + end[:1]):
                strengths[len(faces)] = WEAK
                faces.append((a, b, centre))
        else:
            strengths[len(faces)] = WEAK
            faces.append(end)
        strengths[len(faces)] = WEAK
        faces.append((f"p{columns}_{r}", f"eb{r}", f"eb{r + 1}", f"p{columns}_{r + 1}"))
        seams += [(f"p0_{r}", f"p0_{r + 1}"), (f"p{columns}_{r}", f"p{columns}_{r + 1}")]
    return _mesh("marked_ladder_strip", positions, faces, tuple(seams), strengths)


def make_marked_cut_ring_source(sides: int = 12) -> SourceMeshSnapshot:
    """A flat MEDIUM ring between two STRONG rings, cut across by one seam.

    Rings of radius 0.5, 1.0, 1.1 and 1.6 with sides vertices each; the
    middle ring (1.0 to 1.1) is marked MEDIUM, the others STRONG. Both its
    circles are seams, and so is the edge r1_0 - r2_0: the strip's two ends
    are one SEAM_SELF Chain, so each end vertex has two occurrences.
    """

    radii = (0.5, 1.0, 1.1, 1.6)
    positions = {
        f"r{k}_{i}": (r * math.cos(2.0 * math.pi * i / sides), r * math.sin(2.0 * math.pi * i / sides), 0.0)
        for k, r in enumerate(radii) for i in range(sides)
    }
    faces = []
    strengths: dict[int, SourceFaceStrength] = {}
    seams = []
    for k in range(3):
        for i in range(sides):
            j = (i + 1) % sides
            strengths[len(faces)] = MEDIUM if k == 1 else STRONG
            faces.append((f"r{k}_{i}", f"r{k}_{j}", f"r{k + 1}_{j}", f"r{k + 1}_{i}"))
    for i in range(sides):
        j = (i + 1) % sides
        seams += [(f"r1_{i}", f"r1_{j}"), (f"r2_{i}", f"r2_{j}")]
    seams.append(("r1_0", "r2_0"))
    return _mesh("marked_cut_ring", positions, faces, tuple(seams), strengths)
