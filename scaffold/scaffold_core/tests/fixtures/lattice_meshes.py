"""
Layer: tests fixtures

Rules:
- Synthetic meshes for the lattice of G0 DD-56 (slice LAT-2): a box corner in
  one patch, in two or in three, a flat wall cut by straight or bent seams, a
  window reveal, the floor and wall of an L fold, a flat slab with a hole
  turned in its plane, a slab whose hole is turned against its outline, a saddle, a flat band turning
  in small steps.
- Built with the strip_patches mesh helper (edges e_<low>_<high>, seams named by their two vertices).
- Fixtures build small explicit source data.
- No production logic here.
"""

from __future__ import annotations

from math import cos, radians, sin

from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.tests.fixtures.strip_patches import _mesh


def make_box_corner_source(x: float = 1.0, y: float = 2.0, z: float = 3.0, *,
                           seams: bool | tuple[str, ...] = True) -> SourceMeshSnapshot:
    """Three faces of a box at its corner 0, normals out of the box (a convex corner).

    Face X lies in z = 0 (0, c, b, a), face Y in x = 0 (0, e, d, c), face Z in
    y = 0 (0, a, f, e). seams=True cuts the three edges at 0 (0-a, 0-c, 0-e):
    three patches meeting at a node with an angle defect of 90 degrees.
    seams=False leaves one patch whose outline turns at b, d and f only. A
    tuple names the far ends of the edges cut: ("a", "c") cuts X from one
    patch of Y and Z, the Chain c-0-a bent at 0; ("a",) is a slit ending at 0.
    """
    points = {"0": (0., 0., 0.), "a": (x, 0., 0.), "b": (x, y, 0.), "c": (0., y, 0.),
              "d": (0., y, z), "e": (0., 0., z), "f": (x, 0., z)}
    faces = {"X": ("0", "c", "b", "a"), "Y": ("0", "e", "d", "c"), "Z": ("0", "a", "f", "e")}
    ends = ("a", "c", "e") if seams is True else () if seams is False else seams
    return _mesh("box_corner", points, faces, seam_edges=[("0", end) for end in ends])


def make_seamed_flat_wall_source(columns: int = 3, rows: int = 2) -> SourceMeshSnapshot:
    """A flat wall of unit quads in x, z cut by a seam along every inner grid line: one patch per quad."""
    points = {f"{i}_{j}": (float(i), 0., float(j)) for i in range(columns + 1) for j in range(rows + 1)}
    faces = {f"q{i}_{j}": (f"{i}_{j}", f"{i + 1}_{j}", f"{i + 1}_{j + 1}", f"{i}_{j + 1}")
             for j in range(rows) for i in range(columns)}
    seams = [(f"{i}_{j}", f"{i}_{j + 1}") for i in range(1, columns) for j in range(rows)]
    seams += [(f"{i}_{j}", f"{i + 1}_{j}") for j in range(1, rows) for i in range(columns)]
    return _mesh("seamed_wall", points, faces, seam_edges=seams)


def make_window_reveal_source(depth: float = 0.3, corner_seams: bool = True) -> SourceMeshSnapshot:
    """A 3 x 3 m wall in the plane y = 0 (normal -y) with a 1 x 1 m window in its middle, and its reveal.

    The four reveal faces run from the window rim back to y = depth. Seams on
    the rim and on the four reveal corners make the wall and each reveal face
    a patch; corner_seams=False keeps the reveal one patch, its rim one closed
    Chain. At a rim corner the wall turns by 270 degrees and two reveal faces
    by 90 each: the angle defect is -90 degrees.
    """
    grid = (0., 1., 2., 3.)
    points = {f"w{i}{k}": (grid[i], 0., grid[k]) for i in range(4) for k in range(4)}
    points.update({f"r{i}{k}": (grid[i], depth, grid[k]) for i in (1, 2) for k in (1, 2)})
    faces = {f"W{i}{k}": (f"w{i}{k}", f"w{i + 1}{k}", f"w{i + 1}{k + 1}", f"w{i}{k + 1}")
             for i in range(3) for k in range(3) if (i, k) != (1, 1)}
    faces.update({
        "Rbottom": ("w11", "w21", "r21", "r11"),
        "Rright": ("w21", "w22", "r22", "r21"),
        "Rtop": ("w22", "w12", "r12", "r22"),
        "Rleft": ("w12", "w11", "r11", "r12"),
    })
    rim = [("w11", "w21"), ("w21", "w22"), ("w22", "w12"), ("w12", "w11")]
    corners = [(f"w{i}{k}", f"r{i}{k}") for i in (1, 2) for k in (1, 2)] if corner_seams else []
    return _mesh("window_reveal", points, faces, seam_edges=rim + corners)


def make_l_fold_source() -> SourceMeshSnapshot:
    """A 4 x 1 floor F and a 4 x 6 wall W standing on its edge a-b, a seam on the hinge (two patches)."""
    points = {"a": (0., 0., 0.), "b": (4., 0., 0.), "c": (4., 1., 0.), "d": (0., 1., 0.),
              "e": (4., 0., 6.), "f": (0., 0., 6.)}
    return _mesh("l_fold", points, {"F": ("a", "b", "c", "d"), "W": ("b", "a", "f", "e")}, seam_edges=[("a", "b")])


def make_slab_with_hole_source(degrees: float = 0.0) -> SourceMeshSnapshot:
    """A flat 3 x 3 slab with its middle cell missing (two loops of one patch), turned in its plane."""
    turn = radians(degrees)

    def placed(x, y):
        return (x * cos(turn) - y * sin(turn), x * sin(turn) + y * cos(turn), 0.)

    points = {f"g{x}{y}": placed(float(x), float(y)) for x in range(4) for y in range(4)}
    faces = {f"f{x}{y}": (f"g{x}{y}", f"g{x + 1}{y}", f"g{x + 1}{y + 1}", f"g{x}{y + 1}")
             for x in range(3) for y in range(3) if (x, y) != (1, 1)}
    return _mesh("slab_with_hole", points, faces)


def make_bent_seam_wall_source() -> SourceMeshSnapshot:
    """A flat 4 x 2 wall of unit quads in x, z cut into three patches by bent seams (a T and a jog).

    A = q0_0, q1_0, q0_1 (an L), B = q1_1, q2_1 and C = q2_0, q3_0, q3_1. The
    seam A|B bends at 1_1 and the seam B|C at 3_1; A|C is straight.
    """
    points = {f"{i}_{j}": (float(i), 0., float(j)) for i in range(5) for j in range(3)}
    faces = {f"q{i}_{j}": (f"{i}_{j}", f"{i + 1}_{j}", f"{i + 1}_{j + 1}", f"{i}_{j + 1}")
             for i in range(4) for j in range(2)}
    seams = [("1_1", "2_1"), ("1_1", "1_2"), ("2_0", "2_1"), ("2_1", "3_1"), ("3_1", "3_2")]
    return _mesh("bent_seam_wall", points, faces, seam_edges=seams)


def make_turned_hole_slab_source(hole_degrees: float = 4.0, far_quad: tuple[float, str] | None = None
                                 ) -> SourceMeshSnapshot:
    """A flat 3 x 3 slab with a 1 x 1 hole turned by hole_degrees against its outline: four quads, one patch.

    far_quad=(degrees, name) adds a unit quad turned by degrees 10 m away, its own patch.
    """
    def turned(point, degrees):
        t = radians(degrees)
        return (point[0] * cos(t) - point[1] * sin(t), point[0] * sin(t) + point[1] * cos(t), 0.)

    outer = ((-1.5, -1.5), (1.5, -1.5), (1.5, 1.5), (-1.5, 1.5))
    inner = ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))
    points = {f"o{i}": turned(p, 0.) for i, p in enumerate(outer)}
    points.update({f"i{i}": turned(p, hole_degrees) for i, p in enumerate(inner)})
    faces = {f"f{i}": (f"o{i}", f"o{(i + 1) % 4}", f"i{(i + 1) % 4}", f"i{i}") for i in range(4)}
    if far_quad is not None:
        degrees, name = far_quad
        points.update({f"z{i}": (10. + x, y, 0.) for i, (x, y, _) in enumerate(
            turned(p, degrees) for p in ((0., 0.), (1., 0.), (1., 1.), (0., 1.)))})
        faces[name] = ("z0", "z1", "z2", "z3")
    return _mesh("turned_hole_slab", points, faces)


def make_saddle_source(amplitude: float = 0.3) -> SourceMeshSnapshot:
    """Four quads of z = amplitude (x^2 - y^2) on [-1, 1]^2 cut by seams along x = 0 and y = 0.

    The node g1_1 at the middle has a negative angle defect; no corner there is right.
    """
    points = {f"g{i}_{j}": (i - 1., j - 1., amplitude * ((i - 1.) ** 2 - (j - 1.) ** 2))
              for i in range(3) for j in range(3)}
    faces = {f"q{i}_{j}": (f"g{i}_{j}", f"g{i + 1}_{j}", f"g{i + 1}_{j + 1}", f"g{i}_{j + 1}")
             for i in range(2) for j in range(2)}
    seams = [("g1_0", "g1_1"), ("g1_1", "g1_2"), ("g0_1", "g1_1"), ("g1_1", "g2_1")]
    return _mesh("saddle", points, faces, seam_edges=seams)


def make_arc_band_source(turn: float = 90.0, step: float = 3.0) -> SourceMeshSnapshot:
    """A flat band between radii 1 and 2 in z = 0 turning through turn degrees in quads of step degrees: one patch.

    Its two arcs are lines of runs step degrees apart (surface curves); its two radial ends are lines turn
    degrees apart.
    """
    count = round(turn / step)
    points = {}
    for k in range(count + 1):
        t = radians(step * k)
        points[f"i{k}"], points[f"o{k}"] = (cos(t), sin(t), 0.), (2. * cos(t), 2. * sin(t), 0.)
    faces = {f"q{k}": (f"i{k}", f"o{k}", f"o{k + 1}", f"i{k + 1}") for k in range(count)}
    return _mesh("arc_band", points, faces)


def make_turned_holes_row_source(step: float = 3.0, count: int = 8) -> SourceMeshSnapshot:
    """A flat slab of count 3 x 3 frames in a row, each with a 1 x 1 hole turned by step degrees more than the
    one before it (the first not turned): one patch whose outline is 3 * count by 3.

    Each hole's sides are straight lines of their own; the holes turn through an arc of directions.
    """
    def turned(x, y, degrees):
        t = radians(degrees)
        return x * cos(t) - y * sin(t), x * sin(t) + y * cos(t)

    points = {f"c{k}_{j}": (3. * k, 3. * j, 0.) for k in range(count + 1) for j in range(2)}
    faces = {}
    for k in range(count):
        outer = (f"c{k}_0", f"c{k + 1}_0", f"c{k + 1}_1", f"c{k}_1")
        inner = tuple(f"h{k}_{j}" for j in range(4))
        for name, (x, y) in zip(inner, ((-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5))):
            dx, dy = turned(x, y, step * k)
            points[name] = (3. * k + 1.5 + dx, 1.5 + dy, 0.)
        for j in range(4):
            faces[f"f{k}_{j}"] = (outer[j], outer[(j + 1) % 4], inner[(j + 1) % 4], inner[j])
    return _mesh("turned_holes_row", points, faces)
