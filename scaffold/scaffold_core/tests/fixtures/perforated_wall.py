"""
Layer: tests fixtures

Rules:
- Two planar returns share their entire end rails with a faceted quarter cylinder.
- Missing cells form real mesh borders, with no seam or mark on either window.
"""

from math import cos, pi, sin

from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.tests.fixtures.quad_ladders import _mesh


ROTATED_UP = (.36, -.48, .8)


def make_perforated_wall_source(
    *, triangulate=False, reverse=False, rotated=False, translated=False, twist=0., windows=2
) -> SourceMeshSnapshot:
    angles = (0, 8, 19, 34, 42, 51, 65, 78, 90)
    arc = [(4. * sin(a * pi / 180), 4. * (1. - cos(a * pi / 180))) for a in angles]
    profile = [(-2., 0.), *arc, (4., 7.)]
    points = {}
    for i, (x, y) in enumerate(profile):
        for j, z in enumerate((0., .8, 2.4, 3.)):
            p = (x + (twist if (i, j) == (3, 1) else 0.), y, z)
            if rotated:
                a, b, c = p
                p = (.8 * a - .48 * b + .36 * c, .6 * a + .64 * b - .48 * c, .6 * b + .8 * c)
            if translated:
                p = (p[0] + 128., p[1] - 72., p[2] + 20.)
            points[f"v{i}{j}"] = p

    faces = []
    for i in range(10):
        for j in range(3):
            if j == 1 and any(start <= i < start + 2 for start in (2, 6)[:windows]):
                continue
            a, b, c, d = f"v{i}{j}", f"v{i+1}{j}", f"v{i+1}{j+1}", f"v{i}{j+1}"
            if not triangulate and (i in (0, 9) or (i + j) % 3 == 0):
                faces.append((a, b, c, d))
            elif (i + j) % 2:
                faces.extend(((a, b, c), (a, c, d)))
            else:
                faces.extend(((a, b, d), (b, c, d)))
    seams = tuple((f"v{i}{j}", f"v{i}{j+1}") for i in (1, 9) for j in range(3))
    return _mesh("perforated wall", points, faces[::-1] if reverse else faces, seams)
