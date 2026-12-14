"""Exercise pChain captions with Blender's projection, OBB, fonts and occlusion."""

from math import atan2, isclose, pi
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT.parent / "SCAFFOLD")]
from cftuv import scaffold_overlay_labels as labels  # noqa: E402


def _check():
    for points in ([(0, 0), (4, 2)], [(4, 2), (0, 0)]):
        x, y, angle = labels.placement(points)
        assert isclose(x, 2) and isclose(y, 1) and isclose(angle, atan2(2, 4))
    box = [(0, 0), (4, 2), (3, 4), (-1, 2)]
    for points in (box, box[::-1]):
        result = labels.placement(points)
        assert all(abs(a - b) < 1e-5 for a, b in zip(result, (1.5, 2, atan2(2, 4))))
    assert labels.placement([(0, 0)] * 2) is None
    arc = [(-5, 0), (0, 2), (5, 0)]
    assert all(abs(v - want) < 1e-5 for v, want in zip(labels.placement(arc), (0, 1, 0)))
    m = Matrix.Identity(4)
    line = [Vector((-2, 0, 0)), Vector((2, 0, 0))]
    assert labels._project_segments(m, line, 300, 200) == [(0, 100), (300, 100)]
    assert not labels._project_segments(m, [p + Vector((0, 0, 2)) for p in line], 300, 200)
    region = SimpleNamespace(width=600, height=400)
    rv = SimpleNamespace(view_matrix=m, perspective_matrix=m, is_perspective=False)
    ctx = SimpleNamespace(region=region, region_data=rv, preferences=bpy.context.preferences)
    obj = SimpleNamespace(matrix_world=m)
    items = [("3P16C", line, {"pChains", "Spines"}), ("5P2C", line, {"pChains", "Openings"})]
    surface = BVHTree.FromPolygons([(-1,-1,.4), (1,-1,.4), (0,1,.4)], [(0,1,2)]), .0001
    for hidden, mask, expected in [
        (set(), None, ["3P16C", "5P2C"]),
        ({"pChains", "Openings"}, None, ["3P16C"]),
        ({"pChains", "Spines"}, None, ["5P2C"]),
        ({"pChains", "Spines", "Openings"}, None, []),
        (set(), surface, []),
    ]:
        with patch.object(labels.blf, "draw") as draw:
            labels.draw(ctx, obj, items, hidden, mask)
            assert [call.args[1] for call in draw.call_args_list] == expected
    occupied = set()
    positions = [labels._origin((240, 100, pi / 3), (45, 9), region, occupied) for _ in range(8)]
    assert None in positions
    kept = [p for p in positions if p is not None]
    assert len(kept) == len(set(kept)) >= 2


if __name__ == "__main__":
    _check()
    print("SCAFFOLD_OVERLAY_LABELS_OK")
