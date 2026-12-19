"""No proportion of a mesh says which side is up: only a given axis classes its patches."""
from itertools import pairwise

import pytest

from scaffold_core.pipeline import passes
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.user_filters.model import FilterOptions


def _box(x, y, z, axis=None):
    points = dict(zip("01234567", ((0,0,0),(x,0,0),(x,y,0),(0,y,0),(0,0,z),(x,0,z),(x,y,z),(0,y,z))))
    faces = [tuple(loop) for loop in ("0154","1265","2376","3047","0321","4567")]
    src = _mesh("box",points,faces,[edge for face in faces for edge in pairwise(face+face[:1])])
    ctx = passes.run_pass_2_features(passes.run_pass_1_relations(passes.run_pass_0(src)))
    return passes.run_pass_3_filters(ctx,FilterOptions(world_up=axis))


@pytest.mark.parametrize("dims", [(12,10,4),(20,4,3),(10,8,6),(3,4,20)])
def test_caps_require_a_semantic_reference_when_three_coherent_belts_compete(dims):
    auto = _box(*dims).filter_snapshot
    assert not auto.directives and auto.diagnostics[0].code=="FILTER_AXIS_AMBIGUOUS"
    ctx = _box(*dims,axis=(0.,0.,1.))
    kinds = {ctx.topology_snapshot.patches[c.patch_id].source_face_ids[0]:c.patch_class.value
             for c in ctx.filter_snapshot.patch_classes}
    assert [kinds[f"f{i}"] for i in range(6)] == ["VERTICAL"]*4+["HORIZONTAL"]*2


@pytest.mark.parametrize("middle", [True, False])
def test_a_coplanar_wall_subdivision_cannot_identify_a_roof(middle):
    points = {str(i): xyz for i, xyz in enumerate((
        (0, 0, 0), (12, 0, 0), (12, 10, 0), (0, 10, 0),
        (0, 0, 4), (12, 0, 4), (12, 10, 4), (0, 10, 4), (6, 0, 0), (6, 0, 4)))}
    faces = [tuple(x) for x in ("0894", "8159", "1265", "2376", "3047", "03218", "49567")]
    seams = [e for face in faces for e in pairwise(face + face[:1]) if middle or set(e) != {"8", "9"}]
    src = _mesh("hall", points, faces, seams)
    ctx = passes.run_pass_2_features(passes.run_pass_1_relations(passes.run_pass_0(src)))
    fs = passes.run_pass_3_filters(ctx, FilterOptions()).filter_snapshot
    assert not fs.directives and fs.diagnostics[0].code == "FILTER_AXIS_AMBIGUOUS"
