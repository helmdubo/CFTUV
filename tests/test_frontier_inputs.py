from types import SimpleNamespace

import pytest
from mathutils import Vector

from cftuv.analysis_derived import _build_band_cap_path_groups
from cftuv.frontier_eval import _cf_preview_frame_dual_anchor_rectification
from cftuv.model import BoundaryChain, BoundaryLoop, FrameRole, PatchGraph, PatchNode, PlacementSourceKind
from cftuv.solve_records import ChainAnchor


def test_band_caps_follow_loop_order_and_cannot_share_a_side_endpoint():
    assert _build_band_cap_path_groups(6, (4, 1)) == ((5, 0), (2, 3))
    assert _build_band_cap_path_groups(6, (1, 4)) == ((2, 3), (5, 0))
    assert _build_band_cap_path_groups(6, (0, 5)) == ()
    assert _build_band_cap_path_groups(4, (2, 2)) == ()


@pytest.mark.parametrize(
    "placed_end_role, cross_patch, expected_uv",
    [
        (FrameRole.FREE, False, ((0, 0), (3, 0))),  # Equal support keeps the start.
        (FrameRole.V_FRAME, False, ((0, 2), (3, 2))),
        (FrameRole.V_FRAME, True, ((0, 0), (3, 2))),
    ],
)
def test_frame_preview_respects_placed_roles_and_leaves_cross_patch_anchors_alone(
    placed_end_role, cross_patch, expected_uv
):
    graph = PatchGraph()
    chain = BoundaryChain(frame_role=FrameRole.H_FRAME)
    loop = BoundaryLoop(chains=[BoundaryChain(), chain, BoundaryChain()])
    graph.add_node(PatchNode(0, [0], boundary_loops=[loop]))
    start = ChainAnchor(Vector((0, 0)), (0, 0, 0), 0)
    kind = PlacementSourceKind.CROSS_PATCH if cross_patch else PlacementSourceKind.SAME_PATCH
    end = ChainAnchor(Vector((3, 2)), (1 if cross_patch else 0, 0, 2), 0, kind)
    placed = {end.source_ref: SimpleNamespace(frame_role=placed_end_role)}
    policy = SimpleNamespace(resolve_target_span=lambda *args, **kwargs: 3.0)
    result = _cf_preview_frame_dual_anchor_rectification(
        (0, 0, 1), chain, start, end, graph, placed, policy
    )
    assert (tuple(result.start_anchor.uv), tuple(result.end_anchor.uv)) == expected_uv
