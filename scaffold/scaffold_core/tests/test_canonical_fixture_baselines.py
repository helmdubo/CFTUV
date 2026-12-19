"""
Layer: tests

Rules:
- Canonical production-shape fixture baselines only.
- Tests may import Scaffold Core but must not define production logic.
- The lines of these meshes are tested in test_mesh_lines.
"""

from __future__ import annotations

from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.beveled_wall_corner import (
    make_beveled_wall_corner_source,
    make_rounded_wall_corner_two_segment_source,
)
from scaffold_core.tests.fixtures.cylinder_tube import (
    make_cylinder_tube_without_caps_with_two_seams_source,
)
from scaffold_core.tests.fixtures.detached_parallel_walls import (
    make_detached_parallel_walls_source,
)
from scaffold_core.tests.fixtures.l_corridor_tunnel import (
    make_l_corridor_tunnel_seamed_folds_source,
    make_l_corridor_tunnel_single_patch_source,
)
from scaffold_core.tests.fixtures.tube_with_cap import make_tube_with_cap_source


def _run(source) -> PipelineContext:
    return run_pass_1_relations(run_pass_0(source))


def _assert_run_endpoint_junction_count(relation_snapshot, expected: int) -> None:
    assert len(relation_snapshot.run_endpoint_junctions) == expected


def test_detached_parallel_walls_share_no_topology() -> None:
    context = _run(make_detached_parallel_walls_source())
    topology = context.topology_snapshot
    relations = context.relation_snapshot

    assert len(topology.shells) == 2
    assert len(topology.patches) == 2
    assert len(relations.patch_adjacencies) == 0
    _assert_run_endpoint_junction_count(relations, 8)


def test_beveled_wall_corner_baseline_topology() -> None:
    context = _run(make_beveled_wall_corner_source())
    topology = context.topology_snapshot
    relations = context.relation_snapshot

    assert len(topology.shells) == 1
    assert len(topology.patches) == 3
    assert len(relations.patch_adjacencies) == 2
    _assert_run_endpoint_junction_count(relations, 8)


def test_rounded_wall_corner_matches_single_chamfer_baseline() -> None:
    context = _run(make_rounded_wall_corner_two_segment_source())
    topology = context.topology_snapshot
    relations = context.relation_snapshot

    assert len(topology.patches) == 3
    assert len(relations.patch_adjacencies) == 2
    # I5 curved-run policy: the rounded strip's turning border chains now
    # split per segment, adding the two mid-strip run corners (8 -> 10).
    _assert_run_endpoint_junction_count(relations, 10)


def test_l_corridor_tunnel_single_patch_coalesces_one_border_chain() -> None:
    context = _run(make_l_corridor_tunnel_single_patch_source())
    topology = context.topology_snapshot
    relations = context.relation_snapshot

    assert len(topology.patches) == 1
    assert len(topology.chains) == 1
    assert len(topology.patch_chains) == 1
    _assert_run_endpoint_junction_count(relations, 8)


def test_l_corridor_tunnel_seamed_folds_baseline_topology() -> None:
    context = _run(make_l_corridor_tunnel_seamed_folds_source())
    topology = context.topology_snapshot
    relations = context.relation_snapshot

    assert len(topology.patches) == 3
    assert len(relations.patch_adjacencies) == 2
    _assert_run_endpoint_junction_count(relations, 8)


def test_tube_with_cap_baseline_topology() -> None:
    context = _run(make_tube_with_cap_source())
    topology = context.topology_snapshot
    relations = context.relation_snapshot

    assert len(topology.shells) == 1
    assert len(topology.patches) == 2
    assert len(relations.patch_adjacencies) == 1
    _assert_run_endpoint_junction_count(relations, 8)

    seam_self_codes = tuple(
        diagnostic
        for diagnostic in context.diagnostics.diagnostics
        if diagnostic.code == "TOPOLOGY_CHAIN_SEAM_SELF"
    )
    assert len(seam_self_codes) == 1


def test_tube_with_two_seams_baseline_topology() -> None:
    context = _run(make_cylinder_tube_without_caps_with_two_seams_source())
    assert len(context.topology_snapshot.patches) == 2
    # I5 curved-run policy: each 90-degree ring half splits at its mid vertex, adding four run corners (4 -> 8).
    _assert_run_endpoint_junction_count(context.relation_snapshot, 8)
