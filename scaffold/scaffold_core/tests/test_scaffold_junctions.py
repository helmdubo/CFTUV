"""
Layer: tests

Rules:
- The junction kinds of ScaffoldNodes are a report query (pipeline.inspection.scaffold_junctions, LAT-5): SELF_SEAM
  by the Layer 1 query self_seam_kinds, CROSS_PATCH by the patches of the edges at a node. No Layer 3 record.
- Tests may import Scaffold Core but must not define production logic.
"""

from __future__ import annotations

import json

import pytest

from scaffold_core.pipeline.inspection import inspect_pipeline_context
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.closed_shared_loop import make_closed_shared_boundary_loop_source
from scaffold_core.tests.fixtures.cylinder_tube import (
    make_segmented_cylinder_tube_without_caps_with_one_seam_source,
)
from scaffold_core.tests.fixtures.graph_relations import reported_relations
from scaffold_core.tests.fixtures.l_shape import make_two_patch_source_with_two_edge_seam_run
from scaffold_core.tests.fixtures.single_patch import make_single_quad_source


# The policy names of the ScaffoldJunction records the query replaced, kept in the report (the evidence of a
# junction now names the query: source pipeline.inspection.scaffold_junctions, its rule as summary, no data).
POLICY = {"SELF_SEAM": "scaffold_junction_self_seam_v0", "CROSS_PATCH": "scaffold_junction_cross_patch_v0"}


@pytest.mark.parametrize("make,kinds,nodes,graph_edges,edges", [
    (make_segmented_cylinder_tube_without_caps_with_one_seam_source, ["SELF_SEAM", "SELF_SEAM"], 2, 4, 2),
    (make_two_patch_source_with_two_edge_seam_run, ["CROSS_PATCH", "CROSS_PATCH"], 2, 4, 4),
    (make_closed_shared_boundary_loop_source, ["CROSS_PATCH", "CROSS_PATCH"], 2, 2, 2),
    (make_single_quad_source, [], 1, 1, 0),
])
def test_junction_kinds_are_a_query_over_the_nodes_and_their_edges(make, kinds, nodes, graph_edges, edges):
    relations = reported_relations(run_pass_1_relations(run_pass_0(make())))
    junctions = relations.scaffold_junctions
    assert len(relations.scaffold_nodes) == nodes and len(relations.scaffold_edges) == graph_edges
    assert [j["kind"] for j in junctions] == kinds
    assert [j["id"] for j in junctions] == sorted(j["id"] for j in junctions)
    assert {j["scaffold_node_id"] for j in junctions} == ({n.id for n in relations.scaffold_nodes} if kinds else set())
    assert all(j["policy"] == POLICY[j["kind"]] for j in junctions)
    assert all(len(j["scaffold_edge_ids"]) == len(j["patch_chain_ids"]) == edges for j in junctions)
    for j in junctions:
        assert (j["matched_chain_id"] is not None) == (j["kind"] == "SELF_SEAM")
        assert (j["patch_id"] is not None) == (j["kind"] == "SELF_SEAM")
        assert len(j["patch_ids"]) == (1 if j["kind"] == "SELF_SEAM" else 2)


def test_inspection_json_includes_scaffold_junctions() -> None:
    context = run_pass_1_relations(
        run_pass_0(make_segmented_cylinder_tube_without_caps_with_one_seam_source())
    )

    report = inspect_pipeline_context(context, detail="full")

    json.dumps(report)
    relations = report["relations"]
    assert relations["scaffold_junction_count"] == 2
    assert len(relations["scaffold_junctions"]) == 2
    assert {junction["kind"] for junction in relations["scaffold_junctions"]} == {"SELF_SEAM"}
    assert all(junction["policy"] for junction in relations["scaffold_junctions"])
    assert all(junction["scaffold_node_id"] for junction in relations["scaffold_junctions"])
    assert all(junction["matched_chain_id"] for junction in relations["scaffold_junctions"])
    assert all(junction["patch_id"] for junction in relations["scaffold_junctions"])
    assert all(junction["chain_ids"] for junction in relations["scaffold_junctions"])
    assert all(junction["patch_ids"] for junction in relations["scaffold_junctions"])
    assert all(junction["loop_ids"] for junction in relations["scaffold_junctions"])
    assert all(len(junction["scaffold_edge_ids"]) == 2 for junction in relations["scaffold_junctions"])
    assert all(len(junction["patch_chain_ids"]) == 2 for junction in relations["scaffold_junctions"])


def test_inspection_json_includes_cross_patch_junctions() -> None:
    context = run_pass_1_relations(
        run_pass_0(make_two_patch_source_with_two_edge_seam_run())
    )

    report = inspect_pipeline_context(context, detail="full")

    json.dumps(report)
    relations = report["relations"]
    node_ids = {
        node["id"]
        for node in relations["scaffold_nodes"]
    }
    assert relations["scaffold_junction_count"] == 2
    assert {junction["kind"] for junction in relations["scaffold_junctions"]} == {"CROSS_PATCH"}
    assert all(junction["scaffold_node_id"] in node_ids for junction in relations["scaffold_junctions"])
    assert all(junction["matched_chain_id"] is None for junction in relations["scaffold_junctions"])
    assert all(junction["patch_id"] is None for junction in relations["scaffold_junctions"])
    assert all(len(junction["patch_ids"]) == 2 for junction in relations["scaffold_junctions"])
