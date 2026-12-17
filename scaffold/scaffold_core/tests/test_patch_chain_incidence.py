"""
Layer: tests

Rules:
- Layer 3 chain-incidence index tests only.
- Tests may import Scaffold Core but must not define production logic.
"""

from __future__ import annotations

import ast
from pathlib import Path

from scaffold_core.layer_1_topology.build import build_topology_snapshot
from scaffold_core.layer_1_topology.queries import patch_chains_for_chain
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.tests.fixtures.closed_shared_loop import make_closed_shared_boundary_loop_source
from scaffold_core.tests.fixtures.l_shape import make_two_quad_l_source_with_seam_on_shared_edge
from scaffold_core.tests.fixtures.non_manifold import make_non_manifold_chain_model
from scaffold_core.tests.fixtures.single_patch import make_single_quad_source


ROOT = Path(__file__).resolve().parents[1]
PATCH_CHAIN_INCIDENCE_MODULE = ROOT / "layer_3_relations" / "patch_chain_incidence.py"
FORBIDDEN_TOKENS = frozenset({
    "H_FRAME",
    "V_FRAME",
    "WALL",
    "FLOOR",
    "SLOPE",
    "AlignmentClass",
    "PatchAxes",
    "WorldOrientation",
    "ChainContinuationRelation",
    "Feature",
    "Runtime",
    "UV",
    "Solve",
})


def test_chain_incidence_index_preserves_scan_query_order_and_content() -> None:
    topologies = (
        build_topology_snapshot(make_single_quad_source()),
        build_topology_snapshot(make_two_quad_l_source_with_seam_on_shared_edge()),
        build_topology_snapshot(make_closed_shared_boundary_loop_source()),
        make_non_manifold_chain_model(),
    )
    for topology in topologies:
        incidence_index = build_chain_patch_chain_incidence_index(topology)

        assert set(incidence_index) == set(topology.chains)
        for chain_id in topology.chains:
            scanned_uses = patch_chains_for_chain(topology, chain_id)
            indexed_uses = incidence_index[chain_id]

            assert [use.id for use in indexed_uses] == [use.id for use in scanned_uses]


def test_chain_incidence_index_covers_shared_chain_use_pairs() -> None:
    topology = build_topology_snapshot(make_two_quad_l_source_with_seam_on_shared_edge())
    incidence_index = build_chain_patch_chain_incidence_index(topology)

    shared_use_pairs = [uses for uses in incidence_index.values() if len(uses) == 2]

    assert shared_use_pairs
    for uses in shared_use_pairs:
        assert uses[0].chain_id == uses[1].chain_id
        assert uses[0].id != uses[1].id


def test_patch_chain_incidence_queries_do_not_introduce_deferred_semantic_terms() -> None:
    tree = ast.parse(PATCH_CHAIN_INCIDENCE_MODULE.read_text(encoding="utf-8"))
    identifiers: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            identifiers.add(node.id)
        elif isinstance(node, ast.Attribute):
            identifiers.add(node.attr)
        elif isinstance(node, (ast.ClassDef, ast.FunctionDef, ast.AsyncFunctionDef)):
            identifiers.add(node.name)
        elif isinstance(node, ast.arg):
            identifiers.add(node.arg)
        elif isinstance(node, ast.alias):
            identifiers.add(node.name.split(".")[-1])
            if node.asname:
                identifiers.add(node.asname)

    assert not identifiers & FORBIDDEN_TOKENS
