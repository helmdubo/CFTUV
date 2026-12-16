"""
Layer: tests

Rules:
- Check continuation by source edges, independently of run numbering and winding.
- Prove that local evidence cannot turn a whole border into an axis.
"""

from dataclasses import replace
from math import cos, radians, sin

import pytest

from scaffold_core.layer_3_relations import patch_chain_shape
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.strip_patches import _mesh


def _panels(seam, reverse=False):
    q = radians(40)
    if seam == "be":
        points = dict(a=(-2, 0), b=(0, 0), c=(2, 0), d=(2, 3), e=(0, 3),
                      f=(-2-sin(q), 3), g=(-2, 1), h=(-2-sin(q), 1+cos(q)))
        sides = ("abefhg", "bcde")
    else:
        points = dict(a=(-2, 0), b=(0, 0), c=(2, 0), d=(2, 3), e=(0, 3),
                      f=(-2-cos(q), 3), g=(-2-cos(q), sin(q)), h=(0, -1), i=(2, -1))
        sides = ("abcdefg", "cbhi")
    faces = {name: tuple(order[::-1] if reverse else order)
             for name, order in zip(("left", "right"), sides)}
    return _mesh("two", {k: (x, y, 0.) for k, (x, y) in points.items()}, faces, (seam,))


def _edges(topo, spine, ribs=False):
    return sorted(str(topo.chains[use.chain_id].source_edge_ids[i])
                  for use, part in spine.portions(ribs)
                  for i in (part.segment_indices if part else range(len(topo.chains[use.chain_id].source_edge_ids))))


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("seam", ["be", "bc"])
def test_compound_spines_and_local_ribs_keep_physical_witnesses(monkeypatch, seam, reverse):
    src = _panels(seam, reverse)
    signatures = []
    for degrees in (38, 42, 46):
        monkeypatch.setattr(patch_chain_shape, "SURFACE_CORNER_MIN_TURN", radians(degrees))
        ctx = run_pass_1_relations(run_pass_0(src))
        graph = inspect_chain_structure(ctx)
        topo = ctx.topology_snapshot
        paths = [s for s in graph.spines if len(s.uses) > 1]
        assert len(paths) == 2
        assert all(s.straighten_candidate and s.plane.status == "COLLINEAR" for s in paths)
        by_edges = {tuple(_edges(topo, s)): _edges(topo, s, True) for s in paths}
        if seam == "be":
            assert by_edges == {
                ("e_a_b", "e_b_c"): ["e_a_g", "e_b_e", "e_b_e", "e_c_d"],
                ("e_d_e", "e_e_f"): ["e_b_e", "e_b_e", "e_c_d", "e_f_h"],
            }
        else:
            assert by_edges["e_a_b", "e_b_c"] == ["e_c_d"]
        ids = set()
        for spine in paths:
            for ribs, role in ((False, "Spine"), (True, "Rib")):
                for use, part in spine.portions(ribs):
                    if part:
                        assert part.one_sided and part.endpoints and part.terminal_edges
                        assert (part.key, role) in graph.span_roles[use.id]
                        ids.add((use.id, role, part.key))
        signatures.append((topo, by_edges, ids))
    assert signatures[0] == signatures[1] == signatures[2]


@pytest.mark.parametrize("copies", [0, 2])
def test_missing_or_duplicate_crossing_cannot_certify_a_local_continuation(copies):
    ctx = run_pass_1_relations(run_pass_0(_panels("bc")))
    graph = inspect_chain_structure(ctx)
    link, = (l for l in graph.links if l.local and l.semantic_status == "CONTINUES"
             and l.crossing.kind == "IN_PATCH_GEODESIC")
    rel = ctx.relation_snapshot
    families = tuple(replace(f, crossing_records=tuple(
        c for c in f.crossing_records for _ in range(copies if c is link.crossing else 1)))
        for f in rel.connected_direction_families)
    changed = replace(ctx, relation_snapshot=replace(rel, connected_direction_families=families))
    paths = inspect_chain_structure(changed).spines
    assert [_edges(ctx.topology_snapshot, s) for s in paths if len(s.uses) > 1] == [["e_c_d", "e_c_i"]]


def test_features_and_solver_do_not_classify_from_a_parent_chain_hint():
    import ast
    from pathlib import Path

    core = Path(__file__).resolve().parents[1]
    readers = set()
    for layer in ("layer_4_features", "layer_5_runtime", "pipeline"):
        for path in (core / layer).rglob("*.py"):
            tree = ast.parse(path.read_text(encoding="utf-8"))
            if any(isinstance(node, ast.Attribute) and node.attr == "shape_hint" for node in ast.walk(tree)):
                readers.add(path.relative_to(core).as_posix())
    assert readers <= {"pipeline/inspection.py"}  # Raw evidence shown in the inspector.


def test_graph_keeps_local_contacts_separate_from_end_to_end_springs():
    from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
    from scaffold_core.pipeline.passes import run_pass_2_features
    from scaffold_core.pipeline.uv_graph import build_uv_graph

    ctx = run_pass_2_features(run_pass_1_relations(run_pass_0(_panels("be"))))
    graph = build_uv_graph(ctx, None, run_skeleton_solve(ctx))
    rows = [node["attrs"] for node in graph["nodes"] if node["kind"] == "pChain"]
    # The 40 degree kink is a free slot between two local ribs.
    border, = (row for row in rows if "e_g_h" in row["source_edge_ids"])
    assert not border["structure_roles"]
    roles = {border["source_edge_ids"][i]: part["role"]
             for part in border["structure_intervals"] for i in part["segments"]}
    assert roles == {"e_a_b": "Spine", "e_e_f": "Spine", "e_a_g": "Rib", "e_f_h": "Rib"}
    assert len(rows) == 4 and all(row["turn_to_next_intervals"] for row in rows)
    across = [node["attrs"] for node in graph["nodes"] if node["kind"] == "Relation"
              and node["attrs"].get("status") == "CONTINUES"]
    assert len(across) == 2 and all(r["before_span"] and r["after_span"] for r in across)
