"""
Layer: tests

Rules:
- Replay actual contexts and solves. Check occurrence, verdict and constraint provenance separately.
- Navigation can cycle. Dependencies cannot.
"""

import json
from collections import Counter
from dataclasses import replace
from graphlib import TopologicalSorter
from math import pi

import pytest

from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline.inspection import inspect_pipeline_context
from scaffold_core.pipeline.chain_relations import patch_chain_roles
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.uv_graph import build_uv_graph, patch_chain_labels
from scaffold_core.tests import test_layer_5_quilt_ladders as ladders
from scaffold_core.tests.fixtures.closed_shared_loop import make_closed_shared_boundary_loop_source
from scaffold_core.tests.fixtures.cylinder_tube import make_segmented_cylinder_tube_without_caps_with_one_seam_source
from scaffold_core.tests.fixtures.planning import plan_belt_cut, plan_bevel_joins
from scaffold_core.tests.fixtures.run_corner_sheets import (
    _sheet, make_folded_cut_corner_source, make_folded_l_sheet_source, make_outline_face_source,
)
from scaffold_core.tests.test_belt_openings import _window
from scaffold_core.tests.test_bridged_corners import _context as _paired_corners
from scaffold_core.tests.test_bevel_joins import _cross, _curved_belt
from scaffold_core.tests.test_loop_sides import _window as _wall_with_hole
from scaffold_core.tests.test_uv_constraints import _released
from scaffold_core.tests.test_structural_rows import _notch
from scaffold_core.tests.test_surface_paths import _wall
from scaffold_core.user_filters.model import FilterOptions


def _check(graph, context, result):
    assert json.loads(json.dumps(graph, allow_nan=False)) == graph
    nodes = {n["id"]: n for n in graph["nodes"]}
    assert len(nodes) == len(graph["nodes"]) and graph["focus"] in nodes
    assert not any(n["kind"] == "Patch" for n in nodes.values())
    quilts = {q["id"] for q in graph["quilts"]}
    assert quilts == {i.id for i in result.assembly.islands}
    dag = TopologicalSorter()
    for key, n in nodes.items():
        dag.add(key)
        assert n["quilts"] and set(n["quilts"]) <= quilts
        assert all(r["id"] in nodes and r["role"] for r in n["refs"])
    for e in graph["edges"]:
        assert e["source"] in nodes and e["target"] in nodes and e["role"]
        dag.add(e["target"], e["source"])
    assert set(dag.static_order()) == nodes.keys()
    uses = [n["attrs"]["patch_chain_id"] for n in nodes.values() if n["kind"] == "pChain"]
    assert len(uses) == len(set(uses))
    assert set(uses) == context.topology_snapshot.patch_chains.keys()
    _check_lattice(graph["lattice"], nodes, context.topology_snapshot, result)
    loops = [n for n in nodes.values() if n["kind"] == "Loop"]
    assert len(loops) == len(context.topology_snapshot.loops)
    by_loop = {n["id"]: n for n in loops}
    boundary = [e for e in graph["edges"] if e["role"] == "Boundary"]
    assert all(e["target"] in by_loop for e in boundary)
    assert Counter(e["source"] for e in boundary) == Counter(n["id"] for n in nodes.values() if n["kind"] == "pChain")
    for n in loops:
        loop = context.topology_snapshot.loops[n["attrs"]["loop_id"]]
        assert n["attrs"]["loop_kind"] == loop.kind.value
        assert [nodes[k]["attrs"]["patch_chain_id"] for k in n["attrs"]["members"]] == list(loop.patch_chain_ids)
    assert all(len(n["attrs"]["members"]) > 1 for n in nodes.values() if n["kind"] == "Spine")
    projected = {n["attrs"]["run_id"] for n in nodes.values() if "run_id" in n["attrs"]}
    runs = [run for c in result.constraints for run in c.runs]
    by_use = {n["attrs"]["patch_chain_id"]: n["attrs"] for n in nodes.values() if n["kind"] == "pChain"}
    for uid, side in by_use.items():
        covered = side.get("run_coverage")
        if not covered:
            assert not any(r.patch_chain_id == uid for r in runs)
            continue
        assert covered["total"] == len(side["source_edge_ids"])
        assert covered["applied"] == sum(len(s["segments"]) for s in covered["spans"] if s["status"] == "APPLIED")
        assert sorted(i for s in covered["spans"] for i in s["segments"]) == list(range(covered["total"]))
        for span in covered["spans"]:
            if span["status"] != "NO_RUN":
                assert dict(scope="RUN", kind=span["kind"], status=span["status"]) in side["constraint_status"]
                edges = tuple(side["source_edge_ids"][i] for i in span["segments"])
                assert any(r.patch_chain_id == uid and set(r.source_edge_ids) == set(edges) for r in runs)
    assert len(projected) + sum(n["attrs"].get("oblique_runs", 0) for n in nodes.values()) == len(runs)
    assert all(run.run_id in projected for run in runs
               if run.issues or run.kind != "OBLIQUE" or run.delta_a is not None or run.delta_b is not None)
    for n in nodes.values():
        if n["state"] == "APPLIED" and n["attrs"].get("kind") in ("SHARED_A", "SHARED_B"):
            assert "only · skeleton before UV transfer" in n["attrs"]["scope"]
    assert {n["attrs"]["chain_id"] for n in nodes.values() if n["state"] == "CUT"} == set(result.uv_cut_chain_ids)
    assert {n["attrs"]["chain_id"] for n in nodes.values() if n["state"] == "JOIN"} == result.stitched_chain_ids
    return nodes


def test_local_bridge_is_evidence_even_when_the_layout_skips_it():
    context = _paired_corners(rows=4)
    result = run_skeleton_solve(context)
    graph = build_uv_graph(context, None, result)
    nodes = _check(graph, context, result)
    sides = [n["attrs"] for n in nodes.values() if n["kind"] == "pChain"
             and "BRIDGED_CORNERS" in n["attrs"]["patch_traits"] and len(n["attrs"]["source_edge_ids"]) == 4]
    assert len(sides) == 2
    for side in sides:
        coverage = side["run_coverage"]
        assert coverage["applied"] == 3 and coverage["total"] == 4
        bridge, = [s for s in coverage["spans"] if "BRIDGE" in s["relations"]]
        assert bridge["status"] == "SKIPPED" and bridge["kind"] == "OBLIQUE"
        edge, = bridge["segments"]
        assert side["source_edge_ids"][edge] in ("e_c1_3_c1_4", "e_c0_3_c0_4")
        assert not side["structure_roles"]


@pytest.mark.parametrize("mid", [(3.5, 1.5, 0.), (4., 1., 0.)])
def test_folded_run_distinguishes_free_interior_and_missing_direction(mid):
    points = dict(a=(0., 0., 0.), b=(4., 0., 0.), c=(4., 1., 0.), mid=mid, d=(3., 2., 0.),
                  g=(0., 2., 0.), a_up=(0., 0., 1.), g_up=(0., 2., 1.))
    source = _sheet("folded_mid", points, {"f0": ("a", "b", "c", "mid", "d", "g"),
                                          "f_flap": ("a", "g", "g_up", "a_up")})
    context = run_pass_1_relations(run_pass_0(source))
    result = run_skeleton_solve(context)
    nodes = _check(build_uv_graph(context, None, result), context, result)
    side, = [n["attrs"] for n in nodes.values() if n["kind"] == "pChain"]
    i = side["source_edge_ids"].index("e_c_mid")
    span, = [s for s in side["run_coverage"]["spans"] if i in s["segments"]]
    if mid == points["c"]:
        assert span["status"] == "NO_RUN"
    else:
        assert span["kind"] == "BRIDGE" and span["status"] == "APPLIED" and span["endpoints_only"]


def _check_lattice(lattice, nodes, top, result):
    edges = {e["id"]: e for e in lattice["edges"]}
    vertices = {v["id"]: v["quilt"] for v in lattice["vertices"]}
    assert len(edges) == len(lattice["edges"]) == len(top.patch_chains)
    assert len(vertices) == len(lattice["vertices"])
    assert vertices.keys() == {e[end] for e in edges.values() for end in ("from", "to")}
    assert edges.keys() == {n["id"] for n in nodes.values() if n["kind"] == "pChain"}
    assert len({e["label"] for e in edges.values()}) == len(edges)
    by_use = {nodes[key]["attrs"]["patch_chain_id"]: e for key, e in edges.items()}
    for number, patch in enumerate(sorted(top.patches), 1):
        local = 0
        for loop_id in top.patches[patch].loop_ids:
            ordered = top.loops[loop_id].patch_chain_ids
            for i, uid in enumerate(ordered):
                local += 1
                edge = by_use[uid]
                assert edge["label"] == f"{number}P{local}C"
                assert nodes[edge["id"]]["label"].startswith(edge["label"] + " · ")
                assert edge["from"] == by_use[ordered[i - 1]]["to"]
                assert vertices[edge["from"]] == vertices[edge["to"]] == edge["quilt"]
                assert edge["quilt"] == result.assembly.island_by_patch_id[patch]
                chain = top.patch_chains[uid].chain_id
                if edge["twin"]:
                    twin = edges[edge["twin"]]
                    assert twin["twin"] == edge["id"] and nodes[twin["id"]]["attrs"]["chain_id"] == chain
                if chain in result.stitched_chain_ids:
                    assert edge["state"] == "JOIN"
                    peer = edges[edge["twin"]]
                    assert (edge["from"], edge["to"]) == (peer["to"], peer["from"])
                elif chain in result.uv_cut_chain_ids:
                    assert edge["state"] == "CUT"
                else:
                    assert edge["state"] == "BOUNDARY" and edge["twin"] is None


def _inputs(graph, node):
    return [e["source"] for e in graph["edges"] if e["target"] == node["id"]]


def test_overlay_labels_match_graph_in_boundary_order_across_inner_loops():
    ctx = _wall_with_hole()
    top = ctx.topology_snapshot
    labels = patch_chain_labels(top)
    inner, = (loop for loop in top.loops.values() if loop.kind.value == "INNER")
    outer = top.loops[top.patches[inner.patch_id].loop_ids[0]]
    assert [labels[uid] for uid in outer.patch_chain_ids] == ["2P1C", "2P2C", "2P3C", "2P4C"]
    assert [labels[uid] for uid in inner.patch_chain_ids] == ["2P5C", "2P6C", "2P7C", "2P8C"]
    graph = build_uv_graph(ctx, None, run_skeleton_solve(ctx))
    nodes = {n["id"]: n for n in graph["nodes"] if n["kind"] == "pChain"}
    assert list(labels.items()) == [(nodes[e["id"]]["attrs"]["patch_chain_id"], e["label"])
                                    for e in graph["lattice"]["edges"]]
    assert all(n["label"].startswith(labels[n["attrs"]["patch_chain_id"]] + " · ") for n in nodes.values())
    reordered = replace(top, patches=dict(reversed(top.patches.items())), loops=dict(reversed(top.loops.items())),
                        patch_chains=dict(reversed(top.patch_chains.items())))
    assert list(patch_chain_labels(reordered).items()) == list(labels.items())


def test_overlay_labels_reject_unlisted_or_out_of_order_occurrences():
    top = _wall_with_hole().topology_snapshot
    inner, = (loop for loop in top.loops.values() if loop.kind.value == "INNER")
    ids = inner.patch_chain_ids
    for order, code in ((ids[:-1], "UV_GRAPH_MISSING_OCCURRENCE"), (ids[::-1], "UV_GRAPH_LOOP_OCCURRENCE"),
                        (ids + ids[:1], "UV_GRAPH_LOOP_OCCURRENCE")):
        loops = dict(top.loops)
        loops[inner.id] = replace(inner, patch_chain_ids=order)
        with pytest.raises(ValueError, match=code):
            patch_chain_labels(replace(top, loops=loops))


def test_self_seam_has_two_independent_occurrences_and_no_fabricated_gate():
    ctx = run_pass_1_relations(run_pass_0(make_segmented_cylinder_tube_without_caps_with_one_seam_source()))
    result = run_skeleton_solve(ctx)
    graph = build_uv_graph(ctx, None, result)
    nodes = _check(graph, ctx, result)
    cut, = (n for n in nodes.values() if n["kind"] == "Stitch")
    assert cut["state"] == "CUT" and "SELF_SEAM" in cut["detail"] and cut["attrs"]["accepted"] is None
    a, b = (nodes[key] for key in _inputs(graph, cut))
    assert {"role": "Twin", "id": b["id"]} in a["refs"]
    assert a["attrs"]["patch_id"] == b["attrs"]["patch_id"]
    assert a["attrs"]["orientation_sign"] == -b["attrs"]["orientation_sign"]
    assert a["attrs"]["source_edge_ids"] == b["attrs"]["source_edge_ids"][::-1]
    assert a["attrs"]["source_vertex_ids"] == b["attrs"]["source_vertex_ids"][::-1]
    assert a["attrs"]["source_face_ids"] != b["attrs"]["source_face_ids"]
    left, right = [e for e in graph["lattice"]["edges"] if e["state"] == "CUT"]
    assert left["quilt"] == right["quilt"] and left["twin"] == right["id"]
    assert len({left["from"], left["to"], right["from"], right["to"]}) == 4
    for n in (a, b):
        for ref in n["refs"]:
            if ref["role"] == "Next":
                assert {"role": "Previous", "id": n["id"]} in nodes[ref["id"]]["refs"]
    original = build_uv_graph(ctx, None, result)
    assert original == graph
    a["attrs"]["source_edge_ids"].clear()
    assert graph != original == build_uv_graph(ctx, None, result)


def test_shared_chain_with_identical_winding_has_no_opposite_twin_in_the_lattice():
    source = _wall().source_snapshot
    face = source.faces["f1"]
    reverse = replace(face, vertex_ids=face.vertex_ids[:1] + face.vertex_ids[:0:-1], edge_ids=face.edge_ids[::-1])
    ctx = run_pass_1_relations(run_pass_0(replace(source, faces={**source.faces, face.id: reverse})))
    graph = build_uv_graph(ctx, None, run_skeleton_solve(ctx))
    same = {n["id"] for n in graph["nodes"] if n["attrs"].get("twin_status") == "SAME_ORIENTATION"}
    assert len(same) == 4
    assert not any(e["twin"] for e in graph["lattice"]["edges"] if e["id"] in same)


def test_border_spans_keep_folded_surface_lines_and_their_transfer_separate():
    ctx = run_pass_1_relations(run_pass_0(make_folded_l_sheet_source()))
    uid, = ctx.topology_snapshot.patch_chains
    spans = ctx.relation_snapshot.patch_chain_spans[uid]
    assert len(spans) == 6 and all(s.one_sided for s in spans)
    assert spans[0].segment_indices == (0, 1, 2)
    assert len(spans[0].directional_evidence_ids) == 2
    assert [s.turn_after.value for s in spans] == ["RIGHT", "RIGHT", "RIGHT", "OTHER", "OTHER", "RIGHT"]
    graph = build_uv_graph(ctx, None, run_skeleton_solve(ctx))
    attrs, = [n["attrs"] for n in graph["nodes"] if n["kind"] == "pChain"]
    rows = attrs["boundary_spans"]
    assert [i for s in rows for i in s["segments"]] == list(range(10))
    assert rows[0]["applied"] == 3 and rows[4]["applied"] == 0
    assert sum(s["applied"] for s in rows) == attrs["run_coverage"]["applied"]
    assert all(s["kind"] == "SURFACE_LINE" for s in rows)
    assert not attrs["surface_line"]


def test_border_span_crosses_arbitrary_loop_origin_once():
    src = make_outline_face_source("split_start", ((1., 0.), (2., 0.), (2., 1.), (0., 1.), (0., 0.)))
    ctx = run_pass_1_relations(run_pass_0(src))
    spans, = ctx.relation_snapshot.patch_chain_spans.values()
    assert len(spans) == 4 and (4, 0) in [s.segment_indices for s in spans]
    assert all(s.turn_after.value == "RIGHT" for s in spans)


def test_single_use_loops_close_on_their_own_occurrences():
    ctx = run_pass_1_relations(run_pass_0(make_closed_shared_boundary_loop_source()))
    result = run_skeleton_solve(ctx)
    graph = build_uv_graph(ctx, None, result)
    nodes = _check(graph, ctx, result)
    first, second = graph["lattice"]["edges"]
    assert first["state"] == second["state"] == "CUT"
    assert first["from"] == first["to"] != second["to"] == second["from"]
    assert first["twin"] == second["id"]
    reverse = nodes[second["id"]]["attrs"]
    observed = inspect_pipeline_context(ctx, "structure")["structure"]["uses"]
    assert list(observed[reverse["patch_chain_id"]]["edges"]) == reverse["source_edge_ids"]
    assert reverse["source_vertex_ids"] == ["v1", "v0", "v3", "v2", "v1"]
    assert reverse["source_edge_ids"] == ["e10", "e7", "e6", "e9"]
    assert reverse["source_face_ids"] == ["f1", "f4", "f3", "f2"]
    assert reverse["normals"] == [[0, 1, 0], [1, 0, 0], [0, -1, 0], [-1, 0, 0]]


def test_folded_wall_keeps_orthogonal_ribs_crossings_and_sections_as_observations():
    ctx = _wall()
    result = run_skeleton_solve(ctx)
    graph = build_uv_graph(ctx, None, result)
    nodes = _check(graph, ctx, result)
    a, b = [n for n in nodes.values() if n["kind"] == "Spine" and n["attrs"]["status"] == "OPEN"]
    assert {"id": b["id"], "role": "Across"} in a["refs"]
    for spine in (a, b):
        assert spine["state"] == "OBSERVED" and spine["attrs"]["straighten_candidate"]
        assert Counter(e["role"] for e in graph["edges"] if e["target"] == spine["id"]) == {"Member": 3, "Rib": 6}
        assert sum(r["role"] == "Section" for r in spine["refs"]) == 3
    links = [n["attrs"] for n in nodes.values() if n["detail"] == "CONTINUES"]
    assert len(links) == 4
    assert all(l["crossing"] == "SCAFFOLD_NODE" and l["hinge"] and l["angle_radians"] == pytest.approx(pi)
               for l in links)
    top = ctx.topology_snapshot
    reordered = replace(top, patch_chains=dict(reversed(top.patch_chains.items())))
    assert graph == build_uv_graph(replace(ctx, topology_snapshot=reordered), None, result)


@pytest.mark.parametrize("offset", [0., 9.])
def test_path_roles_and_run_transfers_are_independent_on_each_oriented_side(offset):
    ctx, binding = _window(with_binding=True, offset=offset)
    result = run_skeleton_solve(ctx)
    graph = build_uv_graph(ctx, binding, result)
    nodes = _check(graph, ctx, result)
    members = {e["source"] for e in graph["edges"]
               if e["role"] == "Member" and nodes[e["target"]]["kind"] == "Spine"}
    ribs = {e["source"] for e in graph["edges"] if e["role"] == "Rib"}
    assert members & ribs
    sides = {k: n["attrs"] for k, n in nodes.items() if n["kind"] == "pChain"}
    # One answer for the overlay and the graph: the role of each piece by the lattice.
    roles = patch_chain_roles(ctx.relation_snapshot).pieces
    assert {role for pieces in roles.values() for role in pieces} == {"Spine", "Rib", None}
    for key, side in sides.items():
        pieces = roles[side["patch_chain_id"]]
        told = [part["role"] for part in side.get("structure_intervals", ())] or side["structure_roles"]
        assert told == [role for role in pieces if role]
        # The planner's path is never longer than the line the lattice carries.
        assert key not in members or side["structure_roles"] == ["Spine"]
    assert any(not (s["structure_roles"] or s.get("structure_intervals")) and c["status"] == "APPLIED"
               and c["scope"] == "RUN" for s in sides.values() for c in s["constraint_status"])
    statuses = {c["status"] for k in members & ribs for c in sides[k]["constraint_status"] if c["scope"] == "RUN"}
    assert "APPLIED" in statuses
    if offset:
        assert "SKIPPED" in statuses


@pytest.mark.parametrize("recess", [True, False])
def test_noisy_ribs_keep_their_measured_turns_and_the_semantic_crossing(recess):
    from scaffold_core.tests.test_wall_belts import _walls

    ctx = _walls(recess=recess)
    result = run_skeleton_solve(ctx, structural_rows=True)
    nodes = _check(build_uv_graph(ctx, None, result), ctx, result)
    sides = [n["attrs"] for n in nodes.values() if n["attrs"].get("side_status") == "SIDE_TURNS"]
    assert len(sides) == 8 and all(s["surface_line"] for s in sides)
    ribs = [s for s in sides if "Rib" in s["structure_roles"]]
    assert len(ribs) == 8
    # On the recessed face the corner exceeds the local variation of the rail: no exact closure, so the planner
    # turns there. The lattice still carries the right corner, so the side is a rib.
    turns = Counter(s["turn_to_next"] for s in sides)
    assert turns == ({"ORTHOGONAL": 6, "TURN": 2} if recess else {"ORTHOGONAL": 8})
    # A continuation through a node whose fan is off straight: the lattice closes it on the chords (LAT-6a).
    assert any(n["detail"] == "CONTINUES" and abs(n["attrs"]["angle_radians"] - pi) > 1e-3
               and n["attrs"]["crossing"] == "SCAFFOLD_NODE" for n in nodes.values())
    assert any(a["chain_id"] == b["chain_id"] and a["constraint_status"] != b["constraint_status"]
               for a in sides for b in sides)


@pytest.mark.parametrize("inner", [True, False])
def test_moved_belt_cut_is_linked_to_actual_new_directives_and_complete_structure(inner):
    plan, binding = _curved_belt(inner=inner)
    trial = plan_belt_cut(plan, binding)
    result = run_skeleton_solve(trial.plan)
    graph = build_uv_graph(trial.plan, binding, result, belt=trial)
    nodes = _check(graph, trial.plan, result)
    band, = (n for n in nodes.values() if n["kind"] == "Compound" and n["attrs"]["kind"] == "WALL_BELT")
    assert len(band["attrs"]["members"]) == 32
    assert {nodes[k]["attrs"]["patch_chain_id"] for k in _inputs(graph, band)} >= set(trial.anchor_use_ids)
    decisions = {n["attrs"]["chain_id"]: n for n in nodes.values() if n["kind"] == "Stitch"}
    assert bool(trial.rejoined) == inner
    for chain in trial.outer_cuts | trial.rejoined:
        request, = (nodes[k] for k in _inputs(graph, decisions[chain]))
        assert decisions[chain]["state"] == ("CUT" if chain in trial.outer_cuts else "JOIN")
        assert request["attrs"]["rejoined"] == sorted(trial.rejoined)
        assert request["attrs"]["shared_ribs"] == list(trial.support_use_ids)
    with pytest.raises(ValueError, match="UV_GRAPH_BELT_CUT_MISMATCH"):
        build_uv_graph(plan, binding, result, belt=trial)


def test_inclined_belt_traces_only_the_final_directive_and_cut_on_both_quilts():
    plan, binding = _curved_belt(inner=False)
    trial = plan_belt_cut(plan, binding)
    result = run_skeleton_solve(trial.plan)
    trial.validate(result)
    graph = build_uv_graph(trial.plan, binding, result, belt=trial)
    nodes = _check(graph, trial.plan, result)
    cut = nodes[graph["focus"]]
    assert cut["state"] == "CUT" and cut["attrs"]["chain_id"] == trial.cut and len(cut["quilts"]) == 2
    directive, = (nodes[k] for k in _inputs(graph, cut))
    assert directive["attrs"]["kind"] == "SPLIT" and directive["state"] == "REQUESTED"
    assert directive["attrs"]["rule"] == "Join Bevels: inclined belt support"
    inputs = [nodes[k] for k in _inputs(graph, directive)]
    sides = [n["attrs"] for n in inputs if n["kind"] == "pChain" and n["attrs"]["chain_id"] == trial.cut]
    assert len(sides) == 2
    assert len(directive["attrs"]["wall_pairs"]) == 2
    heads = [nodes[n["attrs"]["members"][0]]["attrs"]["patch_chain_id"] for n in inputs if n["kind"] == "Spine"]
    assert tuple(heads) == trial.spine_heads and len(heads) == 2
    assert directive["attrs"]["previous_cut"] == trial.previous_cut
    assert directive["attrs"]["members"] == sorted(trial.members)
    assert [nodes[r["id"]]["attrs"]["patch_chain_id"] for r in directive["refs"]
            if r["role"] == "Anchor"] == list(trial.anchor_use_ids)
    assert {nodes[r["id"]]["attrs"]["chain_id"] for r in directive["refs"]
            if r["role"] == "Previous cut"} == {trial.previous_cut}
    without = build_uv_graph(trial.plan, binding, result)
    assert len(_inputs(without, directive)) == 2
    with pytest.raises(ValueError, match="UV_GRAPH_BELT_CUT_MISMATCH"):
        build_uv_graph(plan, binding, run_skeleton_solve(plan), belt=trial)
    assert any(r["role"] == "STRIP_SIDE" for s in sides for r in s.get("bevel_roles", []))
    assert not any(n["kind"] == "Opening" for n in nodes.values())
    assert Counter(r["role"] for r in cut["refs"]) == {"Section": 2, "Spine": 2}
    for ref in cut["refs"]:
        if ref["role"] == "Spine":
            attrs = nodes[ref["id"]]["attrs"]
            assert attrs["status"] == "CLOSED" and attrs["deviations"]


def test_requested_join_can_be_blocked_by_the_frame_inside_one_quilt():
    # A warped corner leaves the loop without a common rigid frame.
    ctx, binding = _cross(profile=((1, 1, .4),))
    plan = plan_bevel_joins(ctx, binding)
    result = run_skeleton_solve(plan)
    graph = build_uv_graph(plan, binding, result)
    nodes = _check(graph, plan, result)
    rejected, = (n for n in nodes.values() if n["detail"] == "frame cannot cross between rigid parts")
    assert rejected["state"] == "CUT" and len(rejected["quilts"]) == 1
    request, = (nodes[k] for k in _inputs(graph, rejected))
    assert request["state"] == "REQUESTED" and request["attrs"]["kind"] == "JOIN"
    lattice = graph["lattice"]
    left, right = [e for e in lattice["edges"]
                   if nodes[e["id"]]["attrs"]["chain_id"] == rejected["attrs"]["chain_id"]]
    assert left["quilt"] == right["quilt"] and left["state"] == right["state"] == "CUT"
    assert {left["from"], left["to"]}.isdisjoint({right["from"], right["to"]})
    assert len(lattice["vertices"]) == len(lattice["edges"]) - 2 * len(result.stitched_chain_ids)


def test_opening_preserves_original_reveal_and_center_uses():
    ctx, binding = _window(with_binding=True)
    result = run_skeleton_solve(ctx)
    graph = build_uv_graph(ctx, binding, result)
    nodes = _check(graph, ctx, result)
    hole, = (n for n in nodes.values() if n["kind"] == "Opening")
    assert hole["detail"] == "THROUGH_OPENING" and hole["state"] == "OBSERVED"
    assert len(hole["attrs"]["reveals"]) == len(hole["attrs"]["sides"]) == 4
    for pair in hole["attrs"]["sides"]:
        assert [nodes[k]["attrs"]["loop_id"] for k in pair] == hole["attrs"]["centers"]
        assert set(pair) <= set(_inputs(graph, hole))


@pytest.mark.parametrize("turns,state", [((45., 45.), "APPLIED"), ((44., 43.), "REJECTED")])
def test_submitted_bridge_needs_placed_coordinates(turns, state):
    ctx = run_pass_1_relations(run_pass_0(make_folded_cut_corner_source(*turns)))
    result = run_skeleton_solve(ctx)
    nodes = _check(build_uv_graph(ctx, None, result), ctx, result)
    bridge, = (n for n in nodes.values() if n["attrs"].get("kind") == "BRIDGE")
    assert bridge["state"] == state
    assert bridge["attrs"]["delta_a_available"] is (state == "APPLIED")


def test_accepted_graph_reads_pins_after_profile_transfer_without_rediscovering_structure(monkeypatch):
    from scaffold_core.pipeline import uv_graph
    from scaffold_core.pipeline.quilt_plan import solve_quilts
    from scaffold_core.tests.fixtures.planning import plan_quilts
    from scaffold_core.tests.test_profile_rails import _ring

    ctx = run_pass_2_features(run_pass_1_relations(run_pass_0(_ring())))
    plan = plan_quilts(run_pass_3_filters(ctx, FilterOptions((0., 0., 1.))))
    result, _ = solve_quilts(plan, structural_rows=True)
    assert len(result.skeleton_vertices) == 40 and len(result.vertices) == 12
    monkeypatch.setattr(uv_graph, "inspect_chain_structure", lambda *_: pytest.fail("second recognition"))
    graph = build_uv_graph(plan.context, None, result, quilt_plan=plan)
    nodes = _check(graph, plan.context, result)
    assert len(graph["plan"]["pin_changes"]) == 28
    assert sum(n["attrs"].get("proposal") == "PROFILE_RAIL" and n["state"] == "APPLIED"
               for n in nodes.values()) == 4
    summaries = [n["attrs"]["constraint_status"] for n in nodes.values() if n["kind"] == "pChain"]
    assert any(dict(scope="PLAN", kind="PROFILE_RAIL", status="APPLIED") in summary
               and any(c["scope"] == "RUN" and c["status"] == "RELEASED" for c in summary)
               for summary in summaries)
    inactive = [n for n in nodes.values() if "run_id" in n["attrs"] and not all(n["attrs"]["pinned_ends"])]
    assert len(inactive) >= 12 and not any(n["state"] == "APPLIED" for n in inactive)
    assert all(n["attrs"]["transfer"] != "APPLIED" for n in inactive)
    with pytest.raises(ValueError, match="UV_GRAPH_PLAN_MISMATCH"):
        build_uv_graph(ctx, None, result, quilt_plan=plan)


def test_verified_closure_exposes_its_proof_and_original_requested_seam():
    from scaffold_core.pipeline.quilt_plan import solve_quilts
    from scaffold_core.tests.fixtures.planning import plan_quilts
    from scaffold_core.tests.test_frame_closures import _facade

    ctx, binding = _facade(.0001, True)
    plan = plan_quilts(ctx, binding)
    result, _ = solve_quilts(plan, structural_rows=True)
    graph = build_uv_graph(plan.context, binding, result, quilt_plan=plan)
    nodes = _check(graph, plan.context, result)
    sewn = [n["attrs"] for n in nodes.values() if n["kind"] == "Stitch" and n["state"] == "JOIN"]
    assert sum(a["outcome"] == "CLOSURE" and bool(a["closure"]["tree_path"]) for a in sewn) == 2
    assert all("original" in a and "final" in a and "bypassed" in a["gate"] for a in sewn)
    assert any(a["changes"] and a["final"]["kind"] == "JOIN" for a in sewn)


def test_only_confirmed_profile_ties_and_axis_rows_are_applied():
    ctx, result, _ = ladders._synthetic(ladders.STRAIGHT_A, ladders.LIFTED_B, joins=("A",), splits=("B", "EB"))
    nodes = _check(build_uv_graph(ctx, None, result), ctx, result)
    assert any(n["attrs"].get("constraint_status") == [
        dict(scope="FEATURE", kind="STRAIGHT_LADDER", status="REQUESTED"),
        dict(scope="RUN", kind="SHARED_A", status="APPLIED"),
    ] for n in nodes.values())
    ties = [n for n in nodes.values() if "partner" in n["attrs"]]
    assert Counter(n["state"] for n in ties) == {"APPLIED": 2, "REQUESTED": 2}
    assert {tuple(n["attrs"]["key"]) for n in ties if n["state"] == "APPLIED"} == {
        key for island in result.constraints for key in island.applied_ladder_keys}
    ctx = _notch(stitched=True, skew=.0015)
    result = run_skeleton_solve(ctx, structural_rows=True)
    nodes = _check(build_uv_graph(ctx, None, result), ctx, result)
    rows = [n for n in nodes.values() if "extension_edge_id" in n["attrs"]]
    assert len(rows) == 2 and all(n["state"] == "APPLIED" and n["attrs"]["axis"] == "A" for n in rows)
    assert all(n["attrs"]["target_pinned"] for n in rows)
    partial = replace(result, vertices=tuple(p for p in result.vertices if p.source_vertex_id not in ("f", "g")))
    missing = _check(build_uv_graph(ctx, None, partial), ctx, partial)
    assert all(missing[n["id"]]["state"] == "OBSERVED" and not missing[n["id"]]["attrs"]["supported"]
               for n in rows)
    quality = {s.island_id: {"released_runs": [r.run_id for r in s.rows_a], "refinement": "SLIDING_SLOPES 2"}
               for s in result.constraints}
    refined = build_uv_graph(ctx, None, result, quality=quality)
    corrected = _check(refined, ctx, result)
    assert all(corrected[n["id"]]["state"] == "OBSERVED" for n in rows)
    released = [n for n in corrected.values() if n["attrs"].get("transfer") == "RELEASED_BY_REFINEMENT"]
    assert released and all(n["attrs"]["refinement"] == "SLIDING_SLOPES 2" for n in released)
    for run in released:
        side, = _inputs(refined, run)
        entry = dict(scope="RUN", kind=run["attrs"]["kind"], status="RELEASED_BY_REFINEMENT")
        assert entry in corrected[side]["attrs"]["constraint_status"]
    retry = _released(result, frozenset(c.island_id for c in result.constraints))
    after = _check(build_uv_graph(ctx, None, retry), ctx, retry)
    for n, row in zip(rows, result.constraints[0].rows_a):
        observed = after[n["id"]]
        attrs = observed["attrs"]
        assert observed["state"] == "OBSERVED" and not attrs["target_pinned"]
        assert "skeleton" in attrs["scope"] and attrs["patch_id"] == row.patch_id
        assert attrs["left"] == [list(pair) for pair in row.left]
        assert attrs["right"] == [list(pair) for pair in row.right]
    assert not any("extension_edge_id" in n["attrs"]
                   for n in build_uv_graph(ctx, None, replace(result, constraints=()))["nodes"])
