"""
Layer: tests

Rules:
- Prove the actual paths and triangle witnesses on both sides of a developed strip.
- Explicit requests never erase a failure or the already verified part of a frame.
"""

from dataclasses import replace
from itertools import combinations
from math import dist

import pytest

from scaffold_core.layer_5_runtime.transition_frame import develop_transition
from scaffold_core.layer_5_runtime.islands import STITCH_TRANSITION_INVALID, StitchOutcome, build_islands
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import measured, plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_fillet_order import _corner
from scaffold_core.tests.test_frame_closures import _facade
from scaffold_core.tests.test_lattice_invariance import moved
from scaffold_core.tests.test_transition_constraints import _context, _rename
from scaffold_core.user_filters.model import SeamDirective, SeamDirectiveKind


def _with_requests(context):
    joins = tuple(SeamDirective(a.chain_id, a.first_patch_id, a.second_patch_id, SeamDirectiveKind.JOIN, "requested")
                  for a in context.relation_snapshot.patch_adjacencies.values())
    return replace(context, filter_snapshot=replace(context.filter_snapshot, directives=joins))


@pytest.mark.parametrize("x,hit", [(.3, "f1"), (1., "f7"), (1.8, None)])
@pytest.mark.parametrize("requested", [False, True])
def test_reentrant_tab_hits_strip_or_far_host_after_development(x, hit, requested):
    # This tab is on the plane of the left host. It projects into the
    # strip's interior only after transport, or reaches beyond that strip.
    points = {k: v.position for k, v in _corner(1.).source_snapshot.vertices.items()}
    points.update(l=(x, 0., 2.5), a=(x, 0., 1.5), b=(x+.15, 0., 1.5), c=(x+.15, 0., 3.), d=(-3., 0., 3.))
    faces = [("b0", "b1", "t1", "l", "a", "b", "c", "d")]
    faces += [(f"b{i}", f"b{i+1}", f"t{i+1}", f"t{i}") for i in range(1, 8)]
    context = _context(_mesh("tab", points, faces, (("b1", "t1"), ("b7", "t7"))))
    if requested:
        context = _with_requests(context)
    assembly = build_islands(context, *measured(context), transitions=context.feature_snapshot.transitions)
    assert len(assembly.islands) == (2 if hit else 1)
    assert all(d.overlap_checked and not d.gate_bypassed for d in assembly.decisions)
    if hit:
        refused, = (d for d in assembly.decisions if not d.accepted)
        assert refused.outcome is StitchOutcome.OVERLAP
        assert set(refused.overlap_patch_ids) == {"patch:seed:f0", f"patch:seed:{hit}"}


def test_stale_candidate_must_still_pass_all_face_metrics_under_join():
    transition, = _corner(3.).feature_snapshot.transitions
    context = _with_requests(_corner(3., twist=.05))
    assembly = build_islands(context, *measured(context), transitions=(transition,))
    assert len(assembly.islands) == 3
    assert all(d.outcome is StitchOutcome.FRAME_BARRIER and d.reason == STITCH_TRANSITION_INVALID
               for d in assembly.decisions)


@pytest.mark.parametrize("twist,kept", [(5e-5, True), (5e-4, False)])
def test_a_development_is_judged_by_its_budget_at_every_place(twist, kept):
    # The shortest side of a quad is 0.13 m, so its budget is 0.13 mm at any distance from the origin.
    transition, = _corner(3.).feature_snapshot.transitions
    context = _corner(3., twist=twist)
    for degrees, offset in ((0., 0.), (13., 0.), (0., 30.), (77., 140.)):
        source = moved(context.source_snapshot, degrees, offset)
        assert (develop_transition(source, context.topology_snapshot, transition) is not None) is kept


def test_a_rail_requires_one_host_per_supplied_occurrence():
    context = _with_requests(_corner(3.))
    transition, = context.feature_snapshot.transitions
    broken = replace(transition, rail_a_supports=transition.rail_a_supports + transition.rail_b_supports)
    assembly = build_islands(context, *measured(context), transitions=(broken,))
    assert len(assembly.islands) == 3
    assert all(d.reason == STITCH_TRANSITION_INVALID for d in assembly.decisions)


@pytest.mark.parametrize("straighten", [False, True])
@pytest.mark.parametrize("requested", [False, True])
def test_unsupported_twist_keeps_the_same_contact_under_edge_renaming(straighten, requested):
    source = _corner(3., twist=.05).source_snapshot
    for mesh in (source, _rename(source, {"e1": "e20", "e20": "e1"})):
        context = _context(mesh, straighten)
        if requested:
            context = _with_requests(context)
        plan = plan_quilts(context)
        result, _ = solve_quilts(plan, structural_rows=True)
        accepted, = result.stitched_chain_ids
        assert set(context.geometry_facts.chain_facts[accepted].source_vertex_run) == {"b7", "t7"}  # of two equal seams the first in the source is sewn last
        refused, = (d for d in result.assembly.decisions if not d.accepted)
        assert refused.outcome is StitchOutcome.FRAME_BARRIER and not refused.gate_bypassed


def test_warped_fringe_preserves_the_certified_frame_and_both_hosts():
    source = _corner(3., extensions=True).source_snapshot
    vertices = dict(source.vertices)
    vertices["t9"] = replace(vertices["t9"], position=(-4., .6, 2.5))
    context = _context(replace(source, vertices=vertices))
    plan = plan_quilts(context)
    island, = plan.topology.assembly.islands
    assert {p for p, _, _ in island.frame.transforms} == set(island.patch_ids) - {"patch:seed:f8"}
    result, _ = solve_quilts(plan, structural_rows=True)
    skeleton, = result.skeletons
    assert skeleton.frame == "UNFOLDED"
    assert not any(axis.contradiction_by_run for axis in (skeleton.axis_a, skeleton.axis_b))
    assert not result.node_frame_mismatches and not result.line_frame_conflicts
    assert not result.seam_length_mismatches and not result.axis_parallel_violations
    pins = {(p.patch_id, p.source_vertex_id): p.uv for p in result.vertices if p.pinned}
    for fid, face in source.faces.items():
        if fid != "f8":
            patch = result.patch_by_source_face[fid]
            for a, b in combinations(face.vertex_ids, 2):
                assert dist(pins[patch, a], pins[patch, b]) == pytest.approx(
                    dist(vertices[a].position, vertices[b].position), abs=1e-10
                )


@pytest.mark.parametrize("straighten", [False, True])
@pytest.mark.parametrize("noise", [0., 1e-4])
def test_unframed_leaf_does_not_invalidate_closures_in_the_rigid_subtree(straighten, noise):
    source = _facade(noise, False)[0].source_snapshot
    points = {k: v.position for k, v in source.vertices.items()}
    faces = [f.vertex_ids for f in source.faces.values()]
    seams = [source.edges[m.target_id].vertex_ids for m in source.marks]
    points.update(l=(0., 0., 4.), r=(6., 1., 4.))
    mesh = _mesh("fringe", points, faces + [("t0", "t3", "r", "l")], seams + [("t0", "t3")])
    plan = plan_quilts(_context(mesh, straighten))
    result, _ = solve_quilts(plan, structural_rows=True)
    island, = result.assembly.islands
    assert len(island.closure_chain_ids) == 2 and not result.uv_cut_chain_ids
    assert {p for p, _, _ in island.frame.transforms} == set(island.patch_ids) - {"patch:seed:f4"}
    assert not result.node_frame_mismatches
    for d in result.assembly.decisions:
        if d.chain_id in island.closure_chain_ids:
            assert d.closure.reason == "CLOSED" and d.overlap_checked
            assert "chain:e11" not in d.closure.tree_path
