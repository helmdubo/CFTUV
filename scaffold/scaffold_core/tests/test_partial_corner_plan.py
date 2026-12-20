"""
Layer: tests

Rules:
- A transverse attachment cannot reopen part of a rejected corner line.
- Check the selected seam occurrences and the frozen cut set before solving.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_5_runtime.islands import StitchOutcome
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.user_filters.model import FilterSnapshot, SeamDirective, SeamDirectiveKind


def _corner(upper=1., reverse=False, *, turn=0., tilt=0., offsets=(0., .4, 0., 0., .4, 0.)):
    # Two folded sheets meet along s0...sn. Only the second sheet is split
    # at s0. The short continuation t-s0 belongs to the same first sheet.
    points = {}
    faces, seams = [], []
    for i, d in enumerate(offsets):
        points[f"s{i}"] = (d, i, -d)
        points[f"a{i}"] = (0., i, -3.)
        points[f"b{i}"] = (2., i, 0.)
        if i:
            faces.extend(((f"s{i-1}", f"s{i}", f"a{i}", f"a{i-1}"),
                          (f"s{i}", f"s{i-1}", f"b{i-1}", f"b{i}")))
            seams.append((f"s{i-1}", f"s{i}"))
    points.update(t=(turn, -upper, 0.), u=(0., -upper, -3.), v=(2., -upper, tilt))
    faces.extend((("t", "s0", "a0", "u"), ("s0", "t", "v", "b0")))
    seams.extend((("t", "s0"), ("s0", "b0")))
    mesh = _mesh("corner", points, faces[::-1] if reverse else faces, seams)
    return run_pass_3_filters(run_pass_2_features(run_pass_1_relations(run_pass_0(mesh))))


def _contacts(plan):
    facts = plan.context.geometry_facts.chain_facts
    return tuple(next(d for d in plan.topology.assembly.decisions if v in facts[d.chain_id].source_vertex_run)
                 for v in ("s1", "t", "b0"))


@pytest.mark.parametrize("upper", (1., 4.))  # either contact can rank first
@pytest.mark.parametrize("reverse", (True, False))
def test_a_transverse_join_keeps_the_whole_rejected_corner_open(upper, reverse):
    plan = plan_quilts(_corner(upper, reverse))
    lower, continuation, bridge = _contacts(plan)
    assert lower.outcome is StitchOutcome.GATE and not lower.gate_accepted
    assert bridge.outcome is StitchOutcome.TREE
    assert continuation.gate_accepted and not continuation.gate_vertex_ids
    assert continuation.outcome is StitchOutcome.PARTIAL_CORNER
    assert continuation.blocked_by == (lower.chain_id, bridge.chain_id)
    assert set(plan.topology.uv_cut_chain_ids) == {lower.chain_id, continuation.chain_id}
    assert plan.topology.stitched_chain_ids == {bridge.chain_id}
    assert len(plan.topology.assembly.islands) == 2
    result, _ = solve_quilts(plan, structural_rows=True)
    assert result.assembly is plan.topology.assembly
    assert result.uv_cut_source_edge_ids == plan.topology.uv_cut_source_edge_ids
    assert not result.skeleton_issues and not result.seam_length_mismatches


@pytest.mark.parametrize("options", ({"turn": .3}, {"tilt": .5}, {"offsets": (0., .6, 1., .6, 0.)}))
def test_a_turn_a_different_fold_or_a_bow_keeps_both_attachments(options):
    lower, continuation, bridge = _contacts(plan_quilts(_corner(**options)))
    assert lower.outcome is StitchOutcome.GATE
    assert continuation.accepted and bridge.accepted


def test_developable_corner_still_proves_the_closure():
    plan = plan_quilts(_corner(offsets=(0.,) * 6))
    assert not plan.topology.uv_cut_chain_ids
    assert sum(d.outcome is StitchOutcome.CLOSURE for d in _contacts(plan)) == 1


def test_explicit_split_preserves_the_geometric_contact_without_rewriting_its_reason():
    context = _corner()
    _, tip, _ = _contacts(plan_quilts(context))
    directive = SeamDirective(tip.chain_id, tip.first_patch_id, tip.second_patch_id,
                              SeamDirectiveKind.SPLIT, "artist")
    lower, tip, bridge = _contacts(plan_quilts(replace(context, filter_snapshot=FilterSnapshot(
        directives=(directive,)))))
    assert tip.outcome is StitchOutcome.SPLIT and not tip.blocked_by
    assert tip.corner_support == (lower.chain_id, bridge.chain_id)
    assert not lower.accepted and bridge.accepted


@pytest.mark.parametrize("kind", (SeamDirectiveKind.SPLIT, SeamDirectiveKind.JOIN))
def test_explicit_bridge_split_or_continuation_join_wins(kind):
    context = _corner()
    _, continuation, bridge = _contacts(plan_quilts(context))
    target = bridge if kind is SeamDirectiveKind.SPLIT else continuation
    directive = SeamDirective(target.chain_id, target.first_patch_id, target.second_patch_id, kind, "artist")
    plan = plan_quilts(replace(context, filter_snapshot=FilterSnapshot(directives=(directive,))))
    lower, continuation, bridge = _contacts(plan)
    assert not lower.accepted and continuation.accepted
    assert bridge.accepted == (kind is SeamDirectiveKind.JOIN)
