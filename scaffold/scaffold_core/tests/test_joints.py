"""
Layer: tests

Rules:
- The Joints layer of the overlay: each Chain between two patches by what decides it, the angles, then the directive.
- The angles decide, never the shape: a flat sheet cut along an arc closes, the rim of a capped cylinder does not.
- The assembly is the witness: no must is sewn, and a seam that can be sewn and is cut has its reason there.
- No production logic here.
"""

from dataclasses import replace
from math import cos, pi, sin

import pytest

from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands
from scaffold_core.pipeline.display.inspection import inspect_joints
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.tests.fixtures.capped_cylinder import make_capped_cylinder_source
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_profile_hinge import _corner
from scaffold_core.user_filters.model import (
    RULE_VERTICAL_APART_FROM_HORIZONTAL, FilterOptions, FilterSnapshot, SeamDirective, SeamDirectiveKind,
)

UP = (0., 0., 1.)


def _joints(source, up):
    context = run_pass_2_features(run_pass_1_relations(run_pass_0(source)))
    context = run_pass_3_filters(context, FilterOptions(world_up=up))
    return inspect_joints(context), {d.chain_id: d for d in build_islands(context).decisions}


def _directed(context, kind):
    adjacency, = context.relation_snapshot.patch_adjacencies.values()
    directive = SeamDirective(adjacency.chain_id, adjacency.first_patch_id, adjacency.second_patch_id, kind, "TEST")
    return replace(context, filter_snapshot=FilterSnapshot(directives=(directive,)))


def _arc_cut_sheet(steps=8):
    """A flat square sheet cut in two along a quarter circle: the bends of the two sides add up to a flat sheet."""
    points = {f"a{i}": (cos(i * pi / 2 / steps), sin(i * pi / 2 / steps), 0.) for i in range(steps + 1)}
    points.update(o=(0., 0., 0.), r=(2., 0., 0.), c=(2., 2., 0.), u=(0., 2., 0.))
    arc = [f"a{i}" for i in range(steps + 1)]
    return _mesh("arc", points, [("o", *arc), ("r", "c", "u", *arc[::-1])], tuple(zip(arc, arc[1:])))


def _coin(steps=12):
    """Two flat discs on one rim: both sides bend the same way."""
    rim = [f"a{i}" for i in range(steps)]
    points = {v: (cos(i * 2 * pi / steps), sin(i * 2 * pi / steps), 0.) for i, v in enumerate(rim)}
    return _mesh("coin", points, [tuple(rim), tuple(rim[::-1])], tuple(zip(rim, rim[1:] + rim[:1])))


@pytest.mark.parametrize("up", (None, UP))
def test_a_flat_sheet_cut_along_an_arc_can_be_sewn(up):
    (joint,), decisions = _joints(_arc_cut_sheet(), up)
    assert (joint.kind, joint.shapes) == ("CAN_SEW", ("curve", "curve"))
    assert decisions[joint.chain_id].accepted


def test_two_curves_that_bend_the_same_way_must_stay_cut():
    (joint,), decisions = _joints(_coin(), None)
    assert joint.kind == "MUST_CUT" and joint.shapes == ("curve", "curve")
    assert decisions[joint.chain_id].outcome is StitchOutcome.GATE


@pytest.mark.parametrize("lying", (False, True))
@pytest.mark.parametrize("up", (None, UP))
def test_the_rims_of_a_capped_cylinder_must_be_cut_standing_and_lying(lying, up):
    source = make_capped_cylinder_source()
    if lying:
        source = replace(source, vertices={k: replace(v, position=v.position[2:] + v.position[:2])
                                           for k, v in source.vertices.items()})
    joints, decisions = _joints(source, up)
    # The tube's own vertical seam is no joint: one patch on both sides.
    assert len(joints) == 2 and len(source.marks) == 33
    for joint in joints:
        assert joint.kind == "MUST_CUT" and sorted(joint.shapes) == ["curve", "line"]
        assert not decisions[joint.chain_id].accepted
    # Standing, the filter cuts both rims too: the angles are named first.
    assert {j.rule for j in joints} == ({RULE_VERTICAL_APART_FROM_HORIZONTAL} if up and not lying else {""})


def _wall_and_ceiling():
    points = dict(a=(0., 0., 0.), b=(3., 0., 0.), c=(3., 0., 2.), d=(0., 0., 2.), e=(3., 4., 2.), f=(0., 4., 2.))
    return _mesh("room", points, [tuple("abcd"), tuple("dcef")], (tuple("cd"),))


def test_a_wall_and_its_ceiling_are_cut_by_the_rule_alone():
    (joint,), decisions = _joints(_wall_and_ceiling(), UP)
    assert (joint.kind, joint.shapes, joint.rule) == (
        "CUT_BY_RULE", ("line", "line"), RULE_VERTICAL_APART_FROM_HORIZONTAL)
    assert decisions[joint.chain_id].outcome is StitchOutcome.SPLIT
    (joint,), decisions = _joints(_wall_and_ceiling(), None)
    assert (joint.kind, joint.rule) == ("CAN_SEW", "") and decisions[joint.chain_id].accepted


@pytest.mark.parametrize("source", (_arc_cut_sheet(), _coin()))
def test_a_join_is_sewn_by_rule_whatever_its_angles(source):
    context = run_pass_2_features(run_pass_1_relations(run_pass_0(source)))
    joint, = inspect_joints(_directed(context, SeamDirectiveKind.JOIN))
    assert (joint.kind, joint.rule) == ("SEWN_BY_RULE", "TEST")


@pytest.mark.parametrize("gap,kind", ((.0006, "CUT_BY_RULE"), (.0013, "MUST_CUT")))
def test_a_split_does_not_turn_a_borderline_line_into_a_must(gap, kind):
    # At 4096 m the paired line proof lets the first seam close without the directive; build_islands does not ask
    # for that proof where a SPLIT cuts anyway, and the layer has to.
    context = _corner(4096., gap)
    without, = inspect_joints(context)
    assert without.kind == ("CAN_SEW" if kind == "CUT_BY_RULE" else "MUST_CUT")
    split = _directed(context, SeamDirectiveKind.SPLIT)
    joint, = inspect_joints(split)
    assert joint.kind == kind and not build_islands(split).decisions[0].gate_accepted
