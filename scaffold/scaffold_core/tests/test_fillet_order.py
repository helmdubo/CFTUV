"""
Layer: tests

Rules:
- Compare actual contacts of a curved strip after face and edge renumbering.
- A geometric preference must never override a directed seam or change the solved plan.
"""

from dataclasses import replace
from math import cos, pi, sin
from struct import pack, unpack

import pytest

from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime.islands import StitchOutcome, normalize, rotate, rotation_about, seam_rigidity
from scaffold_core.pipeline import passes
from scaffold_core.pipeline.quilt_plan import plan_quilts, solve_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.user_filters.model import FilterOptions, SeamDirective, SeamDirectiveKind


def _corner(width, *, reverse=False, turn=0., straighten=False, flat=False, twist=0., extensions=False, belt=False):
    # Two rigid supports and an open quarter cylinder of six quads.
    profile = [(-3., 0.)] + [(.5 * sin(i * pi / 12), .5 * (1. - cos(i * pi / 12))) for i in range(7)]
    profile.append((.5, .5 + width))
    if flat:
        profile = [(float(i), 0.) for i in range(9)]
    points = {
        f"{row}{i}": (cos(turn) * x - sin(turn) * y, sin(turn) * x + cos(turn) * y, z)
        for row, z in (("b", 0.), ("t", 2.5))
        for i, (x, y) in enumerate(profile)
    }
    x, y, z = points["t3"]
    points["t3"] = (x + twist, y, z)
    faces = [(f"b{i}", f"b{i+1}", f"t{i+1}", f"t{i}") for i in range(8)]
    seams = [1, 7]
    if extensions:
        for row, z in (("b", 0.), ("t", 2.5)):
            points[f"{row}9"] = (-4., 0., z)
            points[f"{row}10"] = (.5, 1.5 + width, z)
        faces.extend((("b9", "b0", "t0", "t9"), ("b8", "b10", "t10", "t8")))
        seams.extend((0, 8))
        if belt:
            faces.append(("b10", "b9", "t9", "t10"))
            seams.extend((9, 10))
    source = _mesh("corner", points, faces[::-1] if reverse else faces, tuple((f"b{i}", f"t{i}") for i in seams))
    context = passes.run_pass_1_relations(passes.run_pass_0(source))
    context = passes.run_pass_2_features(context, FeatureOptions(straighten_strips=straighten))
    return passes.run_pass_3_filters(context, FilterOptions(world_up=(0., 0., 1.)))


def _contacts(context):
    plan = plan_quilts(context)
    result, _ = solve_quilts(plan, structural_rows=True)
    assert result.assembly is plan.topology.assembly
    assert result.uv_cut_source_edge_ids == plan.topology.uv_cut_source_edge_ids
    assert not result.axis_parallel_violations and not result.seam_length_mismatches
    contacts = {edge: d for d in result.assembly.decisions
                for edge in context.topology_snapshot.chains[d.chain_id].source_edge_ids}
    return tuple(contacts[m.target_id] for m in context.source_snapshot.marks)


@pytest.mark.parametrize("reverse,turn", [(False, 0.), (True, 0.), (False, 2.1), (True, 2.1)])
@pytest.mark.parametrize("straighten", [False, True])
def test_curved_strip_attaches_to_the_larger_rigid_support_or_reports_a_tie(reverse, turn, straighten):
    for width, winner in ((1., 0), (5., 1), (3., None)):
        contacts = _contacts(_corner(width, reverse=reverse, turn=turn, straighten=straighten))
        assert all(d.gate_accepted and not d.gate_bypassed and not d.directive for d in contacts)
        if winner is None:
            assert all(not d.accepted and d.outcome is StitchOutcome.FRAME_BARRIER and
                       "ambiguous" in d.reason and not d.blocked_by for d in contacts)
        else:
            kept, cut = contacts[winner], contacts[1 - winner]
            assert kept.accepted and kept.outcome is StitchOutcome.TREE
            assert cut.outcome is StitchOutcome.FRAME_BARRIER and cut.blocked_by == (kept.chain_id,)


@pytest.mark.parametrize("kind", [SeamDirectiveKind.SPLIT, SeamDirectiveKind.JOIN])
def test_directed_contacts_keep_both_their_rule_and_the_other_contact(kind):
    context = _corner(1.)
    edge = context.source_snapshot.marks[0].target_id
    seam, = (a for a in context.relation_snapshot.patch_adjacencies.values() if a.chain_id == f"chain:{edge}")
    directive = SeamDirective(seam.chain_id, seam.first_patch_id, seam.second_patch_id, kind, "protected")
    left, right = _contacts(replace(context, filter_snapshot=replace(context.filter_snapshot, directives=(directive,))))
    assert left.directive is directive and left.gate_bypassed and not left.blocked_by
    assert left.outcome is (StitchOutcome.SPLIT if kind is SeamDirectiveKind.SPLIT else StitchOutcome.TREE)
    assert right.accepted and not right.blocked_by


def test_flat_panels_and_twisted_quads_have_no_competing_strip_supports():
    assert all(d.accepted for d in _contacts(_corner(3., flat=True)))
    twisted = _contacts(_corner(3., twist=.05))
    assert sum(d.accepted for d in twisted) == 1
    assert all(not d.blocked_by and "ambiguous" not in d.reason for d in twisted)


@pytest.mark.parametrize("reverse", [False, True])
def test_outward_neighbours_are_not_a_bypass_but_a_closed_belt_is(reverse):
    left, right, *outer = _contacts(_corner(1., reverse=reverse, extensions=True))
    assert left.accepted and all(d.accepted for d in outer)
    assert right.outcome is StitchOutcome.FRAME_BARRIER and right.blocked_by == (left.chain_id,)
    a, b, *_ = _contacts(_corner(3., reverse=reverse, extensions=True, belt=True))
    assert sum(d.accepted for d in (a, b)) == 1
    assert all("ambiguous" not in d.reason for d in (a, b))


@pytest.mark.parametrize("reverse", [False, True])
def test_four_row_strip_can_prefer_a_support_without_promoting_a_float32_hinge(reverse):
    rotation = rotation_about(normalize((.5, .3, .7)), 2.34)

    def point(x, y, z):
        xyz = rotate(rotation, (x, y, z))
        return tuple(unpack("f", pack("f", t + s))[0] for t, s in zip(xyz, (1024., 378.88, 512.)))

    profile = [(-3., 0.), (0., 0.), (.5 * sin(pi / 4), .5 * (1 - cos(pi / 4))), (.5, .5), (.5, 1.5)]
    points = {f"v{i}{j}": point(x, y, j * .625) for i, (x, y) in enumerate(profile) for j in range(5)}
    faces = [(f"v{i}{j}", f"v{i+1}{j}", f"v{i+1}{j+1}", f"v{i}{j+1}") for i in range(4) for j in range(4)]
    seams = tuple((f"v{i}{j}", f"v{i}{j+1}") for i in (1, 3) for j in range(4))
    source = _mesh("four rows", points, faces[::-1] if reverse else faces, seams)
    context = passes.run_pass_2_features(passes.run_pass_1_relations(passes.run_pass_0(source)))
    context = passes.run_pass_3_filters(context, FilterOptions(world_up=rotate(rotation, (0., 0., 1.))))
    contacts = _contacts(context)
    assert not {d.chain_id for d in contacts} & seam_rigidity(context).straight_chain_ids
    assert all(d.accepted and not d.gate_bypassed for d in contacts[:4])
    assert all(d.blocked_by == (contacts[0].chain_id,) for d in contacts[4:])
