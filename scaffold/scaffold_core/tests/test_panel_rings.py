"""
Layer: tests

Rules:
- A ring of panels (G0 DD-55), planned as the button U plans it with the up
  axis +Z: the walls without a frame lie in one piece, and where an end is an
  upright rectangle it keeps the frame.
- The split and the keeper are separate tests. The plan opens the ring at the panels it cuts off (gate ring-frame
  S2); the keeper is still the first panel in the source, so the keeper test fails where that is the leaned end.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime import islands
from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands, seam_rigidity
from scaffold_core.pipeline import seam_plan
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.seam_plan import cycle_proposals, framed_patch_ids
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.tests.fixtures.panel_rings import box, hanging_fin, rounded_wall
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.test_bevel_joins import _curved_input
from scaffold_core.tests.test_fillet_order import _corner
from scaffold_core.tests.test_transition_constraints import _context
from scaffold_core.tests.test_transition_frame import _with_requests
from scaffold_core.user_filters.model import FilterOptions, SeamDirective, SeamDirectiveKind

UPRIGHT = (("rounded", None), ("s", 0.), ("s", .25), ("s", .5), ("s", .7), ("s", .9), ("rot", None), ("rev", None))
OTHER = (("f85norm", None), ("f85side", None), ("rhomb", .1), ("rhomb", .3), ("both", None), ("trap", None),
         ("noise", None), ("ramp", None), ("split", None), ("box", 4), ("box", 1))
# On main the greedy tree order (islands._tree_edge_priority, 3D seam length) split these rings in two.
SPLIT_ON_MAIN = {("s", 0.), ("s", .25), ("s", .5), ("s", .7), ("f85norm", None), ("f85side", None),
                 ("trap", None), ("noise", None), ("split", None), ("box", 4)}
# On main the plan opened these rings with a CycleOpening on the seam of the first end f0 with the outer wall.
OPENED_AT_THE_KEEPER = (("s", .25), ("trap", None), ("noise", None), ("ramp", None))
SPLIT = "SPLIT: the frameless walls of the ring lie in more than one piece"
KEEPER = "KEEPER: the upright end f85 does not hold the walls"
WALLS, PANELS = {"outer", "inner", "Q1", "Q2", "Q3", "Q4"}, {"f0", "f85", "F1", "F2", "F3", "F4"}
CAPS = {"top", "bottom"}
# The first panel in the source keeps the frame until the key of DD-55 (S3): right where f85 comes first or both
# ends are upright.
KEEPER_BY_SOURCE = {("rev", None), ("s", 0.)}
keeper_on_main = pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "S2: the first panel in the source keeps the frame, here the leaned end f0; the key of DD-55 is S3"))


def _plan(variant, value, up=(0., 0., 1.)):
    source, roles = (box(value) if variant == "box" else hanging_fin(value) if variant == "fin"
                     else rounded_wall(variant, value))
    context = run_pass_2_features(run_pass_1_relations(run_pass_0(source)), FeatureOptions(straighten_strips=False))
    plan = plan_quilts(run_pass_3_filters(context, FilterOptions(up)))
    patches = plan.context.topology_snapshot.patches
    names = {p: {roles[str(f)] for f in patch.source_face_ids} for p, patch in patches.items()}
    assert all(len(n) == 1 for n in names.values())
    names = {p: n.pop() for p, n in names.items()}
    pieces = [sorted(names[p] for p in q.patch_ids) for q in plan.topology.assembly.islands]
    return plan, names, pieces


def test_every_variant_is_built():
    assert len(UPRIGHT) == 8 and len(OTHER) == 11 and SPLIT_ON_MAIN <= set(UPRIGHT + OTHER)
    assert set(OPENED_AT_THE_KEEPER) <= set(UPRIGHT + OTHER) and KEEPER_BY_SOURCE < set(UPRIGHT)


@pytest.mark.parametrize("variant, value", UPRIGHT + OTHER)
def test_walls_are_frameless_and_ends_rigid(variant, value):
    plan, names, _ = _plan(variant, value)
    rigidity, structure = seam_rigidity(plan.context), inspect_chain_structure(plan.context)
    rigid = rigidity.planar_patch_ids - rigidity.warped_patch_ids
    framed = framed_patch_ids(rigidity, structure)
    walls, panels = ({p for p, n in names.items() if n in group} for group in (WALLS, PANELS))
    assert len(walls) >= 1 + (variant != "box") and len(panels) >= 2
    assert not walls & framed and panels <= rigid
    barriers = [d for d in plan.topology.assembly.decisions if d.outcome is StitchOutcome.FRAME_BARRIER
                and {names[d.first_patch_id], names[d.second_patch_id]} & PANELS]
    assert bool(barriers) is (value != 1)  # box1: the panels meet over rigid seams, it is no ring of panels
    plain, names, pieces = _plan(variant, value, up=None)
    sewn = {n for d in plain.topology.assembly.decisions if d.accepted
            for n in {names[d.first_patch_id], names[d.second_patch_id]} & CAPS
            if {names[d.first_patch_id], names[d.second_patch_id]} & PANELS}
    assert sewn == CAPS and len(pieces) == 1  # without the filter the caps are sewn to the panels: no ring


@pytest.mark.parametrize("variant, value", UPRIGHT + OTHER)
def test_walls_of_a_ring_of_panels_lie_in_one_piece(variant, value):
    _, _, pieces = _plan(variant, value)
    rings = [p for p in pieces if set(p) & (WALLS | PANELS)]
    if (variant, value) == ("box", 4):  # DD-55: the keeper with its two corners, two panels with one, the last alone
        # Four equal panels: the keeper is F1, the first in the source; Q3 and Q4 go to the first panel touching them.
        assert sorted(rings) == [["F1", "Q1", "Q2"], ["F2", "Q3"], ["F3", "Q4"], ["F4"]], f"{SPLIT}: {rings}"
        return
    walls = [p for p in rings if set(p) & WALLS]
    assert len(walls) == 1, f"{SPLIT}: {pieces}"
    assert variant == "box" or len(set(walls[0]) & PANELS) == 1


@pytest.mark.parametrize("variant, value", [case if case in KEEPER_BY_SOURCE else pytest.param(*case, marks=keeper_on_main)
                                            for case in UPRIGHT])
def test_an_upright_rectangular_end_keeps_the_frame(variant, value):
    _, _, pieces = _plan(variant, value)
    keepers = ("f0", "f85") if value == 0. else ("f85",)  # s=0: both ends upright, the tie goes on to the next keys
    assert any([k] + ["inner", "outer"] in [sorted(p) for p in pieces] and [{"f0", "f85"}.difference([k]).pop()]
               in pieces for k in keepers), f"{KEEPER}: {pieces}"


def _ring(plan):
    rings = [p.evidence for p in plan.accepted if p.scope.kind == "PANEL_RING"]
    assert len(rings) <= 1
    return rings[0] if rings else None


@pytest.mark.parametrize("variant, value", UPRIGHT + OTHER)
def test_the_plan_opens_a_ring_of_panels_at_the_panels_it_cuts_off(variant, value):
    plan, names, pieces = _plan(variant, value)
    ring, decisions = _ring(plan), plan.topology.assembly.decisions
    assert not [p for p in plan.accepted if p.scope.kind == "CYCLE_CUT"]
    assert not [n for n in plan.notes if n.startswith("CYCLE_CUT_DEFAULT_SOURCE_ORDER")]
    if value == 1:  # box1: its panels meet over rigid seams
        assert ring is None
        return
    panels = [p for p in plan.context.topology_snapshot.patches if names[p] in PANELS]
    assert ring.keeper == panels[0] and ring.cut_off == tuple(panels[1:])  # S2: the first in the source keeps it
    assert ring.key == "SOURCE_ORDER" and ring.tie
    keeper = next(p for p in pieces if names[ring.keeper] in p)
    assert set(keeper) - PANELS and not set(keeper) & PANELS - {names[ring.keeper]}
    opened = [d for d in decisions if d.chain_id in ring.openings]
    assert len(opened) == len(ring.openings) >= 2 and not any(d.accepted for d in opened)
    assert all({d.first_patch_id, d.second_patch_id} & set(ring.cut_off) for d in opened)
    sewn = [d for d in decisions if ring.keeper in (d.first_patch_id, d.second_patch_id)
            and {names[d.first_patch_id], names[d.second_patch_id]} & WALLS]
    assert sewn and all(d.accepted for d in sewn)


@pytest.mark.parametrize("variant, value", OPENED_AT_THE_KEEPER)
def test_a_cycle_opening_no_longer_cuts_the_keeper(variant, value, monkeypatch):
    plan, names, _ = _plan(variant, value)
    ring, structure = _ring(plan), inspect_chain_structure(plan.context)
    with monkeypatch.context() as m:
        m.setattr(seam_plan, "_panel_rings", lambda *_: ())
        opening, = (p.evidence for p in cycle_proposals(plan.context, structure))
    decision, = (d for d in plan.topology.assembly.decisions if d.chain_id == opening.cut)
    assert {names[decision.first_patch_id], names[decision.second_patch_id]} == {"f0", "outer"}
    assert ring.keeper in (decision.first_patch_id, decision.second_patch_id) and decision.accepted


@pytest.mark.parametrize("variant, value", UPRIGHT + OTHER)
def test_without_the_filter_there_is_no_ring_of_panels(variant, value):
    plan, _, pieces = _plan(variant, value, up=None)
    assert _ring(plan) is None and len(pieces) == 1
    structure = inspect_chain_structure(plan.context)
    cycles = {p.evidence.cut for p in plan.accepted if p.scope.kind == "CYCLE_CUT"}
    plain = build_islands(plan.context, transitions=structure.transitions, openings=cycles)
    assert [(d.chain_id, d.outcome, d.reason) for d in plan.topology.assembly.decisions] == [
        (d.chain_id, d.outcome, d.reason) for d in plain.decisions]
    assert [q.patch_ids for q in plan.topology.assembly.islands] == [q.patch_ids for q in plain.islands]


@pytest.mark.parametrize("ring", [False, True])
def test_a_panel_hanging_on_a_bridge_is_no_part_of_a_ring(ring):
    plan, names, pieces = _plan("fin", ring)
    rings = [p for p in plan.accepted if p.scope.kind == "PANEL_RING"]
    fin, = (p for p, n in names.items() if n == "f85")
    hanging, = (d for d in plan.topology.assembly.decisions if fin in (d.first_patch_id, d.second_patch_id))
    structure = inspect_chain_structure(plan.context)
    cycles = {p.evidence.cut for p in plan.accepted if p.scope.kind == "CYCLE_CUT"}
    plain = build_islands(plan.context, transitions=structure.transitions, openings=cycles)
    assert (hanging.outcome, hanging.reason) == next((d.outcome, d.reason) for d in plain.decisions
                                                     if d.chain_id == hanging.chain_id)  # the tree order
    if not ring:  # the cycle f0-w1-w2 holds one panel: no ring, the fin on w2 does not make one
        assert not rings and [(d.chain_id, d.outcome) for d in plan.topology.assembly.decisions] == [
            (d.chain_id, d.outcome) for d in plain.decisions]
        return
    (proposal,) = rings
    assert {names[p] for p in proposal.scope.patch_ids} == {"f0", "g", "w1", "w2"}
    assert {names[proposal.evidence.keeper], *(names[p] for p in proposal.evidence.cut_off)} == {"f0", "g"}
    assert hanging.chain_id not in proposal.evidence.openings and ["f85"] in pieces


@pytest.mark.parametrize("requested", [False, True])
def test_an_open_chain_of_panels_is_no_ring(requested):
    corner = _context(_corner(3., twist=.05).source_snapshot)  # f0, a twisted quarter cylinder f1, f7: an L
    plans = [plan_quilts(_with_requests(corner) if requested else corner)]
    for inner in (True, False):  # strip, wall, strip of a bevel: the JOIN seams are no links
        context, binding = _curved_input(lean=.001, bend=.6, top_bend=.8, inner=inner)
        plans.append(plan_quilts(context, binding))
    assert len(plans) == 3
    for plan in plans:
        assert not [p for p in plan.accepted if p.scope.kind == "PANEL_RING"]


@pytest.mark.parametrize("variant, value", (("rounded", None), ("box", 4)))
def test_seams_with_a_join_are_no_links_of_a_ring(variant, value):
    plan, _, _ = _plan(variant, value)
    assert _ring(plan) is not None
    filters, said = plan.context.filter_snapshot, {d.seam for d in plan.context.filter_snapshot.directives}
    joins = tuple(SeamDirective(a.chain_id, a.first_patch_id, a.second_patch_id, SeamDirectiveKind.JOIN, "requested")
                  for a in plan.context.relation_snapshot.patch_adjacencies.values()
                  if (a.chain_id, frozenset((a.first_patch_id, a.second_patch_id))) not in said)
    assert joins
    joined = replace(plan.context, filter_snapshot=replace(filters, directives=filters.directives + joins))
    assert not list(seam_plan._panel_rings(joined, inspect_chain_structure(joined)))


def test_a_wall_the_keeper_refuses_is_sewn_to_a_panel_cut_off_and_noted(monkeypatch):
    plan, names, _ = _plan("rounded", None)
    ring = _ring(plan)
    held = {d.chain_id for d in plan.topology.assembly.decisions
            if ring.keeper in (d.first_patch_id, d.second_patch_id) and {names[d.first_patch_id],
                                                                          names[d.second_patch_id]} & WALLS}
    assert len(held) == 2 and not [n for n in plan.notes if n.startswith("PANEL_RING_OPENING_SEWN")]
    gate = islands._gate

    def refused(source, topology, chain_id, *args, **kwargs):
        passed, reason, defects, tested = gate(source, topology, chain_id, *args, **kwargs)
        return (False, "REFUSED_IN_TEST", defects, tested) if chain_id in held else (passed, reason, defects, tested)

    monkeypatch.setattr(islands, "_gate", refused)
    plan, names, pieces = _plan("rounded", None)
    assert _ring(plan) == ring
    sewn = [d.chain_id for d in plan.topology.assembly.decisions if d.accepted and d.chain_id in ring.openings]
    assert sewn == [n.split()[1] for n in plan.notes if n.startswith("PANEL_RING_OPENING_SEWN")] and sewn
    assert ["f0"] in pieces and ["f85", "inner", "outer"] in pieces  # the opening is sewn last, not kept cut
