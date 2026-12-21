"""
Layer: tests

Rules:
- A ring of panels (G0 DD-55), planned as the button U plans it with the up
  axis +Z: the walls without a frame lie in one piece, and where an end is an
  upright rectangle it keeps the frame.
- The split and the keeper are separate tests; each fails on main for its stated reason.
"""

import pytest

from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime.islands import StitchOutcome, seam_rigidity
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.tests.fixtures.panel_rings import box, rounded_wall
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.user_filters.model import FilterOptions

UPRIGHT = (("rounded", None), ("s", 0.), ("s", .25), ("s", .5), ("s", .7), ("s", .9), ("rot", None), ("rev", None))
OTHER = (("f85norm", None), ("f85side", None), ("rhomb", .1), ("rhomb", .3), ("both", None), ("trap", None),
         ("noise", None), ("ramp", None), ("split", None), ("box", 4), ("box", 1))
SPLIT_ON_MAIN = {("s", 0.), ("s", .25), ("s", .5), ("s", .7), ("f85norm", None), ("f85side", None),
                 ("trap", None), ("noise", None), ("split", None), ("box", 4)}
SPLIT = "SPLIT: the frameless walls of the ring lie in more than one piece"
KEEPER = "KEEPER: the upright end f85 does not hold the walls"
WALLS, PANELS = {"outer", "inner", "Q1", "Q2", "Q3", "Q4"}, {"f0", "f85", "F1", "F2", "F3", "F4"}
CAPS = {"top", "bottom"}
split_on_main = pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "main: the greedy tree order (islands._tree_edge_priority, 3D seam length) gives the walls to both panels, "
    "the seams between them stay FRAME_BARRIER"))


def _plan(variant, value, up=(0., 0., 1.)):
    source, roles = box(value) if variant == "box" else rounded_wall(variant, value)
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


@pytest.mark.parametrize("variant, value", UPRIGHT + OTHER)
def test_walls_are_frameless_and_ends_rigid(variant, value):
    plan, names, _ = _plan(variant, value)
    rigidity, structure = seam_rigidity(plan.context), inspect_chain_structure(plan.context)
    rigid = rigidity.planar_patch_ids - rigidity.warped_patch_ids
    framed = rigid | {t.patch_id for t in structure.transitions}  # as wall_belts reads `framed`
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


@pytest.mark.parametrize("variant, value", [pytest.param(*case, marks=split_on_main) if case in SPLIT_ON_MAIN
                                            else case for case in UPRIGHT + OTHER])
def test_walls_of_a_ring_of_panels_lie_in_one_piece(variant, value):
    _, _, pieces = _plan(variant, value)
    rings = [p for p in pieces if set(p) & (WALLS | PANELS)]
    if (variant, value) == ("box", 4):  # DD-55: the keeper with its two corners, two panels with one, the last alone
        assert sorted(len(p) for p in rings) == [1, 2, 2, 3], f"{SPLIT}: {rings}"
        return
    walls = [p for p in rings if set(p) & WALLS]
    assert len(walls) == 1, f"{SPLIT}: {pieces}"
    assert variant == "box" or len(set(walls[0]) & PANELS) == 1


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "main: the longer 3D seam (islands._tree_edge_priority) gives the frame to the leaned end f0, "
    "or the greedy order splits the ring"))
@pytest.mark.parametrize("variant, value", UPRIGHT)
def test_an_upright_rectangular_end_keeps_the_frame(variant, value):
    _, _, pieces = _plan(variant, value)
    keepers = ("f0", "f85") if value == 0. else ("f85",)  # s=0: both ends upright, the tie goes on to the next keys
    assert any([k] + ["inner", "outer"] in [sorted(p) for p in pieces] and [{"f0", "f85"}.difference([k]).pop()]
               in pieces for k in keepers), f"{KEEPER}: {pieces}"
