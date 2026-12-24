"""
Layer: tests

Rules:
- A ring of panels (G0 DD-55), planned as the button U plans it with the up
  axis +Z: the walls without a frame lie in one piece, and where an end is an
  upright rectangle it keeps the frame.
- The split and the keeper are separate tests. The plan opens the ring at the panels it cuts off (gate ring-frame
  S2); the key of DD-55 chooses the keeper (S3): the corners of the walls at its seams closest to right, then the
  longer seam, then the source order.
"""

from dataclasses import replace
from math import pi

import pytest

from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime import islands
from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands, seam_rigidity
from scaffold_core.pipeline import seam_plan
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.seam_plan import cycle_proposals, framed_patch_ids
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.tests.fixtures.panel_rings import box, figure_eight, hanging_fin, rounded_wall
from scaffold_core.tests.fixtures.planning import measured, plan_quilts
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
# The keeper, the key that chose it and whether the first key tied (S3). The largest departure from a right angle of
# the wall corners at the seams of each end, f0 / f85, measured on these meshes:
KEEPERS = {
    **{case: ("f85", "CORNER", False) for case in UPRIGHT},  # f85 0; f0 0.50 (s=0) to 4.66 degrees
    # f0 at s=0 is upright but sheared 0.5 degrees in its plane: the end is oblique to the walls (RUN_OUTER is not
    # RUN_INNER), so the lean along the walls keeps a part in its plane. Both ends upright never tie here.
    ("f85norm", None): ("f0", "CORNER", False),  # f85 leans along its normal: 4.38 against 0.50
    ("f85side", None): ("f0", "CORNER", False),  # f85 sheared in its plane: 2.31 against 0.50
    ("rhomb", .1): ("f0", "CORNER", False),  # f85 shifted aside by 0.1 of its height: 3.48 against 0.50
    ("rhomb", .3): ("f0", "CORNER", False),  # by 0.3: 15.06 against 0.50
    ("both", None): ("f85", "CORNER", False),  # both lean: f85 4.38 against f0 4.66, neither upright
    # The stated limit of DD-55: a trapezoid end with sloped sides meets the walls as square as an upright end, here
    # squarer (0.24 against f0 0.50), and keeps the frame.
    ("trap", None): ("f85", "CORNER", False),
    ("noise", None): ("f85", "CORNER", False),  # the upright end keeps it: 0.38 (rim raised 5 mm) against 0.50
    ("ramp", None): ("f85", "CORNER", False),  # the upright tall end keeps it: 1.14 against 12.12 at the low end
    ("split", None): ("f85", "CORNER", False),  # both lean as in `both`: 4.38 against 4.66
    ("box", 4): ("F1", "SOURCE_ORDER", True),  # four right-angled panels of one height: the first in the source
}


def _plan(variant, value, up=(0., 0., 1.), shift=None, height=3., first=None):
    """first: the name of the patch whose faces come first in the source."""
    source, roles = (box(value) if variant == "box" else hanging_fin(value, height) if variant == "fin"
                     else figure_eight(panels=value or 1) if variant == "eight"
                     else rounded_wall(variant, value, shift))
    if first:
        faces = tuple(sorted(source.faces, key=lambda f: roles[str(f)] != first))
        source = replace(source, faces={f: source.faces[f] for f in faces}, selected_face_ids=faces)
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
    assert set(OPENED_AT_THE_KEEPER) <= set(UPRIGHT + OTHER) and set(KEEPERS) == set(UPRIGHT + OTHER) - {("box", 1)}


@pytest.mark.parametrize("variant, value", UPRIGHT + OTHER)
def test_walls_are_frameless_and_ends_rigid(variant, value):
    plan, names, _ = _plan(variant, value)
    rigidity, structure = seam_rigidity(plan.context), inspect_chain_structure(plan.context)
    rigid = rigidity.planar_patch_ids - rigidity.warped_patch_ids
    framed = framed_patch_ids(structure)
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


@pytest.mark.parametrize("variant, value", UPRIGHT)
def test_an_upright_rectangular_end_keeps_the_frame(variant, value):
    _, _, pieces = _plan(variant, value)
    assert ["f85", "inner", "outer"] in [sorted(p) for p in pieces] and ["f0"] in pieces, f"{KEEPER}: {pieces}"


@pytest.mark.parametrize("variant, value, shift", [("noise", None, (40., -70., 25.)), ("trap", None, (-60., 30., -45.))])
def test_the_keeper_does_not_depend_on_the_place_of_the_mesh(variant, value, shift):
    plan, names, _ = _plan(variant, value)
    moved, moved_names, _ = _plan(variant, value, shift=shift)
    ring, there = _ring(plan), _ring(moved)
    assert (names[ring.keeper], ring.key, ring.tie) == KEEPERS[variant, value]
    assert (moved_names[there.keeper], there.key, there.tie, there.notes) == (*KEEPERS[variant, value], ())


def _with_corners(plan, names, angles, lengths=None):
    """The context of the plan where every corner of a wall at an end of its seam with the end `n` has the angle
    angles[n]; without angles[n] those corners are dropped, as unmeasured ones. lengths[n]: the 3D length of those
    seams."""
    relations = plan.context.relation_snapshot
    use_of = {e.id: e.patch_chain_id for e in relations.patch_chain_directional_evidence}
    end_of = {use: names[panel] for a in relations.patch_adjacencies.values()
              for panel, free, use in ((a.first_patch_id, a.second_patch_id, a.second_patch_chain_id),
                                       (a.second_patch_id, a.first_patch_id, a.first_patch_chain_id))
              if names[panel] in ("f0", "f85") and names[free] in WALLS}
    corners, touched = [], 0
    for c in relations.run_corner_relations:
        ends = {end_of.get(use_of[c.first_directional_evidence_id]), end_of.get(use_of[c.second_directional_evidence_id])}
        end = (ends - {None} or {None}).pop()
        if end is None:
            corners.append(c)
        else:
            touched += 1
            corners += [replace(c, interior_angle_sum=angles[end])] if end in angles else []
    assert touched == 8 and len(corners) == len(relations.run_corner_relations) - 4 * (len(angles) < 2)  # 2 seams x 2
    seams = {k: a if not lengths or {names[a.first_patch_id], names[a.second_patch_id]}.isdisjoint(WALLS)
             else replace(a, shared_length=lengths.get(names[a.first_patch_id], lengths.get(names[a.second_patch_id],
                                                                                              a.shared_length)))
             for k, a in relations.patch_adjacencies.items()}
    relations = replace(relations, run_corner_relations=tuple(corners), patch_adjacencies=seams)
    context = replace(plan.context, relation_snapshot=relations)
    (ring, _), = seam_plan._panel_rings(context, inspect_chain_structure(context))
    return ring


@pytest.mark.parametrize("variant", ["rounded", "rev"])
@pytest.mark.parametrize("beyond", [False, True])
def test_corners_equal_within_the_structural_tolerance_give_way_to_the_longer_seam(variant, beyond):
    # f0 is the longer end (4.368 m against 4.354, far beyond the tolerance); rev puts f85 first in the source.
    plan, names, _ = _plan(variant, None)
    departure = STRUCTURAL_TOLERANCE * (1.001 if beyond else .999)
    ring = _with_corners(plan, names, {"f0": pi / 2 + departure, "f85": 3 * pi / 2})  # f85 a reflex right angle
    assert (names[ring.keeper], ring.key, ring.tie) == (("f85", "CORNER", False) if beyond else ("f0", "LENGTH", True))


@pytest.mark.parametrize("variant", ["rounded", "rev"])
@pytest.mark.parametrize("beyond", [False, True])
def test_lengths_equal_within_the_structural_tolerance_of_the_longest_give_way_to_the_source(variant, beyond):
    plan, names, _ = _plan(variant, None)
    longer = 4. * (1 + STRUCTURAL_TOLERANCE * (1.001 if beyond else .999))
    ring = _with_corners(plan, names, {"f0": pi / 2, "f85": pi / 2}, {"f0": longer, "f85": 4.})
    first = "f85" if variant == "rev" else "f0"
    assert (names[ring.keeper], ring.key, ring.tie) == (("f0", "LENGTH", True) if beyond
                                                        else (first, "SOURCE_ORDER", True))


@pytest.mark.parametrize("variant", ["rounded", "rev"])
def test_a_corner_without_a_measured_angle_gives_way_to_the_longer_seam_with_a_note(variant):
    plan, names, _ = _plan(variant, None)
    ring = _with_corners(plan, names, {"f85": pi / 2})  # the corners at the seams of f0 are not measured
    f0, = (p for p, n in names.items() if n == "f0")
    # The length, the first key read, decides alone: no tie.
    assert (names[ring.keeper], ring.key, ring.tie, ring.notes) == ("f0", "LENGTH", False,
                                                                    (f"PANEL_RING_CORNER_UNMEASURED {f0}",))


def _cut_only_by_openings(plan, proposal):
    """Every seam left cut inside the group of the ring is an opening of its record: none was cut by the tree order."""
    cut = {d.chain_id for d in plan.topology.assembly.decisions
           if not d.accepted and {d.first_patch_id, d.second_patch_id} <= proposal.scope.patch_ids}
    return cut == set(proposal.evidence.openings) and cut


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
    panels = [names[p] for p in plan.context.topology_snapshot.patches if names[p] in PANELS]
    assert (names[ring.keeper], ring.key, ring.tie, ring.notes) == (*KEEPERS[variant, value], ())
    assert [names[p] for p in ring.cut_off] == [p for p in panels if p != names[ring.keeper]]  # box4: a tie of all
    keeper = next(p for p in pieces if names[ring.keeper] in p)
    assert set(keeper) - PANELS and not set(keeper) & PANELS - {names[ring.keeper]}
    opened = [d for d in decisions if d.chain_id in ring.openings]
    assert len(opened) == len(ring.openings) >= 2 and not any(d.accepted for d in opened)
    assert all({d.first_patch_id, d.second_patch_id} & set(ring.cut_off) for d in opened)
    sewn = [d for d in decisions if ring.keeper in (d.first_patch_id, d.second_patch_id)
            and {names[d.first_patch_id], names[d.second_patch_id]} & WALLS]
    assert sewn and all(d.accepted for d in sewn)
    assert _cut_only_by_openings(plan, next(p for p in plan.accepted if p.scope.kind == "PANEL_RING"))


@pytest.mark.parametrize("by_source", [False, True])
@pytest.mark.parametrize("variant, value", OPENED_AT_THE_KEEPER)
def test_a_cycle_opening_no_longer_cuts_the_keeper(variant, value, by_source, monkeypatch):
    # The key keeps f85 here and opens the ring at f0, where the CycleOpening was. With the keeper of S2, the first
    # in the source f0, the CycleOpening would cut the keeper: the ring takes none.
    with monkeypatch.context() as m:
        if by_source:
            m.setattr(seam_plan, "_keeper_order", lambda context, panels, seams: (panels, "SOURCE_ORDER", True, ()))
        plan, names, _ = _plan(variant, value)
        ring, structure = _ring(plan), inspect_chain_structure(plan.context)
        m.setattr(seam_plan, "_panel_rings", lambda *_: ())
        opening, = (p.evidence for p in cycle_proposals(plan.context, structure))
    decision, = (d for d in plan.topology.assembly.decisions if d.chain_id == opening.cut)
    assert {names[decision.first_patch_id], names[decision.second_patch_id]} == {"f0", "outer"}
    assert names[ring.keeper] == ("f0" if by_source else "f85")
    assert decision.accepted is by_source and (decision.chain_id in ring.openings) is not by_source


@pytest.mark.parametrize("variant, value", UPRIGHT + OTHER)
def test_without_the_filter_there_is_no_ring_of_panels(variant, value):
    plan, _, pieces = _plan(variant, value, up=None)
    assert _ring(plan) is None and len(pieces) == 1
    structure = inspect_chain_structure(plan.context)
    cycles = {p.evidence.cut for p in plan.accepted if p.scope.kind == "CYCLE_CUT"}
    plain = build_islands(plan.context, *measured(plan.context), transitions=structure.transitions, openings=cycles)
    assert [(d.chain_id, d.outcome, d.reason) for d in plan.topology.assembly.decisions] == [
        (d.chain_id, d.outcome, d.reason) for d in plain.decisions]
    assert [q.patch_ids for q in plan.topology.assembly.islands] == [q.patch_ids for q in plain.islands]


@pytest.mark.parametrize("height", [3., .8])  # .8: the seam of the fin, 1 m, is longer than the seams of the ring
def test_a_panel_hanging_on_a_bridge_is_no_ring_and_no_keeper(height):
    # The cycle f0-w1-w2 holds one panel: no ring, the fin on w2 does not make one; the tree order as main.
    plan, names, pieces = _plan("fin", False, height=height)
    structure = inspect_chain_structure(plan.context)
    cycles = {p.evidence.cut for p in plan.accepted if p.scope.kind == "CYCLE_CUT"}
    plain = build_islands(plan.context, *measured(plan.context), transitions=structure.transitions, openings=cycles)
    assert not [p for p in plan.accepted if p.scope.kind == "PANEL_RING"]
    assert [(d.chain_id, d.outcome, d.reason) for d in plan.topology.assembly.decisions] == [
        (d.chain_id, d.outcome, d.reason) for d in plain.decisions]


@pytest.mark.parametrize("backwards", [False, True])
@pytest.mark.parametrize("height", [3., .8])
def test_a_panel_hanging_on_a_bridge_of_a_ring_is_cut_off_by_an_opening(height, backwards, monkeypatch):
    # The group of the ring is f0, g, w1, w2 and the fin f85 on w2; the cycle f0-w1-g-w2 holds the candidates.
    # backwards: a key that puts the fin, the last in the source, first; it still orders the candidates alone.
    if backwards:
        monkeypatch.setattr(seam_plan, "_keeper_order", lambda context, panels, seams: (
            panels[::-1], "SOURCE_ORDER", True, ()))
    plan, names, pieces = _plan("fin", True, height=height)
    proposal, = (p for p in plan.accepted if p.scope.kind == "PANEL_RING")
    ring = proposal.evidence
    fin, = (p for p, n in names.items() if n == "f85")
    hanging, = (d for d in plan.topology.assembly.decisions if fin in (d.first_patch_id, d.second_patch_id))
    assert {names[p] for p in proposal.scope.patch_ids} == {"f0", "f85", "g", "w1", "w2"}
    assert names[ring.keeper] in {"f0", "g"} and [names[p] for p in ring.cut_off][-1] == "f85"  # not the keeper
    assert hanging.chain_id in ring.openings and not hanging.accepted and ["f85"] in pieces
    keeper = next(p for p in pieces if names[ring.keeper] in p)
    assert {"w1", "w2"} <= set(keeper) and len(pieces) == 3  # the walls whole with the one keeper
    assert _cut_only_by_openings(plan, proposal)


def test_two_rings_meeting_in_one_frameless_wall_are_no_ring_of_panels():
    # A figure eight: no bridge in the links, yet no simple cycle passes through both panels.
    plan, names, _ = _plan("eight", None)
    rigidity, structure = seam_rigidity(plan.context), inspect_chain_structure(plan.context)
    walls = {p for p, n in names.items() if n[0] in "WX"}
    assert len(walls) == 5 and not walls & framed_patch_ids(structure)
    assert {names[p] for p in rigidity.planar_patch_ids - rigidity.warped_patch_ids} == {"P1", "P2"}
    assert _ring(plan) is None
    cycles = {p.evidence.cut for p in plan.accepted if p.scope.kind == "CYCLE_CUT"}
    plain = build_islands(plan.context, *measured(plan.context), transitions=structure.transitions, openings=cycles)
    assert len(cycles) == 2 and [(d.chain_id, d.outcome, d.reason) for d in plan.topology.assembly.decisions] == [
        (d.chain_id, d.outcome, d.reason) for d in plain.decisions]
    assert [q.patch_ids for q in plan.topology.assembly.islands] == [q.patch_ids for q in plain.islands]


@pytest.mark.parametrize("first", (None, "X"))
def test_two_rings_of_panels_in_one_frameless_wall_are_one_ring_with_one_keeper(first):
    # The figure eight with two panels on each cycle, P and G: one group, one record, one keeper for both cycles.
    # First in the source, X is also the first patch of its seams to the walls Wa1 and Wa2: a join that does not look
    # up the root of X would keep the last of them alone.
    plan, names, pieces = _plan("eight", 2, first=first)
    seams = {(names[a.first_patch_id], names[a.second_patch_id])
             for a in plan.context.relation_snapshot.patch_adjacencies.values()}
    assert ("X", "Wa2") in seams and (("X", "Wa1") if first else ("Wa1", "X")) in seams
    rigidity = seam_rigidity(plan.context)
    assert {names[p] for p in rigidity.planar_patch_ids - rigidity.warped_patch_ids} == {"P1", "P2", "G1", "G2"}
    assert not [p for p in plan.accepted if p.scope.kind == "CYCLE_CUT"]
    proposal, = (p for p in plan.accepted if p.scope.kind == "PANEL_RING")
    ring = proposal.evidence
    assert {names[p] for p in proposal.scope.patch_ids} == {"P1", "P2", "G1", "G2", "Wa1", "Wa2", "Wb1", "Wb2", "X"}
    assert len({ring.keeper, *ring.cut_off}) == 4
    keeper = next(p for p in pieces if names[ring.keeper] in p)
    assert {"Wa1", "X", "Wa2"} <= set(keeper)  # the wall shared by both cycles lies whole with the keeper
    walls = [p for p in pieces if set(p) & {"Wa1", "Wa2", "Wb1", "Wb2", "X"}]
    assert len(walls) == 2 and all(len(set(p) & {"P1", "P2", "G1", "G2"}) == 1 for p in walls)  # Wb of the other
    assert _cut_only_by_openings(plan, proposal)  # Wb of the other cycle: to its first panel by the key


def test_two_parallel_links_are_a_cycle_and_one_link_a_bridge():
    blocks = seam_plan._blocks([("a", "p", "q"), ("b", "p", "q"), ("c", "q", "r"), ("d", "r", "s"), ("e", "s", "q")])
    assert sorted(map(sorted, blocks)) == [["a", "b"], ["c", "d", "e"]]
    assert seam_plan._blocks([("a", "p", "q")]) == [{"a"}]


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
    assert names[ring.keeper] == "f85"  # the opening is sewn last, not kept cut: the panel cut off takes the walls
    assert ["f85"] in pieces and ["f0", "inner", "outer"] in pieces
