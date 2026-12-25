"""
Layer: tests

Rules:
- The Joints layer of the overlay shows the decisions of the assembled plan, never an answer of its own.
- The angles decide, never the shape: a flat sheet cut along an arc is sewn, the rim of a capped cylinder is not.
- Each edge says its turn. At the sides of an accepted bevel that is the turn from wall to wall.
- A seam the plan opens for a ring of panels (G0 DD-55) reads the one reason of the record, not the assembly's.
- No production logic here.
"""

from dataclasses import replace
from math import cos, degrees, pi, sin

import pytest

from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands
from scaffold_core.pipeline.display.inspection import inspect_joints
from scaffold_core.pipeline.passes import run_pass_3_filters
from scaffold_core.pipeline.selection import bevel_turns
from scaffold_core.tests.fixtures.capped_cylinder import make_capped_cylinder_source
from scaffold_core.tests.fixtures.lattice_meshes import make_box_corner_source
from scaffold_core.tests.fixtures.planning import measured, plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_bevel_joins import _curved_input
from scaffold_core.tests.test_declared_form import _features
from scaffold_core.tests.test_panel_rings import _plan as _ring_plan
from scaffold_core.tests.test_profile_hinge import _corner
from scaffold_core.tests.test_selection import _beveled, _bound, _inside_out
from scaffold_core.tests.test_strip_profile import _sector
from scaffold_core.user_filters.model import FilterOptions, FilterSnapshot, SeamDirective, SeamDirectiveKind

UP = (0., 0., 1.)
BY_RULE = "line | line · vertical apart from horizontal"


def _said(*plan):
    """Every joint as (chain, style, the shapes of its sides and the reason)."""
    return [(chain, style, f"{a} | {b}" + f" · {why}" * bool(why)) for chain, style, _, ((a, _), (b, _)), why in
            inspect_joints(*plan)]


def _planned(context, binding=None):
    plan = plan_quilts(context, binding)
    joints = _said(plan.context, plan.topology.assembly)
    assert {c for c, style, _ in joints if style == "Sewn"} == plan.topology.stitched_chain_ids
    return {chain: (style, caption) for chain, style, caption in joints}, plan


def _joints(source, up=None):
    return sorted(_planned(run_pass_3_filters(_features(source), FilterOptions(world_up=up)))[0].values())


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


def _directed(context, kind):
    adjacency, = context.relation_snapshot.patch_adjacencies.values()
    directive = SeamDirective(adjacency.chain_id, adjacency.first_patch_id, adjacency.second_patch_id, kind, "TEST")
    return replace(context, filter_snapshot=FilterSnapshot(directives=(directive,)))


@pytest.mark.parametrize("up", (None, UP))
def test_two_curves_are_sewn_or_cut_by_their_angles(up):
    assert _joints(_arc_cut_sheet(), up) == [("Sewn", "curve | curve")]
    assert _joints(_coin(), up) == [("Must cut", "curve | curve · angles")]


def _arch(steps=8):
    """The top of an arch: a quarter ring with the reveal inside it and the face outside it, a seam along each arc."""
    turn = [i * pi / 2 / steps for i in range(steps + 1)]
    points = {f"{row}{i}": (r * cos(t), y, r * sin(t)) for i, t in enumerate(turn)
              for row, r, y in (("i", 1., 0.), ("o", 2., 0.), ("I", 1., 1.), ("O", 2., 1.))}
    pairs = [(i, i + 1) for i in range(steps)]
    faces = [(f"{a}{i}", f"{b}{i}", f"{b}{j}", f"{a}{j}") for a, b in ("io", "Ii", "oO") for i, j in pairs]
    return _mesh("arch", points, faces, tuple((f"{row}{i}", f"{row}{j}") for row in "io" for i, j in pairs))


def _turns(source):
    """At each joint the whole degrees of its edges, and its sides: the shape and the whole degrees of its bends."""
    plan = plan_quilts(run_pass_3_filters(_features(source), FilterOptions()))
    whole = lambda turns: [round(degrees(t)) for t in turns]
    return sorted((whole(turns), sorted((shape, *whole(bends)) for shape, bends in sides))
                  for *_, turns, sides, _ in inspect_joints(plan.context, plan.topology.assembly))


@pytest.mark.parametrize("turned, angle", ((lambda source: source, 90), (_inside_out, -90)), ids=("outside", "inside out"))
def test_an_arch_says_its_corner_and_which_way_its_outline_bends(turned, angle):
    # Seven bends of 11.25 degrees: the ring is hollow along its inner arc and bulges along the outer one.
    assert _turns(turned(_arch())) == [([angle] * 8, [("curve", *bends), ("line", 0, 0)]) for bends in ((0, -79), (79, 0))]


def test_an_outline_that_bends_both_ways_says_both():
    wave = [f"w{i}" for i in range(17)]
    points = {v: (i / 4., .3 * sin(i * pi / 8), 0.) for i, v in enumerate(wave)}
    points.update(a=(0., -2., 0.), b=(4., -2., 0.), c=(4., 2., 0.), d=(0., 2., 0.))
    source = _mesh("wave", points, [("a", "b", *wave[::-1]), (*wave, "c", "d")], tuple(zip(wave, wave[1:])))
    (flat, ((_, hollow, bulge), other)), = _turns(source)
    assert flat == [0] * 16 and hollow > 45 and bulge < -45 and other == ("curve", -bulge, -hollow)


@pytest.mark.parametrize("name, seams, partial", (("a_cube_s1", 48, 45), ("a_cube_s3", 48, 15)))
def test_both_sides_of_a_bevel_say_the_corner_between_the_walls(name, seams, partial):
    context = run_pass_3_filters(_features(_beveled(name)), FilterOptions(world_up=UP))
    plan = plan_quilts(context, _bound(context))
    strips = plan.structure.bevel_transitions
    across = {side.edge_id: turn for strip, turns in zip(strips, bevel_turns(plan.context, strips))
              for *pair, (turn, _) in zip(strip.strip.rail_a, strip.strip.rail_b, turns) for side in pair}
    sides = {side.edge_id for strip in strips for side in strip.strip.rail_a + strip.strip.rail_b}
    facts = plan.context.geometry_facts.chain_facts
    for given, angle in ((across, 90), ((), partial)):
        said = {chain: [round(degrees(t)) for t in turns] for chain, _, turns, *_ in
                inspect_joints(plan.context, plan.topology.assembly, plan.accepted, given)}
        found = [said[chain] for chain in said if {s.source_edge_id for s in facts[chain].segments} & sides]
        assert len(said) == seams and found == [[angle]] * 24


@pytest.mark.parametrize("lying", (False, True))
@pytest.mark.parametrize("up", (None, UP))
def test_the_rims_of_a_capped_cylinder_must_be_cut_standing_and_lying(lying, up):
    # Standing, the filter cuts both rims too. The tube's own vertical seam is no joint: one patch on both sides.
    source = make_capped_cylinder_source()
    if lying:
        source = replace(source, vertices={k: replace(v, position=v.position[2:] + v.position[:2])
                                           for k, v in source.vertices.items()})
    assert _joints(source, up) == [("Must cut", "line | curve · angles")] * 2


def test_a_wall_and_its_ceiling_are_cut_by_the_rule_alone():
    points = dict(a=(0., 0., 0.), b=(3., 0., 0.), c=(3., 0., 2.), d=(0., 0., 2.), e=(3., 4., 2.), f=(0., 4., 2.))
    room = _mesh("room", points, [tuple("abcd"), tuple("dcef")], (tuple("cd"),))
    assert _joints(room, UP) == [("Cut by rule", BY_RULE)] and _joints(room) == [("Sewn", "line | line")]


def test_the_last_seam_of_a_box_corner_is_cut_by_the_layout():
    # Any two of the three can be sewn: the form does not force the one that is left.
    assert _joints(make_box_corner_source()) == [("Cut by layout", "line | line · cycle")] + [("Sewn", "line | line")] * 2


def test_a_cut_the_plan_adds_while_assembling_is_shown():
    context, binding = _curved_input()
    chain = "chain:e_v11_v51"
    assert chain not in {d.chain_id for d in context.filter_snapshot.directives if d.kind is SeamDirectiveKind.SPLIT}
    joints, _ = _planned(context, binding)
    assert joints[chain][0] == "Cut by rule" and joints[chain][1].endswith(" · Join Bevels: inclined belt support")


def test_a_strip_that_leaves_its_neighbours_is_cut_by_the_layout():
    assert _joints(_sector(False, .4)) == [("Cut by layout", "line | line · leaving strip")] * 2
    assert _joints(_sector(False, 0.)) == [("Sewn", "line | line")] * 2


def test_a_join_the_angles_refuse_is_no_seam():
    joints, plan = _planned(_directed(_features(_coin()), SeamDirectiveKind.JOIN))
    decision, = plan.topology.assembly.decisions
    assert decision.directive.kind is SeamDirectiveKind.JOIN
    assert list(joints.values()) == [("Must cut", "curve | curve · angles")]


@pytest.mark.parametrize("outcome", (StitchOutcome.GATE, StitchOutcome.SPLIT))
def test_a_missing_angle_is_no_must(outcome):
    context = _directed(_features(_coin()), SeamDirectiveKind.SPLIT)
    assembly = build_islands(context, *measured(context))
    decision, = assembly.decisions
    missing = replace(decision, outcome=outcome, gate_accepted=False, gate_reason="missing angle data at a0",
                      measured_defects=decision.measured_defects[1:])
    (_, style, caption), = _said(context, replace(assembly, decisions=(missing,)))
    assert (style, caption) == ("Cut by layout", "curve | curve · missing angle data at a0")


def test_a_borderline_line_under_a_split_reads_must():
    # The limit inspect_joints names: at 4096 m the paired line proof accepts the angles, a SPLIT skips it.
    context = _corner(4096., .0006)
    styles = [style for c in (context, _directed(context, SeamDirectiveKind.SPLIT))
              for _, style, _ in _said(c, build_islands(c, *measured(c)))]
    assert styles == ["Cut by layout", "Must cut"]


RING = "line | line · panel cut off: second frame of the ring"


def test_the_seams_of_a_panel_cut_off_a_ring_read_the_one_reason_of_the_plan():
    # rounded_wall with the up axis +Z: f85 keeps the frame, f0 is cut off at its two seams with the walls (DD-55).
    plan, names, pieces = _ring_plan("rounded", None)
    ring, = (p.evidence for p in plan.accepted if p.scope.kind == "PANEL_RING")
    assert (names[ring.keeper], [names[p] for p in ring.cut_off]) == ("f85", ["f0"]) and ["f0"] in pieces
    joints = {c: (style, caption) for c, style, caption in
              _said(plan.context, plan.topology.assembly, plan.accepted)}
    walls = {d.chain_id for d in plan.topology.assembly.decisions
             if {names[d.first_patch_id], names[d.second_patch_id]} & {"outer", "inner"}
             and "f0" in (names[d.first_patch_id], names[d.second_patch_id])}
    assert len(walls) == 2 and walls == set(ring.openings)
    assert [joints[c] for c in sorted(walls)] == [("Cut by layout", RING)] * 2
    assert sum(caption == RING for _, caption in joints.values()) == 2  # no other seam reads it
    # Without the record the assembly's own outcome shows: the frame barrier the ring met on the walls.
    bare = dict((c, caption) for c, _, caption in _said(plan.context, plan.topology.assembly))
    assert [bare[c] for c in sorted(walls)] == ["line | line · frame barrier"] * 2


def test_a_ring_of_walls_opened_by_a_cycle_opening_reads_as_before():
    # The pair: a figure eight has no ring of panels; its two CycleOpenings read what the assembly met.
    plan, _, _ = _ring_plan("eight", None)
    assert not [p for p in plan.accepted if p.scope.kind == "PANEL_RING"]
    cycles = {p.evidence.cut for p in plan.accepted if p.scope.kind == "CYCLE_CUT"}
    with_plan = _said(plan.context, plan.topology.assembly, plan.accepted)
    assert len(cycles) == 2 and with_plan == _said(plan.context, plan.topology.assembly)
    assert {style for c, style, _ in with_plan if c in cycles} == {"Cut by layout"}
    assert not [caption for _, _, caption in with_plan if caption == RING]
