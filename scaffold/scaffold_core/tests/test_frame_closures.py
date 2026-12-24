"""
Layer: tests

Rules:
- Check the chosen tree, redundant seams and real cuts before UV placement.
- Exercise the same immutable decisions through the filter planners and solve.
"""

from dataclasses import asdict, replace
from math import cos, pi, radians, sin
import pickle
from random import Random

import pytest

from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.cylinder_tube import make_cylinder_tube_without_caps_with_one_seam_source
from scaffold_core.tests.fixtures.planning import cycle_openings, measured, plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_bevel_joins import _curved_input
from scaffold_core.tests.test_lattice_invariance import TEN_PLACES, _f32, turned
from scaffold_core.tests.test_slope_bands import _pitch
from scaffold_core.user_filters.model import FilterOptions, FilterSnapshot, SeamDirective, SeamDirectiveKind


@pytest.mark.parametrize("width,height", [(.001, 4.), (.01, 100.), (1., 2.)])
def test_a_long_slit_is_not_permission_to_weld_a_narrow_tube(width, height):
    points = {f"{i}{j}": (width*x, width*y, height*j)
              for i, (x, y) in enumerate(((0, 0), (1, 0), (1, 1), (0, 1))) for j in (0, 1)}
    faces = [(f"{i}0", f"{k}0", f"{k}1", f"{i}1") for i in range(4) for k in ((i+1) % 4,)]
    mesh = _mesh("tube", points, faces, [(f"{i}0", f"{i}1") for i in range(4)])
    context = run_pass_3_filters(run_pass_2_features(run_pass_1_relations(run_pass_0(mesh))),
                                 FilterOptions((0., 0., 1.)))
    unplanned, = (d for d in build_islands(context, *measured(context)).decisions if not d.accepted)
    assert unplanned.closure.reason == "STATION_GAP"
    plan = plan_quilts(context)
    decision, = (d for d in plan.topology.assembly.decisions if not d.accepted)
    assert decision.outcome is StitchOutcome.CYCLE and decision.directive is None
    assert cycle_openings(plan)[0].cut == decision.chain_id
    assert plan.topology.uv_cut_chain_ids == (decision.chain_id,)
    result, _ = solve_quilts(plan, structural_rows=True)
    assert len({p.uv for p in result.vertices}) >= 8


@pytest.mark.parametrize("extra", [0., 300., 3000.])
@pytest.mark.parametrize("overrun", [-.0001, .0001, .004])
def test_remote_shell_cannot_change_a_local_overlap(extra, overrun):
    xy = ((0, 0), (3, 0), (3, 3), (2, 3), (2, 1), (1, 1), (1, 3), (0, 3))
    points = {str(i): (x, 0., z) for i, (x, z) in enumerate(xy)}
    points.update(a=(2., 1.+overrun, 1.), b=(2., 1.+overrun, 3.))
    faces = [tuple("01234567"), ("4", "3", "b", "a")]
    if extra:
        points.update(x=(extra, 0., 0.), y=(extra+1., 0., 0.), z=(extra, 0., 1.))
        faces.append(("x", "y", "z"))
    mesh = _mesh("reveal", points, faces, [("3", "4")])
    context = run_pass_1_relations(run_pass_0(mesh))
    decision, = build_islands(context, *measured(context)).decisions
    assert decision.overlap_checked
    # The assembly budget is 1 mm per metre: 0.1 mm of a panel 1 x 2 m is within it, 4 mm is not.
    assert decision.outcome is (StitchOutcome.OVERLAP if overrun > .001 else StitchOutcome.TREE)


def _slot(strips, width, gap, height, both=True):
    """Two walls on one base with a slot between them. Strips of the width go from both walls, or from one, into
    the slot; unfolded, the two rows of strips meet in it, 2 * strips * width wide."""
    left, right = [(-2., 0.), (0., 0.)], [(2. + gap, 0.), (gap, 0.)]
    for side, sign, count in ((left, 1, strips), (right, -1, strips if both else 0)):
        for i in range(count):
            (x, y), turn = side[-1], radians(90 + 3 * i)
            side.append((x - sign * width * cos(turn), y + width * sin(turn)))
    points, faces, seams = {"p": (-2., 0., -1.), "q": (2. + gap, 0., -1.)}, [], [("l0b", "l1b"), ("r1b", "r0b")]
    for name, side in (("l", left), ("r", right)):
        for i, (x, y) in enumerate(side):
            points[f"{name}{i}b"], points[f"{name}{i}t"] = (x, y, 0.), (x, y, height)
        for i in range(len(side) - 1):
            face = (f"{name}{i}b", f"{name}{i+1}b", f"{name}{i+1}t", f"{name}{i}t")
            faces.append(face if name == "l" else face[::-1])
            seams += [(f"{name}{i}b", f"{name}{i}t")] if i else []
    faces.append(("p", "q", "r0b", "r1b", "l1b", "l0b"))
    return _mesh("slot", points, faces, seams)


@pytest.mark.parametrize("strips", [1, 5, 20])
def test_narrow_strips_never_hide_an_overlap_however_many_they_are(strips):
    # Strips 8 mm wide and 10 m long: a budget on their length would let each lie on another whole.
    def islands(gap, both=True):
        context = run_pass_1_relations(run_pass_0(_slot(strips, .008, gap, 10., both)))
        return len(build_islands(context, *measured(context)).islands)

    assert islands(.016 * strips) == islands(.008 * strips, both=False) == 1
    # Half a row over the other, half a millimetre, and half a millimetre over the wide wall.
    assert islands(.008 * strips) == islands(.016 * strips - .0005) == islands(.008 * strips - .0005, both=False) == 2


@pytest.mark.parametrize("gap,islands", [(.4, 1), (.3999, 1), (.39, 2)])
def test_panels_that_meet_in_a_slot_are_judged_alike_in_ten_places(gap, islands):
    source = _slot(1, .2, gap, 3.)
    for degrees, shift in TEN_PLACES:
        vertices = {k: replace(v, position=_f32(tuple(a + b for a, b in zip(turned(v.position, degrees), shift))))
                    for k, v in source.vertices.items()}
        context = run_pass_1_relations(run_pass_0(replace(source, vertices=vertices)))
        assembly = build_islands(context, *measured(context))
        assert len(assembly.islands) == islands, (degrees, shift)


def _facade(noise, bevel):
    rnd = Random(7)
    positions = {}
    for row, z in (("b", 0.), ("m", 1.5), ("t", 3.)):
        for i in ((0, 3) if row == "t" else range(4)):
            positions[f"{row}{i}"] = tuple(x + rnd.uniform(-noise, noise) for x in (2. * i, 0., z))
    faces = [(f"b{i}", f"b{i+1}", f"m{i+1}", f"m{i}") for i in range(3)]
    faces.append(("m0", "m1", "m2", "m3", "t3", "t0"))
    seams = [(f"m{i}", f"m{i+1}") for i in range(3)] + [("b1", "m1"), ("b2", "m2")]
    if bevel:
        positions.update(c0=(0., .1, 3.1), c3=(6., .1, 3.1), r0=(0., 2., 3.1), r3=(6., 2., 3.1))
        faces.extend((("t0", "t3", "c3", "c0"), ("c0", "c3", "r3", "r0")))
        seams.extend((("t0", "t3"), ("c0", "c3")))
    source = _mesh("panel joints", positions, faces, seams)
    base = run_pass_1_relations(run_pass_0(source))
    context = run_pass_3_filters(run_pass_2_features(base), FilterOptions((0., 0., 1.)))
    binding = None
    if bevel:
        a, end, b, start = source.faces["f4"].edge_ids
        binding = bind_bevels(base, strips=(frozenset(("f4",)),), junctions=(), contacts=(),
                              rails=(("OPEN", (a,), (b,), (start,), (end,)),))
    return context, binding


@pytest.mark.parametrize("bevel", (False, True))
@pytest.mark.parametrize("noise", (0., 1e-4))
def test_panels_sew_every_compatible_station_before_solve(bevel, noise):
    context, binding = _facade(noise, bevel)
    plan = plan_quilts(context, binding)
    topology = plan.topology
    wall, = (q for q in topology.assembly.islands if len(q.patch_ids) == 4)
    assert len(wall.tree_chain_ids) == 3 and len(wall.closure_chain_ids) == 2
    assert set(wall.tree_chain_ids).isdisjoint(wall.closure_chain_ids)
    assert set(wall.stitched_chain_ids) == set(wall.tree_chain_ids) | set(wall.closure_chain_ids)
    assert not set(wall.stitched_chain_ids).intersection(topology.uv_cut_chain_ids)
    closures = [d for d in topology.assembly.decisions if d.outcome is StitchOutcome.CLOSURE]
    assert {d.chain_id for d in closures} == set(wall.closure_chain_ids)
    for d in closures:
        assert d.accepted and d.gate_accepted and not d.gate_bypassed and d.overlap_checked
        assert not d.blocked_by and d.closure.tree_path and set(d.closure.tree_path) <= set(wall.tree_chain_ids)
        assert d.closure.reason == "CLOSED"
        assert len(d.closure.station_gaps) == 2
        assert all(gap <= d.closure.drift for _, gap in d.closure.station_gaps)
    assert len(topology.uv_cut_chain_ids) == int(bevel)
    result, _ = solve_quilts(plan, structural_rows=True)
    assert result.assembly is topology.assembly
    assert not result.node_frame_mismatches
    pins = {(v.patch_id, v.vertex_id): v.uv for v in result.vertices if v.pinned}
    for d in closures:
        edge, = context.topology_snapshot.chains[d.chain_id].source_edge_ids
        for v, _ in d.closure.station_gaps:
            sides = [pins[result.patch_by_source_face[f], result.vertex_by_face_corner[f, v]]
                     for f, face in context.source_snapshot.faces.items() if edge in face.edge_ids]
            assert len(sides) == 2 and sides[0] == sides[1]


def test_explicit_cut_stays_open_even_in_an_exactly_flat_loop():
    context, _ = _facade(0., False)
    redundant = next(d for d in build_islands(context, *measured(context)).decisions if d.closure)
    split = SeamDirective(redundant.chain_id, redundant.first_patch_id, redundant.second_patch_id,
                          SeamDirectiveKind.SPLIT, "artist")
    plan = plan_quilts(replace(context, filter_snapshot=FilterSnapshot(directives=(split,))))
    assert plan.topology.uv_cut_chain_ids == (split.chain_id,)
    decision, = (d for d in plan.topology.assembly.decisions if d.chain_id == split.chain_id)
    assert decision.outcome is StitchOutcome.SPLIT and decision.closure is None
    assert decision.directive == decision.original_directive == split


@pytest.mark.parametrize("forced", (False, True))
def test_cube_corner_reports_the_angle_and_checks_the_tree_even_for_join(forced):
    positions = dict(o=(0., 0., 0.), x=(1., 0., 0.), y=(0., 1., 0.), z=(0., 0., 1.),
                     xy=(1., 1., 0.), yz=(0., 1., 1.), zx=(1., 0., 1.))
    faces = [("o", "y", "xy", "x"), ("o", "z", "yz", "y"), ("o", "x", "zx", "z")]
    context = run_pass_1_relations(run_pass_0(_mesh("corner", positions, faces, [("o", v) for v in "xyz"])))
    adjacencies = context.relation_snapshot.patch_adjacencies
    joins = tuple(SeamDirective(a.chain_id, a.first_patch_id, a.second_patch_id, SeamDirectiveKind.JOIN, str(a.id))
                  for a in adjacencies.values()) if forced else ()
    assembly = build_islands(replace(context, filter_snapshot=FilterSnapshot(directives=joins)), *measured(context))
    a, b, c = assembly.decisions
    assert a.accepted and b.accepted and not c.accepted
    assert all(d.gate_accepted and not d.gate_bypassed and d.overlap_checked for d in (a, b))
    assert not c.gate_bypassed and not c.gate_accepted and c.gate_vertex_ids == ("o",)
    assert c.outcome is StitchOutcome.CYCLE and c.closure.reason == "ANGLE_CONFLICT"
    assert c.closure.rotation_error > 1.
    assert set(c.blocked_by) == {a.chain_id, b.chain_id}
    for d in assembly.decisions:
        assert d.vertex_defects["o"] == pytest.approx(pi / 2)
        if forced:
            assert d.directive == d.original_directive and d.directive in joins
            adjacency = adjacencies[d.directive.rule]
            assert d.first_patch_chain_id == adjacency.first_patch_chain_id
            assert d.second_patch_chain_id == adjacency.second_patch_chain_id


def test_a_developable_ring_returns_with_equal_rotations_but_an_open_translation():
    source = make_cylinder_tube_without_caps_with_one_seam_source()
    marks = tuple(SourceMark(SourceMarkKind.SEAM, k) for k in source.edges if k.startswith("e_v"))
    context = run_pass_1_relations(run_pass_0(replace(source, marks=marks)))
    assembly = build_islands(context, *measured(context))
    cycle, = (d for d in assembly.decisions if not d.accepted)
    assert cycle.gate_accepted and cycle.closure.rotation_error < 1e-10
    assert cycle.closure.reason == "STATION_GAP"
    assert all(gap > cycle.closure.drift for _, gap in cycle.closure.station_gaps)


def test_multi_edge_closure_checks_intermediate_stations_and_the_last_interior_endpoint():
    points = {f"v{i}{j}": (float(i), float(j), 0.) for i in range(5) for j in range(5)}
    faces = [(f"v{i}{j}", f"v{i+1}{j}", f"v{i+1}{j+1}", f"v{i}{j+1}") for i in range(4) for j in range(4)]
    seams = [(f"v{i}2", f"v{i+1}2") for i in range(4)] + [(f"v2{i}", f"v2{i+1}") for i in range(4)]
    context = run_pass_1_relations(run_pass_0(_mesh("four subdivided panels", points, faces, seams)))
    d, = (d for d in build_islands(context, *measured(context)).decisions if d.closure)
    assert d.outcome is StitchOutcome.CLOSURE
    run = context.geometry_facts.chain_facts[d.chain_id].source_vertex_run
    assert len(run) == 3 and tuple(v for v, gap in d.closure.station_gaps if gap == 0.) == run
    assert set(d.gate_vertex_ids) == {run[1], "v22"}


def test_immutable_membership_roundtrips_with_the_plan():
    plan = plan_quilts(*_facade(0., True))
    restored = pickle.loads(pickle.dumps(plan))
    assert restored.topology == plan.topology
    assembly = restored.topology.assembly
    assert set(asdict(assembly)) == {"islands", "decisions", "transfer_refusals"}
    assert assembly.transfer_refusals == ()
    assert assembly.island_by_patch_id == {p: q.id for q in assembly.islands for p in q.patch_ids}
    with pytest.raises(TypeError):
        assembly.island_by_patch_id["patch:seed:f0"] = "other"
    with pytest.raises(ValueError, match="QUILT_DUPLICATE_PATCH"):
        replace(assembly, islands=assembly.islands * 2)
    solve_quilts(restored, structural_rows=True)
    object.__setattr__(assembly, "_owners", {})
    with pytest.raises(ValueError, match="QUILT_TOPOLOGY_CHANGED"):
        solve_quilts(restored, structural_rows=True)


def test_removed_and_replaced_directives_keep_their_sources():
    context = _pitch()
    plan = plan_quilts(context)
    decisions = {d.chain_id: d for d in plan.topology.assembly.decisions}
    for directive in context.filter_snapshot.directives:
        decision = decisions[directive.chain_id]
        assert decision.original_directive is directive and decision.directive is None
        assert decision.accepted and not decision.gate_bypassed
        change, = decision.directive_history
        assert change.stage == "slope_bands" and change.before is directive and change.after is None

    plan = plan_quilts(*_curved_input(inner=True))
    decisions = {d.chain_id: d for d in plan.topology.assembly.decisions}
    for k in plan.belt.outer_cuts | plan.belt.rejoined:
        d = decisions[k]
        history = d.directive_history
        stages = ["bevel_joins"] + ([] if k in plan.belt.rejoined else ["belt_cut"])
        assert [change.stage for change in history] == stages
        assert d.original_directive is history[0].before
        assert all(a.after is b.before for a, b in zip(history, history[1:]))
        assert d.directive is history[-1].after and d.accepted == (k in plan.belt.rejoined)
        assert d.directive.kind is (SeamDirectiveKind.JOIN if d.accepted else SeamDirectiveKind.SPLIT)
