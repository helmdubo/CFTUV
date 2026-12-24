"""
Layer: tests

Rules:
- Run the real planners and solver on synthetic pass-3 inputs.
- Planning selects the tree and cuts once. Solving may neither rebuild nor replace them.
"""

from dataclasses import FrozenInstanceError, replace
import sys

import pytest

from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime import islands, pins, skeleton
from scaffold_core.pipeline import quilt_plan
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.tests.fixtures.panel_rings import rounded_wall
from scaffold_core.tests.fixtures.planning import measured, plan_quilts
from scaffold_core.tests.test_bevel_joins import _corner, _cross, _curved_input
from scaffold_core.tests.test_profile_rails import _ring
from scaffold_core.tests.test_relief_stations import wall
from scaffold_core.tests.test_slope_bands import _pitch
from scaffold_core.tests.test_wall_belts import _single_defect, _walls
from scaffold_core.user_filters.model import FilterOptions


@pytest.fixture
def calls():
    # Count the real calls even through previously imported aliases in subplanners.
    tracked = {f.__code__: f.__name__ for f in (
        islands.build_islands, islands.compile_quilt_topology, islands.uv_cut_chain_ids,
        pins.run_skeleton_solve, pins.solve_quilt_topology, skeleton.build_island_skeletons,
    )}
    events = []

    def record(frame, event, arg):
        if event == "call" and frame.f_code in tracked:
            events.append(tracked[frame.f_code])

    previous = sys.getprofile()
    try:
        sys.setprofile(record)
        yield events
    finally:
        sys.setprofile(previous)


PLANNED = ["build_islands", "compile_quilt_topology", "uv_cut_chain_ids"]
SOLVED = PLANNED + ["solve_quilt_topology", "build_island_skeletons"]


def _profile():
    base = run_pass_1_relations(run_pass_0(_ring()))
    features = run_pass_2_features(base, FeatureOptions(straighten_strips=True))
    return run_pass_3_filters(features, FilterOptions((0., 0., 1.))), None


@pytest.mark.parametrize("source, route", (
    (_corner, "JOIN_BEVELS"),
    (_curved_input, "BELT_CUT"),
    (_profile, "STRUCTURAL_BANDS"),
    (lambda: (wall(amplitude=0.), None), "PASS_3"),
    (lambda: (_single_defect(), None), "STRUCTURAL_BANDS"),
))
def test_plan_then_solve_reuses_the_only_assembly(source, route, calls, monkeypatch):
    context, binding = source()
    plan = plan_quilts(context, binding)
    assert calls == PLANNED
    assert plan.route == route
    if plan.belt:
        assert len(set(plan.belt_islands)) == 2
        assert plan.belt.outer_cuts <= set(plan.topology.uv_cut_chain_ids)
    if source is _profile:
        assert len(plan.profiles.proposals) == 4
    with pytest.raises(FrozenInstanceError):
        plan.topology = None

    def replan(*args, **kwargs):
        pytest.fail("A selected quilt must not reopen structural planning during placement")

    for name in ("prepare_quilts", "assemble_quilts", "belt_proposal", "slope_proposals", "wall_proposals",
                 "bevel_proposals", "cycle_proposals", "resolve_seams",
                 "slope_axes", "wall_belt_islands", "plan_profile_rails"):
        monkeypatch.setattr(quilt_plan, name, replan)
    result, notes = quilt_plan.solve_quilts(plan, structural_rows=True)
    assert calls == SOLVED
    assert result.assembly is plan.topology.assembly
    assert result.uv_cut_chain_ids is plan.topology.uv_cut_chain_ids
    assert result.uv_cut_source_edge_ids is plan.topology.uv_cut_source_edge_ids
    assert result.stitched_chain_ids is plan.topology.stitched_chain_ids
    assert result.vertices
    if plan.profiles.proposals:
        assert all(s.profile_grid_pinned for s in result.constraints)
        assert sum(n.startswith("PROFILE_RAIL_RECTANGLE ") for n in notes) == 4


@pytest.mark.parametrize("substitute", (False, True))
def test_pitched_tree_is_checked_before_any_solve(calls, monkeypatch, substitute):
    context = _pitch()
    if not substitute:
        plan = plan_quilts(context)
        assert calls == PLANNED
        band, = plan.slopes
        assert plan.topology.stitched_chain_ids == set(band.stitch_chain_ids)
        result, _ = quilt_plan.solve_quilts(plan, structural_rows=True)
        assert result.assembly is plan.topology.assembly
        assert calls == SOLVED
        return

    # Simulate a builder keeping a released class cut and ignoring internal
    # splits. A transverse hinge replaces a required longitudinal contact.
    proposal, = quilt_plan.slope_proposals(context)
    band = proposal.evidence

    def transverse_tree(trial, relations, rigidity, *, transitions, openings, held):
        filters = trial.filter_snapshot
        cuts = tuple(d for d in filters.directives if band.centre_patch_id in (d.first_patch_id, d.second_patch_id))
        altered = replace(filters, directives=cuts + proposal.releases[:1])
        tree = islands.build_islands(replace(trial, filter_snapshot=altered), relations, rigidity,
                                     transitions=transitions, openings=openings, held=held)
        assert any(set(q.patch_ids) == set(band.patch_ids) for q in tree.islands)
        return tree

    monkeypatch.setattr(quilt_plan, "build_islands", transverse_tree)
    with pytest.raises(ValueError, match="^SLOPE_BAND_STITCH_MISMATCH$"):
        plan_quilts(context)
    assert calls == PLANNED


@pytest.mark.parametrize("field", ("assembly", "stitched_chain_ids", "uv_cut_chain_ids", "uv_cut_source_edge_ids"))
def test_changed_topology_is_rejected_without_a_second_attempt(field, calls, monkeypatch):
    plan = plan_quilts(*_corner())
    assert calls == PLANNED
    original = getattr(plan.topology, field)
    assert original

    def drift(context, topology, relations, rigidity, *, structural_rows):
        assert topology is plan.topology
        solved = pins.solve_quilt_topology(context, topology, relations, rigidity, structural_rows=structural_rows)
        # Even a structurally equal second assembly breaks plan ownership.
        changed = replace(original) if field == "assembly" else type(original)()
        return replace(solved, **{field: changed})

    monkeypatch.setattr(quilt_plan, "solve_quilt_topology", drift)
    with pytest.raises(ValueError, match="^QUILT_TOPOLOGY_CHANGED$"):
        quilt_plan.solve_quilts(plan, structural_rows=True)
    assert calls == SOLVED
    assert getattr(plan.topology, field) is original


def test_reveal_cuts_are_verified_even_if_neither_side_is_on_the_outer_island():
    plan = plan_quilts(_single_defect(reveal=True))
    assert len(plan.checked) == 1 and plan.checked.isdisjoint(plan.walls)
    assert len(next(i for i in plan.topology.assembly.islands if i.id in plan.checked).patch_ids) == 1


def test_a_wall_cannot_lose_its_skeleton_or_its_axis_proof(monkeypatch):
    plan = plan_quilts(_single_defect())
    result = pins.solve_quilt_topology(plan.context, plan.topology, *measured(plan.context))
    wall, = (s for s in result.skeletons if s.island_id in plan.walls)
    for frames in ((), (replace(wall, axis_a=replace(wall.axis_a, contradiction_by_run={"run": True})),)):
        monkeypatch.setattr(quilt_plan, "solve_quilt_topology", lambda *a, **kw: replace(result, skeletons=frames))
        with pytest.raises(ValueError, match="WALL_BELT_CONTRADICTION"):
            quilt_plan.solve_quilts(plan, structural_rows=False)


def _rounded_wall():
    features = run_pass_2_features(run_pass_1_relations(run_pass_0(rounded_wall("s", 0.)[0])),
                                   FeatureOptions(straighten_strips=False))
    return run_pass_3_filters(features, FilterOptions((0., 0., 1.))), None


@pytest.mark.parametrize("source, reached, overlay", (
    (_cross, lambda plan: plan.binding.joined_junctions, 1),
    (lambda: (_walls(), None), lambda plan: [d for d in plan.context.filter_snapshot.diagnostics
                                            if d.code == "WALL_BELT_ANGLE_DEFECT"], 1),
    (_rounded_wall, lambda plan: [p for p in plan.accepted if p.scope.kind == "PANEL_RING"], 0),
    (lambda: (wall(amplitude=0.), None), lambda plan: plan.route == "PASS_3", 0),
), ids=("bevel junction", "wall belt", "ring of panels", "plain"))
def test_a_press_reads_the_rigidity_of_the_seams_once(source, reached, overlay, monkeypatch):
    """Every planner that needs it is on the way; the reading is that of the press and the solve is handed it.
    The overlay stops at prepare_quilts: it pays for the reading only where a bevel or a damaged belt asks."""
    context, binding = source()
    reads = []
    monkeypatch.setattr(islands, "_planar_patch_ids", lambda g, _real=islands._planar_patch_ids: reads.append(g) or _real(g))
    prepared = quilt_plan.prepare_quilts(context, binding)
    assert len(reads) == overlay
    plan = quilt_plan.assemble_quilts(prepared)
    assert reached(plan)
    quilt_plan.solve_quilts(plan, structural_rows=True)
    assert len(reads) == 1
