"""
Layer: tests

Rules:
- Phase II of the lattice programme: the gaps of the planner and the solver
  as executable red tests, xfail(strict=True) with phase, slice, goal and
  source. Phase I gaps (relations) are in test_lattice_gaps.
- Only an AssertionError of the goal is an expected failure. A broken premise,
  a mesh outside the envelope R <= 3000 or a broken import fails for real.
- The goal names the expected outcome, not only its invariance.
- The solver mode sets only the metric, never constraints, roles, pins or outcomes (LAT-7); a threshold
  of the mode is found by bisection, never written as a constant.
- A tie within tolerance is recorded and decided by source order (LAT-6 for cuts, LAT-7 for the skeleton).
- Up comes only from an explicit source; an ambiguous guess classes nothing (LAT-8).
- No production logic here.
"""

from collections import Counter, defaultdict

import pytest

from scaffold_core.layer_3_relations import line_lattice
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind
from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE
from scaffold_core.pipeline.quilt_plan import plan_quilts, solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import make_marked_ladder_strip_source
from scaffold_core.tests.fixtures.lattice_meshes import (
    make_arc_band_source, make_bent_seam_wall_source, make_box_corner_source, make_l_fold_source,
    make_saddle_source, make_seamed_flat_wall_source, make_slab_with_hole_source, make_window_reveal_source,
)
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.fixtures.run_corner_sheets import _sheet
from scaffold_core.tests.test_lattice_invariance import (
    _exact_ring, _exact_rounded, _f32, _stair, enveloped, moved, plan_signature, planarity_threshold, premise, solve,
    turned,
)
from scaffold_core.tests.test_layer_5_quilt_ladders import FLAT_B, STRAIGHT_A, _synthetic
from scaffold_core.tests.test_noisy_hinges import _ring
from scaffold_core.tests.test_slit_pins import _grid_context
from scaffold_core.user_filters.model import FilterOptions


def _axes(result):
    """Skeleton roles and signs by run: the solver's labels of the lattice."""
    roles = {run: role for s in result.skeletons for run, role in s.axis_role_by_run.items()}
    signs = {run: sign for s in result.skeletons for run, sign in s.orientation_by_run.items()}
    return roles, signs


# =========================================================================== LAT-7: the mode sets only the metric


def _mode_free(result):
    """What the solver mode may not change: roles, pins, constraints and outcomes. Signs are LAT-7."""
    equations = [(c.run_id, c.kind, c.axis_role, c.unmeasured, c.released_kind, c.delta_a is not None,
                  c.delta_b is not None) for island in result.constraints for c in island.runs]
    rows = [(axis, row.run_id, row.face_id, row.vertex_id) for island in result.constraints
            for axis, axis_rows in (("A", island.rows_a), ("B", island.rows_b)) for row in axis_rows]
    return {
        "roles": _axes(result)[0],
        "equations": tuple(sorted(equations, key=repr)),
        "row_constraints": tuple(sorted(rows)),
        "ladder_pins": tuple(sorted((p.patch_id, p.vertex_id) for i in result.constraints for p in i.ladder_pins)),
        "pins": tuple(sorted((v.patch_id, v.vertex_id) for v in result.vertices if v.pinned)),
        "pin_changes": Counter(change.reason for change in result.pin_changes),
        "rows": tuple(sorted(result.row_diagnostics)),
        "slits": tuple(sorted(" ".join(note.split()[:2]) for note in result.diagnostics
                              if note.startswith("SLIT_OPEN"))),
        "ladders": {patch: outcome for s in result.skeletons for patch, outcome in s.quilt_ladder_by_patch.items()},
        "ladder_ties": sum(len(s.ladder_ties) for s in result.skeletons),
    }


def _frame_free(result):
    return "FRAME_FREE" in [s.frame for s in result.skeletons]


def _assert_the_mode_keeps(make, low, high, field, expected):
    """Across the planarity threshold in [low, high], found by bisection: the same mode-free record, and the
    expected outcome on both sides."""
    below, above = (make(bump) for bump in planarity_threshold(lambda bump: _frame_free(make(bump)), low, high))
    outcomes = {"rigid": _mode_free(below)[field], "frame-free": _mode_free(above)[field]}
    assert outcomes == {"rigid": expected, "frame-free": expected}
    assert _mode_free(above) == _mode_free(below)


def _slit_wall(bump):
    """test_slit_pins grid (slit of two edges) with the interior vertex of column 2, row 2 out of plane."""
    context = _grid_context(4, 2, False, False, lambda x, y: (x, bump if (x, y) == (.5, 0.) else 0., y))
    enveloped(context.source_snapshot)
    return solve_quilts(plan_quilts(context), structural_rows=True)[0]


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-7: a 1 um interior move across the planarity threshold keeps the slit open, with the same "
    "constraints, roles and pins [M1; slit_fill opens a slit only in an UNFOLDED frame]"))
def test_slit_wall_keeps_its_slit_open_across_the_planarity_threshold():
    _assert_the_mode_keeps(_slit_wall, .1, .3, "slits", ("SLIT_OPEN chain:e1:e4:e4:e1",))


def _lintel_wall(bump, skew=.0015):
    """test_structural_rows._notch with a 2 x 2 quad grid above; only its centre m moves out of plane."""
    points = {
        "a": (0., 0., 0.), "b": (1., -skew, 0.), "c": (3., 0., 0.), "d": (4., 0., 0.),
        "e": (0., 2., 0.), "f": (1., 2., 0.), "g": (3., 2., 0.), "h": (4., 2., 0.), "i": (0., 3., 0.),
        "j": (4., 3., 0.), "k": (0., 4., 0.), "q": (2., 4., 0.), "l": (4., 4., 0.), "r": (0., 5., 0.),
        "m": (2., 5., bump), "t": (4., 5., 0.), "u": (0., 6., 0.), "w": (2., 6., 0.), "x": (4., 6., 0.),
    }
    faces = {"left": "abfe", "right": "cdhg", "bridge": "efghji", "top": "ijlqk",
             "q1": "kqmr", "q2": "qltm", "q3": "rmwu", "q4": "mtxw"}
    source = _sheet("lintel", {k: _f32(p) for k, p in points.items()}, {k: tuple(f) for k, f in faces.items()},
                    (("i", "j"),))
    return solve(source)[2]


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-7: a 1 um interior move across the planarity threshold keeps the bridge row aligned, with the "
    "same constraints, roles and pins [M2; skeleton aligns structural rows only in an UNFOLDED frame]"))
def test_row_wall_keeps_its_bridge_row_across_the_planarity_threshold():
    _assert_the_mode_keeps(_lintel_wall, .1, .3, "rows", ("ROW_ALIGNED island:0 bridge AXIS_B edge:e_f_g",))


# Rail B curved in the plane: the strip's quilt is flat until the end A fan rises.
RISEN_B = [(0., .3, 0.), (1., .5, 0.), (2., .5, 0.), (3., .3, 0.)]


def _stitched_ladder(rise):
    context, result, _ = _synthetic(STRAIGHT_A, RISEN_B, joins=("A",), splits=("B", "EB"), end_a_rise=rise)
    enveloped(context.source_snapshot)
    return result


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-7: a 1 um rise across the planarity threshold keeps a strip stitched by one rail kept together, "
    "with the same constraints, roles and pins [M3; skeleton joins marked rails only when frame is None]"))
def test_marked_ladder_stays_kept_together_across_the_planarity_threshold():
    _assert_the_mode_keeps(_stitched_ladder, .001, .1, "ladders", {"patch:seed:f0": "kept together"})


# ================================================================ LAT-7 / LAT-6: ties of the solver and the plan


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-7: the same skeleton axis signs after rotating the ring by 13 degrees and moving it to R 78, "
    "inside the envelope R <= 3000 [K4a; the frame root is chosen by raw area]"))
def test_rotated_and_moved_ring_keeps_its_axis_signs():
    roles, signs = _axes(solve(_exact_ring())[2])
    premise(len(signs) == 16, f"the ring has 16 signed runs, not {len(signs)}")
    moved_roles, moved_signs = _axes(solve(moved(_exact_ring(), 13., 64.))[2])
    assert moved_roles == roles
    assert moved_signs == signs


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-7: the same skeleton axis signs under 1 um noise when four runs of 4 m tie "
    "[K4b; the skeleton axis A reference is chosen by raw length]"))
@pytest.mark.parametrize("seed", (23, 41, 59))
def test_micron_noise_keeps_the_axis_signs_of_equal_runs(seed):
    roles, signs = _axes(solve(_exact_ring())[2])
    premise(len(signs) == 16, f"the ring has 16 signed runs, not {len(signs)}")
    noisy_roles, noisy_signs = _axes(solve(_ring(2, 1, seed).source_snapshot)[2])
    assert noisy_roles == roles
    assert noisy_signs == signs


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-6: with an explicit world_up the ring keeps one cut for every rotation 0-90 degrees, tie by "
    "source order [K7; seam_plan opens the cycle by spatial_key, a position]"))
def test_explicit_up_keeps_one_cut_decided_by_source_order():
    cuts = {}
    for degrees in range(0, 91, 5):
        _, plan, result = solve(moved(_exact_ring(), degrees), FilterOptions(world_up=turned((0., 0., 1.), degrees)))
        opening, = plan.cycle_openings
        cuts[degrees] = (tuple(sorted(result.uv_cut_chain_ids)), opening.default_by_source, opening.default_by_position)
    assert len({cut for cut, _, _ in cuts.values()}) == 1, cuts
    assert all(by_source and not by_position for _, by_source, by_position in cuts.values()), cuts


# =========================================================================== LAT-8: up only from an explicit source


def _open_hall(x=12., y=10., z=4.):
    """Four walls and a roof, no floor, one quad per side; every shared box edge is a seam."""
    points = {f"{i}{j}{k}": (i * x, j * y, k * z) for i in (0, 1) for j in (0, 1) for k in (0, 1)}
    faces = [("000", "001", "011", "010"), ("100", "110", "111", "101"), ("000", "100", "101", "001"),
             ("010", "011", "111", "110"), ("001", "101", "111", "011")]
    seams = (("000", "001"), ("100", "101"), ("010", "011"), ("110", "111"),
             ("001", "101"), ("101", "111"), ("111", "011"), ("011", "001"))
    return _mesh("hall", points, faces, seams)


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-8: without an explicit up an open 12 x 10 x 4 m hall gets no class at all, only the named "
    "diagnostic FILTER_AXIS_AMBIGUOUS [K8; user_filters guesses the axis by supported area]"))
def test_open_hall_without_an_explicit_up_gets_no_class():
    context, _, _ = solve(_open_hall())
    filters = context.filter_snapshot
    classes = {r.patch_id: r.patch_class.value for r in filters.patch_classes}
    codes = [d.code for d in filters.diagnostics]
    assert (classes, "FILTER_AXIS_AMBIGUOUS" in codes) == ({}, True), codes


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-8: without an explicit up a flat marked sheet keeps its quilts under a rise below tau times "
    "its size [K9; the automatic axis ties two areas and picks one]"))
def test_flat_marked_sheet_keeps_its_quilts_under_a_rise_below_tolerance():
    quilts = {}
    for rise in (1.e-7, 4.5e-4):  # a fan needs a non-zero rise
        source = make_marked_ladder_strip_source(STRAIGHT_A, FLAT_B, end_a_rise=rise)
        positions = [v.position for v in source.vertices.values()]
        size = max(max(p[i] for p in positions) - min(p[i] for p in positions) for i in range(3))
        premise(rise < STRUCTURAL_TOLERANCE * size, "the rise is below tau times the sheet")
        quilts[rise] = sorted(sorted(q) for q in plan_signature(*solve(source))["quilts"])
    assert quilts[4.5e-4] == quilts[1.e-7]


# =========================================================================== LAT-5 (DD-47) and LAT-7: island lines


def _mesh_lattice(context):
    """The lattice of the mesh by Layer 3 (G0 DD-56)."""
    return line_lattice.mesh_lattice(context.relation_snapshot, context.geometry_facts, context.topology_snapshot,
                                     context.source_snapshot)


def _pieces_against_lattice(context, result):
    """The island rail pieces of each patch that are not one lattice line of that patch (the solver's cut view,
    before any join), and the lattice lines of the island patches no piece covers."""
    mesh = _mesh_lattice(context)
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}
    line_of = {run: line.id for p in mesh.patches for line in p.lines for run in line.run_ids}
    members = {line.id: frozenset(line.run_ids) for p in mesh.patches for line in p.lines}
    patch_of = {line.id: p.patch_id for p in mesh.patches for line in p.lines}
    faults, uncovered = [], []
    for island, skeleton in zip(result.assembly.islands, result.skeletons, strict=True):
        pieces = defaultdict(set)
        for segment in skeleton.rail_segments:
            ids = segment.ordered_member_directional_evidence_ids
            for run in ids:
                pieces[segment.direction_family_id, min(ids), runs[run].patch_id].add(run)
        covered = set()
        for key, found in pieces.items():
            lines = {line_of.get(run) for run in found}
            covered |= lines
            if len(lines) != 1 or None in lines or members[next(iter(lines))] != found:
                faults.append((key, sorted(found)))
        uncovered += [line for line in members if patch_of[line] in island.patch_ids and line not in covered]
    return faults, uncovered


GUARDED = {
    "box corner": make_box_corner_source, "seamed wall": make_seamed_flat_wall_source,
    "window reveal": make_window_reveal_source, "L fold": make_l_fold_source, "slab with hole": make_slab_with_hole_source,
    "bent seam wall": make_bent_seam_wall_source, "saddle": make_saddle_source, "arc band": make_arc_band_source,
    "ring": _exact_ring, "stair": lambda: _stair(3., 1., 3., 0.), "rounded": lambda: _exact_rounded(2, 0.),
}


# A guard of DD-47 (LAT-5), green: inside one patch an island line of the solver is one line of the lattice, and
# every lattice line of the island's patches is a piece of an island line. Both cut the same family rails.
@pytest.mark.parametrize("filters", [FilterOptions(), FilterOptions(world_up=(0., 0., 1.))], ids=["auto", "up_z"])
@pytest.mark.parametrize("name", sorted(GUARDED))
def test_island_lines_in_a_patch_are_lattice_lines(name, filters):
    context, _, result = solve(GUARDED[name](), filters)
    premise(result.skeletons, "the mesh has islands")
    assert _pieces_against_lattice(context, result) == ([], [])


@pytest.mark.xfail(strict=True, raises=AssertionError, reason=(
    "PHASE-II LAT-7: two island lines the lattice carries straight across a stitched hinge (ACROSS_HINGE "
    "STRAIGHT) are one island line [skeleton._lines_from_segments joins by family identity and "
    "frame_free.join_stitched_lines; a family that cannot enter a patch twice stops at the box corner]"))
def test_island_lines_join_by_lattice_relations():
    context, _, result = solve(make_box_corner_source(), FilterOptions())
    mesh = _mesh_lattice(context)
    apart = []
    for island, skeleton in zip(result.assembly.islands, result.skeletons, strict=True):
        line = skeleton.line_by_run
        for pairs in mesh.node_relations.values():
            for r in pairs:
                if (r.kind is LatticeRelationKind.ACROSS_HINGE and r.parity == 0
                        and r.hinge_chain_id in island.stitched_chain_ids
                        and r.first_run_id in line and r.second_run_id in line):
                    apart += [(r.hinge_chain_id, r.first_run_id, r.second_run_id)] * (
                        line[r.first_run_id] != line[r.second_run_id])
    premise(len(result.assembly.islands) == 1, "the box corner is one island")
    assert apart == []
