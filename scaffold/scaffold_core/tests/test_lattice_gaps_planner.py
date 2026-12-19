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
- Up comes only from an explicit source; without one nothing is classed (LAT-8).
- No production logic here.
"""

from collections import Counter

import pytest

from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import make_marked_ladder_strip_source
from scaffold_core.tests.fixtures.lattice_meshes import (
    make_arc_band_source, make_bent_seam_wall_source, make_box_corner_source, make_l_fold_source,
    make_saddle_source, make_seamed_flat_wall_source, make_slab_with_hole_source, make_window_reveal_source,
)
from scaffold_core.tests.fixtures.planning import cycle_openings, plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.fixtures.run_corner_sheets import _sheet
from scaffold_core.tests.test_lattice_invariance import (
    _exact_ring, _exact_rounded, _f32, _stair, enveloped, lattice_of, moved, plan_signature, planarity_threshold,
    premise, solve, turned,
)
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
    equations = [(c.run_id, c.kind, c.axis_role, c.released_kind, c.delta_a is not None,
                  c.delta_b is not None) for island in result.constraints for c in island.runs]
    rows = [(axis, row.run_id, row.face_id, row.vertex_id) for island in result.constraints
            for axis, axis_rows in (("A", island.rows_a), ("B", island.rows_b)) for row in axis_rows]
    return {
        "roles": _axes(result)[0],
        "equations": tuple(sorted(equations, key=repr)),
        "row_constraints": tuple(sorted(rows)),
        "pins": tuple(sorted((v.patch_id, v.vertex_id) for v in result.vertices if v.pinned)),
        "pin_changes": Counter(change.reason for change in result.pin_changes),
        "rows": tuple(sorted(result.row_diagnostics)),
        "slits": tuple(sorted(" ".join(note.split()[:2]) for note in result.diagnostics
                              if note.startswith("SLIT_OPEN"))),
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


# Closed by CUT-8e (M1): a slit is opened where its two banks were laid on one place, with or without a frame.
def test_slit_wall_keeps_its_slit_open_across_the_planarity_threshold():
    _assert_the_mode_keeps(_slit_wall, .1, .3, "slits", ("SLIT_OPEN chain:e1:e4:e4:e1",))


def _lintel_wall(bump, skew=.00009):
    """test_structural_rows._notch with a 2 x 2 quad grid above; only its centre m moves out of plane. The lower side
    leans by less than tau: a sheet with a frame keeps a larger lean (AX-3), one without drops it."""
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


# Closed by CUT-8e (M2). The row lies on the axis across the side of 6 m, the longest line, since the seam i-j counts once.
def test_row_wall_keeps_its_bridge_row_across_the_planarity_threshold():
    _assert_the_mode_keeps(_lintel_wall, .1, .3, "rows", ("ROW_ALIGNED island:0 bridge AXIS_A edge:e_f_g",))


# ================================================================ LAT-7 / LAT-6: ties of the solver and the plan


def test_rotated_and_moved_ring_keeps_its_axis_signs():
    # Closed by CUT-8a (K4a, K4b): the island's support seed ties by tau, not by the last bit of a length.
    roles, signs = _axes(solve(_exact_ring())[2])
    premise(len(signs) == 16, f"the ring has 16 signed runs, not {len(signs)}")
    moved_roles, moved_signs = _axes(solve(moved(_exact_ring(), 13., 64.))[2])
    assert moved_roles == roles
    assert moved_signs == signs


@pytest.mark.parametrize("seed", (23, 41, 59))
def test_micron_noise_keeps_the_axis_signs_of_equal_runs(seed):
    roles, signs = _axes(solve(_exact_ring())[2])
    premise(len(signs) == 16, f"the ring has 16 signed runs, not {len(signs)}")
    noisy_roles, noisy_signs = _axes(solve(_ring(2, 1, seed).source_snapshot)[2])
    assert noisy_roles == roles
    assert noisy_signs == signs


# Closed by CUT-8e (K7): with an explicit up too, equal corners of a ring are decided by source order.
def test_explicit_up_keeps_one_cut_decided_by_source_order():
    cuts = {}
    for degrees in range(0, 91, 5):
        _, plan, result = solve(moved(_exact_ring(), degrees), FilterOptions(world_up=turned((0., 0., 1.), degrees)))
        opening, = cycle_openings(plan)
        cuts[degrees] = (tuple(sorted(result.uv_cut_chain_ids)), opening.default_by_source)
    assert len({cut for cut, _ in cuts.values()}) == 1, cuts
    assert all(by_source for _, by_source in cuts.values()), cuts


@pytest.mark.parametrize("make", (make_saddle_source, make_seamed_flat_wall_source))
def test_equal_seams_are_sewn_in_source_order_under_an_explicit_up(make):
    """The order of the seams once took the place of a seam in space under an explicit up, and recorded no tie."""
    found = []
    for degrees, offset in ((0., 0.), (0., 64.), (13., 0.), (40., 0.), (77., 64.), (190., 0.)):
        context, plan, result = solve(moved(make(), degrees, offset),
                                      FilterOptions(world_up=turned((0., 0., 1.), degrees)))
        signature = plan_signature(context, plan, result)
        found.append((signature["quilts"], signature["cuts"], signature["seams"],
                      {d.chain_id for d in result.assembly.decisions if d.priority_tie}))
    assert found[0][3] and all(place == found[0] for place in found)


# =========================================================================== LAT-8: up only from an explicit source


def _open_hall(x=12., y=10., z=4.):
    """Four walls and a roof, no floor, one quad per side; every shared box edge is a seam."""
    points = {f"{i}{j}{k}": (i * x, j * y, k * z) for i in (0, 1) for j in (0, 1) for k in (0, 1)}
    faces = [("000", "001", "011", "010"), ("100", "110", "111", "101"), ("000", "100", "101", "001"),
             ("010", "011", "111", "110"), ("001", "101", "111", "011")]
    seams = (("000", "001"), ("100", "101"), ("010", "011"), ("110", "111"),
             ("001", "101"), ("101", "111"), ("111", "011"), ("011", "001"))
    return _mesh("hall", points, faces, seams)


# Closed by CUT-8h (K8): the shape of a mesh never names an up axis.
def test_open_hall_without_an_explicit_up_gets_no_class():
    context, _, _ = solve(_open_hall())
    filters = context.filter_snapshot
    classes = {r.patch_id: r.patch_class.value for r in filters.patch_classes}
    codes = [d.code for d in filters.diagnostics]
    assert (classes, "FILTER_AXIS_AMBIGUOUS" in codes) == ({}, True), codes


# Closed by CUT-8h (K9): no area is compared, so no tie of two areas is left.
def test_flat_marked_sheet_keeps_its_classes_under_a_rise_below_tolerance():
    classes = {}
    for rise in (1.e-7, 4.5e-4):  # a fan needs a non-zero rise
        source = make_marked_ladder_strip_source([(float(i), 0., 0.) for i in range(4)],
                                                 [(0., .2, 0.), (1., .7, 0.), (2., .7, 0.), (3., .2, 0.)], end_a_rise=rise)
        positions = [v.position for v in source.vertices.values()]
        size = max(max(p[i] for p in positions) - min(p[i] for p in positions) for i in range(3))
        premise(rise < STRUCTURAL_TOLERANCE * size, "the rise is below tau times the sheet")
        classes[rise] = {r.patch_id: r.patch_class for r in solve(source)[0].filter_snapshot.patch_classes}
    assert classes[4.5e-4] == classes[1.e-7]


def test_the_up_axis_classes_the_same_hall_by_how_it_stands():
    """The shape is one, the classes follow the axis that was given: standing, on its side, on its back."""
    horizontal = {}
    for axis in range(3):
        for sign in (1., -1.):
            up = tuple(sign * (i == axis) for i in range(3))
            context, _, _ = solve(_open_hall(), FilterOptions(world_up=up))
            horizontal[axis, sign] = {context.topology_snapshot.patches[r.patch_id].source_face_ids[0]
                                      for r in context.filter_snapshot.patch_classes if r.patch_class.value == "HORIZONTAL"}
    assert [horizontal[axis, 1.] for axis in range(3)] == [{"f0", "f1"}, {"f2", "f3"}, {"f4"}]
    assert all(horizontal[axis, 1.] == horizontal[axis, -1.] for axis in range(3))


# =========================================================================== LAT-5 (DD-47) and LAT-7: island lines


def _mesh_lattice(context):
    """The lattice of the mesh by Layer 3 (G0 DD-56)."""
    return lattice_of(context)


def _lines_apart(context, result):
    """The steps of the lattice inside an island (following, G0 DD-56) whose two runs are on two island lines."""
    following = _mesh_lattice(context).following
    return [(a, b) for island, skeleton in zip(result.assembly.islands, result.skeletons, strict=True)
            for a, (b, hinge) in following.items()
            if a in skeleton.line_by_run and (hinge is None or hinge in island.stitched_chain_ids)
            and skeleton.line_by_run[a] != skeleton.line_by_run[b]]


GUARDED = {
    "box corner": make_box_corner_source, "seamed wall": make_seamed_flat_wall_source,
    "window reveal": make_window_reveal_source, "L fold": make_l_fold_source, "slab with hole": make_slab_with_hole_source,
    "bent seam wall": make_bent_seam_wall_source, "saddle": make_saddle_source, "arc band": make_arc_band_source,
    "ring": _exact_ring, "stair": lambda: _stair(3., 1., 3., 0.), "rounded": lambda: _exact_rounded(2, 0.),
}


# A guard of DD-47, green: a line of the lattice is one line of the island that stitches its hinges.
@pytest.mark.parametrize("filters", [FilterOptions(), FilterOptions(world_up=(0., 0., 1.))], ids=["no_up", "up_z"])
@pytest.mark.parametrize("name", sorted(GUARDED))
def test_a_lattice_line_is_one_island_line(name, filters):
    context, _, result = solve(GUARDED[name](), filters)
    premise(result.skeletons, "the mesh has islands")
    assert _lines_apart(context, result) == []


def test_island_lines_stay_apart_over_a_straight_hinge_only_where_the_patch_behind_turns():
    """The goal of LAT-7 was one island line wherever the lattice carries STRAIGHT over a stitched hinge. CUT-3
    decided where a line goes on (line_lattice._steps): the two rims of the box corner that stay apart are sides
    of a third patch, which turns there."""
    context, _, result = solve(make_box_corner_source(), FilterOptions())
    premise(len(result.assembly.islands) == 1, "the box corner is one island")
    island, skeleton = result.assembly.islands[0], result.skeletons[0]
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}
    corners = {frozenset((c.first_directional_evidence_id, c.second_directional_evidence_id)): c.kind
               for c in context.relation_snapshot.run_corner_relations}
    behind = []
    for pairs in _mesh_lattice(context).node_relations.values():
        for r in pairs:
            if (r.kind is LatticeRelationKind.ACROSS_HINGE and r.parity == 0
                    and r.hinge_chain_id in island.stitched_chain_ids
                    and skeleton.line_by_run[r.first_run_id] != skeleton.line_by_run[r.second_run_id]):
                sides = [next(e.id for e in runs.values() if e.parent_chain_id == runs[run].parent_chain_id and e.id != run)
                         for run in (r.first_run_id, r.second_run_id)]
                behind.append(corners[frozenset(sides)])
    assert behind and set(behind) == {RunCornerKind.RIGHT}
