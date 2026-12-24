"""
Layer: tests

Rules:
- Which run a line goes on into (MeshLattice.following), inside a patch and through a hinge, on in-repo meshes.
- One small mesh on both sides of each condition of the rule (line_lattice._steps).
- No production logic here.
"""

from math import pi
from pathlib import Path

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind, walks
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RunCornerKind
from scaffold_core.pipeline.display.inspection import LatticeView
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.beveled_wall_corner import (
    make_beveled_wall_corner_source, make_rounded_wall_corner_two_segment_source,
)
from scaffold_core.tests.fixtures.capped_prism import (
    make_capped_decagon_prism_odd_strips_source, make_capped_hex_prism_uneven_strips_source,
    make_capped_square_prism_all_seams_source,
)
from scaffold_core.tests.fixtures.cylinder_tube import make_cylinder_tube_without_caps_with_two_seams_source
from scaffold_core.tests.fixtures.detached_parallel_walls import make_detached_parallel_walls_source
from scaffold_core.tests.fixtures.extruded_cross import make_extruded_cross_source
from scaffold_core.tests.fixtures.l_corridor_tunnel import (
    make_l_corridor_tunnel_seamed_folds_source, make_l_corridor_tunnel_single_patch_source,
)
from scaffold_core.tests.fixtures.reflex_corner import make_reflex_corner_walls_source
from scaffold_core.tests.fixtures.single_patch import make_single_quad_source
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.fixtures.t_vertex_wall import make_t_vertex_wall_source
from scaffold_core.tests.fixtures.tube_with_cap import make_tube_with_cap_source

DATA = Path(__file__).resolve().parent / "data"


def _relations(source):
    return run_pass_1_relations(run_pass_0(source)).relation_snapshot


def mesh_lines(relations, cut=()):
    """The lines of the mesh, each (its runs in walk order, closed); no line goes on through a cut hinge."""
    following = {run: into for run, (into, hinge) in relations.line_lattice.following.items() if hinge not in cut}
    return list(walks([e.id for e in relations.patch_chain_directional_evidence], following))


def step_relations(relations, walk, closed):
    """The stored relation of each step of a walk (run ids in walk order), the closing step too when it is closed:
    the one pair of node relations that holds both runs of the step."""
    stored = [r for found in relations.line_lattice.node_relations.values() for r in found]
    steps = list(zip(walk, walk[1:])) + ([(walk[-1], walk[0])] if closed else [])
    assert steps
    found = [[r for r in stored if {r.first_run_id, r.second_run_id} == {a, b}] for a, b in steps]
    assert all(len(pair) == 1 for pair in found)
    return [pair[0] for pair in found]


def _summary(relations):
    """The lines of more than one run: (number of runs, patches, closed), sorted."""
    patch = {e.id: str(e.patch_id).removeprefix("patch:seed:") for e in relations.patch_chain_directional_evidence}
    return sorted((len(ids), tuple(sorted({patch[run] for run in ids})), closed)
                  for ids, closed in mesh_lines(relations) if len(ids) > 1)


def _edges(relations):
    """Every step of a line as (edges of the run, edges of the next run, whether it crosses a hinge)."""
    edges = {e.id: e.source_edge_ids for e in relations.patch_chain_directional_evidence}
    return {(edges[a], edges[b], hinge is not None) for a, (b, hinge) in relations.line_lattice.following.items()}


@pytest.mark.parametrize("make, expected", [
    (make_single_quad_source, []),
    (make_detached_parallel_walls_source, []),
    (make_l_corridor_tunnel_seamed_folds_source, [(3, ("f_ceiling", "f_floor", "f_wall"), False)] * 2),
    (make_l_corridor_tunnel_single_patch_source, [(3, ("f_floor",), False)] * 2),
    (make_beveled_wall_corner_source, [(3, ("f_chamfer", "f_wall_a", "f_wall_b"), False)] * 2),
    (make_rounded_wall_corner_two_segment_source, [(4, ("f_round_1", "f_wall_a", "f_wall_b"), False)] * 2),
    (make_cylinder_tube_without_caps_with_two_seams_source, [(4, ("f0", "f2"), True)] * 2),
    # One SEAM_SELF Chain: a rim ends at its seam, it never goes on through it.
    (make_extruded_cross_source, [(12, ("f_side_0",), False)] * 2),
    # The lid is a polygon of many short sides, not a line that turns: the rims go on.
    (make_capped_decagon_prism_odd_strips_source, [(10, ("f0", "f5"), True)] * 2),
    (make_capped_square_prism_all_seams_source, []),
    # A strip of two sides over the corner of the same lid: its rim is one Chain that bends, its line goes on.
    (make_capped_hex_prism_uneven_strips_source, [(6, ("f0", "f2"), True)] * 2),
    (lambda: load_source_snapshot(DATA / "artist_cyl_multiseam.json"),
     [(32, ("f0", "f12", "f17", "f22", "f26", "f6"), True)] * 2),
    (lambda: load_source_snapshot(DATA / "artist_cyl32.json"), [(32, ("f0", "f6"), True)] * 2),
])
def test_lines_go_on_through_hinges_and_folds(make, expected):
    assert _summary(_relations(make())) == expected


def test_a_cap_and_its_side_share_no_line():
    relations = _relations(make_tube_with_cap_source())
    assert not any("f_cap" in patches and len(patches) > 1 for _, patches, _ in _summary(relations))


def test_a_cut_hinge_opens_a_ring_where_the_cut_is():
    relations = _relations(make_cylinder_tube_without_caps_with_two_seams_source())
    seams = sorted(adjacency.chain_id for adjacency in relations.patch_adjacencies.values())
    assert len(seams) == 2
    assert [(len(ids), closed) for ids, closed in mesh_lines(relations) if len(ids) > 1] == [(4, True)] * 2
    assert [(len(ids), closed) for ids, closed in mesh_lines(relations, seams[1:]) if len(ids) > 1] == [(4, False)] * 2
    assert [(len(ids), closed) for ids, closed in mesh_lines(relations, seams) if len(ids) > 1] == [(2, False)] * 4


def test_a_walk_that_returns_starts_at_the_first_run_given():
    ring = {"a": "b", "b": "c", "c": "a", "x": "y"}
    assert list(walks(("y", "c", "a", "x", "b"), ring)) == [(("x", "y"), False), (("c", "a", "b"), True)]
    # Without one of its runs the ring is open, and starts after the gap.
    assert list(walks(("c", "a"), ring)) == [(("c", "a"), False)]


def test_a_rim_turns_with_the_lid_behind_it():
    """Around a fully seamed box every side rim develops straight through each vertical hinge, yet it is the edge of
    a lid that turns there: no line goes on."""
    lattice = _relations(make_capped_square_prism_all_seams_source()).line_lattice
    straight = [r for found in lattice.node_relations.values() for r in found
                if r.kind is LatticeRelationKind.ACROSS_HINGE and r.angle_kind is RunCornerKind.STRAIGHT]
    assert straight and all(r.carries for r in straight) and not lattice.following


@pytest.mark.parametrize("flips", [(False, False), (False, True), (True, False), (True, True)])
def test_a_side_split_by_a_t_vertex_is_one_line_for_any_edge_order(flips):
    relations = _relations(make_t_vertex_wall_source(*flips))
    bottom = {e.id for e in relations.patch_chain_directional_evidence
              if str(e.patch_id).endswith("f_wall") and abs(e.direction[2]) < 1e-9 and e.length < 1.5}
    assert len(bottom) == 2
    assert any(bottom <= set(ids) for ids, _ in mesh_lines(relations))


def test_a_line_never_folds_back_over_a_reflex_corner():
    """Wall A butts into the vertical edge of a notch in wall B. Unfolded about the hinge its top continues B's top;
    its bottom lies on B's notch bottom and points back at the corner."""
    relations = _relations(make_reflex_corner_walls_source())
    line = {run: i for i, (ids, _) in enumerate(mesh_lines(relations)) for run in ids}

    def on(edge):
        return line[next(e.id for e in relations.patch_chain_directional_evidence if edge in e.source_edge_ids)]

    assert on("e_a_top") == on("e_b_top") and on("e_a_bottom") != on("e_b_notch_bottom")


def test_a_line_does_not_turn_back_over_the_tip_of_a_cone():
    """Three faces of a tetrahedron, 60 degrees each, as two patches: the two sides of the seam at the tip add up to
    180 degrees, but the run after the hinge is the other side of the run before it."""
    points = dict(a=(1., 1., 1.), b=(1., -1., -1.), c=(-1., 1., -1.), d=(-1., -1., 1.))
    relations = _relations(_mesh("tip", points, dict(one=("a", "b", "c"), p=("a", "c", "d"), q=("a", "d", "b")),
                                 [("a", "b"), ("a", "c")]))
    tip, = [r for found in relations.line_lattice.node_relations.values() for r in found
            if r.kind is LatticeRelationKind.SAME_CHAIN][:1]
    at_tip = {e.id for e in relations.patch_chain_directional_evidence if e.end_source_vertex_id == "a"}
    corners = [c.interior_angle_sum for c in relations.run_corner_relations if c.first_directional_evidence_id in at_tip]
    assert tip and sum(corners) == pytest.approx(pi)
    assert not any(hinge for _, hinge in relations.line_lattice.following.values())


def _fold(bend=0., split=False):
    """Two strips seamed along x = 0, whose ends lie on two straight lines. bend moves the middle of the seam aside,
    so that the seam is two runs; split adds a vertex that only bends one strip's outer side."""
    points = dict(a=(-1., 0., 0.), b=(0., 0., 0.), c=(1., 0., 0.), d=(1., 2., 0.), e=(0., 2., 0.), f=(-1., 2., 0.),
                  m=(bend, 1., 0.))
    return _mesh("fold", points, dict(left=("a", "b", "m", "e", "f"), right=("b", "c", "d", "e", "m")),
                 [("b", "m"), ("e", "m")])


@pytest.mark.parametrize("bend", (0., .5))
def test_a_line_goes_on_over_a_straight_or_a_bent_hinge(bend):
    relations = _relations(_fold(bend))
    hinge = [e for e in relations.patch_chain_directional_evidence if "e_b_m" in e.source_edge_ids]
    assert {len(e.source_edge_ids) for e in hinge} == ({1} if bend else {2})
    assert _edges(relations) == {(("e_a_b",), ("e_b_c",), True), (("e_d_e",), ("e_e_f",), True)}


def test_a_line_has_one_number_on_both_sides_of_a_hinge():
    """The overlay captions a line by its number: the two lines over the seam have one each, every other run its own."""
    relations = _relations(_fold())
    numbers = LatticeView(relations.line_lattice).line_numbers
    edges = [[edge for e in relations.patch_chain_directional_evidence if numbers[e.id] == number
              for edge in e.source_edge_ids] for number in set(numbers.values())]
    assert len(numbers) == len(relations.patch_chain_directional_evidence) == 8
    assert sorted(map(sorted, edges)) == [["e_a_b", "e_b_c"], ["e_a_f"], ["e_b_m", "e_e_m"], ["e_b_m", "e_e_m"],
                                          ["e_c_d"], ["e_d_e", "e_e_f"]]


@pytest.mark.parametrize("reverse", (False, True))
def test_nothing_goes_on_into_a_self_seam_nor_out_of_it(reverse):
    """A tube cut open along one edge, with a flap that carries that edge on above the rim: the side of the flap
    and the side of the seam make a straight corner in either winding."""
    points = {f"{k}{z}": (x, y, float(z)) for k, (x, y) in dict(a=(0., 0.), b=(1., 0.), c=(.5, .8)).items() for z in range(3)}
    faces = [("a0", "b0", "b1", "a1"), ("b0", "c0", "c1", "b1"), ("c0", "a0", "a1", "c1"), ("a1", "b1", "b2", "a2")]
    relations = _relations(_mesh("flap", points, {f"f{i}": f[::-1] if reverse else f for i, f in enumerate(faces)},
                                 [("a0", "a1")]))
    runs = {e.id: e.source_edge_ids for e in relations.patch_chain_directional_evidence}
    assert any({runs[c.first_directional_evidence_id], runs[c.second_directional_evidence_id]} == {("e_a0_a1",), ("e_a1_a2",)}
               and c.kind is RunCornerKind.STRAIGHT for c in relations.run_corner_relations)
    assert not any("e_a0_a1" in a + b for a, b, _ in _edges(relations))


def test_the_two_ends_of_a_sampled_bend_are_not_one_line():
    relations = _relations(load_source_snapshot(DATA / "bevel_cases" / "u_rounded_wall_noise_top.capture.json"))
    runs = {e.id: e for e in relations.patch_chain_directional_evidence}
    kinds = {frozenset((runs[c.first_directional_evidence_id].shape_kind, runs[c.second_directional_evidence_id].shape_kind))
             for c in relations.run_corner_relations if c.kind is RunCornerKind.STRAIGHT
             and runs[c.first_directional_evidence_id].patch_chain_id == runs[c.second_directional_evidence_id].patch_chain_id
             and c.first_directional_evidence_id not in relations.line_lattice.following}
    assert kinds == {frozenset((PatchChainShapeKind.SURFACE_LINE, PatchChainShapeKind.SURFACE_CURVE))}


def test_a_run_goes_on_into_one_run_and_out_of_one():
    for make in (make_t_vertex_wall_source, make_beveled_wall_corner_source, make_reflex_corner_walls_source,
                 make_extruded_cross_source, make_capped_decagon_prism_odd_strips_source):
        following = _relations(make()).line_lattice.following
        into = [b for b, _ in following.values()]
        assert len(into) == len(set(into)) and not any(a == b for a, (b, _) in following.items())
