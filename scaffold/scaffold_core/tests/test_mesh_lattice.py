"""
Layer: tests

Rules:
- G0 DD-56, slice LAT-2: the lattice of a mesh. Every pair of run ends at a node (a corner of a
  loop, or a bend of a Chain) has a relation: a corner of a patch, the two sides of one source edge (≡, of a Chain or of a
  slit), a pair read across straight hinge runs, or a pair at the node only. Which run a line goes on into
  (following) is the straight pairs of the lattice; an odd cycle is named inside a patch, not cut.
- Rule C (LAT-3): a tolerance decides each relation; its measurement error only marks it UNCERTAIN.
- Every component of carrying relations in a patch is a support, a contradictory one too; its seed is its
  strongest line (the longest tier, a tie by source order, never float noise). Parallels are measured in the patch.
- The lattice reads Layers 1-3 only: no plan, quilt, filter or solver frame.
- No production logic here.
"""

from collections import defaultdict
from dataclasses import replace
from math import degrees, fsum, isclose, pi
from pathlib import Path

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_2_geometry.measures import angle_between, subtract
from scaffold_core.layer_3_relations import line_lattice
from scaffold_core.layer_3_relations.roundoff import ANGLE_TOLERANCE
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind as Kind
from scaffold_core.layer_3_relations.line_lattice import boundary_normals, carries_a_direction
from scaffold_core.layer_3_relations.model import DihedralKind, RunCornerKind
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.tests.fixtures.capped_cylinder import make_capped_cylinder_source
from scaffold_core.tests.fixtures.chain_shape_surfaces import make_folded_strip_with_cap_source
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.fixtures.lattice_meshes import (
    make_arc_band_source,
    make_bent_seam_wall_source,
    make_box_corner_source,
    make_l_fold_source,
    make_saddle_source,
    make_seamed_flat_wall_source,
    make_slab_with_hole_source,
    make_turned_hole_slab_source,
    make_turned_holes_row_source,
    make_window_reveal_source,
)
from scaffold_core.tests.test_lattice_invariance import (
    _exact_ring, damaged, lattice_of, moved, relation_signature,
)
from scaffold_core.tests.test_mesh_lines import mesh_lines, step_relations
from scaffold_core.tests.test_surface_precision import _panels

RIGHT, STRAIGHT, OTHER = RunCornerKind.RIGHT, RunCornerKind.STRAIGHT, RunCornerKind.OTHER


class _Mesh:
    """A mesh lattice with its runs named by patch, start vertex and end vertex."""

    def __init__(self, source):
        self.context = run_pass_2_features(run_pass_1_relations(run_pass_0(source)))
        relations = self.context.relation_snapshot
        self.lattice = lattice_of(self.context, relations)
        self.runs = {e.id: e for e in relations.patch_chain_directional_evidence}
        self.run_by_name = {self.name(run): run for run in self.runs}
        self.line_of = {run: line for p in self.lattice.patches for line in p.lines for run in line.run_ids}

    def name(self, run):
        e = self.runs[run]
        return e.patch_id.rpartition(":")[2], e.start_source_vertex_id, e.end_source_vertex_id

    def line(self, patch, start, end):
        return self.line_of[self.run_by_name[patch, start, end]]

    def corner_vertices(self):
        """The source vertices where a loop of a patch has a corner."""
        vertices = self.context.topology_snapshot.vertices
        return {v for c in self.context.relation_snapshot.loop_corners for v in vertices[c.vertex_id].source_vertex_ids}

    def node(self, vertex):
        """The node at a source vertex."""
        return f"run_endpoint_junction:source:{vertex}"

    def relation(self, vertex, first, second):
        """The relation of two run ends at a node, named (patch, start, end)."""
        x, y = self.run_by_name[first], self.run_by_name[second]
        found = [r for r in self.lattice.node_relations[self.node(vertex)]
                 if {r.first_run_id, r.second_run_id} == {x, y}]
        assert len(found) == 1, (vertex, first, second, found)
        return found[0]

    def length(self, line):
        return fsum(self.runs[run].length for run in line.run_ids)

    def names(self, line_ids):
        lines = {line.id: line for p in self.lattice.patches for line in p.lines}
        return [self.name(lines[line].run_ids[0]) for line in line_ids]

    def named(self):
        """Every line by its first run's name: its group and support; the seeds of the supports."""
        lines = {self.name(line.run_ids[0]): (line.group, line.support)
                 for p in self.lattice.patches for line in p.lines}
        seeds = sorted(self.names([s.seed_line_id for p in self.lattice.patches for s in p.supports]))
        return lines, seeds

    def named_pairs(self):
        """The pairs at each node by run names: kind, angle kind, carry."""
        return sorted((node.rpartition(":")[2], *sorted((self.name(r.first_run_id), self.name(r.second_run_id))),
                       r.kind.value, r.angle_kind and r.angle_kind.value, r.carries)
                      for node, pairs in self.lattice.node_relations.items() for r in pairs)


def _right(relation, kind, carries=True):
    assert (relation.kind, relation.angle_kind, relation.carries) == (kind, RIGHT, carries)
    assert isclose(relation.angle, pi / 2, abs_tol=1e-6)


def _patch(mesh, patch_id):
    return next(p for p in mesh.lattice.patches if p.patch_id == patch_id)


def _kinds_between(mesh, patch, these, those):
    """The kinds of the relations of a patch between a line of one set and a line of the other."""
    return {r.kind for r in patch.relations
            if {mesh.line_of[r.first_run_id].id in these, mesh.line_of[r.second_run_id].id in those} == {True}
            or {mesh.line_of[r.first_run_id].id in those, mesh.line_of[r.second_run_id].id in these} == {True}}


def _assert_axes(mesh):
    """Every pair at a node that ties a direction (a pair across a hinge or the two sides of an edge) has parity 0
    exactly when its two runs are both along x or both along z; both parities occur, every line has a group and no
    line comes round to itself."""
    along_x = {run: abs(e.direction[0]) > .5 for run, e in mesh.runs.items()}
    tied = [r for found in mesh.lattice.node_relations.values() for r in found if carries_a_direction(r)]
    assert {r.parity for r in tied} == {0, 1}
    assert all(r.parity == int(along_x[r.first_run_id] != along_x[r.second_run_id]) for r in tied)
    assert all(line.group is not None for p in mesh.lattice.patches for line in p.lines)
    assert not any(closed for _, closed in mesh_lines(mesh.context.relation_snapshot))


def _rotate_face(source, face, k):
    """The same face with its vertex cycle started k vertices later."""
    ref = source.faces[face]
    turned = replace(ref, vertex_ids=ref.vertex_ids[k:] + ref.vertex_ids[:k], edge_ids=ref.edge_ids[k:] + ref.edge_ids[:k])
    return replace(source, faces={**source.faces, face: turned})


# ------------------------------------------------------------------ one patch: the symmetric corner


@pytest.mark.parametrize("size", ((1., 2., 3.), (1., 1., 1.)))
def test_three_perpendicular_lines_in_one_patch_are_one_support_with_a_named_odd_cycle(size):
    mesh = _Mesh(make_box_corner_source(*size, seams=False))
    patch, = mesh.lattice.patches
    support, = patch.supports
    assert len(support.line_ids) == 3 and patch.lines[[line.id for line in patch.lines].index(
        support.seed_line_id)].group == 0
    # The witness: three lines, each pair of them a right corner; one line at least has no group.
    cycle = support.odd_cycle
    assert len(cycle.line_ids) == 3 and set(cycle.line_ids) == set(support.line_ids)
    assert [r.kind for r in cycle.relations] == [Kind.CORNER] * 3 and sum(r.parity for r in cycle.relations) == 3
    assert any(line.group is None for line in patch.lines)
    # The strongest line is the seed: the longest, a tie by source order.
    longest = max(mesh.length(line) for line in patch.lines)
    assert support.seed_line_id == next(line.id for line in patch.lines if mesh.length(line) == longest)


# ------------------------------------------------------------------ three patches at a box corner


def test_the_relations_at_a_box_corner_cut_into_three_patches():
    # Patch X (z = 0) holds a1 = 0-a and b1 = 0-c; Y (x = 0) holds b3 = 0-c and c3 = 0-e; Z (y = 0) holds
    # a2 = 0-a and c2 = 0-e. Chains a, b, c are the seams at 0.
    mesh = _Mesh(make_box_corner_source())
    a1, b1 = ("X", "a", "0"), ("X", "0", "c")
    b3, c3 = ("Y", "c", "0"), ("Y", "0", "e")
    a2, c2 = ("Z", "0", "a"), ("Z", "e", "0")
    _right(mesh.relation("0", a1, b1), Kind.CORNER)
    straight = mesh.relation("0", a1, c3)
    assert (straight.kind, straight.angle_kind, straight.carries) == (Kind.ACROSS_HINGE, STRAIGHT, True)
    assert isclose(straight.angle, pi, abs_tol=1e-6) and straight.hinge_chain_id == "chain:e_0_c"
    _right(mesh.relation("0", a1, b3), Kind.ACROSS_HINGE)
    _right(mesh.relation("0", a1, c2), Kind.ACROSS_HINGE)
    same = mesh.relation("0", a1, a2)
    assert (same.kind, same.carries, same.dihedral_kind) == (Kind.SAME_CHAIN, True, DihedralKind.CONVEX)
    assert isclose(same.angle, pi / 2, abs_tol=1e-6) and same.parity == 0
    # Fifteen pairs of six run ends at 0; every one is read across a hinge or is a corner or a Chain.
    assert len(mesh.lattice.node_relations[mesh.node("0")]) == 15
    # Each of the three patches is one support of its own, with both groups.
    assert [(len(p.supports), {line.group for line in p.lines}) for p in mesh.lattice.patches] == [(1, {0, 1})] * 3


def test_a_box_corner_whose_seam_bends_at_the_corner_has_a_node_there():
    # Seams 0-a and 0-c only: X is one patch, Y and Z another; the Chain c-0-a bends at 0, no loop has a corner there.
    mesh = _Mesh(make_box_corner_source(seams=("a", "c")))
    assert "0" not in mesh.corner_vertices()
    assert mesh.node("0") in mesh.lattice.node_relations
    a1, b1, a2, b2 = ("X", "a", "0"), ("X", "0", "c"), ("Y", "0", "a"), ("Y", "c", "0")
    _right(mesh.relation("0", a1, b1), Kind.CORNER)
    for x, y in ((a1, a2), (b1, b2)):
        same = mesh.relation("0", x, y)
        assert (same.kind, same.carries, same.dihedral_kind) == (Kind.SAME_CHAIN, True, DihedralKind.CONVEX)
        assert isclose(same.angle, pi / 2, abs_tol=1e-6)
    # a1 and b2 develop through two hinge runs: straight through 0-a, a right angle through 0-c. Two readings
    # of one pair carry nothing (the record keeps the smallest).
    split = mesh.relation("0", a1, b2)
    assert (split.kind, split.angle_kind, split.carries) == (Kind.ACROSS_HINGE, RIGHT, False)
    assert isclose(split.angle, pi / 2, abs_tol=1e-6)


def test_a_slit_is_two_sides_of_one_edge_inside_one_patch():
    # One seam 0-a ending at 0: Layer 1 builds one pChain a -> 0 -> a. Its two runs lie along the same
    # source edge: ≡ at the tip, with the dihedral of the faces X and Z there; the patch is a box corner.
    mesh = _Mesh(make_box_corner_source(seams=("a",)))
    patch, = mesh.lattice.patches
    down, up = ("X", "a", "0"), ("X", "0", "a")
    tip = mesh.relation("0", down, up)
    assert (tip.kind, tip.carries, tip.parity, tip.dihedral_kind) == (
        Kind.SAME_CHAIN, True, 0, DihedralKind.CONVEX)
    assert isclose(tip.angle, pi / 2, abs_tol=1e-6)
    assert mesh.relation("a", down, up).kind is Kind.SAME_CHAIN
    # In the patch the two sides meet at a right corner (270 degrees), so their groups differ: an odd cycle.
    assert mesh.line(*down) != mesh.line(*up)
    # Where the slit opens, b-a is at a right angle to 0-a across it, yet one group holds both.
    before = ("X", "b", "a")
    assert mesh.relation("a", before, up).parity == 1 and mesh.line(*before).group == mesh.line(*up).group


def test_the_witness_of_an_odd_cycle_does_not_depend_on_the_order_of_the_records():
    context = run_pass_1_relations(run_pass_0(make_box_corner_source(seams=False)))
    rel = context.relation_snapshot
    again = damaged(context, run_corner_relations=rel.run_corner_relations[::-1],
                    run_endpoint_junctions=rel.run_endpoint_junctions[::-1])
    cycles = [[support.odd_cycle for patch in lattice.patches for support in patch.supports if support.odd_cycle]
              for lattice in (rel.line_lattice, again.relation_snapshot.line_lattice)]
    assert [len(found) for found in cycles] == [1, 1]
    first, second = (found[0] for found in cycles)
    assert first.line_ids == second.line_ids
    assert [(r.first_run_id, r.second_run_id, r.kind) for r in first.relations] == [
        (r.first_run_id, r.second_run_id, r.kind) for r in second.relations]


@pytest.mark.parametrize("edge,corner", (("e_b_c", "cba"), ("e_a_f", "afe"), ("e_d_e", "edc")))
def test_the_witness_of_an_odd_cycle_starts_at_the_first_corner_in_source_order_and_never_by_an_id(edge, corner):
    source = make_box_corner_source(1., 1., 1., seams=False)
    mesh = _Mesh(replace(source, edges={edge: source.edges[edge], **source.edges}))
    support, = mesh.lattice.patches[0].supports
    first = support.odd_cycle.relations[0]
    assert [mesh.name(run)[1:] for run in (first.first_run_id, first.second_run_id)] == [tuple(corner[:2]), tuple(corner[1:])]


# ------------------------------------------------------------------ the capped cylinder


def test_the_relations_of_a_capped_cylinder():
    mesh = _Mesh(make_capped_cylinder_source())
    t1, t1_end = ("s0", "t0", "t15"), ("s0", "t1", "t0")
    s1, s2 = ("s0", "t0", "b0"), ("s0", "b0", "t0")
    t2 = ("top", "t15", "t0")
    _right(mesh.relation("t0", t1_end, s1), Kind.CORNER)
    _right(mesh.relation("t0", t1, s2), Kind.CORNER)
    seam = mesh.relation("t0", s1, s2)
    assert (seam.kind, seam.carries, seam.dihedral_kind, seam.hinge_chain_id) == (
        Kind.SAME_CHAIN, True, DihedralKind.CONVEX, "chain:ev0")
    assert isclose(degrees(seam.angle), 360. / 16, abs_tol=1e-4)
    # The quilts read patch adjacencies: none is made of the tube with itself.
    assert all(a.first_patch_id != a.second_patch_id
               for a in mesh.context.relation_snapshot.patch_adjacencies.values())
    # t1 develops straight into itself across the seam, yet no line goes on through a seam of the tube with itself:
    # the two sides of the seam are two lines, and no run goes on into t1 or on from its end.
    across = mesh.relation("t0", t1, t1_end)
    assert (across.kind, across.angle_kind, across.carries) == (Kind.ACROSS_HINGE, STRAIGHT, True)
    assert mesh.line(*s1) != mesh.line(*s2)
    following = mesh.context.relation_snapshot.line_lattice.following
    assert mesh.run_by_name[t1_end] not in following and mesh.run_by_name[t1] not in {into for into, _ in following.values()}
    # The rim carries nothing: one run on the tube, sixteen on the cap, not the same edges.
    rim = mesh.relation("t0", t1, t2)
    assert (rim.kind, rim.carries, rim.dihedral_kind) == (Kind.SAME_CHAIN, False, DihedralKind.CONVEX)
    assert isclose(degrees(rim.angle), 90., abs_tol=1e-4)
    assert not any(r.carries for pairs in mesh.lattice.node_relations.values() for r in pairs
                   if r.kind is Kind.SAME_CHAIN and r.hinge_chain_id != "chain:ev0")
    caps = {p.patch_id: p.supports for p in mesh.lattice.patches if not p.patch_id.endswith("s0")}
    assert caps == {"patch:seed:top": (), "patch:seed:bot": ()}
    # A bend of the cap's rim Chain is a node.
    assert mesh.node("t5") == "run_endpoint_junction:source:t5"


@pytest.mark.parametrize("cap_shift", (0, 5, 11))
def test_a_closed_rim_side_starts_at_the_seam_node(cap_shift):
    # A cap's rim is one closed Chain whose tube side has ends at the seam: the cap's side starts there too,
    # wherever the cap's face cycle starts (the bottom cap's starts at b15 when it is not shifted).
    mesh = _Mesh(make_capped_cylinder_source(cap_shift=cap_shift))
    assert mesh.corner_vertices() == {"t0", "b0"}
    starts = {use.patch_id: use.start_vertex_id for use in mesh.context.topology_snapshot.patch_chains.values()}
    assert starts["patch:seed:top"] == "vertex:t0" and starts["patch:seed:bot"] == "vertex:b0"
    assert relation_signature(mesh.context) == relation_signature(_Mesh(make_capped_cylinder_source()).context)


def test_a_tube_cut_by_two_seams_has_two_closed_lines_of_two_runs():
    mesh = _Mesh(make_capped_cylinder_source(seams=(0, 8)))
    rel = mesh.context.relation_snapshot
    rings = [ids for ids, closed in mesh_lines(rel) if closed]
    assert len(rings) == 2
    for ids in rings:
        assert {mesh.name(run)[0] for run in ids} == {"s0", "s8"}
        steps = step_relations(rel, ids, True)
        # The rim goes round the tube over two patches: it crosses a hinge twice, straight each time.
        hinges = [r for r in steps if r.kind is Kind.ACROSS_HINGE]
        assert len(hinges) == 2 and all((r.angle_kind, r.carries) == (STRAIGHT, True) for r in hinges)
        assert all(r.kind is Kind.CORNER and r.angle_kind is STRAIGHT for r in steps if r not in hinges)


# ------------------------------------------------------------------ walls, a wall cut by seams, a reveal


def test_a_ring_of_walls_has_a_group_on_every_line_and_two_lines_that_go_round_it():
    mesh = _Mesh(_exact_ring())
    rel = mesh.context.relation_snapshot
    assert len(mesh.lattice.patches) == 4
    assert all(line.group is not None for p in mesh.lattice.patches for line in p.lines)
    # The top and the bottom edges go round the building: two closed lines across the four corners.
    rings = [ids for ids, closed in mesh_lines(rel) if closed]
    assert len(rings) == 2
    for ids in rings:
        assert len(ids) == 4 and len({mesh.runs[run].patch_id for run in ids}) == 4
        steps = step_relations(rel, ids, True)
        assert all((r.kind, r.angle_kind, r.carries) == (Kind.ACROSS_HINGE, STRAIGHT, True) for r in steps)


def test_the_pairs_of_a_flat_wall_cut_by_seams_tie_the_directions_of_its_axes():
    _assert_axes(_Mesh(make_seamed_flat_wall_source()))


@pytest.mark.parametrize("placement", ("rotated", "noise 1", "noise 2", "noise 3"))
def test_the_lattice_of_a_flat_wall_does_not_move_with_rotation_or_noise(placement):
    # All 24 lines are 1 m: their lengths tie by the line tolerance, so float noise never picks a seed.
    source = make_seamed_flat_wall_source()
    reference = _Mesh(moved(source))
    lines, _ = reference.named()
    assert len(lines) == 24
    assert len({round(reference.length(line), 9) for p in reference.lattice.patches for line in p.lines}) == 1
    placed = (moved(source, degrees=degrees(0.7)) if placement == "rotated"
              else moved(source, microns=10., seed=int(placement[-1])))
    mesh = _Mesh(placed)
    assert mesh.named() == reference.named()


def test_the_pairs_of_a_flat_wall_cut_by_bent_seams_tie_the_directions_of_its_axes():
    # The seams A|B and B|C bend; each of their straight runs carries the direction across, run by run. The lines
    # on the two sides of a bent seam overlap; continuing along them is no closed line.
    mesh = _Mesh(make_bent_seam_wall_source())
    _assert_axes(mesh)
    bend = mesh.relation("1_1", ("q0_0", "2_1", "1_1"), ("q1_1", "1_1", "2_1"))
    assert (bend.kind, bend.carries, bend.dihedral_kind) == (Kind.SAME_CHAIN, True, DihedralKind.COPLANAR)
    assert mesh.node("1_1") == "run_endpoint_junction:source:1_1"


def test_each_rim_line_of_a_reveal_in_one_patch_returns_to_itself():
    # The reveal is one patch, its rim one closed Chain with a loop corner at one corner at most.
    mesh = _Mesh(make_window_reveal_source(corner_seams=False))
    reveal, = (p for p in mesh.lattice.patches if p.patch_id != "patch:seed:W00")
    following = mesh.context.relation_snapshot.line_lattice.following
    assert reveal.lines
    for line in reveal.lines:
        assert following[line.run_ids[-1]] == (line.run_ids[0], None)


# ------------------------------------------------------------------ an L fold, slabs with a hole, a saddle


def test_an_l_fold_has_exact_groups_in_each_patch():
    mesh = _Mesh(make_l_fold_source())
    floor, wall = mesh.lattice.patches
    assert [line.group for line in floor.lines] == [0, 1, 0, 1]
    assert [line.group for line in wall.lines] == [1, 0, 1, 0]
    assert floor.supports[0].seed_line_id == mesh.line("F", "a", "b").id
    assert wall.supports[0].seed_line_id == mesh.line("W", "a", "f").id
    hinge = mesh.relation("a", ("F", "a", "b"), ("W", "b", "a"))
    assert (hinge.kind, hinge.carries, hinge.parity, hinge.dihedral_kind) == (
        Kind.SAME_CHAIN, True, 0, DihedralKind.CONCAVE)


@pytest.mark.parametrize("turn", (0., 30.))
def test_a_slab_with_a_hole_is_one_support_without_rejected_corners(turn):
    mesh = _Mesh(make_slab_with_hole_source(turn))
    patch, = mesh.lattice.patches
    support, = patch.supports
    assert all(line.group is not None for line in patch.lines) and support.odd_cycle is None
    assert len(support.line_ids) == 8
    # Lines in source order (LAT-4: the smallest Layer 0 edge index), named by their runs: the outline from g00
    # (the seed, group 0) and the hole; opposite sides share a group.
    outline = [("g00", "g30"), ("g30", "g33"), ("g33", "g03"), ("g03", "g00")]
    hole = [("g11", "g12"), ("g12", "g22"), ("g22", "g21"), ("g21", "g11")]
    group = {line.id: line.group for line in patch.lines}
    assert [group[mesh.line("f00", *ends).id] for ends in outline] == [0, 1, 0, 1]
    assert [group[mesh.line("f00", *ends).id] for ends in hole] == [1, 0, 1, 0]
    assert support.seed_line_id == mesh.line("f00", "g00", "g30").id
    # The hole is reached by parallels alone: no corner joins it to the outline.
    assert _kinds_between(mesh, patch, {mesh.line("f00", *ends).id for ends in hole},
                          {mesh.line("f00", *ends).id for ends in outline}) == {Kind.PARALLEL}


@pytest.mark.parametrize("far_quad", (None, (8., "a0"), (8., "zz"), (-2., "a0")))
def test_parallels_are_measured_in_their_patch_alone(far_quad):
    # The hole is turned by 4 degrees, within the corner tolerance of the outline: one support. A quad
    # elsewhere, turned or named in any way, changes nothing (no direction of another patch is read).
    mesh = _Mesh(make_turned_hole_slab_source(4., far_quad))
    slab = _patch(mesh, "patch:seed:f0")
    support, = slab.supports
    assert len(support.line_ids) == 8 and support.odd_cycle is None
    outline = {mesh.line("f0", f"o{i}", f"o{(i + 1) % 4}").id for i in range(4)}
    hole = {line.id for line in slab.lines if line.id not in outline}
    assert hole and _kinds_between(mesh, slab, hole, outline) == {Kind.PARALLEL}
    assert len([r for r in slab.relations if r.kind is Kind.PARALLEL]) == 6


def _parallel_lines(mesh, patch):
    """The lines of each parallel class of a patch: its relations are stars about the anchor."""
    classes = defaultdict(set)
    for r in _patch(mesh, patch).relations:
        if r.kind is Kind.PARALLEL:
            classes[r.first_run_id].update((mesh.line_of[r.first_run_id].id, mesh.line_of[r.second_run_id].id))
    return list(classes.values())


def test_a_parallel_class_is_held_by_its_anchor_not_by_a_chain_of_neighbours():
    # Holes turned by 3 degrees more each, through 21 degrees: each is within the corner tolerance of the next,
    # but a class takes only lines within it of its anchor, the longest run (the outline's 24 m side).
    mesh = _Mesh(make_turned_holes_row_source())
    patch = _patch(mesh, "patch:seed:f0_0")
    for r in patch.relations:
        if r.kind is Kind.PARALLEL:
            turn = angle_between(mesh.runs[r.first_run_id].direction, mesh.runs[r.second_run_id].direction)
            assert min(turn, pi - turn) <= ANGLE_TOLERANCE, (mesh.name(r.first_run_id),
                                                                        mesh.name(r.second_run_id))
    bottom, top = mesh.line("f0_0", "c0_0", "c8_0").id, mesh.line("f0_0", "c8_1", "c0_1").id
    holes = [{mesh.line("f0_0", f"h{k}_1", f"h{k}_0").id, mesh.line("f0_0", f"h{k}_3", f"h{k}_2").id}
             for k in range(8)]
    classes = _parallel_lines(mesh, "patch:seed:f0_0")
    # The two long sides of the rectangle are one class with the holes at 0 and 3 degrees; then the holes pair
    # off, each class anchored on the first of its tied holes in source order.
    assert {bottom, top} | holes[0] | holes[1] in classes
    assert all(holes[k] | holes[k + 1] in classes for k in (2, 4, 6))
    assert len(patch.supports) == 4
    # A smooth arc is a surface curve, not lines: its runs join no class, and its two ends are not parallel.
    assert _parallel_lines(_Mesh(make_arc_band_source()), "patch:seed:q0") == []


def test_a_hole_turned_beyond_the_corner_tolerance_is_its_own_support():
    assert degrees(ANGLE_TOLERANCE) < 30.
    mesh = _Mesh(make_turned_hole_slab_source(30.))
    slab = _patch(mesh, "patch:seed:f0")
    assert len(slab.supports) == 2
    # Opposite sides of each loop are parallel; no parallel joins the hole to the outline.
    support = {run: line.support for line in slab.lines for run in line.run_ids}
    parallels = [r for r in slab.relations if r.kind is Kind.PARALLEL]
    assert len(parallels) == 4 and all(support[r.first_run_id] == support[r.second_run_id] for r in parallels)


def test_a_saddle_carries_no_other_angle_across_its_hinges():
    # At the middle of the saddle two corners through a hinge sum to 189 degrees: OTHER, which never carries.
    # Read as a right angle it would close a false odd cycle.
    mesh = _Mesh(make_saddle_source())
    other = [r for pairs in mesh.lattice.node_relations.values() for r in pairs
             if r.kind is Kind.ACROSS_HINGE and r.angle_kind is OTHER]
    assert other and not any(r.carries for r in other) and all(r.parity is None for r in other)


def test_a_hinge_whose_sides_are_cut_into_different_runs_carries_nothing():
    # The strip reads the cross Chain as one surface line of three edges, the cap as three runs of one: no run
    # of that hinge lies along the same source edges on both sides, so nothing is carried across it.
    mesh = _Mesh(make_folded_strip_with_cap_source())
    for vertex, cap in (("p0_0", ("f_cap", "p1_0", "p0_0")), ("p3_0", ("f_cap", "p3_0", "p2_0"))):
        same = mesh.relation(vertex, cap, ("f_strip0", "p0_0", "p3_0"))
        assert (same.kind, same.carries, same.parity) == (Kind.SAME_CHAIN, False, None)
    assert not any(r.carries for pairs in mesh.lattice.node_relations.values() for r in pairs
                   if r.kind is not Kind.CORNER)
    # The strip is folded: only its runs along the fold are tangent to all its faces, and they are its one
    # parallel class; the cross run is not compared with the far edge in the plane of one face.
    strip = _patch(mesh, "patch:seed:f_strip0")
    parallels = {frozenset((mesh.name(r.first_run_id), mesh.name(r.second_run_id)))
                 for r in strip.relations if r.kind is Kind.PARALLEL}
    assert parallels == {frozenset((("f_strip0", "p3_0", "p3_2"), ("f_strip0", "p0_2", "p0_0")))}


# ------------------------------------------------------------------ rules shared by every mesh


MESHES = {
    "box": make_box_corner_source,
    "bent box": lambda: make_box_corner_source(seams=("a", "c")),
    "slit": lambda: make_box_corner_source(seams=("a",)),
    "cylinder": make_capped_cylinder_source,
    "tube": lambda: make_capped_cylinder_source(segments=12, seams=()),
    "wall": make_seamed_flat_wall_source,
    "bent wall": make_bent_seam_wall_source,
    "reveal": make_window_reveal_source,
    "saddle": make_saddle_source,
    "fold": make_l_fold_source,
}


@pytest.mark.parametrize("name", MESHES)
def test_only_corners_and_straight_hinge_runs_carry_and_never_an_other_angle(name):
    mesh = _Mesh(MESHES[name]())
    for pairs in mesh.lattice.node_relations.values():
        for r in pairs:
            assert r.carries == (r.parity is not None)
            if r.kind is Kind.AT_NODE or r.angle_kind is OTHER:
                assert not r.carries, r
            if r.kind is Kind.CORNER:
                assert r.carries == (r.angle_kind in (STRAIGHT, RIGHT))


@pytest.mark.parametrize("name", ("bent box", "bent wall", "saddle", "slit"))
def test_the_pairs_at_a_node_do_not_depend_on_the_order_of_face_vertices(name):
    source = MESHES[name]()
    reference = _Mesh(source).named_pairs()
    for face in source.faces:
        for k in range(1, len(source.faces[face].vertex_ids)):
            assert _Mesh(_rotate_face(source, face, k)).named_pairs() == reference, (face, k)


def test_a_corner_pair_at_a_node_ties_no_direction_across_lines_of_two_patches():
    # A corner of a patch is that patch's own relation: it carries a parity, yet ties no direction across a hinge.
    def pair(kind, angle_kind, carries=True):
        return line_lattice.LatticeRelation(kind, "ra", "rb", pi / 2, angle_kind, carries, None, "n")

    corner = pair(Kind.CORNER, RIGHT)
    assert corner.carries and corner.parity == 1 and not carries_a_direction(corner)
    assert carries_a_direction(pair(Kind.ACROSS_HINGE, RIGHT)) and carries_a_direction(pair(Kind.ACROSS_HINGE, STRAIGHT))
    assert carries_a_direction(pair(Kind.SAME_CHAIN, None))
    assert not carries_a_direction(pair(Kind.ACROSS_HINGE, OTHER, False))


def test_rule_c_marks_a_pair_whose_development_lies_within_its_error_of_the_corner_tolerance():
    # The corner tolerance alone decides the kind of each development; the error of the corners only marks it.
    def classed(kind, *readings):
        return line_lattice._classified(kind, ("a", "b"), "n", [(a, None, e, ()) for a, e in readings],
                                        lambda *_: None)

    edge = pi / 2 + ANGLE_TOLERANCE
    for angle, error, kind, carries, marked in ((edge - 1e-9, 1e-6, RIGHT, True, True),
                                                (edge - 1e-9, 1e-12, RIGHT, True, False),
                                                (edge + 1e-9, 1e-6, OTHER, False, True),
                                                (pi / 2, 1e-6, RIGHT, True, False)):
        pair = classed(Kind.ACROSS_HINGE, (angle, error))
        assert (pair.angle_kind, pair.carries, pair.uncertain) == (kind, carries, marked)
    # Two readings: a mark of either marks the pair, and they carry nothing whatever the marks.
    pair = classed(Kind.ACROSS_HINGE, (edge - 1e-9, 1e-6), (pi, 1e-6))
    assert (pair.carries, pair.uncertain) == (False, True)
    # Through a hinge run that is not straight a pair carries nothing, whatever its class (AT_NODE).
    assert classed(Kind.AT_NODE, (pi / 2, 1e-6)).carries is False


@pytest.mark.parametrize("turn,joined,marked", ((-1e-6, True, True), (-1e-3, True, False), (1e-6, False, False)))
def test_rule_c_marks_a_parallel_within_its_error_of_the_corner_tolerance(turn, joined, marked):
    # The hole is turned by the corner tolerance plus `turn` degrees: the tolerance alone decides whether it
    # joins the outline's parallel classes. A turn within the error of the run directions only marks its
    # parallels. A hole that does not join by less than that error could join: its own parallels are marked, since
    # the class of the outline would take their lines one by one. The parallels of the outline never are.
    mesh = _Mesh(make_turned_hole_slab_source(degrees(ANGLE_TOLERANCE) + turn))
    slab = _patch(mesh, "patch:seed:f0")
    parallels = [r for r in slab.relations if r.kind is Kind.PARALLEL]
    across = [r for r in parallels if mesh.name(r.first_run_id)[1][0] != mesh.name(r.second_run_id)[1][0]]
    assert len(slab.supports) == (1 if joined else 2) and len(across) == (4 if joined else 0)
    assert all(r.uncertain is marked for r in across)
    own = [r for r in parallels if r not in across and mesh.name(r.first_run_id)[1][0] == "i"]
    assert len(own) == (0 if joined else 2) and all(r.uncertain for r in own)
    assert not any(r.uncertain for r in slab.relations if r not in across and r not in own)


def test_rule_c_marks_the_parallels_of_a_patch_at_the_edge_of_flat():
    # A tent over a 3 x 1 m outline whose corner c is lifted. While the outline is flat within tau its opposite
    # sides are parallel; past tau no side is tangent to every face and no pair is left. The corner is bisected
    # to 10 nm, under the float32 error of the positions: the pairs that would go are marked, 10 um away none is.
    def tent(lift):
        points = {"a": (0., 0., 0.), "b": (3., 0., 0.), "c": (3., 1., lift), "d": (0., 1., 0.), "top": (1.5, .5, .3)}
        mesh = _Mesh(_mesh("tent", points, {side: (*side, "top") for side in ("ab", "bc", "cd", "da")}, ()))
        patch, = mesh.lattice.patches
        flat = patch.patch_id in boundary_normals(mesh.context.relation_snapshot.patch_chain_directional_evidence,
                                                  mesh.context.geometry_facts)
        return flat, [r.uncertain for r in patch.relations if r.kind is Kind.PARALLEL]

    low, high = 0., .04
    while high - low > 1e-8:
        middle = (low + high) / 2
        low, high = (middle, high) if tent(middle)[0] else (low, middle)
    assert (tent(low), tent(high)) == ((True, [True, True]), (False, []))
    assert tent(low - 1e-5) == (True, [False, False])


def test_rule_c_marks_the_coplanar_seams_far_from_the_origin_and_keeps_their_kind():
    # The 2 mm/m sheared panels (R 1977 at 256 m): far from the origin the error of a hinge dihedral exceeds
    # tau. The structural tolerance still decides COPLANAR as at the origin; the error only marks the pairs.
    base = _panels(.15, shear=.002, offset=(0, 0, 0)).source_snapshot

    def seams(source):
        return {(node, r.first_run_id, r.second_run_id): (r.dihedral_kind, r.uncertain)
                for node, pairs in _Mesh(source).lattice.node_relations.items() for r in pairs
                if r.kind is Kind.SAME_CHAIN}

    near, far = seams(moved(base)), seams(moved(base, 0., 256.18248336009935, 0, 937))
    assert near.keys() == far.keys() and {key: kind for key, (kind, _) in far.items()} == {
        key: kind for key, (kind, _) in near.items()}
    assert not any(mark for _, mark in near.values())
    assert {kind for kind, mark in far.values() if mark} == {DihedralKind.COPLANAR}


# =========================================================================== LAT-6a: the closure on a long base


def _closures(context):
    """Every pair at a node with its class and closure (LatticeClosure or None), and the lattice."""
    mesh = lattice_of(context)
    return [r for found in mesh.node_relations.values() for r in found], mesh


@pytest.mark.parametrize("make", [make_box_corner_source, make_folded_strip_with_cap_source, _exact_ring])
def test_clean_corners_and_hinges_close_exactly_on_the_chords_of_their_runs(make):
    pairs, mesh = _closures(_Mesh(make()).context)
    closed = [r for r in pairs if r.kind in (Kind.CORNER, Kind.ACROSS_HINGE) and r.carries
              and r.angle_kind in (STRAIGHT, RIGHT)]
    assert closed and all(r.closure is not None and r.closure.exact for r in closed)
    assert all(r.closure.residual < 1e-9 for r in closed) and mesh.diagnostics == ()
    # Every other pair has no closure: it carries nothing, or it is ≡, or it is read at the node only.
    assert all(r.closure is None for r in pairs if r not in closed)


def test_a_kink_out_of_the_face_plane_turns_no_chord():
    # The middle of the long panels is pushed 2 mm out of their plane: every vertex of a long side turns on its
    # surface (the internal development of its runs sums those turns) and the fans across the hinges lie
    # 2.7-5.3 milliradians from pi. The kink lies out of each side face's plane, so the chords do not turn:
    # every carrying pair closes exactly on them (the hybrid of the study, LAT-6a §1).
    clean, noisy = (_closures(_panels(.15, midpoint=m))[0] for m in (0., .002))
    context = _panels(.15, midpoint=.002)
    shapes = {p.id: p for p in context.relation_snapshot.patch_chain_shape_relations}
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}

    def internal(r):
        return sum(abs(t) for run in (r.first_run_id, r.second_run_id)
                   for t, _ in shapes[runs[run].shape_relation_id].measured_turns)

    straight = [r for r in noisy if r.closure is not None and r.angle_kind is STRAIGHT]
    bent = [r for r in straight if abs(r.angle - pi) > 1e-3]
    assert bent and all(r.closure.exact for r in noisy if r.closure is not None)
    # Negative control: the fans alone are not exact, and the six sides kinked within their own face turn by more than
    # tau inside. The kink of the cross panel is square to its faces: their sides stay straight.
    assert all(not line_lattice.structural_match(abs(r.angle - pi), 0.) for r in bent)
    turned = [r for r in bent if internal(r) > 1e-3]
    assert len(turned) == 6 and len(bent) == 10 and all(internal(r) < 1e-4 for r in bent if r not in turned)
    assert len(clean) == len(noisy) and all(r.closure.exact for r in clean if r.closure is not None)


def test_a_turn_in_the_face_plane_turns_the_chord():
    # The fold of test_noisy_surface_paths: the side b-m-e of the first panel turns 2 cm in the panel's own plane.
    # At its ends the fans lie 0.02 rad from the right angle, a turn in the side face's plane: the chord b-e
    # turns with it and the corners close exactly on the chord.
    from scaffold_core.tests.test_noisy_surface_paths import _fold
    pairs, _ = _closures(_fold())
    runs = {e.id: e for e in _fold().relation_snapshot.patch_chain_directional_evidence}
    bent = [r for r in pairs if r.closure is not None and r.angle_kind is RIGHT and abs(r.angle - pi / 2) > 1e-2]
    assert bent and all(r.closure.exact for r in bent)
    assert all(max(len(runs[run].segment_indices) for run in (r.first_run_id, r.second_run_id)) == 2 for r in bent)
    # Negative control: the saddle's corners are right by the corner tolerance, 4.7 degrees off on the surface,
    # and no chord straightens them; the slope of the fold's far panel leaves 4e-4 rad on a one-segment chord.
    saddle, _ = _closures(_Mesh(make_saddle_source()).context)
    assert all(not r.closure.exact and r.closure.residual > 1e-2 for r in saddle
               if r.closure is not None and r.kind is Kind.CORNER)
    assert any(r.closure is not None and not r.closure.exact for r in pairs)


def test_a_side_face_without_a_normal_leaves_its_pairs_unmeasured_and_named():
    # LAT-6a decision 8: a chord on a side face without a normal (a degenerate face) cannot be measured. The pair
    # keeps its class and carries, but has no closure, and the lattice names it; nothing fails.
    context = _Mesh(make_box_corner_source()).context
    geometry = context.geometry_facts
    side_id = sorted(geometry.patch_chain_facts)[0]
    side = geometry.patch_chain_facts[side_id]
    broken = replace(side, segment_side_normals=(None,) * len(side.segment_side_normals))
    damaged = replace(context, geometry_facts=replace(
        geometry, patch_chain_facts={**geometry.patch_chain_facts, side_id: broken}))
    pairs, mesh = _closures(damaged)
    runs = {e.id for e in context.relation_snapshot.patch_chain_directional_evidence if e.patch_chain_id == side_id}
    touched = [r for r in pairs if {r.first_run_id, r.second_run_id} & runs and r.kind is Kind.CORNER]
    assert touched and all(r.carries and r.closure is None for r in touched)
    diagnostic, = mesh.diagnostics
    assert diagnostic.code == "LATTICE_CLOSURE_UNMEASURED"
    assert all(any(r.first_run_id in item and r.second_run_id in item for item in diagnostic.entity_ids)
               for r in touched)
    # The other pairs still close (negative control).
    assert all(r.closure is not None and r.closure.exact for r in pairs
               if r.carries and r.kind is Kind.CORNER and not {r.first_run_id, r.second_run_id} & runs)


def _capture(name):
    return load_source_snapshot(Path(__file__).parent / "data" / name)


@pytest.mark.parametrize("make", [
    make_seamed_flat_wall_source, make_saddle_source,
    lambda: _capture("bevel_cases/u_rounded_wall_noise_top.capture.json"),  # runs whose first and last segments differ in direction
])
def test_a_pair_met_at_the_node_only_shows_the_angle_between_its_edges(make):
    # No hinge at the node develops the pair: the record shows the 3D angle between the two edges as they leave it.
    mesh = _Mesh(make())
    source = mesh.context.source_snapshot
    position = {v: x.position for v, x in source.vertices.items()}
    patch = {run: e.patch_id for run, e in mesh.runs.items()}
    seen = set()
    for node, pairs in mesh.lattice.node_relations.items():
        vertex = node.rpartition(":")[2]
        hinged = {frozenset((patch[r.first_run_id], patch[r.second_run_id])) for r in pairs if r.kind is Kind.SAME_CHAIN}
        for pair in pairs:
            if pair.kind is not Kind.AT_NODE or frozenset((patch[pair.first_run_id], patch[pair.second_run_id])) in hinged:
                continue
            away = []
            for run in (mesh.runs[pair.first_run_id], mesh.runs[pair.second_run_id]):
                far = [w for key in run.source_edge_ids for w in source.edges[key].vertex_ids
                       if vertex in source.edges[key].vertex_ids and w != vertex]
                away.append([subtract(position[w], position[vertex]) for w in far])
            assert any(isclose(pair.angle, angle_between(a, b), abs_tol=1e-6) for a in away[0] for b in away[1])
            assert not pair.carries
            seen.add(round(pair.angle, 3))
    assert len(seen) > 1
