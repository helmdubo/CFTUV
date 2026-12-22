"""
Layer: tests

Rules:
- G0 DD-56: the lattice of one patch reads the relation snapshot and the Layer 2 facts, no drift.
  It does not change with the plan, the filter or the solver frame of the patch's quilt.
- The two lines of every right corner lie in different groups; every right-corner component has its
  own support, whose seed is group 0.
- Where both the patch lattice and the Layer 5 island decide a run, they agree up to exchanging the
  two groups of a support.
- The overlay marks are additive: runs where the lattice and the drawn structure say different things.
- The overlay draws what rule C marks UNCERTAIN (LAT-3) at the edge slots of each marked record.
- No production logic here.
"""

from collections import defaultdict
from math import cos, fsum, pi, radians, sin

import pytest

from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.pipeline.display.spines import surface_spines
from scaffold_core.pipeline.display.inspection import (
    UncertainView, inspect_lattice, inspect_nodes, inspect_uncertain,
)
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import prepare_quilts, solve_quilts
from scaffold_core.tests.fixtures.lattice_meshes import make_box_corner_source
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.run_corner_sheets import make_notched_sheet_source
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_lattice_invariance import _exact_ring, _stair, lattice_of, moved
from scaffold_core.tests.test_rule_c_mark import flipped
from scaffold_core.tests.test_surface_precision import _panels
from scaffold_core.user_filters.model import FilterOptions

AXES = {"AXIS_A": "AXIS_B", "AXIS_B": "AXIS_A"}
PARALLEL = LatticeRelationKind.PARALLEL
NO_UP = FilterOptions()


def _floor_and_wall(bump=.2):
    """A flat 2 x 2 floor and a wall on its edge y = 0 whose middle vertex is pushed out: not planar."""
    points = {f"f{i}{j}": (float(i), float(j), 0.) for i in range(3) for j in range(3)}
    points.update({f"w{i}{k}": (float(i), -bump if (i, k) == (1, 1) else 0., float(k))
                   for i in range(3) for k in (1, 2)})

    def wall(i, k):
        return f"f{i}0" if k == 0 else f"w{i}{k}"

    faces = {f"F{i}{j}": (f"f{i}{j}", f"f{i + 1}{j}", f"f{i + 1}{j + 1}", f"f{i}{j + 1}")
             for i in range(2) for j in range(2)}
    faces.update({f"W{i}{k}": (wall(i, k), wall(i, k + 1), wall(i + 1, k + 1), wall(i + 1, k))
                  for i in range(2) for k in range(2)})
    return _mesh("floor_wall", points, faces, seam_edges=[("f00", "f10"), ("f10", "f20")])


def _two_components():
    """One flat face: a right corner at 0 and 90 degrees, another at 135 and 225 degrees, an oblique close."""
    outline = [(0., 0.), (4., 0.), (4., 2.)]
    for size, degrees in ((2., 135.), (1.5, 225.)):
        x, y = outline[-1]
        outline.append((x + size * cos(radians(degrees)), y + size * sin(radians(degrees))))
    points = {str(i): (x, y, 0.) for i, (x, y) in enumerate(outline)}
    return _mesh("two_components", points, {"f": tuple(points)})


def _box_corner():
    """Three faces of a box corner in one patch: three mutually perpendicular lines (test_lattice_boundaries)."""
    points = {"0": (0., 0., 0.), "a": (1., 0., 0.), "b": (1., 2., 0.), "c": (0., 2., 0.),
              "d": (0., 2., 3.), "e": (0., 0., 3.), "f": (1., 0., 3.)}
    return _mesh("corner", points, {"x": ("0", "a", "b", "c"), "y": ("0", "c", "d", "e"), "z": ("0", "e", "f", "a")})


def _stepped_seam():
    """Two flat faces split by a stair-shaped seam: the shared Chain is not one surface line."""
    points = {"a": (0., 0., 0.), "b": (4., 0., 0.), "c": (4., 1., 0.), "d": (2., 1., 0.), "e": (2., 2., 0.),
              "f": (0., 2., 0.), "g": (4., 3., 0.), "h": (0., 3., 0.)}
    faces = {"A": ("a", "b", "c", "d", "e", "f"), "B": ("c", "g", "h", "f", "e", "d")}
    return _mesh("stepped_seam", points, faces, seam_edges=[("c", "d"), ("d", "e"), ("e", "f")])


def _spine_pair(top=1.):
    """A rectangle-like A with right corners and a parallelogram B behind an oblique seam.

    The bottom and the top continue straight from A into B: two compound spines. B has no right corner;
    its bottom and top are parallel, one support of group 0 (G0 DD-56). top lifts B's top corner f: then
    only the bottom continues, and no side of B is parallel to another.
    """
    points = {"a": (0., 0., 0.), "b": (2., 0., 0.), "c": (2.5, 1., 0.), "d": (0., 1., 0.), "e": (4., 0., 0.),
              "f": (4.5, top, 0.)}
    return _mesh("spine_pair", points, {"A": ("a", "b", "c", "d"), "B": ("b", "e", "f", "c")}, seam_edges=[("b", "c")])


FIXTURES = {
    "ring": _exact_ring,
    "planar_stair": lambda: _stair(3., 1., 3., 0.),
    "bumped_stair": lambda: _stair(3., 1., 3., .15),
    "floor_wall": _floor_and_wall,
    "two_components": _two_components,
    "notched_sheet": lambda: make_notched_sheet_source(False),
    "folded_notched_sheet": lambda: make_notched_sheet_source(True),
    "stepped_seam": _stepped_seam,
    "spine_pair": _spine_pair,
}


def _relations(source):
    return run_pass_2_features(run_pass_1_relations(run_pass_0(source)))


def _lattices(context):
    return {p.patch_id: p for p in lattice_of(context).patches}


def _solve(base, filters=NO_UP):
    plan = plan_quilts(run_pass_3_filters(base, filters))
    result, _ = solve_quilts(plan, structural_rows=True)
    return plan, result


def _corner_lines(context, lattice):
    """The two lines of each RIGHT corner and each bridged corner of the patch, when they differ."""
    relations = context.relation_snapshot
    line_of = {run: line.id for line in lattice.lines for run in line.run_ids}
    pairs = [(c.first_directional_evidence_id, c.second_directional_evidence_id)
             for c in relations.run_corner_relations if c.patch_id == lattice.patch_id and c.kind is RunCornerKind.RIGHT]
    pairs += [(c.arriving_directional_evidence_id, c.leaving_directional_evidence_id)
              for c in relations.run_bridged_corner_relations if c.patch_id == lattice.patch_id]
    return [(line_of[a], line_of[b]) for a, b in pairs if line_of[a] != line_of[b]]


def _divergences(context, result):
    """Runs decided by both, and those whose L5 role breaks the group map of their support."""
    roles = {run: role for s in result.skeletons for run, role in s.axis_role_by_run.items() if role in AXES}
    compared, divergent = 0, []
    for lattice in _lattices(context).values():
        for index in range(len(lattice.supports)):
            pairs = [(line.group, roles[run], run) for line in lattice.lines
                     if line.support == index and line.group is not None for run in line.run_ids if run in roles]
            if pairs:
                group, role, _ = pairs[0]
                expected = {group: role, group ^ 1: AXES[role]}
                compared += len(pairs)
                divergent += [run for group, role, run in pairs if expected[group] != role]
    return compared, divergent


def test_the_patch_lattice_is_the_same_in_a_frame_free_quilt_and_in_a_rigid_island():
    base = _relations(_floor_and_wall())
    floor = "patch:seed:F00"
    frames = {}
    lattices = {}
    for name, filters in (("quilt", NO_UP), ("split", FilterOptions(world_up=(0., 0., 1.)))):
        plan, result = _solve(base, filters)
        island = result.assembly.island_by_patch_id[floor]
        frames[name] = next(s.frame for s in result.skeletons if s.island_id == island)
        lattices[name] = _lattices(plan.context)[floor]
        compared, divergent = _divergences(plan.context, result)
        assert compared and divergent == []
    assert frames == {"quilt": "FRAME_FREE", "split": "UNFOLDED"}
    assert lattices["quilt"] == lattices["split"] == _lattices(base)[floor]
    assert [line.group for line in lattices["quilt"].lines] == [0, 1, 0, 1]


@pytest.mark.parametrize("name", sorted(FIXTURES))
def test_every_right_corner_puts_its_two_lines_in_different_groups(name):
    context = _relations(FIXTURES[name]())
    lattices = _lattices(context)
    assert any(lattice.supports for lattice in lattices.values())
    for lattice in lattices.values():
        groups = {line.id: line.group for line in lattice.lines}
        for first, second in _corner_lines(context, lattice):
            assert {groups[first], groups[second]} == {0, 1}, (lattice.patch_id, first, second)
        for index, support in enumerate(lattice.supports):
            assert groups[support.seed_line_id] == 0
            line_of = {run: line.id for line in lattice.lines for run in line.run_ids}
            turns = any(r.parity == 1 and line_of[r.first_run_id] in support.line_ids for r in lattice.relations)
            # A support held by parallels alone is all of group 0; a corner gives it both groups.
            assert {groups[line] for line in support.line_ids} == ({0, 1} if turns else {0})
            assert {line.id for line in lattice.lines if line.support == index} == set(support.line_ids)


def test_three_perpendicular_lines_in_one_patch_name_a_conflict():
    context = _relations(_box_corner())
    lattice, = _lattices(context).values()
    support, = lattice.supports
    conflicts = [line for line in lattice.lines if line.group is None and line.support == 0]
    assert conflicts and all(line.id in support.line_ids for line in conflicts)
    groups = {line.id: line.group for line in lattice.lines}
    assert all(groups[a] != groups[b] for a, b in _corner_lines(context, lattice) if None not in (groups[a], groups[b]))


def test_a_patch_with_two_right_corner_components_gets_two_supports():
    context = _relations(_two_components())
    lattice, = _lattices(context).values()
    bottom, right, diagonal, back, close = (line.id for line in lattice.lines)
    assert [(s.seed_line_id, s.line_ids) for s in lattice.supports] == [
        (bottom, (bottom, right)), (diagonal, (diagonal, back))]
    assert [(line.group, line.support) for line in lattice.lines] == [(0, 0), (1, 0), (0, 1), (1, 1), (None, None)]
    assert [line.id for line in lattice.lines if line.group is None] == [close]
    # Layer 5 lays only the component of its longest line; it agrees with the lattice there.
    plan, result = _solve(context)
    assert _divergences(plan.context, result) == (2, [])
    # The back line ends a gentle curve piece: the overlay draws that piece as Turns (its DD-48 piece), the
    # lattice groups it. Both are shown; nothing compares them (LAT-6a: the divergence marks are gone).
    prepared, view = _view(_two_components())
    run = back.removeprefix("line:")
    assert _piece_kinds(prepared)[run] == "SURFACE_CURVE" and _groups(view)[run] is not None


def test_no_chord_vetoes_a_right_corner_of_the_lattice():
    # A 0.5 degree lean: Layer 3 reads four right corners. The solver's chord veto drops two (K6 in
    # test_lattice_gaps); the lattice reads no drift, so it keeps all four.
    lean = radians(.5)
    points = {"0": (0., 0., 0.), "1": (3., 0., 0.), "2": (3. + 2. * sin(lean), 0., 2. * cos(lean)), "3": (0., 0., 2.)}
    context = _relations(_mesh("lean", points, {"f": ("0", "1", "2", "3")}))
    assert all(c.kind is RunCornerKind.RIGHT for c in context.relation_snapshot.run_corner_relations)
    lattice, = _lattices(context).values()
    assert [line.group for line in lattice.lines] == [0, 1, 0, 1]
    assert len(lattice.supports) == 1 and all(line.group is not None for line in lattice.lines)


@pytest.mark.parametrize("name", sorted(FIXTURES))
def test_the_patch_lattice_agrees_with_the_layer_5_island_where_both_decide(name):
    plan, result = _solve(_relations(FIXTURES[name]()))
    compared, divergent = _divergences(plan.context, result)
    assert compared and divergent == []


def _groups(view):
    """The group of the line each run lies on, in its patch."""
    groups = {run: line.group for patch in view.mesh.patches for line in patch.lines for run in line.run_ids}
    assert groups
    return groups


def _view(source):
    prepared = prepare_quilts(run_pass_3_filters(_relations(source), NO_UP))
    return prepared, inspect_lattice(prepared.context, prepared.structure)


@pytest.mark.parametrize("make,inner", [
    (lambda: make_notched_sheet_source(False), {}),
    (make_box_corner_source, {"0": pi / 2}),
    (lambda: make_box_corner_source(seams=("a", "c")), {"0": pi / 2}),  # the Chain bends there: no corner of a loop
])
def test_the_nodes_layer_marks_every_node_and_the_border_by_its_turn(make, inner):
    # LAT-6a: every corner and bend is a marker. A node on the border of the mesh carries the turn of the border,
    # pi minus its face angles; a node inside carries none, and 2 pi minus its face angles is what inner expects.
    # On a disc the turns and the missing angles of the inner nodes sum to 2 pi.
    prepared, _ = _view(make())
    markers = {m.source_vertex_id: m for m in inspect_nodes(prepared.context)}
    border = {v: m for v, m in markers.items() if m.kind == "BORDER"}
    assert inner.keys() == markers.keys() - border.keys()
    faces = defaultdict(list)
    for fan in prepared.context.geometry_facts.local_face_fan_facts.values():
        faces[fan.source_vertex_id].append(fan.interior_angle_sum)
    assert {v: 2 * pi - fsum(faces[v]) for v in inner} == pytest.approx(inner)
    assert border and all(m.turn is not None for m in border.values())
    assert all(m.turn is None for v, m in markers.items() if v not in border)
    assert fsum(m.turn for m in border.values()) + fsum(inner.values()) == pytest.approx(2 * pi, abs=1e-9)
    # The records of the lattice are the source: no corner or bend is missing.
    relations = prepared.context.relation_snapshot
    vertices = prepared.context.topology_snapshot.vertices
    corners = {v for c in relations.loop_corners for v in vertices[c.vertex_id].source_vertex_ids}
    bends = {j.source_vertex_id for j in relations.run_endpoint_junctions} - corners
    assert markers.keys() == corners | bends
    assert {v for v, m in markers.items() if m.kind == "BEND"} == bends - border.keys()


def _piece_kinds(prepared):
    """The DD-48 piece kind of each run: the style the overlay draws it in."""
    return {run: span.kind.value for spans in prepared.context.relation_snapshot.patch_chain_spans.values()
            for span in spans for run in span.directional_evidence_ids}


def test_a_stepped_side_is_drawn_by_its_line_pieces_and_grouped():
    # The overlay drew the stepped side whole as Turns by its own rule while the lattice grouped its runs
    # (TURNS_WITH_GROUP before LAT-6a). Drawn by its DD-48 pieces it is three surface lines, each grouped.
    prepared, view = _view(_stepped_seam())
    stepped = {e.id for e in prepared.context.relation_snapshot.patch_chain_directional_evidence
               if e.patch_chain_id.endswith(":0:1")}
    assert len(stepped) == 6
    kinds = _piece_kinds(prepared)
    groups = _groups(view)
    assert all(kinds[run] == "SURFACE_LINE" and groups[run] is not None for run in stepped)
    assert all(line.group is not None for lattice in view.mesh.patches for line in lattice.lines)


def test_a_spine_run_on_a_patch_without_supports_has_no_group():
    # The spine of the pair runs over b-e of B, a patch without supports at top 1.6, so the line of that run
    # has no group. Until LAT-6a the overlay marked it (SPINE_WITHOUT_GROUP); both readings are shown now and
    # nothing compares them.
    prepared, view = _view(_spine_pair(top=1.6))
    runs = {e.id: e for e in prepared.context.relation_snapshot.patch_chain_directional_evidence}
    groups = _groups(view)
    spine = {(runs[run].patch_id, runs[run].start_source_vertex_id, runs[run].end_source_vertex_id):
             groups.get(run) for path in surface_spines(prepared.context, prepared.structure) if len(path.uses) > 1
             for _, span in path.portions() if span for run in span.directional_evidence_ids}
    assert spine == {("patch:seed:A", "a", "b"): 0, ("patch:seed:B", "b", "e"): None}
    lattices = {lattice.patch_id: lattice for lattice in view.mesh.patches}
    assert lattices["patch:seed:B"].supports == () and len(lattices["patch:seed:A"].supports) == 1


def test_parallel_spines_are_grouped_by_their_parallel():
    # B of the spine pair, a parallelogram, has no right corner: its two pairs of parallel sides are two
    # supports of group 0 each (G0 DD-56), the bottom and top first (their lines are the longer).
    prepared, view = _view(_spine_pair())
    lattices = {lattice.patch_id: lattice for lattice in view.mesh.patches}
    b = lattices["patch:seed:B"]
    bottom, side, top, seam = b.lines
    assert [(s.seed_line_id, s.line_ids) for s in b.supports] == [(bottom.id, (bottom.id, top.id)),
                                                                   (side.id, (side.id, seam.id))]
    assert [(line.group, line.support) for line in b.lines] == [(0, 0), (0, 1), (0, 0), (0, 1)]
    # The parallels join bottom to top and side to seam, nothing else.
    line_of = {run: line.id for line in b.lines for run in line.run_ids}
    assert len(b.relations) == 2
    assert {(r.kind, line_of[r.first_run_id], line_of[r.second_run_id]) for r in b.relations} == {
        (PARALLEL, bottom.id, top.id), (PARALLEL, side.id, seam.id)}


def _uncertain(source):
    prepared, view = _view(source)
    return prepared, view, inspect_uncertain(prepared.context, prepared.structure, view)


def test_the_overlay_shows_the_coplanar_seams_rule_c_marks_far_from_the_origin():
    # The 2 mm/m sheared panels at 256 m (R 1977): the error of a seam's dihedral exceeds tau, so rule C marks
    # the SAME_CHAIN pairs of its coplanar seams and the surface links across them. Near the origin: nothing.
    base = _panels(.15, shear=.002, offset=(0, 0, 0)).source_snapshot
    assert _uncertain(moved(base))[2] == UncertainView()
    prepared, view, marks = _uncertain(moved(base, 0., 256.18248336009935, 0, 937))
    runs = {e.id: e for e in prepared.context.relation_snapshot.patch_chain_directional_evidence}
    marked = {tuple(sorted((r.first_run_id, r.second_run_id)))
              for pairs in view.mesh.node_relations.values() for r in pairs if r.uncertain}
    assert marked and len(marks.pairs) == len(marked) and set(marks.pairs) == {
        tuple((runs[run].patch_chain_id, i) for run in pair for i in runs[run].segment_indices) for pair in marked}
    assert len(marks.links) == sum(link.uncertain for link in prepared.structure.links) > 0
    assert marks.corners == marks.pieces == ()
    # Without the lattice the other marks remain.
    assert inspect_uncertain(prepared.context, prepared.structure) == UncertainView(links=marks.links)


def test_the_overlay_draws_each_marked_record_at_its_own_segments():
    # Every mark set: each record of the ring of walls gives its slots. The two ends of a corner meet at its
    # vertex, the two uses of a surface link meet where one ends and the other starts, a piece and a pair
    # cover their segments; each run pair once.
    with flipped(True):
        prepared, view, marks = _uncertain(_exact_ring())
    relations, chains = prepared.context.relation_snapshot, prepared.context.geometry_facts.chain_facts
    uses = prepared.context.topology_snapshot.patch_chains

    def ends(use, i):
        segment = chains[uses[use].chain_id].segments[i]
        return segment.start_source_vertex_id, segment.end_source_vertex_id

    assert len(marks.corners) == len(relations.run_corner_relations) > 0
    assert all(set(ends(*a)) & set(ends(*b)) for a, b in marks.corners)
    assert len(marks.links) == len(prepared.structure.links) > 0
    for (before, i), (after, j) in marks.links:
        last = ends(before, i)[1 if uses[before].orientation_sign > 0 else 0]
        assert last == ends(after, j)[0 if uses[after].orientation_sign > 0 else 1]
    assert {(slots[0][0], tuple(i for _, i in slots)) for slots in marks.pieces} == {
        (s.patch_chain_id, s.segment_indices) for s in relations.patch_chain_shape_relations}
    measured = {tuple(sorted((r.first_run_id, r.second_run_id))) for p in view.mesh.patches for r in p.relations}
    measured |= {tuple(sorted((r.first_run_id, r.second_run_id)))
                 for pairs in view.mesh.node_relations.values() for r in pairs if r.angle is not None}
    assert len(marks.pairs) == len(measured) == len(set(marks.pairs))
