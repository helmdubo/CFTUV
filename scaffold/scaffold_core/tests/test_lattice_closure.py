"""
Layer: tests

Rules:
- The closure of a lattice pair on the chords of its runs (G0 DD-56, LatticeClosure). The meshes are drawn on a
  plane and folded along lines, so they unroll exactly: every expected angle, residual and lever is read from the
  flat coordinates, never from a function of the lattice.
- A fold of the surface under a run turns no chord; a turn of the run on the surface does, however the fold
  shows it in 3D (the negative controls).
- The error of the chords and of the side normals only marks a closure (rule C).
- No production logic here.
"""

from dataclasses import replace
from math import atan2, cos, dist, isclose, pi, radians, sin

import pytest

from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind as Kind
from scaffold_core.layer_3_relations.model import PatchChainEndpointRole as Role, RunCornerKind
from scaffold_core.layer_3_relations.run_corners import build_run_corner_relations
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.inspection import (
    inspect_lattice, inspect_nodes, inspect_pipeline_context, ring_holonomy,
)
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_lattice_invariance import (
    moved, premise, relations,
)

TAU = 1e-4  # the structural tolerance, written out: the tests do not read it from the rule
RIGHT, STRAIGHT = RunCornerKind.RIGHT, RunCornerKind.STRAIGHT


def _turned(point, origin, axis, angle):
    """A 3D point turned about a line through origin along the unit axis."""
    v = [p - o for p, o in zip(point, origin)]
    x, y, z = axis
    across = y * v[2] - z * v[1], z * v[0] - x * v[2], x * v[1] - y * v[0]
    along = sum(a * b for a, b in zip(axis, v)) * (1. - cos(angle))
    return tuple(o + c * cos(angle) + s * sin(angle) + a * along for o, c, s, a in zip(origin, v, across, axis))


class _Sheet:
    """A mesh drawn flat and folded: folds are (start, end, angle in degrees, the vertices that turn)."""

    def __init__(self, flat, faces, seams=(), folds=()):
        self.flat = flat
        points = {name: (x, y, 0.) for name, (x, y) in flat.items()}
        for start, end, angle, names in folds:
            origin, size = points[start], dist(points[start], points[end])
            axis = tuple((b - a) / size for a, b in zip(points[start], points[end]))
            points.update({n: _turned(points[n], origin, axis, radians(angle)) for n in names})
        self.points, self.source = points, _mesh("sheet", points, faces, seams)
        self.context = run_pass_1_relations(run_pass_0(self.source))
        rel = self.context.relation_snapshot
        self.runs = {e.id: e for e in rel.patch_chain_directional_evidence}
        self.at = {}
        for junction in rel.run_endpoint_junctions:
            self.at[junction.anchor_scaffold_node_id or junction.id] = junction.source_vertex_id

    def closed(self):
        """(node vertex, relation, the angle at the node between the flat chords of its two runs)."""
        for node, found in self.context.relation_snapshot.line_lattice.node_relations.items():
            for r in found:
                if r.kind in (Kind.CORNER, Kind.ACROSS_HINGE) and r.carries:
                    yield self.at[node], r, self.expected(self.at[node], r)

    def expected(self, vertex, relation):
        """Counterclockwise on the plane, from the chord that leaves the vertex to the one that arrives there."""
        runs = [self.runs[relation.first_run_id], self.runs[relation.second_run_id]]
        arrives = [e.end_source_vertex_id == vertex for e in runs]
        if arrives[0] == arrives[1]:  # one is a side of the hinge itself: its twin walks it the other way
            # Where one Chain turns at the vertex both are: the pair is read through two hinges, the smaller counts.
            twins = [i for i, e in enumerate(runs) if e.parent_chain_id == relation.hinge_chain_id]
            return min(self._turn(vertex, runs, [a != (i == twin) for i, a in enumerate(arrives)]) for twin in twins)
        return self._turn(vertex, runs, arrives)

    def _turn(self, vertex, runs, arrives):
        ox, oy = self.flat[vertex]
        far = [self.flat[e.start_source_vertex_id if e.end_source_vertex_id == vertex else e.end_source_vertex_id]
               for e in runs]
        (bx, by), (ax, ay) = ((x - ox, y - oy) for x, y in (far if arrives[1] else far[::-1]))
        return atan2(bx * ay - by * ax, bx * ax + by * ay) % (2. * pi)

    def corner(self, vertex, patch):
        found, = [(r, e) for v, r, e in self.closed() if v == vertex and r.kind is Kind.CORNER
                  and self.runs[r.first_run_id].patch_id == f"patch:seed:{patch}"]
        return found


def _target(angle):
    return min((pi / 2, pi, 3 * pi / 2), key=lambda right: abs(angle - right))


def _assert_unrolled(sheet):
    """Every carrying corner and hinge pair closes at the angle of the flat chords."""
    found = list(sheet.closed())
    assert found
    for vertex, r, expected in found:
        assert isclose(r.closure.angle, expected, abs_tol=1e-6 * TAU), (vertex, r.kind, r.closure.angle, expected)
        assert isclose(r.closure.residual, abs(expected - _target(expected)) * r.closure.lever, abs_tol=1e-6 * TAU)
        assert r.closure.exact is (r.closure.residual <= TAU)
    return found


# =========================================================================== the chord turns with the side


def _bent_side(shift=0.):
    """Two panels over and under one seam a-m-b, 1 m and 3 m long, that turns 2 cm at m in their plane. The chord
    a-b is level, so every corner of the two panels is right on it and 20 and 6.7 milliradians off at the fans."""
    flat = dict(a=(0., 0.), m=(1., .02), b=(4., 0.), c=(4., 2.), d=(shift, 2.), x=(0., -2.), y=(4., -2.))
    return flat, {"P": ("a", "m", "b", "c", "d"), "Q": ("x", "y", "b", "m", "a")}, [("a", "m"), ("m", "b")]


def test_the_corners_at_both_ends_of_a_side_bent_off_its_middle_close_on_its_chord():
    # P walks the seam a-m-b, Q walks it back: each end of the run is read arriving and leaving, each along and
    # against the Chain. The two ends turn to the chord by different angles, so an offset read at the wrong end
    # misses by 133 tau.
    sheet = _Sheet(*_bent_side())
    _assert_unrolled(sheet)
    seen = set()
    for vertex, patch in (("a", "P"), ("b", "P"), ("a", "Q"), ("b", "Q")):
        r, expected = sheet.corner(vertex, patch)
        assert isclose(expected, pi / 2, abs_tol=1e-12) and r.closure.exact
        assert abs(abs(r.angle - pi / 2) - atan2(.02, 1. if vertex == "a" else 3.)) < 1e-9
        e = next(sheet.runs[run] for run in (r.first_run_id, r.second_run_id)
                 if len(sheet.runs[run].segment_indices) == 2)
        seen.add((e.orientation_sign, e.start_source_vertex_id == vertex))
    assert seen == {(1, True), (1, False), (-1, True), (-1, False)}


def test_a_corner_that_is_not_right_on_the_chord_is_not_exact():
    # The same panels with a left side that leans 3 tau: its corners miss by the lean, the others close.
    sheet = _Sheet(*_bent_side(shift=6e-4))
    _assert_unrolled(sheet)
    (leaning, _), (upright, _) = sheet.corner("a", "P"), sheet.corner("b", "P")
    assert isclose(leaning.closure.residual, 3. * TAU, rel_tol=1e-6) and not leaning.closure.exact
    assert upright.closure.exact


# =========================================================================== a fold turns no chord


def _folded_side(fold, turn=0.):
    """A panel a-m-b-c-t-d folded by fold degrees along m-t, 45 degrees to its bottom side a-m-b, which turns by
    turn radians at m on the surface."""
    flat = dict(a=(0., 0.), m=(2., 0.), t=(4., 2.), d=(0., 2.), b=(2. + 3. * cos(turn), 3. * sin(turn)), c=(5., 2.))
    sheet = _Sheet(flat, {"F": ("a", "m", "t", "d"), "G": ("m", "b", "c", "t")}, (), [("m", "t", fold, ("b", "c"))])
    premise(any((e.start_source_vertex_id, e.end_source_vertex_id) == ("a", "b") for e in sheet.runs.values()),
            "the bottom side is one run across the fold")
    return sheet


@pytest.mark.parametrize("fold", (0., 2., 8.))
def test_a_fold_under_a_side_leaves_its_corners_right(fold):
    # Seen in the plane of the face at a, the chord a-b of a side folded by 8 degrees turns by 29 tau; on the
    # surface it does not turn.
    sheet = _folded_side(fold)
    _assert_unrolled(sheet)
    assert sheet.corner("a", "F")[0].closure.exact
    _, y, _ = sheet.points["b"]
    assert (abs(y) < 1e-12) is (fold == 0.)


@pytest.mark.parametrize("fold", (4., 6.))
def test_a_side_that_turns_on_the_surface_does_not_close_though_its_fold_hides_the_turn(fold):
    # The side turns at m on the surface by just what the fold takes away in the plane of the face at a: there its
    # chord looks straight. Unrolled it misses by 7 and 16 tau.
    low, high = -.05, 0.
    for _ in range(60):
        turn = (low + high) / 2.
        low, high = (low, turn) if _folded_side(fold, turn).points["b"][1] > 0. else (turn, high)
    sheet = _folded_side(fold, turn)
    _assert_unrolled(sheet)
    r, expected = sheet.corner("a", "F")
    assert abs(sheet.points["b"][1]) < 1e-9 and abs(expected - pi / 2) > 5. * TAU
    assert not r.closure.exact and r.angle_kind is RIGHT


def _two_folds(first, second, middle=0., end=0.):
    """A 4 x 3 panel folded along two lines from m, the middle of its side a-m-b, to the far corners."""
    flat = dict(a=(0., 0.), m=(2., middle), b=(4., end), c=(4., 3.), d=(0., 3.))
    faces = {"L": ("a", "m", "d"), "M": ("m", "c", "d"), "R": ("m", "b", "c")}
    return _Sheet(flat, faces, (), [("m", "d", first, ("a",)), ("m", "c", second, ("b",))])


@pytest.mark.parametrize("folds", [(4., 0.), (2., 2.), (8., 8.), (8., -8.), (15., 15.)])
def test_two_folds_from_one_vertex_are_unrolled_in_turn(folds):
    # The fan at m has three faces: one rotation from the first side face to the last misses by 3 tau at 2 + 2
    # degrees and by 45 at 8 + 8.
    sheet = _two_folds(*folds)
    found = _assert_unrolled(sheet)
    assert len(found) >= 4 and all(r.closure.exact for _, r, _ in found)


def test_the_faces_of_a_fan_are_unrolled_in_their_order():
    # Three folds from m: the two faces between the side faces lie in different planes, and to turn with them in
    # the other order misses.
    flat = dict(a=(0., 0.), m=(2., 0.), b=(4., 0.), c=(4., 3.), t=(2.5, 3.), d=(0., 3.))
    faces = {"L": ("a", "m", "d"), "M": ("m", "t", "d"), "N": ("m", "c", "t"), "R": ("m", "b", "c")}
    sheet = _Sheet(flat, faces, (), [("m", "t", 12., "ad"), ("m", "d", -8., "a"), ("m", "c", 10., "b")])
    premise(any(len(e.segment_indices) == 2 for e in sheet.runs.values()), "the side a-m-b is one run")
    assert all(r.closure.exact for _, r, _ in _assert_unrolled(sheet))


@pytest.mark.parametrize("folds", [(2., 2.), (8., 8.)])
def test_two_folds_from_one_vertex_hide_no_turn_of_the_side(folds):
    # The side turns at m by 10 milliradians on the surface: its chord is level all the same. With its end b 2 mm
    # lower the chord turns by 5 tau.
    _assert_unrolled(_two_folds(*folds, middle=.01))
    sheet = _two_folds(*folds, end=-.002)
    _assert_unrolled(sheet)
    corner, expected = sheet.corner("a", "L")
    assert isclose(abs(expected - pi / 2), atan2(.002, 4.), rel_tol=1e-9) and not corner.closure.exact


def test_a_surface_folded_back_on_itself_is_not_unrolled():
    # Folded by 180 degrees along a line 40 milliradians off the side, the panel lies on itself and its side is
    # still one run: opposite normals name no axis to turn about, so its corners stay open.
    flat = dict(a=(0., 0.), m=(2., 0.), t=(4., .08), d=(0., 2.), b=(4., 0.), c=(4., 2.))
    faces = {"A": ("a", "m", "t", "c", "d"), "B": ("m", "b", "t")}
    sheet = _Sheet(flat, faces, (), [("m", "t", 180., ("b",))])
    across = {e.id for e in sheet.runs.values() if len(e.segment_indices) > 1}
    found = [r for rs in sheet.context.relation_snapshot.line_lattice.node_relations.values() for r in rs if r.carries]
    assert [r for r in found if {r.first_run_id, r.second_run_id} & across]
    assert all((r.closure is None) is bool({r.first_run_id, r.second_run_id} & across) for r in found)


def test_a_side_is_unrolled_across_the_start_of_its_closed_chain():
    # The border of the plate is one closed Chain that starts in the middle of its bottom side, at the first face
    # by name: the run of that side passes the start. It turns 1 cm there and folds by 5 degrees at the next vertex.
    flat = {f"{i}{j}": (float(i), .01 if (i, j) == (1, 0) else 2. * j) for i in range(4) for j in (0, 1)}
    faces = {name: (f"{i}0", f"{i + 1}0", f"{i + 1}1", f"{i}1") for name, i in (("A", 1), ("B", 0), ("C", 2))}
    sheet = _Sheet(flat, faces, (), [("20", "21", 5., ("30", "31"))])
    premise(any(b < a for e in sheet.runs.values() for a, b in zip(e.segment_indices, e.segment_indices[1:])),
            "a run passes the start of its Chain")
    found = _assert_unrolled(sheet)
    assert {v for v, _, _ in found} >= {"00", "30"} and all(r.closure.exact for _, r, _ in found)


# =========================================================================== which pair, which development


def _cut_sheet(cells, seams):
    """Unit quads of one plate; the seams are cuts that end inside it."""
    flat = {f"{i}{j}": (float(i), float(j)) for x, y in cells for i in (x, x + 1) for j in (y, y + 1)}
    faces = {f"f{i}{j}": (f"{i}{j}", f"{i + 1}{j}", f"{i + 1}{j + 1}", f"{i}{j + 1}") for i, j in cells}
    return _Sheet(flat, faces, seams)


# A wall of 4 x 4 m around an opening of 1 x 1 m with two cuts from one corner of the opening; a plate around an
# opening with one cut into it and one across it. The boundary passes the corner the cuts leave from three times:
# its sectors there are all right, and the ends of different passes face each other across a sector or along a line.
CUT_SHEETS = {
    "wall": ([(i, j) for i in range(4) for j in range(4) if (i, j) != (1, 1)], [("22", "32"), ("22", "23")]),
    "plate": ([(2, 0), (2, 1), (2, 2), (2, 3), (3, 0), (3, 2), (3, 3), (4, 0), (4, 3), (5, 0), (5, 3), (6, 0), (6, 1),
               (6, 2), (6, 3)], [("33", "32"), ("22", "32")]),
}


def _heading(sheet, e):
    (ax, ay), (bx, by) = sheet.flat[e.start_source_vertex_id], sheet.flat[e.end_source_vertex_id]
    return atan2(by - ay, bx - ax)


def _assert_sectors(sheet):
    """Every corner holds the flat sector between its arriving and its leaving run; the pairs by arriving run."""
    found = {}
    for c in sheet.context.relation_snapshot.run_corner_relations:
        ends = {c.first_endpoint_role: c.first_directional_evidence_id,
                c.second_endpoint_role: c.second_directional_evidence_id}
        assert len(ends) == 2, "an arriving end and a leaving one"
        arriving, leaving = (sheet.runs[ends[role]] for role in (Role.END, Role.START))
        # The boundary keeps its patch on the left: the sector from the way on to the way back, a full turn at the
        # tip of a cut.
        sector = (pi + _heading(sheet, arriving) - _heading(sheet, leaving)) % (2. * pi) or 2. * pi
        assert isclose(c.interior_angle_sum, sector, abs_tol=1e-9), c.id
        assert arriving.id not in found
        found[arriving.id] = leaving.id
    return found


@pytest.mark.parametrize("name", CUT_SHEETS)
def test_a_corner_is_the_one_sector_between_a_run_and_the_next_one_of_its_loop(name):
    cells, seams = CUT_SHEETS[name]
    sheet = _cut_sheet(cells, seams)
    rel = sheet.context.relation_snapshot

    found = _assert_sectors(sheet)
    # Every run turns into one next run around the loops of the patch, also where a cut passes its own vertex in the
    # middle of its Chain.
    loops = {e.loop_id for e in sheet.runs.values()}
    assert len(found) == len(set(found.values())) == len(sheet.runs)
    turned = sum(pi - c.interior_angle_sum for c in rel.run_corner_relations)
    assert isclose(turned, 2. * pi * (2 - len(loops)), abs_tol=1e-9)
    # All the lines are level or upright: two groups, no contradiction.
    mesh = rel.line_lattice
    groups = {group: {round(abs(sin(_heading(sheet, sheet.runs[run])))) for run, g in mesh.group_by_run.items() if g == group}
              for group in set(mesh.group_by_run.values())}
    assert mesh.odd_cycles == () and groups in ({0: {0}, 1: {1}}, {0: {1}, 1: {0}})


@pytest.mark.parametrize("mirrored", (False, True))
def test_each_pass_of_the_boundary_through_one_vertex_reads_its_own_sector(mirrored):
    # A plate of 4 x 4 with two openings that touch at 22: the patch passes 22 twice, in the middle of both borders.
    # Its sectors there are 90 and about 63 degrees, and 63 and 90 on the mirrored plate, where the faces come in the
    # other order.
    cells = [(i, j) for i in range(4) for j in range(4) if (i, j) not in ((1, 2), (2, 1))]
    flat = {f"{i}{j}": (float(i), float(j)) for i in range(5) for j in range(5)}
    flat["12" if mirrored else "32"] = (1., 1.5) if mirrored else (3., 2.5)
    sheet = _Sheet(flat, {f"f{i}{j}": (f"{i}{j}", f"{i + 1}{j}", f"{i + 1}{j + 1}", f"{i}{j + 1}") for i, j in cells})
    assert len({e.patch_id for e in sheet.runs.values()}) == 1
    at_22 = [c.interior_angle_sum for c in sheet.context.relation_snapshot.run_corner_relations
             if c.source_vertex_id == "22"]
    assert len(at_22) == 2 and abs(at_22[0] - at_22[1]) > .4
    assert len(_assert_sectors(sheet)) == len(sheet.runs)
    # The arriving run of one pass and the leaving run of the other have no sector between them.
    (arriving, _), (_, leaving) = ((sheet.runs[c.first_directional_evidence_id],
                                    sheet.runs[c.second_directional_evidence_id])
                                   for c in sheet.context.relation_snapshot.run_corner_relations
                                   if c.source_vertex_id == "22")
    corners, (named,) = build_run_corner_relations(
        sheet.context.geometry_facts, (replace(arriving, loop_id="one"), replace(leaving, loop_id="one")))
    assert corners == () and named.entity_ids == (f"{arriving.id}:{leaving.id}",)


def test_a_pair_of_runs_without_one_fan_between_them_is_named():
    # Three faces of one patch on the edge b-e, two of them wound the same way: that edge has no face beside its side.
    points = dict(a=(0, 0, 0), b=(1, 0, 0), c=(2, 0, 0), d=(0, 1, 0), e=(1, 1, 0), f=(2, 1, 0), g=(1, 0, 1), h=(1, 1, 1))
    faces = dict(A="abed", F="agb", C="bghe", G="ehf", B="efcb")
    rel = run_pass_1_relations(run_pass_0(_mesh("fin", {k: tuple(map(float, p)) for k, p in points.items()},
                                                {k: tuple(f) for k, f in faces.items()}, ()))).relation_snapshot
    named, = [d for d in rel.diagnostics if d.code == "RUN_CORNER_UNMEASURED"]
    found = {f"{c.first_directional_evidence_id}:{c.second_directional_evidence_id}" for c in rel.run_corner_relations}
    assert named.entity_ids and found and not found & set(named.entity_ids)


def test_two_runs_with_a_zero_length_edge_between_them_make_no_corner():
    # A zero-length edge c-e has no direction and no run: the runs on its two sides do not meet at one vertex.
    sheet = _Sheet(dict(a=(0., 0.), b=(2., 0.), c=(2., 2.), e=(2., 2.), d=(0., 2.)), {"P": ("a", "b", "c", "e", "d")})
    corners = sheet.context.relation_snapshot.run_corner_relations
    assert len(sheet.runs) == 4
    assert {c.source_vertex_id for c in corners} == set("abd") and len(corners) == 3


def test_the_right_corners_of_a_cut_plate_are_orthogonal():
    graph = inspect_chain_structure(_cut_sheet(*CUT_SHEETS["plate"][:2]).context)
    corners = {(loop.uses[i - 1].id, use.id) for loop in graph.loops for i, use in enumerate(loop.uses)
               if loop.angles[i] is not None and isclose(loop.angles[i], pi / 2, abs_tol=1e-9)}
    links = [l for l in graph.links if l.hinge is None and (l.before.id, l.after.id) in corners]
    assert {l.status for l in links} == {"ORTHOGONAL", "NOT_TWO_LINES"}  # none is UNRESOLVED


def test_a_pair_between_a_straight_and_a_curved_hinge_is_developed_through_the_straight_one():
    # The corner patch S meets the rest of the plate in two seams at v: an arc from s and a line to n. The run that
    # leaves v along the arc and the side of S that leaves it along the line are read across both: through S by the
    # arc, around the rest by the line. Only a straight hinge unrolls as one, however small the other angle is.
    flat = dict(o=(0., 0.), s=(2., 0.), e=(4., 0.), n=(0., 2.), v=(2., 2.), w=(4., 2.), f=(0., 4.), h=(4., 4.))
    arc = [f"i{k}" for k in range(1, 6)]
    flat.update({i: (2. - 8. ** .5 + (9. - (k / 3. - 1.) ** 2) ** .5, k / 3.) for k, i in enumerate(arc, 1)})
    faces = {"S": ("o", "s", *arc, "v", "n"), "E": ("s", "e", "w", "v", *arc[::-1]), "R": ("n", "v", "w", "h", "f")}
    chain = ["s", *arc, "v", "n"]
    sheet = _Sheet(flat, faces, list(zip(chain, chain[1:])))
    (x, y), (u, v) = flat["i5"], flat["v"]
    inside = pi / 2 + atan2(x - u, v - y)  # the angle of S at v: the arc bulges out of S
    nodes = {vertex: node for node, vertex in sheet.at.items()}
    across = {}
    for r in sheet.context.relation_snapshot.line_lattice.node_relations[nodes["v"]]:
        runs = sorted((sheet.runs[r.first_run_id], sheet.runs[r.second_run_id]), key=lambda e: e.patch_id)
        if r.kind is Kind.ACROSS_HINGE and len({e.patch_id for e in runs}) == 2:
            across[tuple((e.start_source_vertex_id, e.end_source_vertex_id) for e in runs)] = r.angle
    assert across == pytest.approx({(("v", "i5"), ("v", "n")): 2. * pi - inside,
                                    (("n", "v"), ("i5", "v")): inside}, abs=1e-9)


def test_a_pair_read_through_two_hinges_closes_at_its_smallest_development():
    # The corner of a square patch in an L: its two seams meet at v, and the pair of one side of each patch is
    # developed through both, at 90 and at 270 degrees. The seams turn at their middles, so each development has
    # its own fans and its own chords: the record is the smaller one throughout.
    flat = dict(o=(0., 0.), s=(2., 0.), e=(4., 0.), n=(0., 2.), v=(2., 2.), w=(4., 2.), f=(0., 4.), g=(2., 4.),
                h=(4., 4.), i=(2.02, 1.), j=(1., 2.03))
    faces = {"S": ("o", "s", "i", "v", "j", "n"), "E": ("s", "e", "w", "v", "i"), "W": ("v", "w", "h", "g"),
             "N": ("n", "j", "v", "g", "f")}
    sheet = _Sheet(flat, faces, [("s", "i"), ("i", "v"), ("v", "j"), ("j", "n")])
    _assert_unrolled(sheet)
    runs = sheet.runs
    both = [(r, e) for v, r, e in sheet.closed() if v == "v" and r.kind is Kind.ACROSS_HINGE
            and runs[r.first_run_id].patch_id != runs[r.second_run_id].patch_id]
    assert len(both) == 2 and all(r.angle < pi and isclose(e, pi / 2, abs_tol=1e-9) for r, e in both)
    assert all(abs(r.angle - pi / 2) > 1e-3 and r.closure.exact for r, _ in both)


# =========================================================================== the lever


def _short_panel(rise):
    """Three rows of three seamed panels, the middle column 0.1 m wide between two of 2 m. The line at y = 1 and the
    border at y = 0 rise by rise over the middle column."""
    xs = (0., 2., 2.1, 4.1)
    flat = {f"{i}{j}": (x, j + (rise if i > 1 and j in (0, 1) else 0.)) for i, x in enumerate(xs) for j in range(4)}
    faces = {f"f{i}{j}": (f"{i}{j}", f"{i + 1}{j}", f"{i + 1}{j + 1}", f"{i}{j + 1}")
             for i in range(3) for j in range(3)}
    seams = [(f"{i}{j}", f"{i}{j + 1}") for i in (1, 2) for j in range(3)]
    seams += [(f"{i}{j}", f"{i + 1}{j}") for i in range(3) for j in (1, 2)]
    return _Sheet(flat, faces, seams)


def test_the_drift_of_a_short_side_is_bound_against_the_long_line_it_continues():
    # Over 0.1 m the line rises 50 um: it turns by 5 tau there, and by 0.25 tau against the 2 m side it continues.
    sheet = _short_panel(5e-5)
    _assert_unrolled(sheet)
    turn = atan2(5e-5, .1)
    lever = dist((2., 1.), (2.1, 1.00005)) / 2.
    row = {f"{i}1" for i in range(4)}  # the line at y = 1, between the rows 0 and 1

    def ends(link):
        return {end for run in (link.relation.first_run_id, link.relation.second_run_id)
                for end in (sheet.runs[run].start_source_vertex_id, sheet.runs[run].end_source_vertex_id)}

    links = [l for l in inspect_chain_structure(sheet.context).links if l.hinge and l.relation and ends(l) <= row]
    assert len(links) == 4
    for link in links:
        assert link.status == "CONTINUES" and link.relation.angle_kind is STRAIGHT
        assert isclose(link.relation.closure.lever, lever, rel_tol=1e-9)
        assert isclose(link.relation.closure.residual, turn * lever, rel_tol=1e-6)
    # The border side of a corner panel is part of a longer Chain, not one whole line: no support to lever it.
    border = [r for v, r, _ in sheet.closed() if v == "10" and r.kind is Kind.ACROSS_HINGE and r.angle_kind is STRAIGHT]
    assert border and all(r.closure.lever == 1. and not r.closure.exact for r in border)
    # And no right pair is levered.
    assert all(r.closure.lever == 1. for _, r, _ in sheet.closed() if r.angle_kind is RIGHT)


def test_the_mark_of_a_levered_drift_weighs_its_error_by_the_same_lever():
    # The levered drift is 1 % off tau: less than the error of its two corners, more than that error levered.
    lever = .1 / 2.
    sheet = _short_panel(.1 * .99 * TAU / lever)
    pair = {"patch:seed:f00", "patch:seed:f10"}
    error = sum(f.angle_error_radians for f in sheet.context.geometry_facts.local_face_fan_facts.values()
                if f.source_vertex_id == "11" and f.patch_id in pair)
    premise(2. * error * lever < .01 * TAU < error, "the drift is nearer tau than the error of its corners")
    link, = [l for l in inspect_chain_structure(sheet.context).links if l.hinge and l.relation.angle_kind is STRAIGHT
             and {l.before.patch_id, l.after.patch_id} == pair and l.relation.closure.lever < 1.]
    assert link.status == "CONTINUES" and not link.relation.closure.uncertain


# =========================================================================== the error marks


def test_the_error_of_a_chord_marks_a_closure_the_fans_would_leave_sure():
    # 200 m out in float32 the left side leans until its corner on the chord misses tau by more than the error of
    # the corner's own fan: only the error of the bent side's chord reaches across the tolerance.
    for step in range(500):
        flat, faces, seams = _bent_side(shift=2. * TAU * (1. + step * .002))
        source = moved(_mesh("bent", {k: (x, y, 0.) for k, (x, y) in flat.items()}, faces, seams), 0., 200.)
        context = run_pass_1_relations(run_pass_0(source))
        fan = next(f.angle_error_radians for f in context.geometry_facts.local_face_fan_facts.values()
                   if f.patch_id == "patch:seed:P" and f.source_vertex_id == "a")
        r, = [r for node, found in context.relation_snapshot.line_lattice.node_relations.items() for r in found
              if node.endswith(":a") and r.kind is Kind.CORNER and ":P:" in r.first_run_id]
        if fan < r.closure.residual - TAU < 1.2 * fan:
            break
    else:
        pytest.fail("PREMISE: no lean puts the corner between the error of its fan and that of the chord")
    assert r.closure.uncertain and not r.closure.exact


def _thin_face_in_the_fan(width, lean, turns="bc"):
    """A panel whose bottom side a-m-b passes a fold of 5 degrees along m-r. Between its two faces lies a triangle
    m-r-q with sides of 1 m, width high, in the plane of the left one (of the right one where q turns too). The left
    side leans by lean."""
    out = dist((0., 0.), (.5, 2.))
    u, v = (.5 / out, 2. / out), (-2. / out, .5 / out)
    flat = dict(a=(0., 0.), m=(1., 0.), r=(1. + 2. * u[0], 2. * u[1]), b=(3., 0.), c=(3., 2. * u[1]),
                d=(lean, 2. * u[1]), q=(1. + u[0] + width * v[0], u[1] + width * v[1]))
    faces = {"A": ("a", "m", "q", "r", "d"), "S": ("m", "r", "q"), "C": ("m", "b", "c", "r")}
    return _Sheet(flat, faces, (), [("m", "r", 5., turns)])


@pytest.mark.parametrize("turns", ["bc", "bcq"])
@pytest.mark.parametrize("width,marked", [(.001, True), (.5, False)])
def test_the_error_of_a_normal_marks_a_closure_the_fans_would_leave_sure(width, marked, turns):
    # 64 m out the normal of a 1 mm triangle is unsure by a hundredth of a radian: the chord that turns with it over
    # the fold may be off by tau. The same fold over a triangle 0.5 m high is sure.
    sheet = _thin_face_in_the_fan(width, 2.5 * TAU * 4. / dist((0., 0.), (.5, 2.)), turns)
    if turns == "bc":  # with q turned the left face is not planar and does not unroll exactly
        _assert_unrolled(sheet)
    context = relations(moved(sheet.source, 40., 64.))
    r, = [r for node, found in context.relation_snapshot.line_lattice.node_relations.items() for r in found
          if node.endswith(":a")]
    assert r.closure.uncertain is marked and not r.closure.exact


def test_a_link_shows_the_mark_of_its_class_and_of_its_closure():
    # A link is uncertain where its pair's class is or where its closure is, each alone.
    link = next(l for l in inspect_chain_structure(_Sheet(*_bent_side()).context).links if l.relation.closure)
    sure = replace(link.relation, uncertain=False, closure=replace(link.relation.closure, uncertain=False))
    assert not replace(link, relation=sure).uncertain
    assert replace(link, relation=replace(sure, uncertain=True)).uncertain
    assert replace(link, relation=replace(sure, closure=replace(sure.closure, uncertain=True))).uncertain
    assert replace(link, relation=replace(sure, uncertain=True, closure=None)).uncertain


# =========================================================================== the fan of a side in Layer 2


def test_layer_2_keeps_the_normals_of_the_fan_between_two_side_faces():
    # Around m lie L, M and R: the fact of the side a-m-b holds the normal of M between the two of its side faces.
    sheet = _two_folds(8., -8.)
    side, = sheet.context.geometry_facts.patch_chain_facts.values()
    at = {n: i for i, n in enumerate(sheet.context.geometry_facts.chain_facts[
        next(iter(sheet.context.topology_snapshot.chains))].source_vertex_run[1:])}
    (normal, error), = side.segment_fan_normals[at["m"]]
    m, c, d = (sheet.points[v] for v in "mcd")
    (px, py, pz), (qx, qy, qz) = (tuple(x - o for x, o in zip(p, m)) for p in (c, d))
    up = py * qz - pz * qy, pz * qx - px * qz, px * qy - py * qx
    assert all(isclose(a, b / dist(up, (0., 0., 0.)), abs_tol=1e-12) for a, b in zip(normal, up)) and error > 0.
    assert all(side.segment_fan_normals[at[v]] == () for v in "ab") and len(side.segment_fan_normals) == 5

    # Four walls cut along one edge over a floor: the bottom is one closed Chain from the cut. Walls that share an
    # edge have nothing between them, and the cut is not crossed.
    names = [f"{z}{i}" for z in "bt" for i in range(4)]
    plan = [(0., 0.), (1., 0.), (1., 1.), (0., 1.)]
    points = {n: (*plan[int(n[1])], float(n[0] == "t")) for n in names}
    faces = {f"w{i}": (f"b{i}", f"b{(i + 1) % 4}", f"t{(i + 1) % 4}", f"t{i}") for i in range(4)}
    faces["floor"] = ("b3", "b2", "b1", "b0")
    context = run_pass_1_relations(run_pass_0(_mesh(
        "walls", points, faces, [(f"b{i}", f"b{(i + 1) % 4}") for i in range(4)] + [("b0", "t0")])))
    topology = context.topology_snapshot
    fans = [context.geometry_facts.patch_chain_facts[u.id].segment_fan_normals for u in topology.patch_chains.values()
            if len(topology.chains[u.chain_id].source_edge_ids) == 4
            and topology.patches[u.patch_id].source_face_ids != ("floor",)]
    assert sorted(fans[0], key=str) == [(), (), (), None]


# =========================================================================== a face without a normal, the reports


def test_a_fan_face_without_a_normal_leaves_the_run_unmeasured_and_the_snapshot_names_it():
    sheet = _thin_face_in_the_fan(0., 0.)  # the triangle in the fan has no area
    across = {e.id for e in sheet.runs.values() if len(e.segment_indices) > 1}
    rel = sheet.context.relation_snapshot
    corners = [r for found in rel.line_lattice.node_relations.values() for r in found if r.carries]
    unmeasured = [r for r in corners if r.closure is None]
    assert across and unmeasured == [r for r in corners if {r.first_run_id, r.second_run_id} & across]
    named, = [d for d in rel.diagnostics if d.code == "LATTICE_CLOSURE_UNMEASURED"]
    assert len(named.entity_ids) == len(unmeasured)
    # The same triangle a millimetre high has a normal (negative control).
    assert all(r.closure.exact for _, r, _ in _thin_face_in_the_fan(.001, 0.).closed())


def test_the_reports_show_why_a_pair_closes_or_turns():
    sheet = _Sheet(*_bent_side(shift=6e-4))
    dump = inspect_pipeline_context(sheet.context, "full")["relations"]["line_lattice"]["node_relations"]
    closures = [r["closure"] for found in dump.values() for r in found if r["closure"]]
    assert closures and all(c.keys() == {"angle", "residual_tau", "lever", "exact", "uncertain"} for c in closures)
    assert any(isclose(c["residual_tau"], 3., rel_tol=1e-6) and not c["exact"] for c in closures)
    links = inspect_pipeline_context(sheet.context, "structure")["structure"]["links"]
    assert any(l["status"] == "TURN" and isclose(l["closure"]["residual_tau"], 3., rel_tol=1e-6) for l in links)


def test_a_border_that_passes_a_vertex_twice_has_no_single_turn_there():
    flat = {f"{i}{j}": (float(i), float(j)) for i in range(3) for j in range(3)}
    sheet = _Sheet(flat, {"A": ("00", "10", "11", "01"), "B": ("11", "21", "22", "12")})
    view = inspect_lattice(sheet.context, inspect_chain_structure(sheet.context))
    turns = {m.source_vertex_id: m.turn for m in inspect_nodes(sheet.context, view)}
    assert turns.pop("11") is None
    assert turns and all(isclose(turn, pi / 2, abs_tol=1e-9) for turn in turns.values())


# =========================================================================== the holonomy of a ring


def test_the_holonomy_of_a_tapered_ring_is_the_turn_of_its_flat_walls():
    # Four walls on a 3 x 5 m plan, each leaning in by 8 mm over 2 m. Flat, a seam side meets the bottom of its wall
    # at 90 degrees less lean: the bottom and the top line turn at each seam by twice that towards the apex, to the
    # left of a walk around the plan seen from above. After the four seams a ring returns turned by 8 lean, and
    # off its start by the sines of the headings its sides were walked at.
    inset, plan = .008, [(0., 0.), (3., 0.), (3., 5.), (0., 5.)]
    points = {f"b{i}": (x, y, 0.) for i, (x, y) in enumerate(plan)}
    points.update({f"t{i}": (x + (inset if x == 0. else -inset), y + (inset if y == 0. else -inset), 2.)
                   for i, (x, y) in enumerate(plan)})
    faces = {f"w{i}": (f"b{i}", f"b{(i + 1) % 4}", f"t{(i + 1) % 4}", f"t{i}") for i in range(4)}
    context = run_pass_1_relations(run_pass_0(_mesh("tapered", points, faces, [(f"b{i}", f"t{i}") for i in range(4)])))
    view = inspect_lattice(context, inspect_chain_structure(context))
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}
    lean = atan2(inset, dist((0., 0.), (2., inset)))
    assert len(view.mesh.rings) == len(view.ring_holonomy) == 2
    for ring, (rotation, drift) in zip(view.mesh.rings, view.ring_holonomy):
        walls = [[int(runs[run].patch_id[-1]) for run in (r.first_run_id, r.second_run_id)] for r in ring.relations]
        start, = set(walls[0]) & set(walls[-1])
        ahead = 1 if set(walls[0]) == {start, (start + 1) % 4} else -1
        top = runs[ring.relations[0].first_run_id].start_source_vertex_id.startswith("t")
        sides = [(3., 5.)[(start + ahead * k) % 2] - 2. * inset * top for k in range(4)]
        assert isclose(rotation, ahead * 8. * lean, rel_tol=1e-9)
        assert isclose(drift, sum(size * sin(ahead * 2. * lean * k) for k, size in enumerate(sides)) / sum(sides),
                       rel_tol=1e-9)
    # A ring with a pair that is not closed has no holonomy to show.
    ring = view.mesh.rings[0]
    broken = replace(ring, relations=(*ring.relations[1:], replace(ring.relations[0], closure=None)))
    assert ring_holonomy(context.relation_snapshot, replace(view.mesh, rings=(broken,))) == ((None, None),)
