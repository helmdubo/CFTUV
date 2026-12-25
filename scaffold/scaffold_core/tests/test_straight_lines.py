"""
Layer: tests

Rules:
- The user's word that edges are one straight line (G0 DD-57), read on the pins of the solve, both with and without
  the structural rows. The walls stand in the test, and so do the numbers: a flat quilt has the places of its 3D.
- A line is a spring between its two ends: nothing else of the quilt changes its place, but for a side that ends
  inside the path, which slides along its own line. No side turns: one that cannot slide refuses the path.
- A path that is not laid has every name of what stops it, and its quilt is the one without the word.
- No name of an element, no order, no turn and no shift decides.
"""

import cmath
from dataclasses import replace
from itertools import accumulate, pairwise, product
from math import atan2, cos, degrees, dist, hypot, isfinite, pi, radians, sin, tan

import pytest

from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime import pins
from scaffold_core.layer_5_runtime.constraints import RESIDUAL_TOLERANCE, run_transfer_status
from scaffold_core.layer_5_runtime.lines import LineOutcome, lay_lines, side_ways
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import MEDIUM, STRONG, _mesh
from scaffold_core.tests.fixtures.capped_prism import make_capped_decagon_prism_odd_strips_source
from scaffold_core.tests.fixtures.perforated_wall import make_perforated_wall_source
from scaffold_core.tests.fixtures.planning import plan_quilts, run_skeleton_solve
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_with_inner_seam_source
from scaffold_core.tests.fixtures.run_corner_sheets import _sheet
from scaffold_core.tests.test_bevel_joins import _orders
from scaffold_core.tests.test_developable_cut import _local, _subdivided, _tube
from scaffold_core.tests.test_filter_switches import UP
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.tests.test_layer_4_bevels import _permuted
from scaffold_core.tests.test_names_decide_nothing import NAMES, named
from scaffold_core.user_filters.model import FilterOptions, LineDirective

BUTTONS = [(mode, rows) for mode in "US" for rows in (False, True)]
TURNS = (1., 0.), (0., 1.), (-1., 0.), (0., -1.)
ROWS = 3  # of quads in a wall


def _wave(start, end, count=14, height=.1):
    """The inner points of a wavy top between two corners, gentle beside them."""
    (x, z), (u, v) = start, end
    return [(x + (u - x) * i / count, z + (v - z) * i / count
             + (height * sin(2.1 * pi * (i / count) ** 1.4) * (1. if i % 2 else .6) if 1 < i < count - 1 else 0.))
            for i in range(1, count)]


def _walls(posts, tops, folded=True):
    """Walls of quads in a row, each round a right corner from the last, or in one plane. posts: the foot and the
    head (along, up) of the joints and of the two outer sides; tops: the inner points of each top. Returns the mesh,
    the vertices of each top and those of each post."""
    points, faces, names, origin, first = {}, [], [], (0., 0.), 0
    for (dx, dy), (left, right), inner in zip(TURNS if folded else [TURNS[0]] * len(tops), pairwise(posts), tops):
        line = [left[1], *inner, right[1]]
        for i, (x, z) in enumerate(line):
            foot = left[0] + (right[0] - left[0]) * i / (len(line) - 1)
            for j in range(ROWS + 1):
                along = foot + (x - foot) * j / ROWS - left[0]
                points.setdefault(f"v{first + i}_{j}", (origin[0] + dx * along, origin[1] + dy * along, z * j / ROWS))
        faces += [(f"v{i}_{j}", f"v{i + 1}_{j}", f"v{i + 1}_{j + 1}", f"v{i}_{j + 1}")
                  for i in range(first, first + len(line) - 1) for j in range(ROWS)]
        names.append([f"v{first + i}_{ROWS}" for i in range(len(line))])
        origin = origin[0] + dx * (right[0] - left[0]), origin[1] + dy * (right[0] - left[0])
        first += len(line) - 1
    sides = [[f"{top.rsplit('_')[0]}_{j}" for j in range(ROWS + 1)] for top in (names[0][0], *(n[-1] for n in names))]
    return _mesh("walls", points, faces, tuple(pair for side in sides[1:-1] for pair in pairwise(side))), names, sides


def _panels(points, *faces, seams=()):
    """Flat panels in one plane, one face each, their points given as (along, up) or in space."""
    places = {name: at if len(at) == 3 else (at[0], 0., at[1]) for name, at in points.items()}
    return _mesh("panels", places, [tuple(face) for face in faces], tuple(seams))


def _row(letter, places):
    return {f"{letter}{i}": at for i, at in enumerate(places)}


def _marked(source, *paths):
    """The mesh with the word on the edges of these paths of vertices."""
    named_by = {frozenset(ref.vertex_ids): edge for edge, ref in source.edges.items()}
    edges = dict.fromkeys(named_by[frozenset(pair)] for path in paths for pair in pairwise(path))
    return replace(source, marks=(*source.marks, *(SourceMark(SourceMarkKind.STRAIGHT, edge) for edge in edges)))


def _planned(source, mode="U", up=UP):
    features = run_pass_2_features(run_pass_1_relations(run_pass_0(source)), FeatureOptions(straighten_strips=mode == "S"))
    return plan_quilts(run_pass_3_filters(features, FilterOptions(world_up=up)))


def _solved(source, mode="U", rows=True, up=UP):
    return solve_quilts(_planned(source, mode, up), structural_rows=rows)[0]


def _sites(result):
    """Every place of a vertex in the solve, by the vertex and its patch."""
    return {(pin.source_vertex_id, pin.patch_id): pin.uv for pin in result.vertices}


def _at(result, vertex, patches=()):
    """The one place of a vertex in the quilt, or in these patches of it."""
    first, *others = [uv for (name, patch), uv in _sites(result).items() if name == vertex and (patch in patches or not patches)]
    assert all(dist(first, uv) <= RESIDUAL_TOLERANCE for uv in others)
    return first


def _from(origin, uv):
    return uv[0] - origin[0], uv[1] - origin[1]


def _corners(result):
    """The turns every line goes through, by the vertices of the mesh."""
    return sorted(outcome.corner_vertex_ids for outcome in result.line_outcomes)


def _patches_of(result, outcome):
    """The patches of the runs of a path."""
    return {run.start.patch_id for quilt in result.constraints for run in quilt.runs if run.run_id in outcome.run_ids}


def _reasons(result):
    return sorted(outcome.reason for outcome in result.line_outcomes)


def _lengths(source, path):
    """The measured length walked at every vertex of the path, as shares of the whole."""
    at = [source.vertices[vertex].position for vertex in path]
    walked = [0., *accumulate(dist(a, b) for a, b in pairwise(at))]
    return [x / walked[-1] for x in walked]


def _shares(source, path):
    """Where the column of every vertex of the path in an upright wall meets the line, or its level row if the path climbs
    more than it goes along: shares of the way from its start to its end, by the coordinates in space alone."""
    (a, b, c), *_, (x, y, z) = at = [source.vertices[vertex].position for vertex in path]
    level = hypot(x - a, y - b)
    if abs(z - c) > level:
        return [(up - c) / (z - c) for _, _, up in at]
    return [((u - a) * (x - a) + (v - b) * (y - b)) / level ** 2 for u, v, _ in at]


def _ends(skeleton, evidence):
    """The place in the skeleton of every vertex where a run begins."""
    a, b = skeleton.axis_a.coordinate_by_node, skeleton.axis_b.coordinate_by_node
    nodes = {e.start_source_vertex_id: skeleton.node_by_run_end[e.id, "START"] for e in evidence.values()}
    return {vertex: (a[node], b[node]) for vertex, node in nodes.items() if node in a and node in b}


def _check_line(source, result, path, start, end, patches=()):
    """The vertices of the path went to the straight line between two places in their columns."""
    assert len(path) > 2
    for vertex, share in zip(path, _shares(source, path)):
        assert _at(result, vertex, patches) == pytest.approx(
            [a + share * (b - a) for a, b in zip(start, end)], abs=RESIDUAL_TOLERANCE), vertex


def _check_untouched(base, result, but=()):
    """Every site of the solve without the word stands exactly where it stood, and a new one is of a patch with a line."""
    before, after = _sites(base), _sites(result)
    kept = {site: uv for site, uv in before.items() if site[0] not in but}
    assert len(kept) > 1 and kept == {site: after.get(site) for site in kept}
    assert {patch for _, patch in after.keys() - before.keys()} <= {
        patch for outcome in result.line_outcomes if not outcome.reason for patch in _patches_of(result, outcome)}


def _check_refused(source, paths, name, count=1, up=UP):
    """Every path has this name, and the quilts are those without the word, in any order of the mesh."""
    pressed = [*product([(source, _marked(source, *paths))], BUTTONS),
               *product(zip(_orders(source), _orders(_marked(source, *paths))), [("U", True)])]
    for meshes, (mode, rows) in pressed:
        base, result = (_solved(mesh, mode, rows, up) for mesh in meshes)
        assert _reasons(result) == [name] * count and _corners(result) == [()] * count
        assert base.vertices and replace(result, line_outcomes=()) == base
    assert len(pressed) == 4 + 5


def _check_any_order(source, paths):
    """The outcomes of the marked paths, by the vertices each goes over: the same ones in any order of the mesh."""
    marked, name, seen = _marked(source, *paths), {ref.position: vertex for vertex, ref in source.vertices.items()}, []
    for mesh in (*_orders(marked), *(_permuted(marked, seed)[0] for seed in range(3))):
        there = {vertex: name[ref.position] for vertex, ref in mesh.vertices.items()}
        seen.append(sorted((o.reason, tuple(sorted({there[v] for edge in o.source_edge_ids for v in mesh.edges[edge].vertex_ids})),
                            tuple(there[v] for v in o.corner_vertex_ids), round(o.joint_change_percent, 6)) for o in _solved(mesh).line_outcomes))
    assert len(seen) == 5 + 3 and all(outcomes == seen[0] for outcomes in seen), seen
    return seen[0]


# ------------------------------------------------------------------------------------------ the columns of a wall


POSES = (0., 0.), (37., 0.), (90., 40.), (203., 40.)  # turned about the up axis, then shifted


def _columns(heights, place=None, cut=None, width=6., rows=4):
    """A wall of upright columns of these heights, one vertex where a column has none. place: where the vertex so far along
    and so high of the flat wall stands in space; cut: which diagonal makes two triangles of every quad. Returns the mesh
    and the vertices of its top."""
    name, last = lambda c, r: f"v{c}_{r if heights[c] else 0}", len(heights) - 1
    place = place or (lambda c, r, along, up: (along, 0., up))
    points = {name(c, r): place(c, r, width * c / last, up * r / rows) for c, up in enumerate(heights) for r in range(rows + 1)}
    rings = [[name(c, r), name(c + 1, r), name(c + 1, r + 1), name(c, r + 1)] for c in range(last) for r in range(rows)]
    if cut is not None:
        rings = [half for ring in rings for one in [ring[cut:] + ring[:cut]] for half in (one[:3], [*one[2:], one[0]])]
    rings = [ring for ring in (tuple(dict.fromkeys(ring)) for ring in rings) if len(ring) > 2]
    return _mesh("columns", points, rings, ()), [name(c, rows) for c in range(last + 1)]


def _rippled(rise, count=24, height=.12, last=None):
    """The heights of columns under a rise of the share of the way along, with a wave between its two ends."""
    last = last or count
    return [rise(c / count) + (height * sin(4.4 * pi * c / last) if 0 < c < last else 0.) for c in range(count + 1)]


def _off_columns(result, path):
    """How far any vertex of the path is from the column over its foot, across it, as a share of the way between two columns."""
    foot = [_at(result, vertex.rsplit("_")[0] + "_0") for vertex in path]
    (x, y), (u, v) = foot[0], foot[-1]
    far = dist((x, y), (u, v))
    return max(abs((a - c) * (u - x) + (b - d) * (v - y)) / far for (a, b), (c, d) in zip((_at(result, w) for w in path), foot)) / far * (len(path) - 1)


STOREY = 2.5
LEVEL = {"level": (_rippled(lambda s: STOREY), 25)}
STEEP = {f"{angle} degrees between two upright sides": (_rippled(lambda s, angle=angle: 2. + 6. * s * tan(radians(angle))), 25)
         for angle in (30, 40, 44, 45, 46, 50, 60)}
GABLE = {f"gable of {angle} degrees from the foot": (_rippled(lambda s, angle=angle: 6. * min(s, 1. - s) * tan(radians(angle)), last=12, height=.06), 13)
         for angle in (15, 30, 44)}
STAIR = {f"stair of {angle} degrees from the foot": (_rippled(lambda s, angle=angle: min(6. * s, 4.) * tan(radians(angle)), last=16, height=.06), 17)
         for angle in (15, 30, 44)}


@pytest.mark.parametrize("heights, count", (tops := LEVEL | STEEP | GABLE | STAIR).values(), ids=tops)
def test_the_vertices_of_a_line_stay_over_the_feet_of_their_columns(heights, count):
    source, top = _columns(heights)
    path, seen = top[:count], []
    for (angle, shift), mode in product(POSES, "US"):
        mesh, up = moved(source, angle, shift), turned(UP, angle)
        base, result = _solved(mesh, mode, mode == "S", up), _solved(_marked(mesh, path), mode, mode == "S", up)
        assert _reasons(result) == [""]
        _check_untouched(base, result)
        assert _off_columns(result, path) < 1.e-4  # .1 % of the way is what the owner may see
        seen.append(max(abs(a - b) for a, b in zip(_shares(source, path), _lengths(source, path))) * (count - 1))
    assert len(seen) == 8 and min(seen) > .04  # by length a vertex would stand so far beside its column


@pytest.mark.parametrize("make, near", ((lambda c, r, along, up: (4. * sin(along / 4.), 4. * cos(along / 4.), up), .003),
                                        (lambda c, r, along, up: (along, 0., up), 1.e-4)), ids=("round", "flat"))
@pytest.mark.parametrize("bow", (0., .012))
def test_a_wall_that_is_not_flat_unrolls_between_its_sides_as_the_solve_stands_them(make, near, bow):
    """Round: a quarter of a cylinder, whose top has no plane. The sides may bow apart: their chords are what stands."""
    lean = lambda c, r: bow * (c - 12) / 12 * r * (4 - r)
    source, top = _columns(_rippled(lambda s: STOREY), lambda c, r, along, up: make(c, r, along + lean(c, r), up), width=2. * pi)
    result = _solved(_marked(source, top))
    outcome, = result.line_outcomes
    assert not outcome.reason and outcome.slide == "AXIS_B" and _off_columns(result, top) < near


def test_the_inside_of_a_wall_whose_border_is_flat_has_no_say():
    """The angles of the triangles along the top add up to another development for either diagonal; the border is the same."""
    relief = lambda c, r, along, up: (along, .1 * sin(7. * c + 3. * r) if 0 < c < 24 and 0 < r < 4 else 0., up)
    lines = [_solved(_marked(*_columns(_rippled(lambda s: STOREY), relief, cut))) for cut in (0, 1, None)]
    seen = [[_at(result, f"v{c}_4") for c in range(25)] for result in lines]
    assert all(dist(*spots) < 1.e-6 for other in seen[1:] for spots in zip(seen[0], other, strict=True))
    assert all(_off_columns(result, [f"v{c}_4" for c in range(25)]) < 1.e-4 for result in lines)


def test_without_an_upright_side_at_its_ends_a_line_slides_across_the_axis_nearer_to_it():
    """A gable of 50 degrees: its foot stands and has no vote, so the vertices keep their rows. That is a limit of the rule."""
    source, top = _columns(_rippled(lambda s: 6. * min(s, 1. - s) * tan(radians(50.)), last=12, height=.06))
    result = _solved(_marked(source, top[:13]))
    assert [outcome.slide for outcome in result.line_outcomes] == ["AXIS_A"] and _off_columns(result, top[:13]) > .1
    _check_line(source, result, top[:13], _at(result, top[0]), _at(result, top[12]))


def test_without_an_up_axis_a_line_halfway_between_the_axes_slides_across_that_of_the_seed_wherever_the_mesh_lies():
    slides = {}
    for angle, (turn, shift) in product((44., 45., 46.), POSES):
        source, top = _columns(_rippled(lambda s: 2. + 6. * s * tan(radians(angle))))
        outcome, = _solved(_marked(moved(source, turn, shift), top), up=None).line_outcomes
        slides.setdefault(angle, set()).add(outcome.slide)
    assert slides == {44.: {"AXIS_A"}, 45.: {"AXIS_B"}, 46.: {"AXIS_B"}}  # the seed is the side of eight metres


def _check_by_length(source, result, path, count):
    """So many lines, the first of them over this path: as laid without a shape, every vertex by its measured length."""
    assert [(outcome.reason, outcome.slide) for outcome in result.line_outcomes] == [("", "")] * count
    assert not any(skeleton.station_shares_by_run for skeleton in result.skeletons)
    start, end = _at(result, path[0]), _at(result, path[-1])
    for vertex, share in zip(path, _lengths(source, path), strict=True):
        assert _at(result, vertex) == pytest.approx([a + share * (b - a) for a, b in zip(start, end)], abs=RESIDUAL_TOLERANCE), vertex


def test_a_side_keeps_its_rows_though_the_upright_one_that_goes_on_from_it_stands():
    side = _row("s", [(4., 0.), (4.1, .5), (4., 1.), (4.1, 1.6), (4., 2.)])
    source = _panels({**side, "a": (0., 0.), "c": (4., 5.), "d": (0., 5.), "e": (8., 2.), "f": (8., 5.)},
                     ["a", *side, "c", "d"], ["s4", "e", "f", "c"], seams=[("s4", "c")])
    result = _solved(_marked(source, [*side]))
    assert [bool(outcome.slide) for outcome in result.line_outcomes] == [True]
    _check_line(source, result, [*side], _at(result, "s0"), _at(result, "s4"))


def test_a_piece_of_a_line_that_stands_on_end_between_two_joints_has_no_columns():
    top = {"p0": (0., 2.), "q": (1.1, 3.1), "p1": (2., 4.4), "p2": (2.1, 4.9), "p3": (2., 5.4), "r": (4.1, 8.), "p4": (6., 10.2)}
    source = _panels({**top, "a": (0., 0.), "b": (2., 0.), "c": (6., 0.), "d": (6., 5.4)}, ["a", "b", "p1", "q", "p0"],
                     ["b", "c", "d", "p3", "p2", "p1"], ["p3", "d", "p4", "r"], seams=[("b", "p1"), ("p3", "d")])
    plan, (solved,) = _planned(_marked(source, [*top])), _solved(source).skeletons
    exact = replace(solved, **{name: replace(axis, coordinate_by_node={node: round(at, 9) for node, at in axis.coordinate_by_node.items()})
                               for name, axis in (("axis_a", solved.axis_a), ("axis_b", solved.axis_b))})
    evidence = {e.id: e for e in plan.relations.patch_chain_directional_evidence}
    for skeleton in (solved, exact):  # the two joints one over another but for the last digit, and with it
        _, outcomes = lay_lines([skeleton], plan.context.filter_snapshot.lines, plan.relations, evidence,
                                plan.topology.stitched_chain_ids, plan.context.geometry_facts)
        assert [(outcome.reason, outcome.slide) for outcome in outcomes] == [("", "")]


def test_a_side_that_the_patch_meets_twice_has_no_development():
    """A tube cut along one seam: at every vertex of it but the ends the patch has two fans, and neither is the one of a side."""
    points = {f"v{c}_{r}": (cos(pi * c / 4), sin(pi * c / 4), float(r)) for c in range(8) for r in range(4)}
    faces = [(f"v{c}_{r}", f"v{(c + 1) % 8}_{r}", f"v{(c + 1) % 8}_{r + 1}", f"v{c}_{r + 1}") for c in range(8) for r in range(3)]
    context = _planned(_mesh("tube", points, faces, tuple(pairwise(f"v0_{r}" for r in range(4))))).context
    sides = [e for e in context.relation_snapshot.patch_chain_directional_evidence if len(e.source_edge_ids) == 3]
    assert len(sides) == 2 and [[isfinite(way.real) for way in side_ways([e], context.geometry_facts, False)] for e in sides] == [
        [True, True, False, False]] * 2


def _cone(lean):
    """A sixth of a wall whose radius of 4 m loses so many metres for each one up."""
    return _columns(_rippled(lambda s: STOREY), lambda c, r, along, up: (
        (4. - lean * up) * sin(along / 4.), (4. - lean * up) * cos(along / 4.), up), width=4. / 3. * pi)


@pytest.mark.parametrize("lean, slide", ((.095, "AXIS_B"), (.1, "")))
def test_a_wall_that_unrolls_its_sides_otherwise_than_the_solve_stands_them_is_by_length(lean, slide):
    """The sides of the cone unroll 5.67 or 5.97 degrees apart, and the solve stands both of them upright."""
    source, top = _cone(lean)
    result = _solved(_marked(source, top))
    assert [outcome.slide for outcome in result.line_outcomes] == [slide]
    if not slide:
        _check_by_length(source, result, top, 1)


@pytest.mark.parametrize("angle, shift", POSES)
@pytest.mark.parametrize("steepest, by_shape", ((80., True), (90., False), (96., False)))
def test_a_line_whose_vertices_would_meet_or_go_back_is_by_length_and_so_is_its_patch(steepest, by_shape, angle, shift):
    """A top that climbs from one level to another, two of its vertices over one another or past it; and the wavy foot of the
    same wall, whose own vertices keep their columns, is by length with it."""
    ways = [cmath.rect(.5, radians(way)) for way in (0., 30., 60., steepest, 60., 30., 0., 0.)]
    top = _row("t", [(way.real, 2. + way.imag) for way in accumulate(ways, initial=0j)])
    foot = _row("b", [(0., 0.), (1., .15), (2., -.1), (top["t8"][0], 0.)])
    source = moved(_panels(top | foot, [*foot, *[*top][::-1]]), angle, shift)
    result = _solved(_marked(source, [*top], [*foot]), up=turned(UP, angle))
    assert _reasons(result) == [""] * 2 and [bool(outcome.slide) for outcome in result.line_outcomes] == [by_shape] * 2
    if not by_shape:
        for path in (top, foot):
            _check_by_length(source, result, [*path], 2)


def test_a_wall_below_one_by_length_is_by_length_with_it():
    """Two storeys. The top of the upper one goes back; no vertex of the seam between them or of the lower foot does."""
    ways = [cmath.rect(.5, radians(way)) for way in (0., 30., 60., 96., 60., 30., 0., 0.)]
    top = _row("t", [(way.real, 4. + way.imag) for way in accumulate(ways, initial=0j)])
    seam, foot = (_row(letter, [(0., z), (1., z + .15), (2., z - .1), (top["t8"][0], z)]) for letter, z in (("s", 2.), ("f", 0.)))
    source = _panels(top | seam | foot, [*seam, *[*top][::-1]], [*foot, *[*seam][::-1]], seams=[*pairwise(seam)])
    paths = [[*row] for row in (top, seam, foot)]
    assert all(outcome.slide for outcome in _solved(_marked(source, *paths[1:])).line_outcomes)
    for path in paths:
        _check_by_length(source, _solved(_marked(source, *paths)), path, 4)


# ------------------------------------------------------------------------------------------ a line on both sides of a seam


def _along(result, path, patches=()):
    """How far every vertex of the path is from its start, in steps of an even line."""
    (a, b), *_, (c, d) = at = [_at(result, vertex, patches) for vertex in path]
    return [((u - a) * (c - a) + (v - b) * (d - b)) / ((c - a) ** 2 + (d - b) ** 2) * (len(path) - 1) for u, v in at]


def _flight(angle):
    """A flat wall under a landing and a steep flight of steps. Under the flight the wall ends in an upright side, over it
    in a level one."""
    rise, path = 6. * tan(radians(angle)), [f"l{c}" for c in range(13)]
    line = _row("l", [(c / 2., 2. + rise * c / 12. + (.06 * sin(pi * c / 3.) if 0 < c < 12 else 0.)) for c in range(13)])
    points = line | {"a": (-4., 0.), "b": (6., 0.), "p": (-4., 2.), "q": (-4., line["l12"][1])}
    return points, [["a", "b", *path[::-1], "p"], ["p", *path, "q"]], [*pairwise(path), ("p", "l0")], path


@pytest.mark.parametrize("angle, shift", POSES)
@pytest.mark.parametrize("steep", (46., 50., 60.))
def test_the_upright_side_under_a_sewn_seam_says_the_columns_of_the_line_whichever_patch_comes_first(steep, angle, shift):
    points, faces, seams, path = _flight(steep)
    for order, mode in product((1, -1), "US"):
        source = moved(_panels(points, *faces[::order], seams=seams), angle, shift)
        result = _solved(_marked(source, path), mode, up=turned(UP, angle))
        (first, second), sewn = result.line_outcomes, not result.uv_cut_source_edge_ids
        assert sewn and first.reason == second.reason == "" and first.slide == second.slide != ""
        assert _along(result, path) == pytest.approx([2. * points[vertex][0] for vertex in path], abs=1.e-4)


def _strip(wave, tilt=45., rise=0., place=lambda along, out, up: (along, out, up)):
    """A wall, a marked bevel strip over its wavy top and a wall set back over the strip; place: where a point of the flat
    ones stands in space. The strip is not flat. If the strip climbs, the wall over it is one face with level sides."""
    points, out, up = {}, .15 * sin(radians(tilt)), .15 * cos(radians(tilt))
    for c in range(11):
        top = 2. + rise * c + (wave * sin(4.4 * pi * c / 10.) if 0 < c < 10 else 0.)
        for letter, at in zip("alms", ((0., 0.), (0., top), (out, top + up), (out, 4.5))):
            points[f"{letter}{c}"] = place(.4 * c, *at)
    rails = [[f"{letter}{c}" for c in range(11)] for letter in "lm"]
    faces = [(f"{a}{c}", f"{a}{c + 1}", f"{b}{c + 1}", f"{b}{c}") for a, b in ("al", "lm", "ms") for c in range(10)]
    if rise:
        points |= {name: (-3., *points[end][1:]) for name, end in (("p", "m0"), ("q", "m10"))}
        faces[20:] = [("p", *rails[1], "q")]
    strengths = {i: MEDIUM if 10 <= i < 20 else STRONG for i in range(len(faces))}
    return _marked(_mesh("strip", points, faces, tuple(pair for rail in rails for pair in pairwise(rail)), strengths), *rails), rails


STRIPS = {  # and how many edges of the two rails are cut
    "lying": (_strip(.1), 10),
    "standing": (_strip(.1, place=lambda along, out, up: (up, out, along)), 10),
    "round two walls bent about one upright axis": (_strip(.2, place=lambda along, out, up: (
        (6. - out) * sin(along / 6.), 6. - (6. - out) * cos(along / 6.), up)), 0),
    "almost upright under a wall with level sides": (_strip(.1, 4., .4 * tan(radians(30.))), 0),
}


@pytest.mark.parametrize("strip, cut", STRIPS.values(), ids=STRIPS)
def test_the_wall_beside_a_bevel_strip_says_the_columns_whichever_patch_comes_first(strip, cut):
    (source, rails), seen = strip, 0
    for mesh in _orders(source):
        result = _solved(mesh)
        assert len(result.uv_cut_source_edge_ids) == cut and [bool(o.slide) for o in result.line_outcomes] == [True] * 4
        beside = {patch for face, patch in result.patch_by_source_face.items() if {"l5", "m5"} <= {*mesh.faces[face].vertex_ids}}
        for rail in rails:
            walls = {patch for vertex, patch in _sites(result) if vertex == rail[5]} - (beside if cut else set())
            assert _along(result, rail, walls) == pytest.approx(range(11), abs=1.e-6)
        seen += 1
    assert seen == 5


def test_two_rough_walls_over_one_sewn_seam_have_it_halfway_whichever_comes_first():
    """Neither border is flat and both walls have upright sides: the two shapes part by .03 per cent of a step."""
    rough = lambda c, r: .01 * sin(7. * c + 3. * r) if 0 < c < 12 and 0 < r < 4 else 0.
    points = {f"v{c}_{r}": (c / 2., rough(c, r), 1.25 * r + (.1 * sin(4.4 * pi * c / 12.) if r == 2 and 0 < c < 12 else 0.))
              for c in range(13) for r in range(5)}
    faces = [(f"v{c}_{r}", f"v{c + 1}_{r}", f"v{c + 1}_{r + 1}", f"v{c}_{r + 1}") for r in range(4) for c in range(12)]
    path = [f"v{c}_2" for c in range(13)]
    both = _marked(_mesh("rough", points, faces, tuple(pairwise(path))), path)
    seen = [_along(_solved(mesh), path) for mesh in _orders(both)]
    assert len(seen) == 5 and all(one == pytest.approx(seen[0], abs=1.e-9) for one in seen)
    # A wall alone has the shape of its own side of the seam.
    low, high = (_along(_solved(_marked(_mesh("one", points, rows, ()), path)), path) for rows in (faces[:24], faces[24:]))
    assert max(abs(a - b) for a, b in zip(low, high)) > 1.e-4
    assert seen[0] == pytest.approx([(a + b) / 2. for a, b in zip(low, high)], abs=1.e-6)


def test_the_parts_of_a_line_under_a_seam_have_the_axis_of_the_whole_one():
    """The wall under the flight is cut below its middle, and only the far part of it ends at the upright side."""
    points, (_, high), seams, path = _flight(50.)
    points["j"] = (2.5, 0.)
    source = _panels(points, ["a", "j", *path[6::-1], "p"], ["j", "b", *path[:5:-1]], high, seams=[*seams, ("j", "l6")])
    plan, base = _planned(_marked(source, path)), _solved(source)
    cut, = (chain.id for chain in plan.context.topology_snapshot.chains.values()
            if any({*source.edges[edge].vertex_ids} == {"j", "l6"} for edge in chain.source_edge_ids))
    evidence, lines = {e.id: e for e in plan.relations.patch_chain_directional_evidence}, plan.context.filter_snapshot.lines
    seen = []
    for order in (lines, lines[::-1]):
        (skeleton,), outcomes = lay_lines(
            base.skeletons, order, plan.relations, evidence, base.stitched_chain_ids - {cut}, plan.context.geometry_facts)
        assert sorted((o.reason, len(o.source_edge_ids)) for o in outcomes) == [("", 6), ("", 6), ("", 12)]
        assert len({o.slide for o in outcomes}) == 1
        seen.append((skeleton.station_shares_by_run, _ends(skeleton, evidence)["l6"]))
    assert seen[0] == seen[1] and [*map(len, seen[0][0].values())] == [5] * 4
    for shares in seen[0][0].values():
        assert shares == pytest.approx([k / 6. for k in range(1, 6)], abs=1.e-6)


def test_over_a_cut_inside_a_quilt_each_wall_keeps_its_own_shape():
    """Four walls round a room. The quilt opens at the one corner that is not upright."""
    corners, path = [(0., 0.), (4., 0.), (4., 4.), (0., 4.)], [f"v0_{r}" for r in range(9)]
    points = {}
    for k, ((x, y), (u, v)) in enumerate(pairwise([*corners, corners[0]])):
        for c, r in product(range(4), range(9)):
            wave = .1 * sin(4.4 * pi * r / 8.) if 0 < r < 8 else 0.
            near = (1. - c / 4.) * (k == 0) + c / 4. * (k == 3)
            points[f"v{4 * k + c}_{r}"] = (x + (u - x) * c / 4. - near * wave, y + (v - y) * c / 4. + near * wave * .5, 3. * r / 8.)
    faces = [(f"v{c}_{r}", f"v{(c + 1) % 16}_{r}", f"v{(c + 1) % 16}_{r + 1}", f"v{c}_{r + 1}") for c in range(16) for r in range(8)]
    room = _mesh("room", points, faces, tuple(pair for k in range(4) for pair in pairwise(f"v{4 * k}_{r}" for r in range(9))))
    alone = [_along(_solved(_marked(_mesh("one", points, faces[32 * k:32 * k + 32], ()), path)), path) for k in (0, 3)]
    assert max(abs(a - b) for a, b in zip(*alone)) > .01
    for mesh in _orders(_marked(room, path)):
        result = _solved(mesh)
        assert len(result.assembly.islands) == 1 and len(result.uv_cut_source_edge_ids) == 8
        assert _reasons(result) == [""] * 2 and all(outcome.slide for outcome in result.line_outcomes)
        sides = sorted(_along(result, path, {patch}) for vertex, patch in _sites(result) if vertex == path[4])
        assert sides == [pytest.approx(one, abs=1.e-6) for one in sorted(alone)]


# ------------------------------------------------------------------------------------------ one wall


@pytest.mark.parametrize("mode, rows", BUTTONS)
@pytest.mark.parametrize("percent", (0, 1, 5, 20, 50))
def test_a_wavy_top_between_two_walls_is_the_line_between_its_corners(percent, mode, rows):
    low, high = 2., 2. * (1. + percent / 100.)
    corners = (2., low), (6., high)
    source, tops, _ = _walls([(x, (x, z)) for x, z in ((0., low), *corners, (8., high))],
                             [[(1., low)], _wave(*corners), [(7., high)]])
    base, result = _solved(source, mode, rows), _solved(_marked(source, tops[1]), mode, rows)
    assert _reasons(result) == [""] and len(tops[1]) == 15
    _check_line(source, result, tops[1], *corners)
    _check_untouched(base, result)
    assert not result.axis_parallel_violations and result.assembly == base.assembly
    outcome, = result.line_outcomes
    assert outcome.island_id == base.skeletons[0].island_id and len(_patches_of(result, outcome)) == 1
    assert len(outcome.source_edge_ids) == 14 and len(outcome.run_ids) > 1


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_the_top_and_a_side_of_a_lone_wall_are_two_lines_and_their_corner_stays(mode, rows):
    # The whole outline of a lone wall is one Chain: only its right corner parts the top from the side.
    top, side = [(0., 2.), *_wave((0., 2.), (4., 2.1)), (4., 2.1)], [(0., .5), (.06, .9), (.02, 1.3), (0., 1.7)]
    points = {**_row("t", top), **_row("s", side), "a": (0., 0.), "b": (4., 0.)}
    tops, sides = [f"t{i}" for i in range(15)], ["a", "s0", "s1", "s2", "s3", "t0"]
    source = _panels(points, ["a", "b", *tops[::-1], *sides[-2:0:-1]])
    result = _solved(_marked(source, tops), mode, rows)
    assert _reasons(result) == [""]
    _check_line(source, result, tops, (0., 2.), (4., 2.1))
    _check_untouched(_solved(source, mode, rows), result)
    result = _solved(_marked(source, tops, sides), mode, rows)
    assert _reasons(result) == ["", ""]
    _check_line(source, result, tops, (0., 2.), (4., 2.1))
    _check_line(source, result, sides, (0., 0.), (0., 2.))
    # The fill keeps the shared coordinate of an upright line; a leaning one has none.
    kinds = {run.run_id: run.kind for island in result.constraints for run in island.runs}
    assert {len(o.source_edge_ids): {kinds[run] for run in o.run_ids} for o in result.line_outcomes} == {
        14: {"BRIDGE"}, 5: {"SHARED_A"}}


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_a_bend_of_60_degrees_inside_a_chain_is_a_wave_and_between_two_chains_the_end(mode, rows):
    rise = sin(radians(30.))
    peak = [(0., 2.), (1., 2.), (1. + cos(radians(30.)), 2. + rise), (1. + 2. * cos(radians(30.)), 2.), (4., 2.)]
    tops = [f"t{i}" for i in range(5)]
    source = _panels({**_row("t", peak), "a": (0., 0.), "b": (4., 0.)}, ["a", "b", *tops[::-1]])
    result = _solved(_marked(source, tops), mode, rows)
    assert _reasons(result) == [""] and _corners(result) == [("t2",)]
    _check_line(source, result, tops, (0., 2.), (4., 2.))
    # A gable under two slopes of a roof. Each rake is a Chain of its own, wavy, and only the wall is upright.
    ridge = 2., 2. + 2. * sin(radians(30.)) / cos(radians(30.))
    rakes = [(0., 2.), (.8, 2.5), (1.4, 2.77), ridge, (2.6, 2.77), (3.2, 2.5), (4., 2.)]
    names = [f"t{i}" for i in range(7)]
    points = {**_row("t", rakes), "a": (0., 0.), "b": (4., 0.),
              **{f"{name}-": (x, 3., z) for name, (x, z) in zip(names, rakes)}}
    source = _panels(points, ["a", "b", *names[::-1]], [*names[:4], *(f"{n}-" for n in names[3::-1])],
                     [*names[3:], *(f"{n}-" for n in names[:2:-1])], seams=[*pairwise(names), ("t3", "t3-")])
    result = _solved(_marked(source, names), mode, rows)
    assert _reasons(result) == ["", ""] and {len(o.source_edge_ids) for o in result.line_outcomes} == {3}
    assert _corners(result) == [(), ()]
    wall, = {frozenset(_patches_of(result, o)) for o in result.line_outcomes}
    _check_line(source, result, names[:4], (0., 2.), ridge, wall)
    _check_line(source, result, names[3:], ridge, (4., 2.), wall)
    # Under two patches of its own plane, sewn at the ridge, the line of those goes on over it: that one names it.
    source = _panels({**_row("t", rakes), "a": (0., 0.), "b": (4., 0.), "c": (4., 5.), "r": (2., 5.), "d": (0., 5.)},
                     ["a", "b", *names[::-1]], [*names[:4], "r", "d"], [*names[3:], "c", "r"],
                     seams=[*pairwise(names), ("t3", "r")])
    result = _solved(_marked(source, names), mode, rows)
    assert _reasons(result) == ["", "", ""] and len(result.assembly.islands) == 1
    assert {o.corner_vertex_ids: len(o.source_edge_ids) for o in result.line_outcomes} == {(): 3, ("t3",): 6}


def _gable(turn):
    """A gable whose two wavy rakes meet with this turn, under two slopes of a roof. Only the gable is upright."""
    climb = tan(radians(turn / 2.))
    rakes = [(0., 2.), (.8, 2.2), (1.5, 2.8 - .5 * climb), (2., 2.8), (2.5, 2.8 - .5 * climb), (3.2, 2.2), (4., 2.)]
    names = [f"t{i}" for i in range(7)]
    points = {**_row("t", rakes), "a": (0., 0.), "b": (4., 0.), **{f"{name}-": (x, 3., z) for name, (x, z) in zip(names, rakes)}}
    return _panels(points, ["a", "b", *names[::-1]], [*names[:4], *(f"{n}-" for n in names[3::-1])],
                   [*names[3:], *(f"{n}-" for n in names[:2:-1])], seams=[*pairwise(names), ("t3", "t3-")]), names


def _chamfer(turn):
    """A lone wall, its outline one Chain, whose top leaves the upright left side with this turn and then is wavy."""
    foot = .3, 1.6 + .3 / tan(radians(turn))
    top = [(0., 1.6), foot, (.7, 2.1), *_wave((.7, 2.1), (4., 2.4), 6), (4., 2.4)]
    names = ["a", *(f"t{i}" for i in range(len(top)))]
    return _panels({**_row("t", top), "a": (0., 0.), "b": (4., 0.)}, ["a", "b", *names[:0:-1]]), names


@pytest.mark.parametrize("make, vertex", ((_gable, "t3"), (_chamfer, "t0")))
@pytest.mark.parametrize("turn, lines, named_", ((41.9, 1, False), (42., 1, True), (42.1, 2, False)))
def test_a_turn_as_large_as_a_corner_is_a_tie_wherever_the_mesh_lies(make, vertex, turn, lines, named_):
    # Between two Chains of a patch, and inside one beside a side of the solve. Over a tie the line goes on, and names it.
    source, path = make(turn)
    marked, found = _marked(source, path), []
    for angle, shift in product(range(0, 360, 13), (0., 7., 40.)):
        result = _solved(moved(marked, angle, shift), up=turned(UP, angle))
        found.append((_reasons(result), _corners(result)))
    assert len(found) == 84 and all(at == ([""] * lines, [(vertex,)] if named_ else [()] * lines) for at in found), found
    assert [corners for _, _, corners, _ in _check_any_order(source, [path])] == found[0][1]


def test_a_steep_turn_over_a_joint_is_named_from_either_wall():
    # The tops of the two walls climb to their joint, and there the line goes on from one wall into the other.
    source, path, _ = _wavy_joint((3., 3.6))
    assert _check_any_order(source, [path]) == [("", tuple(sorted(path)), ("m6",), -44.444444)]


def _steep(*turns, lean=0.):
    """A lone wall for each turn, 2 m on the left and 2.2 m on the right, whose wavy top turns by so much at its left
    corner. The outline of a wall is one Chain. Returns the mesh, and the top and the left side of every wall."""
    points, faces, walls = {}, [], []
    for i, turn in enumerate(turns):
        step = .4, 2. - .4 * tan(radians(turn - 90.))
        top = [(0., 2.), step, *_wave(step, (4., 2.2), 8), (4., 2.2)]
        places = {**_row("t", top), "a": (-lean, 0.), "m": (-lean / 2., 1.), "b": (4., 0.)}
        points.update({f"{i}{name}": (x + 10. * i, z) for name, (x, z) in places.items()})
        tops, side = [f"{i}t{k}" for k in range(10)], [f"{i}a", f"{i}m", f"{i}t0"]
        faces.append([side[0], f"{i}b", *tops[::-1], side[1]])
        walls.append((tops, side))
    return _panels(points, *faces), walls


def _check_steep(source, result, walls, lean=0., tolerance=RESIDUAL_TOLERANCE):
    """The top and the side of every wall are two lines, and the corner between them stays."""
    assert _reasons(result) == ["", ""] * len(walls) and _corners(result) == [(), ()] * len(walls)
    for tops, side in walls:
        foot = _at(result, side[0])
        for path, (start, end) in ((tops, ((lean, 2.), (4. + lean, 2.2))), (side, ((0., 0.), (lean, 2.)))):
            for vertex, share in zip(path, _shares(source, path), strict=True):
                assert _from(foot, _at(result, vertex)) == pytest.approx(
                    [a + share * (b - a) for a, b in zip(start, end)], abs=tolerance), vertex


@pytest.mark.parametrize("mode, rows", BUTTONS)
@pytest.mark.parametrize("lean, kind", ((0., "SHARED_A"), (.003, "BRIDGE")))
def test_the_corner_of_a_lone_wall_ends_the_line_though_the_wave_leaves_it_steeply(lean, kind, mode, rows):
    source, walls = _steep(105.8, 74., lean=lean)
    base, result = _solved(source, mode, rows), _solved(_marked(source, *(path for wall in walls for path in wall)), mode, rows)
    assert len(base.assembly.islands) == 2
    for run in (run for island in base.constraints for run in island.runs):  # the side stands, and no run of the top does
        assert run.kind == (kind if run.start.source_vertex_id[1:] == "t0" else "FREE") or run.start.source_vertex_id[1:] in "ab"
    _check_steep(source, result, walls, lean)
    _check_untouched(base, result)


@pytest.mark.parametrize("mode, rows", BUTTONS)
@pytest.mark.parametrize("bump", (0., .05))
def test_the_chamfers_of_an_opening_are_corners_beside_a_side_of_the_solve(bump, mode, rows):
    # The rim of the window is one Chain: upright, chamfer, top, chamfer, upright, foot. All but the foot is marked.
    rim = [(1., 1.), (1., 2.), (1.2, 2.2), (1.6, 2.2), (2., 2.2 + bump), (2.4, 2.2), (2.8, 2.2), (3., 2.), (3., 1.), (2., 1.)]
    points = {**_row("h", rim), "a": (0., 0.), "u": (2., 0.), "b": (4., 0.), "c": (4., 3.), "v": (2., 3.), "d": (0., 3.)}
    names = [f"h{i}" for i in range(10)]
    source = _panels(points, ["a", "u", "h9", *names[:5], "v", "d"], ["u", "b", "c", "v", *names[4:]])
    base, result = _solved(source, mode, rows), _solved(_marked(source, names[:9]), mode, rows)
    assert {*names} - {vertex for vertex, _ in _sites(base)} == ({*names[2:7]} if bump else set())
    lines = {(o.reason, len(o.source_edge_ids), o.corner_vertex_ids) for o in result.line_outcomes}
    if not bump:
        assert lines == {("", 1, ()), ("", 4, ())} and len(result.line_outcomes) == 5
        _check_untouched(base, result)
        _check_line(source, result, names[2:7], _at(base, "h2"), _at(base, "h6"))
        return
    # A wavy top has no place in the solve, nor has a chamfer: between the two a turn is a bend of the wave, and named.
    assert lines == {("", 1, ()), ("", 6, ("h2", "h6"))} and len(result.line_outcomes) == 3
    _check_untouched(base, result)
    _check_line(source, result, names[1:8], _at(base, "h1"), _at(base, "h7"))


# ------------------------------------------------------------------------------------------ walls round corners


POSTS = (0., 2.), (3., 2.06), (7., 1.95), (9.5, 2.03)


def _three():
    return _walls([(x, (x, z)) for x, z in POSTS], [_wave(*pair) for pair in pairwise(POSTS)])


def _height(along):
    """The line over the three tops."""
    return 2. + .03 * along / 9.5


def _check_three(source, result, tops, sides, tolerance=RESIDUAL_TOLERANCE):
    """One line over three walls. The joints slide up and down in place, and each wall divides its own part."""
    assert _reasons(result) == [""]
    joints = [(x, _height(x)) for x, _ in POSTS]
    corner = _at(result, sides[0][0])
    for top, ends in zip(tops, pairwise(joints), strict=True):
        assert len(top) == 15
        for vertex, share in zip(top, _shares(source, top)):
            assert _from(corner, _at(result, vertex)) == pytest.approx(
                [a + share * (b - a) for a, b in zip(*ends)], abs=tolerance)
    for side, (x, z) in zip(sides, joints, strict=True):
        assert len(side) == 4
        for j, vertex in enumerate(side):
            assert _from(corner, _at(result, vertex)) == pytest.approx((x, z * j / ROWS), abs=tolerance)
        foot, head = _at(result, side[0]), _at(result, side[-1])
        assert abs(degrees(atan2(head[0] - foot[0], head[1] - foot[1]))) <= .06


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_the_tops_of_three_walls_are_one_line_and_their_joints_stay_upright(mode, rows):
    source, tops, sides = _three()
    base, result = _solved(source, mode, rows), _solved(_marked(source, *tops), mode, rows)
    assert len(base.assembly.islands) == 1 and _at(base, sides[1][-1]) == pytest.approx((3., 2.06))
    _check_three(source, result, tops, sides)
    _check_untouched(base, result, but={vertex for side in sides[1:3] for vertex in side[1:]})
    assert result.assembly == base.assembly and result.stitched_chain_ids == base.stitched_chain_ids
    # Both sides of a joint have a new length: they are recorded as released from the old one.
    released = {run.run_id: run for island in result.constraints for run in island.runs if run.released_kind}
    island, = result.constraints
    at = {(pin.vertex_id, pin.patch_id): pin for pin in result.vertices}
    assert len(released) == 4
    for run in released.values():
        assert run.kind == run.released_kind == "SHARED_A" and run_transfer_status(run, at, island) == "RELEASED"
        assert run.end.b - run.start.b == run.delta_b
    assert sorted(abs(run.delta_b) for run in released.values()) == pytest.approx([_height(3.)] * 2 + [_height(7.)] * 2)
    assert all(run.released_kind is None for island in base.constraints for run in island.runs)


def test_no_order_name_turn_or_shift_changes_the_line():
    source, tops, sides = _three()
    place = {vertex: ref.position for vertex, ref in source.vertices.items()}
    marked, count = _marked(source, *tops), 0
    meshes = [*_orders(marked), *(named(marked, how) for how in NAMES), *(_permuted(marked, seed)[0] for seed in range(3))]
    for mesh in meshes:
        by_place = {ref.position: vertex for vertex, ref in mesh.vertices.items()}
        assert len(by_place) == len(place)
        _check_three(mesh, _solved(mesh), *([[by_place[place[v]] for v in row] for row in rows] for rows in (tops, sides)))
        count += 1
    assert count == 5 + len(NAMES) + 3
    for angle, shift in ((0., 40.), (37., 40.), (-71., -40.)):  # stored as float32: 4 micrometres at 40 m
        mesh = moved(marked, angle, shift)
        _check_three(source, _solved(mesh, up=turned(UP, angle)), tops, sides, 1.e-4)


def test_no_order_name_turn_or_shift_moves_the_corner_of_a_lone_wall():
    source, walls = _steep(105.8, 74.)
    place = {vertex: ref.position for vertex, ref in source.vertices.items()}
    marked, count = _marked(source, *(path for wall in walls for path in wall)), 0
    for mesh in (*_orders(marked), *(named(marked, how) for how in NAMES), *(_permuted(marked, seed)[0] for seed in range(3))):
        by_place = {ref.position: vertex for vertex, ref in mesh.vertices.items()}
        assert len(by_place) == len(place)
        _check_steep(mesh, _solved(mesh), [[[by_place[place[vertex]] for vertex in path] for path in wall] for wall in walls])
        count += 1
    assert count == 5 + len(NAMES) + 3
    for angle, shift in ((0., 40.), (37., 40.), (-71., -40.)):
        mesh = moved(marked, angle, shift)
        _check_steep(source, _solved(mesh, up=turned(UP, angle)), walls, tolerance=1.e-4)


@pytest.mark.parametrize("mode, rows", BUTTONS)
@pytest.mark.parametrize("head", (4.002, 4.1, 4.6, 3.2))
def test_a_leaning_joint_slides_along_itself(head, mode, rows):
    corners = [(0., 2.), (head, 2.07), (8., 2.)]
    source, tops, sides = _walls([(foot, top) for foot, top in zip((0., 4., 8.), corners)],
                                 [_wave(*pair, 8) for pair in pairwise(corners)], folded=False)
    joint = 4. + (head - 4.) * 2. / 2.07, 2.
    base, result = _solved(source, mode, rows), _solved(_marked(source, *tops), mode, rows)
    assert _reasons(result) == [""] and _at(result, sides[1][-1]) == pytest.approx(joint, abs=RESIDUAL_TOLERANCE)
    _check_line(source, result, tops[0], (0., 2.), joint)
    _check_line(source, result, tops[1], joint, (8., 2.))
    _check_line(source, result, sides[1], (4., 0.), joint)
    # The solve holds the first one alone, by its vector: that is released, and has the new one. The others keep their shape.
    before, after = ([run for island in solved.constraints for run in island.runs
                      if {run.start.source_vertex_id, run.end.source_vertex_id} == {sides[1][0], sides[1][-1]}]
                     for solved in (base, result))
    held = "BRIDGE" if head == 4.002 else "OBLIQUE"
    assert [run.kind for run in before] == [held] * 2 and [run.kind for run in after] == ["BRIDGE"] * 2
    assert [run.released_kind for run in after] == [held] * 2
    for run in after:
        assert (abs(run.delta_a), abs(run.delta_b)) == pytest.approx((abs(joint[0] - 4.), 2.), abs=RESIDUAL_TOLERANCE)


def test_a_side_and_the_tops_it_ends_in_are_both_straight_in_any_order():
    left, joint, right = [(0., 2.), *_wave((0., 2.), (4., 2.07), 8)], [(4., 0.), (4.06, .5), (3.95, 1.2), (4., 1.6), (4., 2.07)], \
        [*_wave((4., 2.07), (8., 2.), 8), (8., 2.)]
    points = {**_row("l", left), **_row("j", joint), **_row("r", right), "a": (0., 0.), "b": (8., 0.)}
    lefts, joints, rights = ([f"{letter}{i}" for i in range(n)] for letter, n in (("l", 8), ("j", 5), ("r", 8)))
    source = _panels(points, ["a", *joints, *lefts[::-1]], ["j0", "b", *rights[::-1], *joints[:0:-1]], seams=pairwise(joints))
    tops, count = ([*lefts, "j4"], ["j4", *rights]), 0
    for mesh in _orders(_marked(source, joints, *tops)):
        for mode, rows in BUTTONS:
            result = _solved(mesh, mode, rows)
            assert _reasons(result) == ["", "", ""]  # the word lies on both sides of the joint
            _check_line(source, result, tops[0], (0., 2.), (4., 2.))
            _check_line(source, result, tops[1], (4., 2.), (8., 2.))
            _check_line(source, result, joints, (4., 0.), (4., 2.))
            count += 1
    assert count == 20
    # The word on one side of the joint alone, on the records: it divides the length that the tops leave it.
    plan = _planned(_marked(source, joints, *tops))
    evidence, lines = {e.id: e for e in plan.relations.patch_chain_directional_evidence}, plan.context.filter_snapshot.lines
    sides = [line for line in lines if len(line.source_edge_ids) == 4]
    assert len(sides) == 2 and len(lines) == 4
    for side in sides:
        for order in (1, -1):
            (skeleton,), outcomes = lay_lines(_solved(source).skeletons, [line for line in lines if line != side][::order],
                                              plan.relations, evidence, plan.topology.stitched_chain_ids, plan.context.geometry_facts)
            at = _ends(skeleton, evidence)
            assert [o.reason for o in outcomes] == ["", ""] and len(at.keys() & {*joints[1:-1]}) > 1
            for vertex, share in zip(joints, _shares(source, joints)):
                assert at.get(vertex, (4., 2. * share)) == pytest.approx((4., 2. * share), abs=RESIDUAL_TOLERANCE)


# ------------------------------------------------------------------------------------------ the sides that end inside a path


def _crossed(low, high, joint=(3., 2.3), band=None):
    """Two walls under two others in one plane, the seam between them wavy: m0 to m12. The joint goes from low on the foot
    to m6 in the middle of the seam, and from there to high on the top. band: a course so far under the seam."""
    corners = [(0., 2.), joint, (6., 2.)]
    seam, path = [corners[0], *(at for pair in pairwise(corners) for at in (*_wave(*pair, 6), pair[1]))], [f"m{i}" for i in range(13)]
    points = {**_row("m", seam), **_row("a", [(x, 0.) for x in (0., low, 6.)]), **_row("z", [(x, 4.) for x in (0., high, 6.)])}
    foot, faces, seams = "a", [], [*pairwise(path), ("m6", "z1")]
    if band:
        points |= _row("b", [(x, z - band) for x, z in corners])
        foot, faces, seams = "b", [["a0", "a1", "b1", "b0"], ["a1", "a2", "b2", "b1"]], [*seams, ("a1", "b1"), ("b0", "b1"), ("b1", "b2")]
    for k in range(2):
        part = path[6 * k:6 * k + 7]
        faces += [[f"{foot}{k}", f"{foot}{k + 1}", *part[::-1]], [*part, f"z{k + 1}", f"z{k}"]]
    return _panels(points, *faces, seams=[*seams, (f"{foot}1", "m6")]), path


@pytest.mark.parametrize("low, high, height", ((3., 2.2, 2.3), (2.2, 3., 2.3), (3.8, 2.2, 3.)))
def test_two_sides_that_part_at_a_node_refuse_the_path(low, high, height):
    # The lower one leans, or the upper one, or both. Along the line of either one the other would turn.
    source, path = _crossed(low, high, (3., height))
    _check_refused(source, [path], "LINE_SIDE_BENDS", 2)


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_two_leaning_sides_that_are_one_line_slide_along_it_together(mode, rows):
    source, path = _crossed(2.5, 3.5, (3.1, 2.4))
    base, result = _solved(source, mode, rows), _solved(_marked(source, path), mode, rows)
    assert _reasons(result) == ["", ""]
    _check_line(source, result, path[:7], (0., 2.), (3., 2.))
    _check_line(source, result, path[6:], (3., 2.), (6., 2.))
    _check_untouched(base, result, but=path[1:-1])
    # Below, 2.4 m of height go to 2 m, and above, 1.6 m go to 2 m: the larger change is the one that is named.
    assert _check_any_order(source, [path]) == [("", tuple(sorted(path)), (), 25.)] * 2


def test_a_strip_that_would_turn_over_refuses_the_path():
    # The strip under the seam is 15 cm high. Its joint stands 30 cm over the line, and below that the strip ends.
    source, path = _crossed(3., 3., (3., 2.3), band=.15)
    _check_refused(source, [path], "LINE_SIDE_BENDS", 2)
    source, path = _crossed(3., 3., (3., 2.1), band=.15)
    assert _check_any_order(source, [path]) == [("", tuple(sorted(path)), (), -66.666667)] * 2
    result = _solved(_marked(source, path))
    assert _from(_at(result, "b1"), _at(result, "m6")) == pytest.approx((0., .05), abs=RESIDUAL_TOLERANCE)


def _wavy_joint(*joint, high=None):
    """Two walls with a wavy top, m0 to m12, round their joint, which goes through these places to the middle m6 of the
    top. high: over the top stand two others, their joint at high."""
    source, path = _crossed(3., high or 3., joint[-1])
    points = {vertex: (ref.position[0], ref.position[2]) for vertex, ref in source.vertices.items()} | _row("j", joint[:-1])
    inner = [f"j{i}" for i in range(len(joint) - 1)]
    storeys = [["a0", "a1", *inner, *path[6::-1]], ["a1", "a2", *path[:5:-1], *inner[::-1]]]
    if high:
        storeys += [[*path[:7], "z1", "z0"], [*path[6:], "z2", "z1"]]
    else:
        points = {vertex: at for vertex, at in points.items() if vertex[0] != "z"}
    return _panels(points, *storeys, seams=[*pairwise(["a1", *inner, "m6"]), *([*pairwise(path), ("m6", "z1")] if high else [])]), path, inner


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_a_wavy_joint_slides_along_its_last_edge_and_stays_below_it(mode, rows):
    source, path, inner = _wavy_joint((3.1, .7), (2.9, 1.4), (3., 2.1))
    base, result = _solved(source, mode, rows), _solved(_marked(source, path), mode, rows)
    joint = [run for quilt in base.constraints for run in quilt.runs if run.start.source_vertex_id in inner or run.end.source_vertex_id in inner]
    assert {run.kind for run in joint} == {"FREE"} and len(joint) == 6
    assert _reasons(result) == [""]
    head = 2.9 + .1 * .6 / .7, 2.
    _check_line(source, result, path[:7], (0., 2.), head)
    _check_line(source, result, path[6:], head, (6., 2.))
    _check_untouched(base, result, but=path[1:-1])
    for vertex in inner:
        x, _, z = source.vertices[vertex].position
        assert _from(_at(result, "a0"), _at(result, vertex)) == pytest.approx((x, z), abs=RESIDUAL_TOLERANCE)


def test_a_wavy_joint_that_would_turn_refuses_the_path():
    # Under an upright joint the last edge of the wavy one leans.
    source, path, _ = _wavy_joint((3.1, .7), (2.9, 1.4), (3., 2.1), high=3.)
    _check_refused(source, [path], "LINE_SIDE_BENDS", 2)
    # Its last edge is 5 cm long, and the joint stands 10 cm over the line.
    source, path, _ = _wavy_joint((3.1, .7), (2.99, 2.05), (3., 2.1))
    _check_refused(source, [path], "LINE_SIDE_BENDS")


def test_a_joint_that_meets_the_line_beyond_its_ends_refuses_the_path():
    # The last edge of the joint is nearly level: it comes to the height of the line 1 m behind the end of the walls.
    source, path, _ = _wavy_joint((1., 1.25), (3., 1.5))
    _check_refused(source, [path], "LINE_SIDE_BENDS")


def test_a_joint_that_meets_the_line_before_its_start_refuses_the_path():
    # The same joint in the mirror: 1 m from the other end of the walls.
    source, path, _ = _wavy_joint((5., 1.25), (3., 1.5))
    _check_refused(source, [path], "LINE_SIDE_BENDS")


@pytest.mark.parametrize("joint", (((4.4, .4), (5.5, 1.5)), ((1.6, .4), (.5, 1.5))))
def test_a_joint_whose_line_goes_through_an_end_of_the_path_refuses_it_wherever_the_mesh_lies(joint):
    # The last edge of the joint and that end of the line are on one line of 45 degrees.
    source, path, _ = _wavy_joint(*joint)
    _check_refused(source, [path], "LINE_SIDE_BENDS")
    marked, found = _marked(source, path), []
    for angle, shift in product(range(0, 360, 13), (0., 7., 40.)):
        found.append(_reasons(_solved(moved(marked, angle, shift), up=turned(UP, angle))))
    assert len(found) == 84 and all(reasons == ["LINE_SIDE_BENDS"] for reasons in found), found


def test_a_wavy_joint_with_a_vertex_inside_its_run_moves_no_end():
    # It is one gentle run, and has one length.
    source, path, _ = _wavy_joint((3.03, 1.05), (3., 2.1))
    joint = [run for quilt in _solved(source).constraints for run in quilt.runs
             if {run.start.source_vertex_id, run.end.source_vertex_id} == {"a1", "m6"}]
    assert [(run.kind, len(run.source_edge_ids)) for run in joint] == [("FREE", 2)] * 2
    _check_refused(source, [path], "LINE_SIDE_BENDS")
    source, path, _ = _wavy_joint((3.03, 1.), (3., 2.))
    base, result = _solved(source), _solved(_marked(source, path))
    assert _reasons(result) == [""]
    _check_line(source, result, path[:7], (0., 2.), (3., 2.))
    _check_line(source, result, path[6:], (3., 2.), (6., 2.))
    _check_untouched(base, result)


def test_a_path_that_several_things_stop_has_all_their_names():
    # The two joints lean to each other over a course, 10 cm under the tops. Down on the line they have changed places,
    # and both have turned over.
    points = {**_row("a", [(0., 0.), (2., 0.), (3., 0.), (5., 0.)]), **_row("b", [(0., 1.9), (2.4, 2.9), (2.6, 2.9), (5., 1.9)]),
              **_row("t", [(0., 2.), (1.2, 2.5), (2.3, 3.), (2.7, 3.), (3.8, 2.5), (5., 2.)])}
    source = _panels(points, ["a0", "a1", "b1", "b0"], ["a1", "a2", "b2", "b1"], ["a2", "a3", "b3", "b2"], ["b0", "b1", "t2", "t1", "t0"],
                     ["b1", "b2", "t3", "t2"], ["b2", "b3", "t5", "t4", "t3"],
                     seams=[("a1", "b1"), ("a2", "b2"), ("b1", "t2"), ("b2", "t3"), *pairwise(["b0", "b1", "b2", "b3"])])
    _check_refused(source, [[f"t{i}" for i in range(6)]], "LINE_JOINTS_OUT_OF_ORDER LINE_SIDE_BENDS")
    # A third joint, whose line meets that of the tops far outside: here the bend is found before the order is asked for.
    points |= {"a3": (5., 0.), "a4": (7., 0.), "b3": (4.2, 2.35), "b4": (7., 1.), "t5": (5., 2.41), "t6": (6., 2.2), "t7": (7., 2.)}
    source = _panels(points, *([f"a{i}", f"a{i + 1}", f"b{i + 1}", f"b{i}"] for i in range(4)), ["b0", "b1", "t2", "t1", "t0"],
                     ["b1", "b2", "t3", "t2"], ["b2", "b3", "t5", "t4", "t3"], ["b3", "b4", "t7", "t6", "t5"],
                     seams=[*((f"a{i}", f"b{i}") for i in (1, 2, 3)), ("b1", "t2"), ("b2", "t3"), ("b3", "t5"), *pairwise([f"b{i}" for i in range(5)])])
    _check_refused(source, [[f"t{i}" for i in range(8)]], "LINE_JOINTS_OUT_OF_ORDER LINE_SIDE_BENDS")


def test_no_order_chooses_the_name_or_the_path_that_is_refused():
    # Two walls over a course, their joint marked, and half of their top, over it a third one. On one side of the seam the
    # top goes on into the joint, for the wave is steep, and that path is longer than the other two, which are equal.
    points = {**_row("m", [(0., 1.84), (1.5, 1.93), (3., 2.19), (4.5, 2.01), (6., 1.77)]), "a0": (.03, 0.), "a1": (3., 0.), "a2": (5.4, 0.),
              "b0": (0., 1.69), "b1": (3., 2.04), "b2": (5.95, 1.62), "z0": (-.6, 5.), "z1": (6., 5.)}
    seam = [f"m{i}" for i in range(5)]
    source = _panels(points, ["b0", "b1", "m2", "m1", "m0"], ["a0", "a1", "b1", "b0"], ["b1", "b2", "m4", "m3", "m2"], ["a1", "a2", "b2", "b1"],
                     [*seam, "z1", "z0"], seams=[*pairwise(seam), *pairwise(["b0", "b1", "b2"]), ("a1", "b1"), ("b1", "m2")])
    assert _check_any_order(source, [["m0", "m1", "m2"], ["m2", "b1", "a1"]]) == [
        ("", ("a1", "b1", "m2"), (), 0.), ("", ("m0", "m1", "m2"), (), 0.), ("LINE_SIDE_BENDS", ("a1", "b1", "m0", "m1", "m2"), (), 0.)]


def test_two_equal_paths_over_one_seam_each_ask_by_their_own_ends():
    # Four walls in steps, the marked joint of the middle two between p and q. On its left side the word goes on down a
    # leaning edge, on its right side up an upright one: two paths of two runs, and at q the joint has to keep both lines.
    top = [(0., 4.), *_wave((0., 4.), (3., 4.3), 4), (3., 4.3), *_wave((3., 4.3), (6., 4.), 4), (6., 4.)]
    path = [*(f"t{i}" for i in range(4)), "q", *(f"t{i}" for i in range(5, 9))]
    points = {**dict(zip(path, top)), "p": (3., 2.), "x": (3.5, 0.), "y": (3., 6.), "a": (0., 0.), "b": (0., 2.), "c": (6., 2.), "d": (6., 6.)}
    source = _panels(points, ["a", "x", "p", "b"], ["b", "p", *path[4::-1]], ["p", "c", *path[:3:-1]], [*path[4:], "d", "y"],
                     seams=[("b", "p"), ("p", "q"), *pairwise(path[4:])])
    assert _check_any_order(source, [path, ["x", "p", "q", "y"]]) == [
        ("", tuple(sorted(path[4:])), (), 0.), ("LINE_BRANCHES", ("p", "q", "x"), (), 0.), ("LINE_BRANCHES", ("p", "q", "y"), (), 0.),
        ("LINE_SIDE_BENDS", tuple(sorted(path)), (), 0.)]


@pytest.mark.parametrize("mode, rows", BUTTONS)
@pytest.mark.parametrize("height, change", ((3., -100. / 3.), (1.2, 200. / 3.), (2., 0.)))
def test_a_line_names_the_change_of_its_joint(height, change, mode, rows):
    source, path, _ = _wavy_joint((3., height))
    outcome, = _solved(_marked(source, path), mode, rows).line_outcomes
    assert outcome.reason == "" and outcome.joint_change_percent == pytest.approx(change, abs=1.e-3)
    # Marked too, the joint is a line of its own, and slides all the same: it is named by the line that moves it.
    changes = {len(o.source_edge_ids): o.joint_change_percent for o in _solved(_marked(source, path, ["a1", "m6"]), mode, rows).line_outcomes}
    assert changes == {12: pytest.approx(change, abs=1.e-3), 1: 0.}


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_a_line_names_the_joint_that_changes_most(mode, rows):
    # The second of the two joints between the three walls: from 1.95 m to the line, and the first one from 2.06 m.
    source, tops, _ = _three()
    first, second = (100. * (_height(x) / z - 1.) for x, z in POSTS[1:3])
    assert first == pytest.approx(-2.453, abs=1.e-3) and second == pytest.approx(3.698, abs=1.e-3)
    for mesh in _orders(_marked(source, *tops)):
        outcome, = _solved(mesh, mode, rows).line_outcomes
        assert outcome.joint_change_percent == pytest.approx(second, abs=1.e-3)
    outcome, = _solved(_marked(source, tops[1]), mode, rows).line_outcomes
    assert outcome.reason == "" and outcome.joint_change_percent == 0.  # one top, no joint ends inside it


# ------------------------------------------------------------------------------------------ the two sides of a seam


def _room_corner():
    """A wall with a wavy top, the wall beside it and the ceiling over both. One of the three seams has to open."""
    top = [(0., 0., 6.), *((x, 0., z) for x, z in _wave((0., 6.), (4., 6.), 8)), (4., 0., 6.)]
    points = {**_row("t", top), "a": (0., 0., 0.), "b": (4., 0., 0.), "c": (4., 5., 0.), "d": (4., 5., 6.), "e": (0., 5., 6.)}
    tops = [f"t{i}" for i in range(9)]
    seams = [*pairwise(tops), ("b", "t8"), ("t8", "d")]
    return _panels(points, ["a", "b", *tops[::-1]], ["b", "c", "d", "t8"], [*tops, "d", "e"], seams=seams), tops


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_a_path_never_turns_onto_the_other_side_of_its_chain(mode, rows):
    # The quilt opens the wavy seam, and its two sides still share the corner of the room.
    source, tops = _room_corner()
    base, result = (_solved(mesh, mode, rows, None) for mesh in (source, _marked(source, tops)))
    assert len(base.assembly.islands) == 1 and len(base.stitched_chain_ids) == 2
    assert _reasons(result) == ["", ""] and all(len(_patches_of(result, o)) == 1 for o in result.line_outcomes)
    _check_untouched(base, result, but=tops[1:-1])
    sites, lines = _sites(result), []
    for outcome in result.line_outcomes:
        patch, = _patches_of(result, outcome)
        lines.append([sites[vertex, patch] for vertex in tops])
        # The wall has columns. The ceiling, which is not flat along the wave, unrolls: all its lengths lie on the line.
        for uv, share in zip(lines[-1], (_shares if patch == "patch:seed:f0" else _lengths)(source, tops), strict=True):
            assert uv == pytest.approx([a + share * (b - a) for a, b in zip(lines[-1][0], lines[-1][-1])], abs=RESIDUAL_TOLERANCE)
        assert dist(lines[-1][0], lines[-1][-1]) == pytest.approx(4.)
    assert lines[0][-1] == lines[1][-1] and dist(lines[0][0], lines[1][0]) > 1.
    # Two storeys of one wall: the seam is sewn, and the word on both its sides is one line.
    seam = [(0., 2.), *_wave((0., 2.), (4., 2.2), 8), (4., 2.2)]
    source = _panels({**_row("t", seam), "a": (0., 0.), "b": (4., 0.), "c": (4., 3.5), "d": (0., 3.5)},
                     ["a", "b", *tops[::-1]], [*tops, "c", "d"], seams=pairwise(tops))
    result = _solved(_marked(source, tops), mode, rows)
    assert result.stitched_chain_ids and _reasons(result) == ["", ""]
    _check_line(source, result, tops, (0., 2.), (4., 2.2))


# ------------------------------------------------------------------------------------------ what the solve leaves open


def _quarter(points):
    """A quarter of a cylinder on the side from a to t0: it takes the rigid frame from the quilt."""
    for i in range(1, 5):
        at = -sin(pi / 8 * i), 1. - cos(pi / 8 * i)
        points.update({f"p{i}": (*at, 0.), f"q{i}": (*at, 2.)})
    foot, head = ["a", *(f"p{i}" for i in range(1, 5))], ["t0", *(f"q{i}" for i in range(1, 5))]
    return [[p, o, q, r] for (o, p), (q, r) in zip(pairwise(foot), pairwise(head))]


def _leaning_wall(curved=False):
    """A wall with a wavy top whose foot and right side lean, under another one and its gable: the solve places neither
    the end of the foot at b nor the ridge x. With curved, the quilt has no rigid frame."""
    top = [(0., 2.), *_wave((0., 2.), (4., 1.5), 8), (4., 1.5)]
    points = {**_row("t", top), "a": (0., 0.), "b": (5., -.7), "s": (4.5, .4), "e": (6., 1.5), "f": (6., 4.), "h": (0., 4.),
              "x": (4., 5.5)}
    tops, faces = [f"t{i}" for i in range(9)], _quarter(points) if curved else []
    return _panels(points, ["a", "b", "s", *tops[::-1]], [*tops, "e", "f", "h"], ["h", "f", "x"], *faces,
                   seams=[*pairwise(tops), ("f", "h"), *([("a", "t0")] if curved else [])]), tops


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_an_end_stays_where_the_solve_put_it(mode, rows):
    # The foot falls by .09 mm. The solve holds it level, so the right end of the top is not where the frame has it.
    corners = (5., 2.), (8., 2.1)
    points = {**_row("t", [corners[0], *_wave(*corners), corners[1]]), "a": (0., 0.), "b": (5., 0.), "c": (8., -.00009), "d": (0., 2.)}
    tops = [f"t{i}" for i in range(15)]
    source = _panels(points, ["a", "b", "t0", "d"], ["b", "c", *tops[::-1]], seams=[("b", "t0")])
    base, result = _solved(source, mode, rows), _solved(_marked(source, tops), mode, rows)
    skeleton, = base.skeletons
    end, = {run.end.node_id for island in base.constraints for run in island.runs if run.end.source_vertex_id == "t14"}
    assert abs(skeleton.axis_b.coordinate_by_node[end] - skeleton.frame_coordinates["AXIS_B"][end]) > RESIDUAL_TOLERANCE
    assert _reasons(result) == [""]
    _check_untouched(base, result)
    _check_line(source, result, tops, _at(base, "t0"), _at(base, "t14"))


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_a_side_without_a_place_in_the_solve_takes_it_from_the_frame(mode, rows):
    source, tops = _leaning_wall()
    base, result = _solved(source, mode, rows, None), _solved(_marked(source, tops), mode, rows, None)
    assert len(base.assembly.islands) == 1 and {"b", "x"}.isdisjoint(vertex for vertex, _ in _sites(base))
    assert _reasons(result) == ["", ""]
    # The ridge has a place in the frame too, but its patch has no line: it stays open.
    skeleton, = base.skeletons
    ridge = {run.end.node_id for island in base.constraints for run in island.runs if run.end.source_vertex_id == "x"}
    assert ridge and ridge <= skeleton.frame_coordinates["AXIS_A"].keys()
    assert "x" not in {vertex for vertex, _ in _sites(result)}
    _check_untouched(base, result)
    _check_line(source, result, tops, _at(base, "t0"), _at(base, "t8"))
    at = {vertex: _at(result, vertex) for vertex in "abs"} | {vertex: _at(base, vertex) for vertex in ("t0", "t8", "e", "h")}
    for one in at:  # every side has the length and the direction of its 3D
        for other in at:
            assert dist(at[one], at[other]) == pytest.approx(
                dist(source.vertices[one].position, source.vertices[other].position), abs=RESIDUAL_TOLERANCE)


def test_a_side_with_no_place_at_all_refuses_the_path():
    source, tops = _leaning_wall(curved=True)
    assert {vertex for vertex, _ in _sites(_solved(source, up=None))}.isdisjoint({"b"})
    _check_refused(source, [tops], "LINE_SIDE_FREE", 2, None)


def _touched(foot, right=-.5, ridge=None):
    """A wall under a panel, on its left a quarter of a cylinder, so the quilt has no rigid frame, on its right a patch
    that only touches the end t8 of the line with a side, whose other end d is open. The foot of the wall goes from a
    to b, at the height right, with n halfway; ridge: the panel over the line has a corner x of its own."""
    top = [(0., 2.), *_wave((0., 2.), (4., 2.1), 8), (4., 2.1)]
    points = {**_row("t", top), "a": (0., 0.), "n": (2., foot), "b": (4., right), "c": (6., right), "d": (6.5, 1.),
              "f": (4., 4.), "h": (0., 4.)} | ({"x": (2., ridge)} if ridge else {})
    tops, curved = [f"t{i}" for i in range(9)], _quarter(points)
    return _panels(points, ["a", "n", "b", *tops[::-1]], ["b", "c", "d", "t8"], [*tops, "f", *("x" if ridge else ""), "h"], *curved,
                   seams=[*pairwise(tops), ("a", "t0"), ("b", "t8")]), tops


@pytest.mark.parametrize("foot, right, ridge, corner", ((-1., -.5, None, "n"), (0., 0., 5., "x")))
def test_without_a_frame_an_open_side_anywhere_in_a_patch_with_the_line_refuses_it(foot, right, ridge, corner):
    # The open corner is of the wall, or of the panel sewn along the line, and no side at it meets the line.
    source, tops = _touched(foot, right, ridge)
    base = _solved(source)
    assert not base.skeletons[0].frame_coordinates and corner not in {vertex for vertex, _ in _sites(base)}
    _check_refused(source, [tops], "LINE_SIDE_FREE", 2)


@pytest.mark.parametrize("mode, rows", BUTTONS)
def test_an_open_side_of_a_patch_that_only_touches_the_line_does_not_refuse_it(mode, rows):
    source, tops = _touched(-.25)
    base, result = _solved(source, mode, rows), _solved(_marked(source, tops), mode, rows)
    assert not base.skeletons[0].frame_coordinates and {"n", "d"}.isdisjoint(vertex for vertex, _ in _sites(base))
    assert _reasons(result) == ["", ""]
    _check_untouched(base, result, but=tops[1:-1])
    _check_line(source, result, tops, _at(base, "t0"), _at(base, "t8"))
    # The leaning foot holds with the vertex inside it, and d stays open.
    assert {vertex for vertex, _ in _sites(result).keys() - _sites(base).keys()} == {*tops[1:-2], "n"}
    assert _at(result, "n") == pytest.approx([(p + q) / 2. for p, q in zip(_at(base, "a"), _at(base, "b"))])


def test_an_end_with_no_place_at_all_refuses_the_path():
    # The same wall without the one above it: nothing leads to the right end of its top.
    source, tops = _leaning_wall(curved=True)
    faces = {key: face for key, face in source.faces.items() if "h" not in face.vertex_ids}
    edges = {edge for face in faces.values() for edge in face.edge_ids}
    assert len(faces) == len(source.faces) - 2
    source = replace(source, faces=faces, edges={key: ref for key, ref in source.edges.items() if key in edges},
                     vertices={key: ref for key, ref in source.vertices.items() if key not in ("e", "f", "h", "x")},
                     marks=tuple(mark for mark in source.marks if mark.target_id in edges), selected_face_ids=tuple(faces))
    _check_refused(source, [tops], "LINE_END_FREE")


# ------------------------------------------------------------------------------------------ paths that are no line


def test_a_closed_path_is_refused():
    source = make_capped_decagon_prism_odd_strips_source()
    cap = source.faces["f_cap_top"]
    base, result = (_solved(mesh, up=None) for mesh in (source, _marked(source, [*cap.vertex_ids, cap.vertex_ids[0]])))
    # The rim of the cap is closed; the walls it goes round open somewhere, and their side of it is a line.
    assert _reasons(result) == ["", "LINE_CLOSED"]
    refused = next(outcome for outcome in result.line_outcomes if outcome.reason)
    assert _patches_of(result, refused) == {"patch:seed:f_cap_top"} and len(refused.source_edge_ids) == 10
    assert replace(result, line_outcomes=()) == base and base.vertices


def test_a_path_that_ends_where_it_began_is_refused():
    # The word on the whole rim of a window with one right corner, c0, and six of 45 degrees; none of its sides is upright.
    steps, places = [1. + sin(pi / 4), 1., 1., 1., 1., 1.], [(0., 0.)]
    for i, step in enumerate(steps):
        turn = pi / 9 + pi / 4 * i
        places.append((places[-1][0] + step * cos(turn), places[-1][1] + step * sin(turn)))
    points = {**_row("c", places), "a": (-4., -3.), "b": (5., -3.), "e": (5., 1.), "d": (5., 5.), "f": (-4., 5.), "w": (-4., 1.)}
    source = _panels(points, ["a", "b", "e", "c2", "c1", "c0", "c6", "c5", "w"], ["w", "c5", "c4", "c3", "c2", "e", "d", "f"])
    _check_refused(source, [[*(f"c{i}" for i in range(7)), "c0"]], "LINE_ENDS_MEET")


def test_joints_that_cross_on_the_way_to_the_line_refuse_it():
    # The sides of the narrow wall meet at 1.11 m, below the line at 2 m.
    points = {"a": (0., 0.), "b": (2., 0.), "c": (3., 0.), "d": (5., 0.), "t0": (0., 2.), "t1": (1., 1.6),
              "t2": (2.45, 1.), "t3": (2.55, 1.), "t4": (4., 1.6), "t5": (5., 2.)}
    tops = [f"t{i}" for i in range(6)]
    source = _panels(points, ["a", "b", "t2", "t1", "t0"], ["b", "c", "t3", "t2"], ["c", "d", "t5", "t4", "t3"],
                     seams=[("b", "t2"), ("c", "t3")])
    _check_refused(source, [tops], "LINE_JOINTS_OUT_OF_ORDER")
    # They meet on the line itself, at (2.5, 2): nothing is left of the narrow top. Every number is a sum of powers of two.
    points |= {"t1": (1., 1.5), "t2": (2.25, 1.), "t3": (2.75, 1.), "t4": (4., 1.5)}
    source = _panels(points, ["a", "b", "t2", "t1", "t0"], ["b", "c", "t3", "t2"], ["c", "d", "t5", "t4", "t3"],
                     seams=[("b", "t2"), ("c", "t3")])
    _check_refused(source, [tops], "LINE_JOINTS_OUT_OF_ORDER")


def test_a_run_marked_in_part_is_refused():
    points = {"a": (0., 0.), "b": (4., 0.), **_row("t", [(0., 2.), (1., 2.), (2.5, 2.), (4., 2.)])}
    source = _panels(points, ["a", "b", "t3", "t2", "t1", "t0"])
    _check_refused(source, [["t0", "t1"]], "LINE_PARTIAL_RUN")
    outcome, = _solved(_marked(source, ["t0", "t1"])).line_outcomes
    assert len(outcome.source_edge_ids) == len(outcome.run_ids) == 1
    assert _reasons(_solved(_marked(source, ["t0", "t1", "t2", "t3"]))) == [""]


def test_a_face_without_a_normal_beside_the_path_is_no_corner_of_it():
    # A triangle with no area stands between the two panels on the first edge of the wave. The dihedral over that edge
    # is not known, and a turn that is not known does not end the path.
    top = [(0., 2.), (1., 2.1), (2., 1.95), (3., 2.05), (4., 2.)]
    points = {**_row("t", top), "m": (.5, 2.05), "a": (0., 0.), "b": (4., 0.), "c": (4., 4.), "d": (0., 4.)}
    tops = [f"t{i}" for i in range(5)]
    source = _marked(_panels(points, ["a", "b", *tops[::-1]], ["t0", "t1", "m"], ["t0", "m", *tops[1:], "c", "d"],
                             seams=[*pairwise(tops)]), tops)
    relations = _planned(source).relations
    pairs = [pair for node in relations.run_endpoint_junctions for pair in relations.line_lattice.node_relations[node.id]
             if pair.angle is None]
    assert len(pairs) == 2 and {pair.kind for pair in pairs} == {LatticeRelationKind.SAME_CHAIN}
    result = _solved(source)
    assert [(outcome.reason, len(outcome.source_edge_ids)) for outcome in result.line_outcomes] == [("", 4)] * 2


def test_a_path_that_forks_is_refused():
    # The joint leaves the top at 34 degrees, so the top of the left wall goes on into both.
    points = {"a": (0., 0.), "b": (6., 0.), "c": (7., 0.), "t0": (0., 2.), "t1": (3., 2.), "t2": (7., 2.)}
    source = _panels(points, ["a", "b", "t1", "t0"], ["b", "c", "t2", "t1"], seams=[("b", "t1")])
    base, result = (_solved(mesh) for mesh in (source, _marked(source, ["t0", "t1", "t2"], ["t1", "b"])))
    refused = [outcome for outcome in result.line_outcomes if outcome.reason]
    assert _reasons(result) == ["", "LINE_BRANCHES"] and len(refused[0].source_edge_ids) == 3
    assert result.vertices == base.vertices and base.vertices  # the other side of the joint is a line, and was one


def _storeys(foot=3.):
    """Six walls of one plane, three under three, with a wavy seam between the storeys: m0 to m18, a joint every 3 m.
    The first joint stands at foot below and above, so it can have a bend at the seam."""
    corners = [(3. * k, z) for k, z in enumerate((2., 2.3, 1.8, 2.1))]
    seam = [corners[0], *(at for pair in pairwise(corners) for at in (*_wave(*pair, 6), pair[1]))]
    across = 0., foot, 6., 9.
    points = {**_row("m", seam), **_row("a", [(x, 0.) for x in across]), **_row("z", [(x, 4.) for x in across])}
    path, faces = [f"m{i}" for i in range(19)], []
    for k in range(3):
        part = path[6 * k:6 * k + 7]
        faces += [[f"a{k}", f"a{k + 1}", *part[::-1]], [*part, f"z{k + 1}", f"z{k}"]]
    joints = [("a1", "m6"), ("a2", "m12"), ("z1", "m6"), ("z2", "m12")]
    return _panels(points, *faces, seams=[*pairwise(path), *joints]), path


def _laid(source, paths, *cut):
    """The outcomes of the marked paths and the places of the corners of the seam, on the records of the solve with
    the seams through these edges cut under the lines. In the order of the directives and in the reverse one."""
    plan, base = _planned(_marked(source, *paths)), _solved(source)
    cuts = {chain.id for chain in plan.context.topology_snapshot.chains.values()
            if any({*source.edges[edge].vertex_ids} == {*pair} for edge in chain.source_edge_ids for pair in cut)}
    assert len(cuts) == len(cut) and cuts <= base.stitched_chain_ids and len(base.assembly.islands) == 1
    evidence = {e.id: e for e in plan.relations.patch_chain_directional_evidence}
    lines, results = plan.context.filter_snapshot.lines, []
    for order in (lines, lines[::-1]):
        (skeleton,), outcomes = lay_lines(
            base.skeletons, order, plan.relations, evidence, base.stitched_chain_ids - cuts, plan.context.geometry_facts)
        at = _ends(skeleton, evidence)
        results.append((sorted((o.reason, len(o.source_edge_ids)) for o in outcomes), [at[v] for v in ("m0", "m6", "m12", "m18")]))
    assert results[0] == results[1]
    return results[0]


def test_the_two_sides_of_a_seam_may_go_on_over_different_corners():
    source, path = _storeys()
    # Cut below, the paths there are parts of the one above, and lie on its line.
    for cut, below in (([("a2", "m12")], [("", 6), ("", 12)]), ([("a1", "m6"), ("a2", "m12")], [("", 6)] * 3)):
        outcomes, places = _laid(source, [path], *cut)
        assert outcomes == [*below, ("", 18)]
        assert [z for _, z in places] == pytest.approx([2., 2. + .1 / 3., 2. + .2 / 3., 2.1])
    # Cut once below and once above, two paths share the middle and leave it for different ends: no line has both.
    outcomes, places = _laid(source, [path], ("a2", "m12"), ("z1", "m6"))
    assert outcomes == [("", 6)] * 2 + [("LINE_BRANCHES", 12)] * 2
    assert [z for _, z in places] == pytest.approx([2., 2.3, 1.8, 2.1])
    # The first joint is marked too, and goes on over the seam on its left side alone: that one is its line.
    source, path = _storeys(2.8)
    outcomes, places = _laid(source, [path, ["a1", "m6", "z1"]], ("m6", "m7"))
    assert outcomes == [("", 1), ("", 1), ("", 2), ("", 18), ("", 18)]
    assert [x for x, _ in places] == pytest.approx([0., 2.8, 6., 9.])
    assert [z for _, z in places] == pytest.approx([2. + .1 * x / 9. for x in (0., 2.8, 6., 9.)])
    # Cut on both its sides, it ends at the joint above it, and the two lean apart: the seam would turn one of the two lines.
    outcomes, places = _laid(source, [path, ["a1", "m6", "z1"]], ("m5", "m6"), ("m6", "m7"))
    assert outcomes == [("", 1)] * 4 + [("LINE_SIDE_BENDS", 18)] * 2
    assert [x for at in places for x in at] == pytest.approx([0., 2., 3., 2.3, 6., 1.8, 9., 2.1])


# ------------------------------------------------------------------------------------------ the records


def test_the_rows_of_a_moved_node_go_and_the_others_stay():
    # A lintel on two legs, beside a wing. Two rows tie the inner edges to the lintel; one hangs on the joint.
    points = {"a": (0., 0., 0.), "b": (1., -.00009, 0.), "c": (3., 0., 0.), "d": (4., 0., 0.), "e": (0., 2., 0.),
              "f": (1., 2., 0.), "g": (3., 2., 0.), "h": (4., 2., 0.), "i": (0., 3., 0.), "j": (4., 3., 0.),
              "k": (-1., -3., 0.), "l": (-1., 3.2, 0.), "m": (0., -3., 0.)}
    faces = {"bridge": tuple("efghji"), "left": tuple("abfe"), "right": tuple("cdhg"), "side": tuple("kmaeil")}
    source = _sheet("lintel", points, faces, (("a", "e"), ("e", "i")))
    base, result = _solved(source), _solved(_marked(source, "lij"))
    before, after = ({row for island in solved.constraints for row in island.rows_a + island.rows_b} for solved in (base, result))
    joint, = {run.end.node_id for island in base.constraints for run in island.runs if run.end.source_vertex_id == "i"}
    hung = {row for row in before if joint in dict(row.left + row.right)}
    assert _reasons(result) == [""] and _at(result, "i") != _at(base, "i")
    assert len(before) == 2 and len(hung) == 1 and after == before - hung


def test_a_run_of_the_solve_does_not_lose_an_end_that_has_no_place():
    # Two walls, a panel over the right one, and a triangle that touches their joint t8 with its upright side.
    top = [(0., 2.), *_wave((0., 2.), (4., 2.1), 8), (4., 2.1), *_wave((4., 2.1), (8., 2.), 8), (8., 2.)]
    points = {**_row("t", top), "a": (0., 0.), "b": (4., 0.), "c": (8., 0.), "d": (8., 3.5), "p": (5., 3.5), "q": (4., 3.5)}
    tops = [f"t{i}" for i in range(17)]
    source = _panels(points, ["a", "b", *tops[8::-1]], ["b", "c", *tops[:7:-1]], [*tops[8:], "d", "p"], ["t8", "p", "q"],
                     seams=[("b", "t8"), *pairwise(tops[8:]), ("t8", "p")])
    plan = _planned(_marked(source, tops))
    skeleton, = _solved(source).skeletons
    evidence = {e.id: e for e in plan.relations.patch_chain_directional_evidence}
    nodes = {e.start_source_vertex_id: skeleton.node_by_run_end[e.id, "START"] for e in evidence.values()}

    def laid(*open_nodes):
        """On the records of the solve without a frame and without the height of these vertices."""
        kept = {node: at for node, at in skeleton.axis_b.coordinate_by_node.items() if node not in {nodes[v] for v in open_nodes}}
        without = replace(skeleton, frame_coordinates={}, axis_b=replace(skeleton.axis_b, coordinate_by_node=kept))
        (after,), outcomes = lay_lines([without], plan.context.filter_snapshot.lines, plan.relations, evidence,
                                       plan.topology.stitched_chain_ids, plan.context.geometry_facts)
        return {len(o.source_edge_ids): o.reason for o in outcomes}, after.axis_b.coordinate_by_node, kept

    reasons, heights, _ = laid("t8")
    assert reasons == {16: "", 8: "LINE_END_FREE"} and heights[nodes["t8"]] == pytest.approx(2.)
    reasons, heights, kept = laid("t8", "q")
    assert reasons == {16: "LINE_SIDE_FREE", 8: "LINE_END_FREE"} and heights == kept


def test_a_sewn_seam_may_end_its_runs_elsewhere_on_its_other_side():
    """A steep wave between two walls and a marked strip a metre wide: along the wall it is many runs, along the strip one."""
    points = {f"{letter}{c}": (.4 * c, out, z or top) for c, top in enumerate((2., 1.5, 2.4, 2., 1.6, 2.))
              for letter, out, z in (("a", 0., 1.e-9), ("l", 0., 0.), ("m", 1., 0.), ("s", 1., 5.))}
    faces = [(f"{a}{c}", f"{a}{c + 1}", f"{b}{c + 1}", f"{b}{c}") for a, b in ("al", "lm", "ms") for c in range(5)]
    rails = [[f"{letter}{c}" for c in range(6)] for letter in "lm"]
    source = _marked(_mesh("steep", points, faces, tuple(pair for rail in rails for pair in pairwise(rail)),
                           {i: MEDIUM if 5 <= i < 10 else STRONG for i in range(15)}), *rails)
    runs = {}
    for e in _planned(source).relations.patch_chain_directional_evidence:
        runs.setdefault(e.parent_chain_id, {}).setdefault(e.patch_chain_id, set()).add(frozenset(e.source_edge_ids))
    result = _solved(source)
    assert any(len({*map(frozenset, sides.values())}) == 2 for chain, sides in runs.items() if chain in result.stitched_chain_ids)
    places = {}
    for site in result.vertices:
        places.setdefault(site.source_vertex_id, []).append(site.uv)
    sewn, = (rail for rail in rails if all({*rail[c:c + 2]} != {*source.edges[edge].vertex_ids} for c in range(5) for edge in result.uv_cut_source_edge_ids))
    assert all(place == pytest.approx(places[vertex][0], abs=1.e-9) for vertex in sewn for place in places[vertex])


def _without(skeleton, evidence, vertex):
    """The solve as if it had no rigid frame and no place for this vertex, and the node of the vertex."""
    node, = {skeleton.node_by_run_end[e.id, "START"] for e in evidence.values() if e.start_source_vertex_id == vertex}
    axes = [replace(axis, coordinate_by_node={key: at for key, at in axis.coordinate_by_node.items() if key != node})
            for axis in (skeleton.axis_a, skeleton.axis_b)]
    assert node in skeleton.axis_a.coordinate_by_node and node in skeleton.axis_b.coordinate_by_node
    return replace(skeleton, frame_coordinates={}, axis_a=axes[0], axis_b=axes[1]), node


def test_an_open_end_of_a_run_of_the_solve_away_from_the_line_refuses_nothing():
    # A plinth under the wall: its corner e has no place, and neither its side nor its foot meets the line.
    top = [(0., 2.), *_wave((0., 2.), (4., 2.1), 8), (4., 2.1)]
    tops = [f"t{i}" for i in range(9)]
    source = _panels({**_row("t", top), "a": (0., 0.), "b": (4., 0.), "e": (0., -1.), "f": (4., -1.)},
                     ["a", "b", *tops[::-1]], ["e", "f", "b", "a"], seams=[("a", "b")])
    plan = _planned(_marked(source, tops))
    evidence = {e.id: e for e in plan.relations.patch_chain_directional_evidence}
    without, node = _without(*_solved(source).skeletons, evidence, "e")
    (after,), outcomes = lay_lines(
        [without], plan.context.filter_snapshot.lines, plan.relations, evidence, plan.topology.stitched_chain_ids, plan.context.geometry_facts)
    assert [o.reason for o in outcomes] == [""] and "e" not in _ends(after, evidence)
    assert {"a", "b", "f"} <= _ends(without, evidence).keys() < _ends(after, evidence).keys()


def test_two_lines_give_the_place_of_a_node_that_has_none():
    # The joint is marked with the seam, and the solve does not say where they cross: only the ends of both are known.
    source, path = _storeys()
    plan = _planned(_marked(source, path, ["a1", "m6", "z1"]))
    evidence = {e.id: e for e in plan.relations.patch_chain_directional_evidence}
    without, _ = _without(*_solved(source).skeletons, evidence, "m6")
    (after,), outcomes = lay_lines(
        [without], plan.context.filter_snapshot.lines, plan.relations, evidence, plan.topology.stitched_chain_ids, plan.context.geometry_facts)
    assert len(outcomes) == 4 and {o.reason for o in outcomes} == {""} and "m6" not in _ends(without, evidence)
    assert _ends(after, evidence)["m6"] == pytest.approx((3., 2. + .1 / 3.), abs=RESIDUAL_TOLERANCE)


def test_a_wavy_side_of_a_wall_that_is_not_beside_the_line_is_asked_nothing():
    # Three walls, and the line over the first one. The top of the third has vertices inside and no place, and the line moves nothing there.
    source, tops, _ = _three()
    base, result = _solved(source), _solved(_marked(source, tops[0]))
    far = {vertex for vertex in tops[2][1:-1]}
    before, after = ([(run.run_id, run.kind, run.released_kind, len(run.source_edge_ids)) for quilt in solved.constraints for run in quilt.runs
                      if far & {run.start.source_vertex_id, run.end.source_vertex_id}] for solved in (base, result))
    assert _reasons(result) == [""] and before == after and len(base.assembly.islands) == 1
    assert {kind for _, kind, _, _ in after} == {"FREE"} and max(count for *_, count in after) > 1


def test_the_far_bank_of_a_cut_seam_is_no_line_and_keeps_its_shape():
    # One wall over two. The line is laid on the two; the right half of the seam is cut, and there the upper wall has its own corner.
    top = [(x, 2. + d) for x, d in enumerate((0., .03, .04, .03, 0., .03, .04, .03, 0.))]
    tops = [f"t{i}" for i in range(9)]
    points = {**_row("t", top), "a": (0., 0.), "b": (4., 0.), "c": (8., 0.), "y": (0., 4.), "z": (8., 4.)}
    source = _panels(points, ["a", "b", *tops[4::-1]], ["b", "c", *tops[:3:-1]], [*tops, "z", "y"], seams=[*pairwise(tops), ("b", "t4")])
    plan, (skeleton,) = _planned(_marked(source, tops)), _solved(source).skeletons
    runs = {e.id: e for e in plan.relations.patch_chain_directional_evidence}
    upper, = {e.patch_id for e in runs.values() if e.start_source_vertex_id == "z"}
    bank, = (e for e in runs.values() if e.patch_id == upper and "t8" == e.end_source_vertex_id)
    ends = {(run, role): "apart" if runs[run].patch_id == upper and "t8" == getattr(runs[run], f"{role.lower()}_source_vertex_id") else node
            for (run, role), node in skeleton.node_by_run_end.items()}
    corner = skeleton.node_by_run_end[bank.id, "END"]
    axes = [replace(axis, coordinate_by_node={**axis.coordinate_by_node, "apart": axis.coordinate_by_node[corner] + by},
                    component_by_node={**axis.component_by_node, "apart": axis.component_by_node[corner]})
            for axis, by in ((skeleton.axis_a, 0.), (skeleton.axis_b, .5))]
    lower = [line for line in plan.context.filter_snapshot.lines if line.patch_chain_id not in {e.patch_chain_id for e in runs.values() if e.patch_id == upper}]
    (after,), outcomes = lay_lines(
        [replace(skeleton, node_by_run_end=ends, axis_a=axes[0], axis_b=axes[1])], lower, plan.relations, runs,
        plan.topology.stitched_chain_ids - {bank.parent_chain_id}, plan.context.geometry_facts)
    assert [(o.reason, len(o.source_edge_ids)) for o in outcomes] == [("", 8)] and len(bank.source_edge_ids) == 4
    assert after.released_kind_by_run[bank.id] == "FREE" and [*map(abs, after.bridge_vector_by_run[bank.id])] == pytest.approx([4., .5])


def test_the_record_of_a_run_on_the_line_is_that_of_its_new_ends():
    # The two tops climb to their joint by 4 mm: neither is level, and on the line both are.
    points = {"a": (0., 0.), "b": (4., 0.), "c": (8., 0.), "t0": (0., 2.), "t1": (4., 2.00390625), "t2": (8., 2.)}
    source = _panels(points, ["a", "b", "t1", "t0"], ["b", "c", "t2", "t1"], seams=[("b", "t1")])
    base, result = _solved(source), _solved(_marked(source, ["t0", "t1", "t2"]))
    (before,), (after,) = base.skeletons, result.skeletons
    assert _reasons(result) == [""] and sorted(v for _, v in before.bridge_vector_by_run.values()) == [-.00390625, .00390625]
    assert sorted(after.bridge_vector_by_run.values()) == [(-4., 0.)] * 2 and after.bridge_vector_by_run.keys() == before.bridge_vector_by_run.keys()
    runs = [run for quilt in result.constraints for run in quilt.runs]
    assert sorted(run.kind for run in runs) == ["BRIDGE"] * 2 + ["SHARED_A"] * 4 + ["SHARED_B"] * 2 and any(run.released_kind == "SHARED_A" for run in runs)
    # A run along an axis asks for a length along it, and for nothing across.
    assert all((run.delta_a if run.kind == "SHARED_A" else run.delta_b) is None for run in runs if run.kind != "BRIDGE")


def test_a_ring_of_two_runs_goes_on_once_at_each_of_its_corners():
    points = {"p": (0., 0.), "n": (2., -.06), "q": (4., 0.), "m": (2., .06)}
    source = _panels(points, ["p", "n", "q", "m"])
    result = _solved(_marked(source, ["p", "n", "q", "m", "p"]))
    assert [(o.reason, len(o.run_ids), len(o.source_edge_ids)) for o in result.line_outcomes] == [("LINE_CLOSED", 2, 4)]


def test_a_directive_for_a_side_outside_the_solve_and_a_slit_raise_nothing():
    source, tops, _ = _three()
    plan = _planned(_marked(source, *tops))
    evidence = {e.id: e for e in plan.relations.patch_chain_directional_evidence}
    lines = plan.context.filter_snapshot.lines
    known = plan.relations, evidence, plan.topology.stitched_chain_ids, plan.context.geometry_facts
    assert len(lines) == 3 and lay_lines([], lines, *known) == ([], ())
    skeletons = _solved(source).skeletons
    assert lay_lines(skeletons, lines, *known) == lay_lines(skeletons, (*lines, LineDirective("patch_chain:none", ("e0",))), *known)
    # A slit lists its edge once on each side: two paths, and nothing moves.
    source = make_quad_grid_with_inner_seam_source()
    base, result = (_solved(mesh, up=None) for mesh in (source, _word_on_all(source)))
    slit, = {o.source_edge_ids for o in result.line_outcomes if [p.source_edge_ids for p in result.line_outcomes].count(o.source_edge_ids) == 2}
    assert len(slit) == 1 and set(_reasons(result)) == {""} and result.vertices == base.vertices


@pytest.mark.parametrize("make", (_tube, _subdivided))
def test_the_strip_that_a_wall_cut_develops_names_every_side_with_the_word(make):
    """The ordinary solve tears both meshes at their curved walls (WALL_CUT_STITCH_REFUSED), so the word cannot ask for it."""
    cut = "chain:e_b0_t0"
    bare, marked = (_local(source) for source in (make(), _word_on_all(make())))
    lines = marked.filter_snapshot.lines
    assert lines and not bare.filter_snapshot.lines and run_skeleton_solve(marked).line_outcomes
    result, plain = (run_skeleton_solve(context, developable_cut=cut) for context in (marked, bare))
    assert [skeleton.frame for skeleton in result.skeletons] == ["DEVELOPED_STRIP"]
    assert result.vertices and result.constraints == plain.constraints and replace(result, line_outcomes=()) == plain
    island, = {skeleton.island_id for skeleton in result.skeletons}
    assert result.line_outcomes == tuple(LineOutcome(island, line.source_edge_ids, (), "LINE_DEVELOPED_STRIP", (), 0.) for line in lines)


def _word_on_all(source):
    return replace(source, marks=(*source.marks, *(SourceMark(SourceMarkKind.STRAIGHT, edge) for edge in source.edges)))


@pytest.mark.parametrize("make", (lambda: _three()[0], lambda: _leaning_wall()[0], lambda: _room_corner()[0],
                                  make_perforated_wall_source, make_capped_decagon_prism_odd_strips_source),
                         ids=("three walls", "leaning wall", "room", "perforated wall", "prism"))
def test_without_the_word_no_line_is_looked_for(make, monkeypatch):
    def never(*_):
        raise AssertionError("no edge carries the word")

    monkeypatch.setattr(pins, "lay_lines", never)
    source = make()
    for mode, rows in BUTTONS:
        result = _solved(source, mode, rows)
        assert result.vertices and result.line_outcomes == ()
        assert all(run.released_kind is None for island in result.constraints for run in island.runs)
    with pytest.raises(AssertionError, match="no edge carries the word"):
        _solved(_word_on_all(source))
