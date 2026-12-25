"""
Layer: tests

Rules:
- The corners at the seams of the user, the answer of pipeline/selection.py to the command that selects them.
- Every mesh is built here or lies in the repository; no number comes from a local scene.
- `_answers` holds for each of them that every edge of a seam of two patches answers, and answers once, and that a row
  is edges in a row.
- The bevels are bound by hand or by their marks: whether a bevel is found and bound is no question of this file.
- No production logic here.
"""

from collections import Counter, defaultdict
from dataclasses import replace
from math import atan, atan2, cos, degrees, hypot, pi, radians, sin, tan

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_1_topology.model import SelfSeamKind
from scaffold_core.layer_1_topology.queries import self_seam_kinds
from scaffold_core.layer_2_geometry.measures import cross, dot
from scaffold_core.layer_3_relations.model import DihedralKind, RunCornerKind
from scaffold_core.pipeline.bevel_binding import bevel_transitions, bind_bevels
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.pipeline.selection import NO_BEVELS, bevel_corners, bevel_turns, face_sides, seam_corners
from scaffold_core.tests.fixtures.bevel_patches import _mesh
from scaffold_core.tests.fixtures.non_manifold import make_three_quad_non_manifold_source
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source
from scaffold_core.tests.test_bevel_joins import _orders
from scaffold_core.tests.test_filter_switches import _corners, _thick_room
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.tests.test_layer_5_runtime import DATA
from scaffold_core.tests.test_names_decide_nothing import NAMES, named

OUTER, INNER, FLAT, UNKNOWN = (DihedralKind.CONVEX, DihedralKind.CONCAVE, DihedralKind.COPLANAR,
                               DihedralKind.UNDEFINED)
UPRIGHT, LEVEL, INCLINED = RunCornerKind.STRAIGHT, RunCornerKind.RIGHT, RunCornerKind.OTHER
BOX = {"000": (0., 0., 0.), "100": (1., 0., 0.), "110": (1., 1., 0.), "010": (0., 1., 0.),
       "001": (0., 0., 1.), "101": (1., 0., 1.), "111": (1., 1., 1.), "011": (0., 1., 1.)}
FACES = [("000", "010", "110", "100"), ("001", "101", "111", "011"), ("000", "100", "101", "001"),
         ("100", "110", "111", "101"), ("110", "010", "011", "111"), ("010", "000", "001", "011")]
INSIDE_OUT = [face[::-1] for face in FACES]
SCENE = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))  # a mesh that stands in the scene as it is


def _seams(faces):
    return tuple(sorted({tuple(sorted(pair)) for face in faces for pair in zip(face, face[1:] + face[:1])}))


def _cube(points=(), faces=FACES, seams=None):
    """A cube of six walls, a seam at each of its twelve edges."""
    return _mesh("cube", {**BOX, **dict(points)}, faces, _seams(faces) if seams is None else seams)


def _sheared(x=0., z=0.):
    """The cube with its upright edges, or the level ones along x, inclined by so many degrees."""
    return _cube({k: (a + c * tan(radians(x)), b, c + a * tan(radians(z))) for k, (a, b, c) in BOX.items()})


def _rim(first=0, count=8):
    """The sides of a window, each of two edges, between a wall and its reveal, its faces listed from `first`. Six pairs
    of faces from the third are a door: two sides and a lintel."""
    ring = ((1, 1), (2, 1), (3, 1), (3, 2), (3, 3), (2, 3), (1, 3), (1, 2))
    wall = ((0, 0), (2, 0), (4, 0), (4, 2), (4, 4), (2, 4), (0, 4), (0, 2))
    points = {f"{row}{i}": (float(x), y, float(z)) for i in range(8)
              for row, y, (x, z) in (("r", 0., ring[i]), ("i", .5, ring[i]), ("w", 0., wall[i]))}
    pairs = [(i % 8, (i + 1) % 8) for i in range(first, first + count)]
    faces = [(f"r{i}", f"w{i}", f"w{j}", f"r{j}") for i, j in pairs]
    faces += [(f"r{j}", f"i{j}", f"i{i}", f"r{i}") for i, j in pairs]
    return _mesh("rim", points, faces, tuple((f"r{i}", f"r{j}") for i, j in pairs))


def _read(source):
    return run_pass_1_relations(run_pass_0(source))


def _answers(source, to_scene=SCENE, bound=None):
    """The rows of the rule as (fold, lean, source edges); `bound` is a reading of the mesh and the bevels bound on it."""
    context, binding = bound or (_read(source), NO_BEVELS)
    edges = {seam.chain_id: [s.source_edge_id for s in context.geometry_facts.chain_facts[seam.chain_id].segments]
             for seam in context.relation_snapshot.patch_adjacencies.values()}
    rows = [(fold, lean, tuple(edges[seam.chain_id][i] for i in row))
            for fold, lean, seam, row in seam_corners(context, to_scene, binding)]
    assert Counter(e for *_, row in rows for e in row) == Counter(e for chain in edges.values() for e in chain)
    assert all((b - a) % len(edges[seam.chain_id]) == 1 for *_, seam, row in seam_corners(context, to_scene, binding)
               for a, b in zip(row, row[1:]))
    return rows


def _count(source, to_scene=SCENE):
    return Counter((fold, lean) for fold, lean, _ in _answers(source, to_scene))


def _artist():
    return load_source_snapshot(DATA / "artist_walls_007.json")


# --------------------------------------------------------------------------- what is a corner


def test_a_cube_has_outer_corners_and_the_same_cube_inside_out_inner_ones():
    assert _count(_cube()) == {(OUTER, UPRIGHT): 4, (OUTER, LEVEL): 8}
    assert _count(_cube(faces=INSIDE_OUT)) == {(INNER, UPRIGHT): 4, (INNER, LEVEL): 8}


@pytest.mark.parametrize("source,edges,corners", (
    (_thick_room(), (6, 6), {(OUTER, UPRIGHT): 6, (INNER, UPRIGHT): 6, (OUTER, LEVEL): 24}),
    (_artist(), (12, 25), {(OUTER, UPRIGHT): 24, (INNER, UPRIGHT): 12, (OUTER, LEVEL): 24, (INNER, LEVEL): 24}),
), ids=("a room with thick walls", "a house of the artist"))
def test_the_upright_corners_are_the_folds_read_off_the_places(source, edges, corners):
    inner, outer = _corners(source)
    assert (len(inner), len(outer)) == edges
    found = {kind: {e for fold, lean, row in _answers(source) if (fold, lean) == (kind, UPRIGHT) for e in row}
             for kind in (INNER, OUTER)}
    assert found == {INNER: inner, OUTER: outer}
    assert _count(source) == corners


def test_every_edge_of_a_seam_answers_for_itself():
    # One seam of two patches, level all along: its first edge is an outer corner, its second an inner one.
    points = {f"{row}{x}": (float(x), y, z) for x in range(3)
              for row, y, z in (("a", -1., 0.), ("s", 0., 0.), ("b", 1., x - 1.))}
    faces = [(f"{p}{x}", f"{p}{x + 1}", f"{q}{x + 1}", f"{q}{x}") for p, q in ("as", "sb") for x in (0, 1)]
    source = _mesh("turning", points, faces, (("s0", "s1"), ("s1", "s2")))
    assert len(_read(source).relation_snapshot.patch_adjacencies) == 1
    assert _count(source) == {(OUTER, LEVEL): 1, (INNER, LEVEL): 1}


def test_a_closed_seam_has_the_same_sides_wherever_its_chain_starts():
    starts = set()
    for first in range(3):
        chain, = (_read(_rim(first)).geometry_facts.chain_facts[seam.chain_id]
                  for seam in _read(_rim(first)).relation_snapshot.patch_adjacencies.values())
        starts.add(chain.source_vertex_run[0] in ("r0", "r2", "r4", "r6"))
        sides = {(fold, lean, frozenset(row)) for fold, lean, row in _answers(_rim(first))}
        assert sorted((lean.value, len(row)) for _, lean, row in sides) == [("RIGHT", 2)] * 2 + [("STRAIGHT", 2)] * 2
        assert {fold for fold, *_ in sides} == {OUTER}
    assert starts == {True, False}  # at a corner of the window and in the middle of a side


def test_the_two_sides_of_a_door_stay_apart():
    # Open below: the first and the last side answer alike and are two corners.
    assert [(lean, len(row)) for _, lean, row in _answers(_rim(2, 6))] == [(UPRIGHT, 2), (LEVEL, 2), (UPRIGHT, 2)]


# --------------------------------------------------------------------------- the two borders of the directions


@pytest.mark.parametrize("degrees,upright,level", ((5.6, UPRIGHT, LEVEL), (5.8, INCLINED, INCLINED)))
def test_an_edge_is_upright_or_level_within_the_angle_of_the_core(degrees, upright, level):
    assert _count(_sheared(x=degrees)) == {(OUTER, upright): 4, (OUTER, LEVEL): 8}
    assert _count(_sheared(z=degrees)) == Counter([(OUTER, UPRIGHT), (OUTER, LEVEL), (OUTER, level)] * 4)


@pytest.mark.parametrize("stretch", (.1, 3., -3.))
@pytest.mark.parametrize("angle,upright", ((5.6, UPRIGHT), (5.8, INCLINED)))
def test_a_stretched_object_answers_as_it_stands_in_the_scene(stretch, angle, upright):
    # Its walls lean by this angle there, in the space of the mesh by more or by less. Its folds are those of the mesh.
    walls = _sheared(x=degrees(atan(abs(stretch) * tan(radians(angle)))))
    assert _count(walls, (*SCENE[:2], (0., 0., stretch))) == {(OUTER, upright): 4, (OUTER, LEVEL): 8}


# --------------------------------------------------------------------------- what is not measured, what is no corner


def test_a_seam_with_a_wall_turned_over_or_an_edge_without_length_is_named_and_not_left_out():
    over = [f[::-1] if i == 2 else f for i, f in enumerate(FACES)]
    rest = {(OUTER, UPRIGHT): 2, (OUTER, LEVEL): 6}
    assert _count(_cube(faces=over)) == {(UNKNOWN, UPRIGHT): 2, (UNKNOWN, LEVEL): 2, **rest}
    point = _count(_cube({"111": BOX["110"]}))
    assert point[UNKNOWN, None] == 1 and sum(point.values()) == 12
    assert point[OUTER, UPRIGHT] == 3 and not any(lean is None for fold, lean in point if fold is not UNKNOWN)


def test_a_flat_seam_is_no_corner():
    grid = make_quad_grid_source(2, 1)
    seam, = (e for e in grid.edges.values() if set(e.vertex_ids) == {"v1_0", "v1_1"})
    assert _count(replace(grid, marks=(SourceMark(SourceMarkKind.SEAM, seam.id),))) == {(FLAT, LEVEL): 1}


def test_a_border_the_program_laid_around_a_bevel_is_no_corner():
    cube = _cube()
    laid = replace(cube, marks=tuple(SourceMark(SourceMarkKind.USER, m.target_id, "CFTUV_BEVEL") if i < 3 else m
                                     for i, m in enumerate(cube.marks)))
    assert len(_read(laid).topology_snapshot.patches) == 6
    known = {(*answer, e) for *answer, row in _answers(cube) for e in row}
    assert {(*answer, e) for *answer, row in _answers(laid) for e in row} == {
        (None, None, e) if e in {m.target_id for m in cube.marks[:3]} else (fold, lean, e) for fold, lean, e in known}


def _tube(caps):
    """The walls of the cube with one upright seam, one patch with itself, and the two caps on request."""
    level = {e for e in _seams(FACES) if e[0][2] == e[1][2]} if caps else ()
    return _cube(faces=FACES if caps else FACES[2:], seams=(("000", "001"), *level))


def _slit():
    grid = make_quad_grid_source(3, 3)
    seams = [e.id for e in grid.edges.values() if set(e.vertex_ids) in ({"v1_1", "v2_1"}, {"v1_2", "v1_1"})]
    return replace(grid, marks=tuple(SourceMark(SourceMarkKind.SEAM, e) for e in seams))


@pytest.mark.parametrize("source,kinds", (
    (_cube(seams=()), []), (make_quad_grid_source(), []), (make_three_quad_non_manifold_source(), []),
    (_tube(caps=False), [SelfSeamKind.TWO_SIDES]), (_slit(), [SelfSeamKind.SLIT]),
), ids=("no seams", "a border", "three faces on an edge", "a seam of one patch", "a slit"))
def test_a_mesh_without_a_seam_of_two_patches_has_no_corner(source, kinds):
    assert list(self_seam_kinds(_read(source).topology_snapshot).values()) == kinds
    assert _answers(source) == []


def test_the_other_seams_beside_them_still_answer():
    # The rim of a cap is one seam and level all around: one row of four edges, though it turns in plan.
    assert [(fold, lean, len(row)) for fold, lean, row in _answers(_tube(caps=True))] == [(OUTER, LEVEL, 4)] * 2
    fin = {"f0": (-1., -1., 0.), "f1": (-1., -1., 1.)}
    beside = _count(_cube(fin, [*FACES, ("000", "001", "f1", "f0")], _seams(FACES)))
    assert beside == {(OUTER, UPRIGHT): 3, (OUTER, LEVEL): 8}


# --------------------------------------------------------------------------- the corner through a bevel


def _bound(context):
    """The bevels of the mesh, bound by the marks its Bevel modifier left (rule A of DD-54)."""
    patches = context.topology_snapshot.patches
    owner = {f: p.id for p in patches.values() for f in p.source_face_ids}
    records = defaultdict(list)
    for record in run_pass_2_features(context).feature_snapshot.bevels:
        records[record.kind.value].append(record)
    strips, nodes = records["BEVEL_STRIP"], [r.patch_id for r in records["BEVEL_JUNCTION"]]
    readings = {r.patch_id: r.readings for r in context.relation_snapshot.patch_quad_ladder_relations}
    rails, contacts = [], []
    for i, strip in enumerate(strips):
        reading = readings[strip.patch_id][strip.reading_index]
        ends = reading.end_a_source_edge_ids, reading.end_b_source_edge_ids
        rails.append(("RING" if reading.is_closed else "OPEN", reading.rail_a_source_edge_ids,
                      reading.rail_b_source_edge_ids, *ends))
        contacts += [(i, j, end) for end in ends for j, node in enumerate(nodes)
                     if any(set(end) & set(face.edge_ids) for f, face in context.source_snapshot.faces.items() if owner[f] == node)]
    return bind_bevels(context, rails=tuple(rails), contacts=tuple(contacts),
                       strips=tuple(frozenset(patches[s.patch_id].source_face_ids) for s in strips),
                       junctions=tuple(frozenset(patches[p].source_face_ids) for p in nodes))


def _beveled(name):
    return load_source_snapshot(DATA / f"bevel_cases/{name}.capture.json")


def _inside_out(source):
    faces = {k: replace(f, vertex_ids=f.vertex_ids[::-1], edge_ids=f.edge_ids[-2::-1] + f.edge_ids[-1:],
                        triangles=tuple(t[::-1] for t in f.triangles)) for k, f in source.faces.items()}
    return replace(source, faces=faces)


@pytest.mark.parametrize("name,strips,upright,level,sharp", (
    ("a_cube_s1", 12, 4, 8, {}), ("a_cube_s3", 12, 4, 8, {}),
    ("b_ring_s1", 1, 2, 2, {(OUTER, UPRIGHT): 6, (OUTER, LEVEL): 10, (INNER, LEVEL): 4}),
    ("f_rect_inarc", 4, 2, 2, {(OUTER, UPRIGHT): 6, (OUTER, LEVEL): 10, (INNER, INCLINED): 4}),
))
@pytest.mark.parametrize("fold,other", ((OUTER, INNER), (INNER, OUTER)), ids=("outside", "inside out"))
def test_a_corner_with_a_bevel_is_one_corner_and_its_two_seams_are_none(name, strips, upright, level, sharp, fold, other):
    source = _beveled(name) if fold is OUTER else _inside_out(_beveled(name))
    context = _read(source)
    binding = _bound(context)
    rows = bevel_corners(context, SCENE, binding)
    assert len(binding.strips) == strips
    assert Counter(row[:2] for row in rows) == {(fold, UPRIGHT): upright, (fold, LEVEL): level}
    # Read off the places: the faces of an upright corner stand between two walls that both stand, and are no taller row.
    places = {k: v.position for k, v in source.vertices.items()}
    for _, lean, strip, faces in rows:
        points = [places[v] for f in faces for v in source.faces[f].vertex_ids]
        high, wide = (max(p[i] for p in points) - min(p[i] for p in points) for i in (2, 0))
        assert (high > wide) == (lean is UPRIGHT)
    shown = [f for *_, faces in rows for f in faces]
    assert sorted(shown) == sorted(f for s in binding.strips for f in s.patch.source_face_ids)
    seams = Counter((f, lean) for f, lean, _ in _answers(source, bound=(context, binding)) if f)
    assert seams == {(fold if f is OUTER else other, lean): n for (f, lean), n in sharp.items()}
    assert sum(_count(source).values()) > sum(seams.values()) + len(rows)


def _post(profile, faces=None, heights=(0., 1., 2.), at=lambda x, y, z: (x, y, z), turn=1):
    """A corner drawn in plan by `profile` and stood up: a wall, a bevel, a wall, a seam on each side of the bevel. `faces`
    makes the faces of one quad of the bevel."""
    faces, last = faces or (lambda *quad: [quad]), len(profile) - 1
    rows = range(len(heights) - 1)
    points = {f"p{i}_{j}": at(x, y, z) for i, (x, y) in enumerate(profile) for j, z in enumerate(heights)}
    walls, bevel = [], []
    for j in rows:
        for i in range(last):
            quad = (f"p{i}_{j}", f"p{i + 1}_{j}", f"p{i + 1}_{j + 1}", f"p{i}_{j + 1}")
            (walls if i in (0, last - 1) else bevel).extend([quad] if i in (0, last - 1) else faces(*quad))
    rails = [[(f"p{i}_{j}", f"p{i}_{j + 1}") for j in rows] for i in (1, last - 1)]
    source = _mesh("post", points, [face[::turn] for face in bevel + walls], tuple(rails[0] + rails[1]))
    ends = [[(f"p{i}_{j}", f"p{i + 1}_{j}") for i in range(1, last - 1)] for j in (0, len(rows))]
    edges = {frozenset(e.vertex_ids): k for k, e in source.edges.items()}
    context = _read(source)
    sides = [tuple(edges[frozenset(pair)] for pair in side) for side in rails + ends]
    return context, bind_bevels(context, strips=(frozenset(f"f{i}" for i in range(len(bevel))),), junctions=(), contacts=(),
                                rails=(("OPEN", *sides),))


def _arc(turn, steps, first=0.):
    """A wall, a round of so many degrees in so many steps, and a wall."""
    points, x, y = [(-2., 0.), (0., 0.)], 0., 0.
    for i in range(steps):
        angle = radians(first + (turn - 2 * first) * (i + .5) / steps)
        x, y = x + cos(angle), y + sin(angle)
        points.append((x, y))
    return points + [(x + 2 * cos(radians(turn)), y + 2 * sin(radians(turn)))]


@pytest.mark.parametrize("profile,kind,degree", (
    ([(-2., 0.), (-1., 0.), (0., 0.), (1., 1.), (1., 3.)], OUTER, 90.),  # the bevel starts as a piece of its wall
    ([(-2., 0.), (-1., 0.), (0., -.2), (1., 1.), (1., 3.)], OUTER, 90.),  # and here with a bend the other way
    ([(-2., 0.), (0., 0.), (1., 1.), (3., 1.)], FLAT, 0.),  # a step: the two walls lie parallel, that is no corner
    (_arc(-60., 2), INNER, -60.), (_arc(180., 1), OUTER, 180.), (_arc(180., 3), OUTER, 180.), (_arc(-180., 2), INNER, -180.),
), ids=("a flat start", "a counter bend", "a step", "a hollow", "a thin wall", "a round end", "a round groove"))
def test_the_corner_is_the_turn_from_wall_to_wall_and_not_that_of_one_side(profile, kind, degree):
    for spin in range(0, 360, 24):  # half a turn keeps its side however the rounding falls
        c, s = cos(radians(spin)), sin(radians(spin))
        context, binding = _post(profile, at=lambda x, y, z: (c * x - s * y, s * x + c * y, z))
        (fold, lean, strip, faces), = bevel_corners(context, SCENE, binding)
        assert (fold, lean, len(faces)) == (kind, UPRIGHT, 2 * (len(profile) - 3))
        turns, = bevel_turns(context, bevel_transitions(context, binding))
        assert [degrees(turn) for turn, _ in turns] == pytest.approx([degree] * 2, abs=1e-3)


@pytest.mark.parametrize("lean,answer", ((9., UPRIGHT), (13., INCLINED)))
def test_a_bevel_that_widens_is_judged_midway_between_its_two_sides(lean, answer):
    context, binding = _post([(-2., 0.), (0., 0.), (1., 1.), (1., 3.)],
                             at=lambda x, y, z: (x + z * tan(radians(lean)) * (y > 0.), y, z))
    assert [row[:2] for row in bevel_corners(context, SCENE, binding)] == [(OUTER, answer)]


def _bent(x, y, z):
    """Upright below, bent over towards -x above 1: the upper half of the post lies level."""
    return (x, y, z) if z <= 1. else (x - (z - 1.) * 9., y, 1. + (z - 1.) * .01 + x * .1)


def _halves(a, b, c, d):
    return [(a, b, c), (a, c, d)]


def test_a_bevel_answers_by_its_columns_and_without_them_as_a_whole_or_not_at_all():
    chamfer = [(-2., 0.), (0., 0.), (1., 1.), (1., 3.)]
    context, binding = _post(chamfer, at=_bent)
    rows = [(fold, lean, faces) for fold, lean, _, faces in bevel_corners(context, SCENE, binding)]
    assert rows == [(OUTER, UPRIGHT, ("f0",)), (OUTER, LEVEL, ("f1",))]
    for at, answer in ((lambda *p: p, (OUTER, UPRIGHT)), (_bent, (UNKNOWN, None))):
        context, binding = _post(chamfer, _halves, at=at)
        assert [(*row[:2], len(row[3])) for row in bevel_corners(context, SCENE, binding)] == [(*answer, 4)]


def _window(first):
    """A wall, the bevel around its window and the reveal behind it, two pairs on each side, the faces listed from `first`."""
    rim = ((1, 1), (2, 1), (3, 1), (3, 2), (3, 3), (2, 3), (1, 3), (1, 2))
    rows = ("w", 0., 2.), ("a", 0., 1.), ("b", .2, .8), ("r", 1., .8)  # the name, the depth, how far from the middle
    points = {f"{row}{i}": (2 + (x - 2) * far, y, 2 + (z - 2) * far) for i, (x, z) in enumerate(rim) for row, y, far in rows}
    around = [(i % 8, (i + 1) % 8) for i in range(first, first + 8)]
    faces = [(f"{p}{i}", f"{p}{j}", f"{q}{j}", f"{q}{i}") for p, q in ("ab", "wa", "br") for i, j in around]
    source = _mesh("window", points, faces, tuple((f"{row}{i}", f"{row}{j}") for row in "ab" for i, j in around))
    edges = {frozenset(e.vertex_ids): k for k, e in source.edges.items()}
    context = _read(source)
    rails = [tuple(edges[frozenset((f"{row}{i}", f"{row}{j}"))] for i, j in around) for row in "ab"]
    return context, bind_bevels(context, strips=(frozenset(f"f{i}" for i in range(8)),), junctions=(), contacts=(),
                                rails=(("RING", *rails, (), ()),))


def test_a_ring_of_bevel_has_the_same_sides_wherever_it_starts():
    for first in range(8):
        context, binding = _window(first)
        rows = bevel_corners(context, SCENE, binding)
        assert Counter(row[:2] for row in rows) == {(OUTER, UPRIGHT): 2, (OUTER, LEVEL): 2}
        assert {frozenset((int(f[1:]) + first) % 8 for f in faces) for *_, faces in rows} == {
            frozenset(side) for side in ((0, 1), (2, 3), (4, 5), (6, 7))}


def test_a_bevel_without_two_walls_is_not_measured_and_its_seams_are_no_sharp_corners():
    cube = _beveled("a_cube_s1")
    high = max(v.position[2] for v in cube.vertices.values())
    walls = {k: f for k, f in cube.faces.items() if any(cube.vertices[v].position[2] < high for v in f.vertex_ids)}
    topless = replace(cube, faces=walls, selected_face_ids=tuple(walls))
    context = _read(topless)
    binding = _bound(context)
    assert Counter(row[:2] for row in bevel_corners(context, SCENE, binding)) == {
        (OUTER, UPRIGHT): 4, (OUTER, LEVEL): 4, (UNKNOWN, None): 4}
    assert {row[0] for row in _answers(topless, bound=(context, binding))} == {None}
    context, binding = _post([(-2., 0.), (0., 0.), (1., 1.), (1., 3.)])
    source = context.source_snapshot
    open_ = replace(source, faces={k: f for k, f in source.faces.items() if k not in ("f3", "f5")})
    open_ = replace(open_, selected_face_ids=tuple(open_.faces))
    context = _read(open_)
    strip, = binding.strips
    binding = bind_bevels(context, strips=(frozenset(("f0", "f1")),), junctions=(), contacts=(), rails=(
        ("OPEN", *(tuple(s.edge_id for s in side) for side in (strip.rail_a, strip.rail_b, strip.start, strip.end))),))
    assert [row[:2] + row[3:] for row in bevel_corners(context, SCENE, binding)] == [(UNKNOWN, None, ("f0", "f1"))]
    assert {(*row[:2], *row[2]) for row in _answers(open_, bound=(context, binding))} == {
        (None, None, *(s.edge_id for s in strip.rail_a[::-1]))}
    # A face the user calls a junction, with no strip at it, is a bevel that says nothing of a corner: its seams answer.
    alone = bind_bevels(context, strips=(), junctions=(frozenset(("f0", "f1")),), rails=(), contacts=())
    assert [row[:2] for row in _answers(open_, bound=(context, alone))] == [(OUTER, UPRIGHT)]


@pytest.mark.parametrize("laid", (False, True), ids=("a seam", "a border"))
def test_the_seam_at_the_free_end_of_a_bevel_answers_and_a_border_laid_there_does_not(laid):
    # A chamfered post under a roof: the seam of the roof goes on over the end of the bevel.
    chamfer = [(-2., 0.), (0., 0.), (1., 1.), (1., 3.)]
    source = _post(chamfer)[0].source_snapshot
    points = {k: v.position for k, v in source.vertices.items()}
    roofed = _mesh("roofed", points, [*(f.vertex_ids for f in source.faces.values()), ("p0_2", "p1_2", "p2_2", "p3_2")], (
        *((f"p{i}_{j}", f"p{i}_{j + 1}") for i in (1, 2) for j in (0, 1)), *((f"p{i}_2", f"p{i + 1}_2") for i in range(3))))
    edge = {tuple(sorted(e.vertex_ids)): k for k, e in roofed.edges.items()}
    end = edge["p1_2", "p2_2"]
    if laid:
        roofed = replace(roofed, marks=tuple(replace(m, kind=SourceMarkKind.USER) if m.target_id == end else m
                                             for m in roofed.marks))
    context = _read(roofed)
    binding = bind_bevels(context, strips=(frozenset(("f0", "f1")),), junctions=(), contacts=(), rails=(("OPEN",
        (edge["p1_0", "p1_1"], edge["p1_1", "p1_2"]), (edge["p2_0", "p2_1"], edge["p2_1", "p2_2"]),
        (edge["p1_0", "p2_0"],), (end,)),))
    assert [row[:2] for row in bevel_corners(context, SCENE, binding)] == [(OUTER, UPRIGHT)]
    assert {(*row[:2], *row[2]) for row in _answers(roofed, bound=(context, binding)) if row[0]} == {
        (OUTER, LEVEL, edge[f"p{i}_2", f"p{i + 1}_2"]) for i in range(3) if i != 1 or not laid}


# --------------------------------------------------------------------------- where a face looks

UP, DOWN, WALL = (UPRIGHT, True), (UPRIGHT, False), (LEVEL, None)
SLOPE_UP, SLOPE_DOWN, NOWHERE = (INCLINED, True), (INCLINED, False), (None, None)
MIRRORS = [tuple(tuple(-v if i == axis else v for v in row) for i, row in enumerate(SCENE)) for axis in range(3)]


def _looks(source, to_scene=SCENE, binding=None):
    """{face: (lean, up)}; every face that is no part of a bound bevel answers, and answers once."""
    context = _read(source)
    binding = binding(context) if binding else NO_BEVELS
    rows = face_sides(context, to_scene, binding)
    beveled = {f for strip in binding.strips for f in strip.patch.source_face_ids}
    beveled |= {f for patch in binding.joined_junctions for f in patch.source_face_ids}
    assert sorted(face for *_, face in rows) == sorted(source.faces.keys() - beveled)
    return {face: (lean, up) for lean, up, face in rows}


def test_a_face_looks_where_its_own_normal_shows():
    walls = dict.fromkeys(("f2", "f3", "f4", "f5"), WALL)
    assert _looks(_cube()) == {"f0": DOWN, "f1": UP, **walls}
    assert _looks(_cube(faces=INSIDE_OUT)) == {"f0": UP, "f1": DOWN, **walls}


@pytest.mark.parametrize("angle,floor,ceiling,left,right", (
    (5.6, UP, DOWN, WALL, WALL), (5.8, SLOPE_UP, SLOPE_DOWN, SLOPE_UP, SLOPE_DOWN)))
@pytest.mark.parametrize("stretch", (1., .1, 3.))
def test_a_slope_starts_at_the_angle_of_the_core_as_it_stands_in_the_scene(stretch, angle, floor, ceiling, left, right):
    scene = (*SCENE[:2], (0., 0., stretch))
    looks = _looks(_sheared(z=degrees(atan(tan(radians(angle)) / stretch))), scene)
    assert (looks["f1"], looks["f0"]) == (floor, ceiling) and all(looks[f"f{i}"] == WALL for i in range(2, 6))
    looks = _looks(_sheared(x=degrees(atan(tan(radians(angle)) * stretch))), scene)
    assert (looks["f5"], looks["f3"]) == (left, right) and (looks["f1"], looks["f0"]) == (UP, DOWN)


@pytest.mark.parametrize("scene", MIRRORS, ids="xyz")
def test_a_mirrored_object_looks_outside(scene):
    # The roof of the mesh is below in an object mirrored in z: there it looks down.
    looks, over = _looks(_sheared(x=30.), scene), scene is MIRRORS[2]
    assert looks == {"f0": UP if over else DOWN, "f1": DOWN if over else UP, "f2": WALL, "f4": WALL,
                     "f3": SLOPE_UP if over else SLOPE_DOWN, "f5": SLOPE_DOWN if over else SLOPE_UP}


def test_a_face_without_area_looks_nowhere():
    # A wall as low as its floor. The roof comes down to it.
    assert _looks(_cube({"001": BOX["000"], "101": BOX["100"]})) == {
        "f0": DOWN, "f1": SLOPE_UP, "f2": NOWHERE, "f3": WALL, "f4": WALL, "f5": WALL}


@pytest.mark.parametrize("scene", (SCENE, *MIRRORS, ((2., 0., 0.), (0., .3, 0.), (0., 0., 5.)),
                                   [turned(axis, 37.) for axis in SCENE]), ids=("as it is", *"xyz", "stretched", "turned"))
@pytest.mark.parametrize("source", (_artist(), _beveled("u_rounded_wall_noise_top")), ids=("house", "noise"))
def test_every_face_looks_as_its_corners_stand_in_the_scene(source, scene):
    """Read off the places of the corners in the scene, without the facts of the core."""
    side = 1 if dot(scene[0], cross(scene[1], scene[2])) > 0. else -1
    truth, places = {}, {k: [dot(row, v.position) for row in scene] for k, v in source.vertices.items()}
    for name, face in source.faces.items():
        x, y, z = (side * sum((places[a][i] - places[b][i]) * (places[a][j] + places[b][j])
                              for a, b in zip(face.vertex_ids, face.vertex_ids[1:] + face.vertex_ids[:1]))
                   for i, j in ((1, 2), (2, 0), (0, 1)))
        lean = degrees(atan2(hypot(x, y), abs(z)))
        truth[name] = (UPRIGHT, z > 0.) if lean < 5.7 else WALL if lean > 84.3 else (INCLINED, z > 0.)
    assert _looks(source, scene) == truth


def test_the_faces_of_a_bevel_are_a_part_of_its_corner_and_no_slopes():
    source = _beveled("a_cube_s3")
    assert Counter(_looks(source, binding=_bound).values()) == {UP: 1, DOWN: 1, WALL: 4}
    loose = Counter(_looks(source).values())
    assert loose[SLOPE_UP] > 20 and loose[SLOPE_DOWN] > 20
    # A junction with no strip at it is a part of no corner, a strip without two walls is one that is not measured.
    context, binding = _post([(-2., 0.), (0., 0.), (1., 1.), (1., 3.)])
    faces = tuple(s.patch.source_face_ids for s in binding.strips)
    alone = bind_bevels(context, strips=(), junctions=(frozenset(*faces),), rails=(), contacts=())
    assert _looks(context.source_snapshot, binding=lambda _: binding).keys() == {"f2", "f3", "f4", "f5"}
    assert _looks(context.source_snapshot, binding=lambda _: alone) == dict.fromkeys(("f0", "f1", "f2", "f3", "f4", "f5"), WALL)


# --------------------------------------------------------------------------- what decides nothing


@pytest.mark.parametrize("source", (_cube(), _cube(faces=INSIDE_OUT), _rim(1), _thick_room(), _artist()),
                         ids=("cube", "inside out", "rim", "room", "house"))
def test_names_order_and_place_decide_nothing(source):
    def corners(mesh, to_scene=SCENE):
        return {(fold, lean, frozenset(row)) for fold, lean, row in _answers(mesh, to_scene)}

    known = corners(source)
    assert len(known) >= 4
    assert all(corners(mesh) == known for mesh in _orders(source))
    assert corners(moved(source, 37., 40.), [turned(axis, 37.) for axis in SCENE]) == known
    places = {k: v.position for k, v in source.vertices.items()}
    spun = {k: (x * .8 - y * .6 + 40., x * .6 + y * .8 - 30., z) for k, (x, y, z) in places.items()}
    spun = {k: replace(v, position=spun[k]) for k, v in source.vertices.items()}
    assert corners(replace(source, vertices=spun)) == known
    answers = [(fold, lean, len(row)) for fold, lean, row in _answers(source)]
    assert all([(fold, lean, len(row)) for fold, lean, row in _answers(named(source, how))] == answers for how in NAMES)


@pytest.mark.parametrize("name", ("a_cube_s3", "b_ring_s1", "u_rounded_wall_noise_top"))
def test_names_order_and_place_decide_nothing_through_a_bevel(name):
    def corners(mesh, to_scene=SCENE):
        context = _read(mesh)
        return {(fold, lean, frozenset(faces)) for fold, lean, _, faces in bevel_corners(context, to_scene, _bound(context))}

    source = _beveled(name)
    known = corners(source)
    assert len(known) >= 4
    assert all(corners(mesh) == known for mesh in _orders(source))
    assert corners(moved(source, 37., 40.), [turned(axis, 37.) for axis in SCENE]) == known
    sizes = Counter((fold, lean, len(faces)) for fold, lean, faces in known)
    assert all(Counter((fold, lean, len(faces)) for fold, lean, faces in corners(named(source, how))) == sizes for how in NAMES)


@pytest.mark.parametrize("source,binding", ((_artist(), None), (_beveled("u_rounded_wall_noise_top"), _bound)),
                         ids=("house", "noise"))
def test_names_order_and_place_decide_nothing_of_a_face(source, binding):
    known = _looks(source, binding=binding)
    assert len(set(known.values())) >= 3
    assert all(_looks(mesh, binding=binding) == known for mesh in _orders(source))
    assert _looks(moved(source, 37., 40.), [turned(axis, 37.) for axis in SCENE], binding) == known
    answers = Counter(known.values())
    assert all(Counter(_looks(named(source, how), binding=binding).values()) == answers for how in NAMES)
