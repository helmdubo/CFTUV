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
from itertools import product
from math import asin, atan, atan2, cos, degrees, hypot, pi, radians, sin, sqrt, tan

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_1_topology.model import SelfSeamKind
from scaffold_core.layer_1_topology.queries import self_seam_kinds
from scaffold_core.layer_2_geometry.build import build_geometry_facts
from scaffold_core.layer_2_geometry.measures import cross, dot, normalize, scale, subtract
from scaffold_core.layer_3_relations.model import DihedralKind, RunCornerKind
from scaffold_core.pipeline.bevel_binding import bevel_transitions, bind_bevels
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.pipeline.selection import NO_BEVELS, bevel_corners, bevel_turns, face_sides, free_borders, seam_corners
from scaffold_core.pipeline.selection import opening_edges, patch_corners, reveals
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


def _tees():
    """A wall with a vertex in its top edge, where the roof ends: a triangle of three corners on a line closes the gap. The
    mesh as it is, there the triangle has no normal, and turned: there it has one, of the rounding alone. And its scene."""
    points = {"0": (0., 0., 0.), "1": (3., 0., 0.), "2": (3., 0., 2.7), "m": (1.1, 0., 2.7), "3": (0., 0., 2.7),
              "20": (3., 2., 2.7), "m0": (1.1, 2., 2.7), "30": (0., 2., 2.7)}
    faces = [("0", "1", "2", "3"), ("3", "2", "m"), ("3", "m", "m0", "30"), ("m", "2", "20", "m0")]
    tee = _mesh("tee", points, faces, _seams(faces))
    return [(moved(tee, turn), [turned(axis, turn) for axis in SCENE]) for turn in range(0, 90, 10)]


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
    for tee, scene in _tees():  # a face without area beside the wall and beside the two halves of the roof
        assert _count(tee, scene) == {(UNKNOWN, LEVEL): 3, (FLAT, LEVEL): 1}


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


@pytest.mark.parametrize("first", (0, 5), ids=("the bevel first", "the walls first"))
@pytest.mark.parametrize("rail", (1, 2), ids=("at the first wall", "at the last wall"))
def test_a_bevel_beside_a_face_without_area_is_not_measured_at_that_pair(rail, first):
    # The wall has a vertex more in its lower edge along the bevel: a triangle of three corners on a line closes the gap.
    profile = [(-2., 0.), (0., 0.), (1., 1.), (1., 3.)]
    source = _post(profile)[0].source_snapshot
    points = {k: v.position for k, v in source.vertices.items()} | {"m": (*profile[rail], .4)}
    faces = [f.vertex_ids for f in source.faces.values()]
    wall = next(face for face in faces[2:] if {f"p{rail}_0", f"p{rail}_1"} <= {*face})
    while wall[0][:2] != f"p{rail}" or wall[-1][:2] != f"p{rail}":
        wall = wall[1:] + wall[:1]  # it closes along the bevel
    walls = [face for face in faces[2:] if {*face} != {*wall}] + [(*wall, "m"), (wall[-1], wall[0], "m")]
    faces, bevel = walls[:first] + faces[:2] + walls[first:], (f"f{first}", f"f{first + 1}")
    laid = tuple((f"p{i}_{j}", f"p{i}_{j + 1}") for i in (1, 2) for j in (0, 1))
    for turn in range(0, 90, 10):
        gapped, scene = moved(_mesh("gapped", points, faces, laid), turn), [turned(axis, turn) for axis in SCENE]
        edge = {frozenset(e.vertex_ids): k for k, e in gapped.edges.items()}
        context = _read(gapped)
        binding = bind_bevels(context, strips=(frozenset(bevel),), junctions=(), contacts=(), rails=(("OPEN", *(
            tuple(edge[frozenset(pair)] for pair in side) for side in (
                laid[:2], laid[2:], (("p1_0", "p2_0"),), (("p1_2", "p2_2"),)))),))
        assert len(gapped.faces) == 7 and {row[:2] + row[3:] for row in bevel_corners(context, scene, binding)} == {
            (UNKNOWN, UPRIGHT, bevel[:1]), (OUTER, UPRIGHT, bevel[1:])}


def test_a_bevel_ends_inside_its_wall():
    # The wall goes on around the free end, without a seam: a side of the bevel and its end are one Chain.
    source = _post([(-2., 0.), (0., 0.), (1., 1.), (1., 3.)])[0].source_snapshot
    points = {k: v.position for k, v in source.vertices.items()}
    laid = (*((f"p{i}_{j}", f"p{i}_{j + 1}") for i in (1, 2) for j in (0, 1)), ("p1_2", "p2_2"))
    roofed = _mesh("roofed", points, [*(f.vertex_ids for f in source.faces.values()), ("p0_2", "p1_2", "p2_2", "p3_2")], laid)
    edge = {frozenset(e.vertex_ids): k for k, e in roofed.edges.items()}
    context = _read(roofed)
    binding = bind_bevels(context, strips=(frozenset(("f0", "f1")),), junctions=(), contacts=(), rails=(("OPEN", *(
        tuple(edge[frozenset(pair)] for pair in side) for side in (laid[:2], laid[2:4], (("p1_0", "p2_0"),), laid[4:]))),))
    assert not bevel_transitions(context, binding)[0].supported  # it cannot be sewn, and it is a corner all the same
    assert [row[:2] + row[3:] for row in bevel_corners(context, SCENE, binding)] == [(OUTER, UPRIGHT, ("f0", "f1"))]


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


@pytest.mark.parametrize("parted", (True, False), ids=("two strips", "a strip and a wall"))
def test_the_seam_of_two_strips_end_to_end_is_a_part_of_the_bevel_and_no_corner(parted):
    """A post with a seam around it at the height 1, where it bends inwards: a corner on the walls, none on the bevel. Where
    the upper piece is no bevel, the same edge is the free end of the lower one, and a corner as any other."""
    source = _post([(-2., 0.), (0., 0.), (1., 1.), (1., 3.)],
                   at=lambda x, y, z: (x - max(z - 1., 0.), y + max(z - 1., 0.), z))[0].source_snapshot
    edge = {frozenset(e.vertex_ids): k for k, e in source.edges.items()}
    level = [edge[frozenset((f"p{i}_1", f"p{i + 1}_1"))] for i in range(3)]
    source = replace(source, marks=source.marks + tuple(SourceMark(SourceMarkKind.SEAM, e) for e in level))
    context = _read(source)
    rails = [("OPEN", *((edge[frozenset(pair)],) for pair in (
        (f"p1_{j}", f"p1_{j + 1}"), (f"p2_{j}", f"p2_{j + 1}"), (f"p1_{j}", f"p2_{j}"), (f"p1_{j + 1}", f"p2_{j + 1}")))) for j in (0, 1)]
    count = 1 + parted
    binding = bind_bevels(context, strips=(frozenset(("f0",)), frozenset(("f1",)))[:count], junctions=(), contacts=(),
                          rails=tuple(rails[:count]))
    corners = {e: row[0] for row in _answers(source, bound=(context, binding)) for e in row[2] if e in level}
    assert corners == {level[0]: OUTER, level[1]: None if parted else OUTER, level[2]: OUTER}
    assert len(bevel_corners(context, SCENE, binding)) == count


# --------------------------------------------------------------------------- where a face looks

UP, DOWN, WALL = (UPRIGHT, True), (UPRIGHT, False), (LEVEL, None)
SLOPE_UP, SLOPE_DOWN, NOWHERE = (INCLINED, True), (INCLINED, False), (None, None)
SCENES = {"stretched": ((2., 0., 0.), (0., .3, 0.), (0., 0., 5.)), "turned": [turned(axis, 37.) for axis in SCENE]}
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
    for tee, scene in _tees():
        assert _looks(tee, scene) == {"f0": WALL, "f1": NOWHERE, "f2": UP, "f3": UP}


@pytest.mark.parametrize("scene", (SCENE, *MIRRORS, *SCENES.values()), ids=("as it is", *"xyz", *SCENES))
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


# --------------------------------------------------------------------------- where a level corner looks


def _looking(source, to_scene=SCENE, bound=None):
    """The number of the corners by fold: those whose level side looks up, those that look down, those with neither. The
    corners through a bevel are counted too. What is no level corner or is not measured answers as it does when nobody asks."""
    context, binding = bound or (_read(source), NO_BEVELS)

    def rows(up):
        return [*seam_corners(context, to_scene, binding, up=up), *bevel_corners(context, to_scene, binding, up=up)]

    every = Counter(row[:2] for row in rows(None))
    found = {fold: [Counter(row[:2] for row in rows(up))[fold, LEVEL] for up in (True, False)]
             + [Counter(row[:2] for row in rows(True))[fold, None]] for fold in (OUTER, INNER)}
    for up in (True, False):
        asked = Counter(row[:2] for row in rows(up))
        assert all(asked[kind] == n for kind, n in every.items() if kind[0] is DihedralKind.UNDEFINED
                   or kind[0] and kind[1] in (UPRIGHT, INCLINED))
        assert [asked[fold, None] for fold in found] == [neither for *_, neither in found.values()]
    assert all(sum(found[fold]) == every[fold, LEVEL] for fold in found)
    return found


def _gable(lean=30.):
    """A house with a roof of two slopes: the ridge and the eaves have no level side, the floor has."""
    points = {**BOX, "05": (0., .5, 1. + .5 * tan(radians(lean))), "15": (1., .5, 1. + .5 * tan(radians(lean)))}
    faces = [FACES[0], ("001", "101", "15", "05"), ("05", "15", "111", "011"), FACES[2], FACES[4],
             ("100", "110", "111", "15", "101"), ("010", "000", "001", "05", "011")]
    return _mesh("gable", points, faces, _seams(faces))


@pytest.mark.parametrize("source,outer,inner", (
    (_cube(), [4, 4, 0], [0, 0, 0]), (_cube(faces=INSIDE_OUT), [0, 0, 0], [4, 4, 0]), (_artist(), [12, 12, 0], [12, 12, 0]),
    (_sheared(z=5.6), [4, 4, 0], [0, 0, 0]), (_sheared(z=5.8), [0, 0, 4], [0, 0, 0]),
    (_gable(), [0, 4, 3], [0, 0, 0]), (_gable(4.), [7, 4, 0], [0, 0, 0]),
), ids=("a cube", "a room", "a house", "a sloping floor", "a slope", "a gable roof", "a low gable roof"))
def test_a_level_corner_looks_where_its_level_side_does(source, outer, inner):
    assert _looking(source) == _looking(source, MIRRORS[0]) == {OUTER: outer, INNER: inner}
    swapped = {fold: [down, up, neither] for fold, (up, down, neither) in {OUTER: outer, INNER: inner}.items()}
    assert _looking(source, MIRRORS[2]) == swapped
    assert _looking(moved(source, 37., 40.), [turned(axis, 37.) for axis in SCENE]) == {OUTER: outer, INNER: inner}
    assert all(_looking(mesh) == {OUTER: outer, INNER: inner} for mesh in _orders(source))


def test_a_floor_that_lies_level_in_the_scene_alone_is_a_level_side():
    slope = _sheared(z=30.)
    assert _looking(slope)[OUTER] == [0, 0, 4] and _looking(slope, (*SCENE[:2], (0., 0., .1)))[OUTER] == [4, 4, 0]


def test_a_corner_that_is_not_measured_is_named_whichever_way_is_asked():
    turned_lid = _cube(faces=[FACES[0], FACES[1][::-1], *FACES[2:]])
    assert Counter(row[:2] for row in _answers(turned_lid))[DihedralKind.UNDEFINED, LEVEL] == 4
    assert _looking(turned_lid) == {OUTER: [0, 4, 0], INNER: [0, 0, 0]}


def test_the_edge_of_a_card_looks_neither_up_nor_down():
    # Its top and its underside meet there, both level.
    card = _mesh("card", {k: BOX[k] for k in ("000", "100", "110", "010")} | {"011": (0., 1., -1e-3), "111": (1., 1., -1e-3)},
                 [("000", "100", "110", "010"), ("100", "000", "011", "111")], (("000", "100"),))
    (up, down, neither), other = _looking(card)[OUTER], _looking(card)[INNER]
    assert (up, down, neither, sum(other)) == (0, 0, 1, 0)


@pytest.mark.parametrize("at", (lambda x, y, z: (z, x, y), lambda x, y, z: (z, y, x)), ids=("the first", "the last"))
@pytest.mark.parametrize("turn", (1, -1), ids=("outside", "inside out"))
def test_either_wall_of_a_bevel_can_be_the_level_side(at, turn):
    context, binding = _post([(-2., 0.), (0., 0.), (1., 1.), (1., 3.)], at=at, turn=turn)
    level, = set(_looks(context.source_snapshot, binding=lambda _: binding).values()) - {WALL}
    fold = bevel_corners(context, SCENE, binding)[0][0]
    for up in (True, False):
        row, = bevel_corners(context, SCENE, binding, up=up)
        assert row[:2] == ((fold, LEVEL) if level == (UPRIGHT, up) else (None, None))


@pytest.mark.parametrize("name,outer,inner", (("a_cube_s1", [4, 4, 0], [0, 0, 0]), ("a_cube_s3", [4, 4, 0], [0, 0, 0]),
                                              ("b_ring_s1", [6, 6, 0], [2, 2, 0]), ("f_rect_inarc", [6, 6, 0], [0, 0, 0])))
def test_the_level_side_of_a_corner_with_a_bevel_is_a_wall_beside_the_bevel(name, outer, inner):
    for source, expected in ((_beveled(name), {OUTER: outer, INNER: inner}),
                             (_inside_out(_beveled(name)), {OUTER: inner[1::-1] + inner[2:], INNER: outer[1::-1] + outer[2:]})):
        context, looks = _read(source), _looks(source)
        binding = _bound(context)
        assert _looking(source, bound=(context, binding)) == expected
        uses, bevels = defaultdict(set), looks.keys() - _looks(source, binding=_bound).keys()
        for face in source.faces.values():
            for edge in face.edge_ids:
                uses[edge].add(face.id)
        for up in (True, False):
            rows = [faces for _, lean, _, faces in bevel_corners(context, SCENE, binding, up=up) if lean is LEVEL]
            assert rows
            for faces in rows:
                beside = {looks[f] for face in faces for edge in source.faces[face].edge_ids for f in uses[edge] - bevels}
                assert beside & {UP, DOWN} == {(UPRIGHT, up)}


# --------------------------------------------------------------------------- the free edges

TOP, BOTTOM, SIDE, FLOOR, LEANING = (LEVEL, True), (LEVEL, False), (UPRIGHT, None), (LEVEL, None), (INCLINED, None)


def _borders(source, to_scene=SCENE):
    """{edge: (lean, top)}; every edge with one face answers, and answers once, and no other edge does."""
    rows = free_borders(run_pass_0(source), to_scene)
    faces = Counter(edge for face in source.faces.values() for edge in face.edge_ids)
    assert sorted(edge for *_, edge in rows) == sorted(edge for edge, n in faces.items() if n == 1)
    return {edge: (lean, top) for lean, top, edge in rows}


def _kinds(source, to_scene=SCENE):
    return Counter(_borders(source, to_scene).values())


def _wall(turn=0., columns=3, rows=3, seams=()):
    """A sheet of quads that stands at x = 0..columns, leaning back by so many degrees."""
    points = {f"{i}{j}": (float(i), j * sin(radians(turn)), j * cos(radians(turn)))
              for i in range(columns + 1) for j in range(rows + 1)}
    faces = [(f"{i}{j}", f"{i + 1}{j}", f"{i + 1}{j + 1}", f"{i}{j + 1}") for i in range(columns) for j in range(rows)]
    return _mesh("wall", points, faces, seams)


def _round_window():
    """A wall of four corners around a window of twelve: the outline of the window has more edges than that of the wall."""
    ring = {f"r{i}": (cos(radians(45 + 30 * i)), 0., sin(radians(45 + 30 * i))) for i in range(12)}
    square = {f"w{i}": (x, 0., z) for i, (x, z) in enumerate(((2., 2.), (-2., 2.), (-2., -2.), (2., -2.)))}
    faces = [(f"w{(i + 1) % 4}", f"w{i}", *(f"r{(3 * i + k) % 12}" for k in range(4))) for i in range(4)]
    return _mesh("window", {**ring, **square}, faces, ())


def _pipe(sides=12):
    """A standing pipe without ends, one patch without a seam: two rims alike."""
    points = {f"{i}{end}": (cos(2 * pi * i / sides), sin(2 * pi * i / sides), float(end)) for i in range(sides) for end in (0, 1)}
    around = [(i, (i + 1) % sides) for i in range(sides)]
    return _mesh("pipe", points, [(f"{i}0", f"{j}0", f"{j}1", f"{i}1") for i, j in around], ())


@pytest.mark.parametrize("source,kinds", (
    (_cube(), {}), (_cube(faces=FACES[2:]), {TOP: 4, BOTTOM: 4}), (_cube(faces=INSIDE_OUT[2:]), {TOP: 4, BOTTOM: 4}),
    (_cube(faces=FACES[:1] + FACES[2:]), {TOP: 4}), (_cube(faces=FACES[1:]), {BOTTOM: 4}), (_cube(faces=FACES[1:2]), {FLOOR: 4}),
    (_pipe(), {TOP: 12, BOTTOM: 12}), (_tube(caps=False), {TOP: 4, BOTTOM: 4}),
    (_wall(), {TOP: 3, BOTTOM: 3, SIDE: 6}), (_round_window(), {TOP: 2, BOTTOM: 2, SIDE: 4, LEANING: 8}),
), ids=("a closed box", "no ends", "a room without ends", "no lid", "no floor", "a lid alone", "a pipe", "a pipe with a seam",
        "a wall", "a round window"))
def test_the_top_is_where_the_surface_goes_down_from_its_free_edge(source, kinds):
    assert _kinds(source) == kinds
    over = {TOP: BOTTOM, BOTTOM: TOP}
    assert _kinds(source, MIRRORS[0]) == kinds and _kinds(source, MIRRORS[2]) == {over.get(k, k): n for k, n in kinds.items()}


def test_the_lower_edge_of_a_window_is_the_top_of_the_wall_under_it():
    source = _round_window()
    places = {kind: sorted(source.vertices[source.edges[e].vertex_ids[0]].position[2] for e, k in _borders(source).items()
                           if k == kind) for kind in (TOP, BOTTOM)}
    assert places == {TOP: pytest.approx([-sin(radians(75)), 2.]), BOTTOM: pytest.approx([-2., sin(radians(75))])}


@pytest.mark.parametrize("seams,kind", (((("11", "12"), ("11", "21")), SelfSeamKind.SLIT), ((("10", "11"),), SelfSeamKind.SLIT)))
def test_a_slit_in_a_wall_has_no_free_edge(seams, kind):
    cut = _wall(seams=seams)
    assert set(self_seam_kinds(_read(cut).topology_snapshot).values()) == {kind}
    assert _borders(cut) == _borders(_wall())


@pytest.mark.parametrize("turn,kinds", ((84.2, {TOP: 3, BOTTOM: 3, LEANING: 6}), (84.4, {FLOOR: 12}), (5.6, {TOP: 3, BOTTOM: 3, SIDE: 6}),
                                        (5.8, {TOP: 3, BOTTOM: 3, LEANING: 6}), (-30., {TOP: 3, BOTTOM: 3, LEANING: 6})))
@pytest.mark.parametrize("stretch", (1., .1, 3.))
def test_a_level_surface_has_no_top_and_starts_at_the_angle_of_the_core(turn, kinds, stretch):
    # The wall leans by this angle in the scene, in the space of the mesh by more or by less.
    source = _wall(degrees(atan(tan(radians(turn)) * stretch)))
    assert _kinds(source, (*SCENE[:2], (0., 0., stretch))) == kinds


def test_the_surface_is_followed_square_to_its_edge():
    # A square on its corner, drawn out along x: in the scene its edges lie at 2.9 degrees, the other two of the corner too.
    s = sqrt(.5)
    square = _mesh("square", {"0": (0., 0., -s), "1": (s, 0., 0.), "2": (0., 0., s), "3": (-s, 0., 0.)}, [("0", "1", "2", "3")], ())
    assert _kinds(square) == {LEANING: 4}
    assert _borders(square, ((20., 0., 0.), *SCENE[1:])) == {"e0": BOTTOM, "e1": TOP, "e2": TOP, "e3": BOTTOM}


@pytest.mark.parametrize("bend", ((.3, 0.), (.2, .1), (-.3, -.1)))
def test_the_rim_of_a_floor_is_no_top_though_the_floor_is_not_flat(bend):
    # Its corners do not lie in one plane, and the object is drawn out across them: the border asks the normal of the face.
    s = sqrt(.5)
    points = {"0": (0., 0., 0.), "1": (s, s, 0.), "2": (0., 2 * s, bend[0]), "3": (-s, s, bend[1])}
    floor, scene = _mesh("floor", points, [("0", "1", "2", "3")], ()), (SCENE[0], (0., 4., 0.), SCENE[2])
    assert _looks(floor, scene) == {"f0": UP} and _borders(floor, scene)["e0"] == FLOOR
    assert _kinds(floor, scene).keys() <= {FLOOR, LEANING}


def test_a_chain_may_run_against_the_walk_of_its_use():
    context = run_pass_0(_round_window())
    known, topology = free_borders(context, SCENE), context.topology_snapshot
    chains = {k: replace(c, start_vertex_id=c.end_vertex_id, end_vertex_id=c.start_vertex_id, source_edge_ids=c.source_edge_ids[::-1])
              for k, c in topology.chains.items()}
    uses = {k: replace(u, orientation_sign=-u.orientation_sign) for k, u in topology.patch_chains.items()}
    topology = replace(topology, chains=chains, patch_chains=uses)
    facts = build_geometry_facts(context.source_snapshot, topology)
    turned_over = free_borders(replace(context, topology_snapshot=topology, geometry_facts=facts), SCENE)
    assert turned_over != known and sorted(map(str, turned_over)) == sorted(map(str, known))


def test_an_edge_that_is_not_measured_is_named():
    low = _cube({"001": BOX["000"], "101": BOX["100"]}, FACES[2:3])  # a wall without height
    assert _kinds(low) == {NOWHERE: 4}
    thin = _cube({"100": BOX["000"], "101": BOX["001"]}, FACES[2:3])  # and one without width: its sides still stand
    assert _kinds(thin) == {SIDE: 2, NOWHERE: 2}
    crossed = _cube(faces=[("000", "100", "001", "101")], seams=())  # its halves look apart: an area and no normal
    assert _looks(crossed) == {"f0": NOWHERE} and _kinds(crossed) == {LEANING: 2, NOWHERE: 2}
    assert len(_borders(make_three_quad_non_manifold_source())) == 9
    for tee, scene in _tees():
        roofless = replace(tee, faces={k: tee.faces[k] for k in ("f0", "f1")}, selected_face_ids=("f0", "f1"))
        assert _kinds(roofless, scene) == {SIDE: 2, BOTTOM: 1, NOWHERE: 2}


def _torn(source):
    """The mesh without each fifth of its faces: holes everywhere, whatever stands there."""
    faces = {name: face for i, (name, face) in enumerate(source.faces.items()) if i % 5}
    return replace(source, faces=faces, selected_face_ids=tuple(faces))


def _into(points, i):
    """The edge i of a polygon, and the direction from it into the polygon: a ray says which one it is, not the winding."""
    area = tuple(map(sum, zip(*(cross(p, q) for p, q in zip(points, points[1:] + points[:1])))))
    a, b = points[i], points[(i + 1) % len(points)]
    along, middle = normalize(subtract(b, a)), scale(tuple(map(sum, zip(a, b))), .5)
    away = normalize(cross(area, along))
    flat = [(dot(subtract(p, middle), along), dot(subtract(p, middle), away)) for p in points]
    crossed = sum((x > 0.) != (u > 0.) and y - x * (v - y) / (u - x) > 1e-6 for (x, y), (u, v) in zip(flat, flat[1:] + flat[:1]))
    return along, away if crossed % 2 else scale(away, -1.)


@pytest.mark.parametrize("scene", (SCENE, *MIRRORS, *SCENES.values()), ids=("as it is", *"xyz", *SCENES))
@pytest.mark.parametrize("source", (_artist(), _torn(_artist()), _torn(_beveled("u_rounded_wall_noise_top")), _round_window()),
                         ids=("house", "torn house", "torn noise", "window"))
def test_a_free_edge_is_the_side_of_its_face_as_it_stands_in_the_scene(source, scene):
    """Read off the places of the corners of the face, without the facts of the core."""
    truth = {}
    for face in source.faces.values():
        points = [tuple(dot(row, source.vertices[v].position) for row in scene) for v in face.vertex_ids]
        for i, name in enumerate(face.edge_ids):
            lean, up = (degrees(asin(max(-1., min(1., v[2])))) for v in _into(points, i))
            truth[name] = (SIDE if abs(lean) > 84.3 else LEANING if abs(lean) > 5.7 else
                           FLOOR if abs(up) < 5.7 else TOP if up < 0. else BOTTOM)
    known = _borders(source, scene)
    assert known == {name: truth[name] for name in known} and len(known) >= 12


# --------------------------------------------------------------------------- the reveals of the openings

XS, ZS = (0., 1., 2., 3., 4.), (0., 1., 2., 3.)
RIM = ((1., 1., "sill"), (2., 1., "sill"), (3., 1., "right"), (3., 2., "head"), (2., 2., "head"), (1., 2., "left"))
HOLE = ((1, 1), (2, 1))  # the two cells of a wall where its window is


def _plane(y, grow=0., hole=HOLE):
    """The plane of a wall that is seen from -y, and the place of its point (x, z): the hole in it is larger by so much."""
    grown = {(x, z) for x, z, _ in RIM} if hole else ()
    return lambda x, z: ((x, y, z) if (x, z) not in grown else (x + (x - 2.) * grow, y, z + (z - 1.5) * grow))


def _sheet(label, put=_plane(0.), hole=HOLE, turn=1):
    return [([put(XS[i], ZS[j]), put(XS[i + 1], ZS[j]), put(XS[i + 1], ZS[j + 1]), put(XS[i], ZS[j + 1])][::turn],
             label(i) if callable(label) else label) for i in range(4) for j in range(3) if (i, j) not in hole]


def _lining(label="{}", rows=(_plane(0.), _plane(.5)), rim=RIM):
    """The faces around the hole from row to row, away from the viewer; `label` names the four sides or all of them alike."""
    return [([p(x, z), p(u, w), q(u, w), q(x, z)], label.format(side)) for p, q in zip(rows, rows[1:])
            for (x, z, side), (u, w, _) in zip(rim, rim[1:] + rim[:1])]


def _pane(label, y=0.):
    return _sheet(label, _plane(y), {(i, j) for i in range(4) for j in range(3)} - set(HOLE))


def _named(faces, more=()):
    """A mesh of faces with labels, a seam wherever two labels meet and at the pairs of places in `more`; the labels by face."""
    points = {place: f"p{i}" for i, place in enumerate(dict.fromkeys(tuple(p) for face, _ in faces for p in face))}
    beside = defaultdict(set)
    cycles = [tuple(points[tuple(p)] for p in face) for face, _ in faces]
    for cycle, (_, label) in zip(cycles, faces):
        for pair in zip(cycle, cycle[1:] + cycle[:1]):
            beside[tuple(sorted(pair))].add(label)
    seams = {pair for pair, labels in beside.items() if len(labels) > 1} | {tuple(sorted((points[a], points[b]))) for a, b in more}
    return _mesh("named", {v: k for k, v in points.items()}, cycles, tuple(sorted(seams))), {
        f"f{i}": label for i, (_, label) in enumerate(faces)}


def _revealed(source, labels, to_scene=SCENE, binding=NO_BEVELS):
    patches, *counts = reveals(_read(source), to_scene, binding)
    assert len({patch.id for patch in patches}) == len(patches)
    return sorted({labels[face] for patch in patches for face in patch.source_face_ids}), *counts


FOUR, RING = ["head", "left", "right", "sill"], ["ring"]
FRONT, BACK = _sheet("wall"), _sheet("back", _plane(.5), turn=-1)
NARROW, WIDE = (_plane(0.), _plane(.5, -.4)), (_plane(0.), _plane(.5, .4))
STEP = _plane(0.), _plane(.2), _plane(.2, .2), _plane(.5, .2)
WINDOWS = {  # the faces, the labels of the reveals, the openings with them, without them and where they are not cut off
    "four sides": (FRONT + _lining(), FOUR, 1, 0, 0), "four sides of a thick wall": (FRONT + _lining() + BACK, FOUR, 1, 0, 0),
    "one ring": (FRONT + _lining("ring"), RING, 1, 0, 0), "one ring in a thick wall": (FRONT + _lining("ring") + BACK, RING, 1, 0, 0),
    "splayed, four sides": (FRONT + _lining(rows=NARROW), FOUR, 1, 0, 0), "splayed, one ring": (FRONT + _lining("ring", NARROW), RING, 1, 0, 0),
    "splayed inwards, one ring": (FRONT + _lining("ring", WIDE), RING, 1, 0, 0),
    "splayed inwards in a thick wall": (FRONT + _lining("ring", WIDE) + _sheet("back", _plane(.5, .4), turn=-1), RING, 1, 0, 0),
    "a step in the reveal": (FRONT + _lining("ring", STEP), RING, 1, 0, 0),
    **{f"a rebate of three rings counts as two, {n}": (_sheet("wall", _plane(0., .2)) + _lining("outer", (_plane(0., .2), _plane(.2, .2)))
                                         + _lining("step", (_plane(.2, .2), _plane(.2))) + _lining("inner", (_plane(.2), _plane(.5))) + back,
                                         ["inner", "outer"], 2, 0, 0) for n, back in (("one wall", []), ("both walls", BACK))},
    "a pane of its own": (FRONT + _lining() + _pane("pane", .5), FOUR, 1, 0, 0),
    "a bay out of the wall": (FRONT + _lining(rows=(_plane(0.), _plane(-.5))), [], 0, 0, 0),
    "a flat panel": (FRONT + _pane("panel"), [], 0, 0, 0), "no reveals": (FRONT, [], 0, 1, 0),
    "a niche in one patch": (FRONT + _lining("niche") + _pane("niche", .5), [], 0, 0, 1),
    "a niche whose back is one patch with the sill": (FRONT + _lining() + _pane("sill", .5), FOUR[:3], 1, 0, 0),
    "one patch with the wall behind": (FRONT + _lining("back") + BACK, [], 0, 0, 1),
    "the sill alone apart from the wall behind": (FRONT + [(f, "sill" if s == "sill" else "back") for f, s in _lining()] + BACK,
                                                  ["sill"], 1, 0, 0),
    "the sill alone apart from the wall in front": ([(f, n if n == "sill" else "wall") for f, n in _lining() + FRONT], ["sill"], 1, 0, 0),
    "a splayed ring in a thin frame": (_lining("frame", (_plane(0., .1), _plane(0.))) + _lining("ring", (_plane(0.), _plane(.5, -.1))),
                                       RING, 1, 0, 0),
    "one patch with the wall in front": (_lining("wall") + FRONT + BACK, [], 0, 0, 1),
    "a raised panel, one patch with its slope": (FRONT + _lining("wall", (_plane(0.), _plane(-.1, -.4)))
                                                 + [([(x + (2. - x) * .4, -.1, z + (1.5 - z) * .4) for x, _, z in f], n)
                                                    for f, n in _pane("panel")], [], 0, 0, 0),
    "a casing flush with the wall behind": (FRONT + _lining("ring") + _lining("ring", (_plane(.5), _plane(.5, .2)))  # a wall but for its size
                                            + _sheet("back", _plane(.5, .2), turn=-1), [], 0, 0, 1),
    "a wall cut through its window": (_sheet(lambda i: f"wall{i // 2}") + _lining("ring"), [], 0, 0, 0),
    "both walls cut through a splayed window": (_sheet(lambda i: f"wall{i // 2}") + _lining("ring", WIDE)
                                               + _sheet(lambda i: f"back{i // 2}", _plane(.5, .4), turn=-1), [], 0, 0, 1),
    "a pipe that lies": (_lining("pipe"), [], 0, 0, 0),
    "one patch with the only wall": (_lining("wall") + FRONT, [], 0, 0, 1),
    "one patch with the only wall, splayed": (_lining("wall", NARROW) + FRONT, [], 0, 1, 0),  # a hole in what looks as a wall
    "one patch with the only wall, splayed inwards": (_lining("wall", (_plane(0.), lambda x, z: (x + (x - 2.) * .1, .5, z + (z - 1.5) * .2))) + FRONT,
                                                     [], 0, 0, 1),
    "one patch with the only wall, a pane": (_lining("wall") + FRONT + _pane("pane", .5), [], 0, 0, 1),
    "one patch with a wall that has a bay with a front": (_lining("wall", (_plane(0.), _plane(-.5))) + FRONT + _pane("bay", -.5), [], 0, 0, 0),
}


@pytest.mark.parametrize("faces,labels,openings,bare,joined", WINDOWS.values(), ids=WINDOWS)
def test_the_reveals_are_what_a_wall_turns_into_at_its_hole(faces, labels, openings, bare, joined):
    (source, names_), expected = _named(faces), (labels, openings, bare, joined)
    assert _revealed(source, names_) == expected
    for angle, offset in ((37., 0.), (11., 7.), (123., -31.), (37., 60.)):  # the walls of a ring cancel out but for the rounding
        assert _revealed(moved(source, angle, offset), names_, [turned(axis, angle) for axis in SCENE]) == expected
    for scene in (*MIRRORS[:2], ((2., 0., 0.), (0., .3, 0.), (0., 0., 5.))):
        assert _revealed(source, names_, scene) == expected


def _wide(label, y=0., turn=1, grow=.9):
    """The wall with a window larger than all that is left of it."""
    return _sheet(label, _plane(y, grow), turn=turn)


@pytest.mark.parametrize("merged,labels,joined", (
    ({}, FOUR, 0), (dict.fromkeys(FOUR, "back"), [], 1), (dict.fromkeys(FOUR, "wall"), [], 1),
    (dict.fromkeys(FOUR[:3], "back"), ["sill"], 0), ({"sill": "back"}, FOUR[:3], 0),
), ids=("apart", "with the wall behind", "with the wall in front", "but the sill", "the sill alone"))
def test_a_wall_smaller_than_its_window_is_no_reveal(merged, labels, joined):
    faces = _wide("wall") + _lining(rows=(_plane(0., .9), _plane(.5, .9))) + _wide("back", .5, -1)
    source, names_ = _named([(face, merged.get(label, label)) for face, label in faces])
    for angle, offset in ((0., 0.), (37., 60.)):
        assert _revealed(moved(source, angle, offset), names_, [turned(axis, angle) for axis in SCENE]) == (labels, int(not joined), 0, joined)


def test_a_face_without_area_at_the_end_of_a_reveal_does_not_look_back():
    sill = [([(1., 0., 1.), (2., 0., 1.), (3., 0., 1.), (3., .5, 1.), (1., .5, 1.)], "sill"), ([(1., .5, 1.), (3., .5, 1.), (2., .5, 1.)], "sill")]
    source, names_ = _named([face for face in FRONT + _lining() if face[1] != "sill"] + sill)
    for angle in range(0, 360, 5):  # its normal is the rounding of the places
        scene = [turned(axis, float(angle)) for axis in SCENE]
        assert _revealed(moved(source, float(angle), 5.), names_, scene) == (FOUR, 1, 0, 0)


def test_what_goes_on_with_the_wall_is_no_reveal_and_no_opening():
    """A panel in the wall, of one patch or of two, on a wall bent by the hand or by its plan, and the face of a block in the
    frame of its bevels: outer corners stand around them, and nothing goes into the wall."""
    halves = [(face, "left" if max(x for x, *_ in face) <= 2. else "right") for face, _ in _pane("panel")]
    frame = _lining("wall", (_plane(0.), _plane(-.1, -.2)))
    raised = [([(x + (2. - x) * .2, -.1, z + (1.5 - z) * .2) for x, _, z in face], label) for face, label in halves]
    bent = [([(x, y + .002 * sin(7. * x + 11. * z), z) for x, y, z in face], label) for face, label in FRONT + halves]
    aslant = [([(x, {1.: -.002, 3.: .002}.get(x, 0.), z) for x, _, z in face], label) for face, label in FRONT + halves]  # outer at one alone
    for faces in (bent, aslant, _tower(FRONT + halves, 3.), _tower(FRONT + _pane("panel"), 3.), FRONT + frame + raised):
        assert _revealed(*_named(faces)) == ([], 0, 0, 0)


def test_a_panel_with_a_face_without_area_is_no_opening():
    low, high, rest = ((x, -.1, z) for x, z in ((2., 1.1), (2., 1.9), (2., 1.5)))
    left, right = ([(x, -.1, z) for z in zs] for x, zs in ((1.2, (1.9, 1.1)), (2.8, (1.1, 1.9))))
    panel = [([*left, low, rest, high], "panel"), ([low, *right, high], "panel"), ([low, high, rest], "panel")]
    source, names_ = _named(FRONT + _lining("wall", (_plane(0.), _plane(-.1, -.2))) + panel)
    for angle in range(0, 360, 5):  # its normal is the rounding of the places
        scene = [turned(axis, float(angle)) for axis in SCENE]
        assert _revealed(moved(source, float(angle), 5.), names_, scene) == ([], 0, 0, 0)


@pytest.mark.parametrize("grow", (0., -.4), ids=("straight", "splayed"))
@pytest.mark.parametrize("lining,labels", (("{}", FOUR), ("ring", RING)))
def test_a_thick_wall_may_be_one_patch_around_its_end(lining, labels, grow):
    end = [([(0., .5, a), (0., 0., a), (0., 0., b), (0., .5, b)], "wall") for a, b in zip(ZS, ZS[1:])]
    rows = _plane(0.), _plane(.5, grow)
    source, names_ = _named(_sheet("wall") + _lining(lining, rows) + _sheet("wall", rows[1], turn=-1) + end)
    assert _revealed(source, names_) == (labels, 1, 0, 0)


def _blocks(lines, gaps, label):
    """A wall of blocks between these lines, all but those in the gaps. `label` is given the axis, the line and the block."""
    full = [cell for cell in product(*(range(len(line) - 1) for line in lines)) if cell not in gaps]
    faces = []
    for cell, axis, step in product(full, range(3), (0, 1)):
        if tuple(c + (2 * step - 1) * (i == axis) for i, c in enumerate(cell)) not in full:
            a, b = (axis + 1) % 3, (axis + 2) % 3
            corner = lambda u, v: tuple(lines[i][cell[i] + {axis: step, a: u, b: v}[i]] for i in range(3))
            faces.append(([corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)][::2 * step - 1], label(axis, cell[axis] + step, cell)))
    return _named(faces)


def _mullion(relabel=lambda name: name, cut=False):
    """A window with a mullion in the front half of the wall: from behind the two openings are one hole. cut: a seam of the
    front runs down the mullion."""
    names = {1: ("wall", "post", "back"), 2: ("foot", "sill", "head", "top"), 0: ("end", "left", "post", "", "post", "right", "end")}
    gaps = {(x, y, 1) for x in range(1, 5) for y in (0, 1) if y or x in (1, 4)}
    return _blocks(((0., 1., 1.9, 2., 2.1, 3., 4.), (0., .3, .5), (0., 1., 2., 3.)), gaps, lambda axis, line, cell: relabel(
        names[axis][line] + (str(line) if axis == 0 else "") + (" cut" if cut and (axis, line) == (1, 0) and cell[0] > 2 else "")))


def test_a_mullion_makes_two_openings_with_one_sill():
    lining = ["head", "left1", "post2", "post4", "right5", "sill"]
    assert _revealed(*_mullion()) == (lining, 2, 0, 0)
    # A hole is an outline: neither one patch of reveals nor a wall that is one patch from both sides makes one of the two.
    ring, belt = dict.fromkeys(lining, "ring"), dict.fromkeys(("wall", "back", "end0", "end6"), "belt")
    assert _revealed(*_mullion(lambda name: ring.get(name, name))) == (RING, 2, 0, 0)
    assert _revealed(*_mullion(lambda name: belt.get(name, name))) == (lining, 2, 0, 0)
    assert _revealed(*_mullion(lambda name: {**ring, **belt}.get(name, name))) == (RING, 2, 0, 0)
    for cut in (_mullion(cut=True), _mullion(lambda name: ring.get(name, name), cut=True)):  # two walls in front, one behind
        assert _revealed(*cut)[1:] == (2, 0, 0)


def test_a_rebate_over_one_sill_is_one_window():
    # The sill is flush through the wall, the rebate goes around the other three sides, in front or behind.
    xs, zs = (0., 1., 1.2, 2.8, 3., 4.), (0., 1., 2., 2.2, 3.)
    for front in (0, 1):
        gaps = {(2, 1 - front, 1)} | {(x, front, z) for x in (1, 2, 3) for z in (1, 2)}
        label = lambda axis, line, cell: "sill" if (axis, line) == (2, 1) else "xyz"[axis] + str(line)
        assert _revealed(*_blocks((xs, (0., .2, .5), zs), gaps, label)) == (["sill", "x1", "x2", "x3", "x4", "z2", "z3"], 1, 0, 0)



def test_a_face_without_area_at_the_sill_decides_nothing():
    # A triangle of the wall between it and the sill: its normal is the rounding of the places, whichever way the mesh is turned.
    sliver = [([(1., 0., 1.), (2., 0., 1.), (3., 0., 1.)], "wall"), ([(1., 0., 1.), (3., 0., 1.), (3., .5, 1.), (1., .5, 1.)], "sill")]
    source, names_ = _named([face for face in FRONT + _lining() if face[1] != "sill"] + sliver)
    panel, known = _named(FRONT + sliver[:1] + [([(1., 0., 1.), (3., 0., 1.), (3., 0., 2.), (2., 0., 2.), (1., 0., 2.)], "panel")])
    for angle in range(0, 360, 10):
        mesh, scene = moved(source, float(angle), 5.), [turned(axis, float(angle)) for axis in SCENE]
        assert _revealed(mesh, names_, scene) == (["head", "left", "right"], 1, 0, 0)
        assert _alike(mesh, names_, scene)["left"] == {"left", "right"}
        assert _revealed(moved(panel, float(angle), 5.), known, scene) == ([], 0, 0, 0)


def test_a_niche_with_a_seam_in_its_corner_is_no_reveal():
    source, names_ = _named(FRONT + _lining("niche") + _pane("niche", .5), [((1., 0., 1.), (1., .5, 1.))])
    assert _revealed(source, names_) == ([], 0, 0, 1)


def test_a_window_inside_out_is_a_bay_and_a_bay_inside_out_a_window():
    for name, depth in (("bay", .5), ("window", -.5)):
        source, names_ = _named(FRONT + _lining(rows=(_plane(0.), _plane(depth))))
        assert _revealed(source, names_)[0] == ([] if name == "window" else FOUR)
        assert _revealed(_inside_out(source), names_)[0] == (FOUR if name == "window" else [])


def _house(walls, lining="{}{}", roof="roof", floor="floor", windows=range(4), inside=""):
    """Four walls with a window in each, 4 x 4 x 3; the labels are given by the number of the wall. `inside` is the label of
    a room in it, all its walls are one patch."""
    place = (lambda x, y, z: (x, y, z), lambda x, y, z: (4. - y, x, z), lambda x, y, z: (4. - x, 4. - y, z), lambda x, y, z: (y, 4. - x, z))
    faces = []
    for k in range(4):
        hole = HOLE if k in windows else ()
        part = _sheet(walls(k), hole=hole) + (_lining(lining.format("{}", k)) if hole else [])
        part += _sheet(inside, lambda x, z: (min(max(x, .5), 3.5), .5, min(max(z, .5), 2.5)), hole, -1) if inside else []
        faces += [([place[k](*p) for p in face], label) for face, label in part]
    plan = [place[k](x, 0., 0.) for k in range(4) for x in XS[:-1]]
    faces += [([(x, y, 3.) for x, y, _ in half], roof.format(i)) for i, half in enumerate((plan[2:11], plan[10:] + plan[:3]))]
    faces += [([(x, y, 0.) for x, y, _ in plan[::-1]], floor)]
    plan = [place[k](max(x, .5), .5, 0.) for k in range(4) for x in XS[:-1]] if inside else []
    return faces + ([([(x, y, .5) for x, y, _ in plan], inside), ([(x, y, 2.5) for x, y, _ in plan[::-1]], inside)] if inside else [])


CORNER = [((0., 0., a), (0., 0., b)) for a, b in zip(ZS, ZS[1:])]


@pytest.mark.parametrize("walls,more,caps", (
    (lambda k: f"wall{k}", (), {}), (lambda k: "wall", CORNER, {}), (lambda k: "wall", (), {}), (lambda k: f"wall{k // 3}", (), {}),
    (lambda k: "wall", CORNER, {"roof": "roof{}"}), (lambda k: f"wall{k // 3}", (), {"roof": "roof{}"}),
    (lambda k: "wall", CORNER, {"floor": "wall"}), (lambda k: "wall", (), {"floor": "wall", "roof": "wall"}),
), ids=("four walls", "one strip with a seam", "one strip without", "three walls in one", "a roof of two halves", "three and two halves",
        "with the floor", "all in one"))
@pytest.mark.parametrize("windows", ((), (1,), (0, 1, 2, 3)), ids=("no window", "one", "four"))
def test_a_wall_may_go_on_around_the_house(walls, more, caps, windows):
    # The normals of its walls cancel out: the patch as a whole looks nowhere, or any way the rounding likes.
    for lining, sides in (("{}{}", FOUR), ("ring{1}", RING)):
        source, names_ = _named(_house(walls, lining, windows=windows, **caps), more)
        expected = sorted(f"{side}{k}" for side in sides for k in windows), len(windows), 0, 0
        assert _revealed(source, names_) == expected
        for angle, offset in ((37., 0.), (11., 7.), (37., 60.)):
            assert _revealed(moved(source, angle, offset), names_, [turned(axis, angle) for axis in SCENE]) == expected


@pytest.mark.parametrize("grow,found", ((.6, []), (.8, ["room"])), ids=("smaller than its wall", "larger"))
def test_a_room_with_two_opposite_windows_is_a_reveal_once_they_are_larger_than_its_walls(grow, found):
    # A limit of DD-59: a room and a reveal with a rebate are one shape, more or less wide. What is left of its wall is 1.3 and 0.9 of the hole.
    rim = [(x, 0., "") for x in XS[:-1]] + [(4., z, "") for z in ZS[:-1]] + [(x, 3., "") for x in XS[:0:-1]] + [(0., z, "") for z in ZS[:0:-1]]
    put = [_plane(y, grow) for y in (0., .5, 3.5, 4.)]
    faces = _sheet("front", put[0]) + _lining("room", put[:2]) + _sheet("room", put[1], turn=-1) + _lining("room", put[1:3], rim)
    faces += _sheet("room", put[2]) + _lining("room", put[2:]) + _sheet("rear", put[3], turn=-1)
    assert _revealed(*_named(faces))[0] == found


def test_a_room_that_goes_on_into_its_windows_is_no_reveal():
    for windows in ((0,), (1, 2), (0, 1, 2, 3)):
        for walls in (lambda k: f"wall{k}", lambda k: "wall"):
            apart, names_ = _named(_house(walls, "ring{1}", windows=windows, inside="room"))
            joined, known = _named(_house(walls, "room", windows=windows, inside="room"))
            for angle, offset in ((0., 0.), (37., 0.), (37., 60.)):
                scene = [turned(axis, angle) for axis in SCENE]
                assert _revealed(moved(apart, angle, offset), names_, scene) == ([f"ring{k}" for k in windows], len(windows), 0, 0)
                assert _revealed(moved(joined, angle, offset), known, scene) == ([], 0, 0, len(windows))


def _tower(faces, radius):
    """The wall bent to a round tower that is seen from outside."""
    return [([((radius - y) * sin((x - 2.) / radius), radius - (radius - y) * cos((x - 2.) / radius), z) for x, y, z in face], label)
            for face, label in faces]


@pytest.mark.parametrize("radius", (12., 3., 1.5, -3.))
def test_the_wall_may_be_round(radius):
    for lining, labels in (("{}", FOUR), ("ring", RING)):
        for back in ([], BACK):
            source, names_ = _named(_tower(FRONT + _lining(lining) + back, radius))
            assert _revealed(source, names_) == (labels, 1, 0, 0)


@pytest.mark.parametrize("narrow", (0., .02))
def test_the_cap_of_a_column_is_no_reveal(narrow):
    # The shaft is one patch without an upright seam: its upper rim goes around the cap as an outline goes around a hole.
    ring = [(cos(2 * pi * i / 12), sin(2 * pi * i / 12)) for i in range(12)]
    at = lambda i, z: tuple(v * (1. - narrow * z) for v in ring[i % 12]) + (z,)
    source, names_ = _named([([at(i, 0.), at(i + 1, 0.), at(i + 1, 3.), at(i, 3.)], "shaft") for i in range(12)]
                            + [([at(i, 3.) for i in range(12)], "cap")])
    for angle in (0., 37., 123.):
        assert _revealed(moved(source, angle), names_, [turned(axis, angle) for axis in SCENE]) == ([], 0, 0, 0)


@pytest.mark.parametrize("caps", ({}, {"floor": "wall"}, {"floor": "wall", "roof": "wall"}), ids=("belt", "cup", "closed"))
def test_a_window_without_reveals_is_counted_in_a_wall_around_the_house(caps):
    source, names_ = _named([face for face in _house(lambda k: "wall", "gone", **caps) if face[1] != "gone"])
    for angle, offset in ((0., 0.), (37., 0.), (37., 60.)):
        assert _revealed(moved(source, angle, offset), names_, [turned(axis, angle) for axis in SCENE]) == ([], 0, 4, 0)


@pytest.mark.parametrize("lean,found", ((5.6, FOUR), (5.8, []), (30., []), (90., []), (-5.6, FOUR), (-5.8, [])))
@pytest.mark.parametrize("stretch", (1., .1, 3.))
def test_an_opening_stands_in_an_upright_surface(lean, found, stretch):
    # The wall leans back by this angle in the scene, to a roof, and its window to a skylight.
    lean = radians(lean) if abs(lean) == 90. else atan(tan(radians(lean)) * stretch)
    c, s = cos(lean), sin(lean)
    source, names_ = _named([([(x, y * c + z * s, z * c - y * s) for x, y, z in face], label) for face, label in FRONT + _lining()])
    assert _revealed(source, names_, (*SCENE[:2], (0., 0., stretch))) == (found, len(found) // 4, 0, 0)
    source, names_ = _named([([(x, y * c + z * s, z * c - y * s) for x, y, z in face], "wall") for face, _ in FRONT + _lining()])
    assert _revealed(source, names_, (*SCENE[:2], (0., 0., stretch))) == ([], 0, 0, len(found) // 4)


def test_a_door_is_a_part_of_the_outline_and_no_hole():
    door = {(1, 0), (2, 0), (1, 1), (2, 1)}
    sides = [(3., 0., "right"), (3., 1., "right"), (3., 2., "head"), (2., 2., "head"), (1., 2., "left"), (1., 1., "left"), (1., 0., "left")]
    source, names_ = _named(_sheet("wall", hole=door) + _lining(rim=sides)[:6])
    assert len(set(names_.values())) == 4 and _revealed(source, names_) == ([], 0, 0, 0)


@pytest.mark.parametrize("name", ("b_ring_s1", "f_rect_inarc"))
def test_a_bevel_around_the_window_is_looked_through(name):
    source = _beveled(name)
    context, places = _read(source), {k: v.position for k, v in source.vertices.items()}
    binding = _bound(context)
    patches, *counts = reveals(context, SCENE, binding)
    beveled = {face for strip in binding.strips for face in strip.patch.source_face_ids}
    assert (len(patches), *counts) == (4, 1, 0, 0) and not beveled & {f for p in patches for f in p.source_face_ids}
    # Read off the places: a reveal reaches from the bevel to the other side of the wall and touches no end of the wall.
    low, high = ([round(limit(p[i] for p in places.values()), 3) for i in range(3)] for limit in (min, max))
    corners = {face: [[round(c, 3) for c in places[v]] for v in ref.vertex_ids] for face, ref in source.faces.items()}
    assert {f for p in patches for f in p.source_face_ids} == {
        face for face, points in corners.items() if face not in beveled and len({p[1] for p in points}) == 2
        and any(p[1] in (low[1], high[1]) for p in points) and not any(p[i] in (low[i], high[i]) for p in points for i in (0, 2))}


def test_a_reveal_behind_a_ring_of_bevel_and_a_bevel_with_none_behind():
    for first in range(8):
        context, binding = _window(first)
        (reveal,), *counts = reveals(context, SCENE, binding)
        assert (set(reveal.source_face_ids), *counts) == ({f"f{i}" for i in range(16, 24)}, 1, 0, 0)
    source = context.source_snapshot
    open_ = replace(source, faces={k: f for k, f in source.faces.items() if int(k[1:]) < 16})
    context = _read(replace(open_, selected_face_ids=tuple(open_.faces)))
    strip, = binding.strips
    rails = tuple(tuple(side.edge_id for side in rail) for rail in (strip.rail_a, strip.rail_b))
    binding = bind_bevels(context, strips=(frozenset(strip.patch.source_face_ids),), junctions=(), contacts=(),
                          rails=(("RING", *rails, (), ()),))
    assert reveals(context, SCENE, binding) == ((), 0, 1, 0)


def test_the_house_of_an_artist_has_four_reveals_at_each_window():
    source = _artist()
    context = _read(source)
    patches, *counts = reveals(context, SCENE)
    assert (len(patches), *counts) == (24, 6, 0, 0)
    assert Counter(looks for patch in patches for looks in {_looks(source)[f] for f in patch.source_face_ids}) == {UP: 6, DOWN: 6, WALL: 12}


def _openings(source):
    """The free edges of the openings and all the others, each by the places of its ends."""
    context = _read(source)
    rims, free = opening_edges(context, SCENE), {edge for *_, edge in free_borders(context, SCENE)}
    return [[[source.vertices[v].position for v in source.edges[edge].vertex_ids] for edge in part] for part in (free & rims, free - rims)]


@pytest.mark.parametrize("lining,leans", (
    ([], (0., 30., 90.)), (_lining("wall"), (0., 30., 90.)), (_lining(), (0.,)), (_lining("ring"), (0.,)), (_lining("ring", STEP), (0.,)),
), ids=("none", "one patch with the wall", "four sides", "one ring", "a step"))
def test_the_free_edges_of_an_opening_are_told_from_the_outline_of_its_wall(lining, leans):
    for lean in leans:  # a skylight in a roof, a shaft in a floor
        c, s = cos(radians(lean)), sin(radians(lean))
        source, _ = _named([([(x, y * c + z * s, z * c - y * s) for x, y, z in face], label) for face, label in lining + FRONT])
        rims, stays = _openings(source)
        assert (len(rims), len(stays)) == (6, 14)
        assert all(1e-6 < x < 4. - 1e-6 and 1e-6 < y * s + z * c < 3. - 1e-6 for edge in rims for x, y, z in edge)


def test_an_edge_beside_a_face_without_area_belongs_to_the_opening_too():
    cell = [(0., 0., 1.), (1., 0., 1.), (1., 0., 2.), (0., 0., 2.)]  # left of the window: a triangle closes the gap beside it
    faces = [face for face in FRONT if {*face[0]} != {*cell}]
    assert len(faces) == len(FRONT) - 1
    faces += [([*cell[:2], (1., 0., 1.5), *cell[2:]], "wall"), ([(1., 0., 1.), (1., 0., 2.), (1., 0., 1.5)], "wall")]
    for angle in (0., 37.):
        source, names_ = _named(faces)
        rims, stays = _openings(moved(source, angle))
        assert (len(rims), len(stays)) == (6, 14)
        assert _revealed(moved(source, angle), names_, [turned(axis, angle) for axis in SCENE]) == ([], 0, 1, 0)


@pytest.mark.parametrize("top,tall,rims", ((2.8, 3., 0), (2.1, 3., 4)), ids=("a chimney", "a skirt of a roof"))
def test_the_narrow_rim_of_a_belt_is_a_hole_once_the_belt_leans_far(top, tall, rims):
    # A limit of DD-59: a hole in a level roof, a skirt with an open top and a pipe are one shape, more or less steep.
    square = lambda side, z: [(x * side / 2., y * side / 2., z) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    low, high = square(4., 0.), square(top, tall)
    belt = [([low[i], low[(i + 1) % 4], high[(i + 1) % 4], high[i]], "wall") for i in range(4)]
    opening, stays = _openings(_named(belt)[0])
    assert (len(opening), len(stays)) == (rims, 8 - rims) and all(z == tall for edge in opening for *_, z in edge)


def _strips(faces, rails, merged=()):
    """The mesh without the strips, with the borders around them, and these bound. rails: the places of (rail, rail, start, end).
    merged: the labels that are one patch without the borders, else a strip is a part of the wall."""
    source, names_ = _named(faces)
    at = {frozenset(source.vertices[v].position for v in edge.vertex_ids): key for key, edge in source.edges.items()}
    row = lambda places: tuple(at[frozenset(pair)] for pair in zip(places, places[1:]))
    alone = {**dict.fromkeys(rails, "wall"), **dict.fromkeys(merged, "merged")}
    context, plain = _read(source), _read(_named([(face, alone.get(label, label)) for face, label in faces])[0])
    assert plain.source_snapshot.edges.keys() == source.edges.keys()
    return plain, context, bind_bevels(
        context, strips=tuple(frozenset(f for f, label in names_.items() if label == name) for name in rails), junctions=(),
        contacts=(), rails=tuple(("OPEN" if sides[2] else "RING", *map(row, sides)) for sides in rails.values()))


@pytest.mark.parametrize("lining", ([], _lining(), _lining("ring")), ids=("none", "four sides", "one ring"))
def test_a_border_laid_around_a_bevel_does_not_hide_the_opening_it_runs_into(lining):
    """The strip goes from the window to the end of the wall: with its borders no patch goes around the window."""
    x, y, z = XS[:2], 0., ZS[1:3]
    cell = {(a, y, b) for a in x for b in z}
    faces = [(face, "strip" if {*map(tuple, face)} == cell else label) for face, label in FRONT + lining]
    low, high, end, rim = [(a, y, z[0]) for a in x], [(a, y, z[1]) for a in x], [(x[0], y, b) for b in z], [(x[1], y, b) for b in z]
    plain, context, binding = _strips(faces, {"strip": (low, high, end, rim)})
    assert len(binding.strips) == 1 and opening_edges(context, SCENE, binding) == set()
    edges = opening_edges(context, SCENE, binding, plain)
    free = {edge for *_, edge in free_borders(context, SCENE)}
    assert len(edges & free) == 6 and edges == opening_edges(plain, SCENE)


def test_a_room_behind_a_beveled_edge_is_no_part_of_the_opening():
    """A window almost as large as the room, a bevel between its reveals and the room, the back of the room open. Without the
    borders of the bevel the room and the reveals are one patch: a window that is read with them is not read again."""
    rows = _plane(0.), _plane(.5), _plane(.55, .05), _plane(.55, .2), _plane(3., .2)
    faces = [face for label, *pair in zip(("ring", "strip", "room", "room"), rows, rows[1:]) for face in _lining(label, pair)]
    sides = [[put(x, z) for x, z, _ in RIM + RIM[:1]] for put in rows[1:3]]
    plain, context, binding = _strips(FRONT + faces, {"strip": (*sides, (), ())}, merged=("ring", "strip", "room"))
    assert [set(patch.source_face_ids) for patch in reveals(context, SCENE, binding)[0]] == [{f"f{i}" for i in range(10, 16)}]
    edges, free = opening_edges(context, SCENE, binding), {edge for *_, edge in free_borders(context, SCENE)}
    assert len(edges) == 18 and len(free) == 20 and not edges & free and len(free & opening_edges(plain, SCENE)) == 6
    assert opening_edges(context, SCENE, binding, plain) == edges


@pytest.mark.parametrize("soffit", (False, True), ids=("none", "one"))
def test_an_outline_over_the_bevels_is_no_opening_without_them(soffit):
    """A cornice that leans out, its corners cut by bevels: with the bevels each wall has an outline of its own. Without them
    the narrow rim is a hole, the limit above, but not one in a flat wall. A soffit at the rim looks straight into the hole."""
    ring = lambda side, z: [(x * side, y * side, z) for x, y in (
        (-.9, -1), (.9, -1), (1, -.9), (1, .9), (.9, 1), (-.9, 1), (-1, .9), (-1, -.9))]
    low, high = ring(2., 0.), ring(1., 1.)
    faces = [([low[i], low[(i + 1) % 8], high[(i + 1) % 8], high[i]], f"strip{i}" if i % 2 else f"wall{i}") for i in range(8)]
    rails = {f"strip{i}": ([low[i], high[i]], [low[(i + 1) % 8], high[(i + 1) % 8]], [low[i], low[(i + 1) % 8]], [high[i], high[(i + 1) % 8]])
             for i in range(1, 8, 2)}
    faces += [([high[0], high[1], *((x, y - .5, z) for x, y, z in high[1::-1])], "wall0")] if soffit else []
    plain, context, binding = _strips([(face, label if label in rails else "wall") for face, label in faces], rails)
    assert len(binding.strips) == 4 and len(opening_edges(plain, SCENE)) == (10 if soffit else 8)
    assert opening_edges(context, SCENE, binding) == opening_edges(context, SCENE, binding, plain) == set()


def test_the_rims_of_the_walls_around_a_house_are_no_openings():
    for walls, more in ((lambda k: "wall", ()), (lambda k: "wall", CORNER), (lambda k: f"wall{k}", ())):
        rims, stays = _openings(_named([face for face in _house(walls, "gone") if face[1].startswith("wall")], more)[0])
        assert (len(rims), len(stays)) == (24, 32) and all(1. <= z <= 2. for edge in rims for *_, z in edge)


@pytest.mark.parametrize("name", ("b_ring_s1", "f_rect_inarc"))
def test_the_bevel_around_an_opening_belongs_to_it(name):
    source = _beveled(name)
    deep = max(v.position[1] for v in source.vertices.values())
    front = {k: f for k, f in source.faces.items() if any(source.vertices[v].position[1] != deep for v in f.vertex_ids)}
    context = _read(replace(source, faces=front, selected_face_ids=tuple(front)))  # no wall behind: the ends of a bevel are free
    binding, topology = _bound(context), context.topology_snapshot
    edges = opening_edges(context, SCENE, binding)
    around = {edge for strip in binding.strips for loop in strip.patch.loop_ids for use in topology.loops[loop].patch_chain_ids
              for edge in topology.chains[topology.patch_chains[use].chain_id].source_edge_ids}
    assert around and around <= edges


def test_the_bevels_of_a_house_without_windows_are_no_openings():
    context = _read(_beveled("a_cube_s1"))
    binding = _bound(context)
    assert len(binding.strips) == 12 and opening_edges(context, SCENE, binding) == set()


# --------------------------------------------------------------------------- the patches like another one


def _alike(source, labels, to_scene=SCENE, binding=NO_BEVELS):
    """{the label of a patch: the labels of the patches that have all its kinds of corners}"""
    context = _read(source)
    corners = patch_corners(context, to_scene, binding)
    name = {patch: labels[context.topology_snapshot.patches[patch].source_face_ids[0]] for patch in corners}
    return {name[patch]: {name[other] for other, kinds in corners.items() if own <= kinds} for patch, own in corners.items()}


def _grounds(faces):
    """The house with the ground around it and the eaves under its roof: every wall meets level surfaces, as a jamb does."""
    rim = [(x, y) for (x, y, z) in next(face for face, label in faces if label == "floor")][::-1]
    out = lambda p, k, z: (2. + (p[0] - 2.) * k, 2. + (p[1] - 2.) * k, z)
    level = [face for z, k, label in ((0., 2., "ground"), (3., 1.2, "eaves")) for a, b in zip(rim, rim[1:] + rim[:1])
             for face in (([out(a, k, z), out(b, k, z), (*b, z), (*a, z)][::1 if z == 0. else -1], label),)]
    return [face for face in faces if face[1] not in ("floor", "roof")] + level


def test_the_patches_like_a_reveal_are_the_reveals_of_the_other_windows():
    sills, heads, sides = ({f"{side}{k}" for side in kind for k in range(4)} for kind in (("sill",), ("head",), ("left", "right")))
    walls, expected = {f"wall{k}" for k in range(4)}, {}
    for kind in (sills, heads, sides, walls):
        expected.update(dict.fromkeys(kind, kind))
    house = _house(lambda k: f"wall{k}")
    source, names_ = _named(house)
    assert {k: v for k, v in _alike(source, names_).items() if k not in ("roof", "floor")} == expected
    source, names_ = _named(_grounds(house))
    assert _alike(source, names_) == {**expected, "ground": {"ground"}, "eaves": {"eaves"}}
    assert _alike(moved(source, 37., 60.), names_, [turned(axis, 37.) for axis in SCENE]) == {**expected, "ground": {"ground"}, "eaves": {"eaves"}}


def test_a_wall_without_windows_is_like_the_others_and_not_like_a_jamb():
    alike = _alike(*_named(_grounds(_house(lambda k: f"wall{k}", windows=(0, 2)))))
    assert alike["wall1"] == {f"wall{k}" for k in range(4)} and alike["wall0"] == {"wall0", "wall2"}
    assert alike["left0"] == {"left0", "right0", "left2", "right2"}


def test_the_size_is_not_asked():
    large = [([(100. + 3. * x, 7. * y, 5. * z) for x, y, z in face], label + "!") for face, label in FRONT + _lining()]
    alike = _alike(*_named(FRONT + _lining() + large))
    assert {side: alike[side] for side in ("sill", "head", "left")} == {
        "sill": {"sill", "sill!"}, "head": {"head", "head!"}, "left": {"left", "left!", "right", "right!"}}


def test_a_bevel_does_not_hide_the_corner_behind_it():
    source = _beveled("b_ring_s1")
    context = _read(source)
    binding = _bound(context)
    corners, found = patch_corners(context, SCENE, binding), {patch.id for patch in reveals(context, SCENE, binding)[0]}
    assert not {strip.patch.id for strip in binding.strips} & corners.keys()
    assert sorted(sum(corners[patch] <= corners[other] for other in corners) for patch in found) == [1, 1, 2, 2]
    plain = patch_corners(_read(_named(FRONT + _lining() + BACK)[0]), SCENE)
    assert {frozenset(corners[patch]) for patch in found} <= {frozenset(kinds) for kinds in plain.values()}


@pytest.mark.parametrize("cuts", ((0, 2, 4, 6), tuple(range(8)), (1, 3)), ids=("the corners", "every edge", "two sides"))
def test_a_bevel_the_artist_parted_answers_around_a_window_as_a_whole_one(cuts):
    """The seams of the artist part the ring around a window into strips end to end: the reveal, the opening and the kinds of
    the corners are those of the ring, and no strip has a corner of its own."""
    whole, ring = _window(0)
    source = whole.source_snapshot
    edge = {frozenset(e.vertex_ids): k for k, e in source.edges.items()}
    across = {i: (edge[frozenset((f"a{i}", f"b{i}"))],) for i in range(8)}
    context = _read(replace(source, marks=source.marks + tuple(SourceMark(SourceMarkKind.SEAM, *across[i]) for i in cuts)))
    pieces = [[i % 8 for i in range(a, b)] for a, b in zip(cuts, (*cuts[1:], cuts[0] + 8))]
    binding = bind_bevels(
        context, strips=tuple(frozenset(f"f{i}" for i in piece) for piece in pieces), junctions=(), contacts=(), rails=tuple(
            ("OPEN", *(tuple(edge[frozenset((f"{row}{i}", f"{row}{(i + 1) % 8}"))] for i in piece) for row in "ab"),
             across[piece[0]], across[(piece[-1] + 1) % 8]) for piece in pieces))
    assert len(binding.strips) == len(cuts) and not any(fold for fold, *_ in seam_corners(context, SCENE, binding))
    (patch,), *counts = reveals(context, SCENE, binding)
    assert ((patch.id,), *counts) == (tuple(p.id for p in reveals(whole, SCENE, ring)[0]), 1, 0, 0)
    assert opening_edges(context, SCENE, binding) == opening_edges(whole, SCENE, ring).union(*(across[i] for i in cuts))
    assert patch_corners(context, SCENE, binding) == patch_corners(whole, SCENE, ring)


def test_an_inner_corner_is_another_kind_than_an_outer_one():
    plan = (0., 0.), (4., 0.), (4., 2.), (2., 2.), (2., 4.), (0., 4.)  # the third corner of the house looks inwards
    walls = [([(*a, 0.), (*b, 0.), (*b, 3.), (*a, 3.)], f"wall{k}") for k, (a, b) in enumerate(zip(plan, plan[1:] + plan[:1]))]
    alike = _alike(*_named(walls))
    assert alike["wall2"] == alike["wall3"] == {"wall2", "wall3"} and alike["wall0"] == {f"wall{k}" for k in range(6)}


def test_the_eaves_are_another_kind_than_the_verge_and_a_squashed_house_has_the_same_kinds():
    def house(tall=1.):
        gable = [(0., 0., 0.), (4., 0., 0.), (4., 0., 3.), (2., 0., 5.), (0., 0., 3.)]
        back = [(x, 6., z) for x, _, z in gable]
        sides = [([a, c, d, b], label) for (a, b), (c, d), label in zip(
            zip(gable, gable[1:] + gable[:1]), zip(back, back[1:] + back[:1]), ("", "long1", "roof1", "roof0", "long0")) if label]
        faces = [(gable, "gable0"), (back[::-1], "gable1"), *sides]
        return _named([([(x, y, z * tall) for x, y, z in face], label) for face, label in faces])

    pairs = {kind: {kind + "0", kind + "1"} for kind in ("long", "gable", "roof")}
    assert _alike(*house()) == {name: pairs[name[:-1]] for name in set().union(*pairs.values())}
    # The object squashes a tall mesh: its roof stands at 84 degrees in the mesh and at 45 in the scene.
    assert patch_corners(_read(house(10.)[0]), (*SCENE[:2], (0., 0., .1))) == patch_corners(_read(house()[0]), SCENE)


def test_a_patch_without_corners_has_none():
    assert patch_corners(_read(_named(FRONT)[0]), SCENE) == {}
    assert patch_corners(_read(_named(FRONT + _pane("pane"))[0]), SCENE) == {}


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


@pytest.mark.parametrize("source", (
    _artist(), _named(_house(lambda k: "wall", "ring{1}"), CORNER)[0], _named(WINDOWS["a step in the reveal"][0])[0], _mullion()[0],
), ids=("house", "one strip", "window", "mullion"))
def test_names_order_and_place_decide_nothing_of_a_reveal(source):
    def answers(mesh, scene=SCENE, back=None):
        """By the names of `source`; `back` gives them for the faces of a mesh under other names."""
        context = _read(mesh)
        patches, *counts = reveals(context, scene)
        faces = {patch.id: frozenset(back[f] if back else f for f in patch.source_face_ids)
                 for patch in context.topology_snapshot.patches.values()}
        corners = patch_corners(context, scene)
        like = {faces[patch]: {faces[other] for other, kinds in corners.items() if own <= kinds} for patch, own in corners.items()}
        return {faces[patch.id] for patch in patches}, *counts, like

    known = answers(source)
    assert known[0] and all(answers(mesh) == known for mesh in _orders(source))
    assert answers(moved(source, 37., 40.), [turned(axis, 37.) for axis in SCENE]) == known
    for other in (named(source, how) for how in NAMES):  # in the order of the source
        assert answers(other, back=dict(zip(other.faces, source.faces, strict=True))) == known


@pytest.mark.parametrize("source", (_artist(), _round_window(), _pipe()), ids=("house", "window", "pipe"))
def test_names_order_and_place_decide_nothing_of_a_border(source):
    known = _borders(source)
    assert len(set(known.values())) >= 2
    assert all(_borders(mesh) == known for mesh in _orders(source))
    assert _borders(moved(source, 37., 40.), [turned(axis, 37.) for axis in SCENE]) == known
    for other in (named(source, how) for how in NAMES):  # in the order of the source
        back = dict(zip(other.edges, source.edges, strict=True))
        assert {back[edge]: side for edge, side in _borders(other).items()} == known
