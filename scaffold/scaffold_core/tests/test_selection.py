"""
Layer: tests

Rules:
- The corners at the seams of the user, the answer of pipeline/selection.py to the command that selects them.
- Every mesh is built here or lies in the repository; no number comes from a local scene.
- `_answers` holds for each of them that every edge of a seam of two patches answers, and answers once, and that a row
  is edges in a row.
- No production logic here.
"""

from collections import Counter
from dataclasses import replace
from math import atan, degrees, radians, tan

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_1_topology.model import SelfSeamKind
from scaffold_core.layer_1_topology.queries import self_seam_kinds
from scaffold_core.layer_3_relations.model import DihedralKind, RunCornerKind
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.pipeline.selection import seam_corners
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


def _answers(source, to_scene=SCENE):
    """The rows of the rule as (fold, lean, source edges)."""
    context = _read(source)
    edges = {seam.chain_id: [s.source_edge_id for s in context.geometry_facts.chain_facts[seam.chain_id].segments]
             for seam in context.relation_snapshot.patch_adjacencies.values()}
    rows = [(fold, lean, tuple(edges[seam.chain_id][i] for i in row))
            for fold, lean, seam, row in seam_corners(context, to_scene)]
    assert Counter(e for *_, row in rows for e in row) == Counter(e for chain in edges.values() for e in chain)
    assert all((b - a) % len(edges[seam.chain_id]) == 1 for *_, seam, row in seam_corners(context, to_scene)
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
