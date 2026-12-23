"""
Layer: tests

Rules:
- A line of the user (G0 DD-57) moves no foot: the quilt stands at the height, the turn and the U it has without the word.
- A press without Blender up to the rows of the map. The map before it is the one that the press without the word wrote.
"""

from dataclasses import replace
from itertools import pairwise
from types import SimpleNamespace as Record

import pytest

from scaffold_core.layer_5_runtime import uv_transfer
from scaffold_core.layer_5_runtime.lines import held_sites
from scaffold_core.layer_5_runtime.uv_quality import storage_step
from scaffold_core.pipeline import height_layout
from scaffold_core.pipeline.height_layout import make_height_layout, moved_corners
from scaffold_core.pipeline.quilt_place import place_quilts
from scaffold_core.tests.test_filter_switches import UP
from scaffold_core.tests.test_names_decide_nothing import named
from scaffold_core.tests.test_quilt_place import _loops, _Map, _near, _result, _row as _charts
from scaffold_core.tests.test_straight_fill import IDENTITY, _names, _pair, _press, _under
from scaffold_core.tests.test_straight_lines import _marked, _panels, _row, _solved, _three, _walls, _wave


def _rows(press):
    """The faces of the written map, in the order of their vertices."""
    uv = press.mesh.uv_layers.active.uv
    return {face: [tuple(uv[i].vector) for i in press.mesh.polygons[int(face[1:])].loop_indices] for face in press.source.faces}


def _laid(source, mode, up):
    source = named(source, "of Blender")
    result = _solved(source, mode, mode == "S", up)
    layout = make_height_layout(source, result, mode="NEAREST", matrix_world=IDENTITY, up=up or UP)
    press = _press(source, mode, up, result, layout)
    press.aligned = {key: row["aligned"] for key, row in layout(_rows(press))[1]["charts"].items()}
    return press


def _foot(source, tops, foot, mode="U", up=UP, aligned=True):
    """How far the foot goes in the map of the layout and in the working map, in steps of its float32, by the word on these tops."""
    name = dict(zip(source.vertices, named(source, "of Blender").vertices))
    base, line = _laid(source, mode, up), _laid(_marked(source, *tops), mode, up)
    assert [outcome.reason for outcome in line.result.line_outcomes if not outcome.reason]
    assert {*base.aligned.values(), *line.aligned.values()} == {aligned}
    was, fresh = _rows(base), _rows(line)
    area = dict.fromkeys(was, 1.)  # of one size, so that the many corners of the wave are the many here too
    now, _, notes = place_quilts(line.source, line.result, line.aligned, fresh,
                                 was, {face: [(*uv, 1.) for uv in row] for face, row in was.items()}, area, 1.)
    assert now != was and not notes
    wanted, moved = {name[vertex] for vertex in foot}, []
    for rows in (fresh, now):
        pairs = [(p, q) for face, ref in line.source.faces.items() for v, p, q in zip(ref.vertex_ids, was[face], rows[face])
                 if v in wanted]
        step = storage_step(max(abs(x) for p, _ in pairs for x in p))
        assert len(pairs) >= len(wanted) > 1
        moved.append([max(abs(p[k] - q[k]) for p, q in pairs) / step for k in (0, 1)])
    return moved


def _check_foot(*args, **options):
    """The height is that of the layout, with a working map or without one. U is that of the map before."""
    (_, new), (along, up) = _foot(*args, **options)
    assert max(new, along, up) <= 2., (new, along, up)


@pytest.mark.parametrize("mode", "US")
@pytest.mark.parametrize("count", (1, 2, 3))
def test_the_foot_of_three_walls_stays_under_the_line_of_their_tops(count, mode):
    source, tops, _ = _three()
    _check_foot(source, tops[:count], [vertex for vertex in source.vertices if vertex.endswith("_0")], mode)


@pytest.mark.parametrize("mode", "US")
@pytest.mark.parametrize("side", (1., -1.))
def test_a_top_that_bulges_to_one_side_takes_five_votes_of_six_along(side, mode):
    # Three quads one over the other: of the six ends of the upright edges only the lowest did not move.
    corners = (0., 2.), (4., 2.1)
    source, tops, _ = _walls([(at[0], at) for at in corners], [[(x, z + .15 * side) for x, z in _wave(*corners, 8, 0.)]])
    _check_foot(source, tops, [vertex for vertex in source.vertices if vertex.endswith("_0")], mode)


@pytest.mark.parametrize("mode", "US")
def test_walls_of_one_column_stand_on_their_foot_while_their_joints_slide(mode):
    # No corner is left to the fill: what moved are the joints and the stations on them.
    source, tops, _ = _walls([(x, (x, 2. + (.2 if 0 < x < 5 else 0.))) for x in range(6)], [[]] * 5, folded=False)
    _check_foot(source, tops, [vertex for vertex in source.vertices if vertex.endswith("_0")], mode)


@pytest.mark.parametrize("mode", "US")
@pytest.mark.parametrize("rise", (0., .4, 1.5))
def test_a_wall_of_one_row_whose_tops_all_move_stands_on_its_foot(rise, mode):
    # From the foot straight to the wave: no upright edge but the two sides kept both of its ends.
    top = [(0., 2.), *_wave((0., 2.), (4., 2. + rise), 8, .3), (4., 2. + rise)]
    points, tops, foot = _row("t", top) | _row("a", [(x, 0.) for x, _ in top]), [f"t{i}" for i in range(9)], [f"a{i}" for i in range(9)]
    source = _panels(points, *((a, b, d, c) for (a, b), (c, d) in zip(pairwise(foot), pairwise(tops))))
    _check_foot(source, [tops], foot, mode)


@pytest.mark.parametrize("mode", "US")
def test_a_wall_without_an_upright_edge_stands_on_its_foot(mode):
    # Its sides lean to each other. The four corners alone say how the wall stands, as all do without the word.
    top = [(1., 2.), *_wave((1., 2.), (5., 2.), 8, .3), (5., 2.)]
    tops = [f"t{i}" for i in range(9)]
    source = _panels({**_row("t", top), "a": (0., 0.), "b": (6., 0.)}, ["a", "b", *tops[::-1]])
    _check_foot(source, [tops], "ab", mode)


@pytest.mark.parametrize("mode", "US")
def test_a_floor_with_a_straight_edge_stays_where_it_lay(mode):
    # It has no height: the map before it alone says where it lies, by the corners that the line did not move.
    top = [(0., 2., 1.), *((x, y, 1.) for x, y in _wave((0., 2.), (4., 2.6), 8, .3)), (4., 2.6, 1.)]
    tops = [f"t{i}" for i in range(9)]
    source = _panels({**_row("t", top), "a": (0., 0., 1.), "b": (4., 0., 1.)}, ["a", "b", *tops[::-1]])
    (_, _), stays = _foot(source, [tops], "ab", mode, aligned=False)
    assert max(stays) <= 2., stays


def test_where_nothing_of_the_old_quilt_kept_its_place_all_of_it_votes():
    """The small wall f0 with the line is sewn to the larger quilt f1 f2, whose corners are all left to the fill: that one
    places the new quilt, and it has no other corners than these."""
    walls = _charts(0, 1, 3, 5)
    m = _Map(_loops(3), {"line": ("f0",), "large": ("f1", "f2")}, {**walls, "f0": tuple((u - 3., v) for u, v in walls["f0"])})
    edge, = (key for key, ref in m.source.edges.items() if {*ref.vertex_ids} == {1, 3})
    result = _result(dict.fromkeys(walls, "large"))
    result.line_outcomes = [Record(reason="", island_id="large", source_edge_ids=(edge,))]
    result.vertices = [Record(patch_id="f0", vertex_id=v, source_vertex_id=v) for v in range(4)]
    result.vertex_by_face_corner, result.constraints = {(f, v): v for f, loop in _loops(3).items() for v in loop}, ()
    assert moved_corners(m.source, result) >= {(f, v) for f, v in result.vertex_by_face_corner if f != "f0"}
    fresh = {f: tuple((u + 4., v) for u, v in row) for f, row in walls.items()}
    now, _, _ = place_quilts(m.source, result, {"large": True}, fresh, m.rows, m.home, dict.fromkeys(walls, 1.), 1.)
    assert _near(now, walls)


def _two_quilts():
    """Two quilts: the first with a laid line, the second with a refused one."""
    (first, tops, sides), (other, others, _) = _three(), _walls([(x, (x, 2.)) for x in (20., 24.)], [_wave((20., 2.), (24., 2.), 8)])
    points = {**{v: ref.position for v, ref in first.vertices.items()}, **{f"o{v}": ref.position for v, ref in other.vertices.items()}}
    faces = [ref.vertex_ids for ref in first.faces.values()], [[f"o{v}" for v in ref.vertex_ids] for ref in other.faces.values()]
    source = _panels(points, *faces[0], *faces[1], seams=[pair for side in sides[1:-1] for pair in pairwise(side)])
    return first, source, _solved(_marked(source, tops[0], [f"o{v}" for v in others[0][3:6]]))


def test_only_a_laid_line_moves_corners_and_only_in_its_quilt():
    first, source, result = _two_quilts()
    assert sorted(outcome.reason for outcome in result.line_outcomes) == ["", "LINE_PARTIAL_RUN"]
    moved = moved_corners(source, result)
    assert moved and {v for _, v in moved} <= first.vertices.keys() and {f"{v[:-1]}0" for _, v in moved}.isdisjoint(v for _, v in moved)
    assert moved_corners(source, _solved(source)) == set()


def test_a_side_that_ends_at_an_end_of_the_line_votes_with_its_middle_too():
    top = [(0., 2.), *_wave((0., 2.), (4., 2.), 8), (4., 2.)]
    source = _panels({**_row("t", top), "a": (0., 0.), "m": (0., 1.), "b": (4., 0.)}, ["a", "b", *(f"t{i}" for i in reversed(range(9))), "m"])
    source = _marked(source, [f"t{i}" for i in range(9)])
    result = _solved(source)
    assert [outcome.reason for outcome in result.line_outcomes] == [""]
    assert {"m"} == {site.source_vertex_id for quilt in result.constraints for run in quilt.runs for site in run.stations if run.kind == "SHARED_A"}
    assert {vertex for _, vertex in moved_corners(source, result)} == {f"t{i}" for i in range(1, 8)}
    # A vertex inside a run may have no one corner of its patch: then it is nobody's.
    gone = [replace(quilt, runs=tuple(replace(run, stations=(None,) * len(run.stations)) for run in quilt.runs)) for quilt in result.constraints]
    assert {vertex for _, vertex in moved_corners(source, replace(result, constraints=gone))} == {f"t{i}" for i in range(1, 8)}
    known, held = held_sites(result), held_sites(replace(result, constraints=gone))
    assert held < known | {None} and {pin.source_vertex_id for pin in result.vertices if (pin.patch_id, pin.vertex_id) in known - held} >= {"m"}


def test_the_foot_of_a_wall_votes_for_the_height_though_its_top_is_moved():
    # Four walls of 1 x 2 m side by side. The line moved the tops of three, and the fourth lies 1 dm higher in the map.
    corners = (0., 0.), (1., 0.), (1., 2.), (0., 2.)
    points = {4 * i + k: (2. * i + x, 0., z) for i in range(4) for k, (x, z) in enumerate(corners)}
    faces = {f"f{i}": tuple(range(4 * i, 4 * i + 4)) for i in range(4)}
    uv = {f"f{i}": [(2. * i + x, z + .1 * (i == 3)) for x, z in corners] for i in range(4)}
    moved = {(f"f{i}", 4 * i + k) for i in range(3) for k in (2, 3)}
    assert height_layout._placement(faces, points, {v: at[2] for v, at in points.items()}, uv, 1., moved=moved) == pytest.approx((0., 1., 0., None))


def test_only_the_quilt_with_a_laid_line_is_asked_about_it(monkeypatch):
    first, source, result = _two_quilts()
    lined = {f for f, ref in source.faces.items() if first.vertices.keys() >= {*ref.vertex_ids}}
    assert {*uv_transfer._lined_faces(result)} == lined < source.faces.keys()
    cells, asked = [((f, 0), (f, i), (f, i + 1)) for f in source.faces for i in (1, 2)], []
    monkeypatch.setattr(uv_transfer, "turn_diagonals", lambda _, corners, near: asked.append((corners, near)) or [cell[::-1] for cell in near])
    corners = {(f, i): None for f in uv_transfer._lined_faces(result) for i in range(4)}
    assert uv_transfer._turned(result, corners, [*cells]) == [cell[::-1] if cell[0][0] in lined else cell for cell in cells]
    assert asked == [(corners, [cell for cell in cells if cell[0][0] in lined])]


def test_a_quilt_that_kept_its_old_map_holds_no_line_also_where_that_map_is_straight():
    # The press gave the user nothing there, and an accepted word would keep that quilt from every later solve.
    _, line, _ = _pair(*_under())
    assert _names(line) == [("", ())] * 2
    line.info["quality"]["island:0"]["verdict"] = "RETAINED"
    assert _names(line) == [("LINE_NOT_STRAIGHT", ("RETAINED", line.info["quality"]["island:0"]["refinement"]))] * 2
