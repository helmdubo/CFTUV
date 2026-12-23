"""
Layer: tests

Rules:
- A quilt stands where the user left it in the working map. Every "nothing changed" is paired with an edit of the
  mesh after which the wall must grow.
- The map before the press is a stored one: `_moved` edits it the way an editor does and rounds it to float32.
- No production logic here.
"""

import cmath
from itertools import product
from math import cos, hypot, radians, sin
from struct import pack, unpack
from types import SimpleNamespace

import pytest

from scaffold_core.layer_0_source.snapshot import MeshEdgeRef, MeshFaceRef, MeshVertexRef, SourceMeshSnapshot
from scaffold_core.layer_5_runtime.uv_quality import closed
from scaffold_core.pipeline.height_layout import make_height_layout
from scaffold_core.pipeline.quilt_place import place_quilts

SCENE = ((1., 0., 0., 0.), (0., 1., 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))
UPRIGHT = (0, 0), (1, 0), (1, 1), (0, 1)


def _stored(rows):
    return {f: tuple(unpack("2f", pack("2f", *p)) for p in row) for f, row in rows.items()}


def _mesh(loops, points=()):
    edges, faces = {}, {}
    for f, loop in loops.items():
        ids = tuple(edges.setdefault(frozenset(side), f"e{len(edges)}") for side in zip(loop, loop[1:] + loop[:1]))
        faces[f] = MeshFaceRef(f, tuple(loop), ids)
    return SourceMeshSnapshot("walls", {v: MeshVertexRef(v, p) for v, p in dict(points).items()},
                              {e: MeshEdgeRef(e, tuple(side)) for side, e in edges.items()}, faces, tuple(faces))


def _result(quilt_by_face):
    return SimpleNamespace(patch_by_source_face={f: f for f in quilt_by_face},
                           assembly=SimpleNamespace(island_by_patch_id=quilt_by_face))


def _loops(count):
    """Walls in a row: wall k stands between the columns k and k + 1, bottom vertices even."""
    return {f"f{k}": (2 * k, 2 * k + 2, 2 * k + 3, 2 * k + 1) for k in range(count)}


def _row(*columns, high=.5, low=0.):
    """The charts of the row. A column is its U, or its U at the bottom and at the top."""
    ends = [c if isinstance(c, tuple) else (c, c) for c in columns]
    return {f"f{k}": ((a[0], low), (b[0], low), (b[1], high), (a[1], high))
            for k, (a, b) in enumerate(zip(ends, ends[1:]))}


def _area(row):
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(row, row[1:] + row[:1]))) / 2


def _moved(rows, angle=0, size=1., shift=0j, mirrored=False, only=None):
    turn = {0: 1, 90: 1j, 180: -1, 270: -1j}.get(angle) or cmath.rect(1., radians(angle))
    return {f: row if only and f not in only else _stored({f: [(z.real, z.imag) for p in row for z in (
        turn * size * (complex(*p).conjugate() if mirrored else complex(*p)) + shift,)]})[f] for f, row in rows.items()}


class _Map:
    """A working map: `rows` is what the user sees and edits, `home` what the last press wrote beside it."""

    def __init__(self, loops, quilts, fresh, scale=1., **options):
        self.source, self.rows, self.home = _mesh(loops), None, None
        self.press(quilts, fresh, scale, **options)

    def press(self, quilts, fresh, scale=1., aligned=True, areas=None, retained=(), density=False):
        fresh = _stored(fresh)
        areas = areas or {f: _area(row) / scale**2 for f, row in fresh.items()}
        result = _result({f: q for q, fs in quilts.items() for f in fs})
        if self.rows is None:
            self.rows = fresh
            self.home = {f: tuple((*p, *unpack("f", pack("f", scale))) for p in row) for f, row in fresh.items()}
            return ()
        self.rows, self.home, notes = place_quilts(self.source, result, dict.fromkeys(quilts, aligned), fresh,
                                                   self.rows, self.home, areas, scale, retained, density)
        assert self.rows == _stored(self.rows) and {f: len(r) for f, r in self.home.items()} == {
            f: len(r) for f, r in fresh.items()}
        return notes


def _bits(rows):
    return {f: pack(f"{2 * len(row)}f", *(x for p in row for x in p)) for f, row in rows.items()}


def _near(rows, others, faces=None):
    faces = faces or list(rows)
    return closed([p for f in faces for p in rows[f]], [p for f in faces for p in others[f]])


ONE = {"q": ("f0", "f1", "f2")}
WALLS = _row(0, .7, 1.1, 2.)
LONGER = _row(0, .7, 1.1, 2.6)
HANDS = [dict(angle=a, size=s, shift=d, mirrored=m) for a, s, d, m in product(
    (0, 37, 90, 180), (.2, 1., 4.), (0j, 30 - 7.3j), (False, True))]


@pytest.mark.parametrize("hand", HANDS, ids=lambda h: "{angle} x{size} {shift} {mirrored}".format(**h))
def test_the_hand_of_the_user_stays_and_the_wall_grows_in_its_place(hand):
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = edited = _moved(m.rows, **hand)
    for _ in range(10):
        assert m.press(ONE, WALLS) == () and _bits(m.rows) == _bits(edited)
    assert m.press(ONE, LONGER) == ()
    assert _near(m.rows, _moved(_stored(LONGER), **hand)) and m.rows["f2"] != edited["f2"]
    grown = m.rows
    for _ in range(10):
        assert m.press(ONE, LONGER) == () and m.rows == grown
    # The home is the pose before the hand: the shape is safe wherever the user keeps the quilt.
    assert {f: tuple(p[:2] for p in row) for f, row in m.home.items()} == _stored(LONGER)


def test_a_quilt_that_nobody_moved_stands_as_the_layout_put_it():
    m = _Map(_loops(3), ONE, WALLS)
    for _ in range(10):
        assert m.press(ONE, WALLS) == () and m.rows == _stored(WALLS)
    m.rows = {**m.rows, "f0": ((-0., -0.), *m.rows["f0"][1:])}  # equal is not enough: the bits stay
    before = _bits(m.rows)
    assert m.press(ONE, WALLS) == () and _bits(m.rows) == before != _bits(_stored(WALLS))
    higher = _row(0, .7, 1.1, 2.6, low=.25, high=1.)
    assert m.press(ONE, higher) == () and m.rows == _stored(higher)  # its height is the height of the layout


@pytest.mark.parametrize("aligned", (True, False))
def test_a_wall_that_grows_to_the_left_keeps_the_corners_it_had(aligned):
    # The layout puts the left end at U=0 and a floor at its own datum. Both moved every old corner.
    m = _Map(_loops(3), ONE, _row(0, 1, 2, 4), aligned=aligned)
    assert m.press(ONE, _row(0, 1.75, 2.75, 4.75, low=.25, high=.75), aligned=aligned) == ()
    assert m.rows == (_row(-.75, 1, 2, 4, low=.25, high=.75) if aligned else _row(-.75, 1, 2, 4))
    before = m.rows
    assert m.press(ONE, _row(0, 1.75, 2.75, 4.75, low=.25, high=.75), aligned=aligned) == () and m.rows == before


@pytest.mark.parametrize("hand", (dict(), dict(angle=90, shift=3 - 2j), dict(size=2., shift=3 - 2j, mirrored=True)))
@pytest.mark.parametrize("columns", ((0, 1), (0, 1, 2, 4)))
def test_one_dragged_vertex_moves_nothing_else_and_is_named(columns, hand):
    # In a single wall two sides of four hang on one vertex: half of the sides is wrong, a quarter of the corners.
    walls, faces = _row(*columns), tuple(_row(*columns))
    for vertex in range(2 * len(columns)):
        m = _Map(_loops(len(faces)), {"q": faces}, walls)
        m.rows = placed = _moved(m.rows, **hand)
        m.rows = {f: tuple((u + .375, v + .25) if x == vertex else (u, v) for x, (u, v) in zip(loop, placed[f]))
                  for f, loop in _loops(len(faces)).items()}
        touched = tuple(f for f, loop in _loops(len(faces)).items() if vertex in loop)
        assert m.press({"q": faces}, walls) == (("PLACE_RESHAPED", "q", touched),)
        assert m.rows == placed
        assert m.press({"q": faces}, walls) == () and m.rows == placed


@pytest.mark.parametrize("count", (1, 2, 3))
def test_an_edge_that_the_user_dragged_does_not_scale_the_wall(count):
    # The edge of a single wall, or the top of a row, is exactly half of the corners. The other half did not move.
    walls, faces = _row(*range(count + 1)), tuple(_loops(count))
    for side, value in ((0, 0), (0, count), (1, 0.), (1, .5)):
        for by in (.375, -.25):
            m = _Map(_loops(count), {"q": faces}, walls)
            m.rows = {f: tuple(tuple(x + by * (k == side and p[side] == value) for k, x in enumerate(p)) for p in row)
                      for f, row in m.rows.items()}
            touched = tuple(f for f in faces if m.rows[f] != _stored(walls)[f])
            assert touched and m.press({"q": faces}, walls) == (("PLACE_RESHAPED", "q", touched),)
            assert m.rows == _stored(walls)


@pytest.mark.parametrize("vertices", ((0, 3, 4), (0, 3, 5), (2, 3, 4)))
def test_three_dragged_vertices_of_eight_do_not_move_the_others(vertices):
    # The middle U and the middle V of the sides come from different sides here. The nearer half says how it lies.
    m, by = _Map(_loops(3), ONE, WALLS), dict(zip(vertices, ((.375, .25), (-.3, .45), (.2, -.6))))
    placed = _moved(m.rows, angle=37, size=1.7, shift=3 - 2j)
    m.rows = _stored({f: tuple((p[0] + by[v][0], p[1] + by[v][1]) if v in by else p for v, p in zip(loop, placed[f]))
                      for f, loop in _loops(3).items()})
    (code, *_), = m.press(ONE, WALLS)
    assert code == "PLACE_RESHAPED" and _near(m.rows, placed)


@pytest.mark.parametrize("size, by, named", ((50., .02, False), (50., .2, True), (.02, .0005, True), (.02, 1e-5, False)))
def test_an_edit_counts_in_millimetres_of_the_mesh_at_the_scale_of_the_hand(size, by, named):
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = _moved(m.rows, size=size)
    m.rows["f2"] = ((m.rows["f2"][0]), (m.rows["f2"][1][0], m.rows["f2"][1][1] - by), *m.rows["f2"][2:])
    assert m.press(ONE, WALLS) == ((("PLACE_RESHAPED", "q", ("f2",)),) if named else ())


def test_a_mirror_is_read_from_the_whole_and_not_from_one_far_vertex():
    # Least squares over all corners would mirror this quilt: one vertex went far across it.
    m = _Map(_loops(3), ONE, _row(0, 1, 2, 3))
    placed = _moved(m.rows, shift=2 + 1j)
    m.rows = {f: tuple((-56.5, -8.75) if v == 7 else p for v, p in zip(_loops(3)[f], row)) for f, row in placed.items()}
    assert m.press(ONE, _row(0, 1, 2, 3)) == (("PLACE_RESHAPED", "q", ("f2",)),) and m.rows == placed


def test_a_flat_quilt_is_not_mirrored_because_that_explains_its_one_far_vertex():
    # Mirrored along the low wall, the dragged vertex fits and all others miss by a little.
    chart = {"f0": ((0., 0.), (4., 0.), (4., .125), (0., .125)), "f1": ((4., 0.), (5., 0.), (5., 3.), (4., .125))}
    m = _Map({"f0": (0, 1, 2, 3), "f1": (1, 4, 5, 2)}, {"q": ("f0", "f1")}, chart)
    placed = _moved(m.rows, shift=2 + 1j)
    m.rows = {"f0": placed["f0"], "f1": (*placed["f1"][:2], (7., -1.875), placed["f1"][3])}
    assert m.press({"q": ("f0", "f1")}, chart) == (("PLACE_RESHAPED", "q", ("f1",)),) and m.rows == placed


def test_a_mirror_along_the_diagonal_of_triangles_is_a_mirror():
    # Four of the six corners lie on the diagonal and did not move.
    chart = {"f0": ((0., 0.), (1., 0.), (1., 1.)), "f1": ((0., 0.), (1., 1.), (0., 1.))}
    m = _Map({"f0": (0, 1, 2), "f1": (0, 2, 3)}, {"q": ("f0", "f1")}, chart)
    m.rows = mirrored = {f: tuple((v, u) for u, v in row) for f, row in chart.items()}
    assert m.press({"q": ("f0", "f1")}, chart) == () and m.rows == mirrored
    assert m.press({"q": ("f0", "f1")}, {f: tuple((2 * u, v) for u, v in row) for f, row in chart.items()}) == ()
    assert m.rows == {f: tuple((v, 2 * u) for u, v in row) for f, row in chart.items()}


@pytest.mark.parametrize("at_zero", (None, 0, 1))
@pytest.mark.parametrize("mirrored", (False, True))
def test_a_bent_triangle_keeps_its_side(mirrored, at_zero):
    # Any two of its corners fit a similarity and a mirrored one alike, up to noise: the third says which. The noise of
    # a corner at 0 is the one of the whole triangle.
    chart = {"f0": ((0., 0.), (1.3, .2), (.4, .9))}
    for angle in range(0, 360, 15):
        m = _Map({"f0": (0, 1, 2)}, {"q": ("f0",)}, chart)
        there = -complex(*_moved(m.rows, angle, .7, 0j, mirrored)["f0"][at_zero]) if at_zero is not None else 5 + 5j
        (a, b, c), = _moved(m.rows, angle, .7, there, mirrored).values()
        m.rows = {"f0": (a, b, (c[0] + .05, c[1]))}
        assert m.press({"q": ("f0",)}, chart) == (("PLACE_RESHAPED", "q", ("f0",)),)
        (a, b, c), = m.rows.values()
        turn = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        assert (turn < 0) == mirrored, angle


# ------------------------------------------------------------------------------------------------- U and S by turns

TAPER = _row(0, (1., 1.3)), _row(0, 1.3)  # button S makes the wall square
HALF = _row(0, 1.), _row(0, 1.3)  # exactly half of the corners went away
MANY = _row(0, 1., 2., 2.99), _row(0, 1., 2.3, 3.32)  # the last wall is the smaller half in the mesh, not in S
TURNS = [dict(), dict(shift=30), dict(shift=3.5 - 2.25j), dict(angle=90, shift=30), dict(shift=-8j, mirrored=True)]


@pytest.mark.parametrize("hand", TURNS, ids=str)
@pytest.mark.parametrize("name", ("taper", "half", "half from the right", "many"))
def test_the_two_buttons_by_turns_do_not_walk_the_quilt(name, hand):
    u, s = dict(zip(("taper", "half", "half from the right", "many"), (TAPER, HALF, HALF, MANY)))[name]
    loops = _loops(len(u))
    if name == "half from the right":  # the first corner of the mesh is one of those that went away
        loops = {f: loop[1:] + loop[:1] for f, loop in loops.items()}
        u, s = ({f: row[1:] + row[:1] for f, row in rows.items()} for rows in (u, s))
    areas, quilts = {f: _area(row) for f, row in u.items()}, {"q": tuple(u)}
    m = _Map(loops, quilts, u, areas=areas)
    m.rows = first = _moved(m.rows, **hand)
    for _ in range(10):
        assert m.press(quilts, s, areas=areas) == () and m.rows != first
        assert m.rows["f0"][0] == first["f0"][0]  # of two halves the one with the first corner of the mesh stays
        assert m.press(quilts, u, areas=areas) == () and m.rows == first


def test_the_two_buttons_by_turns_keep_a_turned_quilt_within_the_float32_step():
    # No map holds an oblique turn exactly. What matters is that the rounding does not add up.
    u, s = MANY
    areas, quilts = {f: _area(row) for f, row in u.items()}, {"q": tuple(u)}
    m = _Map(_loops(3), quilts, u, areas=areas)
    m.rows = first = _moved(m.rows, 37, .5, 12.3 - 4.7j)
    for _ in range(50):
        assert m.press(quilts, s, areas=areas) == () and m.press(quilts, u, areas=areas) == ()
        assert _near(m.rows, first)


# --------------------------------------------------------------------------------------- the quilts are not the same

SPLIT = {"a": ("f0",), "b": ("f1",), "c": ("f2",)}


def _apart(m, *faces):
    """No two of these walls lie bank on bank: a rounding error between them is no gap."""
    ends = [dict(zip(m.source.faces[f].vertex_ids, m.rows[f])) for f in faces]
    pairs = [(a, b, a.keys() & b.keys()) for i, a in enumerate(ends) for b in ends[:i]]
    assert any(len(shared) == 2 for _, _, shared in pairs)
    return all(max(hypot(a[v][0] - b[v][0], a[v][1] - b[v][1]) for v in shared) > 1 / 2048
               for a, b, shared in pairs if len(shared) == 2)


@pytest.mark.parametrize("hand", (dict(), dict(angle=90, shift=5 + 1j)))
def test_a_fresh_cut_opens_and_every_part_stays_where_it_lay(hand):
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = whole = _moved(m.rows, **hand)
    parts = {f: tuple((u - row[0][0] + k / 1024, v) for u, v in row) for k, (f, row) in enumerate(WALLS.items())}
    assert m.press(SPLIT, parts) == ()
    assert m.rows["f0"] == whole["f0"] and _apart(m, "f0", "f1", "f2")
    assert all(0 <= p[0] - q[0] <= 2 / 1024 and p[1] == pytest.approx(q[1], abs=1e-6)
               for f in m.rows for p, q in zip(m.rows[f], whole[f]))
    cut = m.rows
    assert m.press(SPLIT, parts) == () and m.rows == cut
    parts["f1"] = tuple((u * 1.5, v) for u, v in parts["f1"])
    assert m.press(SPLIT, parts) == () and m.rows["f1"] != cut["f1"] and m.rows["f2"] == cut["f2"]


def test_a_fresh_cut_opens_also_when_the_mesh_changed_at_once():
    # A part that is computed anew misses the bank of its neighbour by a rounding error, which is no gap.
    for angle in range(0, 180, 5):
        m = _Map(_loops(3), ONE, WALLS)
        m.rows = _moved(m.rows, angle, .7, 3.3 + 1.7j)
        parts = {f: tuple((u - row[0][0] + k / 1024, v) for u, v in row)
                 for k, (f, row) in enumerate(_row(0, .7, 1.2, 2.6).items())}
        assert m.press(SPLIT, parts) == () and _apart(m, "f0", "f1", "f2"), angle


def test_a_merged_quilt_is_sewn_though_the_user_left_a_float32_step_between_its_parts():
    loops, chart = _loops(2), _row(0, 1, 2)
    m = _Map(loops, {"a": ("f0",), "b": ("f1",)}, {"f0": chart["f0"], "f1": chart["f0"]})
    m.rows = _moved(m.rows, shift=1 + 2.**-23, only=("f1",))
    assert m.rows["f0"][1] != m.rows["f1"][0]
    assert m.press({"q": ("f0", "f1")}, chart) == () and m.rows["f0"][1:3] == (m.rows["f1"][0], m.rows["f1"][3])


def test_two_quilts_that_the_user_laid_edge_to_edge_stay_together():
    storeys = {"f0": (0, 1, 3, 2), "f1": (2, 3, 5, 4)}
    quilts = {"low": ("f0",), "high": ("f1",)}

    def fresh(width):
        return {"f0": tuple((u * width, v) for u, v in UPRIGHT),
                "f1": tuple((u * width + 1 / 1024, v + 1) for u, v in UPRIGHT)}

    m = _Map(storeys, quilts, fresh(1.))
    assert _apart(m, "f0", "f1")
    m.rows = {"f0": m.rows["f0"], "f1": tuple((u - 1 / 1024, v) for u, v in m.rows["f1"])}
    together = m.rows
    assert not _apart(m, "f0", "f1") and m.press(quilts, fresh(1.)) == () and m.rows == together
    assert m.press(quilts, fresh(1.5)) == () and not _apart(m, "f0", "f1") and m.rows["f0"][1] == (1.5, 0.)
    # Turned as one they are two hands that agree up to a rounding error.
    for angle in range(5, 180, 10):
        m = _Map(storeys, quilts, fresh(1.))
        m.rows = _moved(together, angle, .7, 3.3 + 1.7j)
        assert m.press(quilts, fresh(1.3)) == () and not _apart(m, "f0", "f1")
        before = m.rows
        assert m.press(quilts, fresh(1.3)) == () and m.rows == before, angle


def test_merged_quilts_follow_the_larger_and_no_hand_is_called_an_edit():
    parts = {"a": ("f0",), "b": ("f1", "f2")}
    m = _Map(_loops(3), parts, {**_row(0, .7), **{f: tuple((u - .7, v) for u, v in WALLS[f]) for f in ("f1", "f2")}})
    m.rows = _moved(_moved(m.rows, 90, 2., 4 + 3j, only=("f1", "f2")), shift=-6 - 1j, only=("f0",))
    larger = {f: m.rows[f] for f in ("f1", "f2")}
    assert m.press(ONE, WALLS) == ()
    assert _near(m.rows, larger, ("f1", "f2"))
    assert _near(m.rows, _moved(_stored({f: tuple((u - .7, v) for u, v in WALLS[f]) for f in WALLS}), 90, 2., 4 + 3j))
    before = m.rows
    assert m.press(ONE, WALLS) == () and m.rows == before


@pytest.mark.parametrize("names", (("a", "b"), ("b", "a")))
def test_of_two_equal_parts_the_first_face_of_the_mesh_decides(names):
    first, second = names
    loops = {first: (0, 2, 3, 1), second: (2, 4, 5, 3)}
    chart = {first: tuple((u, v) for u, v in UPRIGHT), second: tuple((u + 1, v) for u, v in UPRIGHT)}
    m = _Map(loops, {"z": (first,), "y": (second,)}, {first: UPRIGHT, second: UPRIGHT})
    m.rows = _moved(_moved(m.rows, shift=8, only=(first,)), shift=20, only=(second,))
    m.press({"q": (second, first)}, chart)
    assert m.rows == _moved(_stored(chart), shift=8)
    # And the first quilt of the mesh keeps its place at a fresh cut.
    m = _Map(loops, {"q": (first, second)}, chart)
    m.press({"z": (first,), "y": (second,)}, chart)
    assert m.rows[first] == chart[first] and m.rows[second] == _moved(chart, shift=1 / 1024)[second]


def test_three_faces_at_one_edge_make_one_part_of_those_that_are_sewn():
    # The fin f0 comes first in the mesh and was torn off: the other two are still one part, larger than any of them.
    loops = {"f0": (0, 1, 7, 6), "f1": (0, 1, 3, 2), "f2": (0, 1, 5, 4)}
    chart = {"f0": ((0, 0), (0, 1), (1.5, 1), (1.5, 0)), "f1": ((0, 0), (0, 1), (-1, 1), (-1, 0)),
             "f2": ((0, 0), (0, 1), (1, 1), (1, 0))}
    quilt = {"q": tuple(loops)}
    m = _Map(loops, quilt, chart)
    m.rows = _moved(_moved(m.rows, shift=9 + 9j, only=("f0",)), 90, 1., 3 + 1j, only=("f1", "f2"))
    kept = {f: m.rows[f] for f in ("f1", "f2")}
    assert m.press(quilt, chart) == (("PLACE_RESHAPED", "q", ("f0",)),)
    assert {f: m.rows[f] for f in ("f1", "f2")} == kept and m.rows == _moved(_stored(chart), 90, 1., 3 + 1j)


# ---------------------------------------------------------------------------------------------- the frame, the scale

@pytest.mark.parametrize("frame", (90, 180, 270))
@pytest.mark.parametrize("hand", (None, dict(angle=37, size=.5, shift=4 + 2j), dict(shift=4 + 2j, mirrored=True)))
def test_a_floor_that_is_solved_in_another_frame_does_not_turn(frame, hand):
    m = _Map(_loops(3), ONE, _row(0, 1, 2, 4), aligned=False)
    if hand:
        m.rows = _moved(m.rows, **hand)
    before = m.rows
    assert m.press(ONE, _moved(_row(0, 1, 2, 4), frame, shift=3 + 5j), aligned=False) == () and m.rows == before
    assert m.press(ONE, _moved(_row(0, 1, 2, 5), frame, shift=3 + 5j), aligned=False) == ()
    assert _near(m.rows, _moved(_stored(_row(0, 1, 2, 5)), **hand or {}))


def test_a_moved_floor_that_became_a_slope_does_not_turn():
    # It has a height now, and the layout turns it upright. The user has turned it already.
    m = _Map(_loops(3), ONE, _row(0, 1, 2, 4), aligned=False)
    m.rows = before = _moved(m.rows, shift=4 + 2j)
    assert m.press(ONE, _moved(_row(0, 1, 2, 4), 90, shift=3), aligned=True) == () and m.rows == before
    assert m.press(ONE, _moved(_row(0, 1, 2, 5), 90, shift=3), aligned=True) == ()
    assert m.rows == _moved(_stored(_row(0, 1, 2, 5)), shift=4 + 2j)


def test_another_scale_of_the_setting_changes_every_quilt_and_comes_back():
    parts = {"a": ("f0", "f1"), "b": ("f2",)}

    def fresh(scale, end=2.):
        rows = {**_row(0, .7, 1.1), "f2": tuple((u - 1.1, v) for u, v in _row(0, .7, 1.1, end)["f2"])}
        return {f: tuple((u * scale, v * scale) for u, v in row) for f, row in rows.items()}

    m = _Map(_loops(3), parts, fresh(1.3), 1.3)
    m.rows = before = _moved(m.rows, 90, .5, 3 - 1j, only=("f2",))
    assert m.press(parts, fresh(1.3), 1.3) == () and m.rows == before  # 1.3 is another number in float32
    assert m.press(parts, fresh(2.6), 2.6) == (("PLACE_SCALED", "b", 2.),)
    assert {f: m.rows[f] for f in ("f0", "f1")} == {f: _stored(fresh(2.6))[f] for f in ("f0", "f1")}
    middle = [sum(p[k] for p in before["f2"]) / 4 for k in (0, 1)]
    doubled = {"f2": [tuple(c + 2 * (x - c) for x, c in zip(p, middle)) for p in before["f2"]]}
    assert _near(m.rows, doubled, ("f2",))
    assert m.press(parts, fresh(1.3), 1.3) == (("PLACE_SCALED", "b", .5),)
    assert {f: m.rows[f] for f in ("f0", "f1")} == {f: before[f] for f in ("f0", "f1")} and _near(m.rows, before)
    assert m.press(parts, fresh(1.3, 3.), 1.3) == () and not _near(m.rows, before)


def test_a_quilt_that_nobody_moved_is_at_any_scale_the_one_of_a_new_map():
    # Three times a rounded number is not the rounded triple: that noise is no reason to shift the quilt.
    for size in (.3, 2., 3., 7.):
        fresh = {f: tuple((size * u, size * v) for u, v in row) for f, row in _row(.013, .71, 1.13, 1.97).items()}
        m = _Map(_loops(3), ONE, _row(.013, .71, 1.13, 1.97))
        assert m.press(ONE, fresh, size) == () and _bits(m.rows) == _bits(_stored(fresh))


@pytest.mark.parametrize("mirrored", (False, True))
def test_the_switch_takes_back_the_scale_of_the_hand_and_nothing_else(mirrored):
    hand = dict(angle=90, shift=6 + 2j, mirrored=mirrored)
    for density in (False, True):
        m = _Map(_loops(3), ONE, _row(0, 1, 2, 4))
        m.rows = small = _moved(m.rows, size=.5, **hand)
        assert m.press(ONE, _row(0, 1, 2, 4), density=density) == ()
        middle = complex(*(sum(w * p[k] for f, w in zip(small, (1, 1, 2)) for p in small[f]) / 16 for k in (0, 1)))
        full = {f: tuple((z.real, z.imag) for p in row for z in (middle + 2 * (complex(*p) - middle),))
                for f, row in small.items()}
        assert _near(m.rows, full) if density else m.rows == small
        before = m.rows
        assert m.press(ONE, _row(0, 1, 2, 4), density=density) == () and m.rows == before
        # A quilt of nobody is in the scale of the setting already.
        m = _Map(_loops(3), ONE, WALLS)
        assert m.press(ONE, LONGER, density=density) == () and m.rows == _stored(LONGER)


def test_a_corner_that_a_tool_put_in_does_not_change_the_scale():
    # Blender blends the attribute of the neighbours, the scale too: its last bit is noise.
    walls, longer = ({f: tuple((1.3 * u, 1.3 * v) for u, v in row) for f, row in rows.items()}
                     for rows in (WALLS, LONGER))
    m = _Map(_loops(3), ONE, walls, 1.3)
    noise = {f: list(row) for f, row in m.home.items()}
    noise["f0"][0] = (*noise["f0"][0][:2], noise["f0"][0][2] * (1 + 2**-23))
    m.home, m.rows = {f: tuple(row) for f, row in noise.items()}, _moved(m.rows, shift=2)
    before = m.rows
    assert m.press(ONE, walls, 1.3) == () and m.rows == before
    assert m.press(ONE, longer, 1.3) == () and _near(m.rows, _moved(_stored(longer), shift=2))


# -------------------------------------------------------------------------------------------- no place, what is named

def test_a_torn_face_goes_back_and_is_named():
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = _moved(m.rows, shift=7 + 7j, only=("f1",))
    assert m.press(ONE, WALLS) == (("PLACE_RESHAPED", "q", ("f1",)),) and m.rows == _stored(WALLS)
    # With a seam where the user tore it, it is a quilt of its own and stays.
    m.rows = _moved(m.rows, shift=7 + 7j, only=("f2",))
    away, quilts = m.rows["f2"], {"a": ("f0", "f1"), "b": ("f2",)}
    assert m.press(quilts, {**WALLS, "f2": tuple((u - 1.1, v) for u, v in WALLS["f2"])}) == ()
    assert _near(m.rows, {**WALLS, "f2": away})


def test_a_quilt_without_a_home_or_without_area_is_new():
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = {f: tuple((u + 4, 0.) for u, v in row) for f, row in m.rows.items()}
    assert m.press(ONE, LONGER) == (("PLACE_RESHAPED", "q", ("f0", "f1", "f2")), ("PLACE_NEW", "q", None))
    assert m.rows == _stored(LONGER)
    # The answer of the last press may have been flat itself: then nobody edited it.
    for flat in (lambda u, v: (u, 0.), lambda u, v: (0., 0.)):
        m = _Map(_loops(3), ONE, {f: tuple(flat(*p) for p in row) for f, row in WALLS.items()}, areas={})
        assert m.press(ONE, WALLS) == (("PLACE_NEW", "q", None),) and m.rows == _stored(WALLS)
    # One unwritten corner is enough: Blender filled a hole, copied what it could and left the rest at 0.
    m.rows, m.home = ({f: ((0.,) * len(row[0]), *row[1:]) for f, row in rows.items()}
                      for rows in (_moved(m.rows, shift=4), m.home))
    assert m.press(ONE, WALLS) == (("PLACE_NEW", "q", None),) and m.rows == _stored(WALLS)
    assert m.home == {f: tuple((*p, 1.) for p in row) for f, row in _stored(WALLS).items()}
    # A part that has one places the others.
    m.rows = _moved(m.rows, shift=4)
    m.home, m.rows = {**m.home, "f2": ((0., 0., 0.),) * 4}, {**m.rows, "f2": ((0., 0.),) * 4}
    assert m.press(ONE, LONGER) == () and _near(m.rows, _moved(_stored(LONGER), shift=4))


@pytest.mark.parametrize("corners", (1, 4))
def test_a_face_that_no_button_wrote_is_named_where_its_uvs_are_replaced(corners):
    # The user laid it, or a primitive of Blender, or it came with another object. The map alone does not tell which.
    apart = {"a": ("f0",), "b": ("f1", "f2")}
    for quilts, faces in ((ONE, ("f2",)), (apart, ("f2",)), (apart, ("f1", "f2")), (ONE, ("f0", "f1", "f2"))):
        walls = _stored(WALLS) if quilts is ONE else _moved(_stored(WALLS), shift=3, only=quilts["b"])
        m = _Map(_loops(3), quilts, walls)

        def lost(rows):
            m.home.update({f: ((0., 0., 0.),) * corners + m.home[f][corners:] for f in faces})
            m.rows = {**m.rows, **{f: rows[f] for f in faces}}
            notes = m.press(quilts, walls)
            assert m.rows == walls and m.press(quilts, walls) == ()
            return [n for n in notes if n[0] != "PLACE_NEW"]

        assert lost(walls) == []
        assert lost(_moved(walls, shift=9 + 9j)) == [("PLACE_UNRECORDED", "q" if quilts is ONE else "b", faces)]
        # A new face without area has nothing to lose, though the user moved it with its quilt.
        assert lost(dict.fromkeys(faces, ((9., 9.),) * 4)) == []


@pytest.mark.parametrize("density", (False, True))
def test_a_quilt_drawn_into_a_point_has_no_place(density):
    # Its last wall still has area. The hand of the others is a scale of 0.
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = {f: tuple((9., 9.) if v < 6 else p for v, p in zip(loop, m.rows[f])) for f, loop in _loops(3).items()}
    assert _area(m.rows["f2"]) and [n[0] for n in m.press(ONE, WALLS, density=density)] == ["PLACE_RESHAPED", "PLACE_NEW"]
    assert m.rows == _stored(WALLS)


def test_a_quilt_without_area_in_the_mesh_has_no_weight():
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = _moved(m.rows, shift=4)
    assert m.press(ONE, WALLS, areas=dict.fromkeys(WALLS, 0.)) == (("PLACE_NEW", "q", None),) and m.rows == _stored(WALLS)


def test_a_small_old_quilt_laid_flat_is_named_in_the_merged_one():
    m = _Map(_loops(3), {"a": ("f0", "f1"), "b": ("f2",)}, WALLS)
    m.rows = {**_moved(m.rows, shift=5), "f2": ((9., 9.),) * 4}
    assert m.press(ONE, WALLS) == (("PLACE_RESHAPED", "q", ("f2",)),) and _near(m.rows, _moved(_stored(WALLS), shift=5))


def test_far_from_zero_the_place_wins_and_the_home_keeps_the_shape():
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = _moved(m.rows, shift=2.**24)
    notes = m.press(ONE, WALLS)
    assert [n[:2] for n in notes] == [("PLACE_ROUNDED", "q")]
    assert {f: tuple(p[:2] for p in row) for f, row in m.home.items()} == _stored(WALLS)


def test_far_from_zero_a_fresh_cut_cannot_open_and_says_so():
    # 1/1024 is less than a float32 step here: no number changes, so the search ends at once. The walls that keep
    # their bits stay, every second one is between two of them.
    count, step = 300, 8.
    walls, quilts = _row(*(step * k for k in range(count + 1)), high=8.), {f"q{k}": (f"f{k}",) for k in range(count)}
    m = _Map(_loops(count), {"q": tuple(walls)}, walls)
    m.rows = far = _moved(m.rows, shift=2.**20)
    notes = m.press(quilts, {f: tuple((8. * u, 8. * v) for u, v in UPRIGHT) for f in walls})
    assert m.rows == far
    assert notes == tuple(("PLACE_ROUNDED", f"q{k}", "HEIGHT_CUT_COLLISION") for k in range(1, count, 2))


def test_a_retained_quilt_keeps_its_bits_and_its_home_and_the_others_give_way():
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = whole = _moved(m.rows, shift=3 + 1j)
    home = m.home
    assert m.press(SPLIT, {f: tuple((u - row[0][0], v) for u, v in row) for f, row in WALLS.items()},
                   retained=("b",)) == ()
    assert m.rows["f1"] == whole["f1"] and m.home["f1"] == home["f1"]
    assert _apart(m, "f0", "f1", "f2") and m.rows["f0"] != whole["f0"]


# ------------------------------------------------------------------------------------------- the pair with the layout

def _street(angle, east, ends=(0., 3., 7., 9.)):
    """Three walls in a row, turned and moved in the coordinates of the mesh."""
    c, s = cos(radians(angle)), sin(radians(angle))
    points = {2 * k + top: unpack("3f", pack("3f", c * x + east, s * x, 4. * top))
              for k, x in enumerate(ends) for top in (0, 1)}
    return _mesh(_loops(3), points)


def _solved(source):
    """The unfolding of each wall from its own corners, as a fill leaves it."""
    def at(v):
        return source.vertices[v].position

    rows = {}
    for f, face in source.faces.items():
        a, b, _, d = map(at, face.vertex_ids)
        wide, high = (hypot(*(x - y for x, y in zip(a, end))) for end in (b, d))
        rows[f] = tuple((5. - v * high, u * wide) for u, v in UPRIGHT)
    return rows


def _pressed(angle, east):
    steps, uv, home, result = [], None, None, _result({f: f for f in _loops(3)})
    for ends in ((0., 3., 7., 9.), (0., 3., 7., 9.), (0., 3., 8., 10.5)):
        source = _street(angle, east, ends)
        fresh, info = make_height_layout(source, result, mode="WORLD", matrix_world=SCENE, scale=.25)(_solved(source))
        aligned = {q: row["aligned"] for q, row in info["charts"].items()}
        areas = {f: _area(row) * 16 for f, row in fresh.items()}
        if uv is None:
            home = {f: tuple((*p, .25) for p in row) for f, row in fresh.items()}
            uv = _moved(_moved(fresh, 90, 1., 6 + 1j, only=("f1",)), 0, .5, -4j, True, only=("f2",))
            continue
        uv, home, notes = place_quilts(source, result, aligned, fresh, uv, home, areas, .25)
        steps.append((uv, notes, aligned))
    return steps


def test_a_street_turned_and_forty_metres_away_is_placed_like_the_one_at_zero():
    here, there = _pressed(0., 0.), _pressed(37., 40.)
    assert here[0][0] != here[1][0]
    for (uv, notes, aligned), (far, far_notes, far_aligned) in zip(here, there):
        assert notes == far_notes == () and aligned == far_aligned == dict.fromkeys(_loops(3), True)
        for f in uv:
            assert [x for p in far[f] for x in p] == pytest.approx([x for p in uv[f] for x in p], abs=5e-6)
    grown, = (rows for rows, _, _ in here[1:])
    # 5 m instead of 4 in its own direction: the user turned it by a quarter, and its first corner stays.
    assert [x for p in grown["f1"] for x in p] == pytest.approx([6., 1., 6., 2.25, 5., 2.25, 5., 1.])
