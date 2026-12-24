"""
Layer: tests

Rules:
- A quilt stands where the user left it in the working map. Every "nothing changed" is paired with an edit of the
  mesh after which the wall must grow.
- The map before the press is a stored one: `_moved` edits it the way an editor does and rounds it to float32.
- No production logic here.
"""

import cmath
from itertools import accumulate, product
from math import cos, hypot, radians, sin
from random import Random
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

    def press(self, quilts, fresh, scale=1., aligned=True, areas=None, retained=(), density=False, said=()):
        fresh = _stored(fresh)
        areas = areas or {f: _area(row) / scale**2 for f, row in fresh.items()}
        result = _result({f: q for q, fs in quilts.items() for f in fs})
        if self.rows is None:
            self.rows = fresh
            self.home = {f: tuple((*p, *unpack("f", pack("f", scale))) for p in row) for f, row in fresh.items()}
            return ()
        self.rows, self.home, notes = place_quilts(self.source, result, dict.fromkeys(quilts, aligned), fresh,
                                                   self.rows, self.home, areas, scale, retained, density, said)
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
    home = m.home
    for _ in range(10):
        assert m.press(ONE, WALLS) == () and _bits(m.rows) == _bits(edited) and m.home == home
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


PARTS = {"a": ("f0",), "b": ("f1", "f2")}
FRAMES = [dict(a=33.2, b=-9.1), dict(a=-94.7, b=0), dict(a=180, b=13.7), dict(a=0, b=90)]


def _framed(rows, frames, quilts=PARTS):
    """Each part by itself: the answer has every quilt in a frame of its own."""
    return {f: row for q, fs in quilts.items() for f, row in _moved({f: rows[f] for f in fs}, frames[q], shift=3 - 1j).items()}


def _lies(rows, others, faces):
    """The same turn and shape, and the place but for the gap of a fresh cut."""
    (u, v), (x, y) = rows[faces[0]][0], others[faces[0]][0]
    gap = round((u - x) * 1024) / 1024
    return abs(gap) <= 2 / 1024 and all(hypot(a - c - gap, b - d) < 2e-6  # the answer lies farther from zero than the map
                                        for f in faces for (a, b), (c, d) in zip(rows[f], others[f]))


@pytest.mark.parametrize("frames", FRAMES, ids=str)
@pytest.mark.parametrize("aligned", (True, False))
@pytest.mark.parametrize("hand", (dict(), dict(angle=37, size=1.5, shift=3 - 2j), dict(shift=4 + 2j, mirrored=True)))
def test_what_the_word_cuts_and_joins_keeps_its_turn(hand, aligned, frames):
    alone = _framed(WALLS, frames)
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = lay = _moved(m.rows, **hand)
    assert m.press(PARTS, alone, aligned=aligned, said=("f0",)) == ()
    assert all(_lies(m.rows, lay, faces) for faces in PARTS.values())
    assert _apart(m, "f0", "f1")
    # The home holds the pose that the word left, without the hand. The next press has nothing to turn, whichever word it hears.
    home = {f: tuple(p[:2] for p in row) for f, row in m.home.items()}
    for q, faces in PARTS.items():
        (a, b), (c, d) = ((complex(*x) for x in rows[faces[0]][:2]) for rows in (home, WALLS))
        # Marked is what a press without the word would lay in another way: at another height too, but no quarter of a floor.
        marked = frames[q] or not hand if aligned else frames[q] % 90
        assert abs((b - a) / (d - c) - 1) < 1e-5 and {s for f in faces for *_, s in m.home[f]} == {-1 if marked else 1}
    cut, home = _bits(m.rows), m.home
    for said in ((), (), ("f0",)):
        assert m.press(PARTS, alone, aligned=aligned, said=said) == () and _bits(m.rows) == cut and m.home == home
    # The artist takes the patch away. It stays there, and the word taken back brings it home.
    m.rows = {**m.rows, **_moved({"f0": m.rows["f0"]}, 20, shift=2.5 - 1.25j)}
    away = _bits(m.rows)
    assert m.press(PARTS, alone, aligned=aligned) == () and _bits(m.rows) == away
    assert m.press(ONE, WALLS, aligned=aligned, said=("f0",)) == ()
    assert _lies(m.rows, lay, ONE["q"]) and not _apart(m, "f0", "f1")
    whole = _bits(m.rows)
    assert m.press(ONE, WALLS, aligned=aligned) == () and _bits(m.rows) == whole


def test_a_sewn_quilt_passes_a_neighbour_on_its_right_without_a_step():
    # f2 is a quilt of its own and the user took it far to the right. It lies on nobody's way.
    three, two = {"a": ("f0",), "b": ("f1",), "c": ("f2",)}, {"a": ("f0", "f1"), "c": ("f2",)}
    alone = _framed(WALLS, dict(a=-33.2, b=0, c=0), three)
    m = _Map(_loops(3), three, alone)
    m.rows = lay = {**m.rows, "f2": _moved({"f2": m.rows["f2"]}, shift=3)["f2"]}
    assert m.press(two, _framed(WALLS, dict(a=0, c=0), two), said=("f0",)) == ()
    assert m.rows["f2"] == lay["f2"] and _lies(m.rows, lay, ("f0",))
    assert m.rows["f0"][0] == pytest.approx(lay["f0"][0], abs=2e-6)  # the larger wall leads and takes no gap


def test_a_cut_opens_also_a_slit_too_narrow_to_see():
    # Four faces around a vertex, sewn at three edges. At the fourth the answer left a slit that Blender takes for sewn.
    loops = {"f0": (0, 1, 4, 3), "f1": (1, 2, 5, 4), "f2": (4, 5, 8, 7), "f3": (3, 4, 7, 6)}
    rows = {f: tuple((v % 3 + 5e-5 * (f == "f3" and v == 3), v // 3) for v in loop) for f, loop in loops.items()}
    m = _Map(loops, {"q": tuple(loops)}, rows)
    parts = {"a": ("f0",), "b": ("f1", "f2"), "c": ("f3",)}
    assert m.press(parts, _framed(rows, dict(a=33.2, b=0, c=-9.1), parts), said=("f0",)) == ()
    assert _apart(m, "f0", "f1") and _apart(m, "f2", "f3") and _apart(m, "f0", "f3")
    # A cut of a switch opens it as well.
    m = _Map(loops, {"q": tuple(loops)}, rows)
    assert m.press(parts, rows) == () and _apart(m, "f0", "f1") and _apart(m, "f2", "f3") and _apart(m, "f0", "f3")


def test_the_word_leaves_together_what_the_user_laid_together():
    # f2 is a quilt of its own. The user laid it at f1 by eye.
    two, three = {"a": ("f0", "f1"), "c": ("f2",)}, {"a": ("f0",), "b": ("f1",), "c": ("f2",)}
    walls = _row(0, .4, 1.1, 2.)
    m = _Map(_loops(3), two, _framed(walls, dict(a=0, c=0), two))
    m.rows = lay = {**m.rows, "f2": _moved({"f2": m.rows["f2"]}, shift=3e-5)["f2"]}
    m.home = {**m.home, "f2": tuple((u + 5, v, s) for u, v, s in m.home["f2"])}
    assert m.press(three, _framed(walls, dict(a=33.2, b=-9.1, c=0), three), said=("f0",)) == ()
    assert m.rows["f2"] == lay["f2"] and _apart(m, "f0", "f1")
    assert m.rows["f1"][0] == pytest.approx(lay["f1"][0], abs=2e-6)


@pytest.mark.parametrize("frames", FRAMES[:3], ids=str)
@pytest.mark.parametrize("hand", (dict(), dict(shift=5 + 1j)))
def test_what_a_switch_cuts_gets_the_pose_of_the_answer(hand, frames):
    # A wall by itself stands upright, however it lay in the quilt. A moved one may still take a quarter turn.
    alone = _framed(WALLS, frames)
    for said in ((), ("f3",)):  # nobody's word, and a word on another quilt
        m = _Map(_loops(4), {**ONE, "r": ("f3",)}, {**WALLS, "f3": _row(17, 18)["f0"]})
        m.rows = lay = _moved(m.rows, **hand, only=ONE["q"])
        assert m.press({**PARTS, "r": ("f3",)}, {**alone, "f3": lay["f3"]}, said=said) == ()
        (a, b), (c, d) = m.rows["f0"][:2], _stored(alone)["f0"][:2]
        turn = (complex(*b) - complex(*a)) / (complex(*d) - complex(*c))
        assert abs(turn**4 - 1) < 1e-4 and (hand or abs(turn - 1) < 1e-5)
        assert not _lies(m.rows, lay, ("f0",)) or frames["a"] == 180 and hand


ROOF = _row(0, .3, 2., 2.4)  # f0 a scrap, f1 the roof, f2 a wall that is a quilt of its own
WHOLE, CUT = {"q": ("f0", "f1"), "w": ("f2",)}, {"a": ("f0",), "b": ("f1",), "w": ("f2",)}
OFF = {"a": ("f0",), "s": ("f1", "f2")}


def _turn(m, f, rows=ROOF):
    (a, b), (c, d) = ((complex(*p) for p in row[:2]) for row in (m.rows[f], rows[f]))
    return (b - a) / (d - c)


@pytest.mark.parametrize("angle", (33.2, 90, 180))
@pytest.mark.parametrize("said,hand", ((("f0",), None), ((), None), (("f0",), dict(shift=.4 - 2j)), (("f0",), dict(angle=90, shift=1j))))
def test_a_switch_after_the_word_leaves_the_other_wall_upright(said, angle, hand):
    # By itself the roof is solved in another frame. The word keeps it as it lay, and that turn is not a hand.
    alone = _framed(ROOF, dict(a=0, b=angle, w=0), CUT)
    m = _Map(_loops(3), WHOLE, _framed(ROOF, dict(q=0, w=0), WHOLE))
    m.press(CUT, alone, said=said)
    assert not said or _turn(m, "f1") == pytest.approx(1, abs=1e-5)
    if hand:
        m.rows = _moved(m.rows, **hand, only=("f1",))
    m.press(CUT, alone)
    turned = 1j if hand and "angle" in hand else 1
    assert not said or _turn(m, "f1") == pytest.approx(turned, abs=1e-5)
    m.press(OFF, _framed(ROOF, dict(a=0, s=0), OFF))  # Walls Apart off: the roof leads the wall, by the hand alone
    assert all(_turn(m, f) == pytest.approx(turned, abs=1e-5) for f in ("f1", "f2"))
    m.press(CUT, alone)  # and on again: of the roof the layout decides, of the wall too
    assert abs(_turn(m, "f2") - turned) < 1e-5


@pytest.mark.parametrize("hand", (None, dict(shift=.4 - 2j), dict(angle=90, shift=1j)), ids=str)
@pytest.mark.parametrize("angle", (33.2, 94.7, 180))
def test_the_pose_of_the_word_ends_where_something_else_cuts_or_sews_the_quilt(angle, hand):
    # In the first quilt the roof lay askew. The word keeps it so, until a switch makes another quilt of it.
    turned = 1j if hand and "angle" in hand else 1
    for after, poses in ((OFF, dict(a=0, s=0)), ({"a": ("f0",), "b": ("f1",), "c": ("f2",)}, dict(a=0, b=0, c=0))):
        whole = {"q": ("f0", "f1"), "w": ("f2",)} if after is OFF else ONE
        parts = CUT if after is OFF else PARTS
        m = _Map(_loops(3), whole, _framed(ROOF, {**dict.fromkeys(whole, 0), "q": angle}, whole))
        lay = m.rows
        assert m.press(parts, _framed(ROOF, dict.fromkeys(parts, 0), parts), said=("f0",)) == ()
        assert _lies(m.rows, lay, parts["b"]) and _turn(m, "f1") == pytest.approx(cmath.rect(1, radians(angle)), abs=1e-5)
        if hand:
            m.rows = _moved(m.rows, **hand, only=parts["b"])
        assert m.press(after, _framed(ROOF, poses, after)) == ()
        assert all(_turn(m, f) == pytest.approx(turned, abs=1e-5) for f in ("f1", "f2"))
        assert all(s == 1 for f in ("f1", "f2") for *_, s in m.home[f])


def test_a_switch_and_the_word_at_one_press_leave_the_other_wall_upright():
    m = _Map(_loops(3), WHOLE, _framed(ROOF, dict(q=0, w=0), WHOLE))
    lay = m.rows
    m.press(OFF, _framed(ROOF, dict(a=-9.1, s=0), OFF), said=("f0",))
    assert _turn(m, "f0") == pytest.approx(1, abs=1e-5) and _apart(m, "f0", "f1")
    m.press(WHOLE, _framed(ROOF, dict(q=0, w=0), WHOLE), said=("f0",))
    assert _lies(m.rows, lay, ("f0", "f1"))
    # The roof stood askew by the hand of the layout alone, and the switch joined the wall to it: the pose of the answer.
    m = _Map(_loops(3), WHOLE, _framed(ROOF, dict(q=33.2, w=0), WHOLE))
    m.press(OFF, _framed(ROOF, dict(a=0, s=0), OFF), said=("f0",))
    assert _turn(m, "f2") == pytest.approx(1, abs=1e-5)


def test_the_pose_of_the_word_lasts_while_the_quilt_has_the_same_faces():
    m = _Map(_loops(3), ONE, WALLS)
    m.press(PARTS, _framed(WALLS, FRAMES[0]), said=("f0",))
    lay = m.rows
    for frames in (FRAMES[1], FRAMES[2], FRAMES[0]):  # the other button, an object turned in the scene
        assert m.press(PARTS, _framed(WALLS, frames)) == () and all(_lies(m.rows, lay, faces) for faces in PARTS.values())
    longer = _row(0, .7, 1.1, 2.6)
    m.press(PARTS, _framed(longer, FRAMES[1]))
    assert _lies(m.rows, longer, PARTS["b"]) and _lies(m.rows, lay, ("f0",))
    # An edit under a millimetre is no edit, and one dragged corner cuts no quilt.
    m.rows = {**m.rows, "f2": (*m.rows["f2"][:2], (m.rows["f2"][2][0] + 5e-4, m.rows["f2"][2][1]), m.rows["f2"][3])}
    assert m.press(PARTS, _framed(longer, FRAMES[2])) == ()
    m.rows = {**m.rows, "f2": (*m.rows["f2"][:2], (9., 9.), m.rows["f2"][3])}
    assert m.press(PARTS, _framed(longer, FRAMES[2])) == (("PLACE_RESHAPED", "b", ("f2",)),) and _lies(m.rows, longer, PARTS["b"])


@pytest.mark.parametrize("seed", range(12))
def test_two_answers_in_turns_do_not_turn_the_pose_of_the_word(seed):
    # U and S lay the same quilt in two shapes. Whatever one of them does to the turn and the place, the other takes back.
    rnd = Random(seed)
    other = {p: (p[0] + rnd.uniform(-.2, .2), p[1] + rnd.uniform(-.2, .2)) for row in WALLS.values() for p in row}
    bent = {f: tuple(map(other.get, row)) for f, row in WALLS.items()}
    m = _Map(_loops(3), ONE, WALLS)
    m.press(PARTS, _framed(WALLS, FRAMES[0]), said=("f0",))
    lay = m.rows
    if seed % 2:
        m.rows = lay = _moved(lay, angle=37, shift=2 - 1j)
    for _ in range(6):
        for rows, frames in ((bent, FRAMES[1]), (WALLS, FRAMES[0])):  # the walls in the mesh are the same
            m.press(PARTS, _framed(rows, frames), areas={f: _area(row) for f, row in WALLS.items()})
    assert all(abs(p - q) < 1e-5 for f in ("f1", "f2") for a, b in zip(m.rows[f], lay[f]) for p, q in zip(a, b))


@pytest.mark.parametrize("aligned", (False, True), ids=("a floor", "a wall the user turned"))
@pytest.mark.parametrize("seed", range(50))
def test_two_answers_near_half_a_quarter_apart_do_not_turn_the_quilt_on_every_round(seed, aligned):
    # Without a word. The sides disagree about the turn between the answers, and the two buttons must round it the same way.
    rnd = Random(seed)
    other = {p: (p[0] + rnd.uniform(-.8, .8), p[1] + rnd.uniform(-.8, .8)) for row in WALLS.values() for p in row}
    bent = _moved({f: tuple(map(other.get, row)) for f, row in WALLS.items()}, angle=rnd.uniform(30, 60))
    areas, m = {f: _area(row) for f, row in WALLS.items()}, _Map(_loops(3), ONE, WALLS, aligned=aligned)
    if aligned:
        m.rows = _moved(m.rows, angle=37, shift=2 - 1j)
    seen = []
    for _ in range(5):
        for rows in (bent, WALLS):
            m.press(ONE, rows, areas=areas, aligned=aligned)
            seen.append(m.rows)
    for early, late in zip(seen[-4:-2], seen[-2:]):  # after one round every button gives its own map again
        assert all(abs(p - q) < 1e-5 for f in WALLS for a, b in zip(early[f], late[f]) for p, q in zip(a, b))


def _sides_of(rows):
    return {(f, i): complex(*p) - complex(*row[i - 1]) for f, row in rows.items() for i, p in enumerate(row)}


def _mean_turn(rows, others, areas):
    """From rows to others: the turn of each side by the area of its face."""
    one, two = _sides_of(rows), _sides_of(others)
    return sum(areas[a[0]] * (two[a] / one[a]) / abs(two[a] / one[a]) for a in one) / (4 * sum(areas.values()))


def _tie(kind, rnd, off=0.):
    """Two answers of which the sides say as much for one quarter as for another: 45 degrees apart, or one the mirror of the other."""
    row = _row(*accumulate((0, *(rnd.uniform(.2, 1.5) for _ in range(3)))), high=rnd.uniform(.2, 1.5))
    if kind == "short":  # The first side of the mesh is a few millimetres long: far from zero its direction is rounding.
        row["f0"] = (*row["f0"][:3], (0, rnd.uniform(.002, .01)))
    areas = {f: _area(r) for f, r in row.items()}
    if kind == "mirror":
        other = _framed_by(row, cmath.rect(1, rnd.uniform(0, 6)), mirrored=True)
        assert abs(_mean_turn(row, other, areas)) < 1e-9
        return row, other, areas
    other = row
    if kind == "bent":
        bent = {p: (p[0] + rnd.uniform(-.1, .1), p[1] + rnd.uniform(-.1, .1)) for r in row.values() for p in r}
        other = {f: tuple(map(bent.get, r)) for f, r in row.items()}
    other = _framed_by(other, cmath.rect(1, radians(45) + off - cmath.phase(_mean_turn(row, other, areas))))
    assert abs(cmath.phase(_mean_turn(row, other, areas)) - radians(45) - off) < 1e-9
    return row, other, areas


def _framed_by(rows, turn, shift=0j, mirrored=False):
    """In double: `_moved` rounds to float32, and the rounding is the press's own here."""
    return {f: tuple((z.real, z.imag) for p in row for z in (
        turn * (complex(*p).conjugate() if mirrored else complex(*p)) + shift,)) for f, row in rows.items()}


@pytest.mark.parametrize("far", (0, 60), ids=("at zero", "far"))
@pytest.mark.parametrize("quarter", (1, 1j, -1, -1j), ids=str)
@pytest.mark.parametrize("kind", ("rigid", "short", "bent", "mirror"))
def test_of_two_quarters_equally_near_the_quilt_keeps_its_own_on_every_round(kind, quarter, far):
    # Rounding of float32 would decide. The quilt lies so many quarters from the answer of U and stays there: a rule that
    # reads the turn alone keeps it in one place of the four and draws it from the others.
    for seed in range(40):
        rnd = Random(f"{kind}{seed}")
        row, other, areas = _tie(kind, rnd, rnd.uniform(-3e-7, 3e-7))
        row, other = (_framed_by(r, 1, complex(rnd.uniform(-far, far), rnd.uniform(-far, far))) for r in (row, other))
        aligned = seed % 3 == 0
        m = _Map(_loops(3), ONE, _framed_by(row, quarter), aligned=aligned)
        if aligned:
            m.rows = _moved(m.rows, angle=37, shift=2 - 1j)
        lay, laid = m.rows, []
        for _ in range(3):
            for rows in (other, row):
                m.press(ONE, rows, areas=areas, aligned=aligned)
                laid.append(m.rows)
        step = 2e-4 if far else 1e-5
        for first, again in ((lay, laid[1::2]), (laid[0], laid[::2])):
            assert all(abs(x - y) < step for late in again for f in lay for a, b in zip(first[f], late[f]) for x, y in zip(a, b)), seed
        assert max(abs(x - y) for f in lay for a, b in zip(lay[f], laid[0][f]) for x, y in zip(a, b)) > .1  # S does turn it


@pytest.mark.parametrize("off,sides_decide", ((-2e-4, False), (-5e-5, True), (5e-5, True), (2e-4, False)))
def test_the_nearest_quarter_wins_as_soon_as_it_is_nearer_than_the_tolerance(off, sides_decide):
    row, other, areas = _tie("rigid", Random(0), off)
    m = _Map(_loops(3), ONE, row, aligned=False)
    m.press(ONE, other, areas=areas, aligned=False)
    degrees = cmath.phase(_mean_turn(row, m.rows, areas)) * 180 / cmath.pi
    assert round(degrees) == (45 if sides_decide or off < 0 else -45)


def test_the_axes_of_the_sides_decide_nothing_where_one_quarter_is_nearer():
    # The sides lie at 40 degrees and then at 50, their nearest axes a quarter apart: the quilt turns by 10 and not by 80.
    row = _row(0, 1, 2, 3)
    row, other = (_framed_by(row, cmath.rect(1, radians(angle))) for angle in (40, 50))
    m = _Map(_loops(3), ONE, row, aligned=False)
    m.press(ONE, other, aligned=False)
    assert cmath.phase(_mean_turn(row, m.rows, {f: 1 for f in row})) == pytest.approx(radians(10), abs=1e-5)


def test_of_sides_equally_long_the_order_of_the_mesh_decides_and_not_their_last_bit():
    # The chords of a sector are equal, look at other axes, and each asks for a quarter of its own.
    for seed in range(40):
        rnd = Random(seed)
        count, step, inner = rnd.randint(3, 8), radians(rnd.uniform(8, 40)), rnd.uniform(.5, 3)
        rays = [cmath.rect(1, k * step) for k in range(count + 1)]
        row = {f"f{k}": tuple((z.real, z.imag) for z in (inner * a, inner * b, (inner + 1) * b, (inner + 1) * a))
               for k, (a, b) in enumerate(zip(rays, rays[1:]))}
        other, quilt = _framed_by(row, cmath.rect(1, radians(45))), {"q": tuple(row)}
        areas = {f: _area(r) for f, r in row.items()}
        m = _Map(_loops(count), quilt, row, aligned=False)
        lay = m.rows
        for _ in range(3):
            m.press(quilt, other, areas=areas, aligned=False)
            m.press(quilt, row, areas=areas, aligned=False)
            assert all(abs(x - y) < 1e-5 for f in lay for a, b in zip(lay[f], m.rows[f]) for x, y in zip(a, b)), seed


def test_an_answer_drawn_to_a_point_turns_nothing():
    m = _Map(_loops(3), ONE, WALLS, aligned=False)
    m.press(ONE, {f: ((0., 0.),) * 4 for f in WALLS}, areas=dict.fromkeys(WALLS, 1.), aligned=False)
    assert len({p for row in m.rows.values() for p in row}) == 1


@pytest.mark.parametrize("off,mark", ((0, 1), (5e-5, 1), (5e-4, -1)))
def test_the_word_that_turns_nothing_leaves_no_mark(off, mark):
    # Alone the walls stand as they stood, or so near that Blender sees no difference: no pose of the word is left.
    alone = _row(0, .7, 1.1, 2., low=off, high=.5 + off)
    m = _Map(_loops(3), ONE, WALLS)
    m.press(PARTS, alone, said=("f0",))
    assert {s for row in m.home.values() for *_, s in row} == {mark}
    assert m.rows["f1"] == _stored(alone if mark > 0 else WALLS)["f1"]
    if mark < 0:
        return
    # Later they follow the layout, as if no word had been.
    higher = _row(0, .7, 1.1, 2., low=.25, high=.75)
    m.press(PARTS, higher)
    assert m.rows["f1"] == _stored(higher)["f1"]


def test_a_part_that_is_solved_in_another_shape_keeps_its_turn_too():
    # Alone the patch is a tenth longer. Most of its sides say how it lies. Nobody edited it, and no edit is called lost.
    longer = {**WALLS, "f0": _row(0, .77)["f0"]}
    m = _Map(_loops(3), ONE, WALLS)
    lay = m.rows
    assert m.press(PARTS, _framed(longer, FRAMES[0]), said=("f0",)) == (("PLACE_SOLVED_ANEW", "a", ("f0",)),)
    assert _lies(m.rows, lay, PARTS["b"]) and _apart(m, "f0", "f1")
    (a, b), (c, d) = m.rows["f0"][:2], lay["f0"][:2]
    assert (complex(*b) - complex(*a)) / (complex(*d) - complex(*c)) == pytest.approx(1.1, abs=1e-5)
    # A corner that the user dragged before the press is lost, and that is named.
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = {**m.rows, "f0": ((-.3, -.2), *m.rows["f0"][1:])}
    assert m.press(PARTS, _framed(WALLS, FRAMES[0]), said=("f0",)) == (("PLACE_RESHAPED", "a", ("f0",)),)
    cut = _bits(m.rows)
    assert m.press(PARTS, _framed(WALLS, FRAMES[0])) == () and _bits(m.rows) == cut
    # Both at once, under the hand of the user and at another scale of the setting: each has its own name.
    m = _Map(_loops(3), ONE, WALLS)
    m.rows = _moved({**m.rows, "f2": ((-.3, -.2), *m.rows["f2"][1:])}, 37, 1.5, 3 - 2j)
    twice = {f: tuple((2 * u, 2 * v) for u, v in row) for f, row in _framed(longer, FRAMES[0]).items()}
    notes = m.press(PARTS, twice, 2., areas={f: _area(row) for f, row in WALLS.items()}, said=("f0",))
    assert {(code, key, detail) for code, key, detail in notes if code != "PLACE_SCALED"} == {
        ("PLACE_SOLVED_ANEW", "a", ("f0",)), ("PLACE_RESHAPED", "b", ("f2",))}


def test_the_word_and_another_scale_of_the_setting_at_one_press():
    for scale in (2., 1.3):
        m = _Map(_loops(3), ONE, WALLS)
        lay = m.rows
        double = _stored({f: [(scale * u, scale * v) for u, v in row] for f, row in _framed(WALLS, FRAMES[0]).items()})
        m.press(PARTS, double, scale, areas={f: _area(row) for f, row in WALLS.items()}, said=("f0",))
        for faces in PARTS.values():  # as large as the setting says, and as turned as it was
            sides = [(complex(*q) - complex(*p)) / (complex(*y) - complex(*x)) for f in faces
                     for p, q, x, y in ((*m.rows[f][:2], *lay[f][:2]),)]
            assert all(abs(side - scale) < 1e-5 for side in sides)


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


# ---------------------------------------------------------------------------------------- cut and sewn again, no hand

LAST_FIRST = {"f0": (4, 6, 7, 5), "f1": (0, 2, 3, 1), "f2": (2, 4, 5, 3)}  # the last of the row comes first
APART = {"y": ("f0",), "x": ("f1", "f2")}
CIRCLES = {  # the mesh, its walls, their areas, the quilts before and with the switch, the walls that never move
    "the larger part comes last": (_loops(3), _row(0, .75, 1, 2), (3, 1, 4), ONE, {"a": ("f0",), "b": ("f1", "f2")},
                                   ("f1", "f2")),
    "the larger part is sewn to another wall": (_loops(3), _row(0, .5, 1.5, 2), (1, 2, 1), APART,
                                                {"a": ("f0", "f1"), "b": ("f2",)}, ("f1",)),
    # What counts is the wall that places the quilt, 2 against 3, not the 3.5 of the quilt.
    "the smaller part is sewn to another wall": (_loops(3), _row(0, .75, 1.75, 3.25), (1.5, 2, 3), APART,
                                                 {"a": ("f0", "f1"), "b": ("f2",)}, ("f2",)),
    "three parts": (_loops(3), _row(0, .5, 1.5, 1.75), (2, 4, 1), ONE, SPLIT, ("f1",)),
    "two equal parts": (_loops(3), _row(0, .5, 1.5, 2.5), (1, 2, 2), APART, SPLIT, ("f1",)),
    "of two equal parts the quilt of the second comes first": (
        LAST_FIRST, dict(zip(("f1", "f2", "f0"), _row(0, 1, 2, 2.5).values())), (1, 2, 2), APART,
        {"a": ("f0", "f2"), "b": ("f1",)}, ("f1",)),
    # The middle quilt makes room for the first wall. The last wall gives way to it, or the two push each other in turn.
    "the smaller part waits for the larger one": (_loops(4), _row(0, 1, 2, 3, 3.5), (2, 2, 2, 1), {
        "x": ("f0", "f1"), "y": ("f2", "f3")}, {"a": ("f0",), "b": ("f1", "f2"), "c": ("f3",)}, ("f0",)),
    # Equal is no chain: the first wall is equal to the second one only, and the last is the largest.
    "equal to the largest": (_loops(3), _row(0, 1, 2, 3), (1 - 1.8e-4, 1 - .9e-4, 1), ONE, SPLIT, ("f1",)),
}


def _laid(quilts, walls):
    """The layout gives every quilt a place of its own."""
    return {f: tuple((u - min(p[0] for g in faces for p in walls[g]) + 8 * k, v) for u, v in walls[f])
            for k, faces in enumerate(quilts.values()) for f in faces}


def _circles(loops, walls, areas, off, on, hand):
    """The map before, and ten rounds of "the switch, a press, the switch back, a press"."""
    m, rounds = _Map(loops, off, _laid(off, walls), areas=areas), []
    m.rows = first = _moved(m.rows, **hand)
    for _ in range(10):
        assert m.press(on, _laid(on, walls), areas=areas) == ()
        cut = m.rows
        assert m.press(off, _laid(off, walls), areas=areas) == ()
        rounds.append((cut, m.rows))
    return first, rounds


@pytest.mark.parametrize("hand", (dict(), dict(angle=90, shift=5 + 1j), dict(shift=-8j, mirrored=True),
                                  dict(angle=37, size=.7, shift=3.3 + 1.7j)), ids=str)
@pytest.mark.parametrize("name", CIRCLES)
def test_a_quilt_cut_and_sewn_again_does_not_walk_by_the_gap(name, hand):
    # The sewn quilt goes where its largest part lies, whichever part was pushed off at the cut.
    loops, walls, areas, off, on, still = CIRCLES[name]
    first, rounds = _circles(loops, walls, dict(zip(loops, areas)), off, on, hand)
    # No map holds an oblique turn exactly: there a rounding error is left, and it does not add up.
    alike = _near if "size" in hand else lambda a, b, faces=None: all(_bits(a)[f] == _bits(b)[f] for f in faces or a)
    # The first cut finds the quilts where the layout put them, the second one where the first round left them.
    assert all(alike(cut, rounds[1][0]) and alike(rows, rounds[0][1]) for cut, rows in rounds[1:])
    assert all(alike(rows, first, still) for rows in rounds[0])
    assert still not in on.values() or all(_bits(rounds[0][0])[f] == _bits(first)[f] for f in still)
    assert rounds[0][0] != rounds[0][1] and alike(rounds[0][1], first, off.get("x"))


def _whole(n, *alone):
    return {f"q{f}": (f,) for f in alone} | {"r": rest for rest in (tuple(f"f{k}" for k in range(n) if f"f{k}" not in alone),) if rest}


@pytest.mark.parametrize("hand", (dict(), dict(angle=90, shift=5 + 1j), dict(shift=-8j, mirrored=True), dict(size=.5)), ids=str)
@pytest.mark.parametrize("widths", ((3, 2, 4), (4, 2, 3), (2, 3, 4), (4, 3, 2), (2, 2, 2)), ids=str)
@pytest.mark.parametrize("one,two", (("f0", "f2"), ("f2", "f0"), ("f1", "f0"), ("f1", "f2")))
@pytest.mark.parametrize("word", (True, False))
def test_a_circle_of_two_parts_leaves_no_gap_behind(hand, widths, one, two, word):
    # Pushed off by a gap, a part may be the largest one when it is sewn again. The gap is no place of its own.
    walls = _row(0, *accumulate(w / 4 for w in widths))
    m = _Map(_loops(3), _whole(3), walls)
    m.rows = first = _moved(m.rows, **hand)
    seen = []
    for _ in range(3):
        for alone, face in (((one,), one), ((one, two), two), ((one, two), two), ((two,), one), ((), two)):
            assert m.press(_whole(3, *alone), walls, said=(face,) * word) == ()
            seen.append(m.rows)
        assert _near(m.rows, first)
    assert all(map(_near, seen[:10], seen[5:])) and seen[1] == seen[2] and not _near(seen[2], seen[4])


@pytest.mark.parametrize("widths", ((3, 1, 2), (1, 3, 2), (1, 2, 3)), ids=str)
@pytest.mark.parametrize("gaps", ((0, 1, 2), (1, 2, 0), (2, 1, 0), (0, 2, 1), (2, 0, 1)), ids=str)
def test_the_sewn_quilt_goes_to_the_part_that_no_gap_has_pushed(widths, gaps):
    walls = _row(0, *accumulate(widths))
    m = _Map(_loops(3), SPLIT, {f: tuple((u + k / 1024, v) for u, v in row) for k, (f, row) in zip(gaps, walls.items())})
    assert m.press(ONE, walls) == () and _bits(m.rows) == _bits(_stored(walls))


def test_a_part_that_the_user_moved_by_a_pixel_stays_there():
    # The larger wall stood two gaps to the right, and the user pushed it back by one: the seam comes to it.
    walls = _row(0, 1, 3)
    m = _Map(_loops(2), {"a": ("f0",), "b": ("f1",)}, {**walls, **_moved({"f1": walls["f1"]}, shift=2 / 1024)})
    m.rows = lay = {**m.rows, **_moved({"f1": m.rows["f1"]}, shift=-1 / 1024)}
    assert m.press({"q": ("f0", "f1")}, walls) == () and m.rows["f1"] == lay["f1"] and not _apart(m, "f0", "f1")


def test_two_equal_parts_turned_and_forty_metres_away_are_cut_like_the_ones_at_zero():
    # The rounding of the mesh makes the second wall the larger one there. Neither the cut nor the seam may follow it.
    found = []
    for angle, east in ((0., 0.), (37., 40.)):
        at = [v.position for v in _street(angle, east, (0., 1., 4., 7.)).vertices.values()]  # bottom and top by turns
        wide = [hypot(*(x - y for x, y in zip(at[k], at[k + 2]))) for k in (0, 2, 4)]
        areas = {f"f{k}": unpack("f", pack("f", 4. * w))[0] for k, w in enumerate(wide)}
        walls = _row(0, *accumulate(w / 4 for w in wide))
        found.append((areas, *_circles(_loops(3), walls, areas, APART, SPLIT, {})))
    (here, first, rounds), (there, _, far) = found
    assert here["f1"] == here["f2"] and 0 < there["f2"] - there["f1"] < 1e-5 * there["f2"]
    for one, other in zip(rounds, far):
        assert one == rounds[0] and other == far[0]
        assert one[0]["f1"] == first["f1"] and one[1] == first
        for rows, turned in zip(one, other):
            assert all(p == pytest.approx(q, abs=5e-6) for f in rows for p, q in zip(rows[f], turned[f]))


def test_of_three_parts_that_meet_the_largest_keeps_its_bits_and_the_next_one_makes_room_first():
    # A roof of three triangles: each has an edge with both others. In the mesh the smallest comes first.
    chart = {"f0": ((0., 0.), (4., 0.), (1., .5)), "f1": ((4., -0.), (0., 4.), (1., .5)),
             "f2": ((0., 4.), (0., 0.), (1., .5))}
    m = _Map({"f0": (0, 1, 3), "f1": (1, 2, 3), "f2": (2, 0, 3)}, ONE, chart)
    m.press(SPLIT, {f: tuple((u + 0., v + 0.) for u, v in row) for f, row in chart.items()})
    assert _bits(m.rows)["f1"] == _bits(chart)["f1"]  # the zero of the user too
    assert m.rows["f2"] == _moved(chart, shift=1 / 1024)["f2"] and m.rows["f0"] == _moved(chart, shift=2 / 1024)["f0"]


def test_a_quilt_that_nobody_cut_stays_though_a_larger_part_grew_onto_its_bank():
    # The wall f1 grows to the left, up to the bank of f0, while the seam before f3 opens.
    walls = _row(0, .5, 1.5, 2.5, 2.75)
    m = _Map(_loops(4), {"w": ("f0",), "x": ("f1", "f2", "f3")}, {f: walls[f] if f == "f0" else tuple(
        (u + .25, v) for u, v in walls[f]) for f in walls})
    before = m.rows
    grown = _row(0, .5, 1.75, 2.75, 3.)
    m.press({"w": ("f0",), "a": ("f1", "f2"), "b": ("f3",)}, grown)
    assert m.rows["f0"] == before["f0"]
    assert m.rows["f1"] == _moved(_stored(grown), shift=1 / 1024)["f1"]


def test_a_new_quilt_that_lands_on_a_part_of_a_cut_one_gives_way():
    walls = _stored(_row(0, 1, 3, 4))
    m = _Map(_loops(3), {"x": ("f0", "f1"), "n": ("f2",)}, walls)
    m.rows, m.home = {**walls, "f2": ((0., 0.),) * 4}, {**m.home, "f2": ((0., 0., 0.),) * 4}
    assert m.press(SPLIT, walls) == (("PLACE_NEW", "c", None),)
    assert m.rows == {**_moved(walls, shift=1 / 1024), "f1": walls["f1"]}  # the larger part stays, both others make room


@pytest.mark.parametrize("columns, off, bare, on, gives_way", (
    ((0, 1, 3, 4, 5), {"x": ("f0", "f1"), "w": ("f2", "f3")}, "f2",
     {"a": ("f0",), "b": ("f1",), "w": ("f2", "f3")}, "b"),
    ((0, 2, 3, 4), {"x": ("f0", "f1"), "n": ("f2",)}, "f2", {"a": ("f0",), "b": ("f1", "f2")}, "b"),
    ((0, .5, 1.5, 3.5), {"y": ("f0",), "x": ("f1", "f2")}, None, {"a": ("f0", "f1"), "b": ("f2",)}, "a"),
), ids=("a wall without a home is no loss", "nor does it make up for a lost one", "nor does a whole old quilt"))
def test_a_cut_quilt_is_one_that_lost_a_wall_whatever_it_took(columns, off, bare, on, gives_way):
    # The user laid the walls edge to edge and the answer is that very row. The uncut quilt or the larger part stays.
    walls = _stored(_row(*columns))
    m = _Map(_loops(len(walls)), off, _laid(off, walls))
    m.rows, m.home = walls, {f: ((0., 0., 0.),) * 4 if f == bare else row for f, row in m.home.items()}
    m.press(on, walls)
    assert m.rows == _moved(walls, shift=1 / 1024, only=on[gives_way])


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
