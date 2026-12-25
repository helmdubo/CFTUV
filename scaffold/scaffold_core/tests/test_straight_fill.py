"""
Layer: tests

Rules:
- A line of the user (G0 DD-57) read in the map as written, not on the pins: a press without Blender, from the solve
  over a conformal unwrap between its pins to the fill and the check of the written UV.
- The line is straight within two steps of float32, and it is a spring: every other side of the patches beside it keeps
  its length within .2 % and its direction within .1 degrees of the press without the word. On flat walls it stands
  where it stood, up to one shift, within two steps of float32. A joint that ends inside the line keeps its direction
  too, and the largest change of the length of one is what the outcome names.
- The inside of a patch beside a line laid by its shape stands in the columns of the wall, whatever the unwrap made of it.
- What the fill cannot do has a name, and the name is read from the written map.
"""

from collections import Counter
from dataclasses import replace
from itertools import pairwise
from math import atan2, copysign, cos, degrees, dist, hypot, pi, sin
from types import SimpleNamespace as Record

import pytest

from scaffold_core.layer_2_geometry.measures import add, cross, dot
from scaffold_core.layer_5_runtime import pins, quilt_fill, uv_transfer
from scaffold_core.layer_5_runtime.axis_solve import merge_sites
from scaffold_core.layer_5_runtime.islands import _ear_clip, _plane_basis
from scaffold_core.layer_5_runtime.uv_quality import storage_step, stored_uv
from scaffold_core.pipeline.height_layout import make_height_layout
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.test_bevel_joins import _orders
from scaffold_core.tests.test_filter_switches import UP
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.tests.test_layer_4_bevels import _permuted
from scaffold_core.tests.test_names_decide_nothing import named
from scaffold_core.tests.test_straight_lines import (
    LEVEL, POSES, ROWS, STEEP, _columns, _cone, _crossed, _height, _leaning_wall, _marked, _panels, _planned, _quarter, _room_corner, _row,
    _shares, _solved, _three, _walls, _wave, _wavy_joint,
)

np = pytest.importorskip("numpy")
LENGTH, TURN = .002, .1  # the word of the owner: a line moves no other side
IDENTITY = tuple(tuple(float(i == j) for j in range(4)) for i in range(4))


# ------------------------------------------------------------------------------------------ a press without Blender


class _Loop:
    """A corner of a face in the BMesh, its UV stored as float32."""

    def __init__(self, face, vert, item):
        self.face, self.vert, self.item = face, vert, item

    def __getitem__(self, layer):
        return self

    uv = property(lambda self: self.item.vector, lambda self, place: setattr(self.item, "vector", stored_uv(place)))


class _Vertices(list):
    def index_update(self):
        pass


def _mesh_of(source):
    """The mesh of a source named by Blender, every polygon cut into ears."""
    loops, polygons, cells = [], [], []
    for face in source.faces.values():
        ring, first = [source.vertices[v].position for v in face.vertex_ids], len(loops)
        loops += [Record(vertex_index=int(v[1:]), edge_index=int(e[1:])) for v, e in zip(face.vertex_ids, face.edge_ids, strict=True)]
        normal = (0., 0., 0.)
        for p, q in pairwise([*ring, ring[0]]):
            normal = add(normal, cross(p, q))
        u, v = _plane_basis(tuple(x / hypot(*normal) for x in normal))
        cells += [Record(polygon_index=len(polygons), loops=tuple(first + i for i in cell))
                  for cell in _ear_clip([(dot(p, u), dot(p, v)) for p in ring])]
        polygons.append(Record(index=len(polygons), loop_indices=range(first, len(loops))))
    return Record(is_editmode=False, loops=loops, polygons=polygons, loop_triangles=cells, calc_loop_triangles=lambda: None,
                  vertices=[Record(co=ref.position, index=i) for i, ref in enumerate(source.vertices.values())],
                  uv_layers=Record(active=Record(name="Scaffold", uv=[Record(vector=(0., 0.)) for _ in loops])))


def _bmesh_of(mesh):
    corners, faces = {}, []
    for polygon in mesh.polygons:
        face = Record(index=polygon.index)
        face.loops = [_Loop(face, mesh.vertices[mesh.loops[i].vertex_index], mesh.uv_layers.active.uv[i]) for i in polygon.loop_indices]
        corners.update(zip(polygon.loop_indices, face.loops))
        faces.append(face)
    return Record(faces=faces, verts=_Vertices(mesh.vertices), loops=Record(layers=Record(uv=mesh.uv_layers)),
                  calc_loop_triangles=lambda: [tuple(corners[i] for i in cell.loops) for cell in mesh.loop_triangles])


def _corner(mesh, polygon, i):
    return f"f{polygon.index}", f"v{mesh.loops[i].vertex_index}"


def _conformal(mesh):
    """A row for every triangle: over the complex UV of its corners it gives (s1 - s2) * sqrt(2 * area), the lack of
    conformity that Blender's unwrap makes least in the sum of squares."""
    system = np.zeros((len(mesh.loop_triangles), len(mesh.loops)), complex)
    for row, cell in zip(system, mesh.loop_triangles):
        a, b, c = (np.array(mesh.vertices[mesh.loops[i].vertex_index].co) for i in cell.loops)
        turn = complex((c - a) @ (b - a), np.linalg.norm(np.cross(b - a, c - a))) / ((b - a) @ (b - a))  # c - a over b - a
        if turn.imag:  # a triangle without area lacks nothing
            row[[*cell.loops]] = np.array((turn - 1., -turn, 1.)) / np.sqrt(turn.imag)
    return system


def _unwrap(mesh, result):
    """The conformal map of every quilt between its pins, as in Blender."""
    sides, pins = {}, {(pin.vertex_id, pin.patch_id): pin.uv for pin in result.vertices if pin.pinned}
    for polygon in mesh.polygons:
        ids = list(polygon.loop_indices)
        for i, j in zip(ids, ids[1:] + ids[:1]):
            sides.setdefault(mesh.loops[i].edge_index, []).append((i, j))
    sewn = [pair for edge, both in sides.items() if len(both) == 2 and f"e{edge}" not in result.uv_cut_source_edge_ids
            for pair in zip(both[0], both[1][::-1])]
    root = merge_sites(range(len(mesh.loops)), sewn)
    column = {site: i for i, site in enumerate(dict.fromkeys(root))}
    fixed = {}
    for polygon in mesh.polygons:
        for i in polygon.loop_indices:
            face, vertex = _corner(mesh, polygon, i)
            place = pins.get((result.vertex_by_face_corner.get((face, vertex)), result.patch_by_source_face[face]))
            if place is not None:
                fixed[column[root[i]]] = complex(*stored_uv(place))
    system = _conformal(mesh) @ np.eye(len(column))[[column[site] for site in root]]
    known, free = list(fixed), [i for i in range(len(column)) if i not in fixed]
    at = np.zeros(len(column), complex)
    at[known] = list(fixed.values())
    at[free] = np.linalg.lstsq(system[:, free], -system[:, known] @ at[known], rcond=None)[0]
    for item, site in zip(mesh.uv_layers.active.uv, root, strict=True):
        item.vector = stored_uv((at[column[site]].real, at[column[site]].imag))


def _press(source, mode="U", up=UP, result=None, layout=None, wall_islands=()):
    """U or S on a mesh with the names of Blender. The verdicts here know only a good map and a bad one."""
    result = result or _solved(source, mode, mode == "S", up)
    mesh, info = _mesh_of(source), {}
    _unwrap(mesh, result)
    uv_transfer._apply_layout(_bmesh_of(mesh), result, layout, constrained=True, strip_rows=mode == "S", summary=info,
                              wall_islands=wall_islands)
    press = Record(source=source, result=result, mesh=mesh, info=info)
    press.quality, crossed = uv_transfer.measure_quilt_uvs(mesh, result, {island.id for island in result.assembly.islands})
    assert not crossed
    info["quality"] = {key: {"verdict": "ACCEPTED" if quality.valid else "BROKEN", "refinement": info["conformal"].get(key, "")}
                       for key, quality in press.quality.items()}
    return press


def _pair(source, *paths, mode="U", up=UP):
    """The press without the word, the one with it, and the paths, all by the names of Blender."""
    name = dict(zip(source.vertices, named(source, "of Blender").vertices))
    base, line = (_press(named(mesh, "of Blender"), mode, up) for mesh in (source, _marked(source, *paths)))
    return base, line, [[name[vertex] for vertex in path] for path in paths]


def _written(press):
    return uv_transfer._corners(press.mesh, press.result)


def _names(press):
    return [(name, about) for _, name, about in uv_transfer.read_lines(press.mesh, press.result, press.info)]


def _places(press):
    """Every place of a vertex in the written map, by its patch."""
    places = {}
    for polygon in press.mesh.polygons:
        for i in polygon.loop_indices:
            face, vertex = _corner(press.mesh, polygon, i)
            places.setdefault((press.result.patch_by_source_face[face], vertex), set()).add(press.mesh.uv_layers.active.uv[i].vector)
    return places


def _beside(press, path):
    """The patches with a face along the path."""
    edges = {frozenset(pair) for pair in pairwise(path)}
    return {press.result.patch_by_source_face[key] for key, face in press.source.faces.items()
            if edges & {frozenset(press.source.edges[edge].vertex_ids) for edge in face.edge_ids}}


def _off(press, path):
    """The largest distance of the path from its chord in the map, in steps of its float32, over the patches beside it."""
    places, steps = _places(press), []
    for patch in _beside(press, path):
        row = [places[patch, vertex] for vertex in path if (patch, vertex) in places]
        (x, y), (u, v) = min(row[0]), min(row[-1])
        off = max(abs((a - x) * (v - y) - (b - y) * (u - x)) for at in row for a, b in at) / dist((x, y), (u, v))
        steps.append(off / storage_step(max(abs(c) for at in row for uv in at for c in uv)))
    return max(steps)


def _others(base, line, paths):
    """The change of the length and of the direction of every edge around the patches beside the paths, but for those on
    a path; and whether the edge is of a joint that ends inside one."""
    before, after, changes = _places(base), _places(line), {}
    patches, owners, source = set().union(*(_beside(base, path) for path in paths)), base.result.patch_by_source_face, base.source
    inner = {vertex for path in paths for vertex in path[1:-1]}
    joints = [{end.source_vertex_id for end in (run.start, *run.stations, run.end) if end} for quilt in base.result.constraints
              for run in quilt.runs if inner & {run.start.source_vertex_id, run.end.source_vertex_id}]
    uses = Counter((edge, owners[key]) for key, face in source.faces.items() for edge in face.edge_ids)
    for (edge, patch), count in uses.items():
        ends = source.edges[edge].vertex_ids
        if count > 1 or patch not in patches or any(row.issuperset(ends) for row in ({*path} for path in paths)):
            continue
        ((a, b), (c, d)), ((e, f), (g, h)) = ([min(places[patch, vertex]) for vertex in ends] for places in (before, after))
        turn = atan2((c - a) * (h - f) - (d - b) * (g - e), (c - a) * (g - e) + (d - b) * (h - f))
        changes[edge, patch] = dist((e, f), (g, h)) / dist((a, b), (c, d)) - 1., degrees(turn), any(row.issuperset(ends) for row in joints)
    return changes


def _check_spring(base, line, paths, count, joints=0):
    """The paths are straight, no triangle of the map is flat or turned over, and none of so many other edges around the
    patches beside them has moved. So many more, of the joints that end inside them, change their length alone, and the
    outcome names the one that changes most."""
    assert all(_off(line, path) <= 2. for path in paths) and all(_off(base, path) > 1.e4 for path in paths)
    assert all(quality.valid for quality in line.quality.values()), line.quality
    changes = _others(base, line, paths).values()
    slides = [length for length, _, joint in changes if joint]
    assert (len(changes) - len(slides), len(slides)) == (count, joints), changes
    assert all(abs(turn) <= TURN for _, turn, _ in changes), changes
    assert all(abs(length) <= LENGTH for length, _, joint in changes if not joint), changes
    named = {outcome.joint_change_percent / 100. for outcome in line.result.line_outcomes}
    assert max(slides, key=abs, default=0.) == pytest.approx(max(named, key=abs), abs=LENGTH), (slides, named)


def _check_energy(source, line, tops, height):
    """The fill distorts the walls of these tops no more than the map by columns does: the top of each on the line,
    height(along the row), its points by the measured length, the foot as it is, every column linear in height. That map
    keeps the same pins, so a fill that bends nothing more than it must is never beyond it."""
    system, uv = _conformal(line.mesh), np.array([complex(*item.vector) for item in line.mesh.uv_layers.active.uv])
    rings = [face.vertex_ids for face in source.faces.values()]
    at, start, count = {key: np.array(ref.position) for key, ref in source.vertices.items()}, 0., 0
    for top in tops:
        columns = [vertex.rsplit("_")[0] for vertex in top]
        along = lambda vertex, row: dist(at[vertex][:2], at[f"{columns[0]}_{row}"][:2])
        width, place = along(top[-1], ROWS), {}
        for column, share in zip(columns, _shares(source, top), strict=True):
            for row in range(ROWS + 1):
                vertex, foot, up = f"{column}_{row}", along(f"{column}_0", 0), row / ROWS
                place[vertex] = complex(foot + (width * share - foot) * up, height(start + width * share) * up)
        start += width
        cells = [i for i, cell in enumerate(line.mesh.loop_triangles) if {*rings[cell.polygon_index]} <= place.keys()]
        loops = [vertex for ring in rings for vertex in ring]
        fill, by_columns = (np.linalg.norm(system[cells] @ values) for values in (
            uv, np.array([place.get(vertex, 0.) for vertex in loops])))
        assert len(cells) == 2 * ROWS * (len(top) - 1) and fill <= by_columns
        count += 1
    assert count


# ------------------------------------------------------------------------------------------ straight, and nobody pays


@pytest.mark.parametrize("mode", "US")
@pytest.mark.parametrize("percent", (0, 1, 5, 20, 50))
def test_a_wavy_top_between_two_walls_is_straight_in_the_map(percent, mode):
    low, high = 2., 2. * (1. + percent / 100.)
    corners = (2., low), (6., high)
    source, (_, top, _), _ = _walls([(x, (x, z)) for x, z in ((0., low), *corners, (8., high))],
                                    [[(1., low)], _wave(*corners), [(7., high)]])
    base, line, paths = _pair(source, top, mode=mode)
    assert _names(line) == [("", ())]
    _check_spring(base, line, paths, 20)
    _check_energy(source, line, [top], lambda along: low + (high - low) * along / 4.)


@pytest.mark.parametrize("mode", "US")
@pytest.mark.parametrize("angle, shift", ((0., 0.), (0., 40.), (37., 40.), (-71., -40.)))
def test_the_tops_of_three_walls_are_straight_in_the_map_wherever_they_stand(angle, shift, mode):
    source, tops, _ = _three()
    base, line, paths = _pair(moved(source, angle, shift), *tops, mode=mode, up=turned(UP, angle))
    assert _names(line) == [("", ())]
    path = [*paths[0], *paths[1][1:], *paths[2][1:]]
    _check_spring(base, line, [path], 48, joints=2 * 2 * ROWS)  # two joints, each on its two sides
    _check_energy(source, line, tops, _height)


@pytest.mark.parametrize("mode", "US")
@pytest.mark.parametrize("make, change, others, joints", (
    (lambda: _crossed(2.5, 3.5, (3.1, 2.4)), .25, 8, 4),  # two sides on one leaning line, under the seam and over it
    (lambda: _crossed(3., 3., (3., 2.1), band=.15), -2. / 3., 8, 4),  # a strip of 15 cm goes to 5 cm
    (lambda: _wavy_joint((3.1, .7), (2.9, 1.4), (3., 2.1))[:2], -1. / 7., 8, 2)))  # the last edge of a wavy joint
def test_a_joint_that_ends_inside_a_line_changes_its_length_alone(make, change, others, joints, mode):
    source, top = make()
    base, line, paths = _pair(source, top, mode=mode)
    assert {name for name, _ in _names(line)} == {""}
    _check_spring(base, line, paths, others, joints)
    assert all(outcome.joint_change_percent == pytest.approx(100. * change, abs=1.e-3) for outcome in line.result.line_outcomes)


def _bowed(bow, side, lean=0., curved="", head=2.):
    """Two walls of quads in one plane, 3 x 2 m and 1 x 2 m, the top of the first one a wave of 40 cm; that top, and its left
    side, column 0, or the joint, column 8, head metres high: this one leans and is bowed outwards. curved: a "quarter" of a
    cylinder on the left, or the first "wall" itself, takes the rigid frame."""
    corners, points = ((0., 2.), (3., head)), {}
    for c, (x, z) in enumerate((corners[0], *_wave(*corners, 8, .4), corners[1], (4., 2.))):
        for r in range(5):
            along = x + (lean * (r / 4. - 1.) + copysign(bow, x - 1.) * sin(pi * r / 4) if c == side else 0.)
            points[f"w{c}_{r}"] = along, 0., z * r / 4.
            if curved == "wall":  # round 2 m, and from the joint straight on
                turn, on = min(along, 3.) / 2., max(along - 3., 0.)
                points[f"w{c}_{r}"] = 2. * sin(turn) + on * cos(turn), 2. - 2. * cos(turn) + on * sin(turn), z * r / 4.
    faces = [[f"w{c}_{r}", f"w{c + 1}_{r}", f"w{c + 1}_{r + 1}", f"w{c}_{r + 1}"] for c in range(9) for r in range(4)]
    left, joint = ([f"w{c}_{r}" for r in range(5)] for c in (0, 8))
    if curved == "quarter":
        (first, _, _, last), *rest = _quarter(points)
        faces += [[first, *left, last], *rest]
    return _panels(points, *faces, seams=[*pairwise(joint), *(pairwise(left) if curved == "quarter" else ())]), [
        f"w{c}_4" for c in range(9)], joint if side else left


@pytest.mark.parametrize("mode", "US")
@pytest.mark.parametrize("angle, shift", ((0., 0.), (37., 40.), (-71., -40.)))
@pytest.mark.parametrize("bow, lean, curved, kind, sides", (
    (0., 0., "", "SHARED_A", (0, 8)), (.002, 0., "", "SHARED_A", (0, 8)), (.005, 0., "", "FREE", (0, 8)), (.02, 0., "", "FREE", (0, 8)),
    (-.02, 0., "", "FREE", (0, 8)), (.002, .2, "", "OBLIQUE", (0, 8)), (.08, 0., "quarter", "OBLIQUE", (8,))))
def test_a_bowed_side_holds_with_the_vertices_inside_it(bow, lean, curved, kind, sides, angle, shift, mode):
    for side in sides:
        source, top, bowed = _bowed(bow, side, lean, curved)
        source = moved(source, angle, shift)
        base, line, _ = _pair(source, top, mode=mode, up=turned(UP, angle))
        name = dict(zip(source.vertices, base.source.vertices))
        bowed, before, after = [name[vertex] for vertex in bowed], _places(base), _places(line)
        patches = [patch for patch, vertex in before if vertex == bowed[1]]  # the wall with the line and, sewn to it, the other one
        assert [run.kind for quilt in base.result.constraints for run in quilt.runs
                if {run.start.source_vertex_id, run.end.source_vertex_id} == {bowed[0], bowed[-1]}] == [kind] * len(patches)
        assert _names(line) == [("", ())] and len(patches) == (2 if side else 1)
        step = max(storage_step(x) for ref in source.vertices.values() for x in (4., *ref.position))
        for patch in patches:
            shifts = [tuple(b - a for a, b in zip(min(before[patch, vertex]), min(after[patch, vertex]))) for vertex in bowed]
            assert max(abs(x - y) for one in shifts for x, y in zip(one, shifts[0])) <= 2. * step, (side, shifts)


def test_no_shape_is_read_without_the_word(monkeypatch):
    read, shape = [], pins._shape
    monkeypatch.setattr(pins, "_shape", lambda *of: read.append(of[0].id) or shape(*of))
    source, top, _ = _bowed(.02, 8)
    _pair(source, top)
    assert len(read) == 1  # the joint of the wall with the line, in the press with the word


@pytest.mark.parametrize("bow, reason", ((.05, ""), (.08, "LINE_SIDE_FREE")))
def test_a_bowed_side_of_a_wall_that_is_not_flat_refuses_the_line(bow, reason):
    # Up to 5 cm the solve lays the joint straight, with the word and without it. Beyond, the shape of the joint lies in no plane.
    source, top, _ = _bowed(bow, 8, curved="wall")
    _, line, _ = _pair(source, top)
    assert [skeleton.frame for skeleton in line.result.skeletons] == ["FRAME_FREE"] and _names(line) == [(reason, ())]


@pytest.mark.parametrize("mode", "US")
def test_a_bowed_joint_that_slides_keeps_the_direction_of_its_every_edge(mode):
    source, top, joint = _bowed(.002, 8, lean=.2, head=2.3)
    base, line, _ = _pair(source, [*top, "w9_4"], mode=mode)
    name = dict(zip(source.vertices, base.source.vertices))
    changes = _others(base, line, [[name[vertex] for vertex in (*top, "w9_4")]])
    edges = {frozenset(name[vertex] for vertex in pair) for pair in pairwise(joint)}
    slides = [change for (edge, _), change in changes.items() if {*base.source.edges[edge].vertex_ids} in edges]
    assert _names(line) == [("", ())] and len(slides) == 2 * 4
    assert all(abs(turn) < 1.e-3 and length == pytest.approx(2. / 2.3 - 1., abs=1.e-5) for length, turn, _ in slides), slides


def test_an_arc_between_the_two_ends_of_the_line_keeps_its_shape():
    # A flat lens stands on the wall: its foot is the line, and its head goes from one end of the line to the other.
    points = _row("t", [(x, 2. + d) for x, d in enumerate((0., .03, .04, .03, 0.))]) | _row("r", [(.5 * i, 2. + .15 * sin(pi * i / 8)) for i in range(8)])
    tops, arc = [f"t{i}" for i in range(5)], [f"r{i}" for i in range(7, 0, -1)]
    del points["r0"]
    source = _panels({**points, "a": (0., 0.), "b": (4., 0.)}, ["a", "b", *tops[::-1]], [*tops, *arc], seams=[*pairwise(tops)])
    base, line, _ = _pair(source, tops)
    name = dict(zip(source.vertices, base.source.vertices))
    before, after = _places(base), _places(line)
    assert _names(line) == [("", ())] * 2 and len(line.result.line_outcomes[0].run_ids) == 1
    for (patch, vertex), places in before.items():
        if vertex in {name[key] for key in arc}:
            assert min(after[patch, vertex]) == pytest.approx(min(places), abs=2. * storage_step(4.))


def test_a_leaning_side_holds_with_the_vertices_inside_it():
    # A wall by columns: a vertex of its leaning foot under every one of the top, and nothing but its ends has a place
    # in the solve. Without a rigid frame the fill would bend it under the new top.
    top = [(0., 2.), *_wave((0., 2.), (4., 2.1), 8, .15), (4., 2.1)]
    points = {**_row("t", top), **_row("n", [(x, -x / 8.) for x, _ in top]), "a": (0., 0.), "f": (4., 4.), "h": (0., 4.),
              "c": (6., -.5), "d": (6., 2.1)}
    tops, curved = [f"t{i}" for i in range(9)], [["n0" if v == "a" else v for v in face] for face in _quarter(points)]
    del points["a"]
    source = _panels(points, *([f"n{i}", f"n{i + 1}", f"t{i + 1}", f"t{i}"] for i in range(8)), ["n8", "c", "d", "t8"], [*tops, "f", "h"], *curved,
                     seams=[*pairwise(tops), ("n0", "t0"), ("n8", "t8")])
    base, line, paths = _pair(source, tops)
    assert [skeleton.frame for skeleton in line.result.skeletons] == ["FRAME_FREE"] and _names(line) == [("", ())] * 2
    _check_spring(base, line, paths, 13)


@pytest.mark.parametrize("make, others", ((_leaning_wall, 8), (_room_corner, 6)))
def test_a_wall_of_one_polygon_gets_a_map_with_its_straight_top(make, others):
    source, top = make()
    base, line, paths = _pair(source, top, up=None)
    corners = [{f"v{line.mesh.loops[i].vertex_index}" for i in cell.loops} for cell in line.mesh.loop_triangles]
    assert sum(corner <= {*paths[0]} for corner in corners) > 1  # the ears of the wave: flat, once it is straight
    assert _names(line) == [("", ())] * 2  # a line for either side of the seam that has the word
    _check_spring(base, line, paths, others)
    # The triangles change, the faces do not: each cell stays in its face, and the outline of a face goes the same way round.
    flat = [tuple(cell.loops) for cell in line.mesh.loop_triangles]
    owner = {i: polygon.index for polygon in line.mesh.polygons for i in polygon.loop_indices}
    turned_cells = uv_transfer.turn_diagonals(line.result, _written(line), flat)
    assert len({*turned_cells} - {*flat}) > 1 and [{owner[i]} for i, _, _ in flat] == [{owner[i] for i in cell} for cell in turned_cells]
    outline = [{(i, j) for i, j in edges if (j, i) not in edges} for edges in (
        {edge for cell in cells for edge in zip(cell, cell[1:] + cell[:1])} for cells in (flat, turned_cells))]
    assert outline[0] == outline[1] and len(outline[0]) == len(owner)


@pytest.mark.parametrize("lean, name", ((.095, ""), (.1, "LINE_BY_LENGTH")))
def test_a_line_divided_by_length_says_so(lean, name):
    source, top = _cone(lean)
    _, line, (path,) = _pair(source, top)
    assert _names(line) == [(name, ())] and _off(line, path) <= 2.


def test_triangles_with_nothing_off_the_line_beside_them_stay_flat_for_the_check():
    source, top = _room_corner()
    _, line, _ = _pair(source, top, up=None)
    on = uv_transfer.standing_lines(line.result, _written(line))
    flat = [cell for cell in (tuple(cell.loops) for cell in line.mesh.loop_triangles) if all(on.get(i) for i in cell)]
    assert len(flat) > 1 and uv_transfer.turn_diagonals(line.result, _written(line), flat) == flat


def test_a_patch_between_two_lines_holds_for_neither():
    # A wall on either side of a panel, each with its top marked. The panel has a side from the end of one line to the
    # start of the other, and in its level foot a vertex 4 mm off it, which the fill lets go of.
    left, right = ([(x, 2.), *_wave((x, 2.), (x + 4., 2.), 8), (x + 4., 2.)] for x in (0., 8.))
    points = {**_row("t", left), **_row("u", right), "a": (0., 0.), "b": (4., 0.), "m": (6., -.004), "c": (8., 0.), "d": (12., 0.)}
    tops = [[f"{letter}{i}" for i in range(9)] for letter in "tu"]
    source = _panels(points, ["a", "b", *tops[0][::-1]], ["m", "c", "u0", "t8", "b"], ["c", "d", *tops[1][::-1]],
                     seams=[("b", "t8"), ("c", "u0")])
    base, line, paths = _pair(source, *tops)
    assert base.info["conformal"] == line.info["conformal"] == {"island:0": "SLIDING_RELEASED 1"}
    assert _names(line) == [("", ())] * 2
    _check_spring(base, line, paths, 6)


def test_a_triangle_in_the_corner_of_two_lines_is_not_flat():
    # Its corners are all on a line, but not on one.
    top, side = [(0., 2.), *_wave((0., 2.), (4., 2.), 8), (4., 2.)], [(4., 0.), (4.1, .5), (3.9, 1.), (4., 1.5)]
    tops, sides = [f"t{i}" for i in range(9)], [*(f"s{i}" for i in range(4)), "t8"]
    source = _panels({**_row("t", top), **_row("s", side), "a": (0., 0.)}, ["a", *sides, *tops[-2::-1]])
    _, line, (over, beside) = _pair(source, tops, sides)
    assert _names(line) == [("", ())] * 2
    loop = {f"v{line.mesh.loops[i].vertex_index}": i for i in line.mesh.polygons[0].loop_indices}
    foot = loop[named(source, "of Blender").faces["f0"].vertex_ids[0]]
    corner = [(loop[over[-2]], loop[beside[-2]], loop[over[-1]]), (loop[over[-2]], foot, loop[beside[-2]])]
    assert all(uv_transfer.standing_lines(line.result, _written(line)).get(i) for i in corner[0])
    assert uv_transfer.turn_diagonals(line.result, _written(line), corner) == corner


def _oblique():
    """The leaning wall under another one, its right side b-s-t8 without a place in the solve and its top shorter than
    the wave. Over them a panel whose level top has the vertex m 4 mm off its line: the fill lets go of that one."""
    top = [(0., 2.), *_wave((0., 2.), (4., 1.5), 8), (4., 1.5)]
    points = {**_row("t", top), "a": (0., 0.), "b": (5., -.7), "s": (4.5, .4), "e": (6., 1.5), "f": (6., 4.), "h": (0., 4.),
              "k": (0., 5.), "m": (3., 5.004), "g": (6., 5.)}
    tops = [f"t{i}" for i in range(9)]
    return _panels(points, ["a", "b", "s", *tops[::-1]], [*tops, "e", "f", "h"], ["h", "f", "g", "m", "k"],
                   seams=[*pairwise(tops), ("f", "h")]), tops


@pytest.mark.parametrize("words", ((0,), (1,), (0, 1)))
def test_an_oblique_side_and_the_sewn_neighbour_do_not_pay_for_a_line_that_is_shorter_than_its_wave(words):
    source, top = _oblique()
    base, line, paths = _pair(source, top, up=None)
    if len(words) == 1:  # the word on one side of the seam only: the other one holds as well
        plan = _planned(line.source, up=None)
        snapshot = plan.context.filter_snapshot
        directives = [snapshot.lines[i] for i in words]
        assert len(snapshot.lines) == 2
        context = replace(plan.context, filter_snapshot=replace(snapshot, lines=directives))
        line = _press(line.source, result=solve_quilts(replace(plan, context=context), structural_rows=False)[0])
    assert {"b", "s"}.isdisjoint(pin.source_vertex_id for pin in _solved(source, rows=False, up=None).vertices)
    assert set(base.info["conformal"].values()) == set(line.info["conformal"].values()) == {"SLIDING_RELEASED 1"}
    assert _names(line) == [("", ())] * len(words)
    _check_spring(base, line, paths, 8)


# ------------------------------------------------------------------------------------------ the inside of a patch beside a line


@pytest.fixture
def poured(monkeypatch):
    """An unwrap that lays every place without a pin up to 5 cm from where the conformal of the core does, and what the fill
    of the lines made of it in every press: the map before, the map after, the axes by patch, the lines it was refused for."""
    whole, fill, seen = _unwrap, quilt_fill.fill_lines, []

    def other(mesh, result):
        whole(mesh, result)
        pins = {(pin.patch_id, pin.vertex_id) for pin in result.vertices if pin.pinned}
        for polygon in mesh.polygons:
            for i in polygon.loop_indices:
                face, vertex = _corner(mesh, polygon, i)
                if (result.patch_by_source_face[face], result.vertex_by_face_corner[face, vertex]) not in pins:
                    u, v = mesh.uv_layers.active.uv[i].vector
                    mesh.uv_layers.active.uv[i].vector = stored_uv((u + .05 * sin(3. * u + 2. * v), v + .05 * cos(2. * u + 3. * v)))

    def filled(result, faces, xyz, triangles, uv, standing):
        after = fill(result, faces, xyz, triangles, uv, standing)
        seen.append((uv, *after))
        return after

    monkeypatch.setitem(globals(), "_unwrap", other)
    monkeypatch.setattr(quilt_fill, "fill_lines", filled)
    return seen


@pytest.mark.parametrize("angle, shift", POSES)
@pytest.mark.parametrize("heights", (LEVEL["level"][0], STEEP["50 degrees between two upright sides"][0]), ids=("level", "steep"))
def test_the_rows_of_a_wall_stay_over_the_foot_whatever_the_unwrap_made_of_them(heights, angle, shift, request):
    source, top = _columns(heights)
    flat = _press(named(moved(source, angle, shift), "of Blender"), up=turned(UP, angle))  # as the wall is
    marked = named(_marked(moved(source, angle, shift), top), "of Blender")
    whole = _press(marked, up=turned(UP, angle))
    request.getfixturevalue("poured")
    line = _press(marked, up=turned(UP, angle))
    assert _written(line) == _written(whole)
    name = dict(zip(source.vertices, line.source.vertices))
    before, after = ({vertex: min(at) for (_, vertex), at in _places(press).items()} for press in (flat, line))
    a, b = name["v0_0"], name["v24_0"]
    along = [(q - p) / dist(before[a], before[b]) for p, q in zip(before[a], before[b])]
    shifts = {vertex: sum((q - o - p + n) * x for p, q, n, o, x in zip(before[vertex], after[vertex], before[a], after[a], along))
              for vertex in name.values()}
    assert _names(line) == [("", ())] and max(map(abs, shifts.values())) < .001 * dist(before[a], before[b]) / 24


def test_the_fill_of_a_line_touches_no_other_patch(poured):
    source, tops, _ = _three()
    line = _press(named(_marked(source, tops[1]), "of Blender"))
    (before, after, columns, refused), = poured
    owner, (patch,) = line.result.patch_by_source_face, columns
    assert _names(line) == [("", ())] and not refused
    assert {owner[face] for face in before if before[face] != after[face]} == {patch} and len({*owner.values()}) == 3


@pytest.mark.parametrize("gone", (False, True))
def test_beside_a_line_by_length_or_one_whose_pins_went_the_unwrap_stays(poured, gone):
    source, top = _columns(LEVEL["level"][0]) if gone else _cone(.1)
    marked = named(_marked(source, top), "of Blender")
    result, level = _solved(marked, rows=False), {f"v{i}" for i in range(4, 125, 5)}
    if gone:  # the stations of a relief take the place of the pins of the line, at the same sites
        result = replace(result, vertices=tuple(replace(pin, uv=(pin.uv[0], pin.uv[1] + .01 * sin(pin.uv[0])))
                                                if pin.source_vertex_id in level else pin for pin in result.vertices))
    line = _press(marked, result=result)
    (before, after, columns, refused), = poured
    assert before == after and not columns and not refused
    assert [name for name, _ in _names(line)] == ["LINE_NOT_STRAIGHT" if gone else "LINE_BY_LENGTH"]


def test_a_pin_inside_a_patch_beside_a_line_holds(poured):
    source, top = _columns(LEVEL["level"][0])
    marked = named(_marked(source, top), "of Blender")
    result, name = _solved(marked, rows=False), dict(zip(source.vertices, marked.vertices))["v12_2"]
    site, = {(patch, result.vertex_by_face_corner[face, name]) for face, patch in result.patch_by_source_face.items()
             if (face, name) in result.vertex_by_face_corner}
    pin = replace(result.vertices[0], patch_id=site[0], vertex_id=site[1], source_vertex_id=name, uv=(3.03, 1.28))
    line = _press(marked, result=replace(result, vertices=(*result.vertices, pin)))
    assert _names(line) == [("", ())] and _places(line)[site[0], name] == {stored_uv(pin.uv)} and len(poured[0][2]) == 1


def _one_inside(at, top, width=1.):
    """A wall 1.5 m high of eight triangles round one vertex, under a top that the line lays level."""
    points = {f"v{c}_{r}": (width * c / 2., .75 * r) for c in range(3) for r in range(3)}
    points |= {"v1_1": (width * at[0], at[1]), "v1_2": (width / 2., top)}
    cells = ("00 10 01", "10 11 01", "01 11 02", "11 12 02", "10 20 11", "20 21 11", "11 21 22", "11 22 12") if top > 1.5 else (
        "00 10 01", "10 11 01", "01 11 02", "11 12 02", "10 20 11", "20 21 11", "11 21 12", "21 22 12")
    return _panels(points, *([f"v{c}_{r}" for c, r in cell.split()] for cell in cells)), ["v0_2", "v1_2", "v2_2"]


@pytest.mark.parametrize("width", (1., 2.5))
def test_a_repair_moves_the_inside_beside_a_line_along_its_column_alone(poured, width):
    source, top = _one_inside((.44, 1.01), 1.84, width)
    line = _press(named(_marked(source, top), "of Blender"))
    _check_columns(line, poured, "LOCAL_FREE")
    assert _names(line) == [("", ())]


def _check_columns(line, poured, repair):
    """The repair moved a vertex in the patch beside the line, and every one of them along the axis of the line alone."""
    (_, filled, columns, _), = poured
    (patch, (axis,)), = columns.items()
    moves = [(a, b) for face, corners in filled.items() if line.result.patch_by_source_face[face] == patch
             for a, b in zip(corners, (at for name, _, at in _written(line).values() if name == face), strict=True)]
    keep = axis == "AXIS_A"
    assert line.info["conformal"] == {"island:0": repair} and any(a != b for a, b in moves)
    assert all(a[keep] == b[keep] for a, b in moves)


def test_a_repair_elsewhere_in_the_quilt_moves_the_inside_beside_a_line_along_its_column_alone(poured):
    """The slope of a narrow wall two walls away is laid by a solve of the whole quilt."""
    source, top = _narrow(between=True)
    at = {key: ref.position for key, ref in source.vertices.items()}
    faces, seams = [list(face.vertex_ids) for face in source.faces.values()], [tuple(source.edges[mark.target_id].vertex_ids) for mark in source.marks]
    wall, = (face for face in faces if {"a", "b"} <= {*face})
    at |= {f"i{c}": (.5 * c, 0., 1.) for c in range(1, 8)} | {f"n{c}": (.5 * c, 0., 0.) for c in range(1, 8)}
    ring = lambda row: ["a" if row == "n" else "t0", *(f"{row}{c}" for c in range(1, 8)), "b" if row == "n" else "t8"]
    foot, middle, head = ring("n"), ring("i"), ring("t")
    cells = [[foot[c], foot[c + 1], middle[c + 1], middle[c]] for c in range(1, 7)] + [[middle[c], middle[c + 1], head[c + 1], head[c]] for c in range(1, 7)]
    cells += [["a", "n1", "i1", "t1", "t0"], ["n7", "b", "t8", "t7", "i7"]]
    line = _press(named(_marked(_panels(at, *cells, *(face for face in faces if face is not wall), seams=seams), top), "of Blender"))
    _check_columns(line, poured, "SLIDING_SLOPES 1")
    assert _names(line) == [("", ())]


def test_a_belt_is_compared_with_the_map_where_its_lines_are_filled(poured):
    source, top = _columns(LEVEL["level"][0])
    line = _press(named(_marked(source, top), "of Blender"), wall_islands={"island:0"})
    (before, after, _, _), = poured
    _, _, compared = line.info["_wall_fill"]
    assert before != after and {face: tuple(at.values()) for face, at in compared.items()} == after


def test_a_vertex_of_the_top_on_no_triangle_with_area_does_not_stop_the_fill(poured):
    source, top = _columns(LEVEL["level"][0])
    at = {key: ref.position for key, ref in source.vertices.items()} | {"v23_4": source.vertices["v24_4"].position}
    source = _panels(at, *(face.vertex_ids for face in source.faces.values()))
    line = _press(named(_marked(source, top[:-1]), "of Blender"))
    (before, after, columns, refused), = poured
    assert before != after and len(columns) == 1 and not refused and _names(line) == [("", ())]


def test_a_patch_that_the_core_cannot_fill_keeps_the_unwrap_and_every_repair_of_it_and_is_named(poured):
    """The vertex inside stands higher than the top over it, and the line comes down on it: in its column it has no room."""
    source, top = _one_inside((.29, 1.18), 1.08)
    line = _press(named(_marked(source, top), "of Blender"))
    (before, after, columns, refused), = poured
    assert before == after and not columns and refused == {0}
    assert _names(line) == [("LINE_FILL_KEPT", ())] and line.info["conformal"] == {"island:0": "LOCAL"}
    assert line.quality["island:0"].valid


@pytest.mark.parametrize("order", (1, -1))
def test_every_line_beside_a_patch_that_the_core_cannot_fill_is_named_and_no_other(poured, order):
    walls = [_one_inside((.44, 1.01), 1.84), _one_inside((.29, 1.18), 1.08)]
    points = {f"{n}{vertex}": (ref.position[0] + 10. * n, *ref.position[1:]) for n, (wall, _) in enumerate(walls) for vertex, ref in wall.vertices.items()}
    faces = [[f"{n}{vertex}" for vertex in face.vertex_ids] for n, (wall, _) in enumerate(walls) for face in wall.faces.values()]
    rows = [[f"{n}{vertex}" for vertex in row] for n, (_, top) in enumerate(walls) for row in (top, ["v0_0", "v1_0", "v2_0"])]
    source = _marked(_panels(points, *faces[::order]), *rows)
    line = _press(named(source, "of Blender"))
    refused = {number for number, outcome in enumerate(line.result.line_outcomes)
               if {v for edge in outcome.source_edge_ids for v in line.source.edges[edge].vertex_ids} <= {
                   there for there, here in zip(line.source.vertices, source.vertices) if here[0] == "1"}}
    assert len(refused) == 2 and [name for name, _ in _names(line)] == ["LINE_FILL_KEPT" if number in refused else "" for number in range(4)]


def test_a_wall_with_no_vertex_inside_has_no_rows_that_may_bend(poured):
    """One face, whose triangles with area hang together at a point: the conformal has no answer for them, and there is no question."""
    top = _row("t", [(0., 2.5), (2., 2.5), (2.1, 2.8), (4., 2.8), (4.1, 2.5), (6., 2.5)])
    line = _press(named(_marked(_panels(top | {"a": (0., 0.), "b": (6., 0.)}, ["a", "b", *[*top][::-1]]), [*top]), "of Blender"))
    (before, after, _, refused), = poured
    assert before == after and not refused and {name for name, _ in _names(line)} == {""}


# ------------------------------------------------------------------------------------------ what the fill cannot do


def _narrow(between):
    """A wall with a wavy top, round its corner a wall 75 mm wide whose far side is 2.6 mm longer, a triangle on that one,
    and a quarter of a cylinder: the quilt has no rigid frame, and the fill sees to the slope of the narrow top. between:
    one more wall stands between the two, and half a metre up a step in it, so that no level row leads to the line."""
    top = [(0., 2.), *_wave((0., 2.), (4., 2.), 8), (4., 2.)]
    points = {name: (x, 0., z) for name, (x, z) in _row("t", top).items()} | {"a": (0., 0., 0.), "b": (4., 0., 0.)}
    tops, curved = [f"t{i}" for i in range(9)], _quarter(points)
    foot, head, middle, corner, far, up = "b", "t8", [], (4., 0.), (4., .075), 0.
    if between:
        foot, head, corner, far, up = "u5", "u6", (4., 3.), (3.925, 3.), .5
        points |= _row("u", [(4., y, z) for y, z in ((0., 0.), (0., 2.), (1.5, 2.), (1.5, 0.), (1.5, .5), (3., .5), (3., 2.5), (1.5, 2.5))])
        middle = [["b", "u3", "u4", "u5", "u6", "u7", "u2", "t8"]]
        del points["u0"], points["u1"]
    points |= {"c": (*far, up), "d": (*far, up + 2.0026), "x": (corner[0] + .05, corner[1] + .0375, up + 2.0526)}
    return _panels(points, ["a", "b", *tops[::-1]], [foot, "c", "d", head], [head, "d", "x"], *middle, *curved,
                   seams=[*dict.fromkeys((("b", "t8"), (foot, head))), (head, "d"), ("a", "t0")]), tops


@pytest.mark.parametrize("mode", "US")
def test_a_slope_repair_that_the_line_stops_is_named_with_the_faces_it_stood_for(mode):
    source, top = _narrow(between=False)
    base, line, paths = _pair(source, top, mode=mode)
    assert base.info["conformal"] == {"island:0": "SLIDING_SLOPES 1"} and base.info["lost_slopes"] == {}
    # The top of the narrow wall rises 2.6 mm over 75 mm: 1.985 degrees. The repair would take the end of the line along.
    assert degrees(atan2(.0026, .075)) == pytest.approx(1.985, abs=1.e-3)
    assert line.info["conformal"] == {"island:0": "ANCHOR_CONFLICT"}
    assert _names(line) == [("LINE_REPAIR_LOST", ("f1", "f2"))]  # the narrow wall and the triangle on it
    _check_spring(base, line, paths, 3)


def test_a_lost_repair_is_named_at_the_lines_of_its_own_quilt():
    points, faces, seams, tops = {}, [], [], []
    for i, (source, top) in enumerate((_narrow(between=False), _under())):  # 20 m from each other
        points |= {f"{i}{key}": add(ref.position, (0., 20. * i, 0.)) for key, ref in source.vertices.items()}
        faces += [[f"{i}{key}" for key in face.vertex_ids] for face in source.faces.values()]
        seams += [[f"{i}{key}" for key in source.edges[mark.target_id].vertex_ids] for mark in source.marks]
        tops.append([f"{i}{key}" for key in top])
    base, line, paths = _pair(_panels(points, *faces, seams=[*map(tuple, seams)]), *tops)
    assert len(line.quality) == 2 and sorted(_names(line)) == [("", ())] * 2 + [("LINE_REPAIR_LOST", ("f1", "f2"))]
    _check_spring(base, line, paths, 9)


def _sliver(width):
    """The narrow wall with a sliver on the side of the triangle over it, and one more triangle on the sliver."""
    source, top = _narrow(between=False)
    at = {key: ref.position for key, ref in source.vertices.items()}
    x, d = at["x"], at["d"]
    at |= {"m": ((x[0] + d[0]) / 2. + width, *((a + b) / 2. for a, b in zip(x[1:], d[1:]))), "y": (4.05, .1, 2.0526)}
    return _panels(at, *(list(face.vertex_ids) for face in source.faces.values()), ["x", "d", "m"], ["m", "d", "y"],
                   seams=[tuple(source.edges[mark.target_id].vertex_ids) for mark in source.marks]), top


def test_the_lost_slopes_are_known_in_a_quilt_with_a_triangle_without_area():
    source, top = _sliver(1.e-14)
    _, line, _ = _pair(source, top)
    assert line.quality["island:0"].source_degenerate == 1 and "SOURCE_ISOLATED" in line.info["conformal"]["island:0"]
    assert line.info["lost_slopes"] == {"island:0": ("f1", "f2")}


def test_a_map_with_another_repair_is_still_without_the_slopes(monkeypatch):
    # The unwrap laid the sliver over, by a step of its float32. The fill turns it back, and the slopes stay as they were.
    source, top = _sliver(1.e-4)
    whole = _unwrap

    def folded(mesh, result):
        whole(mesh, result)
        uv = mesh.uv_layers.active.uv
        x, d, _ = (uv[i].vector for i in mesh.polygons[-2].loop_indices)
        off = 2. * storage_step(4.) / dist(x, d)
        for i in (mesh.polygons[-2].loop_indices[2], mesh.polygons[-1].loop_indices[0]):
            uv[i].vector = stored_uv(((x[0] + d[0]) / 2. + off * (d[1] - x[1]), (x[1] + d[1]) / 2. - off * (d[0] - x[0])))

    monkeypatch.setitem(globals(), "_unwrap", folded)
    _, line, _ = _pair(source, top)
    assert line.info["conformal"] == {"island:0": "LOCAL_ORIENTATION ANCHOR_CONFLICT"}
    assert _names(line) == [("LINE_REPAIR_LOST", ("f1", "f2"))]


def test_no_order_chooses_the_faces_that_are_named():
    source, top = _narrow(between=False)
    marked, count = _marked(source, top), 0
    for mesh in (*_orders(marked), *(_permuted(marked, seed)[0] for seed in range(3))):
        line = _press(named(mesh, "of Blender"))
        (name, about), = _names(line)
        faces = [{line.source.vertices[vertex].position for vertex in line.source.faces[face].vertex_ids} for face in about]
        assert name == "LINE_REPAIR_LOST" and len(faces) == 2
        for corners in ("bcd", "dx"):
            assert sum({source.vertices[v].position for v in (*corners, "t8")} == face for face in faces) == 1
        count += 1
    assert count == 5 + 3


@pytest.mark.parametrize("mode", "US")
def test_a_slope_repair_that_passes_beside_a_line_is_not_named(mode):
    source, top = _narrow(between=True)
    base, line, paths = _pair(source, top, mode=mode)
    assert base.info["conformal"] == line.info["conformal"] == {"island:0": "SLIDING_SLOPES 1"}
    assert _names(line) == [("", ())] and line.info["lost_slopes"] == {}
    _check_spring(base, line, paths, 3)


def _under(kink=None):
    """A wall with a wavy top, a panel on it. kink: the level top of the panel has a vertex so far off it."""
    top = [(0., 2.), *_wave((0., 2.), (4., 2.2), 8), (4., 2.2)]
    points = {**_row("t", top), "a": (0., 0.), "b": (4., 0.), "g": (4., 4.), "h": (0., 4.)} | ({"m": (2., 4. + kink)} if kink else {})
    tops = [f"t{i}" for i in range(9)]
    return _panels(points, ["a", "b", *tops[::-1]], [*tops, "g", *(["m"] if kink else []), "h"], seams=[*pairwise(tops)]), tops


def test_a_repair_that_would_move_a_side_beside_the_line_is_refused_and_the_quilt_judged():
    # The solve puts the vertex on the level, a triangle goes flat, and the fill lets go of it. Beside a line it holds.
    base, line, paths = _pair(*_under(.004))
    assert base.info["conformal"] == {"island:0": "SLIDING_RELEASED 1"} and base.quality["island:0"].valid
    assert line.info["conformal"] == {"island:0": "SOURCE_CONTACT_MOVED"} and line.quality["island:0"].collapsed == 1
    assert _off(line, paths[0]) <= 2.  # straight, but in no map one could keep
    assert _names(line) == [("LINE_NOT_STRAIGHT", ("BROKEN", "SOURCE_CONTACT_MOVED"))] * 2


# ------------------------------------------------------------------------------------------ read from the written map


@pytest.mark.parametrize("steps, name", ((1, ""), (1.5, ""), (2.6, "LINE_NOT_STRAIGHT"), (20, "LINE_NOT_STRAIGHT")))
def test_the_name_is_of_the_map_as_written_and_not_of_the_solve(steps, name):
    _, line, (path,) = _pair(*_under())
    assert _names(line) == [("", ())] * 2
    about = (("ACCEPTED", "") if name else ())
    polygon = line.mesh.polygons[0]
    i = next(i for i in polygon.loop_indices if f"v{line.mesh.loops[i].vertex_index}" == path[4])
    ends = [min(_places(line)[line.result.patch_by_source_face["f0"], vertex]) for vertex in (path[0], path[-1])]
    (a, b), (c, d) = ends
    away = steps * storage_step(4.) / dist(*ends)  # across the line: the map reaches as far as 4
    u, v = line.mesh.uv_layers.active.uv[i].vector
    line.mesh.uv_layers.active.uv[i].vector = stored_uv((u + away * (b - d), v + away * (c - a)))
    # One corner of one face: the line on its side is bent, the one on the other side of the seam is not.
    assert _names(line) == [(name, about), ("", ())]


def test_every_corner_at_a_vertex_of_the_line_is_read():
    # Two faces of the wall meet at the vertex, and either may be off the line, to either side.
    source, (top,), _ = _walls([(0., (0., 2.)), (4., (4., 2.))], [_wave((0., 2.), (4., 2.))])
    _, line, (path,) = _pair(source, top)
    items = [line.mesh.uv_layers.active.uv[i] for i, loop in enumerate(line.mesh.loops) if f"v{loop.vertex_index}" == path[7]]
    assert len(items) == 2 and _names(line) == [("", ())]
    for item in items:
        place = item.vector
        for away in (-20, 20):
            item.vector = stored_uv(tuple(x + away * storage_step(4.) for x in place))
            assert _names(line) == [("LINE_NOT_STRAIGHT", ("ACCEPTED", ""))]
        item.vector = place


@pytest.mark.parametrize("kept", (1, 2))
def test_a_line_whose_pins_go_after_the_solve_is_read_from_the_map(kept):
    # The rails of a profile release the pins of a quilt when its lines are laid already.
    source, top = _under()
    marked = named(_marked(source, top), "of Blender")
    result, path = _solved(marked, rows=False), [dict(zip(source.vertices, marked.vertices))[vertex] for vertex in top]
    gone = {*path} - {path[0], path[-1]} if kept == 2 else {*path[1:]}
    line = _press(marked, result=replace(result, vertices=tuple(pin for pin in result.vertices if pin.source_vertex_id not in gone)))
    assert [name for name, _ in _names(line)] == ["LINE_NOT_STRAIGHT"] * 2 and _off(line, path) > 1.e4


def test_a_quilt_that_keeps_its_wave_is_named_and_measured_as_it_was():
    base, line, _ = _pair(*_under())
    for item, kept in zip(line.mesh.uv_layers.active.uv, base.mesh.uv_layers.active.uv, strict=True):
        item.vector = kept.vector
    line.info["quality"]["island:0"]["verdict"] = "RETAINED"
    assert _names(line) == [("LINE_NOT_STRAIGHT", ("RETAINED", ""))] * 2
    assert uv_transfer.measure_quilt_uvs(line.mesh, line.result, {"island:0"})[0] == base.quality


@pytest.mark.parametrize("make, part, reason", ((lambda: _leaning_wall(curved=True), slice(None), "LINE_SIDE_FREE"),
                                                (lambda: _crossed(3., 2.2), slice(None), "LINE_SIDE_BENDS"),
                                                (lambda: _crossed(3., 3., band=.15), slice(None), "LINE_SIDE_BENDS"),
                                                (lambda: _under(.004), slice(4, 6), "LINE_PARTIAL_RUN")))
def test_a_path_that_was_not_laid_holds_nothing_and_keeps_its_reason(make, part, reason):
    source, top = make()
    base, line, _ = _pair(source, top[part], up=None)
    assert _names(line) == [(reason, ())] * 2 and line.info["conformal"] == base.info["conformal"]
    assert [item.vector for item in line.mesh.uv_layers.active.uv] == [item.vector for item in base.mesh.uv_layers.active.uv]


@pytest.mark.parametrize("lift, scale", ((50., 1.), (200., 1.), (200., 8.)))
def test_a_wall_far_from_zero_whose_map_lies_at_zero_is_straight_by_the_coarser_of_the_two_stores(lift, scale):
    corners = (2., 2.), (6., 2.1)
    source, (_, top, _), _ = _walls([(x, (x, z)) for x, z in ((0., 2.), *corners, (8., 2.1))], [[(1., 2.)], _wave(*corners), [(7., 2.1)]])
    marked = named(_marked(moved(source, offset=lift), top), "of Blender")
    result = _solved(marked, rows=False)
    line = _press(marked, result=result, layout=make_height_layout(marked, result, mode="NEAREST", matrix_world=IDENTITY, scale=scale))
    name = dict(zip(source.vertices, marked.vertices))
    # The map lies between 0 and 2, or 8 times larger, and its own step is finer than what the pins were stored in.
    assert max(pin.uv[1] for pin in result.vertices) > lift and max(uv[1] for _, _, uv in _written(line).values()) < 4. * scale
    assert _off(line, [name[vertex] for vertex in top]) > 2.
    assert _names(line) == [("", ())]


def test_a_line_of_a_map_far_from_zero_is_straight_by_the_step_of_the_map():
    # The pins lie near zero, and the layout put the map 5 km up.
    _, line, _ = _pair(*_under())
    for item in line.mesh.uv_layers.active.uv:
        item.vector = stored_uv((item.vector[0], item.vector[1] + 5000.))
    assert max(pin.uv[1] for pin in line.result.vertices) < 5. and _names(line) == [("", ())] * 2


def test_a_line_of_two_runs_is_read_from_its_first_corner_to_its_last():
    points = {"a": (0., 0.), "b": (4., 0.), "c": (8., 0.), "t0": (0., 2.), "t1": (4., 2.25), "t2": (8., 2.)}
    _, line, _ = _pair(_panels(points, ["a", "b", "t1", "t0"], ["b", "c", "t2", "t1"], seams=[("b", "t1")]), ["t0", "t1", "t2"])
    outcome, = line.result.line_outcomes
    assert len(outcome.run_ids) == 2 and _names(line) == [("", ())]


def test_a_line_whose_ends_lie_at_one_place_of_the_map_is_none():
    top = [(0., 2.), *_wave((0., 2.), (4., 2.), 8), (4., 2.)]
    tops = [f"t{i}" for i in range(9)]
    _, line, (path,) = _pair(_panels({**_row("t", top), "a": (0., 0.), "b": (4., 0.)}, ["a", "b", *tops[::-1]]), tops)
    first, last = (item for item, loop in zip(line.mesh.uv_layers.active.uv, line.mesh.loops) if f"v{loop.vertex_index}" in (path[0], path[-1]))
    assert _names(line) == [("", ())] and first.vector != last.vector
    first.vector = last.vector
    assert [name for name, _ in _names(line)] == ["LINE_NOT_STRAIGHT"]


def test_a_refused_path_that_is_straight_as_it_is_stands_for_no_line():
    # Half of the level foot is marked beside a top that is laid.
    top = [(0., 2.), *_wave((0., 2.), (4., 2.2), 8), (4., 2.2)]
    tops = [f"t{i}" for i in range(9)]
    source = _panels({**_row("t", top), "a": (0., 0.), "n": (2., 0.), "b": (4., 0.)}, ["a", "n", "b", *tops[::-1]])
    _, line, _ = _pair(source, tops, ["a", "n"])
    laid, = (number for number, outcome in enumerate(line.result.line_outcomes) if not outcome.reason)
    assert sorted(name for name, _ in _names(line)) == ["", "LINE_PARTIAL_RUN"]
    assert set().union(*uv_transfer.standing_lines(line.result, _written(line)).values()) == {laid}


def test_without_the_word_the_fill_and_the_check_ask_no_line(monkeypatch):
    def none(*args):
        raise AssertionError("a line is asked for")

    for module, name in ((quilt_fill, "held_sites"), (uv_transfer, "standing_lines"), (uv_transfer, "turn_diagonals")):
        monkeypatch.setattr(module, name, none)
    source, top = _under(.004)
    base = _press(named(source, "of Blender"))
    assert base.info["conformal"] == {"island:0": "SLIDING_RELEASED 1"}  # it ran to the end
    with pytest.raises(AssertionError, match="a line is asked for"):
        _press(named(_marked(source, top), "of Blender"))
