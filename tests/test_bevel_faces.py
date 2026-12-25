"""Нажатие по граням бевела (BEVEL_FACES_INWARD_OUTWARD_V1): план стороны, отказы, отпечаток и слова ответа «Select Bevel».

Роли граней находит Rust (`native/cftuv-analysis/src/bevel/detect/tests.rs`); здесь они даны готовыми. Меши - аналитические, без
Blender: куб с фаской в один сегмент (6 плоских граней, 12 полос, 8 треугольных узлов) и сгиб с профилем в четыре сегмента без узлов.
Каждый отказ проверяется по имени.
"""

from __future__ import annotations

import itertools
import math

import pytest

from cftuv import bevel_faces as bf

W = 0.1


def _chamfered_cube():
    """Вершины - углы плоских граней (ось, знак, знаки двух других осей); полосы и узлы - между ними."""

    index = {}
    coords = {}
    for axis, sign in itertools.product(range(3), (-1, 1)):
        others = [item for item in range(3) if item != axis]
        for a, b in itertools.product((-1, 1), (-1, 1)):
            point = [0.0, 0.0, 0.0]
            point[axis] = float(sign)
            point[others[0]] = a * (1.0 - W)
            point[others[1]] = b * (1.0 - W)
            key = (axis, sign, a, b)
            index[key] = len(coords)
            coords[index[key]] = tuple(point)

    def vertex(axis, sign, signs):
        others = [item for item in range(3) if item != axis]
        return index[(axis, sign, signs[others[0]], signs[others[1]])]

    faces, kinds = {}, {}

    def add(cycle, kind):
        faces[len(faces)] = tuple(cycle)
        kinds[len(kinds)] = kind

    for axis, sign in itertools.product(range(3), (-1, 1)):
        others = [item for item in range(3) if item != axis]
        corners = []
        for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            signs = {axis: sign, others[0]: a, others[1]: b}
            corners.append(vertex(axis, sign, signs))
        add(corners, "flat")
    for first, second in itertools.combinations(range(3), 2):
        free = 3 - first - second
        for s1, s2 in itertools.product((-1, 1), (-1, 1)):
            cycle = []
            for t in (-1, 1):
                signs = {first: s1, second: s2, free: t}
                cycle.append(vertex(first, s1, signs))
            for t in (1, -1):
                signs = {first: s1, second: s2, free: t}
                cycle.append(vertex(second, s2, signs))
            add(cycle, "strip")
    for signs in itertools.product((-1, 1), repeat=3):
        sign_of = dict(enumerate(signs))
        add([vertex(axis, signs[axis], sign_of) for axis in range(3)], "node")
    return coords, faces, kinds


def _edge_ids(faces):
    ids = {}
    for cycle in faces.values():
        for position in range(len(cycle)):
            key = frozenset((cycle[position], cycle[(position + 1) % len(cycle)]))
            ids.setdefault(key, len(ids))
    return ids


def _view(coords, faces, selected):
    return bf.BevelFacesViewV1(coords, faces, frozenset(selected), _edge_ids(faces))


def _roles(kinds, unresolved=()):
    """Готовое разбиение: роли граней даёт тест."""

    strip, node = (frozenset(face for face, kind in kinds.items() if kind == name) for name in ("strip", "node"))
    return bf.BevelSplitV1(strip, node, frozenset(unresolved), bf.BEVEL_SPLIT_GEOMETRIC)


def _cube_view():
    coords, faces, kinds = _chamfered_cube()
    return _view(coords, faces, {face for face, kind in kinds.items() if kind != "flat"}), kinds


def _plan(view, side, split):
    """План хоста от вида и ролей: границу выделения и рёбра «узел | полоса» отдаёт Rust, здесь они прочитаны с меша."""

    table = {}
    for face, cycle in view.faces.items():
        for first, second in zip(cycle, cycle[1:] + cycle[:1]):
            table.setdefault(frozenset((first, second)), []).append(face)
    if side == bf.STRIP_BOUNDARIES:
        border = [edge for edge, faces in table.items() if len(split.strip.intersection(faces)) == 1 and split.node.isdisjoint(faces)]
    else:
        border = [edge for edge, faces in table.items() if view.selected.intersection(faces) and not view.selected.issuperset(faces)]
    boundary = frozenset(view.edge_ids[edge] for edge in border)
    cuts = frozenset(view.edge_ids[edge] for edge, faces in table.items()
                     if split.strip.intersection(faces) and split.node.intersection(faces))
    return bf.plan_from_roles(side, view.selected, view.faces, boundary, cuts, split)


def test_the_chamfered_cube_is_a_closed_manifold():
    coords, faces, kinds = _chamfered_cube()
    edges = {}
    for cycle in faces.values():
        for position in range(len(cycle)):
            key = frozenset((cycle[position], cycle[(position + 1) % len(cycle)]))
            edges[key] = edges.get(key, 0) + 1
    assert len(coords) - len(edges) + len(faces) == 2 and set(edges.values()) == {2}
    assert sorted(kinds.values()).count("strip") == 12 and sorted(kinds.values()).count("node") == 8


def test_inward_analyses_only_the_selection_and_cuts_every_node_from_its_strips():
    view, kinds = _cube_view()
    plan = _plan(view, bf.INWARD, _roles(kinds))
    assert not plan.refusal and plan.scope == tuple(sorted(view.selected))
    assert len(plan.cut_edges) == 8 * 3  # три ребра каждого треугольного узла
    assert dict(plan.events)[bf.BEVEL_SPLIT_GEOMETRIC] == 20
    assert "12 strip / 8 node (BEVEL_SPLIT_GEOMETRIC)" in bf.plan_summary(plan)


def test_outward_analyses_only_the_faces_the_selection_leaves_and_needs_no_split():
    view, kinds = _cube_view()
    plan = _plan(view, bf.OUTWARD, _roles(kinds))
    assert plan.scope == tuple(sorted(face for face, kind in kinds.items() if kind == "flat"))
    assert len(plan.outward_sources) == 24 and plan.split is None and not plan.cut_edges


def _grid(size=3):
    coords = {row * (size + 1) + column: (float(column), float(row), 0.0) for row in range(size + 1) for column in range(size + 1)}
    faces = {}
    for row, column in itertools.product(range(size), range(size)):
        first = row * (size + 1) + column
        faces[row * size + column] = (first, first + 1, first + size + 2, first + size + 1)
    return coords, faces


def test_a_selection_without_roles_is_refused_by_name():
    """Средний квад плоской сетки: ни полоса, ни узел."""

    coords, faces = _grid()
    plan = _plan(_view(coords, faces, {4}), bf.INWARD, _roles({}, unresolved={4}))
    assert plan.refusal == bf.BEVEL_SPLIT_UNRESOLVED and plan.split.unresolved == {4} and not plan.scope
    assert dict(plan.events)[bf.BEVEL_SPLIT_UNRESOLVED] == 1
    assert any(line.endswith(f"REFUSED {bf.BEVEL_SPLIT_UNRESOLVED}: {plan.detail}") for line in bf.plan_console_lines(plan))


def test_unresolved_faces_leave_the_analysis_and_the_rest_is_built():
    """Куб с фаской и одна плоская грань в выделении: она не разрешена и вне анализа, остальное - в анализе."""

    view, kinds = _cube_view()
    flat = min(face for face, kind in kinds.items() if kind == "flat")
    view = _view(view.coords, view.faces, view.selected | {flat})
    plan = _plan(view, bf.INWARD, _roles(kinds, unresolved={flat}))
    assert not plan.refusal and plan.split.unresolved == {flat} and flat not in plan.scope
    assert len(plan.scope) == 20 and dict(plan.events)[bf.BEVEL_SPLIT_UNRESOLVED] == 1
    assert "BEVEL_SPLIT_UNRESOLVED 1" in bf.plan_summary(plan)


def test_empty_and_full_selections_are_refused_by_name():
    coords, faces, kinds = _chamfered_cube()
    assert _plan(_view(coords, faces, ()), bf.INWARD, _roles(kinds)).refusal == bf.BEVEL_FACES_EMPTY_SELECTION
    assert _plan(_view(coords, faces, kinds), bf.OUTWARD, _roles(kinds)).refusal == bf.BEVEL_FACES_NOTHING_OUTSIDE
    with pytest.raises(ValueError):
        _plan(_view(coords, faces, {0}), "SIDEWAYS", _roles(kinds))


def _fold(segments):
    """Пол (z=0) и стена (x=0), между ними профиль из `segments` квадов вдоль оси y; концы полосы - открытая граница."""

    radius = 0.2
    coords = {}
    profile = []
    for step in range(segments + 1):
        angle = math.pi / 2 * step / segments
        profile.append((radius - radius * math.sin(angle), radius - radius * math.cos(angle)))
    rows = [(1.0, 0.0)] + profile + [(0.0, 1.0)]
    for row, (x, z) in enumerate(rows):
        for column, y in enumerate((0.0, 1.0)):
            coords[row * 2 + column] = (x, y, z)
    faces = {}
    for row in range(len(rows) - 1):
        faces[row] = (row * 2, row * 2 + 1, row * 2 + 3, row * 2 + 2)
    selected = set(range(1, len(rows) - 2))
    return coords, faces, selected


def test_strip_borders_analyse_the_whole_mesh_between_virtual_seams():
    coords, faces, selected = _fold(4)
    view = _view(coords, faces, selected)
    plan = _plan(view, bf.STRIP_BOUNDARIES, _roles(dict.fromkeys(selected, "strip")))
    assert not plan.refusal and plan.scope == tuple(faces) and plan.selected == selected
    assert len(plan.cut_edges) == 10 and plan.outward_sources == plan.cut_edges
    assert plan.native_side == bf.STRIP_BOUNDARIES and not plan.strip_sides_only
    assert ("BEVEL_STRIP_BOUNDARIES", 10) in plan.events
    with pytest.raises(ValueError, match="virtual seams"):
        bf.scope_digest("m", plan)


def test_strip_borders_require_at_least_one_known_strip():
    split = bf.BevelSplitV1(frozenset(), frozenset({1}), frozenset(), bf.BEVEL_SPLIT_FACE_STRENGTH)
    plan = bf.plan_from_roles(bf.STRIP_BOUNDARIES, split.node, range(2), frozenset(), frozenset(), split)
    assert plan.refusal == "BEVEL_STRIP_NO_SOURCE"
    assert not plan.outward_sources and not plan.cut_edges


def test_the_scope_digest_follows_the_side_the_faces_and_the_cut():
    view, kinds = _cube_view()
    inward, outward = (_plan(view, side, _roles(kinds)) for side in (bf.INWARD, bf.OUTWARD))
    assert bf.scope_digest("mesh", inward) == bf.scope_digest("mesh", inward)
    assert len({bf.scope_digest("mesh", inward), bf.scope_digest("mesh", outward), bf.scope_digest("other", inward)}) == 3
    uncut = bf.BevelFacesPlanV1(inward.side, inward.selected, inward.scope)
    assert bf.scope_digest("mesh", uncut) != bf.scope_digest("mesh", inward)


# --- Слова ответа «Select Bevel» и «Grow Bevel» --------------------------------------------------------------------------------


@pytest.mark.parametrize("outcome,source,faces,seeds,line", [
    (bf.BEVEL_SELECT_GEOMETRIC, bf.BEVEL_SELECT_GEOMETRIC, (12, 8), 0, "BEVEL_SELECT_GEOMETRIC 12 strip / 8 node"),
    (bf.BEVEL_SELECT_NONE_FOUND, bf.BEVEL_SELECT_GEOMETRIC, (0, 0), 0, "BEVEL_SELECT_NONE_FOUND (geometric)"),
    (bf.BEVEL_SELECT_NONE_FOUND, bf.BEVEL_SELECT_FACE_STRENGTH, (0, 0), 0, "BEVEL_SELECT_NONE_FOUND (face strength)"),
    (bf.BEVEL_SELECT_FROM_SEED, bf.BEVEL_SELECT_GEOMETRIC, (12, 8), 1, "BEVEL_SELECT_FROM_SEED 1 seeds -> 12 strip / 8 node (geometric)"),
    (bf.BEVEL_SEED_NOT_BEVEL, bf.BEVEL_SELECT_GEOMETRIC, (0, 0), 1, "BEVEL_SEED_NOT_BEVEL 1 seeds (geometric)"),
    (bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS, bf.BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS, (12, 8), 0,
     "BEVEL_SELECT_FACE_STRENGTH_AMBIGUOUS 12 strip / 8 node - review the roles. "
     "Setting Face Strength mode to All on a new bevel provides extra evidence"),
])
def test_the_answer_is_said_by_its_outcome_its_source_and_its_numbers(outcome, source, faces, seeds, line):
    strips, nodes = faces
    selection = bf.BevelSelectionV1(outcome, source, frozenset(range(strips)), frozenset(range(100, 100 + nodes)),
                                    (("BEVEL_ROW_REJECTED", 2),), frozenset(range(seeds)))
    assert bf.selection_line("Cube", selection) == f"Cube: {line}"
    assert bf.selection_console_lines("Cube", selection) == [
        f"[CFTUV][BevelSelect] Cube: {line}", "[CFTUV][BevelSelect] Cube: BEVEL_ROW_REJECTED 2"]


# --- BOTH (BEVEL_FACES_BOTH_V2) ------------------------------------------------------------------------------------------------


def test_both_is_the_first_face_side_and_analyses_exactly_what_outward_analyses():
    """Both V2: анализ и источники - как у Outward (заливки граней бевела ядром нет, их копирует хост); разбиение есть - только для UV копии."""

    view, kinds = _cube_view()
    assert bf.FACE_SIDES[0] == bf.BOTH
    plan, inward, outward = (_plan(view, side, _roles(kinds)) for side in (bf.BOTH, bf.INWARD, bf.OUTWARD))
    assert not plan.refusal and plan.scope == outward.scope and len(plan.scope) == 6
    assert plan.outward_sources == outward.outward_sources and len(plan.outward_sources) == 24
    assert not plan.cut_edges, "Both cuts nothing: the bevel faces are not analysed"
    assert plan.split == inward.split and plan.events == inward.events
    assert bf.scope_digest("mesh", plan) not in {bf.scope_digest("mesh", inward), bf.scope_digest("mesh", outward)}
    assert bf.plan_summary(plan).startswith("Cover Faces: 20 selected, 12 strip / 8 node")


def test_both_names_a_selection_without_outside_faces_and_keeps_unresolved_faces_as_an_event():
    coords, faces, kinds = _chamfered_cube()
    plan = _plan(_view(coords, faces, kinds), bf.BOTH, _roles(kinds))
    assert plan.refusal == bf.BEVEL_FACES_NOTHING_OUTSIDE and not plan.scope
    grid_coords, grid_faces = _grid()
    plan = _plan(_view(grid_coords, grid_faces, {4}), bf.BOTH, _roles({}, unresolved={4}))
    assert not plan.refusal and plan.scope == tuple(sorted(set(grid_faces) - {4}))
    assert dict(plan.events)[bf.BEVEL_SPLIT_UNRESOLVED] == 1, "an unresolved face is copied too; its count is named"
    assert _plan(_view(coords, faces, ()), bf.BOTH, _roles(kinds)).refusal == bf.BEVEL_FACES_EMPTY_SELECTION
