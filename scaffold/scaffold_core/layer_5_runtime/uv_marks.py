"""
Layer: 5 - Runtime

Rules:
- One independent solve per touched UV chart, using its first unedited map.
- A mark belongs to a UV side. A break ends a line without splitting a site.
- Reject the whole edit before transfer on a stale baseline or topology change.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
from struct import Struct
from zlib import crc32

from scaffold_core.layer_5_runtime.axis_solve import merge_sites
from scaffold_core.layer_5_runtime.uv_quality import (
    edge_sites, edge_uses, score_chart, signed_double_area as area, stored_uv, uv_sites,
)


_U, _V, _LINE, _EDGE = 1, 2, 3, 3
_BREAK, _ANCHOR = 4, 8
_EDGES = {"U": _U, "V": _V, "LINE": _LINE}
_POINTS = {"BREAK": _BREAK, "ANCHOR": _ANCHOR}
_SIDE = Struct("<III")
UV = tuple[float, float]


@dataclass(frozen=True)
class Corner:
    original: UV
    written: UV
    side: int
    marks: int


@dataclass(frozen=True)
class Edit:
    uv: tuple[UV, ...]
    state: tuple[Corner | None, ...]
    charts: int
    edges: int
    points: int


def _paths(lines, breaks):
    """Follow degree-two stations only. Branches have no preferred pairing."""
    near = defaultdict(set)
    for a, b in lines:
        near[a].add(b)
        near[b].add(a)
    stops = {i for i in near if i in breaks or len(near[i]) != 2}
    used = set()
    paths = []
    for a in sorted(stops):
        for b in sorted(near[a]):
            if (a, b) in used:
                continue
            path = [a]
            i, j = a, b
            while True:
                used.update(((i, j), (j, i)))
                path.append(j)
                if j in stops:
                    break
                i, j = j, next(iter(near[j] - {i}))
            if j == a:
                raise ValueError("MARK_CLOSED_LINE Add break points on the loop")
            if len(path) > 2:
                paths.append(tuple(path))
    if len(used) != 2 * len(lines):
        raise ValueError("MARK_CLOSED_LINE Add break points on the loop")
    return tuple(paths)


def _orient(start, groups):
    """Start on the nearest quarter turn when a mark changes the long axis."""
    gain = sense = 0.0
    for kind, weight in ((_U, 1), (_V, -1)):
        for i, j in groups[kind]:
            x, y = (a - b for a, b in zip(start[i], start[j]))
            gain += weight * (x * x - y * y)
            sense += weight * (x * y)
    if gain <= 0:
        return start
    u, v = (sum(axis) / len(start) for axis in zip(*start))
    sign = 1 if sense >= 0 else -1
    return tuple((u - sign * (y - v), v + sign * (x - u)) for x, y in start)


def _solve(xyz, triangles, start, current, edge_marks, point_marks, pins):
    from scaffold_core.layer_5_runtime.conformal import solve_conformal

    groups = defaultdict(list)
    for edge, kind in sorted(edge_marks.items()):
        groups[kind].append(edge)
    breaks = {i for i, mark in point_marks.items() if mark & _BREAK}
    anchors = {i: current[i] for i in pins | {i for i, mark in point_marks.items() if mark & _ANCHOR}}
    lines = _paths(groups[_LINE], breaks)
    if not (groups[_U] or groups[_V] or lines or any(start[i] != p for i, p in anchors.items())):
        return start

    # A mirrored map has the same shape constraints in its own orientation.
    reference_area = sum(area(start, tri) for tri in triangles)
    if reference_area < 0:
        triangles = tuple((a, c, b) for a, b, c in triangles)

    def solve(reference):
        return solve_conformal(xyz, triangles, reference, equal_u=groups[_U], equal_v=groups[_V],
                               straight=lines, ordered=groups[_U] + groups[_V], anchors=anchors,
                               allow_existing_flips=True, proximity=0.02)

    oriented = _orient(start, groups)
    result = solve(oriented)
    if oriented is not start and result.reason in ("FLIPPED_UV", "COLLAPSED_UV", "ORDER_CHANGED"):
        # A short oblique end can vote for a turn that folds a longer free line.
        result = solve(start)
    if result.reason:
        raise ValueError(f"MARK_SOLVE {result.reason}")
    # Test the coordinates that will actually reach the mesh, including rounding.
    points = result.uv
    answer = tuple(map(stored_uv, points))
    if any(answer[i] != stored_uv(p) for i, p in anchors.items()):
        raise ValueError("MARK_MOVED_ANCHOR")
    if any(answer[i][k] != answer[j][k] for k, kind in enumerate((_U, _V)) for i, j in groups[kind]):
        raise ValueError("MARK_AXIS_MISMATCH")

    after = score_chart(xyz, triangles, answer, track_pairs=False)
    if after.collapsed or after.source_degenerate:
        raise ValueError("MARK_DEGENERATE")
    if after.flipped and any(area(answer, tri) < 0 <= area(start, tri) for tri in triangles):
        raise ValueError("MARK_NEW_FLIP")
    if after.overlaps and after.overlaps > score_chart(xyz, triangles, start, track_pairs=False).overlaps:
        raise ValueError("MARK_NEW_OVERLAP")
    return answer


def _charts(faces, sites, triangles):
    """Chart connectivity uses shared sites, never a source vertex alone."""
    following = []
    for face in faces:
        offset = len(following)
        following.extend(range(offset + 1, offset + len(face)))
        following.append(offset)
    roots = merge_sites(sites, enumerate(following))
    corners = defaultdict(list)
    tessellation = defaultdict(list)
    for i, root in enumerate(roots):
        corners[root].append(i)
    for tri in triangles:
        tessellation[roots[tri[0]]].append(tri)
    return corners, tessellation, following


def _chart_sides(loops, sites, following):
    reps = sorted({sites[i] for i in loops})
    index = {v: j for j, v in enumerate(reps)}
    local = {i: index[sites[i]] for i in loops}
    edges = {i: tuple(sorted((local[i], local[following[i]]))) for i in loops}
    return reps, local, edges


def _signatures(loops, source, following):
    # A rotated diagonal can keep every UV and corner count unchanged.
    # Store one exact float32 integer per directed use as a replay guard.
    return {i: 1 + (crc32(_SIDE.pack(source[i], source[following[i]], len(loops))) & 0xffffff)
            for i in loops}


def seed_map(faces, uv, assignments):
    """Carry the grid solver's actual equalities into the editable baseline."""
    sites = uv_sites(faces, uv)
    corners, _, following = _charts(faces, sites, ())
    source = tuple(i for f in faces for i in f)
    offsets = []
    offset = 0
    for face in faces:
        offsets.append(offset)
        offset += len(face)
    sides = [tuple(sorted((sites[i], sites[j]))) for i, j in enumerate(following)]
    wanted = {}
    for face, k, code in assignments:
        if not (0 <= face < len(faces) and 0 <= k < len(faces[face]) and code in ("U", "V")):
            raise ValueError("MARK_INVALID_GRID")
        i = offsets[face] + k
        axis = 0 if code == "U" else 1
        if (uv[i][axis] != uv[following[i]][axis]
                or wanted.setdefault(sides[i], _EDGES[code]) != _EDGES[code]):
            raise ValueError("MARK_GRID_MISMATCH")
    state = [None] * len(uv)
    for loops in corners.values():
        if any(sides[i] in wanted for i in loops):
            signatures = _signatures(loops, source, following)
            for i in loops:
                flags = wanted.get(sides[i], 0)
                state[i] = Corner(uv[i], uv[i], signatures[i], flags | (flags << 4))
    return tuple(state)


def _unambiguous(selection, source, sides, state, kind, mask):
    """A mesh selection cannot distinguish two copies of the same UV edge."""
    grouped = defaultdict(lambda: defaultdict(list))
    for i in selection:
        grouped[source[i]][sides[i]].append(i)
    keep = set()
    for copies in grouped.values():
        if len(copies) == 1:
            keep.update(next(iter(copies.values())))
            continue
        same = [loops for loops in copies.values()
                if any(state[i] and state[i].marks & mask == kind for i in loops)]
        if len(same) != 1:
            raise ValueError("MARK_SELECT_UV_SIDE Select a side in the UV Editor with UV Sync Selection off")
        keep.update(same[0])
    return keep


def edit_map(xyz, faces, triangles, uv, action, *, edges=(), points=(), pins=(), hidden=(), previous=None,
             mesh_selection=False):
    """All indices except those in faces are flat loop indices, edges start there."""
    if action not in {*_EDGES, *_POINTS, "CLEAR", "RESET", "FINISH"}:
        raise ValueError("MARK_ACTION")
    points = set() if action in _EDGES else set(points)
    edges = set() if action in _POINTS else set(edges)
    selected = points | edges
    if not selected:
        raise ValueError("MARK_SELECT_EDGES" if action in _EDGES else "MARK_SELECT_POINTS")
    size, uses = edge_uses(faces)
    sites = edge_sites(size, uses, uv)
    corners, tessellation, following = _charts(faces, sites, triangles)
    source = tuple(i for f in faces for i in f)
    mesh_edges = [tuple(sorted((source[i], source[j]))) for i, j in enumerate(following)]
    state = list(previous) if previous is not None else [None] * len(uv)
    if mesh_selection and action in _EDGES:
        uv_edges = {i: tuple(sorted((sites[i], sites[following[i]]))) for i in edges}
        selected = edges = _unambiguous(edges, mesh_edges, uv_edges, state, _EDGES[action], _EDGE)
    if mesh_selection and action in _POINTS:
        flag = _POINTS[action]
        selected = points = _unambiguous(points, source, sites, state, flag, flag)
    updated = list(uv)
    count = edge_count = point_count = 0
    hidden, pins = set(hidden), set(pins)
    for chart, loops in corners.items():
        if selected.isdisjoint(loops):
            continue
        active = any(state[i] is not None for i in loops)
        if not active and action in ("CLEAR", "RESET", "FINISH"):
            continue
        if not hidden.isdisjoint(loops):
            raise ValueError("MARK_HIDDEN_ISLAND Reveal hidden faces first")
        if action == "FINISH":
            for i in loops:
                state[i] = None
            count += 1
            continue
        if any(len(uses[mesh_edges[i]]) > 2 for i in loops):
            raise ValueError("MARK_NONMANIFOLD_EDGE")
        signatures = _signatures(loops, source, following)
        if active and any(state[i] is None or state[i].side != signatures[i]
                          or state[i].written != uv[i] for i in loops):
            raise ValueError("MARK_STALE Use Finish to keep the current UVs and discard old marks")
        reps, local, sides = _chart_sides(loops, sites, following)
        # High bits retain the generated edges even after the artist unmarks
        # the last one. Only Finish retires the original grid on this chart.
        generated = {sides[i]: state[i].marks >> 4 for i in loops
                     if active and state[i].marks >> 4}
        em, pm = {}, {}
        if active and action != "RESET":
            for i in loops:
                flags = state[i].marks
                if flags & _EDGE:
                    em[sides[i]] = flags & _EDGE
                if flags & (_ANCHOR | _BREAK):
                    pm[local[i]] = flags & (_ANCHOR | _BREAK)
        elif action == "RESET":
            em.update(generated)
        if action == "CLEAR":
            old = len(em) + len(pm)
            for i in edges.intersection(loops):
                em.pop(sides[i], None)
            for i in points.intersection(loops):
                pm.pop(local[i], None)
            if old == len(em) + len(pm):
                continue
        elif action in _EDGES:
            em.update((sides[i], _EDGES[action]) for i in edges.intersection(loops))
        elif action in _POINTS:
            for i in points.intersection(loops):
                pm[local[i]] = pm.get(local[i], 0) | _POINTS[action]
        start = tuple(state[i].original if active else uv[i] for i in reps)
        answer = start
        if (em or pm) and (em != generated or pm):
            coords = tuple(xyz[source[i]] for i in reps)
            tris = tuple(tuple(local[i] for i in tri) for tri in tessellation[chart])
            answer = _solve(coords, tris, start, tuple(uv[i] for i in reps), em, pm,
                            {local[i] for i in pins.intersection(loops)})
        for i in loops:
            updated[i] = answer[local[i]]
            if i in pins and updated[i] != uv[i]:
                raise ValueError("MARK_PIN_CONFLICT")
            flags = em.get(sides[i], 0) | pm.get(local[i], 0) | (generated.get(sides[i], 0) << 4)
            state[i] = Corner(start[local[i]], updated[i], signatures[i], flags) if em or pm or generated else None
        count += 1
        edge_count += len(em)
        point_count += len(pm)
    if not count:
        raise ValueError("MARK_NOTHING_SELECTED No marks in this selection")
    if edge_sites(size, uses, updated) != sites:
        raise ValueError("MARK_CUT_CHANGED")
    return Edit(tuple(updated), tuple(state), count, edge_count, point_count)
