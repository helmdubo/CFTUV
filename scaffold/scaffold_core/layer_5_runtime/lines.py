"""
Layer: 5 - Runtime

Rules:
- Lay the user's word that source edges are one straight line (G0 DD-57) into the solved skeletons. No seam and no
  quilt changes. Every path of marked runs is laid, or refused by name and then its quilt is as if not asked.
- A line is a spring between its two ends, which stay where the solve put them. A side that ends inside the path
  slides along its own line, a wavy one along its last edge; where the sides at a node cannot, or one would turn round,
  the path is refused. Every other vertex has its place in the shape of the wall, laid on the chord of the solve, and
  slides from there along one axis: that of the upright sides at the ends of the line, else the one across the axis nearer
  to it. Where a patch beside a path gives no such place, the vertices divide the path by measured length.
- The paths on both sides of a sewn seam are one line, and no order of the faces decides between them. The flat patch says
  the places, of two flat ones or none the one with an upright side at an end of the line. Of two such ones or none, every
  vertex is halfway between the places of both.
- A corner of the surface beside a run that stands in the solve ends the path. Where no run stands, a turn as large is a
  bend of the wave: the path goes on, and its outcome names the vertex.
- The other sides of a patch with a line hold: their ends where the solve or else the rigid frame puts them, and between
  them the shape of the mesh (pins.py). A side with no place for an end, or with a shape in no plane, refuses the line.
- A line stands in a map if it is straight there within two steps of storage. A triangle flat on it takes the other diagonal.
"""

from __future__ import annotations

from cmath import rect
from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from itertools import accumulate, pairwise
from math import dist, nan, pi
from statistics import fmean

from scaffold_core.layer_2_geometry.measures import dot
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind, boundary_normals, walks
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_3_relations.roundoff import (
    SURFACE_CORNER_MIN_TURN, is_parallel, is_same_direction, relative_match, structural_match,
)
from scaffold_core.layer_3_relations.run_corners import turns
from scaffold_core.layer_5_runtime.axis_solve import component_roots
from scaffold_core.layer_5_runtime.constraints import run_kind, same_place
from scaffold_core.layer_5_runtime.islands import _plane_basis
from scaffold_core.layer_5_runtime.skeleton import _run_path
from scaffold_core.layer_5_runtime.uv_quality import storage_step


@dataclass(frozen=True)
class LineOutcome:
    """What became of one path. The word on both sides of a sewn seam gives two paths of one line."""

    island_id: str
    source_edge_ids: tuple[str, ...]  # the marked ones
    run_ids: tuple[str, ...]  # in the walk of the path
    reason: str  # empty: laid. Else every name, in the order of the alphabet, a space between
    corner_vertex_ids: tuple[str, ...]  # source vertices where the line laid goes on over a turn as large as a corner's
    joint_change_percent: float  # of the length of a side that ends inside the line laid, the one that changes most; else 0
    slide: str = ""  # the axis along which the vertices came to the line laid; empty: they divide it by measured length


class _Quilt:
    """One solved skeleton by its nodes."""

    def __init__(self, skeleton, evidence_by_id, flat, geometry, beside, sewn):
        self.skeleton, self.flat, self.geometry, self.beside, self.sewn = skeleton, flat, geometry, beside, sewn
        self.runs = {run: evidence_by_id[run] for run in skeleton.axis_role_by_run}  # in source order
        kinds = {run: run_kind(skeleton, run) for run in self.runs}
        self.standing = {run: kind for run, kind in kinds.items() if kind in ("SHARED_A", "SHARED_B", "BRIDGE")}
        self.shaped = {run: kind for run, kind in kinds.items()  # with vertices inside that the solve does not place
                       if kind in ("FREE", "OBLIQUE") and len(self.runs[run].source_edge_ids) > 1}
        self.ends = {run: tuple(skeleton.node_by_run_end[run, role] for role in ("START", "END")) for run in self.runs}
        self.solved = skeleton.axis_a.coordinate_by_node.keys() & skeleton.axis_b.coordinate_by_node.keys()
        a, b = ({**skeleton.frame_coordinates.get(axis.axis, {}), **axis.coordinate_by_node}
                for axis in (skeleton.axis_a, skeleton.axis_b))
        self.at = {node: (a[node], b[node]) for node in a.keys() & b.keys()}  # of the solve, else of the frame


def lay_lines(skeletons, directives, relations, evidence_by_id, sewn, geometry):
    """Every skeleton with its lines laid, and the outcome of every path."""
    marked = {d.patch_chain_id: frozenset(d.source_edge_ids) for d in directives}
    words = {run: edges for run, e in evidence_by_id.items()
             if (edges := [edge for edge in e.source_edge_ids if edge in marked.get(e.patch_chain_id, ())])}
    flat = boundary_normals(evidence_by_id.values(), geometry)
    upright = {run for d in directives for run in d.upright_run_ids}
    beside = {key: run for a, b in turns(relations.run_corner_relations) for key, run in (((a, 1), b), ((b, 0), a))}
    quilts, result, outcomes = [_Quilt(skeleton, evidence_by_id, flat, geometry, beside, sewn) for skeleton in skeletons], [], []
    paths, bends = _paths(words, relations, evidence_by_id, sewn, {run for quilt in quilts for run in quilt.standing})
    for skeleton, quilt in zip(skeletons, quilts):
        reasons = {path: reason for path, reason in paths.items() if path[0] in skeleton.axis_role_by_run}
        refused = True
        while refused:  # the others are laid anew without a refused path
            lines = [path for path, reason in reasons.items() if not reason]
            places, refused, changes, firm = _places(lines, quilt)
            reasons.update(refused)
        slides, shares = _by_shape(lines, quilt, places, firm, upright)
        result.append(replace(_with_lines(quilt, lines, places), station_shares_by_run=shares))
        outcomes += [LineOutcome(skeleton.island_id, tuple(edge for run in path for edge in words[run]), path, reason,
                                 () if reason else tuple(bends[run] for run in path if run in bends), changes.get(path, 0.),
                                 slides.get(path, "")) for path, reason in reasons.items()]
    return result, tuple(outcomes)


def _paths(words, relations, runs, sewn, standing):
    """The paths of the marked runs, each with the name of its refusal, or an empty one. A path goes on from the end
    of one run into the next: never onto the other side of its own Chain, over a cut, a RIGHT corner or a surface
    corner between two Chains of one patch or beside a run that stands in the solve. And where a path goes on over any
    other turn as large, or over a tie with that of a corner: the vertex, by the run that ends there."""
    whole = dict.fromkeys(run for run, edges in words.items() if len(edges) == len(runs[run].source_edge_ids))
    steps, bends = [], {}
    for node in relations.run_endpoint_junctions:
        for pair in relations.line_lattice.node_relations[node.id]:
            a, b = runs[pair.first_run_id], runs[pair.second_run_id]
            turn = 0. if pair.angle is None else abs(pair.angle - pi)
            # Within tau of the turn of a corner it is both as large and no larger: such a tie ends no path.
            large, no_larger = (structural_match(way * (SURFACE_CORNER_MIN_TURN - turn), 0.) for way in (1, -1))
            stops = (not no_larger and (a.patch_chain_id != b.patch_chain_id or not standing.isdisjoint((a.id, b.id)))
                     if pair.kind is LatticeRelationKind.CORNER else
                     pair.kind is LatticeRelationKind.SAME_CHAIN or pair.hinge_chain_id not in sewn)
            if not stops and pair.angle_kind is not RunCornerKind.RIGHT:
                onward = [(one.id, other.id) for one, other in ((a, b), (b, a)) if whole.keys() >= {one.id, other.id}
                          and one.end_source_vertex_id == node.source_vertex_id == other.start_source_vertex_id]
                steps += onward
                bends.update((run, node.source_vertex_id) for run, _ in onward if large)
    roots = component_roots(steps, whole)
    forked = {roots[run] for side in zip(*steps) for run, count in Counter(side).items() if count > 1}
    walked = walks([run for run in whole if roots[run] not in forked], dict(steps))
    return {**{(run,): "LINE_PARTIAL_RUN" for run in words if run not in whole},
            **{tuple(run for run in whole if roots[run] == root): "LINE_BRANCHES" for root in whole if root in forked},
            **{path: "LINE_CLOSED" if closed else "" for path, closed in walked}}, bends


def _places(paths, quilt):
    """The place of every node of the lines, every name of a path that cannot be laid, the change of a side by each in per
    cent, and the nodes on which no wall has a say: the ends of the lines and of the sides that end inside one. Two lines
    cross where their ends as solved say, and none is asked before all have crossed: no order decides."""
    at, runs, ends = quilt.at, quilt.runs, quilt.ends
    nodes = {path: _nodes(path, ends) for path in sorted(paths, key=len)}
    names = defaultdict(list, {path: ["LINE_END_FREE"] for path, on in nodes.items() if not at.keys() >= {on[0], on[-1]}})
    nodes = {path: on for path, on in nodes.items() if path not in names}
    places = {node: at[node] for on in nodes.values() for node in (on[0], on[-1])}
    over, sides, changes = defaultdict(list), defaultdict(list), {}
    for edge, path in ((edge, path) for path in nodes for run in path for edge in runs[run].source_edge_ids):
        over[edge].append(path)
    # The own line of a side goes through the ends of the longest path over it, or else through its own ends.
    longest = {run: max(over[e.source_edge_ids[0]], key=lambda path: (len(path), run in path), default=())
               for run, e in runs.items()}
    own = {run: pair for run, path in longest.items()
           if at.keys() >= {*(pair := nodes[path][::len(path)] if path else ends[run])}}
    for path, on in nodes.items():
        for node in on[1:-1]:
            beside = [run for run in own if node in ends[run] and path not in over[runs[run].source_edge_ids[0]]]
            spots = [_crossing([at[tip] for tip in own[run]], (at[on[0]], at[on[-1]])) for run in beside]
            # A wavy run has one length, that of its shape: the end of that one stays.
            spots += [at[node] for run in beside if quilt.shaped.get(run) == "FREE" and not longest[run]]
            if any(spot is None or not same_place(spot, spots[0]) for spot in spots):
                names[path].append("LINE_SIDE_BENDS")
            elif spots:
                places[node] = spots[0]
            sides[path] += [(tip, node) for run in beside for tip in own[run]
                            if node in at and not same_place(at[tip], at[node])]
    now, firm = dict.fromkeys(node for on in nodes.values() for node in on) | at | places, {*places}
    free = [run for run, pair in ends.items() if not now.keys() >= {*pair}
            or run in quilt.shaped and runs[run].patch_id not in quilt.flat and not longest[run]]
    for path, on in nodes.items():
        fixed = [i for i, node in enumerate(on) if node in places]
        spots = [places[on[i]] for i in fixed]
        (px, py), (qx, qy) = line = spots[0], spots[-1]
        if same_place(*line):
            names[path] = ["LINE_ENDS_MEET"]  # no line, so nothing more to ask of it
            continue
        shares = [_share(line, (line[0], spot)) for spot in spots]
        if any(after <= before for before, after in pairwise(shares)):
            names[path].append("LINE_JOINTS_OUT_OF_ORDER")
        slides = sorted(_share((at[tip], at[node]), (now[tip], now[node])) for tip, node in sides[path]) or [1.]
        changes[path] = 100. * (max(slides, key=lambda share: abs(share - 1.)) - 1.)
        if slides[0] <= 0.:
            names[path].append("LINE_SIDE_BENDS")
        if path not in names and not all(same_place(spot, (px + share * (qx - px), py + share * (qy - py)))
                                         for spot, share in zip(spots, shares)):
            names[path].append("LINE_BRANCHES")  # it shares a stretch with a path that leaves it for another end
        patches = _beside([path], ends, runs)
        if any(runs[run].patch_id in patches or run in quilt.standing and {*on} & {*ends[run]} for run in free):
            names[path].append("LINE_SIDE_FREE")
        walked = 0., *accumulate(runs[run].length for run in path)
        for (i, (ax, ay)), (j, (bx, by)) in pairwise(zip(fixed, spots)):
            for k in range(i + 1, j):
                share = (walked[k] - walked[i]) / (walked[j] - walked[i])
                places[on[k]] = ax + share * (bx - ax), ay + share * (by - ay)
    return places, {path: " ".join(sorted(dict.fromkeys(found))) for path, found in names.items()}, changes, firm


def _nodes(path, ends):
    return ends[path[0]][0], *(ends[run][1] for run in path)


def _sides(path, quilt):
    """The runs of the patch before a path and after it, each in a list of its own, empty where no corner leads to one."""
    return [[quilt.beside[key]] if key in quilt.beside else [] for key in ((path[0], 0), (path[-1], 1))]


def _by_shape(paths, quilt, places, firm, upright):
    """The axis along which each laid path slid, empty for one by length, and the shares of the stations of the runs over
    them, on either side of a sewn seam; the nodes go into places. Where one path beside a patch is by length, all are:
    the columns of a patch stand, or it is laid by length alone."""
    runs, ends = quilt.runs, quilt.ends
    # The edges of every run in its walk. A cut one is another edge on its other side: the vertices have two places there.
    walked = {run: [edge if e.parent_chain_id in quilt.sewn else (edge, e.patch_chain_id) for edge in e.source_edge_ids[::e.orientation_sign]]
              for run, e in runs.items()}
    over = defaultdict(list)
    for edge, path in ((edge, path) for path in paths for run in path for edge in walked[run]):
        over[edge].append(path)
    line = component_roots((pair for some in over.values() for pair in pairwise(some)), paths)
    stand = {path: {quilt.skeleton.axis_role_by_run[run] for side in _sides(path, quilt) for run in side if run in upright} for path in paths}
    slides = {path: _slide(path, quilt, places, set().union(*(stand[one] for one in paths if line[one] == line[path]))) for path in paths}
    laid = {path: _in_shape(path, quilt, places, firm, slides[path] == "AXIS_A") for path in paths}
    beside = {path: _beside([path], ends, runs) for path in paths}
    while mixed := [path for path in paths if laid[path] and any(not laid[one] and beside[one] & beside[path] for one in paths)]:
        laid.update(dict.fromkeys(mixed, ()))
    laid = {path: found for path, found in laid.items() if found}
    said = defaultdict(lambda: defaultdict(list))  # by a vertex, that is by its two edges: over the seam the runs may end elsewhere
    for path, found in laid.items():
        edges = [(edge, (runs[run].patch_id in quilt.flat, bool(stand[path]))) for run in path for edge in walked[run]]
        for ((a, trust), (b, _)), spot in zip(pairwise(edges), found[1:-1], strict=True):
            said[frozenset((a, b))][trust].append(spot)
    spots = {vertex: tuple(map(fmean, zip(*by_trust[max(by_trust)]))) for vertex, by_trust in said.items()}
    places.update((ends[a][1], spots[frozenset((walked[a][-1], walked[b][0]))]) for path in laid for a, b in pairwise(path))
    nodes, shares = {node for path in laid for node in _nodes(path, ends)}, {}
    for run, edges in walked.items():
        inner = [*map(frozenset, pairwise(edges))]
        if inner and spots.keys() >= {*inner} and nodes.issuperset(ends[run]):
            chord = [places[node] for node in ends[run]]
            shares[run] = tuple(_share(chord, (chord[0], spots[vertex])) for vertex in inner)
    return {path: slides[path] if path in laid else "" for path in paths}, shares


def _slide(path, quilt, places, stand):
    """The one of these axes, on which the upright sides at the ends of a line stand, that is not parallel to the path. If
    there is none, or two: the one across the axis nearer to it, of two equally near across that of the seed."""
    first, *_, last = _nodes(path, quilt.ends)
    along = [b - a for a, b in zip(places[first], places[last])]
    axes = [axis for axis, way in (("AXIS_A", (1., 0., 0.)), ("AXIS_B", (0., 1., 0.))) if axis in stand and not is_parallel(way, (*along, 0.))]
    level, rise = map(abs, along)
    return axes[0] if len(axes) == 1 else "AXIS_B" if relative_match(rise - level, level) else "AXIS_A"


def _in_shape(path, quilt, places, firm, keep):
    """The place of every vertex of a path. Between two firm nodes the side of the wall lies in its shape on their chord as
    solved, and the coordinate keep of a vertex there says where on the line it is. Empty: the path goes on into another
    patch over a node that is not firm; the unrolled side turns its neighbours otherwise than the solve stands them; or
    the vertices would go back or stand still."""
    runs, ends, at, on = quilt.runs, quilt.ends, quilt.at, _nodes(path, quilt.ends)
    chord, way = lambda a, b: complex(*at[b]) - complex(*at[a]), lambda z: (z.real, z.imag, 0.)
    spots = [places[on[0]]]
    for i, j in pairwise(k for k, node in enumerate(on) if node in firm):
        piece, (ax, ay), (bx, by) = path[i:j], places[on[i]], places[on[j]]
        if sum(len(runs[run].source_edge_ids) for run in piece) > 1:
            patch, *others = {runs[run].patch_id for run in piece}
            if others or not at.keys() >= {on[i], on[j]}:
                return ()
            flat = patch in quilt.flat
            first, last = ([run for run in side if not flat and at.keys() >= {*ends[run]}] for side in _sides(piece, quilt))
            ways = side_ways([runs[run] for run in (*first, *piece, *last)], quilt.geometry, flat)
            a, b = accumulate(sum(len(runs[run].source_edge_ids) for run in some) for some in (first, piece))
            before, after = (sum(chord(*ends[run]) for run in side) for side in (first, last))
            if not is_same_direction(way((ways[-1] - ways[b]) * ways[a].conjugate()), way(after * before.conjugate())):
                return ()
            turned = [(one - ways[a]) * (ways[b] - ways[a]).conjugate() * chord(on[i], on[j]) for one in ways[a + 1:b + 1]]
            *reach, whole = [one.imag if keep else one.real for one in turned]
            spots += ((ax + one / (whole or nan) * (bx - ax), ay + one / (whole or nan) * (by - ay)) for one in reach)
        spots.append((bx, by))
    shares = [_share((spots[0], spots[-1]), (spots[0], spot)) for spot in spots]
    return spots if all(p < q for p, q in pairwise(shares)) and not any(same_place(*pair) for pair in pairwise(spots)) else ()


def side_ways(runs, geometry, flat):
    """Where the first of these runs of a patch begins and every edge of them ends: in the plane of a flat patch, else unrolled
    by the lengths of the edges and the interior angles, and no number after a vertex where the patch has not one fan."""
    patch, angles, course, ways = runs[0].patch_id, {}, 0., [0j]
    plane = _plane_basis(geometry.patch_facts[patch].normal)
    for fan in () if flat else geometry.local_face_fan_facts.values():
        if fan.patch_id == patch:
            angles[fan.source_vertex_id] = nan if fan.source_vertex_id in angles else fan.interior_angle_sum
    for e in runs:
        for size, k, vertex in _run_path(e, geometry):
            vector = geometry.chain_facts[e.parent_chain_id].segments[k].vector
            ways.append(ways[-1] + (e.orientation_sign * complex(*(dot(vector, axis) for axis in plane)) if flat else rect(size, course)))
            course += pi - angles.get(vertex, nan)
    return ways


def _crossing(side, line):
    """Where a side on its own line meets a path, if it does so between the ends of the path."""
    ((ax, ay), (bx, by)), ((px, py), (qx, qy)) = side, line
    if turn := (bx - ax) * (qy - py) - (by - ay) * (qx - px):
        slide = ((px - ax) * (qy - py) - (py - ay) * (qx - px)) / turn
        spot = ax + slide * (bx - ax), ay + slide * (by - ay)
        return spot if 0. < _share(line, (line[0], spot)) < 1. and not any(same_place(spot, end) for end in line) else None


def _share(old, new):
    """The length of a side as a share of the old one, not above zero if the side has turned round."""
    ((ax, ay), (bx, by)), ((px, py), (qx, qy)) = old, new
    return ((bx - ax) * (qx - px) + (by - ay) * (qy - py)) / ((bx - ax) ** 2 + (by - ay) ** 2)


def _beside(paths, ends, side):
    """The patches with a run between two nodes of one path: those of the path, and one sewn along it."""
    on = [{node for run in path for node in ends[run]} for path in paths]
    return {side[run].patch_id for run, pair in ends.items() if any(nodes.issuperset(pair) for nodes in on)}


def _with_lines(quilt, lines, places):
    """The skeleton with the lines, the other sides of their patches held. A run of the solve with a moved end takes its
    new vector, and one that is held in its shape its vector: both are recorded as released. The rows of a moved node go."""
    skeleton, runs, ends, at = quilt.skeleton, quilt.runs, quilt.ends, quilt.at
    patches = _beside(lines, ends, runs)
    held = dict.fromkeys(node for run, e in runs.items() if e.patch_id in patches for node in ends[run])
    moved = {node: place for node, place in {**{node: at[node] for node in held if node in at}, **places}.items()
             if node not in quilt.solved or not same_place(place, at[node])}
    on_line = {run for path in lines for run in path}
    beds = {run: ({*ends[run]}, {*e.source_edge_ids}) for run, e in runs.items()}  # one for the two sides of a sewn seam
    shaped = {run: kind for run, kind in quilt.shaped.items()
              if runs[run].patch_id in patches and beds[run] not in [beds[one] for one in on_line]}
    released = {run: kind for run, kind in quilt.standing.items() if moved.keys() & ends[run]} | shaped
    straight = on_line - quilt.standing.keys() | shaped.keys()
    roles, vectors, at, new = {**skeleton.axis_role_by_run}, {**skeleton.bridge_vector_by_run}, at | moved, {}
    for run in [run for run in ends if run in released or run in straight]:
        (x, y), (u, v) = map(at.get, ends[run])
        a, b = new[run] = u - x, v - y
        if roles[run] == "OBLIQUE":
            roles[run] = "AXIS_B" if abs(b) > abs(a) else "AXIS_A"
        if run in vectors or run in shaped or (b if roles[run] == "AXIS_A" else a) != 0.:
            vectors[run] = a, b
    axis_a, axis_b = (replace(
        axis, coordinate_by_node={**axis.coordinate_by_node, **{node: place[i] for node, place in moved.items()}},
        equations=(*axis.equations, *(  # the last one of a run is the one that is read
            (*(axis.component_by_node[node] for node in ends[run]), vector[i], run)
            for run, vector in new.items() if run in vectors or roles[run] == axis.axis)),
        rows=tuple(row for row in axis.rows if moved.keys().isdisjoint(node for node, _ in row.left + row.right)),
    ) for i, axis in enumerate((skeleton.axis_a, skeleton.axis_b)))
    return replace(skeleton, axis_role_by_run=roles, bridge_vector_by_run=vectors, released_kind_by_run=released,
                   fill_run_ids=skeleton.fill_run_ids - straight, axis_a=axis_a, axis_b=axis_b)


def _sites(run):
    return [site and (site.patch_id, site.vertex_id) for site in (run.start, *run.stations, run.end)]


def _patches_beside(result, lines):
    runs = {run.run_id: run for quilt in result.constraints for run in quilt.runs}
    return _beside([line.run_ids for line in lines], {key: (run.start.node_id, run.end.node_id) for key, run in runs.items()},
                   {key: run.start for key, run in runs.items()})


def held_sites(result):
    """The sites, by patch and occurrence, that hold in the fill: of every side of the patches beside a laid path."""
    patches = _patches_beside(result, [line for line in result.line_outcomes if not line.reason])
    return {site for quilt in result.constraints for run in quilt.runs if run.start.patch_id in patches for site in _sites(run)}


def patches_in_columns(result, standing):
    """The patches beside every one of these lines, by its number, that is laid by the shape of the wall."""
    return {number: _patches_beside(result, [line]) for number, line in enumerate(result.line_outcomes)
            if number in standing and line.slide}


def standing_lines(result, corners):
    """The numbers of the laid paths that stand in a map, at every corner on them, also of a face sewn to the path. corners:
    the face, the vertex and the UV of each. The pins were stored too, often farther from zero: the coarser step counts."""
    runs = {run.run_id: run for quilt in result.constraints for run in quilt.runs}
    pins = {(pin.patch_id, pin.vertex_id): pin.uv for pin in result.vertices}
    at, on = defaultdict(set), defaultdict(set)
    for face, vertex, uv in corners.values():
        at[result.patch_by_source_face[face], result.vertex_by_face_corner.get((face, f"v{vertex}"))].add((vertex, uv))
    for number, line in enumerate(result.line_outcomes):
        path = [site for run in line.run_ids for site in _sites(runs[run])]
        if line.reason or not all(site in pins for site in path):
            continue  # not laid, or its pins replaced
        places = set().union(*(at[site] for site in path))
        (_, a), (_, b) = min(at[path[0]]), min(at[path[-1]])
        dx, dy, span = b[0] - a[0], b[1] - a[1], dist(a, b)
        step = max(storage_step(max(abs(x) for _, uv in places for x in uv)), storage_step(
            max(abs(x) for site in path for x in pins[site])) * span / dist(pins[path[0]], pins[path[-1]]))
        if span and all(abs((x - a[0]) * dy - (y - a[1]) * dx) <= 2 * step * span for _, (x, y) in places):
            for place in places:
                on[place].add(number)
    return {key: on[vertex, uv] for key, (_, vertex, uv) in corners.items()}


def turn_diagonals(result, corners, cells):
    """The triangles of a map by their corners, each one flat on a standing line taken over its other diagonal, off the line."""
    on, cells = standing_lines(result, corners), list(cells)
    flat = {k for k, cell in enumerate(cells) if set.intersection(*(on[corner] for corner in cell))}
    beside = {edge: k for k, cell in enumerate(cells) for edge in zip(cell, cell[1:] + cell[:1])}
    ready = [k for k in range(len(cells)) if k not in flat]
    while flat and ready:
        k = ready.pop()
        for tip, a, b in (cells[k][i:] + cells[k][:i] for i in range(3)):
            j = beside.get((b, a))
            if j in flat:
                c, = {*cells[j]} - {a, b}
                cells[k], cells[j] = (c, b, tip), (c, tip, a)
                flat.remove(j)
                ready += k, j
                break
    return cells
