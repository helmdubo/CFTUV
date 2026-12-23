"""
Layer: 5 - Runtime

Rules:
- Lay the user's word that source edges are one straight line (G0 DD-57) into the solved skeletons. No seam and no
  quilt changes. Every path of marked runs is laid, or refused by name and then its quilt is as if not asked.
- A line is a spring between its two ends, which stay where the solve put them. A side that ends inside the path
  slides along its own line; every other node divides the path by measured length.
- A corner of the surface beside a run that stands in the solve ends the path. Where no run stands, a turn as large is a
  bend of the wave: the path goes on, and its outcome names the vertex.
- The other sides of a patch with a line hold. What the solve left open takes its place from the rigid frame.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from itertools import accumulate
from math import pi

from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind, walks
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_3_relations.roundoff import is_surface_corner
from scaffold_core.layer_5_runtime.axis_solve import component_roots
from scaffold_core.layer_5_runtime.constraints import run_kind, same_place


@dataclass(frozen=True)
class LineOutcome:
    """What became of one path. The word on both sides of a sewn seam gives two paths of one line."""

    island_id: str
    patch_ids: tuple[str, ...]
    source_edge_ids: tuple[str, ...]  # the marked ones
    run_ids: tuple[str, ...]  # in the walk of the path
    reason: str  # empty: laid
    corner_vertex_ids: tuple[str, ...]  # source vertices where the line laid goes on over a turn as large as a corner's


class _Quilt:
    """One solved skeleton by its nodes."""

    def __init__(self, skeleton, evidence_by_id):
        self.skeleton, self.beside = skeleton, defaultdict(list)
        self.runs = {run: evidence_by_id[run] for run in skeleton.axis_role_by_run}  # in source order
        kinds = {run: run_kind(skeleton, run) for run in self.runs}
        self.standing = {run: kind for run, kind in kinds.items() if kind in ("SHARED_A", "SHARED_B", "BRIDGE")}
        self.oblique = {run for run, kind in kinds.items() if kind == "OBLIQUE"}
        self.ends = {run: tuple(skeleton.node_by_run_end[run, role] for role in ("START", "END")) for run in self.runs}
        for run, ends in self.ends.items():
            for node in ends:
                self.beside[node].append(run)
        self.solved = skeleton.axis_a.coordinate_by_node.keys() & skeleton.axis_b.coordinate_by_node.keys()
        a, b = ({**skeleton.frame_coordinates.get(axis.axis, {}), **axis.coordinate_by_node}
                for axis in (skeleton.axis_a, skeleton.axis_b))
        self.at = {node: (a[node], b[node]) for node in a.keys() & b.keys()}  # of the solve, else of the frame


def lay_lines(skeletons, directives, relations, evidence_by_id, sewn):
    """Every skeleton with its lines laid, and the outcome of every path."""
    marked = {d.patch_chain_id: frozenset(d.source_edge_ids) for d in directives}
    words = {run: edges for run, e in evidence_by_id.items()
             if (edges := [edge for edge in e.source_edge_ids if edge in marked.get(e.patch_chain_id, ())])}
    quilts, result, outcomes = [_Quilt(skeleton, evidence_by_id) for skeleton in skeletons], [], []
    paths, bends = _paths(words, relations, evidence_by_id, sewn, {run for quilt in quilts for run in quilt.standing})
    for skeleton, quilt in zip(skeletons, quilts):
        reasons = {path: reason for path, reason in paths.items() if path[0] in skeleton.axis_role_by_run}
        refused = True
        while refused:  # the others are laid anew without a refused path
            lines = [path for path, reason in reasons.items() if not reason]
            places, refused = _places(lines, quilt)
            reasons.update(refused)
        result.append(_with_lines(quilt, lines, places) if lines else skeleton)
        outcomes += [LineOutcome(skeleton.island_id, tuple(dict.fromkeys(quilt.runs[run].patch_id for run in path)),
                                 tuple(edge for run in path for edge in words[run]), path, reason,
                                 () if reason else tuple(bends[run] for run in path if run in bends))
                     for path, reason in reasons.items()]
    return result, tuple(outcomes)


def _paths(words, relations, runs, sewn, standing):
    """The paths of the marked runs, each with the name of its refusal, or an empty one. A path goes on from the end
    of one run into the next: never onto the other side of its own Chain, over a cut, a RIGHT corner or a surface
    corner between two Chains of one patch or beside a run that stands in the solve. And where a path goes on over any
    other turn as large: the vertex, by the run that ends there."""
    whole = dict.fromkeys(run for run, edges in words.items() if len(edges) == len(runs[run].source_edge_ids))
    steps, bends = [], {}
    for node in relations.run_endpoint_junctions:
        for pair in relations.line_lattice.node_relations[node.id]:
            a, b = runs[pair.first_run_id], runs[pair.second_run_id]
            turns = pair.angle is not None and is_surface_corner(pair.angle - pi)
            stops = (turns and (a.patch_chain_id != b.patch_chain_id or not standing.isdisjoint((a.id, b.id)))
                     if pair.kind is LatticeRelationKind.CORNER else
                     pair.kind is LatticeRelationKind.SAME_CHAIN or pair.hinge_chain_id not in sewn)
            if not stops and pair.angle_kind is not RunCornerKind.RIGHT:
                onward = [(one.id, other.id) for one, other in ((a, b), (b, a)) if whole.keys() >= {one.id, other.id}
                          and one.end_source_vertex_id == node.source_vertex_id == other.start_source_vertex_id]
                steps += onward
                bends.update((run, node.source_vertex_id) for run, _ in onward if turns)
    roots = component_roots(steps, whole)
    forked = {roots[run] for side in zip(*steps) for run, count in Counter(side).items() if count > 1}
    walked = walks([run for run in whole if roots[run] not in forked], dict(steps))
    return {**{(run,): "LINE_PARTIAL_RUN" for run in words if run not in whole},
            **{tuple(run for run in whole if roots[run] == root): "LINE_BRANCHES" for root in whole if root in forked},
            **{path: "LINE_CLOSED" if closed else "" for path, closed in walked}}, bends


def _places(paths, quilt):
    """The place of every node of the lines, and the name of each path that cannot be laid. Two lines cross where
    their ends as solved say, so the order of the paths decides nothing."""
    at, runs, ends = quilt.at, quilt.runs, quilt.ends
    nodes = {path: (ends[path[0]][0], *(ends[run][1] for run in path)) for path in sorted(paths, key=len)}
    names = {path: "LINE_END_FREE" for path, on in nodes.items() if not at.keys() >= {on[0], on[-1]}}
    nodes = {path: on for path, on in nodes.items() if path not in names}
    chords = {path: (at[on[0]], at[on[-1]]) for path, on in nodes.items()}
    # The own line of a side: that of the user, the longest first, else of the solve, else of an oblique side.
    own = *(dict.fromkeys(path, chords[path]) for path in [*chords][::-1]), *(
        {run: (at[start], at[end]) for run, (start, end) in ends.items()
         if run in laid and start in at and end in at} for laid in (quilt.standing, quilt.oblique))
    places = {node: at[node] for on in nodes.values() for node in (on[0], on[-1])}
    for path, on in nodes.items():
        edges = {edge for run in path for edge in runs[run].source_edge_ids}
        for node in on[1:-1]:
            side = next((lines[run] for lines in own for run in quilt.beside[node]
                         if run in lines and edges.isdisjoint(runs[run].source_edge_ids)), None)
            if side:
                places[node] = _crossing(side, chords[path])
    known = at.keys() | {node for on in nodes.values() for node in on}
    for path, on in nodes.items():
        p, q = places[on[0]], places[on[-1]]
        dx, dy = q[0] - p[0], q[1] - p[1]
        if same_place(p, q):
            names[path] = "LINE_ENDS_MEET"
        walked = 0., *accumulate(runs[run].length for run in path)
        fixed = [i for i, node in enumerate(on) if node in places]
        for i, j in zip(fixed, fixed[1:]):
            (ax, ay), (bx, by) = places[on[i]], places[on[j]]
            if (bx - ax) * dx + (by - ay) * dy <= 0.:
                names.setdefault(path, "LINE_JOINTS_OUT_OF_ORDER")
            for k in range(i + 1, j):
                share = (walked[k] - walked[i]) / (walked[j] - walked[i])
                places[on[k]] = ax + share * (bx - ax), ay + share * (by - ay)
        if not all(same_place((x, y), _crossing(((x, y), (x - dy, y + dx)), (p, q))) for x, y in map(places.get, on)):
            names.setdefault(path, "LINE_BRANCHES")  # it shares a stretch with a path that leaves it for another end
        patches = {runs[run].patch_id for node in on for run in quilt.beside[node] if {*on} >= {*ends[run]}}
        if any((runs[run].patch_id in patches or run in quilt.standing) and not known >= {*ends[run]}
               for node in on for run in quilt.beside[node]):
            names.setdefault(path, "LINE_SIDE_FREE")
    return places, names


def _crossing(side, line):
    """Where a side on its own line meets the line of a path. Side by side they never do: the start of the path, which
    the order refuses."""
    ((ax, ay), (bx, by)), ((px, py), (qx, qy)) = side, line
    turn = (bx - ax) * (qy - py) - (by - ay) * (qx - px)
    slide = turn and ((px - ax) * (qy - py) - (py - ay) * (qx - px)) / turn
    return (ax + slide * (bx - ax), ay + slide * (by - ay)) if turn else (px, py)


def _with_lines(quilt, lines, places):
    """The skeleton with the lines, the other sides of their patches held. A run of the solve with a moved end takes
    its new vector and is recorded as released; the rows of a moved node go."""
    skeleton, runs, ends, at = quilt.skeleton, quilt.runs, quilt.ends, quilt.at
    patches = {e.patch_id for run, e in runs.items() if places.keys() >= {*ends[run]}}
    held = dict.fromkeys(node for run, e in runs.items() if e.patch_id in patches for node in ends[run])
    moved = {node: place for node, place in {**{node: at[node] for node in held if node in at}, **places}.items()
             if node not in quilt.solved or not same_place(place, at[node])}
    on_line, framed = {run for path in lines for run in path}, skeleton.frame_coordinates.get("AXIS_A", {}).keys()
    released = {run: kind for run, kind in quilt.standing.items() if moved.keys() & ends[run]}
    straight = {run for run in ends if run in on_line and run not in quilt.standing
                or run in quilt.oblique and runs[run].patch_id in patches and framed >= {*ends[run]}}
    roles, vectors, at, new = {**skeleton.axis_role_by_run}, {**skeleton.bridge_vector_by_run}, at | moved, {}
    for run in [run for run in ends if run in released or run in straight]:
        (x, y), (u, v) = map(at.get, ends[run])
        a, b = new[run] = u - x, v - y
        if roles[run] == "OBLIQUE":
            roles[run] = "AXIS_B" if abs(b) > abs(a) else "AXIS_A"
        if run in vectors or (b if roles[run] == "AXIS_A" else a) != 0.:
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
