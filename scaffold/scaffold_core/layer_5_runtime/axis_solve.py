"""
Layer: 5 - Runtime

Rules:
- Per-axis least-squares solve of one island skeleton (G5a): nodes joined by
  cross-axis runs share one coordinate (a component); each own-axis run is
  one length equation between two components.
- An equation's sign is its run's sign alone (lines, stitched
  joins, corner orientation, or a frame or strip layout); the solve never
  turns a sign by a 3D direction (plan Slice AM).
- Every connected group of equations stands on its own first component, so
  none is singular. It is eliminated by degree: the order of the names or of
  the source never decides how long it takes.
- A run with a vector adds one equation per axis with its given offset and
  joins no nodes: an OBLIQUE bridge run of a bridged right corner, or an
  axis run of a line that leaves its axis (skeleton.py, _leaning_vectors).
- The lengths of a declared form are asked, not measured: they share what the measured equations leave free.
- An island with a rigid unfolded frame anchors every group to the frame:
  the mean of its nodes' solved coordinate equals the mean of their frame
  coordinate. Without a frame only the largest group keeps coordinates;
  the others stay unpinned with one diagnostic per axis.
- Residuals up to the island's drift are absorbed (1 mm per metre of the
  island, plan Slice S); larger ones are contradictions.
- Contradictions -> UNCONSTRAINED + diagnostics, never silent smearing.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, field, replace
from heapq import heapify, heappop, heappush
from math import isfinite
from typing import Mapping

from scaffold_core.layer_2_geometry.measures import RESIDUAL_TOLERANCE_PER_SPAN

RESIDUAL_TOLERANCE = 1e-5


@dataclass(frozen=True)
class AxisRow:
    """Accepted equality of two node interpolants on this axis, on one face."""

    run_id: str
    face_id: str
    edge_id: str
    extension_edge_id: str
    patch_id: str
    vertex_id: str
    source_vertex_id: str
    left: tuple[tuple[str, float], ...]
    right: tuple[tuple[str, float], ...]
    already_aligned: bool = False


@dataclass(frozen=True)
class AxisSolve:
    axis: str
    coordinate_by_node: Mapping[str, float]
    residual_max: float
    # Original solve-order indices, not indices into the sorted equation
    # snapshot. Use contradiction_by_run to identify conflicting targets.
    unconstrained_components: tuple[int, ...]
    equation_count: int
    # Framed island: nodes whose coordinate is their frame coordinate alone
    # (their component has no equation on this axis).
    frame_only_nodes: frozenset[str] = field(default_factory=frozenset)
    # The run of each contradictory equation (its residual over the
    # tolerance) -> the largest such residual of that run, before the
    # contradictory components are dropped.
    contradiction_by_run: Mapping[str, float] = field(default_factory=dict)
    # Submitted component offsets (start, end, signed target, run), including
    # rejected groups. Only coordinate_by_node says which nodes were placed.
    equations: tuple[tuple[str, str, float, str], ...] = ()
    # A row already satisfied adds provenance without changing the solution.
    rows: tuple[AxisRow, ...] = field(default=(), compare=False)
    # Row corrections use the very components that yielded these equations.
    component_by_node: Mapping[str, str] = field(default_factory=dict, repr=False, compare=False)


def axis_components(runs, roles, role_name, node_by_run_end, vectors=()):
    nodes, links = [], []
    for e in runs:
        start = node_by_run_end[(e.id, "START")]
        end = node_by_run_end[(e.id, "END")]
        nodes.extend((start, end))
        if roles.get(e.id) == role_name and e.id not in vectors:
            links.append((start, end))
    return component_roots(links, nodes)


@dataclass(frozen=True)
class AxisFit:
    """One unplaced fit. Both drift and placement read this same measurement."""

    axis: str
    components: Mapping[str, str]
    equations: tuple[tuple[str, str, float, str], ...]
    coords: Mapping[str, float]
    residuals: list[float]
    groups: list[list[str]]
    # What the declared forms ask of this axis: (start, end, offset, weight) between components.
    asked: tuple[tuple[str, str, float, float], ...] = ()

    @property
    def drift(self):
        return RESIDUAL_TOLERANCE_PER_SPAN * _span(self.coords, self.groups)


def solve_axis(fit, diagnostics, drift=None, frame_coordinate_by_node=None):
    """Place one fit."""
    axis_name, component_of, equations = fit.axis, fit.components, fit.equations
    coords, residuals, groups = fit.coords, fit.residuals, fit.groups
    if drift is None:
        drift = RESIDUAL_TOLERANCE_PER_SPAN * _span(coords, groups)
    # In a rigid frame the jog check and the solve share one drift (plan Slice U).
    tolerance = max(RESIDUAL_TOLERANCE, drift)
    bad = [i for i, r in enumerate(residuals) if abs(r) > tolerance]
    contradiction_by_run: dict[str, float] = {}
    for index in bad:
        run_id = equations[index][3]
        contradiction_by_run[run_id] = max(contradiction_by_run.get(run_id, 0.0), abs(residuals[index]))
    bad_components = {node for i in bad for node in equations[i][:2]}
    if bad:
        diagnostics.append(
            f"{axis_name}: {len(bad)} contradictory equations -> UNCONSTRAINED components"
        )
        kept = [eq for eq in equations if eq[0] not in bad_components and eq[1] not in bad_components]
        asked = [eq for eq in fit.asked if bad_components.isdisjoint(eq[:2])]
        coords, residuals, groups = _lstsq(kept, asked)
    residual_max = max((abs(r) for r in residuals), default=0.0)
    coords, alone = _place_groups(
        axis_name, coords, groups, component_of, bad_components, frame_coordinate_by_node, diagnostics
    )
    coordinate_by_node = {
        node: coords[component]
        for node, component in component_of.items()
        if component in coords
    }
    frame_only = frozenset(node for node, component in component_of.items() if component in alone)
    return AxisSolve(
        axis_name, coordinate_by_node, residual_max, tuple(bad), len(equations), frame_only, contradiction_by_run,
        equations=tuple(sorted(equations)), component_by_node=component_of,
    )


def _span(coords, groups) -> float:
    return max(
        (max(coords[component] for component in group) - min(coords[component] for component in group)
         for group in groups),
        default=0.0,
    )


def fit_axis(axis_name, runs, roles, signs, node_by_run_end, bridge_offset_by_run=None, soft=frozenset(), asked=()):
    """Signed lengths act between components welded by cross-axis runs.
    A run with a vector (an oblique bridge, or an axis run that leaves its axis) supplies signed offsets on both axes
    and welds nothing.
    A soft run measures nothing: its declared form asks for its length.
    """
    own_role = axis_name
    cross_role = "AXIS_B" if axis_name == "AXIS_A" else "AXIS_A"
    offsets = bridge_offset_by_run or {}
    component_of = axis_components(runs, roles, cross_role, node_by_run_end, offsets)
    equations = []
    for e in runs:
        if roles.get(e.id) != own_role or e.id not in signs or e.id in soft or e.id in offsets:
            continue  # an unsigned run (a closed island line) adds no equation
        start = component_of.get(node_by_run_end[(e.id, "START")])
        end = component_of.get(node_by_run_end[(e.id, "END")])
        if start is None or end is None or start == end:
            continue
        equations.append((start, end, signs[e.id] * e.length, e.id))
    for e in runs:
        offset = offsets.get(e.id)
        if offset is None:
            continue
        start = component_of.get(node_by_run_end[(e.id, "START")])
        end = component_of.get(node_by_run_end[(e.id, "END")])
        if start is None or end is None or (start == end and abs(offset) <= RESIDUAL_TOLERANCE):
            continue
        equations.append((start, end, offset, e.id))
    asked = tuple((component_of[a], component_of[b], *ask) for a, b, *ask in asked if component_of[a] != component_of[b])
    return AxisFit(axis_name, component_of, tuple(equations), *_lstsq(equations, asked), asked)


def _place_groups(axis_name, coords, groups, component_of, excluded, frame_coordinate_by_node, diagnostics):
    """Give each equation group (and each component without an equation) its origin.

    Framed island: a group is shifted so the mean of its nodes' solved
    coordinate equals the mean of their frame coordinate; a component with no
    equation takes the mean frame coordinate of its nodes. Without a frame the
    largest group (by node count; tie: the first in source order) keeps its
    coordinates and the other groups are dropped.
    Dropped groups are counted in one diagnostic. Every equation comes from
    a framed run, so in a frame each group has framed nodes. UNCONSTRAINED
    components stay excluded.
    Returns the placed coordinates and the components placed from the frame
    alone.
    """

    nodes_by_component: dict[str, list[str]] = {}
    for node, component in component_of.items():
        nodes_by_component.setdefault(component, []).append(node)
    dropped: list[list[str]] = []
    placed: dict[str, float] = {}
    alone: set[str] = set()
    if frame_coordinate_by_node is None:
        if groups:
            main = max(groups, key=lambda group: sum(len(nodes_by_component[component]) for component in group))
            placed = {component: coords[component] for component in main}
            dropped = [group for group in groups if group is not main]
    else:
        grouped = {component for group in groups for component in group}
        singles = [
            [component] for component in nodes_by_component
            if component not in grouped and component not in excluded
        ]
        for group in groups + singles:
            offsets = [
                frame_coordinate_by_node[node] - coords.get(component, 0.0)
                for component in group
                for node in nodes_by_component[component]
                if node in frame_coordinate_by_node
            ]
            if not offsets:
                continue  # only a component with no equation can lie outside the frame
            shift = sum(offsets) / len(offsets)
            if group[0] not in grouped:
                alone.add(group[0])
            for component in group:
                placed[component] = coords.get(component, 0.0) + shift
    if dropped:
        node_count = sum(len(nodes_by_component[component]) for group in dropped for component in group)
        diagnostics.append(
            f"{axis_name}: {node_count} nodes in {len(dropped)} equation groups not tied to the gauge -> unpinned"
        )
    return placed, alone


def merge_sites(sites, links):
    """Dense indices, initially distinct or already joined at a shared UV site, compressed to the least of each
    component. The caller owns the choice of links."""
    parent = list(sites)

    def root(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for i, j in links:
        a, b = root(i), root(j)
        parent[max(a, b)] = min(a, b)
    return tuple(map(root, range(len(parent))))


def component_roots(links, nodes=()):
    """Sparse occurrence keys, including any isolated nodes, each with the first of its component in the order
    given: a key is a label and is never compared."""
    pairs = tuple(links)
    place = {key: i for i, key in enumerate(dict.fromkeys((*nodes, *(node for pair in pairs for node in pair))))}
    keys = tuple(place)
    roots = merge_sites(range(len(keys)), ((place[a], place[b]) for a, b in pairs))
    return {key: keys[root] for key, root in zip(keys, roots)}


def _equation_groups(equations):
    """Group in the order of the equations, each component by its first one."""
    roots = component_roots(eq[:2] for eq in equations)
    members, rows = defaultdict(list), defaultdict(list)
    for item in roots:
        members[roots[item]].append(item)
    for eq in equations:
        rows[roots[eq[0]]].append(eq)
    for key, group in members.items():
        yield group, rows[key]


def row_groups(solve, rows):
    """Group rows only where they share components or the same frame gauge."""
    components = solve.component_by_node
    links = [(a, b) for a, b, _, _ in solve.equations]
    for _, pairs in rows:
        nodes = [components[n] for pair in pairs for site in pair for n in site]
        links.extend((nodes[0], n) for n in nodes)
    root = component_roots(links)
    groups = {}
    for label, pairs in rows:
        anchor = next(iter(pairs[0][0]))
        groups.setdefault(root[components[anchor]], []).append((label, pairs))
    return groups.values()


MAX_ROW_CONSTRAINTS = 128  # Bound the extra dense solve per connected block.


def align_axis_rows(solve, frame, drift, equalities, locked):
    """Move only participating components, preserving each group's framed mean.

    Each equality is a difference between two existing node interpolants.
    Project the prior solution onto all their zero sets together. A component
    is indivisible. No new length, sign, group, or pin is introduced.
    """

    if solve.unconstrained_components or solve.contradiction_by_run:
        return solve, "CONTRADICTION"
    components, equations = solve.component_by_node, solve.equations
    before = solve.coordinate_by_node
    fixed = {components[n] for n in locked | solve.frame_only_nodes}
    constraints = []
    for left, right in equalities:
        coeff = Counter()
        gap = 0.0
        for side, sign in ((left, 1), (right, -1)):
            for node, weight in side.items():
                coeff[components[node]] += sign * weight
                gap += sign * weight * before[node]
        constraints.append(({c: w for c, w in coeff.items() if w and c not in fixed}, -gap))
    if all(abs(gap) <= RESIDUAL_TOLERANCE for _, gap in constraints):
        return solve, None
    movable = {c for coeff, _ in constraints for c in coeff}
    counts = Counter(components[n] for n in frame)
    for group, _ in _equation_groups(equations):
        weights = {c: counts[c] for c in group if c in movable}
        if weights:
            constraints.append((weights, 0.0))
    if len(constraints) > MAX_ROW_CONSTRAINTS:
        return solve, "LIMIT"
    # Minimum displacement satisfying A delta = b is A^T (A A^T)^-1 b.
    # Dependent rows are possible. Check every original equality afterwards.
    matrix = [[sum(w * other.get(c, 0.0) for c, w in coeff.items()) for other, _ in constraints]
              for coeff, _ in constraints]
    multipliers = _solve_dense(matrix, [gap for _, gap in constraints])
    delta = {c: sum(k * coeff.get(c, 0.0) for k, (coeff, _) in zip(multipliers, constraints)) for c in sorted(movable)}
    tolerance = max(RESIDUAL_TOLERANCE, drift)
    if any(not isfinite(d) or abs(d) > tolerance for d in delta.values()):
        return solve, "DRIFT"
    if any(abs(sum(w * delta[c] for c, w in coeff.items()) - gap) > 1e-9 for coeff, gap in constraints):
        return solve, "INCOMPATIBLE"
    after = {n: value + delta.get(components[n], 0.0) for n, value in before.items()}
    if any(n not in frame or abs(after[n] - frame[n]) > drift for n in before if after[n] != before[n]):
        return solve, "FRAME_DRIFT"
    values = {components[n]: value for n, value in after.items()}
    worst = 0.0
    for a, b, length, _ in equations:
        if a not in values:
            continue  # a group without a frame and off the gauge has no place
        span = values[b] - values[a]
        if span * length <= 0.0:
            return solve, "DIRECTION"
        worst = max(worst, abs(span - length))
    if worst > tolerance:
        return solve, "RESIDUAL"
    return replace(solve, coordinate_by_node=after, residual_max=worst), None


def _lstsq(equations, asked=()):
    """The measured lengths first, then what the declared forms ask for in the freedom they leave.

    A group of measured lengths is one rigid bar afterwards: no form moves it.
    """
    place, residuals, bars = _least_squares([(*eq[:3], 1.) for eq in equations])
    if not asked:
        return place, residuals, bars
    bar = {node: group[0] for group in bars for node in group}
    free = [(bar.get(a, a), bar.get(b, b), value + place.get(a, 0.) - place.get(b, 0.), weight)
            for a, b, value, weight in asked]
    shift, _, _ = _least_squares([eq for eq in free if eq[0] != eq[1]])
    rows = [*equations, *asked]
    coords = {n: place.get(n, 0.) + shift.get(bar.get(n, n), 0.) for eq in rows for n in eq[:2]}
    return coords, residuals, [group for group, _ in _equation_groups(rows)]


def _least_squares(equations):
    """Least squares per equation group; the first component of each stands at zero."""

    coords: dict[str, float] = {}
    groups = []
    for nodes, rows in _equation_groups(equations):
        groups.append(nodes)
        coords.update(_group_coordinates(nodes, rows))
    residuals = [coords[end] - coords[start] - value for start, end, value, _ in equations]
    return coords, residuals, groups


def _group_coordinates(nodes, equations):
    """The component with the fewest neighbours left goes first, the first one at a tie; then the places are read back.

    In another order each step joins more neighbours to each other, and the work grows with the cube of the group.
    """
    rows, right = {node: defaultdict(float) for node in nodes}, dict.fromkeys(nodes, 0.0)
    for start, end, value, weight in equations:
        if start != end:
            for a, b, sign in ((start, end, -1.0), (end, start, 1.0)):
                rows[a][a] += weight
                rows[a][b] -= weight
                right[a] += sign * value * weight
    place = {node: i for i, node in enumerate(nodes)}
    for node in nodes:
        rows[node].pop(nodes[0], None)
    heap = [(len(rows[node]), place[node], node) for node in nodes[1:]]
    heapify(heap)
    done = {}
    while heap:
        size, _, node = heappop(heap)
        row = rows[node]
        if node in done or size != len(row):
            continue
        done[node] = row
        for other in row.keys() - {node}:
            target = rows[other]
            factor = target.pop(node) / row[node]
            right[other] -= factor * right[node]
            for k, v in row.items():
                if k != node:
                    target[k] -= factor * v
            heappush(heap, (len(target), place[other], other))
    coords = {nodes[0]: 0.0}
    for node, row in reversed(done.items()):
        coords[node] = (right[node] - sum(v * coords[k] for k, v in row.items() if k != node)) / row[node]
    return coords


def _solve_dense(matrix, vector):
    n = len(vector)
    a = [row[:] + [vector[i]] for i, row in enumerate(matrix)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[pivot][col]) < 1e-12:
            continue
        a[col], a[pivot] = a[pivot], a[col]
        factor = a[col][col]
        a[col] = [v / factor for v in a[col]]
        for row in range(n):
            if row != col and abs(a[row][col]) > 0.0:
                scale = a[row][col]
                a[row] = [rv - scale * cv for rv, cv in zip(a[row], a[col])]
    return [a[i][n] for i in range(n)]
