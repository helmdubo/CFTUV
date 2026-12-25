"""
Layer: 5 - Runtime

Rules:
- The consumer of an island's structural lines
  (G0 DD-47, DD-49, DD-51, DD-52): the island lines of the two sides of a
  stitched Chain (runs over the same Chain segments) are joined into one line,
  its island lines are coloured into
  axes by Layer 3 right corners (plain or bridged) and parallels, whole lines are oriented
  by the corner turn law, an OBLIQUE bridge run is laid by its two corner
  turns, and a line the corners never reach is reported. The strongest
  connected support seeds both; a joined line counts its stitched Chain once and keeps the id
  and orientation of its longest part.
- Reads Layer 3 RunCornerRelation / RunBridgedCornerRelation records, lattice directions, run
  fields, the island's lines, rail signs and stitched Chains only; no world axis or H/V. A 3D direction
  only says whether the drift of the island upholds a relation of the lattice (island_groups).
  Never orders a line or flips one run (G0 DD-47): run order along a use is
  its Layer 3 segment order.
"""

from __future__ import annotations

from collections import defaultdict, deque
from itertools import combinations
from math import cos, fsum, pi, sin

from scaffold_core.layer_2_geometry.measures import cross, dot, length, max_station_error, normalize
from scaffold_core.layer_3_relations.line_lattice import _snap, colour_lines
from scaffold_core.layer_3_relations.model import PatchChainEndpointRole, PatchChainShapeKind, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import relative_match, structural_match
from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE

_LAYOUT_AXIS_UNIT = {"AXIS_A": (1.0, 0.0), "AXIS_B": (0.0, 1.0)}


def join_stitched_lines(runs, line_of, signs, stitched_chain_ids, diagnostics):
    """The two sides of a stitched Chain are one UV line (identity, not evidence).

    Inside one quilt a stitched Chain has one UV per vertex. Two signed runs
    of two different uses of a stitched Chain that cover exactly the same
    Chain segments run between the same two vertices of the Chain, so they
    share their solve nodes and are one straight UV segment: their island
    lines are one line. Runs whose segment sets differ are not joined, even
    when they overlap: one side may turn a corner where the other runs
    straight (a chord shortcut on one use, several runs on the other), and
    the two sides then are not one line. Both runs follow their uses
    (G0 DD-51): their orientation signs say whether they walk the Chain the
    same way, and with their rail signs they fix the relative factor of the
    two lines (o_a * o_b * s_a * s_b). Lines are joined by a union-find with
    that parity. A pair already on one line whose parity contradicts it is
    reported; the line keeps the orientation it had, and the pair's own
    signs are not changed. Unsigned runs take no part. Reads only the Layer
    3 run fields (parent Chain, use, segment indices, orientation sign) and
    the island's stitched Chains. Returns the joined line map, the signs
    relative to it and the length of each line; the inputs are not changed.
    A joined line keeps the id and the orientation of its longest part (tie:
    the first in source order), so the longest line that seeds the bipartition and the
    line orientation is the line it was before the join. A joined line is as
    long as its parts without the second side of each joined pair: the
    stitched Chain is laid once, not twice.
    """

    stitched = {str(chain_id) for chain_id in stitched_chain_ids}
    runs_by_chain: dict[str, list] = {}
    for e in runs:
        if str(e.parent_chain_id) in stitched and e.id in signs and e.id in line_of:
            runs_by_chain.setdefault(str(e.parent_chain_id), []).append(e)
    part_length = line_lengths(runs, line_of, set(stitched_chain_ids))
    pairs: list = []
    second_sides: list = []  # per pair joined across two lines: its second side, laid on the first
    for members in runs_by_chain.values():
        for index, first in enumerate(members):
            for second in members[index + 1:]:
                if str(first.patch_chain_id) == str(second.patch_chain_id):
                    continue
                if sorted(first.segment_indices) != sorted(second.segment_indices):
                    continue
                if line_of[first.id] != line_of[second.id]:
                    second_sides.append(second)  # two lines made one: the Chain is laid once
                pairs.append((first, second))
    joined = _join_lines(pairs, line_of, signs, part_length, "stitched Chain sides", diagnostics)
    if joined is None:
        return line_of, signs, part_length
    joined_line_of, joined_signs, length_by_line = joined
    for e in second_sides:
        length_by_line[joined_line_of[e.id]] -= e.length
    return joined_line_of, joined_signs, length_by_line


def _join_lines(pairs, line_of, signs, part_length, what, diagnostics):
    """Join the island lines of each pair of signed runs into one line: a union-find with parity.

    The relative factor of the two runs' lines is o_a * o_b * s_a * s_b
    (orientation signs of their uses and run signs, G0 DD-51). A pair whose
    lines are already one and whose parity contradicts it is reported (what
    names the pair's kind); the line keeps the orientation it had. A joined
    line keeps the id and orientation of its longest part (part_length; tie:
    the first in source order). Returns None when nothing is joined, else the joined
    line map, the signs relative to it and the summed part lengths per line.
    """

    parent: dict[str, tuple[str, float]] = {}
    place = {line_id: i for i, line_id in enumerate(part_length)}

    def find(line_id):
        root, parity = parent.get(line_id, (line_id, 1.0))
        if root == line_id:
            return line_id, 1.0
        top, above = find(root)
        parent[line_id] = (top, parity * above)
        return top, parity * above

    for first, second in pairs:
        relative = first.orientation_sign * second.orientation_sign * signs[first.id] * signs[second.id]
        (first_root, first_parity), (second_root, second_parity) = find(line_of[first.id]), find(line_of[second.id])
        if first_root == second_root:
            if first_parity * second_parity != relative:
                diagnostics.append(
                    f"{what} disagree on their line orientation: {first.id} / {second.id}"
                    " -> one line, it keeps the orientation it had"
                )
            continue
        kept, joined = sorted((first_root, second_root), key=lambda line_id: (-part_length.get(line_id, 0.0), place.get(line_id, len(place))))
        parent[joined] = (kept, first_parity * second_parity * relative)
    if not parent:
        return None
    joined_line_of, joined_signs = dict(line_of), dict(signs)
    for run_id, line_id in line_of.items():
        root, parity = find(line_id)
        joined_line_of[run_id] = root
        if run_id in joined_signs:
            joined_signs[run_id] = parity * joined_signs[run_id]
    # A joined line stands where the part it keeps stood: a shorter part before it must not move it forward.
    length_by_line = {line_id: 0.0 for line_id in part_length if find(line_id)[0] == line_id}
    for line_id, length in part_length.items():
        root = find(line_id)[0]
        length_by_line[root] = length_by_line.get(root, 0.0) + length
    return joined_line_of, joined_signs, length_by_line


def line_lengths(runs, line_of, stitched_chain_ids=()) -> dict[str, float]:
    """The length of each island line: the sum of its runs' lengths, the two sides of a stitched Chain once.

    The lines come in the order of their first runs, the order of the source: it decides between equal lines.
    """

    length_by_line: dict[str, float] = {}
    laid = set()
    for e in runs:
        line_id = line_of.get(e.id)
        if line_id is None:
            continue
        if stitched_chain_ids and e.parent_chain_id in stitched_chain_ids:
            span = line_id, e.parent_chain_id, frozenset(e.segment_indices)
            if span in laid:
                length_by_line.setdefault(line_id, 0.0)
                continue
            laid.add(span)
        length_by_line[line_id] = length_by_line.get(line_id, 0.0) + e.length
    return length_by_line


def chord_errors(runs, geometry):
    """A physical chord may contradict a right turn only on a measured straight span.

    The solver's metric: the lattice reads no chord (DD-56).
    """
    errors = {}
    for e in runs:
        if e.shape_kind is not PatchChainShapeKind.SURFACE_LINE:
            continue
        segments = geometry.chain_facts[e.parent_chain_id].segments
        errors[e.id] = 0. if len(e.segment_indices) == 1 else max_station_error(segments, e.segment_indices)
    return errors


def surface_support(runs, line_of, lengths, stitched):
    """Only a measured side or the very same sewn span can justify stations.

    A single tangent can carry a corner. A run of tangents on the same
    curve cannot inherit a straight layout from that corner, nor from
    another side that happens to continue the same island line.
    """
    fixed = [e for e in runs if e.shape_kind is PatchChainShapeKind.SURFACE_LINE]
    supports = {line_of[e.id] for e in fixed if e.id in line_of}
    sewn = set(stitched)
    spans = {(e.parent_chain_id, frozenset(e.segment_indices)) for e in fixed if e.parent_chain_id in sewn}
    edges, starts, ends = defaultdict(set), {}, {}
    for e in runs:
        piece = e.patch_chain_id, e.shape_relation_id
        edges[line_of.get(e.id)].update(e.source_edge_ids)
        starts.setdefault(piece, e.start_source_vertex_id)
        ends[piece] = e.end_source_vertex_id
    free = set()
    for e in runs:
        if e.shape_kind is PatchChainShapeKind.SURFACE_LINE:
            continue
        if (e.parent_chain_id, frozenset(e.segment_indices)) in spans:
            continue
        piece = e.patch_chain_id, e.shape_relation_id
        if starts[piece] == ends[piece] or len(edges[line_of.get(e.id)]) > 1:
            free.add(e.id)
    # A tangent continuation beyond a panel must not inflate its seed
    # length. Keep the original sewn lengths on unaffected lines.
    seeds = {line: value for line, value in lengths.items() if line in supports}
    mixed = supports.intersection(line_of.get(run) for run in free)
    if mixed:
        measured = {line: {} for line in mixed}
        for e in fixed:
            line = line_of.get(e.id)
            if line in mixed:
                measured[line][e.parent_chain_id, frozenset(e.segment_indices)] = e.length
        seeds.update((line, fsum(parts.values())) for line, parts in measured.items())
    return seeds, frozenset(free)


RIGHT_CORNER_VETOED = "RIGHT_CORNER_VETOED"


def island_groups(runs, line_of, lengths, corners, bridged, diagnostics, *, chords=(), drift=0., direction_by_run=None,
                  flat=(), patch_facts=None, opposed=(), rails=()):
    """The axis of each island line: the relations of the lattice that the island's drift upholds, coloured as the
    lattice colours its own (line_lattice.colour_lines).

    A RIGHT corner or a bridged corner of Layer 3 is a candidate within tau_angle. Two measured chords disprove it
    when they turn from a right angle by more than the drift over the shorter run: on a flat patch by the chord
    directions, else by the corner's intrinsic angle. Such a corner is left out and named (RIGHT_CORNER_VETOED, one
    INFO each); its lines stay without an axis unless another relation reaches them. _beside gives the parallels,
    opposed the pairs of runs a declared form lays parallel; rails: the runs on the two rails of each unfolded strip.
    Only the support of the largest total length gets axes, of equal ones that of the strongest line; its seed is AXIS_A and comes first. lengths: the lines that can justify
    a support (surface_support); a line without a length can take an axis, but never gives one.
    """
    members = {e.id: e for e in runs if e.id in line_of}
    unit = {key: normalize(e.direction) for key, e in members.items() if key in chords}
    right = [(c.first_directional_evidence_id, c.second_directional_evidence_id, c)
             for c in corners if c.kind is RunCornerKind.RIGHT]
    right.extend((c.arriving_directional_evidence_id, c.leaving_directional_evidence_id, c) for c in bridged)
    pairs = [(a, b, 0) for a, b in (*opposed, *_beside(members, unit, drift, direction_by_run, flat, patch_facts, rails))]
    for a, b, corner in right:
        if a not in members or b not in members:
            continue
        if a in unit and b in unit:
            deviation = dot(unit[a], unit[b]) if members[a].patch_id in flat else cos(corner.interior_angle_sum)
            reach = abs(deviation) * min(members[a].length, members[b].length)
            if reach > drift:
                diagnostics.append(f"{RIGHT_CORNER_VETOED}: {a} / {b}: the chords turn {reach} m from a right angle "
                                   f"over the shorter run, beyond the drift {drift} m -> left out of the bipartition")
                continue
        pairs.append((a, b, 1))
    if not lengths:
        return {}
    strength = _snap({line: lengths.get(line, 0.) for line in (*lengths, *line_of.values())})
    supports = [(fsum(lengths.get(line, 0.) for line in lines), groups) for lines, groups in colour_lines(
        strength, [(line_of[a], line_of[b], parity) for a, b, parity in pairs])]
    heaviest = max(total for total, _ in supports)
    groups = next(groups for total, groups in supports if relative_match(heaviest - total, heaviest))
    for line, group in groups.items():
        if group is None:
            diagnostics.append(f"axis bipartition conflict: {line} -> OBLIQUE")
    roles = {0: "AXIS_A", 1: "AXIS_B", None: "OBLIQUE"}
    return {line: roles[group] for line, group in groups.items()}


def _beside(members, unit, drift, direction_by_run, flat, patch_facts, rails=()):
    """Pairs of measured runs of one lattice direction (MeshLattice.direction_by_run) that the drift keeps parallel.

    They tie stretches of an outline that no corner joins. A run goes with the first longer run it stays beside:
    over its own length it leaves that direction by the drift at most, never through a chain of neighbours. Runs of
    one length tier come in source order. Across a fold the pair is of two different loops, each along a common
    tangent to all faces of the patch: such a direction is invariant under transport about each hinge, and a long
    oblique return can share a direction with the true generators. The two rails of a strip the assembly unfolded are
    such generators: its rows are mitred, and no corner of it joins them.
    """
    tier = _snap({key: members[key].length for key in unit})
    classes = defaultdict(list)
    for key in sorted(tier, key=tier.__getitem__, reverse=True):
        classes[direction_by_run[key]].append(members[key])
        if key in rails:
            classes[None, rails[key]].append(members[key])
    for (patch, *_), group in classes.items():
        free = patch is None or patch in flat
        if not free:
            if len({e.loop_id for e in group}) < 2:
                continue
            normals = patch_facts[patch].face_normals
            group = [e for e in group if normals and all(
                structural_match(abs(dot(unit[e.id], n)), error) for n, error in normals)]
        sets = []
        for e in group:
            for found in sets:
                if length(cross(unit[found[0].id], unit[e.id])) * e.length <= drift:
                    found.append(e)
                    break
            else:
                sets.append([e])
        for found in sets:
            yield from ((a.id, b.id) for a, b in combinations(found, 2) if free or a.loop_id != b.loop_id)


def orient_lines_by_corners(
    signed_axes, line_of, signs, run_corner_relations, diagnostics, bridged_corners, length_by_line, opposed=()
):
    """One sign factor per island line from the handedness of right corners.

    Frame-free islands only. The rails fix each line's in-line run signs; the
    factor of a whole line is unknown. At a Layer 3 RunCornerRelation of kind
    RIGHT the run whose role is END arrives at the corner and the run whose
    role is START leaves it, both along the patch's boundary loop, which
    follows the face winding. In an unmirrored layout a convex corner turns
    left and a reflex corner turns right, so with a sign s per run
    (coordinate(END) - coordinate(START) = s * length):
    s(arriving) * s(leaving) = +1 when (arriving is AXIS_A) == convex, else -1.
    That fixes the product of the two lines' factors. A RunBridgedCornerRelation
    is read the same way: its arriving run arrives, its leaving run leaves,
    and its combined angle says convex or reflex. Factors propagate by
    BFS from the longest line (tie: the first in source order), each corner read once. A line
    given two different factors is a conflict: its runs lose their signs (no
    length equations) and the island gets one diagnostic per such line. A
    signed axis line that the corners do not tie to the longest line keeps
    its rail signs, with a diagnostic: its direction against the rest of the
    island is unknown. opposed: a run of each rail of a declared form, parallel
    and walked opposite ways. No 3D directions are read.
    """

    turns: list[tuple[int, str | None, str | None, float]] = []  # (index, arriving, leaving, angle)
    for index, corner in enumerate(run_corner_relations):
        if corner.kind is not RunCornerKind.RIGHT:
            continue
        run_by_role = {
            corner.first_endpoint_role: corner.first_directional_evidence_id,
            corner.second_endpoint_role: corner.second_directional_evidence_id,
        }
        turns.append((
            index, run_by_role.get(PatchChainEndpointRole.END), run_by_role.get(PatchChainEndpointRole.START),
            corner.interior_angle_sum,
        ))
    turns.extend(
        (len(run_corner_relations) + index, corner.arriving_directional_evidence_id,
         corner.leaving_directional_evidence_id, corner.interior_angle_sum)
        for index, corner in enumerate(bridged_corners)
    )
    links: dict[str, list[tuple[str, float, int]]] = {}
    for index, arriving, leaving, angle in turns:
        arriving_axis = signed_axes.get(arriving)
        if {arriving_axis, signed_axes.get(leaving)} != {"AXIS_A", "AXIS_B"}:
            continue
        arriving_line, leaving_line = line_of[arriving], line_of[leaving]
        convex = angle < pi
        wanted = 1.0 if (arriving_axis == "AXIS_A") == convex else -1.0
        relative = wanted * signs[arriving] * signs[leaving]
        links.setdefault(arriving_line, []).append((leaving_line, relative, index))
        links.setdefault(leaving_line, []).append((arriving_line, relative, index))
    for index, (first, second) in enumerate(opposed, len(turns) + len(run_corner_relations)):
        if signed_axes.get(first) and signed_axes[first] == signed_axes.get(second):
            relative = -signs[first] * signs[second]
            links.setdefault(line_of[first], []).append((line_of[second], relative, index))
            links.setdefault(line_of[second], []).append((line_of[first], relative, index))
    factor_by_line: dict[str, float] = {}
    conflicts: set[str] = set()
    read: set[int] = set()
    longest_first = sorted(length_by_line, key=lambda line_id: -length_by_line[line_id])
    tied: set[str] = set()  # the lines the corners tie to the longest linked line
    for seed in longest_first:
        if seed not in links or seed in factor_by_line:
            continue
        first_group = not factor_by_line
        factor_by_line[seed] = 1.0
        pending = deque([seed])
        while pending:
            current = pending.popleft()
            for neighbor, relative, index in links[current]:
                if index in read:
                    continue
                read.add(index)
                expected = factor_by_line[current] * relative
                if neighbor not in factor_by_line:
                    factor_by_line[neighbor] = expected
                    pending.append(neighbor)
                elif factor_by_line[neighbor] != expected:
                    conflicts.add(neighbor)
        if first_group:
            tied = set(factor_by_line)
    for line_id in sorted(conflicts):
        diagnostics.append(f"corner handedness conflict on island line: {line_id} -> unsigned")
    signed_axis_lines = {line_of[key] for key in signed_axes}
    if not tied:  # no corner links at all: the longest signed axis line stands for itself
        tied = set(next(([line_id] for line_id in longest_first if line_id in signed_axis_lines), ()))
    for line_id in sorted(signed_axis_lines - tied):
        diagnostics.append(f"island line not tied to the longest line by right corners: {line_id}")
    for key in signed_axes:
        line_id = line_of[key]
        if line_id in conflicts:
            del signs[key]
        elif factor_by_line.get(line_id, 1.0) < 0.0:
            signs[key] = -signs[key]


def bridge_vectors(runs, roles, signs, bridged_corners, diagnostics) -> dict[str, tuple[float, float]]:
    """The (AXIS_A, AXIS_B) layout vector of each bridge run (frame-free).

    Read once roles and signs are final. A bridged corner whose arriving run A
    and leaving run B lie on different axes with signs, and whose bridge C is
    OBLIQUE, lays C: walking the loop, A points along sign(A) times its axis
    (AXIS_A, AXIS_B right-handed, a left turn positive), the boundary turns by
    pi - angle at each of the two corners, and the two turns are corrected
    evenly so that they add up to exactly the right angle the record names
    (+pi/2 convex, -pi/2 reflex). C's vector is its length along A's direction
    turned by the first corrected turn. A corner whose B does not point where
    the right angle says is reported and lays nothing; a bridge that two
    corners lay differently is reported and gets no vector.
    """

    run_by_id = {e.id: e for e in runs}
    vectors_by_bridge: dict[str, list[tuple[float, float]]] = {}
    for corner in bridged_corners:
        if corner.bridge_directional_evidence_id is None:
            continue  # The endpoints carry the relation. The arc remains free.
        arriving = corner.arriving_directional_evidence_id
        bridge = corner.bridge_directional_evidence_id
        leaving = corner.leaving_directional_evidence_id
        if not {arriving, bridge, leaving} <= set(run_by_id) or roles.get(bridge) != "OBLIQUE":
            continue
        arriving_role, leaving_role = roles.get(arriving), roles.get(leaving)
        if {arriving_role, leaving_role} != {"AXIS_A", "AXIS_B"} or arriving not in signs or leaving not in signs:
            continue
        total = 0.5 * pi if corner.interior_angle_sum < pi else -0.5 * pi
        first_turn = pi - corner.arriving_interior_angle_sum
        second_turn = pi - corner.leaving_interior_angle_sum
        first_turn -= 0.5 * (first_turn + second_turn - total)
        along = tuple(signs[arriving] * c for c in _LAYOUT_AXIS_UNIT[arriving_role])
        leaving_direction = tuple(signs[leaving] * c for c in _LAYOUT_AXIS_UNIT[leaving_role])
        if max(abs(a - b) for a, b in zip(_turn_2d(along, total), leaving_direction)) > 0.5:
            diagnostics.append(f"bridged corner against its line orientation: {corner.id}")
            continue
        length = run_by_id[bridge].length
        direction = _turn_2d(along, first_turn)
        vectors_by_bridge.setdefault(bridge, []).append((length * direction[0], length * direction[1]))
    vectors: dict[str, tuple[float, float]] = {}
    for bridge in sorted(vectors_by_bridge):
        laid = vectors_by_bridge[bridge]
        if any(max(abs(a - b) for a, b in zip(vector, laid[0])) > RESIDUAL_TOLERANCE for vector in laid):
            diagnostics.append(f"bridge run laid two ways by bridged corners: {bridge}")
            continue
        vectors[bridge] = laid[0]
    return vectors


def _turn_2d(vector, angle):
    c, s = cos(angle), sin(angle)
    return (c * vector[0] - s * vector[1], s * vector[0] + c * vector[1])


def report_unreached_lines(runs, line_of, axis_by_line, bridge_vectors, diagnostics) -> None:
    """One diagnostic per island line the right corners never reach (frame-free).

    Such a line is OBLIQUE. A line made only of bridge runs that have a
    layout vector is laid by its bridged corners and is not reported.
    """

    runs_by_line: dict[str, list[str]] = {}
    for e in runs:
        line_id = line_of.get(e.id)
        if line_id is not None:
            runs_by_line.setdefault(line_id, []).append(e.id)
    for line_id in sorted(runs_by_line):
        if line_id in axis_by_line or all(run_id in bridge_vectors for run_id in runs_by_line[line_id]):
            continue
        diagnostics.append(f"island line not reached by right corners: {line_id} -> OBLIQUE")
