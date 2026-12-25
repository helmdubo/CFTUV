"""
Layer: pipeline

Rules:
- The answer to a question of the user: which corners at the seams are outer or inner, upright or level, which faces look
  up, down, aside or are slopes, which free edges are the top or the bottom of a surface, which patches are the reveals of
  the openings, and which are like one another. Read from the seam marks and the faces of Layer 0, Layers 1-3 and the
  bound bevels for the commands that select; stored in no record.
- No cut, quilt, pin or UV depends on it: no module of the core imports this one.
- Each edge of a seam answers for itself: what is not measured says so; an edge of three or more faces is the command's
  to name. A corner cut off by a bevel answers by the pairs of opposite edges of the strip, its seams are no corners.
"""

from __future__ import annotations

from collections.abc import Sequence
from itertools import groupby
from math import nan, pi

from scaffold_core.ids import BoundaryLoopId, PatchChainId, PatchId, SourceEdgeId, SourceFaceId
from scaffold_core.layer_0_source.marks import SourceMarkKind
from scaffold_core.layer_1_topology.build import selected_edge_incidence
from scaffold_core.layer_1_topology.model import Patch, PatchChain
from scaffold_core.layer_2_geometry.facts import ChainSegmentGeometryFacts
from scaffold_core.layer_2_geometry.measures import (
    Vector3, cross, dot, length, normalize, polyline_chord_area_vector, scale, signed_dihedral, subtract,
)
from scaffold_core.layer_3_relations.model import DihedralKind, PatchAdjacency, PatchQuadLadderReading, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import angle_kind, classify_dihedral, vector_angle
from scaffold_core.pipeline.bevel_binding import (
    BevelBinding, BevelChainKind, BevelTransition, bevel_chain_roles, bevel_transitions,
)
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.loop_outline import loop_points

NO_BEVELS = BevelBinding((), (), ())


def _turned(direction: Vector3, rows: Sequence[Vector3]) -> Vector3:
    x, y, z = rows
    return dot(x, direction), dot(y, direction), dot(z, direction)


def _lean(direction: Vector3) -> tuple[RunCornerKind | None, bool | None]:
    """How a direction stands in the scene: STRAIGHT along the vertical, RIGHT across it, OTHER inclined, None no direction.
    And whether it points up; across the vertical it does neither."""
    x, y, z = direction
    angle = vector_angle((x, y, -abs(z)), (0., 0., 1.))  # pi / 2 to pi
    lean = None if angle is None else angle_kind(angle)
    return lean, None if lean in (None, RunCornerKind.RIGHT) else z > 0.


def _answer(turn: float | None, error: float, direction: Vector3, to_scene: Sequence[Vector3], up=None, sides=()):
    """(fold, lean) of one edge or one pair between two sides with these normals, see `seam_corners`."""
    fold, lean = DihedralKind.UNDEFINED if turn is None else classify_dihedral(turn, error), _lean(_turned(direction, to_scene))[0]
    if up is not None and lean is RunCornerKind.RIGHT and fold is not DihedralKind.UNDEFINED:
        rows = _normals_to_scene(to_scene)
        looks = {rises for side, rises in (_lean(_turned(n, rows)) for n in sides if n) if side is RunCornerKind.STRAIGHT}
        if looks != {up}:
            return (None if looks == {not up} else fold), None
    return fold, lean


def _rows(answers: Sequence, closed: bool) -> list[tuple[tuple, tuple[int, ...]]]:
    """The pieces in a row with one answer. A closed line has no first piece: its last row goes on in its first."""
    rows = [(answer, tuple(row)) for answer, row in groupby(range(len(answers)), answers.__getitem__)]
    if closed and len(rows) > 1 and rows[0][0] == rows[-1][0]:
        answer, last = rows.pop()
        rows[0] = answer, last + rows[0][1]
    return rows


def seam_corners(
    context: PipelineContext, to_scene: Sequence[Vector3], binding: BevelBinding = NO_BEVELS, up: bool | None = None,
) -> tuple[tuple[DihedralKind | None, RunCornerKind | None, PatchAdjacency, tuple[int, ...]], ...]:
    """The rows of edges with one answer at every seam of two patches, in the order of Layer 1: (fold, lean, seam, the
    segment indices of its Chain).

    fold, in the space of the mesh: CONVEX is an outer corner, CONCAVE an inner one, COPLANAR a flat seam, UNDEFINED not
    measured, None no corner of its own: a part of a bound bevel, or a border the program laid and not the user. lean, in
    the scene (`to_scene`: the three rows that turn a direction of the mesh into one of the scene, z up): STRAIGHT is
    upright, RIGHT level, OTHER inclined, None an edge without length. A closed seam has no first edge: its last row goes
    on in its first. up asks a level corner where its level side looks, a floor up, a ceiling down (False): one that looks the
    other way is no corner here, (None, None), one without a level side, or with two that look apart, has a fold and no lean.
    """
    seams = {mark.target_id for mark in context.source_snapshot.marks if mark.value and mark.kind is SourceMarkKind.SEAM}
    bevels, joined = _beveled(binding), {contact.junction_index for contact in binding.contacts}
    for part in bevel_chain_roles(context, binding):
        # The free end of a strip is a seam as any other. Where another strip goes on from it, it is a part of the bevels.
        free = part.role is BevelChainKind.FREE_END and not (part.opposite and part.opposite.patch_id in bevels)
        if not free and (part.strip_index is not None or part.junction_index in joined):
            seams.difference_update(part.edge_ids)
    _, flat = _without_area(context)
    found = []
    for seam in context.relation_snapshot.patch_adjacencies.values():
        chain = context.geometry_facts.chain_facts[seam.chain_id]
        answers = []
        for fold, segment in zip(seam.segment_dihedrals or (None,) * len(chain.segments), chain.segments, strict=True):
            # An UNPAIRED seam has no folds, a face without area no angle.
            angle = None if segment.source_edge_id in flat else fold and fold.signed_angle_radians
            sides = fold and (fold.first_normal, fold.second_normal)
            answers.append(_answer(angle, fold and fold.angle_error_radians, segment.direction, to_scene, up, sides)
                           if segment.source_edge_id in seams else (None, None))
        rows = _rows(answers, chain.source_vertex_run[0] == chain.source_vertex_run[-1])
        found += [(*answer, seam, row) for answer, row in rows]
    return tuple(found)


def bevel_turns(
    context: PipelineContext, transitions: Sequence[BevelTransition],
) -> tuple[tuple[tuple[float | None, Vector3], ...], ...]:
    """For every bevel strip, at each pair of its opposite edges: the turn from wall to wall in radians, convex > 0, None
    where it is not measured, and the direction of the corner. A strip without two walls has no pairs. One that cannot be
    sewn, its wall goes on around its free end, has them.

    The turn is walked, wall, bevel, wall: half a turn, the round end of a thin wall, keeps its side.
    """
    _, flat = _without_area(context)
    sides = {}  # by the use of the strip: its normal beside the edge, the edge as it walks it, the turn to the wall
    for seam in context.relation_snapshot.patch_adjacencies.values():
        for fold in seam.segment_dihedrals:
            turn = None if fold.source_edge_id in flat else fold.signed_angle_radians
            sides[seam.first_patch_chain_id, fold.source_edge_id] = fold.first_normal, fold.axis, turn
            sides[seam.second_patch_chain_id, fold.source_edge_id] = fold.second_normal, scale(fold.axis, -1.), turn
    found = []
    for strip in transitions:
        turns = []
        pairs = tuple(zip(strip.strip.rail_a, strip.strip.rail_b, strict=True))
        for a, b in pairs if all(side.neighbor for pair in pairs for side in pair) else ():
            (first, back, start), (last, along, end) = sides[a.use.id, a.edge_id], sides[b.use.id, b.edge_id]
            axis = normalize(subtract(along, back))
            across = signed_dihedral(first, last, axis) if first and last else None
            turns.append((None if None in (start, across, end) else start + across + end, axis))
        found.append(tuple(turns))
    return tuple(found)


def bevel_corners(
    context: PipelineContext, to_scene: Sequence[Vector3], binding: BevelBinding = NO_BEVELS, up: bool | None = None,
) -> tuple[tuple[DihedralKind | None, RunCornerKind | None, BevelTransition, tuple[SourceFaceId, ...]], ...]:
    """The rows of pairs with one answer in every bound bevel strip: (fold, lean, strip, the faces of their columns). up asks
    as in `seam_corners`; the sides of the corner are the two walls.

    A strip without two walls is one row, not measured. So is a strip without columns, a triangulated one, when its pairs
    answer differently: no faces are theirs alone.
    """
    transitions, found = bevel_transitions(context, binding), []
    walls = {(use, fold.source_edge_id): wall for seam in context.relation_snapshot.patch_adjacencies.values()
             for fold in seam.segment_dihedrals for use, wall in (
                 (seam.first_patch_chain_id, fold.second_normal), (seam.second_patch_chain_id, fold.first_normal))}
    for strip, turns in zip(transitions, bevel_turns(context, transitions)):
        reading, answers = strip.strip.reading, [
            _answer(turn, 0., axis, to_scene, up, [walls[side.use.id, side.edge_id] for side in pair])
            for (turn, axis), *pair in zip(turns, strip.strip.rail_a, strip.strip.rail_b)]
        rows = _rows(answers, reading.is_closed)
        if rows and isinstance(reading, PatchQuadLadderReading):
            columns = {edge: faces for rail in (reading.rail_a_source_edge_ids, reading.rail_b_source_edge_ids)
                       for edge, faces in zip(rail, reading.columns)}
            found += [(*answer, strip, tuple(f for i in row for f in columns[strip.strip.rail_a[i].edge_id]))
                      for answer, row in rows]
        else:
            answer = rows[0][0] if len(rows) == 1 else (DihedralKind.UNDEFINED, None)
            found.append((*answer, strip, strip.strip.patch.source_face_ids))
    return tuple(found)


def _beveled(binding: BevelBinding) -> set[PatchId]:
    """The patches that are a part of a corner."""
    return {patch.id for patch in (*(strip.patch for strip in binding.strips), *binding.joined_junctions)}


def _normals_to_scene(to_scene: Sequence[Vector3]) -> tuple[Vector3, ...]:
    """The rows for the normal of a face: across the face in a stretched object too, and outside in a mirrored one."""
    x, y, z = to_scene
    rows = cross(y, z), cross(z, x), cross(x, y)
    return rows if dot(x, rows[0]) > 0. else tuple(scale(row, -1.) for row in rows)


def _without_area(context: PipelineContext) -> tuple[set[SourceFaceId], set[SourceEdgeId]]:
    """The faces that have no area by the word of Layer 2, and their edges: a normal there is the rounding of the places."""
    faces = {d.entity_ids[1] for d in context.geometry_facts.diagnostics if d.code == "GEOMETRY_FACE_NEAR_ZERO_AREA"}
    return faces, {edge for face in faces for edge in context.source_snapshot.faces[face].edge_ids}


def face_sides(
    context: PipelineContext, to_scene: Sequence[Vector3], binding: BevelBinding = NO_BEVELS,
) -> tuple[tuple[RunCornerKind | None, bool | None, SourceFaceId], ...]:
    """Where every face looks in the scene, by its own normal: (lean, up, face). STRAIGHT is a floor, up, or a ceiling, not
    up; RIGHT a wall, neither; OTHER a slope; None a face without area. A face of a bevel that is a part of a corner is left out.
    """
    bevels = _beveled(binding)
    rows = _normals_to_scene(to_scene)
    flat, _ = _without_area(context)
    return tuple((*((None, None) if face in flat else _lean(_turned(normal, rows))), face)
                 for patch in context.topology_snapshot.patches.values() if patch.id not in bevels
                 for face, (normal, _) in zip(
                     patch.source_face_ids, context.geometry_facts.patch_facts[patch.id].face_normals, strict=True))


def free_borders(
    context: PipelineContext, to_scene: Sequence[Vector3],
) -> tuple[tuple[RunCornerKind | None, bool | None, SourceEdgeId], ...]:
    """The edges with one face, as they stand in the scene: (lean, top, edge). A bank of a slit has two faces.

    A level edge is a top where the surface goes down from it, no top where it goes up, None where the surface is level. A
    level edge of a face without area is not measured, as an edge without length is not: (None, None).
    """
    faces = selected_edge_incidence(context.source_snapshot, tuple(context.source_snapshot.faces))
    facts, found, rows = context.geometry_facts, [], _normals_to_scene(to_scene)
    _, flat = _without_area(context)
    hand = dot(to_scene[0], cross(to_scene[1], to_scene[2]))  # below zero in a mirrored object
    for use in context.topology_snapshot.patch_chains.values():
        normals = facts.patch_chain_facts[use.id].segment_side_normals
        for segment, normal in zip(facts.chain_facts[use.chain_id].segments, normals, strict=True):
            if len(faces[segment.source_edge_id]) != 1:
                continue
            edge = _turned(segment.direction, to_scene)
            lean, top = _lean(edge)[0], None
            if lean is RunCornerKind.RIGHT and segment.source_edge_id in flat:
                lean = None
            elif lean is RunCornerKind.RIGHT:  # the walk of a use has the surface on its left, mirrored on its right
                into = cross(_turned(normal or (0., 0., 0.), rows), scale(edge, use.orientation_sign * hand))
                surface, up = _lean(into)
                lean, top = lean if surface else None, None if up is None else not up
            found.append((lean, top, segment.source_edge_id))
    return tuple(found)


def _through(direction: Vector3, area: Vector3) -> tuple[RunCornerKind | None, bool | None]:
    """How a direction stands to a hole of this area, as `_lean` to the vertical: STRAIGHT through it, RIGHT along the wall.
    And whether it goes into the wall, as the area of a hole looks, or out of it."""
    return _lean((length(cross(direction, area)), 0., dot(direction, area)))


def _around(
    context: PipelineContext, loop: BoundaryLoopId,
) -> list[tuple[PatchChainId, ChainSegmentGeometryFacts, SourceFaceId | None, Vector3 | None]]:
    """The edges of an outline, each with the face of the patch beside it and its normal."""
    chains, uses = context.geometry_facts.chain_facts, context.geometry_facts.patch_chain_facts
    return [(use, *edge) for use in context.topology_snapshot.loops[loop].patch_chain_ids for edge in zip(
        chains[uses[use].chain_id].segments, uses[use].segment_side_face_ids, uses[use].segment_side_normals, strict=True)]


def _holes(
    context: PipelineContext,
) -> list[tuple[BoundaryLoopId, Vector3, list[tuple[PatchChainId, SourceEdgeId, Vector3 | None, bool]]]]:
    """The holes of the patches: the outline, the area it goes around, and its edges with the normal of the surface there and
    whether it lies across the hole. It goes along a window whose reveals are one patch with the wall. Beside a face without
    area there is no normal.

    On the surface an outer outline turns once with its walk, a hole once against it, both rims of a belt not at all, wherever
    the patch goes around a house: a hole turns half a round less than the widest outline, and than a rim.
    """
    facts, topology, (_, flat), holes = context.geometry_facts, context.topology_snapshot, _without_area(context), []
    corners = {(face, fan.source_vertex_id): pi - fan.interior_angle_sum
               for fan in facts.local_face_fan_facts.values() for face in fan.source_face_ids}
    for patch in topology.patches.values():
        edges = {loop: _around(context, loop) for loop in patch.loop_ids}
        turns = {loop: sum(corners.get((face, end), nan) / 2 for _, segment, face, _ in edges[loop]  # each corner from both edges
                           for end in (segment.start_source_vertex_id, segment.end_source_vertex_id)) for loop in edges}
        for loop, turn in turns.items():
            area = polyline_chord_area_vector(loop_points(context, topology.loops[loop]))
            if area and turn < max(0., *turns.values()) - pi:
                sides = [(use, segment.source_edge_id, None if segment.source_edge_id in flat else normal)
                         for use, segment, _, normal in edges[loop]]
                holes.append((loop, area, [(*side, bool(side[2]) and _through(side[2], area)[1] is False) for side in sides]))
    return holes


def _over(
    context: PipelineContext, to_scene: Sequence[Vector3], binding: BevelBinding,
) -> dict[tuple[PatchChainId, SourceEdgeId], tuple[DihedralKind | None, RunCornerKind | None, PatchChain, SourceEdgeId]]:
    """What a patch meets over each edge of a seam: (fold, lean, the use and the edge over there), over a bevel too."""
    facts, uses, over = context.geometry_facts, context.topology_snapshot.patch_chains, {}
    for *answer, seam, row in seam_corners(context, to_scene, binding):
        pair = uses[seam.first_patch_chain_id], uses[seam.second_patch_chain_id]
        for edge in (facts.chain_facts[seam.chain_id].segments[i].source_edge_id for i in row):
            over.update({(use.id, edge): (*answer, other, edge) for use, other in (pair, pair[::-1])})
    transitions = bevel_transitions(context, binding)
    for strip, turns in zip(transitions, bevel_turns(context, transitions)):
        for (turn, axis), *pair in zip(turns, strip.strip.rail_a, strip.strip.rail_b):
            answer = _answer(turn, 0., axis, to_scene)
            over.update({(a.opposite.id, a.edge_id): (*answer, b.opposite, b.edge_id) for a, b in (pair, pair[::-1])})
    return over


def reveals(
    context: PipelineContext, to_scene: Sequence[Vector3], binding: BevelBinding = NO_BEVELS, holes: Sequence[tuple] | None = None,
) -> tuple[tuple[Patch, ...], int, int, int]:
    """The patches an upright surface turns into at its holes over an outer corner, sharp or beveled; the number of the
    openings they stand in, one seen from both sides of the wall is one; of the holes without reveals, in a wall of two
    sheets the front of a window too; of the openings where the reveals are one patch with the wall, the niche or the room.

    A patch that closes the hole is no reveal: it looks straight back at one of its ends, as the wall behind in one patch with
    the reveals does, or more of it than the hole looks back, as of a room. Where all that is met at the hole ends only there
    and at one another, what looks out closes it too: a niche, a panel, the wall itself in a frame of its bevels. Where nothing
    goes into the wall, or over inner and flat corners alone, there is no opening.
    """
    facts, topology, rows = context.geometry_facts, context.topology_snapshot, _normals_to_scene(to_scene)
    over, (thin, flat) = _over(context, to_scene, binding), _without_area(context)
    free = {edge for edge, sides in selected_edge_incidence(
        context.source_snapshot, tuple(context.source_snapshot.faces)).items() if len(sides) == 1}
    bevels, found, walls, bare, joined = _beveled(binding), {}, [], [], []

    def closing(met, near, loop, area):
        """Those of the patches met at a hole that close it. near: all that stand at it, over any corner."""
        ends = {patch: [(over.get((use, segment.source_edge_id)), segment.source_edge_id not in flat and normal)
                        for ring in topology.patches[patch].loop_ids for use, segment, _, normal in _around(context, ring)
                        if (use, segment.source_edge_id) in over or segment.source_edge_id in free]
                for patch in met}  # a seam of the patch with itself is no end of it

        def is_here(end):  # a free edge is not; without a fold it is a border of a bevel, and the patch goes on
            return end is not None and (end[0] is None or end[2].loop_id == loop or end[2].patch_id in near)

        nowhere_else = all(is_here(end) for rows in ends.values() for end, _ in rows)
        for patch, rows in ends.items():
            fact = facts.patch_facts[patch]
            ends_back = any(normal and _through(normal, area) == (RunCornerKind.STRAIGHT, True) for _, normal in rows)
            back = sum(size * max(0., dot(side, area)) for (side, _), size in zip(fact.face_normals, fact.face_areas))
            if ends_back or back > dot(area, area) or nowhere_else and _through(fact.normal, area)[1] is False:
                yield patch

    def goes_in(patch, area):  # a panel, or a block in the wall, looks out with all of its faces
        return any(_through(side, area)[1] is not False for face, (side, _) in zip(
            topology.patches[patch].source_face_ids, facts.patch_facts[patch].face_normals) if face not in thin)

    for loop, area, edges in _holes(context) if holes is None else holes:
        wall, met, near, opening, goes_on = topology.loops[loop].patch_id, {}, set(), False, False
        aside = _lean(_turned(area, rows))[0] is RunCornerKind.RIGHT
        for use, edge, normal, across in (side for side in edges if side[2] and wall not in bevels):
            fold, _, other, _ = over.get((use, edge), (None, None, None, None))
            near.update((other.patch_id,) if other else ())
            if not across:  # the wall itself goes into the opening
                goes_on |= aside and (edge in free or fold is DihedralKind.CONCAVE)
            elif _lean(_turned(normal, rows))[0] is RunCornerKind.RIGHT:
                opening |= edge in free or bool(other) and fold not in (DihedralKind.COPLANAR, DihedralKind.CONCAVE)
                if fold is DihedralKind.CONVEX:
                    met[other.patch_id] = None
        closed = set(closing(met, near, loop, area))
        lining = [patch for patch in met if patch not in closed]
        found.update(dict.fromkeys(lining))
        if lining:
            walls.append((loop, area, frozenset(lining)))
        elif goes_on or opening and (not met or any(goes_in(patch, area) for patch in met)):
            (joined if met or goes_on else bare).append({wall, *met})
    openings = []  # the holes that share a reveal: one window from both sides of the wall, or several over one sill
    for hole in walls:
        same = [group for group in openings if any(hole[-1] & lining for *_, lining in group)]
        openings = [group for group in openings if group not in same] + [{hole}.union(*same)]
    return (tuple(topology.patches[patch] for patch in found),
            # The windows of a group: the most holes that look one way, the others are their other ends.
            sum(max(sum(_through(side, area)[1] is True for _, side, _ in group) for _, area, _ in group) for group in openings),
            *(sum(found.keys().isdisjoint(met) for met in part) for part in (bare, joined)))


def opening_edges(
    context: PipelineContext, to_scene: Sequence[Vector3], binding: BevelBinding = NO_BEVELS, unbound: PipelineContext | None = None,
) -> set[SourceEdgeId]:
    """The edges of the openings: around every hole in a surface, whichever way it looks, of the reveals in a wall, and of
    the bevels between them.

    unbound: the mesh without the borders laid around its bevels. No patch goes around an opening that one of them runs into,
    so a hole found there alone counts too where the wall looks straight out of it: not an outline over the bevels, nor a
    window read with them, whose reveals can be one patch there with the room.
    """
    holes = _holes(context)
    rims, readings = {edge for *_, edges in holes for _, edge, *_ in edges}, [(context, binding, holes)]
    if unbound:
        alone = [hole for hole in _holes(unbound) if not rims.issuperset(edge for _, edge, *_ in hole[-1])]
        readings.append((unbound, NO_BEVELS, [(loop, area, edges) for loop, area, edges in alone if any(
            normal and _through(normal, area) == (RunCornerKind.STRAIGHT, False) for _, _, normal, _ in edges)]))
    for mesh, bevels, holes in readings:
        topology, found = mesh.topology_snapshot, dict.fromkeys(patch.id for patch in reveals(mesh, to_scene, bevels, holes)[0])
        found.update({strip.patch.id: None for strip in bevels.strips for side in (*strip.rail_a, *strip.rail_b)
                      if side.opposite and side.opposite.patch_id in found})
        rims.update(edge for *_, edges in holes for _, edge, *_ in edges)
        rims.update(*(topology.chains[topology.patch_chains[use].chain_id].source_edge_ids
                      for patch in found for loop in topology.patches[patch].loop_ids for use in topology.loops[loop].patch_chain_ids))
    return rims


def patch_corners(
    context: PipelineContext, to_scene: Sequence[Vector3], binding: BevelBinding = NO_BEVELS,
) -> dict[PatchId, set[tuple]]:
    """The kinds of corners each patch has, over a bevel too: a patch like another one has all the kinds of it. A kind is
    (fold, lean, this side, the side over there), a side is where the surface looks there and whether an opening is there.
    """
    facts, uses, rows, found = context.geometry_facts, context.topology_snapshot.patch_chains, _normals_to_scene(to_scene), {}
    rims = {(use, edge) for *_, edges in _holes(context) for use, edge, *_ in edges}
    sides = {(use.id, segment.source_edge_id): (normal and _lean(_turned(normal, rows)), (use.id, segment.source_edge_id) in rims)
             for use in uses.values() for segment, normal in zip(
                 facts.chain_facts[use.chain_id].segments, facts.patch_chain_facts[use.id].segment_side_normals, strict=True)}
    for (use, edge), (fold, lean, other, there) in _over(context, to_scene, binding).items():
        if fold in (DihedralKind.CONVEX, DihedralKind.CONCAVE):
            found.setdefault(uses[use].patch_id, set()).add((fold, lean, sides[use, edge], sides[other.id, there]))
    return found
