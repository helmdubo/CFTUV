"""
Layer: 4 - Features

Rules:
- Build the FeatureSnapshot from Layers 1-3 read-only; never write Layer 3
  (G0 DD-25) and never import Layer 5.
- One rule per feature kind, as plain functions: candidate rule, resolver,
  constraint. A second feature kind is a second set of functions.
- Every pattern match is a candidate (DD-15); the resolver accepts or
  suppresses with a reason, and suppressed instances are retained (DD-20).
- Structure only: no world axes, no H/V, no surface-role vocabulary.
- The bevel kinds and the ladder constraint live in bevels.py; this module
  holds the strip feature and assembles the FeatureSnapshot.
"""

from __future__ import annotations

from itertools import pairwise
from math import cos, pi

from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import SurfaceModel
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot
from scaffold_core.layer_2_geometry.measures import length, scale, subtract
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RelationSnapshot, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import structural_match, uncertain_count, uncertain_near
from scaffold_core.layer_4_features.bevels import bevel_instances, ladder_constraints
from scaffold_core.layer_4_features.transitions import frame_transitions
from scaffold_core.layer_4_features.model import (
    FeatureCandidate,
    FeatureConstraint,
    FeatureConstraintKind,
    FeatureInstance,
    FeatureInstanceStatus,
    FeatureKind,
    FeatureOptions,
    FeatureSnapshot,
    FeatureSuppressionReason,
    StripSection,
    StripSide,
)

STRIP_SIDE_COUNT = 4
# Opposite sides whose 3D lengths differ by more than this share of the
# longer one need straightening.
STRIP_LENGTH_MISMATCH = 0.01
STRIP_OPPOSITE_PAIRS = ((0, 2), (1, 3))


def build_feature_snapshot(
    topology: SurfaceModel,
    geometry: GeometryFactSnapshot,
    relations: RelationSnapshot,
    options: FeatureOptions = FeatureOptions(),
    source: SourceMeshSnapshot | None = None,
    bound_bevel_roles=(),
) -> FeatureSnapshot:
    """Run every feature rule, then resolve and constrain its candidates.

    The bevel rule runs always: it emits records. With the option
    straighten_bevel_strips each marked bevel strip with a usable reading
    whose rails are not both straight on its surface emits a STRAIGHT_LADDER
    constraint; a strip candidate on such a patch
    then emits no STRAIGHT_STRIP and is suppressed as laid from its bevel
    ladder. The bevel rule needs the Layer 0 source faces (marks and
    incidence): without source (the default) bevels is empty. Pass 2 always
    passes it.
    """

    bevels, bevel_diagnostics = bevel_instances(topology, relations, source, bound_bevel_roles)
    junctions = {b.patch_id for b in bevels if b.kind is FeatureKind.BEVEL_JUNCTION
                 and b.status is FeatureInstanceStatus.ACCEPTED}
    contact_marks = []
    candidates = strip_candidates(topology, geometry, relations, junctions, source=source, contact_marks=contact_marks)
    straight_sides = {frozenset(side.patch_chain_ids) for c in candidates for side in c.sides
                      if len(side.sections) > 1 and side.is_surface_line}
    ladders, ladder_diagnostics = ladder_constraints(bevels, relations, geometry, options, straight_sides)
    laid_by_ladder = {constraint.patch_id for constraint in ladders}
    instances = tuple(
        _laid_as_bevel_strip(instance) if instance.patch_id in laid_by_ladder else instance
        for instance in (resolve_strip(candidate, options) for candidate in candidates)
    )
    candidate_by_id = {candidate.id: candidate for candidate in candidates}
    constraints = tuple(
        strip_constraint(instance, candidate_by_id[instance.candidate_id])
        for instance in instances
        if instance.status is FeatureInstanceStatus.ACCEPTED
    ) + ladders
    transitions, transfer_notes = frame_transitions(topology, geometry, relations, source, bevels)
    return FeatureSnapshot(
        options=options,
        candidates=candidates,
        instances=instances,
        constraints=constraints,
        bevels=bevels,
        diagnostics=bevel_diagnostics + ladder_diagnostics + transfer_notes
        + uncertain_count("STRIP_STRAIGHT_CONTACT", contact_marks),
        transitions=transitions,
    )


def _laid_as_bevel_strip(instance: FeatureInstance) -> FeatureInstance:
    """A strip the strip rule would accept on a patch its bevel ladder lays: the ladder takes it."""

    if instance.status is not FeatureInstanceStatus.ACCEPTED:
        return instance
    return FeatureInstance(
        id=instance.id,
        candidate_id=instance.candidate_id,
        kind=instance.kind,
        patch_id=instance.patch_id,
        status=FeatureInstanceStatus.SUPPRESSED,
        suppression_reason=FeatureSuppressionReason.LAID_AS_BEVEL_STRIP,
    )


# ---------------------------------------------------------------- STRIP rule


def strip_candidates(
    topology: SurfaceModel,
    geometry: GeometryFactSnapshot,
    relations: RelationSnapshot,
    junctions=frozenset(),
    *, source: SourceMeshSnapshot | None = None,
    contact_marks: list | None = None,
) -> tuple[FeatureCandidate, ...]:
    """Keep four-use matches, including returns. A split side needs a complete ladder and a straight T contact.

    contact_marks, when given, collects (use, rule C mark) of every straight contact decided.
    """
    contact_marks = [] if contact_marks is None else contact_marks

    pieces_by_use: dict[str, list] = {}
    for piece in relations.patch_chain_shape_relations:
        pieces_by_use.setdefault(str(piece.patch_chain_id), []).append(piece)
    ladders = {l.patch_id: l.readings for l in relations.patch_quad_ladder_relations}
    opposite = {}
    for adj in relations.patch_adjacencies.values():
        a, b = adj.first_patch_chain_id, adj.second_patch_chain_id
        opposite[a], opposite[b] = topology.patch_chains[b], topology.patch_chains[a]
    continuations = {frozenset((c.first_patch_chain_id, c.second_patch_chain_id))
                     for family in relations.connected_direction_families for c in family.crossing_records
                     if c.kind == "IN_PATCH_GEODESIC"}
    fans = {(f.patch_id, f.vertex_id): f for f in geometry.local_face_fan_facts.values()}
    # Both rays of a surface fan point outwards. A positive projection
    # means that the walk turns back, unlike successive facets of an arc.
    backtracks = {frozenset((c.first_directional_evidence_id, c.second_directional_evidence_id))
                  for c in relations.run_corner_relations
                  if c.kind is RunCornerKind.OTHER and cos(c.interior_angle_sum) > 0}
    candidates = []
    for patch_id in sorted(topology.patches, key=str):
        patch = topology.patches[patch_id]
        if len(patch.loop_ids) != 1:
            continue
        loop = topology.loops[patch.loop_ids[0]]
        if len(loop.patch_chain_ids) < STRIP_SIDE_COUNT:
            continue
        uses = sorted(
            (topology.patch_chains[pc_id] for pc_id in loop.patch_chain_ids),
            key=lambda pc: pc.position_in_loop,
        )
        groups = [(pc,) for pc in uses]
        boundary_returns = ()
        if len(groups) > STRIP_SIDE_COUNT:
            groups = _ladder_sides(uses, ladders.get(patch_id, ()))
            if not groups:
                continue
        else:
            boundary_returns = tuple(
                use.id for use in uses
                if _has_boundary_return(relations.patch_chain_spans.get(use.id, ()), backtracks)
            )
        sides = []
        for group in groups:
            pc = group[0]
            facts = geometry.chain_facts[pc.chain_id]
            sections = []
            station = 0.
            line = True
            for use in group:
                peer = opposite.get(use.id)
                pieces = pieces_by_use.get(str(use.id), ())
                edges = topology.chains[use.chain_id].source_edge_ids[::use.orientation_sign]
                line &= len(pieces) == 1 and pieces[0].kind is PatchChainShapeKind.SURFACE_LINE
                end = station + geometry.chain_facts[use.chain_id].length
                sections.append(StripSection(use.id, use.chain_id, edges, peer.id if peer else None,
                                             peer.patch_id if peer else None, station, end))
                station = end
            if len(group) > 1 and (not line or not _straight_contacts(
                    group, opposite, fans, continuations, geometry, junctions, contact_marks)):
                break
            sides.append(
                StripSide(
                    patch_chain_id=pc.id,
                    chain_id=pc.chain_id,
                    position_in_loop=pc.position_in_loop,
                    length=station,
                    is_surface_line=line,
                    chord_area_vector=_use_chord_area_vector(facts, pc) if len(group) == 1 else None,
                    sections=tuple(sections),
                    contains_triangle=_contains_triangle(group, geometry, source),
                )
            )
        if len(sides) != STRIP_SIDE_COUNT:
            continue
        candidates.append(
            FeatureCandidate(
                id=f"feature_candidate:strip:{patch_id}",
                kind=FeatureKind.STRIP,
                patch_id=patch_id,
                loop_id=loop.id,
                sides=tuple(sides),
                boundary_return_patch_chain_ids=boundary_returns,
            )
        )
    return tuple(candidates)


def _contains_triangle(group, geometry, source):
    # Only inspect polygons on this use. The opposite side may stay curved.
    if source is None:
        return False
    vertices = {v for use in group for v in geometry.chain_facts[use.chain_id].source_vertex_run}
    if len(vertices) < 3:
        return False
    faces = {fid for use in group for fid in geometry.patch_chain_facts[use.id].segment_side_face_ids
             if fid is not None}
    return any(vertices.issuperset(tri) for fid in faces for tri in source.faces[fid].triangles)


def _has_boundary_return(spans, backtracks):
    """Only internal turns add sides. The last turn leads to the next use."""
    for first, second in pairwise(spans):
        if not first.one_sided:
            continue
        if first.turn_after is RunCornerKind.RIGHT:
            return True
        if first.turn_after is RunCornerKind.OTHER:
            pair = frozenset((first.directional_evidence_ids[-1], second.directional_evidence_ids[0]))
            if pair in backtracks:
                return True
    return False


def _ladder_sides(uses, readings):
    """Swapping the two readings may swap rails and ends, never the four boundaries."""
    partitions = {
        frozenset(map(frozenset, (r.rail_a_patch_chain_ids, r.rail_b_patch_chain_ids,
                                  r.end_a_patch_chain_ids, r.end_b_patch_chain_ids)))
        for r in readings if not r.is_closed and not r.shared_patch_chain_ids
    }
    if len(partitions) != 1:
        return ()
    parts, = partitions
    by_id = {u: part for part in parts for u in part}
    if len(parts) != 4 or set(by_id) != {u.id for u in uses}:
        return ()
    starts = [i for i, u in enumerate(uses) if by_id[u.id] != by_id[uses[i - 1].id]]
    if len(starts) != 4:
        return ()
    return tuple((uses + uses)[i:j] for i, j in zip(starts, starts[1:] + [starts[0] + len(uses)]))


def _straight_contacts(group, opposite, fans, continuations, geometry, junctions, contact_marks):
    """Rule C: each contact is straight on the surface and in space within the tolerance; the error only marks."""
    for a, b in zip(group, group[1:]):
        x, y = opposite.get(a.id), opposite.get(b.id)
        fan = fans.get((a.patch_id, b.start_vertex_id))
        if (not x or not y or x.patch_id == y.patch_id or {x.patch_id, y.patch_id} & junctions
                or a.orientation_sign == x.orientation_sign or b.orientation_sign == y.orientation_sign
                or a.end_vertex_id != b.start_vertex_id or frozenset((a.id, b.id)) not in continuations
                or not fan):
            return False
        surface = abs(fan.interior_angle_sum - pi), fan.angle_error_radians
        contact_marks.append((a.id, uncertain_near(*surface)))
        if not structural_match(*surface):
            return False
        # A fold can be straight intrinsically and still turn in space.
        left = geometry.chain_facts[a.chain_id].segments[-1 if a.orientation_sign > 0 else 0]
        right = geometry.chain_facts[b.chain_id].segments[0 if b.orientation_sign > 0 else -1]
        delta = subtract(scale(left.direction, a.orientation_sign), scale(right.direction, b.orientation_sign))
        space = length(delta), left.direction_error + right.direction_error
        contact_marks.append((a.id, uncertain_near(*space)))
        if not structural_match(*space):
            return False
    return True


def _use_chord_area_vector(facts, pc) -> tuple[float, float, float] | None:
    """The Layer 2 chord area vector of the use's Chain, as the use walks its loop; None when it has none.

    Layer 2 measures it along the Chain's stored vertex run, which it walks
    from the Chain's start vertex; a reversed use walks it backwards, which
    flips the vector.
    """

    if facts.chord_area_vector is None:
        return None
    walk = float(pc.orientation_sign)
    return tuple(walk * component for component in facts.chord_area_vector)


def strip_needs_straightening(candidate: FeatureCandidate) -> bool:
    """Some side is not one surface line, or opposite sides differ in length."""

    sides = candidate.sides
    if any(not side.is_surface_line for side in sides):
        return True
    for first, second in STRIP_OPPOSITE_PAIRS:
        longer = max(sides[first].length, sides[second].length)
        if longer > 0.0 and abs(sides[first].length - sides[second].length) > STRIP_LENGTH_MISMATCH * longer:
            return True
    return False


def strip_long_pairs(candidate: FeatureCandidate) -> tuple[tuple[int, int], ...]:
    """The opposite pair with the larger summed 3D length; both pairs on an exact tie."""

    sides = candidate.sides
    sums = [sides[first].length + sides[second].length for first, second in STRIP_OPPOSITE_PAIRS]
    if sums[0] == sums[1]:
        return STRIP_OPPOSITE_PAIRS
    return (STRIP_OPPOSITE_PAIRS[0],) if sums[0] > sums[1] else (STRIP_OPPOSITE_PAIRS[1],)


def strip_long_sides_curved(candidate: FeatureCandidate) -> bool:
    """Both uses of the long opposite pair are not one surface line (curved, cornered or unresolved).

    A patch that develops without distortion has straight long sides on its
    own surface however it bends in 3D, so it is not a strip.
    """

    sides = candidate.sides
    return any(
        not sides[first].is_surface_line and not sides[second].is_surface_line
        for first, second in strip_long_pairs(candidate)
    )


def strip_is_rail_pair(candidate: FeatureCandidate, pair: tuple[int, int]) -> bool:
    """Both uses curved on the surface and, walked along the loop, bowing opposite ways.

    Each side carries the Layer 2 area vector of its Chain closed by its
    chord, oriented as the use walks the loop. Opposite sides of a loop are
    walked in opposite directions, so two sides that bow the same way in
    space have opposite vectors; mirrored sides, such as the two profiles of
    a flat wall, have the same one. A side whose area is zero within
    rounding (straight, or bows that cancel exactly) has no vector and is no
    rail. There is no floor on the bow and no bound on how alike the two
    sides are: no case on the captures and buildings needs one.
    Limits: a wrong reading is possible only where the bow of a side is
    below its noise. An inflected (S-shaped) side is read by its net bow.
    A return on an open boundary invalidates the four-side reading,
    including a return at either end of the proposed strip.
    """

    if candidate.boundary_return_patch_chain_ids:
        return False
    first, second = (candidate.sides[index] for index in pair)
    if first.is_surface_line or second.is_surface_line:
        return False
    if first.chord_area_vector is None or second.chord_area_vector is None:
        return False
    return sum(a * b for a, b in zip(first.chord_area_vector, second.chord_area_vector)) < 0.0


def strip_rail_pair(candidate: FeatureCandidate) -> int | None:
    """Index into STRIP_OPPOSITE_PAIRS of the pair that holds the rails, or None.

    A single rail pair holds the rails whatever its length; when both are
    rail pairs the longer one does (pair 0 on an exact tie of the summed
    lengths, as Layer 5 has always taken it).
    """

    rail_pairs = [index for index, pair in enumerate(STRIP_OPPOSITE_PAIRS) if strip_is_rail_pair(candidate, pair)]
    if len(rail_pairs) != 2:
        return rail_pairs[0] if rail_pairs else None
    sides = candidate.sides
    sums = [sides[first].length + sides[second].length for first, second in STRIP_OPPOSITE_PAIRS]
    return 1 if sums[1] > sums[0] else 0


def resolve_strip(candidate: FeatureCandidate, options: FeatureOptions) -> FeatureInstance:
    """ACCEPTED only with the option on, long sides curved on the surface and a rail pair.

    Grade the four-side reading and shape before the option, so "option
    off" marks exactly the candidates the option would accept.
    """

    if candidate.boundary_return_patch_chain_ids:
        reason = FeatureSuppressionReason.BOUNDARY_RETURN
    elif not strip_needs_straightening(candidate):
        reason = FeatureSuppressionReason.ALREADY_RECTANGLE
    elif not strip_long_sides_curved(candidate):
        reason = FeatureSuppressionReason.LONG_SIDES_STRAIGHT
    elif (pair := strip_rail_pair(candidate)) is None:
        reason = FeatureSuppressionReason.NO_RAIL_PAIR
    elif any(candidate.sides[i].contains_triangle for i in STRIP_OPPOSITE_PAIRS[pair]):
        reason = FeatureSuppressionReason.RAIL_TRIANGLE
    elif not options.straighten_strips:
        reason = FeatureSuppressionReason.OPTION_OFF
    else:
        reason = None
    return FeatureInstance(
        id=f"feature_instance:strip:{candidate.patch_id}",
        candidate_id=candidate.id,
        kind=FeatureKind.STRIP,
        patch_id=candidate.patch_id,
        status=FeatureInstanceStatus.ACCEPTED if reason is None else FeatureInstanceStatus.SUPPRESSED,
        suppression_reason=reason,
    )


def strip_constraint(instance: FeatureInstance, candidate: FeatureCandidate) -> FeatureConstraint:
    """Four loop sides, the mean length of each opposite pair, the rails and the free ends.

    An end that is one surface line is laid straight; one that is not is
    free: only its end points are laid, as the rails' ends.
    """

    sides = candidate.sides
    rail_pair = strip_rail_pair(candidate)
    return FeatureConstraint(
        id=f"feature_constraint:straight_strip:{candidate.patch_id}",
        kind=FeatureConstraintKind.STRAIGHT_STRIP,
        instance_id=instance.id,
        patch_id=candidate.patch_id,
        patch_chain_ids=tuple(pc for side in sides for pc in side.patch_chain_ids),
        side_patch_chain_ids=(tuple(side.patch_chain_ids for side in sides)
                              if any(len(s.sections) > 1 for s in sides) else ()),
        target_lengths=tuple(
            (sides[first].length + sides[second].length) / 2.0 for first, second in STRIP_OPPOSITE_PAIRS
        ),
        rail_pair=rail_pair,
        free_end_patch_chain_ids=tuple(
            sides[index].patch_chain_id
            for index in STRIP_OPPOSITE_PAIRS[1 - rail_pair]
            if not sides[index].is_surface_line
        ),
    )
