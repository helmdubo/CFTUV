"""
Layer: user filters - build

Rules:
- The over filter (plan Slice AH): with a user world vertical, a patch is
  HORIZONTAL when its Layer 2 patch normal lies within the user angle of +up
  or -up, else VERTICAL. A bevel patch confirmed by the mark (Layer 4
  BevelInstance, ACCEPTED, SOURCE_MARK) takes its class by rule: a strip is
  HORIZONTAL when a rail neighbour that is not a bevel patch is HORIZONTAL
  (a strip without such a rail neighbour, e.g. triangulated with no rails or
  with only bevel patches on its rails, reads every adjacent patch that is
  not a bevel the same way, and only without those its own normal); a
  junction takes the majority class of the strips it joins (a tie is
  HORIZONTAL, like a strip beside a horizontal surface).
- A patch whose face area vectors cancel (DEGENERATE_NORMAL_RATIO: the
  Layer 2 area_vector_length relative to the Layer 2 area) has no usable
  normal and is classed VERTICAL with a diagnostic.
- world_up is a direction in the mesh's own space (Layer 0 vertex positions).
- Output: one SeamDirective per Chain shared by two different patches where
  the filter has something to say: SPLIT when their classes differ and
  walls_apart is on, JOIN when they agree and one of them is a bevel patch
  by mark. A single hinge that would exchange or invert two wall axes stays
  cut. Every other seam is left to the structure.
- cut_inner_corners: before these rules, a SPLIT by the user's word on every
  upright inner corner of two walls. An accepted bevel of any source is no
  wall; between two walls one whole rail of it is cut, the rail whose Chain
  comes first in Layer 1. A joint that climbs at the user angle within tau
  is a tie and is not cut.
- An inclination within tau of the user angle is a tie: face normals and
  independent neighbours decide it, and a conflict cannot create a seam
  directive. The rounding of a normal decides nothing (rule C).
- The user's word on single edges (DD-57), with or without a world_up: one
  LineDirective per use of a Chain with marked edges, and the marked edges
  only. Of two uses with exactly one VERTICAL patch the wall is meant. With a
  world_up it names the runs of the patch that are parallel to it.
- The user's word on faces, with or without a world_up: a seam between patches
  of two groups is a SPLIT by the user over any directive above, as a stage of
  its own. A patch with faces of several groups is of the one with the largest
  area, of equal ones of the first in the mesh. The contact of two bevel roles
  is not cut. Both are named.
- Reads Layers 1-4 and the user's marks of Layer 0 read-only, never imports Layer 5.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import replace
from math import acos, cos, degrees, fsum, radians

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_0_source.marks import SourceMarkKind
from scaffold_core.layer_2_geometry.measures import EPSILON, cross, dot, length, normalize, vertex_vector
from scaffold_core.layer_3_relations.model import DihedralKind
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.layer_3_relations.roundoff import is_parallel, relative_match, structural_match, uncertain_near
from scaffold_core.layer_4_features.model import (
    BevelCornerKind,
    BevelEvidenceSource,
    FeatureInstanceStatus,
    FeatureKind,
)
from scaffold_core.user_filters.model import (
    RULE_BEVEL_WITH_ITS_SURFACES,
    RULE_PREFER_HORIZONTAL,
    RULE_USER_CUT,
    RULE_VERTICAL_APART_FROM_HORIZONTAL,
    RULE_WALL_FRAME,
    FilterOptions,
    FilterSnapshot,
    LineDirective,
    PatchClass,
    PatchClassRecord,
    PatchClassRule,
    SeamDirective,
    SeamDirectiveKind,
)


def _wall_axes_conflict(adjacency, topology, geometry, up, limit):
    """Compare wall horizontals in the same unfolded hinge coordinates.

    One edge carries no internal station for the angle-defect test. A
    return across a moulding can therefore rotate an entire wall group.
    Require a unique better match to a swapped or reversed frame.
    """
    hinges = getattr(adjacency, "segment_dihedrals", ())
    if not hinges:
        return False
    # Contacts between perforated shells may be sills. Wall belts own
    # those bridges, including the decision about where to open the ring.
    if all(len(topology.patches[p].loop_ids) > 1 for p in (adjacency.first_patch_id, adjacency.second_patch_id)):
        return False
    return all(_swaps_wall_axes(adjacency, h, geometry, up, limit) for h in hinges)


def _same_inclination(first, second):
    """Two inclinations in degrees agree within tau."""
    return structural_match(abs(radians(first - second)), 0.)


def _swaps_wall_axes(adjacency, hinge, geometry, up, limit):
    # A wall with a horizontal return exposes a different local frame
    # at that lip. Ordinary wall-wall and roof ridges keep their policy.
    if hinge.first_normal is None or hinge.second_normal is None:
        return False
    lip = min(_inclination(n, up) for n in (hinge.first_normal, hinge.second_normal))
    if lip >= limit or _same_inclination(lip, limit):
        return False
    axes = []
    for patch, normal in ((adjacency.first_patch_id, hinge.first_normal),
                          (adjacency.second_patch_id, hinge.second_normal)):
        level = cross(up, geometry.patch_facts[patch].normal)
        axes.append((dot(level, hinge.axis), dot(cross(normal, level), hinge.axis)))
    (x, y), (u, v) = axes
    return x * u + y * v + EPSILON < abs(x * v - y * u)


def _preferred_class(classes):
    if PatchClass.HORIZONTAL in classes:
        return PatchClass.HORIZONTAL
    return PatchClass.UNRESOLVED if PatchClass.UNRESOLVED in classes else PatchClass.VERTICAL


def rail_preferences(patch, supports, classes, walls_apart):
    """Apply the marked-strip preference to the two complete bound rail sides. Without walls_apart both are joined."""
    if any(p not in classes for owners in supports for p in owners):
        raise ValueError(f"BEVEL_JOIN_OWNER {patch}")
    if not walls_apart:
        return (True, True), RULE_BEVEL_WITH_ITS_SURFACES
    votes = [{classes[p] for p in owners} for owners in supports]
    if any(len(v) != 1 for v in votes):
        raise ValueError(f"BEVEL_JOIN_INCOMPATIBLE_SIDE {patch}")
    owner = _preferred_class(set.union(*votes))
    rule = RULE_BEVEL_WITH_ITS_SURFACES if votes[0] == votes[1] else RULE_PREFER_HORIZONTAL
    return tuple(owner in side for side in votes), rule


def rib_preference(filters, facts, owner):
    """Alignment along the whole rib. Treat near-parallel supports as peers."""
    if not filters or (up := filters.options.world_up) is None:
        return 1.
    score = abs(dot(facts.chord_direction, normalize(up))) * facts.straightness
    return 1. if score >= cos(radians(.1)) else score


def build_filter_snapshot(topology, geometry, relations, features, options: FilterOptions) -> FilterSnapshot:
    """Patch classes and seam directives against the given up axis; without one only a named diagnostic."""

    diagnostics: list[Diagnostic] = []
    if options.world_up is None:
        # The shape of a mesh does not say which side is up (LAT-8): nothing is classed, and the reason is named.
        diagnostics.append(Diagnostic(code="FILTER_AXIS_AMBIGUOUS", severity=DiagnosticSeverity.INFO,
                                      message="No up axis was given: no patch class and no seam directive",
                                      source="user_filters.build_filter_snapshot"))
        return FilterSnapshot(options=options, diagnostics=tuple(diagnostics))
    up = normalize(tuple(float(value) for value in options.world_up))
    if length(up) <= EPSILON:
        raise ValueError("FilterOptions.world_up must not be the zero vector")
    strips, junctions = _bevels_by_mark(features)
    bevel_ids = set(strips) | set(junctions)
    angle_by_patch = {
        str(patch_id): _angle_to_up(geometry, patch_id, up) for patch_id in topology.patches
    }
    limit = options.horizontal_angle_degrees
    # At 0 and 90 degrees one class is empty: there is no boundary to lie on.
    tied = {p for p, a in angle_by_patch.items()
            if a is not None and 0.0 < limit < 90.0 and _same_inclination(a, limit)}
    neighbours = {p: set() for p in tied}
    links = {p: set() for p in tied}
    for seam in relations.patch_adjacencies.values():
        a, b = str(seam.first_patch_id), str(seam.second_patch_id)
        for p, q in ((a, b), (b, a)):
            if p not in tied or q in bevel_ids or angle_by_patch.get(q) is None:
                continue
            if q not in tied:
                neighbours[p].add(q)
            elif (p not in bevel_ids and seam.dihedral_kind is DihedralKind.COPLANAR
                  and seam.dihedral_status == "LOCAL"):
                links[p].add(q)

    # Subdividing a planar patch must not give its halves incompatible
    # classes. Pool independent evidence only along proved coplanar seams.
    support = {}
    for seed in sorted(tied):
        if seed in support:
            continue
        group, stack = {seed}, [seed]
        while stack:
            more = links[stack.pop()] - group
            group.update(more)
            stack.extend(more)
        peers = tuple(sorted({q for p in group for q in neighbours[p]}))
        votes = {angle_by_patch[p] <= limit for p in peers}
        normals = [item for p in group for item in geometry.patch_facts[p].face_normals]
        faces = [_inclination(n, up) for n, _ in normals if length(n) > EPSILON]
        votes.update(a <= limit for a in faces if not _same_inclination(a, limit))
        spread = (min(faces), max(faces)) if faces else None
        vote = next(iter(votes)) if len(votes) == 1 and len(faces) == len(normals) else None
        for p in group:
            support[p] = peers, vote, spread

    def by_normal(patch_id: str) -> PatchClassRecord:
        angle = angle_by_patch[patch_id]
        bevel = patch_id in bevel_ids
        if angle is None:
            diagnostics.append(_diagnostic(
                "FILTER_PATCH_NORMAL_DEGENERATE",
                f"patch normal is degenerate, classed VERTICAL: {patch_id}",
                patch_id,
            ))
            return PatchClassRecord(patch_id, PatchClass.VERTICAL, PatchClassRule.BY_NORMAL, None, bevel)
        mark = uncertain_near(abs(radians(angle - limit)), geometry.patch_facts[patch_id].normal_error_radians)
        if patch_id not in tied:
            kind = PatchClass.HORIZONTAL if angle <= limit else PatchClass.VERTICAL
            return PatchClassRecord(patch_id, kind, PatchClassRule.BY_NORMAL, angle, bevel, uncertain=mark)

        peers, vote, spread = support[patch_id]
        rule = PatchClassRule.BY_LOCAL_SUPPORT
        if vote is None:
            kind, rule = PatchClass.UNRESOLVED, PatchClassRule.UNRESOLVED
            diagnostics.append(_diagnostic(
                "FILTER_PATCH_CLASS_UNRESOLVED",
                f"inclination at the class boundary without compatible support: {patch_id}", patch_id,
            ))
        else:
            kind = PatchClass.HORIZONTAL if vote else PatchClass.VERTICAL
        return PatchClassRecord(patch_id, kind, rule, angle, bevel, spread, peers, mark)

    records: dict[str, PatchClassRecord] = {}
    for patch_id in sorted(angle_by_patch):
        if patch_id not in bevel_ids:
            records[patch_id] = by_normal(patch_id)
    for patch_id in sorted(strips.keys() & angle_by_patch.keys()):
        bevel = strips[patch_id]
        surfaces = {
            str(neighbour)
            for neighbour in bevel.rail_a_neighbour_patch_ids + bevel.rail_b_neighbour_patch_ids
            if str(neighbour) in records and str(neighbour) not in bevel_ids
        }
        rule = PatchClassRule.BEVEL_STRIP_BY_RAIL_NEIGHBOURS
        if not surfaces:  # no rail neighbour that is not a bevel: every adjacent patch that is not a bevel
            surfaces = (_adjacent_patch_ids(relations, patch_id) - bevel_ids) & set(records)
            rule = PatchClassRule.BEVEL_STRIP_BY_ADJACENT_PATCHES
        if surfaces:
            classes = {records[s].patch_class for s in surfaces}
            kind = _preferred_class(classes)
            records[patch_id] = PatchClassRecord(
                patch_id=bevel.patch_id,
                patch_class=kind,
                rule=rule,
                angle_degrees=angle_by_patch.get(patch_id),
                is_bevel=True,
                supporting_patch_ids=tuple(sorted(surfaces)),
            )
        else:
            diagnostics.append(_diagnostic(
                "FILTER_BEVEL_STRIP_WITHOUT_SURFACE",
                f"bevel strip has no rail or adjacent patch that is not a bevel, classed by its normal: {patch_id}",
                patch_id,
            ))
            records[patch_id] = by_normal(patch_id)
    for patch_id in sorted(junctions.keys() & angle_by_patch.keys()):
        bevel = junctions[patch_id]
        joined = {str(contact.strip_patch_id) for contact in bevel.joined_strips} & set(strips)
        horizontal = sum(1 for s in joined if records[s].patch_class is PatchClass.HORIZONTAL)
        vertical = sum(1 for s in joined if records[s].patch_class is PatchClass.VERTICAL)
        if joined:
            kind = (PatchClass.HORIZONTAL if 2 * horizontal >= len(joined)
                    else PatchClass.VERTICAL if 2 * vertical > len(joined) else PatchClass.UNRESOLVED)
            records[patch_id] = PatchClassRecord(
                patch_id=bevel.patch_id,
                patch_class=kind,
                rule=PatchClassRule.BEVEL_JUNCTION_BY_STRIPS,
                angle_degrees=angle_by_patch.get(patch_id),
                is_bevel=True,
                supporting_patch_ids=tuple(sorted(joined)),
            )
            if 2 * horizontal == len(joined) and horizontal == vertical:
                diagnostics.append(_diagnostic(
                    "FILTER_BEVEL_JUNCTION_TIE",
                    f"bevel junction joins as many horizontal as vertical strips, classed HORIZONTAL: {patch_id}",
                    patch_id,
                    severity=DiagnosticSeverity.INFO,
                ))
        else:
            diagnostics.append(_diagnostic(
                "FILTER_BEVEL_JUNCTION_WITHOUT_STRIP",
                f"bevel junction joins no bevel strip, classed by its normal: {patch_id}",
                patch_id,
            ))
            records[patch_id] = by_normal(patch_id)

    corners = (_inner_corners(topology, geometry, relations, features, records, up, limit)
               if options.cut_inner_corners else ())
    directives: list[SeamDirective] = []
    for adjacency in sorted(relations.patch_adjacencies.values(), key=lambda item: str(item.id)):
        first, second = str(adjacency.first_patch_id), str(adjacency.second_patch_id)
        if first == second or first not in records or second not in records:
            continue
        if adjacency.chain_id in corners:
            kind, rule = SeamDirectiveKind.SPLIT, RULE_USER_CUT
        elif PatchClass.UNRESOLVED in (records[first].patch_class, records[second].patch_class):
            continue
        elif records[first].patch_class is not records[second].patch_class:
            if not options.walls_apart:
                continue
            kind, rule = SeamDirectiveKind.SPLIT, RULE_VERTICAL_APART_FROM_HORIZONTAL
        elif first in bevel_ids or second in bevel_ids:
            kind, rule = SeamDirectiveKind.JOIN, RULE_BEVEL_WITH_ITS_SURFACES
        elif (records[first].patch_class is PatchClass.VERTICAL
              and _wall_axes_conflict(adjacency, topology, geometry, up, limit)):
            kind, rule = SeamDirectiveKind.SPLIT, RULE_WALL_FRAME
        else:
            continue
        directives.append(SeamDirective(
            chain_id=adjacency.chain_id,
            first_patch_id=adjacency.first_patch_id,
            second_patch_id=adjacency.second_patch_id,
            kind=kind,
            rule=rule,
        ))
    return FilterSnapshot(
        options=options,
        patch_classes=tuple(records[patch_id] for patch_id in sorted(records)),
        directives=tuple(directives),
        diagnostics=tuple(diagnostics),
    )


def with_line_directives(filters: FilterSnapshot, source, topology, relations) -> FilterSnapshot:
    """The marked edges of every Chain and the side they are meant on. A marked edge on no Chain is named.
    An edge without length has no direction, no run holds it, and it is asked nothing."""

    marked = dict.fromkeys(m.target_id for m in source.marks if m.kind is SourceMarkKind.STRAIGHT and m.value
                           and any(normalize(vertex_vector(source.vertices, *source.edges[m.target_id].vertex_ids))))
    walls = {r.patch_id for r in filters.patch_classes if r.patch_class is PatchClass.VERTICAL}
    lines, on_chains, up = [], set(), filters.options.world_up
    runs = relations.patch_chain_directional_evidence if up else ()
    for chain_id, sides in build_chain_patch_chain_incidence_index(topology).items():
        edges = tuple(e for e in topology.chains[chain_id].source_edge_ids if e in marked)
        on_chains.update(edges)
        wall = [use for use in sides if use.patch_id in walls]
        if len(sides) == 2 and wall:
            sides = wall
        lines += [LineDirective(use.id, edges, tuple(e.id for e in runs if e.patch_id == use.patch_id and is_parallel(e.direction, up)))
                  for use in sides if edges]
    notes = filters.diagnostics
    if inner := tuple(e for e in marked if e not in on_chains):
        notes += (Diagnostic("LINE_INNER_EDGE", DiagnosticSeverity.WARNING, "Edges called straight lie on no Chain",
                             "user_filters.with_line_directives", inner),)
    return replace(filters, lines=tuple(lines), diagnostics=notes)


def with_apart_directives(filters: FilterSnapshot, source, topology, geometry, relations, bevels) -> FilterSnapshot:
    """The seams between patches of two groups of the user, cut over the directives of the filter in the stage "apart".

    bevels: the bound bevel roles. The seam of a strip and a junction is no seam of the user: it stays as it is.
    """

    groups = {m.target_id: m.value for m in source.marks if m.kind is SourceMarkKind.APART}
    if not groups:
        return filters
    group_of, mixed, contacts = {}, [], []
    for patch_id, patch in topology.patches.items():
        areas = defaultdict(list)  # in the order of the faces
        for face_id, area in zip(patch.source_face_ids, geometry.patch_facts[patch_id].face_areas):
            areas[groups.get(face_id, 0)].append(area)
        areas = {group: fsum(parts) for group, parts in areas.items()}
        largest = max(areas.values())  # the first one of several equal ones, as the axes of a quilt choose their support
        group_of[patch_id] = next(group for group, area in areas.items() if relative_match(largest - area, largest))
        mixed += [patch_id] * (len(areas) > 1)
    roles = {role.patch_id for role in bevels}
    directives = {d.chain_id: d for d in filters.directives}
    for seam in relations.patch_adjacencies.values():
        pair = seam.first_patch_id, seam.second_patch_id
        if group_of[pair[0]] == group_of[pair[1]]:
            continue
        if roles.issuperset(pair):
            contacts += pair
        else:
            directives[seam.chain_id] = SeamDirective(seam.chain_id, *pair, SeamDirectiveKind.SPLIT, RULE_USER_CUT)
    notes = tuple(Diagnostic(code, DiagnosticSeverity.WARNING, message, "user_filters.with_apart_directives",
                             tuple(dict.fromkeys(patches)))
                  for code, message, patches in (
                      ("APART_MIXED", "A patch holds faces of several groups: the largest area decides", mixed),
                      ("APART_BEVEL_CONTACT", "A bevel strip and its junction are not cut apart", contacts)) if patches)
    filters = filters.with_directives("apart", tuple(directives.values()))
    return replace(filters, diagnostics=filters.diagnostics + notes)


def _inner_corners(topology, geometry, relations, features, records, up, limit):
    """The Chains cut at the upright inner corners: the joint of two walls, or one rail of the bevel between them."""

    bevels = [b for b in features.bevels if b.status is FeatureInstanceStatus.ACCEPTED] if features else []
    walls = {p for p, r in records.items() if r.patch_class is PatchClass.VERTICAL}.difference(b.patch_id for b in bevels)
    climbs = {c: 90.0 - _inclination(facts.chord_direction, up) for c, facts in geometry.chain_facts.items()}
    steep = {c for c, climb in climbs.items() if climb > limit and not _same_inclination(climb, limit)}
    cut = {a.chain_id for a in relations.patch_adjacencies.values()
           if a.dihedral_kind is DihedralKind.CONCAVE and a.chain_id in steep
           and walls.issuperset((a.first_patch_id, a.second_patch_id))}
    for bevel in bevels:
        sides = bevel.rail_a_neighbour_patch_ids, bevel.rail_b_neighbour_patch_ids
        rails = [{topology.patch_chains[use].chain_id for use in uses}
                 for uses in (bevel.rail_a_patch_chain_ids, bevel.rail_b_patch_chain_ids)]
        if (bevel.corner_kind is BevelCornerKind.CONCAVE and all(sides) and walls.issuperset(sides[0] + sides[1])
                and steep.issuperset(rails[0] | rails[1])):
            cut |= next(rail for chain in topology.chains for rail in rails if chain in rail)
    return cut


def _bevels_by_mark(features):
    """Accepted bevel strips and junctions set by the Face Strength mark; a bevel by role keeps the class of its normal."""

    strips: dict = {}
    junctions: dict = {}
    if features is None:
        return strips, junctions
    for bevel in features.bevels:
        if bevel.status is not FeatureInstanceStatus.ACCEPTED or bevel.source is not BevelEvidenceSource.SOURCE_MARK:
            continue
        if bevel.kind is FeatureKind.BEVEL_STRIP:
            strips[str(bevel.patch_id)] = bevel
        elif bevel.kind is FeatureKind.BEVEL_JUNCTION:
            junctions[str(bevel.patch_id)] = bevel
    return strips, junctions


def _adjacent_patch_ids(relations, patch_id: str) -> set[str]:
    """The other patches that share a seam (a PatchAdjacency) with patch_id."""

    adjacent: set[str] = set()
    for adjacency in relations.patch_adjacencies.values():
        first, second = str(adjacency.first_patch_id), str(adjacency.second_patch_id)
        if first == patch_id and second != patch_id:
            adjacent.add(second)
        elif second == patch_id and first != patch_id:
            adjacent.add(first)
    return adjacent


# A patch has no usable normal when its face area vectors cancel: the length
# of their sum (Layer 2 area_vector_length) is at most this fraction of the
# patch's area, the sum of its triangle areas (a closed or folded surface
# such as a band around a cross; a half cylinder keeps about 0.64).
# Relative, so it does not depend on the mesh's size.
DEGENERATE_NORMAL_RATIO = 1e-3


def _angle_to_up(geometry, patch_id, up) -> float | None:
    """Degrees between the Layer 2 patch normal and the up line (0 = facing up or down).

    None when the normal is not usable: a zero Layer 2 normal, or face area
    vectors that cancel (DEGENERATE_NORMAL_RATIO).
    """

    facts = geometry.patch_facts.get(patch_id)
    if facts is None or length(facts.normal) <= EPSILON:
        return None
    if facts.area <= 0.0 or facts.area_vector_length / facts.area <= DEGENERATE_NORMAL_RATIO:
        return None
    return _inclination(normalize(facts.normal), up)


def _inclination(normal, up) -> float:
    return degrees(acos(min(1.0, abs(dot(normal, up)))))


def _diagnostic(code: str, message: str, patch_id: str, severity=DiagnosticSeverity.WARNING) -> Diagnostic:
    return Diagnostic(
        code=code,
        severity=severity,
        message=message,
        source="user_filters.build_filter_snapshot",
        entity_ids=(patch_id,),
    )
