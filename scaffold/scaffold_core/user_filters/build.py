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
  the filter has something to say: SPLIT when their classes differ, JOIN
  when they agree and one of them is a bevel patch by mark. A single hinge
  that would exchange or invert two wall axes stays cut. Every other seam
  is left to the structure.
- An inclination within tau of the user angle is a tie: face normals and
  independent neighbours decide it, and a conflict cannot create a seam
  directive. The rounding of a normal decides nothing (rule C).
- Reads Layers 1-4 read-only and never imports Layer 5.
"""

from __future__ import annotations

from itertools import combinations
from collections import defaultdict
from math import acos, cos, degrees, fsum, radians
from typing import NamedTuple

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_2_geometry.measures import EPSILON, cross, dot, length, normalize, scale
from scaffold_core.layer_3_relations.model import DihedralKind
from scaffold_core.layer_3_relations.roundoff import is_parallel, structural_match, uncertain_near
from scaffold_core.layer_4_features.model import (
    BevelEvidenceSource,
    FeatureInstanceStatus,
    FeatureKind,
)
from scaffold_core.user_filters.model import (
    RULE_BEVEL_WITH_ITS_SURFACES,
    RULE_PREFER_HORIZONTAL,
    RULE_VERTICAL_APART_FROM_HORIZONTAL,
    RULE_WALL_FRAME,
    FilterOptions,
    FilterSnapshot,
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


def rail_preferences(patch, supports, classes):
    """Apply the marked-strip preference to the two complete bound rail sides."""
    if any(p not in classes for owners in supports for p in owners):
        raise ValueError(f"BEVEL_JOIN_OWNER {patch}")
    votes = [{classes[p] for p in owners} for owners in supports]
    if any(len(v) != 1 for v in votes):
        raise ValueError(f"BEVEL_JOIN_INCOMPATIBLE_SIDE {patch}")
    owner = _preferred_class(set.union(*votes))
    rule = RULE_BEVEL_WITH_ITS_SURFACES if votes[0] == votes[1] else RULE_PREFER_HORIZONTAL
    return tuple(owner in side for side in votes), rule


def rib_preference(filters, facts, owner):
    """Alignment along the whole rib. Treat near-parallel supports as peers."""
    if not filters or (up := filters.axis_for(owner)) is None:
        return 1.
    score = abs(dot(facts.chord_direction, normalize(up))) * facts.straightness
    return 1. if score >= cos(radians(.1)) else score


class _Direction(NamedTuple):
    """A direction in space shared by runs of a shell, its patches and the first run as its witness."""

    vector: tuple[float, float, float]
    patch_ids: tuple[str, ...]
    witness: str


def _shell_directions(relations, topology) -> dict[str, list[_Direction]]:
    """Per shell the directions of its runs in space; a run joins the first direction it is parallel to.

    The runs come in the source order of the lattice. A direction in space relates no lines, so the lattice holds
    none: only this guess of the up axis needs it.
    """
    runs = {e.id: e for e in relations.patch_chain_directional_evidence}
    shells = defaultdict(list)
    for run in (runs[r] for patch in relations.line_lattice.patches for line in patch.lines for r in line.run_ids):
        if not any(run.direction):
            continue  # a closed run has no direction
        groups = shells[topology.patches[run.patch_id].shell_id]
        for group in groups:
            if is_parallel(run.direction, group[0].direction):
                group.append(run)
                break
        else:
            groups.append([run])

    def mean(group):
        ways = [e.length if dot(e.direction, group[0].direction) >= 0 else -e.length for e in group]
        vector = normalize(tuple(fsum(way * e.direction[i] for way, e in zip(ways, group)) for i in range(3)))
        # A guess has no sign of its own: its first component that is not zero is positive.
        first = next((x for x in vector if abs(x) > EPSILON), 1.)
        return scale(vector, -1.) if first < 0 else vector

    return {shell: [_Direction(mean(g), tuple(sorted({e.patch_id for e in g})), g[0].id) for g in groups]
            for shell, groups in shells.items()}


def _structural_axis(geometry, directions):
    """Rank the directions that run in more than one patch by supported tangent area.

    A curved patch votes through its faces, once per direction irrespective of
    the number of pChain segments. No choice of a world or storage axis on ties.
    """
    scores = []
    for family in directions:
        if len(family.patch_ids) < 2:
            continue
        d = family.vector
        patches = [geometry.patch_facts[p] for p in family.patch_ids]
        area = fsum(a * (1 - dot(n, d) ** 2) for fact in patches
                    for (n, _), a in zip(fact.face_normals, fact.face_areas, strict=True))
        # Surface area carries the cross-sum error. The derivative of
        # sin²(angle) is bounded by one, in radians.
        error = fsum(length(fact.area_vector_error) for fact in patches) + fsum(
            a * min(1., theta) for fact in patches
            for (_, theta), a in zip(fact.face_normals, fact.face_areas, strict=True))
        scores.append((area, family, error))
    scores.sort(key=lambda entry: -entry[0])
    if not scores or scores[0][0] <= 0:
        return None, "FILTER_AXIS_UNSUPPORTED", ()
    # Three interchangeable orthogonal belts do not encode which end
    # should be the roof. Changing the aspect ratio supplies no such evidence.
    patch_ids = {p for _, family, _ in scores for p in family.patch_ids}
    if (len(scores) == 3
            and all(any(sign * dot(n, f.vector) > 0
                        and structural_match(length(cross(n, f.vector)), 0.)
                        for p in patch_ids for n, _ in geometry.patch_facts[p].face_normals)
                    for _, f, _ in scores for sign in (1, -1))
            and all(_same_inclination(_inclination(a.vector, b.vector), 90.)
                    for (_, a, _), (_, b, _) in combinations(scores, 2))):
        return None, "FILTER_AXIS_AMBIGUOUS", tuple(f.witness for _, f, _ in scores)
    best, winner, uncertainty = scores[0]
    peers = tuple(f.witness for value, f, e in scores if best - value <= uncertainty + e + best * EPSILON)
    if len(peers) != 1 or uncertainty >= best:
        return None, "FILTER_AXIS_AMBIGUOUS", peers
    return winner.vector, "FILTER_AXIS_INTRINSIC", peers


def build_filter_snapshot(topology, geometry, relations, features, options: FilterOptions) -> FilterSnapshot:
    """Patch classes and seam directives; keep inferred shell axes separate from explicit requests."""

    diagnostics: list[Diagnostic] = []
    axes = {}
    if options.intrinsic and options.world_up is None:
        # Automatic direction uses only the evidence of its own component.
        directions = _shell_directions(relations, topology)
        for shell in topology.shells.values():
            axis, code, witnesses = _structural_axis(geometry, directions.get(shell.id, ()))
            diagnostics.append(Diagnostic(code=code, severity=DiagnosticSeverity.INFO,
                                          message="Automatic direction from shared pChain directions",
                                          source="user_filters.build_filter_snapshot", entity_ids=(shell.id, *witnesses)))
            if axis:
                axes.update(dict.fromkeys(shell.patch_ids, axis))
        if not axes:
            return FilterSnapshot(options=options, diagnostics=tuple(diagnostics))
    elif options.world_up is None:
        return FilterSnapshot(options=options)
    else:
        up = normalize(tuple(float(value) for value in options.world_up))
        if length(up) <= EPSILON:
            raise ValueError("FilterOptions.world_up must not be the zero vector")
        axes = dict.fromkeys(topology.patches, up)
    strips, junctions = _bevels_by_mark(features)
    bevel_ids = set(strips) | set(junctions)
    angle_by_patch = {
        str(patch_id): _angle_to_up(geometry, patch_id, up) for patch_id, up in axes.items()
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
        up = axes[seed]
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
    for patch_id in sorted(strips.keys() & axes.keys()):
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
    for patch_id in sorted(junctions.keys() & axes.keys()):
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

    directives: list[SeamDirective] = []
    for adjacency in sorted(relations.patch_adjacencies.values(), key=lambda item: str(item.id)):
        first, second = str(adjacency.first_patch_id), str(adjacency.second_patch_id)
        if first == second or first not in records or second not in records:
            continue
        if PatchClass.UNRESOLVED in (records[first].patch_class, records[second].patch_class):
            continue
        if records[first].patch_class is not records[second].patch_class:
            kind, rule = SeamDirectiveKind.SPLIT, RULE_VERTICAL_APART_FROM_HORIZONTAL
        elif first in bevel_ids or second in bevel_ids:
            kind, rule = SeamDirectiveKind.JOIN, RULE_BEVEL_WITH_ITS_SURFACES
        elif (records[first].patch_class is PatchClass.VERTICAL
              and _wall_axes_conflict(adjacency, topology, geometry, axes[first], limit)):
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
        options=options, axes=axes if options.world_up is None else {},
        patch_classes=tuple(records[patch_id] for patch_id in sorted(records)),
        directives=tuple(directives),
        diagnostics=tuple(diagnostics),
    )


def _bevels_by_mark(features):
    """Accepted bevel strips and junctions set by the Face Strength mark; structural records are ordinary patches."""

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
