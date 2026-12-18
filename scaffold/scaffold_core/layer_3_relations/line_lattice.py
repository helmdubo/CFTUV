"""
Layer: 3 - Relations

Rules:
- Partition a cut view of the lines by relative direction, independently of placement.
- Only the supplied occurrences take part. A contradiction propagates no direction.
- Groups are local to this view. They carry neither a sign nor a coordinate.
- The lattice (G0 DD-56) reads only the relation snapshot, the Layer 2 facts and the
  Layer 0 edge order: no drift or solver metric, plan, solver mode, feature or filter. It is built
  once, last in build_relation_snapshot, and stored as RelationSnapshot.line_lattice; every reader
  reads that record (LAT-6a). Every pair has a relation; whether it carries a
  group is a separate field. Conflicts (odd cycles, rings) are named, never resolved.
- By rule C a tolerance alone decides a relation of the lattice. Lengths within the
  line tolerance tie and a tie is decided by source order (the smallest Layer 0 edge
  index), never by float noise or by an id.
  The measurement error only marks a relation, a ring, a defect, the seed of a
  support or the root of a region (by its length tier) UNCERTAIN; no decision
  reads the mark (test_rule_c_mark).
"""

from __future__ import annotations

from collections import Counter, defaultdict, deque
from dataclasses import dataclass, replace
from enum import Enum
from heapq import heappop, heappush
from math import atan2, cos, fsum, isclose, pi, sin
from typing import Mapping, NamedTuple

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.ids import ChainId, PatchId
from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import SurfaceModel
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot
from scaffold_core.layer_2_geometry.measures import (
    EPSILON, angle_between, cross, dot, length, max_station_error, normalize, scale, subtract,
)
from scaffold_core.layer_3_relations.alignment import source_order
from scaffold_core.layer_3_relations.build import classify_dihedral, signed_dihedral
from scaffold_core.layer_3_relations.model import (
    DihedralKind,
    PatchChainEndpointRole,
    PatchChainEndpointSample,
    PatchChainShapeKind,
    RelationSnapshot,
    RunCornerKind,
)
from scaffold_core.layer_3_relations.roundoff import (
    angle_kind, angle_match, angle_uncertain, corner_residual, development_residual,
    keeps_projected_length, nearest_right, relative_match, relative_uncertain, structural_match,
    uncertain_near, vector_angle,
)
from scaffold_core.layer_3_relations.run_corners import fan_angle_errors
from scaffold_core.layer_3_relations.scaffold_rails import PatchChainLines, cut_scaffold_rail, family_contacts


# =========================================================================== the lattice records


class LatticeRelationKind(str, Enum):
    """Where the relation of a pair is read (G0 DD-56). Whether it carries a group is a separate field."""

    CORNER = "CORNER"  # two run ends of one patch at one vertex occurrence (RunCornerRelation)
    BRIDGED_CORNER = "BRIDGED_CORNER"  # a right corner over one bridge (RunBridgedCornerRelation)
    PARALLEL = "PARALLEL"  # one parallel class of a patch: directions within the corner tolerance, pairwise
    SAME_CHAIN = "SAME_CHAIN"  # two sides of one source edge (of a Chain, or of a slit in one pChain): ≡
    ACROSS_HINGE = "ACROSS_HINGE"  # through straight hinge runs at a node: the sum of two corners
    AT_NODE = "AT_NODE"  # no straight hinge run between them at the node: the angle there only


@dataclass(frozen=True)
class LatticeClosure:
    """How exactly a pair closes on a long base (G0 DD-56, LAT-6a): its development on the chords of its runs.

    angle: the development of the pair (its corner fans, or the two fans about the straight hinge runs) with
    the end segment of each run at the node replaced by the chord of its run, the angle between the two
    measured in the plane of that segment's side face (Layer 2 segment_side_normals): a turn of the run in
    the face plane turns its chord, a kink out of it (a noisy or non-planar face) does not. A run of one
    segment is its own chord. residual: |angle - the target of the pair's class| (pi or the right angle),
    times lever. lever: across a hinge between two whole surface lines with one family crossing, the
    shorter Chain over the longer (the drift on the shorter arm against the longer support), 1 elsewhere.
    exact: the residual is within tau (rule C: structural_match); the error of the fans and the chords only
    marks it (uncertain). No relation of the lattice reads it: the spine links do.
    """

    angle: float
    error: float
    residual: float
    lever: float
    exact: bool
    uncertain: bool = False


@dataclass(frozen=True)
class LatticeRelation:
    """The relation of one pair of runs; angle_kind classes the angle by the corner tolerance.

    For SAME_CHAIN the angle is the signed dihedral of the shared source edge
    at the node (convex > 0) and classify_dihedral classes it by rule C. For
    ACROSS_HINGE the angle is the smallest development through the straight
    hinge runs at the node; the pair carries only when every such development
    is STRAIGHT, or every one RIGHT. hinge_chain_id names the Chain of that
    hinge, straight or not.

    uncertain is the mark of rule C: a decision of the corner tolerance that
    made this relation (a corner kind, every development of a pair at a
    node, a corner a bridged corner turns over, a parallel class with its
    tangency on a curved patch) or the coplanarity of a SAME_CHAIN dihedral
    lies within its measurement error of that tolerance. No decision reads it.

    closure: at a node, a CORNER or ACROSS_HINGE pair that carries STRAIGHT or
    RIGHT is measured on a long base (LatticeClosure); None for any other pair
    and for such a pair whose chords cannot be measured (a side face without a
    normal: MeshLattice names it LATTICE_CLOSURE_UNMEASURED). It changes no
    group: the class carries.
    """

    kind: LatticeRelationKind
    first_run_id: str
    second_run_id: str
    angle: float | None
    angle_kind: RunCornerKind | None
    carries: bool
    hinge_chain_id: ChainId | None = None
    node_id: str | None = None
    dihedral_kind: DihedralKind | None = None
    uncertain: bool = False
    closure: LatticeClosure | None = None

    @property
    def parity(self) -> int | None:
        """0: the same group, 1: the other group, None: no group is carried."""
        if not self.carries:
            return None
        if self.kind in (LatticeRelationKind.PARALLEL, LatticeRelationKind.SAME_CHAIN):
            return 0
        return {RunCornerKind.STRAIGHT: 0, RunCornerKind.RIGHT: 1}.get(self.angle_kind)


@dataclass(frozen=True)
class LatticeLine:
    """A line: a piece of a ConnectedDirectionFamily rail inside one patch (DD-43, DD-45, DD-47).

    The family is the line's identity across hinges; its group stays in its
    patch. via names the relation the line entered its support by, the weakest
    on its strongest path from the seed: CORNER, BRIDGED_CORNER or PARALLEL
    (None for the seed and for a line in no support). closed: the piece
    returns to itself inside the patch (a ring).
    """

    id: str
    direction_family_id: str
    run_ids: tuple[str, ...]
    length: float
    group: int | None
    support: int | None
    via: LatticeRelationKind | None = None
    closed: bool = False


@dataclass(frozen=True)
class LatticeOddCycle:
    """A cycle of carrying relations with an odd number of group changes: its lines and relations in order."""

    line_ids: tuple[str, ...]
    relations: tuple[LatticeRelation, ...]


@dataclass(frozen=True)
class LatticeSupport:
    """A component of carrying relations in one patch. Its seed, the strongest line, is group 0.

    odd_cycle is the witness of a contradiction inside the patch (a box corner
    folded into one patch); the support keeps the groups its partition gave.
    """

    seed_line_id: str
    line_ids: tuple[str, ...]
    odd_cycle: LatticeOddCycle | None = None
    uncertain: bool = False  # rule C: the tier of the seed is marked (_snap), the seed may change


@dataclass(frozen=True)
class PatchLattice:
    """The lattice of one patch (G0 DD-56), lines in the source order of their runs.

    A line without a group either lies in no support (support None) or is a
    conflict its support could not decide (support set). relations are the
    carrying pairs inside the patch between different lines.
    """

    patch_id: PatchId
    lines: tuple[LatticeLine, ...]
    supports: tuple[LatticeSupport, ...]
    ungrouped_line_ids: tuple[str, ...]
    relations: tuple[LatticeRelation, ...] = ()

    @property
    def group_by_run(self) -> dict[str, int | None]:
        return {run: line.group for line in self.lines for run in line.run_ids}


@dataclass(frozen=True)
class LatticeRing:
    """A line that returns to itself through STRAIGHT relations: a cut across it is forced.

    relations are the STRAIGHT pairs across hinges that close it, the path and
    the closing pair (empty for a rail that closes inside its patch). No line
    is joined across a cut. uncertain: one of them is marked (rule C), so the
    continuation could break; no decision reads it.

    The holonomy of the ring, for display only (LAT-6a): walked around by the
    lengths of its lines and turned at each relation by pi minus the angle of
    its closure, the walk returns rotated by rotation (radians) and shifted
    sideways by drift (a fraction of the perimeter). None where a relation has
    no closure or the ring has no relation. No decision reads them.
    """

    line_ids: tuple[str, ...]
    relations: tuple[LatticeRelation, ...]
    uncertain: bool = False
    rotation: float | None = None
    drift: float | None = None


@dataclass(frozen=True)
class NodeDefect:
    """2 pi minus the face angles of all patches at a vertex on a patch boundary inside the mesh (DD-56).

    node_id: the ScaffoldNode or run-end junction at the vertex, None inside a
    run. By rule C the corner tolerance alone decides whether the vertex has a
    defect (present); uncertain marks a defect whose Layer 2 error reaches
    across that tolerance, and removes nothing.
    """

    source_vertex_id: str
    defect: float
    error: float
    node_id: str | None = None

    @property
    def present(self) -> bool:
        return not angle_match(abs(self.defect))

    @property
    def uncertain(self) -> bool:
        return angle_uncertain(abs(self.defect), self.error)


@dataclass(frozen=True)
class SkeletonRegion:
    """Supports joined by carrying relations across straight hinge runs (a SEAM_SELF Chain included).

    Without an odd cycle the region has one colouring; its group 0 is the group
    of the seed of its strongest support. With one, odd_cycle names a witness
    and each support keeps its own colouring.
    """

    supports: tuple[tuple[PatchId, int], ...]
    seed_line_id: str
    odd_cycle: LatticeOddCycle | None
    uncertain: bool = False  # rule C: the tier of the root support or a support tied with it is marked


@dataclass(frozen=True)
class MeshLattice:
    """The lattice of a mesh: patch lattices, the relations of every pair at each node, the skeleton,
    its conflicts and the angle defects of the vertices on patch boundaries inside the mesh."""

    patches: tuple[PatchLattice, ...]
    node_relations: Mapping[str, tuple[LatticeRelation, ...]]
    regions: tuple[SkeletonRegion, ...]
    group_by_line: Mapping[str, int | None]
    rings: tuple[LatticeRing, ...]
    defects: tuple[NodeDefect, ...]
    diagnostics: tuple[Diagnostic, ...] = ()

    @property
    def odd_cycles(self) -> tuple[LatticeOddCycle, ...]:
        """Inside a patch first, then across hinges, in source order."""
        inside = tuple(s.odd_cycle for p in self.patches for s in p.supports if s.odd_cycle)
        return inside + tuple(r.odd_cycle for r in self.regions if r.odd_cycle)

    def patch(self, patch_id: PatchId) -> PatchLattice:
        return next(p for p in self.patches if p.patch_id == patch_id)

    @property
    def group_by_run(self) -> dict[str, int | None]:
        """The skeleton colouring of every run."""
        return {run: self.group_by_line.get(line.id) for p in self.patches for line in p.lines for run in line.run_ids}


# =========================================================================== one index per mesh


class _Index:
    """Runs, corners and source order by patch, built once for a mesh."""

    def __init__(self, relations: RelationSnapshot, geometry: GeometryFactSnapshot, order):
        self.relations, self.geometry = relations, geometry
        self.lines = PatchChainLines(relations)
        self.runs = self.lines.runs
        self.runs_by_patch = defaultdict(list)
        self.runs_by_use = defaultdict(list)
        for e in relations.patch_chain_directional_evidence:
            self.runs_by_patch[e.patch_id].append(e)
            self.runs_by_use[e.patch_chain_id].append(e)
        self.corners_by_patch = defaultdict(list)
        for c in relations.run_corner_relations:
            self.corners_by_patch[c.patch_id].append(c)
        self.bridged_by_patch = defaultdict(list)
        for c in relations.run_bridged_corner_relations:
            self.bridged_by_patch[c.patch_id].append(c)
        # The measurement errors that rule C marks with: of each corner's angle (as run_corners marks it),
        # and of the interior turns of each curved span, by its runs (the path of a bridged corner).
        errors = fan_angle_errors(geometry)
        self.corner_by_id = {c.id: c for c in relations.run_corner_relations}
        self.corner_error = {c.id: max(errors.get((c.patch_id, v), 0.) for v in c.vertex_ids)
                             for c in relations.run_corner_relations}
        self.turn_error = {tuple(span.directional_evidence_ids): fsum(e for _, e in span.measured_turns)
                           for spans in relations.patch_chain_spans.values() for span in spans}
        self.order = order  # source order (DD-56, LAT-4): alignment.source_order, one definition with AlignmentClass
        patches = set(geometry.patch_facts)
        self.patch_ids = [p for p in geometry.patch_facts if p in self.runs_by_patch]
        self.patch_ids += [p for p in self.runs_by_patch if p not in patches]
        self._length_errors, self._direction_errors = {}, {}

    def length_error(self, e, i) -> float:
        """The Layer 2 length error of segment i of a run's Chain, read once per segment."""
        key = e.parent_chain_id, i
        if key not in self._length_errors:
            self._length_errors[key] = self.geometry.chain_facts[e.parent_chain_id].segments[i].length_error
        return self._length_errors[key]

    def direction_error(self, e, i) -> float:
        """The Layer 2 direction error of segment i of a run's Chain, read once per segment."""
        key = e.parent_chain_id, i
        if key not in self._direction_errors:
            self._direction_errors[key] = self.geometry.chain_facts[e.parent_chain_id].segments[i].direction_error
        return self._direction_errors[key]


def _strongest(items, rank):
    """The item rank orders first: the longest line or the heaviest support by tier, a tie by source order."""
    return min(items, key=rank.__getitem__)


def _snap(lengths, errors=None, tops=None, tier_marks=None):
    """Each length snapped to the longest of its tier, in the order given.

    Lengths within the line tolerance (relative) of the longest of a tier tie
    (DD-56), so float noise never orders them. Given the length errors, tops
    receives the top of each key's tier and tier_marks the rule C mark of each
    tier by its top (LAT-4): a key's tie with any longer key lies within their
    errors of tau (either may cross to the other's side of a top, so both
    tiers are marked), or the tier above is marked and the top lies within
    2 tau of it (that top may move by tau). Only records read the mark. Each
    key looks at the next longer one and on through the window of longer keys
    whose gap is within tau and the largest error: beyond it no tie can be
    within its errors of tau.
    """
    top, tier, ordered, largest = None, {}, sorted(lengths, key=lengths.__getitem__, reverse=True), 0.
    for place, key in enumerate(ordered):
        if top is None or not relative_match(lengths[top] - lengths[key], lengths[top]):
            top = key
        tier[key] = lengths[top]
        if errors is None:
            continue
        tops[key] = top
        tier_marks.setdefault(top, False)
        largest = max(largest, errors[key])
        for before in range(place - 1, -1, -1):
            longer = ordered[before]
            gap = lengths[longer] - lengths[key]
            mark = relative_uncertain(gap, errors[longer] + errors[key], lengths[longer])
            tier_marks[tops[longer]] = tier_marks[tops[longer]] or mark
            tier_marks[top] = tier_marks[top] or mark
            if not relative_match(gap - errors[key] - largest, lengths[longer]):
                break
    if errors is not None:
        heads = [key for key in ordered if tops[key] == key]
        for above, key in zip(heads, heads[1:]):
            gap, error, scale = lengths[above] - lengths[key], errors[above] + errors[key], lengths[above]
            tier_marks[key] = tier_marks[key] or tier_marks[above] and relative_uncertain(gap, error, scale, 2)
    return {key: tier[key] for key in lengths}


def _root(parent, item):
    """The representative of an item in a union-find forest."""
    parent.setdefault(item, item)
    while parent[item] != item:
        parent[item] = parent[parent[item]]
        item = parent[item]
    return item


# =========================================================================== the lattice of one patch


class _PatchLines(NamedTuple):
    """The lines of one patch: pieces of its families' rails, no Chain joined."""

    runs: tuple
    corners: tuple
    bridged: tuple
    line_of: Mapping[str, str]
    family_of: Mapping[str, str]
    members: Mapping[str, list]
    closed: frozenset
    order: Mapping[str, tuple]
    run_order: Mapping[str, tuple]
    ordered: tuple[str, ...]
    total: Mapping[str, float]
    strength: Mapping[str, float]
    rank: Mapping[str, tuple]
    measured: frozenset
    errors: Mapping[str, float]  # the length error of each line: the Layer 2 length_error of its segments, summed
    tops: Mapping[str, str]  # the top of each line's tier (_snap)
    tier_marks: Mapping[str, bool]  # the rule C mark of each tier, by its top


def _patch_lines(index: _Index, patch_id: PatchId) -> _PatchLines:
    """Lines in source order (the first of their runs, by alignment.source_order); rank: the longest
    tier first, a tie by source order."""
    runs = tuple(index.runs_by_patch.get(patch_id, ()))
    line_of, family_of, members, closed = {}, {}, defaultdict(list), set()
    for section in index.lines.sections(runs, ()):
        for piece in cut_scaffold_rail(*section):
            ids = piece.ordered_member_directional_evidence_ids
            line = f"{piece.direction_family_id}@{min(ids)}"
            family_of[line] = piece.direction_family_id
            members[line].extend(ids)
            line_of.update(dict.fromkeys(ids, line))
            if "closed_loop" in piece.diagnostics:
                closed.add(line)
    order = {}
    for e in runs:
        if e.id in line_of:
            order[line_of[e.id]] = min(order.get(line_of[e.id], index.order[e.id]), index.order[e.id])
    ordered = tuple(sorted(order, key=order.__getitem__))
    total = {line: fsum(index.runs[run].length for run in members[line]) for line in ordered}
    errors = {line: fsum(_length_error(index, index.runs[run]) for run in members[line]) for line in ordered}
    tops, tier_marks = {}, {}
    strength = _snap(total, errors, tops, tier_marks)
    return _PatchLines(
        runs, tuple(index.corners_by_patch.get(patch_id, ())), tuple(index.bridged_by_patch.get(patch_id, ())),
        line_of, family_of, members, frozenset(closed), order, {e.id: index.order[e.id] for e in runs}, ordered,
        total, strength,
        {line: (-strength[line], order[line]) for line in ordered},
        frozenset(e.id for e in runs if e.shape_kind is PatchChainShapeKind.SURFACE_LINE), errors, tops, tier_marks,
    )


def _length_error(index: _Index, e) -> float:
    """The length error of a run: the Layer 2 length_error of its segments, summed (as loop_sides does)."""
    return fsum(index.length_error(e, i) for i in e.segment_indices)


def _parallel_classes(view: _PatchLines, faces, normal, index: _Index, parallel_uncertain):
    """The parallel classes of a patch (DD-56), each ((line, run), ...) with its anchor first.

    The anchor of a class is its longest surface-line run (lengths within the
    line tolerance tie, a tie by source order). A run of another line joins the
    class only when its direction is within the corner tolerance of the
    anchor's: never through a chain of neighbours, so the runs of an arc do not
    join its two ends. Each line is in one class at most, the first whose
    anchor takes it. Measured on the patch itself; a patch that is not flat
    (normal None) takes only runs along a common tangent to all its faces, read
    in the plane of its first face. parallel_uncertain receives the rule C mark
    of each member run but the anchor: its turn from the anchor, or the tangency
    of either on a curved patch, lies within the error of the corner tolerance.
    """
    by_id = {e.id: e for e in view.runs if e.id in view.measured and e.id in view.line_of}
    runs = [by_id[run] for run in sorted(by_id, key=view.run_order.__getitem__)]  # in source order
    deviation = {e.id: max(index.direction_error(e, i) for i in e.segment_indices) for e in runs}
    tangency = dict.fromkeys(deviation, False)
    if normal is None:
        # A run along a common tangent is perpendicular to every face normal (is_perpendicular, its angle read
        # once for the test and the mark); faces that share a normal and its error are read once.
        distinct, tangent = tuple(dict.fromkeys(faces)), []
        for e in runs if faces else ():
            angles = []
            for n, face_error in distinct:
                angle = vector_angle(e.direction, n)
                if angle is not None and angle_kind(angle) is not RunCornerKind.RIGHT:
                    break
                angles.append((angle, face_error))
            else:
                tangent.append(e)
                tangency[e.id] = any(angle_uncertain(abs(angle - nearest_right(angle)), deviation[e.id] + face_error)
                                     for angle, face_error in angles if angle is not None)
        runs = tangent
        normal = faces[0][0] if faces else None
    if normal is None or len(runs) < 2:
        return ()
    u = normalize(cross(normal, min(((1., 0., 0.), (0., 1., 0.), (0., 0., 1.)), key=lambda a: abs(dot(a, normal)))))
    v = cross(normal, u)
    angle = {e.id: atan2(dot(e.direction, v), dot(e.direction, u)) % pi for e in runs}
    tier = _snap({e.id: e.length for e in runs})  # in source order: a stable sort keeps it within a tier
    classes, taken, remaining = [], set(), runs
    for anchor in sorted(tier, key=tier.__getitem__, reverse=True):
        if view.line_of[anchor] in taken:
            continue
        members = {view.line_of[anchor]: anchor}
        for e in remaining:
            turn = abs(angle[e.id] - angle[anchor]) % pi
            if view.line_of[e.id] not in members and angle_match(min(turn, pi - turn)):
                members[view.line_of[e.id]] = e.id
                parallel_uncertain[e.id] = any((
                    angle_uncertain(min(turn, pi - turn), deviation[e.id] + deviation[anchor]),
                    tangency[e.id], tangency[anchor]))
        taken.update(members)
        remaining = [e for e in remaining if view.line_of[e.id] not in taken]
        if len(members) > 1:
            classes.append(tuple(members.items()))
    return tuple(classes)


def _patch_record(patch_id, view: _PatchLines, groups, components, classes, index, parallel_uncertain) -> PatchLattice:
    """Supports, their seeds, conflicts and the relation each line entered by, from one partition."""
    relations = _patch_relations(view, classes, index, parallel_uncertain)
    adjacent = defaultdict(list)
    for relation in relations:
        first, second = view.line_of[relation.first_run_id], view.line_of[relation.second_run_id]
        adjacent[first].append((second, relation))
        adjacent[second].append((first, relation))
    support_of, via, supports = {}, {}, []
    for seed, component in components:
        inside = set(component)
        support_of.update(dict.fromkeys(component, len(supports)))
        via.update(_entries(seed, adjacent))
        supports.append(LatticeSupport(seed, tuple(line for line in view.ordered if line in inside),
                                       _odd_cycle(seed, adjacent), view.tier_marks[view.tops[seed]]))
    lines = tuple(
        LatticeLine(line, view.family_of[line], tuple(view.members[line]), view.total[line], groups.get(line),
                    support_of.get(line), via.get(line), line in view.closed)
        for line in view.ordered
    )
    return PatchLattice(patch_id, lines, tuple(supports),
                        tuple(line.id for line in lines if line.group is None), relations)


def _patch_relations(view: _PatchLines, classes, index, parallel_uncertain):
    """The carrying pairs inside a patch between different lines: corners, then a star of each class.

    Each carries its rule C mark: a corner its RunCornerRelation's, a parallel
    its member's (_parallel_classes), a bridged corner _bridged_uncertain.
    """
    relations, line_of = [], view.line_of
    for c in view.corners:
        a, b = c.first_directional_evidence_id, c.second_directional_evidence_id
        if c.kind is RunCornerKind.RIGHT and a in line_of and b in line_of and line_of[a] != line_of[b]:
            relations.append(LatticeRelation(LatticeRelationKind.CORNER, a, b, c.interior_angle_sum, c.kind, True,
                                             uncertain=c.uncertain))
    for c in view.bridged:
        a, b = c.arriving_directional_evidence_id, c.leaving_directional_evidence_id
        if a in line_of and b in line_of and line_of[a] != line_of[b]:
            relations.append(LatticeRelation(LatticeRelationKind.BRIDGED_CORNER, a, b, c.interior_angle_sum,
                                             RunCornerKind.RIGHT, True, uncertain=_bridged_uncertain(index, c)))
    for (_, first), *others in classes:
        relations.extend(LatticeRelation(LatticeRelationKind.PARALLEL, first, run, None, None, True,
                                         uncertain=parallel_uncertain.get(run, False))
                         for _, run in others)
    return tuple(relations)


def _bridged_uncertain(index: _Index, bridged) -> bool:
    """Rule C mark of a bridged corner: either OTHER corner it turns over, or the right angle they make with
    the turns of a curved bridge, lies within its error of the corner tolerance (run_corners decided them)."""
    corners = [index.corner_by_id[c] for c in (bridged.arriving_corner_id, bridged.leaving_corner_id)
               if c in index.corner_by_id]
    error = fsum(index.corner_error[c.id] for c in corners) + index.turn_error.get(tuple(bridged.bridge_path), 0.)
    return any((*(c.uncertain for c in corners),
                angle_uncertain(corner_residual(bridged.interior_angle_sum), error)))


_ENTRY = (LatticeRelationKind.CORNER, LatticeRelationKind.BRIDGED_CORNER, LatticeRelationKind.PARALLEL)


def _entries(seed, adjacent):
    """The relation each line entered its support by: the weakest relation on the strongest path from the
    seed. CORNER where right corners alone reach it, BRIDGED_CORNER where a bridged corner is needed,
    PARALLEL where only a parallel brings it in. It does not depend on the order lines are decided in."""
    level, pending = {seed: -1}, [(-1, seed)]
    while pending:
        current, line = heappop(pending)
        if current > level[line]:
            continue
        for other, relation in adjacent.get(line, ()):
            step = max(current, _ENTRY.index(relation.kind))
            if other not in level or step < level[other]:
                level[other] = step
                heappush(pending, (step, other))
    return {line: None if step < 0 else _ENTRY[step] for line, step in level.items()}


def _odd_cycle(seed, adjacent):
    """The first contradiction of a breadth-first two-colouring from the seed: the witness cycle."""
    colour, parent, queue = {seed: 0}, {seed: None}, deque([seed])
    while queue:
        line = queue.popleft()
        for other, relation in adjacent.get(line, ()):
            expected = colour[line] ^ relation.parity
            if other not in colour:
                colour[other], parent[other] = expected, (line, relation)
                queue.append(other)
            elif colour[other] != expected:
                return _witness(parent, line, other, relation)
    return None


def _witness(parent, first, second, closing):
    """The cycle of the two tree paths from first and second to their meeting node, closed by one edge."""
    def path(node):
        steps = [node]
        while parent[steps[-1]] is not None:
            steps.append(parent[steps[-1]][0])
        return steps

    up, down = path(first), path(second)
    common = next(node for node in up if node in set(down))
    up, down = up[:up.index(common)], down[:down.index(common)]
    nodes = up + [common] + down[::-1]
    relations = [parent[node][1] for node in up] + [parent[node][1] for node in reversed(down)]
    return LatticeOddCycle(tuple(nodes), tuple(relations) + (closing,))


# =========================================================================== the lattice of a mesh


def mesh_lattice(
    relations: RelationSnapshot,
    geometry: GeometryFactSnapshot,
    topology: SurfaceModel,
    source: SourceMeshSnapshot,
    samples: tuple[PatchChainEndpointSample, ...],
    order: Mapping[str, tuple] | None = None,
) -> MeshLattice:
    """Every patch lattice, the relations of every pair at each node, the skeleton and its conflicts.

    The inputs (DD-56): the relation snapshot, the Layer 2 facts, and the
    Layer 1 patches with the Layer 0 edges and faces in their source order,
    which decide every tie within tolerance (alignment.source_order, as for
    AlignmentClass): a run comes in source order, a line by its first run, a
    support by its seed line.

    In a patch the carrying relations are RIGHT and bridged corners (the two
    lines in different groups) and the parallel classes of the patch (one
    group). Every component with a carrying relation is a support, a
    contradictory one too; its seed is its strongest line (the longest tier, a
    tie by source order). No drift and no measured chord vetoes a corner here:
    that is the solver's. The skeleton joins supports by carrying relations
    across straight hinge runs (of a SEAM_SELF Chain and of a slit too). Odd
    cycles and rings are named; choosing the hinge to cut is the planner's.
    samples: the end samples of the runs (patch_chain_endpoint_samples), which the relation snapshot does not
    store. build_relation_snapshot calls it once with its samples and its source order (order, by default
    built here) and stores the result.
    """
    if order is None:
        order = source_order(relations.patch_chain_directional_evidence, topology, source)
    index = _Index(relations, geometry, order)
    patches, views = [], []
    for patch_id in index.patch_ids:
        view = _patch_lines(index, patch_id)
        views.append(view)
        facts = geometry.patch_facts.get(patch_id)
        parallel_uncertain = {}
        classes = _parallel_classes(view, facts.face_normals if facts else (),
                                    boundary_normals(view.runs, geometry).get(patch_id), index, parallel_uncertain)
        components = []
        groups = partition_lines(view.runs, view.line_of, view.strength, view.corners, view.bridged,
                                 rank=view.rank, components=components,
                                 peers=[[line for line, _ in members] for members in classes])
        patches.append(_patch_record(patch_id, view, groups, components, classes, index, parallel_uncertain))
    patches = tuple(patches)
    line_of = {run: line.id for p in patches for line in p.lines for run in line.run_ids}
    # The corner tolerance classes every development of a pair at a node, here only; tau decides how exactly
    # a carrying corner or hinge pair closes on the chords of its runs (LAT-6a).
    offsets, levers, unmeasured, node_relations = _chord_offsets(index), _levers(index), [], {}
    for node, readings in _node_relations(index, samples).items():
        closed = []
        for reading in readings:
            relation = reading.relation
            if reading.developed:
                relation = _classified(relation, [angle_kind(angle) for angle in reading.developed],
                                       reading.developed, reading.deviations)
            relation, measured = _closed(relation, reading, offsets, levers)
            if not measured:
                unmeasured.append(f"{node}:{relation.first_run_id}:{relation.second_run_id}")
            closed.append(relation)
        node_relations[node] = tuple(closed)
    order = {line: key for view in views for line, key in view.order.items()}
    errors = {line: error for view in views for line, error in view.errors.items()}
    regions, group_by_line = _skeleton(patches, node_relations, line_of, order, errors)
    lengths = {line.id: line.length for p in patches for line in p.lines}
    vertices = defaultdict(set)
    for junction in relations.run_endpoint_junctions:
        vertices[junction.anchor_scaffold_node_id or junction.id].add(junction.source_vertex_id)
    rings = tuple(_holonomy(ring, lengths, line_of, index.runs, vertices)
                  for ring in _rings(patches, node_relations, line_of))
    diagnostics = () if not unmeasured else (Diagnostic(
        "LATTICE_CLOSURE_UNMEASURED", DiagnosticSeverity.WARNING,
        f"{len(unmeasured)} pair(s) carry a straight or right class, but a chord of their runs has no side face "
        "normal: no closure, their spine links are UNRESOLVED", "layer_3_relations.line_lattice",
        tuple(sorted(unmeasured))),)
    return MeshLattice(patches, node_relations, regions, group_by_line, rings, _defects(index), diagnostics)


class _Reading(NamedTuple):
    """A pair at a node before it is classed: its relation, the developments of its angle and their errors;
    ends: the pair's own two run ends; chord_ends: the run ends whose end segments the smallest development
    turns at (the two of a corner, or those of the two fans about a hinge); error: the error of that angle."""

    relation: LatticeRelation
    developed: tuple[float, ...] = ()
    deviations: tuple[float, ...] = ()
    ends: tuple = ()
    chord_ends: tuple = ()
    error: float = 0.


def _classified(pair, kinds, developed, deviations):
    """The kind of the smallest development; it carries only through straight hinge runs whose developments
    are all STRAIGHT or all RIGHT (DD-56: OTHER never carries, and two readings of one pair carry nothing).
    Rule C marks the pair when any development lies within its error (deviations) of the corner tolerance."""
    carries = pair.carries and len(set(kinds)) == 1 and kinds[0] is not RunCornerKind.OTHER
    return LatticeRelation(pair.kind, pair.first_run_id, pair.second_run_id, pair.angle, kinds[0], carries,
                           pair.hinge_chain_id, pair.node_id, pair.dihedral_kind, any(
                               angle_uncertain(corner_residual(angle), deviation)
                               for angle, deviation in zip(developed, deviations, strict=True)))


def _terminal_edge(e, role):
    """The source edge of a run at its START or END."""
    return e.source_edge_ids[0 if (role is PatchChainEndpointRole.START) == (e.orientation_sign > 0) else -1]


def _straight(first, second) -> bool:
    """A straight hinge run (DD-56): two sides over the same source edges, each a surface line on its patch."""
    return (first.shape_kind is PatchChainShapeKind.SURFACE_LINE and second.shape_kind is first.shape_kind
            and set(first.source_edge_ids) == set(second.source_edge_ids))


def _dihedral(index, first, second, edge):
    """The signed dihedral of the two sides of one source edge (convex > 0), the PatchAdjacency measure:
    the Layer 2 side normals at its segment about the first side's direction, and the sum of their angular
    errors. Nothing is stored, so a SEAM_SELF Chain or a slit makes no patch adjacent to itself."""
    normals, deviation = [], 0.
    for e in (first, second):
        i = e.segment_indices[e.source_edge_ids.index(edge)]
        side = index.geometry.patch_chain_facts.get(e.patch_chain_id)
        normals.append(side.segment_side_normals[i] if side and i < len(side.segment_side_normals) else None)
        deviation += sum(side.segment_side_normal_errors[i:i + 1]) if side else 0.  # none where not measured
    if None in normals:
        return None, 0.
    segment = index.geometry.chain_facts[first.parent_chain_id].segments[
        first.segment_indices[first.source_edge_ids.index(edge)]]
    return signed_dihedral(*normals, scale(segment.direction, first.orientation_sign)), deviation


def _node_relations(index: _Index, samples):
    """The relation of every pair of run ends at each node (G0 DD-56), developed about the hinges.

    A node is a ScaffoldNode, or a junction of runs inside a Chain (its bend).
    A fan is the corner of one patch at one vertex occurrence: its two run
    ends and their angle. Two ends along one source edge are partners (≡,
    SAME_CHAIN): the two sides of a Chain, or of a slit inside one pChain. Two
    ends whose fans hold partners are read across that hinge: each development
    is the sum of their corner angles to the hinge sides, zero where an end is
    the side itself. Yields a _Reading per pair, the developments not yet
    classed.
    """
    relations = index.relations
    ends_by_node = defaultdict(list)
    for junction in relations.run_endpoint_junctions:
        ends_by_node[junction.anchor_scaffold_node_id or junction.id].extend(
            (run, role) for run, role in junction.incident_run_endpoint_occurrences if run in index.runs)
    corner_of = {}
    for corner in relations.run_corner_relations:
        for end in ((corner.first_directional_evidence_id, corner.first_endpoint_role),
                    (corner.second_directional_evidence_id, corner.second_endpoint_role)):
            corner_of.setdefault(end, corner)
    tangents = {(s.directional_evidence_id, s.endpoint_role): s.tangent_away_from_vertex
                for s in samples}
    result = {}
    for node, found in ends_by_node.items():
        ends = list(dict.fromkeys(found))
        fans = {end: _fan(corner_of.get(end), end) for end in ends}
        partner = _partners(index, ends)
        result[node] = tuple(_pair(index, node, x, y, fans, partner, corner_of, tangents)
                             for i, x in enumerate(ends) for y in ends[i + 1:])
    return result


def _fan(corner, end):
    """The run ends of the corner an end belongs to, and its angle."""
    if corner is None:
        return (end,), None
    return ((corner.first_directional_evidence_id, corner.first_endpoint_role),
            (corner.second_directional_evidence_id, corner.second_endpoint_role)), corner.interior_angle_sum


def _partners(index, ends):
    """Ends of two runs along the same source edge at the node: the two sides of a Chain, or of a slit."""
    by_edge = defaultdict(list)
    for end in ends:
        by_edge[_terminal_edge(index.runs[end[0]], end[1])].append(end)
    partner = {}
    for found in by_edge.values():
        for i, x in enumerate(found):
            for y in found[i + 1:]:
                if x[0] != y[0] and x not in partner and y not in partner:
                    partner[x], partner[y] = y, x
    return partner


def _pair(index, node, x, y, fans, partner, corner_of, tangents) -> _Reading:
    first, second = index.runs[x[0]], index.runs[y[0]]
    if partner.get(x) == y:
        angle, deviation = _dihedral(index, first, second, _terminal_edge(first, x[1]))
        return _Reading(LatticeRelation(
            LatticeRelationKind.SAME_CHAIN, x[0], y[0], angle, None, _straight(first, second), first.parent_chain_id,
            node, None if angle is None else classify_dihedral(angle, deviation),
            angle is not None and uncertain_near(abs(angle), deviation)), ends=(x, y))
    corner = corner_of.get(x)
    if corner is not None and corner is corner_of.get(y):
        return _Reading(LatticeRelation(LatticeRelationKind.CORNER, x[0], y[0], corner.interior_angle_sum, corner.kind,
                                        corner.kind is not RunCornerKind.OTHER, None, node, uncertain=corner.uncertain),
                        ends=(x, y), chord_ends=(x, y), error=index.corner_error.get(corner.id, 0.))
    (x_fan, x_angle), (y_fan, y_angle) = fans[x], fans[y]
    links = [(a, partner[a]) for a in x_fan if partner.get(a) in y_fan]
    straight = [(a, b) for a, b in links if _straight(index.runs[a[0]], index.runs[b[0]])]
    chain, developed, deviations, chord_ends = None, (), (), ()
    if links:
        # Each development with its hinge and error, the smallest first: the record does not depend on the order
        # of ends. A corner adds its angle and its error, an end that is the hinge side itself adds neither.
        x_error, y_error = (index.corner_error.get(corner_of[end].id, 0.) if end in corner_of else 0.
                            for end in (x, y))
        readings = sorted((fsum((0. if x == a else x_angle, 0. if y == b else y_angle)),
                           index.runs[a[0]].parent_chain_id, (0. if x == a else x_error) + (0. if y == b else y_error),
                           (() if x == a else (x, a)) + (() if y == b else (b, y)))
                          for a, b in straight or links)
        developed, chain = tuple(angle for angle, _, _, _ in readings), readings[0][1]
        deviations = tuple(deviation for _, _, deviation, _ in readings)
        chord_ends = readings[0][3]
    elif x in tangents and y in tangents:
        developed = (angle_between(tangents[x], tangents[y]),)
        deviations = (_end_deviation(index, x) + _end_deviation(index, y),)
    kind = LatticeRelationKind.ACROSS_HINGE if straight else LatticeRelationKind.AT_NODE
    return _Reading(LatticeRelation(kind, x[0], y[0], developed[0] if developed else None, None,
                                    bool(straight and developed), chain, node),
                    developed, deviations, (x, y), chord_ends if straight else (), deviations[0] if deviations else 0.)


def _end_deviation(index, end):
    """The angular error of a run's tangent at one end: the direction error of its terminal Layer 2 segment."""
    e = index.runs[end[0]]
    return index.direction_error(e, e.segment_indices[e.source_edge_ids.index(_terminal_edge(e, end[1]))])


# =========================================================================== the closure on a long base (LAT-6a)


def _turn_about(u, v, normal):
    """The angle from u to v about a unit normal, both projected on its plane (counterclockwise positive)."""
    u, v = (subtract(w, scale(normal, dot(w, normal))) for w in (u, v))
    return atan2(dot(cross(u, v), normal), dot(u, v))


def _chord_offsets(index: _Index):
    """Per run, read once when a closure asks for it: the angle from its first and from its last segment to its
    chord, each in the plane of that segment's side face (counterclockwise about its Layer 2 side normal: a left
    turn of the walk, DD-51), and the error of the chord's direction; None where an end segment has no side
    normal or the chord is zero.

    A run of one segment is its own chord: no offset and no error (a second count of the corner's error).
    Otherwise the error is the larger direction error of the two end segments and their position errors over
    the chord.
    """
    geometry, offsets = index.geometry, {}

    def offset(run):
        if run in offsets:
            return offsets[run]
        e = index.runs[run]
        facts = geometry.chain_facts.get(e.parent_chain_id)
        side = geometry.patch_chain_facts.get(e.patch_chain_id)
        order = e.segment_indices[::e.orientation_sign]
        normals = side.segment_side_normals if side else ()
        ends = [normals[i] if i < len(normals) else None for i in (order[0], order[-1])]
        offsets[run] = None
        if facts is None or None in ends:
            return None
        segments = facts.segments
        chord = [0., 0., 0.]
        for i in order:
            for k in range(3):
                chord[k] += segments[i].vector[k] * e.orientation_sign
        span = length(chord)
        if not span:
            return None
        first, last = segments[order[0]], segments[order[-1]]
        error = 0. if len(order) == 1 else (
            max(first.direction_error, last.direction_error)
            + (first.direction_error * first.length + last.direction_error * last.length) / span)
        offsets[run] = (_turn_about(scale(first.vector, e.orientation_sign), chord, ends[0]),
                        _turn_about(scale(last.vector, e.orientation_sign), chord, ends[1]), error)
        return offsets[run]

    return offset


def _levers(index: _Index):
    """The lever of a straight pair across a hinge, by (arriving run, leaving run, hinge Chain): the shorter
    Chain over the longer where both runs lie on whole surface lines (one SURFACE_LINE span on their use)
    and one family crossing joins them across that hinge (scaffold_rails.family_contacts)."""
    relations = index.relations
    whole = {use for use, spans in relations.patch_chain_spans.items()
             if len(spans) == 1 and spans[0].kind is PatchChainShapeKind.SURFACE_LINE}
    crossings = Counter((left.id, right.id, c.shared_chain_id) for left, right, c in family_contacts(relations)
                        if c.shared_chain_id is not None)
    chains, levers = index.geometry.chain_facts, {}
    for (left, right, hinge), count in crossings.items():
        a, b = index.runs[left], index.runs[right]
        if count == 1 and a.patch_chain_id in whole and b.patch_chain_id in whole:
            lengths = chains[a.parent_chain_id].length, chains[b.parent_chain_id].length
            levers[left, right, hinge] = min(lengths) / max(lengths)
    return levers


def _closed(relation, reading: _Reading, offsets, levers):
    """The relation with its closure on a long base (LatticeClosure) where it is a CORNER or ACROSS_HINGE pair
    that carries STRAIGHT or RIGHT, and whether its chords were measured."""
    if (relation.kind not in (LatticeRelationKind.CORNER, LatticeRelationKind.ACROSS_HINGE)
            or not relation.carries or not reading.chord_ends
            or relation.angle_kind not in (RunCornerKind.STRAIGHT, RunCornerKind.RIGHT)):
        return relation, True
    measured = [offsets(run) for run, _ in reading.chord_ends]
    if None in measured:
        return relation, False
    angle, error = relation.angle, reading.error
    for (_, role), (start, end, chord_error) in zip(reading.chord_ends, measured, strict=True):
        # A run that arrives at the node turns to its chord at its END, a run that leaves at its START.
        angle += end if role is PatchChainEndpointRole.END else -start
        error += chord_error
    lever = 1.
    if relation.kind is LatticeRelationKind.ACROSS_HINGE and relation.angle_kind is RunCornerKind.STRAIGHT:
        (x, x_role), (y, y_role) = reading.ends
        arriving, leaving = (x, y) if x_role is PatchChainEndpointRole.END else (y, x)
        if {x_role, y_role} == {PatchChainEndpointRole.END, PatchChainEndpointRole.START}:
            lever = levers.get((arriving, leaving, relation.hinge_chain_id), 1.)
    residual = development_residual(angle, relation.angle_kind) * lever
    closure = LatticeClosure(angle, error, residual, lever, structural_match(residual, error * lever),
                             uncertain_near(residual, error * lever))
    return LatticeRelation(relation.kind, relation.first_run_id, relation.second_run_id, relation.angle,
                           relation.angle_kind, relation.carries, relation.hinge_chain_id, relation.node_id,
                           relation.dihedral_kind, relation.uncertain, closure), True


def _holonomy(ring: LatticeRing, lengths, line_of, runs, vertices) -> LatticeRing:
    """The ring with its holonomy (display only): walked from the line its first and last relations share by
    the lengths of its lines, turning at each relation by pi minus its closure angle (left of a run that
    arrives at the node, right of one that leaves it), the rotation of the return and its sideways drift over
    the perimeter."""
    relations = ring.relations
    if not relations or any(r.closure is None for r in relations):
        return ring
    ends = [line_of.get(run) for run in (relations[0].first_run_id, relations[0].second_run_id)]
    shared = [line for line in (line_of.get(relations[-1].first_run_id), line_of.get(relations[-1].second_run_id))
              if line in ends]
    current = shared[0] if shared else ends[0]
    heading = x = y = perimeter = 0.
    for relation in relations:
        arriving, leaving = relation.first_run_id, relation.second_run_id
        if line_of.get(arriving) != current:
            arriving, leaving = leaving, arriving
        e, at = runs[arriving], vertices.get(relation.node_id, ())
        if line_of.get(arriving) != current or (e.end_source_vertex_id in at) == (e.start_source_vertex_id in at):
            return ring
        x += lengths[current] * cos(heading)
        y += lengths[current] * sin(heading)
        perimeter += lengths[current]
        heading += (pi - relation.closure.angle) * (1 if e.end_source_vertex_id in at else -1)
        current = line_of.get(leaving)
    return replace(ring, rotation=heading, drift=y / perimeter if perimeter else None)


def _skeleton(patches, node_relations, line_of, order, errors=None):
    """Supports joined across straight hinge runs; one colouring per region without an odd cycle.

    The root of a region is its heaviest support by tier, a tie by the source order of its seed line."""
    support_of, group_of, weight, seed_of, keys, weight_error, marked = {}, {}, {}, {}, [], {}, {}
    errors = errors or {}
    for p in patches:
        for i, support in enumerate(p.supports):
            key = (p.patch_id, i)
            keys.append(key)
            seed_of[key] = support.seed_line_id
            marked[key] = support.uncertain
            weight[key] = fsum(line.length for line in p.lines if line.support == i)
            weight_error[key] = fsum(errors.get(line.id, 0.) for line in p.lines if line.support == i)
        for line in p.lines:
            if line.support is not None and line.group is not None:
                support_of[line.id], group_of[line.id] = (p.patch_id, line.support), line.group
    tops, tier_marks = {}, {}
    strength = _snap(weight, weight_error, tops, tier_marks)
    rank = {key: (-strength[key], order[seed_of[key]], i) for i, key in enumerate(keys)}
    edges = defaultdict(list)
    for relations in node_relations.values():
        for relation in relations:
            first, second = line_of.get(relation.first_run_id), line_of.get(relation.second_run_id)
            if (relation.kind is LatticeRelationKind.CORNER or relation.parity is None
                    or first not in support_of or second not in support_of):
                continue
            flip = group_of[first] ^ group_of[second] ^ relation.parity
            a, b = support_of[first], support_of[second]
            edges[a].append((b, flip, relation))
            if a != b:
                edges[b].append((a, flip, relation))
    regions, group_by_line, seen = [], {}, set()
    for start in keys:
        if start in seen:
            continue
        component, queue = [start], deque([start])
        seen.add(start)
        while queue:
            for other, _, _ in edges.get(queue.popleft(), ()):
                if other not in seen:
                    seen.add(other)
                    component.append(other)
                    queue.append(other)
        root = _strongest(component, rank)
        flips, odd = _flips(root, edges, line_of)
        inside = set(component)
        tied = [marked[key] for key in component if tops[key] == tops[root]]  # the root is a tie by seed order
        regions.append(SkeletonRegion(tuple(key for key in keys if key in inside), seed_of[root], odd,
                                      tier_marks[tops[root]] or any(tied)))
        for line, key in support_of.items():
            if key in inside:
                group_by_line[line] = group_of[line] ^ (0 if odd else flips[key])
    return tuple(regions), group_by_line


def _flips(root, edges, line_of):
    """Two-colour the supports of a region from its strongest; the first contradiction is the witness."""
    flips, parent, queue = {root: 0}, {root: None}, deque([root])
    odd = None
    while queue:
        key = queue.popleft()
        for other, flip, relation in edges.get(key, ()):
            if other not in flips:
                flips[other], parent[other] = flips[key] ^ flip, (key, relation)
                queue.append(other)
            elif odd is None and flips[other] != flips[key] ^ flip:
                cycle = _witness(parent, key, other, relation)
                odd = LatticeOddCycle(tuple(dict.fromkeys(line_of[run] for r in cycle.relations
                                                          for run in (r.first_run_id, r.second_run_id))),
                                      cycle.relations)
    return flips, odd


def _rings(patches, node_relations, line_of):
    """Lines that return to themselves through STRAIGHT relations, in a patch or across straight hinge runs.

    A STRAIGHT pair across a hinge continues one line into another only where
    both end there: a run that goes on in its own line through the node (a
    corner of the line at the node) does not end there, as where the lines on
    the two sides of a bent seam overlap. relations: the continuations on the
    path of the cycle, then the closing one.
    """
    rings = [LatticeRing((line.id,), ()) for p in patches for line in p.lines if line.closed]
    parent, tree = {}, defaultdict(list)
    for relations in node_relations.values():
        through = {run for r in relations if r.kind is LatticeRelationKind.CORNER
                   and line_of.get(r.first_run_id) == line_of.get(r.second_run_id)
                   for run in (r.first_run_id, r.second_run_id)}
        for relation in relations:
            if (relation.kind is not LatticeRelationKind.ACROSS_HINGE or relation.parity != 0
                    or relation.first_run_id in through or relation.second_run_id in through):
                continue
            first, second = line_of.get(relation.first_run_id), line_of.get(relation.second_run_id)
            if first is None or second is None:
                continue
            if _root(parent, first) == _root(parent, second):
                path = _tree_path(tree, first, second) + (relation,)
                rings.append(LatticeRing(tuple(dict.fromkeys(
                    line_of[run] for r in path for run in (r.first_run_id, r.second_run_id))), path,
                    any(r.uncertain for r in path)))
                continue
            parent[_root(parent, first)] = _root(parent, second)
            tree[first].append((second, relation))
            tree[second].append((first, relation))
    return tuple(rings)


def _tree_path(tree, start, goal):
    """The relations on the forest path from start to goal."""
    previous, queue = {start: None}, deque([start])
    while queue and goal not in previous:
        node = queue.popleft()
        for other, relation in tree.get(node, ()):
            if other not in previous:
                previous[other] = (node, relation)
                queue.append(other)
    relations, node = [], goal
    while previous[node] is not None:
        node, relation = previous[node]
        relations.append(relation)
    return tuple(reversed(relations))


def _edge_sides(relations, geometry):
    """The PatchChain sides of every source edge on a patch boundary and its two source vertices."""
    sides, ends = defaultdict(int), {}
    for e in relations.patch_chain_directional_evidence:
        segments = geometry.chain_facts[e.parent_chain_id].segments
        for i in e.segment_indices:
            sides[segments[i].source_edge_id] += 1
            ends[segments[i].source_edge_id] = (segments[i].start_source_vertex_id, segments[i].end_source_vertex_id)
    return sides, ends


def mesh_border(relations, geometry) -> frozenset:
    """The source vertices on the border of the mesh or of the selection: on a source edge with one side."""
    sides, ends = _edge_sides(relations, geometry)
    return frozenset(v for edge, count in sides.items() if count == 1 for v in ends[edge])


def _defects(index: _Index):
    """The angle defect of every vertex on a patch boundary inside the mesh (DD-56), by source vertex id.

    Such a vertex lies on a source edge with two sides or more (a seam, a
    SEAM_SELF Chain, a slit) and on no edge with one side (the border of the
    mesh or of the selection): the whole rim of a closed Chain, wherever its
    use starts. 2 pi minus the face angles of all its patches, with their
    Layer 2 error.
    """
    geometry = index.geometry
    sides, ends = _edge_sides(index.relations, geometry)
    inner = {v for edge, count in sides.items() if count > 1 for v in ends[edge]}
    inner -= {v for edge, count in sides.items() if count == 1 for v in ends[edge]}
    fans = defaultdict(list)
    for fan in geometry.local_face_fan_facts.values():
        if fan.source_vertex_id in inner:
            fans[fan.source_vertex_id].append(fan)
    node_at = {}
    for junction in index.relations.run_endpoint_junctions:
        node_at.setdefault(junction.source_vertex_id, junction.anchor_scaffold_node_id or junction.id)
    return tuple(NodeDefect(vertex, 2 * pi - fsum(f.interior_angle_sum for f in fans[vertex]),
                            fsum(f.angle_error_radians for f in fans[vertex]), node_at.get(vertex))
                 for vertex in sorted(fans))


# =========================================================================== shared with the solver


def boundary_normals(runs, geometry):
    """Keep patch normals where every boundary step preserves its length in projection."""
    normals = {patch: normalize(geometry.patch_facts[patch].normal) for patch in {e.patch_id for e in runs}}
    seen = set()
    for e in runs:
        key = e.patch_id, e.parent_chain_id
        if key in seen or e.patch_id not in normals:
            continue
        seen.add(key)
        normal = normals[e.patch_id]
        segments = geometry.chain_facts[e.parent_chain_id].segments
        if (not segments or dot(normal, normal) < EPSILON
                or not all(keeps_projected_length(dot(s.vector, normal), s.length) for s in segments)):
            del normals[e.patch_id]
    return normals


def chord_errors(runs, geometry):
    """A physical chord may contradict a right turn only on a measured straight span.

    The solver's metric (layer_5_runtime/skeleton.py): the lattice reads no chord (DD-56).
    """
    errors = {}
    for e in runs:
        if e.shape_kind is not PatchChainShapeKind.SURFACE_LINE:
            continue
        segments = geometry.chain_facts[e.parent_chain_id].segments
        errors[e.id] = 0. if len(e.segment_indices) == 1 else max_station_error(segments, e.segment_indices)
    return errors


def surface_support(runs, line_of, lengths, stitched, fixed_uses):
    """Only a measured side or the very same sewn span can justify stations.

    A single tangent can carry a corner. A run of tangents on the same
    curve cannot inherit a straight layout from that corner, nor from
    another side that happens to continue the same island line.
    """
    fixed = [e for e in runs if e.shape_kind is PatchChainShapeKind.SURFACE_LINE or e.patch_chain_id in fixed_uses]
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
        if e.shape_kind is PatchChainShapeKind.SURFACE_LINE or e.patch_chain_id in fixed_uses:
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


def _support_seed(lengths, edges, parallels):
    """Rank each connected component once, counting only supported lengths."""
    seen = set()
    visited = set()
    choices = []
    for start in lengths:
        if start in seen:
            continue
        pending = [start]
        seen.add(start)
        members = []
        while pending:
            line = pending.pop()
            if line in lengths:
                members.append(line)
            neighbours = list(edges.get(line, ()))
            for peers, _ in parallels.get(line, ()):
                if peers not in visited:
                    visited.add(peers)
                    neighbours.extend(other for other, _ in peers)
            for other in neighbours:
                if other not in seen:
                    seen.add(other)
                    pending.append(other)
        choices.append((fsum(lengths[line] for line in members), members))
    weight = max(total for total, _ in choices)
    candidates = [line for total, lines in choices if isclose(total, weight) for line in lines]
    longest = max(lengths[line] for line in candidates)
    return min(line for line in candidates if isclose(lengths[line], longest))


def _components(lengths, edges, parallels):
    """The components of corners and parallels among the given lines with two lines or more, in their order."""
    seen, found = set(), []
    for start in lengths:
        if start in seen:
            continue
        pending, members = [start], []
        seen.add(start)
        while pending:
            line = pending.pop()
            members.append(line)
            neighbours = list(edges.get(line, ()))
            neighbours.extend(other for peers, _ in parallels.get(line, ()) for other, _ in peers)
            for other in neighbours:
                if other not in seen and other in lengths:
                    seen.add(other)
                    pending.append(other)
        if len(members) > 1:
            found.append(members)
    return found


def _parallel_sets(group, directions, drift):
    """A coarse alignment can contain multiple directions. Measure each
    against its longest members, never by chaining near-parallel pairs.
    Tied supports must agree on the entire set of tied witnesses.
    """
    pending = sorted(group, key=lambda e: -e.length)
    while len(pending) > 1:
        strongest = {directions[e.id] for e in pending if isclose(e.length, pending[0].length)}
        votes = defaultdict(list)
        for e in pending:
            d = directions[e.id]
            support = frozenset(k for k in strongest if length(cross(k, d)) * e.length <= drift)
            votes[support].append(e)
        pending = votes.pop(frozenset(), [])
        for support, members in votes.items():
            if len(members) > 1 and support.issubset(directions[e.id] for e in members):
                yield members


def _parallel_targets(memberships, group, sent):
    """Send each direction once. On a fold the source loop waits for another loop to confirm it."""
    for peers, loop in memberships:
        key = peers, group
        if key not in sent:
            sent[key] = loop
            yield from (line for line, witness in peers if loop is None or witness != loop)
        elif sent[key] is not None and sent[key] != loop:
            remaining = sent[key]
            sent[key] = None
            yield from (line for line, witness in peers if witness == remaining)


def partition_lines(runs, line_of, lengths, corners, bridged=(), *, anchor=None, chords=(), drift=0.,
                    alignment_by_run=None, flat=(), patch_facts=None, rank=None, components=None, peers=None):
    """Return the two groups relative to the strongest support, or None on conflict.

    Every Layer 3 RIGHT corner and bridged corner between two lines ties
    them: a line of such a corner keeps a group or is named in a conflict,
    never dropped. A caller that disproves a corner by its own measure (the
    Layer 5 chord veto, frame_free.veto_right_corners) leaves it out of
    corners and names it (LAT-4, K6). Chords and drift serve the parallels:
    on a flat outline parallel members of the same alignment can tie
    otherwise disconnected stretches. Across a fold, compare only distinct
    loops along a common tangent to all faces of the patch. This direction
    is invariant under transport about each hinge.

    The lattice (G0 DD-56) passes rank and peers: lengths snapped to their
    tiers, and the parallel classes of its patch (lines whose runs agree
    within the corner tolerance), each class one group. With rank every
    component of corners and parallels with two lines or more is partitioned
    from the line rank orders first; components receives (seed, lines) of each
    in the order of lengths. Without rank only the strongest support is
    partitioned, from the anchor when one is given.
    """
    if not lengths:
        return {}
    members = {e.id: e for e in runs if e.id in line_of}
    edges = defaultdict(set)

    pairs = [(c.first_directional_evidence_id, c.second_directional_evidence_id, c)
             for c in corners if c.kind is RunCornerKind.RIGHT]
    pairs.extend((c.arriving_directional_evidence_id, c.leaving_directional_evidence_id, c) for c in bridged)
    directions = {key: normalize(e.direction) for key, e in members.items() if key in chords}
    for a, b, _ in pairs:
        if a not in members or b not in members:
            continue
        first, second = line_of[a], line_of[b]
        if first != second:
            edges[first].add(second)
            edges[second].add(first)

    parallels = defaultdict(list)
    for lines in peers or ():
        key = frozenset((line, None) for line in lines)
        for line in lines:
            parallels[line].append((key, None))
    if alignment_by_run:
        by_alignment = defaultdict(list)
        for key in directions:
            if key in alignment_by_run:
                by_alignment[members[key].patch_id, alignment_by_run[key]].append(members[key])
        for (patch, _), group in by_alignment.items():
            if patch not in flat:
                if len({e.loop_id for e in group}) < 2:
                    continue
                # A long oblique return can share a coarse alignment with
                # true generators. Rank only directions supported by the surface.
                normals = patch_facts[patch].face_normals
                group = [e for e in group if normals and all(
                    structural_match(abs(dot(directions[e.id], n)), error)
                    for n, error in normals)]
            for parallel in _parallel_sets(group, directions, drift):
                aligned = frozenset((line_of[e.id], None if patch in flat else e.loop_id) for e in parallel)
                if patch not in flat and len({loop for _, loop in aligned}) < 2:
                    continue
                for line, loop in aligned:
                    parallels[line].append((aligned, loop))

    if rank is None:
        seeds = [anchor if anchor is not None else _support_seed(lengths, edges, parallels)]
    else:
        found = [(_strongest(lines, rank), lines) for lines in _components(lengths, edges, parallels)]
        if components is not None:
            components.extend(found)
        seeds = [seed for seed, _ in found]
    # Decide a line only after its stronger neighbours. Equal candidates
    # that contradict each other cannot be distinguished by their IDs.
    groups = {}
    sent = {}
    for seed in seeds:
        pending = [(-lengths.get(seed, 0.), seed, 0)]
        while pending:
            priority = pending[0][0]
            votes = {}
            while pending and isclose(pending[0][0], priority):
                _, line, group = heappop(pending)
                votes[line] = group if votes.get(line, group) == group else None
            if len(votes) == 1:
                groups.update(votes)
            else:
                # Check simultaneous proposals against the same unchanged votes.
                witnesses = defaultdict(set)
                for line, group in votes.items():
                    if group is not None:
                        for peers, loop in parallels.get(line, ()):
                            witnesses[peers, group].add(loop)
                for line in sorted(votes):
                    group = votes[line]
                    if group is None or any(votes.get(other) == group for other in edges.get(line, ())):
                        groups[line] = None
                        continue
                    for peers, loop in parallels.get(line, ()):
                        opposite = witnesses.get((peers, group ^ 1))
                        if opposite and (loop is None or opposite != {loop}):
                            group = None
                            break
                    groups[line] = group
            for line in votes:
                group = groups[line]
                if group is None:
                    continue
                for proposal, targets in ((group ^ 1, edges.get(line, ())),
                                          (group, _parallel_targets(parallels.get(line, ()), group, sent))):
                    for other in targets:
                        if other not in groups:
                            heappush(pending, (-lengths.get(other, 0.), other, proposal))
    return groups
