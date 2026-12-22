"""
Layer: 3 - Relations

Rules:
- Partition a cut view of the lines by relative direction, independently of placement.
- Only the supplied occurrences take part. A contradiction propagates no direction.
- Groups are local to this view. They carry neither a sign nor a coordinate.
- The lattice (G0 DD-56) reads only the relation snapshot, the Layer 2 facts and the
  Layer 0 edge order: no drift or solver metric, plan, solver mode, feature or filter. It is built
  last in build_relation_snapshot and stored as RelationSnapshot.line_lattice; every reader
  reads that record. Where a strip is straightened, Layer 4 reads the patch of its declared form as
  records of the declaration (form.form_relations): no second lattice. Every pair has a relation; whether it carries a
  group is a separate field. Conflicts (an odd cycle inside a patch) are named, never resolved.
- By rule C a tolerance alone decides a relation of the lattice. Lengths within the
  line tolerance tie and a tie is decided by source order (the smallest Layer 0 edge
  index), never by float noise or by an id.
  The measurement error only marks a relation or the seed of a support (by its
  length tier) UNCERTAIN; no decision reads the mark (test_rule_c_mark).
"""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass, field
from enum import Enum
from heapq import heappop, heappush
from itertools import combinations
from math import atan2, fsum, pi
from typing import Mapping, NamedTuple

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.ids import ChainId, PatchId
from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import SelfSeamKind, SurfaceModel
from scaffold_core.layer_1_topology.queries import self_seam_kinds
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot
from scaffold_core.layer_2_geometry.measures import (
    EPSILON, add, angle_between, cross, dot, length, normalize, scale,
    signed_dihedral, subtract,
)
from scaffold_core.layer_3_relations.model import (
    DihedralKind,
    PatchChainDirectionalEvidence,
    PatchChainEndpointRole,
    PatchChainShapeKind,
    RelationSnapshot,
    RunCornerKind,
)
from scaffold_core.layer_3_relations.roundoff import (
    angle_kind, angle_match, angle_uncertain, classify_dihedral, corner_residual, development_residual,
    keeps_projected_length, nearest_right, order_uncertain, projection_measure, relative_match, relative_uncertain,
    straight_chord_error, structural_match, uncertain_near, uncertain_within, vector_angle,
)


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
    """How exactly a pair closes on a long base (G0 DD-56): its development on the chords of its runs.

    angle: the development of the pair (its corner fans, or the two fans about the straight hinge runs) with
    the end segment of each run at the node replaced by the chord of its run. The run is unrolled face by face
    about the vertices it passes (Layer 2 segment_fan_normals): a turn of the run on the surface turns its
    chord, a fold of the surface under it and a kink out of a noisy or non-planar face do not. A run of one
    segment is its own chord. residual: |angle - the target of the pair's class| (pi or the right angle).
    exact: the residual is within tau (rule C: structural_match); the error of the fans and the chords only marks it
    (uncertain). No relation of the lattice reads it: the spine links do.
    """

    angle: float
    residual: float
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
    and for such a pair whose chords cannot be measured (a face without a
    normal beside a run: MeshLattice names it LATTICE_CLOSURE_UNMEASURED). It changes no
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
    """A line: the runs of one patch that go on into each other (_steps), in the order of the walk.

    Its group stays in its patch.
    """

    id: str
    run_ids: tuple[str, ...]
    group: int | None
    support: int | None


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
    carrying pairs inside the patch between different lines. main_line_id:
    the strongest line, in a support or not (the longest; a tie by source order).
    """

    patch_id: PatchId
    lines: tuple[LatticeLine, ...]
    supports: tuple[LatticeSupport, ...]
    relations: tuple[LatticeRelation, ...] = ()
    main_line_id: str | None = None


@dataclass(frozen=True)
class MeshLattice:
    """The lattice of a mesh: patch lattices and the relations of every pair at each node. following: the run
    each run goes on into at its END and the hinge Chain between them, None inside a patch (_steps)."""

    patches: tuple[PatchLattice, ...]
    node_relations: Mapping[str, tuple[LatticeRelation, ...]]
    following: Mapping[str, tuple[str, ChainId | None]] = field(default_factory=dict)
    diagnostics: tuple[Diagnostic, ...] = ()

    @property
    def direction_by_run(self) -> dict[str, tuple]:
        """The direction of every run inside its patch: the patch, the support of its line and its group there. A
        line without a group stands for itself."""
        return {run: (p.patch_id, line.id, None) if line.group is None else (p.patch_id, line.support, line.group)
                for p in self.patches for line in p.lines for run in line.run_ids}


# =========================================================================== one index per mesh


def source_order(
    runs: tuple[PatchChainDirectionalEvidence, ...],
    topology: SurfaceModel,
    source: SourceMeshSnapshot | None,
) -> dict[str, tuple[int, ...]]:
    """The source order of runs (DD-56, LAT-4), one definition for the lattice and the plan; never an id.

    The smallest Layer 0 edge index of a run; the two sides of one Chain share it, so then the smallest Layer 0
    face index of the run's patch, the loop's place in its patch, the use's place in the loop and the run's place
    on its use's walk. Without the source the edge and face keys tie and the rest decides.
    """
    edge_index = {edge: i for i, edge in enumerate(source.edges)} if source is not None else {}
    face_index = {face: i for i, face in enumerate(source.faces)} if source is not None else {}
    first_face = {patch_id: min((face_index[face] for face in patch.source_face_ids if face in face_index),
                                default=len(face_index)) for patch_id, patch in topology.patches.items()}
    loop_place = {loop_id: i for patch in topology.patches.values() for i, loop_id in enumerate(patch.loop_ids)}
    walk = defaultdict(int)
    order = {}
    for e in runs:
        first_edge = min((edge_index[edge] for edge in e.source_edge_ids if edge in edge_index), default=len(edge_index))
        order[e.id] = (first_edge, first_face.get(e.patch_id, len(face_index)), loop_place.get(e.loop_id, 0),
                       e.position_in_loop, walk[e.patch_chain_id])
        walk[e.patch_chain_id] += 1
    return order


def chain_order(topology: SurfaceModel, source: SourceMeshSnapshot) -> dict[ChainId, int]:
    """The source order of Chains: their smallest Layer 0 edge index, the first key of source_order.

    The one witness that parts seams no measure can part. Two Chains share no edge, so it never ties.
    """
    edge_index = {edge: i for i, edge in enumerate(source.edges)}
    return {key: min(edge_index[edge] for edge in chain.source_edge_ids) for key, chain in topology.chains.items()}


class _Index:
    """Runs, corners and source order by patch, built once for a mesh."""

    def __init__(self, relations: RelationSnapshot, geometry: GeometryFactSnapshot, topology: SurfaceModel, source):
        self.relations, self.geometry = relations, geometry
        self.runs = {e.id: e for e in relations.patch_chain_directional_evidence}
        self.steps = _steps(relations, topology)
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
        # The measurement errors that rule C marks with: the corners hold theirs; here those of the interior turns
        # of each curved span, by its runs (the path of a bridged corner).
        self.corner_by_id = {c.id: c for c in relations.run_corner_relations}
        self.turn_error = {tuple(span.directional_evidence_ids): fsum(e for _, e in span.measured_turns)
                           for spans in relations.patch_chain_spans.values() for span in spans}
        self.order = source_order(relations.patch_chain_directional_evidence, topology, source)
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
    """The item rank orders first: the longest line by tier, a tie by source order."""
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


# =========================================================================== how a line goes on


def _steps(relations: RelationSnapshot, topology: SurfaceModel) -> dict[str, tuple[str, ChainId | None]]:
    """The one run each run may go on into at its END, and the hinge Chain it would cross (None inside a patch).

    The one rule of how a line goes on (G0 DD-56); _node_relations keeps the steps whose pair is STRAIGHT
    (MeshLattice.following), so a run has one next run and one before it at most. Inside a patch a line goes on into
    the next run of its loop over a STRAIGHT corner, but not from a tangent into the bend of its own use: the two
    ends of a sampled bend are not one line. Where it does not, the next run of the loop may be a hinge run between
    two patches, straight or bent, whose other side covers the same source edges: the step leads into the run after
    that side, unless the patch behind both runs turns (_turns_behind). Nothing goes on
    into or out of a SEAM_SELF Chain with two sides: a rim never continues through its seam. A slit is no such Chain.
    """
    runs = {e.id: e for e in relations.patch_chain_directional_evidence}
    seams = {chain for chain, kind in self_seam_kinds(topology).items() if kind is SelfSeamKind.TWO_SIDES}
    corner = {c.first_directional_evidence_id: c for c in relations.run_corner_relations
              if runs[c.first_directional_evidence_id].parent_chain_id not in seams}
    steps = {}
    for a, c in corner.items():
        first, second = runs[a], runs[c.second_directional_evidence_id]
        bend = (first.patch_chain_id == second.patch_chain_id and first.shape_kind is not second.shape_kind
                and PatchChainShapeKind.SURFACE_CURVE in (first.shape_kind, second.shape_kind))
        if c.kind is RunCornerKind.STRAIGHT and not bend and second.parent_chain_id not in seams:
            steps[a] = second.id, None
    other = _other_sides(relations, runs)
    for a, c in corner.items():
        hinge = c.second_directional_evidence_id
        out = corner.get(other.get(hinge))
        if out is None or a in steps:
            continue
        b = out.second_directional_evidence_id
        if runs[b].parent_chain_id not in seams and not _turns_behind(a, b, other, corner, runs, topology):
            steps[a] = b, runs[hinge].parent_chain_id
    return steps


def is_straight_hinge(geometry: GeometryFactSnapshot, chain_id, sides) -> bool:
    """Whether a Chain is one straight 3D line on every side: rigid transport turns about nothing else. sides: the
    runs of each of its uses."""
    facts = geometry.chain_facts.get(chain_id)
    if facts is None or straight_chord_error(facts) is None:
        return False
    whole, sides = tuple(s.segment_index for s in facts.segments), tuple(sides)
    return bool(sides) and all(len(runs) == 1 and runs[0].shape_kind is PatchChainShapeKind.SURFACE_LINE
                               and runs[0].segment_indices == whole for runs in sides)


def _other_sides(relations, runs) -> dict[str, str]:
    """Per run of a Chain between two patches the run on its other side along the same source edges, if it is cut so."""
    hinges = {adjacency.chain_id for adjacency in relations.patch_adjacencies.values()}
    sides = defaultdict(list)
    for e in runs.values():
        if e.parent_chain_id in hinges:
            sides[frozenset(e.source_edge_ids)].append(e)
    return {e.id: f.id for pair in sides.values() if len(pair) == 2 for e, f in (pair, pair[::-1])}


def _turns_behind(a, b, other, corner, runs, topology) -> bool:
    """Whether one patch behind two runs turns there: both are whole Chains, and their other sides meet at a corner
    that is not STRAIGHT. The rim of a capped box is the border of its cap too. A polygonal cap does not count: it
    is the border of one Chain that bends, not a patch that turns between two."""
    behind = corner.get(other.get(b))
    return (behind is not None and behind.second_directional_evidence_id == other.get(a)
            and behind.kind is not RunCornerKind.STRAIGHT
            and all(len(runs[run].source_edge_ids) == len(topology.chains[runs[run].parent_chain_id].source_edge_ids)
                    for run in (a, b)))


def walks(runs, following):
    """The maximal walks over the runs (ids): each the runs in walk order, and whether it returns to its first run.

    A walk that returns starts at its first run in the order given."""
    inside = set(runs)
    reached = {following[run] for run in runs if run in following}
    seen = set()
    for first in (*(run for run in runs if run not in reached), *runs):
        walk, run = [], first
        while run in inside and run not in seen:
            seen.add(run)
            walk.append(run)
            run = following.get(run)
        if walk:
            yield tuple(walk), run == first


# =========================================================================== the lattice of one patch


class _PatchLines(NamedTuple):
    """The lines of one patch."""

    runs: tuple
    corners: tuple
    bridged: tuple
    line_of: Mapping[str, str]
    members: Mapping[str, tuple]
    order: Mapping[str, tuple]
    run_order: Mapping[str, tuple]
    ordered: tuple[str, ...]
    strength: Mapping[str, float]
    rank: Mapping[str, tuple]
    measured: frozenset
    tops: Mapping[str, str]  # the top of each line's tier (_snap)
    tier_marks: Mapping[str, bool]  # the rule C mark of each tier, by its top


def _patch_lines(index: _Index, patch_id: PatchId) -> _PatchLines:
    """Lines in source order (the first of their runs, by source_order); rank: the longest
    tier first, a tie by source order."""
    runs = tuple(index.runs_by_patch.get(patch_id, ()))
    line_of, members = {}, {}
    for ids, _ in walks([e.id for e in runs], {a: b for a, (b, hinge) in index.steps.items() if hinge is None}):
        line = f"line:{ids[0]}"
        members[line] = ids
        line_of.update(dict.fromkeys(ids, line))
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
        line_of, members, order, {e.id: index.order[e.id] for e in runs}, ordered, strength,
        {line: (-strength[line], order[line]) for line in ordered},
        frozenset(e.id for e in runs if e.shape_kind is PatchChainShapeKind.SURFACE_LINE), tops, tier_marks,
    )


def _length_error(index: _Index, e) -> float:
    """The length error of a run: the Layer 2 length_error of its segments, summed (as loop_sides does)."""
    return fsum(index.length_error(e, i) for i in e.segment_indices)


def _flatness_uncertain(runs, facts, index: _Index):
    """The rule C mark of a patch at the edge of boundary_normals: flat or not, by the error of its steps and normal."""
    normal = normalize(facts.normal) if facts else (0., 0., 0.)
    if not any(normal):
        return False
    segments = (index.geometry.chain_facts[e.parent_chain_id].segments[i] for e in runs for i in e.segment_indices)
    return uncertain_within(projection_measure(dot(s.vector, normal), s.length, s.direction_error
                                               + facts.normal_error_radians) for s in segments if s.length)


def _parallel_classes(view: _PatchLines, facts, normal, index: _Index, parallel_uncertain):
    """The parallel classes of a patch (DD-56), each ((line, run), ...) with its anchor first.

    The anchor of a class is its longest surface-line run (lengths within the
    line tolerance tie, a tie by source order). A run of another line joins the
    class only when its direction is within the corner tolerance of the
    anchor's: never through a chain of neighbours, so the runs of an arc do not
    join its two ends. Each line is in one class at most, the first whose
    anchor takes it. Measured on the patch itself; a patch that is not flat
    (normal None) takes only runs along a common tangent to all its faces, read
    in the plane of its first face. parallel_uncertain receives the rule C mark
    of each member run. Within the error of the corner tolerance lies its turn
    from the anchor, the turn of either from an anchor before, or the tangency
    of either on a curved patch; or the patch is flat within the error of tau;
    or a third run within that tolerance of either could be the anchor: its
    tier and the anchor's are marked (_snap) and their order may change.
    """
    by_id = {e.id: e for e in view.runs if e.id in view.measured and e.id in view.line_of}
    runs = [by_id[run] for run in sorted(by_id, key=view.run_order.__getitem__)]  # in source order
    deviation = {e.id: max(index.direction_error(e, i) for i in e.segment_indices) for e in runs}
    doubt = dict.fromkeys(deviation, _flatness_uncertain(view.runs, facts, index))
    if normal is None:
        # A run along a common tangent is perpendicular to every face normal (is_perpendicular, its angle read
        # once for the test and the mark); faces that share a normal and its error are read once.
        faces = facts.face_normals if facts else ()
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
                doubt[e.id] = doubt[e.id] or any(
                    angle_uncertain(abs(angle - nearest_right(angle)), deviation[e.id] + face_error)
                    for angle, face_error in angles if angle is not None)
        runs = tangent
        normal = faces[0][0] if faces else None
    if normal is None or len(runs) < 2:
        return ()
    u = normalize(cross(cross(normal, runs[0].direction), normal))  # the first run, laid in the plane
    v = cross(normal, u)
    angle = {e.id: atan2(dot(e.direction, v), dot(e.direction, u)) % pi for e in runs}
    lengths, errors = {e.id: e.length for e in runs}, {e.id: _length_error(index, e) for e in runs}
    tops, tier_marks = {}, {}
    tier = _snap(lengths, errors, tops, tier_marks)  # in source order: a stable sort keeps it within a tier

    def turn(a, b):
        found = abs(angle[a] - angle[b]) % pi
        return min(found, pi - found)

    def near(a, b):
        return angle_match(turn(a, b))

    classes, taken, remaining = [], set(), runs
    for anchor in sorted(tier, key=tier.__getitem__, reverse=True):
        if view.line_of[anchor] in taken:
            continue
        members = {view.line_of[anchor]: anchor}
        for e in remaining:
            doubt[e.id] = doubt[e.id] or angle_uncertain(turn(e.id, anchor), deviation[e.id] + deviation[anchor])
            if view.line_of[e.id] not in members and near(e.id, anchor):
                members[view.line_of[e.id]] = e.id
        tied = tier_marks[tops[anchor]]
        parallel_uncertain.update((run, doubt[run] or doubt[anchor] or tied and any(
            tier_marks[tops[third]] and third not in (anchor, run) and (near(third, anchor) or near(third, run))
            and order_uncertain(abs(lengths[third] - lengths[anchor]), errors[third] + errors[anchor], lengths[anchor])
            for third in tier)) for run in members.values())
        taken.update(members)
        remaining = [e for e in remaining if view.line_of[e.id] not in taken]
        if len(members) > 1:
            classes.append(tuple(members.items()))
    return tuple(classes)


def _patch_record(patch_id, view: _PatchLines, classes, index, parallel_uncertain) -> PatchLattice:
    """Supports, their seeds and conflicts.

    A support is a coloured component (colour_lines) with a relation; supports come in the source order of their
    first lines. The record keeps a star of each parallel class; a line votes for every line of its class.
    """
    relations = _patch_relations(view, classes, index, parallel_uncertain)
    adjacent = defaultdict(list)
    for relation in _in_source_order(relations, view.run_order):
        first, second = view.line_of[relation.first_run_id], view.line_of[relation.second_run_id]
        adjacent[first].append((second, relation))
        adjacent[second].append((first, relation))
    pairs = [(view.line_of[r.first_run_id], view.line_of[r.second_run_id], r.parity) for r in relations]
    pairs.extend((a, b, 0) for members in classes for (a, _), (b, _) in combinations(members, 2))
    coloured = {min(view.order[line] for line in lines): (lines, found)
                for lines, found in colour_lines(view.strength, pairs) if len(lines) > 1}
    support_of, supports, groups = {}, [], {}
    for _, (component, found) in sorted(coloured.items()):
        seed, inside = component[0], set(component)
        groups.update(found)
        support_of.update(dict.fromkeys(component, len(supports)))
        supports.append(LatticeSupport(seed, tuple(line for line in view.ordered if line in inside),
                                       _odd_cycle(seed, adjacent), view.tier_marks[view.tops[seed]]))
    lines = tuple(
        LatticeLine(line, view.members[line], groups.get(line), support_of.get(line))
        for line in view.ordered
    )
    return PatchLattice(patch_id, lines, tuple(supports), relations,
                        _strongest(view.ordered, view.rank) if view.ordered else None)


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
    error = fsum(c.angle_error_radians for c in corners) + index.turn_error.get(tuple(bridged.bridge_path), 0.)
    return any((*(c.uncertain for c in corners),
                angle_uncertain(corner_residual(bridged.interior_angle_sum), error)))


def _in_source_order(relations, run_order):
    """The relations by the source order of their runs: the first odd cycle in it is the witness (DD-56)."""
    def place(relation):
        return sorted((run_order[relation.first_run_id], run_order[relation.second_run_id]))

    return sorted(relations, key=place)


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
) -> MeshLattice:
    """Every patch lattice and the relations of every pair at each node.

    The inputs (DD-56): the relation snapshot, the Layer 2 facts, and the
    Layer 1 patches with the Layer 0 edges and faces in their source order,
    which decide every tie within tolerance (source_order): a run comes in
    source order, a line by its first run, a support by its seed line.

    In a patch the carrying relations are RIGHT and bridged corners (the two
    lines in different groups) and the parallel classes of the patch (one
    group). Every component with a carrying relation is a support, a
    contradictory one too; its seed is its strongest line (the longest tier, a
    tie by source order). No drift and no measured chord vetoes a corner here:
    that is the solver's. An odd cycle inside a patch is named; choosing the
    hinge to cut is the planner's.
    build_relation_snapshot calls it and stores the result: the one lattice of a mesh.
    """
    index = _Index(relations, geometry, topology, source)
    patches = []
    for patch_id in index.patch_ids:
        view = _patch_lines(index, patch_id)
        facts = geometry.patch_facts.get(patch_id)
        parallel_uncertain = {}
        classes = _parallel_classes(view, facts, boundary_normals(view.runs, geometry).get(patch_id), index,
                                    parallel_uncertain)
        patches.append(_patch_record(patch_id, view, classes, index, parallel_uncertain))
    patches = tuple(patches)
    node_relations, following = _node_relations(index)
    unmeasured = sorted(f"{node}:{r.first_run_id}:{r.second_run_id}" for node, found in node_relations.items()
                        for r in found if r.carries and r.closure is None
                        and r.kind in (LatticeRelationKind.CORNER, LatticeRelationKind.ACROSS_HINGE))
    diagnostics = () if not unmeasured else (Diagnostic(
        "LATTICE_CLOSURE_UNMEASURED", DiagnosticSeverity.WARNING,
        f"{len(unmeasured)} pair(s) carry a straight or right class, but a run of theirs passes a face without a "
        "normal: no closure, their spine links are UNRESOLVED", "layer_3_relations.line_lattice", tuple(unmeasured)),)
    return MeshLattice(patches, node_relations, following, diagnostics)


def _classified(kind, pair, node, readings, closure):
    """The relation of a developed pair: the kind of its smallest development; it carries only through straight
    hinge runs (ACROSS_HINGE) whose developments are all STRAIGHT or all RIGHT (DD-56: OTHER never carries, and
    two readings of one pair carry nothing). Rule C marks the pair when any development lies within its error
    of the corner tolerance. readings: (angle, hinge Chain, error, chord ends), the smallest angle first."""
    kinds = [angle_kind(angle) for angle, _, _, _ in readings]
    angle, hinge, error, ends = readings[0]
    carries = (kind is LatticeRelationKind.ACROSS_HINGE and len(set(kinds)) == 1
               and kinds[0] is not RunCornerKind.OTHER)
    return LatticeRelation(kind, *pair, angle, kinds[0], carries, hinge, node, None,
                           any(angle_uncertain(corner_residual(angle), error) for angle, _, error, _ in readings),
                           closure(angle, kinds[0], error, ends) if carries else None)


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


def node_steps(relations: RelationSnapshot, geometry: GeometryFactSnapshot, topology: SurfaceModel,
               source: SourceMeshSnapshot):
    """The relations by node and the following of these relations (_node_relations): the one rule of DD-56, which
    mesh_lattice applies to its own index and Layer 4 to the corners of a declared form (DD-26). Pure: it builds no
    lattice and changes no record."""
    return _node_relations(_Index(relations, geometry, topology, source))


def _node_relations(index: _Index):
    """The relation of every pair of run ends at each node (G0 DD-56), developed about the hinges.

    A node is a source vertex where runs end (RunEndpointJunction): a corner of a loop or a bend inside a Chain.
    The end of a run and the start of the next run of its loop make a corner
    there (RunCornerRelation), one for each time the boundary of the patch
    passes the node. Two ends along one source edge are partners
    (≡, SAME_CHAIN): the two sides of a Chain, or of a slit inside one pChain.
    Two ends whose corners hold partners are read across that hinge: each
    development is the sum of their corner angles to the hinge sides, zero
    where an end is the side itself. Returns the relations by node and the steps of a line (_steps) whose pair is
    STRAIGHT. The one place that rule is written: mesh_lattice calls it, and node_steps for Layer 4.
    """
    relations = index.relations
    ends_by_node = defaultdict(list)
    for junction in relations.run_endpoint_junctions:
        ends_by_node[junction.id].extend(
            (run, role) for run, role in junction.incident_run_endpoint_occurrences if run in index.runs)
    corners = defaultdict(dict)  # per run end: its corner with each other end of its patch at the node
    for corner in relations.run_corner_relations:
        x = corner.first_directional_evidence_id, corner.first_endpoint_role
        y = corner.second_directional_evidence_id, corner.second_endpoint_role
        corners[x][y] = corners[y][x] = corner
    closure = _closures(index)
    result, following = {}, {}
    for node, found in ends_by_node.items():
        ends = list(dict.fromkeys(found))
        partner = _partners(index, ends)
        pairs = {(x, y): _pair(index, node, x, y, corners, partner, closure)
                 for i, x in enumerate(ends) for y in ends[i + 1:]}
        result[node] = tuple(pairs.values())
        following.update(
            (a, index.steps[a]) for pair, relation in pairs.items() if relation.angle_kind is RunCornerKind.STRAIGHT
            for (a, end), (b, start) in (pair, pair[::-1])
            if end is PatchChainEndpointRole.END and start is PatchChainEndpointRole.START
            and index.steps.get(a) == (b, relation.hinge_chain_id))
    return result, following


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


def _pair(index, node, x, y, corners, partner, closure) -> LatticeRelation:
    first, second = index.runs[x[0]], index.runs[y[0]]
    if partner.get(x) == y:
        angle, deviation = _dihedral(index, first, second, _terminal_edge(first, x[1]))
        return LatticeRelation(
            LatticeRelationKind.SAME_CHAIN, x[0], y[0], angle, None, _straight(first, second), first.parent_chain_id,
            node, None if angle is None else classify_dihedral(angle, deviation),
            angle is not None and uncertain_near(abs(angle), deviation))
    corner = corners[x].get(y)
    if corner is not None:
        angle, carries = corner.interior_angle_sum, corner.kind is not RunCornerKind.OTHER
        return LatticeRelation(
            LatticeRelationKind.CORNER, x[0], y[0], angle, corner.kind, carries, None, node, None, corner.uncertain,
            closure(angle, corner.kind, corner.angle_error_radians, (x, y)) if carries else None)
    through = [(a, b) for a in (x, *corners[x]) if (b := partner.get(a)) == y or b in corners[y]]
    straight = [(a, b) for a, b in through if _straight(index.runs[a[0]], index.runs[b[0]])]
    readings = []
    for a, b in straight or through:
        # A corner adds its angle and its error, an end that is the hinge side itself adds neither.
        turned = [(corners[end][side], ends) for end, side, ends in ((x, a, (x, a)), (y, b, (b, y))) if end != side]
        readings.append((fsum(c.interior_angle_sum for c, _ in turned), index.runs[a[0]].parent_chain_id,
                         fsum(c.angle_error_radians for c, _ in turned),
                         tuple(end for _, ends in turned for end in ends)))
    if not through:
        readings.append((angle_between(_tangent(index, x), _tangent(index, y)), None,
                         _end_deviation(index, x) + _end_deviation(index, y), ()))
    # The smallest development first: the record does not depend on the order of ends.
    return _classified(LatticeRelationKind.ACROSS_HINGE if straight else LatticeRelationKind.AT_NODE, (x[0], y[0]),
                       node, sorted(readings), closure)


def _tangent(index, end):
    """The direction of a run away from the node at one of its ends: that of its terminal Layer 2 segment."""
    e, role = index.runs[end[0]], end[1]
    forward = (role is PatchChainEndpointRole.START) == (e.orientation_sign > 0)
    segment = index.geometry.chain_facts[e.parent_chain_id].segments[e.segment_indices[0 if forward else -1]]
    return segment.direction if forward else scale(segment.direction, -1.)


def _end_deviation(index, end):
    """The angular error of a run's tangent at one end: the direction error of its terminal Layer 2 segment."""
    e = index.runs[end[0]]
    return index.direction_error(e, e.segment_indices[e.source_edge_ids.index(_terminal_edge(e, end[1]))])


# =========================================================================== the closure on a long base


def _turn_about(u, v, normal):
    """The angle from u to v about a unit normal, both projected on its plane (counterclockwise positive)."""
    u, v = (subtract(w, scale(normal, dot(w, normal))) for w in (u, v))
    return atan2(dot(cross(u, v), normal), dot(u, v))


def _chord_offsets(index: _Index):
    """Per run, read once when a closure asks for it: the angle from its first and from its last segment to its
    chord on the unrolled surface (counterclockwise about the Layer 2 side normal: a left turn of the walk,
    DD-51), and the error of the chord's direction; None where a face beside the run or in a fan it passes has no
    normal (Layer 2 segment_side_normals, segment_fan_normals), or the surface folds back on itself there.

    The run is unrolled along its Chain into the plane of its last side face: at each vertex the first segment
    and the chord walked so far turn with every face of the fan between the two side faces, in order, by the
    smallest rotation from normal to normal. One normal per source face: a face that is not planar turns nothing.

    A run of one segment is its own chord: no offset and no error. Otherwise the error is what moves the chord:
    the position errors of its ends, and at each fold the errors of the two normals times the tangent of half of
    it. The direction errors of the end segments are in the error of the corner, whose fans they bound.
    """
    geometry, offsets = index.geometry, {}

    def offset(run):
        if run not in offsets:
            e = index.runs[run]
            facts = geometry.chain_facts.get(e.parent_chain_id)
            side = geometry.patch_chain_facts.get(e.patch_chain_id)
            found = _unrolled(facts.segments, side, e.segment_indices) if facts and side else None
            offsets[run] = found if found is None or e.orientation_sign > 0 else (found[1], found[0], found[2])
        return offsets[run]

    return offset


def _unrolled(segments, side, indices):
    """The angles of _chord_offsets and their error for the segments indices of a Chain, in its own order: a walk
    against it reverses every segment and swaps the two ends."""
    walk = [(indices[0] + k) % len(segments) for k in range((indices[-1] - indices[0]) % len(segments) + 1)]
    sides = [(side.segment_side_normals[i], side.segment_side_normal_errors[i]) for i in walk]
    fans = [side.segment_fan_normals[i] for i in walk[:-1]]
    if None in fans or any(normal is None for normal, _ in sides):
        return None
    steps = [segments[i] for i in walk]
    first = chord = steps[0].vector
    normal, error = sides[0]
    slack = steps[0].length_error + steps[-1].length_error if fans else 0.
    for fan, beside, step in zip(fans, sides[1:], steps[1:]):
        for face, face_error in (*fan, beside):
            axis, c = cross(normal, face), 1. + dot(normal, face)
            if c <= 0.:
                return None
            slack += length(axis) / c * (error + face_error) * length(chord)
            first, chord = (tuple((c - 1.) * x + t + dot(axis, v) / c * a for x, t, a in zip(v, cross(axis, v), axis))
                            for v in (first, chord))
            normal, error = face, face_error
        chord = add(chord, step.vector)
    span = length(chord)
    if not span:
        return None
    return _turn_about(first, chord, normal), _turn_about(steps[-1].vector, chord, normal), slack / span


def _closures(index: _Index):
    """The closure of a carrying pair (LatticeClosure) from its angle, class and error and the run ends its
    development turns at; None where a chord is not measured."""
    offsets = _chord_offsets(index)

    def closure(angle, kind, error, ends):
        for run, role in ends:
            measured = offsets(run)
            if measured is None:
                return None
            # A run that arrives at the node turns to its chord at its END, a run that leaves at its START.
            angle += measured[1] if role is PatchChainEndpointRole.END else -measured[0]
            error += measured[2]
        residual = development_residual(angle, kind)
        return LatticeClosure(angle, residual, structural_match(residual, error), uncertain_near(residual, error))

    return closure


def carries_a_direction(relation: LatticeRelation) -> bool:
    """Whether a relation of DD-56 ties the direction of two lines: it carries a parity and is not a corner."""
    return relation.kind is not LatticeRelationKind.CORNER and relation.parity is not None


def edge_sides(relations, geometry):
    """The PatchChain sides of every source edge on a patch boundary (one on the border of the mesh or of the
    selection) and its two source vertices."""
    sides, ends = defaultdict(int), {}
    for e in relations.patch_chain_directional_evidence:
        segments = geometry.chain_facts[e.parent_chain_id].segments
        for i in e.segment_indices:
            sides[segments[i].source_edge_id] += 1
            ends[segments[i].source_edge_id] = (segments[i].start_source_vertex_id, segments[i].end_source_vertex_id)
    return sides, ends


# =========================================================================== shared with the solver


def colour_lines(strength, pairs):
    """Two groups over relations between lines (first, second, parity: 0 one group, 1 the other).

    The one colouring of lines: the lattice reads every relation of a patch, the solver (frame_free.island_groups)
    those of its island that its drift upholds. strength: every line with the length of its tier (_snap), in source
    order, which decides a tie; the name of a line decides nothing. Yields each component, that of the strongest line
    first: its lines, the strongest (the seed) first, and the groups of the lines the colouring reached, the seed in
    group 0. Lines are decided tier by tier from the seed, each by the votes of its decided neighbours; a line whose
    votes disagree, or contradict a line of its own tier, is None and votes for nobody.
    """
    order = {line: (-tier, place) for place, (line, tier) in enumerate(strength.items())}
    edges = defaultdict(list)
    for a, b, parity in pairs:
        if a != b:
            edges[a].append((b, parity))
            edges[b].append((a, parity))
    seen = set()
    for seed in sorted(order, key=order.__getitem__):
        if seed in seen:
            continue
        lines = [seed]
        seen.add(seed)
        for line in lines:  # it grows while it is read
            for other, _ in edges[line]:
                if other not in seen:
                    seen.add(other)
                    lines.append(other)
        groups, pending = {}, [(order[seed], 0, seed)]
        while pending:
            tier, votes = pending[0][0][0], {}
            while pending and pending[0][0][0] == tier:
                _, group, line = heappop(pending)
                votes[line] = group if votes.get(line, group) == group else None
            # Check simultaneous votes against each other, unchanged.
            against = {line for line, group in votes.items() if group is None or any(
                votes.get(other) is not None and votes[other] != group ^ parity for other, parity in edges[line])}
            for line, group in votes.items():
                groups[line] = None if line in against else group
            for line in votes.keys() - against:
                for other, parity in edges[line]:
                    if other not in groups:
                        heappush(pending, (order[other], groups[line] ^ parity, other))
        yield lines, groups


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
