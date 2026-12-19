"""
Layer: 3 - Relations

Rules:
- Partition a cut view of the lines by relative direction, independently of placement.
- Only the supplied occurrences take part. A contradiction propagates no direction.
- Groups are local to this view. They carry neither a sign nor a coordinate.
- The lattice (G0 DD-56) reads only the relation snapshot, the Layer 2 facts and the
  Layer 0 edge order: no drift or solver metric, plan, solver mode, feature or filter. It is built
  last in build_relation_snapshot and stored as RelationSnapshot.line_lattice; every reader
  reads that record. Where a strip is straightened, Layer 4 builds it again on the sheet of the
  declared form (form.declared_relations): a second record, for that sheet alone. Every pair has a relation; whether it carries a
  group is a separate field. Conflicts (odd cycles, rings) are named, never resolved.
- By rule C a tolerance alone decides a relation of the lattice. Lengths within the
  line tolerance tie and a tie is decided by source order (the smallest Layer 0 edge
  index), never by float noise or by an id.
  The measurement error only marks a relation, a ring, a defect, the seed of a
  support or the root of a region (by its length tier) UNCERTAIN; no decision
  reads the mark (test_rule_c_mark).
"""

from __future__ import annotations

from collections import defaultdict, deque
from dataclasses import dataclass, field
from enum import Enum
from heapq import heappop, heappush
from itertools import combinations
from math import atan2, fsum, isclose, pi
from types import MappingProxyType
from typing import Mapping, NamedTuple

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.ids import ChainId, PatchId
from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import SelfSeamKind, SurfaceModel
from scaffold_core.layer_1_topology.queries import self_seam_kinds
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot
from scaffold_core.layer_2_geometry.measures import (
    EPSILON, add, angle_between, cross, dot, length, max_station_error, normalize, scale,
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

    Its group stays in its patch. via names the relation the line entered its support by, the weakest
    on its strongest path from the seed: CORNER, BRIDGED_CORNER or PARALLEL
    (None for the seed and for a line in no support). closed: the piece
    returns to itself inside the patch (a ring).
    """

    id: str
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
    carrying pairs inside the patch between different lines. main_line_id:
    the strongest line, in a support or not (the longest; a tie by source order).
    """

    patch_id: PatchId
    lines: tuple[LatticeLine, ...]
    supports: tuple[LatticeSupport, ...]
    ungrouped_line_ids: tuple[str, ...]
    relations: tuple[LatticeRelation, ...] = ()
    main_line_id: str | None = None


@dataclass(frozen=True)
class LatticeRing:
    """A line that returns to itself through STRAIGHT relations: a cut across it is forced.

    relations are the STRAIGHT pairs across hinges that close it, the path and
    the closing pair (empty for a rail that closes inside its patch). No line
    is joined across a cut. uncertain: one of them is marked (rule C), so the
    continuation could break; no decision reads it.
    """

    line_ids: tuple[str, ...]
    relations: tuple[LatticeRelation, ...]
    uncertain: bool = False


@dataclass(frozen=True)
class NodeDefect:
    """2 pi minus the face angles of all patches at a vertex on a patch boundary inside the mesh (DD-56).

    node_id: the run-end junction at the vertex, None inside a run. By rule C
    the corner tolerance alone decides whether the vertex has a defect
    (present); uncertain marks a defect whose Layer 2 error reaches across that
    tolerance, and removes nothing.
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
    its conflicts and the angle defects of the vertices on patch boundaries inside the mesh. following: the run
    each run goes on into at its END and the hinge Chain between them, None inside a patch (_steps)."""

    patches: tuple[PatchLattice, ...]
    node_relations: Mapping[str, tuple[LatticeRelation, ...]]
    regions: tuple[SkeletonRegion, ...]
    group_by_line: Mapping[str, int | None]
    rings: tuple[LatticeRing, ...]
    defects: tuple[NodeDefect, ...]
    following: Mapping[str, tuple[str, ChainId | None]] = field(default_factory=dict)
    diagnostics: tuple[Diagnostic, ...] = ()

    @property
    def odd_cycles(self) -> tuple[LatticeOddCycle, ...]:
        """Inside a patch first, then across hinges, in source order."""
        inside = tuple(s.odd_cycle for p in self.patches for s in p.supports if s.odd_cycle)
        return inside + tuple(r.odd_cycle for r in self.regions if r.odd_cycle)

    @property
    def direction_by_run(self) -> dict[str, tuple]:
        """The direction of every run inside its patch: the patch, the support of its line and its group there. A
        line without a group stands for itself."""
        return {run: (p.patch_id, line.id, None) if line.group is None else (p.patch_id, line.support, line.group)
                for p in self.patches for line in p.lines for run in line.run_ids}

    @property
    def group_by_run(self) -> dict[str, int | None]:
        """The skeleton colouring of every run."""
        return {run: self.group_by_line.get(line.id) for p in self.patches for line in p.lines for run in line.run_ids}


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
    """Lines in source order (the first of their runs, by source_order); rank: the longest
    tier first, a tie by source order."""
    runs = tuple(index.runs_by_patch.get(patch_id, ()))
    line_of, members, closed = {}, {}, set()
    for ids, returns in walks([e.id for e in runs], {a: b for a, (b, hinge) in index.steps.items() if hinge is None}):
        line = f"line:{ids[0]}"
        members[line] = ids
        line_of.update(dict.fromkeys(ids, line))
        if returns:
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
        line_of, members, frozenset(closed), order, {e.id: index.order[e.id] for e in runs}, ordered,
        total, strength,
        {line: (-strength[line], order[line]) for line in ordered},
        frozenset(e.id for e in runs if e.shape_kind is PatchChainShapeKind.SURFACE_LINE), errors, tops, tier_marks,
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
    """Supports, their seeds, conflicts and the relation each line entered by.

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
    support_of, via, supports, groups = {}, {}, [], {}
    for _, (component, found) in sorted(coloured.items()):
        seed, inside = component[0], set(component)
        groups.update(found)
        support_of.update(dict.fromkeys(component, len(supports)))
        via.update(_entries(seed, adjacent))
        supports.append(LatticeSupport(seed, tuple(line for line in view.ordered if line in inside),
                                       _odd_cycle(seed, adjacent), view.tier_marks[view.tops[seed]]))
    lines = tuple(
        LatticeLine(line, view.members[line], view.total[line], groups.get(line),
                    support_of.get(line), via.get(line), line in view.closed)
        for line in view.ordered
    )
    return PatchLattice(patch_id, lines, tuple(supports),
                        tuple(line.id for line in lines if line.group is None), relations,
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
    parallel: Mapping[PatchId, tuple[str, ...]] = MappingProxyType({}),
) -> MeshLattice:
    """Every patch lattice, the relations of every pair at each node, the skeleton and its conflicts.

    The inputs (DD-56): the relation snapshot, the Layer 2 facts, and the
    Layer 1 patches with the Layer 0 edges and faces in their source order,
    which decide every tie within tolerance (source_order): a run comes in
    source order, a line by its first run, a support by its seed line.

    In a patch the carrying relations are RIGHT and bridged corners (the two
    lines in different groups) and the parallel classes of the patch (one
    group). Every component with a carrying relation is a support, a
    contradictory one too; its seed is its strongest line (the longest tier, a
    tie by source order). No drift and no measured chord vetoes a corner here:
    that is the solver's. The skeleton joins supports by carrying relations
    across straight hinge runs (of a SEAM_SELF Chain and of a slit too). Odd
    cycles and rings are named; choosing the hinge to cut is the planner's.
    build_relation_snapshot calls it and stores the result; form.declared_relations calls it again for the
    sheet of a declared form. parallel names, for a patch with a declared form
    (Layer 4), its one parallel class: the directions in space of a bent rail say nothing of the sheet.
    """
    index = _Index(relations, geometry, topology, source)
    patches, views = [], []
    for patch_id in index.patch_ids:
        view = _patch_lines(index, patch_id)
        views.append(view)
        facts = geometry.patch_facts.get(patch_id)
        parallel_uncertain = {}
        classes = (tuple((view.line_of[run], run) for run in parallel[patch_id]),) if patch_id in parallel else \
            _parallel_classes(view, facts, boundary_normals(view.runs, geometry).get(patch_id), index,
                              parallel_uncertain)
        patches.append(_patch_record(patch_id, view, classes, index, parallel_uncertain))
    patches = tuple(patches)
    line_of = {run: line.id for p in patches for line in p.lines for run in line.run_ids}
    node_relations, following = _node_relations(index)
    unmeasured = sorted(f"{node}:{r.first_run_id}:{r.second_run_id}" for node, found in node_relations.items()
                        for r in found if r.carries and r.closure is None
                        and r.kind in (LatticeRelationKind.CORNER, LatticeRelationKind.ACROSS_HINGE))
    order = {line: key for view in views for line, key in view.order.items()}
    errors = {line: error for view in views for line, error in view.errors.items()}
    regions, group_by_line = _skeleton(patches, node_relations, line_of, order, index.order, errors)
    rings = _rings(patches, node_relations, line_of)
    diagnostics = () if not unmeasured else (Diagnostic(
        "LATTICE_CLOSURE_UNMEASURED", DiagnosticSeverity.WARNING,
        f"{len(unmeasured)} pair(s) carry a straight or right class, but a run of theirs passes a face without a "
        "normal: no closure, their spine links are UNRESOLVED", "layer_3_relations.line_lattice", tuple(unmeasured)),)
    return MeshLattice(patches, node_relations, regions, group_by_line, rings, _defects(index), following,
                       diagnostics)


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
    STRAIGHT.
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


def _skeleton(patches, node_relations, line_of, order, run_order, errors=None):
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
    for relation in _in_source_order((r for found in node_relations.values() for r in found), run_order):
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


def _defects(index: _Index):
    """The angle defect of every vertex on a patch boundary inside the mesh (DD-56), by source vertex id.

    Such a vertex lies on a source edge with two sides or more (a seam, a
    SEAM_SELF Chain, a slit) and on no edge with one side (the border of the
    mesh or of the selection): the whole rim of a closed Chain, wherever its
    use starts. 2 pi minus the face angles of all its patches, with their
    Layer 2 error.
    """
    geometry = index.geometry
    sides, ends = edge_sides(index.relations, geometry)
    inner = {v for edge, count in sides.items() if count > 1 for v in ends[edge]}
    inner -= {v for edge, count in sides.items() if count == 1 for v in ends[edge]}
    fans = defaultdict(list)
    for fan in geometry.local_face_fan_facts.values():
        if fan.source_vertex_id in inner:
            fans[fan.source_vertex_id].append(fan)
    node_at = {}
    for junction in index.relations.run_endpoint_junctions:
        node_at[junction.source_vertex_id] = junction.id
    return tuple(NodeDefect(vertex, 2 * pi - fsum(f.interior_angle_sum for f in fans[vertex]),
                            fsum(f.angle_error_radians for f in fans[vertex]), node_at.get(vertex))
                 for vertex in sorted(fans))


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


def _support_seed(lengths, edges, parallels):
    """Rank each connected component once, counting only supported lengths; a tie within tau by the order of lengths."""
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
    candidates = {line for total, lines in choices if relative_match(weight - total, weight) for line in lines}
    longest = max(lengths[line] for line in candidates)
    return next(line for line in lengths if line in candidates and relative_match(longest - lengths[line], longest))


def _parallel_sets(group, directions, drift):
    """Runs of one group can still part by more than the drift. Measure each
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


def partition_lines(runs, line_of, lengths, corners, bridged=(), *, chords=(), drift=0.,
                    direction_by_run=None, flat=(), patch_facts=None, peers=None):
    """Return the two groups relative to the strongest support, or None on conflict.

    Every Layer 3 RIGHT corner and bridged corner between two lines ties
    them: a line of such a corner keeps a group or is named in a conflict,
    never dropped. A caller that disproves a corner by its own measure (the
    Layer 5 chord veto, frame_free.veto_right_corners) leaves it out of
    corners and names it (LAT-4, K6). Chords and drift serve the parallels:
    on a flat outline parallel runs of one lattice direction
    (MeshLattice.direction_by_run) can tie otherwise disconnected stretches. Across a fold, compare only distinct
    loops along a common tangent to all faces of the patch. This direction
    is invariant under transport about each hinge.

    peers: groups of parallel lines a declared form names. Only the strongest support is partitioned.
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
    if direction_by_run:
        by_direction = defaultdict(list)
        for key in directions:
            by_direction[direction_by_run[key]].append(members[key])
        for (patch, *_), group in by_direction.items():
            if patch not in flat:
                if len({e.loop_id for e in group}) < 2:
                    continue
                # A long oblique return can share a direction with true
                # generators. Rank only directions supported by the surface.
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

    # Decide a line only after its stronger neighbours. Equal candidates
    # that contradict each other cannot be distinguished by their IDs.
    groups = {}
    sent = {}
    seed = _support_seed(lengths, edges, parallels)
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
