"""
Layer: 5 - Runtime

Rules:
- Island assembly: a spanning tree for transport plus proven rigid closures.
- Would-be-interior vertices use raw Layer 2 angle sums; chain endpoints
  with remaining cut incidence are excluded (T-junction rule, G5a).
- SEAM_SELF never stitches. A non-tree seam needs a closure proof in the
  completed tree's frame before the skeleton solve.
- Rigid seams enter the tree first (plan Slice P): a straight hinge or a
  coplanar join between planar, unwarped patches, so the rigid island
  frame reaches every patch it can; longest seam first in each group.
- A transition constraint can carry the frame across both its rails.
  Two placed parts need a common transform and a successful overlap test.
- A bridge needs both banks. Before the first seam each rail of a strip by
  role is laid on its wall alone and measured in the plane of the map, from
  either end: so no name and no order decides which walls a bridge joins. A
  rail off its wall takes the frame, and the strip hangs on one wall without a
  proof of its room. A strip that no rail took keeps the frame and lies apart:
  without one it would cover its neighbours. Before that it tries the rail the
  plan left cut, after the other seams and before the leaves.
- A strip that the user cut from one wall has only the other. It goes there
  before any bridge, and a wall that would then touch it is not brought near:
  beside a cut the walls part, not the bevels.
- A strip with a declared form (layer_4_features/form.py, G0 DD-50) leaves the end seams its straight rails
  cannot carry (_leaving_ends): nothing ties the neighbour to the rails, or the ends measure two widths.
- An island is a quilt: the patches that lie together in UV, known as data
  before any unwrap. The over filter of user options (scaffold_core
  user_filters, plan Slice AH) reaches it only through SeamDirectives: a
  SPLIT stays open, but for a leaf. JOIN is ordered last, longest first. A
  flexible side can attach without an angle proof. A JOIN cannot discard a
  placement.
- A leaf hangs by one seam of several. It is sewn after the closures, when
  all that surrounds it is known, by the first of its seams that fits.
- The UV cut set (uv_cut_chain_ids) is every Chain whose source edges are
  walked on two sides by the patch uses and that the quilt did not stitch:
  seams between quilts, seams left cut inside a quilt, every SEAM_SELF Chain
  and every slit seam inside one patch; mesh borders are cuts anyway.
- Read-only over lower layers; no UV or semantic roles here.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field, replace
from enum import Enum
from math import asin, atan2, cos, dist, fsum, isfinite, nan, pi, sin
from types import MappingProxyType
from typing import Any, Mapping

from scaffold_core.layer_3_relations.relief import relief_crossings, returning_relief_chains
from scaffold_core.layer_2_geometry.measures import (
    EPSILON, RESIDUAL_TOLERANCE_PER_SPAN, cross, direction_roundoff, dot, float32_radius, length, normalize, scale, subtract,
)
from scaffold_core.layer_3_relations.line_lattice import carries_a_direction, chain_order, is_straight_hinge
from scaffold_core.layer_3_relations.model import DihedralKind, PatchChainShapeKind, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import (
    angle_match, is_same_direction, relative_match, roundoff_match, straight_chord_error, structural_match, vector_angle,
)
from scaffold_core.layer_3_relations.run_corners import turns
from scaffold_core.layer_4_features.model import WindowProfile
from scaffold_core.layer_5_runtime.transition_frame import TransportFrame, develop_fold, develop_transition
from scaffold_core.user_filters.model import SeamDirective, SeamDirectiveChange, SeamDirectiveKind

STITCH_LEAVING_STRIP_REASON = "a straightened strip leaves its island"
STITCH_HELD_REASON = "cut before the user detached a patch, and stays cut"
STITCH_SPLIT_BY_FILTER_PREFIX = "split by a user filter: "
STITCH_JOIN_BY_FILTER_PREFIX = "joined by a user filter: "
STITCH_NON_TREE_REASON = "non-tree seam stays cut"
STITCH_FRAME_BARRIER = "frame cannot cross between rigid parts"
STITCH_TRANSITION_INVALID = "transition failed metric or winding proof"
STITCH_DEFECT_REASON = "angle defect exceeds stitch limit"
STITCH_NO_ROOM_REASON = "no room round an end of the seam"
STITCH_PAIRED_LINE_REASON = "paired surface lines agree within angle uncertainty and station budget"


class StitchOutcome(str, Enum):
    TREE = "TREE"
    CLOSURE = "CLOSURE"
    CYCLE = "CYCLE"
    SPLIT = "SPLIT"
    OVERLAP = "OVERLAP"
    FRAME_BARRIER = "FRAME_BARRIER"
    GATE = "GATE"
    PARTIAL_CORNER = "PARTIAL_CORNER"
    SELF_SEAM = "SELF_SEAM"
    LEAVING_STRIP = "LEAVING_STRIP"
    CUT_BEFORE_DETACH = "CUT_BEFORE_DETACH"


@dataclass(frozen=True)
class FrameClosure:
    """Pre-solve residuals of returning along the tree to the same seam."""

    reason: str
    rotation_error: float | None = None
    normal_error: float | None = None
    station_gaps: tuple[tuple[str, float], ...] = ()
    drift: float | None = None
    tree_path: tuple[str, ...] = ()


@dataclass(frozen=True)
class StitchDecision:
    chain_id: str
    first_patch_id: str
    second_patch_id: str
    accepted: bool
    reason: str
    outcome: StitchOutcome
    first_patch_chain_id: str
    second_patch_chain_id: str
    signed_angle_radians: float | None
    directive: SeamDirective | None
    directive_history: tuple[SeamDirectiveChange, ...]
    gate_accepted: bool
    gate_reason: str
    gate_vertex_ids: tuple[str, ...]
    gate_bypassed: bool
    measured_defects: tuple[tuple[str, float], ...]
    overlap_checked: bool = False
    overlap_patch_ids: tuple[str, ...] = ()
    blocked_by: tuple[str, ...] = ()
    closure: FrameClosure | None = None
    # Local evidence survives an explicit directive. It does not imply a cut.
    corner_support: tuple[str, ...] = ()
    priority_tie: bool = False

    @property
    def original_directive(self) -> SeamDirective | None:
        return self.directive_history[0].before if self.directive_history else self.directive

    @property
    def vertex_defects(self) -> Mapping[str, float]:
        return MappingProxyType(dict(self.measured_defects))

    @property
    def angles_measured(self) -> bool:
        """Whether the gate had every angle it asked for: then its refusal is the shape of the walls."""
        return all(isfinite(self.vertex_defects.get(v, nan)) for v in self.gate_vertex_ids)


@dataclass(frozen=True)
class Island:
    """All sewn seams identify shared stations. Only tree edges transport the frame."""

    id: str
    patch_ids: tuple[str, ...]
    stitched_chain_ids: tuple[str, ...]
    closure_chain_ids: tuple[str, ...] = ()
    frame: TransportFrame | None = None

    @property
    def tree_chain_ids(self) -> tuple[str, ...]:
        closed = set(self.closure_chain_ids)
        return tuple(chain for chain in self.stitched_chain_ids if chain not in closed)


@dataclass(frozen=True)
class IslandAssembly:
    islands: tuple[Island, ...]
    decisions: tuple[StitchDecision, ...]
    transfer_refusals: tuple[tuple[str, str], ...] = ()

    def __post_init__(self):
        owners = {p: island.id for island in self.islands for p in island.patch_ids}
        if len(owners) != sum(len(island.patch_ids) for island in self.islands):
            raise ValueError("QUILT_DUPLICATE_PATCH")
        object.__setattr__(self, "_owners", MappingProxyType(owners))

    @property
    def island_by_patch_id(self) -> Mapping[str, str]:
        return self._owners

    def __reduce__(self):
        # Rebuild the read-only index after pickle, never persist a second membership.
        return type(self), (self.islands, self.decisions, self.transfer_refusals)


@dataclass(frozen=True)
class QuiltTopology:
    """The selected assembly and its physical cuts, known before the skeleton solve."""

    assembly: IslandAssembly
    stitched_chain_ids: frozenset[str]
    uv_cut_chain_ids: tuple[str, ...]
    uv_cut_source_edge_ids: frozenset[str]


@dataclass(frozen=True)
class SeamRigidity:
    """Which seams a rigid unfolding can cross (plan Slices N and P)."""

    planar_patch_ids: frozenset[str]
    warped_patch_ids: frozenset[str]
    straight_chain_ids: frozenset[str]
    normal_by_patch: Mapping[str, tuple[float, float, float]]


def seam_rigidity(context: Any) -> SeamRigidity:
    """Patch planarity, warp and straight hinges, shared by the island tree and frame."""

    geometry = context.geometry_facts
    evidence = context.relation_snapshot.patch_chain_directional_evidence
    runs_by_use = defaultdict(list)
    for e in evidence:
        runs_by_use[e.patch_chain_id].append(e)
    uses_by_chain: dict[str, list[str]] = {}
    for pc in context.topology_snapshot.patch_chains.values():
        uses_by_chain.setdefault(str(pc.chain_id), []).append(str(pc.id))
    return SeamRigidity(
        planar_patch_ids=frozenset(_planar_patch_ids(geometry)),
        warped_patch_ids=frozenset(_warped_patch_ids(geometry, evidence)),
        straight_chain_ids=frozenset(
            chain_id
            for chain_id, uses in uses_by_chain.items()
            if is_straight_hinge(geometry, chain_id, (runs_by_use[use] for use in uses))
        ),
        normal_by_patch={str(patch_id): facts.normal for patch_id, facts in geometry.patch_facts.items()},
    )


def is_rigid_seam(rigidity: SeamRigidity, chain_id: str, first_patch_id: str, second_patch_id: str) -> bool:
    """A straight hinge, or a coplanar join, between two planar unwarped patches.

    The rigid island frame crosses exactly these seams; a warped n-gon or a
    bent hinge between non-coplanar patches has no rotation axis.
    """

    for patch_id in (first_patch_id, second_patch_id):
        if patch_id in rigidity.warped_patch_ids or patch_id not in rigidity.planar_patch_ids:
            return False
    if chain_id in rigidity.straight_chain_ids:
        return True
    first_normal = normalize(rigidity.normal_by_patch[first_patch_id])
    second_normal = normalize(rigidity.normal_by_patch[second_patch_id])
    return any(first_normal) and any(second_normal) and is_same_direction(first_normal, second_normal)


def unfold_rotation(rigidity: SeamRigidity, geometry, chain_id: str, parent_id: str, child_id: str, parent_rotation):
    """Rotation that lays the child patch into its parent's unfolded plane.

    A straight hinge rotates the child about the hinge Chain by the angle
    between the patch normals; a coplanar join needs no rotation. Shared by
    the overlap gate and the rigid island frame, so both see one layout.
    """

    if chain_id not in rigidity.straight_chain_ids:
        return parent_rotation
    child_normal = normalize(rigidity.normal_by_patch[child_id])
    parent_normal = normalize(rigidity.normal_by_patch[parent_id])
    axis = chain_axis(geometry, chain_id)
    angle = atan2(dot(axis, cross(child_normal, parent_normal)), dot(child_normal, parent_normal))
    return compose(parent_rotation, rotation_about(axis, angle))


def find_root(parents, item):
    """The root of the set an item is in; the walk halves its path in parents."""
    while parents[item] != item:
        parents[item] = parents[parents[item]]
        item = parents[item]
    return item


def build_islands(context: Any, relations, rigidity, *, transitions=(), openings=(), held=(), kept=(), leaves=(), beside=None,
                  spare=()) -> IslandAssembly:
    """Choose a transport tree, then prove its compatible closures without UVs.

    relations, rigidity: form_relations(context), seam_rigidity(context).
    openings: the seams where the plan would open a ring. They are sewn last, so a ring cut elsewhere keeps them.
    held: the seams that stay cut unless a directive decides them. kept: those that stay cut whatever the plan asks.
    leaves: for each leaf its seams in the order to try. A SPLIT of the plan on them says only that another one goes first.
    beside: for each strip that the user cut along a rail the rails it has left. It has no other wall to lie on, so they
    are sewn before the other seams a filter asks for, and the strip wants clear room: a touch is none.
    spare: for each strip that the plan joins by one rail, that rail and the other. The other is tried if the first is lost.
    """

    topology = context.topology_snapshot
    measured = context.relation_snapshot
    source = context.source_snapshot
    angle_by_source_vertex = _angle_by_source_vertex(context)
    cut_chains_by_vertex = _chain_ids_by_source_vertex(source, topology)
    border_vertices = _border_source_vertices(source)

    parents = {str(patch_id): str(patch_id) for patch_id in topology.patches}

    decisions: list[StitchDecision] = []
    placements, invalid_transitions, refusals = _initial_placements(context, rigidity, transitions)
    refusals.update(_open_banks(context, rigidity, transitions, placements))
    directive_by_adjacency = _directives_by_adjacency(context, measured.patch_adjacencies.values())
    adjacencies, ties = _ordered_contacts(context, rigidity, directive_by_adjacency)
    asked = {d.seam[0] for d in directive_by_adjacency.values() if d.kind is SeamDirectiveKind.JOIN} if beside else set()
    asked.difference_update(*(beside or {}).values())
    adjacencies.sort(key=lambda a: (a.chain_id in openings, a.chain_id in asked))
    history = defaultdict(list)
    for change in getattr(getattr(context, "filter_snapshot", None), "directive_changes", ()):
        history[(change.before or change.after).seam].append(change)
    gate_by_adjacency = {}
    ordinary = set()
    leaving = _leaving_ends(context, relations)
    lines = {uid: spans[0] for uid, spans in measured.patch_chain_spans.items()
             if len(spans) == 1 and spans[0].kind is PatchChainShapeKind.SURFACE_LINE
             and not spans[0].one_sided}
    for adjacency in adjacencies:
        key, chain_id = adjacency.id, adjacency.chain_id
        gate = _gate(source, topology, chain_id, angle_by_source_vertex, cut_chains_by_vertex, border_vertices)
        _, reason, defects, tested = gate
        if (reason == STITCH_DEFECT_REASON and key not in directive_by_adjacency
                and _paired_line_gate(context, adjacency, lines, dict(defects), tested)):
            gate = True, STITCH_PAIRED_LINE_REASON, defects, tested
        gate_by_adjacency[key] = gate
        if key in directive_by_adjacency or adjacency.first_patch_id == adjacency.second_patch_id:
            continue
        ordinary.add(chain_id)
    supports = _partial_corners(context, adjacencies, gate_by_adjacency, rigidity)
    partial = {k: pair for k, pair in supports.items() if k in ordinary and ordinary.issuperset(pair)}
    if partial:
        # Only postpone a continuation until its transverse contact has a verdict.
        order = {a.chain_id: (i, 0) for i, a in enumerate(adjacencies)}
        for chain, (_, bridge) in partial.items():
            order[chain] = max(order[chain], (order[bridge][0], 1))
        adjacencies.sort(key=lambda a: order[a.chain_id])
    sewn = set()

    def decide(adjacency, leaf=False):
        chain_id = str(adjacency.chain_id)
        first = str(adjacency.first_patch_id)
        second = str(adjacency.second_patch_id)
        directive = directive_by_adjacency.get(str(adjacency.id))
        passed, gate_reason, defects, tested = gate_by_adjacency[str(adjacency.id)]
        checked, overlap = False, ()
        first_root, second_root = find_root(parents, first), find_root(parents, second)
        a, b = placements[first_root], placements[second_root]
        flexible_join = directive is not None and (a is None or b is None)
        blocked_by = ()
        if first == second:
            outcome, reason = StitchOutcome.SELF_SEAM, "SEAM_SELF always splits"
        elif directive and directive.kind is SeamDirectiveKind.SPLIT and not leaf:
            outcome, reason = StitchOutcome.SPLIT, STITCH_SPLIT_BY_FILTER_PREFIX + directive.rule
        elif leaf and (a is None or b is None) and not _room(context, adjacencies, sewn, adjacency):
            outcome, reason = StitchOutcome.OVERLAP, STITCH_NO_ROOM_REASON
        elif first in invalid_transitions or second in invalid_transitions:
            outcome, reason = StitchOutcome.FRAME_BARRIER, STITCH_TRANSITION_INVALID
        elif not passed and not (directive and (flexible_join or first_root == second_root)):
            outcome, reason = StitchOutcome.GATE, gate_reason
        elif not directive and chain_id in leaving:
            outcome, reason = StitchOutcome.LEAVING_STRIP, STITCH_LEAVING_STRIP_REASON
        elif chain_id in partial and partial[chain_id][1] in sewn:
            blocked_by = partial[chain_id]
            outcome, reason = StitchOutcome.PARTIAL_CORNER, "continuation of an angle-rejected corner"
        elif chain_id in kept or not directive and chain_id in held:
            outcome, reason = StitchOutcome.CUT_BEFORE_DETACH, STITCH_HELD_REASON
        elif first_root == second_root:
            # The final tree must still have a verifiable common frame.
            outcome, reason = StitchOutcome.CYCLE, STITCH_NON_TREE_REASON
        else:
            placement, reason, checked, overlap = _join_placements(
                a, b, adjacency, rigidity, context, beside,
            )
            if reason:
                outcome = StitchOutcome.OVERLAP if overlap else StitchOutcome.FRAME_BARRIER
            else:
                parents[second_root] = first_root
                placements[first_root] = placement
                sewn.add(chain_id)
                outcome = StitchOutcome.TREE
                reason = STITCH_JOIN_BY_FILTER_PREFIX + directive.rule if directive else gate_reason
        decisions.append(StitchDecision(
            chain_id=chain_id, first_patch_id=first, second_patch_id=second,
            accepted=outcome is StitchOutcome.TREE, reason=reason, outcome=outcome,
            first_patch_chain_id=str(adjacency.first_patch_chain_id),
            second_patch_chain_id=str(adjacency.second_patch_chain_id),
            signed_angle_radians=adjacency.signed_angle_radians,
            directive=directive, directive_history=tuple(history.get((chain_id, frozenset((first, second))), ())),
            gate_accepted=passed, gate_reason=gate_reason, gate_vertex_ids=tested,
            gate_bypassed=flexible_join or outcome in (StitchOutcome.SELF_SEAM, StitchOutcome.SPLIT),
            measured_defects=defects, overlap_checked=checked, overlap_patch_ids=overlap,
            blocked_by=blocked_by,
            corner_support=supports.get(chain_id, ()),
            priority_tie=chain_id in ties,
        ))

    waiting = {chain for row in leaves for chain in row}
    for adjacency in adjacencies:
        if adjacency.chain_id not in waiting:
            decide(adjacency)
    seam_by_chain = {a.chain_id: a for a in adjacencies}
    place = {a.chain_id: i for i, a in enumerate(adjacencies)}
    for _, first, second in sorted((min(map(place.get, other)), rail, other) for rail, other in spare):
        if sewn.isdisjoint(first | second):
            decisions = [d for d in decisions if d.chain_id not in second]
            for chain_id in sorted(second, key=place.get):
                decide(seam_by_chain[chain_id], leaf=True)
    tree = defaultdict(list)
    banks = {}
    for d in decisions:
        if d.accepted:
            banks[d.chain_id] = (d.first_patch_id, d.second_patch_id)
            tree[d.first_patch_id].append((d.second_patch_id, d.chain_id))
            tree[d.second_patch_id].append((d.first_patch_id, d.chain_id))
    paths = _tree_parents({find_root(parents, patch_id) for patch_id in parents}, tree)
    for i, d in enumerate(decisions):
        if d.outcome is not StitchOutcome.CYCLE:
            continue
        root = find_root(parents, d.first_patch_id)
        path = _tree_path(paths, d.first_patch_id, d.second_patch_id)
        passed, gate_reason, _, tested = _gate(
            source, topology, d.chain_id, angle_by_source_vertex, cut_chains_by_vertex, border_vertices, sewn
        )
        path_patches = {p for chain in path for p in banks[chain]}
        proof = _closure(context, rigidity, placements[root], path_patches, d, passed)
        accepted = proof.reason == "CLOSED"
        if accepted:
            sewn.add(d.chain_id)
            placements[root].record_bounds(proof)
        decisions[i] = replace(
            d, accepted=accepted, outcome=StitchOutcome.CLOSURE if accepted else StitchOutcome.CYCLE,
            reason="compatible rigid frame closure" if accepted else STITCH_NON_TREE_REASON,
            blocked_by=() if accepted else path,
            gate_accepted=passed, gate_reason=gate_reason, gate_vertex_ids=tested, gate_bypassed=False,
            overlap_checked=proof.reason != "NO_SHARED_RIGID_FRAME", closure=replace(proof, tree_path=path),
        )

    row_by_first = {row[0]: row for row in leaves}
    for adjacency in adjacencies:
        row = row_by_first.get(adjacency.chain_id, ())
        for chain_id in row:
            decide(seam_by_chain[chain_id], leaf=sewn.isdisjoint(row))

    members: dict[str, list[str]] = {}
    for patch_id in parents:  # in source order: so come the islands, each by its first patch
        members.setdefault(find_root(parents, patch_id), []).append(patch_id)
    stitched_by_root, closures = defaultdict(list), defaultdict(list)
    for decision in decisions:
        if decision.accepted:
            root = find_root(parents, decision.first_patch_id)
            stitched_by_root[root].append(decision.chain_id)
            if decision.outcome is StitchOutcome.CLOSURE:
                closures[root].append(decision.chain_id)
    strips = {t.patch_id for t in transitions if t.origin == "BEVEL"}
    islands = tuple(
        Island(f"island:{index}", tuple(members[root]), tuple(sorted(stitched_by_root[root])),
               tuple(sorted(closures[root])), _freeze_frame(placements[root], members[root], strips))
        for index, root in enumerate(members)
    )
    return IslandAssembly(islands, tuple(decisions), tuple(sorted(refusals.items())))


def _leaving_ends(context, relations) -> set[str]:
    """The end seams a declared form leaves (layer_4_features/form.py). Its rails carry their lines on and stay.

    An end is held where a relation of DD-56 that carries a parity and is not a corner, read over the declared
    corners, crosses the end Chain from a grouped line of the form to a run behind it that has a direction: a
    supported line of pass 1 or a grouped line of another form. An end not held is left. Both
    ends are also left when both are square to the rails and measure two widths: one straight strip cannot hold both
    neighbours, and the strip keeps neither.
    """
    forms = context.feature_snapshot.forms if context.feature_snapshot else ()
    if not forms:
        return set()
    topology = context.topology_snapshot
    formed = {form.patch_id for form in forms}
    grouped = {run for p in relations.line_lattice.patches if p.patch_id in formed
               for line in p.lines if line.group is not None for run in line.run_ids}
    supported = {run for p in context.relation_snapshot.line_lattice.patches if p.patch_id not in formed
                 for line in p.lines if line.support is not None for run in line.run_ids}
    patch_of, runs = {}, defaultdict(list)
    for e in relations.patch_chain_directional_evidence:
        patch_of[e.id] = e.patch_id
        runs[e.patch_chain_id].append(e)
    across = {(patch_of[x], r.hinge_chain_id, patch_of[y])
              for found in relations.line_lattice.node_relations.values() for r in found
              if carries_a_direction(r) and r.hinge_chain_id is not None
              for x, y in ((r.first_run_id, r.second_run_id), (r.second_run_id, r.first_run_id))
              if x in grouped and (y in supported or y in grouped)}
    square = {pair for pair, corner in turns(relations.run_corner_relations).items() if corner.kind is RunCornerKind.RIGHT}
    behind = {}
    for seam in context.relation_snapshot.patch_adjacencies.values():
        behind[seam.first_patch_chain_id], behind[seam.second_patch_chain_id] = seam.second_patch_id, seam.first_patch_id
    found = set()
    for form in forms:
        rails = [[e for use in rail for e in runs[use]] for rail in form.rails]
        loop = topology.loops[topology.patch_chains[form.rails[0][0]].loop_id].patch_chain_ids
        ends = [use for use in loop if use not in form.rails[0] + form.rails[1] and behind.get(use, form.patch_id) != form.patch_id]
        chains = {use: topology.patch_chains[use].chain_id for use in ends}
        found.update(chains[use] for use in ends if (form.patch_id, chains[use], behind[use]) not in across)
        widths = [runs[use][0].length for use in ends if len(runs[use]) == 1 and behind[use] not in formed
                  and any({(rail[-1].id, runs[use][0].id), (runs[use][0].id, other[0].id)} <= square
                          for rail, other in (rails, rails[::-1]))]
        longest = max(fsum(e.length for e in rail) for rail in rails)
        if len(widths) == len(ends) == 2 and abs(widths[0] - widths[1]) > RESIDUAL_TOLERANCE_PER_SPAN * longest:
            found.update(chains.values())
    return found


def _partial_corners(context, adjacencies, candidates, rigidity):
    """Find A/B cuts that A/C would bypass through B/C at one three-way junction."""
    facts = context.geometry_facts.chain_facts
    returning = returning_relief_chains(context.geometry_facts)
    failed = {a.chain_id: a for a in adjacencies
              if a.id in candidates and candidates[a.id][1] == STITCH_DEFECT_REASON}
    # A transverse subdivision may leave only a short rejected piece at
    # the junction. Its line and fold still need the full return as proof.
    tails = defaultdict(list)
    if len(failed) > 1:
        for _, ends in relief_crossings(context.topology_snapshot, context.geometry_facts, context.relation_snapshot):
            for a, b in ends:
                if a in failed and b in failed:
                    tails[a].append(failed[b])
                    tails[b].append(failed[a])
    extended = {k: pair[0] for k, pair in tails.items() if len(pair) == 1}
    rejected = returning.intersection(failed) | extended.keys()
    if not rejected:
        return {}
    by_use = {u: a for a in adjacencies if a.id in candidates
              for u in (a.first_patch_chain_id, a.second_patch_chain_id)}
    corners = defaultdict(list)
    for corner in context.relation_snapshot.loop_corners:
        corners[corner.vertex_id].append(corner)
    uses = context.topology_snapshot.patch_chains
    matches = defaultdict(list)
    for fan in corners.values():
        if len(fan) != 3 or len({c.patch_id for c in fan}) != 3:
            continue
        seams = {by_use.get(u) for c in fan for u in (c.previous_patch_chain_id, c.next_patch_chain_id)}
        if None in seams or len(seams) != 3:
            continue
        for corner in fan:
            left, right = corner.previous_patch_chain_id, corner.next_patch_chain_id
            if by_use[right].chain_id in rejected:
                left, right = right, left
            cut, extension = by_use[left], by_use[right]
            if cut.chain_id not in rejected or extension.chain_id not in rigidity.straight_chain_ids:
                continue
            bridge, = seams - {cut, extension}
            if not candidates[extension.id][0] or not candidates[bridge.id][0]:
                continue
            if _same_corner_support(facts, cut, extension, uses[left].orientation_sign * uses[right].orientation_sign,
                                    extended.get(cut.chain_id)):
                matches[extension.chain_id].append((cut.chain_id, bridge.chain_id))
    # Leave ambiguous ends and interdependent contacts to ordinary tree ordering.
    return {key: pairs[0] for key, pairs in matches.items() if len(pairs) == 1 and pairs[0][1] not in matches}


def _same_corner_support(facts, cut, extension, orientation, tail=None):
    """Require a measured segment of the rejected seam on the same line with the same fold."""
    if (cut.dihedral_status != "LOCAL" or extension.dihedral_status != "LOCAL"
            or cut.dihedral_kind not in (DihedralKind.CONVEX, DihedralKind.CONCAVE)
            or cut.dihedral_kind is not extension.dihedral_kind):
        return False
    a, b = facts[cut.chain_id], facts[extension.chain_id]
    start, end = a.segments[0].start_position, a.segments[-1].end_position
    direction, span = a.chord_direction, a.chord_length
    segments, folds = a.segments, cut.segment_dihedrals
    if tail:
        if tail.dihedral_status != "LOCAL" or tail.dihedral_kind is not cut.dihedral_kind:
            return False
        other = facts[tail.chain_id]
        at_start = a.source_vertex_run[0] in (other.source_vertex_run[0], other.source_vertex_run[-1])
        if a.source_vertex_run[0 if at_start else -1] == other.source_vertex_run[0]:
            far = other.segments[-1].end_position
        else:
            far = other.segments[0].start_position
        start, end = (far, end) if at_start else (start, far)
        chord = subtract(end, start)
        direction, span = normalize(chord), length(chord)
        segments += other.segments
        folds += tail.segment_dihedrals
    radius = float32_radius(start) + float32_radius(end)
    # Each chord compares two stored samples against a shared line. Include
    # one full source step per endpoint (two half-widths) for re-quantisation.
    extension_error = straight_chord_error(b)
    if extension_error is None:
        return False
    error = 2 * (direction_roundoff(span, radius) + extension_error)
    if not roundoff_match(dist(direction, scale(b.chord_direction, orientation)), error):
        return False
    for segment, fold in zip(segments, folds):
        if not all(roundoff_match(length(cross(subtract(p, start), direction)) / span,
                                  (radius + float32_radius(p)) / span)
                   for p in (segment.start_position, segment.end_position)):
            continue
        if all(roundoff_match(abs(fold.signed_angle_radians - other.signed_angle_radians),
                              fold.angle_error_radians + other.angle_error_radians)
               for other in extension.segment_dihedrals):
            return True
    return False


def _tree_parents(roots, tree):
    """Root each accepted tree once so tracing a cycle only walks its own path."""
    parents = {}
    for root in roots:
        parents[root] = (0, None, None)
        stack = [root]
        while stack:
            p = stack.pop()
            for child, chain_id in tree[p]:
                if child not in parents:
                    parents[child] = (parents[p][0] + 1, p, chain_id)
                    stack.append(child)
    return parents


def _tree_path(parents, first, second):
    left, right = [], []
    while first != second:
        if parents[first][0] >= parents[second][0]:
            _, first, chain = parents[first]
            left.append(chain)
        else:
            _, second, chain = parents[second]
            right.append(chain)
    return (*left, *reversed(right))


def _ordered_contacts(context, rigidity, directives):
    """Resolve indistinguishable lengths by the two boundary neighbourhoods.

    Compare to the first contact of the group, never chain near-equalities.
    Keep a witness of any remaining symmetry before choosing a representative.
    """
    topology = context.topology_snapshot
    rows = context.relation_snapshot.patch_adjacencies.values()
    priorities = {a.id: _tree_edge_priority(a, rigidity, directives) for a in rows}
    rows = sorted(rows, key=lambda a: priorities[a.id])

    def neighbours(row):
        sides = (row.first_patch_chain_id, row.second_patch_chain_id)
        return tuple(sorted((len(topology.patches[u.patch_id].loop_ids),
                             len(topology.loops[u.loop_id].patch_chain_ids))
                            for u in (topology.patch_chains[k] for k in sides)))

    tied = set()
    start, order = 0, chain_order(topology, context.source_snapshot)
    for i in range(len(rows) + 1):
        if i < len(rows):
            row = rows[i]
            group, neg = priorities[row.id]
            if not i:
                first, anchor = group, neg
            if first == group and relative_match(neg - anchor, abs(anchor)):
                continue
        if i - start > 1:
            pairs = defaultdict(list)
            for contact in rows[start:i]:
                pairs[neighbours(contact)].append(contact)
            for peers in pairs.values():
                if len(peers) > 1:
                    tied.update(a.chain_id for a in peers)
                    # The last JOIN closes the cycle and is cut: the first
                    # in source order, as the belt opening cuts (seam_plan).
                    peers.sort(key=lambda a: order[a.chain_id], reverse=True)
            rows[start:i] = [a for key in sorted(pairs) for a in pairs[key]]
        if i < len(rows):
            first, anchor, start = group, neg, i
    return rows, tied


def _tree_edge_priority(adjacency, rigidity: SeamRigidity, directive_by_adjacency=None) -> tuple:
    """Rigid, other, requested; the longer seam first. Equal lengths are settled by _ordered_contacts."""

    directive = (directive_by_adjacency or {}).get(str(adjacency.id))
    rigid = is_rigid_seam(
        rigidity, str(adjacency.chain_id), str(adjacency.first_patch_id), str(adjacency.second_patch_id)
    )
    group = JOIN_SEAM_GROUP if directive and directive.kind is SeamDirectiveKind.JOIN else (0 if rigid else 1)
    return group, -adjacency.shared_length


JOIN_SEAM_GROUP = 2  # after the rigid (0) and the other (1) seams


def _directives_by_adjacency(context, adjacencies) -> dict:
    """The user filter's SeamDirective of each adjacency (plan Slice AH); empty without a filter."""

    filters = getattr(context, "filter_snapshot", None)
    if filters is None or not filters.directives:
        return {}
    by_seam = {d.seam: d for d in filters.directives}
    result = {}
    for adjacency in adjacencies:
        key = (str(adjacency.chain_id), frozenset((str(adjacency.first_patch_id), str(adjacency.second_patch_id))))
        if key in by_seam:
            result[str(adjacency.id)] = by_seam[key]
    return result


def _stitched_chain_ids(assembly: IslandAssembly) -> frozenset[str]:
    return frozenset(decision.chain_id for decision in assembly.decisions if decision.accepted)


def uv_cut_chain_ids(topology, assembly: IslandAssembly) -> tuple[str, ...]:
    """Chains that are UV cuts: a source edge walked on two sides by the patch uses, not sewn by the quilt.

    That is every seam between two quilts, every seam left cut inside a quilt
    (non-tree, refused), every SEAM_SELF Chain and every slit seam inside one
    patch (a single use that walks its edges twice). A Chain whose edges have
    one side is a mesh or selection border and is a cut anyway, so it is not
    listed.
    """

    stitched = _stitched_chain_ids(assembly)
    side_count: dict[tuple[str, str], int] = {}
    for patch_chain in topology.patch_chains.values():
        for edge_id in topology.chains[patch_chain.chain_id].source_edge_ids:
            key = (str(patch_chain.chain_id), str(edge_id))
            side_count[key] = side_count.get(key, 0) + 1
    seams = {chain_id for (chain_id, _edge_id), count in side_count.items() if count >= 2}
    return tuple(sorted(seams - stitched))


def compile_quilt_topology(topology, assembly: IslandAssembly) -> QuiltTopology:
    """Project the selected cuts onto source edges without rebuilding any island."""
    cuts = uv_cut_chain_ids(topology, assembly)
    return QuiltTopology(
        assembly=assembly,
        stitched_chain_ids=_stitched_chain_ids(assembly),
        uv_cut_chain_ids=cuts,
        uv_cut_source_edge_ids=frozenset(
            str(edge_id) for chain_id in cuts for edge_id in topology.chains[chain_id].source_edge_ids
        ),
    )


def _line_residual(segments, turns):
    """Worst station drift from a straight path of the same length."""
    stations = []
    x = y = heading = station = 0.
    for i, segment in enumerate(segments):
        if i:
            heading += turns[i - 1][0]
        x += segment.length * cos(heading)
        y += segment.length * sin(heading)
        station += segment.length
        stations.append((x, y, station))
    span = dist((x, y), (0., 0.))
    if span <= EPSILON:
        return float("inf")
    return max(dist((a, b), (s * x / span, s * y / span)) for a, b, s in stations)


def _paired_line_gate(context, adjacency, lines, defects, tested):
    """Only resolve borderline angle tests on a complete open two-sided line.
    Interior stations are in physical Chain order on both uses. Junctions
    and any subsequent cycle closure still require their own angle proof.
    """
    ids = adjacency.first_patch_chain_id, adjacency.second_patch_chain_id
    uses = context.topology_snapshot.patch_chains
    if (not all(k in lines for k in ids) or adjacency.first_patch_id == adjacency.second_patch_id
            or uses[ids[0]].orientation_sign == uses[ids[1]].orientation_sign):
        return False
    chain = context.geometry_facts.chain_facts[adjacency.chain_id]
    vertices = chain.source_vertex_run
    segments = chain.segments
    if (len(segments) < 2 or len(set(vertices)) != len(segments) + 1
            or set(tested) != set(vertices[1:-1])):
        return False
    sides = [lines[k].measured_turns for k in ids]
    if not all(len(side) == len(segments) - 1 for side in sides):
        return False
    for vertex, (_, a), (_, b) in zip(vertices[1:-1], *sides):
        defect = defects.get(vertex)
        if (defect is None or not isfinite(defect) or not isfinite(a + b)
                or abs(defect) > RESIDUAL_TOLERANCE_PER_SPAN + a + b):
            return False
    return sum(_line_residual(segments, side) for side in sides) <= RESIDUAL_TOLERANCE_PER_SPAN * chain.length


def _gate(source, topology, chain_id, angle_by_source_vertex, cut_chains_by_vertex, border_vertices, sewn=frozenset()):
    chain = topology.chains[_key(topology.chains, chain_id)]
    interior, endpoints = _chain_vertex_split(source, chain)
    # T-junctions still expose their measured defect while another seam keeps
    # them on the boundary. Closing the last seam must actually test it.
    vertices = set(interior) | set(endpoints)
    tested = tuple(sorted(set(interior) | {
        v for v in endpoints if v not in border_vertices and not (cut_chains_by_vertex.get(v, set()) - {chain_id} - sewn)
    }))
    defects = {
        v: (pi if v in border_vertices else 2.0 * pi) - angle_by_source_vertex[v]
        for v in sorted(vertices) if v in angle_by_source_vertex
    }
    measured = tuple(defects.items())
    for v in tested:
        if v not in defects or not isfinite(defects[v]):
            return False, f"missing angle data at {v}", measured, tested
        if abs(defects[v]) > RESIDUAL_TOLERANCE_PER_SPAN:
            return False, STITCH_DEFECT_REASON, measured, tested
    return True, "all would-be interior vertices have near-zero defect", measured, tested


def _room(context, adjacencies, sewn, seam):
    """Whether the corners round each end of a seam, of its two sides and of all that is sewn to them there, take at
    most a full turn. A corner is read at the source vertex: a slit gives one vertex several occurrences (DD-37)."""
    geometry = context.geometry_facts
    run = geometry.chain_facts[seam.chain_id].source_vertex_run
    for vertex in (run[0], run[-1]):
        fans = [f for f in geometry.local_face_fan_facts.values() if f.source_vertex_id == vertex]
        parents = {f.patch_id: f.patch_id for f in fans}
        for a in adjacencies:
            if (a is seam or a.chain_id in sewn) and vertex in geometry.chain_facts[a.chain_id].source_vertex_run:
                parents[find_root(parents, a.first_patch_id)] = find_root(parents, a.second_patch_id)
        together = find_root(parents, seam.first_patch_id)
        turn = fsum(f.interior_angle_sum for f in fans if find_root(parents, f.patch_id) == together)
        if not structural_match(turn - 2 * pi, 0.):
            return False
    return True


def _closure(context, rigidity, part, path_patches, d, angles_ok):
    """Test a redundant seam in the unchanged, overlap-checked tree frame.

    Every merge on the path must have tested triangles in this frame.
    An unframed leaf off the path is immaterial. No triangle moves here.
    """
    first, second, chain = d.first_patch_id, d.second_patch_id, d.chain_id
    if part is None or not (path_patches | {first, second}) <= part.rotation_by_patch.keys():
        return FrameClosure("NO_SHARED_RIGID_FRAME")
    delta = _seam_turn(part, part, first, second, chain, context, rigidity)
    if delta is None:
        return FrameClosure("NON_RIGID_SEAM")
    # Frobenius distance divided by sqrt(2) equals 2 sin(turn / 2).
    turn = (sum(dist(a, b) ** 2 for a, b in zip(delta, identity())) / 2) ** 0.5
    normal_error = dist(part.patch_normal(first, rigidity), part.patch_normal(second, rigidity))
    gaps = tuple((v, dist(*(part.point(p, v, context.source_snapshot) for p in (first, second))))
                 for v in context.geometry_facts.chain_facts[chain].source_vertex_run)
    return _station_proof(context, d, gaps, turn, normal_error, angles_ok)


def station_depth(source, face, a, b):
    """Transverse reach of an incident face from the station edge."""
    axis = normalize(subtract(b, a))
    return max(length(cross(axis, subtract(source.vertices[v].position, a)))
               for v in source.faces[face].vertex_ids)


def _station_proof(context, d, gaps, turn=0., normal_error=0., angles_ok=True):
    """One physical coincidence budget for transported rails, closures and solve nodes."""
    uses = context.topology_snapshot.patch_chains
    if uses[d.first_patch_chain_id].orientation_sign == uses[d.second_patch_chain_id].orientation_sign:
        return FrameClosure("INCOMPATIBLE_WINDING")
    geometry = context.geometry_facts
    facts = geometry.chain_facts[d.chain_id]
    if not facts.segments or any(not s.length > EPSILON for s in facts.segments):
        return FrameClosure("DEGENERATE_SEAM")
    # Bound transverse drift by both incident faces. The length of a slit
    # alone can exceed the entire perimeter of a long, narrow tube.
    source = context.source_snapshot
    span = facts.length
    for side in (d.first_patch_chain_id, d.second_patch_chain_id):
        faces = geometry.patch_chain_facts[side].segment_side_face_ids
        if len(faces) != len(facts.segments) or None in faces:
            return FrameClosure("MISSING_SIDE_FACE")
        for segment, face in zip(facts.segments, faces):
            a = source.vertices[segment.start_source_vertex_id].position
            b = source.vertices[segment.end_source_vertex_id].position
            span = min(span, station_depth(source, face, a, b))
    drift = RESIDUAL_TOLERANCE_PER_SPAN * span
    if not angles_ok:
        reason = "ANGLE_CONFLICT"
    elif not (turn <= RESIDUAL_TOLERANCE_PER_SPAN and normal_error <= RESIDUAL_TOLERANCE_PER_SPAN):
        reason = "INCOMPATIBLE_TRANSFORM"
    elif len(gaps) != len(facts.segments) + 1 or not all(gap <= drift for _, gap in gaps):
        reason = "STATION_GAP"
    else:
        reason = "CLOSED"
    return FrameClosure(reason, turn, normal_error, tuple(gaps), drift)


def _planar_patch_ids(geometry) -> set[str]:
    """Patches without curvature: every face-fan normal lies within tau_angle of the patch normal.

    The flatness of Layer 5 is the agreement of normals by the angle predicate; the lattice's flat patch
    (line_lattice.boundary_normals) asks instead that the boundary develops without a change of length.
    """

    # A face without measurable width cannot carry a frame. This relative
    # G2 test is independent of the absolute epsilon for normal construction.
    worst = {d.entity_ids[0]: pi for d in geometry.diagnostics if d.code == "GEOMETRY_FACE_NEAR_ZERO_AREA"}
    for fan in geometry.local_face_fan_facts.values():
        patch_id = str(fan.patch_id)
        facts = geometry.patch_facts.get(fan.patch_id)
        if facts is None or length(facts.normal) <= EPSILON or length(fan.normal) <= EPSILON:
            worst[patch_id] = pi
            continue
        worst[patch_id] = max(worst.get(patch_id, 0.), vector_angle(fan.normal, facts.normal))
    return {patch_id for patch_id, angle in worst.items() if angle_match(angle)}


def _warped_patch_ids(geometry, directional_evidence) -> set[str]:
    """Patches with a boundary run outside the patch plane.

    A single warped n-gon has only its own average normal as face-fan normal,
    so the fan test cannot see the warp; its runs can. A run leaves the plane
    when it climbs out of it by more than the planar tolerance at the patch
    scale (square root of the area), so a centimetre-long edge with a tilted
    direction does not warp a metre-wide face: the climb over that scale,
    as the sine of an angle, lies within tau_angle.
    """

    warped: set[str] = set()
    for e in directional_evidence:
        facts = geometry.patch_facts.get(e.patch_id)
        if facts is None or length(facts.normal) <= EPSILON:
            continue
        climb = abs(dot(normalize(e.direction), normalize(facts.normal))) * e.length
        if not angle_match(asin(min(1., climb / facts.area ** 0.5))):
            warped.add(str(e.patch_id))
    return warped


def _chain_vertex_split(source, chain) -> tuple[tuple[str, ...], tuple[str, ...]]:
    counts: dict[str, int] = {}
    for edge_id in chain.source_edge_ids:
        for vertex_id in source.edges[_key(source.edges, str(edge_id))].vertex_ids:
            counts[str(vertex_id)] = counts.get(str(vertex_id), 0) + 1
    interior = tuple(sorted(v for v, count in counts.items() if count >= 2))
    endpoints = tuple(sorted(v for v, count in counts.items() if count == 1))
    return interior, endpoints


def _chain_ids_by_source_vertex(source, topology) -> dict[str, set[str]]:
    incident: dict[str, set[str]] = {}
    for chain in topology.chains.values():
        for edge_id in chain.source_edge_ids:
            for vertex_id in source.edges[_key(source.edges, str(edge_id))].vertex_ids:
                incident.setdefault(str(vertex_id), set()).add(str(chain.id))
    return incident


def _angle_by_source_vertex(context) -> dict[str, float]:
    angles: dict[str, float] = {}
    topology = context.topology_snapshot
    for vertex_id, facts in context.geometry_facts.vertex_facts.items():
        vertex = topology.vertices.get(vertex_id)
        if vertex is None:
            continue
        for source_vertex_id in vertex.source_vertex_ids:
            angles[str(source_vertex_id)] = facts.interior_angle_sum
    return angles


def _border_source_vertices(source) -> set[str]:
    selected = {str(face_id) for face_id in source.selected_face_ids} or {
        str(face_id) for face_id in source.faces
    }
    face_count_by_edge: dict[str, int] = {}
    for face_id, face in source.faces.items():
        if str(face_id) not in selected:
            continue
        for edge_id in face.edge_ids:
            face_count_by_edge[str(edge_id)] = face_count_by_edge.get(str(edge_id), 0) + 1
    border: set[str] = set()
    for edge_id, count in face_count_by_edge.items():
        if count != 2:
            for vertex_id in source.edges[_key(source.edges, edge_id)].vertex_ids:
                border.add(str(vertex_id))
    return border


def _key(mapping, wanted: str):
    if wanted in mapping:
        return wanted
    for key in mapping:
        if str(key) == wanted:
            return key
    raise KeyError(wanted)


# Overlap gate (plan Slice U). Each island part with a rigid frame keeps its
# patches' placement (world -> part frame) and its face triangles in that
# frame. A part without rigid patches has no placement.


@dataclass
class _Placement:
    rotation_by_patch: dict
    offset_by_patch: dict
    normal: tuple
    triangles: list
    triangle_patches: list[str] = field(default_factory=list)
    source_sites: list = field(default_factory=list)
    widths: list = field(default_factory=list)  # of the source face of each triangle
    developments: dict = field(default_factory=dict)
    station_bounds: dict = field(default_factory=dict)

    def point(self, patch, vertex, source):
        chart = self.developments.get(patch)
        point = chart.points[vertex] if chart else source.vertices[vertex].position
        return _place(self.rotation_by_patch[patch], self.offset_by_patch[patch], point)

    def patch_normal(self, patch, rigidity):
        normal = (0., 0., 1.) if patch in self.developments else normalize(rigidity.normal_by_patch[patch])
        return rotate(self.rotation_by_patch[patch], normal)

    def record_bounds(self, proof):
        for vertex, _ in proof.station_gaps:
            self.station_bounds[vertex] = max(self.station_bounds.get(vertex, 0.), proof.drift)


def _freeze_frame(part, members, strips):
    """Preserve a verified subframe even when a flexible fringe is attached, and that of a strip by role that lies alone."""
    if not part or len(members) < 2 and members[0] not in strips:
        return None
    if not part.developments and (not part.station_bounds or len(part.rotation_by_patch) == len(members)):
        return None
    return TransportFrame(
        part.normal,
        tuple((p, part.rotation_by_patch[p], part.offset_by_patch[p]) for p in members if p in part.rotation_by_patch),
        tuple((p, tuple(chart.points.items())) for p, chart in sorted(part.developments.items())),
        tuple(sorted(part.station_bounds.items())),
    )


def _initial_placements(context, rigidity: SeamRigidity, transitions):
    source = context.source_snapshot
    topology = context.topology_snapshot
    position = {str(vertex_id): vertex.position for vertex_id, vertex in source.vertices.items()}
    transitions = {t.patch_id: t for t in transitions}
    neighbours = defaultdict(dict)
    for a in context.relation_snapshot.patch_adjacencies.values():
        neighbours[a.first_patch_id][a.chain_id], neighbours[a.second_patch_id][a.chain_id] = a.second_patch_id, a.first_patch_id
    placements, invalid, refusals = {}, set(), {}
    for patch_id, patch in topology.patches.items():
        key = str(patch_id)
        chart = None
        transition = transitions.get(key)
        window = transition and isinstance(transition.reading, WindowProfile)
        rigid = key in rigidity.planar_patch_ids and key not in rigidity.warped_patch_ids
        # The ordinary rigid frame has precedence. A small bend can be
        # detectable in the profile while still inside its planarity budget.
        if transition and not rigid:
            chart = develop_transition(source, topology, transition)
            if chart is None:
                refusals[key] = "METRIC_OR_WINDING"
                # A window is an optional proof on a flexible wall. Without
                # it one attachment is still legal, never a bridge.
                if not window:
                    invalid.add(key)
                placements[key] = None
                continue
        elif not rigid and not (chart := develop_fold([source.faces[f].vertex_ids for f in patch.source_face_ids],
                                                      position, neighbours[key])):
            placements[key] = None
            continue
        normal = (0., 0., 1.) if chart else normalize(rigidity.normal_by_patch[key])
        u, v = _plane_basis(normal)
        triangles, sites, widths = [], [], []
        for face_id in patch.source_face_ids:
            vertices = source.faces[face_id].vertex_ids
            points = [(chart.points if chart else position)[v] for v in vertices]
            rim = [position[v] for v in vertices]
            width = min((station_depth(source, face_id, a, b) for a, b in zip(rim, rim[1:] + rim[:1])
                         if dist(a, b) > EPSILON), default=0.)
            for i0, i1, i2 in _ear_clip([(dot(point, u), dot(point, v)) for point in points]):
                triangles.append((points[i0], points[i1], points[i2]))
                widths.append(width)
                sites.append((vertices[i0], vertices[i1], vertices[i2]))
        placements[key] = _Placement({key: identity()}, {key: (0.0, 0.0, 0.0)}, normal, triangles,
                                     [key] * len(triangles), sites, widths, {key: chart} if chart else {})
        if window and chart and _overlaps(placements[key], triangles, widths=widths, internal=True):
            refusals[key] = "SELF_OVERLAP"
            placements[key] = None
    return placements, invalid, refusals


def _rail_basis(part, patch, neighbour, chain, context, rigidity):
    chart = part.developments.get(patch)
    if chart and neighbour != chart.supports.get(chain):
        return None
    stations = context.geometry_facts.chain_facts[chain].source_vertex_run
    if len(stations) < 2:
        return None
    a, b = (part.point(patch, stations[i], context.source_snapshot) for i in (0, -1))
    normal = part.patch_normal(patch, rigidity)
    across = cross(normal, subtract(b, a))
    if not length(across) > EPSILON:
        return None
    across = normalize(across)
    return cross(across, normal), across, normal


def _seam_turn(a, b, first, second, chain, context, rigidity):
    """Rotate the second frame into the first for both joins and cycle closures."""
    if first not in a.developments and second not in b.developments:
        if not is_rigid_seam(rigidity, chain, first, second):
            return None
        expected = unfold_rotation(rigidity, context.geometry_facts, chain, first, second, a.rotation_by_patch[first])
        return compose(expected, _transpose(b.rotation_by_patch[second]))
    target = _rail_basis(a, first, second, chain, context, rigidity)
    moving = _rail_basis(b, second, first, chain, context, rigidity)
    if target and moving:
        return compose(_transpose(target), moving)
    return None


def _laid_over(first_part, second_part, first, second, chain, context, rigidity):
    """The turn and the shift of the second part onto the first over their seam, by its first station; where the first
    part has each station, how far from it the second then lies, and how far if laid by the last station. None where no
    frame crosses the seam."""
    turn = _seam_turn(first_part, second_part, first, second, chain, context, rigidity)
    if turn is None:
        return None
    source, stations = context.source_snapshot, context.geometry_facts.chain_facts[chain].source_vertex_run
    targets = {v: first_part.point(first, v, source) for v in stations}
    shift = subtract(targets[stations[0]], rotate(turn, second_part.point(second, stations[0], source)))
    off = {v: subtract(targets[v], _place(turn, shift, second_part.point(second, v, source))) for v in stations}
    if first in first_part.developments or second in second_part.developments:
        # The map is flat: a station that stands off the plane of its wall leaves no gap on it.
        off = {v: subtract(d, scale(first_part.normal, dot(first_part.normal, d))) for v, d in off.items()}
    return turn, shift, targets, *(tuple((v, dist(off[v], off[end])) for v in stations) for end in (stations[0], stations[-1]))


def _open_banks(context, rigidity, transitions, placements):
    """Take the frame of every strip by role with a rail that does not lie on its framed neighbour, and name it. Each
    rail is asked of the two patches alone, before anything is sewn."""
    seams = {a.chain_id: a for a in context.relation_snapshot.patch_adjacencies.values()}
    loose = {}
    for transition in transitions:
        for key in transition.patch_chain_ids if transition.origin == "BEVEL" else ():
            seam = seams[context.topology_snapshot.patch_chains[key].chain_id]
            sides = seam.first_patch_id, seam.second_patch_id
            parts = [placements[p] for p in sides]
            laid = None if None in parts else _laid_over(*parts, *sides, seam.chain_id, context, rigidity)
            # From either end: which one a chain starts at is a name.
            if None not in parts and not (laid and all(_station_proof(context, seam, gaps).reason == "CLOSED" for gaps in laid[3:])):
                loose[transition.patch_id] = "RAIL_OFF_ITS_WALL"
    placements.update(dict.fromkeys(loose))
    return loose


def _join_placements(first_part, second_part, adjacency, rigidity, context, beside=None):
    """Free patches carry no transform. Never discard a transform to force a JOIN.

    beside: the patches that want clear room round them; one they share a vertex with may touch them."""
    if first_part is None or second_part is None:
        return first_part if second_part is None else second_part, "", False, ()
    first, second, chain = adjacency.first_patch_id, adjacency.second_patch_id, adjacency.chain_id
    if first not in first_part.rotation_by_patch or second not in second_part.rotation_by_patch:
        return None, STITCH_FRAME_BARRIER, False, ()
    if len(second_part.triangles) > len(first_part.triangles):
        first_part, second_part, first, second = second_part, first_part, second, first
    proof = None
    laid = _laid_over(first_part, second_part, first, second, chain, context, rigidity)
    if laid is None:
        return None, STITCH_FRAME_BARRIER, False, ()
    turn, shift, targets, gaps, _ = laid
    transfer = first in first_part.developments or second in second_part.developments
    fixed = {}
    if transfer or (len(gaps) > 2 and chain in rigidity.straight_chain_ids):
        # Endpoints of an ordinary hinge are on its rotation axis. Interior
        # stations acquire a common position only across this pair of uses.
        fixed = {v: targets[v] for v, gap in gaps[1:-1] if gap > EPSILON}
    if transfer or fixed:
        proof = _station_proof(context, adjacency, gaps)
        if proof.reason != "CLOSED":
            kind = "transition rail" if transfer else "hinge"
            return None, f"{kind}: {proof.reason}", False, ()
    moved_triangles = [
        tuple(_place(turn, shift, point) for point in triangle) for triangle in second_part.triangles
    ]
    if fixed:
        for i, (patch, sites) in enumerate(zip(second_part.triangle_patches, second_part.source_sites)):
            if patch != second or not any(v in fixed for v in sites):
                continue
            before = moved_triangles[i]
            after = tuple(fixed.get(v, p) for v, p in zip(sites, before))
            # A turned triangle is a fold only where it is deeper than the assembly budget of its face (as in _overlaps):
            # a corner cut off at a vertex that lies on a straight side has no winding of its own.
            limit = RESIDUAL_TOLERANCE_PER_SPAN * second_part.widths[i] * max(map(dist, after, after[1:] + after[:1]))
            areas = [dot(first_part.normal, cross(subtract(q, p), subtract(r, p))) for p, q, r in (before, after)]
            if min(areas) < -limit and max(areas) > limit:
                return None, "station projection reverses winding", False, ()
            moved_triangles[i] = after
    witness, sites = [], defaultdict(set)
    for part in (first_part, second_part) if beside else ():
        for patch, row in zip(part.triangle_patches, part.source_sites):
            sites[patch].update(row)

    def clear(i, j):
        p, q = first_part.triangle_patches[i], second_part.triangle_patches[j]
        return (p in beside or q in beside) and sites[p].isdisjoint(sites[q])

    if _overlaps(first_part, moved_triangles, witness=witness, widths=second_part.widths, clear=clear if beside else None):
        a, b = witness
        pair = first_part.triangle_patches[a], second_part.triangle_patches[b]
        return None, "would overlap the island", True, pair
    for patch_id, patch_rotation in second_part.rotation_by_patch.items():
        first_part.rotation_by_patch[patch_id] = compose(turn, patch_rotation)
        first_part.offset_by_patch[patch_id] = _place(turn, shift, second_part.offset_by_patch[patch_id])
    first_part.triangles.extend(moved_triangles)
    first_part.triangle_patches.extend(second_part.triangle_patches)
    first_part.source_sites.extend(second_part.source_sites)
    first_part.widths.extend(second_part.widths)
    first_part.developments.update(second_part.developments)
    for v, bound in second_part.station_bounds.items():
        first_part.station_bounds[v] = max(first_part.station_bounds.get(v, 0.), bound)
    if proof:
        first_part.record_bounds(proof)
    return first_part, "", True, ()


def _overlaps(part: _Placement, moved_triangles, tolerance=None, witness=None, widths=(), *, internal=False, clear=None) -> bool:
    u, v = _plane_basis(part.normal)

    def flat(triangle):
        return tuple((dot(point, u), dot(point, v)) for point in triangle)

    moved = [flat(triangle) for triangle in moved_triangles]
    if not moved:
        return False
    reach = (0.,)
    if clear:  # a touch is looked for as wide as its budget
        reach = RESIDUAL_TOLERANCE_PER_SPAN * max(widths), -RESIDUAL_TOLERANCE_PER_SPAN * max(widths)
    moved_low = tuple(min(point[i] for triangle in moved for point in triangle) - reach[0] for i in range(2))
    moved_high = tuple(max(point[i] for triangle in moved for point in triangle) + reach[0] for i in range(2))
    low, high = moved_low, moved_high
    placed = []
    for index, triangle in enumerate(part.triangles):
        flat_triangle = flat(triangle)
        if all(
            max(point[i] for point in flat_triangle) >= low[i] and min(point[i] for point in flat_triangle) <= high[i]
            for i in range(2)
        ):
            placed.append((index, flat_triangle))
    if not placed:
        return False
    cell = max(high[0] - low[0], high[1] - low[1]) / 32.0 or 1.0
    # Only cells inside the moved triangles' inclusive index bounds can be queried.
    first = tuple(int((moved_low[i] - low[i]) // cell) for i in range(2))
    last = tuple(int((moved_high[i] - low[i]) // cell) for i in range(2))

    def cells(triangle):
        xs = [int((point[0] - low[0] + r) // cell) for point in triangle for r in reach]
        ys = [int((point[1] - low[1] + r) // cell) for point in triangle for r in reach]
        x_range = range(max(first[0], min(xs)), min(last[0], max(xs)) + 1)
        y_range = range(max(first[1], min(ys)), min(last[1], max(ys)) + 1)
        return [(x, y) for x in x_range for y in y_range]

    grid: dict = {}
    for index, (_, triangle) in enumerate(placed):
        for key in cells(triangle):
            grid.setdefault(key, []).append(index)
    for other, triangle in enumerate(moved):
        seen: set = set()
        for key in cells(triangle):
            for index in grid.get(key, ()):
                if internal and placed[index][0] >= other:
                    continue
                if index not in seen:
                    seen.add(index)
                    first_triangle = placed[index][1]
                    limit = tolerance
                    if limit is None:  # the assembly budget on the narrower of the two faces
                        limit = RESIDUAL_TOLERANCE_PER_SPAN * min(part.widths[placed[index][0]], widths[other])
                    if clear and clear(placed[index][0], other):
                        limit = -limit
                    if _triangles_overlap(first_triangle, triangle, limit):
                        if witness is not None:
                            witness.extend((placed[index][0], other))
                        return True
    return False


def _triangles_overlap(first, second, tolerance) -> bool:
    """Separating-axis test; triangles that only touch do not overlap."""

    for triangle, other in ((first, second), (second, first)):
        for i in range(3):
            start, end = triangle[i], triangle[(i + 1) % 3]
            nx, ny = end[1] - start[1], start[0] - end[0]
            size = (nx * nx + ny * ny) ** 0.5
            if size <= EPSILON:
                return False
            own = [(nx * x + ny * y) / size for x, y in triangle]
            theirs = [(nx * x + ny * y) / size for x, y in other]
            if max(own) <= min(theirs) + tolerance or max(theirs) <= min(own) + tolerance:
                return False
    return True


def _ear_clip(points) -> list[tuple[int, int, int]]:
    """Triangles of a simple polygon (a concave n-gon keeps its notch empty)."""

    count = len(points)
    if count < 3:
        return []
    signed_area = sum(
        points[i][0] * points[(i + 1) % count][1] - points[(i + 1) % count][0] * points[i][1]
        for i in range(count)
    )
    remaining = list(range(count)) if signed_area > 0.0 else list(range(count))[::-1]

    def turn(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])

    triangles = []
    while len(remaining) > 3:
        for k in range(len(remaining)):
            i0, i1, i2 = remaining[k - 1], remaining[k], remaining[(k + 1) % len(remaining)]
            a, b, c = points[i0], points[i1], points[i2]
            if turn(a, b, c) <= EPSILON * EPSILON:
                continue
            if any(
                turn(a, b, points[j]) > 0.0 and turn(b, c, points[j]) > 0.0 and turn(c, a, points[j]) > 0.0
                for j in remaining
                if j not in (i0, i1, i2)
            ):
                continue
            triangles.append((i0, i1, i2))
            remaining.pop(k)
            break
        else:  # degenerate rest: close it as a fan
            break
    triangles.extend((remaining[0], remaining[i], remaining[i + 1]) for i in range(1, len(remaining) - 1))
    return triangles


def _plane_basis(normal):
    u = normalize(cross(normal, (1.0, 0.0, 0.0) if abs(normal[0]) < 0.9 else (0.0, 1.0, 0.0)))
    return u, cross(normal, u)


def _place(matrix, offset, point):
    rotated = rotate(matrix, point)
    return (rotated[0] + offset[0], rotated[1] + offset[1], rotated[2] + offset[2])


def _transpose(matrix):
    return tuple(tuple(matrix[j][i] for j in range(3)) for i in range(3))


# Rigid rotations, shared with the skeleton's unfolded frame.


def chain_axis(geometry, chain_id):
    facts = geometry.chain_facts.get(chain_id)
    if facts is None:
        return (0.0, 0.0, 1.0)
    if facts.chord_length > EPSILON:
        return normalize(facts.chord_direction)
    for segment in facts.segments:
        if segment.length > EPSILON:
            return normalize(segment.direction)
    return (0.0, 0.0, 1.0)


def identity():
    return ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def rotation_about(axis, angle):
    x, y, z = normalize(axis)
    c, s, t = cos(angle), sin(angle), 1.0 - cos(angle)
    return (
        (t * x * x + c, t * x * y - s * z, t * x * z + s * y),
        (t * x * y + s * z, t * y * y + c, t * y * z - s * x),
        (t * x * z - s * y, t * y * z + s * x, t * z * z + c),
    )


def compose(a, b):
    return tuple(
        tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3))
        for i in range(3)
    )


def rotate(matrix, vector):
    if matrix is None:
        return vector
    return tuple(sum(matrix[i][k] * vector[k] for k in range(3)) for i in range(3))
