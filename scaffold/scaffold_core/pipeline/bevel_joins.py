"""
Layer: pipeline

Rules:
- Propose support preferences on whole bound seams after pass 3.
- Keep DD-55 classes and all unrelated directives. G5 decides actual stitches.
- A junction is a leaf. Only a strip with compatible rail owners may bridge.
- A user's cut goes before the support preference: with one rail cut the strip is sewn on its other rail, and a contact
  that is cut leaves the choice of its junction.
- Every junction is sewn last, where it has room: the plan names all its contacts, in the order to try, and after them
  its borders with a patch of excluded faces alone.
"""

from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from math import fsum

from scaffold_core.constants import DEFAULT_FLOAT_EPSILON
from scaffold_core.layer_1_topology.queries import patch_chains_in_loop
from scaffold_core.layer_2_geometry.build import chain_segments
from scaffold_core.layer_2_geometry.measures import dot, float32_radius
from scaffold_core.layer_3_relations.line_lattice import chain_order
from scaffold_core.layer_3_relations.build import is_normal_patch_adjacency
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.layer_4_features.build import straight_in_space
from scaffold_core.layer_5_runtime.islands import STITCH_DEFECT_REASON, QuiltTopology, StitchOutcome, is_rigid_seam
from scaffold_core.pipeline.bevel_binding import (
    BevelBinding, BevelChainKind, bevel_transitions, exact_patches, excluded_borders, patch_owners,
)
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.seam_plan import SeamProposal, proposal_scope
from scaffold_core.user_filters.build import rail_preferences, rib_preference
from scaffold_core.user_filters.model import (
    RULE_BEVEL_WITH_ITS_SURFACES, PatchClass, SeamDirective, SeamDirectiveKind,
)

_JOIN_RULE = "Join Bevels"
_BELT_RULE = "Join Bevels: common horizontal support"
_CUT_RULE = "Join Bevels: beside the user's cut"


def _seams(adjacent, transition, slot, logical_sides):
    """Admit only a complete observed slot with matching G3 seams and G4 sections."""
    patch = transition.strip.patch.id
    records = getattr(transition, slot.lower())
    rail = slot in ("RAIL_A", "RAIL_B")
    if not records or (rail and any(r.opposite is None for r in records)):
        raise ValueError(f"BEVEL_JOIN_MISSING_SIDE {patch}")
    if not transition.whole(slot):
        raise ValueError(f"BEVEL_JOIN_PARTIAL_SIDE {patch} {slot}")
    if len(records) > 1:
        uses = tuple(r.use.id for r in records)
        if uses not in logical_sides and uses[::-1] not in logical_sides:
            raise ValueError(f"BEVEL_JOIN_INCOMPATIBLE_SIDE {patch}")
    pieces = []
    for record in records:
        use, other = record.use, record.opposite
        if other is None:
            continue
        seam = adjacent.get(use.chain_id)
        if (seam is None or {(seam.first_patch_id, seam.first_patch_chain_id),
                             (seam.second_patch_id, seam.second_patch_chain_id)}
                != {(patch, use.id), (other.patch_id, other.id)}):
            raise ValueError(f"BEVEL_JOIN_PARTIAL_SIDE {patch} {use.chain_id}")
        pieces.append((record, seam))
    return pieces


def _corner_space(context, fans, junction, support, pair):
    """An isometric opening needs a gap at the one shared rail/contact vertex."""
    geometry, topology = context.geometry_facts, context.topology_snapshot
    # One vertex cannot prove clearance along a multi-edge end profile.
    if (len(topology.patches[junction].source_face_ids) != 1
            or any(len(topology.chains[end.chain_id].source_edge_ids) != 1 for _, _, end in pair)):
        return "compound contact"
    endpoints = [{use.start_vertex_id, use.end_vertex_id} for _, rail, end in pair for use in (rail, end)]
    shared = set.intersection(*endpoints)
    if len(shared) != 1 or geometry is None:
        return "missing corner"
    vertex, = shared
    facts = geometry.vertex_facts.get(vertex)
    expected = {junction, support, *(patch for patch, _, _ in pair)}
    if (not facts or facts.is_boundary or len(expected) != 4
            or fans.get(vertex) != Counter(expected)):
        return "incomplete corner"
    return None if facts.angle_defect > 0 else "no free sector"


def _rank_contacts(context, junction, choices, rule):
    """The excluded contact anchors the oriented loop, independently of its first use."""
    topology, facts = context.topology_snapshot, context.geometry_facts.chain_facts

    def radius(chain):
        return fsum(float32_radius(s.start_position) + float32_radius(s.end_position)
                    for s in facts[chain].segments)

    # Compare every interval with the best measured length. Do not chain near-equalities.
    order = chain_order(topology, context.source_snapshot)
    best = min(choices, key=lambda c: (*c[:-1], order[c[-1]]))
    error = radius(best[-1])
    tied = {c[-1] for c in choices if c[:2] == best[:2] and c[2] - best[2] <= error + radius(c[-1])}
    if len(tied) == 1:
        return next(iter(tied)), rule
    starts = []
    for loop in topology.patches[junction].loop_ids:
        row = tuple(topology.patch_chains[u].chain_id for u in topology.loops[loop].patch_chain_ids)
        starts.extend(c for i, c in enumerate(row) if c in tied and row[i - 1] not in tied)
    if len(starts) == 1:
        return starts[0], rule
    return min(tied, key=order.get), f"{rule} BEVEL_JOIN_CONTACT_TIE"


def _junction_owner(junction, choices, supports, context, fans, surfaces):
    """Resolve the belt first. Existing contact rank breaks ties within it.

    Two strips share a surface when the patch across a rail the plan joins is the same for both. Beside a strip whose
    side the user changed, `surfaces` holds those patches for each contact. There, without a belt, a strip that shares
    no surface with the others goes first.
    """
    shared = {p: pair for p, pair in supports.items() if len({s for s, _, _ in pair}) >= 2}
    reason = "ambiguous belt" if shared else "no common belt"
    if len(shared) == 1:
        support, pair = next(iter(shared.items()))
        if len(pair) == 2:
            reason = _corner_space(context, fans, junction, support, pair)
            if not reason:
                contacts = {end.chain_id for _, _, end in pair}
                return _rank_contacts(context, junction,
                                      [c for c in choices if c[-1] in contacts], _BELT_RULE)
    alone = [c for c in choices if not any(surfaces[c[-1]] & s for k, s in surfaces.items() if k != c[-1])]
    return _rank_contacts(context, junction, alone or choices, f"{_JOIN_RULE}: junction fallback ({reason})")


def _coverage_error(required, covered, *, missing_contacts=False):
    if missing_contacts or covered != required:
        return ValueError("BEVEL_JOIN_INCOMPLETE uncovered contacts or seams")
    return None


def _rail_refusal(source, topology, patch, rails, seams):
    """What no plan can join: a rail on a part of a Chain, or with a turn from one Chain to the next."""
    for slot, rail in zip(("RAIL_A", "RAIL_B"), map(set, rails)):
        parts = {c: part for c in seams if (part := rail.intersection(topology.chains[c].source_edge_ids))}
        if any(len(part) != len(topology.chains[c].source_edge_ids) for c, part in parts.items()):
            return ValueError(f"BEVEL_JOIN_PARTIAL_SIDE {patch.id} {slot}")
        segments = {c: chain_segments(source, topology, topology.chains[c], [])[1] for c in parts}
        for loop in patch.loop_ids:
            uses = patch_chains_in_loop(topology, loop)
            for a, b in zip(uses, uses[1:] + uses[:1]):
                if {a.chain_id, b.chain_id} <= parts.keys() and not straight_in_space(a, b, segments)[0]:
                    return ValueError(f"BEVEL_JOIN_INCOMPATIBLE_SIDE {patch.id}")
    return None


def inferred_join_refusals(source, topology, components):
    """Prove rejection of every connected proposal or defer the entire review.

    A rail that no plan can join refuses its proposal. A strip can only
    decide its own seams. Even granting it every incident adjacency cannot
    cover a junction's seam to an ordinary patch. Only a face the user
    excluded there makes that seam a cut.
    """
    owner = patch_owners(source, topology)
    incident = defaultdict(set)
    incidence = build_chain_patch_chain_incidence_index(topology)
    for chain, uses in incidence.items():
        if is_normal_patch_adjacency(uses):
            for use in uses:
                incident[use.patch_id].add(chain)
    bind_errors, join_errors = [], []
    for request in components:
        strips, junctions, rails = request["strips"], request["junctions"], request["rails"]
        if not strips or not junctions or len(rails) != len(strips) or request.get("authored_faces"):
            return ()
        if {j for _, j, _ in request["contacts"]} != set(range(len(junctions))):
            return ()  # A standalone junction does not request any seam.
        try:
            patches = tuple(exact_patches(strips + junctions, owner))
        except ValueError as exc:
            if not str(exc).startswith("BEVEL_BIND_PATCH_SPLIT "):
                return ()
            bind_errors.append(exc)
            continue
        refused = filter(None, (_rail_refusal(source, topology, p, r[1:3], incident[p.id]) for p, r in zip(patches, rails)))
        if error := next(refused, None):
            join_errors.append(error)
            continue
        # A border is legal at a free end, never on a rail. Leave missing
        # or compound sides to binding and the ordered checks in the planner.
        roles = {p.id for p in patches}
        for patch, (kind, a, b, _, _) in zip(patches, rails):
            sides = {frozenset(topology.chains[c].source_edge_ids) for c in incident[patch.id]
                     if any(u.patch_id not in roles for u in incidence[c])}
            if kind != "OPEN" or not {frozenset(a), frozenset(b)} <= sides:
                return ()
        possible = {c for p in patches[:len(strips)] for c in incident[p.id]}
        required = {c for p in patches for c in incident[p.id]}
        cuts, *_ = excluded_borders(source, topology, patches[len(strips):], request.get("excluded_faces", frozenset()))
        error = _coverage_error(required - cuts, possible)
        if error is None:
            return ()
        join_errors.append(error)
    return tuple(bind_errors + join_errors)


def bevel_proposals(context: PipelineContext, binding: BevelBinding, rigidity, *, structure=None) -> tuple[SeamProposal, ...]:
    """Require complete attachments before submitting the bound strips for planning."""
    filters, topology = context.filter_snapshot, context.topology_snapshot
    if filters is None or topology is None or context.relation_snapshot is None or not filters.patch_classes:
        raise ValueError("BEVEL_JOIN_CONTEXT requires classified pass 3")
    junctions = {p.id for p in binding.joined_junctions}
    bevels = junctions | {s.patch.id for s in binding.strips}
    if not bevels:
        return ()
    classes = {c.patch_id: c.patch_class for c in filters.patch_classes
               if not c.is_bevel and (c.patch_class is not PatchClass.UNRESOLVED or c.patch_id in binding.excluded_patches)}
    adjacent = {}
    for a in context.relation_snapshot.patch_adjacencies.values():
        if a.first_patch_id in bevels or a.second_patch_id in bevels:
            if a.chain_id in adjacent or a.first_patch_id == a.second_patch_id:
                raise ValueError(f"BEVEL_JOIN_AMBIGUOUS {a.chain_id}")
            adjacent[a.chain_id] = a

    if structure is not None:
        structure.require_topology(context)
        if structure.bevel_binding is not binding:
            raise ValueError("BEVEL_JOIN_CONTEXT inconsistent binding")
        transitions = structure.bevel_transitions
    else:
        # An isolated inferred component needs the same evidence, without rebuilding every spine.
        transitions = bevel_transitions(context, binding)
    borders = binding.excluded_borders & adjacent.keys()
    # The cuts of the user, and at a border to excluded faces those of any rule: they stay as they are.
    asked = {d.chain_id: d for d in filters.directives
             if d.by_user or d.chain_id in borders and d.kind is SeamDirectiveKind.SPLIT}
    decisions, choices, reasons = dict.fromkeys(borders, False), defaultdict(list), {}
    surfaces, changed = defaultdict(dict), set()
    beside, tries = set(), {}  # the junctions beside a cut of the user; the contacts of each junction in the order to try
    supports = defaultdict(lambda: defaultdict(list))
    logical_sides = {s.patch_chain_ids for c in context.feature_snapshot.candidates
                     for s in c.sides if len(s.sections) > 1} if context.feature_snapshot else set()
    for transition in transitions:
        strip = transition.strip
        if strip.reading.is_closed:
            raise ValueError(f"BEVEL_JOIN_CLOSED {strip.patch.id}")
        for slot in ("START", "END"):
            if not getattr(transition, slot.lower()):
                raise ValueError(f"BEVEL_JOIN_MISSING_END {strip.patch.id} {slot}")
        sides = [_seams(adjacent, transition, slot, logical_sides) for slot in ("RAIL_A", "RAIL_B")]
        if not transition.supported:
            raise ValueError(f"BEVEL_JOIN_OWNER {strip.patch.id}")
        owners = tuple(tuple(r.opposite.patch_id for r, _ in side) for side in sides)
        preferences, rule = rail_preferences(strip.patch.id, owners, classes, filters.options.walls_apart)
        cut = [any(seam.chain_id in asked for _, seam in side) for side in sides]
        joined = tuple(not c for c in cut) if any(cut) else preferences
        if joined != preferences:
            rule = _CUT_RULE
        for side, join in zip(sides, joined):
            for _, seam in side:
                decisions[seam.chain_id] = join
                reasons[seam.chain_id] = rule
        for end in ("START", "END"):
            records = getattr(transition, end.lower())
            if records[0].role is BevelChainKind.FREE_END:
                for _, seam in _seams(adjacent, transition, end, logical_sides):
                    decisions[seam.chain_id] = False
                continue
            pair = [r for r in transition.contacts if r.junction_index == records[0].junction_index]
            if len(pair) != 1 or not transition.whole(end):
                raise ValueError(f"BEVEL_JOIN_CONTACT {records[0].use.chain_id}")
            (_, seam), = _seams(adjacent, transition, end, logical_sides)
            decisions[seam.chain_id] = False
            contact, = pair
            owner = contact.use.patch_id
            if any(cut) or seam.chain_id in asked:
                beside.add(owner)
            if joined != preferences:
                changed.add(owner)
            if seam.chain_id in asked:
                continue
            # Prefer a checkable hinge within a support class before comparing length.
            rigid = is_rigid_seam(rigidity, seam.chain_id, strip.patch.id, owner)
            choices[owner].append((not all(preferences), not rigid, -seam.shared_length, seam.chain_id))
            surfaces[owner][seam.chain_id] = {p for patches, join in zip(owners, joined) if join for p in patches}
            for rail_sides, join in zip(sides, joined):
                rail, _ = rail_sides[0 if end == "START" else -1]
                neighbor = rail.opposite.patch_id
                # When both rails may join, the stitch tree can keep either.
                if join and not all(joined):
                    supports[owner][neighbor].append((strip.patch.id, rail.opposite, contact.use))
    incomplete = choices.keys() | beside != junctions  # the user may have cut every contact of one
    if error := _coverage_error(adjacent.keys(), decisions.keys(), missing_contacts=incomplete):
        raise error
    places = defaultdict(list)
    for chain in borders & binding.excluded_places - asked.keys():
        ends = adjacent[chain].first_patch_id, adjacent[chain].second_patch_id
        rank = True, not is_rigid_seam(rigidity, chain, *ends), -adjacent[chain].shared_length, chain
        places[ends[ends[1] in junctions]].append(rank)
    geometry = context.geometry_facts
    fans = defaultdict(Counter)
    if geometry and choices:
        for fan in geometry.local_face_fan_facts.values():
            fans[fan.vertex_id][fan.patch_id] += 1
    for junction, candidates in choices.items():
        winner, reason = _junction_owner(junction, candidates, supports[junction], context, fans,
                                         surfaces[junction] if junction in changed else {})
        decisions[winner], reasons[winner] = True, reason
        tries[junction] = [winner]
        for group in (candidates, places[junction]):
            while rest := [c for c in group if c[-1] not in tries[junction]]:
                tries[junction].append(_rank_contacts(context, junction, rest, _JOIN_RULE)[0])

    requests = defaultdict(list)
    for chain, join in sorted(decisions.items()):
        a = adjacent[chain]
        kind = SeamDirectiveKind.JOIN if join else SeamDirectiveKind.SPLIT
        d = asked.get(chain) or SeamDirective(
            chain, a.first_patch_id, a.second_patch_id, kind, reasons.get(chain, _JOIN_RULE))
        for patch in (a.first_patch_id, a.second_patch_id):
            if patch in bevels:
                requests[patch].append(d)
    proposals = []
    for patch, directives in requests.items():
        owners = {p for d in directives if d.kind is SeamDirectiveKind.JOIN
                  for p in (d.first_patch_id, d.second_patch_id)}
        scope = proposal_scope(topology, "JOIN_BEVELS", owners | {patch}, {d.chain_id for d in directives})
        proposals.append(SeamProposal(scope, tuple(directives), tuple(tries.get(patch, ())), excluded=binding.excluded_patches))
    return tuple(proposals)


def check_bevel_joins(result: QuiltTopology, binding: BevelBinding, *, notes=None) -> frozenset[str]:
    """Require actual rail attachments and exactly one stitch per junction.

    What the assembly did not sew because of the user's cut lies apart. It is noted by name, with the outcome of each
    seam the plan joins. That is a strip with a cut rail, a junction where one ends, or another strip that ends there,
    and a junction with a cut contact. Without a cut a junction lies apart too, by name, when the assembly tried
    every contact of it and none had a place, and a strip, with the reasons, when both its rails were tried and neither
    had room. Any other loss is an error. Only a border the user excluded holds a junction in place of a contact.
    """
    def note(message):
        if notes is None:
            raise ValueError(message)
        notes.append(message)

    sewn = result.stitched_chain_ids
    asked = {d.chain_id for d in result.assembly.decisions if d.directive and d.directive.by_user}
    islands = result.assembly.island_by_patch_id
    seams = {s.patch.id: {r.use.chain_id for r in s.rail_a + s.rail_b} for s in binding.strips}
    ends = defaultdict(set)  # the strips at each junction
    for c in binding.contacts:
        junction = binding.junctions[c.junction_index].id
        ends[junction].add(binding.strips[c.strip_index].patch.id)
        seams.setdefault(junction, set()).update(s.use.chain_id for s in c.sides)
    cut = {p for p, chains in seams.items() if chains & asked}
    beside = cut.union(*({junction} | strips for junction, strips in ends.items() if strips & cut))

    def apart(patch, error):
        if patch not in beside:
            raise ValueError(error)
        outcomes = (f"{d.chain_id} {d.outcome.value}" for d in result.assembly.decisions
                    if d.chain_id in seams[patch] and d.directive and d.directive.kind is SeamDirectiveKind.JOIN)
        note(" ".join(("BEVEL_JOIN_APART_BY_USER", patch, *outcomes)))

    # No room for a strip. An angle defect is the shape of its wall; an angle that was not measured is no answer.
    no_room = {d.chain_id: f"{d.outcome.value} {d.reason}" for d in result.assembly.decisions
               if d.outcome in (StitchOutcome.OVERLAP, StitchOutcome.FRAME_BARRIER, StitchOutcome.CUT_BEFORE_DETACH)
               or d.gate_reason == STITCH_DEFECT_REASON and d.outcome is StitchOutcome.GATE}
    unproved = {patch for patch, reason in result.assembly.transfer_refusals if reason == "METRIC_OR_WINDING"}
    degree = Counter()
    for strip in binding.strips:
        rails = [{r.use.chain_id for r in rail} for rail in (strip.rail_a, strip.rail_b)]
        if not any(rail & sewn for rail in rails):
            if strip.patch.id in beside | unproved or not seams[strip.patch.id] <= no_room.keys():
                apart(strip.patch.id, f"BEVEL_JOIN_DETACHED {strip.patch.id}")
            else:
                note(" ".join(("BEVEL_JOIN_APART", strip.patch.id, *(f"{c} {no_room[c]}" for c in sorted(seams[strip.patch.id])))))
        for rail in rails:
            if rail & sewn and rail - sewn:
                note(f"BEVEL_JOIN_PARTIAL_RAIL {strip.patch.id} "
                     f"sewn={sorted(rail & sewn)} missing={sorted(rail - sewn)}")
        for end in (strip.start, strip.end):
            if end and end[0].opposite and end[0].use.chain_id in sewn:
                degree[end[0].opposite.patch_id] += 1
    error = "BEVEL_JOIN_JUNCTION expected one sewn contact per junction"
    strips, nodes = {s.patch.id for s in binding.strips}, {p.id for p in binding.joined_junctions}
    for d in result.assembly.decisions:
        pair = {d.first_patch_id, d.second_patch_id}
        if d.chain_id in sewn and pair & nodes and pair.isdisjoint(strips):
            if d.chain_id not in binding.excluded_places:
                raise ValueError(error)
            degree.update(pair & nodes)
    no_place = {d.chain_id for d in result.assembly.decisions
                if d.outcome in (StitchOutcome.OVERLAP, StitchOutcome.FRAME_BARRIER)}
    for junction in binding.joined_junctions:
        if not degree[junction.id]:
            if junction.id not in beside and seams[junction.id] <= no_place:
                note(f"BEVEL_JOIN_APART {junction.id}")
            else:
                apart(junction.id, error)
            degree[junction.id] = 1
    if degree != Counter(p.id for p in binding.joined_junctions):
        raise ValueError(error)
    return frozenset(islands[p] for seam in result.assembly.decisions
                     if seam.first_patch_id in strips or seam.second_patch_id in strips
                     for p in (seam.first_patch_id, seam.second_patch_id))


@dataclass(frozen=True)
class BeltCut:
    """Two outer cuts, conditional on G5 preserving every other attachment."""

    plan: PipelineContext
    cut: str
    members: frozenset[str]
    anchors: tuple[tuple[str, str, str], ...]
    previous_cut: str
    anchor_use_ids: tuple[str, ...]
    outer_cuts: frozenset[str]
    rails: frozenset[str]
    wall_use_ids: tuple[tuple[str, str], ...]
    profile_use_ids: tuple[tuple[str, str], ...]
    support_use_ids: tuple[str, ...]

    @property
    def rejoined(self) -> frozenset[str]:
        return frozenset((self.previous_cut,)) - self.outer_cuts

    def validate(self, topology):
        """Prove both components directly on the one accepted G5 tree."""
        assembly = topology.assembly
        owners = assembly.island_by_patch_id
        end = owners.get(self.anchors[0][0])
        parts = {i.id: frozenset(i.patch_ids) for i in assembly.islands}
        sides = {p for d in assembly.decisions if d.chain_id in self.rails
                 for p in (d.first_patch_id, d.second_patch_id)}
        rest = {owners.get(p) for p in sides - self.members}
        if (self.rails - topology.stitched_chain_ids != self.outer_cuts
                or self.rails.intersection(topology.uv_cut_chain_ids) != self.outer_cuts
                or parts.get(end) != self.members or len(rest) != 1 or end in rest or None in rest
                or any(p not in parts.get(owners.get(p), ()) for p in sides | self.members)):
            raise ValueError("BELT_CUT_CLUSTER_CHANGED")
        return next(iter(rest)), end


def _wall_profile_conflict(facts, square, rows, i):
    """Test the straight-row layout hypothesis, before any UV is written.

    From the same transverse rib on both rows, the two wall lengths locate
    the ends of the outer rail. Each bevel profile can move its endpoint
    along the row by at most its length. Disjoint intervals preclude a
    common station on the inner rail. Final UV checks cannot move a cut.
    """
    n = len(rows)
    walls, profiles, supports = [], [], []
    end = max(facts[u.chain_id].length for u in (rows[i].first, rows[i].second))
    for step, rib in ((-1, rows[i-3].end), (1, rows[(i+3) % n].start)):
        wall, profile = rows[(i + 2 * step) % n], rows[(i + step) % n]
        if square[rib.id] != 2:
            return None
        x, y = (facts[u.chain_id] for u in (wall.first, wall.second))
        # Opposite uses walk the two matching bends in reverse directions.
        if (min(x.length, y.length) <= end or x.chord_area_vector is None or y.chord_area_vector is None
                or dot(x.chord_area_vector, y.chord_area_vector)
                * wall.first.orientation_sign * wall.second.orientation_sign >= 0):
            return None
        reach = sum(facts[u.chain_id].length for u in (profile.first, profile.second))
        if abs(x.length - y.length) <= reach + DEFAULT_FLOAT_EPSILON * max(x.length, y.length):
            return None
        walls.append((wall.first.id, wall.second.id))
        profiles.append((profile.first.id, profile.second.id))
        supports.append(rib.id)
    return tuple(walls), tuple(profiles), tuple(supports)


def belt_proposal(plan: PipelineContext, binding: BevelBinding, previous: str, *, graph=None) -> SeamProposal:
    """Propose detaching one end together with both bevels before the solve, in place of the opening `previous`."""
    filters = plan.filter_snapshot
    directives = {d.chain_id: d for d in filters.directives}
    vertical = {c.patch_id for c in filters.patch_classes if not c.is_bevel and c.patch_class is PatchClass.VERTICAL}
    strips = {s.patch.id for s in binding.strips}
    joins = {d.chain_id for d in filters.directives if d.kind is SeamDirectiveKind.JOIN}
    if graph is None:
        graph = inspect_chain_structure(plan, binding)
    graph.require_topology(plan)
    candidates = []
    # The ends of each side that meet their panel's rims at an exact right angle.
    square = Counter(u.id for link in graph.links if link.status == "ORTHOGONAL" and link.hinge is None and not link.local
                     for u in (link.before, link.after))
    for rows, closed in graph.belts:
        if not closed or len(rows) < 6:
            continue
        ids = [r.first.patch_id for r in rows]
        rails = tuple(r.start.chain_id for r in rows)
        n = len(rows)
        if not {previous} <= set(rails) <= joins:
            continue
        for i, owner in enumerate(ids):
            if (owner not in vertical or ids[i-1] not in strips or ids[(i+1) % n] not in strips
                    or ids[i-2] not in vertical or ids[(i+2) % n] not in vertical):
                continue
            uses = (rows[i-1].start, rows[i].start, rows[i].end, rows[(i+1) % n].end)
            local = {u.chain_id for u in uses}
            if previous not in local or any(directives[k].rule != RULE_BEVEL_WITH_ITS_SURFACES for k in local):
                continue
            # Unequal wall arcs alone cannot identify an inclined end. Keep
            # the same four inclined rails between two upright witnesses.
            facts = plan.geometry_facts.chain_facts
            if any((rib_preference(filters, facts[rails[(i+k) % n]], owner) == 1.) != (k in (-2, 3))
                   for k in range(-2, 4)):
                continue
            outer = frozenset((uses[0].chain_id, uses[-1].chain_id))
            evidence = _wall_profile_conflict(facts, square, rows, i)
            if evidence is None:
                continue
            members = {u.patch_id for u in uses}
            members.update(binding.junctions[c.junction_index].id for c in binding.contacts
                           if binding.strips[c.strip_index].patch.id in members and c.sides[0].use.chain_id in joins)
            candidates.append((outer, members, uses, frozenset(rails), evidence))
    if len(candidates) != 1:
        raise ValueError("BELT_CUT_AMBIGUOUS" if candidates else "BELT_CUT_UNSUPPORTED")
    outer, members, uses, rails, evidence = candidates[0]
    anchors = []
    for u in uses:
        run = plan.geometry_facts.chain_facts[u.chain_id].source_vertex_run
        anchors.append((u.patch_id, run[0], run[-1]))
    updated = [replace(d, kind=SeamDirectiveKind.SPLIT, rule="Join Bevels: inclined belt support")
               for d in filters.directives if d.chain_id in outer]
    cut = next(u.chain_id for u in uses if u.chain_id in outer - {previous})
    belt = BeltCut(plan, cut, frozenset(members), tuple(anchors), previous, tuple(u.id for u in uses), outer,
                   rails, *evidence)
    patches = {p for d in filters.directives if d.chain_id in rails for p in (d.first_patch_id, d.second_patch_id)}
    scope = proposal_scope(plan.topology_snapshot, "BELT_CUT", patches | members, rails)
    return SeamProposal(scope, tuple(updated), belt)
