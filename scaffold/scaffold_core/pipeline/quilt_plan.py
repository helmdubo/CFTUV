"""
Layer: pipeline

Rules:
- Resolve structural directives before building the island assembly.
- The user's word on faces only takes stitches away: a seam that the plan without the word leaves cut is held cut
  where no directive decides it, and the word opens no band. For that alone a mesh with the word is planned and
  assembled once more, without it. It keeps a rail cut that found no room there, while the strip hangs on its other rail.
- Placement consumes its frozen topology. UV validation cannot select a different quilt.
"""

from dataclasses import dataclass, replace

from scaffold_core.layer_3_relations.model import RelationSnapshot
from scaffold_core.layer_4_features.form import form_relations
from scaffold_core.layer_5_runtime.islands import QuiltTopology, StitchOutcome, build_islands, compile_quilt_topology
from scaffold_core.layer_5_runtime.pins import solve_quilt_topology
from scaffold_core.pipeline.bevel_binding import BevelBinding
from scaffold_core.pipeline.bevel_joins import BeltCut, belt_proposal, bevel_proposals, check_bevel_joins
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.chain_structure import ChainStructure, inspect_chain_structure
from scaffold_core.pipeline.profile_rails import (
    ProfileRailPlan, apply_profile_rails, plan_profile_rails, resolve_profile_levels,
)
from scaffold_core.pipeline.relief_stations import StationPlan, apply_stations, plan_stations
from scaffold_core.pipeline.seam_plan import (
    SeamProposal, cycle_proposals, proposal_scope, resolve_seams,
)
from scaffold_core.pipeline.slope_bands import SlopeBand, check_slope_frames, slope_axes, slope_proposals
from scaffold_core.pipeline.wall_belts import wall_belt_islands, wall_proposals
from scaffold_core.user_filters.model import SeamDirectiveKind


@dataclass(frozen=True)
class QuiltPlan:
    context: PipelineContext
    topology: QuiltTopology
    binding: BevelBinding | None
    belt_cuts: tuple[BeltCut, ...]
    belt_islands: tuple[str, ...]
    slopes: tuple[SlopeBand, ...]
    axes: tuple[tuple[str, tuple[str, ...]], ...]
    walls: frozenset[str]
    profiles: ProfileRailPlan
    checked: frozenset[str]
    notes: tuple[str, ...]
    accepted: tuple[SeamProposal, ...]
    structure: ChainStructure
    relations: RelationSnapshot
    station_plans: tuple[StationPlan, ...] = ()

    @property
    def belt(self):
        return self.belt_cuts[0] if len(self.belt_cuts) == 1 else None

    @property
    def belt_anchors(self):
        return tuple(anchor for belt in self.belt_cuts for anchor in belt.anchors)

    @property
    def route(self):
        if self.belt_cuts:
            return "BELT_CUT"
        if self.binding:
            return "JOIN_BEVELS"
        if self.slopes or self.walls or self.profiles.proposals or self.station_plans:
            return "STRUCTURAL_BANDS"
        return "PASS_3"


@dataclass(frozen=True)
class QuiltInput:
    context: PipelineContext
    binding: BevelBinding | None
    structure: ChainStructure
    notes: tuple[str, ...]
    proposals: tuple[SeamProposal, ...]
    unsaid: "QuiltInput | None" = None  # the same without the user's word on faces, where the word changes a seam


def _unsaid(context):
    """The context as it was before the user's word on faces, or None where the word changes no seam."""
    filters = context.filter_snapshot
    before = {c.after.seam: c.before for c in filters.directive_changes if c.stage == "apart"} if filters else {}
    if not before:
        return None
    return replace(context, filter_snapshot=replace(
        filters, directives=tuple(d for d in (before.get(d.seam, d) for d in filters.directives) if d),
        directive_changes=tuple(c for c in filters.directive_changes if c.stage != "apart")))


def prepare_quilts(context: PipelineContext, binding: BevelBinding | None = None) -> QuiltInput:
    """Resolve inferred roles only here, with and without the user's word. Never retry an assembly or placement."""
    notes = ()
    structure = inspect_chain_structure(context, binding)
    if binding and not binding.strips:
        notes, binding = ("BEVEL_JOIN_NO_STRIPS",), None

    def resolved(context, unsaid=None):
        proposals = bevel_proposals(context, binding, structure.rigidity, structure=structure) if binding else ()
        bands = tuple(slope_proposals(context)) + tuple(wall_proposals(context, structure))
        if unsaid:  # of two bands that refused each other the word may leave one: it was not there before
            bands = tuple(p for p in bands if p.scope in {q.scope for q in unsaid.proposals})
        context, accepted = resolve_seams(context, proposals + bands)
        return QuiltInput(context, binding, structure, notes, accepted, unsaid)

    unsaid = _unsaid(context)
    return resolved(context, resolved(unsaid) if unsaid else None)


def _rails_without_room(prepared, before):
    """The rails the assembly without the word refused for an overlap, each of a bound strip that hangs on its other rail
    and keeps it: the word cuts that one nowhere. And both rails of a strip that it left apart."""
    decided = {d.chain_id: d for d in before.decisions}
    asked = {d.chain_id for d in prepared.context.filter_snapshot.directives if d.by_user}
    strips = prepared.binding.strips if prepared.binding else ()
    sides = [[{r.use.chain_id for r in rail} for rail in (s.rail_a, s.rail_b)] for s in strips]
    return {chain for pair in sides for refused, holding in (pair, pair[::-1])
            if holding.isdisjoint(asked) and all(decided[c].accepted for c in holding)
            and all(decided[c].outcome is StitchOutcome.OVERLAP for c in refused) for chain in refused
            } | {chain for a, b in sides if not any(decided[c].accepted for c in a | b) for chain in a | b}


def _assembled(prepared: QuiltInput, relations, held=(), kept=()):
    """From the resolved proposals to the assembly, the one way of the plan with the user's word and without it."""
    context, binding, structure = prepared.context, prepared.binding, prepared.structure
    # Only now are the joined supports known. A second rim of the same
    # physical belt may require isolating an inclined end as a whole.
    opened = tuple(cycle_proposals(context, structure))
    cycles = tuple(p for p in opened if p.scope.kind == "CYCLE_CUT")
    panels = {k for p in opened if p.scope.kind == "PANEL_RING" for k in p.evidence.openings}
    notes, refinements = list(prepared.notes), []
    notes.extend(f"CYCLE_CUT_DEFAULT_SOURCE_ORDER {p.evidence.cut}"
                 for p in cycles if p.evidence.default_by_source)
    if binding:
        for proposal in cycles:
            opening = proposal.evidence.cut
            if proposal.evidence.alignment == 1.:
                continue
            try:
                refinements.append(belt_proposal(context, binding, opening, graph=structure))
            except ValueError as exc:
                if str(exc) not in ("BELT_CUT_AMBIGUOUS", "BELT_CUT_UNSUPPORTED"):
                    raise
                notes.append(f"{exc} {opening}")
    context, refined = resolve_seams(context, refinements)
    cuts = tuple(replace(p.evidence, plan=context) for p in refined)
    openings = {p.evidence.cut for p in cycles} - {cut.previous_cut for cut in cuts} | panels
    leaves = [p.evidence for p in prepared.proposals if p.scope.kind == "JOIN_BEVELS" and p.evidence]
    said = prepared.context.filter_snapshot.directives if binding else ()
    asked = {d.chain_id for d in said if d.by_user}
    rails = {s.patch.id: [{r.use.chain_id for r in rail} for rail in (s.rail_a, s.rail_b)] for s in binding.strips} if binding else {}
    joined = {d.chain_id for d in said if d.kind is SeamDirectiveKind.JOIN}
    spare = [(first, second) for pair in rails.values() for first, second in (pair, pair[::-1])
             if first <= joined and second.isdisjoint(joined) and asked.isdisjoint(first | second)]
    assembly = build_islands(context, relations, structure.rigidity, transitions=structure.transitions,
                             openings=openings, held=held, kept=kept, leaves=leaves,
                             beside={p: (a | b) - asked for p, (a, b) in rails.items() if (a | b) & asked}, spare=spare)
    return context, assembly, opened, refined, cuts, panels, notes


def assemble_quilts(prepared: QuiltInput) -> QuiltPlan:
    binding, structure, relations, held, kept = prepared.binding, prepared.structure, form_relations(prepared.context), (), ()
    if prepared.unsaid:
        _, before, *_ = _assembled(prepared.unsaid, relations)
        held, kept = {d.chain_id for d in before.decisions if not d.accepted}, _rails_without_room(prepared, before)
    context, assembly, opened, refined, cuts, panels, notes = _assembled(prepared, relations, held, kept)
    top = context.topology_snapshot
    slopes = tuple(p.evidence for p in prepared.proposals if p.scope.kind == "SLOPE_BAND")
    belts = tuple(p.evidence for p in prepared.proposals if p.scope.kind == "WALL_BELT")
    tied = [d.chain_id for d in assembly.decisions if d.priority_tie]
    if tied:
        notes.append(f"SEAM_PRIORITY_TIE {len(tied)} SOURCE_ORDER")
    notes.extend(f"FRAME_TRANSFER_REFUSED {key} {reason}" for key, reason in assembly.transfer_refusals)
    # An opening is sewn last, not kept cut: where the keeper refused a wall, a panel cut off took it.
    notes.extend(f"PANEL_RING_OPENING_SEWN {d.chain_id}" for d in assembly.decisions
                 if d.accepted and d.chain_id in panels)
    topology = compile_quilt_topology(context.topology_snapshot, assembly)
    joined = check_bevel_joins(topology, binding, notes=notes) if binding else frozenset()
    parts = tuple(part for cut in cuts for part in cut.validate(topology))
    walls = wall_belt_islands(belts, assembly)
    axes = slope_axes(slopes, topology)
    centres = {assembly.island_by_patch_id[b.centre_patch_id] for b in slopes}
    # Both owners of a bevel boundary and newly isolated reveals require readback.
    owners = assembly.island_by_patch_id
    reveals = {owners[p] for belt in belts for d in assembly.decisions if d.chain_id in belt.contacts
               and belt.inner_members.intersection((d.first_patch_id, d.second_patch_id))
               for p in (d.first_patch_id, d.second_patch_id) if p not in belt.members | belt.inner_members}
    checked = joined.union(parts, axes, centres, reveals)
    profiles = plan_profile_rails(context, topology)
    stations, messages = plan_stations(context, topology, checked.union(walls))
    notes.extend(messages)
    profiles, stations = resolve_profile_levels(profiles, stations, notes)
    accepted = prepared.proposals + opened + refined + tuple(
        SeamProposal(proposal_scope(top, "PROFILE_RAIL", (p.patch_id,)), (), p) for p in profiles.proposals
    )
    return QuiltPlan(context, topology, binding, cuts, parts, slopes, tuple(axes.items()),
                     walls, profiles, checked, tuple(notes), accepted, structure, relations, stations)


def solve_quilts(plan: QuiltPlan, *, structural_rows: bool):
    topology = plan.topology
    owners = {patch: island.id for island in topology.assembly.islands for patch in island.patch_ids}
    if owners != topology.assembly.island_by_patch_id:
        raise ValueError("QUILT_TOPOLOGY_CHANGED")
    result = solve_quilt_topology(plan.context, topology, plan.relations, plan.structure.rigidity, structural_rows=structural_rows)
    check_slope_frames(plan.slopes, result)
    if plan.walls:
        if (result.has_invalid_skeleton(plan.walls)
                or any(s.line_frame_conflicts or s.node_frame_mismatches
                       for s in result.skeletons if s.island_id in plan.walls)):
            raise ValueError("WALL_BELT_FRAME")
        if not plan.walls <= {s.island_id for s in result.skeletons
                              if not s.axis_a.contradiction_by_run and not s.axis_b.contradiction_by_run}:
            raise ValueError("WALL_BELT_CONTRADICTION")
    notes = plan.notes
    if plan.profiles.proposals or plan.profiles.diagnostics or plan.profiles.refused:
        result, messages = apply_profile_rails(plan.context, result, plan.profiles)
        notes += messages
    if plan.station_plans:
        result, messages = apply_stations(plan.context, result, plan.station_plans)
        notes += messages
    if (result.assembly is not topology.assembly or owners != result.assembly.island_by_patch_id
            or result.stitched_chain_ids != topology.stitched_chain_ids
            or result.uv_cut_chain_ids != topology.uv_cut_chain_ids
            or result.uv_cut_source_edge_ids != topology.uv_cut_source_edge_ids):
        raise ValueError("QUILT_TOPOLOGY_CHANGED")
    return result, notes
