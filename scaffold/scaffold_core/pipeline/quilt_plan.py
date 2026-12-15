"""
Layer: pipeline

Rules:
- Resolve structural directives before building a single island assembly.
- Placement consumes its frozen topology. UV validation cannot select a different quilt.
"""

from collections import defaultdict
from dataclasses import dataclass, replace

from scaffold_core.layer_5_runtime.constraints import ProfileOutcome
from scaffold_core.layer_5_runtime.islands import QuiltTopology, build_islands, compile_quilt_topology
from scaffold_core.layer_5_runtime.pins import solve_quilt_topology
from scaffold_core.pipeline.bevel_binding import BevelBinding
from scaffold_core.pipeline.bevel_joins import BeltCut, check_bevel_joins, plan_belt_cut, plan_bevel_joins, provisional_belt_cuts
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.chain_structure import ChainStructure, inspect_chain_structure
from scaffold_core.pipeline.profile_rails import ProfileRailPlan, apply_profile_rails, plan_profile_rails
from scaffold_core.pipeline.slope_bands import SlopeBand, check_slope_frames, plan_slope_bands, slope_axes
from scaffold_core.pipeline.wall_belts import WallBelt, plan_wall_belts, wall_belt_islands
from scaffold_core.user_filters.model import SeamDirectiveKind


@dataclass(frozen=True)
class ProposalScope:
    kind: str
    shell_id: str
    patch_ids: frozenset[str]
    chain_ids: frozenset[str]
    patch_chain_ids: frozenset[str]


def _scope(top, kind, patches, chains=None):
    patches = frozenset(patches)
    shell, = {top.patches[p].shell_id for p in patches}
    sides = frozenset(u for p in patches for k in top.patches[p].loop_ids for u in top.loops[k].patch_chain_ids
                      if chains is None or top.patch_chains[u].chain_id in chains)
    return ProposalScope(kind, shell, patches, frozenset(top.patch_chains[u].chain_id for u in sides), sides)


@dataclass(frozen=True)
class QuiltPlan:
    context: PipelineContext
    topology: QuiltTopology
    binding: BevelBinding | None
    belt_cuts: tuple[BeltCut, ...]
    belt_islands: tuple[str, ...]
    slopes: tuple[SlopeBand, ...]
    axes: tuple[tuple[str, tuple[str, ...]], ...]
    wall_belts: tuple[WallBelt, ...]
    walls: frozenset[str]
    profiles: ProfileRailPlan
    checked: frozenset[str]
    notes: tuple[str, ...]
    scopes: tuple[ProposalScope, ...]
    structure: ChainStructure | None = None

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
        if self.slopes or self.walls or self.profiles.proposals:
            return "STRUCTURAL_BANDS"
        return "PASS_3"


@dataclass(frozen=True)
class QuiltInput:
    context: PipelineContext
    binding: BevelBinding | None
    structure: ChainStructure | None
    automatic: bool
    notes: tuple[str, ...]


def prepare_quilts(context: PipelineContext, binding: BevelBinding | None = None, *, automatic=True) -> QuiltInput:
    """Resolve inferred roles only here. Never retry an assembly or placement."""
    notes = ()
    structure = inspect_chain_structure(context, binding) if automatic or binding else None
    if binding and not binding.strips:
        notes, binding = ("BEVEL_JOIN_NO_STRIPS",), None
    if binding:
        context = plan_bevel_joins(context, binding, structure=structure)
    return QuiltInput(context, binding, structure, automatic, notes)


def plan_quilts(context: PipelineContext, binding: BevelBinding | None = None, *, automatic=True) -> QuiltPlan:
    """From classified pass 3 to a single frozen topology."""
    return assemble_quilts(prepare_quilts(context, binding, automatic=automatic))


def assemble_quilts(prepared: QuiltInput) -> QuiltPlan:
    context, binding = prepared.context, prepared.binding
    structure, automatic = prepared.structure, prepared.automatic
    top = context.topology_snapshot
    cuts, scopes, notes = [], [], list(prepared.notes)
    slopes, belts = (), ()
    if binding and automatic:
        openings = provisional_belt_cuts(context)
        for opening in sorted(openings):
            try:
                belt = plan_belt_cut(context, binding, opening=opening, graph=structure)
            except ValueError as exc:
                if str(exc) not in ("BELT_CUT_AMBIGUOUS", "BELT_CUT_UNSUPPORTED"):
                    raise
                notes.append(f"{exc} {opening}")
                continue
            cuts.append(belt)
            context = belt.plan
            patches = {p for d in context.filter_snapshot.directives if d.chain_id in belt.rails
                       for p in (d.first_patch_id, d.second_patch_id)}
            scopes.append(_scope(top, "BELT_CUT", patches | belt.members, belt.rails))
    if binding:
        # Only requested attachments claim a neighbouring panel. A shared
        # split leaves that panel free for its own structural proposal.
        neighbours = defaultdict(set)
        for d in context.filter_snapshot.directives:
            if d.kind is SeamDirectiveKind.JOIN:
                neighbours[d.first_patch_id].add(d.second_patch_id)
                neighbours[d.second_patch_id].add(d.first_patch_id)
        for patch in (*[s.patch for s in binding.strips], *binding.joined_junctions):
            chains = {top.patch_chains[u].chain_id for k in patch.loop_ids for u in top.loops[k].patch_chain_ids}
            scopes.append(_scope(top, "JOIN_BEVELS", {patch.id} | neighbours[patch.id], chains))

    reserved = {p for scope in scopes for p in scope.patch_ids}
    if automatic:
        context, slopes = plan_slope_bands(context, reserved=reserved)
        for slope in slopes:
            scope = _scope(top, "SLOPE_BAND", (slope.centre_patch_id, *slope.patch_ids),
                           set(slope.stitch_chain_ids) | set(slope.split_chain_ids))
            scopes.append(scope)
            reserved.update(scope.patch_ids)
        context, belts = plan_wall_belts(context, reserved=reserved, structure=structure)
        for belt in belts:
            scope = _scope(top, "WALL_BELT", belt.members | belt.inner_members,
                           belt.rails | belt.inner_rails | belt.contacts)
            scopes.append(scope)
            reserved.update(scope.patch_ids)

    # All accepted proposals refer to the final directive set, including
    # replacements on other shells made later in the same planning pass.
    cuts = tuple(replace(cut, plan=context) for cut in cuts)
    assembly = build_islands(context)
    topology = compile_quilt_topology(context.topology_snapshot, assembly)
    joined = check_bevel_joins(topology, binding) if binding else frozenset()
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
    profiles = plan_profile_rails(context, topology) if automatic else ProfileRailPlan((), ())
    if profiles.proposals:
        accepted = []
        refused = list(profiles.refused)
        for proposal in profiles.proposals:
            if proposal.patch_id in reserved:
                notes.append(f"PROFILE_RAIL_REFUSED {proposal.island_id} SCOPE_CONFLICT")
                refused.append(ProfileOutcome(proposal.island_id, proposal.patch_id, "REFUSED", "SCOPE_CONFLICT"))
                continue
            scopes.append(_scope(top, "PROFILE_RAIL", (proposal.patch_id,)))
            accepted.append(proposal)
        profiles = replace(profiles, proposals=tuple(accepted), refused=tuple(refused))
    return QuiltPlan(context, topology, binding, cuts, parts, slopes, tuple(axes.items()),
                     belts, walls, profiles, checked, tuple(notes), tuple(scopes), structure)


def solve_quilts(plan: QuiltPlan, *, structural_rows: bool):
    topology = plan.topology
    owners = {patch: island.id for island in topology.assembly.islands for patch in island.patch_ids}
    if owners != topology.assembly.island_by_patch_id:
        raise ValueError("QUILT_TOPOLOGY_CHANGED")
    result = solve_quilt_topology(plan.context, plan.topology, structural_rows=structural_rows)
    check_slope_frames(plan.slopes, result)
    if plan.walls:
        if (result.has_invalid_skeleton(plan.walls)
                or any(s.rail_frame_conflicts or s.node_frame_mismatches
                       for s in result.skeletons if s.island_id in plan.walls)):
            raise ValueError("WALL_BELT_FRAME")
        if not plan.walls <= {s.island_id for s in result.skeletons
                              if not s.axis_a.contradiction_by_run and not s.axis_b.contradiction_by_run}:
            raise ValueError("WALL_BELT_CONTRADICTION")
    notes = plan.notes
    if plan.profiles.proposals or plan.profiles.diagnostics or plan.profiles.refused:
        result, messages = apply_profile_rails(plan.context, result, plan.profiles)
        notes += messages
    if (result.assembly is not topology.assembly or owners != result.assembly.island_by_patch_id
            or result.stitched_chain_ids != topology.stitched_chain_ids
            or result.uv_cut_chain_ids != topology.uv_cut_chain_ids
            or result.uv_cut_source_edge_ids != topology.uv_cut_source_edge_ids):
        raise ValueError("QUILT_TOPOLOGY_CHANGED")
    return result, notes
