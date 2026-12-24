"""
Layer: tests

Rules:
- Run the planner's own steps in one call, for tests that need their joint result.
- The add-on calls the same steps one by one. No decision of its own here.
"""

from dataclasses import replace

from scaffold_core.layer_4_features.form import form_relations
from scaffold_core.layer_5_runtime import pins
from scaffold_core.layer_5_runtime.islands import build_islands, compile_quilt_topology, seam_rigidity
from scaffold_core.pipeline import quilt_plan
from scaffold_core.pipeline.bevel_joins import belt_proposal, bevel_proposals
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.seam_plan import cycle_proposals, resolve_seams
from scaffold_core.pipeline.slope_bands import slope_proposals
from scaffold_core.pipeline.wall_belts import wall_proposals


def measured(context):
    """What the assembly and the solve of a context are handed: its relations and the rigidity of its seams."""
    return form_relations(context), seam_rigidity(context)


def run_skeleton_solve(context, **options):
    """The local entry of the solve with the rigidity of the same context."""
    return pins.run_skeleton_solve(context, seam_rigidity(context), **options)


def plan_quilts(context, binding=None):
    return quilt_plan.assemble_quilts(quilt_plan.prepare_quilts(context, binding))


def plan_bevel_joins(context, binding):
    """The attachment decisions, without an assembly."""
    return resolve_seams(context, bevel_proposals(context, binding, seam_rigidity(context)))[0]


def ring_openings(context, binding):
    """Where the plan would open the wall rings of a context."""
    proposals = cycle_proposals(context, inspect_chain_structure(context, binding))
    return tuple(p.evidence for p in proposals if p.scope.kind == "CYCLE_CUT")


def solve_opened(context, openings):
    """The solve of one context whose rings open at the given seams."""
    given = measured(context)
    assembly = build_islands(context, *given, openings=openings)
    return pins.solve_quilt_topology(context, compile_quilt_topology(context.topology_snapshot, assembly), *given)


def plan_belt_cut(context, binding):
    """The cut of the one belt whose ring opens at an inclined support, or None without such a ring."""
    inclined = [o.cut for o in ring_openings(context, binding) if o.alignment < 1.]
    if not inclined:
        return None
    previous, = inclined
    proposal = belt_proposal(context, binding, previous)
    return replace(proposal.evidence, plan=resolve_seams(context, (proposal,))[0])


def plan_slope_bands(context):
    return _resolved(context, slope_proposals(context))


def plan_wall_belts(context):
    return _resolved(context, wall_proposals(context, inspect_chain_structure(context)))


def _resolved(context, proposals):
    trial, accepted = resolve_seams(context, proposals)
    return trial, tuple(p.evidence for p in accepted)


def cycle_openings(plan):
    """The openings of the wall rings a plan accepted, in its order."""
    return tuple(p.evidence for p in plan.accepted if p.scope.kind == "CYCLE_CUT")
