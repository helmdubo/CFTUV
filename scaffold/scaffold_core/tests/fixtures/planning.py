"""
Layer: tests

Rules:
- Run the planner's own steps in one call, for tests that need their joint result.
- The add-on calls the same steps one by one. No decision of its own here.
"""

from dataclasses import replace

from scaffold_core.pipeline import quilt_plan
from scaffold_core.pipeline.bevel_binding import bevel_transitions
from scaffold_core.pipeline.bevel_joins import belt_proposal, bevel_proposals
from scaffold_core.pipeline.bevel_profiles import transition_profiles
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.seam_plan import cycle_proposals, resolve_seams
from scaffold_core.pipeline.slope_bands import slope_proposals
from scaffold_core.pipeline.wall_belts import wall_proposals


def plan_quilts(context, binding=None, *, automatic=True):
    return quilt_plan.assemble_quilts(quilt_plan.prepare_quilts(context, binding, automatic=automatic))


def plan_bevel_joins(context, binding):
    """The attachment decisions and the ring openings, without an assembly."""
    proposals = bevel_proposals(context, binding)
    if not proposals:
        return context
    context, _ = resolve_seams(context, proposals)
    return resolve_seams(context, cycle_proposals(context, inspect_chain_structure(context, binding)))[0]


def plan_belt_cut(context, binding):
    proposal = belt_proposal(context, binding)
    if proposal is None:
        return None
    return replace(proposal.evidence, plan=resolve_seams(context, (proposal,))[0])


def plan_slope_bands(context):
    return _resolved(context, slope_proposals(context))


def plan_wall_belts(context):
    return _resolved(context, wall_proposals(context))


def _resolved(context, proposals):
    trial, accepted = resolve_seams(context, proposals)
    return trial, tuple(p.evidence for p in accepted)


def bevel_profiles(context, binding, *, roles=None):
    return transition_profiles(context, bevel_transitions(context, binding, roles=roles))


def cycle_openings(plan):
    """The openings of the wall rings a plan accepted, in its order."""
    return tuple(p.evidence for p in plan.accepted if p.scope.kind == "CYCLE_CUT")
