"""
Layer: 4 - Features

Rules:
- A declared form says one thing of a patch: its two rails are straight and parallel on the sheet. It comes
  from a recognised feature (a bevel strip by its role or mark, a strip), only under the straighten option.
- The measured relations of Layer 3 never change: the plan reads them. declared_relations reads the forms as a
  second snapshot of the same records, its lattice built by the same function; only the solver reads it.
- No length, position, axis, sign or coordinate: the solver shares what the rails measure (skeleton.py).
"""

from __future__ import annotations

from dataclasses import replace
from math import pi

from scaffold_core.layer_3_relations.line_lattice import chain_order, mesh_lattice
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RelationSnapshot
from scaffold_core.layer_3_relations.run_corners import build_run_corner_relations
from scaffold_core.layer_4_features.model import (
    BevelEvidenceSource, DeclaredForm, FeatureInstanceStatus, FeatureKind,
)


def sheet_relations(context) -> RelationSnapshot:
    """What the solver lays: the measured relations with the declared forms read into them."""
    features = getattr(context, "feature_snapshot", None)
    return features.sheet if features is not None and features.sheet is not None else context.relation_snapshot


def declared_forms(topology, source, strips, bevels, straight) -> tuple[DeclaredForm, ...]:
    """A form for every accepted strip and for every bevel strip by role or mark that does not unfold straight.

    strips: patch -> its two rails. straight: the sides that are one surface line. A bevel strip without a
    direction, a closed one and one by structure alone (a candidate) have no form.
    """
    found = dict(strips)
    for b in bevels:
        rails = b.rail_a_patch_chain_ids, b.rail_b_patch_chain_ids
        if (b.kind is FeatureKind.BEVEL_STRIP and b.status is FeatureInstanceStatus.ACCEPTED
                and b.source is not BevelEvidenceSource.STRUCTURE and not b.is_closed and all(rails)
                and not all(frozenset(rail) in straight for rail in rails)):
            found[b.patch_id] = rails
    order, forms = chain_order(topology, source), []
    for patch in topology.patches:
        if patch in found:
            rails = found[patch]
            # The first rail is the first in the source, wherever the loop starts.
            ranked = sorted((min(order[topology.patch_chains[use].chain_id] for use in rail), rail) for rail in rails)
            loop = topology.loops[topology.patch_chains[rails[0][0]].loop_id].patch_chain_ids
            forms.append(DeclaredForm(patch, tuple(_walked(loop, rail) for _, rail in ranked)))
    return tuple(forms)


def _walked(loop, rail):
    """The uses of a rail in the walk of its loop, from its first one."""
    start = next(i for i, use in enumerate(loop) if use in rail and loop[i - 1] not in rail)
    return tuple(use for use in loop[start:] + loop[:start] if use in rail)


def declared_relations(topology, geometry, relations, source, forms: tuple[DeclaredForm, ...]) -> RelationSnapshot:
    """The relations with each rail one surface line, its inner corners straight and the two rails parallel.

    Straightening a rail gives each side of a turn one half of it, so the corner at the end of a rail takes half
    of the turn next to it.
    """
    if not forms:
        return relations
    rail_of = {use: (form.patch_id, i) for form in forms for i, rail in enumerate(form.rails) for use in rail}
    runs, rails, parallel = [], {}, {}
    for e in relations.patch_chain_directional_evidence:
        if e.patch_chain_id in rail_of:
            rails[e.id] = patch, side = rail_of[e.patch_chain_id]
            parallel.setdefault(patch, {}).setdefault(side, e.id)
            e = replace(e, shape_kind=PatchChainShapeKind.SURFACE_LINE)
        runs.append(e)
    angles, before, after = {}, {}, {}
    pairs = {(c.first_directional_evidence_id, c.second_directional_evidence_id): c.interior_angle_sum
             for c in relations.run_corner_relations}
    for (a, b), angle in pairs.items():
        if a in rails and rails[a] == rails.get(b):
            angles[a, b], after[a], before[b] = pi, pi - angle, pi - angle
    for (a, b), angle in pairs.items():
        if (a, b) not in angles and (a in before or b in after):
            angles[a, b] = angle + (before.get(a, 0.) + after.get(b, 0.)) / 2.
    corners, _ = build_run_corner_relations(geometry, tuple(runs), angles)
    view = replace(relations, patch_chain_directional_evidence=tuple(runs), run_corner_relations=corners)
    pairs = {patch: tuple(sides.values()) for patch, sides in parallel.items()}
    return replace(view, line_lattice=mesh_lattice(view, geometry, topology, source, parallel=pairs))
