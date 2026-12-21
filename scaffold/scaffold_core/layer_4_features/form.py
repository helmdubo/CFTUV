"""
Layer: 4 - Features

Rules:
- A declared form says one thing of a patch: its two rails are straight and parallel on the sheet. It comes
  from a recognised feature (a bevel strip by its role or mark, a strip), only under the straighten option.
- The measured relations of Layer 3 never change: the plan reads them. form_relations reads the forms as a view of
  the same records: inside a patch with a form the lattice says what the declaration says, built from nothing but
  the declaration and the measured corners, no lattice is built; everywhere else it is that of pass 1. Only the
  solver reads it. declared_relations (the sheet, a second lattice) is read by islands._leaving_ends alone, until
  that reads the lattice of pass 1.
- No length, position, axis, sign or coordinate: the solver shares what the rails measure (skeleton.py).
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import replace
from math import pi

from scaffold_core.layer_3_relations.line_lattice import (
    LatticeLine, LatticeRelation, LatticeRelationKind, LatticeSupport, PatchLattice, chain_order, mesh_lattice,
    node_steps, walks,
)
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RelationSnapshot, RunCornerKind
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
    """The relations with each rail one surface line, its inner corners straight and the two rails parallel."""
    if not forms:
        return relations
    view, parallel = _read_forms(geometry, relations, forms)
    return replace(view, line_lattice=mesh_lattice(view, geometry, topology, source, parallel=parallel))


def form_relations(context, forms: tuple[DeclaredForm, ...] | None = None) -> RelationSnapshot:
    """What the solver lays: the relations with the forms (those of the context unless given) read into them, the
    lattice of pass 1 outside the formed patches."""
    relations, features = context.relation_snapshot, getattr(context, "feature_snapshot", None)
    forms = (features.forms if features is not None else ()) if forms is None else forms
    if not forms:
        return relations
    view, _ = _read_forms(context.geometry_facts, relations, forms)
    _, steps = node_steps(view, context.geometry_facts, context.topology_snapshot, context.source_snapshot)
    return replace(view, line_lattice=_formed_lattice(view, relations.line_lattice, forms, steps))


def _read_forms(geometry, relations, forms):
    """The relations with each rail one surface line and its corners declared, and the first run of each rail.

    Straightening a rail gives each side of a turn one half of it, so the corner at the end of a rail takes half
    of the turn next to it.
    """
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
    return view, {patch: tuple(sides.values()) for patch, sides in parallel.items()}


def _formed_lattice(view, lattice, forms, steps):
    """The lattice of pass 1 with the records of the formed patches replaced by the declaration (DD-26).

    Nothing is measured and no lattice is built. The one rule of a formed patch: the runs of a rail follow one
    another and are one line, the two rails one parallel class (group 0); a run off the rails is in group 1 where
    a RIGHT corner of the form or a bridged corner joins it to a rail run, and in no group otherwise. Following
    inside a formed patch, and at a hinge between two formed patches, is stepped by the rule of DD-56 over the
    corners of the declaration (steps); across the border of a formed patch and everywhere else it is that of
    pass 1, and so are the regions.
    """
    uses, by_patch, patch_of = defaultdict(list), defaultdict(list), {}
    for e in view.patch_chain_directional_evidence:
        uses[e.patch_chain_id].append(e.id)
        by_patch[e.patch_id].append(e.id)
        patch_of[e.id] = e.patch_id
    rails = {form.patch_id: [[run for use in rail for run in uses[use]] for rail in form.rails] for form in forms}

    def declared(a, b, hinge):
        """Whether the declaration steps it: inside a formed patch, or at a hinge between two formed patches."""
        return patch_of[a] in rails and (hinge is None or patch_of[b] in rails)

    following = {a: v for a, v in lattice.following.items() if not declared(a, *v)}
    following.update((a, v) for a, v in steps.items() if declared(a, *v))
    old = {p.patch_id: p for p in lattice.patches}
    formed = {patch: _formed_patch(view, old[patch], sides, by_patch[patch], following, patch_of)
              for patch, sides in rails.items() if patch in old}
    return replace(lattice, patches=tuple(formed.get(p.patch_id, p) for p in lattice.patches), following=following)


def _formed_patch(view, old, sides, ids, following, patch_of) -> PatchLattice:
    """The lattice of one formed patch: its lines (walks of the runs it follows), the one support and its groups."""
    walked = tuple(walks(ids, {a: b for a, (b, hinge) in following.items() if hinge is None}))
    line_of = {run: f"line:{walk[0]}" for walk, _ in walked for run in walk}
    on_rail = {run for side in sides for run in side}
    relations, group, via = [LatticeRelation(LatticeRelationKind.PARALLEL, sides[0][0], sides[1][0], None, None, True)], \
        {line_of[side[0]]: 0 for side in sides}, {line_of[sides[1][0]]: LatticeRelationKind.PARALLEL}
    right = [(c.first_directional_evidence_id, c.second_directional_evidence_id, LatticeRelationKind.CORNER,
              c.interior_angle_sum) for c in view.run_corner_relations if c.kind is RunCornerKind.RIGHT]
    right += [(c.arriving_directional_evidence_id, c.leaving_directional_evidence_id,
               LatticeRelationKind.BRIDGED_CORNER, c.interior_angle_sum) for c in view.run_bridged_corner_relations]
    for a, b, kind, angle in right:
        if old.patch_id == patch_of[a] == patch_of[b] and (a in on_rail) != (b in on_rail):
            end = line_of[b if a in on_rail else a]
            group.setdefault(end, 1)
            via.setdefault(end, kind)
            relations.append(LatticeRelation(kind, a, b, angle, RunCornerKind.RIGHT, True))
    closed = {f"line:{walk[0]}" for walk, returns in walked if returns}
    lengths = {e.id: e.length for e in view.patch_chain_directional_evidence}
    lines = tuple(LatticeLine(f"line:{walk[0]}", walk, sum(lengths[run] for run in walk), group.get(f"line:{walk[0]}"),
                              None if f"line:{walk[0]}" not in group else 0, via.get(f"line:{walk[0]}"),
                              f"line:{walk[0]}" in closed) for walk, _ in walked)
    support = LatticeSupport(line_of[sides[0][0]], tuple(l.id for l in lines if l.id in group))
    return PatchLattice(old.patch_id, lines, (support,), tuple(l.id for l in lines if l.group is None), tuple(relations))
