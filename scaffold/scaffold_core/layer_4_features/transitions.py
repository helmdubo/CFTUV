"""
Layer: 4 - Features

Rules:
- Certify transport only for an open ladder swept by translation, in mesh space.
- Require a unique reading with complete neighboring pChain occurrences on both rails.
- Keep surface shape, transport eligibility and choice of a cut independent.
"""

from collections import defaultdict

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_3_relations.model import PatchChainShapeKind
from scaffold_core.layer_2_geometry.profile_translation import profile_translation
from scaffold_core.layer_4_features.model import (
    BevelEvidenceSource, FeatureConstraintKind, FeatureInstanceStatus, FeatureKind, Transition,
)


def frame_transitions(topology, relations, source, bevels):
    if not source or not relations.patch_quad_ladder_relations:
        return (), ()
    supports = defaultdict(list)
    for pair in relations.patch_adjacencies.values():
        if pair.first_patch_id != pair.second_patch_id:
            supports[pair.first_patch_chain_id].append(pair.second_patch_id)
            supports[pair.second_patch_chain_id].append(pair.first_patch_id)
    pieces = defaultdict(list)
    for piece in relations.patch_chain_shape_relations:
        pieces[piece.patch_chain_id].append(piece.kind)
    # Structural ladder similarity alone does not establish bevel ownership.
    roles = {b.patch_id: b for b in bevels if b.status is FeatureInstanceStatus.ACCEPTED
             and b.source is not BevelEvidenceSource.STRUCTURE}
    results, notes = [], []
    for relation in relations.patch_quad_ladder_relations:
        patch = relation.patch_id
        role = roles.get(patch)
        if role and role.kind is FeatureKind.BEVEL_JUNCTION:
            continue
        matches, declines = [], []
        for index, reading in enumerate(relation.readings):
            if reading.is_closed or reading.shared_patch_chain_ids or reading.faces_per_column < 2:
                continue
            if role and role.reading_index is not None and role.reading_index != index:
                continue
            a, b = reading.rail_a_patch_chain_ids, reading.rail_b_patch_chain_ids
            if not a or not b or any(len(supports[k]) != 1 or pieces[k] != [PatchChainShapeKind.SURFACE_LINE]
                                     for k in a + b):
                continue
            if any(set(edges) != {e for k in rail for e in topology.chains[topology.patch_chains[k].chain_id].source_edge_ids}
                   for rail, edges in ((a, reading.rail_a_source_edge_ids), (b, reading.rail_b_source_edge_ids))):
                continue
            metric = profile_translation(source, reading.profile_vertex_ids)
            if isinstance(metric, str):
                if metric != 'PLANAR':
                    declines.append(metric)
                continue
            matches.append(Transition(
                id=f'transfer:{patch}', kind=FeatureConstraintKind.FRAME_TRANSFER,
                instance_id=role.id if role else relation.id, patch_id=patch, patch_chain_ids=a + b,
                target_lengths=metric, reading=reading, origin='BEVEL' if role else 'GEOMETRY',
                rail_a_supports=tuple(supports[k][0] for k in a), rail_b_supports=tuple(supports[k][0] for k in b),
            ))
        if len(matches) == 1:
            results.extend(matches)
        elif matches or declines:
            reason = 'AMBIGUOUS' if matches else ','.join(sorted(set(declines)))
            notes.append(Diagnostic('FRAME_TRANSFER_UNPROVEN', DiagnosticSeverity.INFO, reason,
                                    'frame_transitions', (patch,)))
    return tuple(results), tuple(notes)
