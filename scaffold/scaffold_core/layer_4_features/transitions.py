"""
Layer: 4 - Features

Rules:
- Propose an open ladder or two outer profiles with disjoint holes.
- Require whole neighboring pChain occurrences on both supports.
- Metric, winding and overlap proof belongs to assembly.
- Keep surface shape, transport eligibility and choice of a cut independent.
"""

from collections import defaultdict
from math import fsum, pi

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.layer_1_topology.model import BoundaryLoopKind
from scaffold_core.layer_2_geometry.measures import EPSILON, cross, dot, length, normalize, subtract
from scaffold_core.layer_2_geometry.profile_translation import profile_translation
from scaffold_core.layer_3_relations.model import PatchChainShapeKind
from scaffold_core.layer_3_relations.roundoff import roundoff_match, straight_chord_error
from scaffold_core.layer_4_features.model import (
    BevelEvidenceSource, FeatureConstraintKind, FeatureInstanceStatus, FeatureKind, Transition, WindowProfile,
)


def frame_transitions(topology, geometry, relations, source, bevels):
    perforated = {p.id: p for p in topology.patches.values() if len(p.loop_ids) > 1}
    if not source or not (relations.patch_quad_ladder_relations or perforated):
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
    if perforated:
        fans = {(f.patch_id, f.source_vertex_id): f for f in geometry.local_face_fan_facts.values()
                if f.patch_id in perforated}
        local = {k for pair in relations.patch_adjacencies.values() if pair.dihedral_status == 'LOCAL'
                 for k in (pair.first_patch_chain_id, pair.second_patch_chain_id)}
        hosts = {k: ps[0] if len(ps) == 1 and k in local else None for k, ps in supports.items() if ps}
        for patch in perforated.values():
            if patch.id in roles:
                continue
            candidate = _window_transition(patch, topology, geometry, pieces, hosts, fans)
            if isinstance(candidate, str):
                notes.append(Diagnostic('FRAME_TRANSFER_UNPROVEN', DiagnosticSeverity.INFO, candidate,
                                        'frame_transitions', (patch.id,)))
            elif candidate:
                results.append(candidate)
    return tuple(results), tuple(notes)


def _boundary_roles(loops, runs, fans):
    """G1 sorts by edge count. The signed boundary turn distinguishes a dense opening."""
    exterior, holes, seen = [], [], set()
    for loop in loops:
        ids = loop.patch_chain_ids
        if (loop.kind is BoundaryLoopKind.DEGRADED or any(len(runs[k]) < 2 for k in ids)
                or any(runs[a][-1] != runs[b][0] for a, b in zip(ids, ids[1:] + ids[:1]))):
            return 'WINDOW_OPEN_BOUNDARY'
        vertices = [v for k in ids for v in runs[k][:-1]]
        if len(vertices) < 3 or len(set(vertices)) != len(vertices) or seen.intersection(vertices):
            return 'WINDOW_SLIT_OR_SHARED_VERTEX'
        seen.update(vertices)
        local = [fans.get((loop.patch_id, v)) for v in vertices]
        if None in local:
            return 'WINDOW_MISSING_FAN'
        turn = fsum(pi - f.interior_angle_sum for f in local)
        if abs(turn) <= fsum(f.angle_error_radians for f in local):
            return 'WINDOW_UNCERTAIN_WINDING'
        (exterior if turn > 0 else holes).append(loop)
    if len(exterior) != 1 or not holes:
        return 'WINDOW_UNCERTAIN_WINDING'
    return exterior[0], holes


def _window_transition(patch, topology, geometry, pieces, hosts, fans):
    """Find the unique curved pair and the transverse supports on the patch's own side."""
    # Bowed edges on a flat patch already have an ordinary rigid placement.
    surface = geometry.patch_facts[patch.id]
    if not any(length(subtract(n, surface.normal)) > error + surface.normal_error_radians + EPSILON
               for n, error in surface.face_normals):
        return None
    loops = [topology.loops[k] for k in patch.loop_ids]
    uses = topology.patch_chains
    facts = {k: geometry.chain_facts[uses[k].chain_id] for loop in loops for k in loop.patch_chain_ids}
    if not any(len(loop.patch_chain_ids) >= 4 and
               sum(facts[k].chord_area_vector is not None for k in loop.patch_chain_ids) >= 2 for loop in loops):
        return None
    runs = {k: f.source_vertex_run[::uses[k].orientation_sign] for k, f in facts.items()}
    roles = _boundary_roles(loops, runs, fans)
    if isinstance(roles, str):
        return roles
    exterior, holes = roles
    outer = exterior.patch_chain_ids
    if len(outer) != 4 or any(pieces[k] != [PatchChainShapeKind.SURFACE_LINE] for k in outer):
        return 'WINDOW_PROFILE_INCOMPLETE'
    pairs = []
    for i in (0, 1):
        a, first, b, second = outer[i:] + outer[:i]
        u, v = facts[first].chord_area_vector, facts[second].chord_area_vector
        if (u and v and min(length(u), length(v)) > EPSILON
                and dot(u, v) * uses[first].orientation_sign * uses[second].orientation_sign < 0
                and all(straight_chord_error(facts[k]) is not None for k in (a, b))):
            pairs.append((a, first, b, second))
    if len(pairs) != 1:
        return 'WINDOW_PROFILE_UNPROVEN'
    a, first, b, second = pairs[0]
    if any(hosts.get(k) is None for k in (a, b)):
        return 'WINDOW_SUPPORT_INCOMPLETE'

    axes = tuple(normalize(facts[k].chord_area_vector) for k in (first, second))
    rail_a, rail_b = [a], [b]
    for loop in holes:
        for k in loop.patch_chain_ids:
            if k not in hosts or pieces[k] != [PatchChainShapeKind.SURFACE_LINE]:
                continue
            error = straight_chord_error(facts[k])
            # A contact transverse to either profile may carry the frame.
            # Only the complete development can prove both profiles together.
            if error is None or not any(roundoff_match(length(cross(axis, facts[k].chord_direction)), error)
                                        for axis in axes):
                continue
            if hosts[k] is None:
                return 'WINDOW_SUPPORT_INCOMPLETE'
            orientation = dot(facts[k].chord_direction, facts[a].chord_direction)
            (rail_a if orientation * uses[k].orientation_sign * uses[a].orientation_sign > 0 else rail_b).append(k)
    reading = WindowProfile(tuple(rail_a), tuple(rail_b), (first,), (second,),
                            runs[first], runs[second][::-1], tuple(loop.id for loop in holes))
    return Transition(
        id=f'transfer:{patch.id}', kind=FeatureConstraintKind.FRAME_TRANSFER, instance_id=exterior.id,
        patch_id=patch.id, patch_chain_ids=tuple(rail_a + rail_b), reading=reading, origin='WINDOW_PROFILE',
        target_lengths=(max(facts[a].length, facts[b].length), max(facts[first].length, facts[second].length)),
        rail_a_supports=tuple(hosts[k] for k in rail_a), rail_b_supports=tuple(hosts[k] for k in rail_b),
    )
