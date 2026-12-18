"""
Layer: tests

Rules:
- Assert the actual oriented contacts before assembly or user filters.
- The loop with most edges need not be the exterior. A slit is not a hole.
"""

from math import cos, pi, sin

import pytest

from scaffold_core.layer_4_features.model import FeatureConstraintKind, WindowProfile
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.tests.fixtures.perforated_wall import make_perforated_wall_source
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_lattice_invariance import envelope_ratio, moved


def _wall(*, windows=2, reverse=False, rotated=False, slit=False, unpaired=False, dense=False):
    source = make_perforated_wall_source(windows=windows, rotated=rotated, translated=rotated)
    points = {k: v.position for k, v in source.vertices.items()}
    faces = [f.vertex_ids for f in source.faces.values()]
    seams = [source.edges[m.target_id].vertex_ids for m in source.marks]
    if slit:
        seams.append(('v51', 'v52'))
    for i in (2, 4, 6, 8)[:windows * 2]:
        a, b = f'v{i}1', f'v{i}2'
        if i in (2, 6):
            a, b = b, a
        for v in (a, b):
            x, y, z = points[v]
            points[v + 'r'] = (x, y + .25, z)
        face = (a, b, b + 'r', a + 'r')
        faces.append(face[::-1] if unpaired and i == 2 else face)
        seams.append((a, b))
    if dense:
        # Twenty more edges on one opening. The positions and winding stay fixed.
        extra = tuple(f'step{i}' for i in range(20))
        for i, key in enumerate(extra, 1):
            points[key] = tuple(a + (b - a) * i / 21 for a, b in zip(points['v31'], points['v21']))
        for i, face in enumerate(faces):
            if {'v21', 'v31'} <= set(face):
                j = face.index('v21')
                assert face[j - 1] == 'v31'
                faces[i] = face[:j] + extra + face[j:]
    source = _mesh('jambs', points, faces[::-1] if reverse else faces, seams)
    return run_pass_2_features(run_pass_1_relations(run_pass_0(source)))


@pytest.mark.parametrize('reverse,rotated', [(False, False), (True, False), (False, True), (True, True)])
def test_two_openings_keep_their_whole_support_occurrences(reverse, rotated):
    c = _wall(reverse=reverse, rotated=rotated)
    topology = c.topology_snapshot
    t, = c.feature_snapshot.transitions
    reading = t.reading
    assert isinstance(reading, WindowProfile) and t.kind is FeatureConstraintKind.FRAME_TRANSFER
    assert not c.feature_snapshot.constraints
    assert len(reading.hole_loop_ids) == 2
    assert t.patch_chain_ids == reading.rail_a_patch_chain_ids + reading.rail_b_patch_chain_ids
    assert len(t.patch_chain_ids) == len(t.rail_a_supports + t.rail_b_supports) == 6
    for rail, hosts, index in ((reading.rail_a_patch_chain_ids, t.rail_a_supports, 0),
                               (reading.rail_b_patch_chain_ids, t.rail_b_supports, -1)):
        uses = [topology.patch_chains[k] for k in rail]
        assert tuple(u.loop_id for u in uses[1:]) == reading.hole_loop_ids
        support = c.geometry_facts.chain_facts[uses[0].chain_id].source_vertex_run
        assert {reading.end_a_vertex_ids[index], reading.end_b_vertex_ids[index]} == {support[0], support[-1]}
        for use, host in zip(uses, hosts):
            twin, = [u for u in topology.patch_chains.values() if u.chain_id == use.chain_id and u.id != use.id]
            assert twin.patch_id == host and twin.orientation_sign == -use.orientation_sign


def test_dense_hole_does_not_exchange_roles_with_the_exterior():
    c = _wall(windows=1, dense=True)
    t, = c.feature_snapshot.transitions
    big, small = c.topology_snapshot.patches[t.patch_id].loop_ids
    assert t.reading.hole_loop_ids == (big,)
    assert t.instance_id == small
    assert len(t.reading.end_a_vertex_ids) == len(t.reading.end_b_vertex_ids) == 9


@pytest.mark.parametrize('windows', [0, 1, 2])
def test_a_self_seam_rejects_transport_even_beside_real_openings(windows):
    c = _wall(windows=windows, slit=True)
    assert not c.feature_snapshot.transitions
    note, = c.feature_snapshot.diagnostics
    assert note.code == 'FRAME_TRANSFER_UNPROVEN' and note.message == 'WINDOW_SLIT_OR_SHARED_VERTEX'


def test_opposite_use_must_be_paired_before_the_support_can_carry_a_frame():
    c = _wall(unpaired=True)
    assert not c.feature_snapshot.transitions
    note, = c.feature_snapshot.diagnostics
    assert note.code == 'FRAME_TRANSFER_UNPROVEN' and note.message == 'WINDOW_SUPPORT_INCOMPLETE'


def test_parallel_bowed_edges_on_a_flat_sheet_keep_the_existing_rigid_placement():
    source = make_perforated_wall_source()
    points = {v: (float(v[1:-1]), 0., p.position[2] + .01 * (int(v[1:-1]) - 5) ** 2)
              for v, p in source.vertices.items()}
    sheet = _mesh('sheet', points, [f.vertex_ids for f in source.faces.values()],
                  [source.edges[m.target_id].vertex_ids for m in source.marks])
    c = run_pass_2_features(run_pass_1_relations(run_pass_0(sheet)))
    assert not c.feature_snapshot.transitions


def _sagging_wall(sag):
    """The arc wall of make_perforated_wall_source with its 4 m arc flattened to `sag` of its radius."""
    angles = (0, 8, 19, 34, 42, 51, 65, 78, 90)
    arc = [(4. * sin(a * pi / 180), sag * 4. * (1. - cos(a * pi / 180))) for a in angles]
    profile = [(-2., 0.), *arc, (4., sag * 4. + 3.)]
    points = {f"v{i}{j}": (x, y, z) for i, (x, y) in enumerate(profile) for j, z in enumerate((0., .8, 2.4, 3.))}
    faces = [(f"v{i}{j}", f"v{i+1}{j}", f"v{i+1}{j+1}", f"v{i}{j+1}") for i in range(10) for j in range(3)
             if not (j == 1 and any(s <= i < s + 2 for s in (2, 6)))]
    seams = tuple((f"v{i}{j}", f"v{i}{j+1}") for i in (1, 9) for j in range(3))
    return _mesh("sagging window wall", points, faces, seams)


@pytest.mark.parametrize("sag,transfer", [(5e-6, False), (2e-5, True)])
def test_the_tolerance_not_the_placement_decides_whether_a_perforated_wall_is_flat(sag, transfer):
    # LAT-3, rule C (the advisor's counterexample). A 20 um sag turns the face normals by 0.42 tau: flat.
    # Before, the error decided: the record was made at R 67 and lost after a pure translation of every
    # coordinate by 48.95 m (R 1036). An 80 um sag turns them by 1.55-1.7 tau: curved at every placement,
    # also at R 2006 where the error of a face exceeds 0.55 tau and tau + error would call the wall flat.
    for offset in (0., 48.95197581864402, 97.90395163728804):
        source = moved(_sagging_wall(sag), 0., offset)
        assert envelope_ratio(source) <= 3000
        context = run_pass_2_features(run_pass_1_relations(run_pass_0(source)))
        made = [t for t in context.feature_snapshot.transitions if t.kind is FeatureConstraintKind.FRAME_TRANSFER]
        assert bool(made) is transfer, offset
