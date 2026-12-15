"""
Layer: tests

Rules:
- Verify the proposed chart in source units before island placement.
- Keep the candidate fixed while changing one face or one window station.
"""

from dataclasses import replace
from itertools import combinations
from math import dist

import pytest

from scaffold_core.layer_2_geometry.measures import add, cross, dot, normalize, scale, subtract
from scaffold_core.layer_5_runtime.transition_frame import develop_transition
from scaffold_core.tests.fixtures.perforated_wall import make_perforated_wall_source
from scaffold_core.tests.test_transition_constraints import _context


def test_sloping_support_keeps_unequal_profiles_and_both_diagonals():
    source = make_perforated_wall_source()
    vertices = dict(source.vertices)
    # Trim the end within the first facet, by 30% of its width at the top.
    width = subtract(vertices['v20'].position, vertices['v10'].position)
    for v in ('v11', 'v12', 'v13'):
        p = vertices[v].position
        vertices[v] = replace(vertices[v], position=add(p, scale(width, .1 * p[2])))
    source = replace(source, vertices=vertices)
    context = _context(source)
    transfer, = context.feature_snapshot.transitions
    top = context.topology_snapshot
    chart = develop_transition(source, top, transfer)
    assert set(chart.supports) == {top.patch_chains[k].chain_id for k in transfer.patch_chain_ids}
    uv = chart.points
    assert dist(uv['v10'], uv['v90']) - dist(uv['v13'], uv['v93']) == pytest.approx(
        .3 * dist(vertices['v10'].position, vertices['v20'].position), abs=1e-12
    )
    for face in top.patches[transfer.patch_id].source_face_ids:
        cycle = source.faces[face].vertex_ids
        for a, b in combinations(cycle, 2):
            assert dist(uv[a], uv[b]) == pytest.approx(dist(vertices[a].position, vertices[b].position), abs=1e-12)
        for a, b, c in combinations(cycle, 3):
            assert cross(subtract(uv[b], uv[a]), subtract(uv[c], uv[a]))[2] > 0.


def test_folding_the_last_quad_on_one_diagonal_preserves_edges_but_invalidates_the_other_diagonal():
    source = make_perforated_wall_source()
    context = _context(source)
    transfer, = context.feature_snapshot.transitions
    vertices = dict(source.vertices)
    origin = vertices['v12'].position
    axis = normalize(subtract(vertices['v23'].position, origin))
    offset = subtract(vertices['v13'].position, origin)
    moved = add(origin, add(scale(axis, dot(axis, offset)), cross(axis, offset)))
    for v in ('v12', 'v23'):
        p = vertices[v].position
        assert dist(p, moved) == pytest.approx(dist(p, vertices['v13'].position))
    opposite = vertices['v22'].position
    assert abs(dist(opposite, moved) - dist(opposite, vertices['v13'].position)) > .1
    vertices['v13'] = replace(vertices['v13'], position=moved)
    assert develop_transition(replace(source, vertices=vertices), context.topology_snapshot, transfer) is None


def test_individually_developable_triangles_must_close_around_the_opening():
    source = make_perforated_wall_source(triangulate=True)
    context = _context(source)
    transfer, = context.feature_snapshot.transitions
    assert develop_transition(source, context.topology_snapshot, transfer)
    distorted = make_perforated_wall_source(triangulate=True, twist=.05)
    assert source.faces == distorted.faces
    assert develop_transition(distorted, context.topology_snapshot, transfer) is None


def test_inverted_face_or_incomplete_profile_cannot_carry_the_frame():
    source = make_perforated_wall_source()
    context = _context(source)
    transfer, = context.feature_snapshot.transitions
    top = context.topology_snapshot
    faces = dict(source.faces)
    key = top.patches[transfer.patch_id].source_face_ids[0]
    cycle = faces[key].vertex_ids
    faces[key] = replace(faces[key], vertex_ids=cycle[:1] + cycle[:0:-1], edge_ids=faces[key].edge_ids[::-1])
    assert develop_transition(replace(source, faces=faces), top, transfer) is None
    reading = transfer.reading
    partial = replace(reading, end_a_vertex_ids=reading.end_a_vertex_ids[1:])
    assert develop_transition(source, top, replace(transfer, reading=partial)) is None
    duplicate = replace(reading, end_b_patch_chain_ids=reading.end_a_patch_chain_ids,
                        end_b_vertex_ids=reading.end_a_vertex_ids)
    assert develop_transition(source, top, replace(transfer, reading=duplicate)) is None
    missing = replace(reading, end_a_patch_chain_ids=('missing',))
    assert develop_transition(source, top, replace(transfer, reading=missing)) is None
