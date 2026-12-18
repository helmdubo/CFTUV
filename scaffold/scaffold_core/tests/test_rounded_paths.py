"""
Layer: tests

Rules:
- Recognize supports and the complete intervening path in the original use.
- A right angle between supports cannot turn the arc itself into a hard line.
"""

from dataclasses import replace
from math import cos, radians, sin
from struct import pack, unpack

import pytest

from scaffold_core.layer_3_relations.model import PatchChainShapeKind
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_transition_constraints import _context


def _outline(pts, bump):
    n = len(pts)
    vertices = {str(i): (x, 0., z) for i, (x, z) in enumerate(pts)}
    vertices['centre'] = (2., bump, 1.5)
    faces = [(str(i), str((i+1) % n), 'centre') for i in range(n)]
    return _context(_mesh('rounded', vertices, faces))


def _rounded(k, bump, radius=.6, phase=0):
    pts = []
    for x, z, start in ((4-radius, radius, -90), (4-radius, 3-radius, 0),
                        (radius, 3-radius, 90), (radius, radius, 180)):
        for i in range(k+1):
            t = radians(start + 90*i/k)
            pts.append((x + radius*cos(t), z + radius*sin(t)))
    return _outline(pts[phase:] + pts[:phase], bump)


@pytest.mark.parametrize('k', (2, 3, 4, 6, 8, 12, 16, 24))
@pytest.mark.parametrize('bump', (0., .3))
def test_rounded_path_preserves_all_four_supports_without_laying_the_arc(k, bump):
    ctx = _rounded(k, bump)
    rel = ctx.relation_snapshot
    assert len(ctx.topology_snapshot.chains) == 1
    lines = {e.id for e in rel.patch_chain_directional_evidence if e.shape_kind is PatchChainShapeKind.SURFACE_LINE}
    assert len(lines) == 4
    bridges = rel.run_bridged_corner_relations
    assert len(bridges) == 4
    assert {b.arriving_directional_evidence_id for b in bridges} == lines
    assert {b.leaving_directional_evidence_id for b in bridges} == lines
    assert all(len(b.bridge_path) == k for b in bridges)
    result, _ = solve_quilts(plan_quilts(ctx), structural_rows=True)
    skeleton, = result.skeletons
    assert {rid for rid, role in skeleton.axis_role_by_run.items() if role != 'OBLIQUE'} == lines
    assert not skeleton.bridge_vector_by_run
    assert {v.source_vertex_id for v in result.vertices if v.pinned} == {
        str(i*(k+1) + j) for i in range(4) for j in (0, k)
    }
    assert all(skeleton.axis_role_by_run[b.arriving_directional_evidence_id] !=
               skeleton.axis_role_by_run[b.leaving_directional_evidence_id] for b in bridges)


@pytest.mark.parametrize('phase', (0, 2, 4, 5))
def test_a_bridge_longer_than_both_supports_survives_rephasing(phase):
    ctx = _rounded(4, 0., radius=1.4, phase=phase)
    assert len(ctx.relation_snapshot.run_bridged_corner_relations) == 4


@pytest.mark.parametrize('k', (2, 4, 12))
def test_semicircular_apse_does_not_connect_parallel_walls_by_a_right_angle(k):
    pts = [(.5, 0.), (3.5, 0.)] + [(2. + 1.5*cos(radians(180*i/k)), 1.5 + 1.5*sin(radians(180*i/k)))
                                  for i in range(k+1)]
    ctx = _outline(pts, 0.)
    assert not ctx.relation_snapshot.run_bridged_corner_relations
    assert sum(e.shape_kind is PatchChainShapeKind.SURFACE_LINE
               for e in ctx.relation_snapshot.patch_chain_directional_evidence) == 3


@pytest.mark.parametrize('k', (6, 12, 24))
def test_translated_float32_profile_keeps_the_same_tangency_stations(k):
    src = _rounded(k, .3).source_snapshot
    vertices = {key: replace(v, position=unpack('fff', pack('fff', *(x+64 for x in v.position))))
                for key, v in src.vertices.items()}
    ctx = _context(replace(src, vertices=vertices))
    assert len(ctx.relation_snapshot.run_bridged_corner_relations) == 4


@pytest.mark.parametrize('k', (12, 24))
def test_insufficient_precision_marks_the_measured_arc_instead_of_increasing_the_budget(k):
    # LAT-3, rule C: at 1024 m (R 22700 and 45300, outside the envelope R <= 3000 of the lattice programme)
    # the tolerance still decides and the error only marks. Before LAT-3 each arc was UNCERTAIN: a
    # PATCH_CHAIN_ARC_UNCERTAIN diagnostic at its two ends and a plan note. Now the tangent residual exceeds tau,
    # so there is no arc and no bridged corner, as before: the error never widens tau. The shape pieces that
    # hold the arc ends carry the mark; no diagnostic and no plan note read it.
    src = _rounded(k, .3).source_snapshot
    vertices = {key: replace(v, position=unpack('fff', pack('fff', *(x+1024 for x in v.position))))
                for key, v in src.vertices.items()}
    ctx = _context(replace(src, vertices=vertices))
    relations = ctx.relation_snapshot
    assert not relations.run_bridged_corner_relations
    assert not any(p.tangent_arc for p in relations.patch_chain_shape_relations)
    segments = {p.chain_id: ctx.geometry_facts.chain_facts[p.chain_id].segments
                for p in relations.patch_chain_shape_relations}
    marked = {v for p in relations.patch_chain_shape_relations if p.uncertain for i in p.segment_indices
              for v in (segments[p.chain_id][i].start_source_vertex_id, segments[p.chain_id][i].end_source_vertex_id)}
    assert {str(i + j) for i in range(0, 4*(k+1), k+1) for j in (0, k)} <= marked
    assert not any("UNCERTAIN" in d.code for d in relations.diagnostics if d.code != 'STRUCTURAL_UNCERTAIN')
    assert not any("UNCERTAIN" in note for note in plan_quilts(ctx).notes)
