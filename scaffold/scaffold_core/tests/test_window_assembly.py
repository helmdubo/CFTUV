"""
Layer: tests

Rules:
- A frame proves the chart, not the legality of every contact.
- Rejected optional developments cannot erase an ordinary rigid placement.
"""

from collections import Counter
from dataclasses import replace
import pickle

from scaffold_core.layer_5_runtime import islands
from scaffold_core.pipeline.passes import run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.tests.fixtures.perforated_wall import ROTATED_UP, make_perforated_wall_source
from scaffold_core.tests.fixtures.planning import measured, plan_quilts
from scaffold_core.tests.test_transition_constraints import _context
from scaffold_core.tests.test_window_transitions import _wall
from scaffold_core.user_filters.model import FilterOptions


def _inspect(plan):
    result, _ = solve_quilts(plan, structural_rows=True)
    graph = build_uv_graph(plan.context, plan.binding, result, quilt_plan=plan)
    frame, = [n for n in graph['nodes'] if n['label'] == 'FRAME_TRANSFER']
    sides = {n['attrs']['patch_chain_id']: n['attrs'] for n in graph['nodes'] if n['kind'] == 'pChain'}
    for contact in frame['attrs']['contacts']:
        status = dict(scope='FEATURE', kind='FRAME_TRANSFER', status=contact['transfer'])
        assert status in sides[contact['side']]['constraint_status']
    return frame


def test_window_chart_and_each_of_its_supports_have_separate_evidence():
    plan = plan_quilts(run_pass_3_filters(_wall(rotated=True), FilterOptions(world_up=ROTATED_UP)))
    frame = _inspect(plan)
    assert frame['state'] == 'APPLIED'
    data = frame['attrs']
    assert len(data['hole_loop_ids']) == 2
    assert {c['side'] for c in data['contacts']} == set(data['rail_a'] + data['rail_b'])
    assert Counter((c['transfer'], c['stitch']) for c in data['contacts']) == {
        ('APPLIED', 'TREE'): 2, ('REJECTED', 'OVERLAP'): 4,
    }


def test_nearly_flat_wall_retains_both_ordinary_rigid_joins():
    source = make_perforated_wall_source()
    vertices = {}
    for v, p in source.vertices.items():
        i = int(v[1:-1])
        y = .005 * (i - 5) ** 2 + (.01 if v == 'v31' else 0.)
        vertices[v] = replace(p, position=(float(i), y, p.position[2]))
    plan = plan_quilts(_context(replace(source, vertices=vertices)))
    wall, = plan.structure.transitions
    assert wall.patch_id in islands.seam_rigidity(plan.context).planar_patch_ids
    assembly = plan.topology.assembly
    assert not assembly.transfer_refusals and len(assembly.islands) == 1
    assert all(d.accepted and d.overlap_checked for d in assembly.decisions)
    assert _inspect(plan)['state'] == 'OBSERVED'


def test_reading_before_an_interior_slit_cannot_develop_across_its_cut():
    old, = _wall().feature_snapshot.transitions
    current = _wall(slit=True)
    assert not current.feature_snapshot.transitions
    assembly = islands.build_islands(current, *measured(current), transitions=(old,))
    assert assembly.transfer_refusals == ((old.patch_id, 'METRIC_OR_WINDING'),)
    assert all(not q.frame or not q.frame.developments for q in assembly.islands)


def test_self_overlap_is_named_and_cannot_bridge_the_two_returns(monkeypatch):
    # Inject a folded chart at the proof boundary, independently of the
    # winding guard. Shared segments alone must not count as an overlap.
    ctx = _context(make_perforated_wall_source())
    wall, = ctx.feature_snapshot.transitions
    chart = islands.develop_transition(ctx.source_snapshot, ctx.topology_snapshot, wall)
    for j in range(4):
        chart.points[f'v9{j}'] = chart.points[f'v7{j}']
    monkeypatch.setattr(islands, 'develop_transition', lambda *_: chart)
    plan = plan_quilts(ctx)
    assembly = plan.topology.assembly
    assert assembly.transfer_refusals == ((wall.patch_id, 'SELF_OVERLAP'),)
    assert pickle.loads(pickle.dumps(assembly)) == assembly
    assert f'FRAME_TRANSFER_REFUSED {wall.patch_id} SELF_OVERLAP' in plan.notes
    assert len(assembly.islands) == 2
    frame = _inspect(plan)
    assert frame['state'] == 'REJECTED' and frame['attrs']['reason'] == 'SELF_OVERLAP'
