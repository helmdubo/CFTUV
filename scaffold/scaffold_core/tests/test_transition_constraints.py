"""
Layer: tests

Rules:
- Reindex only source edges. Keep the mesh, face order and marks on physical edges fixed.
- Compare membership and the actual slit in both modes, independently of generated ids.
- A strip whose profile differs at its two ends bends by itself: with parallel rails it never turns the wall behind it.
"""

from dataclasses import replace
from itertools import combinations, permutations
from math import cos, dist, pi, sin

import pytest

from scaffold_core.layer_2_geometry.measures import cross, dot, length, normalize, subtract
from scaffold_core.layer_4_features.model import FeatureOptions, Transition
from scaffold_core.layer_5_runtime.transition_frame import develop_transition
from scaffold_core.pipeline import passes
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.tests.fixtures.bevel_patches import make_mitred_walls
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.user_filters.model import FilterOptions


def _wall(n=8, *, twist=0., lean=0.):
    # Two arcs, two flat ends, and a cap. No authored bevels.
    arc = [(cos(i * pi / n), sin(i * pi / n)) for i in range(n + 1)]
    path = [(3*x, 3*y) for x, y in arc] + [(2*x, 2*y) for x, y in reversed(arc)]
    points = {f'{j}.{i}': (x + j * lean, y + (twist if j and i == 2 else 0.), 3.*j)
              for j in range(2) for i, (x, y) in enumerate(path)}
    top = tuple(f'1.{i}' for i in range(len(path)))
    quads = [(f'0.{i}', f'0.{k}', top[k], top[i]) for i in range(len(path))
             for k in [(i + 1) % len(path)]]
    sides = [(f'0.{i}', top[i]) for i in (0, n, n+1, 2*n+1)]
    return _mesh('wall', points, quads + [top], sides + list(zip(top, top[1:] + top[:1])))


def _context(source, straighten=False):
    ctx = passes.run_pass_1_relations(passes.run_pass_0(source))
    ctx = passes.run_pass_2_features(ctx, FeatureOptions(straighten_strips=straighten))
    return passes.run_pass_3_filters(ctx, FilterOptions(world_up=(0., 0., 1.)))


def test_complete_translation_is_a_conditional_constraint_per_support_pair():
    ctx = _context(_wall())
    transitions = inspect_chain_structure(ctx).transitions
    assert transitions is ctx.feature_snapshot.transitions
    assert len(transitions) == 2
    for t in transitions:
        assert isinstance(t, Transition)
        assert t.origin == 'GEOMETRY' and t.target_lengths[0] == 3.
        assert len(set(t.rail_a_supports + t.rail_b_supports)) == 2
        assert t.patch_chain_ids == t.reading.rail_a_patch_chain_ids + t.reading.rail_b_patch_chain_ids


def test_graph_projects_the_transferred_frames_of_the_frozen_plan():
    plan = plan_quilts(_context(_wall()))
    result, _ = solve_quilts(plan, structural_rows=True)
    graph = build_uv_graph(plan.context, plan.binding, result, quilt_plan=plan)
    transfers = [n for n in graph['nodes'] if n['label'] == 'FRAME_TRANSFER']
    assert len(transfers) == 2
    assert {n['attrs']['patch_id'] for n in transfers} == {t.patch_id for t in plan.structure.transitions}
    assert all(n['state'] == 'APPLIED' and n['attrs']['origin'] == 'GEOMETRY' for n in transfers)


def test_partial_rail_join_records_its_actual_sections_in_the_plan_and_graph():
    from scaffold_core.tests.test_bevel_joins import _corner
    from scaffold_core.pipeline.bevel_binding import bind_bevels

    src = _corner(cuts=('e1',))[0].source_snapshot
    vertices = dict(src.vertices)
    vertices['p0_1'] = replace(vertices['p0_1'], position=(2., 1., .001))
    base = passes.run_pass_1_relations(passes.run_pass_0(replace(src, vertices=vertices)))
    binding = bind_bevels(base, strips=(frozenset(('f1', 'f4', 'f7')),), junctions=(), contacts=(),
                          rails=(('OPEN', ('e0', 'e10', 'e17'), ('e4', 'e13', 'e20'), ('e6',), ('e21',)),))
    ctx = passes.run_pass_2_features(replace(base, bound_bevel_roles=binding.feature_roles))
    plan = plan_quilts(passes.run_pass_3_filters(ctx, FilterOptions((0., 0., 1.))), binding)
    assert any('BEVEL_JOIN_PARTIAL_RAIL' in s and 'chain:e0' in s for s in plan.notes)
    result, _ = solve_quilts(plan, structural_rows=True)
    graph = build_uv_graph(plan.context, binding, result, quilt_plan=plan)
    proposal, = (n for n in graph['nodes'] if n['label'] == 'JOIN_BEVELS')
    assert proposal['state'] == 'PARTIAL'
    assert proposal['attrs']['decision']['missing'] == ['chain:e0']
    assert proposal['attrs']['decision']['sewn'] == ['chain:e17:e10']


@pytest.mark.parametrize('change', [{'twist': .03}, {'lean': .15}])
def test_change_of_section_or_oblique_sweep_cannot_impose_a_rectangle(change):
    ctx = _context(_wall(**change))
    owners = [ctx.topology_snapshot.patches[t.patch_id] for t in ctx.feature_snapshot.transitions]
    assert all('f0' not in patch.source_face_ids for patch in owners)
    assert any(n.code == 'FRAME_TRANSFER_UNPROVEN' for n in ctx.feature_snapshot.diagnostics)


def _rename(source, ids):
    rename = lambda edge: ids.get(edge, edge)
    return replace(source,
                   edges={rename(k): replace(e, id=rename(k)) for k, e in source.edges.items()},
                   faces={k: replace(f, edge_ids=tuple(map(rename, f.edge_ids))) for k, f in source.faces.items()},
                   marks=tuple(replace(m, target_id=rename(m.target_id)) for m in source.marks))


@pytest.mark.parametrize('straighten', [False, True])
def test_identity_of_four_vertical_seams_cannot_change_wall_membership_or_slit(straighten):
    assert len({_physical_cut(_wall(n), straighten) for n in (8, 16, 24)}) == 1


def _physical_cut(source, straighten):
    seams = tuple(m.target_id for m in source.marks[:4])
    outcomes = set()
    for order in permutations(seams):
        current = _rename(source, dict(zip(seams, order)))
        ctx = _context(current, straighten)
        plan = plan_quilts(ctx)
        solved, _ = solve_quilts(plan, structural_rows=True)
        assert solved.assembly is plan.topology.assembly
        assert sorted(len(q.patch_ids) for q in solved.assembly.islands) == [1, 4]
        slit, = set(solved.uv_cut_source_edge_ids) & set(seams)
        outcomes.add(tuple(sorted(current.vertices[v].position for v in current.edges[slit].vertex_ids)))
    assert len(outcomes) == 1
    return outcomes.pop()


def _turn(points, rows):
    """The sine between the two rails of a strip."""
    ways = [normalize(subtract(points[rows[-1][i]], points[rows[0][i]])) for i in (0, -1)]
    return length(cross(*ways))


@pytest.mark.parametrize("levels", (1, 3))
@pytest.mark.parametrize("segments", (2, 5))
@pytest.mark.parametrize("bulge", (1., .97))
def test_a_strip_with_parallel_rails_takes_the_difference_of_its_two_profiles(bulge, segments, levels):
    """The profile at the mitre is 0.5 % shorter. The exact development is a wedge: it would turn the next wall."""
    source, _ = make_mitred_walls(segments=segments, levels=levels, bulge=bulge)
    context = _context(source)
    at = {k: v.position for k, v in source.vertices.items()}
    ladders = {r.patch_id: r for r in context.relation_snapshot.patch_quad_ladder_relations if "strip" in r.patch_id}
    assert len(ladders) == 6
    for patch, ladder in ladders.items():
        reading, = (r for r in ladder.readings if r.faces_per_column == segments)
        rows, sides = reading.profile_vertex_ids, reading.rail_a_patch_chain_ids + reading.rail_b_patch_chain_ids
        proposal = Transition(f"transfer:{patch}", ladder.id, patch, sides, (1., 1.), reading, ("a",), ("b",), "BEVEL")
        assert develop_transition(source, context.topology_snapshot, proposal) is None  # no rectangle
        back = replace(reading, rail_a_patch_chain_ids=reading.rail_b_patch_chain_ids,
                       rail_b_patch_chain_ids=reading.rail_a_patch_chain_ids, profile_vertex_ids=tuple(r[::-1] for r in rows))
        exact, parallel, mirrored = (
            develop_transition(source, context.topology_snapshot, replace(proposal, layout=layout, reading=way)).points
            for layout, way in (("FACE_BY_FACE", reading), ("PARALLEL_RAILS", reading), ("PARALLEL_RAILS", back)))
        assert _turn(at, rows) < 1e-9 > _turn(parallel, rows)
        assert (_turn(exact, rows) < 1e-9) is (bulge == 1.)
        axis = normalize(subtract(parallel[rows[-1][0]], parallel[rows[0][0]]))
        profiles = [[dist(at[a][:2], at[b][:2]) for a, b in zip(row, row[1:])] for row in rows]  # the rails are upright
        width = sum(map(sum, profiles)) / len(rows)
        assert (sum(profiles[0]) - sum(profiles[-1]) > 5e-4) is (bulge != 1.)
        for row, profile in zip(rows, profiles):  # along: the height; across: its own share of one common width
            heights = [at[v][2] - at[rows[0][0]][2] for v in row]
            assert [dot(axis, subtract(parallel[v], parallel[rows[0][0]])) for v in row] == pytest.approx(heights, abs=1e-9)
            spans = [length(cross(axis, subtract(parallel[b], parallel[a]))) for a, b in zip(row, row[1:])]
            assert spans == pytest.approx([width * x / sum(profile) for x in profile], abs=1e-9)
        for face in context.topology_snapshot.patches[patch].source_face_ids:  # a face is not turned over
            for points in (parallel, mirrored):
                a, b, c = (points[v] for v in source.faces[face].vertex_ids[:3])
                assert cross(subtract(b, a), subtract(c, a))[2] > 0.


def test_neither_rail_alone_is_the_axis_of_a_strip():
    """The rails part by less than the structural tolerance: read from the other one, the strip is the same."""
    source, _ = make_mitred_walls(levels=3)
    source = replace(source, vertices={key: replace(vertex, position=(
        *(2. + (c - 2.) * (1. - 3e-4 * vertex.position[2]) for c in vertex.position[:2]), vertex.position[2]))
        for key, vertex in source.vertices.items()})
    context, turns = _context(source), []
    at = {k: v.position for k, v in source.vertices.items()}
    for ladder in (r for r in context.relation_snapshot.patch_quad_ladder_relations if "strip" in r.patch_id):
        reading, = (r for r in ladder.readings if r.faces_per_column == 2)
        a, b, rows = reading.rail_a_patch_chain_ids, reading.rail_b_patch_chain_ids, reading.profile_vertex_ids
        back = replace(reading, rail_a_patch_chain_ids=b, rail_b_patch_chain_ids=a, profile_vertex_ids=tuple(r[::-1] for r in rows))
        one, other = (develop_transition(source, context.topology_snapshot, Transition(
            "transfer", ladder.id, ladder.patch_id, a + b, (1., 1.), way, ("a",), ("b",), "BEVEL", "PARALLEL_RAILS")).points
            for way in (reading, back))
        assert all(dist(one[p], one[q]) == pytest.approx(dist(other[p], other[q]), abs=1e-9) for p, q in combinations(one, 2))
        turns.append(_turn(at, rows))
    assert 1e-5 < max(turns) < 1e-4
