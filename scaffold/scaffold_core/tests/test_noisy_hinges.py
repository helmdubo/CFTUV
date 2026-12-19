"""
Layer: tests

Rules:
- Quantize the source once and exercise the actual relation and placement passes.
- Inspect each accepted seam and the remaining physical cut.
"""

from dataclasses import replace
from pathlib import Path
from random import Random
from struct import pack, unpack

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_5_runtime.islands import StitchOutcome, build_islands, seam_rigidity
from scaffold_core.pipeline.passes import run_pass_3_filters
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_transition_constraints import _context
from scaffold_core.user_filters.model import FilterOptions


def _ring(rows, microns, seed, offset=0.):
    path = [(0, 0), (2, 0), (4, 0), (4, 1.5), (4, 3), (2, 3), (0, 3), (0, 1.5)]
    random = Random(seed)
    points, faces, seams = {}, [], []
    for j in range(rows + 1):
        for i, (x, y) in enumerate(path):
            v = 8*j + i
            w = 8*j + (i+1) % 8
            p = tuple(c + offset + microns * 1.e-6 * random.uniform(-1, 1) for c in (x, y, j*3/rows))
            points[str(v)] = unpack('fff', pack('fff', *p))
            if j < rows:
                faces.append(tuple(map(str, (v, w, w+8, v+8))))
                if i % 2 == 0:
                    seams.append((str(v), str(v+8)))
    return _context(_mesh('ring', points, faces, seams))


@pytest.mark.parametrize('rows', (1, 2, 4, 8, 16))
@pytest.mark.parametrize('seed,microns,offset', [(61, 10, 0), (113, 1, 0), (203, 10, 64), (313, 10, 1024)])
def test_complete_hinges_and_predicted_joins_on_float32_ring(rows, seed, microns, offset):
    ctx = _ring(rows, microns, seed, offset)
    hinges = seam_rigidity(ctx).straight_chain_ids
    assert all(a.chain_id in hinges for a in ctx.relation_snapshot.patch_adjacencies.values())
    assembly = build_islands(ctx, transitions=ctx.feature_snapshot.transitions)
    island, = assembly.islands
    assert len(island.patch_ids) == 4 and len(island.tree_chain_ids) == 3
    assert all(d.overlap_checked for d in assembly.decisions if d.accepted)
    cut, = (d for d in assembly.decisions if not d.accepted)
    assert cut.outcome is StitchOutcome.CYCLE
    assert len(ctx.topology_snapshot.chains[cut.chain_id].source_edge_ids) == rows


@pytest.mark.parametrize('rows', (2, 4, 8, 16))
def test_millimetre_perturbation_does_not_receive_a_hinge_certificate(rows):
    ctx = _ring(rows, 1000, 61)
    assembly = build_islands(ctx, transitions=ctx.feature_snapshot.transitions)
    assert len(assembly.islands) > 1
    assert any(d.outcome in (StitchOutcome.FRAME_BARRIER, StitchOutcome.GATE) for d in assembly.decisions)


@pytest.mark.parametrize('depth', (1., .01))
def test_structurally_straight_hinge_still_needs_station_proof_on_the_narrow_side(depth):
    points = {f'{i}.{j}': (x, y, 1.5*j) for j in range(3)
              for i, (x, y) in enumerate(((-1., 0.), (.0001 if j == 1 else 0., 0.), (0., depth)))}
    faces = [(f'{i}.{j}', f'{i+1}.{j}', f'{i+1}.{j+1}', f'{i}.{j+1}') for j in (0, 1) for i in (0, 1)]
    ctx = _context(_mesh('narrow', points, faces, (('1.0', '1.1'), ('1.1', '1.2'))))
    d, = build_islands(ctx, transitions=ctx.feature_snapshot.transitions).decisions
    assert d.chain_id in seam_rigidity(ctx).straight_chain_ids
    if depth == 1.:
        assert d.accepted and d.overlap_checked
    else:
        assert d.outcome is StitchOutcome.FRAME_BARRIER and d.reason == 'hinge: STATION_GAP'


def _corner_joint(outside, lift, faces):
    """A wall of eight triangles on a floor: the middle station m of the hinge lies outside the floor's side by one
    offset and above it by the other. Unfolded, the wall carries m to the height -lift over that side."""
    points = {'a': (0., 0., 0.), 'm': (1., -outside, lift), 'b': (2., 0., 0.), 'c': (2., 1., 0.), 'd': (0., 1., 0.),
              'p': (.5, -.00005, 0.), 'q': (1.5, -.00005, 0.)}
    points.update({f'{x}{z}': (x, 0., -z) for x in (0, 1, 2) for z in (1, 2)})
    wall = [('m', 'a', '01', '11'), ('b', 'm', '11', '21'), ('11', '01', '02', '12'), ('21', '11', '12', '22')]
    used = {v for face in wall + faces for v in face}
    mesh = _mesh('joint', {k: p for k, p in points.items() if k in used}, wall + faces, (('a', 'm'), ('m', 'b')))
    return _intrinsic_contacts(_context(mesh))


@pytest.mark.parametrize('lift', (-2.e-5, -1.e-9, 0., 1.e-9, 2.e-5))
def test_a_station_on_a_straight_side_gives_its_sliver_no_winding(lift):
    # The floor is one n-gon 1 m wide. Its triangle a-m-b is 10 micrometres high and turns over with the sign of lift.
    d, = _corner_joint(1.e-5, lift, [('m', 'b', 'c', 'd', 'a')])
    assert d.accepted and d.overlap_checked


@pytest.mark.parametrize('lift,reason', ((0., 'station projection reverses winding'), (-.0001, None)))
def test_a_station_may_not_turn_over_a_face_narrower_than_its_step(lift, reason):
    # The face m-q-p is 0.1 mm high, m beyond p-q. The wall carries m over p-q or leaves it beyond.
    d, = _corner_joint(.00015, lift, [('a', 'm', 'p', 'd'), ('m', 'b', 'c', 'q'), ('m', 'q', 'p'), ('p', 'q', 'c', 'd')])
    assert (d.accepted, d.reason) == (False, reason) if reason else d.accepted


def test_a_shallow_extrusion_inside_the_plane_budget_uses_the_ordinary_frame():
    path = [(0., 1.), (0., 0.), (2., 1.e-5), (4., 0.), (4., 1.)]
    points = {f'{j}.{i}': (x, y, j*3.) for i, (x, y) in enumerate(path) for j in (0, 1)}
    faces = [(f'0.{i}', f'0.{i+1}', f'1.{i+1}', f'1.{i}') for i in range(4)]
    ctx = _context(_mesh('wall', points, faces, (('0.1', '1.1'), ('0.3', '1.3'))))
    assembly = build_islands(ctx, transitions=ctx.feature_snapshot.transitions)
    island, = assembly.islands
    assert island.frame is None
    assert not assembly.transfer_refusals


def _intrinsic_contacts(ctx):
    ctx = run_pass_3_filters(ctx, FilterOptions(intrinsic=True))
    return build_islands(ctx, transitions=ctx.feature_snapshot.transitions).decisions


@pytest.mark.parametrize('rows', (1, 4, 16))
def test_intrinsic_tree_records_ties_before_selecting_a_representative(rows):
    reference = _intrinsic_contacts(_ring(rows, 0, 0))
    for seed, microns, offset in ((305, 10, 0), (379, 1, 64), (401, 10, 1024)):
        contacts = _intrinsic_contacts(_ring(rows, microns, seed, offset))
        assert all(d.priority_tie for d in contacts)
        assert [(d.chain_id, d.outcome) for d in contacts] == [(d.chain_id, d.outcome) for d in reference]


def test_intrinsic_length_ties_are_anchored_to_the_longest_member():
    src = _ring(1, 0, 0).source_snapshot
    # Height differences between consecutive seams are below the budget,
    # but the longest and third-longest differ by more than that budget.
    vertices = {k: replace(v, position=(x, y, z + int(k) % 8 * 1.e-4 * (z > 0)))
                for k, v in src.vertices.items() for x, y, z in (v.position,)}
    ctx = _context(replace(src, vertices=vertices))
    contacts = _intrinsic_contacts(ctx)
    assert all(d.priority_tie for d in contacts)
    assert min(d.shared_length for d in contacts[:2]) > max(d.shared_length for d in contacts[2:])


def test_building_walls_keep_their_seams_in_every_place():
    # Four slivers at stations of its hinges and f1415, one face folded square, once followed the rounding of the place.
    source = load_source_snapshot(Path(__file__).parents[2] / 'dev/tools/cftuv_parity/reference/building_walls.capture.json')
    seams = []
    for shift in ((0., 0., 0.), (100., 100., 0.), (7.3, -4.1, 2.9), (0., 0., 64.), (-20., 0., -20.)):
        place = lambda p: unpack('fff', pack('fff', *(a + b for a, b in zip(p, shift))))
        contacts = _intrinsic_contacts(_context(replace(source, vertices={
            k: replace(v, position=place(v.position)) for k, v in source.vertices.items()})))
        seams.append({d.chain_id: d.outcome for d in contacts})
    assert len(seams[0]) > 1000 and all(s == seams[0] for s in seams)
