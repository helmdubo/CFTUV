"""
Layer: tests

Rules:
- Check each side in its own loop order and face fan.
- Distinguish a surface line, a rigid hinge and a curve left to the fill.
"""

from dataclasses import replace
from math import cos, dist, pi, sin

import pytest

from scaffold_core.pipeline.inspection import graph_records
from scaffold_core.layer_3_relations.build import build_relation_snapshot
from scaffold_core.layer_3_relations.model import PatchChainShapeKind
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_layer_5_quilt_ladders import _rounded
from scaffold_core.user_filters.model import FilterOptions


def _solve(source, straighten=False):
    base = run_pass_1_relations(run_pass_0(source))
    features = run_pass_2_features(base, FeatureOptions(straighten_strips=straighten))
    ctx = run_pass_3_filters(features, FilterOptions(world_up=(0., 0., 1.)))
    result, _ = solve_quilts(plan_quilts(ctx), structural_rows=True)
    return ctx, result


@pytest.mark.parametrize("cap_first", [False, True])
def test_equal_competing_node_continuations_cannot_choose_an_end_of_the_diameter_by_face_id(cap_first):
    n = 96
    low, high = ([f"{z}_{k}" for k in range(n + 1)] for z in (0, 1))
    vertices = {key: (cos(pi*k/n), sin(pi*k/n), 2. * z)
                for z, ring in enumerate((low, high)) for k, key in enumerate(ring)}
    vertices["centre"] = (0., 0., 2.)
    wall = [(low[i], low[i+1], high[i+1], high[i]) for i in range(n)]
    cap = [("centre", a, b) for a, b in zip(high, high[1:])]
    ctx, result = _solve(_mesh("half", vertices, cap + wall if cap_first else wall + cap,
                               tuple(zip(high, high[1:]))))
    assert len(result.uv_cut_chain_ids) == 1 and not result.stitched_chain_ids
    assert all(len(f.patch_ids) == 1 for f in ctx.relation_snapshot.connected_direction_families)


def _tube(n, caps_first, seam):
    rings = [[f"r{z}_{i}" for i in range(n)] for z in range(2)]
    vertices = {
        v: (cos(2*pi*i/n), sin(2*pi*i/n), float(z))
        for z, ring in enumerate(rings) for i, v in enumerate(ring)
    }
    a, b = rings
    walls = [(a[i-1], a[i], b[i], b[i-1]) for i in range(n)]
    caps = [tuple(reversed(a)), tuple(b)]
    seams = [(a[seam], b[seam])] + [(ring[i-1], ring[i]) for ring in rings for i in range(n)]
    return _mesh("tube", vertices, caps + walls if caps_first else walls + caps, tuple(seams))


@pytest.mark.parametrize("n", (16, 64, 70, 71, 72, 96, 180))
@pytest.mark.parametrize("caps_first", (False, True))
@pytest.mark.parametrize("seam", (0, 5))
def test_caps_and_cut_side_keep_separate_shape_and_own_tangents(n, caps_first, seam):
    ctx, result = _solve(_tube(n, caps_first, seam), straighten=bool(seam))
    top, rel = ctx.topology_snapshot, ctx.relation_snapshot
    side = max(top.patches.values(), key=lambda p: len(p.source_face_ids))
    assert len(result.assembly.islands) == 3
    assert len(result.vertices) == 2*n + 2
    assert all(v.patch_id == side.id for v in result.vertices)
    u, v = zip(*(p.uv for p in result.vertices))
    assert len({round(x, 8) for x in u}) == n + 1
    assert len({round(y, 8) for y in v}) == 2
    assert max(u) - min(u) == pytest.approx(2*n*sin(pi/n))
    assert max(v) - min(v) == pytest.approx(1.)
    assert all(len(f.patch_ids) == 1 for f in rel.connected_direction_families)
    fans = {(f.patch_id, f.vertex_id): f for f in ctx.geometry_facts.local_face_fan_facts.values()}
    samples = graph_records(top, ctx.geometry_facts, rel).patch_chain_endpoint_samples
    for pc in top.patch_chains.values():
        if len(top.chains[pc.chain_id].source_edge_ids) == 1:
            continue
        expected = PatchChainShapeKind.SURFACE_LINE if pc.patch_id == side.id else PatchChainShapeKind.SURFACE_CURVE
        runs = [e for e in rel.patch_chain_directional_evidence if e.patch_chain_id == pc.id]
        assert all(e.shape_kind is expected and any(e.direction) for e in runs)
        assert all(a.end_source_vertex_id == b.start_source_vertex_id for a, b in zip(runs, runs[1:]))
        for run, vertex, role in ((runs[0], pc.start_vertex_id, "START"), (runs[-1], pc.end_vertex_id, "END")):
            sample, = [s for s in samples
                       if s.directional_evidence_id == run.id and s.endpoint_role.value == role]
            assert sample.vertex_id == vertex
            assert run.source_edge_ids[0] in {
                edge for f in fans[pc.patch_id, vertex].source_face_ids for edge in ctx.source_snapshot.faces[f].edge_ids
            }
            sign = 1 if role == "START" else -1
            assert sample.tangent_away_from_vertex == pytest.approx(tuple(sign*x for x in run.direction))


@pytest.mark.parametrize("marked", (False, True))
def test_segment_numbers_do_not_choose_a_walk_or_a_side(marked):
    ctx = _rounded()[1] if marked else _solve(_tube(72, True, 5))[0]
    geometry = ctx.geometry_facts
    changed = replace(geometry, chain_facts={
        key: replace(f, segments=tuple(replace(s, segment_index=1000 - 3*s.segment_index) for s in f.segments))
        for key, f in geometry.chain_facts.items()
    })

    def walk(r):
        return [(e.patch_chain_id, e.source_edge_ids, e.shape_kind, e.start_source_vertex_id, e.end_source_vertex_id)
                for e in r.patch_chain_directional_evidence]

    # The lattice reads a segment by its place in the Chain, the index Layer 2 gives it: it keeps the real one.
    rel = replace(build_relation_snapshot(ctx.topology_snapshot, changed), line_lattice=ctx.relation_snapshot.line_lattice)
    assert walk(ctx.relation_snapshot) == walk(rel)
    assert ctx.relation_snapshot.run_endpoint_junctions == rel.run_endpoint_junctions
    previous = run_skeleton_solve(ctx)
    current = run_skeleton_solve(replace(ctx, geometry_facts=changed, relation_snapshot=rel))
    assert current.vertices == previous.vertices and current.pin_changes == previous.pin_changes
    assert current.diagnostics == previous.diagnostics


@pytest.mark.parametrize("straighten", (False, True))
@pytest.mark.parametrize("phase", (0, 2, 15))
def test_lens_has_no_axis_or_stations_even_if_the_loop_starts_inside_an_arc(straighten, phase):
    n = 32
    vertices, faces = {}, []
    for i in range(n + 1):
        x = 2*i/n - 1
        for sign in (1, -1):
            vertices[i, sign] = (x, sign*.3*(1 - x*x), 0.)
    for i in range(n):
        corners = ((i, -1), (i+1, -1), (i+1, 1), (i, 1))
        faces.append(tuple(dict.fromkeys(str((j, 1 if j in (0, n) else sign)) for j, sign in corners)))
    points = {str(k): xyz for k, xyz in vertices.items() if k[0] not in (0, n) or k[1] == 1}
    ctx, result = _solve(_mesh("lens", points, faces[phase:] + faces[:phase]), straighten)
    assert [p.kind for p in ctx.relation_snapshot.patch_chain_shape_relations] == [PatchChainShapeKind.SURFACE_CURVE]*2
    assert not result.vertices
    sk, = result.skeletons
    assert set(sk.axis_role_by_run.values()) == {"OBLIQUE"}
    assert not sk.axis_a.contradiction_by_run and not sk.axis_b.contradiction_by_run


@pytest.mark.parametrize("phase", (0, 1, 5, 21, 33, 62, 65))
def test_one_real_corner_starts_the_same_whole_curve_on_every_phase(phase):
    points = {"tip": (2., 0., 0.)}
    for i in range(65):
        angle = pi/3 + 4*pi*i/(3*64)
        points[f"a{i}"] = cos(angle), sin(angle), 0.
    loop = tuple(points)
    ctx, result = _solve(_mesh("drop", points, [loop[phase:] + loop[:phase]]))
    piece, = ctx.relation_snapshot.patch_chain_shape_relations
    assert piece.kind is PatchChainShapeKind.SURFACE_CURVE
    assert piece.start_source_vertex_id == piece.end_source_vertex_id == "tip"
    assert len(piece.segment_indices) == len(loop)
    assert not result.vertices and set(result.skeletons[0].axis_role_by_run.values()) == {"OBLIQUE"}


@pytest.mark.parametrize("n,delta,extension", [
    (16, .1, False), (16, .5, False), (96, .1, False), (96, .5, False), (24, .2, True), (48, .2, True),
])
def test_tangent_or_continuing_panel_cannot_turn_a_conical_rim_into_a_line(n, delta, extension):
    count = n+1 if extension else n
    angle = pi/n if extension else 2*pi/n
    a, b = [[f"r{z}_{i}" for i in range(count)] for z in (0, 1)]
    vertices = {v: ((1+z*delta)*cos(i*angle), (1+z*delta)*sin(i*angle), float(z))
                for z, ring in enumerate((a, b)) for i, v in enumerate(ring)}
    faces = [(a[i], a[(i+1) % count], b[(i+1) % count], b[i]) for i in range(n)]
    if extension:
        vertices.update(low=(-1., -1., 0.), high=(-1.-delta, -1., 1.))
        faces.append((a[-1], "low", "high", b[-1]))
    edge = -1 if extension else 0
    ctx, result = _solve(_mesh("frustum", vertices, faces, ((a[edge], b[edge]),)))
    assert not ctx.feature_snapshot.constraints
    sk, = result.skeletons
    curves = [e for e in ctx.relation_snapshot.patch_chain_directional_evidence
              if e.shape_kind is PatchChainShapeKind.SURFACE_CURVE]
    assert len(curves) == 2*n
    assert all(e.id in sk.fill_run_ids and sk.axis_role_by_run[e.id] == "OBLIQUE" for e in curves)
    assert not sk.axis_a.contradiction_by_run and not sk.axis_b.contradiction_by_run
    if extension:
        assert len(result.vertices) == 6
        assert {p.source_vertex_id for p in result.vertices} == set(faces[-1])
    else:
        assert not result.vertices


@pytest.mark.parametrize("angle", (pi/3, pi))
@pytest.mark.parametrize("n", (16, 64))
def test_circular_sector_keeps_only_radial_supports(angle, n):
    arc = [f"a{i}" for i in range(n+1)]
    vertices = {key: (cos(angle*i/n), sin(angle*i/n), 0.) for i, key in enumerate(arc)}
    vertices["centre"] = (0., 0., 0.)
    _, result = _solve(_mesh("sector", vertices, [("centre", arc[i], arc[i+1]) for i in range(n)]))
    pins = {v.source_vertex_id: v.uv for v in result.vertices}
    assert set(pins) <= {"centre", arc[0], arc[-1]}
    assert "centre" in pins and len(pins) == (3 if angle == pi else 2)
    assert all(dist(pins["centre"], uv) == pytest.approx(1.) for key, uv in pins.items() if key != "centre")
    sk, = result.skeletons
    assert not sk.axis_a.contradiction_by_run and not sk.axis_b.contradiction_by_run


@pytest.mark.parametrize("kink", (0., .002))
def test_two_surface_lines_transport_only_across_a_physical_hinge(kink):
    points = {f"v{x}{y}": (x + (kink if (x, y) == (1, 1) else 0.), y, 0.)
              for x in range(3) for y in range(3)}
    faces = [(f"v{x}{y}", f"v{x+1}{y}", f"v{x+1}{y+1}", f"v{x}{y+1}") for x in range(2) for y in range(2)]
    ctx, _ = _solve(_mesh("hinge", points, faces, (("v10", "v11"), ("v11", "v12"))))
    rel = ctx.relation_snapshot
    hinge, = rel.patch_adjacencies.values()
    sides = [e for e in rel.patch_chain_directional_evidence if e.parent_chain_id == hinge.chain_id]
    assert len(sides) == 2 and all(e.shape_kind is PatchChainShapeKind.SURFACE_LINE for e in sides)
    shared = [c for f in rel.connected_direction_families for c in f.crossing_records if c.kind == "SHARED_CHAIN"]
    assert len(shared) == int(kink == 0.)
