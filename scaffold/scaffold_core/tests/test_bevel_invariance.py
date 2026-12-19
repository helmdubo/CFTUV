"""
Layer: tests

Rules:
- One extruded corner, with an optional bound strip replacing the sharp edge.
- Check actual occurrences, cuts and directed UV spans independently of patch numbering.
"""

from dataclasses import replace
from math import cos, dist, pi, sin

import pytest

from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.height_layout import make_height_layout
from scaffold_core.pipeline.display.inspection import inspect_semantics
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.user_filters.model import FilterOptions


HEIGHT = 1.4


def _rib(i):
    return f"e_v{i}0_v{i}1"


def _corner(n, reverse):
    # The end panels keep the outer ribs of A and B distinct from their free edges.
    angles = [i * pi / (2 * n) for i in range(n + 1)] if n else []
    bend = [(.2 * sin(t), .2 * (1 - cos(t))) for t in angles] or [(.2, 0.)]
    path = [(-4., 0.), (-3., 0.), *bend, (.2, 2.), (.2, 3.)]
    points = {f"v{i}{j}": (x, y, j * HEIGHT) for i, (x, y) in enumerate(path) for j in (0, 1)}
    names = ["left", "a", *(f"fillet{i}" for i in range(n)), "b", "right"]
    faces = {name: (f"v{i}0", f"v{i+1}0", f"v{i+1}1", f"v{i}1") for i, name in enumerate(names)}
    if reverse:
        faces = {name: cycle[::-1] for name, cycle in reversed(tuple(faces.items()))}
    seams = [(f"v{i}0", f"v{i}1") for i in sorted({1, 2, n + 2, n + 3})]
    context = run_pass_1_relations(run_pass_0(_mesh("corner", points, faces, seams)))
    if not n:
        return names, context, None

    strip = frozenset(names[2:-2])
    ends = [tuple(f"e_v{i}{j}_v{i+1}{j}" for i in range(2, n + 2)) for j in (0, 1)]
    binding = bind_bevels(context, strips=(strip,), junctions=(), contacts=(), authored_faces=strip,
                          rails=(("OPEN", (_rib(2),), (_rib(n + 2),), *ends),))
    return names, replace(context, bound_bevel_roles=binding.feature_roles), binding


def _check_run(plan, patches, kind):
    graph, top = plan.structure, plan.context.topology_snapshot
    relations, traits, groups = inspect_semantics(plan.context, graph)
    group, = (g for g in groups if g.kind == kind)
    assert set(group.members) == {u.id for u in top.patch_chains.values() if u.patch_id in patches}
    assert all("RECTANGLE" in traits[p]["tags"] for p in patches)
    belt, = (b for b in graph.belts if {r.first.patch_id for r in b.rows} == set(patches))
    rims = [tuple(r.first for r in belt.rows), tuple(r.second for r in belt.rows)[::-1]]
    assert not belt.closed and {tuple(u.patch_id for u in rim) for rim in rims} == {patches, patches[::-1]}
    for rim in rims:
        name, edge = ("a", 0) if rim[0].patch_id == patches[0] else ("b", 2)
        start = plan.context.source_snapshot.faces[name].edge_ids[edge]
        assert top.chains[rim[0].chain_id].source_edge_ids == (start,)
        first = relations[rim[0].id].next
        last = relations[rim[-1].id].previous
        if plan.binding is not None:
            assert relations[first].across_bevel == (last,)
        else:
            assert relations[first].twin == last
        for a, b in zip(rim, rim[1:]):
            assert relations[a.id].continues == (b.id,)
            assert a.end_vertex_id == b.start_vertex_id


def _check_uv(source, result, charts, up):
    pins = {(p.patch_id, p.source_vertex_id): p.uv for p in result.vertices if p.pinned}
    uv = {f: tuple(pins[result.patch_by_source_face[f], v] for v in face.vertex_ids)
          for f, face in source.faces.items()}
    # One rigid motion per chart. Multiplication by 1j turns left, ruling out mirrors.
    for chart in charts:
        for i, f in enumerate(chart):
            a, b, c, d = (complex(*point) for point in uv[f])
            width = dist(*(source.vertices[v].position for v in source.faces[f].vertex_ids[:2]))
            if i == 0:
                direction = (b - a) / abs(b - a)
            else:
                assert (a, d) == pytest.approx(previous)
            assert b - a == pytest.approx(width * direction)
            assert d - a == pytest.approx(1j * HEIGHT * direction)
            assert c - b == pytest.approx(d - a)
            previous = b, c

    identity = ((1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1))
    placed, info = make_height_layout(source, result, mode="WORLD", matrix_world=identity, up=up)(uv)
    assert info["aligned"] == 1  # A split leaves one wall and one horizontal owner.
    for name in ("a", "b"):
        values = [source.vertices[v].position[up.index(1)] for v in source.faces[name].vertex_ids]
        if max(values) > min(values):
            assert [v for u, v in placed[name]] == pytest.approx([h - info["origin"] for h in values], abs=1e-6)


@pytest.mark.parametrize("segments", (0, 1, 5))
@pytest.mark.parametrize("reverse", (False, True))
@pytest.mark.parametrize("up,owner", [((0, 0, 1), None), ((0, 1, 0), "a"), ((1, 0, 0), "b")])
def test_bevel_preserves_corner_structure_and_quilt_direction(segments, reverse, up, owner):
    names, context, binding = _corner(segments, reverse)
    filtered = run_pass_3_filters(run_pass_2_features(context), FilterOptions(up))
    plan = plan_quilts(filtered, binding, automatic=True)
    result, _ = solve_quilts(plan, structural_rows=True)
    assert not result.has_invalid_skeleton(result.assembly.island_by_patch_id.values())
    patches = tuple(dict.fromkeys(result.patch_by_source_face[f] for f in names[1:-1]))
    assert len(patches) == (3 if segments else 2)
    _check_run(plan, patches, "PANEL_RUN" if owner else "WALL_RUN")

    cut = {"a": segments + 2, "b": 2, None: None}[owner]
    charts = [names[:cut], names[cut:]] if cut else [names]
    top = context.topology_snapshot
    assert {frozenset(f for p in q.patch_ids for f in top.patches[p].source_face_ids)
            for q in result.assembly.islands} == set(map(frozenset, charts))
    assert result.uv_cut_source_edge_ids == ({_rib(cut)} if cut else set())
    sewn = {e for c in result.stitched_chain_ids for e in top.chains[c].source_edge_ids}
    assert sewn == {_rib(i) for i in (1, 2, segments + 2, segments + 3) if i != cut}
    _check_uv(context.source_snapshot, result, charts, up)
