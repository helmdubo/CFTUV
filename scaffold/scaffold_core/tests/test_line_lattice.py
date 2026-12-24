"""
Layer: tests

Rules:
- A common placement cannot create a line relation.
- A contour needs a measured relationship to participate in another contour's partition.
"""

from dataclasses import replace
from math import dist, sqrt

import pytest

from scaffold_core.layer_5_runtime import axis_solve, skeleton
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.capped_prism import make_capped_square_prism_all_seams_source
from scaffold_core.tests.fixtures.closed_shared_loop import make_closed_shared_boundary_loop_source
from scaffold_core.tests.fixtures.planning import run_skeleton_solve
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.fixtures.t_vertex_wall import make_t_vertex_wall_source
from scaffold_core.tests.test_layer_5_runtime import _window_wall_source


def _without_supports(relations):
    """The relations whose lattice knows no support: every line is a direction of its own."""
    lattice = relations.line_lattice
    patches = tuple(replace(p, supports=(), lines=tuple(replace(line, group=None, support=None) for line in p.lines))
                    for p in lattice.patches)
    return replace(relations, line_lattice=replace(lattice, patches=patches))


@pytest.mark.parametrize("source", (make_t_vertex_wall_source, make_capped_square_prism_all_seams_source))
@pytest.mark.parametrize("connected", (False, True))
def test_line_groups_are_fixed_before_rigid_placement(monkeypatch, source, connected):
    ctx = run_pass_1_relations(run_pass_0(source()))
    if not connected:
        # The identical source still projects perfectly onto a rectangle.
        rel = replace(_without_supports(ctx.relation_snapshot), run_corner_relations=(), run_bridged_corner_relations=())
        ctx = replace(ctx, relation_snapshot=rel)
    rigid, = run_skeleton_solve(ctx).skeletons
    monkeypatch.setattr(skeleton, "_unfolded_frame", lambda *args: None)
    free, = run_skeleton_solve(ctx).skeletons
    assert (rigid.frame, free.frame) == ("UNFOLDED", "FRAME_FREE")
    assert rigid.line_by_run == free.line_by_run
    assert rigid.axis_role_by_run == free.axis_role_by_run
    if connected:
        assert set(rigid.axis_role_by_run.values()) == {"AXIS_A", "AXIS_B"}
    else:
        # A lone support keeps its own direction, with no inferred second direction.
        assert set(rigid.axis_role_by_run.values()) == {"AXIS_A", "OBLIQUE"}
        assert len({rigid.line_by_run[k] for k, role in rigid.axis_role_by_run.items() if role == "AXIS_A"}) == 1
        assert not rigid.axis_b.equations and not free.axis_b.equations


def test_two_axes_share_the_original_fits_when_no_metric_is_rejected(monkeypatch):
    ctx = run_pass_1_relations(run_pass_0(make_capped_square_prism_all_seams_source()))
    calls, fit = [], axis_solve._lstsq

    def count(equations, asked):
        calls.append(tuple(sorted(equations)))
        return fit(equations, asked)

    monkeypatch.setattr(skeleton, "_unfolded_frame", lambda *args: None)
    monkeypatch.setattr(axis_solve, "_lstsq", count)
    solved, = run_skeleton_solve(ctx).skeletons
    assert calls == [solved.axis_a.equations, solved.axis_b.equations]
    assert all(calls)


def test_the_window_requires_a_shared_direction_before_the_frame_can_anchor_it():
    ctx = run_pass_1_relations(run_pass_0(_window_wall_source()))
    full = run_skeleton_solve(ctx)
    isolated = run_skeleton_solve(replace(ctx, relation_snapshot=_without_supports(ctx.relation_snapshot)))
    assert full.skeletons[0].frame == isolated.skeletons[0].frame == "UNFOLDED"
    window = {"v5", "v6", "v9", "v10"}
    assert window <= {p.source_vertex_id for p in full.vertices if p.pinned}
    assert {p.source_vertex_id for p in isolated.vertices if p.pinned} == {
        p.source_vertex_id for p in full.vertices if p.pinned
    } - window


def test_metric_places_each_run_end_once_and_checks_only_supported_directions(monkeypatch):
    ctx = run_pass_1_relations(run_pass_0(_window_wall_source()))
    ctx = replace(ctx, relation_snapshot=_without_supports(ctx.relation_snapshot))
    points, directions = [], []
    point = skeleton._IslandFrame.point
    direction = skeleton._IslandFrame.direction

    def project(frame, patch, vertex, positions):
        points.append((patch, vertex))
        return point(frame, patch, vertex, positions)

    def measure(frame, run):
        directions.append(run.id)
        return direction(frame, run)

    monkeypatch.setattr(skeleton._IslandFrame, "point", project)
    monkeypatch.setattr(skeleton._IslandFrame, "direction", measure)
    sk, = run_skeleton_solve(ctx).skeletons
    assert "OBLIQUE" in sk.axis_role_by_run.values()
    assert sorted(directions) == sorted(sk.orientation_by_run)
    assert points == [(e.patch_id, v) for e in ctx.relation_snapshot.patch_chain_directional_evidence
                      for v in (e.start_source_vertex_id, e.end_source_vertex_id)]


def test_planar_projection_cannot_sign_the_unordered_rim_of_a_closed_shell():
    ctx = run_pass_1_relations(run_pass_0(make_closed_shared_boundary_loop_source()))
    result = run_skeleton_solve(ctx)
    rim, = (s for s in result.skeletons if s.frame == "FRAME_FREE")
    assert any(d.startswith("closed island line:") for d in rim.diagnostics)
    assert not rim.orientation_by_run and not rim.axis_a.equations and not rim.axis_b.equations
    assert len(result.vertices) == 4
    assert {p.source_vertex_id for p in result.vertices if p.pinned and p.island_id != rim.island_id} == {
        "v0", "v1", "v2", "v3"
    }


def test_a_right_corner_bisected_by_a_fold_survives_a_sixty_degree_chord_angle():
    # Two 45 degree face angles at o on opposite sides of hinge o-c.
    points = {"o": (0., 0., 0.), "a": (1., -1., 0.), "c": (1., 0., 0.), "b": (1., 0., 1.)}
    source = _mesh("fold", points, {"f0": ("o", "a", "c"), "f1": ("o", "c", "b")})
    ctx = run_pass_1_relations(run_pass_0(source))
    result = run_skeleton_solve(ctx)
    sk, = result.skeletons
    legs = [e for e in ctx.relation_snapshot.patch_chain_directional_evidence
            if "o" in (e.start_source_vertex_id, e.end_source_vertex_id)]
    assert {sk.axis_role_by_run[e.id] for e in legs} == {"AXIS_A", "AXIS_B"}
    pins = {p.source_vertex_id: p.uv for p in result.vertices if p.pinned}
    assert dist(pins["o"], pins["a"]) == pytest.approx(sqrt(2.))
    assert dist(pins["o"], pins["b"]) == pytest.approx(sqrt(2.))
    assert dist(pins["a"], pins["b"]) == pytest.approx(2.)


def test_long_raked_end_cannot_hide_the_shared_generator_of_a_folded_wall_and_its_window():
    source = _window_wall_source()
    window = {"v5", "v6", "v9", "v10"}
    for slope in (0., .05, .081):
        # Fold the last panel and rake only the far left end. It is now
        # longest in its coarse alignment but not tangent to both panels.
        verts = {k: replace(v, position=(x if x else -slope*y, y, max(x-5., 0.)*.5))
                 for k, v in source.vertices.items() for x, y, _ in (v.position,)}
        ctx = run_pass_1_relations(run_pass_0(replace(source, vertices=verts)))
        sk, = run_skeleton_solve(ctx).skeletons
        roles = {e.start_source_vertex_id: sk.axis_role_by_run[e.id]
                 for e in ctx.relation_snapshot.patch_chain_directional_evidence}
        assert set(roles[k] for k in window) == {"AXIS_A", "AXIS_B"}
        assert roles["v5"] == roles["v10"] == roles["v3"]
        assert roles["v6"] == roles["v9"]


def test_the_two_sides_of_a_seam_come_in_the_source_order_of_their_patches_not_by_id() -> None:
    # LAT-4 review G: the two sides of one Chain share their smallest Layer 0 edge index; the side whose patch
    # holds the smaller Layer 0 face index comes first (source_order), never the id.
    # Face fb comes first in the source but its patch id sorts after fa's.
    from scaffold_core.layer_3_relations.line_lattice import source_order
    from scaffold_core.tests.fixtures.strip_patches import _mesh

    points = {"a": (0., 0., 0.), "b": (1., 0., 0.), "c": (1., 1., 0.), "d": (0., 1., 0.), "e": (2., 0., 0.),
              "f": (2., 1., 0.)}
    source = _mesh("two_sides", points, {"fb": ["b", "e", "f", "c"], "fa": ["a", "b", "c", "d"]},
                   seam_edges=(("b", "c"),))
    context = run_pass_1_relations(run_pass_0(source))
    runs = context.relation_snapshot.patch_chain_directional_evidence
    order = source_order(runs, context.topology_snapshot, context.source_snapshot)
    seam = sorted((e for e in runs if e.source_edge_ids == ("e_b_c",)), key=lambda e: order[e.id])
    assert [str(e.patch_id) for e in seam] == ["patch:seed:fb", "patch:seed:fa"]
    assert [e.id for e in seam] != sorted(e.id for e in seam)
