"""
Layer: tests

Rules:
- Preserve the measured turns and require occurrence-specific G3 evidence.
- Test both sides of a folded seam independently of rotation and winding.
"""

from dataclasses import replace
from math import cos, pi, sin

import pytest

from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import angle_kind
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_lattice_invariance import clear_of_tau, envelope_ratio
from scaffold_core.tests.test_surface_precision import _panels
from scaffold_core.tests.test_wall_belts import _walls


def _fold(noise=.02, slope=0., roll=0., reverse=False):
    # b-m-e turns inside the first panel. The second panel folds in depth
    # along m-n, so its own face angles at m still add up to pi.
    points = dict(a=(0., 0., 0.), b=(1., 0., 0.), c=(1., 1., 0.),
                  d=(0., 0., 2.), e=(1., 0., 2.), f=(1., 1., 2. + slope),
                  m=(1. + noise, 0., 1.), n=(1. + noise, .5, 1.),
                  left=(-1., 0., 1.), right=(1., 2., 1.))
    faces = [tuple(s) for s in ("abmed", "bcnm", "cfn", "mnfe")] + [("a", "d", "left"), ("f", "c", "right")]
    if reverse:
        faces = [f[::-1] for f in faces[::-1]]

    def rotate(x, y, z):
        y, z = y*cos(roll) - z*sin(roll), y*sin(roll) + z*cos(roll)
        return x*cos(roll) - y*sin(roll), x*sin(roll) + y*cos(roll), z

    source = _mesh("fold", {k: rotate(*p) for k, p in points.items()}, faces,
                   [("a", "d"), ("b", "m"), ("m", "e"), ("c", "f")])
    return run_pass_1_relations(run_pass_0(source))


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("roll", [0., .73])
def test_two_strict_sides_can_continue_across_a_hinge_with_one_noisy_use(roll, reverse):
    context = _fold(roll=roll, reverse=reverse)
    graph = inspect_chain_structure(context)
    links = [l for l in graph.links if l.semantic_status == "CONTINUES"]
    assert len(links) == 2
    for link in links:
        assert link.status == "TURN" and abs(link.angle - pi) > link.angle_error_radians
        assert link.hinge == link.crossing.shared_chain_id
    hinge = links[0].hinge
    sides = {u: s for loop in graph.loops for u, s, line in zip(loop.uses, loop.side_status, loop.surface_lines)
             if line and u.chain_id == hinge}
    assert sorted(sides.values()) == ["LINE", "SIDE_TURNS"]
    noisy, = [u for u in sides if sides[u] == "SIDE_TURNS"]
    assert not next(l.rectangular for l in graph.loops if noisy in l.uses)
    corners = [l for l in graph.links if l.hinge is None and noisy in (l.before, l.after)]
    assert len(corners) == 2
    assert all(l.status == "NOT_TWO_LINES" and l.semantic_status == "ORTHOGONAL" for l in corners)
    paths = [s for s in graph.spines if s.status == "OPEN"]
    assert len(paths) == 2 and all(sides.keys() <= set(s.ribs) for s in paths)


def test_noisy_longitudinal_sides_keep_the_same_paths_and_ribs_without_proving_rectangles():
    clean, noisy = (inspect_chain_structure(_panels(.15, midpoint=m)) for m in (0., .002))
    assert [(s.uses, s.ribs) for s in clean.spines] == [(s.uses, s.ribs) for s in noisy.spines]
    assert any(l.status == "NOT_TWO_LINES" and l.semantic_status == "CONTINUES" for l in noisy.links)
    assert any(s.rectangular for s in clean.loops) and not any(s.rectangular for s in noisy.loops)
    # LAT-3, rule C: the far case was at (3000, 1200, 400), R 29000, outside the envelope R <= 3000 of the
    # lattice programme, where the old rule answered UNCERTAIN links and no continuation. It moved inside the
    # envelope to R 1940, every decided residual 0.3 tau clear of tau: the tolerance decides as at the origin,
    # the same paths, ribs and links without a rectangle, and the error only marks. LAT-6a: pass 1 decides the
    # closures on the chords of the runs too; at R 1940 three lie at 0.75 tau, so the far case is R 1167, where
    # the largest is 0.46 tau.
    context = clear_of_tau(lambda offset: _panels(.15, midpoint=.002, offset=offset), (120, 48, 16), "R 1167")
    assert envelope_ratio(context.source_snapshot) <= 3000
    far = inspect_chain_structure(context)
    assert [(s.uses, s.ribs) for s in far.spines] == [(s.uses, s.ribs) for s in noisy.spines]
    assert sorted((l.before.id, l.after.id, l.status, l.semantic_status) for l in far.links) == sorted(
        (l.before.id, l.after.id, l.status, l.semantic_status) for l in noisy.links)
    assert not any(s.rectangular for s in far.loops) and any(l.uncertain for l in far.links)
    # Outside the envelope (R 29000) rule C promises no invariance but still decides by tau: the noisy sides
    # prove no rectangle. An error that widened tau (residual <= tau + error) would prove one here.
    outside_context = _panels(.15, midpoint=.002, offset=(3000, 1200, 400))
    assert envelope_ratio(outside_context.source_snapshot) > 3000
    assert not any(s.rectangular for s in inspect_chain_structure(outside_context).loops)


@pytest.mark.parametrize("copies, expected", [(0, "NO_CROSSING"), (2, "AMBIGUOUS")])
def test_hinge_noise_never_substitutes_for_a_unique_crossing(copies, expected):
    ctx = _fold()
    rel = ctx.relation_snapshot
    changed = replace(rel, connected_direction_families=rel.connected_direction_families * copies)
    graph = inspect_chain_structure(replace(ctx, relation_snapshot=changed))
    assert sum(l.status == "TURN" and l.semantic_status == expected for l in graph.links) == 2
    assert not any(s.status == "OPEN" for s in graph.spines)


@pytest.mark.parametrize("damage, expected", [
    ("missing", "UNRESOLVED"), ("wrong_end", "UNRESOLVED"),
    ("duplicate", "AMBIGUOUS"), ("conflict", "AMBIGUOUS"),
])
def test_local_right_requires_the_matching_run_corner(damage, expected):
    ctx = _fold()
    rel = ctx.relation_snapshot
    corners = rel.run_corner_relations
    if damage == "missing":
        corners = ()
    elif damage == "wrong_end":
        corners = tuple(replace(c, first_endpoint_role=c.second_endpoint_role) for c in corners)
    elif damage == "duplicate":
        corners *= 2
    else:
        corners = tuple(replace(c, kind=RunCornerKind.OTHER) for c in corners)
    graph = inspect_chain_structure(replace(ctx, relation_snapshot=replace(rel, run_corner_relations=corners)))
    noisy, = [u for loop in graph.loops for u, s in zip(loop.uses, loop.side_status) if s == "SIDE_TURNS"]
    assert sum(l.semantic_status == expected and noisy in (l.before, l.after) for l in graph.links) == 2
    assert not any(noisy in s.ribs for s in graph.spines)


def test_a_curve_on_one_hinge_use_blocks_tolerant_continuation_on_both_ends():
    ctx = _fold()
    rel = ctx.relation_snapshot
    shapes = tuple(replace(s, kind=PatchChainShapeKind.SURFACE_CURVE)
                   if s.measured_turns and s.surface_turn_max == 0 else s for s in rel.patch_chain_shape_relations)
    graph = inspect_chain_structure(replace(ctx, relation_snapshot=replace(rel, patch_chain_shape_relations=shapes)))
    assert sum(l.crossing is not None and l.status == l.semantic_status == "TURN" for l in graph.links) == 2
    assert not any(s.status == "OPEN" for s in graph.spines)


def test_a_real_bend_and_a_clean_shear_are_not_bridged():
    graph = inspect_chain_structure(_fold(slope=.25))
    assert sum(l.semantic_status == "CONTINUES" for l in graph.links) == 1
    assert any(l.status == l.semantic_status == "TURN" and angle_kind(l.angle) is RunCornerKind.OTHER
               for l in graph.links)
    clean = inspect_chain_structure(_fold(noise=0., slope=.01))
    assert any(l.crossing and l.status == l.semantic_status == "TURN"
               and angle_kind(l.angle) is RunCornerKind.STRAIGHT for l in clean.links)


def test_missing_interior_measurement_does_not_support_a_noisy_line():
    ctx = _fold()
    rel = ctx.relation_snapshot
    piece, = [s for s in rel.patch_chain_shape_relations if s.measured_turns and s.surface_turn_max > 0]
    shapes = tuple(replace(s, measured_turns=()) if s is piece else s for s in rel.patch_chain_shape_relations)
    graph = inspect_chain_structure(replace(ctx, relation_snapshot=replace(rel, patch_chain_shape_relations=shapes)))
    loop, = [s for s in graph.loops if piece.patch_chain_id in s.loop.patch_chain_ids]
    assert loop.reason == "SHAPE_UNRESOLVED" and not any(loop.surface_lines)
    assert not any(s.status == "OPEN" for s in graph.spines)


def test_meeting_at_one_vertex_cannot_replace_the_last_crossing_of_a_cycle():
    ctx = _walls(recess=False)
    graph = inspect_chain_structure(ctx)
    link = next(l for l in graph.links if l.status == "TURN" and l.semantic_status == "CONTINUES")
    ring, = [s for s in graph.spines if link.before in s.uses]
    assert ring.status == "CLOSED"
    rel = ctx.relation_snapshot
    families = tuple(replace(f, crossing_records=tuple(c for c in f.crossing_records if c is not link.crossing))
                     for f in rel.connected_direction_families)
    missing = replace(ctx, relation_snapshot=replace(rel, connected_direction_families=families))
    path, = [s for s in inspect_chain_structure(missing).spines if link.before in s.uses]
    assert path.status == "OPEN" and set(path.uses) == set(ring.uses)
    assert path.uses[0] is link.after and path.uses[-1] is link.before
    assert path.uses[0].start_vertex_id == path.uses[-1].end_vertex_id
    assert not path.straighten_candidate


def test_tiny_interior_noise_does_not_override_measured_shear():
    clean, noisy = (inspect_chain_structure(_panels(.15, shear=.05, midpoint=m)) for m in (0., .0001))
    turns = {(l.before.id, l.after.id) for l in clean.links if l.status == "TURN"}
    assert len(turns) == 20
    local = {(l.before.id, l.after.id) for l in clean.links if l.local and l.semantic_status == "TURN"}
    assert len(local) == 6 and local.isdisjoint(turns)
    assert {(l.before.id, l.after.id) for l in noisy.links if l.semantic_status == "TURN"} == turns | local
