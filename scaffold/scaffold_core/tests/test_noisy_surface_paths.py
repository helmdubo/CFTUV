"""
Layer: tests

Rules:
- Preserve the measured turns and require occurrence-specific G3 evidence.
- Test both sides of a folded seam independently of rotation and winding.
- A link is the lattice relation of its two end runs (LAT-5): damage reaches it only through the lattice, which
  is rebuilt from the damaged records (_relinked) as build_relation_snapshot builds it.
"""

from dataclasses import replace
from math import cos, pi, sin

import pytest

from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind, mesh_lattice
from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RunCornerKind
from scaffold_core.layer_3_relations.roundoff import angle_kind
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_lattice_invariance import clear_of_tau, envelope_ratio
from scaffold_core.tests.test_surface_precision import _panels
from scaffold_core.tests.test_wall_belts import _walls

# LAT-5 (B'): a spine continues only over an exact link (structural_match of its lattice angle, tau). The angles
# at a noisy side are not exact, and the rescue by the sampled turns of the side (_turn_gap) left with the link
# measure in step 4, so the strict paths these tests expect along noisy sides are gone; the classes of the links
# are the same. Debt LAT-6: strictness by the closure of a ring's development (holonomy), not by each angle.
NOISY_NOT_EXACT = ("DECISION LAT-5 (B'): the angles at a noisy side are not exact by tau, so no strict path runs "
                   "along it [debt LAT-6: strictness by the holonomy of the ring]")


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


def _relinked(ctx, **records):
    """The context with changed relation records and the lattice built from them."""
    rel = replace(ctx.relation_snapshot, **records)
    rel = replace(rel, line_lattice=mesh_lattice(rel, ctx.geometry_facts, ctx.topology_snapshot, ctx.source_snapshot))
    return replace(ctx, relation_snapshot=rel)


def _relations_of(ctx, link):
    """The lattice relations at a node between the uses of a link, of the kind a link of its place reads."""
    kinds = (LatticeRelationKind.CORNER,) if link.hinge is None else (
        LatticeRelationKind.ACROSS_HINGE, LatticeRelationKind.AT_NODE)
    use = {e.id: e.patch_chain_id for e in ctx.relation_snapshot.patch_chain_directional_evidence}
    return [r for found in ctx.relation_snapshot.line_lattice.node_relations.values() for r in found
            if r.kind in kinds and {use[r.first_run_id], use[r.second_run_id]} == {link.before.id, link.after.id}]


@pytest.mark.xfail(strict=True, reason=NOISY_NOT_EXACT)
@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("roll", [0., .73])
def test_two_strict_sides_can_continue_across_a_hinge_with_one_noisy_use(roll, reverse):
    context = _fold(roll=roll, reverse=reverse)
    graph = inspect_chain_structure(context)
    links = [l for l in graph.links if l.status == "CONTINUES"]
    assert len(links) == 2
    for link in links:
        # Not straight by tau: the lattice reads a carrying STRAIGHT across the hinge (tau_angle).
        assert abs(link.angle - pi) > link.angle_error_radians
        relation, = _relations_of(context, link)
        assert relation.kind is LatticeRelationKind.ACROSS_HINGE and relation.carries
        assert relation.angle_kind is RunCornerKind.STRAIGHT
        assert link.hinge == link.crossing.shared_chain_id
    hinge = links[0].hinge
    sides = {u: s for loop in graph.loops for u, s, line in zip(loop.uses, loop.side_status, loop.surface_lines)
             if line and u.chain_id == hinge}
    assert sorted(sides.values()) == ["LINE", "SIDE_TURNS"]
    noisy, = [u for u in sides if sides[u] == "SIDE_TURNS"]
    assert not next(l.rectangular for l in graph.loops if noisy in l.uses)
    corners = [l for l in graph.links if l.hinge is None and noisy in (l.before, l.after)]
    assert len(corners) == 2
    assert all(l.status == "ORTHOGONAL" for l in corners)
    paths = [s for s in graph.spines if s.status == "OPEN"]
    assert len(paths) == 2 and all(sides.keys() <= set(s.ribs) for s in paths)


@pytest.mark.xfail(strict=True, reason=NOISY_NOT_EXACT)
def test_noisy_longitudinal_sides_keep_the_same_paths_and_ribs_without_proving_rectangles():
    clean, noisy = (inspect_chain_structure(_panels(.15, midpoint=m)) for m in (0., .002))
    assert [(s.uses, s.ribs) for s in clean.spines] == [(s.uses, s.ribs) for s in noisy.spines]
    assert any(l.local and l.status == "CONTINUES" for l in noisy.links)
    assert any(s.rectangular for s in clean.loops) and not any(s.rectangular for s in noisy.loops)
    # LAT-3, rule C: the far case was at (3000, 1200, 400), R 29000, outside the envelope R <= 3000 of the
    # lattice programme, where the old rule answered UNCERTAIN links and no continuation. It moved inside the
    # envelope to R 1940, every decided residual 0.3 tau clear of tau: the tolerance decides as at the origin,
    # the same paths, ribs and links without a rectangle, and the error only marks.
    context = clear_of_tau(lambda offset: _panels(.15, midpoint=.002, offset=offset), (200, 80, 27), "R 1940")
    assert envelope_ratio(context.source_snapshot) <= 3000
    far = inspect_chain_structure(context)
    assert [(s.uses, s.ribs) for s in far.spines] == [(s.uses, s.ribs) for s in noisy.spines]
    assert sorted((l.before.id, l.after.id, l.status) for l in far.links) == sorted(
        (l.before.id, l.after.id, l.status) for l in noisy.links)
    assert not any(s.rectangular for s in far.loops)
    # Outside the envelope (R 29000) rule C promises no invariance but still decides by tau: the noisy sides
    # prove no rectangle. An error that widened tau (residual <= tau + error) would prove one here.
    outside_context = _panels(.15, midpoint=.002, offset=(3000, 1200, 400))
    assert envelope_ratio(outside_context.source_snapshot) > 3000
    assert not any(s.rectangular for s in inspect_chain_structure(outside_context).loops)


@pytest.mark.parametrize("copies, expected", [
    pytest.param(1, "CONTINUES", marks=pytest.mark.xfail(strict=True, reason=NOISY_NOT_EXACT)),
    (0, "NO_CROSSING"), (2, "AMBIGUOUS")])
def test_hinge_noise_never_substitutes_for_a_unique_crossing(copies, expected):
    # The lattice reads the hinge straight; only one family crossing makes it a continuation.
    ctx = _fold()
    rel = ctx.relation_snapshot
    graph = inspect_chain_structure(_relinked(ctx, connected_direction_families=rel.connected_direction_families * copies))
    assert sum(l.hinge is not None and l.status == expected for l in graph.links) == 2
    assert any(s.status == "OPEN" for s in graph.spines) == (copies == 1)


@pytest.mark.parametrize("damage, expected", [
    ("none", "ORTHOGONAL"), ("duplicate", "ORTHOGONAL"),  # the same corner twice is still that corner
    ("missing", "TURN"), ("wrong_end", "TURN"), ("conflict", "TURN"),
])
def test_local_right_requires_the_matching_run_corner(damage, expected):
    # A local right is the lattice CORNER of the two end runs, carrying RIGHT; without it the link turns.
    ctx = _fold()
    corners = ctx.relation_snapshot.run_corner_relations
    if damage == "missing":
        corners = ()
    elif damage == "wrong_end":
        corners = tuple(replace(c, first_endpoint_role=c.second_endpoint_role) for c in corners)
    elif damage == "duplicate":
        corners *= 2
    elif damage == "conflict":
        corners = tuple(replace(c, kind=RunCornerKind.OTHER) for c in corners)
    graph = inspect_chain_structure(_relinked(ctx, run_corner_relations=corners))
    noisy, = [u for loop in graph.loops for u, s in zip(loop.uses, loop.side_status) if s == "SIDE_TURNS"]
    assert sum(l.status == expected and noisy in (l.before, l.after) for l in graph.links) == 2
    assert any(noisy in s.ribs for s in graph.spines) == (expected == "ORTHOGONAL")


@pytest.mark.parametrize("curved", [
    pytest.param(False, marks=pytest.mark.xfail(strict=True, reason=NOISY_NOT_EXACT)), True])
def test_a_curve_on_one_hinge_use_blocks_tolerant_continuation_on_both_ends(curved):
    # The lattice carries across a hinge only through straight hinge runs (DD-56): a curved run on one side
    # makes the pair AT_NODE, and both links through the hinge turn.
    ctx = _fold()
    rel = ctx.relation_snapshot
    hinge = next(l.hinge for l in inspect_chain_structure(ctx).links if l.status == "CONTINUES")
    side = min(e.patch_chain_id for e in rel.patch_chain_directional_evidence if e.parent_chain_id == hinge)
    runs = tuple(replace(e, shape_kind=PatchChainShapeKind.SURFACE_CURVE) if curved and e.patch_chain_id == side
                 else e for e in rel.patch_chain_directional_evidence)
    graph = inspect_chain_structure(_relinked(ctx, patch_chain_directional_evidence=runs))
    through = [l for l in graph.links if l.crossing is not None and l.hinge == hinge]
    assert len(through) == 2
    assert all(l.status == ("TURN" if curved else "CONTINUES") for l in through)
    assert any(s.status == "OPEN" for s in graph.spines) != curved


def test_a_real_bend_is_not_bridged_and_a_clean_shear_continues_by_the_lattice():
    graph = inspect_chain_structure(_fold(slope=.25))
    assert sum(l.status == "CONTINUES" for l in graph.links) == 1
    assert any(l.status == "TURN" and angle_kind(l.angle) is RunCornerKind.OTHER for l in graph.links)
    # LAT-5: a clean 0.01 shear lies in (tau, tau_angle]: the lattice reads the hinge straight and it continues
    # where tau made it a turn. A shear past tau_angle stays a turn (negative control).
    clean = inspect_chain_structure(_fold(noise=0., slope=.01))
    assert sum(l.crossing is not None and l.status == "CONTINUES" for l in clean.links) == 2
    assert any(angle_kind(l.angle) is RunCornerKind.STRAIGHT and abs(l.angle - pi) > 1.e-4
               for l in clean.links if l.status == "CONTINUES")
    sheared = inspect_chain_structure(_fold(noise=0., slope=.2))
    assert sum(l.crossing is not None and l.status == "CONTINUES" for l in sheared.links) == 1
    assert any(l.hinge is not None and l.status == "TURN" and angle_kind(l.angle) is RunCornerKind.OTHER
               for l in sheared.links)


def test_missing_interior_measurement_does_not_support_a_noisy_line():
    ctx = _fold()
    rel = ctx.relation_snapshot
    piece, = [s for s in rel.patch_chain_shape_relations if s.measured_turns and s.surface_turn_max > 0]
    shapes = tuple(replace(s, measured_turns=()) if s is piece else s for s in rel.patch_chain_shape_relations)
    graph = inspect_chain_structure(replace(ctx, relation_snapshot=replace(rel, patch_chain_shape_relations=shapes)))
    loop, = [s for s in graph.loops if piece.patch_chain_id in s.loop.patch_chain_ids]
    assert loop.reason == "SHAPE_UNRESOLVED" and not any(loop.surface_lines)
    assert not any(s.status == "OPEN" for s in graph.spines)


@pytest.mark.xfail(strict=True, reason=NOISY_NOT_EXACT)
def test_meeting_at_one_vertex_cannot_replace_the_last_crossing_of_a_cycle():
    ctx = _walls(recess=False)
    graph = inspect_chain_structure(ctx)
    link = next(l for l in graph.links if l.hinge is not None and l.status == "CONTINUES")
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


@pytest.mark.parametrize("shear, turning", [(.2, 26), (.05, 0)])
def test_tiny_interior_noise_does_not_override_measured_shear(shear, turning):
    # A shear past tau_angle turns, with or without interior noise; a 0.05 shear lies inside tau_angle and the
    # lattice reads it straight (LAT-5; tau made it a turn), again with or without the noise.
    clean, noisy = (inspect_chain_structure(_panels(.15, shear=shear, midpoint=m)) for m in (0., .0001))
    turns = {(l.before.id, l.after.id) for l in clean.links if l.status == "TURN"}
    assert len(turns) == turning
    assert {(l.before.id, l.after.id) for l in noisy.links if l.status == "TURN"} == turns
