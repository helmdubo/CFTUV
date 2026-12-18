"""
Layer: tests

Rules:
- Quantize only the placed source coordinates.
- Distinguish a folded surface from intrinsic shear and insufficient precision.
"""

from collections import Counter
from math import cos, pi, radians, sin
from struct import pack, unpack

import pytest

from scaffold_core.pipeline.chain_relations import chain_relations
from scaffold_core.layer_5_runtime.islands import build_islands
from scaffold_core.layer_3_relations.model import DihedralKind
from scaffold_core.pipeline.inspection import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.layer_3_relations.surface_paths import paired_sections
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_lattice_invariance import clear_of_tau, envelope_ratio
from scaffold_core.user_filters.model import FilterOptions, PatchClass


def _panels(scale, *, box=False, shear=0., offset=(30, 12, 4), tilt=30, midpoint=None, rows=False):
    yaw, slope = radians(17), radians(tilt)

    def position(x, y, z):
        x += shear * z
        y, z = y * cos(slope) - z * sin(slope), y * sin(slope) + z * cos(slope)
        p = (x * cos(yaw) - y * sin(yaw), x * sin(yaw) + y * cos(yaw), z)
        return unpack("fff", pack("fff", *(o + scale * c for o, c in zip(offset, p))))

    path = [(0, 0), (2, 0), (4, 0), (6, 0)]
    if not rows:
        path.extend([(6, 2), (4, 2), (2, 2), (0, 2)] if box else [(6, 4)])
    levels = [0, 3] if box else [0, 1.5, 3]
    if rows:
        levels = [0, .75, 1.5, 2.25, 3]
    points = {f"v{i}{j}": (x, y, z)
              for i, (x, y) in enumerate(path) for j, z in enumerate(levels)}
    faces = [(f"v{i}{j}", f"v{k}{j}", f"v{k}{j+1}", f"v{i}{j+1}")
             for i in range(len(path) if box else len(path) - 1) for k in [(i + 1) % len(path)]
             for j in range(len(levels) - 1)]
    if box:
        faces.extend([tuple(f"v{i}0" for i in reversed(range(8))), tuple(f"v{i}1" for i in range(8))])
    if midpoint is not None:
        def mid(a, b):
            key = "mid" + "".join(sorted((a, b)))
            x, y, z = ((u + v) / 2 for u, v in zip(points[a], points[b]))
            points[key] = (x + midpoint, y, z)
            return key
        faces = [tuple(v for a, b in zip(f, f[1:] + f[:1]) for v in (a, mid(a, b))) for f in faces]
    points = {k: position(*p) for k, p in points.items()}
    edges = Counter(tuple(sorted((a, b))) for f in faces for a, b in zip(f, f[1:] + f[:1]))
    cuts = [e for e in edges if edges[e] == 2]
    if rows:
        cuts = [(a, b) for a, b in cuts if a[1] == b[1] or a[2] == "2"]
    return run_pass_1_relations(run_pass_0(_mesh("panels", points, faces, cuts)))


@pytest.mark.parametrize("offset", [(30, 12, 4), (-30, 12, 4), (12, 30, 4)])
def test_coplanar_segment_angles_are_resolved_on_their_own_faces(offset):
    ctx = _panels(.15, rows=True, offset=offset)
    relations = ctx.relation_snapshot
    assert len(relations.patch_adjacencies) == 7
    assert all(a.dihedral_kind is DihedralKind.COPLANAR and a.dihedral_status == "LOCAL"
               for a in relations.patch_adjacencies.values())
    assert any(1.e-6 < abs(s.signed_angle_radians) <= s.angle_error_radians
               for a in relations.patch_adjacencies.values() for s in a.segment_dihedrals)
    assert sum(c.kind == "SHARED_CHAIN" for f in relations.connected_direction_families
               for c in f.crossing_records) == 7


@pytest.mark.parametrize("offset", [(0, 0, 0), (30, 12, 4)])
def test_midpoint_subdivision_preserves_intrinsic_sides_and_physical_hinges(offset):
    ctx = _panels(.15, offset=offset, midpoint=0.)
    graph = inspect_chain_structure(ctx)
    counts = Counter(link.status for link in graph.links)
    # One status per link (LAT-5): the links of the subdivided sides count by their lattice relation too.
    assert (counts["CONTINUES"], counts["ORTHOGONAL"], counts["TURN"]) == (20, 28, 0)
    assert sum(c.kind == "SHARED_CHAIN" for f in ctx.relation_snapshot.connected_direction_families
               for c in f.crossing_records) == 10
    solved = run_pass_3_filters(run_pass_2_features(ctx), FilterOptions((0., 0., 1.)))
    assert Counter(d.outcome.value for d in build_islands(solved).decisions) == {"TREE": 7, "CLOSURE": 3}
    graph = inspect_chain_structure(_panels(.15, box=True, offset=offset, midpoint=0.))
    assert [(a.status, len(rows)) for a, b, rows in paired_sections(graph)] == [("OPEN", 3)] * 2


@pytest.mark.parametrize("offset,midpoint", [((30, 12, 4), .002), ((3000, 1200, 400), 0.)])
def test_midpoint_kink_or_poor_resolution_cannot_create_a_hinge(offset, midpoint):
    ctx = _panels(.15, offset=offset, midpoint=midpoint)
    assert sum(c.kind == "SHARED_CHAIN" for f in ctx.relation_snapshot.connected_direction_families
               for c in f.crossing_records) < 10
    assert not any(s.rectangular for s in inspect_chain_structure(ctx).loops)


@pytest.mark.parametrize("scale", [1., .15])
@pytest.mark.parametrize("tilt", [0, 30])
def test_placed_panels_retain_their_measured_angles_and_two_paired_box_sections(scale, tilt):
    context = _panels(scale, tilt=tilt)
    graph = inspect_chain_structure(context)
    counts = Counter(l.status for l in graph.links)
    assert (counts["CONTINUES"], counts["ORTHOGONAL"], counts["TURN"]) == (20, 28, 0)
    if tilt:
        assert any(1e-6 < abs(l.angle - pi) <= l.angle_error_radians
                   for l in graph.links if l.status == "CONTINUES")
    assert sum(s.rectangular for s in graph.loops) == 4
    assert sum(bool(r.parallel) for r in chain_relations(context, graph).values()) == 16
    box = inspect_chain_structure(_panels(scale, box=True, tilt=tilt))
    assert [(a.status, len(rows)) for a, b, rows in paired_sections(box)] == [("OPEN", 3)] * 2


def _links(graph):
    return sorted((l.before.id, l.after.id, l.status, l.crossing is not None) for l in graph.links)


def _marked_pairs(context):
    return sum(r.uncertain for rs in context.relation_snapshot.line_lattice.node_relations.values() for r in rs)


@pytest.mark.parametrize("shear", [.2, .002])
def test_real_shear_stays_a_turn_and_poor_resolution_cannot_authorize_a_correction(shear):
    # LAT-5: a link is the lattice relation of its end runs. A shear past tau_angle (.2) is a turn; the 2 mm/m
    # shear (20 tau) lies inside tau_angle and the lattice reads it straight, where tau made it a turn. The loops
    # keep their own reading by tau: no rectangle either way.
    near_context = _panels(.15, shear=shear)
    near = inspect_chain_structure(near_context)
    assert any(l.status == "TURN" for l in near.links) == (shear > .1)
    assert all(s.reason == "NOT_ALL_RIGHT" for s in near.loops if s.opposites)
    # LAT-3, rule C: the far case was at (3000, 1200, 400), R 14500, outside the envelope R <= 3000 of the
    # lattice programme, where the old rule answered UNCERTAIN links and made them ambiguous. It moved inside
    # the envelope to R 970, every decided residual 0.3 tau clear of tau. There the tolerance decides as at the
    # origin: the 2 mm/m shear (20 tau) keeps the same turns, continuations and loops; poor resolution only marks.
    far_context = clear_of_tau(lambda offset: _panels(.15, shear=shear, offset=offset), (200, 80, 27), "R 970")
    assert envelope_ratio(far_context.source_snapshot) <= 3000
    far = inspect_chain_structure(far_context)
    assert not any(s.rectangular for s in far.loops)
    assert _links(far) == _links(near)
    assert _marked_pairs(near_context) == 0
    rows, reference = chain_relations(far_context, far), chain_relations(near_context, near)
    assert {k: (r.continues, r.ambiguous) for k, r in rows.items()} == {
        k: (r.continues, r.ambiguous) for k, r in reference.items()}
    # Outside the envelope (R 14500) rule C promises no invariance but still decides by its tolerances: no
    # rectangle, and a continuation through the shear only where tau_angle reads it straight. An error that
    # widened a tolerance (residual <= tolerance + error) would prove a rectangle here.
    outside_context = _panels(.15, shear=shear, offset=(3000, 1200, 400))
    assert envelope_ratio(outside_context.source_snapshot) > 3000
    outside = inspect_chain_structure(outside_context)
    assert not any(s.rectangular for s in outside.loops)
    continues = {k for k, r in chain_relations(outside_context, outside).items() if r.continues}
    assert continues == {k for k, r in reference.items() if r.continues}


def _extrude(profile, seams, reverse):
    points = {}
    for i, (x, z) in enumerate(profile):
        for j in (0, 1):
            a, y = radians(33), 6 * j
            points[f"v{i}_{j}"] = unpack("fff", pack("fff", 120.7 + x * cos(a) - y * sin(a),
                                                     -64.3 + x * sin(a) + y * cos(a), 12.9 + z))
    faces = [(f"v{i}_0", f"v{i}_1", f"v{i+1}_1", f"v{i+1}_0") for i in range(len(profile) - 1)]
    source = _mesh("extruded", points, faces[::-1] if reverse else faces,
                   [(f"v{i}_0", f"v{i}_1") for i in seams])
    return run_pass_3_filters(run_pass_2_features(run_pass_1_relations(run_pass_0(source))),
                              FilterOptions((0., 0., 1.)))


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("segments", [1, 6])
def test_cove_has_conflicting_support_and_no_implicit_cut(segments, reverse):
    arc = [(.1 * (1 - cos(i*pi/(2*segments))), .1 * sin(i*pi/(2*segments))) for i in range(segments + 1)]
    context = _extrude([(0., -2), *arc, (2, .1)], (1, segments + 1), reverse)
    filters = context.filter_snapshot
    record, = [r for r in filters.patch_classes if r.patch_class is PatchClass.UNRESOLVED]
    assert abs(record.angle_degrees - 45) <= record.angle_error_degrees
    assert len(record.supporting_patch_ids) == 2 and not filters.directives
    if segments > 1:
        low, high = record.face_angle_range_degrees
        assert low < 10 and high > 80


@pytest.mark.parametrize("reverse", [False, True])
def test_coplanar_chamfer_subdivision_pools_both_supports_but_a_real_fold_does_not(reverse):
    for seams in ((1, 3), (1, 2, 3)):
        ctx = _extrude([(-2, -2), (-2, 0), (0, 2), (2, 4), (4, 4)], seams, reverse)
        disputed = [p for p in ctx.filter_snapshot.patch_classes if p.patch_class is PatchClass.UNRESOLVED]
        assert len(disputed) == len(seams) - 1
        assert all(len(p.supporting_patch_ids) == 2 for p in disputed)
        assert not ctx.filter_snapshot.directives
    ctx = _extrude([(-2, -2), (-2, 0), (0, 2), (2, 0), (4, 0)], (1, 2, 3), reverse)
    records = {p.patch_id: p for p in ctx.filter_snapshot.patch_classes}
    seam, = ctx.filter_snapshot.directives
    a, b = records[seam.first_patch_id], records[seam.second_patch_id]
    assert a.patch_class is not b.patch_class
    for p in (a, b):
        neighbour, = p.supporting_patch_ids
        assert p.patch_class is records[neighbour].patch_class


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("rise", [1.999, 2., 2.001])
def test_ridge_has_equal_classes_on_both_sides_but_a_real_change_of_pitch_survives(rise, reverse):
    ctx = _extrude([(-2, -3), (-2, 0), (0, rise), (2, 0), (2, -3)], (1, 2, 3), reverse)
    slopes = [c for c in ctx.filter_snapshot.patch_classes if c.angle_degrees < 80]
    assert len(slopes) == 2 and slopes[0].patch_class == slopes[1].patch_class
    if rise != 2:
        assert slopes[0].patch_class is (PatchClass.HORIZONTAL if rise < 2 else PatchClass.VERTICAL)
    assert all({d.first_patch_id, d.second_patch_id} != {c.patch_id for c in slopes}
               for d in ctx.filter_snapshot.directives)


@pytest.mark.parametrize("arc", [60, 90, 180])
@pytest.mark.parametrize("reverse", [False, True])
def test_vault_uses_the_actual_hinge_not_the_mean_normal_of_the_arc(arc, reverse):
    profile = [(2*cos(i*radians(arc)/12), 2*sin(i*radians(arc)/12)) for i in range(13)]
    ctx = _extrude([(2, -2), *profile], (1,), reverse)
    relations = ctx.relation_snapshot
    adj, = relations.patch_adjacencies.values()
    assert abs(adj.signed_angle_radians) == pytest.approx(radians(arc)/24, abs=5e-5)
    assert any(c.kind == "SHARED_CHAIN" and c.shared_chain_id == adj.chain_id
               for family in relations.connected_direction_families for c in family.crossing_records)
