"""
Layer: tests

Rules:
- Vary the interior faces without changing the source seams or replacing pChains.
- Compare actual seam decisions, contacts and support ownership in the common pipeline.
"""

from dataclasses import replace
from math import cos, radians, sin, sqrt
from struct import pack, unpack

import pytest

from scaffold_core.layer_0_source.snapshot import MeshEdgeRef
from scaffold_core.layer_4_features.bevel_boundaries import seam_network
from scaffold_core.layer_4_features.model import BevelBoundary, BevelEvidenceSource, FeatureKind
from scaffold_core.pipeline.bevel_binding import bevel_transitions, bind_bevels
from scaffold_core.pipeline.bevel_joins import check_bevel_joins
from scaffold_core.pipeline.bevel_profiles import bevel_profiles
from scaffold_core.pipeline.passes import run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import plan_quilts, solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import make_corner_bevel_source, make_open_slab_source
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source, make_quad_ring_source
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_bevel_binding import REQUEST, _context
from scaffold_core.tests.test_bevel_joins import _cross, _winner
from scaffold_core.tests.test_layer_4_bevels import _case
from scaffold_core.user_filters.model import FilterOptions


def _split(source, mode="first"):
    """Split the chosen faces while preserving original source IDs and marks."""
    faces, edges = dict(source.faces), dict(source.edges)
    for i, (key, f) in enumerate(source.faces.items()):
        if len(f.vertex_ids) != 4 or mode == "mixed" and i % 3 == 0:
            continue
        shift = int(mode == "other" or mode == "mixed" and i % 2)
        a, b, c, d = f.vertex_ids[shift:] + f.vertex_ids[:shift]
        u, v, w, x = f.edge_ids[shift:] + f.edge_ids[:shift]
        diagonal = "diagonal_" + key
        edges[diagonal] = MeshEdgeRef(diagonal, (a, c))
        faces[key] = replace(f, vertex_ids=(a, b, c), edge_ids=(u, v, diagonal))
        faces["split_" + key] = replace(f, id="split_" + key, vertex_ids=(a, c, d), edge_ids=(diagonal, w, x))
    return replace(source, faces=faces, edges=edges, selected_face_ids=tuple(faces))


def _infer(context):
    return bind_bevels(context, strips=(), junctions=(), contacts=(), rails=(), infer_from_seams=True)


def _plan(context, binding):
    features = run_pass_2_features(replace(context, bound_bevel_roles=binding.feature_roles))
    classified = run_pass_3_filters(features, FilterOptions((0, 0, 1)))
    result = plan_quilts(classified, binding).topology
    check_bevel_joins(result, binding)
    return features.feature_snapshot, result


@pytest.mark.parametrize("mode", ["first", "other", "mixed"])
def test_closed_components_preserve_actual_owners_and_rails(mode):
    original, explicit = _cube()
    context = _context(_split(original.source_snapshot, mode))
    binding = _infer(context)
    assert len(binding.strips) == 12 and len(binding.junctions) == 8 and len(binding.contacts) == 24
    assert {r.source for r in binding.feature_roles} == {BevelEvidenceSource.SEAM_NETWORK}
    assert all(t.supported and len(t.whole_slots) == 4 for t in bevel_transitions(context, binding))
    profiles = bevel_profiles(context, binding)
    assert len(profiles) == 24 and all(p.status == "MEASURED" for p in profiles)
    features, result = _plan(context, binding)
    _, before = _plan(original, explicit)
    assert result.stitched_chain_ids == before.stitched_chain_ids
    for record in features.bevels:
        if record.kind is FeatureKind.BEVEL_JUNCTION:
            assert len(record.joined_strips) == 3 and all(c.strip_end for c in record.joined_strips)
        else:
            assert record.rail_a_patch_chain_ids and record.rail_b_patch_chain_ids
            assert record.end_a_patch_chain_ids and record.end_b_patch_chain_ids
            if record.reading_index is None:
                assert record.faces_per_column is record.column_count is None
    assert all("diagonal" not in c for c in result.stitched_chain_ids)
    # Removing one contact breaks the proof for that entire connected component.
    lost = explicit.contacts[0].sides[0].edge_id
    src = context.source_snapshot
    broken = _context(replace(src, marks=tuple(m for m in src.marks if m.target_id != lost)))
    assert not _infer(broken).strips


@pytest.mark.parametrize("mode", ["first", "other", "mixed"])
def test_open_strip_needs_evidence_beyond_its_two_supports(mode):
    source = _split(make_corner_bevel_source(rows=3, marked=False), mode)
    context = _context(source)
    assert not _infer(context).strips
    assert not run_pass_2_features(context).feature_snapshot.bevels
    group = frozenset(f for f in source.faces if f.removeprefix("split_") in ("f1", "f4", "f7"))
    rails = ("OPEN", ("e0", "e10", "e17"), ("e4", "e13", "e20"), ("e6",), ("e21",))
    binding = bind_bevels(context, strips=(group,), authored_faces=group, junctions=(), contacts=(), rails=(rails,))
    strip, = binding.strips
    assert isinstance(strip.reading, BevelBoundary)
    assert all(side.use is context.topology_snapshot.patch_chains[side.use.id] for side in strip.rail_a)
    transition, = bevel_transitions(context, binding)
    assert transition.supported and len(transition.stations) == 3
    features, _ = _plan(context, binding)
    accepted, = features.bevels
    assert accepted.source is BevelEvidenceSource.BOUND_AUTHORED
    assert accepted.reading_index is None and accepted.corner_kind.value == "CONVEX"
    assert len(accepted.rail_a_neighbour_patch_ids) == len(accepted.rail_b_neighbour_patch_ids) == 1
    marked = _context(_split(make_corner_bevel_source(rows=3, marked=True), mode))
    marked_features = run_pass_2_features(marked).feature_snapshot
    role, = marked_features.bevels
    assert role.rail_a_patch_chain_ids and role.rail_b_patch_chain_ids and not marked_features.constraints


def test_interior_diagonal_slit_and_broken_group_are_not_profile_evidence():
    source = _split(make_quad_grid_source(4, 2))
    cuts = ("e1", "e13", "e8", "e18")
    groups = {k: tuple(g | frozenset("split_" + f for f in g) for g in REQUEST[k]) for k in ("strips", "junctions")}
    request = {**REQUEST, **groups}
    ctx = _context(source, *cuts)
    strip, = bind_bevels(ctx, **request).strips
    assert all(len(path) == 3 for path in strip.reading.profile_vertex_ids)
    bad_rail = ("OPEN", ("diagonal_f1", "e7"), *REQUEST["rails"][0][2:])
    with pytest.raises(ValueError, match="BEVEL_BIND_BOUNDARY_MISMATCH"):
        bind_bevels(ctx, **{**request, "rails": (bad_rail,)})
    with pytest.raises(ValueError, match="BEVEL_BIND_BOUNDARY_MISMATCH"):
        bind_bevels(_context(source, *cuts, "e5"), **request)
    with pytest.raises(ValueError, match="BEVEL_BIND_PATCH_SPLIT"):
        bind_bevels(_context(source, *cuts, "e5", "e16"), **request)


def test_ring_needs_both_whole_loops_and_an_unambiguous_phase():
    source = _split(make_quad_ring_source(6, 2))
    ctx = _context(source)
    a = ("e16", "e11", "e5", "e29", "e26", "e21")
    b = ("e12", "e7", "e0", "e27", "e22", "e17")
    kwargs = dict(strips=(frozenset(source.faces),), junctions=(), contacts=())
    for left, right in ((a, b), (b[::-1], a[::-1])):
        binding = bind_bevels(ctx, **kwargs, rails=(("RING", left, right, (), ()),))
        strip, = binding.strips
        assert strip.reading.is_closed and not strip.start and not strip.end
        assert all(p.status == "RING" for p in bevel_profiles(ctx, binding))
    with pytest.raises(ValueError, match="BEVEL_BIND_BOUNDARY_MISMATCH"):
        bind_bevels(ctx, **kwargs, rails=(("RING", a, b[1:] + b[:1], (), ()),))
    assert not _infer(ctx).strips


@pytest.mark.parametrize("name", ["b_rect_s2", "b_ring_s1", "c_arch_s2", "f_rect_inarc", "h_rect_s2_tri"])
def test_window_reveals_and_unconfirmed_rims_are_not_closed_networks(name):
    context, _ = _case(name)
    assert not seam_network(context.topology_snapshot, context.relation_snapshot)
    if name == "h_rect_s2_tri":
        assert len(context.feature_snapshot.bevels) == 4
        assert all(b.reading_index is None and b.rail_a_patch_chain_ids and b.rail_b_patch_chain_ids
                   for b in context.feature_snapshot.bevels)


def test_open_slab_without_existing_boundaries_is_not_a_network():
    slab = _split(make_open_slab_source())
    for marks in (slab.marks, ()):
        assert not _infer(_context(replace(slab, marks=marks))).strips


def test_ambiguous_intrinsic_axis_preserves_evidence_and_ordinary_assembly():
    original, _ = _cube()
    context = _context(_split(original.source_snapshot))
    binding = _infer(context)
    features = run_pass_2_features(replace(context, bound_bevel_roles=binding.feature_roles))
    classified = run_pass_3_filters(features, FilterOptions(intrinsic=True))
    plan = plan_quilts(classified, binding)
    assert plan.binding is None and plan.structure.bevel_binding is binding
    assert len(plan.structure.bevel_transitions) == 12
    result, notes = solve_quilts(plan, structural_rows=False)
    assert "BEVEL_JOIN_AXIS_UNRESOLVED" in notes
    assert result.uv_cut_source_edge_ids == plan_quilts(classified).topology.uv_cut_source_edge_ids


def test_exact_contact_tie_is_independent_of_coordinate_basis():
    ctx, binding = _cross()
    expected = _winner(ctx, binding)
    assert "BEVEL_JOIN_CONTACT_TIE" in expected.rule
    facts = ctx.geometry_facts
    for matrix in (lambda x, y, z: (-x, -y, z), lambda x, y, z: ((x-y)/sqrt(2), (x+y)/sqrt(2), z)):
        vertices = {v: replace(f, position=matrix(*f.position)) for v, f in facts.vertex_facts.items()}
        other = replace(ctx, geometry_facts=replace(facts, vertex_facts=vertices))
        assert _winner(other, binding) == expected


@pytest.mark.parametrize("angle", [0, 10, 33])
def test_excluded_contact_anchors_identical_owners_after_edge_id_permutation(angle):
    original, _ = _cube(transform=lambda x, y, z: (x, y, z * 2))
    source = _split(original.source_snapshot)
    keys = sorted(source.edges)
    rename = dict(zip(keys, reversed(keys)))
    c, s = cos(radians(angle)), sin(radians(angle))

    def rotated(x, y, z):
        return unpack("fff", pack("fff", x*c + z*s, y, z*c - x*s))

    changed = replace(source, vertices={k: replace(v, position=rotated(*v.position))
                                       for k, v in source.vertices.items()},
                      edges={rename[k]: replace(e, id=rename[k]) for k, e in source.edges.items()},
                      faces={k: replace(f, edge_ids=tuple(rename[e] for e in f.edge_ids))
                             for k, f in source.faces.items()},
                      marks=tuple(replace(m, target_id=rename[m.target_id]) for m in source.marks))

    def owners(context):
        binding = _infer(context)
        features = run_pass_2_features(replace(context, bound_bevel_roles=binding.feature_roles))
        plan = plan_quilts(run_pass_3_filters(features, FilterOptions(intrinsic=True)), binding)
        result = {frozenset(context.source_snapshot.edges[s.edge_id].vertex_ids)
                  for c in binding.contacts for s in c.sides if s.use.chain_id in plan.topology.stitched_chain_ids}
        assert len(result) == 8
        return result

    assert owners(original) == owners(_context(changed))
