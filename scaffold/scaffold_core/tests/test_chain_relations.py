"""
Layer: tests

Rules:
- Check complete, occurrence-specific evidence on existing pass-1 fixtures.
- No solve, seam policy or automatic promotion of ambiguous contacts.
"""

import json
from dataclasses import FrozenInstanceError, asdict, replace

import pytest

from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.display.chain_relations import chain_relations, patch_chain_roles
from scaffold_core.pipeline.display.openings import enclosures, through_openings
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.display.spines import surface_spines
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests import test_belt_openings
from scaffold_core.tests.fixtures.non_manifold import make_three_quad_non_manifold_source
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_bevel_binding import REQUEST, _grid
from scaffold_core.tests.test_loop_sides import _window
from scaffold_core.tests.fixtures.cylinder_tube import make_segmented_cylinder_tube_without_caps_with_one_seam_source
from scaffold_core.tests.test_surface_paths import _wall
from scaffold_core.tests.test_surface_precision import _panels
from scaffold_core.tests.test_wall_belts import _walls


@pytest.mark.parametrize("reverse", [False, True])
def test_noisy_rings_keep_their_paths_and_oriented_ribs_after_oblique_rotation(reverse):
    source = _walls(reverse=reverse, recess=False).source_snapshot

    def rotate(x, y, z):
        return (2*x - 2*y + z)/3, (x + 2*y + 2*z)/3, (-2*x - y + 2*z)/3

    rotated = {k: replace(v, position=rotate(*v.position)) for k, v in source.vertices.items()}
    readings = []
    for mesh in (source, replace(source, vertices=rotated)):
        context = run_pass_1_relations(run_pass_0(mesh))
        graph = inspect_chain_structure(context)
        rows = chain_relations(context, graph)
        roles = patch_chain_roles(context.relation_snapshot).pieces
        paths = [s for s in surface_spines(context, graph) if len(s.uses) > 1]
        assert len(paths) == 4 and sum(loop.rectangular for loop in graph.loops) == 4
        for s in paths:
            assert s.status == "CLOSED" and len(s.uses) == 4
            assert len(s.ribs) == 8 and len({r.chain_id for r in s.ribs}) == 4
            assert {rows[r.id].twin for r in s.ribs} == {r.id for r in s.ribs}
            for a, b in zip(s.uses, s.uses[1:] + s.uses[:1]):
                assert rows[a.id].continues == (b.id,) and len(rows[a.id].ribs) == 2
                assert roles[a.id] == ("Spine",)
                assert all(roles[r] == ("Rib",) for r in rows[a.id].ribs)
        readings.append({uid: (role, rows[uid].continues, rows[uid].ribs) for uid, role in roles.items()})
    assert readings[0] == readings[1]


def test_crossing_panel_rows_are_spines_both_ways_and_a_border_has_its_roles_by_piece():
    roles = patch_chain_roles(_panels(1.).relation_snapshot).pieces
    assert len(roles) == 28 and {role for pieces in roles.values() for role in pieces} == {"Spine"}
    context = _window()
    graph, spans = inspect_chain_structure(context), context.relation_snapshot.patch_chain_spans
    # The exterior now continues across both ends of the window panel.
    # The two terminals of either C-shaped border are distinct witnesses.
    paths = [s for s in surface_spines(context, graph) if s.member_spans]
    assert len(paths) == 2
    roles = patch_chain_roles(context.relation_snapshot).pieces
    for path in paths:
        (a, left), (middle, whole), (b, right) = path.portions()
        assert left and right and whole is None and roles[middle.id] == ("Spine",)
        for use, part in ((a, left), (b, right)):
            by_key = {span.key: role for span, role in zip(spans[use.id], roles[use.id], strict=True)}
            assert by_key[part.key] == "Spine" and "Rib" in by_key.values()


def test_all_occurrences_keep_loop_order_spines_local_ribs_and_unassigned_reasons():
    context = _wall()
    structure = inspect_chain_structure(context)
    rows = chain_relations(context, structure)
    assert rows.keys() == context.topology_snapshot.patch_chains.keys()
    assert json.loads(json.dumps({k: asdict(r) for k, r in rows.items()}, allow_nan=False)).keys() == rows.keys()
    members = {u.id for spine in surface_spines(context, structure) for u in spine.uses}
    assert [r.reason for uid, r in rows.items() if uid not in members] == ["NOT_ONE_SURFACE_LINE"] * 2
    for uid, row in rows.items():
        assert rows[row.previous].next == rows[row.next].previous == uid
        assert (row.reason is None) == (uid in members)
        if row.twin is not None:
            assert rows[row.twin].twin == uid and row.twin_status == "TWIN"
        else:
            assert row.twin_status == "BOUNDARY"
    for spine in surface_spines(context, structure):
        assert {r.id for r in spine.ribs} == {r for u in spine.uses for r in rows[u.id].ribs}
        for a, b in zip(spine.uses, spine.uses[1:]):
            assert rows[a.id].continues == (b.id,) and rows[b.id].previous != a.id
    with pytest.raises(FrozenInstanceError):
        row.next = None


def test_opposite_does_not_imply_parallel_and_common_plane_does_not_imply_continuation():
    context = _window(taper=.05)
    graph = inspect_chain_structure(context)
    rows = chain_relations(context, graph)
    wall, opening = (s for s in graph.loops if s.opposites)
    assert sum(bool(rows[u.id].parallel) for u in wall.uses) == 2
    assert enclosures(context)[0] == {wall.loop.id: (opening.loop.id,)}
    assert all(rows[u.id].opening_loops == (opening.loop.id,) for u in wall.uses)
    for sides in (wall, opening):
        for a, b in sides.opposites:
            assert rows[a.id].opposite == b.id and rows[b.id].opposite == a.id
    for u in opening.uses:
        row = rows[u.id]
        assert row.parallel == (row.opposite,)
        assert {row.previous, row.next} <= set(row.common_support) & set(row.orthogonal)
        assert not row.continues and not row.through_opening
        assert row.outer_loops == (wall.loop.id,)


def test_seam_self_is_a_twin_and_opposite_surface_arcs_are_not_parallel_3d_lines():
    context = run_pass_1_relations(run_pass_0(make_segmented_cylinder_tube_without_caps_with_one_seam_source()))
    structure = inspect_chain_structure(context)
    rows = chain_relations(context, structure)
    a, b = (uid for uid, r in rows.items() if r.twin)
    assert rows[a].twin == b and rows[b].twin == a
    arc, other = (uid for uid, r in rows.items() if not r.twin)
    assert rows[arc].opposite == other and not rows[arc].parallel and not rows[other].parallel


def test_ambiguous_incidence_lists_every_candidate_and_selects_none():
    context = run_pass_1_relations(run_pass_0(make_three_quad_non_manifold_source()))
    rows = chain_relations(context, inspect_chain_structure(context))
    shared = {uid for uid, r in rows.items() if r.twin_status == "AMBIGUOUS"}
    assert len(shared) == 3
    for uid in shared:
        assert rows[uid].twin is None and set(rows[uid].twin_candidates) == shared - {uid}


def test_identical_winding_on_the_two_sides_does_not_make_a_twin():
    source = _wall().source_snapshot
    face = source.faces["f1"]
    reverse = replace(face, vertex_ids=face.vertex_ids[:1] + face.vertex_ids[:0:-1], edge_ids=face.edge_ids[::-1])
    changed = replace(source, faces={**source.faces, face.id: reverse})
    context = run_pass_1_relations(run_pass_0(changed))
    rows = chain_relations(context, inspect_chain_structure(context))
    same = [r for r in rows.values() if r.twin_status == "SAME_ORIENTATION"]
    assert len(same) == 4 and all(r.twin is None and len(r.twin_candidates) == 1 for r in same)


@pytest.mark.parametrize("width, ambiguous", [(5e-5, 2), (1e-2, 0)])
def test_a_line_two_others_continue_stays_visible_without_continuation(width, ambiguous):
    """The side a-b goes on along b-c and, across the seam b-c, along the far side b-n of a needle. While the needle
    is thinner than tau over 1 m both joints are straight and neither is chosen; a wider needle leaves one."""
    points = {"a": (0., 0., 0.), "b": (1., 0., 0.), "c": (2., 0., 0.), "d": (2., 1., 0.), "e": (0., 1., 0.),
              "n": (2., -width, 0.), "f": (-1., -1., 1.)}
    faces = {"W": ("a", "b", "c", "d", "e"), "N": ("b", "n", "c"), "F": ("e", "f", "a")}  # F parts a-b from d-e
    context = run_pass_1_relations(run_pass_0(_mesh("needle", points, faces, [("b", "c"), ("a", "e")])))
    graph = inspect_chain_structure(context)
    rows = chain_relations(context, graph)
    top = context.topology_snapshot
    side, = [u.id for u in top.patch_chains.values() if top.chains[u.chain_id].source_edge_ids == ("e_a_b",)]
    links = [link for link in graph.links if link.status == "AMBIGUOUS"]
    assert [link.before.id for link in links] == [side] * ambiguous
    assert {link.after.id for link in links if not link.local} == set(rows[side].ambiguous)
    assert len(rows[side].continues) == (0 if ambiguous else 1)
    path, = [s for s in surface_spines(context, graph) if side in {u.id for u in s.uses}]
    assert len(path.uses) == (1 if ambiguous else 2)


def test_bevel_only_relates_whole_rails():
    context = _grid()
    binding = bind_bevels(context, **REQUEST)
    graph = inspect_chain_structure(context, binding)
    strip, = binding.strips
    a, b = strip.rail_a[0].use.id, strip.rail_b[0].use.id
    rows = chain_relations(context, graph)
    assert rows[a].across_bevel == (b,) and rows[b].across_bevel == (a,)
    partial = replace(binding, strips=(replace(strip, rail_a=strip.rail_a[:-1]),))
    assert not any(r.across_bevel for r in chain_relations(context, inspect_chain_structure(context, partial)).values())


@pytest.mark.parametrize("offset", (0., 9.))
def test_confirmed_enclosure_links_the_actual_outer_loop_and_opposite_reveal_sides(offset):
    context, binding = test_belt_openings._window(offset=offset, with_binding=True)
    graph = inspect_chain_structure(context, binding)
    rows = chain_relations(context, graph)
    for strip in binding.strips:
        a, b = strip.rail_a[0].opposite, strip.rail_b[0].opposite
        assert rows[a.id].across_bevel == (b.id,) and rows[b.id].across_bevel == (a.id,)
    if offset:
        assert not any(r.opening_loops or r.outer_loops or r.through_opening for r in rows.values())
        return
    opening, = (o for o in through_openings(context, graph) if o.status == "THROUGH_OPENING")
    top = context.topology_snapshot
    for a, b in opening.sides:
        for x, y in ((a, b), (b, a)):
            assert rows[x.id].through_opening == (y.id,)
            assert top.loops[x.loop_id].kind.value == "OUTER"
            outer, = rows[x.id].outer_loops
            assert outer != x.loop_id and top.loops[outer].patch_id == x.patch_id
            assert all(rows[k].opening_loops == (x.loop_id,) for k in top.loops[outer].patch_chain_ids)
