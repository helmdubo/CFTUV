"""
Layer: tests

Rules:
- Exercise marked seams on connected grids with one or two openings.
- Enclosure preserves both banks. The through-opening check reads the raw contour.
"""

from dataclasses import replace

import pytest

from scaffold_core.pipeline.display.openings import enclosures, projection_contains
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.display.inspection import inspect_semantics
from scaffold_core.pipeline.loop_outline import loop_points, projected_winding
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_3_filters
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.user_filters.model import FilterOptions


def _enclosed(context, inner, outer):
    normal = context.geometry_facts.patch_facts[inner.patch_id].normal
    return projection_contains(normal, loop_points(context, outer), loop_points(context, inner))


def _grid(bent=False, reverse=False, touching=False, raised=False):
    points = {f"v{x}{y}": (float(x), float(y), 0.) for x in range(6) for y in range(6)}
    faces = [(f"v{x}{y}", f"v{x+1}{y}", f"v{x+1}{y+1}", f"v{x}{y+1}")
             for x in range(5) for y in range(5) if (x, y) != (2, 2)]
    seams = [("v22", "v12")]
    if bent:
        seams.append(("v12", "v11"))
    if reverse:
        faces = [f[::-1] for f in faces]
    if touching:
        points["v33"] = points["v53"]
    if raised:
        points["v11"] = (1., 1., .25)
    context = run_pass_1_relations(run_pass_0(_mesh("slit", points, faces, seams)))
    top = context.topology_snapshot
    patch, = top.patches.values()
    loops = {projected_winding(context, top.loops[lid]): top.loops[lid] for lid in patch.loop_ids}
    edges = tuple(m.target_id for m in context.source_snapshot.marks)
    slit, = [u for u in top.patch_chains.values()
             if top.chains[u.chain_id].source_edge_ids == edges + edges[::-1]]
    return context, loops["POSITIVE"], loops["NEGATIVE"], slit


def test_projection_alone_does_not_prove_planarity_or_a_through_opening():
    context, outer, inner, slit = _grid(raised=True)
    relations, traits, _ = inspect_semantics(context, inspect_chain_structure(context))
    evidence = traits[outer.patch_id]["evidence"]
    assert evidence["PROJECTED_CONTOURS"] == dict(outer=outer.id, openings=(inner.id,))
    assert "PLANAR" not in evidence and "PLANAR_WITH_OPENINGS" not in evidence
    assert relations[slit.id].enclosure_slit and not relations[slit.id].through_opening


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("bent", [False, True])
def test_enclosure_preserves_the_single_use_that_walks_both_slit_banks(bent, reverse):
    context, outer, inner, slit = _grid(bent, reverse)
    top, facts = context.topology_snapshot, context.geometry_facts
    uses = inner.patch_chain_ids
    raw = loop_points(context, inner)
    assert len(uses) == 2 and slit.id in uses
    assert slit.start_vertex_id != slit.end_vertex_id
    assert top.vertices[slit.start_vertex_id].source_vertex_ids == top.vertices[slit.end_vertex_id].source_vertex_ids
    walk = facts.chain_facts[slit.chain_id].source_vertex_run
    assert walk == (("v22", "v12", "v11", "v12", "v22") if bent else ("v22", "v12", "v22"))
    banks = facts.patch_chain_facts[slit.id].segment_side_face_ids
    assert len(banks) == len(walk) - 1
    assert None not in banks and all(a != b for a, b in zip(banks, reversed(banks)))
    assert not _enclosed(context, inner, outer)

    assert enclosures(context)[0] == {outer.id: (inner.id,)}
    assert top.loops[inner.id] is inner and inner.patch_chain_ids == uses
    assert top.patch_chains[slit.id] is slit and loop_points(context, inner) == raw
    assert facts.patch_chain_facts[slit.id].segment_side_face_ids == banks
    assert not _enclosed(context, inner, outer)


def test_an_unrelated_touch_of_the_two_contours_still_blocks_enclosure():
    context, outer, inner, _ = _grid(touching=True)
    assert set(loop_points(context, outer)) & set(loop_points(context, inner))
    assert enclosures(context)[0] == {}


@pytest.mark.parametrize("missing", [False, True])
def test_the_same_face_or_a_missing_face_cannot_prove_two_banks(missing):
    context, _, _, slit = _grid()
    facts = context.geometry_facts
    sides = dict(facts.patch_chain_facts)
    first, _ = sides[slit.id].segment_side_face_ids
    sides[slit.id] = replace(sides[slit.id], segment_side_face_ids=(first, None if missing else first))
    broken = replace(context, geometry_facts=replace(facts, patch_chain_facts=sides))
    assert enclosures(broken)[0] == {}


def _facade(tall=False, joined=False):
    points = {f"v{x}{z}": (float(x), 0., float(z)) for x in range(8) for z in range(7)}
    holes = {(2, 2), (4, 2)}
    if tall:
        holes.add((4, 3))
    faces = [(f"v{x}{z}", f"v{x+1}{z}", f"v{x+1}{z+1}", f"v{x}{z+1}")
             for x in range(7) for z in range(6) if (x, z) not in holes]
    seam = ("v32", "v42") if joined else ("v23", "v24")
    context = run_pass_1_relations(run_pass_0(_mesh("facade", points, faces, [seam])))
    return run_pass_3_filters(context, FilterOptions((0., 0., 1.)))


@pytest.mark.parametrize("tall", [False, True])
def test_facade_levels_measure_the_opening_without_the_tip_but_keep_all_uses(tall):
    context = _facade(tall)
    top = context.topology_snapshot
    holes = [l for l in top.loops.values() if projected_winding(context, l) == "NEGATIVE"]
    assert len(holes) == 2
    slit_loop, = [l for l in holes if len(l.patch_chain_ids) == 2]
    assert max(z for x, y, z in loop_points(context, slit_loop)) == 4.
    members = [uid for loop in holes for uid in loop.patch_chain_ids]
    relations, _, groups = inspect_semantics(context, inspect_chain_structure(context))
    assert all(relations[uid].outer_loops and not relations[uid].through_opening for uid in members)
    slit, = [top.patch_chains[uid] for uid, r in relations.items() if r.enclosure_slit]
    edge = context.source_snapshot.marks[0].target_id
    assert slit.id in members and top.chains[slit.chain_id].source_edge_ids == (edge, edge)
    rows = [g for g in groups if g.kind == "OPENING_ROW"]
    if tall:
        assert not rows
    else:
        row, = rows
        assert row.levels == ((2., 3.),)
        assert sorted(row.members) == sorted(members)


def test_two_holes_connected_by_a_seam_are_not_a_single_enclosed_contour():
    context = _facade(joined=True)
    top = context.topology_snapshot
    edge = context.source_snapshot.marks[0].target_id
    first, last = [u for u in top.patch_chains.values() if top.chains[u.chain_id].source_edge_ids == (edge,)]
    assert first.loop_id == last.loop_id and first.chain_id == last.chain_id
    assert first.orientation_sign == -last.orientation_sign
    assert enclosures(context)[0] == {}
