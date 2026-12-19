"""
Layer: tests

Rules:
- Bind all bevels on a closed cube through the real topology and relation passes.
- Check the closed belts against the original patch loops, with and without the bevel roles.
"""

from dataclasses import replace
from itertools import product
from math import cos, pi, sin

import pytest

from scaffold_core.layer_3_relations.belts import Panels
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.loop_outline import projected_winding
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.capped_prism import make_capped_square_prism_all_seams_source
from scaffold_core.tests.fixtures.strip_patches import _mesh


def _cube(omit=None, transform=None, hole=None):
    # Three vertices per original corner, one on each incident support.
    # Bits x,y,z set the signs. Each outward face has its own seam loop.
    points, faces, strips, rails, contacts = {}, {}, [], [], []

    def vertex(corner, axis):
        return f"v{corner}{axis}"

    def edge(a, b):
        return (f"e_{min(a, b)}_{max(a, b)}",)

    for corner in range(8):
        tri = tuple(vertex(corner, i) for i in range(3))
        faces[f"node{corner}"] = tri if corner.bit_count() % 2 else tri[::-1]
        for i, vid in enumerate(tri):
            points[vid] = tuple((1 if corner & (1 << j) else -1) * (1. if j == i else .8) for j in range(3))

    for i in range(3):
        j, k = (i + 1) % 3, (i + 2) % 3
        for side in (0, 1):
            lo = side << i
            hi = lo | (1 << j)
            base = tuple(vertex(c, i) for c in (lo, hi, hi | (1 << k), lo | (1 << k)))
            faces[f"base{i}{side}"] = base if side else base[::-1]
            for other in (0, 1):
                start = lo | (other << j)
                end = start | (1 << k)
                a, b, c, d = vertex(start, i), vertex(start, j), vertex(end, j), vertex(end, i)
                name = f"strip{i}{side}{other}"
                faces[name] = (a, b, c, d) if side == other else (d, c, b, a)
                if name != omit:
                    index = len(strips)
                    strips.append(frozenset((name,)))
                    rails.append(("OPEN", edge(a, d), edge(b, c), edge(a, b), edge(d, c)))
                    contacts.extend(((index, start, edge(a, b)), (index, end, edge(d, c))))

    seams = {tuple(sorted((a, b))) for face in faces.values() for a, b in zip(face, face[1:] + face[:1])}
    if hole:
        outer = faces.pop("base00")
        inner = [f"{hole}{i}" for i in range(4)]
        for i, vid in enumerate(outer):
            x, y, z = points[vid]
            points[inner[i]] = (x, y / 2, z / 2)
            j = (i + 1) % 4
            faces[f"wall{i}"] = (vid, outer[j], inner[j], inner[i])
    if transform:
        points = {key: transform(*value) for key, value in points.items()}
    source = _mesh("bevel_cube", points, faces, sorted(seams))
    context = run_pass_1_relations(run_pass_0(source))
    nodes = tuple(frozenset((f"node{i}",)) for i in range(8))
    binding = bind_bevels(context, strips=tuple(strips), junctions=nodes, rails=tuple(rails), contacts=tuple(contacts))
    return context, binding


def _belts(context, binding):
    return inspect_chain_structure(context, binding).belts


def test_chamfered_cube_has_three_closed_belts_of_supports_and_strips():
    context, binding = _cube()
    topology = context.topology_snapshot
    assert not context.diagnostics.has_blocking
    assert (len(topology.patches), len(binding.strips), len(binding.junctions)) == (26, 12, 8)
    belts = _belts(context, binding)
    strips = {s.patch.id for s in binding.strips}
    assert len(belts) == 3 and all(b.closed and len(b.rows) == 8 for b in belts)
    for rows, _ in belts:
        assert [r.first.patch_id in strips for r in rows] in ([True, False] * 4, [False, True] * 4)
        for a, b in zip(rows, rows[1:] + rows[:1]):
            assert a.end.chain_id == b.start.chain_id and a.end.orientation_sign == -b.start.orientation_sign
            assert (a.first.position_in_loop - a.second.position_in_loop) % 4 == 2
    assert len({u.id for rows, _ in belts for r in rows for u in r[:2]}) == 48


@pytest.mark.parametrize("prefix", ("a", "z"))
def test_equal_size_hole_and_perimeter_do_not_swap_when_the_hole_is_renumbered(prefix):
    context, binding = _cube(hole=prefix)
    top = context.topology_snapshot
    patch, = (p for p in top.patches.values() if "wall0" in p.source_face_ids)
    loops = {r.first.loop_id for b in _belts(context, binding) for r in b.rows if r.first.patch_id == patch.id}
    outer, = loops
    inner, = (top.loops[i] for i in patch.loop_ids if i != outer)
    assert projected_winding(context, top.loops[outer]) == "POSITIVE"
    assert projected_winding(context, inner) == "NEGATIVE"


@pytest.mark.parametrize("i,side,other", product(range(3), (0, 1), (0, 1)))
def test_an_unconfirmed_strip_still_belongs_to_the_belt_its_rims_cross(i, side, other):
    # The cube's rims go straight over every hinge: the panel is a panel of the belt with or without a bevel role.
    context, binding = _cube(omit=f"strip{i}{side}{other}")
    assert len(binding.strips) == 11 and len(_belts(context, binding)) == 3


def test_a_belt_whose_rims_turn_at_the_bevel_needs_the_role_of_its_strips():
    context, binding = _cube()
    relations = context.relation_snapshot
    lattice = replace(relations.line_lattice, node_relations={})
    panels = Panels(context.topology_snapshot, replace(relations, line_lattice=lattice))
    rails = {r.use.chain_id for s in binding.strips for r in s.rail_a + s.rail_b}
    assert not panels.belts()
    assert [(b.closed, len(b.rows)) for b in panels.belts(rails)] == [(True, 8)] * 3


@pytest.mark.parametrize("places, rows", [(((0, 0),), [(False, 8)]), (((0, 1),), [(False, 8)]),
                                          (((0, 0), (2, 1)), [(False, 2), (False, 6)])])
def test_a_belt_stops_at_a_hinge_only_one_rim_crosses(places, rows):
    context, _ = _cube()
    relations = context.relation_snapshot
    mesh = relations.line_lattice
    panels = Panels(context.topology_snapshot, relations)
    use_of = {e.id: e.patch_chain_id for e in relations.patch_chain_directional_evidence}
    belt = panels.belts()[0]
    drop = [{belt.rows[i][rim].id, belt.rows[i + 1][rim].id} for i, rim in places]
    nodes = {k: tuple(r for r in found if {use_of[r.first_run_id], use_of[r.second_run_id]} not in drop)
             for k, found in mesh.node_relations.items()}
    assert sum(map(len, mesh.node_relations.values())) - sum(map(len, nodes.values())) == len(places)
    cut = Panels(context.topology_snapshot, replace(relations, line_lattice=replace(mesh, node_relations=nodes))).belts()
    assert sorted((b.closed, len(b.rows)) for b in cut) == [*rows, (True, 8), (True, 8)]


def test_a_row_that_crosses_a_panel_twice_is_no_belt():
    # Eight kites around two poles: one row passes every kite both ways. Six squares of a box: three rows of four.
    points = {"N": (0., 0., 2.), "S": (0., 0., -2.)}
    points |= {f"r{i}": (cos(i * pi / 4), sin(i * pi / 4), .3 * (-1) ** i) for i in range(8)}
    faces = {f"k{i}": (("N", f"r{i}", f"r{(i + 1) % 8}", f"r{(i + 2) % 8}") if i % 2 == 0 else
                       ("S", f"r{(i + 2) % 8}", f"r{(i + 1) % 8}", f"r{i}")) for i in range(8)}
    kites = _mesh("kites", points, faces, {(a, b) for f in faces.values() for a, b in zip(f, f[1:] + f[:1])})
    for source, count in ((kites, 0), (make_capped_square_prism_all_seams_source(), 3)):
        context = run_pass_1_relations(run_pass_0(source))
        panels = Panels(context.topology_snapshot, context.relation_snapshot)
        assert len(panels.twin) == 4 * len(context.topology_snapshot.patches)
        assert len(panels.belts(context.topology_snapshot.chains.keys())) == count


def test_a_hinge_between_two_panels_wound_alike_has_no_other_side():
    points = {"a": (0., 0., 0.), "b": (1., 0., 0.), "c": (2., 0., 0.), "d": (0., 1., 0.), "e": (1., 1., 0.), "f": (2., 1., 0.)}
    for second, sides in ((("b", "c", "f", "e"), 2), (("e", "f", "c", "b"), 0)):
        context = run_pass_1_relations(run_pass_0(_mesh("pair", points, {"p": ("a", "b", "e", "d"), "q": second}, [("b", "e")])))
        assert len(Panels(context.topology_snapshot, context.relation_snapshot).twin) == sides
