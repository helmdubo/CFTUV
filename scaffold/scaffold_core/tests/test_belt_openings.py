"""
Layer: tests

Rules:
- Exercise a chamfered hole through the source, topology and belt passes.
- Preserve every original loop and occurrence. Reject incomplete routes.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_1_topology.model import BoundaryLoopKind
from scaffold_core.layer_3_relations.belts import Panels
from scaffold_core.pipeline.belt_openings import belt_openings
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.chain_relations import enclosures
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.inspection import inspect_pipeline_context
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_bevel_belt_loops import _cube


def _window(omit=None, offset=0., with_binding=False):
    # Turn the cube inside out. Replace two opposite faces with annuli
    # extending outwards from the chamfer. Retain the original bevel marks.
    cube, marks = _cube(omit=omit)
    source = cube.source_snapshot
    points = {v: ref.position for v, ref in source.vertices.items()}
    faces = {f: ref.vertex_ids[::-1] for f, ref in source.faces.items()}
    for panel in ("base00", "base01"):
        inner = faces.pop(panel)
        for v in inner:
            x, y, z = points[v]
            points["z" + v] = (x, y * 3 + offset, z * 3)
        for a, b in zip(inner, inner[1:] + inner[:1]):
            faces["panel" + a] = (a, b, "z" + b, "z" + a)
    seams = [e.vertex_ids for e in source.edges.values()]
    context = run_pass_1_relations(run_pass_0(_mesh("window", points, faces, seams)))

    def edges(sides):
        return tuple(s.edge_id for s in sides)

    binding = bind_bevels(
        context, strips=tuple(frozenset(s.patch.source_face_ids) for s in marks.strips),
        junctions=tuple(frozenset(p.source_face_ids) for p in marks.junctions),
        rails=tuple(("OPEN", edges(s.rail_a), edges(s.rail_b), edges(s.start), edges(s.end))
                    for s in marks.strips),
        contacts=tuple((c.strip_index, c.junction_index, edges(c.sides)) for c in marks.contacts))
    return context, binding if with_binding else inspect_chain_structure(context, binding).openings


def test_partial_outer_geometry_cannot_be_closed_by_an_implicit_chord():
    context, binding = _window(with_binding=True)
    graph = inspect_pipeline_context(context, "structure", binding=binding)["structure"]
    i, = (i for i, item in enumerate(graph["opening_observations"]) if item["status"] == "THROUGH_OPENING")
    item = graph["opening_observations"][i]
    assert {p for p, data in graph["patches"].items() if i in data["reveals"]} == set(item["reveals"])
    assert sum(i in data["openings"] for data in graph["patches"].values()) == 2
    facts = context.geometry_facts
    outer = next(f for f in facts.chain_facts.values() if len(f.segments) == 4)
    for segments in (outer.segments[:-1], outer.segments[::-1]):
        chains = dict(facts.chain_facts)
        chains[outer.chain_id] = replace(outer, segments=segments)
        broken = replace(context, geometry_facts=replace(facts, chain_facts=chains))
        openings = inspect_chain_structure(broken, binding).openings
        assert [o.status for o in openings] == ["NOT_INNER_CONTOUR"] * 3


def test_window_matches_original_panel_uses_by_reveal_even_when_g1_labels_both_outer():
    context, results = _window()
    top = context.topology_snapshot
    assert not context.diagnostics.has_blocking
    opening, = (o for o in results if o.status == "THROUGH_OPENING")
    assert len(results) == 3 and all(not o.reveals and not o.sides for o in results if o is not opening)
    assert all(top.loops[c].kind is BoundaryLoopKind.OUTER for c in opening.centers)
    assert {p.source_face_ids[0] for p in opening.reveals} == {"base10", "base11", "base20", "base21"}
    assert len(opening.sides) == len(opening.reveals) == 4
    for reveal, uses in zip(opening.reveals, opening.sides):
        # Independent oracle: each panel edge must be on the same signed
        # side of the cube as its reveal, on opposite ends of the tunnel.
        axis, sign = map(int, reveal.source_face_ids[0][-2:])
        for use, center in zip(uses, opening.centers):
            assert use is top.patch_chains[use.id] and use.loop_id == center
            segment, = context.geometry_facts.chain_facts[use.chain_id].segments
            assert all((point[axis] > 0) == sign for point in (segment.start_position, segment.end_position))
        assert uses[0].patch_id != uses[1].patch_id


@pytest.mark.parametrize("offset", (2., 9.))
def test_negative_projected_area_is_insufficient_when_loops_cross_or_are_disjoint(offset):
    _, openings = _window(offset=offset)
    assert len(openings) == 3 and not any(o.sides or o.reveals for o in openings)


def test_omitted_strip_proves_no_opening():
    _, openings = _window(omit="strip000")
    assert all(not o.sides and not o.reveals for o in openings)


def test_an_opening_needs_a_strip_between_every_two_reveals_and_two_whole_contours():
    context, binding = _window(with_binding=True)
    top, strips = context.topology_snapshot, {s.patch.id for s in binding.strips}
    panels = Panels(top, context.relation_snapshot)
    belts = panels.belts({u.chain_id for s in binding.strips for u in top.patch_chains.values() if u.patch_id == s.patch.id})
    inner = enclosures(context)[0]
    opening, = (o for o in belt_openings(panels, belts, strips, inner) if o.status == "THROUGH_OPENING")
    crossed = next(r.first.patch_id for r in opening.belt.rows if r.first.patch_id in strips)
    assert all(o.belt is not opening.belt for o in belt_openings(panels, belts, strips - {crossed}, inner))

    # One more side on a contour: the rim no longer faces all of it.
    loop = top.loops[opening.centers[0]]
    longer = replace(loop, patch_chain_ids=(*loop.patch_chain_ids, "one more side"))
    panels.topology = replace(top, loops={**top.loops, loop.id: longer})
    partial, = (o for o in belt_openings(panels, belts, strips, inner) if o.belt is opening.belt)
    assert partial.status == "NO_FACING_CONTOUR" and not partial.reveals
