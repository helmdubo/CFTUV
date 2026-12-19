"""
Layer: tests

Rules:
- Test original occurrences and column order before any join or solve.
- A contact is independent of the evidence for a spine or a rib.
"""

from dataclasses import replace

import pytest

from scaffold_core.pipeline import bevel_binding
from scaffold_core.pipeline.bevel_binding import bevel_chain_roles, bevel_transitions, bind_bevels
from scaffold_core.pipeline.display.chain_relations import chain_relations, patch_chain_roles
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.display.inspection import inspect_semantics
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_bevel_binding import REQUEST, _grid
from scaffold_core.tests.test_bevel_joins import _corner, _cross, _curved_belt


@pytest.mark.parametrize("reverse", [False, True])
def test_staggered_t_splits_only_relate_facing_uses_in_station_order(monkeypatch, reverse):
    ctx, binding = _corner(cuts=("e1", "e16"))
    if reverse:
        binding = bind_bevels(ctx, strips=(frozenset(("f1", "f4", "f7")),), junctions=(), contacts=(),
                              rails=(("OPEN", ("e20", "e13", "e4"), ("e17", "e10", "e0"), ("e21",), ("e6",)),))
    graph = inspect_chain_structure(ctx, binding)
    t, = graph.bevel_transitions
    assert t.strip is binding.strips[0] and t.supported
    assert t.whole_slots == {"RAIL_A", "RAIL_B", "START", "END"}
    backwards = bevel_chain_roles(ctx, binding)[::-1]
    with monkeypatch.context() as patched:
        patched.setattr(bevel_binding, "bevel_chain_roles", lambda *_: backwards)
        assert bevel_transitions(ctx, binding) == (t,)
    assert len(t.stations) == 3
    assert all(a is t.strip.rail_a[i] and b is t.strip.rail_b[i] for i, (a, b) in enumerate(t.stations))
    rows = chain_relations(ctx, graph)
    for side in ("use", "opposite"):
        a, b, c, d = (getattr(r, side).id for r in t.rail_a + t.rail_b)
        assert rows[a].across_bevel == (c,)
        assert rows[b].across_bevel == (c, d)
        assert rows[c].across_bevel == (a, b)
        assert rows[d].across_bevel == (b,)
        assert c not in rows[a].continues


@pytest.mark.parametrize("change", ["truncated", "reordered", "unpaired"])
def test_whole_individual_uses_cannot_establish_a_partial_or_misaligned_rail(change):
    ctx, binding = _corner(cuts=("e1",))
    strip, = binding.strips
    a = strip.rail_a
    if change == "truncated":
        a = a[:1]  # one entire use, but only the first part of a slot
    elif change == "reordered":
        a = a[::-1]
    else:
        a = tuple(replace(s, opposite=None, neighbor=None) for s in a)
    broken = replace(binding, strips=(replace(strip, rail_a=a),))
    graph = inspect_chain_structure(ctx, broken)
    t, = graph.bevel_transitions
    assert t.rail_a and not t.whole("RAIL_A")
    assert not t.stations and not t.supported
    assert not any(r.across_bevel for r in chain_relations(ctx, graph).values())


def test_an_ambiguous_chain_cannot_supply_a_transition():
    ctx, binding = _corner()
    top = ctx.topology_snapshot
    side = binding.strips[0].rail_a[0]
    third = replace(side.opposite, id="extra")
    top = replace(top, patch_chains={**top.patch_chains, third.id: third})
    graph = inspect_chain_structure(ctx, binding)
    changed = replace(ctx, topology_snapshot=top)
    with pytest.raises(ValueError, match="CHAIN_STRUCTURE_TOPOLOGY_MISMATCH"):
        inspect_semantics(changed, graph)
    t, = bevel_transitions(changed, binding)
    assert not t.whole("RAIL_A") and not t.stations


def test_misordered_whole_rail_supports_no_transition():
    ctx, binding = _curved_belt()
    strip = next(s for s in binding.strips if len(s.rail_a) > 1)
    strips = tuple(replace(s, rail_a=s.rail_a[::-1]) if s is strip else s for s in binding.strips)
    graph = inspect_chain_structure(ctx, replace(binding, strips=strips))
    t, = (t for t in graph.bevel_transitions if t.strip.patch.id == strip.patch.id)
    assert not t.supported


def test_partial_contact_stays_visible_without_granting_whole_use_membership():
    ctx = _grid()
    binding = bind_bevels(ctx, **REQUEST)
    strip, = binding.strips
    start, end = binding.contacts
    part = strip.start[:1]
    partial = replace(binding, strips=(replace(strip, start=part),), contacts=(replace(start, sides=part), end))
    graph = inspect_chain_structure(ctx, partial)
    t, = graph.bevel_transitions
    assert not t.whole("START") and t.whole("END")
    assert t.contacts[0].edge_ids == ("e1",)
    rows = chain_relations(ctx, graph)
    assert not rows[part[0].use.id].bevel_contacts and not rows[part[0].opposite.id].bevel_contacts
    assert rows[strip.end[0].use.id].bevel_contacts == (strip.end[0].opposite.id,)


def test_contact_must_reference_the_original_junction_occurrence(monkeypatch):
    ctx, binding = _cross()
    roles = bevel_chain_roles(ctx, binding)
    first = binding.contacts[0].sides[0]
    changed = tuple(replace(r, use=replace(r.use)) if r.use is first.opposite else r for r in roles)
    monkeypatch.setattr(bevel_binding, "bevel_chain_roles", lambda *_: changed)
    t = bevel_transitions(ctx, binding)[0]
    assert not t.whole(binding.contacts[0].end)
    assert t.supported


@pytest.mark.parametrize("fixture,free", [(_cross, 0), (_cube, 1)])
def test_contacts_relate_the_two_sides_and_give_them_no_role(fixture, free):
    ctx, binding = fixture()
    graph = inspect_chain_structure(ctx, binding)
    rows, _, groups = inspect_semantics(ctx, graph)
    roles = patch_chain_roles(ctx.relation_snapshot).pieces  # by the lattice alone, whatever the binding says
    for t in graph.bevel_transitions:
        for r in t.contacts:
            a, b = r.use.id, r.opposite.id
            assert rows[a].bevel_contacts == (b,) and rows[b].bevel_contacts == (a,)
            # The triangle between three bevels of the cube has no right corner, so its side stays free.
            assert (roles[a] + roles[b]).count(None) == free
            if fixture is _cube:
                group, = [g for g in groups if g.kind == "BEVEL_TRANSITION" and a in g.members]
                assert b in group.members
                assert all(v.id in group.members for s in t.rail_a + t.rail_b for v in (s.use, s.opposite))
