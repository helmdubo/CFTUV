"""
Layer: tests

Rules:
- Exercise the original loop and G3 corner occurrences before any solve.
- Keep both transverse curves, including the bridge edges, intact.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_3_relations.model import PatchChainShapeKind, RunCornerKind
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.pipeline.patch_traits import patch_traits
from scaffold_core.tests.fixtures.strip_patches import make_flat_strip_with_flaps_source


_PATCH = "patch:seed:f0_0"


def _context(left=-.6, right=-.75, columns=1, bottom=0., *, outline=None, rows=2):
    def pair(s, t):
        if t == 1:
            return left + (6 - left - right) * s, 2. + (.25 if s == .5 else 0.)
        return 6 * s, 2 * t + (bottom * s if t == 0 else 0.)

    source = make_flat_strip_with_flaps_source(outline or pair, columns, rows)
    return run_pass_1_relations(run_pass_0(source))


@pytest.mark.parametrize("columns", [1, 4])
def test_bridges_share_the_ends_of_one_original_use_even_when_it_bends(columns):
    context = _context(columns=columns)
    graph = inspect_chain_structure(context)
    sides, = [s for s in graph.loops if s.loop.patch_id == _PATCH]
    opposite, before, common, after = sides.loop.patch_chain_ids
    row = patch_traits(context, graph)[_PATCH]
    assert set(row["tags"]) == {"PLANAR", "BRIDGED_CORNERS"}
    data = row["evidence"]["BRIDGED_CORNERS"]
    assert data["loop"] == sides.loop.id
    assert (data["common"], data["transverse"], data["opposite"]) == (common, (before, after), opposite)
    assert data["bridge_source_edge_ids"] == ((f"e_c{columns}_1_c{columns}_2",), ("e_c0_1_c0_2",))

    g3 = context.relation_snapshot
    assert set(data["bridge_ids"]) == {b.id for b in g3.run_bridged_corner_relations}
    assert set(data["right_corner_ids"]) == {c.id for c in g3.run_corner_relations
                                              if c.patch_id == _PATCH and c.kind is RunCornerKind.RIGHT}
    curves = {s.patch_chain_id for s in g3.patch_chain_shape_relations if s.kind is PatchChainShapeKind.SURFACE_CURVE}
    assert {before, after} <= curves
    assert (common in curves) == (columns == 4)
    assert [link.status for link in graph.links if link.before.patch_id == _PATCH and link.hinge is None] == [
        "NOT_TWO_LINES"] * 4
    shuffled = replace(g3, run_bridged_corner_relations=g3.run_bridged_corner_relations[::-1],
                       patch_chain_directional_evidence=g3.patch_chain_directional_evidence[::-1])
    assert patch_traits(replace(context, relation_snapshot=shuffled), graph)[_PATCH] == row


@pytest.mark.parametrize("options, count", [
    (dict(right=0.), 1),
    (dict(left=1., right=1.), 3),  # An additional bridge overlaps both turns.
    (dict(bottom=.8), 2),  # Neither remaining contact is RIGHT.
    (dict(outline=lambda s, t: (6*s + (.65 if s == t else 0.), 2*t)), 2),  # Diagonally opposite corners.
    (dict(rows=3, outline=lambda s, t: (6*s + (.65 if s and t in (0, 1) else 0.), 3*t)), 2),  # Same use.
])
def test_bridge_count_alone_cannot_identify_the_pair(options, count):
    context = _context(**options)
    assert len(context.relation_snapshot.run_bridged_corner_relations) == count
    assert "BRIDGED_CORNERS" not in patch_traits(context, inspect_chain_structure(context))[_PATCH]["tags"]


def test_missing_ambiguous_or_foreign_evidence_cannot_complete_the_pair():
    context = _context()
    graph = inspect_chain_structure(context)
    g3 = context.relation_snapshot
    first, second = g3.run_bridged_corner_relations
    runs = g3.patch_chain_directional_evidence
    bridge, = [e for e in runs if e.id == first.bridge_directional_evidence_id]
    corners = g3.run_corner_relations
    right = next(c for c in corners if c.patch_id == _PATCH and c.kind is RunCornerKind.RIGHT)
    other = next(c for c in corners if c.id == first.arriving_corner_id)

    def reject(**changes):
        broken = replace(context, relation_snapshot=replace(g3, **changes))
        assert "BRIDGED_CORNERS" not in patch_traits(broken, graph)[_PATCH]["tags"]

    for corner in (right, other):
        reject(run_corner_relations=tuple(c for c in corners if c != corner))
        reject(run_corner_relations=corners + (replace(corner, id="extra"),))
        reject(run_corner_relations=tuple(replace(c, first_endpoint_role=c.second_endpoint_role)
                                          if c == corner else c for c in corners))
    for change in (dict(loop_id="foreign"), dict(patch_id="foreign"), dict(source_edge_ids=("foreign",))):
        reject(patch_chain_directional_evidence=tuple(replace(e, **change) if e == bridge else e for e in runs))
    reject(run_bridged_corner_relations=(replace(first, arriving_corner_id=second.arriving_corner_id), second))
    reject(run_bridged_corner_relations=(replace(first, patch_id="foreign"), second))


def test_bridge_cannot_borrow_an_edge_from_next_run_even_when_the_whole_side_matches():
    context = _context(rows=4)
    graph = inspect_chain_structure(context)
    g3 = context.relation_snapshot
    parts = g3.patch_chain_directional_evidence
    first, second = sorted((p for p in parts if p.patch_id == _PATCH and p.position_in_loop == 3),
                           key=lambda p: p.segment_indices)
    moved = {first.id: first.source_edge_ids + second.source_edge_ids[:1], second.id: second.source_edge_ids[1:]}
    wrong = tuple(replace(p, source_edge_ids=moved.get(p.id, p.source_edge_ids)) for p in parts)
    assert "BRIDGED_CORNERS" in patch_traits(context, graph)[_PATCH]["tags"]
    altered = replace(context, relation_snapshot=replace(g3, patch_chain_directional_evidence=wrong))
    assert "BRIDGED_CORNERS" not in patch_traits(altered, graph)[_PATCH]["tags"]
