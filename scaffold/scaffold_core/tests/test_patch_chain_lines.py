"""
Layer: tests

Rules:
- Exercise the same G3 occurrences before and after a caller-supplied cut.
- A measured angle cannot stand in for a missing turn of the two incident spans.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_3_relations import build
from scaffold_core.layer_3_relations.scaffold_rails import PatchChainLines, cut_scaffold_rail
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.test_boundary_spines import _panels
from scaffold_core.tests.test_surface_paths import _wall


def _pieces(lines, kept):
    return [piece for section in lines.sections(lines.runs.values(), kept) for piece in cut_scaffold_rail(*section)]


@pytest.mark.parametrize("reverse", (False, True))
def test_a_cut_opens_only_the_requested_transitions_and_twin_stations(reverse):
    ctx = _wall(reverse=reverse)
    structure = inspect_chain_structure(ctx)
    lines = PatchChainLines(ctx.relation_snapshot)
    steps = [s for s in structure.links if s.semantic_status == "CONTINUES"]
    assert len(steps) == 4
    kept = {s.hinge for s in steps}
    paths = {frozenset(u.id for u in p.uses) for p in structure.spines if p.status == "OPEN"}
    full = _pieces(lines, kept)
    assert len(paths) == 2
    assert {frozenset(lines.runs[r].patch_chain_id for r in piece.ordered_member_directional_evidence_ids)
            for piece in full if len(piece.ordered_station_member_ids) > 1} == paths
    for step in steps:
        a, b = lines.terminal(step.before.id, -1), lines.terminal(step.after.id, 0)
        assert any(x.id == a and y.id == b and c is step.crossing for x, y, c in lines.contacts())
        twins = {r.id for r in lines.runs.values() if r.parent_chain_id == step.hinge}
        assert len({lines.runs[r].patch_chain_id for r in twins}) == 2
        assert any(set(station) == twins for p in full for station in p.ordered_station_member_ids)
        cut = _pieces(lines, kept - {step.hinge})
        assert {(t,) for t in twins} <= {station for p in cut for station in p.ordered_station_member_ids}
        assert [len(p.ordered_station_member_ids) for p in cut if len(p.ordered_station_member_ids) > 1] == [2, 2]
        assert not any({a, b} <= set(p.ordered_member_directional_evidence_ids) for p in cut)
    assert _pieces(lines, kept) == full
    assert inspect_chain_structure(ctx) == structure


def test_exact_right_angle_without_its_occurrence_cannot_produce_a_rib():
    ctx = _wall()
    rel = ctx.relation_snapshot
    lines = PatchChainLines(rel)
    spine = next(s for s in inspect_chain_structure(ctx).spines if s.status == "OPEN")
    before = spine.uses[0]
    after, = [u for u in spine.ribs if u.loop_id == before.loop_id and u.start_vertex_id == before.end_vertex_id]
    corner, = lines.terminal_turns(before, after)
    changed = replace(rel, run_corner_relations=tuple(c for c in lines.corners if c is not corner))
    graph = inspect_chain_structure(replace(ctx, relation_snapshot=changed))
    link, = [l for l in graph.links if l.before is before and l.after is after]
    assert link.status == "ORTHOGONAL" and link.semantic_status == "UNRESOLVED"
    path, = [s for s in graph.spines if before in s.uses]
    assert path.uses == spine.uses and set(path.ribs) == set(spine.ribs) - {after}


def test_geodesic_comes_from_the_recorded_corner_even_on_a_partial_border(monkeypatch):
    source = _panels("bc")
    ctx = run_pass_1_relations(run_pass_0(source))
    lines = PatchChainLines(ctx.relation_snapshot)
    step, = [s for s in inspect_chain_structure(ctx).links if s.local and s.semantic_status == "CONTINUES"
             and s.hinge is None]
    corner, = lines.terminal_turns(step.before, step.after)
    a, b = lines.terminal(step.before.id, -1), lines.terminal(step.after.id, 0)
    assert any({a, b} == set(p.ordered_member_directional_evidence_ids) for p in _pieces(lines, ()))
    original = build.build_run_corner_relations
    monkeypatch.setattr(build, "build_run_corner_relations",
                        lambda *args: tuple(c for c in original(*args) if c.id != corner.id))
    changed = run_pass_1_relations(run_pass_0(source))
    graph = inspect_chain_structure(changed)
    remaining = PatchChainLines(changed.relation_snapshot)
    assert {a, b} <= set(remaining.runs)
    assert not any({a, b} <= set(p.ordered_member_directional_evidence_ids) for p in _pieces(remaining, ()))
    link, = [s for s in graph.links if (s.before, s.after) == (step.before, step.after)]
    # The short terminal run is part of a longer bend. Removing its witness
    # also removes the local line claim without changing the border itself.
    assert link.crossing is None and link.before_span is None and link.semantic_status == "NOT_TWO_LINES"
    assert any(s.local and s.semantic_status == "CONTINUES" and s.hinge for s in graph.links)
