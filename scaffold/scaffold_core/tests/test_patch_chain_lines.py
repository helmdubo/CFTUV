"""
Layer: tests

Rules:
- Exercise the same G3 occurrences before and after a caller-supplied cut.
- A measured angle cannot stand in for a missing turn of the two incident spans: a link reads the stored lattice,
  built from the recorded corners (LAT-6a).
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_3_relations import build
from scaffold_core.layer_3_relations.run_corners import turns
from scaffold_core.layer_3_relations.chain_refinement import span_terminal
from scaffold_core.layer_3_relations.scaffold_rails import PatchChainLines, cut_scaffold_rail
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.test_boundary_spines import _panels
from scaffold_core.tests.test_lattice_invariance import lattice_of
from scaffold_core.tests.test_surface_paths import _wall


def _pieces(lines, kept):
    return [piece for section in lines.sections(lines.runs.values(), kept) for piece in cut_scaffold_rail(*section)]


@pytest.mark.parametrize("reverse", (False, True))
def test_a_cut_opens_only_the_requested_transitions_and_twin_stations(reverse):
    ctx = _wall(reverse=reverse)
    structure = inspect_chain_structure(ctx)
    lines = PatchChainLines(ctx.relation_snapshot)
    spans = ctx.relation_snapshot.patch_chain_spans
    steps = [s for s in structure.links if s.status == "CONTINUES"]
    assert len(steps) == 4
    kept = {s.hinge for s in steps}
    paths = {frozenset(u.id for u in p.uses) for p in structure.spines if p.status == "OPEN"}
    full = _pieces(lines, kept)
    assert len(paths) == 2
    assert {frozenset(lines.runs[r].patch_chain_id for r in piece.ordered_member_directional_evidence_ids)
            for piece in full if len(piece.ordered_station_member_ids) > 1} == paths
    for step in steps:
        a, b = span_terminal(spans, step.before.id, -1), span_terminal(spans, step.after.id, 0)
        assert step.goes_on and ctx.relation_snapshot.line_lattice.following[a] == (b, step.hinge)
        twins = {r.id for r in lines.runs.values() if r.parent_chain_id == step.hinge}
        assert len({lines.runs[r].patch_chain_id for r in twins}) == 2
        assert any(set(station) == twins for p in full for station in p.ordered_station_member_ids)
        cut = _pieces(lines, kept - {step.hinge})
        assert {(t,) for t in twins} <= {station for p in cut for station in p.ordered_station_member_ids}
        assert [len(p.ordered_station_member_ids) for p in cut if len(p.ordered_station_member_ids) > 1] == [2, 2]
        assert not any({a, b} <= set(p.ordered_member_directional_evidence_ids) for p in cut)
    assert _pieces(lines, kept) == full
    assert inspect_chain_structure(ctx) == structure


def _corner(rel, before, after):
    spans = rel.patch_chain_spans
    return turns(rel.run_corner_relations)[span_terminal(spans, before.id, -1), span_terminal(spans, after.id, 0)]


def _statuses(graph):
    return {(l.before.id, l.after.id, l.hinge): l.status for l in graph.links}


def test_exact_right_angle_without_its_occurrence_cannot_produce_a_rib():
    """A lost corner record removes what derives from it and only that (LAT-6a): the lattice, rebuilt without
    it, holds no CORNER of its two runs and develops nothing through the hinge at its vertex with it. So the
    corner's link and the continuation through that vertex are UNRESOLVED, every other link keeps its status. Negative control: the stored lattice, not rebuilt, keeps every link: a link reads the
    lattice, never the corner records."""
    ctx = _wall()
    rel = ctx.relation_snapshot
    structure = inspect_chain_structure(ctx)
    spine = next(s for s in structure.spines if s.status == "OPEN")
    before = spine.uses[0]
    after, = [u for u in spine.ribs if u.loop_id == before.loop_id and u.start_vertex_id == before.end_vertex_id]
    corner = _corner(rel, before, after)
    changed = replace(rel, run_corner_relations=tuple(c for c in rel.run_corner_relations if c is not corner))
    assert _statuses(inspect_chain_structure(replace(ctx, relation_snapshot=changed))) == _statuses(structure)
    changed = replace(changed, line_lattice=lattice_of(ctx, changed))
    graph = inspect_chain_structure(replace(ctx, relation_snapshot=changed))
    old, new = _statuses(structure), _statuses(graph)
    differ = {key: (old[key], new.get(key)) for key in old if old[key] != new.get(key)}
    assert differ.pop((before.id, after.id, None)) == ("ORTHOGONAL", "UNRESOLVED")
    (key, change), = differ.items()
    assert key[0] == before.id and key[2] is not None and change == ("CONTINUES", "UNRESOLVED")
    lost = {(node, r.first_run_id, r.second_run_id) for node, found in rel.line_lattice.node_relations.items()
            for r in found if r.carries} - {(node, r.first_run_id, r.second_run_id)
                                            for node, found in changed.line_lattice.node_relations.items()
                                            for r in found if r.carries}
    assert lost and all(corner.first_directional_evidence_id in pair[1:] for pair in lost)
    path, = [s for s in graph.spines if before in s.uses]
    assert after not in path.ribs and set(path.uses) < set(spine.uses)


def test_geodesic_comes_from_the_recorded_corner_even_on_a_partial_border(monkeypatch):
    source = _panels("bc")
    ctx = run_pass_1_relations(run_pass_0(source))
    lines = PatchChainLines(ctx.relation_snapshot)
    step, = [s for s in inspect_chain_structure(ctx).links if s.local and s.status == "CONTINUES"
             and s.hinge is None]
    corner = _corner(ctx.relation_snapshot, step.before, step.after)
    spans = ctx.relation_snapshot.patch_chain_spans
    a, b = span_terminal(spans, step.before.id, -1), span_terminal(spans, step.after.id, 0)
    assert any({a, b} == set(p.ordered_member_directional_evidence_ids) for p in _pieces(lines, ()))
    original = build.build_run_corner_relations
    monkeypatch.setattr(build, "build_run_corner_relations",
                        lambda *args: (tuple(c for c in original(*args)[0] if c.id != corner.id), ()))
    changed = run_pass_1_relations(run_pass_0(source))
    graph = inspect_chain_structure(changed)
    remaining = PatchChainLines(changed.relation_snapshot)
    assert {a, b} <= set(remaining.runs)
    assert not any({a, b} <= set(p.ordered_member_directional_evidence_ids) for p in _pieces(remaining, ()))
    link, = [s for s in graph.links if (s.before, s.after) == (step.before, step.after)]
    # The short terminal run is part of a longer bend. Removing its witness
    # also removes the local line claim without changing the border itself.
    assert not link.goes_on and link.before_span is None and link.status == "NOT_TWO_LINES"
    assert any(s.local and s.status == "CONTINUES" and s.hinge for s in graph.links)
