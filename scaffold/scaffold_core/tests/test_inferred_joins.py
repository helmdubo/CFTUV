"""
Layer: tests

Rules:
- Compare early refusals against full binding and join decisions.
- An unresolved component keeps the ordinary pipeline and its topology.
"""

from dataclasses import replace
from unittest.mock import patch

import pytest

from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.pipeline import passes
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.tests.fixtures.planning import plan_bevel_joins
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_source
from scaffold_core.tests.test_bevel_joins import _cross
from scaffold_core.user_filters.model import FilterOptions


def _request(binding):
    def sides(strip):
        return tuple(tuple(s.edge_id for s in side) for side in (strip.rail_a, strip.rail_b, strip.start, strip.end))

    contacts = tuple((c.strip_index, c.junction_index, tuple(s.edge_id for s in c.sides)) for c in binding.contacts)
    return dict(strips=tuple(frozenset(s.patch.source_face_ids) for s in binding.strips), contacts=contacts,
                junctions=tuple(frozenset(p.source_face_ids) for p in binding.junctions),
                rails=tuple(("OPEN", *sides(s)) for s in binding.strips))


def test_uncovered_junction_stops_before_geometry_but_four_supported_sides_reuse_topology():
    full, binding = _cross()
    source = full.source_snapshot
    incomplete = replace(binding, strips=binding.strips[:-1], contacts=binding.contacts[:-1])
    with pytest.raises(ValueError, match="BEVEL_JOIN_INCOMPLETE") as expected:
        plan_bevel_joins(full, incomplete)
    with patch.object(passes, "build_geometry_facts", wraps=passes.build_geometry_facts) as geometry:
        first, failures = passes.prepare_inferred_joins(source, [_request(incomplete)])
        assert first is None and list(map(str, failures)) == [str(expected.value)]
        geometry.assert_not_called()

    with patch.object(passes, "build_topology_snapshot", wraps=passes.build_topology_snapshot) as topology:
        first, failures = passes.prepare_inferred_joins(source, [_request(binding)])
        topology.assert_called_once_with(source)
    assert not failures and first.topology_snapshot == full.topology_snapshot
    assert passes.run_pass_1_relations(first).relation_snapshot == full.relation_snapshot


def test_an_uncovered_junction_does_not_mask_a_missing_rail():
    grid = make_quad_grid_source(3, 1)
    source = replace(grid, marks=tuple(SourceMark(SourceMarkKind.SEAM, e) for e in grid.edges))
    request = dict(strips=(frozenset({"f0"}),), junctions=(frozenset({"f1"}),),
                   rails=(("OPEN", ("e0",), ("e2",), ("e1",), ("e3",)),), contacts=((0, 0, ("e1",)),))
    first, failures = passes.prepare_inferred_joins(source, [request])
    assert not failures
    base = passes.run_pass_1_relations(first)
    binding = bind_bevels(base, **request)
    full = passes.run_pass_3_filters(passes.run_pass_2_features(base), FilterOptions((0, 0, 1)))
    with pytest.raises(ValueError, match="BEVEL_JOIN_MISSING_SIDE patch:seed:f0"):
        plan_bevel_joins(full, binding)


def _split():
    return dict(strips=(frozenset(("f0", "f1")),), junctions=(frozenset(("f2",)),),
                rails=(("OPEN", ("e0", "e4"), ("e2", "e6"), ("e3",), ("e5",)),), contacts=((0, 0, ("e5",)),))


def test_virtual_seam_splits_a_strip_without_poisoning_the_clean_retry_or_a_second_component():
    source = make_quad_grid_source(6, 1)
    marks = tuple(SourceMark(SourceMarkKind.SEAM, e) for e in ("e5", "e8", "e11", "e14"))
    clean = replace(source, marks=marks)
    proposed = replace(clean, marks=marks + (SourceMark(SourceMarkKind.USER, "e1"),))
    split = _split()
    other = dict(strips=(frozenset({"f4"}),), junctions=(frozenset({"f5"}),),
                 rails=(("OPEN", ("e13",), ("e15",), ("e11",), ("e14",)),), contacts=((0, 0, ("e14",)),))
    full = passes.run_pass_1_relations(passes.run_pass_0(proposed))
    with pytest.raises(ValueError, match="BEVEL_BIND_PATCH_SPLIT") as expected:
        bind_bevels(full, **split)
    first, failures = passes.prepare_inferred_joins(proposed, [split])
    assert first is None and list(map(str, failures)) == [str(expected.value)]

    first, failures = passes.prepare_inferred_joins(proposed, [split, other])
    assert not failures and first.topology_snapshot == full.topology_snapshot
    retry = passes.run_pass_1_relations(passes.run_pass_0(clean))
    assert not retry.bound_bevel_roles and retry.source_snapshot.marks == marks
    assert len(retry.topology_snapshot.patches) == len(full.topology_snapshot.patches) - 1
    assert retry.relation_snapshot != full.relation_snapshot


def test_a_split_role_cannot_hide_a_blocking_loop_error():
    grid = make_quad_grid_source(4, 1)
    face = grid.faces["f2"]
    reversed_face = replace(face, vertex_ids=face.vertex_ids[:1] + face.vertex_ids[:0:-1],
                            edge_ids=face.edge_ids[::-1])
    source = replace(grid, faces={**grid.faces, "f2": reversed_face},
                     marks=(SourceMark(SourceMarkKind.SEAM, "e1"),))
    first, failures = passes.prepare_inferred_joins(source, [_split()])
    assert not failures and first.diagnostics.has_blocking
    assert first.diagnostics == passes.run_pass_0(source).diagnostics
