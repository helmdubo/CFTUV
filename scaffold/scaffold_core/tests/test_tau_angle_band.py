"""
Layer: tests

Rules:
- LAT-4 replaced the old thresholds of one concept by one tolerance: tau_angle (0.1 rad, 5.73 deg) for "the
  same direction" and "a right angle", tau_line (15 deg) for "a line". These tests sit inside the band where
  the old thresholds decided otherwise: a turn between 5.13 deg (cos 0.996) and 5.73 deg, an angle between
  78.5 deg (|cos| 0.2) and 84.3 deg, a gentle arc whose chords leave their group's chord by more than 5.13 deg.
  Each fails when its old rule comes back (the LAT-4 review's mutants).
- No production logic here.
"""

from __future__ import annotations

from collections import Counter
from dataclasses import replace
from math import cos, pi, radians, sin, tan

import pytest

from scaffold_core.pipeline.inspection import graph_records
from scaffold_core.ids import PatchChainId, PatchId, SourceVertexId, VertexId
from scaffold_core.layer_0_source.snapshot import MeshVertexRef
from scaffold_core.layer_3_relations.model import (
    EndpointDirectionRelationKind,
    OwnerNormalSource,
    PatchChainEndpointRole,
    PatchChainEndpointSample,
)
from scaffold_core.layer_3_relations.patch_chain_endpoint_relations import build_patch_chain_endpoint_relations
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.l_shape import make_two_quad_folded_source_with_seam_on_shared_edge
from scaffold_core.tests.fixtures.quad_ladders import _mesh


def _fan(name, outline):
    """A planar patch: triangles from the origin to each side of a closed outline."""
    points = {"c": (0., 0., 0.), **{f"p{i}": point for i, point in enumerate(outline)}}
    n = len(outline)
    return _mesh(name, points, [("c", f"p{i}", f"p{(i + 1) % n}") for i in range(n)])


def _relations(source):
    return run_pass_1_relations(run_pass_0(source)).relation_snapshot


@pytest.mark.parametrize("sides,turn,endpoint,corner,families,classes", [
    (64, "5.625 deg", "OPPOSITE_COLLINEAR", "STRAIGHT", 1, 16),  # within tau_angle, beyond the old 5.13 deg
    (60, "6 deg", "OBLIQUE", "OTHER", 60, 30),  # beyond tau_angle
])
def test_a_polygon_turning_by_5_6_degrees_is_straight_at_every_vertex(sides, turn, endpoint, corner, families,
                                                                       classes):
    # A regular polygon of `sides` turns by 360 / sides at each vertex. At 5.625 deg each vertex is a straight
    # continuation: the two rays are opposite within tau_angle, the corner STRAIGHT, one family runs round the
    # patch through in-patch geodesic crossings, and each AlignmentClass holds two neighbouring directions.
    outline = [(cos(2 * pi * i / sides), sin(2 * pi * i / sides), 0.) for i in range(sides)]
    context = run_pass_1_relations(run_pass_0(_fan(f"gon{sides}", outline)))
    relations = context.relation_snapshot
    records = graph_records(context.topology_snapshot, context.geometry_facts, relations)
    assert len(relations.patch_chain_directional_evidence) == sides
    assert Counter(r.direction_relation.value for r in records.patch_chain_endpoint_relations) == {endpoint: sides}
    assert Counter(c.kind.value for c in relations.run_corner_relations) == {corner: sides}
    assert len(relations.connected_direction_families) == families
    assert len(relations.alignment_classes) == classes


def _sample(name, degrees):
    turn = radians(degrees)
    return PatchChainEndpointSample(
        id=f"sample:{name}", vertex_id=VertexId("vertex:band"), directional_evidence_id=f"directional_evidence:{name}",
        patch_chain_id=PatchChainId(f"patch_chain:{name}"), patch_id=PatchId("patch:band"),
        endpoint_role=PatchChainEndpointRole.START, tangent_away_from_vertex=(cos(turn), sin(turn), 0.),
        owner_normal=(0., 0., 1.), owner_normal_source=OwnerNormalSource.PATCH_AGGREGATE_NORMAL, confidence=1.,
    )


@pytest.mark.parametrize("degrees,kind", [
    (5.5, EndpointDirectionRelationKind.SAME_RAY_COLLINEAR),  # the old cos 0.996 read OBLIQUE
    (6., EndpointDirectionRelationKind.OBLIQUE),
    (82., EndpointDirectionRelationKind.OBLIQUE),  # the old |cos| <= 0.2 read ORTHOGONAL
    (86., EndpointDirectionRelationKind.ORTHOGONAL),
    (174.5, EndpointDirectionRelationKind.OPPOSITE_COLLINEAR),  # the old cos -0.996 read OBLIQUE
])
def test_two_rays_at_a_vertex_are_read_by_tau_angle(degrees, kind):
    relation, = build_patch_chain_endpoint_relations((_sample("a", 0.), _sample("b", degrees)))
    assert relation.direction_relation is kind


def _folded(skew_degrees):
    """Two quads folded 90 deg about a seam; the far side of the upper quad leans by skew in its own plane, so the
    side that leaves the seam's end v1 turns by skew from the transported side of the lower quad."""
    source = make_two_quad_folded_source_with_seam_on_shared_edge()
    v4 = SourceVertexId("v4")
    return replace(source, vertices={**source.vertices, v4: MeshVertexRef(v4, (1., -tan(radians(skew_degrees)), 1.))})


@pytest.mark.parametrize("skew,crossings", [(0., 2), (5.5, 2), (6., 1)])
def test_a_side_crosses_a_folded_node_when_it_continues_within_tau_angle(skew, crossings):
    # A node crossing transports the arriving side about the hinge through its node and asks for the leaving side
    # opposite within tau_angle (formerly cos 0.996, 5.13 deg): at 5.5 deg the side at v1 still continues.
    relations = _relations(_folded(skew))
    found = [record for family in relations.connected_direction_families for record in family.crossing_records
             if record.kind == "SCAFFOLD_NODE" and record.first_patch_id != record.second_patch_id]
    assert len(found) == crossings


@pytest.mark.parametrize("chords,step,runs", [(8, 1.5, [8, 1]), (12, 1.5, [1] * 13), (3, 5.5, [3, 1])])
def test_a_gentle_arc_is_one_run_and_an_arc_beyond_tau_line_is_one_run_per_chord(chords, step, runs):
    # A circular segment: an arc of chords turning by step each, closed by its chord. Every step lies within
    # tau_angle; the arc is a line while no two of its chords are more than tau_line apart (DD-48): 8 chords
    # of 1.5 deg span 10.5 deg and form one run (the old rule, a chord 5.13 deg off the group's chord, made 8
    # runs); 12 span 16.5 deg, a gradual bend, and each chord is its own run; 3 chords of 5.5 deg span 11 deg
    # and form one run (the old step, cos 0.996, cut each).
    outline = [(4. * cos(radians(step * k)), 4. * sin(radians(step * k)), 0.) for k in range(chords + 1)]
    relations = _relations(_fan(f"arc{chords}", outline))
    assert sorted((len(e.segment_indices) for e in relations.patch_chain_directional_evidence),
                  reverse=True) == runs
