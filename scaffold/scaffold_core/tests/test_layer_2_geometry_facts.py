"""
Layer: tests

Rules:
- Layer 2 geometry fact tests only.
- Tests may import Scaffold Core but must not define production logic.
"""

from __future__ import annotations

from dataclasses import replace
from math import atan, cos, isclose, pi, radians, sin

import pytest

from scaffold_core.core.diagnostics import DiagnosticSeverity
from scaffold_core.ids import (
    BoundaryLoopId,
    ChainId,
    PatchChainId,
    PatchId,
    ShellId,
    SourceEdgeId,
    SourceFaceId,
    SourceMeshId,
    SourceVertexId,
    SurfaceModelId,
    VertexId,
)
from scaffold_core.layer_0_source.snapshot import (
    MeshEdgeRef,
    MeshFaceRef,
    MeshVertexRef,
    SourceMeshSnapshot,
)
from scaffold_core.layer_1_topology.build import build_topology_snapshot
from scaffold_core.layer_1_topology.model import (
    BoundaryLoop,
    BoundaryLoopKind,
    Chain,
    PatchChain,
    Patch,
    Shell,
    SurfaceModel,
    Vertex,
)
from scaffold_core.layer_2_geometry import build
from scaffold_core.layer_2_geometry.build import build_geometry_facts
from scaffold_core.layer_2_geometry.facts import ChainShapeHint
from scaffold_core.layer_2_geometry.measures import polyline_chord_area_vector
from scaffold_core.layer_3_relations.build import build_relation_snapshot
from scaffold_core.tests.fixtures.capped_prism import make_capped_decagon_prism_odd_strips_source
from scaffold_core.tests.fixtures.chain_shape_geometry import (
    make_chain_shape_source_and_topology,
    make_reversed_one_edge_chain_source_and_topology,
)
from scaffold_core.tests.fixtures.chain_shape_surfaces import (
    make_cone_frustum_band_source,
)
from scaffold_core.tests.fixtures.closed_shared_loop import make_closed_shared_boundary_loop_source
from scaffold_core.tests.fixtures.cylinder_tube import (
    make_cylinder_tube_without_caps_with_one_seam_source,
    make_segmented_cylinder_tube_without_caps_with_one_seam_source,
)
from scaffold_core.tests.fixtures.degenerate_geometry import make_degenerate_triangle_source
from scaffold_core.tests.fixtures.l_corridor_tunnel import make_l_corridor_tunnel_seamed_folds_source
from scaffold_core.tests.fixtures.l_shape import make_two_quad_l_source
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.fixtures.run_corner_sheets import make_bow_tie_quad_source, make_flat_l_hexagon_source
from scaffold_core.tests.fixtures.single_patch import make_single_quad_source
from scaffold_core.tests.test_layer_5_runtime import DATA, _load_capture


def test_single_quad_geometry_facts_are_measured() -> None:
    source = make_single_quad_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    patch = facts.patch_facts[PatchId("patch:seed:f0")]
    assert patch.area == 1.0
    assert patch.normal == (0.0, 0.0, 1.0)
    assert patch.centroid == (0.5, 0.5, 0.0)
    chain = facts.chain_facts[ChainId("chain:e0:e1:e2:e3")]
    assert chain.length == 4.0
    assert chain.chord_length == 0.0
    assert chain.chord_direction == (0.0, 0.0, 0.0)
    assert chain.straightness == 0.0
    assert chain.shape_hint is ChainShapeHint.UNKNOWN
    assert chain.source_vertex_run == (
        SourceVertexId("v0"),
        SourceVertexId("v1"),
        SourceVertexId("v2"),
        SourceVertexId("v3"),
        SourceVertexId("v0"),
    )
    assert len(chain.segments) == 4
    assert facts.vertex_facts[VertexId("vertex:v0")].position == (0.0, 0.0, 0.0)


def test_each_face_is_measured_once_for_vertex_and_fan_angles(monkeypatch):
    source = make_two_quad_l_source()
    topology = build_topology_snapshot(source)
    calls = []
    original = build._face_corner_angles

    def record(mesh, face):
        calls.append(face)
        return original(mesh, face)

    monkeypatch.setattr(build, "_face_corner_angles", record)
    facts = build_geometry_facts(source, topology)
    assert sorted(calls) == sorted(source.faces)
    assert sum(f.interior_angle_sum for f in facts.local_face_fan_facts.values()) == pytest.approx(4 * pi)


def test_two_quad_patch_geometry_aggregates_source_faces() -> None:
    source = make_two_quad_l_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    patch = facts.patch_facts[PatchId("patch:seed:f0")]
    assert patch.area == 2.0
    assert patch.normal == (0.0, 0.0, 1.0)
    assert patch.centroid == (1.0, 0.5, 0.0)
    assert patch.area_vector_length == 2.0  # planar: the length of the summed area vectors is the area


def test_patch_area_vector_length_is_the_length_of_the_summed_area_vectors() -> None:
    tube = make_cylinder_tube_without_caps_with_one_seam_source()
    (closed,) = build_geometry_facts(tube, build_topology_snapshot(tube)).patch_facts.values()
    segments = 16
    positions = {}
    for i in range(segments + 1):
        angle = pi * i / segments
        for j, y in enumerate((0.0, 2.0)):
            positions[f"v{i}_{j}"] = (cos(angle), y, sin(angle))
    faces = [(f"v{i}_0", f"v{i}_1", f"v{i + 1}_1", f"v{i + 1}_0") for i in range(segments)]
    half = _mesh("half_cylinder", positions, faces)
    (half_facts,) = build_geometry_facts(half, build_topology_snapshot(half)).patch_facts.values()

    assert closed.area > 1.0 and closed.area_vector_length < 1e-12  # a closed tube: the area vectors cancel
    # A half cylinder (polygon of 16 sides): the chord 2 over the arc length, 2/pi in the limit.
    assert isclose(
        half_facts.area_vector_length / half_facts.area, 2.0 / (segments * 2.0 * sin(pi / (2 * segments))), rel_tol=1e-9
    )
    assert isclose(half_facts.area_vector_length / half_facts.area, 2.0 / pi, rel_tol=0.01)


def test_local_face_fan_geometry_splits_materialized_seam_occurrences() -> None:
    source = make_segmented_cylinder_tube_without_caps_with_one_seam_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    seam_top_fans = tuple(
        fan
        for fan in facts.local_face_fan_facts.values()
        if fan.source_vertex_id == SourceVertexId("v_a_t")
    )
    assert len(seam_top_fans) == 2
    assert {fan.vertex_id for fan in seam_top_fans} == {
        VertexId("vertex:v_a_t:patch_chain:patch:seed:f_ab_top:0"),
        VertexId("vertex:v_a_t:patch_chain:patch:seed:f_ab_top:1"),
    }
    assert all(fan.normal != (0.0, 0.0, 0.0) for fan in seam_top_fans)
    assert {len(fan.source_face_ids) for fan in seam_top_fans} == {1}
    assert all(isclose(fan.interior_angle_sum, pi / 2.0) for fan in seam_top_fans)


def _cells(size, seams=(), hole=None) -> SourceMeshSnapshot:
    """A flat size x size grid of quads, row by row, less one cell; v2_1 stands at x = 2, y = 1."""
    faces = [(f"v{i}_{j}", f"v{i + 1}_{j}", f"v{i + 1}_{j + 1}", f"v{i}_{j + 1}")
             for j in range(size) for i in range(size) if (i, j) != hole]
    return _mesh("cells", {v: (float(v[1]), float(v[3]), 0.0) for face in faces for v in face}, faces, seams)


SLIT = (("v1_0", "v1_1"), ("v1_1", "v1_2"))  # from the rim to a vertex inside
AROUND = (("v2_2", "v3_2"), ("v3_2", "v3_3"), ("v3_3", "v2_3"), ("v2_3", "v2_2"))  # a cell that is a patch of its own


@pytest.mark.parametrize("source, split", [
    pytest.param(_cells(3), {}, id="plain"),
    pytest.param(_cells(3, SLIT), {"v1_0": [("f0",), ("f1",)], "v1_1": [("f0", "f3"), ("f1", "f4")]}, id="slit"),
    pytest.param(_cells(4, AROUND, hole=(1, 1)), {"v2_2": [("f5",), ("f8",)]}, id="touch"),
])
def test_a_fan_names_the_occurrence_of_layer_1(source, split) -> None:
    topology = build_topology_snapshot(source)
    facts = build_geometry_facts(source, topology)
    fans = facts.local_face_fan_facts.values()

    expected = {f"vertex:{v}:patch_chain:patch:seed:f0:{index}": faces
                for v, components in split.items() for index, faces in enumerate(components)}
    assert [v for v in topology.vertices if ":patch_chain:" in v] == list(expected)
    assert {fan.vertex_id: fan.source_face_ids for fan in fans if ":patch_chain:" in fan.vertex_id} == expected
    corners = {(face, fan.source_vertex_id): fan.vertex_id for fan in fans for face in fan.source_face_ids}
    assert corners.keys() == {(f.id, v) for f in source.faces.values() for v in f.vertex_ids}
    assert len(corners) == sum(len(fan.source_face_ids) for fan in fans)

    named = set()
    for use in topology.patch_chains.values():
        faces = facts.patch_chain_facts[use.id].segment_side_face_ids
        segments = facts.chain_facts[use.chain_id].segments
        ends = corners[faces[0], segments[0].start_source_vertex_id], corners[faces[-1], segments[-1].end_source_vertex_id]
        assert ends[::use.orientation_sign] == (use.start_vertex_id, use.end_vertex_id)
        named.update(ends)
    assert len(named & expected.keys()) == (2 if split else 0)  # the run changes its kind at v1_0 and at v2_2


@pytest.mark.parametrize("missing", ["vertex:v1_1:patch_chain:patch:seed:f0:1", "vertex:v2_2"])
def test_a_face_corner_without_its_occurrence_in_the_topology_is_an_error(missing) -> None:
    source = _cells(3, SLIT)
    topology = build_topology_snapshot(source)
    assert missing in topology.vertices
    topology = replace(topology, vertices={v: vertex for v, vertex in topology.vertices.items() if v != missing})
    with pytest.raises(ValueError, match=f"^VERTEX_OCCURRENCE_MISSING {missing}$"):
        build_geometry_facts(source, topology)


def test_degenerate_geometry_emits_degraded_diagnostics() -> None:
    source = make_degenerate_triangle_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    codes = {diagnostic.code for diagnostic in facts.diagnostics}
    assert "GEOMETRY_PATCH_DEGENERATE_AREA" in codes
    assert any(
        segment.length == 0.0
        for chain in facts.chain_facts.values()
        for segment in chain.segments
    )
    assert all(
        diagnostic.severity is DiagnosticSeverity.DEGRADED
        for diagnostic in facts.diagnostics
    )


def test_chain_shape_hints_measure_straightness_and_sawtooth() -> None:
    source, topology = make_chain_shape_source_and_topology()

    facts = build_geometry_facts(source, topology)

    straight = facts.chain_facts[ChainId("chain:straight")]
    assert straight.length == 2.0
    assert straight.chord_length == 2.0
    assert straight.straightness == 1.0
    assert straight.shape_hint is ChainShapeHint.UNKNOWN  # Layer 3 decides a straight Chain (LAT-4)

    sawtooth = facts.chain_facts[ChainId("chain:sawtooth")]
    assert sawtooth.chord_length == 3.0
    assert sawtooth.length > sawtooth.chord_length
    assert isclose(sawtooth.straightness, sawtooth.chord_length / sawtooth.length)
    assert sawtooth.shape_hint is ChainShapeHint.SAWTOOTH_STRAIGHT


def test_closed_chain_segment_geometry_preserves_source_edge_run() -> None:
    source = make_closed_shared_boundary_loop_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    chain = facts.chain_facts[ChainId("chain:e10:e9:e6:e7")]
    assert chain.source_vertex_run == (
        SourceVertexId("v0"),
        SourceVertexId("v1"),
        SourceVertexId("v2"),
        SourceVertexId("v3"),
        SourceVertexId("v0"),
    )
    assert len(chain.segments) == 4
    assert chain.source_vertex_run[0] == chain.source_vertex_run[-1]
    assert isclose(sum(segment.length for segment in chain.segments), chain.length)
    assert all(
        left.end_source_vertex_id == right.start_source_vertex_id
        for left, right in zip(chain.segments, chain.segments[1:])
    )


def test_chain_segment_order_degraded_diagnostic_keeps_deterministic_segments() -> None:
    source, topology = _make_broken_chain_order_source_and_topology()

    facts = build_geometry_facts(source, topology)

    chain = facts.chain_facts[ChainId("chain:broken")]
    assert len(chain.segments) == 2
    assert chain.source_vertex_run == (
        SourceVertexId("v0"),
        SourceVertexId("v1"),
        SourceVertexId("v2"),
        SourceVertexId("v3"),
    )
    assert "GEOMETRY_CHAIN_SEGMENT_ORDER_DEGRADED" in {
        diagnostic.code
        for diagnostic in facts.diagnostics
    }


def test_cube_corner_vertex_angle_defect_is_measured() -> None:
    source = _make_cube_corner_angle_source()
    topology = _topology_with_vertices("cube_corner_angle", (SourceVertexId("v000"),))

    facts = build_geometry_facts(source, topology)

    vertex = facts.vertex_facts[VertexId("vertex:v000")]
    assert isclose(vertex.interior_angle_sum, 1.5 * pi)
    assert not vertex.is_boundary
    assert isclose(vertex.angle_defect, 0.5 * pi)


def test_flat_interior_vertex_angle_defect_is_zero() -> None:
    source = _make_flat_interior_angle_source()
    topology = _topology_with_vertices("flat_interior_angle", (SourceVertexId("v11"),))

    facts = build_geometry_facts(source, topology)

    vertex = facts.vertex_facts[VertexId("vertex:v11")]
    assert isclose(vertex.interior_angle_sum, 2.0 * pi)
    assert not vertex.is_boundary
    assert isclose(vertex.angle_defect, 0.0, abs_tol=1.0e-9)


def test_l_corridor_tunnel_fold_vertex_angle_defects_are_zero() -> None:
    source = make_l_corridor_tunnel_seamed_folds_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    fold_source_vertex_ids = {
        SourceVertexId("g1"),
        SourceVertexId("g2"),
        SourceVertexId("w0"),
        SourceVertexId("w1"),
    }
    fold_vertices = tuple(
        facts.vertex_facts[vertex.id]
        for vertex in topology.vertices.values()
        if any(source_vertex_id in fold_source_vertex_ids for source_vertex_id in vertex.source_vertex_ids)
    )
    assert fold_vertices
    for vertex in fold_vertices:
        assert isclose(vertex.interior_angle_sum, pi)
        assert vertex.is_boundary
        assert isclose(vertex.angle_defect, 0.0, abs_tol=1.0e-9)


def test_a_flat_interior_vertex_has_a_full_turn_and_no_defect() -> None:
    source = _make_flat_interior_angle_source()
    topology = _topology_with_vertices("flat_interior_angle", (SourceVertexId("v11"),))
    facts = build_geometry_facts(source, topology)

    (vertex_id, vertex), = facts.vertex_facts.items()
    assert vertex_id == "vertex:v11"
    assert isclose(vertex.interior_angle_sum, 2.0 * pi)
    assert isclose(vertex.angle_defect, 0.0, abs_tol=1.0e-9)
    assert vertex.is_boundary is False


def test_straight_chain_has_no_chord_deviation() -> None:
    source, topology = make_chain_shape_source_and_topology()

    straight = build_geometry_facts(source, topology).chain_facts[ChainId("chain:straight")]

    assert isclose(straight.chord_deviation, 0.0, abs_tol=1.0e-12)


def test_zigzag_and_ring_chains_measure_their_chord_deviation() -> None:
    source, topology = make_chain_shape_source_and_topology()

    zigzag = build_geometry_facts(source, topology).chain_facts[ChainId("chain:sawtooth")]

    assert isclose(zigzag.chord_deviation, 0.25)

    source = make_cone_frustum_band_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    ring = next(
        chain_fact
        for chain_fact in facts.chain_facts.values()
        if len(chain_fact.segments) == 16 and "e_t" in str(chain_fact.chain_id)
    )
    # A closed ring has no chord: the deviation is measured from its start, the diameter.
    assert isclose(ring.chord_deviation, 2.0, rel_tol=1.0e-6)


def _quarter_arc(count=8, noise=0.0):
    points = []
    for index in range(count + 1):
        angle = 0.5 * pi * index / count
        wobble = noise * (1.0 if index % 2 else -1.0) if 0 < index < count else 0.0
        points.append((cos(angle), sin(angle), wobble))
    return tuple(points)


def test_chord_area_vector_is_the_area_closed_by_the_chord_and_flips_with_the_walk() -> None:
    arc = _quarter_arc()
    area = polyline_chord_area_vector(arc)
    # Eight triangles from the centre less the chord triangle, counter-clockwise about +z.
    expected = 4.0 * sin(pi / 16.0) - 0.5
    assert isclose(area[2], expected, rel_tol=1.0e-12)
    assert isclose(area[0], 0.0, abs_tol=1.0e-12) and isclose(area[1], 0.0, abs_tol=1.0e-12)
    backwards = polyline_chord_area_vector(arc[::-1])
    assert all(isclose(a, -b, abs_tol=1.0e-12) for a, b in zip(area, backwards))
    moved = polyline_chord_area_vector(tuple((x + 100.0, y - 50.0, z + 7.0) for x, y, z in arc))
    assert all(isclose(a, b, abs_tol=1.0e-9) for a, b in zip(area, moved))


@pytest.mark.parametrize("count", (16, 23, 24, 31))
def test_chord_area_vector_is_none_when_the_area_is_zero_within_rounding(count) -> None:
    # A straight polyline, and an S whose two bows cancel exactly, close no area.
    straight = tuple((0.3 * index, 0.1 * index, -0.2 * index) for index in range(count + 1))
    assert polyline_chord_area_vector(straight) is None
    s_curve = tuple((4.0 * index / count, 0.8 * sin(2.0 * pi * index / count), 0.0) for index in range(count + 1))
    assert polyline_chord_area_vector(s_curve) is None
    # Paired positive: the same S with one bow a little deeper has a real net area.
    lopsided = tuple((x, y * (1.1 if y > 0.0 else 1.0), z) for x, y, z in s_curve)
    assert abs(polyline_chord_area_vector(lopsided)[2]) > 0.01


def test_chord_area_vector_of_a_noisy_arc_keeps_its_bow() -> None:
    clean = polyline_chord_area_vector(_quarter_arc(16))
    # Out-of-plane noise of 10% of a segment length moves only the off-plane components.
    noisy = polyline_chord_area_vector(_quarter_arc(16, noise=0.1 * 0.5 * pi / 16))
    assert isclose(noisy[2], clean[2], rel_tol=1.0e-12)
    assert sum(a * b for a, b in zip(clean, noisy)) > 0.9 * sum(a * a for a in clean)


def test_chain_chord_area_vector_is_none_for_a_straight_chain_and_the_ring_area_for_a_ring() -> None:
    source, topology = make_chain_shape_source_and_topology()
    facts = build_geometry_facts(source, topology).chain_facts
    assert facts[ChainId("chain:straight")].chord_area_vector is None

    ring_source = make_cone_frustum_band_source()
    ring = next(
        chain_fact
        for chain_fact in build_geometry_facts(ring_source, build_topology_snapshot(ring_source)).chain_facts.values()
        if len(chain_fact.segments) == 16 and "e_t" in str(chain_fact.chain_id)
    )
    # A closed ring has no chord: the area of the 16-gon itself, of radius 1.
    assert isclose(abs(ring.chord_area_vector[2]), 8.0 * sin(pi / 8.0), rel_tol=1.0e-9)


def test_the_side_faces_are_those_of_each_side_of_one_chain() -> None:
    source = make_capped_decagon_prism_odd_strips_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    rim = ChainId("chain:e_t4:e_t3:e_t2:e_t1:e_t0")
    sides = {
        str(use.patch_id): facts.patch_chain_facts[use.id]
        for use in topology.patch_chains.values()
        if use.chain_id == rim
    }
    side = sides["patch:seed:f0"]
    cap = sides["patch:seed:f_cap_top"]
    assert all(face_id is not None for face_id in side.segment_side_face_ids)
    assert set(cap.segment_side_face_ids) == {SourceFaceId("f_cap_top")}


def test_seam_self_chain_takes_the_side_face_of_each_use() -> None:
    source = make_cylinder_tube_without_caps_with_one_seam_source()
    topology = build_topology_snapshot(source)

    facts = build_geometry_facts(source, topology)

    seam_uses = [use for use in topology.patch_chains.values() if str(use.chain_id) == "chain:e_v0"]
    assert len(seam_uses) == 2
    side_faces = [facts.patch_chain_facts[use.id].segment_side_face_ids for use in seam_uses]
    assert {face_ids[0] for face_ids in side_faces} == {SourceFaceId("f0"), SourceFaceId("f3")}


def test_open_chain_vertex_run_follows_the_chain_from_its_start_vertex() -> None:
    checked = 0
    for path in sorted(DATA.glob("*.json")):
        source = _load_capture(path.name)
        topology = build_topology_snapshot(source)
        facts = build_geometry_facts(source, topology)
        for chain in topology.chains.values():
            start_sources = topology.vertices[chain.start_vertex_id].source_vertex_ids
            end_sources = topology.vertices[chain.end_vertex_id].source_vertex_ids
            if set(start_sources) & set(end_sources):
                continue  # a closed Chain has no end points to follow
            chain_facts = facts.chain_facts[chain.id]
            run = chain_facts.source_vertex_run
            assert run[0] in start_sources, (path.name, chain.id)
            assert run[-1] in end_sources, (path.name, chain.id)
            assert chain_facts.segments[0].start_source_vertex_id == run[0]
            assert chain_facts.segments[-1].end_source_vertex_id == run[-1]
            _assert_chord_follows_segments(chain_facts)
            checked += 1
    assert checked > 200


def test_one_edge_chain_stored_against_its_edge_runs_from_the_chain_start() -> None:
    source, topology = make_reversed_one_edge_chain_source_and_topology()

    chain_facts = build_geometry_facts(source, topology).chain_facts[ChainId("chain:reversed")]

    assert chain_facts.source_vertex_run == (SourceVertexId("v1"), SourceVertexId("v0"))
    (segment,) = chain_facts.segments
    assert (segment.start_source_vertex_id, segment.end_source_vertex_id) == (
        SourceVertexId("v1"),
        SourceVertexId("v0"),
    )
    assert chain_facts.chord_direction[0] < 0.0 and chain_facts.chord_direction[1] < 0.0
    _assert_chord_follows_segments(chain_facts)


def test_reflex_corner_of_an_n_gon_measures_its_full_interior_angle() -> None:
    source = make_flat_l_hexagon_source()
    topology = build_topology_snapshot(source)
    corners = ("a", "b", "d", "e", "f", "g")
    vertex_topology = _topology_with_vertices(
        "flat_l_hexagon",
        tuple(SourceVertexId(name) for name in corners),
    )

    fans = build_geometry_facts(source, topology).local_face_fan_facts.values()
    vertex_facts = build_geometry_facts(source, vertex_topology).vertex_facts

    fan_angle = {str(fan.source_vertex_id): fan.interior_angle_sum for fan in fans}
    assert set(fan_angle) == set(corners)
    for name in corners:
        expected = 1.5 * pi if name == "e" else 0.5 * pi
        assert isclose(fan_angle[name], expected), name
        assert isclose(vertex_facts[VertexId(f"vertex:{name}")].interior_angle_sum, expected), name


@pytest.mark.parametrize("fold", (0.02, 0.5 * pi, 2.0, 2.5))
@pytest.mark.parametrize("push", (-1.0e-6, 0.0, 1.0e-6))
def test_a_fold_of_one_face_leaves_its_two_sides_straight(fold, push) -> None:
    # A 2 x 1 strip, one hexagon, folded across its middle b-e. The plane of the corners b and e is square to the
    # face: a push of one micrometre decides the sign of their winding, and no reading may follow it.
    x, z = 1.0 + cos(fold), sin(fold)
    points = {"a": (0.0, 0.0, 0.0), "b": (1.0, push, 0.0), "c": (x, 0.0, z),
              "d": (x, 1.0, z), "e": (1.0, 1.0 - push, 0.0), "f": (0.0, 1.0, 0.0)}
    angles = dict(zip(points, build._face_corner_angles(_mesh("folded", points, [tuple(points)]), "f0")[0]))
    for name, angle in angles.items():
        assert isclose(angle, pi if name in "be" else 0.5 * pi, abs_tol=1.0e-5), name


def _flap_corners(lean, twist=0.0):
    """A 2 x 4 rectangle whose flap a-b-c, 0.2 m high, is bent about a-c: its corner b turns by 22.6 degrees.
    With d lifted by twist the rectangle is warped, and no diagonal folds the face into two flat parts."""
    points = {"a": (0.0, 0.0, 0.0), "b": (1.0, -0.2 * cos(lean), 0.2 * sin(lean)), "c": (2.0, 0.0, 0.0),
              "d": (2.0, 4.0, twist), "e": (0.0, 4.0, 0.0)}
    source = _mesh("flap", points, [tuple(points)])
    topology = build_topology_snapshot(source)
    geometry = build_geometry_facts(source, topology)
    fans = {str(f.source_vertex_id): f for f in geometry.local_face_fan_facts.values()}
    return fans, build_relation_snapshot(topology, geometry, source).run_corner_relations


def test_a_face_with_one_fold_has_the_angles_of_its_flat_parts() -> None:
    # The lean of b passes 60 degrees, where the reading of a face without a fold jumps to 180.
    half = atan(0.2)
    for lean in (30, 59, 60, 61, 90, 110):
        fans, corners = _flap_corners(radians(lean))
        expected = {"a": 0.5 * pi + half, "b": pi - 2.0 * half, "c": 0.5 * pi + half, "d": 0.5 * pi, "e": 0.5 * pi}
        assert {k: f.interior_angle_sum for k, f in fans.items()} == pytest.approx(expected, abs=1.0e-6), lean
        assert all(f.angle_error_radians < 1.0e-5 for f in fans.values()) and not any(c.uncertain for c in corners)
    for lean in range(0, 120, 5):  # nearly flat, the face bends along several diagonals: it is read, and b is the same
        assert _flap_corners(radians(lean))[0]["b"].interior_angle_sum == pytest.approx(pi - 2.0 * half, abs=1.0e-6)


def test_a_dent_is_no_fold() -> None:
    # The corner b of this house is pushed far in, and only the diagonal a-c leaves two convex sides: a flap folded
    # back over the face would have the same lengths. Flat or bent, b stays reflex.
    for lift in (0.0, 0.3):
        points = {"a": (-1.0, 0.0, 0.0), "b": (0.0, 3.0, lift), "c": (1.0, 0.0, 0.0), "d": (5.0, 4.0, 0.0),
                  "e": (-5.0, 4.0, 0.0)}
        angles = dict(zip(points, build._face_corner_angles(_mesh("house", points, [tuple(points)]), "f0")[0]))
        assert isclose(angles["b"], 2.0 * pi - 2.0 * atan(1.0 / 3.0), abs_tol=0.01)


def test_the_jump_of_a_face_without_a_fold_is_inside_the_error_of_both_sides() -> None:
    # The bisection stops at the two nearest leans, far inside the float32 error.
    turn = 2.0 * atan(0.2)
    low, high = radians(30.0), radians(90.0)
    for _ in range(40):
        middle = 0.5 * (low + high)
        straight = _flap_corners(middle, 1.5)[0]["b"].interior_angle_sum == pi
        low, high = (low, middle) if straight else (middle, high)
    before, after = _flap_corners(low, 1.5)[0]["b"], _flap_corners(high, 1.5)[0]["b"]
    assert isclose(before.interior_angle_sum, pi - turn, abs_tol=1.0e-6) and after.interior_angle_sum == pi
    assert before.angle_error_radians >= turn - 1.0e-6 and after.angle_error_radians >= turn - 1.0e-6
    assert _flap_corners(0.0, 1.5)[0]["b"].angle_error_radians < 1.0e-5
    fans, corners = _flap_corners(0.5 * pi, 1.5)
    assert [(c.kind.value, c.uncertain) for c in corners
            if c.interior_angle_sum == fans["b"].interior_angle_sum] == [("STRAIGHT", True)]


@pytest.mark.parametrize("lift", (0.3, -0.3))
def test_a_warped_reflex_corner_stays_reflex(lift) -> None:
    # The L hexagon with its inner corner lifted: that corner is nearer to the face than to square to it.
    points = {"a": (0.0, 0.0, 0.0), "b": (2.0, 0.0, 0.0), "d": (2.0, 1.0, 0.0),
              "e": (1.0, 1.0, lift), "f": (1.0, 2.0, 0.0), "g": (0.0, 2.0, 0.0)}
    angles = dict(zip(points, build._face_corner_angles(_mesh("warped", points, [tuple(points)]), "f0")[0]))
    assert angles["e"] > 1.4 * pi and all(angle < 0.6 * pi for name, angle in angles.items() if name != "e")


def test_self_crossing_face_keeps_the_plain_corner_angles() -> None:
    # Read by its winding, this quad would get two corners above pi and a
    # corner sum of 4*pi; a simple quad sums to 2*pi, and the plain reading
    # (every corner below pi) is the closer one.
    source = make_bow_tie_quad_source()
    corners = ("a", "b", "c", "d")
    vertex_topology = _topology_with_vertices(
        "bow_tie_quad",
        tuple(SourceVertexId(name) for name in corners),
    )

    vertex_facts = build_geometry_facts(source, vertex_topology).vertex_facts

    angles = [vertex_facts[VertexId(f"vertex:{name}")].interior_angle_sum for name in corners]
    assert all(0.0 < angle < pi for angle in angles)
    assert sum(angles) < 2.0 * pi


def _assert_chord_follows_segments(chain_facts) -> None:
    summed = tuple(sum(segment.vector[axis] for segment in chain_facts.segments) for axis in range(3))
    norm = sum(component * component for component in summed) ** 0.5
    assert isclose(norm, chain_facts.chord_length, rel_tol=1e-9, abs_tol=1e-12)
    if norm > 1e-9:
        for axis in range(3):
            assert isclose(chain_facts.chord_direction[axis], summed[axis] / norm, abs_tol=1e-9)


def _topology_with_vertices(
    suffix: str,
    source_vertex_ids: tuple[SourceVertexId, ...],
) -> SurfaceModel:
    vertices = {
        VertexId(f"vertex:{source_vertex_id}"): Vertex(
            id=VertexId(f"vertex:{source_vertex_id}"),
            source_vertex_ids=(source_vertex_id,),
        )
        for source_vertex_id in source_vertex_ids
    }
    return SurfaceModel(id=SurfaceModelId(f"surface:{suffix}"), vertices=vertices)


def _make_cube_corner_angle_source() -> SourceMeshSnapshot:
    return _source_from_faces(
        "cube_corner_angle",
        {
            "v000": (0.0, 0.0, 0.0),
            "v100": (1.0, 0.0, 0.0),
            "v010": (0.0, 1.0, 0.0),
            "v110": (1.0, 1.0, 0.0),
            "v001": (0.0, 0.0, 1.0),
            "v101": (1.0, 0.0, 1.0),
            "v011": (0.0, 1.0, 1.0),
        },
        {
            "f_bottom": ("v000", "v100", "v110", "v010"),
            "f_front": ("v000", "v001", "v101", "v100"),
            "f_left": ("v000", "v010", "v011", "v001"),
        },
    )


def _make_flat_interior_angle_source() -> SourceMeshSnapshot:
    return _source_from_faces(
        "flat_interior_angle",
        {
            "v00": (-1.0, -1.0, 0.0),
            "v10": (0.0, -1.0, 0.0),
            "v20": (1.0, -1.0, 0.0),
            "v01": (-1.0, 0.0, 0.0),
            "v11": (0.0, 0.0, 0.0),
            "v21": (1.0, 0.0, 0.0),
            "v02": (-1.0, 1.0, 0.0),
            "v12": (0.0, 1.0, 0.0),
            "v22": (1.0, 1.0, 0.0),
        },
        {
            "f_bottom_left": ("v00", "v10", "v11", "v01"),
            "f_bottom_right": ("v10", "v20", "v21", "v11"),
            "f_top_right": ("v11", "v21", "v22", "v12"),
            "f_top_left": ("v01", "v11", "v12", "v02"),
        },
    )


def _source_from_faces(
    mesh_id: str,
    vertex_positions: dict[str, tuple[float, float, float]],
    face_vertex_names: dict[str, tuple[str, ...]],
) -> SourceMeshSnapshot:
    vertices = {
        SourceVertexId(vertex_name): MeshVertexRef(
            SourceVertexId(vertex_name),
            position,
        )
        for vertex_name, position in vertex_positions.items()
    }
    edges: dict[SourceEdgeId, MeshEdgeRef] = {}
    faces: dict[SourceFaceId, MeshFaceRef] = {}
    for face_name, vertex_names in face_vertex_names.items():
        edge_ids: list[SourceEdgeId] = []
        for first_name, second_name in zip(vertex_names, vertex_names[1:] + vertex_names[:1]):
            edge_key = tuple(sorted((first_name, second_name)))
            edge_id = SourceEdgeId(f"edge:{edge_key[0]}:{edge_key[1]}")
            edges.setdefault(
                edge_id,
                MeshEdgeRef(
                    edge_id,
                    (SourceVertexId(edge_key[0]), SourceVertexId(edge_key[1])),
                ),
            )
            edge_ids.append(edge_id)
        source_face_id = SourceFaceId(face_name)
        faces[source_face_id] = MeshFaceRef(
            source_face_id,
            tuple(SourceVertexId(vertex_name) for vertex_name in vertex_names),
            tuple(edge_ids),
        )
    return SourceMeshSnapshot(
        id=SourceMeshId(mesh_id),
        vertices=vertices,
        edges=edges,
        faces=faces,
        selected_face_ids=tuple(faces),
    )


def _make_broken_chain_order_source_and_topology() -> tuple[SourceMeshSnapshot, SurfaceModel]:
    v0 = SourceVertexId("v0")
    v1 = SourceVertexId("v1")
    v2 = SourceVertexId("v2")
    v3 = SourceVertexId("v3")
    e0 = SourceEdgeId("e0")
    e1 = SourceEdgeId("e1")
    f0 = SourceFaceId("f0")
    chain_id = ChainId("chain:broken")
    use_id = PatchChainId("patch_chain:broken")
    vertex_0 = VertexId("vertex:v0")
    vertex_3 = VertexId("vertex:v3")
    patch_id = PatchId("patch:broken")
    shell_id = ShellId("shell:broken")
    loop_id = BoundaryLoopId("loop:broken")

    source = SourceMeshSnapshot(
        id=SourceMeshId("broken_chain_order"),
        vertices={
            v0: MeshVertexRef(v0, (0.0, 0.0, 0.0)),
            v1: MeshVertexRef(v1, (1.0, 0.0, 0.0)),
            v2: MeshVertexRef(v2, (2.0, 0.0, 0.0)),
            v3: MeshVertexRef(v3, (3.0, 0.0, 0.0)),
        },
        edges={
            e0: MeshEdgeRef(e0, (v0, v1)),
            e1: MeshEdgeRef(e1, (v2, v3)),
        },
        faces={
            f0: MeshFaceRef(f0, (v0, v1, v2), (e0, e1, e0)),
        },
    )
    topology = SurfaceModel(
        id=SurfaceModelId("surface:broken"),
        shells={shell_id: Shell(id=shell_id, patch_ids=(patch_id,))},
        patches={patch_id: Patch(id=patch_id, shell_id=shell_id, loop_ids=(loop_id,), source_face_ids=())},
        loops={
            loop_id: BoundaryLoop(
                id=loop_id,
                patch_id=patch_id,
                kind=BoundaryLoopKind.DEGRADED,
                patch_chain_ids=(use_id,),
                loop_index=0,
            )
        },
        chains={
            chain_id: Chain(
                id=chain_id,
                start_vertex_id=vertex_0,
                end_vertex_id=vertex_3,
                source_edge_ids=(e0, e1),
            )
        },
        patch_chains={
            use_id: PatchChain(
                id=use_id,
                chain_id=chain_id,
                patch_id=patch_id,
                loop_id=loop_id,
                orientation_sign=1,
                position_in_loop=0,
            )
        },
        vertices={
            vertex_0: Vertex(id=vertex_0, source_vertex_ids=(v0,)),
            vertex_3: Vertex(id=vertex_3, source_vertex_ids=(v3,)),
        },
    )
    return source, topology
