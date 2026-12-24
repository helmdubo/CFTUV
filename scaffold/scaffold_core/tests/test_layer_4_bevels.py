"""
Layer: tests

Rules:
- Layer 4 bevel strip and bevel junction tests: the bevel cases of
  tests/data/bevel_cases with their Face Strength marks (Rule A) and with
  the marks stripped, the non-bevel captures, synthetic rule edges; the
  frame transfer over a bevel by mark.
- The rule reads marks, incidence, ladders and PatchAdjacency only; nothing
  in Layer 5 reads the records.
- No production logic here.
"""

from __future__ import annotations

import inspect
import json
import random
import re
from dataclasses import replace
from math import cos, radians, sin
from pathlib import Path

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_4_features import bevels as feature_bevels
from scaffold_core.layer_4_features import build as feature_build
from scaffold_core.layer_4_features.model import (
    BevelCornerKind,
    BevelEvidenceSource,
    FeatureInstanceStatus,
    FeatureKind,
    FeatureOptions,
    FeatureSuppressionReason,
)
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.ids import SourceEdgeId, SourceFaceId, SourceVertexId
from scaffold_core.layer_0_source.snapshot import MeshEdgeRef, MeshFaceRef, MeshVertexRef
from scaffold_core.tests.fixtures.bevel_patches import (
    MEDIUM,
    STRONG,
    WEAK,
    _mesh,
    make_corner_bevel_source,
    make_marked_ladder_strip_source,
    make_quad_with_bevel_faces_on_both_readings_rails_source,
    make_single_quad_source,
)

DATA = Path(__file__).with_name("data")
BEVEL_CASES = DATA / "bevel_cases"
CASE_NAMES = sorted(path.name[: -len(".capture.json")] for path in BEVEL_CASES.glob("*.capture.json"))
CAPTURES = sorted(DATA.glob("*.json"))  # meshes without a bevel

# Strips whose direction stays unresolved with the marks on, and why.
USER_MESH_SEGMENTS = 1  # the user's mesh has no segments entry; its bevel is one segment
UNRESOLVED_BY_MARK = {"h_rect_s2_tri": 4}  # triangulated bevel: no quad ladder relation
# Cases with a strip whose section varies along it: without its mark the frame transfer declines it.
VARYING_SECTION = ("b_rect_s2", "c_arch_s2", "d_cyl_s2", "e_arch_s2_n20", "f_rect_inarc", "m_rect_s2_trimain",
                   "u_rounded_wall_noise_top")


def _run(source):
    return run_pass_2_features(run_pass_1_relations(run_pass_0(source)))


def _source(name: str):
    return load_source_snapshot(BEVEL_CASES / f"{name}.capture.json")


def _case(name: str):
    return _run(_source(name)), json.loads((BEVEL_CASES / f"{name}.gt.json").read_text(encoding="utf-8"))


def _unmarked(source, kept=()):
    """The mesh without its marks, but those of the faces kept."""
    return replace(source, faces={
        key: face if key in kept else replace(face, face_strength=None) for key, face in source.faces.items()})


def _truth_by_patch(context, truth) -> dict[str, str]:
    out = {}
    for patch_id, patch in context.topology_snapshot.patches.items():
        classes = {truth["faces"][str(face_id)][0] for face_id in patch.source_face_ids}
        assert len(classes) == 1  # the generator cut one patch per strip run and junction
        out[str(patch_id)] = classes.pop()
    return out


def _ends_met(context, junction) -> set[tuple[str, str]]:
    """(strip patch, "A" or "B") for every end of a strip's chosen reading with an edge on the junction's border."""
    top = context.topology_snapshot
    border = {edge for use in top.patch_chains.values() if use.patch_id == junction.patch_id
              for edge in top.chains[use.chain_id].source_edge_ids}
    ladders = {relation.patch_id: relation for relation in context.relation_snapshot.patch_quad_ladder_relations}
    met = set()
    for patch_id, strip in _accepted(context, FeatureKind.BEVEL_STRIP).items():
        if strip.reading_index is not None:
            reading = ladders[strip.patch_id].readings[strip.reading_index]
            met |= {(patch_id, name) for name, edges in (("A", reading.end_a_source_edge_ids),
                                                         ("B", reading.end_b_source_edge_ids)) if border & set(edges)}
    return met


def _accepted(context, kind: FeatureKind) -> dict[str, object]:
    return {
        str(record.patch_id): record
        for record in context.feature_snapshot.bevels
        if record.kind is kind and record.status is FeatureInstanceStatus.ACCEPTED
    }


def _faces_across(context, face_id, edge_id):
    faces = [
        other
        for patch in context.topology_snapshot.patches.values()
        for other in patch.source_face_ids
        if other != face_id and edge_id in context.source_snapshot.faces[other].edge_ids
    ]
    return faces


def test_the_bevel_cases_are_present() -> None:
    assert len(CASE_NAMES) == 13
    assert CAPTURES and set(VARYING_SECTION) <= set(CASE_NAMES)


# --------------------------------------------------------------------------- Rule A: by mark


@pytest.mark.parametrize("name", CASE_NAMES)
def test_by_mark_strips_and_junctions_are_the_ground_truth_patches(name) -> None:
    context, truth = _case(name)
    by_patch = _truth_by_patch(context, truth)
    strips = _accepted(context, FeatureKind.BEVEL_STRIP)
    junctions = _accepted(context, FeatureKind.BEVEL_JUNCTION)
    assert set(strips) == {patch for patch, kind in by_patch.items() if kind == "STRIP"}
    assert set(junctions) == {patch for patch, kind in by_patch.items() if kind == "JUNCTION"}
    assert len(context.feature_snapshot.bevels) == len(strips) + len(junctions)  # nothing suppressed
    assert all(record.source is BevelEvidenceSource.SOURCE_MARK for record in context.feature_snapshot.bevels)
    unresolved = [record for record in strips.values() if record.reading_index is None]
    assert len(unresolved) == UNRESOLVED_BY_MARK.get(name, 0)
    diagnostics = [d for d in context.feature_snapshot.diagnostics if d.code == feature_bevels.BEVEL_UNRESOLVED_CODE]
    assert sorted(d.entity_ids[0] for d in diagnostics) == sorted(str(record.patch_id) for record in unresolved)
    if name in UNRESOLVED_BY_MARK:
        assert {d.evidence["reason"] for d in diagnostics} == {feature_bevels.UNRESOLVED_NO_LADDER}
        assert not any(
            record.patch_id == relation.patch_id
            for record in unresolved
            for relation in context.relation_snapshot.patch_quad_ladder_relations
        )


@pytest.mark.parametrize("name", CASE_NAMES)
def test_by_mark_the_chosen_reading_runs_across_the_bevel(name) -> None:
    context, truth = _case(name)
    by_patch = _truth_by_patch(context, truth)
    ladders = {str(relation.patch_id): relation for relation in context.relation_snapshot.patch_quad_ladder_relations}
    for patch_id, record in _accepted(context, FeatureKind.BEVEL_STRIP).items():
        if record.reading_index is None:
            continue
        reading = ladders[patch_id].readings[record.reading_index]
        assert record.faces_per_column == reading.faces_per_column == truth.get("segments", USER_MESH_SEGMENTS)
        assert record.is_closed == reading.is_closed
        assert (record.rail_a_patch_chain_ids, record.rail_b_patch_chain_ids) == (
            reading.rail_a_patch_chain_ids, reading.rail_b_patch_chain_ids
        )
        assert (record.end_a_patch_chain_ids, record.end_b_patch_chain_ids) == (
            reading.end_a_patch_chain_ids, reading.end_b_patch_chain_ids
        )
        # Rails border only main surfaces, on both sides.
        assert record.rail_a_neighbour_patch_ids and record.rail_b_neighbour_patch_ids
        for neighbour in record.rail_a_neighbour_patch_ids + record.rail_b_neighbour_patch_ids:
            assert by_patch[str(neighbour)] == "OTHER"
        # Ends border bevel faces, the mesh border or the strip itself.
        for faces, edges in (
            (reading.columns[0], reading.end_a_source_edge_ids),
            (reading.columns[-1], reading.end_b_source_edge_ids),
        ):
            for face_id, edge_id in zip(faces, edges):
                for other in _faces_across(context, face_id, edge_id):
                    assert truth["faces"][str(other)][0] in ("STRIP", "JUNCTION")


def test_by_mark_junctions_list_the_strips_they_join_with_their_ends() -> None:
    context, _truth = _case("a_cube_s1")
    strips = _accepted(context, FeatureKind.BEVEL_STRIP)
    for junction in _accepted(context, FeatureKind.BEVEL_JUNCTION).values():
        assert len(junction.joined_strips) == 3  # a cube corner joins three edge strips
        assert {str(contact.strip_patch_id) for contact in junction.joined_strips} <= set(strips)
    # Every strip end meets exactly one junction.
    ends = [end for junction in _accepted(context, FeatureKind.BEVEL_JUNCTION).values()
            for end in _ends_met(context, junction)]
    assert sorted(ends) == sorted((patch_id, end) for patch_id in strips for end in "AB")


def test_by_mark_the_users_mesh_junctions_join_strips_at_their_ends() -> None:
    context, _truth = _case("u_rounded_wall_noise_top")
    strips = _accepted(context, FeatureKind.BEVEL_STRIP)
    junctions = _accepted(context, FeatureKind.BEVEL_JUNCTION)
    assert (len(strips), len(junctions)) == (9, 6)
    for junction in junctions.values():
        assert junction.joined_strips
        assert {str(contact.strip_patch_id) for contact in junction.joined_strips} == {
            strip for strip, _end in _ends_met(context, junction)}


# --------------------------------------------------------------------------- without a mark or a role


@pytest.mark.parametrize("path", [*CAPTURES, *(BEVEL_CASES / f"{name}.capture.json" for name in CASE_NAMES)],
                         ids=lambda path: path.name.split(".")[0])
def test_a_patch_without_a_mark_or_a_role_has_no_bevel_record(path) -> None:
    """The mesh alone makes no bevel. The frame transfer asks for none and names each strip it declines."""
    features = _run(_unmarked(load_source_snapshot(path))).feature_snapshot
    assert features.bevels == ()
    assert bool(features.diagnostics) is (path.name.split(".")[0] in VARYING_SECTION)
    assert all((d.code, d.severity.value) == ("FRAME_TRANSFER_UNPROVEN", "INFO") for d in features.diagnostics)


def test_a_marked_strip_among_unmarked_patches_is_the_only_record() -> None:
    """Its ends lie on faces without a bevel mark, so its mark picks no reading."""
    source = _source("a_cube_s1")
    strip = run_pass_0(source).topology_snapshot.patches["patch:seed:f10"]
    (record,) = _run(_unmarked(source, kept=strip.source_face_ids)).feature_snapshot.bevels
    assert (record.patch_id, record.kind, record.status, record.source, record.reading_index) == (
        strip.id, FeatureKind.BEVEL_STRIP, FeatureInstanceStatus.ACCEPTED, BevelEvidenceSource.SOURCE_MARK, None)


# --------------------------------------------------------------------------- corner kind


@pytest.mark.parametrize("name", ("a_cube_s1", "a_cube_s3", "g_short", "u_rounded_wall_noise_top"))
def test_corner_kind_of_cube_prism_and_user_strips(name) -> None:
    context, _truth = _case(name)
    kinds = sorted(record.corner_kind.value for record in _accepted(context, FeatureKind.BEVEL_STRIP).values())
    if name == "g_short":
        # The one-quad strip on the very short side: its two rail seams' patch
        # dihedrals disagree (Layer 3 PatchAdjacency).
        assert kinds.count("MIXED") == 1 and kinds.count("CONVEX") == len(kinds) - 1
    else:
        assert set(kinds) == {"CONVEX"}


def test_corner_kind_comes_from_the_rail_seams_dihedral_convex_and_concave() -> None:
    for concave, expected in ((False, BevelCornerKind.CONVEX), (True, BevelCornerKind.CONCAVE)):
        context = _run(make_corner_bevel_source(concave=concave))
        (record,) = context.feature_snapshot.bevels
        assert record.kind is FeatureKind.BEVEL_STRIP and record.status is FeatureInstanceStatus.ACCEPTED
        assert record.reading_index is not None and record.faces_per_column == 1
        assert {record.rail_a_neighbour_patch_ids, record.rail_b_neighbour_patch_ids} == {
            ("patch:seed:f0",), ("patch:seed:f2",)
        }
        assert record.corner_kind is expected
        assert {a.dihedral_kind.value for a in context.relation_snapshot.patch_adjacencies.values()} == {expected.value}


def test_corner_kind_on_a_tube_rim_reads_local_dihedrals() -> None:
    # The patch-wide wall normal cancels. Each local contact is convex.
    context, _truth = _case("d_cyl_s2")
    kinds = sorted(record.corner_kind.value for record in _accepted(context, FeatureKind.BEVEL_STRIP).values())
    assert kinds == ["CONVEX"] * 5


# --------------------------------------------------------------------------- synthetic rule edges


def test_bevel_faces_not_isolated_by_seams_are_suppressed() -> None:
    context = _run(make_corner_bevel_source(seams=False))
    (record,) = context.feature_snapshot.bevels
    assert record.kind is FeatureKind.BEVEL_STRIP
    assert record.status is FeatureInstanceStatus.SUPPRESSED
    assert record.suppression_reason is FeatureSuppressionReason.BEVEL_NOT_ISOLATED
    assert record.reading_index is None


@pytest.mark.parametrize("mark, kind", ((MEDIUM, FeatureKind.BEVEL_STRIP), (WEAK, FeatureKind.BEVEL_JUNCTION)))
def test_bevel_faces_in_one_patch_with_unmarked_faces_are_suppressed(mark, kind) -> None:
    """The first of the two faces of the patch keeps its mark, the second has it or none."""
    records = [_run(make_corner_bevel_source(rows=2, strip_strengths=(mark, other))).feature_snapshot.bevels
               for other in (mark, None)]
    assert [[(r.kind, r.status, r.suppression_reason) for r in found] for found in records] == [
        [(kind, FeatureInstanceStatus.ACCEPTED, None)],
        [(kind, FeatureInstanceStatus.SUPPRESSED, FeatureSuppressionReason.BEVEL_NOT_ISOLATED)]]


def test_strip_and_junction_faces_in_one_patch_are_suppressed() -> None:
    context = _run(make_corner_bevel_source(rows=2, strip_strengths=(MEDIUM, WEAK)))
    (record,) = context.feature_snapshot.bevels
    assert record.status is FeatureInstanceStatus.SUPPRESSED
    assert record.suppression_reason is FeatureSuppressionReason.BEVEL_STRIP_AND_JUNCTION_FACES


def test_all_weak_faces_make_a_junction_by_mark() -> None:
    context = _run(make_corner_bevel_source(rows=2, strip_strengths=(WEAK, WEAK)))
    (record,) = context.feature_snapshot.bevels
    assert record.kind is FeatureKind.BEVEL_JUNCTION and record.status is FeatureInstanceStatus.ACCEPTED
    assert record.joined_strips == ()


def test_a_strong_patch_is_no_bevel_and_the_same_faces_marked_medium_or_weak_are() -> None:
    kinds = {mark: [record.kind for record in _run(make_single_quad_source(mark)).feature_snapshot.bevels]
             for mark in (STRONG, MEDIUM, WEAK)}
    assert kinds == {STRONG: [], MEDIUM: [FeatureKind.BEVEL_STRIP], WEAK: [FeatureKind.BEVEL_JUNCTION]}


def test_a_marked_quad_with_bevel_faces_across_the_rails_of_both_readings_fits_none() -> None:
    # Each reading of q has its ends on bevel faces or the border, but a
    # bevel face across a rail: only the rail clause rejects them.
    context = _run(make_quad_with_bevel_faces_on_both_readings_rails_source())
    record = _accepted(context, FeatureKind.BEVEL_STRIP)["patch:seed:f0"]
    assert record.reading_index is None
    (diagnostic,) = [
        d for d in context.feature_snapshot.diagnostics
        if d.entity_ids == ("patch:seed:f0",) and d.code == feature_bevels.BEVEL_UNRESOLVED_CODE
    ]
    assert diagnostic.evidence["reason"] == feature_bevels.UNRESOLVED_NO_READING_FITS_MARKS
    # A junction across an end of an unresolved strip still joins it.
    for junction_id in ("patch:seed:f1", "patch:seed:f2"):
        (contact,) = _accepted(context, FeatureKind.BEVEL_JUNCTION)[junction_id].joined_strips
        assert contact.strip_patch_id == "patch:seed:f0"


def test_a_marked_strip_with_two_fitting_readings_is_accepted_unresolved() -> None:
    context = _run(make_single_quad_source())
    (record,) = context.feature_snapshot.bevels
    assert record.status is FeatureInstanceStatus.ACCEPTED and record.reading_index is None
    (diagnostic,) = context.feature_snapshot.diagnostics
    assert diagnostic.entity_ids == ("patch:seed:f0",)
    assert diagnostic.evidence["reason"] == feature_bevels.UNRESOLVED_TWO_READINGS_FIT_MARKS
    # Without a chosen reading the strip has no rails, so no form either.
    straight = run_pass_2_features(context, FeatureOptions(straighten_strips=True)).feature_snapshot
    assert straight.bevels == (record,) and straight.forms == ()


@pytest.mark.parametrize("strip, sides, ends, reading, origin", (
    (None, None, None, None, "GEOMETRY"),
    (MEDIUM, STRONG, WEAK, 0, "BEVEL"),
    (MEDIUM, WEAK, STRONG, 1, None),  # the junctions lie at its straight sides: the record reads it the other way
    (WEAK, STRONG, STRONG, None, None),
))
def test_a_transition_over_a_bevel_by_mark_is_the_one_of_its_record(strip, sides, ends, reading, origin) -> None:
    """3 x 3 quads bent a quarter turn across: only the reading along their straight sides carries a frame."""
    bend = [(0., sin(radians(turn)), 1. - cos(radians(turn))) for turn in (30., 60.)]
    source = make_marked_ladder_strip_source([(float(i), 0., 0.) for i in range(4)],
                                             [(float(i), 1., 1.) for i in range(4)], bend)
    marks = {MEDIUM: strip, STRONG: sides, WEAK: ends}
    context = _run(replace(source, faces={
        key: replace(face, face_strength=marks[face.face_strength]) for key, face in source.faces.items()}))
    ladder, = (r for r in context.relation_snapshot.patch_quad_ladder_relations if r.patch_id == "patch:seed:f0")
    records = [b for b in context.feature_snapshot.bevels if b.patch_id == ladder.patch_id]
    assert len(ladder.readings) == 2 and [b.reading_index for b in records] == ([reading] if strip else [])
    instance = records[0].id if records else ladder.id
    assert [(t.patch_id, t.origin, t.instance_id, t.reading) for t in context.feature_snapshot.transitions] == (
        [(ladder.patch_id, origin, instance, ladder.readings[0])] if origin else [])


def _permuted(source, seed: int):
    """The same mesh under shuffled vertex, edge and face ids and order; returns it and new face id -> old."""

    rng = random.Random(seed)

    def renames(keys, prefix):
        order = list(keys)
        rng.shuffle(order)
        return {old: f"{prefix}{index}" for index, old in enumerate(order)}

    vertex_ids = renames(source.vertices, "pv")
    edge_ids = renames(source.edges, "pe")
    face_ids = renames(source.faces, "pf")
    vertices = {SourceVertexId(vertex_ids[k]): MeshVertexRef(SourceVertexId(vertex_ids[k]), v.position) for k, v in source.vertices.items()}
    edges = {
        SourceEdgeId(edge_ids[k]): MeshEdgeRef(SourceEdgeId(edge_ids[k]), tuple(SourceVertexId(vertex_ids[x]) for x in e.vertex_ids))
        for k, e in source.edges.items()
    }
    faces = {
        SourceFaceId(face_ids[k]): MeshFaceRef(
            SourceFaceId(face_ids[k]),
            tuple(SourceVertexId(vertex_ids[x]) for x in f.vertex_ids),
            tuple(SourceEdgeId(edge_ids[x]) for x in f.edge_ids),
            f.face_strength,
        )
        for k, f in source.faces.items()
    }
    shuffled = list(faces.items())
    rng.shuffle(shuffled)
    selected = [SourceFaceId(face_ids[k]) for k in source.selected_face_ids]
    rng.shuffle(selected)
    marks = tuple(replace(mark, target_id=SourceEdgeId(edge_ids[mark.target_id])) for mark in source.marks)
    permuted = replace(
        source,
        vertices=vertices,
        edges=dict(sorted(edges.items(), key=lambda _item: rng.random())),
        faces=dict(shuffled),
        selected_face_ids=tuple(selected),
        marks=marks,
    )
    return permuted, {new: old for old, new in face_ids.items()}


def _signature(context, face_map=None):
    faces_of = {
        patch_id: frozenset((face_map or {}).get(str(face), str(face)) for face in patch.source_face_ids)
        for patch_id, patch in context.topology_snapshot.patches.items()
    }
    out = set()
    for record in context.feature_snapshot.bevels:
        if record.kind is FeatureKind.BEVEL_STRIP:
            extra = (
                record.faces_per_column, record.reading_index is None, record.corner_kind,
                frozenset((frozenset(faces_of[p] for p in record.rail_a_neighbour_patch_ids),
                           frozenset(faces_of[p] for p in record.rail_b_neighbour_patch_ids))),
            )
        else:
            extra = (
                frozenset(faces_of[c.strip_patch_id] for c in record.joined_strips),
            )
        out.add((faces_of[record.patch_id], record.kind, record.status, record.source, extra))
    return out


@pytest.mark.parametrize("name", ("u_rounded_wall_noise_top", "g_short", "a_cube_s3", "b_ring_s1", "h_rect_s2_tri"))
def test_the_bevels_by_mark_do_not_depend_on_ids_or_order(name) -> None:
    source = _source(name)
    expected = _signature(_run(source))
    assert expected
    for seed in range(4):
        permuted, face_map = _permuted(source, seed)
        assert _signature(_run(permuted), face_map) == expected


# --------------------------------------------------------------------------- boundaries


def test_positions_do_not_change_a_bevel_record_except_its_corner_kind() -> None:
    source = _source("u_rounded_wall_noise_top")
    rng = random.Random(7)
    moved = replace(source, vertices={
        key: replace(vertex, position=tuple(c + rng.uniform(-0.3, 0.3) for c in vertex.position))
        for key, vertex in source.vertices.items()
    })
    before, after = (tuple(replace(record, corner_kind=BevelCornerKind.UNDEFINED)
                           for record in _run(snapshot).feature_snapshot.bevels) for snapshot in (source, moved))
    assert before == after and before


def test_bevel_rule_reads_no_geometry_world_axis_or_layer_5() -> None:
    text = inspect.getsource(feature_bevels)
    bevel_part = text[text.index("# ---------------------------------------------------------------- BEVEL rule"):]
    for word in ("geometry", "position", "normal", "length", "chain_facts", "patch_facts", "WORLD", "uv", "island", "layer_5"):
        assert re.search(rf"\b{word}\b", bevel_part) is None, word


# A read of a raw position: an attribute named position or *_position, the
# vertex table of a snapshot, or a Blender coordinate.
POSITION_READS = (r"\.position\b", r"\w+_position\b", r"\.vertices\b", r"\.co\b")


def test_layer_4_reads_no_raw_position_anywhere() -> None:
    """Lengths are Layer 2 facts (G0 DD-03): no module of layer_4_features reads a vertex position."""

    package = Path(feature_build.__file__).parent
    modules = sorted(package.glob("*.py"))
    assert {path.name for path in modules} >= {"build.py", "bevels.py", "model.py"}
    for path in modules:
        text = path.read_text(encoding="utf-8")
        for pattern in POSITION_READS:
            assert re.search(pattern, text) is None, (path.name, pattern)
    # Paired positive: the guard sees a position read where there is one (Layer 2 builds them).
    layer_2 = (package.parent / "layer_2_geometry" / "build.py").read_text(encoding="utf-8")
    assert re.search(POSITION_READS[0], layer_2) and re.search(POSITION_READS[2], layer_2)


def test_marked_strips_without_a_ladder_keep_their_kind_and_corner() -> None:
    context, _truth = _case("h_rect_s2_tri")
    quad, _ = _case("b_rect_s2")
    strips = context.feature_snapshot.bevels
    assert [(b.kind, b.source, b.status, b.reading_index) for b in strips] == [
        (FeatureKind.BEVEL_STRIP, BevelEvidenceSource.SOURCE_MARK, FeatureInstanceStatus.ACCEPTED, None)] * 4
    assert {b.corner_kind.value for b in strips} == {
        b.corner_kind.value for b in quad.feature_snapshot.bevels if b.kind is FeatureKind.BEVEL_STRIP} == {"CONVEX"}
    open_strip, = _run(make_corner_bevel_source(seams=False)).feature_snapshot.bevels
    assert open_strip.suppression_reason.value == "bevel faces not isolated by seams"


# --------------------------------------------------------------------------- contacts and rails


def _contact_order(context, junction_id, strips):
    """The strips met along the junction's boundary loops, in loop order (each use walked its way)."""

    mesh = feature_bevels._BevelMesh(context.topology_snapshot, context.relation_snapshot, context.source_snapshot)
    order = []
    for loop_edges in mesh.loop_edges(junction_id):
        met = []
        for edge_id in loop_edges:
            kind, other = mesh.across(junction_id, edge_id)
            if kind == feature_bevels.ACROSS_PATCH and other in strips and (not met or met[-1] != other):
                met.append(other)
        if len(met) > 1 and met[0] == met[-1]:
            met.pop()
        order.extend(met)
    return order


def test_junction_contacts_follow_the_boundary_loop_and_lie_on_strip_ends() -> None:
    differs_from_ids = False
    for name in ("a_cube_s1", "g_short", "u_rounded_wall_noise_top"):
        context, _truth = _case(name)
        strips = _accepted(context, FeatureKind.BEVEL_STRIP)
        for junction_id, junction in _accepted(context, FeatureKind.BEVEL_JUNCTION).items():
            contacts = [str(contact.strip_patch_id) for contact in junction.joined_strips]
            assert contacts == _contact_order(context, junction_id, strips)
            differs_from_ids |= contacts != sorted(contacts)
            assert set(contacts) == {strip for strip, _end in _ends_met(context, junction)}
    assert differs_from_ids  # loop order is not id order on these meshes


@pytest.mark.parametrize("fin", (None, "rail", "end"))
def test_an_edge_of_several_faces_names_no_neighbour_and_joins_no_strip(fin) -> None:
    """A marked strip between a floor and a wall with a junction at one end; a fin stands on its rail or on its end."""
    points = {"a0": (2., 0., 0.), "a1": (2., 1., 0.), "b0": (.2, 0., 0.), "b1": (.2, 1., 0.), "c0": (0., 0., .2),
              "c1": (0., 1., .2), "d0": (0., 0., 2.), "d1": (0., 1., 2.), "j": (.1, 1.3, 0.), "top": (1., .5, 1.)}
    faces = [("b0", "b1", "a1", "a0"), ("c0", "c1", "b1", "b0"), ("d0", "d1", "c1", "c0"), ("b1", "c1", "j")]
    seams = [("b0", "b1"), ("c0", "c1"), ("b1", "c1")]
    edge = {"rail": ("b0", "b1"), "end": ("b1", "c1")}.get(fin)
    if edge:
        faces.append((*edge, "top"))
    strengths = {0: STRONG, 1: MEDIUM, 2: STRONG, 3: WEAK, 4: STRONG}
    records = {b.kind: b for b in _run(_mesh("fin", points, faces, tuple(seams), strengths)).feature_snapshot.bevels}
    strip, junction = records[FeatureKind.BEVEL_STRIP], records[FeatureKind.BEVEL_JUNCTION]
    assert strip.reading_index is not None
    floor, wall = ("patch:seed:f0",), ("patch:seed:f2",)
    assert {strip.rail_a_neighbour_patch_ids, strip.rail_b_neighbour_patch_ids} == {() if fin == "rail" else floor, wall}
    assert [c.strip_patch_id for c in junction.joined_strips] == ([] if fin == "end" else [strip.patch_id])


@pytest.mark.parametrize("name", ("a_cube_s3", "g_short", "u_rounded_wall_noise_top", "c_arch_s2"))
def test_each_rail_lists_the_patches_across_its_own_edges(name) -> None:
    context, _truth = _case(name)
    ladders = {str(r.patch_id): r for r in context.relation_snapshot.patch_quad_ladder_relations}
    patch_of_face = {face: str(pid) for pid, patch in context.topology_snapshot.patches.items() for face in patch.source_face_ids}
    rails_differ = False
    for patch_id, record in _accepted(context, FeatureKind.BEVEL_STRIP).items():
        if record.reading_index is None:
            continue
        reading = ladders[patch_id].readings[record.reading_index]
        for faces, edges, neighbours in (
            ([column[0] for column in reading.columns], reading.rail_a_source_edge_ids, record.rail_a_neighbour_patch_ids),
            ([column[-1] for column in reading.columns], reading.rail_b_source_edge_ids, record.rail_b_neighbour_patch_ids),
        ):
            across = []
            for face_id, edge_id in zip(faces, edges):
                for other in _faces_across(context, face_id, edge_id):
                    if patch_of_face[other] not in across:
                        across.append(patch_of_face[other])
            assert [str(p) for p in neighbours] == across
        rails_differ |= set(record.rail_a_neighbour_patch_ids) != set(record.rail_b_neighbour_patch_ids)
    assert rails_differ


def test_across_names_only_the_border_and_one_other_patch() -> None:
    mesh = object.__new__(feature_bevels._BevelMesh)  # the incidence alone, no model
    mesh.patch_of_face = {"a": "p", "b": "p", "c": "q", "d": "r"}
    faces = {"border": "a", "patch": "ac", "seam": "ab", "two": "acd", "own_two": "abc"}
    mesh.faces_of_edge = {edge: list(row) for edge, row in faces.items()}
    other = (feature_bevels.ACROSS_OTHER, None)
    assert {edge: mesh.across("p", edge) for edge in faces} == {
        "border": (feature_bevels.ACROSS_BORDER, None), "patch": (feature_bevels.ACROSS_PATCH, "q"),
        "seam": other, "two": other, "own_two": other}
