"""
Layer: tests

Rules:
- The user's word "these edges lie on one straight line" (G0 DD-57): from the attribute of the mesh to the
  LineDirectives of the filter stage. Only the solve reads them (test_straight_lines): no quilt and no seam changes.
- Where a wall stands is read off the heights of the faces here, never from the code under test. Sides are compared by
  the places of their vertices in the mesh as built.
- No production logic here.
"""

from collections import Counter
from dataclasses import replace
from itertools import product
from pathlib import Path
from types import SimpleNamespace

import pytest

import scaffold_core
from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.core.diagnostics import DiagnosticReport
from scaffold_core.ids import SourceEdgeId
from scaffold_core.layer_0_source.blender_io import read_source_mesh_from_blender
from scaffold_core.layer_0_source.marks import SourceMark, SourceMarkKind
from scaffold_core.layer_0_source.snapshot import MeshEdgeRef
from scaffold_core.tests.fixtures.capped_prism import make_capped_decagon_prism_odd_strips_source
from scaffold_core.tests.fixtures.cylinder_tube import make_segmented_cylinder_tube_without_caps_with_one_seam_source
from scaffold_core.tests.fixtures.non_manifold import make_three_quad_non_manifold_source
from scaffold_core.tests.fixtures.perforated_wall import make_perforated_wall_source
from scaffold_core.tests.fixtures.quad_ladders import make_quad_grid_with_inner_seam_source
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_bevel_joins import _orders
from scaffold_core.tests.test_blender_io import _fake_context
from scaffold_core.tests.test_filter_switches import (
    PLACES, UP, _bevelled_room, _filtered, _parapet, _round_room, _thick_room,
)
from scaffold_core.tests.test_lattice_invariance import moved, turned
from scaffold_core.tests.test_layer_4_bevels import _permuted
from scaffold_core.tests.test_layer_5_runtime import DATA
from scaffold_core.tests.test_names_decide_nothing import NAMES, named, pressed
from scaffold_core.user_filters.model import PatchClass

STRAIGHT = SourceMarkKind.STRAIGHT
INNER = "LINE_INNER_EDGE"
LAID = "skeletons", "constraints", "vertices", "skeleton_vertices", "line_outcomes"  # of a solve, where a line is read


# --------------------------------------------------------------------------- from the mesh to the marks


def _scene(mode, values, domain="EDGE", data_type="BOOLEAN"):
    """The fake quad with the attribute. In Edit Mode only the temporary copy of the object holds values, as in Blender."""
    def attributes(data):
        return {"scaffold_straight": SimpleNamespace(
            domain=domain, data_type=data_type, data=[SimpleNamespace(value=v) for v in data])}

    context, held = _fake_context(mode=mode), []
    context.object.data.is_editmode = mode == "EDIT"
    context.object.data.attributes = attributes(() if mode == "EDIT" else values)
    context.object.to_mesh = lambda: held.append(1) or SimpleNamespace(attributes=attributes(values))
    context.object.to_mesh_clear, context.object.copies = held.clear, held
    return context


@pytest.mark.parametrize("strength", [True, False])
@pytest.mark.parametrize("mode", ["OBJECT", "EDIT"])
def test_every_true_value_is_a_mark_in_both_modes(mode, strength):
    plain = read_source_mesh_from_blender(_fake_context(mode=mode))
    assert len(plain.marks) == 2 and STRAIGHT not in {m.kind for m in plain.marks}  # no attribute, no mark
    for values, edges in (((True, False, True, False), ("e0", "e2")), ((False,) * 4, ())):
        context = _scene(mode, values)
        source = read_source_mesh_from_blender(context, include_face_strength=strength)
        assert not context.object.copies  # the temporary mesh is gone
        assert source == replace(plain, marks=(*plain.marks, *(SourceMark(STRAIGHT, e) for e in edges)))


@pytest.mark.parametrize("mode", ["OBJECT", "EDIT"])
@pytest.mark.parametrize("domain, data_type", [("POINT", "BOOLEAN"), ("CORNER", "BOOLEAN"), ("EDGE", "FLOAT"), ("FACE", "INT")])
def test_another_attribute_of_that_name_is_refused(mode, domain, data_type):
    context = _scene(mode, (True,) * 4, domain, data_type)
    with pytest.raises(ValueError, match=f"^LINE_ATTRIBUTE_TAKEN scaffold_straight is {data_type} on {domain}, "):
        read_source_mesh_from_blender(context, include_face_strength=False)


def test_the_temporary_mesh_goes_also_when_its_reading_fails():
    context = _scene("EDIT", (True,) * 4)
    held = context.object.copies
    context.object.to_mesh = lambda: held.append(1) or SimpleNamespace(attributes={})
    with pytest.raises(KeyError):
        read_source_mesh_from_blender(context)
    assert not held


# --------------------------------------------------------------------------- from the marks to the sides


def _word(source, edges=None):
    """The mesh with the word on these edges, without a list on all."""
    edges = source.edges if edges is None else edges
    return replace(source, marks=(*source.marks, *(SourceMark(STRAIGHT, e) for e in edges)))


def _said(context):
    """The uses of the patches with a directive and its edges."""
    return [(context.topology_snapshot.patch_chains[d.patch_chain_id], d.source_edge_ids) for d in context.filter_snapshot.lines]


def _sides(still, context):
    """How often a directive means the side of this face at this edge, both by place."""
    def at(item):
        return frozenset(still.vertices[v].position for v in item.vertex_ids)

    patches = context.topology_snapshot.patches
    return Counter((at(still.edges[e]), at(still.faces[f])) for use, edges in _said(context) for e in edges
                   for f in patches[use.patch_id].source_face_ids if e in still.faces[f].edge_ids)


def _meant(still, walls_only):
    """The faces beside every seam; walls_only: beside a face of one height, a roof or a floor, the upright one."""
    def at(keys):
        return frozenset(still.vertices[v].position for v in keys)

    seams = {m.target_id for m in still.marks if m.kind is SourceMarkKind.SEAM}
    faces = [f for f in still.faces.values() if not walls_only or len({p[2] for p in at(f.vertex_ids)}) > 1]
    return Counter((at(still.edges[e].vertex_ids), at(f.vertex_ids)) for f in faces for e in f.edge_ids if e in seams)


@pytest.mark.parametrize("make, walls, sides", [
    (make_capped_decagon_prism_odd_strips_source, 24, 44),  # curved walls, their roof and floor, two joints of walls
    (_thick_room, 48, 72),
])
def test_the_wall_is_meant_beside_a_roof_and_a_floor_and_both_walls_at_their_joint(make, walls, sides):
    source, seen = make(), 0
    for (degrees, offset), still in product(PLACES, [*_orders(source), _permuted(source, 3)[0]]):
        mesh = _word(moved(still, degrees, offset))
        context, _ = _filtered(mesh, turned(UP, degrees))
        assert _sides(still, context) == _meant(still, True) and _sides(still, context).total() == walls
        # Without an up axis there is no class, and the word still gets through.
        context, _ = _filtered(mesh, None)
        assert not context.filter_snapshot.patch_classes and context.filter_snapshot.diagnostics[0].code == "FILTER_AXIS_AMBIGUOUS"
        assert _sides(still, context) == _meant(still, False) and _sides(still, context).total() == sides
        seen += 1
    assert seen == 12


def test_a_directive_holds_the_marked_edges_alone_in_the_order_of_the_chain():
    source = make_capped_decagon_prism_odd_strips_source()
    context, _ = _filtered(_word(source, ("e_t1", "e_b2", "e_t3", "e_t8")))
    chains = context.topology_snapshot.chains
    assert [(chains[use.chain_id].source_edge_ids, edges) for use, edges in _said(context)] == [
        (("e_b0", "e_b1", "e_b2", "e_b3", "e_b4"), ("e_b2",)),
        (("e_t4", "e_t3", "e_t2", "e_t1", "e_t0"), ("e_t3", "e_t1")),
        (("e_t9", "e_t8", "e_t7", "e_t6", "e_t5"), ("e_t8",)),
    ]


def test_a_wall_beside_a_patch_without_a_class_is_meant_alone():
    source = _parapet(False, 1.)
    joint, = (m.target_id for m in source.marks)
    context, _ = _filtered(_word(source, (joint,)))
    kinds = {c.patch_id: c.patch_class for c in context.filter_snapshot.patch_classes}
    assert sorted(kinds.values()) == [PatchClass.UNRESOLVED, PatchClass.VERTICAL]
    (use, edges), = _said(context)
    assert kinds[use.patch_id] is PatchClass.VERTICAL and edges == (joint,)


@pytest.mark.parametrize("source, edge, uses, walls", [
    (make_segmented_cylinder_tube_without_caps_with_one_seam_source(), "e_top_ab", 1, 1),  # the open edge of a wall
    (make_quad_grid_with_inner_seam_source(), "e0", 1, 0),  # of a floor
    (make_segmented_cylinder_tube_without_caps_with_one_seam_source(), "e_va_top", 2, 2),  # a seam inside one wall
    (make_quad_grid_with_inner_seam_source(), "e1", 1, 0),  # a slit in a floor
    (make_three_quad_non_manifold_source(), "e0", 3, 1),  # one wall and two floors at one edge
], ids=("open wall", "open floor", "seam in one patch", "slit", "three faces"))
def test_any_other_chain_gives_every_use_it_has(source, edge, uses, walls):
    for up in (UP, None):
        context, _ = _filtered(_word(source, (edge,)), up)
        kinds = {c.patch_id: c.patch_class for c in context.filter_snapshot.patch_classes}
        said = _said(context)
        chain, = {use.chain_id for use, _ in said}
        assert [use for use, _ in said] == [u for u in context.topology_snapshot.patch_chains.values() if u.chain_id == chain]
        assert len(said) == uses and all(set(edges) == {edge} for _, edges in said)
        assert sum(kinds.get(use.patch_id) is PatchClass.VERTICAL for use, _ in said) == (walls if up else 0)


@pytest.mark.parametrize("make", [make_capped_decagon_prism_odd_strips_source, _thick_room, _bevelled_room])
def test_the_order_of_the_directives_is_the_order_of_layer_1(make):
    for still in _orders(make()):
        found = []
        for how in NAMES:
            mesh = _word(named(still, how))
            rows = {key: i for i, key in enumerate((*mesh.edges, *mesh.faces))}
            context, _ = _filtered(mesh)
            top = context.topology_snapshot
            places = [list(top.chains).index(use.chain_id) for use, _ in _said(context)]
            assert places == sorted(places) and len(set(places)) > 5
            found.append([(tuple(rows[f] for f in top.patches[use.patch_id].source_face_ids), tuple(rows[e] for e in edges))
                          for use, edges in _said(context)])
        assert len(found) == 3 and found[0] == found[1] == found[2]


def test_an_edge_on_no_chain_is_named_and_the_others_keep_their_directives():
    source = make_capped_decagon_prism_odd_strips_source()
    loose = SourceEdgeId("loose")  # on no face at all
    source = replace(source, edges={**source.edges, loose: MeshEdgeRef(loose, ("t0", "b5"))})
    for up in (UP, None):
        alone = _filtered(_word(source, ("e_t0", "e_t1")), up)[0].filter_snapshot
        assert INNER not in {d.code for d in alone.diagnostics} and len(alone.lines) == (1 if up else 2)
        context, _ = _filtered(_word(source, ("e_v6", "e_t0", "e_v1", "e_t1", loose)), up)
        assert context.filter_snapshot.lines == alone.lines
        for diagnostics in (context.filter_snapshot.diagnostics, context.diagnostics.diagnostics):
            assert [d.entity_ids for d in diagnostics if d.code == INNER] == [("e_v6", "e_v1", loose)]


def test_a_mark_that_says_no_says_nothing():
    source = make_capped_decagon_prism_odd_strips_source()
    marks = tuple(SourceMark(STRAIGHT, e, False) for e in source.edges)
    context, _ = _filtered(replace(source, marks=source.marks + marks))
    assert context.filter_snapshot == _filtered(source)[0].filter_snapshot


# --------------------------------------------------------------------------- who reads the word


def _bare(context):
    """All that the passes and the plan made, without the mark and without the word."""
    filters = context.filter_snapshot
    notes, every = ([d for d in all_ if d.code != INNER] for all_ in (filters.diagnostics, context.diagnostics.diagnostics))
    return replace(context, source_snapshot=replace(context.source_snapshot, marks=()), diagnostics=DiagnosticReport(tuple(every)),
                   filter_snapshot=replace(filters, lines=(), diagnostics=tuple(notes)))


@pytest.mark.parametrize("make, modes", [
    (make_capped_decagon_prism_odd_strips_source, "U"),
    (_thick_room, "U"),
    (lambda: _round_room(3, rows=2), "US"),  # bevels by the mark on the faces
    (_bevelled_room, ("U", "S bevels")),  # bevels read from the seams
    (make_perforated_wall_source, "U"),
    (lambda: load_source_snapshot(DATA / "artist_walls_007.json"), "US"),
], ids=("prism", "thick room", "round room", "bevelled room", "perforated wall", "recorded"))
def test_the_word_on_every_edge_changes_nothing_but_the_lines(make, modes):
    source = make()
    before, after = (_filtered(mesh, None)[0] for mesh in (source, _word(source)))
    assert not before.filter_snapshot.lines and after.filter_snapshot.lines
    assert _bare(after) == _bare(before)
    for mode in modes:
        (_, plan, result), (context, marked, solved) = (pressed(mesh, mode) for mesh in (source, _word(source)))
        assert not plan.context.filter_snapshot.lines and context.filter_snapshot.lines
        assert result.vertices and plan.topology.assembly.islands
        assert replace(marked, context=_bare(context)) == replace(plan, context=_bare(plan.context))
        assert solved.line_outcomes and replace(solved, **{name: getattr(result, name) for name in LAID}) == result


def test_only_the_reader_of_the_mesh_and_the_filter_stage_name_the_mark():
    core = Path(scaffold_core.__file__).parent
    files = {p.relative_to(core).as_posix(): p.read_text(encoding="utf-8") for p in core.rglob("*.py")}
    assert {layer: any(name.startswith(layer) for name in files) for layer in ("layer_1", "layer_2", "layer_3", "layer_4")}
    named_in = {name for name, text in files.items() if "SourceMarkKind.STRAIGHT" in text and not name.startswith("tests/")}
    assert named_in == {"layer_0_source/blender_io.py", "user_filters/build.py"}


@pytest.mark.parametrize("gap", (0., 1e-12))
def test_an_edge_without_length_is_asked_nothing(gap):
    # Two quads side by side. The vertices 2 and 3 on the seam and 7 and 8 inside the right quad lie at one place.
    at = {0: (0, 0), 1: (0, 2), 2: (2, 2), 3: (2, 2 + gap), 4: (2, 0), 5: (4, 2), 6: (4, 0), 7: (3, 1), 8: (3, 1 + gap)}
    points = {f"v{i}": (x, 0, z) for i, (x, z) in at.items()}
    faces = {"left": ("v0", "v4", "v3", "v2", "v1"), "below": ("v4", "v6", "v7", "v8", "v3"), "above": ("v3", "v8", "v7", "v6", "v5")}
    source = _mesh("doubled", points, faces, [("v3", "v4"), ("v2", "v3")])
    none = {"e_v2_v3", "e_v7_v8"}
    context, solved = _filtered(_word(source), UP)
    said = {e for _, edges in _said(context) for e in edges}
    inner, = (d.entity_ids for d in context.filter_snapshot.diagnostics if d.code == INNER)
    assert none < source.edges.keys() == {*said, *inner} | none and none.isdisjoint((*said, *inner))
    # It is the very edge that no run holds, so the solve has an answer for all that is asked.
    held = {e for run in context.relation_snapshot.patch_chain_directional_evidence for e in run.source_edge_ids}
    assert held == said
