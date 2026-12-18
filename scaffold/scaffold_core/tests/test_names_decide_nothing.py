"""
Layer: tests

Rules:
- An id is a label. Renaming every vertex, edge and face of Layer 0 changes no relation, no plan and no pin,
  neither its place nor its UV. The fill of Blender is not run here.
- One mesh is named three times in the same Layer 0 order: the string order of the names is that order, its
  reverse, or the one of Blender, where v10 comes before v9. The last two are compared with the first.
- Records are compared by their place in the source (rows of vertices, edges and faces), never by id. No mark
  excuses a difference here: both meshes have the same coordinates.
- MESHES lists the fields the names still change. The list only shrinks: a new field fails, and so does a listed
  field that no longer changes. Inside a listed field a second choice by a name stays unseen until CUT-1 empties
  the list.
"""

from collections import Counter
from dataclasses import replace
from math import dist

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_0_source.snapshot import MeshEdgeRef, MeshVertexRef
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.structural_identity import build_structural_identity
from scaffold_core.tests.fixtures import (
    capped_prism, lattice_meshes, non_manifold, perforated_wall, strip_patches,
)
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.test_bevel_belt_loops import _cube
from scaffold_core.tests.test_lattice_invariance import (
    plan_signature, premise, relation_signature, unmarked_differences,
)
from scaffold_core.tests.test_layer_5_runtime import DATA
from scaffold_core.tests.test_mixed_bevels import _infer, _split
from scaffold_core.user_filters.model import FilterOptions


NAMES = {
    "in order": lambda i, count: f"{i:06d}",
    "reversed": lambda i, count: f"{count - 1 - i:06d}",
    "of Blender": lambda i, count: f"{i}",
}


def named(source, how):
    """The same mesh in the same Layer 0 order under other names."""
    def names(rows, letter):
        return {key: letter + NAMES[how](i, len(rows)) for i, key in enumerate(rows)}

    v, e, f = names(source.vertices, "v"), names(source.edges, "e"), names(source.faces, "f")
    every = {**v, **e, **f}
    assert len(every) == len(v) + len(e) + len(f)
    return replace(
        source,
        vertices={v[k]: MeshVertexRef(v[k], ref.position) for k, ref in source.vertices.items()},
        edges={e[k]: MeshEdgeRef(e[k], tuple(v[x] for x in ref.vertex_ids)) for k, ref in source.edges.items()},
        faces={f[k]: replace(ref, id=f[k], vertex_ids=tuple(v[x] for x in ref.vertex_ids),
                             edge_ids=tuple(e[x] for x in ref.edge_ids),
                             triangles=tuple(tuple(v[x] for x in t) for t in ref.triangles))
               for k, ref in source.faces.items()},
        selected_face_ids=tuple(f[k] for k in source.selected_face_ids),
        marks=tuple(replace(mark, target_id=every[mark.target_id]) for mark in source.marks),
    )


def pressed(source, mode):
    """The path of a button without its fill: U, S, or S with the bevels read from the seams."""
    context, binding = run_pass_1_relations(run_pass_0(source)), None
    if mode == "S bevels":
        binding = _infer(context)
        premise(binding.strips and binding.junctions, "the seams give strips and junctions")
        context = replace(context, bound_bevel_roles=binding.feature_roles)
    features = run_pass_2_features(context, FeatureOptions(straighten_strips=mode != "U"))
    plan = plan_quilts(run_pass_3_filters(features, FilterOptions(intrinsic=True)), binding)
    return plan.context, plan, solve_quilts(plan, structural_rows=True)[0]


def _places(context):
    """Every id a signature can hold -> what it names, by source rows."""
    source, top = context.source_snapshot, context.topology_snapshot
    row = {key: i for i, key in enumerate(source.vertices, 1)}
    identity = build_structural_identity(source, top, "mesh", row)
    place = {**row, **identity.patches, **identity.chains, **identity.patch_chains}
    place.update({key: tuple(row[v] for v in vertex.source_vertex_ids) for key, vertex in top.vertices.items()})
    for run in context.relation_snapshot.patch_chain_directional_evidence:
        place[run.id] = (place[run.patch_chain_id], tuple(sorted(identity.edges[e] for e in run.source_edge_ids)),
                         row[run.start_source_vertex_id], row[run.end_source_vertex_id])
    return place


def by_place(context, signature):
    """A signature with every id replaced by its place. What a signature sorts by id is sorted again."""
    place = _places(context)

    def at(item):
        if isinstance(item, str):
            kind, node, vertex = item.partition(":source:")
            return (kind, place[vertex]) if node else place.get(item, item)
        if isinstance(item, dict):
            return {at(key): at(value) for key, value in item.items()}
        return type(item)(map(at, item)) if isinstance(item, (tuple, frozenset)) else item

    def unordered(items):
        return tuple(sorted(at(items), key=repr))

    again = {
        "supports": lambda value: {at(key): unordered(seed) for key, seed in value.items()},
        "regions": lambda value: tuple((unordered(seed), *rest) for seed, *rest in value),
        "corners": lambda value: tuple((unordered((a, b)), kind) for a, b, kind in value),
        "pairs": lambda value: tuple((at(node), unordered((a, b)), *at(tuple(rest))) for node, a, b, *rest in value),
        **dict.fromkeys(("families", "lines", "rings"), lambda value: tuple(map(unordered, value))),
    }
    return {key: again.get(key, at)(value) for key, value in signature.items()}


def changed_fields(before, after):
    """What the names change: the fields of the relations, and of the plan with the UV of its pins."""
    relations = {field for field, *_ in unmarked_differences(
        *(by_place(built[0], relation_signature(built[0])) for built in (before, after)), None)}
    plans = [by_place(built[0], plan_signature(*built)) for built in (before, after)]
    plan = {field for field in plans[0] if plans[0][field] != plans[1][field]}
    pins, inside = [], []
    for context, _, result in (before, after):
        place = _places(context)
        pins.append({(place[v.patch_id], place[v.vertex_id]): v.uv for v in result.vertices if v.pinned})
        inside.append(Counter((frozenset((place[r.first_run_id], place[r.second_run_id])), r.kind)
                              for patch in context.relation_snapshot.line_lattice.patches for r in patch.relations))
    if inside[0] != inside[1]:  # the relations inside a patch, which relation_signature leaves out
        relations.add("inside")
    if any(dist(uv, pins[1][key]) > UV_ROUNDOFF for key, uv in pins[0].items() if key in pins[1]):
        plan.add("uv")
    return relations, plan


def _bevel_case(name):
    return load_source_snapshot(DATA / f"bevel_cases/{name}.capture.json")


def _fixture(name):
    modules = (capped_prism, lattice_meshes, non_manifold, perforated_wall, strip_patches)
    return next(getattr(module, name) for module in modules if hasattr(module, name))()


def _beveled_cube(_):
    return _split(_cube()[0].source_snapshot, "mixed")


UV_ROUNDOFF = 1.e-6  # metres on the sheet; the order of a sum moves a pin by less
# mesh, button -> the fields of the relations and of the plan the names change today. CUT-1 empties both columns.
MESHES = {
    # Where a closed spine starts; which of equal seams stays open.
    ("a_cube_s1", "U"): (_bevel_case, "spines", "cuts pins seams uv"),
    ("make_capped_hex_prism_uneven_strips_source", "U"): (_fixture, "spines", "cuts pins seams uv"),
    ("make_window_reveal_source", "U"): (_fixture, "nodes pairs spines", "cuts quilts seams uv"),
    ("make_capped_square_prism_all_seams_source", "U"): (_fixture, "spines", "cuts seams uv"),
    ("cube with mixed diagonals", "S bevels"): (_beveled_cube, "spines", "cuts pins seams uv"),
    # Which of equal seams stays open.
    ("make_saddle_source", "U"): (_fixture, "", "cuts pins quilts seams uv"),
    # Where a loop starts, and from it the pins and the rails of a strip.
    ("d_cyl_s2", "U"): (_bevel_case, "defects nodes pairs", "cuts pins quilts seams uv"),
    ("make_arc_band_source", "U"): (_fixture, "nodes pairs", "pins"),
    ("make_perforated_wall_source", "U"): (_fixture, "features nodes pairs", "uv"),
    ("make_ring_sector_between_quads_source", "S"): (_fixture, "features", "uv"),
    ("make_ring_sector_between_quads_with_band_source", "S"): (_fixture, "features", ""),
    # The seed line of a support; the pairs at the edge of three faces.
    ("make_annulus_with_tab_source", "U"): (_fixture, "regions supports", "uv"),
    ("make_cut_annulus_source", "S"): (_fixture, "features regions supports", "uv"),
    ("make_three_quad_non_manifold_source", "U"): (_fixture, "pairs regions", "uv"),
    # Which end of the sheet is its origin.
    ("e_arch_s2_n20", "U"): (_bevel_case, "", "uv"),
    ("make_box_corner_source", "U"): (_fixture, "", "uv"),
    ("make_l_fold_source", "U"): (_fixture, "", "uv"),
}


@pytest.mark.parametrize("name,mode", MESHES)
def test_names_change_nothing_beyond_the_list_of_cut_1(name, mode):
    make, *listed = MESHES[name, mode]
    first, *others = (pressed(named(make(name), how), mode) for how in NAMES)
    changed = [changed_fields(first, other) for other in others]
    assert tuple(set().union(*fields) for fields in zip(*changed)) == tuple(set(fields.split()) for fields in listed)
