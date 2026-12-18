"""
Layer: tests

Rules:
- An id is a label. Renaming every vertex, edge and face of Layer 0 changes no relation, no plan and no UV.
- The adversary keeps the Layer 0 order and turns the string order of all names around, so a choice by the
  order of ids goes the other way.
- Records are compared by their place in the source (rows of vertices, edges and faces), never by id. No mark
  excuses a difference here: both meshes have the same coordinates.
"""

from dataclasses import replace
from functools import cache

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_0_source.snapshot import MeshEdgeRef, MeshVertexRef
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.pipeline.structural_identity import build_structural_identity
from scaffold_core.tests.fixtures import (
    capped_prism, lattice_meshes, non_manifold, perforated_wall, strip_patches,
)
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.test_lattice_invariance import (
    plan_signature, relation_signature, unmarked_differences,
)
from scaffold_core.tests.test_layer_5_runtime import DATA
from scaffold_core.user_filters.model import FilterOptions


def renamed(source):
    """The same mesh in the same Layer 0 order, with all names in reverse string order."""
    def names(rows, letter):
        return {key: f"{letter}_{len(rows) - 1 - i:06d}" for i, key in enumerate(rows)}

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


def pressed(source):
    """The automatic path of the U / S button without its fill."""
    features = run_pass_2_features(run_pass_1_relations(run_pass_0(source)))
    context = run_pass_3_filters(features, FilterOptions(intrinsic=True))
    plan = plan_quilts(context)
    return context, plan, solve_quilts(plan, structural_rows=True)[0]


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


def _bevel_case(name):
    return load_source_snapshot(DATA / f"bevel_cases/{name}.capture.json")


def _fixture(name):
    modules = (capped_prism, lattice_meshes, non_manifold, perforated_wall, strip_patches)
    return next(getattr(module, name) for module in modules if hasattr(module, name))()


CUT_1 = "CUT-1 orders by the source, not by id: "
# mesh -> what the names decide in its relations and in its plan today; None where they decide nothing
MESHES = {
    "a_cube_s1": (_bevel_case, "where a closed spine starts", "which of equal seams stay open"),
    "d_cyl_s2": (_bevel_case, "the start vertex of a closed loop", "which of two equal seams joins a quilt"),
    "e_arch_s2_n20": (_bevel_case, None, None),
    "make_box_corner_source": (_fixture, None, None),
    "make_l_fold_source": (_fixture, None, None),
    "make_window_reveal_source": (_fixture, "where a loop and a closed spine start",
                                  "which of two equal seams closes a cycle"),
    "make_saddle_source": (_fixture, None, "which hinge of four stays open"),
    "make_arc_band_source": (_fixture, "the start vertex of a loop", "the pins of a closed rim"),
    "make_annulus_with_tab_source": (_fixture, "the seed line of a support", None),
    "make_three_quad_non_manifold_source": (_fixture, "the pairs at the edge of three faces", None),
    "make_perforated_wall_source": (_fixture, "the start vertex of a loop, the rails of a window", None),
    "make_capped_square_prism_all_seams_source": (_fixture, None, "which of equal seams stays open"),
    "make_capped_hex_prism_uneven_strips_source": (_fixture, "where a closed spine starts",
                                                   "which of equal seams stays open"),
}


def _cases(column):
    for name, (_, *reasons) in MESHES.items():
        reason = reasons[column]
        expected = [pytest.mark.xfail(strict=True, raises=AssertionError, reason=CUT_1 + reason)] if reason else []
        yield pytest.param(name, marks=expected, id=name)


@cache
def _both(name):
    source = MESHES[name][0](name)
    return pressed(source), pressed(renamed(source))


@pytest.mark.parametrize("name", _cases(0))
def test_names_decide_no_relation(name):
    (before, *_), (after, *_) = _both(name)
    assert not unmarked_differences(by_place(before, relation_signature(before)),
                                    by_place(after, relation_signature(after)), None)


@pytest.mark.parametrize("name", _cases(1))
def test_names_decide_no_cut_no_quilt_and_no_pin(name):
    before, after = (by_place(built[0], plan_signature(*built)) for built in _both(name))
    assert [key for key in before if before[key] != after[key]] == []
