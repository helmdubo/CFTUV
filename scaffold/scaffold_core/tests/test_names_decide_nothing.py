"""
Layer: tests

Rules:
- An id is a label. Renaming every vertex, edge and face of Layer 0 changes no relation, no plan and no pin,
  neither its place nor its UV. The fill of Blender is not run here.
- One mesh is named three times in the same Layer 0 order: the string order of the names is that order, its
  reverse, or the one of Blender, where v10 comes before v9. The last two are compared with the first.
- Records are compared by their place in the source (rows of vertices, edges and faces), never by id. No mark
  excuses a difference here: both meshes have the same coordinates.
- What a name must not choose is a tie: where a loop and a closed spine start, which of equal seams stays open,
  the seed of a support, the rail and the end a sheet starts from, the cycle that witnesses a conflict. Every mesh
  holds such ties; source order decides them (G0 DD-56).
"""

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
from scaffold_core.tests.test_mesh_lines import mesh_lines
from scaffold_core.tests.test_mixed_bevels import _infer, _split
from scaffold_core.tests.test_profile_rails import _ring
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
    plan = plan_quilts(run_pass_3_filters(features, FilterOptions(world_up=(0., 0., 1.))), binding)
    return plan.context, plan, solve_quilts(plan, structural_rows=True)[0]


def _places(context):
    """Every id a signature can hold -> what it names, by source rows."""
    source, top = context.source_snapshot, context.topology_snapshot
    row = {key: i for i, key in enumerate(source.vertices, 1)}
    identity = build_structural_identity(source, top, "mesh", row)
    place = {**row, **identity.patches, **identity.chains, **identity.patch_chains}
    place.update({key: tuple(row[v] for v in vertex.source_vertex_ids) for key, vertex in top.vertices.items()})
    for run in context.relation_snapshot.patch_chain_directional_evidence:
        place[run.id] = (place[run.patch_chain_id], tuple(sorted(tuple(sorted(row[v] for v in source.edges[e].vertex_ids)) for e in run.source_edge_ids)),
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
        "following": lambda value: tuple(sorted(at(value), key=repr)),
        **dict.fromkeys(("corners", "inside"), lambda value: tuple(
            (unordered((a, b)), kind) for a, b, kind in value)),
        "pairs": lambda value: tuple((at(node), unordered((a, b)), *at(tuple(rest))) for node, a, b, *rest in value),
        "lines": lambda value: tuple(map(unordered, value)),
    }
    return {key: again.get(key, at)(value) for key, value in signature.items()}


def _cycles(context, place):
    """The odd cycles of the supports, each as its relations in the order the lattice names them."""
    lattice = context.relation_snapshot.line_lattice
    found = [s.odd_cycle for patch in lattice.patches for s in patch.supports]
    return [[(place[r.first_run_id], place[r.second_run_id], r.kind) for r in cycle.relations] for cycle in found if cycle]


def changed_fields(before, after):
    """What the names change: the fields of the relations, and of the plan with the UV of its pins."""
    relations = {field for field, *_ in unmarked_differences(
        *(by_place(built[0], relation_signature(built[0])) for built in (before, after)), None)}
    plans = [by_place(built[0], plan_signature(*built)) for built in (before, after)]
    plan = {field for field in plans[0] if plans[0][field] != plans[1][field]}
    pins, cycles = [], []
    for context, _, result in (before, after):
        place = _places(context)
        cycles.append(_cycles(context, place))
        pins.append({(place[v.patch_id], place[v.vertex_id]): v.uv for v in result.vertices if v.pinned})
    if cycles[0] != cycles[1]:  # the witness of an odd cycle is the first in source order
        relations.add("cycles")
    if any(dist(uv, pins[1][key]) > UV_ROUNDOFF for key, uv in pins[0].items() if key in pins[1]):
        plan.add("uv")
    return relations, plan


def _bevel_case(name):
    return load_source_snapshot(DATA / f"bevel_cases/{name}.capture.json")


def _fixture(name):
    modules = (capped_prism, lattice_meshes, non_manifold, perforated_wall, strip_patches)
    return next(getattr(module, name) for module in modules if hasattr(module, name))()


def _capture(name):
    return load_source_snapshot(DATA / f"{name}.json")


def _beveled_cube(_):
    return _split(_cube()[0].source_snapshot, "mixed")


UV_ROUNDOFF = 1.e-6  # metres on the sheet; the order of a sum moves a pin by less
# mesh, button -> its maker
MESHES = {
    # Where a closed spine starts; which of equal seams stays open.
    ("a_cube_s1", "U"): _bevel_case,
    ("make_capped_hex_prism_uneven_strips_source", "U"): _fixture,
    ("make_window_reveal_source", "U"): _fixture,
    ("make_capped_square_prism_all_seams_source", "U"): _fixture,
    ("cube with mixed diagonals", "S bevels"): _beveled_cube,
    # Which of equal seams stays open.
    ("make_saddle_source", "U"): _fixture,
    # Where a loop starts, and from it the pins and the rails of a strip.
    ("d_cyl_s2", "U"): _bevel_case,
    ("make_arc_band_source", "U"): _fixture,
    ("make_perforated_wall_source", "U"): _fixture,
    ("make_ring_sector_between_quads_source", "S"): _fixture,
    ("make_ring_sector_between_quads_with_band_source", "S"): _fixture,
    ("ring of profiles", "S"): lambda _: _ring(),
    # Which of two equal rails of a strip is the positive one.
    ("strip of equal rails", "S"): lambda _: strip_patches.make_flat_strip_with_flaps_source(
        lambda s, t: (4. * s, t + s * s), 4, 1),
    # The seed line of a support; the pairs at the edge of three faces.
    ("make_annulus_with_tab_source", "U"): _fixture,
    ("make_cut_annulus_source", "S"): _fixture,
    ("make_three_quad_non_manifold_source", "U"): _fixture,
    # Which end of the sheet is its origin.
    ("e_arch_s2_n20", "U"): _bevel_case,
    ("make_box_corner_source", "U"): _fixture,
    ("box corner in one patch", "U"): lambda _: lattice_meshes.make_box_corner_source(seams=False),  # an odd cycle
    ("make_l_fold_source", "U"): _fixture,
    # Which of equal island lines is the seed of the axes and of the orientation.
    ("b_ring_s1", "U"): _bevel_case,
    # Which of equal continuations at a node a line takes.
    ("artist_walls_007", "U"): _capture,
}


@pytest.mark.parametrize("name,mode", MESHES)
def test_names_change_no_relation_no_plan_and_no_pin(name, mode):
    make = MESHES[name, mode]
    first, *others = (pressed(named(make(name), how), mode) for how in NAMES)
    assert first[2].vertices, "the sheet has pins to compare"
    assert [changed_fields(first, other) for other in others] == [(set(), set())] * 2


def test_the_meshes_hold_the_cycles_whose_order_a_name_could_change():
    def named_cycles(name):
        context, *_ = pressed(MESHES[name, "U"](name), "U")
        relations = context.relation_snapshot
        closed = [ids for ids, returns in mesh_lines(relations) if returns]
        return len(closed), len(_cycles(context, _places(context)))

    assert named_cycles("box corner in one patch")[1] == 1
    assert named_cycles("a_cube_s1")[0] > 1
