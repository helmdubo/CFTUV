"""
Layer: tests

Rules:
- Plan independent buildings, bound bevels and profiles in one mesh.
- Keep a single assembly and a common height datum while checking failures locally.
"""

from collections import Counter
from dataclasses import replace
from unittest.mock import patch

import pytest

from scaffold_core.layer_5_runtime.islands import build_islands
from scaffold_core.layer_5_runtime.pins import solve_quilt_topology
from scaffold_core.pipeline import quilt_plan
from scaffold_core.pipeline.bevel_binding import BevelBinding, bind_bevels
from scaffold_core.pipeline.height_layout import make_height_layout
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.profile_rails import apply_profile_rails
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import measured, plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_bevel_joins import _corner, _curved_input
from scaffold_core.tests.test_height_layout import _belt, _matrix, _mesh as _layout_mesh, _result
from scaffold_core.tests.test_profile_rails import _ring
from scaffold_core.tests.test_slope_bands import _pitch
from scaffold_core.tests.test_wall_belts import _single_defect
from scaffold_core.user_filters.model import FilterOptions


def _combine(*parts):
    """Rename source items and rebind groups in the merged mesh before pass 2."""
    points, faces, seams, strips, junctions, rails, contacts = {}, {}, [], [], [], [], []
    for i, (src, binding) in enumerate(parts):
        prefix = str(i) + "_"
        points.update({prefix + k: (x + i * 20., y, z) for k, v in src.vertices.items()
                       for x, y, z in (v.position,)})
        faces.update({prefix + k: tuple(prefix + v for v in face.vertex_ids) for k, face in src.faces.items()})
        seams.extend(tuple(prefix + v for v in src.edges[m.target_id].vertex_ids) for m in src.marks)
        if binding:
            contacts.extend((len(strips) + c.strip_index, len(junctions) + c.junction_index,
                             tuple((i, s.edge_id) for s in c.sides)) for c in binding.contacts)
            strips.extend(frozenset(prefix + f for f in s.patch.source_face_ids) for s in binding.strips)
            junctions.extend(frozenset(prefix + f for f in j.source_face_ids) for j in binding.junctions)
            rails.extend(tuple(tuple((i, side.edge_id) for side in row)
                               for row in (s.rail_a, s.rail_b, s.start, s.end)) for s in binding.strips)
    source = _mesh("combined", points, faces, seams)
    base = run_pass_1_relations(run_pass_0(source))
    by_ends = {frozenset(e.vertex_ids): k for k, e in source.edges.items()}

    def edges(items):
        return tuple(by_ends[frozenset(f"{i}_{v}" for v in parts[i][0].edges[k].vertex_ids)] for i, k in items)

    binding = bind_bevels(
        base, strips=tuple(strips), junctions=tuple(junctions),
        rails=tuple(("OPEN", *map(edges, sides)) for sides in rails),
        contacts=tuple((i, j, edges(sides)) for i, j, sides in contacts),
    ) if strips else None
    return run_pass_3_filters(run_pass_2_features(base), FilterOptions((0., 0., 1.))), binding


def _part(pair):
    context, binding = pair
    return context.source_snapshot, binding


def test_an_independent_bevel_preserves_all_profile_proposals_pins_and_coordinates():
    context, binding = _combine((_ring(), None), _part(_corner()))
    original = plan_quilts(context)
    joined = plan_quilts(context, binding)
    assert joined.profiles == original.profiles and len(joined.profiles.proposals) == 4
    owners = {p.patch_id for p in original.profiles.proposals}
    assert {p.scope.kind for p in joined.accepted} == {"JOIN_BEVELS", "PROFILE_RAIL"}
    for scope in (p.scope for p in joined.accepted):
        assert scope.patch_ids <= set(context.topology_snapshot.shells[scope.shell_id].patch_ids)
        assert scope.patch_chain_ids and scope.chain_ids
        assert scope.chain_ids == {context.topology_snapshot.patch_chains[k].chain_id for k in scope.patch_chain_ids}

    def frame(plan):
        result, _ = solve_quilts(plan, structural_rows=True)
        return {(p.patch_id, p.vertex_id): p.uv for p in result.vertices if p.patch_id in owners}

    pins = frame(joined)
    assert len(pins) == 12 and pins == frame(original)
    for empty in (BevelBinding((), (), ()), BevelBinding((), (binding.strips[0].patch,), ())):
        assert plan_quilts(context, empty).profiles == original.profiles


@pytest.mark.parametrize("stale", ["OCCURRENCE_MISMATCH", "CUT_MISMATCH"])
def test_a_stale_profile_family_does_not_cancel_another_shell(stale):
    context, _ = _combine((_ring(), None), (_ring(), None))
    plan = plan_quilts(context)
    solved = solve_quilt_topology(plan.context, plan.topology, *measured(plan.context), structural_rows=True)
    baseline, _ = apply_profile_rails(plan.context, solved, plan.profiles)
    victim = plan.profiles.proposals[-1]
    if stale == "OCCURRENCE_MISMATCH":
        face = context.topology_snapshot.patches[victim.patch_id].source_face_ids[0]
        corners = dict(solved.vertex_by_face_corner)
        del corners[face, context.source_snapshot.faces[face].vertex_ids[0]]
        solved = replace(solved, vertex_by_face_corner=corners)
    else:
        solved = replace(solved, uv_cut_chain_ids=tuple(c for c in solved.uv_cut_chain_ids if c != victim.end_chains[0]))
    result, _ = apply_profile_rails(plan.context, solved, plan.profiles)
    unaffected = {p.patch_id for p in plan.profiles.proposals if p.shell_id != victim.shell_id}
    assert Counter(o.reason for o in result.profile_outcomes) == {"TRANSFER_ABORTED": 3, stale: 1, "RELEASED": 4}
    assert {p for p in result.vertices if p.patch_id in unaffected} == {
        p for p in baseline.vertices if p.patch_id in unaffected}
    assert {p for p in result.vertices if p.patch_id not in unaffected} == {
        p for p in solved.vertices if p.patch_id not in unaffected}
    assert len(result.vertices) == 52 and sum(bool(c.profile_rows) for c in result.constraints) == 4


def test_standalone_junction_survives_inspection_without_requesting_an_attachment():
    from scaffold_core.pipeline.display.uv_graph import build_uv_graph

    context, binding = _corner()
    observed = replace(binding, strips=(), junctions=(binding.strips[0].patch,), feature_roles=())
    plan = plan_quilts(context, observed)
    assert plan.binding is None and not plan.accepted and "BEVEL_JOIN_NO_STRIPS" in plan.notes
    result, _ = solve_quilts(plan, structural_rows=True)
    graph = build_uv_graph(plan.context, observed, result, quilt_plan=plan)
    assert any("BEVEL_JUNCTION" in n["attrs"]["patch_traits"] for n in graph["nodes"] if n["kind"] == "pChain")


def test_bevel_intent_and_inspection_share_one_pre_cut_graph():
    context, binding = _curved_input()
    from scaffold_core.pipeline import chain_structure
    from scaffold_core.pipeline.display.uv_graph import build_uv_graph

    with (patch.object(chain_structure, "bevel_transitions", wraps=chain_structure.bevel_transitions) as transitions,
          patch.object(quilt_plan, "bevel_proposals", wraps=quilt_plan.bevel_proposals) as join,
          patch.object(quilt_plan, "build_islands", wraps=quilt_plan.build_islands) as build):
        prepared = quilt_plan.prepare_quilts(context, binding)
        build.assert_not_called()
        join.assert_called_once_with(context, binding, prepared.structure.rigidity, structure=prepared.structure)
        plan = quilt_plan.assemble_quilts(prepared)
        assert plan.structure is prepared.structure and plan.belt
        result, _ = solve_quilts(plan, structural_rows=True)
        build_uv_graph(plan.context, binding, result, quilt_plan=plan)
        assert transitions.call_count == join.call_count == build.call_count == 1
        with pytest.raises(ValueError, match="UV_GRAPH_PLAN_MISMATCH"):
            build_uv_graph(plan.context, replace(binding), result, quilt_plan=plan)


def test_two_buildings_and_a_slope_use_one_structure_and_one_assembly():
    context, _ = _combine((_single_defect().source_snapshot, None), (_single_defect(reverse=True).source_snapshot, None),
                          (_pitch().source_snapshot, None))
    with (patch.object(quilt_plan, "inspect_chain_structure", wraps=quilt_plan.inspect_chain_structure) as structure,
          patch.object(quilt_plan, "build_islands", wraps=quilt_plan.build_islands) as build):
        plan = plan_quilts(context)
        result, _ = solve_quilts(plan, structural_rows=True)
    assert structure.call_count == build.call_count == 1 and plan.structure is not None
    belts = [p.evidence for p in plan.accepted if p.scope.kind == "WALL_BELT"]
    assert len(belts) == len(plan.walls) == 2 and len(plan.slopes) == 1
    assert len({p.scope.shell_id for p in plan.accepted}) == 3
    for belt in belts:
        assert belt.cut in result.uv_cut_chain_ids
        assert belt.rails - {belt.cut} <= result.stitched_chain_ids


def test_connected_window_can_keep_its_wall_belt_and_an_independently_sewn_lip():
    source = _single_defect().source_snapshot
    points = {k: v.position for k, v in source.vertices.items()}
    faces = {k: v.vertex_ids for k, v in source.faces.items()}
    seams = [source.edges[m.target_id].vertex_ids for m in source.marks]
    for i, x in (("3", 1.), ("4", -1.)):
        points["t" + i] = (x, -5., 3.)
        points["m" + i] = (x, -5.1, 2.9)
        points["b" + i] = (x, -5.1, 2.7)
    faces.update(lip=("aw3", "aw4", "t4", "t3"), strip=("t3", "t4", "m4", "m3"),
                 front=("m3", "m4", "b4", "b3"))
    seams.extend((("aw3", "aw4"), ("t3", "t4"), ("m3", "m4")))
    source = _mesh("lip on window", points, faces, seams)
    base = run_pass_1_relations(run_pass_0(source))
    assert len(base.topology_snapshot.shells) == 1
    a, end, b, start = source.faces["strip"].edge_ids
    binding = bind_bevels(base, strips=(frozenset(("strip",)),), junctions=(), contacts=(),
                          rails=(("OPEN", (a,), (b,), (start,), (end,)),))
    context = run_pass_3_filters(run_pass_2_features(base), FilterOptions((0., 0., 1.)))
    plan = plan_quilts(context, binding)
    assert len(plan.walls) == 1
    bevel, wall, opening = (p.scope for p in plan.accepted)
    assert opening.kind == "CYCLE_CUT" and opening.patch_ids <= wall.patch_ids
    assert bevel.shell_id == wall.shell_id and bevel.patch_ids.isdisjoint(wall.patch_ids)
    result, _ = solve_quilts(plan, structural_rows=True)
    assert a not in result.uv_cut_source_edge_ids and b in result.uv_cut_source_edge_ids


def test_independent_inclined_ends_move_only_their_own_provisional_opening():
    context, binding = _combine(_part(_curved_input(inner=True)), _part(_curved_input(inner=False)))
    with patch.object(quilt_plan, "build_islands", wraps=build_islands) as built:
        plan = plan_quilts(context, binding)
    assert len(plan.belt_cuts) == 2 and len(plan.belt_anchors) == 8
    # A bevel that the cut of the belt parts from one side has no other rail to try: it would sew the belt again there.
    spare, outer = built.call_args.kwargs["spare"], frozenset().union(*(cut.outer_cuts for cut in plan.belt_cuts))
    assert len(outer) == 4 and spare and all(outer.isdisjoint(first | second) for first, second in spare)
    assert len(set(plan.belt_islands)) == 4 and plan.route == "BELT_CUT"
    for cut in plan.belt_cuts:
        assert cut.plan is plan.context
        assert cut.outer_cuts <= set(plan.topology.uv_cut_chain_ids)
        assert cut.rejoined <= plan.topology.stitched_chain_ids
    # An opening that moved is no opening any more: its seam is sewn in its own turn, not last.
    leaves = [p.evidence for p in plan.accepted if p.scope.kind == "JOIN_BEVELS" and p.evidence]
    assert plan.topology.assembly == build_islands(plan.context, *measured(plan.context), transitions=plan.structure.transitions,
                                                   leaves=leaves)
    solve_quilts(plan, structural_rows=True)


def test_two_inclined_charts_share_one_height_datum_and_keep_separate_anchors():
    source, _, uv, anchors = _belt()
    points = [v.position for v in source.vertices.values()]
    faces = {k: f.vertex_ids for k, f in source.faces.items()}
    n = len(points)
    other = {"x" + k: tuple(i + n for i in faces[k]) for k in "abc"}
    combined = _layout_mesh(points + [(x + 10., y, z + 2.) for x, y, z in points], faces | other)
    result = _result(a="A", b="A", c="A", floor="B", xa="C", xb="C", xc="C")
    pairs = anchors + tuple(("x" + p, a + n, b + n) for p, a, b in anchors)
    layout = make_height_layout(combined, result, matrix_world=_matrix(), mode="WORLD", belt_anchors=pairs)
    out, stats = layout(uv | {"x" + f: uv[f] for f in "abc"})
    assert all(stats["charts"][q]["belt_aligned"] for q in ("A", "C"))
    for f in "abc":
        assert all(v2 - v1 == pytest.approx(2.) for (_, v1), (_, v2) in zip(out[f], out["x" + f]))


def test_unrelated_skeleton_errors_do_not_invalidate_a_wall_or_a_slope(monkeypatch):
    context, _ = _combine((_single_defect().source_snapshot, None), (_pitch().source_snapshot, None))
    plan = plan_quilts(context)
    result, _ = solve_quilts(plan, structural_rows=True)
    wall, = plan.walls
    slope, = dict(plan.axes)
    unrelated, = {s.island_id for s in result.skeletons} - plan.walls - plan.checked

    def inject(owner):
        changed = replace(result, axis_parallel_violations=("axis error",), seam_length_mismatches=("seam error",),
                          skeleton_issues=((owner, "axis error"), (owner, "seam error")),
                          skeletons=tuple(replace(s, line_frame_conflicts=("conflict",)) if s.island_id == owner else s
                                          for s in result.skeletons))
        monkeypatch.setattr(quilt_plan, "solve_quilt_topology", lambda *a, **kw: changed)
        return solve_quilts(plan, structural_rows=True)

    inject(unrelated)
    with pytest.raises(ValueError, match="WALL_BELT_FRAME"):
        inject(wall)
    with pytest.raises(ValueError, match="SLOPE_BAND_INVALID_SKELETON"):
        inject(slope)
