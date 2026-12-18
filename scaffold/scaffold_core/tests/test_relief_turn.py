"""
Layer: tests

Rules:
- A seam edit changes the cut, not the physical rise of a connected profile.
- A ruling's subdivisions must not determine its transverse width.
"""

from dataclasses import replace

import pytest

from scaffold_core.layer_3_relations.relief import relief_families
from scaffold_core.layer_3_relations.relief_panels import _end_cells, _step_index, _turned_panel
from scaffold_core.pipeline.passes import run_pass_0
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.test_relief_continuation import _plan
from scaffold_core.user_filters.model import FilterSnapshot, SeamDirective, SeamDirectiveKind


def _returns(*, marked=False, reverse=False, triangles=False, divisions=1, skew=0., slit=False, bevel=None):
    # Two short end panels give clean supports only through level 9.
    # Above it the advance depends on the readings at all three corners.
    points, faces, cuts = {}, {}, []
    for j, groove in enumerate((0, 0, 1, 1, 0, 0, 1, 1, 0, 0, 1, 1, 0, 0)):
        d = .32 * groove
        a, b = (1.3*d, 10.-1.2*d), (3.-d, 10.-1.2*d+skew)
        middle = [(f"m{k}", tuple(x+(y-x)*k/divisions for x, y in zip(a, b))) for k in range(1, divisions)]
        row = [("l", (-9., d)), ("r0", (1.3*d, d)), ("r1", a), *middle, ("r2", b),
               ("r3", (3.-d, 20.+.9*d+skew)), ("r4", (9.+d, 20.+.9*d+skew)), ("r", (9.+d, 30.+skew))]
        if bevel is not None:
            row[2:3] = [("r1", (a[0], a[1] - .18)), ("rim", (a[0] + .18 + .04*d, a[1]))]
        if j > 9:
            row = row[1:-1]
        for name, (x, y) in row:
            points[f"{name}_{j}"] = x, y, float(j)
            if j and (name in ("r2", "r3") or (name in ("r0", "r4") and j <= 9) or (marked and name == "r1")
                      or (bevel and name in bevel)):
                cuts.append((f"{name}_{j}", f"{name}_{j-1}"))
        if j:
            for (left, _), (right, _) in zip(row, row[1:]):
                key = f"f_{left}_{j}"
                ring = (f"{left}_{j-1}", f"{left}_{j}", f"{right}_{j}", f"{right}_{j-1}")
                if triangles is True or triangles == left:
                    faces[key+"a"], faces[key+"b"] = ring[:3], ring[2:]+ring[:1]
                else:
                    faces[key] = ring
    if reverse:
        faces = {f: r[::-1] for f, r in reversed(faces.items())}
    if slit:
        cuts.append(("r1_6", "r1_7"))
    base = _plan(points, faces, cuts)
    directives = tuple(SeamDirective(d.chain_id, d.first_patch_id, d.second_patch_id, SeamDirectiveKind.SPLIT,
                                     "artist") for d in base.topology.assembly.decisions)
    return plan_quilts(replace(base.context, filter_snapshot=FilterSnapshot(directives=directives)))


def _width(plan):
    result, notes = solve_quilts(plan, structural_rows=True)
    assert any(n.startswith("RELIEF_PANEL_TURN ") for n in notes)
    turn, = plan.station_plans[0].turns
    row = {p.source_vertex_id: p.uv[0] for p in result.vertices if p.patch_id == turn.patch}
    return abs(row["r0_0"] - row["r2_0"])


@pytest.mark.parametrize("reverse", (False, True))
@pytest.mark.parametrize("triangles", (False, True))
def test_removing_the_corner_cut_preserves_the_physical_profile(reverse, triangles):
    marked = _returns(marked=True, reverse=reverse, triangles=triangles)
    merged = _returns(reverse=reverse, triangles=triangles)
    before, = marked.station_plans
    after, = merged.station_plans
    turn, = after.turns
    assert not before.turns and not after.ordered
    assert turn.vertices == tuple(f"r1_{j}" for j in range(14))
    assert set(turn.vertices).isdisjoint(dict(after.stations))
    assert len(before.levels) == len(after.levels) == 14
    assert [r.value for r in after.levels] == pytest.approx([r.value for r in before.levels])
    assert after.centre == pytest.approx(before.centre)
    removed = set(marked.topology.uv_cut_source_edge_ids) - set(merged.topology.uv_cut_source_edge_ids)
    assert {frozenset(merged.context.source_snapshot.edges[e].vertex_ids) for e in removed} == {
        frozenset(pair) for pair in zip(turn.vertices, turn.vertices[1:])}
    assert 12 < _width(merged) < 13


@pytest.mark.parametrize("divisions", (2, 3, 4, 5, 7, 8))
@pytest.mark.parametrize("triangles,reverse", ((False, False), (True, False), (True, True)))
def test_subdividing_the_return_does_not_shorten_the_rail_offset(divisions, triangles, reverse):
    original = _returns(reverse=reverse)
    split = _returns(divisions=divisions, triangles=triangles, reverse=reverse)
    assert _width(split) == pytest.approx(_width(original))
    assert split.station_plans[0].turns[0].vertices == original.station_plans[0].turns[0].vertices
    assert len(split.station_plans[0].levels) == len(original.station_plans[0].levels)


def test_an_oblique_return_does_not_justify_the_right_turn_measure():
    plan, = _returns(skew=-.6).station_plans
    assert not plan.turns


def test_a_slit_in_the_interior_walk_keeps_its_own_contact_rules():
    ctx = _returns(slit=True).context
    family, = relief_families(ctx.topology_snapshot, ctx.geometry_facts, ctx.relation_snapshot, ctx.source_snapshot)
    assert family.levels.slit_contacts and not family.levels.turns


@pytest.mark.parametrize("triangulate", (False, True))
@pytest.mark.parametrize("cut", (False, True))
def test_terminal_with_no_opposed_step_cannot_rotate_the_repeated_panel(cut, triangulate):
    # Two right-angle returns. A pentagon over the last transverse ruling
    # may continue the hinge, but contributes no paired row to its measure.
    points = {f"{name}{i}": (x, y, float(i)) for i in range(4)
              for name, x, y in (("a", 0., 2.), ("b", 0., 0.), ("c", 10., 0.))}
    points["tip"] = (.1, 1., 3.1)
    faces = {f"{a}{i}": (f"{a}{i}", f"{b}{i}", f"{b}{i+1}", f"{a}{i+1}")
             for i in range(3) for a, b in ("ab", "bc")}
    faces["a2"] = ("a2", "b2", "b3", "tip", "a3")
    if triangulate:
        faces.update(a2=("a2", "b2", "tip"), a3=("b2", "b3", "tip"), a4=("tip", "a3", "a2"))
    source = _mesh("end", points, faces, [("b2", "b3")] if cut else [])
    ctx = run_pass_0(source)
    patch, = ctx.topology_snapshot.patches.values()
    facts = ctx.geometry_facts.patch_facts[patch.id]
    use = next(iter(ctx.topology_snapshot.patch_chains.values()))
    rail = ("e_a0_a1", "e_a1_a2")
    axis = (0., 0., 1.)
    steps, uncovered = _step_index(source, patch, set(rail), axis)
    boundary = {e for e in source.edges if sum(e in f.edge_ids for f in source.faces.values()) == 1}
    if cut:
        boundary.add("e_b2_b3")
    ends = _end_cells(source, axis, boundary, uncovered, {"a2"})
    assert ends == dict.fromkeys(("a2", "a3", "a4") if triangulate else ("a2",), "e_a2_b2")
    assert not _end_cells(source, axis, boundary, uncovered, {"a1"})
    # Two intact cells past the same contact do not form one triangulated end.
    assert not _end_cells(source, axis, boundary | {"e_b0_b1"}, {"a0", "a1"}, {"a2"})
    turn = _turned_panel(source, patch, facts, axis, use, rail, steps, boundary, ends)
    assert turn.vertices == tuple(f"b{i}" for i in range(3 if cut else 4))
    assert turn.normals == ((-1., 0., 0.), (0., -1., 0.))


@pytest.mark.parametrize("triangles,reverse", ((False, False), ("rim", False), (True, False), (True, True)))
def test_a_bevel_has_one_profile_when_either_both_or_neither_bank_is_marked(triangles, reverse):
    reference = _returns(bevel=("r1",)).station_plans[0]
    plans = [_returns(bevel=edges, triangles=triangles, reverse=reverse)
             for edges in (("r1",), ("rim",), ("r1", "rim"), ())]
    assert len({len(p.topology.uv_cut_source_edge_ids) for p in plans}) == 3

    def heights(profile):
        return {site.vertex: level.value for level in profile.levels for site in level.sites}

    assert len(heights(reference)) == 104
    for plan in plans:
        profile, = plan.station_plans
        assert profile.samples == reference.samples
        assert len(profile.levels) == len(reference.levels) == 14
        assert heights(profile) == heights(reference)
