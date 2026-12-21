"""
Layer: tests

Rules:
- Gate button-s: inside a patch with a declared form the solver reads records that the declaration alone gives (both
  rails one parallel class, the runs of a rail one after another, an end run in group 1 where its corner with the
  rail is RIGHT and in no group otherwise); the neighbour behind an end is tied by the lattice of pass 1; no lattice
  is built after pass 1.
- The tests on the answer that changes with the gate are xfail(strict) until the gate lands.
- No production logic.
"""

from math import cos, pi, radians, sin
from pathlib import Path

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_4_features.form import form_relations
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime import islands
from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_declared_form import CASES, _features, _solve
from scaffold_core.user_filters.model import FilterOptions

CAPTURES = sorted((Path(__file__).parents[2] / "dev/tools/cftuv_parity/reference").glob("*.capture.json")) + sorted(CASES.glob("*.capture.json"))


def _records(context):
    """The lattice the solver reads inside a patch with a form; the one line that changes with the gate."""
    return form_relations(context).line_lattice


def _stack(skew):
    """Three bands of a quarter ring, a seam between them, cut by one column seam; `skew` (degrees) turns the points
    of that column row by row, so the column behind the ends of the strips is slanted."""
    n, col, points, faces, seams = 12, 9, {}, {}, []
    for r in range(4):
        for i in range(n + 1):
            angle = pi / 2 * i / n + (radians(skew[r]) if i == col else 0.)
            points[f"p{r}_{i}"] = ((3. + .4 * r) * cos(angle), (3. + .4 * r) * sin(angle), 0.)
    for r in range(3):
        faces.update({f"f{r}_{i}": (f"p{r}_{i}", f"p{r+1}_{i}", f"p{r+1}_{i+1}", f"p{r}_{i+1}") for i in range(n)})
        seams.append((f"p{r}_{col}", f"p{r+1}_{col}"))
    seams += [(f"p{r}_{i}", f"p{r}_{i+1}") for r in (1, 2) for i in range(n)]
    return _mesh("stack", points, faces, seams)


def test_the_records_inside_a_formed_patch_are_the_declaration():
    forms = pairs = tied_ends = free_ends = snapshots = 0
    for path in CAPTURES:
        ctx = _features(load_source_snapshot(path))
        snapshots += 1
        lattice, runs = _records(ctx), ctx.relation_snapshot.patch_chain_directional_evidence
        direction = lattice.direction_by_run
        for form in ctx.feature_snapshot.forms:
            forms += 1
            rails = [[e.id for use in rail for e in runs if e.patch_chain_id == use] for rail in form.rails]
            both = rails[0] + rails[1]
            assert len({direction[r][1:] for r in both}) == 1 and direction[both[0]][2] is not None
            for rail in rails:
                for a, b in zip(rail, rail[1:]):
                    pairs += 1
                    assert lattice.following.get(a, (None,))[0] == b
            patch = next(p for p in lattice.patches if p.patch_id == form.patch_id)
            right = {r.first_run_id if r.second_run_id in both else r.second_run_id for r in patch.relations
                     if r.carries and r.angle_kind is RunCornerKind.RIGHT and (r.first_run_id in both) != (r.second_run_id in both)}
            for e in runs:
                if e.patch_id == form.patch_id and e.id not in both:
                    assert direction[e.id][2] == (1 if e.id in right else None)
                    tied_ends, free_ends = tied_ends + (e.id in right), free_ends + (e.id not in right)
    assert (snapshots, forms) == (17, 13) and pairs > 100 and tied_ends > 10 and free_ends > 10


@pytest.mark.parametrize("skew, answer", (
    pytest.param((0, 0, 30, 30), ["APPLIED", "APPLIED"], id="tied through the end alone"),
    pytest.param((30, 30, 0, 0), ["APPLIED", "APPLIED"], id="the mirrored column, answered alike before and after"),
    pytest.param((0, 0, 0, 0), ["CONTRADICTS_MEASURED_LENGTHS"] * 2, id="a refusal of lengths stays"),
))
def test_a_neighbour_tied_to_a_strip_only_through_its_end(skew, answer):
    """Two strips whose ends meet a column: the lattice of pass 1 ties the column to them through the end alone."""
    ctx, result = _solve(_stack(skew))
    assert len(ctx.feature_snapshot.forms) == 2
    assert [o.reason or o.status for o in result.form_outcomes] == answer


def test_an_end_is_held_by_a_run_other_than_the_first_of_its_rails():
    """The column behind an end of a strip lies in no region with the first run of its first rail, but in one with
    other runs of its rails: the end is held (a rule on that first run alone leaves it)."""
    ctx, result = _solve(_stack((30, 0, 0, -30)))
    assert [o.status for o in result.form_outcomes] == ["APPLIED", "APPLIED"]
    lattice, topology = ctx.relation_snapshot.line_lattice, ctx.topology_snapshot
    region_of = {s: i for i, region in enumerate(lattice.regions) for s in region.supports}
    region = {run: region_of.get((p.patch_id, line.support)) for p in lattice.patches for line in p.lines
              for run in line.run_ids}
    runs = ctx.relation_snapshot.patch_chain_directional_evidence
    behind = {}
    for seam in ctx.relation_snapshot.patch_adjacencies.values():
        behind[seam.first_patch_chain_id], behind[seam.second_patch_chain_id] = seam.second_patch_id, seam.first_patch_id
    other_runs = 0
    for form in ctx.feature_snapshot.forms:
        first = next(e.id for e in runs if e.patch_chain_id == form.rails[0][0])
        held = {region[e.id] for rail in form.rails for use in rail for e in runs if e.patch_chain_id == use} - {None}
        loop = topology.loops[topology.patch_chains[form.rails[0][0]].loop_id].patch_chain_ids
        for use in loop:
            if use not in form.rails[0] + form.rails[1] and behind.get(use, form.patch_id) != form.patch_id:
                neighbour = {region[e.id] for e in runs if e.patch_id == behind[use]} - {None}
                other_runs += region[first] not in neighbour and bool(held & neighbour)
    assert other_runs == 1  # the premise: one end that the first run of the first rail does not tie
    assert islands._leaving_ends(ctx) == set()


def _d_cyl():
    path = CASES / "d_cyl_s2.capture.json"
    return run_pass_3_filters(_features(load_source_snapshot(path)), FilterOptions())


def test_a_cylinder_leaves_the_ends_its_main_lattice_does_not_tie():
    ctx = _d_cyl()
    result = run_skeleton_solve(ctx)
    assert [o.status for o in result.form_outcomes] == ["APPLIED"] * 4
    assert sorted(islands._leaving_ends(ctx)) == [
        "chain:e249:e252", "chain:e258:e254", "chain:e271:e268", "chain:e274:e276",
        "chain:e371", "chain:e372", "chain:e380", "chain:e383"]
    assert (len(result.assembly.islands), len(result.uv_cut_chain_ids)) == (10, 22)


@pytest.mark.xfail(strict=True, reason="the form builds a second lattice (mesh_lattice) for the sheet in pass 2")
def test_no_lattice_is_built_after_pass_1(monkeypatch):
    from scaffold_core.layer_3_relations import build, line_lattice
    from scaffold_core.layer_4_features import form
    ctx = run_pass_1_relations(run_pass_0(load_source_snapshot(CASES / "u_rounded_wall_noise_top.capture.json")))
    calls = []
    for module in (form, build, line_lattice):
        real = module.mesh_lattice
        monkeypatch.setattr(module, "mesh_lattice", lambda *a, _real=real, **k: calls.append(1) or _real(*a, **k))
    ctx = run_pass_3_filters(run_pass_2_features(ctx, FeatureOptions(straighten_strips=True)), FilterOptions())
    assert len(run_skeleton_solve(ctx).form_outcomes) == 5  # the five forms of the reference arch were solved
    assert calls == []
