"""
Layer: tests

Rules:
- Gate button-s: inside a patch with a declared form the solver reads records that the declaration alone gives (both
  rails one parallel class, the runs of a rail one after another, an end run in group 1 where its corner with the
  rail is RIGHT and in no group otherwise); the neighbour behind an end is tied where a relation of DD-56 carries a
  direction across the end Chain; no lattice is built after pass 1.
- One case is xfail(strict): an open goal, the hinge of two forms (`_stack` (0, 0, 30, 30)).
- No production logic.
"""

from collections import defaultdict
from dataclasses import replace
from math import cos, pi, radians, sin
from pathlib import Path

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_4_features.form import form_relations
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.layer_5_runtime import islands
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.planning import plan_quilts, run_skeleton_solve
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.fixtures.strip_patches import (
    make_ring_sector_between_quads_source, make_ring_sector_between_quads_with_band_source,
)
from scaffold_core.tests.test_declared_form import CASES, _features, _solve, _strip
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
            seed, = (line for s in patch.supports for line in patch.lines if line.id == s.seed_line_id)
            assert (seed.group, seed.run_ids) == (0, tuple(rails[0]))  # the first rail; nothing but tests reads it
            right = {r.first_run_id if r.second_run_id in both else r.second_run_id for r in patch.relations
                     if r.carries and r.angle_kind is RunCornerKind.RIGHT and (r.first_run_id in both) != (r.second_run_id in both)}
            for e in runs:
                if e.patch_id == form.patch_id and e.id not in both:
                    assert direction[e.id][2] == (1 if e.id in right else None)
                    tied_ends, free_ends = tied_ends + (e.id in right), free_ends + (e.id not in right)
    assert (snapshots, forms) == (17, 13) and pairs > 100 and tied_ends > 10 and free_ends > 10


def test_the_relations_at_the_nodes_are_those_over_the_declared_corners(monkeypatch):
    """The lattice of the forms holds them: the corner at the end of a rail is the declared one, no longer that of
    pass 1. Layer 5 reads them there and computes none itself."""
    from scaffold_core.layer_3_relations import line_lattice
    real, calls, ends, left = line_lattice._node_relations, [], 0, 0
    monkeypatch.setattr(line_lattice, "_node_relations", lambda index: calls.append(1) or real(index))
    for ctx in (c for c in map(_features, map(load_source_snapshot, CAPTURES)) if c.feature_snapshot.forms):
        view, angles = form_relations(ctx), []
        for corners in (view.run_corner_relations, ctx.relation_snapshot.run_corner_relations):
            angles.append(defaultdict(set))
            for c in corners:
                pair = frozenset((c.first_directional_evidence_id, c.second_directional_evidence_id))
                angles[-1][pair].add(c.interior_angle_sum)
        for r in (r for found in view.line_lattice.node_relations.values() for r in found):
            if r.kind is LatticeRelationKind.CORNER:
                declared, measured = (a[frozenset((r.first_run_id, r.second_run_id))] for a in angles)
                assert r.angle in declared
                ends += r.angle not in measured | {pi}  # inside a rail it is pi
        calls.clear()
        left += len(islands._leaving_ends(ctx, view))
        assert not calls
    assert ends > 10 and left > 10


@pytest.mark.parametrize("press", (
    run_skeleton_solve, lambda ctx: solve_quilts(plan_quilts(ctx), structural_rows=True)[0]), ids=("local", "buttons"))
def test_the_records_of_the_forms_are_read_once_and_once_more_after_a_refusal(press, monkeypatch):
    """One reading serves the islands and the skeletons; an island that refuses a form reads those of the forms left."""
    from scaffold_core.layer_3_relations import line_lattice
    from scaffold_core.layer_4_features import form
    calls, plain, again, bare = [], 0, 0, 0
    for module, name in ((form, "_read_forms"), (line_lattice, "_node_relations")):
        monkeypatch.setattr(module, name, lambda *a, _name=name, _real=getattr(module, name): calls.append(_name) or _real(*a))
    for source in (*map(load_source_snapshot, CAPTURES), _stack((0, 0, 0, 0))):
        ctx = run_pass_3_filters(_features(source), FilterOptions(world_up=(0., 0., 1.)))
        calls.clear()
        refusing = [s for s in press(ctx).skeletons if s.refused_forms]
        rounds = [s for s in refusing if s.laid_forms]  # without a form left the measured relations are read
        assert all(len(s.refused_forms) == 1 for s in rounds)
        assert calls == ["_read_forms", "_node_relations"] * (1 + len(rounds) if ctx.feature_snapshot.forms else 0)
        plain, again, bare = plain + (calls != [] and not refusing), again + len(rounds), bare + len(refusing) - len(rounds)
    assert (plain, again, bare) == (5, 2, 1)


def test_a_mesh_whose_forms_are_all_refused_is_laid_as_without_them():
    """After a refusal an island reads the records of the forms left: those of a refused one would pin other vertices."""
    ctx, result = _solve(_stack((0, 0, 0, 0)))
    plain = replace(ctx, feature_snapshot=replace(ctx.feature_snapshot, forms=()))
    assert result.vertices and result.vertices == solve_quilts(plan_quilts(plain), structural_rows=True)[0].vertices


@pytest.mark.parametrize("skew, answer", (
    pytest.param((0, 0, 30, 30), ["APPLIED", "APPLIED"], id="tied through the end alone", marks=pytest.mark.xfail(
        strict=True, reason="open goal: the hinge of two forms, gate button-s, coordinator's decision")),
    pytest.param((30, 30, 0, 0), ["APPLIED", "APPLIED"], id="the mirrored column, answered alike before and after"),
    pytest.param((0, 0, 0, 0), ["CONTRADICTS_MEASURED_LENGTHS"] * 2, id="a refusal of lengths stays"),
))
def test_a_neighbour_tied_to_a_strip_only_through_its_end(skew, answer):
    """Two strips whose ends meet a column: the lattice of pass 1 ties the column to them through the end alone."""
    ctx, result = _solve(_stack(skew))
    assert len(ctx.feature_snapshot.forms) == 2
    assert [o.reason or o.status for o in result.form_outcomes] == answer


def _d_cyl():
    path = CASES / "d_cyl_s2.capture.json"
    return run_pass_3_filters(_features(load_source_snapshot(path)), FilterOptions())


def test_a_cylinder_is_laid_as_on_main_and_leaves_four_ends_by_name():
    """Main leaves no end here and cuts 19 seams; no relation carries a direction across these four ends, so they are
    left by name, and the seams they stand on were cut already: the layout is main's."""
    ctx = _d_cyl()
    result = run_skeleton_solve(ctx)
    assert [o.status for o in result.form_outcomes] == ["APPLIED"] * 4
    assert sorted(islands._leaving_ends(ctx, form_relations(ctx))) == ["chain:e249:e252", "chain:e258:e254", "chain:e271:e268", "chain:e274:e276"]
    assert (len(result.assembly.islands), len(result.uv_cut_chain_ids)) == (7, 19)


def _ring(n):
    """A strip of two arcs of n segments, a quarter turn, the ends squared to the rails."""
    return _strip([[(r * cos(pi / 2 * i / n), r * sin(pi / 2 * i / n), 0.) for i in range(n + 1)] for r in (3., 3.45)])


@pytest.mark.parametrize("make", (
    *(lambda n=n: _ring(n) for n in (2, 3, 4, 5, 6, 7, 8, 12, 24, 48)),
    make_ring_sector_between_quads_source, make_ring_sector_between_quads_with_band_source,
), ids=[f"strip_{n}" for n in (2, 3, 4, 5, 6, 7, 8, 12, 24, 48)] + ["between_quads", "between_quads_with_band"])
def test_a_strip_between_two_quads_is_one_island_whatever_its_arc(make):
    """The arc is coarse or fine, the rails bent or not: a run of a rail ties the end through the Chain itself."""
    ctx, result = _solve(make())
    assert len(ctx.feature_snapshot.forms) == 1
    assert [o.status for o in result.form_outcomes] == ["APPLIED"]
    assert (len(result.assembly.islands), len(result.uv_cut_chain_ids)) == (1, 0)


def test_no_lattice_is_built_after_pass_1(monkeypatch):
    from scaffold_core.layer_3_relations import build, line_lattice
    ctx = run_pass_1_relations(run_pass_0(load_source_snapshot(CASES / "u_rounded_wall_noise_top.capture.json")))
    calls = []
    for module in (build, line_lattice):
        real = module.mesh_lattice
        monkeypatch.setattr(module, "mesh_lattice", lambda *a, _real=real, **k: calls.append(1) or _real(*a, **k))
    ctx = run_pass_3_filters(run_pass_2_features(ctx, FeatureOptions(straighten_strips=True)), FilterOptions())
    assert len(run_skeleton_solve(ctx).form_outcomes) == 5  # the five forms of the reference arch were solved
    assert calls == []
