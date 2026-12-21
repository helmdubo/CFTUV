"""
Layer: tests

Rules:
- A declared form (layer_4_features/form.py) lays the two rails of a patch as two parallel lines; the measured
  relations and lengths stay as they are.
- A form the records cannot take is refused by name and the patch keeps its measured shape.
- No production logic.
"""

from dataclasses import replace
from math import cos, hypot, pi, sin, sqrt, tan
from pathlib import Path
from random import Random

import pytest

from dev.tools.scaffold_graph_debug.snapshot_io import load_source_snapshot
from scaffold_core.layer_0_source.marks import SourceFaceStrength
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_3_relations.run_corners import turns
from scaffold_core.layer_4_features.form import declared_forms, form_relations
from scaffold_core.layer_4_features.model import BevelEvidenceSource, FeatureOptions
from scaffold_core.layer_5_runtime import skeleton
from scaffold_core.layer_5_runtime.islands import build_islands
from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline.bevel_binding import bind_bevels
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
from scaffold_core.pipeline.quilt_plan import solve_quilts
from scaffold_core.tests.fixtures.bevel_patches import make_marked_cut_ring_source
from scaffold_core.tests.fixtures.planning import plan_quilts
from scaffold_core.tests.fixtures.strip_patches import (
    _mesh, make_cut_annulus_source, make_flat_strip_with_flaps_source, make_ring_sector_between_quads_source,
    make_ring_sector_between_quads_with_band_source,
)
from scaffold_core.tests.test_bevel_binding import _context
from scaffold_core.user_filters.model import FilterOptions

CASES = Path(__file__).parent / "data" / "bevel_cases"
SOURCES = (make_cut_annulus_source, make_ring_sector_between_quads_source, make_ring_sector_between_quads_with_band_source)


def _features(source, straighten=True):
    return run_pass_2_features(run_pass_1_relations(run_pass_0(source)), FeatureOptions(straighten_strips=straighten))


def _solve(source, straighten=True):
    ctx = run_pass_3_filters(_features(source, straighten), FilterOptions())
    return ctx, solve_quilts(plan_quilts(ctx), structural_rows=True)[0]


@pytest.mark.parametrize("make", SOURCES)
def test_rows_are_asked_only_of_a_sheet_without_a_declared_form(make):
    """A form asks for its lengths after the measured ones, and the check of a row reads only the measured ones."""
    for straighten in (False, True):
        ctx, asked = _features(make(), straighten), set()
        islands = skeleton.build_island_skeletons(
            ctx, build_islands(ctx), row_solver=lambda s, *_: asked.add(s.island_id) or s)
        assert any(s.laid_forms for s in islands) is straighten
        assert asked == {s.island_id for s in islands if not s.laid_forms}


def _rails(ctx, result, form):
    """The UV of each rail, in the order of its uses."""
    place = {(v.patch_id, v.vertex_id): v.uv for v in result.vertices if v.pinned}
    chains, uses = ctx.geometry_facts.chain_facts, ctx.topology_snapshot.patch_chains
    for rail in form.rails:
        path = []
        for use in map(uses.get, rail):
            inner = [f"vertex:{s.end_source_vertex_id}" for s in chains[use.chain_id].segments[:-1]]
            path += [use.start_vertex_id, *inner[::use.orientation_sign], use.end_vertex_id]
        yield [place[form.patch_id, v] for v in path]


def _steps(ctx, result, form):
    """The steps of both rails along the first one, and how far each rail leaves a line parallel to it."""
    rails = list(_rails(ctx, result, form))
    (x, y), (u, v) = rails[0][0], rails[0][-1]
    size = hypot(u - x, v - y)
    along, across = (lambda p: (p[0] * (u - x) + p[1] * (v - y)) / size), (lambda p: (p[1] * (u - x) - p[0] * (v - y)) / size)
    steps = [[along(b) - along(a) for a, b in zip(rail, rail[1:]) if a != b] for rail in rails]
    return steps, [max(map(across, rail)) - min(map(across, rail)) for rail in rails]


def _assert_laid(ctx, result):
    forms = ctx.feature_snapshot.forms
    assert [(o.patch_id, o.status) for o in result.form_outcomes] == [(f.patch_id, "APPLIED") for f in forms]
    assert forms or form_relations(ctx) is ctx.relation_snapshot
    for form in forms:
        steps, spread = _steps(ctx, result, form)
        assert max(spread) < 1e-6 * abs(sum(steps[0]))
        assert all(len({step > 0. for step in side}) == 1 for side in steps)
        assert (sum(steps[0]) > 0.) != (sum(steps[1]) > 0.)  # the two rails are walked opposite ways
    assert not result.axis_parallel_violations and not result.seam_length_mismatches
    return forms


def _strip(rows):
    """Quads between two or more rows of points, a quad seamed to either end."""
    n, points, faces, seams = len(rows[0]) - 1, {}, {}, []
    for r, row in enumerate(rows):
        points.update((f"p{r}_{i}", tuple(map(float, q))) for i, q in enumerate(row))
        for tag, i, j in (("l", 0, 1), ("r", n, n - 1)):
            size = hypot(*(a - b for a, b in zip(row[i], row[j])))
            points[f"{tag}{r}"] = tuple(a + .4 * (a - b) / size for a, b in zip(row[i], row[j]))
    for r in range(len(rows) - 1):
        for i in range(n):
            faces[f"f{r}_{i}"] = (f"p{r}_{i}", f"p{r+1}_{i}", f"p{r+1}_{i+1}", f"p{r}_{i+1}")
        faces[f"l{r}"] = (f"l{r}", f"l{r+1}", f"p{r+1}_0", f"p{r}_0")
        faces[f"r{r}"] = (f"p{r}_{n}", f"p{r+1}_{n}", f"r{r+1}", f"r{r}")
        seams += [(f"p{r}_0", f"p{r+1}_0"), (f"p{r}_{n}", f"p{r+1}_{n}")]
    return _mesh("strip", points, faces, seams)


# =========================================================================== what a form says


@pytest.mark.parametrize("make", SOURCES)
def test_both_rails_lie_on_parallel_lines(make):
    ctx, result = _solve(make())
    assert len(_assert_laid(ctx, result)) == 1


@pytest.mark.parametrize("make", SOURCES)
def test_the_form_never_changes_the_measured_relations(make):
    off, on = _features(make(), straighten=False), _features(make())
    assert form_relations(off) is off.relation_snapshot and not off.feature_snapshot.forms
    assert on.relation_snapshot == off.relation_snapshot
    (form,), sheet = on.feature_snapshot.forms, form_relations(on)
    measured, declared = (turns(r.run_corner_relations) for r in (on.relation_snapshot, sheet))
    patch_of = {e.id: (e.patch_id, e.patch_chain_id) for e in sheet.patch_chain_directional_evidence}
    for (a, b), corner in declared.items():
        if patch_of[a][0] != form.patch_id:
            assert corner == measured[a, b]
        elif any({patch_of[a][1], patch_of[b][1]} <= set(rail) for rail in form.rails):
            assert corner.kind is RunCornerKind.STRAIGHT and corner.interior_angle_sum == pi
    # Both rails are one group of the lattice of the form, whatever their directions in space.
    group = {patch_of[run][1]: line.group for p in sheet.line_lattice.patches if p.patch_id == form.patch_id
             for line in p.lines for run in line.run_ids}
    assert len({group[use] for rail in form.rails for use in rail}) == 1


def test_only_the_option_straightens_and_a_marked_bevel_takes_the_same_form():
    """The reference arch with its Face Strength marks: nothing is straightened without the option; with it the five
    strips with a curved rail get a form and the four that unfold straight as they are do not."""
    mesh = load_source_snapshot(CASES / "u_rounded_wall_noise_top.capture.json")
    off, on = _features(mesh, straighten=False), _features(mesh)
    assert len([b for b in off.feature_snapshot.bevels if b.reading_index is not None]) == 9
    assert off.feature_snapshot.forms == () and form_relations(off) is off.relation_snapshot
    assert [f.patch_id[11:] for f in on.feature_snapshot.forms] == ["f35", "f36", "f71", "f73", "f96"]


# =========================================================================== bevels by their roles


def _arc():
    """A synthetic sector with a slanted bevel leaf along each of its sides and a wall across each bevel."""
    src = make_flat_strip_with_flaps_source(
        lambda s, t: ((1. + .3 * t) * cos(pi / 2 * s), (1. + .3 * t) * sin(pi / 2 * s)), 4, 1)
    points = {v.id: v.position for v in src.vertices.values()}
    faces = {f.id: f.vertex_ids for f in src.faces.values()}
    seams = [src.edges[m.target_id].vertex_ids for m in src.marks]
    groups, rails = [], []

    def chain(*vertices):
        return tuple(f"e_{min(a, b)}_{max(a, b)}" for a, b in zip(vertices, vertices[1:]))

    for side, count in (("a", 4), ("b", 1), ("c", 4), ("d", 1)):
        outer = [f"{side}{i}" for i in range(count + 1)]
        for key in outer:
            x, y, z = points[key]
            points[key], points[key + "w"] = (x + .1, y + .1, z), (x + .1, y + .1, z - 1)
        for a, b in zip(outer, outer[1:]):
            faces["wall_" + a] = (b, a, a + "w", b + "w")
            seams.append((a, b))
        group = [f"flap_{side}{i}" for i in range(count)]
        inner = [faces[f][1] for f in group] + [faces[group[-1]][0]]
        groups.append(frozenset(group))
        rails.append(("OPEN", chain(*inner), chain(*outer), chain(inner[0], outer[0]), chain(inner[-1], outer[-1])))
    return _mesh("arc", points, faces, seams), dict(strips=tuple(groups), rails=tuple(rails))


@pytest.mark.parametrize("straighten", (False, True))
def test_bent_bevels_bound_by_role_are_straightened_with_their_owner(straighten):
    """The second mesh with bent bevels by role beside the user's rounded wall; it is synthetic."""
    source, roles = _arc()
    base = _context(source)
    binding = bind_bevels(base, **roles, junctions=(), contacts=())
    ctx = run_pass_2_features(replace(base, bound_bevel_roles=binding.feature_roles), FeatureOptions(straighten_strips=straighten))
    plan = plan_quilts(run_pass_3_filters(ctx, FilterOptions(world_up=(0., 0., 1.))), binding)
    result = solve_quilts(plan, structural_rows=True)[0]
    forms = _assert_laid(plan.context, result)
    owner = {face: patch for patch, p in ctx.topology_snapshot.patches.items() for face in p.source_face_ids}
    assert {f.patch_id for f in forms} == ({owner[f] for f in ("f0_0", "flap_a0", "flap_c0")} if straighten else set())


def test_a_closed_bevel_and_one_without_a_reading_have_no_form():
    ring = _features(load_source_snapshot(CASES / "b_ring_s1.capture.json")).feature_snapshot
    assert any(b.is_closed for b in ring.bevels) and ring.forms == ()
    quad = {"f0": ("a", "b", "c", "d")}
    mesh = _mesh("quad", dict(a=(0, 0, 0), b=(1, 0, 0), c=(1, 1, 0), d=(0, 1, 0)), quad, ())
    marked = replace(mesh, faces={k: replace(f, face_strength=SourceFaceStrength.MEDIUM) for k, f in mesh.faces.items()})
    lone = _features(marked).feature_snapshot
    assert [b.reading_index for b in lone.bevels] == [None] and lone.forms == ()


def test_a_bevel_by_structure_alone_is_a_candidate_and_has_no_form():
    """Asked of the function: every bent bevel by structure of the corpus is also a strip by its own shape."""
    ctx = _features(load_source_snapshot(CASES / "u_rounded_wall_noise_top.capture.json"))
    bevels = ctx.feature_snapshot.bevels
    guessed = tuple(replace(b, source=BevelEvidenceSource.STRUCTURE) for b in bevels)
    found = [declared_forms(ctx.topology_snapshot, ctx.source_snapshot, {}, some, frozenset()) for some in (bevels, guessed)]
    assert found[0] and found[1] == ()


# =========================================================================== what the solver shares


@pytest.mark.parametrize("inner", (0., 1e-5, .001, .01, .04, .08))
def test_a_sharp_corner_of_a_rail_never_turns_the_rail_back(inner):
    """Two legs at a right angle, the inner rail with a short step at the corner: every step keeps its share."""
    width, h, i, at = .08, .04 / sqrt(2), inner / sqrt(2), (2., 1.5, 1., .5)
    outer = [*((x, -width, 0.) for x in at), (h - width, -width, 0.), (-width, h - width, 0.), *((-width, y, 0.) for y in at[::-1])]
    corner = [(i, 0., 0.), (0., i, 0.)] if inner else [(1e-6, 0., 0.), (0., 1e-6, 0.)]
    ctx, result = _solve(_strip([outer, [*((x, 0., 0.) for x in at), *corner, *((0., y, 0.) for y in at[::-1])]]))
    form, = _assert_laid(ctx, result)
    assert not result.uv_cut_chain_ids  # a run of a rail lies in the region of the neighbour in pass 1: it holds both ends
    steps, _ = _steps(ctx, result, form)
    short = min((sorted(map(abs, side))[0] / abs(sum(side)) for side in steps))
    assert short == pytest.approx(sqrt(2) * corner[0][0] / (4. + sqrt(2) * corner[0][0]), rel=.01) or inner >= .04


@pytest.mark.parametrize("skew, cuts", ((-12., 1), (-6., 1), (-4., 1), (0., 0), (2., 0), (4., 0), (6., 0), (12., 0)))
def test_a_slightly_skewed_end_does_not_refuse_the_form(skew, cuts):
    """The end is square to the rails within the corner tolerance. Its neighbour is not a rectangle: where it lies in
    no region of pass 1 it holds no end, and that end is left."""
    rows = [[(r * cos(pi / 24 * i), r * sin(pi / 24 * i), 0.) for i in range(13)] for r in (3., 3.45)]
    rows[1][0] = (3.45, .45 * tan(skew * pi / 180), 0.)
    ctx, result = _solve(_strip(rows))
    _assert_laid(ctx, result)
    assert list(result.uv_cut_chain_ids) == (['chain:e_p0_0_p1_0'] if cuts else [])


@pytest.mark.parametrize("taper, cuts", ((0., 0), (.004, 0), (.006, 2), (.4, 2)))
def test_a_strip_between_two_widths_leaves_both_neighbours(taper, cuts):
    """The limit is the drift of the sheet, 1 mm per metre of the longer rail (5.4 m)."""
    from scaffold_core.tests.test_strip_profile import _sector
    ctx, result = _solve(_sector(False, taper))
    _assert_laid(ctx, result)
    assert len(result.uv_cut_chain_ids) == cuts


def test_a_strip_leaves_the_junction_that_ties_it_to_nothing():
    """Three of the five strips of the reference arch end at a bevel junction without a right corner."""
    ctx, result = _solve(load_source_snapshot(CASES / "u_rounded_wall_noise_top.capture.json"))
    assert len(_assert_laid(ctx, result)) == 5
    leaving = [d for d in result.assembly.decisions if d.outcome.value == "LEAVING_STRIP"]
    assert leaving and all(d.gate_accepted for d in leaving)


def test_measured_lengths_stay_and_the_form_takes_what_they_leave():
    """A developable band on the outer rail measures it: the rail takes that length, the band is not deformed."""
    ctx, result = _solve(make_ring_sector_between_quads_with_band_source())
    form, = _assert_laid(ctx, result)
    chains, uses = ctx.geometry_facts.chain_facts, ctx.topology_snapshot.patch_chains
    measured = {sum(chains[uses[use].chain_id].length for use in rail) for rail in form.rails
                if uses[rail[0]].chain_id in result.stitched_chain_ids}
    steps, _ = _steps(ctx, result, form)
    assert len(measured) == 1 and abs(sum(steps[0])) == pytest.approx(measured.pop(), rel=1e-9)
    assert result.residual_max < 1e-9


def _shape(ctx, result):
    """Quilts, cuts, outcomes and, for every form, the distances between the pins of its patch."""
    found = {}
    for form in ctx.feature_snapshot.forms:
        place = {v.source_vertex_id: v.uv for v in result.vertices if v.pinned and v.patch_id == form.patch_id}
        names = sorted(place)
        found[form.patch_id] = [hypot(place[a][0] - place[b][0], place[a][1] - place[b][1]) for a in names for b in names]
    return (sorted(sorted(i.patch_ids) for i in result.assembly.islands), sorted(result.uv_cut_source_edge_ids),
            sorted((o.patch_id, o.status, o.reason) for o in result.form_outcomes)), found


@pytest.mark.parametrize("name", ("arch", "ring", "two quads", "band", "refused", "arc of bevels"))
def test_the_order_of_the_rows_of_the_mesh_decides_nothing(name):
    source = {"arch": lambda: load_source_snapshot(CASES / "u_rounded_wall_noise_top.capture.json"),
              "ring": make_cut_annulus_source, "two quads": make_ring_sector_between_quads_source,
              "band": make_ring_sector_between_quads_with_band_source, "refused": make_marked_cut_ring_source,
              "arc of bevels": lambda: _arc()[0]}[name]()
    said, lengths = _shape(*_solve(source))
    assert lengths
    for seed in range(4):
        def mixed(rows):
            keys = list(rows)
            Random(seed).shuffle(keys)
            return {key: rows[key] for key in keys}

        other = replace(source, **{kind: mixed(getattr(source, kind)) for kind in ("vertices", "edges", "faces")})
        again, moved = _shape(*_solve(other))
        assert again == said
        for patch, found in lengths.items():
            assert moved[patch] == pytest.approx(found, abs=1e-9)


# =========================================================================== refusals by name


def _between_bands():
    """A ring sector with a cylinder wall on each rail; every wall measures its own rail."""
    n, points, faces, seams = 8, {}, {}, []
    for r in (1, 2):
        points.update((f"p{r}_{i}", (r * cos(pi / 2 * i / n), r * sin(pi / 2 * i / n), 0.)) for i in range(n + 1))
        points.update((f"w{r}_{i}", (*points[f"p{r}_{i}"][:2], -1.)) for i in range(n + 1))
    for i in range(n):
        faces[f"f{i}"] = (f"p1_{i}", f"p2_{i}", f"p2_{i+1}", f"p1_{i+1}")
        faces[f"i{i}"] = (f"p1_{i}", f"p1_{i+1}", f"w1_{i+1}", f"w1_{i}")
        faces[f"o{i}"] = (f"p2_{i+1}", f"p2_{i}", f"w2_{i}", f"w2_{i+1}")
        seams += [(f"p1_{i}", f"p1_{i+1}"), (f"p2_{i}", f"p2_{i+1}")]
    return _mesh("bands", points, faces, seams)


def _sewn(source):
    """Every seam of the sheet sewn, as the bevels join does, then the skeleton."""
    from scaffold_core.user_filters.model import FilterSnapshot, SeamDirective, SeamDirectiveKind
    ctx = _features(source)
    joins = tuple(SeamDirective(a.chain_id, a.first_patch_id, a.second_patch_id, SeamDirectiveKind.JOIN, "test")
                  for a in ctx.relation_snapshot.patch_adjacencies.values())
    ctx = replace(ctx, filter_snapshot=FilterSnapshot(FilterOptions(), directives=joins))
    return ctx, run_skeleton_solve(ctx)


def test_a_form_between_two_measured_lengths_is_refused_by_name():
    assert _assert_laid(*_sewn(make_ring_sector_between_quads_with_band_source()))
    ctx, result = _sewn(_between_bands())
    form, = ctx.feature_snapshot.forms
    assert len(result.assembly.islands) == 1
    assert [(o.patch_id, o.status, o.reason) for o in result.form_outcomes] == [
        (form.patch_id, "REFUSED", "CONTRADICTS_MEASURED_LENGTHS")]
    # The patch keeps its measured shape: the layout is the one without the form.
    plain = run_skeleton_solve(replace(ctx, feature_snapshot=replace(ctx.feature_snapshot, forms=())))
    assert result.vertices == plain.vertices and not result.axis_parallel_violations


def test_a_rail_the_lattice_does_not_tie_is_refused_by_name():
    ctx = _features(make_cut_annulus_source())
    form, = ctx.feature_snapshot.forms
    # One rail named twice: the records of the form hold one line, so no line lies opposite another.
    twice = replace(form, rails=(form.rails[0], form.rails[0]))
    untied = replace(ctx, feature_snapshot=replace(ctx.feature_snapshot, forms=(twice,)))
    (outcome,) = run_skeleton_solve(untied).form_outcomes
    assert (outcome.status, outcome.reason) == ("REFUSED", "NOT_TIED_TO_THE_LATTICE")
    assert [o.status for o in run_skeleton_solve(ctx).form_outcomes] == ["APPLIED"]


def test_a_form_whose_rails_would_run_back_is_refused_by_name(monkeypatch):
    """A guard: no mesh of the corpus reaches it, so the lengths are asked backwards here."""
    ctx, asked = _features(make_cut_annulus_source()), skeleton._asked_lengths
    monkeypatch.setattr(skeleton, "_asked_lengths", lambda *a: {
        axis: [(start, end, -offset, weight) for start, end, offset, weight in rows] for axis, rows in asked(*a).items()})
    (outcome,) = run_skeleton_solve(ctx).form_outcomes
    assert (outcome.status, outcome.reason) == ("REFUSED", "RAIL_COLLAPSES")


def test_a_form_whose_pins_the_relief_took_says_so():
    ctx, result = _solve(make_cut_annulus_source())
    for change, reason in ((dict(station_axis=(0., 0., 1.)), "RELIEF_STATIONS"), (dict(profile_grid_pinned=True), "PROFILE_GRID")):
        taken = replace(result, constraints=tuple(replace(s, **change) for s in result.constraints))
        assert [(o.status, o.reason) for o in taken.form_outcomes] == [("REPLACED", reason)]


def test_the_uv_graph_shows_what_became_of_a_form():
    from scaffold_core.pipeline.display.uv_graph import build_uv_graph
    for source, state in ((make_ring_sector_between_quads_with_band_source(), "APPLIED"), (_between_bands(), "REJECTED")):
        ctx, result = _sewn(source)
        graph = build_uv_graph(ctx, None, result)
        node, = (n for n in graph["nodes"] if n["label"] == "STRAIGHT_FORM")
        assert node["state"] == state and node["attrs"]["reason"] == result.form_outcomes[0].reason
