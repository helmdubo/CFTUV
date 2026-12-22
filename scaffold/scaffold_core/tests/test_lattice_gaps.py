"""
Layer: tests

Rules:
- Phase I of the lattice programme: every gap between the relations of the
  code and the lattice scheme is an executable red test, xfail(strict=True)
  with its phase, slice, goal and source. A green test here is a closed gap.
- Read only relations, structures and L4 records (passes 0-2, Layer 3
  line_lattice). Quilts, pins, skeleton signs and UV are phase II and III
  (test_lattice_gaps_planner).
- Only an AssertionError of the goal is an expected failure. A broken premise,
  a mesh outside the envelope R <= 3000 or a broken import fails for real.
- Every compared case keeps the residuals the code decides at least 0.3 tau
  from tau (a premise): rule C makes no promise nearer, so no gap is set there.
- The goal names the expected value, not only its invariance.
- A tie fixture puts first in source order a line whose id is the larger, so
  source order and the order of ids give different answers.
- The tolerance decides a relation; uncertainty only marks UNCERTAIN (LAT-3).
- A tie within tolerance is recorded and decided by source order; a rule that
  changes a relation names its outcome (LAT-4).
- No production logic here.
"""

import sys
from collections import Counter, defaultdict
from dataclasses import fields, replace
from math import cos, fsum, isclose, pi, radians, sin, tan
from types import SimpleNamespace

import pytest

from scaffold_core.layer_3_relations import line_lattice
from scaffold_core.layer_3_relations.chain_refinement import side_status_index
from scaffold_core.layer_3_relations.line_lattice import LatticeRelationKind
from scaffold_core.layer_3_relations.loop_sides import loop_sides
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_3_relations.roundoff import STRUCTURAL_TOLERANCE, structural_match
from scaffold_core.layer_5_runtime.frame_free import chord_errors, island_groups
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.display.inspection import inspect_lattice
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.chain_shape_surfaces import make_folded_strip_with_cap_source
from scaffold_core.tests.fixtures.lattice_meshes import make_box_corner_source, make_saddle_source
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_lattice_invariance import (
    _bent_ring, _chamfered, _exact_ring, _f32, _stair, clear_of_tau, envelope_ratio, enveloped, lattice_faults, lattice_of,
    moved, patch_lattice, premise, relation_signature, relations, solve,
)
from scaffold_core.tests.test_noisy_hinges import _ring
from scaffold_core.tests.test_rounded_paths import _rounded

MICRON = 1.e-6


def _signature(source, what=""):
    """relation_signature of a mesh whose decided residuals all lie clear of tau (a premise)."""
    return clear_of_tau(lambda s: relation_signature(relations(s)), source, what)


def _differing(reference, cases):
    """The cases whose value differs from the reference, for a readable failure."""
    return {case: value for case, value in cases.items() if value != reference}


def _fields(signature, *keys):
    return {key: signature[key] for key in keys}


# =========================================================================== LAT-3: tolerance decides a relation


# Closed by LAT-3 (rule C), was red: the same L4 FRAME_TRANSFER records under noise up to 10 um inside the envelope
# R <= 3000 [K1; profile_translation declines VARIABLE_PROFILE by its float32_radius budget]
def test_bent_wall_ring_keeps_its_frame_transfer_records():
    def records(*case):  # R reaches 240 at 200 m
        return list(_signature(_bent_ring(*case), f"{case}")["features"])

    reference = records(0, 0, 0.)
    premise([r[:2] for r in reference] == [("Transition", "patch:seed:f0")],
            "the bent wall has one transfer")
    cases = {(um, seed, offset): records(um, seed, offset)
             for um in (1, 10) for seed in (200, 201) for offset in (0., 64., 200.)}
    assert _differing(reference, cases) == {}


# Closed by LAT-3 (rule C), was red: the same surface links and closed lines far from the origin as at it, inside
# the envelope R <= 3000 [K3'; surface_paths: an UNCERTAIN link yields no CONTINUES]
@pytest.mark.parametrize("rows,microns,seed", [(4, 10, 14), (4, 10, 17), (4, 10, 23)])
def test_noisy_ring_keeps_its_links_and_closed_lines_far_from_the_origin(rows, microns, seed):
    # 100 um puts link residuals at 0.7-1.3 tau and moves them by 0.13 tau: no target there.
    near, far = (_signature(_ring(rows, microns, seed, offset).source_snapshot, f"at {offset} m")
                 for offset in (0., 200.))  # R 470
    premise(sum(status == "CLOSED" for status, _ in near["spines"]) == 2, "two closed lines at the origin")
    assert _fields(far, "links", "spines") == _fields(near, "links", "spines")


ARC = ("shapes", "bridged", "lattice")  # the arc, its bridged corners and the lattice they support


# Closed by LAT-3 (rule C), was red: a rounding of 2-3 cm segments keeps its shapes, bridged corners and lattice
# inside the envelope R <= 3000 [KS; patch_chain_shape tangent arc UNCERTAIN, residual 0.1-0.6 tau, error 0.8-1.3
# tau]
@pytest.mark.parametrize("k,radius,offset,zone", [
    (4, .064, 30., (2000., 3000.)),  # four 2.5 cm segments a quarter
    (2, .039, 16., (1000., 2000.)),  # a 4 cm rounding of 3 cm segments, the zone of the real scenes
])
def test_rounding_of_centimetre_segments_keeps_its_arc_inside_the_envelope(k, radius, offset, zone):
    source = _rounded(k, .3, radius=radius).source_snapshot
    near = _signature(moved(source), "at the origin")
    premise(len(near["bridged"]) == 4, "four bridged corners at the origin")
    cases = {}
    for degrees, microns in ((0., 0), (13., 0), (0., 1)):
        placed = moved(source, degrees, offset, microns, 5)
        premise(zone[0] <= envelope_ratio(placed) <= zone[1], f"R = {envelope_ratio(placed):.0f} lies in {zone}")
        cases[degrees, microns] = _fields(_signature(placed, f"{degrees} deg, {microns} um"), *ARC)
    assert _differing(_fields(near, *ARC), cases) == {}


# Closed by LAT-3 (rule C), was red: the 0.6 m rounded profile keeps its shapes, bridged corners and lattice rotated
# or noisy at R 760-2240 inside the envelope R <= 3000 [K2; patch_chain_shape tangent arc UNCERTAIN]
@pytest.mark.parametrize("k", (2, 4, 6))
def test_rounded_profile_keeps_its_arc_rotated_or_noisy_inside_the_envelope(k):
    source = _rounded(k, .3).source_snapshot
    near = _signature(moved(source), "at the origin")
    premise(len(near["bridged"]) == 4, "four bridged corners at the origin")
    cases = {(degrees, microns): _fields(_signature(moved(source, degrees, 200., microns, 5), f"{degrees} deg"), *ARC)
             for degrees, microns in ((13., 0), (0., 10))}
    assert _differing(_fields(near, *ARC), cases) == {}


def _side_status(context):
    """Side status of the uses through source vertex 1, the middle of the bottom of wall f0."""
    facts = context.geometry_facts.chain_facts
    status = side_status_index(context)
    return {u.id: status[u.id] for u in context.topology_snapshot.patch_chains.values()
            if "1" in facts[u.chain_id].source_vertex_run}


def _bend_status(rise, offset):
    """Side status of the bottom of wall f0 whose middle vertex rises by `rise` in the wall plane."""
    source = _ring(2, 0, 0, offset).source_snapshot
    x, y, z = source.vertices["1"].position
    bent = replace(source.vertices["1"], position=_f32((x, y, z + rise)))
    source = enveloped(replace(source, vertices={**source.vertices, "1": bent}))
    return clear_of_tau(lambda s: _side_status(run_pass_1_relations(run_pass_0(s))), source, f"{rise} m at {offset} m")


# Closed by LAT-3 (rule C), was red: a side bent by 5-20 um (0.05-0.2 tau) is a LINE at every translation inside the
# envelope R <= 3000 [R1; chain_refinement.line_precision decides by roundoff_match, not by tau]
def test_side_status_of_a_micron_bend_does_not_depend_on_translation():
    offsets = (0., 64., 200.)
    turned_ = {offset: set(_bend_status(1.e-3, offset).values()) for offset in offsets}
    premise(turned_ == dict.fromkeys(offsets, {"SIDE_TURNS"}), f"a 1 mm bend turns the side: {turned_}")
    cases = {(rise, offset): _bend_status(rise * MICRON, offset) for rise in (5, 10, 20) for offset in offsets}
    premise(all(cases.values()), "the bent side is found")
    assert {case: status for case, status in cases.items() if set(status.values()) != {"LINE"}} == {}


def _bent_side(rise, offset):
    """Side status, (turn, error) and mark of the bottom of wall f0 bent by `rise`, its residual near tau on purpose."""
    source = _ring(2, 0, 0, offset).source_snapshot
    x, y, z = source.vertices["1"].position
    bent = replace(source.vertices["1"], position=_f32((x, y, z + rise)))
    context = run_pass_1_relations(run_pass_0(enveloped(replace(source, vertices={**source.vertices, "1": bent}))))
    status = _side_status(context)
    premise(len(status) == 1, "one use walks the bent side")
    (use, side), = status.items()
    piece, = [p for p in context.relation_snapshot.patch_chain_shape_relations if p.patch_chain_id == use]
    (turn, error), = piece.measured_turns
    return side, abs(turn), error, getattr(piece, "uncertain", None)


# Closed by LAT-3 (rule C), was red: negative control of rule C, a residual in (tau, tau + error] gives no relation
# and one in [tau - error, tau] gives it with the UNCERTAIN mark: the error never widens tau [structural_match
# returns None in the band; chain_refinement.line_precision decides by roundoff_match]
def test_the_error_only_marks_and_never_widens_the_tolerance():
    tau = STRUCTURAL_TOLERANCE
    cases = {band: structural_match(residual * tau, .6 * tau) for band, residual in (("above", 1.3), ("below", .7))}
    for rise, band in ((130, "above"), (70, "below")):  # at 200 m the error is 0.62 tau, R 235
        side, residual, error, mark = _bent_side(rise * MICRON, 200.)
        low, high = (tau, tau + error) if band == "above" else (tau - error, tau)
        premise(low < residual <= high and abs(residual - tau) >= .2 * tau,
                f"{rise} um: residual {residual / tau:.3f} tau, error {error / tau:.3f} tau, band {band}")
        cases[band] = cases[band], side, mark
    assert cases == {"above": (False, "SIDE_TURNS", True), "below": (True, "LINE", True)}


# Closed by LAT-3 (rule C), was red: no L4 record on a flat ring for noise up to 10 um inside the envelope R <= 3000
# [L4F; a noisy flat wall is read as a FRAME_TRANSFER ladder by profile_translation]
def test_flat_ring_keeps_the_same_frame_transfer_records_under_noise_and_translation():
    def records(*case):
        return list(_signature(_ring(2, *case).source_snapshot, f"{case}")["features"])

    reference = records(0, 0)
    premise(reference == [], "the exact flat ring has no L4 record")
    cases = {(um, seed, offset): records(um, seed, offset)
             for um in (1, 10) for seed in (11, 61) for offset in (0., 64., 200.)}
    assert _differing(reference, cases) == {}


# =========================================================================== LAT-4: ties, raw values, silent rules


def _leaning_quad(degrees, width=3., height=2.):
    """A 2 x 2 quad wall whose right side leans by `degrees` in its own plane."""
    lean = tan(radians(degrees))
    points = {f"{i}{j}": (width * i / 2 + height * j / 2 * lean * i / 2, 0., height * j / 2)
              for i in range(3) for j in range(3)}
    faces = [(f"{i}{j}", f"{i + 1}{j}", f"{i + 1}{j + 1}", f"{i}{j + 1}") for j in range(2) for i in range(2)]
    return _mesh("lean", points, faces)


def test_the_chord_veto_never_drops_a_right_corner_line_silently():
    # K6, closed by LAT-4: the chord veto is of Layer 5 (frame_free.island_groups), which names each corner it
    # leaves out (RIGHT_CORNER_VETOED, test_support_axes) and ties every other.
    context = relations(_leaning_quad(.5))
    relations_ = context.relation_snapshot
    corners = relations_.run_corner_relations
    premise(len(corners) == 4 and all(c.kind is RunCornerKind.RIGHT for c in corners),
            "Layer 3 reads four right corners")
    patch, = {e.patch_id for e in relations_.patch_chain_directional_evidence}
    lattice = patch_lattice(context, patch)
    premise(set(lattice.values()) == {0, 1}, "the patch lattice, which reads no chord, groups every line")
    # island_groups over the same lines as the Layer 5 island calls it: chords within its drift veto a corner.
    runs = tuple(e for e in relations_.patch_chain_directional_evidence if e.patch_id == patch)
    line_of = {run: line for line in lattice for run in line}
    lengths = {line: fsum(e.length for e in runs if e.id in line) for line in lattice}
    drift = STRUCTURAL_TOLERANCE * max(e.length for e in runs)  # the solver uses 1e-3 per span
    chords = {run for run, error in chord_errors(runs, context.geometry_facts).items() if error <= drift}
    ends = [(c.first_directional_evidence_id, c.second_directional_evidence_id) for c in corners]
    for measured in ((), chords):  # nothing disproves a corner; the chords disprove two
        notes = []
        groups = island_groups(runs, line_of, lengths, corners, (), notes, chords=measured, drift=drift,
                               direction_by_run=relations_.line_lattice.direction_by_run, flat={patch})
        kept = [pair for pair in ends if not any(f"{' / '.join(pair)}:" in note for note in notes)]
        assert len(ends) - len(kept) == len(notes) == (2 if measured else 0)
        # Both lines of every corner that is not named have an axis, and not the same one.
        assert all({groups.get(line_of[a]), groups.get(line_of[b])} == {"AXIS_A", "AXIS_B"} for a, b in kept)
    # And the island (Layer 5): the veto names each right corner its chords leave out, in its skeleton (INFO).
    from scaffold_core.layer_5_runtime.frame_free import RIGHT_CORNER_VETOED
    _, _, result = solve(_leaning_quad(.5))
    skeleton, = result.skeletons
    named = [d for d in skeleton.diagnostics if d.startswith(RIGHT_CORNER_VETOED)]
    pairs = [f"{c.first_directional_evidence_id} / {c.second_directional_evidence_id}" for c in corners]
    assert len(named) == 2 and all(sum(pair in d for pair in pairs) == 1 for d in named)


SOURCE_ORDER = (5, 6, 7, 8, 1, 2, 3, 4)  # the first rectangle in source order has the larger ids


def _two_rectangles(eps, first=(2., 1.)):
    """island_groups over two disconnected right-corner rectangles in SOURCE_ORDER; L1 longer by a relative eps.
    The rectangle L1-L4 is 2 x 1 m, L5-L8 has the sides first."""
    lengths = {f"L{i}": (first if i > 4 else (2., 1.))[(i + 1) % 2] for i in SOURCE_ORDER}
    lengths["L1"] *= 1 + eps
    runs = [SimpleNamespace(id=f"r{i}", length=lengths[f"L{i}"], patch_id="p", loop_id="l") for i in SOURCE_ORDER]
    corners = [SimpleNamespace(kind=RunCornerKind.RIGHT, first_directional_evidence_id=f"r{base + k + 1}",
                               second_directional_evidence_id=f"r{base + (k + 1) % 4 + 1}", interior_angle_sum=pi / 2)
               for base in (4, 0) for k in range(4)]
    roles = island_groups(runs, {f"r{i}": f"L{i}" for i in SOURCE_ORDER}, lengths, corners, (), [])
    return {line: ("AXIS_A", "AXIS_B").index(role) for line, role in roles.items()}


def test_supports_equal_within_tolerance_keep_the_support_of_source_order():
    # Closed by CUT-8a (K5): the solver ties its seed by tau.
    cases = {eps: _two_rectangles(eps) for eps in (0., 1.e-9, 6.e-8, 1.e-6)}
    premise(STRUCTURAL_TOLERANCE > 2 * 1.e-6, "every eps is within tau")
    premise(all(len(groups) == 4 for groups in cases.values()), "one rectangle is reached")
    assert _differing({"L5": 0, "L6": 1, "L7": 0, "L8": 1}, cases) == {}
    # Beyond tau there is no tie: the longer rectangle is the support.
    assert _two_rectangles(4 * STRUCTURAL_TOLERANCE) == {"L1": 0, "L2": 1, "L3": 0, "L4": 1}
    # The support is the component of the largest total length, not the one of the longest line.
    assert _two_rectangles(0., first=(1.6, 1.6)) == {"L5": 0, "L6": 1, "L7": 0, "L8": 1}


def _tied_firsts(context, source, signature):
    """Per patch, the longest lines of right corners within tau of each other: the first in source order
    (by its first source edge) and the first by id."""
    order = {edge: index for index, edge in enumerate(source.edges)}
    runs = {e.id: e for e in context.relation_snapshot.patch_chain_directional_evidence}
    pairs = [(a, b) for a, b, kind in signature["corners"] if kind == "RIGHT"]
    firsts = {}
    for patch, groups in signature["lattice"].items():
        line_of = {run: line for line in groups for run in line}
        size = {line_of[run]: fsum(runs[r].length for r in line_of[run]) for pair in pairs for run in pair
                if run in line_of}
        tied = [line for line in size if isclose(size[line], max(size.values()), abs_tol=STRUCTURAL_TOLERANCE)]
        if len(tied) > 1:
            firsts[patch] = (min(tied, key=lambda line: min(order[e] for r in line for e in runs[r].source_edge_ids)),
                             min(tied, key=min))
    return firsts


@pytest.mark.parametrize("mesh,degrees,offset,microns,seed", [
    ("stair", 40., 0., 0, 0), ("stair", 13., 64., 0, 0), ("stair", 0., 0., 1, 6), ("ring", 13., 0., 0, 0),
])
def test_tied_supports_keep_their_lattice_labels(mesh, degrees, offset, microns, seed):
    # Closed by LAT-4: of sides that tie in length the first in source order (its smallest Layer 0 edge index,
    # an input of the lattice since then) is the support (group 0), under rotation and 1 um noise.
    # The stair is listed with its edges reversed, so its right side comes first in source order; in the ring
    # the side 0:1 of each 3 x 3 m wall comes first. Either has the larger id of its tie.
    source = replace(_stair(3., 1., 3., 0.), edges=dict(reversed(_stair(3., 1., 3., 0.).edges.items()))) \
        if mesh == "stair" else _exact_ring()
    context = relations(moved(source))
    reference = relation_signature(context)
    premise([f for f in lattice_faults(context, reference) if f[1] == "no group"] == [],
            "every line of a right corner has a group")
    firsts = _tied_firsts(context, source, reference)
    premise(any(first != by_id and reference["lattice"][patch][first] != reference["lattice"][patch][by_id]
                for patch, (first, by_id) in firsts.items()),
            "source order and ids pick lines of different groups")
    actual = _signature(moved(source, degrees, offset, microns, seed))  # R 230 at 64 m
    supports = {case: {patch: signature["lattice"][patch][first] for patch, (first, _) in firsts.items()}
                for case, signature in (("reference", reference), ("placed", actual))}
    assert supports == {case: dict.fromkeys(firsts, 0) for case in supports}
    assert actual["lines"] == reference["lines"]
    assert actual["lattice"] == reference["lattice"]


def _tier_boundary():
    """A flat polygon. Two of its sides lie 0.12 rad apart and one is longer by the line tolerance, so float32 puts
    them in one length tier or in two; the side between them is within the corner tolerance of both."""
    x, y, points = 0., 0., [(0., 0., 0.)]
    for length, angle in ((1., .06), (.6, .8), (.5, 0.), (1.5, 2.2), (1. / (1. - 1.e-4), pi - .06)):
        x, y = x + length * cos(angle), y + length * sin(angle)
        points.append((x, y, 0.))
    names = [f"v{i}" for i in range(len(points))]
    return _mesh("tier", dict(zip(names, points)), [tuple(names)])


def test_a_parallel_at_the_length_tier_of_its_anchor_is_marked_where_it_changes():
    source, found = _tier_boundary(), []
    for degrees in (0., 13., 40., 77.):
        for offset in (0., 1., 3., 8.):
            lattice = relations(moved(source, degrees, offset)).relation_snapshot.line_lattice
            found.append({frozenset((r.first_run_id, r.second_run_id)): r.uncertain for patch in lattice.patches
                          for r in patch.relations if r.kind is LatticeRelationKind.PARALLEL})
    premise(len({frozenset(parallels) for parallels in found}) > 1, "the anchor of the class changes")
    assert not [(pair, a, b) for a in found for b in found for pair in a.keys() - b.keys() if not a[pair]]


# =========================================================================== LAT-5: one graph of lines


def _stored_lattice(context):
    """The lattice the relation snapshot stores (G0 DD-56)."""
    return context.relation_snapshot.line_lattice


# The spine links, the overlay and the inspection read one stored lattice, built from the final records.
@pytest.mark.parametrize("make", [make_box_corner_source, make_saddle_source, lambda: _chamfered(1.5e-4)])
def test_relation_snapshot_stores_the_line_lattice(make):
    context = run_pass_1_relations(run_pass_0(enveloped(make())))
    stored = _stored_lattice(context)
    assert stored is not None
    computed = lattice_of(context)
    assert stored == computed
    # Negative control: a snapshot built without the Layer 0 source stores none.
    from scaffold_core.layer_3_relations.build import build_relation_snapshot
    assert build_relation_snapshot(context.topology_snapshot, context.geometry_facts).line_lattice is None


# The predicates a link status was measured with in surface_paths before LAT-5: tau for straight and right.
LINK_MEASURES = ("structural_match", "angle_kind", "nearest_right", "uncertain_near", "line_precision")


def _counted(monkeypatch, calls, name, original, label=None):
    """Count the calls of one function under every name it has in scaffold_core."""
    def counting(*args, **kwargs):
        calls[label or name] += 1
        return original(*args, **kwargs)

    for module_name, module in list(sys.modules.items()):
        if (module_name.startswith("scaffold_core.") and not module_name.startswith("scaffold_core.tests")
                and module.__dict__.get(name) is original):
            monkeypatch.setattr(module, name, counting)


# LAT-5 tried to close the two spine gaps below (branch claude/lattice-lat5-one-graph-attempt): with the link a
# lattice relation, the strictness of a spine became the exactness of one local angle, the fan of a vertex, which
# noise breaks. LAT-6a closes them with the measure of the closure on a long base: the lattice closes each
# carrying STRAIGHT or RIGHT pair on the chords of its two runs (LatticeClosure), and a spine link reads it.


def test_chain_structure_builds_no_line_graph_of_its_own(monkeypatch):
    context = relations(make_saddle_source())
    calls = Counter()
    _counted(monkeypatch, calls, "mesh_lattice", line_lattice.mesh_lattice)
    _counted(monkeypatch, calls, "_steps", line_lattice._steps)
    paths = sys.modules["scaffold_core.layer_3_relations.surface_paths"]
    for name in LINK_MEASURES:
        if callable(paths.__dict__.get(name)):
            monkeypatch.setattr(paths, name, (lambda name, f: lambda *a, **k: (calls.update((name,)), f(*a, **k))[1])(
                f"surface_paths.{name}", paths.__dict__[name]))
    structure = inspect_chain_structure(context)
    premise(structure.links, "the saddle has links")
    assert calls == Counter()


STRAIGHT_LINKS = ("CONTINUES", "AMBIGUOUS")  # a straight continuation, ambiguous when shared
BETWEEN_LINES = (*STRAIGHT_LINKS, "ORTHOGONAL", "TURN")  # the statuses of a link between two lines


def _link_relations(context, structure, mesh):
    """Each link between two lines with the lattice relation of its terminal runs: CORNER inside the patch,
    ACROSS_HINGE or AT_NODE through its hinge."""
    spans = context.relation_snapshot.patch_chain_spans
    pairs = defaultdict(list)
    for found in mesh.node_relations.values():
        for r in found:
            pairs[frozenset((r.first_run_id, r.second_run_id))].append(r)
    out = []
    for link in structure.links:
        if link.status not in BETWEEN_LINES:
            continue
        before = link.before_span or spans[link.before.id][-1]
        after = link.after_span or spans[link.after.id][0]
        kinds = (LatticeRelationKind.CORNER,) if link.hinge is None else (
            LatticeRelationKind.ACROSS_HINGE, LatticeRelationKind.AT_NODE)
        found = [r for r in pairs[frozenset((before.directional_evidence_ids[-1], after.directional_evidence_ids[0]))]
                 if r.kind in kinds and (link.hinge is None or r.hinge_chain_id in (None, link.hinge))]
        out.append((link, found[0] if len(found) == 1 else None))
    return out


@pytest.mark.parametrize("make,kinds,inexact", [
    (make_saddle_source, {RunCornerKind.RIGHT}, True),  # a carrying RIGHT whose closure is not exact: a TURN
    (make_folded_strip_with_cap_source, {None}, False),  # None: a pair at a node that carries nothing
])
def test_spine_links_are_the_lattice_relations(make, kinds, inexact):
    """A link between two lines reads the lattice relation of its two end runs (LAT-6a): a positive link (a
    straight continuation or ORTHOGONAL) has a carrying relation of the same class, and a carrying STRAIGHT or
    RIGHT relation whose closure on the chords of the runs is exact by tau gives a positive link. A carrying
    relation whose closure is not exact turns: the class by tau_angle is necessary, the closure decides."""
    context = relations(make())
    mesh = context.relation_snapshot.line_lattice
    linked = _link_relations(context, inspect_chain_structure(context), mesh)
    premise(all(r is not None for _, r in linked), "every link between two lines has one lattice relation")
    premise(kinds <= {r.angle_kind if r.carries else None for _, r in linked}, f"the lattice reads {kinds}")

    def kind(r):
        return r.angle_kind if r.carries else None

    def exact(r):
        return r.carries and r.angle_kind in (RunCornerKind.STRAIGHT, RunCornerKind.RIGHT) and r.closure.exact

    premise(inexact == any(r.carries and r.angle_kind is RunCornerKind.RIGHT and not exact(r) for _, r in linked),
            f"a carrying RIGHT without an exact closure: {inexact}")
    faults = [(link.before.id, link.after.id, link.hinge, link.status, r.kind.value,
               r.angle_kind and r.angle_kind.value, r.carries) for link, r in linked
              if (link.status == "ORTHOGONAL" and kind(r) is not RunCornerKind.RIGHT)
              or (link.status in STRAIGHT_LINKS and kind(r) is not RunCornerKind.STRAIGHT)
              or (exact(r) and link.status not in (STRAIGHT_LINKS if kind(r) is RunCornerKind.STRAIGHT
                                                    else ("ORTHOGONAL",)))
              or (link.status in (*STRAIGHT_LINKS, "ORTHOGONAL") and not exact(r))]
    assert faults == []
    # Negative control: every carrying RIGHT that the closure does not make exact is a TURN, not ORTHOGONAL.
    assert all(link.status == "TURN" for link, r in linked
               if r.carries and r.angle_kind is RunCornerKind.RIGHT and not exact(r))


def _overlay_view():
    """The overlay's lattice view of the folded strip, where a pChain that is not one surface line has runs with
    a group, and its context."""
    context = relations(make_folded_strip_with_cap_source())
    view = inspect_lattice(context, inspect_chain_structure(context))
    broken = {u.id for loop in loop_sides(context) for u, status in zip(loop.uses, loop.side_status)
              if status == "NOT_ONE_SURFACE_LINE"}
    group = {run: line.group for patch in view.mesh.patches for line in patch.lines for run in line.run_ids}
    assert group
    grouped = {e.patch_chain_id for e in context.relation_snapshot.patch_chain_directional_evidence
               if group.get(e.id) is not None}
    premise(broken & grouped, "a pChain that is not one surface line has runs with a group")
    return context, view


def test_overlay_reads_the_stored_lattice():
    context, view = _overlay_view()
    assert view.mesh is _stored_lattice(context)


def test_overlay_marks_no_divergence_from_the_lattice():
    # LAT-6a: the spines read the lattice and the pChains are drawn by their DD-48 pieces; the view holds the
    # stored lattice, and nothing that compares it with another reading of the lines.
    _, view = _overlay_view()
    assert [f.name for f in fields(view)] == ["mesh"]
