"""
Layer: tests

Rules:
- Layer 2 measures a ladder reading against a translation of its first
  profile; Layer 4 decides each measure by the structural tolerance (rule C).
- Each measure keeps its own base: a change of the profile over the profile,
  never over the rail; the tilt of a segment as its own angle.
- A strip that is no translation can still unfold: face by face, every side and diagonal at its length.
- No production logic here.
"""

from dataclasses import replace
from itertools import combinations
from math import cos, dist, radians, sin
from struct import pack, unpack
from types import SimpleNamespace

import pytest

from scaffold_core.layer_2_geometry.measures import unfold_faces
from scaffold_core.layer_2_geometry.profile_translation import ProfileTranslation, profile_translation
from scaffold_core.layer_3_relations.roundoff import structural_match
from scaffold_core.layer_4_features.transitions import _profile_reason
from scaffold_core.tests.fixtures.bevel_patches import make_mitred_walls
from scaffold_core.tests.test_layer_4_bevels import _permuted
from scaffold_core.tests.test_lattice_invariance import moved


def _ladder(rows):
    """A source of float32 positions and the profile vertex ids of each row."""
    vertices = {f"r{i}p{j}": SimpleNamespace(position=unpack("fff", pack("fff", *p)))
                for i, row in enumerate(rows) for j, p in enumerate(row)}
    return SimpleNamespace(vertices=vertices), tuple(tuple(f"r{i}p{j}" for j in range(len(row)))
                                                     for i, row in enumerate(rows))


def _decide(rows):
    """The reason of Layer 4 for one reading (None for a transfer), and its measure."""
    metric = profile_translation(*_ladder(rows))
    if isinstance(metric, str):
        return metric, metric
    passed = [all(structural_match(r, e) for r, e in group) for group in (metric.stations, metric.obliquity,
                                                                           metric.bends)]
    return _profile_reason(passed), metric


@pytest.mark.parametrize("rail", [10., .5])
def test_a_profile_widening_by_5_percent_is_variable_however_long_the_rail(rail):
    # The advisor's counterexample: over the rail span a 1 cm profile 5 % wider at the end was 0.35 tau and
    # transferred; its change is 5 % of the profile, 500 tau.
    profile = ((0., 0.), (0., .005), (.005, .005))  # an L of two 5 mm legs
    rows = [[(rail * t, y * (1 + .05 * t), z * (1 + .05 * t)) for y, z in profile] for t in (0, .25, .5, .75, 1)]
    assert _decide(rows)[0] == "VARIABLE_PROFILE"
    reason, metric = _decide([[(rail * t, y, z) for y, z in profile] for t in (0, .25, .5, .75, 1)])
    assert reason is None and isinstance(metric, ProfileTranslation)
    assert (metric.rail_length, metric.profile_length) == pytest.approx((rail, .01), rel=1e-6)


def test_a_short_segment_tilted_along_the_rail_is_oblique_however_long_the_profile():
    # A 1 mm segment tilted 3 degrees along the rail, then 1 m of profile: over the whole profile it moves
    # 0.5 tau, as its own angle 520 tau. The longer base never dilutes it.
    a = radians(3)
    profile = ((0., 0., 0.), (.001 * sin(a), .001 * cos(a), 0.), (.001 * sin(a), .001 * cos(a), 1.))
    rows = [[(x + step, y, z) for x, y, z in profile] for step in (0., 1., 2.)]
    assert _decide(rows)[0] == "OBLIQUE_PROFILE"


def test_a_straight_profile_is_planar_and_a_bent_one_transfers():
    rows = [[(step, y, 0.) for y in (0., .5, 1.)] for step in (0., 1., 2.)]
    assert _decide(rows)[0] == "PLANAR"
    rows = [[(step, y, z) for y, z in ((0., 0.), (.5, .1), (1., 0.))] for step in (0., 1., 2.)]
    assert _decide(rows)[0] is None


def _strip(angle, segments, *, degrees=0., offset=0., microns=0., seed=0, bend=None, **walls):
    """The bevel strip with mitred ends between two upright walls that meet at an angle, and its faces."""
    way = radians(180. - angle)
    plan = ((-3., 0.), (0., 0.), (3. * cos(way), 3. * sin(way)))
    source, _ = make_mitred_walls(plan, segments, closed=False, **walls)
    if bend:  # the walls follow an arc of this radius in height
        vertices = {}
        for key, vertex in source.vertices.items():
            x, y, z = vertex.position
            vertices[key] = replace(vertex, position=(x, (y + bend) * cos(z / bend) - bend, (y + bend) * sin(z / bend)))
        source = replace(source, vertices=vertices)
    faces = tuple(f for f in source.faces if f.startswith("strip"))
    assert len(faces) == segments * walls.get("levels", 1)
    return moved(source, degrees, offset, microns, seed), faces


def _spans(source, faces):
    """Every side and diagonal of the faces."""
    return {pair for f in faces for pair in combinations(source.faces[f].vertex_ids, 2)}


@pytest.mark.parametrize("degrees, offset", [(0., 0.), (37., 60.)])
@pytest.mark.parametrize("levels", [1, 3])
@pytest.mark.parametrize("segments", [2, 5])
@pytest.mark.parametrize("angle", [90., 120., 270.])
def test_a_strip_with_mitred_ends_unfolds_with_every_side_and_diagonal(angle, segments, levels, degrees, offset):
    source, faces = _strip(angle, segments, levels=levels, degrees=degrees, offset=offset)
    at, laid = {k: v.position for k, v in source.vertices.items()}, unfold_faces(source, faces)
    assert laid.keys() == {v for f in faces for v in source.faces[f].vertex_ids}
    error = 1e-5 if offset else 1e-9  # float32 stores 60 m to 4 microns
    assert all(dist(laid[a], laid[b]) == pytest.approx(dist(at[a], at[b]), abs=error) for a, b in _spans(source, faces))
    for face in faces:  # face up, not mirrored
        (ax, ay, _), (bx, by, _), (cx, cy, _) = (laid[v] for v in source.faces[face].vertex_ids[:3])
        assert (bx - ax) * (cy - ay) - (by - ay) * (cx - ax) > 0.


@pytest.mark.parametrize("segments", [2, 5])
def test_a_strip_that_follows_an_arc_does_not_unfold(segments):
    assert unfold_faces(*_strip(90., segments, levels=4)) is not None
    assert unfold_faces(*_strip(90., segments, levels=4, bend=1.)) is None


def test_faces_that_share_no_edge_do_not_unfold_together():
    source, faces = _strip(90., 5)
    assert unfold_faces(source, faces[:2]) and unfold_faces(source, (faces[0], faces[2])) is None


def test_the_unfolding_starts_from_the_longest_edge_whatever_the_names_and_the_order():
    """A short edge turns its face by its own error: from the end of the strip a millimetre refuses it."""
    source, faces = _strip(90., 5, width=.02, microns=1000.)
    laid, ends = unfold_faces(source, faces), [source.faces[f].vertex_ids[:2] for f in faces]
    assert laid is not None and None in [unfold_faces(source, faces, [end]) for end in ends]
    for seed in range(5):
        other, was = _permuted(source, seed)
        own = tuple(f for f in other.faces if was[f] in faces)
        again = unfold_faces(other, own)
        name = {v: w for f in own for v, w in zip(other.faces[f].vertex_ids, source.faces[was[f]].vertex_ids)}
        assert all(dist(again[a], again[b]) == pytest.approx(dist(laid[name[a]], laid[name[b]]), abs=1e-9)
                   for a, b in combinations(again, 2))


def test_the_rails_are_measured_each_against_its_chord_and_one_against_the_other():
    square = [[(x, 0., z), (x, .1, z + .1), (x, .2, z)] for x, z in ((0., 0.), (1., 0.), (2., 0.))]

    def measured(rows):
        metric = profile_translation(*_ladder(rows))
        return [[structural_match(r, e) for r, e in group] for group in (metric.rails, metric.spread)]

    assert measured(square) == [[True, True], [True]]
    assert profile_translation(*_ladder(square[:2])).rails == ((0., pytest.approx(0., abs=1e-6)),) * 2
    kink = [row[:] for row in square]
    kink[1][2] = (1., .201, 0.)  # one rail of two leaves its chord by 1 mm on 2 m
    assert measured(kink) == [[True, False], [True]]
    both = [row[:] for row in square]
    both[1] = [(x, y + .001, z) for x, y, z in both[1]]  # both rails bend the same way: parallel, and neither straight
    assert measured(both) == [[False, False], [True]]
    wedge = [row[:] for row in square]
    wedge[1][2], wedge[2][2] = (1., .2005, 0.), (2., .201, 0.)
    assert measured(wedge) == [[True, True], [False]]
