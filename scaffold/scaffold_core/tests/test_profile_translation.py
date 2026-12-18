"""
Layer: tests

Rules:
- Layer 2 measures a ladder reading against a translation of its first
  profile; Layer 4 decides each measure by the structural tolerance (rule C).
- Each measure keeps its own base: a change of the profile over the profile,
  never over the rail; the tilt of a segment as its own angle.
- No production logic here.
"""

from math import cos, radians, sin
from struct import pack, unpack
from types import SimpleNamespace

import pytest

from scaffold_core.layer_2_geometry.profile_translation import ProfileTranslation, profile_translation
from scaffold_core.layer_3_relations.roundoff import structural_match
from scaffold_core.layer_4_features.transitions import _profile_reason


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
