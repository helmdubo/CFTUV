"""Layer: host field validation. Rules: use synthetic station records, no Blender or asset."""

from types import SimpleNamespace as NS

import pytest

from tools import blender_scaffold_facade as field


def test_physical_support_counts_a_reversed_second_occurrence_once():
    top = NS(chains={"a": NS(source_edge_ids=("u", "v", "w")),
                     "b": NS(source_edge_ids=("v", "u"))})
    plans = [NS(supports=[NS(chain_id="a", segment_indices=(0, 1)),
                          NS(chain_id="a", segment_indices=(2,))]),
             NS(supports=[NS(chain_id="b", segment_indices=(0, 1))])]
    assert field.physical_supports(top, plans) == {frozenset("uv"), frozenset("w")}


def _fixture():
    uses, facts, owners, v = {}, {}, {}, {}
    spans = []
    for patch, face in (field.MIRRORS | field.RETURNS).items():
        owners[face] = patch
        # All sides share source vertex names but have independent UV corners.
        for name, length, height in ([("mirror", 4., 4.)] if patch in field.MIRRORS else
                                    [("long", 3.7002, 2.), ("short", 3.7, 3.7)]):
            uid = patch + name
            uses[uid] = NS(patch_id=patch)
            first, last = uid + "a", uid + "b"
            owners[first] = owners[last] = patch
            facts[uid] = NS(segment_side_face_ids=(first, last))
            spans.extend([NS(use=uid, inherited=1., start="v0", end="v1"),
                          NS(use=uid, inherited=length - 1., start="v1", end="v2")])
            v[first, "v0"] = 1.
            v[last, "v2"] = 1. - height * .25
    context = NS(topology_snapshot=NS(patch_chains=uses), geometry_facts=NS(patch_chain_facts=facts))
    return NS(context=context, station_plans=[NS(spans=spans)]), NS(patch_by_source_face=owners), v


def test_height_uses_written_corners_and_selects_short_side_by_inherited_distance():
    plan, result, v = _fixture()
    v["P18shortb", "v2"] -= .00005
    v["P01mirrorb", "v2"] += .00001
    row = field.relief_heights(plan, result, v)
    assert len(row["returns_m"]) == 8
    assert row["returns_m"]["P18"] == pytest.approx(3.7002)
    assert row["spread_mm"] == pytest.approx(.2)
    assert row["mirror_delta_mm"] == pytest.approx(.04)


def test_missing_opposite_side_cannot_silently_change_the_measured_interval():
    plan, result, v = _fixture()
    plan.station_plans[0].spans = [s for s in plan.station_plans[0].spans if s.use != "P18short"]
    with pytest.raises(ValueError, match="P18"):
        field.relief_heights(plan, result, v)


def _report():
    records = {i: dict(verdict="WARNING", flipped=0, collapsed=0, source_degenerate=0,
                       within_patch=0, between_patches=0,
                       stretch_warning="STRETCH_LOCAL", stretch_p95=1.5) for i in range(19)}
    return dict(field.quality_metrics(records), supports=36, spread_mm=.1, mirror_delta_mm=.1)


def test_stretch_is_reported_but_does_not_reject_and_tolerance_is_inclusive():
    row = _report()
    assert row["stretch_warning"] == 19 and row["max_p95"] == 1.5
    assert not field.regressions(row)


@pytest.mark.parametrize(("metric", "bad"), [
    ("flipped", 1), ("collapsed", 1), ("within_patch", 1), ("between_patches", 1),
    ("quilts", 18), ("supports", 6), ("spread_mm", .1001), ("mirror_delta_mm", .1001),
])
def test_each_regression_alone_fails(metric, bad):
    assert field.regressions({**_report(), metric: bad}) == [metric]
