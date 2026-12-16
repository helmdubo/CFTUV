"""
Layer: tests

Rules:
- A ledge has two distinct levels at one altitude.
- Interior sites, reversed walks and both banks must agree without joining cuts.
"""

from math import sqrt

import pytest

from scaffold_core.layer_3_relations.relief import relief_families
from scaffold_core.layer_4_features.model import FeatureOptions
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.tests.fixtures.strip_patches import _mesh


def panel_case(*, ratio=1.8, closed=False, rectangular=True, reverse=False, straighten=False,
               middle=False, height=3.9):
    steps = [(0., 0.), (.4, 0.), (.4 if rectangular else .413, .021),
             (.43 if rectangular else .433, .021), (.43 if rectangular else .446, 0.), (height, 0.)]
    points, faces, seams = {}, {}, []
    for j, (z, d) in enumerate(steps):
        end = -1.5*d if closed else 0.
        rim = ((-d, end), (-d, 6.+ratio*d), (5.+1.3*d, 6.+ratio*d), (5.+1.3*d, end))
        for k, (x, y) in enumerate(rim):
            points[f"r{k}_{j}"] = (x, (y+z)/sqrt(2), (z-y)/sqrt(2))
            if j and (closed or k in (1, 2)):
                seams.append((f"r{k}_{j-1}", f"r{k}_{j}"))
        for k in range(4 if closed else 3):
            a, b = f"r{k}", f"r{(k+1)%4}"
            row = [a, b]
            if middle:
                m = f"m{k}"
                points[f"{m}_{j}"] = tuple((x+y)/2 for x, y in zip(points[f"{a}_{j}"], points[f"{b}_{j}"]))
                row.insert(1, m)
            if j:
                for left, right in zip(row, row[1:]):
                    faces[f"{left}f{j}"] = (f"{left}_{j-1}", f"{left}_{j}", f"{right}_{j}", f"{right}_{j-1}")
    if reverse:
        faces = {k: v[::-1] for k, v in reversed(faces.items())}
    source = _mesh("profile", points, faces, seams)
    return run_pass_2_features(run_pass_1_relations(run_pass_0(source)), FeatureOptions(straighten_strips=straighten))


@pytest.mark.parametrize("reverse", [False, True])
@pytest.mark.parametrize("closed", [False, True])
def test_opposite_banks_and_interiors_follow_the_profile_across_a_shelf(reverse, closed):
    ctx = panel_case(reverse=reverse, closed=closed, middle=True)
    family, = relief_families(ctx.topology_snapshot, ctx.geometry_facts, ctx.relation_snapshot, ctx.source_snapshot)
    groups = [family.levels.groups[i] for i in family.levels.order]
    assert len(groups) == 6
    for group in groups:
        assert len({s.vertex.split("_")[1] for s in group}) == 1
        assert len(group) == (12 if closed else 9)
        assert any(s.vertex.startswith("m") for s in group)
        assert all(s.vertex in ctx.source_snapshot.faces[s.face].vertex_ids for s in group)
    assert len({frozenset(s.vertex for s in g) for g in groups}) == 6
