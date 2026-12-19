"""
Layer: tests

Rules:
- An open boundary can contain a return inside a single PatchChain.
- Keep forward profile turns, shared sides and faceted arcs intact.
"""

from dataclasses import replace
from math import pi, radians

import pytest

from scaffold_core.layer_0_source.marks import SourceFaceStrength
from scaffold_core.layer_3_relations import roundoff
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_4_features.model import FeatureInstanceStatus, FeatureKind, FeatureOptions, FeatureSuppressionReason
from scaffold_core.pipeline.inspection import feature_summary_to_dict, inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.pipeline.patch_traits import patch_traits
from scaffold_core.tests.fixtures.strip_patches import _mesh, _ring


def _strip(offset, reverse, shared):
    # The two bowed rails are shared. The end c-g-d can be open or shared.
    points = dict(a=(0., 0., 0.), b=(3., 1., 0.), c=(6., 0., 0.), d=(6., 2., 0.),
                  e=(3., 3., 0.), f=(0., 2., 0.), g=(6. + offset, 1., 0.),
                  h=(3., -3., 0.), i=(3., 6., 0.))
    faces = {"face": tuple("abcgdef"), "lower": tuple("cbah"), "upper": tuple("fedi")}
    seams = ["ab", "bc", "de", "ef"]
    if shared:
        points["j"] = (10., 1., 0.)
        faces["cap"] = tuple("dgcj")
        seams += ["cg", "gd"]
    if reverse:
        faces = {key: cycle[::-1] for key, cycle in faces.items()}
    return _mesh("profile", points, faces, seams)


@pytest.mark.parametrize("reverse", (False, True))
@pytest.mark.parametrize("shared", (False, True))
@pytest.mark.parametrize("offset, corner, returns", [
    (0.5, RunCornerKind.OTHER, False),  # forward jog
    (1., RunCornerKind.RIGHT, True),
    (1.5, RunCornerKind.OTHER, True),   # turns back
    (-1.5, RunCornerKind.OTHER, True),  # reflex
])
def test_only_an_internal_return_on_an_open_side_adds_a_logical_side(reverse, shared, offset, corner, returns):
    base = run_pass_1_relations(run_pass_0(_strip(offset, reverse, shared)))
    topology = base.topology_snapshot
    patch = topology.patches["patch:seed:face"]
    uses = topology.loops[patch.loop_ids[0]].patch_chain_ids
    assert len(uses) == 4
    uid, = [u for u in uses if "e_c_g" in topology.chains[topology.patch_chains[u].chain_id].source_edge_ids]
    start, end = base.relation_snapshot.patch_chain_spans[uid]
    assert start.one_sided == end.one_sided == (not shared)
    assert start.turn_after is corner
    result = run_pass_2_features(base, FeatureOptions(straighten_strips=True))
    assert result.topology_snapshot is topology
    features = result.feature_snapshot
    candidate, = features.candidates
    instance, = features.instances
    assert instance.candidate_id == candidate.id
    if returns and not shared:
        assert candidate.boundary_return_patch_chain_ids == (uid,)
        assert instance.status is FeatureInstanceStatus.SUPPRESSED
        assert instance.suppression_reason is FeatureSuppressionReason.BOUNDARY_RETURN
        assert not features.forms
    else:
        assert not candidate.boundary_return_patch_chain_ids
        assert instance.status is FeatureInstanceStatus.ACCEPTED
        form, = features.forms
        assert form.patch_id == patch.id and uid not in form.rails[0] + form.rails[1]


def test_return_suppression_is_inspectable_even_with_straightening_off():
    base = run_pass_1_relations(run_pass_0(_strip(1.5, False, False)))
    result = run_pass_2_features(base)
    summary = feature_summary_to_dict(result.feature_snapshot)
    assert summary["candidate_count"] == 1 and summary["accepted_count"] == 0
    assert summary["suppressed_by_reason"] == {FeatureSuppressionReason.BOUNDARY_RETURN.value: 1}
    for context in (base, result):
        rows = patch_traits(context, inspect_chain_structure(context))
        assert "STRIP" not in rows["patch:seed:face"]["tags"]


@pytest.mark.parametrize("limit", (38, 42, 46))
def test_polygonal_arcs_remain_rails_across_surface_piece_boundaries(monkeypatch, limit):
    monkeypatch.setattr(roundoff, "SURFACE_CORNER_MIN_TURN", radians(limit))
    source = _mesh("arc", *_ring(8, 2 * pi, closed=True), seam_edges=(("i0", "o0"),))
    base = run_pass_1_relations(run_pass_0(source))
    spans = [s for s in base.relation_snapshot.patch_chain_spans.values() if s[0].one_sided]
    assert sorted(map(len, spans)) == ([8, 8] if limit < 45 else [1, 1])
    features = run_pass_2_features(base, FeatureOptions(straighten_strips=True)).feature_snapshot
    form, = features.forms
    candidate, = features.candidates
    assert [s.is_surface_line for s in candidate.sides if s.patch_chain_id not in form.rails[0] + form.rails[1]] == [True] * 2


def test_a_returning_end_does_not_erase_a_straight_split_bevel_rail():
    # In a 2x2 grid a-b-c is straight across the T at b. The free end
    # c-f-i turns back. The two rails still unfold straight without a ladder.
    points = {k: (3. * (i % 3), float(i // 3), 0.) for i, k in enumerate("abcdefghi")}
    points.update(f=(7.5, 1., 0.), j=(1., -1., 0.), k=(4., -1., 0.), l=(3., 3., 0.))
    bevel = ("abed", "bcfe", "dehg", "efih")
    faces = {k: tuple(k) for k in (*bevel, "baj", "cbk", "ghil")}
    mesh = _mesh("split", points, faces, ("ab", "bc", "gh", "hi"))
    marked = {k: replace(f, face_strength=SourceFaceStrength.MEDIUM if k in bevel else SourceFaceStrength.STRONG)
              for k, f in mesh.faces.items()}
    base = run_pass_1_relations(run_pass_0(replace(mesh, faces=marked)))
    features = run_pass_2_features(base, FeatureOptions(straighten_strips=True)).feature_snapshot
    strip, = features.bevels
    assert strip.kind is FeatureKind.BEVEL_STRIP and strip.status is FeatureInstanceStatus.ACCEPTED
    assert not features.forms
    candidate, = features.candidates
    rail, = [s for s in candidate.sides if len(s.sections) == 2]
    assert rail.is_surface_line


@pytest.mark.parametrize("reverse", (False, True))
@pytest.mark.parametrize("face,triangle,blocked", [
    ("face", "abc", True), ("face", "fed", True),
    ("face", "cgd", False), ("lower", "cba", False), ("face", "abf", False),
])
def test_only_a_host_triangle_wholly_on_this_rail_blocks_straightening(reverse, face, triangle, blocked):
    source = _strip(.5, reverse, True)
    faces = dict(source.faces)
    faces[face] = replace(faces[face], triangles=(tuple(triangle),))
    base = run_pass_1_relations(run_pass_0(replace(source, faces=faces)))
    result = run_pass_2_features(base, FeatureOptions(straighten_strips=True))
    instance, = result.feature_snapshot.instances
    assert instance.suppression_reason is (FeatureSuppressionReason.RAIL_TRIANGLE if blocked else None)
    assert bool(result.feature_snapshot.forms) != blocked
