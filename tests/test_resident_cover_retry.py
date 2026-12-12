"""Cover Faces can repair one rejected loop classification before creating its native session."""

from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

from cftuv import analysis_source_buffers, bevel_native, envelope_resident as resident
from cftuv.bevel_faces import BOTH, OUTWARD, BevelFacesPlanV1
from cftuv.bevel_faces_blender import FaceBuildV1
from cftuv.envelope_debug_session import EnvelopeDebugSessionController
from cftuv.envelope_resident_faces import analyse_cover_faces


def _mesh(tubes):
    # The quad supplies a known good wing. Each tube needs two conformal depths until opened.
    ring = [(0, 0), (2, 0), (2, 2), (0, 2)]
    points = [(x, y, 0) for x, y in ring]
    faces = [(0, 1, 2, 3)]
    cuts = []
    for n in range(tubes):
        base = len(points)
        points.extend((x + 5 * (n + 1), y, z) for z in (0, 2) for x, y in ring)
        faces.extend((base + i, base + j, base + j + 4, base + i + 4) for i, j in zip(range(4), (1, 2, 3, 0)))
        cuts.append((base, base + 4))
    edges = list(dict.fromkeys(tuple(sorted(edge)) for face in faces for edge in zip(face, face[1:] + face[:1])))
    mesh = analysis_source_buffers.SourceBuffers(
        "wrapped", np.asarray(points, np.float32).ravel(), np.asarray(edges, np.int32).ravel(),
        np.zeros(len(edges), np.uint8), np.asarray(faces, np.int32).ravel(),
        np.arange(0, 4 * len(faces), 4, dtype=np.int32), np.full(len(faces), 4, np.int32),
    )
    return mesh, [edges.index(pair) for pair in cuts]


@pytest.fixture
def press(monkeypatch):
    if not resident.direct("NATIVE"):
        pytest.skip("requires PlaybackV1.from_mesh_v1")
    controller = EnvelopeDebugSessionController()
    settings = NS(envelope_debug_alpha=0.25, envelope_debug_fan_density="1", envelope_debug_max_stretch=20,
                  envelope_debug_dissolve_uv_tolerance=0.390625)
    obj = NS(name="wrapped")
    engines = []

    def analyse(item, **options):
        bundle, run = resident.from_mesh(controller, obj, [0, 2], settings, NS(offset=0.02), face_build=item, **options)
        engines.append(run.resident.seed.engine)
        return bundle, bundle.face and bundle.face.sources, run

    def setup(tubes=2, *, strip=False):
        mesh, cuts = _mesh(tubes)
        monkeypatch.setattr(analysis_source_buffers, "read_source_buffers", lambda _: mesh)
        plain, _, _ = analyse(None, classifications=tuple((i + 1, (0, 1)) for i in range(tubes)))
        plan = BevelFacesPlanV1(BOTH, frozenset(), tuple(range(len(mesh.face_sizes))), outward_sources=frozenset({0, 2}),
                                strip_sides_only=strip)
        build = FaceBuildV1(plan, plain.source_revision, plain.source_revision, buffers=mesh).with_cuts(())
        return build, cuts, obj, analyse

    yield setup
    for engine in engines:
        engine.release()


@pytest.mark.parametrize("tubes,strip", [(1, False), (2, True)])
def test_only_failed_patch_retried_and_only_final_classifications_replayed(press, monkeypatch, tubes, strip):
    build, cuts, obj, analyse = press(tubes, strip=strip)
    classify = Mock(side_effect=lambda _, rows: [[0, 0] if row[0] == tubes else [0, 1] for row in rows])
    passive = Mock(return_value={cuts[-1]})
    monkeypatch.setattr(resident, "_classify", classify)
    monkeypatch.setattr(bevel_native, "passive_cuts", passive)
    attempts = Mock(wraps=analyse)
    final, bundle, sources, run = analyse_cover_faces(build, obj, attempts)
    attempts.assert_called_once_with(build, cover_cuts=True)
    passive.assert_called_once_with(obj, build.plan, set(range(4 * tubes - 3, 4 * tubes + 1)))
    assert run.resident.answer[1]["cover_retry"] == (tubes, [cuts[-1]])
    assert final == build.with_cuts({cuts[-1]})
    assert final.revision == bundle.source_revision != build.revision
    assert sources == build.plan.outward_sources and not build.buffers.edge_seams.any()
    assert bundle.classifications == (() if tubes == 1 else ((1, (0, 1)),))
    assert bundle.face.build == replace(final, buffers=None)
    replay, _, again = analyse(bundle.face.build, classifications=bundle.classifications)
    assert (replay.face, replay.request_id, replay.classifications) == (bundle.face, bundle.request_id, bundle.classifications)
    assert again.revision == run.revision and again.resident.answer[2:] == run.resident.answer[2:]
    assert classify.call_count == tubes and passive.call_count == 1


@pytest.mark.parametrize("case", ["callback", "outward", "empty", "active", "second"])
def test_refusal_cannot_start_another_cover_retry(press, monkeypatch, case):
    build, cuts, obj, analyse = press()
    classify = Mock(side_effect=lambda _, rows: [[0, 0] for _ in rows])
    passive = Mock(return_value={cuts[0]})
    expected = "InvalidLoopClassification"
    if case == "callback":
        classify.side_effect = RuntimeError("ANALYSIS_SOURCE_INVALID:InvalidLoopClassification(1)")
        expected = "BLENDER_LOOP_CLASSIFICATION_FAILED"
    elif case == "outward":
        build = replace(build, plan=replace(build.plan, side=OUTWARD)).with_cuts(())
    elif case == "empty":
        passive.return_value = set()
    elif case == "active":
        passive.return_value = {0}
        expected = "BEVEL_COVER_VIRTUAL_SEAMS_REFUSED"
    monkeypatch.setattr(resident, "_classify", classify)
    monkeypatch.setattr(bevel_native, "passive_cuts", passive)
    with pytest.raises(RuntimeError, match=expected):
        analyse(build, cover_cuts=True)
    assert passive.call_count == (0 if case in {"callback", "outward"} else 1)
    assert classify.call_count == (2 if case == "second" else 1)


def test_partial_wings_are_not_a_successful_retry(press, monkeypatch):
    build, cuts, obj, analyse = press(1)
    # The tube has sources on both rims and refuses a periodic cut. The quad still succeeds.
    plan = replace(build.plan, outward_sources=frozenset({0, 2, 4, 6, 8}))
    build = replace(build, plan=plan).with_cuts(())
    _, _, control = analyse(build.with_cuts(cuts))
    assert control.resident.seed.count == 1 and set(control.resident.seed.failures) == {1}
    monkeypatch.setattr(resident, "_classify", lambda *_: [[0, 0]])
    passive = Mock(return_value=set(cuts))
    monkeypatch.setattr(bevel_native, "passive_cuts", passive)
    with pytest.raises(RuntimeError, match="BEVEL_COVER_VIRTUAL_SEAMS_REFUSED.*incomplete wings"):
        analyse_cover_faces(build, obj, analyse)
    passive.assert_called_once()


def test_exception_text_alone_cannot_request_passive_cuts(monkeypatch):
    passive = Mock()
    monkeypatch.setattr(bevel_native, "passive_cuts", passive)
    failure = RuntimeError("ANALYSIS_SOURCE_INVALID:InvalidLoopClassification(1)")

    def analyse(item, **kwargs):
        raise failure

    with pytest.raises(RuntimeError) as caught:
        analyse_cover_faces(NS(), NS(), analyse)
    assert caught.value is failure
    passive.assert_not_called()


def test_independent_strip_retry_keeps_original_on_incomplete_wings(monkeypatch):
    passive = Mock(return_value={15})
    monkeypatch.setattr(bevel_native, "passive_cuts", passive)
    obj, sources = NS(), frozenset({12})
    build = NS(plan=NS(strip_sides_only=True), with_cuts=Mock(return_value=NS()))
    bundle = NS(patch_graph=NS(nodes={3: NS(face_indices=[5, 6])}))

    def rejected():
        seed = NS(engine=Mock(), count=0, failures={3: ("DEVELOPABLE_SUPPORT_NOT_A_DISK", "")})
        return NS(resident=NS(seed=seed, answer=(None, {})))

    first, retry = rejected(), rejected()
    analyse = Mock(side_effect=[(bundle, sources, first), (bundle, sources, retry)])
    assert analyse_cover_faces(build, obj, analyse) == (build, bundle, sources, first)
    passive.assert_called_once_with(obj, build.plan, {5, 6})
    assert analyse.call_count == 2
    analyse.assert_called_with(build.with_cuts.return_value)
    first.resident.seed.engine.release.assert_not_called()
    retry.resident.seed.engine.release.assert_called_once_with()
