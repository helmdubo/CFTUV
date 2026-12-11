"""The Blender history timer can only reacquire a verified native build."""

import sys
from dataclasses import replace
from types import SimpleNamespace as NS

import numpy as np
import pytest

from test_envelope_width_live import _Decal, _FakeBpy, _Props, _mesh_settings, _settings
from cftuv import envelope_production_export, envelope_production_mesh as mesh
from cftuv import envelope_resident as resident, envelope_resident_history as history
from cftuv import envelope_width_live as live, envelope_width_mesh_preview as preview
from cftuv.envelope_debug_session import EnvelopeDebugSessionController
from cftuv.envelope_playback_seed import FrameSeed
from cftuv.envelope_width_playback import Display
from cftuv.surface_ir import SourceRevision


class _Column:
    def __init__(self, size, **columns):
        self.size = size
        self.values = columns

    def __len__(self):
        return self.size

    def foreach_get(self, name, buffer):
        buffer[:] = self.values[name]


def _triangle(data):
    data.users = 1
    data.materials = [NS(name="CFTUV_Decal", session_uid=41)]
    data.vertices = _Column(3, co=[0, 0, 0, 1, 0, 0, 0, 1, 0])
    data.edges = _Column(3, vertices=[0, 1, 1, 2, 0, 2], use_seam=[1, 0, 0])
    data.loops = _Column(3, vertex_index=[0, 1, 2], edge_index=[0, 1, 2])
    data.polygons = _Column(1, loop_start=[0])
    data.uv_layers = {mesh.DECAL_UV_LAYER: NS(data=_Column(3, uv=[0, 0, 1, 0, 0, 1]))}
    data.attributes = {name: NS(data=_Column(1, value=[0])) for name in (mesh.DECAL_OWNER_ATTRIBUTE, mesh.DECAL_DOMAIN_ATTRIBUTE)}


def _display(engine, key, width):
    def ints(values):
        return np.array(values, np.int32)

    edges = ints([0, 1, 1, 2, 0, 2]).tobytes(), ints([0, 1, 2]).tobytes(), bytes([1, 0, 0]), 1
    image = preview.MeshImageV1(ints([0]), ints([0, 1, 2]), ints([0]), ints([0]), ints([[0, 1]]), edges)
    seed = FrameSeed(engine, object(), "abc", width, 0.02, 1)
    return Display(
        key, engine.revision, width, seed.layout, np.array([[0, 0, 0], [1, 0, 0], [0, 1, 0]], np.float32),
        np.array([[0, 0], [1, 0], [0, 1]], np.float32), image, seed, {"verification": (0, width), "receipt": {}},
    )


@pytest.fixture
def world(monkeypatch):
    revision = "host-source:abcd:row"
    controller = EnvelopeDebugSessionController()
    source = _Props("row")
    source.data = _Props("source data")
    source.data.edges = _Column(3, select=[False, True, False])
    decal = _Decal(0.25, revision=revision)
    decal.parent = source
    _triangle(decal.data)
    settings, options = _settings(), _mesh_settings()
    bpy = _FakeBpy(settings=settings, mesh_settings=options, objects={source.name: source, decal.name: decal})
    bpy.context.active_object = source
    bpy.context.window_manager._cftuv_envelope_debug_session = controller
    monkeypatch.setitem(sys.modules, "bpy", bpy)
    monkeypatch.setattr(mesh, "find_decal_object", lambda src: decal)
    monkeypatch.setattr(live, "_current_digest", lambda src: "abcd")
    monkeypatch.setattr(envelope_production_export, "run_production", lambda *a, **kw: pytest.fail("Python fallback"))
    analysis = resident.HostAnalysis(SourceRevision("row", "abcd"), NS(runs=True), "request", ((1, (0, 1)),))
    record = live.LastProductionBuildV1("row", source.as_pointer(), source.data.as_pointer(), "abcd", analysis,
                                        frozenset({1}), "1", 20, controller.invalidation_count, analysis.contours, 0.25)
    controller.width_build = record
    engine = resident.Session(NS(generation=1, release=lambda: None), revision, (), 2)
    controller.width_engine = engine
    controller.width_engine_generation = 1
    base = _display(engine, preview.sample_key(record, options.offset), 0.25)
    preview.note_button_display(controller, base)
    assert preview.capture_ownership(controller, decal, base)
    assert analysis.history.steps[-1].digest == history._expected(history._actual(decal))
    state = NS(c=controller, source=source, decal=decal, settings=settings, options=options, context=bpy.context,
               base=base, old=engine, candidates=[], writes=[], change=lambda *_: None)

    def rebuild(c, obj, selected, s, m, *, classifications, face_build):
        assert c is controller and obj is source and selected == [1]
        assert face_build is None
        assert s is settings and m is options and classifications == analysis.classifications
        engine = resident.Session(NS(generation=2, release=lambda: None), revision, (), 2)
        state.candidates.append(engine)
        sample = _display(engine, base.key, s.envelope_debug_alpha)
        candidate = NS(seed=sample.seed, display=lambda key: sample, arrays=lambda: sample, lines=lambda: ())
        bundle = replace(analysis, contours=NS(runs=True), history=None)
        state.change(bundle, sample)
        return bundle, NS(resident=candidate, revision=revision, wall_seconds=0, uv_policy_id=record.uv_policy_id)

    def write(obj, results, *, width, arrays, **kwargs):
        assert obj is source and not results and arrays.alpha == width
        assert controller.width_engine is None and not controller.width_build.preview_inputs
        assert history._expected(kwargs["rollback"]) == history._expected(history._actual(decal))
        state.writes.append(width)
        decal.data[mesh.DECAL_WIDTH_PROPERTY] = width
        return NS(object_name=decal.name, domains=(0,), skipped=(), warnings=(), faces=1, vertices=3)

    monkeypatch.setattr(resident, "from_mesh", rebuild)
    monkeypatch.setattr(mesh, "rewrite_decal_mesh", write)
    return state


def _reconcile(world):
    c = world.c
    history.detach(c)
    assert world.old.released and world.old.committed is None
    assert c.width_engine is c.width_displayed is c.width_mesh_owner is c.width_build.preview_inputs is None
    assert live.width_problem(world.context)
    live.reconcile_after_history(world.context)


@pytest.mark.parametrize("stale", [False, True])
def test_reacquire_only_the_verified_frame_and_recompute_stale_redo(world, stale):
    if stale:
        world.settings.envelope_debug_alpha = 0.375
    _reconcile(world)
    c = world.c
    assert world.writes == ([0.375] if stale else [])
    assert c.width_engine is world.candidates[0] and c.width_engine_generation == 2
    assert c.width_mesh_owner.sample is c.width_displayed is c.width_engine.committed
    assert c.width_displayed.alpha == world.settings.envelope_debug_alpha
    assert not live.width_problem(world.context)
    if not stale:
        assert not c.width_mesh_owner.claim_update("first foreign update")


@pytest.mark.parametrize("change, reason", [
    (lambda w: setattr(w.decal.data, "users", 2), "OWNERSHIP_LOST"),
    (lambda w: setattr(w.decal, "mode", "EDIT"), "OWNERSHIP_LOST"),
    (lambda w: setattr(w.decal, "parent", None), "OWNERSHIP_LOST"),
    (lambda w: w.decal._props.update({mesh.DECAL_REVISION_PROPERTY: "abcd"}), "OWNERSHIP_LOST"),
    (lambda w: setattr(w.decal.data.materials[0], "session_uid", 42), "OWNERSHIP_LOST"),
    (lambda w: w.decal.data.vertices.values["co"].__setitem__(0, 0.125), "MESH_CHANGED"),
    (lambda w: w.decal.data.uv_layers["UVMap"].data.values["uv"].__setitem__(1, 0.25), "MESH_CHANGED"),
    (lambda w: w.decal.data.edges.values["use_seam"].__setitem__(0, 0), "MESH_CHANGED"),
    (lambda w: w.decal.data.loops.values["edge_index"].reverse(), "MESH_CHANGED"),
    (lambda w: w.decal.data.attributes[mesh.DECAL_OWNER_ATTRIBUTE].data.values.update(value=[3]), "MESH_CHANGED"),
    (lambda w: w.decal.data.attributes.pop(mesh.DECAL_DOMAIN_ATTRIBUTE), "MESH_CHANGED"),
    (lambda w: w.decal.data.update({mesh.WINGS_MESH_PROPERTY: "foreign"}), "WINGS_CHANGED"),
    (lambda w: w.source.data.edges.values.update(select=[True, False, False]), "SELECTION_CHANGED"),
    (lambda w: setattr(w.settings, "envelope_debug_fan_density", "2"), "POLICY_CHANGED"),
    (lambda w: setattr(w.options, "kernel_backend", "PYTHON"), "POLICY_CHANGED"),
    (lambda w: setattr(w.options, "offset", 0.05), "POLICY_CHANGED"),
    (lambda w: setattr(w.options, "material_name", "other"), "MATERIAL_CHANGED"),
])
def test_foreign_or_modified_history_never_reaches_the_writer(world, change, reason):
    change(world)
    world.settings.envelope_debug_alpha = 0.5
    _reconcile(world)
    assert "WIDTH_HISTORY_" + reason in world.c.width_live.status_text
    assert world.c.width_engine is world.c.width_mesh_owner is world.c.width_displayed is None
    assert not world.writes and all(candidate.released for candidate in world.candidates)


@pytest.mark.parametrize("late, reason", [
    (lambda w, bundle, sample: setattr(bundle, "request_id", "other"), "REQUEST_CHANGED"),
    (lambda w, bundle, sample: setattr(bundle, "source_revision", SourceRevision("row", "other")), "REQUEST_CHANGED"),
    (lambda w, bundle, sample: setattr(w.c, "width_engine_generation", 3), "SUPERSEDED"),
    (lambda w, bundle, sample: setattr(w.options, "offset", 0.03), "POLICY_CHANGED"),
    (lambda w, bundle, sample: w.decal.data.loops.values["vertex_index"].reverse(), "MESH_CHANGED"),
])
def test_recheck_after_cold_replay_and_drop_superseded_candidate(world, late, reason):
    world.settings.envelope_debug_alpha = 0.5
    world.change = lambda bundle, sample: late(world, bundle, sample)
    _reconcile(world)
    assert "WIDTH_HISTORY_" + reason in world.c.width_live.status_text
    assert world.candidates[0].released and world.c.width_engine is None and not world.writes


def test_frame_must_still_match_the_same_width_before_read_only_reacquisition(world):
    world.change = lambda bundle, sample: sample.positions.fill(0)
    _reconcile(world)
    assert "WIDTH_HISTORY_FRAME_CHANGED" in world.c.width_live.status_text
    assert world.candidates[0].released and world.c.width_mesh_owner is None and not world.writes


@pytest.mark.parametrize("width", [0.375, 0.5])
def test_modal_step_permits_the_confirmed_width_only(world, width):
    world.c.width_mesh_preview = NS(alpha=0.375)
    world.c.width_mesh_owner.holds_base = False
    world.decal.data.vertices.values["co"][0] = 0.1
    history.remember_confirmation(world.c, 0.375)
    world.settings.envelope_debug_alpha = width
    _reconcile(world)
    if width == 0.375:
        assert world.writes == [0.375]
    else:
        assert "WIDTH_HISTORY_MESH_CHANGED" in world.c.width_live.status_text
        assert not world.writes


def test_write_failure_releases_the_new_session_without_publishing(world, monkeypatch):
    def refuse(*args, **kwargs):
        raise mesh.ProductionWriteError("HISTORY_WRITE_REFUSED", "test")

    monkeypatch.setattr(mesh, "rewrite_decal_mesh", refuse)
    world.settings.envelope_debug_alpha = 0.5
    _reconcile(world)
    assert "HISTORY_WRITE_REFUSED" in world.c.width_live.status_text
    assert world.candidates[0].released and world.c.width_displayed is world.c.width_engine is None
    assert world.c.width_build.preview_inputs is None and world.decal.data[mesh.DECAL_WIDTH_PROPERTY] == 0.25


def test_complete_refusal_has_no_uv_or_face_layers_and_still_recovers(world):
    def empty(sample):
        sample.positions = np.empty((0, 3), np.float32)
        sample.uvs = np.empty((0, 2), np.float32)
        column = np.empty(0, np.int32)
        sample.image = preview.MeshImageV1(column, column, column, column, column.reshape(0, 2), (b"", b"", b"", 0))

    data = world.decal.data
    data.vertices, data.edges = _Column(0, co=[]), _Column(0, vertices=[], use_seam=[])
    data.loops, data.polygons = _Column(0, vertex_index=[], edge_index=[]), _Column(0, loop_start=[])
    data.uv_layers.clear()
    data.attributes.clear()
    empty(world.base)
    assert history._expected(history._actual(world.decal)) == history._expected(world.base)
    preview.capture_ownership(world.c, world.decal, world.base)
    world.change = lambda bundle, sample: empty(sample)
    _reconcile(world)
    assert world.c.width_engine is world.candidates[0] and not world.writes
    assert not world.c.width_displayed.vertex_count


@pytest.mark.parametrize("pending", [True, False])
def test_both_step_verifies_segments_mapped_seams_and_wings_before_replay(world, pending):
    data = world.decal.data
    data[mesh.WINGS_MESH_PROPERTY] = "wings"
    segments = NS(data_type="INT", domain="FACE", data=_Column(1, value=[7]))
    data.attributes[mesh.SEGMENT_ATTRIBUTE] = segments
    data.edges.values["use_seam"] = [0, 1, 1]
    width = 0.375 if pending else world.base.alpha
    if pending:
        world.c.width_mesh_preview = NS(alpha=width)
        history.remember_confirmation(world.c, width)
    else:
        history.remember_exact(world.c, world.decal, world.base)
    record = world.c.width_build
    step, before = history._step(record, world.decal, world.options, width)
    assert step.digest == history._expected(before)
    assert step.digest != history._expected(replace(before, wings="other"))
    assert step.digest != history._expected(before, image=world.base.image)
    segments.data.values["value"] = [9]
    with pytest.raises(history.PreviewUnavailable, match="WIDTH_HISTORY_MESH_CHANGED"):
        history._step(record, world.decal, world.options, width)
