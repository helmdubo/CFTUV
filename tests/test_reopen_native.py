"""A reopened decal must already display the cold result before it becomes editable."""

import sys
from dataclasses import replace
from types import SimpleNamespace as NS
from unittest.mock import MagicMock, Mock

import numpy as np
import pytest

from cftuv import analysis_source_buffers, bevel_native, envelope_decal_reopen as saved, envelope_production_mesh as mesh
from cftuv import envelope_reopen_native as reopen, envelope_resident as resident, envelope_tick_domain as tick
from cftuv import bevel_copy, bevel_faces_blender, envelope_resident_faces as retries, envelope_source_preflight as checks
from cftuv.bevel_faces import BOTH, STRIP_BOUNDARIES, BevelFacesPlanV1
from cftuv.bevel_faces_blender import FaceBuildV1
from cftuv.surface_ir import SourceRevision
from test_envelope_width_live import _Decal, _Props, _settings
from test_resident_faces import _run
from test_resident_history import _Column, _triangle


@pytest.mark.parametrize("field,value", [
    ("version", 2), ("version", True), ("side", BOTH), ("sides_only", 1),
    ("density", "5"), ("stretch", True), ("stretch", 500), ("dissolve", -0.1),
    ("uv", "UNKNOWN"), ("rim", "UNKNOWN"), ("cuts", [-2]), ("depths", [[0, [False]]]),
])
def test_reopen_refuses_damaged_or_unknown_policy_even_with_new_checksum(field, value):
    recipe = dict(version=1, binding={"domain": "EDGE"}, side=None, sides_only=False,
                  mesh_digest="abc", roles="", cuts=[], depths=[[1, [0, 1]]], density="2",
                  stretch=25, dissolve=0.5, uv=saved.ENVELOPE_UV_POLICY_DIRECT_STRIP, rim="STRICT")
    valid = saved._encode(dict(recipe, checksum=saved._checksum(recipe)))
    assert saved._decode(valid) == recipe
    with pytest.raises(ValueError, match=saved.INVALID):
        saved._decode(valid.replace("STRICT", "MODERATE"))
    recipe[field] = value
    with pytest.raises(ValueError, match=saved.INVALID):
        saved._decode(saved._encode(dict(recipe, checksum=saved._checksum(recipe))))


@pytest.fixture
def scene(monkeypatch):
    source = _Props("renamed")
    source.data = NS(edges=_Column(4, select=[False] * 4), polygons=_Column(2, select=[False] * 2))
    decal = _Decal(0.25, source="old:name", revision="host-source:abc:old:name")
    decal.name, decal.parent = "renamed decal", source
    _triangle(decal.data)
    selected = (1,)
    decal._props[mesh.DECAL_SELECTION_PROPERTY] = mesh.selection_key(selected, None)
    settings = _settings()
    options = NS(kernel_backend="NATIVE", rim_cleanup="STRICT", face_side=BOTH, strip_sides_only=False)
    revision = SourceRevision(source.name, "abc")
    depths = ((2, (0, 1)),)
    bundle = NS(source_revision=revision, classifications=depths)
    engine = NS(release=Mock())
    frame = NS(seed=NS(engine=engine, width=0.25))
    run = NS(resident=frame, revision="host-source:abc:renamed")

    def ints(values):
        return np.array(values, np.int32)

    buffers = NS(
        write_arrays=(np.array([0, 0, 0, 1, 0, 0, 0, 1, 0], np.float32),
                      np.array([0, 0, 1, 0, 0, 1], np.float32), ints([0]), ints([0])),
        face_starts=ints([0, 3]), face_vertices=ints([0, 1, 2]),
        edge_buffers=(ints([0, 1, 1, 2, 0, 2]).tobytes(), ints([0, 1, 2]).tobytes(), bytes([1, 0, 0]), 1),
    )
    arrays = NS(source_revision=run.revision, buffers=buffers)
    frame.arrays = Mock(return_value=arrays)
    press = Mock(return_value=(None, bundle, selected, run, None))
    attach = Mock(return_value=("wings", ""))
    monkeypatch.setitem(sys.modules, "cftuv.envelope_production_operator", NS(_resident_press=press, _note_both=attach))
    monkeypatch.setattr(resident, "reference_reason", lambda _: "")
    args = (object(), source, decal, selected, settings, options)
    kwargs = dict(faces=False, mesh_digest="abc", classifications=[[2, [0, 1]]])
    return NS(args=args, kwargs=kwargs, source=source, decal=decal, selected=selected, options=options, settings=settings,
              revision=revision, depths=depths, engine=engine, bundle=bundle, run=run, arrays=arrays, press=press, attach=attach)


def test_reopen_renamed_objects_without_selection_or_writes(scene):
    s = scene
    before = dict(s.decal._props), dict(s.decal.data)
    answer = reopen.prepare(*s.args, **s.kwargs)
    assert answer == (s.bundle, s.selected, s.revision, s.run, s.arrays)
    s.press.assert_called_once_with(*s.args[:2], s.selected, s.settings, s.options, None, "STRICT", classifications=s.depths)
    s.attach.assert_not_called()
    s.engine.release.assert_not_called()
    assert before == (s.decal._props, s.decal.data)
    assert not any(s.source.data.edges.values["select"])


@pytest.mark.parametrize("change,reason", [
    (lambda s: s.kwargs.update(mesh_digest="foreign"), "SOURCE_CHANGED"),
    (lambda s: setattr(s.bundle, "classifications", ()), "SOURCE_CHANGED"),
    (lambda s: s.decal._props.update({mesh.DECAL_REVISION_PROPERTY: "wrong"}), "DECAL_CHANGED"),
    (lambda s: s.decal.data.update({mesh.DECAL_WIDTH_PROPERTY: 0.125}), "DECAL_CHANGED"),
    (lambda s: s.decal.data.vertices.values["co"].__setitem__(1, 2.0), "DECAL_CHANGED"),
    (lambda s: s.decal.data.uv_layers["UVMap"].data.values["uv"].__setitem__(1, 2.0), "DECAL_CHANGED"),
    (lambda s: s.decal.data.polygons.values.update(loop_start=[2]), "DECAL_CHANGED"),
    (lambda s: s.decal.data.loops.values["vertex_index"].reverse(), "DECAL_CHANGED"),
    (lambda s: s.decal.data.loops.values["edge_index"].reverse(), "DECAL_CHANGED"),
    (lambda s: s.decal.data.edges.values["vertices"].reverse(), "DECAL_CHANGED"),
    (lambda s: s.decal.data.edges.values["use_seam"].reverse(), "DECAL_CHANGED"),
    (lambda s: s.decal.data.attributes[mesh.DECAL_OWNER_ATTRIBUTE].data.values.update(value=[1]), "DECAL_CHANGED"),
    (lambda s: s.decal.data.attributes.pop(mesh.DECAL_DOMAIN_ATTRIBUTE), "DECAL_CHANGED"),
])
def test_stale_result_releases_unpublished_engine(scene, change, reason):
    change(scene)
    with pytest.raises(ValueError, match=f"REOPEN_{reason}"):
        reopen.prepare(*scene.args, **scene.kwargs)
    scene.engine.release.assert_called_once_with()


def test_shared_data_rejected_before_cold_run(scene):
    scene.decal.data.users = 2
    with pytest.raises(ValueError, match="REOPEN_SHARED_DATA"):
        reopen.prepare(*scene.args, **scene.kwargs)
    scene.press.assert_not_called()


def test_changed_source_that_refuses_analysis_still_reports_its_revision(scene, monkeypatch):
    from cftuv import envelope_width_live as live

    scene.press.side_effect = RuntimeError("unusable source")
    monkeypatch.setattr(live, "_current_digest", lambda source: "modified")
    with pytest.raises(ValueError, match="REOPEN_SOURCE_CHANGED"):
        reopen.prepare(*scene.args, **scene.kwargs)
    monkeypatch.setattr(live, "_current_digest", lambda source: scene.revision.digest)
    with pytest.raises(RuntimeError, match="unusable source"):
        reopen.prepare(*scene.args, **scene.kwargs)


def test_mapped_uv_is_verified_using_saved_blender_image(scene):
    scene.decal.data[mesh.HOTSPOT_MESH_PROPERTY] = "atlas"
    scene.decal.data.uv_layers["UVMap"].data.values["uv"][1] = 2.0
    saved.note_commit(scene.decal.data, 0.02)
    reopen.prepare(*scene.args, **scene.kwargs)
    assert scene.decal.data.uv_layers["UVMap"].data.values["uv"][1] == 2.0
    scene.decal.data.uv_layers["UVMap"].data.values["uv"][1] = 1.0
    with pytest.raises(ValueError, match="REOPEN_DECAL_CHANGED"):
        reopen.prepare(*scene.args, **scene.kwargs)
    scene.engine.release.assert_called_once_with()


@pytest.mark.parametrize("side", [BOTH, STRIP_BOUNDARIES])
@pytest.mark.parametrize("strip", [False, True])
def test_face_selection_replays_final_cuts_and_checks_roles(scene, monkeypatch, side, strip):
    s = scene
    s.options.face_side, s.options.strip_sides_only = side, strip
    plan = BevelFacesPlanV1(side, frozenset(s.selected), (0,), cut_edges=frozenset({0}),
                            role_signature=b"roles", strip_sides_only=strip)
    build = FaceBuildV1(plan, s.revision, SourceRevision(s.source.name, "effective"))
    bm = Mock()
    monkeypatch.setattr(sys.modules["bmesh"], "new", Mock(return_value=bm), raising=False)
    plan_build = Mock(return_value=build)
    monkeypatch.setattr(reopen, "plan_face_build", plan_build)
    final = build.with_cuts({2}) if side == BOTH else build
    s.kwargs.update(faces=True, cut_edges=tuple(final.plan.cut_edges), role_signature=plan.role_signature.hex())
    s.bundle.source_revision = final.revision
    s.arrays.source_revision = s.run.revision = f"host-source:{final.revision.digest}:renamed"
    s.decal._props[mesh.DECAL_REVISION_PROPERTY] = f"host-source:{final.revision.digest}:old:name"
    s.decal._props[mesh.DECAL_SELECTION_PROPERTY] = mesh.selection_key((), build)
    s.decal.data[mesh.BEVEL_HOTSPOT_SIDE_PROPERTY] = side
    if side == BOTH:
        s.decal.data[mesh.WINGS_MESH_PROPERTY] = "wings"
        s.decal.data.attributes[mesh.SEGMENT_ATTRIBUTE] = NS(domain="FACE", data_type="INT", data=_Column(1, value=[1]))
        s.decal.data.edges.values["use_seam"].reverse()
        s.decal.data.uv_layers["UVMap"].data.values["uv"][0] = 0.75
        saved.note_commit(s.decal.data, 0.02)
    sources = frozenset({0, 3})
    s.press.return_value = final, s.bundle, sources, s.run, None
    assert reopen.prepare(*s.args, **s.kwargs) == (s.bundle, sources, s.revision, s.run, s.arrays)
    plan_build.assert_called_once_with(bm if side == BOTH else None, s.source, side,
                                       strip_sides_only=strip, selected_faces=s.selected)
    rim = "OFF" if side == BOTH else "STRICT"
    s.press.assert_called_once_with(*s.args[:2], (), s.settings, s.options, final, rim, classifications=s.depths)
    if side == BOTH:
        s.attach.assert_called_once_with(final, s.bundle, s.run, s.options)
        bm.from_mesh.assert_called_once_with(s.source.data)
        bm.free.assert_called_once_with()
    else:
        s.attach.assert_not_called()
    s.kwargs.update(role_signature="00")
    with pytest.raises(ValueError, match="REOPEN_SOURCE_CHANGED"):
        reopen.prepare(*s.args, **s.kwargs)
    s.press.assert_called_once()
    assert not any(s.source.data.polygons.values["select"])
    if side == BOTH:
        s.kwargs.update(role_signature=plan.role_signature.hex())
        s.decal.data.attributes[mesh.SEGMENT_ATTRIBUTE].data.values["value"][0] += 1
        with pytest.raises(ValueError, match="REOPEN_DECAL_CHANGED"):
            reopen.prepare(*s.args, **s.kwargs)
        s.engine.release.assert_called_once_with()


def test_native_face_mask_uses_saved_selection_and_current_visibility(monkeypatch):
    # The Blender polygon collection exposes no selection column to this read.
    data = NS(polygons=_Column(3, hide=[False, False, True]), attributes={})
    source = NS(mode="OBJECT", data=data, matrix_world=NS(to_3x3=lambda: np.eye(3)))
    xyz = np.zeros(9, np.float32)
    ids = np.arange(3, dtype=np.int32)
    buffers = analysis_source_buffers.SourceBuffers("source", xyz, ids, ids, ids, ids, ids)
    monkeypatch.setattr(analysis_source_buffers, "read_source_buffers", lambda _: buffers)
    native = Mock(return_value=([1], [], [], [0], [], [], False, ((), (), (), (), ()), "digest"))
    monkeypatch.setattr(tick, "_module", lambda: NS(bevel_faces_v1=native))
    plan, _, _ = bevel_native.face_plan(source, BOTH, selected_faces=(1, 2))
    assert native.call_args.args[0][4] == bytes([0, 1, 3])
    assert plan.selected == {1} and not plan.refusal


@pytest.fixture
def rebind(scene, monkeypatch):
    s = scene
    s.bm = MagicMock()
    s.bm.edges[1].hide = False
    s.new = Mock(return_value=s.bm)
    monkeypatch.setattr(sys.modules["bmesh"], "new", s.new, raising=False)
    monkeypatch.setattr(checks, "zero_length_edge_refusal", Mock(return_value=None))
    monkeypatch.setattr(checks, "zero_length_refusal_in_faces", Mock(return_value=None))
    s.controller = NS(width_engine_generation=8, quiesce_preview=Mock(), width_engine=s.engine)
    s.released = []
    s.run = replace(_run(s.released, s.run.revision, {}), profile=NS(counters=[]))
    s.press.return_value = None, s.bundle, s.selected, s.run, None
    s.arrays.domains, s.arrays.skipped, s.arrays.weld_counters = (0,), (), ()
    s.arrays.face_count, s.arrays.vertex_count = 1, 3
    monkeypatch.setattr(resident.Complete, "arrays", lambda _: s.arrays)
    s.args = (s.controller, s.source, s.selected, s.settings, s.options)
    return s


def test_rebind_new_edge_analysis_cannot_restore_a_previous_preview(rebind):
    s = rebind
    assert reopen.prepare_rebind(*s.args, faces=False) == (s.bundle, s.selected, s.revision, s.run, s.arrays, None)
    candidate, *args = s.press.call_args.args
    assert args == [s.source, s.selected, s.settings, s.options, None, "STRICT"]
    assert not s.press.call_args.kwargs  # Never replay old depths.
    assert candidate.width_engine_generation == 8
    candidate.quiesce_preview("Build")
    s.controller.quiesce_preview.assert_called_once_with("Build", restore=False)
    assert s.controller.width_engine is s.engine and not s.released
    s.engine.release.assert_not_called()
    s.bm.free.assert_called_once_with()
    s.bm.to_mesh.assert_not_called()
    checks.zero_length_edge_refusal.assert_called_once_with(s.bm, s.selected)
    assert not any(s.source.data.edges.values["select"])


@pytest.mark.parametrize("selected", [(), (1, 1), (-1,), (4,), (True,)])
def test_rebind_refuses_invalid_indices_before_reading_mesh(rebind, selected):
    s = rebind
    with pytest.raises(ValueError, match="^REBIND_SELECTION_INCOMPLETE"):
        reopen.prepare_rebind(s.controller, s.source, selected, s.settings, s.options, faces=False)
    s.new.assert_not_called()
    s.press.assert_not_called()


def test_rebind_does_not_switch_modes_or_reuse_old_conformal_depths(rebind):
    s = rebind
    s.source.mode = "EDIT"
    with pytest.raises(ValueError, match="^REBIND_OBJECT_MODE_REQUIRED"):
        reopen.prepare_rebind(*s.args, faces=False)
    s.new.assert_not_called()
    s.source.mode = "OBJECT"
    s.press.side_effect = RuntimeError("BLENDER_LOOP_CLASSIFICATION_FAILED: CONFORMAL_CLASSIFICATION_REQUIRES_EDIT_MODE")
    with pytest.raises(ValueError, match="^REBIND_CONFORMAL_REQUIRES_EDIT_MODE"):
        reopen.prepare_rebind(*s.args, faces=False)
    s.press.assert_called_once()
    s.bm.free.assert_called_once_with()
    assert s.source.mode == "OBJECT"


def test_native_rebind_refuses_a_wrapped_patch_before_entering_edit_mode(rebind, monkeypatch):
    from test_resident_cover_retry import _mesh

    if not hasattr(getattr(tick._module(), "PlaybackV1", None), "from_mesh_v1"):
        pytest.skip("requires PlaybackV1.from_mesh_v1")
    s = rebind
    wrapped, _ = _mesh(1)
    s.options.offset, s.options.rim_cleanup = 0.02, "OFF"
    monkeypatch.setattr(analysis_source_buffers, "read_source_buffers", lambda _: wrapped)
    classify = Mock(wraps=resident._classify)
    monkeypatch.setattr(resident, "_classify", classify)

    def press(controller, source, selected, settings, options, build, rim):
        bundle, run = resident.from_mesh(controller, source, selected, settings, options, face_build=build, rim_cleanup=rim)
        run.resident.seed.engine.release()
        pytest.fail("The tube requires Conformal classification")

    s.press.side_effect = press
    with pytest.raises(ValueError, match="^REBIND_CONFORMAL_REQUIRES_EDIT_MODE$"):
        reopen.prepare_rebind(*s.args, faces=False)
    classify.assert_called_once()
    assert classify.call_args.args[0] is s.source and s.source.mode == "OBJECT"
    assert not wrapped.edge_seams.any() and not any(s.source.data.edges.values["select"])
    s.bm.free.assert_called_once_with()
    s.engine.release.assert_not_called()


@pytest.mark.parametrize("case,reason", [
    ("hidden", "SELECTION_INCOMPLETE"), ("zero", "SOURCE_INVALID"), ("completed", "SELECTION_INCOMPLETE"),
    ("failure", "DOMAIN_REFUSED.*STRETCH"), ("skipped", "DOMAIN_REFUSED.*ADAPTER_"), ("empty", "EMPTY_RESULT"),
    ("missing", "DOMAIN_INCOMPLETE"), ("changed", "SOURCE_CHANGED"),
])
def test_rebind_never_publishes_a_partial_result(rebind, case, reason):
    s = rebind
    if case == "hidden":
        s.bm.edges[1].hide = True
    elif case == "zero":
        checks.zero_length_edge_refusal.return_value = NS(message="ZERO_LENGTH_EDGE")
    elif case == "completed":
        s.run.profile.counters.append(NS(patch_domain_id=None, name="SELECTION_COMPLETED_EDGES", value=1))
    elif case == "failure":
        s.run.resident.seed.native.failures_v1 = lambda: {2: ("DEVELOPABLE_STRETCH_BUDGET_EXCEEDED", "patch")}
    elif case == "skipped":
        s.arrays.skipped = ((2, "d2", "ADAPTER_REFUSED", "no geometry"),)
    elif case == "empty":
        s.arrays.face_count = 0
    elif case == "missing":
        s.arrays.buffers.write_arrays[2][0] = 2
    else:
        s.arrays.source_revision = "old"
    with pytest.raises(ValueError, match=f"^REBIND_{reason}"):
        reopen.prepare_rebind(*s.args, faces=False)
    s.bm.free.assert_called_once_with()
    if case in ("hidden", "zero"):
        s.press.assert_not_called()
        assert not s.released
    else:
        assert s.released == [s.run.revision]
    s.engine.release.assert_not_called()


def _face_candidate(s, monkeypatch, side):
    s.options.face_side, s.options.strip_sides_only = side, True
    s.sources = frozenset((0, 3))
    plan = BevelFacesPlanV1(side, frozenset(s.selected), (0,), cut_edges=frozenset({2}), outward_sources=s.sources,
                            role_signature=b"fresh", strip_sides_only=True)
    copy = NS(face_ids=s.selected) if side == BOTH else None
    build = FaceBuildV1(plan, SourceRevision(s.source.name, "new-mesh"), s.revision, copy)
    monkeypatch.setattr(reopen, "plan_face_build", Mock(return_value=build))
    s.press.return_value = build, s.bundle, s.sources, s.run, None
    if side == BOTH:
        s.arrays.bevel_copy = NS(patch_id=1)
        xyz, uv, _, _ = s.arrays.buffers.write_arrays
        s.arrays.buffers.write_arrays = xyz, uv, np.array([0, 1]), np.array([0, 0])
        s.arrays.face_count = 2
        monkeypatch.setattr(bevel_copy, "rail_unpaired", Mock(return_value=0))
    return build


def test_rebind_strip_borders_recomputes_rails_for_exact_face_mask(rebind, monkeypatch):
    s = rebind
    build = _face_candidate(s, monkeypatch, STRIP_BOUNDARIES)
    assert reopen.prepare_rebind(*s.args, faces=True) == (s.bundle, s.sources, build.mesh_revision, s.run, s.arrays, None)
    reopen.plan_face_build.assert_called_once_with(s.bm, s.source, STRIP_BOUNDARIES,
                                                  strip_sides_only=True, selected_faces=s.selected)
    assert s.press.call_args.args[1:] == (s.source, (), s.settings, s.options, build, "STRICT")
    assert not s.press.call_args.kwargs and not any(s.source.data.polygons.values["select"])
    s.attach.assert_not_called()
    assert not s.released


def test_rebind_split_uses_private_bmesh_and_only_final_engine_and_revision(rebind, monkeypatch):
    s = rebind
    build = _face_candidate(s, monkeypatch, BOTH)
    first = _run(s.released, "old", {0: ("DEVELOPABLE_STRETCH_BUDGET_EXCEEDED", "overlap")})
    final = build.with_cuts({1})
    s.bundle.source_revision = final.revision
    s.arrays.source_revision = f"host-source:{final.revision.digest}:{s.source.name}"
    s.run = replace(s.run, revision=s.arrays.source_revision)
    again = Mock(return_value=(s.bundle, s.sources, s.run))
    s.press.return_value = build, NS(), s.sources, first, again
    cuts = Mock(side_effect=[({1}, 0), (set(), 0)])
    monkeypatch.setattr(bevel_faces_blender, "_round_cuts", cuts)
    assert reopen.prepare_rebind(*s.args, faces=True) == (s.bundle, s.sources, build.mesh_revision, s.run, s.arrays, "wings")
    assert cuts.call_args.args[:2] == (s.bm, s.source)
    assert s.press.call_args.args[1:] == (s.source, (), s.settings, s.options, build, "OFF")
    again.assert_called_once_with(final)
    s.attach.assert_called_once_with(final, s.bundle, s.run, s.options)
    assert s.released == ["old"]
    s.bm.free.assert_called_once_with()
    s.bm.to_mesh.assert_not_called()


@pytest.mark.parametrize("case, reason", [
    ("hidden", "SELECTION_INCOMPLETE"), ("lost", "SELECTION_INCOMPLETE"),
    ("no-wings", "WINGS_INCOMPLETE"), ("rail", "WINGS_INCOMPLETE"), ("split", "CALCULATION_FAILED"),
])
def test_rebind_cover_faces_requires_every_source_and_wing(rebind, monkeypatch, case, reason):
    s = rebind
    build = _face_candidate(s, monkeypatch, BOTH)
    if case == "hidden":
        reopen.plan_face_build.return_value = replace(build, plan=replace(build.plan, selected=frozenset()))
    elif case == "lost":
        s.press.return_value = build, s.bundle, frozenset({0}), s.run, None
    elif case == "no-wings":
        s.attach.return_value = None, "BEVEL_WINGS_OFF"
    elif case == "rail":
        bevel_copy.rail_unpaired.return_value = 1
    else:
        monkeypatch.setattr(bevel_faces_blender, "_round_cuts", Mock(side_effect=RuntimeError("invalid split")))
    with pytest.raises(ValueError, match=f"^REBIND_{reason}"):
        reopen.prepare_rebind(*s.args, faces=True)
    assert s.released == ([] if case == "hidden" else [s.run.revision])
    s.bm.free.assert_called_once_with()


def test_rebind_strip_retry_exception_retires_both_unreturned_engines(monkeypatch):
    released = []
    first = _run(released, "first", {1: ("DEVELOPABLE_SUPPORT_NOT_A_DISK", "")})
    first.resident.seed = replace(first.resident.seed, count=0)
    first.resident.answer = (None, {})
    retry = _run(released, "retry", {})
    retry.resident.seed.native.failures_v1 = Mock(side_effect=RuntimeError("bad response"))
    monkeypatch.setattr(bevel_native, "passive_cuts", lambda *args: {3})
    plan = NS(strip_sides_only=True)
    build = NS(plan=plan, with_cuts=Mock())
    bundle = NS(patch_graph=NS(nodes={1: NS(face_indices=(0,))}))
    analyse = Mock(side_effect=[(bundle, (1,), first), (bundle, (1,), retry)])
    with pytest.raises(RuntimeError, match="bad response"):
        retries.analyse_cover_faces(build, None, analyse)
    assert released == ["retry", "first"]
