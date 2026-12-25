"""A wall edit owns one cold edge frame and can discard it even after publication."""

import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from cftuv import envelope_decal_reopen as saved, envelope_production_mesh as mesh
from cftuv import envelope_resident as resident, envelope_wall_decal as wall, hotspot_blender
from test_envelope_production_mesh import _Coll, _Object, _Registry
from test_reopen_native import rebind, scene  # noqa: F401 - shared native frame fixtures
from test_resident_history import _triangle


class _Rows(list):
    active = None
    add = list.append

    def ensure_lookup_table(self):
        pass


class _Child(_Object):
    mode, library, override_library, is_editable = "OBJECT", None, None, True
    material_slots, modifiers = (NS(link="DATA"),), ()

    def get(self, key):
        return self._props.get(key)

    def __contains__(self, key):
        return key in self._props

    def __delitem__(self, key):
        del self._props[key]


class _Objects(_Registry):
    def remove(self, obj, *, do_unlink):
        assert do_unlink
        obj.data.users -= 1
        super().remove(obj)


class _Data(dict):
    library, override_library, is_editable, use_fake_user, animation_data = None, None, True, False, None

    def __init__(self, name):
        self.name = name
        _triangle(self)
        self.users, self.materials = 0, []


@pytest.fixture
def case(rebind, monkeypatch):
    s = rebind
    s.controller.width_live, s.controller.width_drag_active = None, False
    s.bundle.face, s.bundle.rim_cleanup = None, "OFF"
    s.arrays.seam_count, s.arrays.warnings = 1, ()
    s.source.mode, s.source.users_collection = "EDIT", (_Coll(),)
    s.source.data.edges = ()  # The Mesh is stale until the Edit Mode native press.
    s.source.data.users = 1
    for item in (s.source, s.source.data):
        item.library, item.override_library, item.is_editable = None, None, True
    s.panel = NS(offset=0.02, material_name="Wall trim", rim_cleanup="OFF", face_side="BOTH")
    s.context = NS(scene=NS(hotspotuv_settings=s.settings, hotspotuv_decal_mesh=s.panel))
    s.binding = {"domain": "EDGE", "keys": [[11, 12]]}
    s.bm.edges = _Rows([NS(select=True, hide=False), NS(select=False, hide=False)])
    s.bm.verts, s.bm.faces = _Rows([NS(select=True)]), _Rows([NS(select=False)])
    s.bm.select_history = _Rows([s.bm.edges[0]])
    monkeypatch.setattr(sys.modules["bmesh"], "from_edit_mesh", lambda _: s.bm, raising=False)
    monkeypatch.setattr(sys.modules["bmesh"], "update_edit_mesh", Mock(), raising=False)
    operator = sys.modules["cftuv.envelope_production_operator"]
    monkeypatch.setattr(operator, "_session", lambda _: s.controller, raising=False)
    s.data = NS(objects=_Objects(_Child), meshes=_Registry(_Data), materials=_Registry(lambda n: NS(name=n, users=0)))
    bpy = NS(data=s.data)
    monkeypatch.setattr(mesh, "bpy", bpy)
    monkeypatch.setattr(wall, "bpy", bpy)
    monkeypatch.setitem(sys.modules, "bpy", bpy)
    s.hotspot = Mock(return_value=(None, "", ""))
    monkeypatch.setattr(hotspot_blender, "press_record", s.hotspot)
    s.build = Mock(side_effect=lambda name, *_: (s.data.meshes.new(name), 1))
    monkeypatch.setattr(mesh, "_build_mesh", s.build)
    monkeypatch.setattr(saved, "_protect_edits", Mock())
    s.prepare = lambda existing=None: wall.prepare_wall_decal(s.context, s.source, s.selected, existing, s.binding)
    return s


def test_new_edge_recipe_uses_live_indices_and_restores_selection(case):
    s = case
    s.hotspot.return_value = ("atlas", "", "")

    def classify(*args):
        s.bm.edges[0].select, s.bm.verts[0].select = False, False
        s.bm.faces.active = s.bm.faces[0]
        s.bm.select_history.clear()
        return s.press.return_value

    s.press.side_effect = classify
    stage = s.prepare()
    assert s.press.call_args.args[2] == (1,) and s.press.call_args.args[5] is None
    assert s.bm.edges[0].select and not s.bm.edges[1].select and s.bm.verts[0].select
    assert s.bm.faces.active is None and s.bm.select_history == [s.bm.edges[0]]
    assert s.source.mode == "EDIT" and not s.data.objects and not s.data.materials
    assert s.build.call_args.args[2:] == ("atlas", None, None)
    assert s.released == [s.run.revision]
    s.engine.release.assert_not_called()
    child = stage.publish()
    assert child.parent is s.source and child.users_collection == s.source.users_collection
    assert child.data.materials == [s.data.materials.get("Wall trim")]
    assert child[mesh.DECAL_SELECTION_PROPERTY] == mesh.selection_key((1,), None)
    assert child[mesh.DECAL_REVISION_PROPERTY] == s.run.revision
    assert saved._inputs(child)[0]["binding"] == s.binding
    saved.check_output(child.data)
    stage.rollback()
    assert not s.data.objects and not s.data.meshes and not s.data.materials


@pytest.mark.parametrize("finish", [True, False])
def test_replacing_an_auto_decal_uses_saved_policy_and_is_reversible(case, finish):
    s = case
    first = s.prepare()
    child = first.publish()
    first.finish()
    old, props = child.data, dict(child._props)
    s.settings.envelope_debug_alpha, s.panel.offset, s.panel.material_name = 0.75, 0.04, "Other"
    s.hotspot.side_effect = AssertionError("saved policy must win")
    s.binding["keys"] = [[7, 8]]
    stage = s.prepare(child)
    assert child.data is old and child._props == props
    assert stage.publish() is child
    assert child.data is not old and child.data.materials == old.materials
    assert (child.data[mesh.DECAL_WIDTH_PROPERTY], child.data[saved.OFFSET]) == (0.25, 0.02)
    assert saved._inputs(child)[0]["binding"] == s.binding
    assert len(s.data.meshes) == 2
    if finish:
        stage.finish()
        assert child.data is not old and child.data.name == old.name
    else:
        stage.rollback()
        assert child.data is old and child._props == props
    assert len(s.data.meshes) == len(s.data.objects) == len(s.data.materials) == 1


def test_manual_edit_refused_before_second_native_press(case):
    s = case
    stage = s.prepare()
    child = stage.publish()
    stage.finish()
    child.data.vertices.values["co"][1] = 0.5
    with pytest.raises(ValueError, match="REOPEN_DECAL_CHANGED"):
        s.prepare(child)
    s.press.assert_called_once()


def test_failed_property_write_restores_existing_object_and_drops_candidate(case, monkeypatch):
    s = case
    first = s.prepare()
    child = first.publish()
    first.finish()
    old, props = child.data, dict(child._props)
    s.binding["keys"] = [[13, 14]]
    stage = s.prepare(child)
    write = _Child.__setitem__

    def fail(obj, key, value):
        if key == mesh.DECAL_BUILD_PROPERTY and value != props[key]:
            raise RuntimeError("write refused")
        write(obj, key, value)

    monkeypatch.setattr(_Child, "__setitem__", fail)
    with pytest.raises(RuntimeError, match="write refused"):
        stage.publish()
    stage.rollback()
    assert child.data is old and child._props == props and list(s.data.meshes) == [old]


@pytest.mark.parametrize("link", [True, False])
def test_abandoned_stage_and_failure_after_object_creation_release_all_data(case, link):
    s = case
    stage = s.prepare()
    if link:
        s.source.users_collection[0].objects.link = Mock(side_effect=RuntimeError("link refused"))
        with pytest.raises(RuntimeError, match="link refused"):
            stage.publish()
    stage.rollback()
    assert not s.data.objects and not s.data.meshes and not s.data.materials


@pytest.mark.parametrize("failure", ["REBIND_SELECTION_INCOMPLETE", "REBIND_SEAM_MISSING"])
def test_implicit_chain_extension_and_missing_seams_release_candidate(case, failure):
    s = case
    if failure == "REBIND_SELECTION_INCOMPLETE":
        s.run.profile.counters.append(NS(patch_domain_id=None, name="SELECTION_COMPLETED_CHAINS", value=1))
    else:
        s.arrays.seam_count = 2
    with pytest.raises(ValueError, match=failure):
        s.prepare()
    assert s.released == [s.run.revision] and not s.data.meshes and not s.data.objects and not s.data.materials


def test_disabled_native_and_incomplete_domain_are_never_published(case, monkeypatch):
    s = case
    monkeypatch.setattr(resident, "reference_reason", lambda _: "RESIDENT_DISABLED")
    with pytest.raises(ValueError, match="REBIND_NATIVE_UNAVAILABLE"):
        s.prepare()
    s.press.assert_not_called()
    monkeypatch.setattr(resident, "reference_reason", lambda _: "")
    s.arrays.skipped = ((1, "d1", "ADAPTER_REFUSED", "bad domain"),)
    with pytest.raises(ValueError, match="REBIND_DOMAIN_REFUSED"):
        s.prepare()
    assert s.released == [s.run.revision] and not s.data.meshes
    s.build.assert_not_called()
