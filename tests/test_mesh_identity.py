import copy
import json
from dataclasses import FrozenInstanceError
from itertools import accumulate
from types import SimpleNamespace

import bpy
import numpy as np
import pytest

from cftuv import mesh_identity as identity


class Rows(list):
    def foreach_get(self, name, target):
        target[:] = np.asarray([getattr(row, name) for row in self]).ravel()

    def foreach_set(self, name, values):
        for row, value in zip(self, values, strict=True):
            setattr(row, name, value)


class Attributes(dict):
    def new(self, name, data_type, domain):
        assert name not in self
        data = Rows(SimpleNamespace(value=0) for _ in range(4))
        self[name] = SimpleNamespace(name=name, domain=domain, data_type=data_type, data=data)
        return self[name]

    def remove(self, attr):
        del self[attr.name]


class Mesh(dict):
    session_uid = property(id)  # a copy of a datablock has its own

    def __init__(self):
        super().__init__(unrelated=456)
        self.attributes = Attributes()
        self.vertices = Rows(SimpleNamespace(co=[x, x, 0.0]) for x in range(4))
        self.edges = Rows(SimpleNamespace(vertices=pair, use_seam=True) for pair in [(1, 0), (1, 2), (2, 3), (0, 3), (2, 0)])
        self.faces((0, 1, 2), (0, 2, 3))

    def faces(self, *cycles):
        starts = accumulate(map(len, cycles), initial=0)
        self.polygons = Rows(SimpleNamespace(vertices=row, loop_total=len(row), loop_start=next(starts)) for row in cycles)
        self.loops = Rows(SimpleNamespace(vertex_index=v) for row in cycles for v in row)

    def __ne__(self, other):
        return self is not other


@pytest.fixture
def obj(monkeypatch):
    mesh = Mesh()
    monkeypatch.setattr(bpy, "data", SimpleNamespace(meshes=[mesh]), raising=False)
    return SimpleNamespace(type="MESH", name="Source", mode="OBJECT", data=mesh, session_uid=1)


def _faces(*indices):
    return SimpleNamespace(plan=SimpleNamespace(selected=frozenset(indices)))


def test_independent_bindings_use_one_layer_and_namespace_across_renames(obj):
    first = identity.capture(obj, (2, 0), None)
    second = identity.capture(obj, (3,), _faces(1))
    assert first["domain"] == "EDGE" and second["domain"] == "FACE"
    assert first["mesh_id"] == second["mesh_id"] == obj.data[identity.MESH_ID]
    assert list(obj.data.attributes) == [identity.VERTEX_ID] and obj.data["unrelated"] == 456
    assert identity.capture(obj, (0, 2), None) == first
    obj.name, obj.data.name = "Changed", "Also Changed"
    assert identity.resolve(obj, json.loads(json.dumps(first))) == (0, 2)
    assert identity.resolve(obj, json.loads(json.dumps(second))) == (1,)


def test_keys_use_stored_ids_and_resolve_unique_elements_in_current_order(obj):
    identity.capture(obj, [1], None)
    layer = obj.data.attributes[identity.VERTEX_ID]
    layer.data.foreach_set("value", (44, 11, 33, 22))
    edge = identity.capture(obj, [0], None)
    face = identity.capture(obj, [], _faces(0))
    assert edge["keys"] == [[11, 44]] and face["keys"] == [[11, 33, 44]]
    obj.data.edges.reverse()
    obj.data.edges[-1].vertices = (0, 1)
    obj.data.faces((0, 2, 3), (2, 0, 1))
    # This only checks key lookup. Accepting a new analysis requires the full native revision.
    assert identity.resolve(obj, edge) == (4,)
    assert identity.resolve(obj, face) == (1,)
    obj.data.faces((0, 2, 3), (2, 1, 0))
    with pytest.raises(ValueError, match="KEYS_MISSING"):
        identity.resolve(obj, face)


@pytest.mark.parametrize("faces", [False, True])
def test_duplicate_element_or_missing_element_never_falls_back_to_index(obj, faces):
    key = identity.capture(obj, (0,), _faces(0) if faces else None)
    if faces:
        obj.data.faces((0, 1, 2), (2, 0, 1))
    else:
        obj.data.edges[1].vertices = (0, 1)
    with pytest.raises(ValueError, match="KEYS_AMBIGUOUS"):
        identity.resolve(obj, key)
    if faces:
        obj.data.faces((1, 3, 2), (1, 0, 3))
    else:
        obj.data.edges[0].vertices = (1, 2)
        obj.data.edges[1].vertices = (1, 3)
    with pytest.raises(ValueError, match="KEYS_MISSING"):
        identity.resolve(obj, key)


@pytest.mark.parametrize("indices", [[], [-1], [5], [0, 0], [False], [1.0], ["1"]])
def test_invalid_selections_do_not_mark_the_mesh(obj, indices):
    with pytest.raises(ValueError, match="SELECTION_INVALID"):
        identity.capture(obj, indices, None)
    assert identity.MESH_ID not in obj.data and not obj.data.attributes


@pytest.mark.parametrize("change", [
    {"version": True}, {"version": 2}, {"domain": "VERTEX"}, {"keys": [[1, True]]},
    {"keys": [[1, 2], [1, 2]]}, {"keys": [[2, 3]]}, {"keys": []}, {"proof": "bad"},
    {"unexpected": 42}, {"mesh_id": "a" * 32},
])
def test_damaged_binding_cannot_retarget_even_another_real_edge(obj, change):
    binding = identity.capture(obj, (0,), None)
    with pytest.raises(ValueError, match="MESH_IDENTITY_"):
        identity.resolve(obj, {**binding, **change})


def test_missing_or_copied_namespace_never_repairs_on_read(obj):
    binding = identity.capture(obj, (0,), None)
    other = copy.deepcopy(obj.data)
    bpy.data.meshes.append(other)
    with pytest.raises(ValueError, match="NAMESPACE_COLLISION"):
        identity.resolve(obj, binding)
    del other[identity.MESH_ID]
    del obj.data[identity.MESH_ID]
    with pytest.raises(ValueError, match="NAMESPACE_MISSING"):
        identity.resolve(obj, binding)
    assert identity.MESH_ID not in obj.data


@pytest.mark.parametrize("values", [[0, 2, 3, 4], [3, 2, 3, 4], [1, 2, 4, 3]])
def test_corrupted_or_reordered_ids_even_outside_selection_are_refused(obj, values):
    binding = identity.capture(obj, [0], None)
    data = obj.data.attributes[identity.VERTEX_ID].data
    data.foreach_set("value", values)
    with pytest.raises(ValueError, match="VERTEX_IDS_INVALID|PROOF_MISMATCH"):
        identity.resolve(obj, binding)
    assert [row.value for row in data] == values


def test_deleted_layer_or_changed_mesh_counts(obj):
    binding = identity.capture(obj, [0], None)
    obj.data.edges.pop()
    with pytest.raises(ValueError, match="PROOF_MISMATCH"):
        identity.resolve(obj, binding)
    obj.data.attributes.clear()
    with pytest.raises(ValueError, match="ATTRIBUTE_MISSING"):
        identity.resolve(obj, binding)
    assert not obj.data.attributes


@pytest.mark.parametrize("invalid", [-1, 4])
def test_bad_vertex_index_never_wraps_to_a_valid_vertex(obj, invalid):
    binding = identity.capture(obj, [3], None)
    obj.data.edges[3].vertices = (0, invalid)
    with pytest.raises(ValueError, match="INDEX_INVALID"):
        identity.resolve(obj, binding)
    with pytest.raises(ValueError, match="INDEX_INVALID"):
        identity.capture(obj, [3], None)


@pytest.mark.parametrize("kind", ["FLOAT", "INT"])
def test_existing_foreign_attribute_without_namespace_is_untouched(obj, kind):
    other = obj.data.attributes.new(identity.VERTEX_ID, kind, "POINT")
    with pytest.raises(ValueError, match="ATTRIBUTE_CONFLICT|NAMESPACE_MISSING"):
        identity.capture(obj, (0,), None)
    assert obj.data.attributes[identity.VERTEX_ID] is other and identity.MESH_ID not in obj.data


def test_failed_stamp_removes_only_its_new_layer(obj, monkeypatch):
    def refuse(self, name, value):
        raise TypeError("read-only")

    monkeypatch.setattr(Mesh, "__setitem__", refuse)
    with pytest.raises(ValueError, match="WRITE_FAILED"):
        identity.capture(obj, (0,), None)
    assert not obj.data.attributes and obj.data == {"unrelated": 456}


def _set_ids(obj, *values):
    obj.data.attributes[identity.VERTEX_ID].data.foreach_set("value", values)


def _stamp(obj):
    return dict(obj.data), tuple(int(row.value) for row in obj.data.attributes[identity.VERTEX_ID].data)


def test_rebind_reorders_vertices_faces_and_edges_only_on_exact_keys(obj):
    edges = identity.capture(obj, (0, 3), None)
    face = identity.capture(obj, (), _faces(0))
    _set_ids(obj, 4, 2, 3, 1)
    swap = (3, 1, 2, 0)
    for edge in obj.data.edges:
        edge.vertices = tuple(swap[i] for i in edge.vertices)
    obj.data.edges.reverse()
    obj.data.faces((3, 2, 0), (1, 2, 3))
    before = _stamp(obj)
    with pytest.raises(ValueError, match="PROOF_MISMATCH"):
        identity.resolve(obj, edges)
    plan = identity.plan_rebind(obj, edges)
    second = identity.plan_rebind(obj, face, reuse=plan)
    assert plan.indices == (1, 4) and second.indices == (1,)
    assert not plan.forked and not plan.repairs
    assert _stamp(obj) == before
    with pytest.raises(FrozenInstanceError):
        plan.indices = ()
    plan.binding["keys"].clear()
    identity.apply_rebind(obj, plan)
    assert identity.resolve(obj, plan.binding) == (1, 4)
    assert identity.resolve(obj, second.binding) == (1,)
    assert _stamp(obj) == before


def test_missing_one_of_many_keys_does_not_silently_reduce_the_selection(obj):
    binding = identity.capture(obj, (0, 1), None)
    obj.data.edges.pop(1)
    before = _stamp(obj)
    with pytest.raises(ValueError, match="KEYS_MISSING"):
        identity.plan_rebind(obj, binding)
    plan = identity.plan_rebind(obj, binding, selected=(3, 1))
    assert plan.indices == (1, 3) and _stamp(obj) == before
    identity.apply_rebind(obj, plan)
    assert identity.resolve(obj, plan.binding) == (1, 3)


def test_missing_face_requires_explicit_replacement_and_duplicate_keys_are_never_persisted(obj):
    binding = identity.capture(obj, (), _faces(1))
    obj.data.faces((0, 1, 2), (3, 2, 0))
    with pytest.raises(ValueError, match="KEYS_MISSING"):
        identity.plan_rebind(obj, binding)
    plan = identity.plan_rebind(obj, binding, selected={1})
    assert plan.binding["keys"] == [[1, 4, 3]]
    obj.data.faces((0, 2, 3), (2, 3, 0))
    for selected in (None, (0,)):
        with pytest.raises(ValueError, match="KEYS_AMBIGUOUS"):
            identity.plan_rebind(obj, binding, selected=selected)


def test_zero_and_all_copies_of_duplicate_ids_are_repaired_without_guessing(obj):
    binding = identity.capture(obj, [0], None)
    _set_ids(obj, 1, 2, 1, 0)
    before = _stamp(obj)
    with pytest.raises(ValueError, match="KEYS_AMBIGUOUS"):
        identity.plan_rebind(obj, binding)
    plan = identity.plan_rebind(obj, binding, selected=[0])
    assert plan.repairs == 3 and _stamp(obj) == before
    assert plan.binding["keys"] == [[2, 5]]
    with pytest.raises(ValueError, match="VERTEX_IDS_INVALID"):
        identity.resolve(obj, binding)
    identity.apply_rebind(obj, plan)
    assert _stamp(obj)[1] == (5, 2, 6, 7)
    assert obj.data[identity.HIGH_WATER] == 7
    assert identity.resolve(obj, plan.binding) == (0,)
    identity.rollback_rebind(obj, plan)
    assert _stamp(obj) == before


def test_unrelated_duplicates_are_repaired_and_retired_ids_do_not_reappear(obj):
    binding = identity.capture(obj, [0], None)
    _set_ids(obj, 1, 2, 3, 3)
    first = identity.plan_rebind(obj, binding)
    assert first.repairs == 2 and first.indices == (0,)
    identity.apply_rebind(obj, first)
    assert _stamp(obj)[1] == (1, 2, 5, 6)
    _set_ids(obj, 1, 2, 0, 0)
    next_plan = identity.plan_rebind(obj, first.binding)
    identity.apply_rebind(obj, next_plan)
    assert _stamp(obj)[1] == (1, 2, 7, 8)


def test_legacy_recipe_uses_all_reserved_ids_and_rollback_removes_only_new_metadata(obj):
    primary = identity.capture(obj, [0], None)
    _set_ids(obj, 1, 2, 99, 100)
    old = identity.capture(obj, [2], None)
    del obj.data[identity.HIGH_WATER]
    _set_ids(obj, 1, 2, 0, 0)
    before = _stamp(obj)
    with pytest.raises(ValueError, match="KEYS_MISSING"):
        identity.plan_rebind(obj, old)
    rebuilt = identity.plan_rebind(obj, old, selected=(2,))
    assert rebuilt.binding["keys"] == [[101, 102]]
    unreserved = identity.plan_rebind(obj, primary)
    with pytest.raises(ValueError, match="RESERVATION_MISSING"):
        identity.plan_rebind(obj, old, reuse=unreserved)
    plan = identity.plan_rebind(obj, primary, reserved_max=100)
    sibling = identity.plan_rebind(obj, old, selected=(2,), reuse=plan)
    identity.apply_rebind(obj, plan)
    assert _stamp(obj)[1] == (1, 2, 101, 102)
    assert identity.resolve(obj, sibling.binding) == (2,)
    identity.rollback_rebind(obj, plan)
    assert _stamp(obj) == before


def test_copy_fork_is_explicit_and_both_recipes_use_the_same_namespace(obj):
    first = identity.capture(obj, [0], None)
    other = identity.capture(obj, (), _faces(1))
    clone = copy.deepcopy(obj)
    bpy.data.meshes.append(clone.data)
    before = _stamp(obj)
    with pytest.raises(ValueError, match="NAMESPACE_COLLISION"):
        identity.plan_rebind(clone, first)
    plan = identity.plan_rebind(clone, first, fork=True)
    sibling = identity.plan_rebind(clone, other, reuse=plan)
    assert plan.forked and sibling.forked and plan.binding["mesh_id"] == sibling.binding["mesh_id"]
    assert _stamp(obj) == _stamp(clone) == before
    with pytest.raises(ValueError, match="PLAN_STALE"):
        identity.apply_rebind(obj, plan)
    identity.apply_rebind(clone, plan)
    assert _stamp(obj) == before and _stamp(clone)[1] == before[1]
    assert identity.resolve(obj, first) == identity.resolve(clone, plan.binding)
    assert identity.resolve(obj, other) == identity.resolve(clone, sibling.binding)
    identity.rollback_rebind(clone, plan)
    assert _stamp(obj) == _stamp(clone) == before


def test_explicit_reparent_needs_both_override_and_fork_and_preserves_target_namespace(obj):
    foreign = identity.capture(obj, (0,), None)
    target = SimpleNamespace(type="MESH", name="Other", mode="OBJECT", data=Mesh(), session_uid=2)
    bpy.data.meshes.append(target.data)
    local = identity.capture(target, (1,), None)
    before = _stamp(target)
    for options in ({}, {"fork": True}, {"selected": (2,)}):
        with pytest.raises(ValueError, match="NAMESPACE_MISMATCH"):
            identity.plan_rebind(target, foreign, **options)
    plan = identity.plan_rebind(target, foreign, selected=(2,), fork=True)
    assert not plan.forked and plan.binding["mesh_id"] == local["mesh_id"]
    identity.apply_rebind(target, plan)
    assert _stamp(target) == before and identity.resolve(target, plan.binding) == (2,)


@pytest.mark.parametrize("change", ["points", "edges", "faces", "seams", "ids", "copy", "namespace", "high", "target"])
def test_stale_plan_never_overwrites_intervening_edits(obj, change):
    key = identity.capture(obj, [0], None)
    _set_ids(obj, 1, 2, 3, 0)
    plan = identity.plan_rebind(obj, key)
    if change == "points":
        obj.data.vertices[3].co[0] += 0.25
    elif change == "edges":
        obj.data.edges.reverse()
    elif change == "faces":
        obj.data.faces((0, 1, 2), (3, 2, 0))
    elif change == "seams":
        obj.data.edges[2].use_seam = False
    elif change == "ids":
        _set_ids(obj, 1, 2, 3, 9)
    elif change == "copy":
        bpy.data.meshes.append(copy.deepcopy(obj.data))
    elif change == "namespace":
        obj.data[identity.MESH_ID] = "f" * 32
    elif change == "high":
        obj.data[identity.HIGH_WATER] += 1
    else:
        obj.data = copy.deepcopy(obj.data)
    changed = _stamp(obj)
    with pytest.raises(ValueError, match="PLAN_STALE"):
        identity.apply_rebind(obj, plan)
    assert _stamp(obj) == changed


@pytest.mark.parametrize("silent", [True, False])
def test_partial_or_silent_write_failure_restores_all_ids_and_counter(obj, monkeypatch, silent):
    binding = identity.capture(obj, [0], None)
    _set_ids(obj, 1, 2, 3, 3)
    before = _stamp(obj)
    plan = identity.plan_rebind(obj, binding)

    def broken(name, values):
        rows[2].value = values[2]
        if not silent:
            raise RuntimeError("partial write")

    rows = obj.data.attributes[identity.VERTEX_ID].data
    monkeypatch.setattr(rows, "foreach_set", broken)
    with pytest.raises(ValueError, match="WRITE_FAILED"):
        identity.apply_rebind(obj, plan)
    assert _stamp(obj) == before


def test_failed_namespace_assignment_undoes_id_and_counter_updates(obj, monkeypatch):
    binding = identity.capture(obj, [0], None)
    bpy.data.meshes.append(copy.deepcopy(obj.data))
    _set_ids(obj, 1, 2, 3, 0)
    before = _stamp(obj)
    plan = identity.plan_rebind(obj, binding, fork=True)

    def write(mesh, key, value):
        if key == identity.MESH_ID:
            raise TypeError("denied")
        dict.__setitem__(mesh, key, value)

    monkeypatch.setattr(Mesh, "__setitem__", write)
    with pytest.raises(ValueError, match="WRITE_FAILED"):
        identity.apply_rebind(obj, plan)
    assert _stamp(obj) == before


def test_broken_attributes_high_water_and_id_exhaustion_refuse_before_writing(obj):
    key = identity.capture(obj, [0], None)
    _set_ids(obj, 1, 2, 0, 3)
    for high, code in ((-1, "HIGH_WATER_INVALID"), ("other", "HIGH_WATER_INVALID"), (2**31 - 1, "IDS_EXHAUSTED")):
        obj.data[identity.HIGH_WATER] = high
        previous = _stamp(obj)
        with pytest.raises(ValueError, match=code):
            identity.plan_rebind(obj, key)
        assert _stamp(obj) == previous
    obj.data.attributes.clear()
    with pytest.raises(ValueError, match="ATTRIBUTE_MISSING"):
        identity.plan_rebind(obj, key, selected=[0], fork=True)
    obj.mode = "EDIT"
    with pytest.raises(ValueError, match="OBJECT_MODE_REQUIRED"):
        identity.plan_rebind(obj, key)


def test_rollback_cannot_clobber_intervening_edits(obj):
    key = identity.capture(obj, [0], None)
    _set_ids(obj, 1, 2, 3, 0)
    plan = identity.plan_rebind(obj, key)
    identity.apply_rebind(obj, plan)
    _set_ids(obj, 1, 2, 3, 42)
    after = _stamp(obj)
    with pytest.raises(ValueError, match="PLAN_STALE"):
        identity.rollback_rebind(obj, plan)
    assert _stamp(obj) == after


def test_initial_stamp_does_not_repurpose_foreign_counter(obj):
    obj.data[identity.HIGH_WATER] = "another tool"
    with pytest.raises(ValueError, match="ATTRIBUTE_CONFLICT"):
        identity.capture(obj, [0], None)
    assert obj.data[identity.HIGH_WATER] == "another tool"
    assert identity.MESH_ID not in obj.data and not obj.data.attributes


@pytest.mark.parametrize("options", [{"reuse": object()}, {"fork": 1}, {"reserved_max": -1}, {"selected": []}])
def test_bad_rebind_options_do_not_modify_source(obj, options):
    key = identity.capture(obj, [0], None)
    before = _stamp(obj)
    with pytest.raises(ValueError, match="OPTIONS_INVALID|SELECTION_INVALID"):
        identity.plan_rebind(obj, key, **options)
    assert _stamp(obj) == before
