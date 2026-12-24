"""A duplicate with saved wall cuts cannot fork only its decal recipes."""

from copy import deepcopy
from types import SimpleNamespace

import bpy
import pytest

from cftuv import envelope_decal_rebind as rebind, envelope_wall_records as wall, mesh_identity as identity
from test_mesh_identity import _stamp, obj  # noqa: F401 - shared object fixture


@pytest.mark.parametrize("attributes, allowed", [
    (dict(library=None, override_library=None, is_editable=True), True),
    (dict(library=object(), override_library=None, is_editable=True), False),
    (dict(library=None, override_library=object(), is_editable=True), False),
    (dict(library=None, override_library=None, is_editable=False), False),
])
def test_local_editability_needs_no_library_no_override_and_an_editable_id(attributes, allowed):
    assert rebind.local_editable(SimpleNamespace(**attributes)) is allowed


@pytest.mark.parametrize("replace", [False, True])
def test_wall_fork_refused_before_staging_even_without_a_follower(obj, replace):
    binding = identity.capture(obj, (0,), None)
    obj.data[wall.RECORDS] = wall.encoded(binding["mesh_id"], {})
    obj.children = ()
    clone = deepcopy(obj)
    bpy.data.meshes.append(clone.data)
    for i, edge in enumerate(clone.data.edges):
        edge.index, edge.select, edge.hide = i, i == 1, False
    before = _stamp(obj)
    with pytest.raises(ValueError, match="^WALL_CUT_FORK_UNSUPPORTED"):
        rebind._resolve(clone, object(), binding, replace, True)
    assert _stamp(obj) == _stamp(clone) == before


@pytest.mark.parametrize("copy", [False, True])
def test_manual_rebind_allows_a_unique_wall_or_a_copy_without_wall_records(obj, copy):
    binding = identity.capture(obj, (0,), None)
    obj.children = ()
    bpy.data.objects = ()
    target = obj
    if copy:
        target = deepcopy(obj)
        bpy.data.meshes.append(target.data)
    else:
        obj.data[wall.RECORDS] = wall.encoded(binding["mesh_id"], {})
    plan, _, updates = rebind._resolve(target, object(), binding, False, True)
    assert plan.forked is copy and plan.indices == (0,) and not updates
