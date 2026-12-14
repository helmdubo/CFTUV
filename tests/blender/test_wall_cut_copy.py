"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_wall_cut_copy.py"""

import sys
import tempfile
from pathlib import Path
from unittest.mock import patch

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_decal_rebind as rebind  # noqa: E402
import test_wall_cut as wall  # noqa: E402
from cftuv import envelope_decal_rebind, envelope_wall_records as records, mesh_identity  # noqa: E402

reopen = wall.reopen
FIRST = (1, -1)
SECOND = (1, 1)


def _state(source):
    return ({o.name: rebind._state(o) for o in (source, *source.children)}, source.data[records.RECORDS])


def _row(source):
    row, = records.read_records(source.data, source.data[mesh_identity.MESH_ID]).values()
    return row


def _refuse(source, copy, code, **options):
    def snapshot():
        bpy.context.view_layer.update()
        return rebind._all_objects(), _state(source), _state(copy)

    before = snapshot()
    assert bpy.ops.hotspotuv.separate_wall_copy.poll()
    try:
        result = bpy.ops.hotspotuv.separate_wall_copy(**options)
    except RuntimeError as exc:
        assert code in str(exc), (code, exc)
    else:
        assert result == {"CANCELLED"} and code in reopen.bevel._decal_settings().status, (code, result)
    assert snapshot() == before, code
    print("WALL_COPY_REFUSED", code, flush=True)


def _failed_write(source, copy):
    publish = envelope_decal_rebind._publish
    original = copy.data[mesh_identity.MESH_ID]
    attempted = []

    class FailAfterWrites(list):
        def __iter__(self):
            yield from super().__iter__()
            # The initial pass only snapshots the properties for rollback.
            if copy.data[mesh_identity.MESH_ID] != original:
                attempted.append(_row(copy))
                raise RuntimeError("WALL_COPY_TEST_FAILURE")

    def fail_after_journal(obj, decal, plan, candidate, updates):
        assert obj == copy and decal is candidate is None
        publish(obj, decal, plan, candidate, FailAfterWrites(updates))

    with patch.object(envelope_decal_rebind, "_publish", fail_after_journal):
        _refuse(source, copy, "WALL_COPY_TEST_FAILURE", confirmed=True)
    assert len(attempted) == 1 and copy.data[mesh_identity.MESH_ID] == original


def _move(source, corner, *, linked, target=None):
    wall._select(source, corner)
    if linked:
        return wall._move(source, corner, target, create_decal=target is None)
    assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True) == {"FINISHED"}
    wall._check_cut(source, corner)
    assert not source.children


def _case(path, *, linked):
    if linked:
        source, manual = wall._fixture()
    else:
        source = wall._fixture(fresh=True)
    target = _move(source, FIRST, linked=linked)
    bpy.ops.object.mode_set(mode="OBJECT")
    original = _state(source)
    old = _row(source)
    copy = rebind._copy(source)
    copy.location.x += 12
    rebind._active(copy)
    assert copy.data != source.data and copy.data[mesh_identity.MESH_ID] == source.data[mesh_identity.MESH_ID]
    assert _row(copy) == old
    if linked:
        sibling = rebind._copy(manual, copy)
        rebind._active(copy)
        _refuse(source, copy, "WALL_CUT_FOLLOWER_MISSING_OR_DUPLICATED", confirmed=True)
        follower = rebind._copy(target, copy)
        rebind._active(copy)
    _refuse(source, copy, "WALL_COPY_CONFIRM_REQUIRED")
    _failed_write(source, copy)
    before = rebind._state(copy)
    identities = reopen._identities((copy, *copy.children))
    assert bpy.ops.hotspotuv.separate_wall_copy(confirmed=True) == {"FINISHED"}
    bpy.context.view_layer.update()
    after = rebind._state(copy)
    assert before[1] != after[1] and before[0] == after[0] and before[2:] == after[2:]
    assert identities == reopen._identities((copy, *copy.children))
    assert _state(source) == original
    new = _row(copy)
    for key in ("layer", "uv", "edges", "joints"):
        assert new[key] == old[key], key
    if linked:
        assert new["token"] == follower[records.FOLLOW] != target[records.FOLLOW] == old["token"]
        assert records.FOLLOW not in sibling
        for child, parent in ((sibling, manual), (follower, target)):
            assert rebind._indices(copy, child) == rebind._indices(source, parent)
            assert reopen._state(child)["uv"] == reopen._state(parent)["uv"]
    else:
        assert not new["token"] and not copy.children

    saved = _state(copy)
    names = (source.name, copy.name)
    rebind._save(path)
    source, copy = rebind._open(path, names)
    assert _state(source) == original and _state(copy) == saved
    follower = None
    if linked:
        follower, = (obj for obj in copy.children if obj.get(records.FOLLOW) == new["token"])
    reopen._enter_edge_selection(copy, [])
    wall._check_cut(copy, FIRST)
    _move(copy, SECOND, linked=linked, target=follower)
    bpy.ops.object.mode_set(mode="OBJECT")
    assert _state(source) == original
    moved = _row(copy)
    assert moved["edges"] != new["edges"] and moved["token"] == new["token"]
    if linked:
        assert moved["edges"] == rebind._binding(follower)["keys"]
        sibling, = set(copy.children) - {follower}
        assert rebind._state(sibling) == saved[0][sibling.name]
        wall._check_decal(sibling, (-1, -1))


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    reopen.cftuv.register()
    try:
        with tempfile.TemporaryDirectory(prefix="wall-copy-") as directory:
            _case(Path(directory) / "plain.blend", linked=False)
            _case(Path(directory) / "linked.blend", linked=True)
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("WALL_CUT_COPY_OK", flush=True)
