"""blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tests/blender/test_decal_rebind_hotspot.py"""

import sys
import tempfile
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_decal_rebind as rebind  # noqa: E402
import test_decal_reopen_faces as faces  # noqa: E402
from cftuv import envelope_decal_reopen as saved, hotspot_live as live, hotspot_refresh  # noqa: E402
from cftuv.hotspot_blender import face_codes, mesh_record, read_markup_text, write_markup_text  # noqa: E402
from cftuv.hotspot_islands import code_for  # noqa: E402


def _toggle_seam(mesh):
    mesh.edges[0].use_seam = not mesh.edges[0].use_seam
    mesh.update()


def _swap(source, target, edit):
    mesh = target.data
    digest = mesh[saved.MAPPING]
    assert saved.mapping_current(mesh)
    if edit == "seam":
        _toggle_seam(mesh)
    elif edit == "uv":
        mesh.uv_layers.active.data[0].uv.x += 0.125
        mesh.update()
    before = faces.reopen._state(target)
    assert saved.mapping_current(mesh) == (edit is None)
    assert bpy.ops.hotspotuv.hotspot_swap_wings() == {"FINISHED"}
    record, error = mesh_record(mesh)
    assert record and not error and record.segments and not record.islands, error
    assert record.default == code_for(faces.hotspot._marks()[1], True)
    assert (face_codes(mesh, len(mesh.polygons)) == record.default).all()
    after = faces.reopen._state(target)
    assert after["uv"] != before["uv"] and after["edges"] == before["edges"]
    rebind._move(source)
    if edit:
        assert mesh[saved.MAPPING] == digest and not saved.mapping_current(mesh)
        rebind._deny("REOPEN_DECAL_CHANGED", confirmed=True)
    else:
        assert mesh[saved.MAPPING] != digest and saved.mapping_current(mesh)
        old_uid = mesh.session_uid
        assert bpy.ops.hotspotuv.rebind_decal(confirmed=True) == {"FINISHED"}
        assert target.data.session_uid != old_uid and saved.mapping_current(target.data)
        assert mesh_record(target.data) == (record, "")
        assert faces.reopen._state(target)["positions"] != after["positions"]


def _draft(y):
    name = faces.hotspot.TEXT
    markup, problems = read_markup_text(name)
    assert markup and not problems, problems
    marks = tuple(replace(mark, y=y) if mark.id == 1 else mark for mark in markup.marks)
    assert not write_markup_text(name, replace(markup, marks=marks))
    return name


def _live(target, edit):
    mesh = target.data
    if edit == "before":
        _toggle_seam(mesh)
    baseline = faces.reopen._state(target)
    with patch.object(hotspot_refresh, "changed_islands", side_effect=RuntimeError("after remap")):
        assert live.HOTSPOT_MARKUP_LIVE_FAILED in live.preview(_draft(1088))
    assert faces.reopen._state(target) == baseline
    for y in (1152, 1280):
        line = live.preview(_draft(y))
        assert live.HOTSPOT_MARKUP_LIVE_APPLIED in line and live.HOTSPOT_MARKUP_LIVE_FAILED not in line, line
        record, error = mesh_record(mesh)
        assert record and record.mapping(record.default).mark.y == y, error
        assert saved.mapping_current(mesh) == (edit is None or (edit == "during" and y == 1152))
        if edit == "during" and y == 1152:
            _toggle_seam(mesh)
            baseline["edges"] = faces.reopen._state(target)["edges"]
    assert live.HOTSPOT_MARKUP_LIVE_WITHDRAWN in live.withdraw(live.WITHDRAW_CLOSE)
    assert faces.reopen._state(target) == baseline
    assert bpy.ops.hotspotuv.hotspot_refresh_markup(text_name=faces.hotspot.TEXT) == {"FINISHED"}
    assert faces.reopen._state(target)["uv"] != baseline["uv"]
    assert saved.mapping_current(mesh) == (edit is None)
    if edit:
        assert mesh[saved.MAPPING] == baseline["mesh_props"][saved.MAPPING]
        rebind._deny("REOPEN_DECAL_CHANGED", confirmed=True)


def _main(path):
    source, target, _, _ = faces._bake(faces.BOTH, False)
    faces._activate(source, target)
    names = (source.name, target.name)
    rebind._save(path)
    _swap(source, target, "seam")
    for edit in ("uv", None):
        _swap(*rebind._open(path, names), edit)
    for edit in ("before", "during", None):
        _, target = rebind._open(path, names)
        _live(target, edit)


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    faces.cftuv.register()
    try:
        with tempfile.TemporaryDirectory(prefix="decal-rebind-hotspot-") as directory:
            _main(Path(directory) / "base.blend")
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
    print("DECAL_REBIND_HOTSPOT_BLENDER_OK", flush=True)
