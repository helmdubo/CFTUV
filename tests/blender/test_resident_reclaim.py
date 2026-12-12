"""External edits disable lean frames. An explicit full update can reacquire the target."""

from pathlib import Path
import sys
from unittest.mock import patch

import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(Path(__file__).resolve().parent)]
if "--" in sys.argv:
    sys.path[3:3] = sys.argv[sys.argv.index("--") + 1:]
from test_envelope_debug_bridge import REPO_ROOT
assert REPO_ROOT == ROOT
from test_resident_history_blender import _press, fixture
import cftuv
from cftuv import envelope_production_mesh as mesh, envelope_width_live as live, envelope_width_mesh_preview as preview
from cftuv.envelope_alpha_preview import PreviewRequestV1, PreviewUnavailable


def request(controller, width):
    record = controller.width_build
    source = bpy.data.objects[record.source_name]
    target = live.target_of(fixture._settings(), fixture._decal_settings(), record)
    target = live._bind_target(record, target, source, mesh.find_decal_object(source))
    return PreviewRequestV1(1, width, target, 0.)


def fail_once(op):
    calls = []

    def write(*args, **kwargs):
        calls.append(True)
        if len(calls) == 1:
            raise RuntimeError("injected after clear")
        return op(*args, **kwargs)
    return write


def run():
    controller = _press()
    original = fixture._digest()
    base = controller.width_displayed
    width = base.alpha + 0.01
    req = request(controller, width)
    job = live._begin(controller, req)
    job.join()
    value = job.result()
    assert not job.valid(controller, width)
    with patch.object(preview, "same_layout_of", return_value=False), patch.object(mesh, "_write_topology", fail_once(mesh._write_topology)):
        assert preview.lean_exact_now(controller, value) == "DECAL_MESH_WRITE_FAILED"
    assert original == fixture._digest() and controller.width_mesh_owner.sample is controller.width_displayed is base
    decal = bpy.data.objects[fixture.DECAL]
    decal.data = decal.data.copy()
    preview.drop_model(controller, preview.MESH_DATABLOCK_REPLACED)
    layer = decal.data.uv_layers[mesh.DECAL_UV_LAYER].data
    layer[0].uv.x += 0.05
    manual = fixture._digest()
    assert original != manual and controller.width_displayed is None
    req = request(controller, width)
    job = live._begin(controller, req)
    job.join()
    layer[0].uv.x += 0.02
    changed = fixture._digest()
    try:
        live._apply(controller, req, job, job.result())
        raise AssertionError("accepted a post-request UV edit")
    except PreviewUnavailable as exc:
        assert "WIDTH_EXTERNAL_MESH_CHANGED" in str(exc)
    assert changed == fixture._digest()
    job = live._begin(controller, req)
    job.join()
    with patch.object(mesh, "_write_topology", fail_once(mesh._write_topology)):
        try:
            live._apply(controller, req, job, job.result())
            raise AssertionError("expected an injected failure")
        except PreviewUnavailable as exc:
            assert "DECAL_MESH_WRITE_FAILED" in str(exc), exc
    assert fixture._digest() == changed and controller.width_displayed is None
    job = live._begin(controller, req)
    job.join()
    live._apply(controller, req, job, job.result())
    assert controller.width_mesh_owner.sample is controller.width_displayed is controller.width_engine.committed
    assert controller.width_displayed.alpha == width
    assert original != fixture._digest() != changed
    print("RESIDENT_RECLAIM_OK")


if __name__ == "__main__":
    cftuv.register()
    try:
        run()
    finally:
        cftuv.unregister()
