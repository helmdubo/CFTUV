"""Compare the reference face button with the direct native mesh session in Blender."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT  # noqa: E402

assert REPO_ROOT == Path(__file__).resolve().parents[2]

import test_bevel_both_hotspot as H  # noqa: E402
import test_bevel_faces_build as T  # noqa: E402


def _state(mesh):
    positions, corners, counts, uv, seams = H._state(mesh)
    return {
        "positions": positions,
        "corners": corners,
        "counts": counts,
        "uv": uv,
        "seams": seams,
        "domains": H._read(mesh.attributes["cftuv_domain"].data, "value", np.int32),
        "owners": H._read(mesh.attributes["cftuv_owner"].data, "value", np.int32),
        "wings": mesh.get("cftuv_bevel_wings"),
    }


def _equal(label, expected, actual):
    for key, before in expected.items():
        after = actual[key]
        if isinstance(before, np.ndarray):
            assert before.shape == after.shape, (label, key, before.shape, after.shape)
            assert before.tobytes() == after.tobytes(), (label, key, np.sum(before != after), np.max(np.abs(before - after)))
        else:
            assert before == after, (label, key, before, after)


def _case(shape, side, resident):
    from cftuv.envelope_resident import HostAnalysis, Session

    T._clean()
    os.environ["CFTUV_RESIDENT"] = str(int(resident))
    name = "faces_" + shape
    T._settings().envelope_debug_alpha = {"cube": T.BOTH_ALPHA, "columns": T.ALPHA, "split": 0.3}[shape]
    if shape == "cube":
        obj = T._modifier_bevel(name, "cube", 2, True)
    else:
        obj = T._object(name, T._noisy_wall(0.04 if shape == "columns" else 0.12, levels=3))
    bevel = frozenset(p.index for p in obj.data.polygons if p.material_index == 1)
    T._enter_face_selection(obj, bevel)
    initial = T._mesh_state(obj)

    def press():
        built, refused, status, _ = T._press(obj, side)
        controller = T._controller()
        assert isinstance(controller.width_build.analysis_bundle, HostAnalysis) == resident
        assert isinstance(controller.width_engine, Session) == resident
        assert T._mesh_state(obj) == initial
        mesh = bpy.data.objects[name + ".CFTUV_Decal"].data
        assert (mesh.get("cftuv_bevel_wings") is not None) == (side == "BOTH")
        return (built, refused, status), _state(mesh)

    outcome, state = press()
    if shape == "columns":
        assert "BEVEL_COPY_RAIL_SPLIT " in outcome[2] and "BEVEL_COPY_RAIL_UNPAIRED" not in outcome[2], outcome
    if shape == "split":
        assert "BOTH_PATCH_SPLIT 1 -> " in outcome[2], outcome
    again, repeated = press()
    assert again == outcome, (outcome, again)
    _equal((shape, side, "repeat"), state, repeated)
    bpy.ops.object.mode_set(mode="OBJECT")
    return outcome, state


def _main():
    import cftuv
    from cftuv.envelope_domain_pool import shutdown_domain_pool

    os.environ["CFTUV_PLAYBACK"] = "1"
    cftuv.register()
    T._settings().envelope_debug_workers = 0
    try:
        for shape, side in (("cube", "INWARD"), ("cube", "OUTWARD"), ("cube", "BOTH"), ("columns", "BOTH"), ("split", "BOTH")):
            reference, before = _case(shape, side, False)
            result, after = _case(shape, side, True)
            assert reference == result, (shape, side, reference, result)
            _equal((shape, side, "direct"), before, after)
            print("FACE PARITY", shape, side, result, flush=True)
        T._run_the_live_width_of_both_equals_a_press_at_that_width()
        H._run_a_refused_patch_is_split_into_pieces_under_hotspot()
        print("FACE PARITY LIVE AND HOTSPOT OK", flush=True)
    finally:
        shutdown_domain_pool()


if __name__ == "__main__":
    _main()
