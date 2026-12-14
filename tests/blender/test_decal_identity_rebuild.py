"""blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tests/blender/test_decal_identity_rebuild.py"""

import json
import sys
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT  # noqa: E402
import test_decal_reopen as reopen  # noqa: E402
from cftuv import mesh_identity  # noqa: E402


def _run():
    assert Path(mesh_identity.__file__).resolve().is_relative_to(REPO_ROOT)
    source, bottom, top = reopen._make()
    decals = (bottom, top)
    before = [reopen._state(obj) for obj in decals]
    identities = reopen._identities(decals)
    bottom_key, top_key = (json.loads(obj[reopen.RECIPE])["binding"] for obj in decals)
    (lower,) = mesh_identity.resolve(source, bottom_key)
    (upper,) = mesh_identity.resolve(source, top_key)
    assert lower != upper

    bpy.ops.object.select_all(action="DESELECT")
    reopen._enter_edge_selection(source, [])
    bm = bmesh.from_edit_mesh(source.data)
    swap = {lower: upper, upper: lower}
    bm.edges.sort(key=lambda edge: swap.get(edge.index, edge.index))
    bm.edges.index_update()
    bm.edges.ensure_lookup_table()
    bm.edges[upper].select_set(True)
    bmesh.update_edit_mesh(source.data)

    # The same numeric selection now points at the opposite seam.
    selected = [edge.index for edge in bm.edges if edge.select]
    assert selected == [upper]
    assert reopen.mesh.selection_key(selected, None) == top[reopen.mesh.DECAL_SELECTION_PROPERTY]
    assert mesh_identity.resolve(source, top_key) == (lower,)
    assert mesh_identity.resolve(source, bottom_key) == (upper,)
    assert all(v.co.z == -1.0 for v in bm.edges[upper].verts)

    report = ""
    try:
        result = bpy.ops.hotspotuv.build_envelope_decal_mesh()
    except RuntimeError as exc:  # Blender raises on an operator ERROR report.
        result, report = {"CANCELLED"}, str(exc)
    status = reopen.bevel._decal_settings().status
    assert result == {"CANCELLED"} and "REBUILD_BINDING_CHANGED" in status + report, (result, status, report)
    assert set(source.children) == set(decals)
    assert reopen._identities(decals) == identities
    assert [reopen._state(obj) for obj in decals] == before


if __name__ == "__main__":
    reopen.cftuv.register()
    try:
        _run()
        print("DECAL_IDENTITY_REBUILD_BLENDER_OK", flush=True)
    finally:
        if (pool := sys.modules.get("cftuv.envelope_domain_pool")) is not None:
            pool.shutdown_domain_pool()
