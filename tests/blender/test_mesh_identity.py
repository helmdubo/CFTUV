"""blender -b --factory-startup --disable-autoexec --python-exit-code 1 --python tests/blender/test_mesh_identity.py"""

import json
import sys
import tempfile
from pathlib import Path
from types import SimpleNamespace

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from cftuv import mesh_identity as identity


def _snapshot(mesh):
    bm = bmesh.from_edit_mesh(mesh)
    return (
        tuple((v.index, tuple(v.co), v.select) for v in bm.verts),
        tuple((e.index, tuple(v.index for v in e.verts), e.select, e.seam) for e in bm.edges),
        tuple((f.index, tuple(v.index for v in f.verts), f.select) for f in bm.faces),
        tuple((type(v), v.index) for v in bm.select_history),
    )


def _transaction(cube, edge, face):
    mesh = cube.data
    original = mesh.copy()
    namespace, high = mesh[identity.MESH_ID], mesh[identity.HIGH_WATER]
    rows = mesh.attributes[identity.VERTEX_ID].data
    outside = set(item.value for item in rows) - {v for key in edge["keys"] for v in key}
    row = next(item for item in rows if item.value in outside)
    row.value = 0
    damaged = [item.value for item in rows]
    selected = tuple(e.select for e in mesh.edges)
    plan = identity.plan_rebind(cube, edge, fork=True)
    sibling = identity.plan_rebind(cube, face, selected=(3, 5), reuse=plan)
    assert plan.repairs == 1 and plan.forked and mesh[identity.MESH_ID] == namespace
    assert [item.value for item in rows] == damaged
    identity.apply_rebind(cube, plan)
    assert mesh[identity.HIGH_WATER] == high + 1 and original[identity.HIGH_WATER] == high
    assert original[identity.MESH_ID] == namespace != mesh[identity.MESH_ID]
    assert identity.resolve(cube, plan.binding) == (1, 6)
    assert identity.resolve(cube, sibling.binding) == (3, 5)
    identity.rollback_rebind(cube, plan)
    assert mesh[identity.MESH_ID] == namespace and mesh[identity.HIGH_WATER] == high
    assert [item.value for item in rows] == damaged and tuple(e.select for e in mesh.edges) == selected


def main():
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    cube = bpy.context.object
    cube.data.edges[1].use_seam = True
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(cube.data)
    bm.edges.ensure_lookup_table()
    bm.edges[2].select_set(True)
    bm.select_history.add(bm.edges[2])
    before = _snapshot(cube.data)
    edge = identity.capture(cube, [6, 1], None)
    face = identity.capture(cube, [6, 1], SimpleNamespace(plan=SimpleNamespace(selected={3, 5})))
    assert edge == identity.capture(cube, [1, 6], None)
    assert identity.resolve(cube, edge) == (1, 6)
    assert identity.resolve(cube, face) == (3, 5)
    assert _snapshot(cube.data) == before
    cube["bindings"] = json.dumps((edge, face))
    cube.name, cube.data.name = "Renamed", "Renamed Mesh"
    with tempfile.TemporaryDirectory() as temp:
        for mode in ("EDIT", "OBJECT"):
            if cube.mode != mode:
                bpy.ops.object.mode_set(mode=mode)
            path = str(Path(temp) / f"mesh_identity_{mode}.blend")
            bpy.ops.wm.save_as_mainfile(filepath=path)
            bpy.ops.wm.open_mainfile(filepath=path)
            cube = bpy.data.objects["Renamed"]
            edge, face = json.loads(cube["bindings"])
            assert identity.resolve(cube, edge) == (1, 6)
            assert identity.resolve(cube, face) == (3, 5)
        assert identity.capture(cube, (1, 6), None) == edge
        _transaction(cube, edge, face)
        try:
            identity.resolve(cube, edge)
        except ValueError as exc:
            assert str(exc) == "MESH_IDENTITY_NAMESPACE_COLLISION"
        else:
            raise AssertionError("a copied namespace must not resolve")
    print("MESH_IDENTITY_BLENDER_OK")


if __name__ == "__main__":
    main()
