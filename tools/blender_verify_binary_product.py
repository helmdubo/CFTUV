"""Cold-build acceptance in a factory Blender with an unpacked client addon and its modules."""

import argparse
import importlib.abc
import json
import os
import sys
import traceback
from pathlib import Path


class ClientImports(importlib.abc.MetaPathFinder):
    forbidden = frozenset({"cftuv_envelope", "sympy", "mpmath"})

    def __init__(self):
        self.attempts = []

    def find_spec(self, fullname, path, target=None):
        if fullname.partition(".")[0] in self.forbidden:
            self.attempts.append(fullname)
            raise ModuleNotFoundError(f"Developer-only kernel dependency in Blender client: {fullname}")


def check(args, report):
    import bpy

    os.environ["CFTUV_SNAPSHOT_BYTE_CHECK"] = "all"
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import blender_tree_ab as field

    guard = ClientImports()
    report["forbidden_imports"] = guard.attempts
    if any(name in sys.modules for name in (*guard.forbidden, "cftuv", "cftuv_native")):
        raise RuntimeError("Run in a fresh Blender with --factory-startup")
    sys.meta_path.insert(0, guard)
    sys.path[:0] = [str(args.addons.resolve()), str(args.modules.resolve())]
    import cftuv

    if Path(cftuv.__file__).resolve().parent != args.addons.resolve() / "cftuv":
        raise RuntimeError(f"Unexpected addon origin {cftuv.__file__}")
    cftuv.register()
    case = field.parse_case(args.case)
    _, obj, settings, mesh_settings = field._open_case(argparse.Namespace(scene_kind=case.scene, mesh=case.mesh))
    settings.envelope_debug_engine = "QUEUE"
    settings.envelope_debug_workers = 0
    settings.envelope_debug_fan_density = case.density
    settings.envelope_debug_max_stretch = case.stretch
    settings.envelope_debug_alpha = case.alpha
    mesh_settings.kernel_backend = "NATIVE"
    if case.offset >= 0:
        mesh_settings.offset = case.offset
    selected = field.select_edges(obj, "stored" if case.scene == "cover008" else "seam")
    name = obj.name + ".CFTUV_Decal"
    if not selected:
        raise RuntimeError("The field recipe did not select any source edges")
    previous = bpy.data.objects.get(name)
    if previous is not None:
        bpy.data.objects.remove(previous, do_unlink=True)
    status = bpy.ops.hotspotuv.build_envelope_decal_mesh()
    if status != {"FINISHED"}:
        raise RuntimeError(f"Build Decal Mesh returned {status}")
    mesh = bpy.data.objects[name].data
    from cftuv.envelope_production_mesh import mesh_content_digest

    digest = mesh_content_digest(mesh)
    report.update(faces=len(mesh.polygons), uv_layers=len(mesh.uv_layers), mesh_digest=digest)
    if guard.attempts or not len(mesh.polygons) or not len(mesh.uv_layers) or digest != args.mesh_digest:
        raise RuntimeError("Client dependencies or built mesh differ from the accepted field result")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--addons", required=True, type=Path)
    parser.add_argument("--modules", required=True, type=Path)
    parser.add_argument("--case", required=True)
    parser.add_argument("--mesh-digest", required=True, help="Expected cold_mesh.digest from blender_drag_ticks")
    parser.add_argument("--out", required=True, type=Path)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
    report = {"case": args.case, "passed": False}
    try:
        check(args, report)
        report["passed"] = True
    except Exception:  # noqa: BLE001 - retain the import or operator failure in the acceptance report
        report["failure"] = traceback.format_exc()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2), encoding="utf-8")
    if not report["passed"]:
        raise RuntimeError(report["failure"])


if __name__ == "__main__":
    main()
