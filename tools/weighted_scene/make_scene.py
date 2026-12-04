"""Build the portable .blend inside factory-startup Blender using the distributed Rust executable."""
import json
from pathlib import Path
import sys

import bpy
from mathutils import Vector


def object_with_faces(scene, name, role, vertices, faces):
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], faces)
    mesh.update()
    obj = bpy.data.objects.new(name, mesh)
    obj["cftuv_slice_part"] = role
    scene.collection.objects.link(obj)
    return obj


def main():
    bundle, host_json = map(Path, sys.argv[sys.argv.index("--") + 1:])
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(bundle))
    import controls

    scene = bpy.context.scene
    for obj in list(scene.objects):
        bpy.data.objects.remove(obj, do_unlink=True)
    bpy.data.orphans_purge(do_recursive=True)
    wire = json.loads((bundle / "domain.json").read_bytes())
    host = json.loads(host_json.read_bytes())
    cycle = controls.source_cycle(wire)
    source = object_with_faces(scene, "building.002 · Patch", "source", cycle, [range(len(cycle))])
    base = controls.material("building.002 · Surface", (0.18, 0.21, 0.25, 1))
    source.data.materials.append(base)
    verts = [tuple(float.fromhex(v) for v in row["coordinate_binary64_hex"])
             for row in sorted(host["vertices"], key=lambda row: row["index"])]
    target_face, = wire["snapshot"]["surface_ir"]["source_faces"]
    target = int(target_face["face_id"]["value"].rsplit(":", 1)[1])
    surroundings = object_with_faces(scene, "building.002 · Context", "context", verts,
                                     [f["vertex_cycle"] for f in host["faces"] if f["index"] != target])
    surroundings.parent = source
    surroundings.data.materials.append(base)
    surroundings.hide_set(True)
    decal = object_with_faces(scene, "building.002.CFTUV_Decal", "decal", [], [])
    decal.parent = source
    decal.show_in_front = True
    scene["cftuv_field_slice"] = controls.TAG
    controls.register()
    controls.build(scene, cold=True)
    bpy.context.view_layer.objects.active = decal
    decal.select_set(True)
    center = sum((Vector(p) for p in cycle), Vector((0, 0, 0))) / len(cycle)
    for screen in bpy.data.screens:
        for area in screen.areas:
            if area.type == "VIEW_3D":
                view = area.spaces.active
                view.region_3d.view_location = center
                view.region_3d.view_rotation = source.data.polygons[0].normal.to_track_quat("Z", "Y")
                view.region_3d.view_distance = max((Vector(p) - center).length for p in cycle) * 3.5
                view.region_3d.view_perspective = "ORTHO"
                view.shading.color_type = "MATERIAL"
                view.shading.light = "STUDIO"
                view.overlay.show_floor = False
                view.overlay.show_axis_x = False
                view.overlay.show_axis_y = False
                view.overlay.show_cursor = False
                view.overlay.show_relationship_lines = False
                view.show_region_ui = True
    # Rebuilds of this field package should leave the directory free of .blend1 backups.
    bpy.context.preferences.filepaths.save_version = 0
    bpy.ops.wm.save_as_mainfile(filepath=str(bundle / "building_002_weighted_normals.blend"), compress=True)
    controls.ENGINE.stop()


if __name__ == "__main__":
    main()
