"""Blender controls for the portable field scene. Geometry and UV are returned by the sibling Rust EXE."""
import atexit
from functools import lru_cache
import json
from pathlib import Path
import queue
import subprocess
import threading

import bpy


HERE = Path(__file__).resolve().parent
TAG = "building_002_weighted_normals_v1"
UV = "UVMap"
PALETTE = ((0.20, 0.67, 0.61, 1), (0.95, 0.54, 0.18, 1),
           (0.40, 0.52, 0.89, 1), (0.82, 0.32, 0.47, 1))


class Engine:
    def __init__(self):
        self.child = None
        self.handle = None
        self.generation = 0

    def stop(self, *_):
        child, self.child, self.handle = self.child, None, None
        if child is not None:
            try:
                child.stdin.close()
                child.wait(timeout=1)
            except (OSError, subprocess.TimeoutExpired):
                child.kill()
                child.wait()

    def exchange(self, command):
        if self.child is None:
            self.child = subprocess.Popen([str(HERE / "cftuv-domain-runtime.exe"), "--session"],
                                          cwd=HERE, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                          creationflags=subprocess.CREATE_NO_WINDOW)
            self.answers = queue.Queue()
            threading.Thread(target=self.read, args=(self.child.stdout, self.answers), daemon=True).start()
        try:
            self.child.stdin.write(json.dumps(command, allow_nan=False).encode() + b"\n")
            self.child.stdin.flush()
            line = self.answers.get(timeout=10)
            if not line:
                raise RuntimeError("Rust process stopped")
            result = json.loads(line)
        except (OSError, ValueError, RuntimeError, queue.Empty) as exc:
            self.stop()
            raise RuntimeError("No valid response from Rust") from exc
        if result["status"] not in {"PREPARED", "EXACT"}:
            raise ValueError(result.get("outcome", result["status"]))
        return result

    @staticmethod
    def read(stream, answers):
        try:
            for line in stream:
                answers.put(line)
        finally:
            answers.put(b"")
            stream.close()

    def build(self, wire, alpha, cold):
        if cold or self.handle is None:
            self.generation += 1
            request = dict(wire["request"], requested_alpha=dict(wire["request"]["requested_alpha"], value=alpha))
            reply = self.exchange({"op": "prepare", "generation": self.generation,
                                   "snapshot": wire["snapshot"], "request": request})
            self.handle = reply["handle"]
            return reply["initial"]
        return self.exchange({"op": "width", "handle": self.handle, "alpha": alpha})


ENGINE = Engine()


@lru_cache(maxsize=1)
def captured_domain():
    return json.loads((HERE / "domain.json").read_bytes())


def part(scene, role):
    found = [obj for obj in scene.objects if obj.get("cftuv_slice_part") == role]
    if len(found) != 1:
        raise ValueError(f"Expected one {role} in this scene")
    return found[0]


def source_cycle(wire):
    snapshot = wire["snapshot"]
    positions = {v["vertex_id"]["value"]: tuple(v["position"][k] for k in "xyz")
                 for v in snapshot["source_vertices"]}
    face, = snapshot["surface_ir"]["source_faces"]
    return [positions[v["value"]] for v in face["vertex_cycle"]]


def material(name, color):
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.diffuse_color = color
    return mat


def oriented_cycle(points):
    sequence = tuple(map(tuple, points))
    return min(sequence[i:] + sequence[:i] for i in range(len(sequence)))


def fill_mesh(mesh, result, wire, colors):
    data = result["mesh"]
    mesh.from_pydata(data["positions"], [], data["faces"])
    layer = mesh.uv_layers.new(name=UV)
    layer.data.foreach_set("uv", [x for face in data["uvs"] for uv in face for x in uv])
    seams = {tuple(sorted(pair)) for pair in data["seam_edges"]}
    for edge in mesh.edges:
        edge.use_seam = tuple(sorted(edge.vertices)) in seams
    mesh.update()
    if mesh.validate() or {tuple(sorted(e.vertices)) for e in mesh.edges if e.use_seam} != seams:
        raise ValueError("Blender rejected the emitted mesh or seam indices")
    # Match the directed polygon, even when the materializer orders semantic and indexed faces differently.
    records = {oriented_cycle(c["position"] for c in f["corners"]): f for f in result["faces"]}
    chains = sorted(u["value"] for u in wire["request"]["selected_chain_use_ids"])
    owner_ids = sorted({f["owner_id"] for f in result["faces"]})
    regions = sorted({f["region_id"] for f in result["faces"]})
    mesh["cftuv_owner_ids"] = json.dumps(owner_ids)
    mesh["cftuv_region_ids"] = json.dumps(regions)
    mesh["cftuv_chain_use_ids"] = json.dumps(chains)
    mesh["cftuv_provenance"] = json.dumps({
        f["region_id"]: {k: f[k] for k in ("owner_id", "source_face_ids", "physical_edge_ids", "chain_use_ids", "lineage_ids")}
        for f in result["faces"]
    }, sort_keys=True)
    mesh.materials.append(material("CFTUV · Decal", (0.28, 0.71, 0.66, 1)))
    for i, shade in enumerate(PALETTE):
        mesh.materials.append(material(f"CFTUV · Source {i+1}", shade))
    for name in ("owner", "region", "source"):
        mesh.attributes.new("cftuv_" + name, "INT", "FACE")
    for i, ring in enumerate(data["faces"]):
        record = records.pop(oriented_cycle(data["positions"][j] for j in ring))
        chain, = record["chain_use_ids"]
        index = chains.index(chain)
        for name, value in (("owner", owner_ids.index(record["owner_id"])),
                            ("region", regions.index(record["region_id"])), ("source", index)):
            mesh.attributes["cftuv_" + name].data[i].value = value
        mesh.polygons[i].material_index = index + 1 if colors else 0
    if records:
        raise ValueError("Unmatched semantic faces")


def build(scene, *, cold=False):
    if scene.get("cftuv_field_slice") != TAG:
        raise ValueError("Open the supplied building.002 scene")
    wire = captured_domain()
    source = part(scene, "source")
    decal = part(scene, "decal")
    if source.mode != "OBJECT" or decal.mode != "OBJECT":
        raise ValueError("Leave Edit Mode before rebuilding")
    polys = source.data.polygons
    if len(polys) != 1 or [tuple(source.data.vertices[j].co) for j in polys[0].vertices] != source_cycle(wire):
        raise ValueError("The captured source face was edited; reopen the supplied scene")
    alpha = f"{scene.cftuv_field_width:.4f}".rstrip("0").rstrip(".")
    result = ENGINE.build(wire, alpha, cold)
    if (result["status"] != "EXACT" or result["request_id"] != wire["request"]["decal_request_id"]["value"]
            or result["source_revision"] != wire["snapshot"]["source_revision"]["value"]):
        raise ValueError("Rust returned an unrelated domain")
    mesh = bpy.data.meshes.new("building.002 · Rust decal")
    try:
        fill_mesh(mesh, result, wire, scene.cftuv_field_colors)
    except Exception:
        bpy.data.meshes.remove(mesh)
        raise
    old = decal.data
    decal.data = mesh
    if not old.users:
        bpy.data.meshes.remove(old)
    decal["cftuv_applied_width"] = alpha
    scene["cftuv_field_status"] = f"Rust · {len(mesh.polygons)} faces · {sum(e.use_seam for e in mesh.edges)} seams"
    return result


def on_width(scene, context):
    if scene.get("cftuv_field_slice") == TAG:
        try:
            build(scene)
        except Exception as exc:
            scene["cftuv_field_status"] = str(exc)


def on_colors(scene, context):
    if scene.get("cftuv_field_slice") == TAG:
        mesh = part(scene, "decal").data
        attr = mesh.attributes.get("cftuv_source")
        if attr:
            for face, source in zip(mesh.polygons, attr.data):
                face.material_index = 1 + source.value if scene.cftuv_field_colors else 0


def on_context(scene, context):
    if scene.get("cftuv_field_slice") == TAG:
        part(scene, "context").hide_set(not scene.cftuv_field_context)


class CFTUV_OT_field_build(bpy.types.Operator):
    bl_idname = "cftuv_field.rebuild"
    bl_label = "Rebuild Decal in Rust"

    def execute(self, context):
        try:
            build(context.scene, cold=True)
        except Exception as exc:
            context.scene["cftuv_field_status"] = str(exc)
            self.report({"ERROR"}, str(exc))
            return {"CANCELLED"}
        return {"FINISHED"}


class CFTUV_PT_field(bpy.types.Panel):
    bl_label = "building.002 · Rust"
    bl_idname = "VIEW3D_PT_cftuv_weighted_field"
    bl_space_type = "VIEW_3D"
    bl_region_type = "UI"
    bl_category = "CFTUV"

    @classmethod
    def poll(cls, context):
        return context.scene.get("cftuv_field_slice") == TAG

    def draw(self, context):
        scene = context.scene
        self.layout.prop(scene, "cftuv_field_width", slider=True)
        self.layout.operator("cftuv_field.rebuild", icon="FILE_REFRESH")
        self.layout.prop(scene, "cftuv_field_colors")
        self.layout.prop(scene, "cftuv_field_context")
        self.layout.label(text=scene.get("cftuv_field_status", ""))


@bpy.app.handlers.persistent
def on_load(_):
    ENGINE.stop()


def show_panel():
    if bpy.context.scene.get("cftuv_field_slice") == TAG:
        for area in bpy.context.screen.areas:
            if area.type == "VIEW_3D":
                area.spaces.active.show_region_ui = True
                region = next(r for r in area.regions if r.type == "UI")
                region.active_panel_category = "CFTUV"
                area.tag_redraw()


def register():
    bpy.utils.register_class(CFTUV_OT_field_build)
    bpy.utils.register_class(CFTUV_PT_field)
    bpy.types.Scene.cftuv_field_width = bpy.props.FloatProperty(
        name="Decal width", default=.25, min=.01, max=5, soft_max=1, precision=4, step=1, update=on_width)
    bpy.types.Scene.cftuv_field_colors = bpy.props.BoolProperty(
        name="Color owner regions", description="Color each region by its owning source chain",
        default=True, update=on_colors)
    bpy.types.Scene.cftuv_field_context = bpy.props.BoolProperty(name="Show surrounding mesh", update=on_context)
    bpy.app.handlers.load_pre.append(on_load)
    atexit.register(ENGINE.stop)
    if not bpy.app.background:
        bpy.app.timers.register(show_panel, first_interval=.5)


if __name__ == "__main__":
    register()
