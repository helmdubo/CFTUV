"""Open a self-contained snapshot of the UV solve on a disposable mesh."""

from contextlib import contextmanager
from hashlib import sha256
from html import escape
import json
from math import isfinite
from pathlib import Path
from secrets import token_hex
import webbrowser

import bpy

from . import envelope_wall_cut as bridge, scaffold_uv_operator

inspecting = False


@contextmanager
def _inspection_mesh(context, source):
    """Only the private copy participates in the operator's Edit Mode transitions."""
    layer = context.view_layer
    selected = [obj for obj in layer.objects if obj.select_get()]
    mesh = source.data.copy()
    work = None
    try:
        mesh.use_fake_user = False
        # The fresh fill reads mesh marks, never an existing UV layer.
        # Reserve a slot even on sources using all eight Blender maps.
        if len(mesh.uv_layers) >= 8:
            mesh.uv_layers.remove(mesh.uv_layers[-1])
        work = bpy.data.objects.new("CFTUV Inspect", mesh)
        # Inherit the evaluated matrix verbatim, including a possible parent shear.
        work.parent = source
        context.scene.collection.objects.link(work)
        space = context.space_data
        if space and space.type == "VIEW_3D" and space.local_view:
            work.local_view_set(space, True)
        layer.update()
        if work.matrix_world != source.matrix_world:
            raise ValueError("UV_GRAPH_TRANSFORM_CHANGED")
        for obj in selected:
            obj.select_set(False)
        work.select_set(True)
        layer.objects.active = work
        if context.active_object != work or context.object != work:
            raise ValueError("UV_GRAPH_TEMP_OBJECT_UNAVAILABLE")
        yield
    finally:
        try:
            if work and work.mode == "EDIT" and layer.objects.active == work:
                bpy.ops.object.mode_set(mode="OBJECT")
        finally:
            try:
                if work:
                    bpy.data.objects.remove(work, do_unlink=True)
                if mesh.users == 0:
                    bpy.data.meshes.remove(mesh)
            finally:
                layer.objects.active = source
                for obj in selected:
                    obj.select_set(True)
                layer.update()


def _lattice_uv(mesh, graph):
    """Read the accepted map by oriented face corners, including both sides of a slit."""
    layer = mesh.uv_layers.active
    if layer is None:
        raise ValueError("UV_GRAPH_NO_ACTIVE_MAP")
    corners = layer.uv
    loops = mesh.loops
    faces = {}

    def face_edges(fid):
        if fid not in faces:
            runs = {}
            indices = mesh.polygons[int(fid[1:])].loop_indices
            for j, a in enumerate(indices):
                b = indices[(j + 1) % len(indices)]
                edge = f"e{loops[a].edge_index}"
                # A repeated edge inside one face cannot identify a unique pair of corners.
                runs[edge] = None if edge in runs else (a, b)
            faces[fid] = runs
        return faces[fid]

    def path(attrs):
        # All three sequences already follow this pChain's orientation in the graph.
        edges, sides = attrs["source_edge_ids"], attrs["source_face_ids"]
        verts = attrs["source_vertex_ids"]
        if len(edges) != len(sides) or len(verts) != len(edges) + 1:
            return []
        points = []
        for i, (edge, fid) in enumerate(zip(edges, sides)):
            pair = face_edges(fid).get(edge) if fid is not None else None
            if not pair:
                return []
            a, b = pair
            if f"v{loops[a].vertex_index}" != verts[i]:
                a, b = b, a
            if f"v{loops[a].vertex_index}" != verts[i] or f"v{loops[b].vertex_index}" != verts[i + 1]:
                return []
            start, end = list(corners[a].vector), list(corners[b].vector)
            if not all(map(isfinite, (*start, *end))) or (points and points[-1] != start):
                return []
            if not points:
                points.append(start)
            points.append(end)
        return points

    chains = {n["id"]: n["attrs"] for n in graph["nodes"] if n["kind"] == "pChain"}
    edges = graph["lattice"]["edges"]
    for edge in edges:
        attrs = chains[edge["id"]]
        edge["uv"] = path(attrs)
        if edge["uv"] and attrs.get("station_steps"):
            vertices = attrs["source_vertex_ids"]
            intervals = {}
            for i, pair in enumerate(zip(vertices, vertices[1:])):
                key = frozenset(pair)
                intervals[key] = None if key in intervals else i
            for step in attrs["station_steps"]:
                index = intervals.get(frozenset((step["start"], step["end"])))
                if index is not None:
                    pair = edge["uv"][index:index+2]
                    step["stored_uv"] = pair if step["start"] == vertices[index] else pair[::-1]
    return sum(not edge["uv"] for edge in edges)


@contextmanager
def _accepted_solve(context, straighten):
    """Both inspections see the same accepted result, including fallbacks after fill."""
    global inspecting
    if inspecting:
        raise ValueError("SCAFFOLD_INSPECTION_BUSY")
    inspecting = True
    try:
        with _inspection_mesh(context, context.view_layer.objects.active):
            capture = {}
            scaffold_uv_operator._build(context, straighten, capture=capture)
            yield capture
    finally:
        inspecting = False


def accepted_quilts(context):
    """The island of each face, the pipeline context and the assembly they come from, and the plan's accepted
    proposals (a ring of panels names its openings there)."""
    mode = scaffold_uv_operator.inspection_mode(context.view_layer.objects.active.data)
    with _accepted_solve(context, mode) as capture:
        result = capture["result"]
        islands = result.assembly.island_by_patch_id
        faces = {int(fid[1:]): islands[pid] for fid, pid in result.patch_by_source_face.items()}
        return faces, capture["plan"], result.assembly, capture["quilt_plan"].accepted


def snapshot(context, straighten=None):
    source = context.view_layer.objects.active
    if straighten is None:
        straighten = scaffold_uv_operator.inspection_mode(source.data)
    api = bridge._scaffold(inspection=True, graph=True)
    with _accepted_solve(context, straighten) as capture:
        graph = api.uv_graph(capture["plan"], capture["binding"], capture["result"],
                             quilt_plan=capture["quilt_plan"], self_seams=capture["meta"]["self_seams"],
                             quality=capture["meta"]["quality"])
        if not graph["nodes"]:
            raise ValueError("UV_GRAPH_EMPTY")
        capture["meta"]["uv_missing_edges"] = _lattice_uv(context.active_object.data, graph)
        unit = source.matrix_world.to_3x3().col[0].length * context.scene.unit_settings.scale_length
        for node in graph["nodes"]:
            for step in node["attrs"].get("station_steps", ()):
                step["residual_mm"] = step["residual"] * unit * 1000
    return dict(schema="CFTUV_UV_GRAPH_V1", mesh=source.name,
                mode="Unwrap + Straighten Strips" if straighten else "Unwrap",
                meta=capture["meta"], **graph)


def write_viewer(graph, folder):
    """One local file per object and mode. Mesh strings are data, never executable markup."""
    root = Path(__file__).with_name("uv_graph")
    layout, viewer, styles = [(root / name).read_text(encoding="utf8")
                              for name in ("layout.js", "viewer.js", "viewer.css")]
    data = json.dumps(graph, allow_nan=False, separators=(",", ":")).replace("<", "\\u003c")
    nonce = token_hex(16)
    title = escape(graph["mesh"])
    content = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'nonce-{nonce}'; style-src 'unsafe-inline'; img-src data:; base-uri 'none'; form-action 'none'">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{title} · CFTUV Graph</title><style>{styles}</style></head>
<body><div id="app"></div><script id="snapshot" type="application/json">{data}</script>
<script nonce="{nonce}">{layout}</script><script nonce="{nonce}">{viewer}</script></body></html>"""
    key = sha256(json.dumps([bpy.data.filepath, graph["mesh"], graph["mode"]]).encode()).hexdigest()[:20]
    target = Path(folder) / f"UV-Graph-{key}.html"
    temp = target.with_suffix(f".{nonce}.tmp")
    try:
        temp.write_text(content, encoding="utf8")
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)
    return target


class HOTSPOTUV_OT_InspectUVGraph(bpy.types.Operator):
    bl_idname = "hotspotuv.inspect_uv_graph"
    bl_label = "Inspect UV Graph"
    bl_description = ("Inspect the active map's Scaffold mode. Shift-click for Unwrap + Straighten Strips. "
                      "Run on a temporary copy without changing the source UVs")

    straighten_strips: bpy.props.BoolProperty(options={"HIDDEN", "SKIP_SAVE"})

    @classmethod
    def poll(cls, context):
        obj = context.view_layer.objects.active
        return (context.mode == "OBJECT" and obj is not None and obj.type == "MESH"
                and context.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD")

    def invoke(self, context, event):
        if event.shift:
            self.straighten_strips = True
        return self.execute(context)

    def execute(self, context):
        try:
            explicit = self.properties.is_property_set("straighten_strips")
            graph = snapshot(context, self.straighten_strips if explicit else None)
            folder = bpy.utils.user_resource("DATAFILES", path="cftuv/uv-graph", create=True)
            if not folder:
                raise OSError("UV graph data folder unavailable")
            path = write_viewer(graph, folder)
        except Exception as exc:
            self.report({"ERROR"}, f"UV graph failed. {exc}")
            return {"CANCELLED"}
        print(f"[CFTUV][Graph] {graph['mode']} · {len(graph['nodes'])} nodes · {path}")
        if not bpy.app.background:
            try:
                if webbrowser.open_new_tab(path.as_uri()):
                    return {"FINISHED"}
            except (OSError, webbrowser.Error):
                pass
        self.report({"INFO"}, f"UV graph saved to {path}")
        return {"FINISHED"}
