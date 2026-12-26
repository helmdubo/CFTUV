"""Legacy keeps its controls. Both Scaffold buttons pass an explicit policy."""

import sys
from dataclasses import replace
from hashlib import blake2s
from math import radians
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_envelope_debug_bridge import REPO_ROOT  # noqa: E402
import cftuv  # noqa: E402


def _controls():
    from cftuv import envelope_wall_cut as bridge, operators

    assert Path(bridge._scaffold().passes.__file__).resolve().is_relative_to(REPO_ROOT / "scaffold")
    buttons = []

    def draw(idname, *, text="", **kwargs):
        operator = SimpleNamespace()
        if idname == "hotspotuv.unwrap_scaffold":
            buttons.append((text, operator))
        return operator

    ui = MagicMock()
    ui.operator.side_effect = draw
    ui.column.return_value = ui.row.return_value = ui.split.return_value = ui.box.return_value = ui
    with patch.object(bridge, "_scaffold") as loader:
        operators.HOTSPOTUV_PT_Panel.draw(SimpleNamespace(layout=ui), bpy.context)
        loader.assert_not_called()
    for call in ui.prop.call_args_list:
        assert hasattr(*call.args[:2]), call
    props = {c.args[1] for c in ui.prop.call_args_list}
    ops = {c.args[0] for c in ui.operator.call_args_list}
    assert ops
    for idname in ops:  # a button of an operator that is not registered draws and does nothing
        module, name = idname.split(".")
        getattr(getattr(bpy.ops, module), name).get_rna_type()
    panels = [c for c in bpy.types.Panel.__subclasses__() if c.__module__.startswith("cftuv")]
    assert panels and not [c.__name__ for c in panels if c.bl_space_type == "IMAGE_EDITOR"]
    ctx = bpy.context
    edit = ctx.mode == "EDIT_MESH"
    assert ("hotspotuv.structure_overlay" in ops) == (ctx.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD")
    assert {"target_texel_density", "texture_size", "uv_scale", "uv_range_limit", "uv_mapping_mode"} <= props
    assert {"hotspotuv.build_envelope_decal_mesh", "hotspotuv.clean_non_manifold_edges"} <= ops
    assert any(call.args[:2] == (ctx.scene.hotspotuv_hotspot, "enabled") for call in ui.prop.call_args_list)
    if ctx.scene.hotspotuv_hotspot.enabled:
        assert "hotspotuv.hotspot_mark_up" in ops
    edge_mode = edit and ctx.tool_settings.mesh_select_mode[1]
    assert ("hotspotuv.move_wall_cut" in ops) == edge_mode
    if edit:
        assert {"hotspotuv.select_bevel_faces", "hotspotuv.seam_bevel"} <= ops
        if ctx.tool_settings.mesh_select_mode[2]:
            assert {"hotspotuv.review_bevel", "hotspotuv.bevel_role"} <= ops
    assert ("hotspotuv.inspect_uv_graph" in ops) == (
        ctx.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD" and ctx.mode == "OBJECT")
    assert ("keep_texel_density" in props) == (ctx.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD")
    shown = [call.args[1] for call in ui.prop.call_args_list]
    assert all((name in props) == (ctx.scene.hotspotuv_decal_mesh.uv_mapping_mode == "SCAFFOLD") for name in SWITCH_NAMES)
    if "keep_texel_density" in props:  # the two switches of the filters stand right after it, in the settings of the scene
        assert shown[shown.index("keep_texel_density"):][:3] == ["keep_texel_density", *SWITCH_NAMES]
        assert {call.args[0] for call in ui.prop.call_args_list if call.args[1] in SWITCH_NAMES} == {
            ctx.scene.hotspotuv_decal_mesh}
    if ctx.scene.hotspotuv_decal_mesh.uv_mapping_mode == "LEGACY":
        assert {"straighten_strips", "phase1_make_seams_by_sharp"} <= props
        assert ("uv_height_mode" in props) == edge_mode
        assert "hotspotuv.solve_phase1_preview" in ops
        assert not buttons
        return []
    assert not props.intersection({"straighten_strips", "phase1_make_seams_by_sharp", "uv_height_mode"})
    assert "hotspotuv.solve_phase1_preview" not in ops
    assert [(label, op.straighten_strips) for label, op in buttons] == [
        ("Unwrap", False), ("Unwrap + Straighten Strips", True),
    ]
    return [vars(op) for _, op in buttons]


def _maps(mesh):
    return [(layer.name, layer.active_render, [tuple(p.vector) for p in layer.uv], [p.value for p in layer.pin])
            for layer in mesh.uv_layers]


def _overlay_traits(overlay, obj, base, graph, names, roles):
    patches = base.topology_snapshot.patches
    tags = [
        ("PLANAR", "RECTANGLE", "PLANAR_WITH_OPENINGS"), ("PLANAR", "RECTANGLE", "BEVEL_STRIP"),
        ("PLANAR", "BEVEL_JUNCTION"), ("CYLINDRICAL", "BAND"), ("VARIABLE_RADIUS", "STRIP"), (),
    ]
    traits = {pid: dict(tags=row) for pid, row in zip(patches, tags, strict=True)}
    points, counts, _ = overlay._geometry(obj, base, graph, traits, names, roles, ())
    assert counts["Patches"] == 5 and counts["PatchTotal"] == 6
    assert counts["Planar"] == 3 and counts["Rect"] == 2
    assert counts["Band"] == counts["Strip"] == 1
    assert counts["Openings"] == 0 and not points["Reveal"] and not points["Rim"]
    assert {key for key in overlay._LAYERS["Patches"] if points[key]} == {
        "Holed", "Bevel strip", "Junction", "Cylinder", "Var. radius",
    }
    assert sum(len(points[key]) for key in overlay._LAYERS["Patches"]) == 30
    ui = MagicMock()
    ui.box.return_value = ui.row.return_value = ui.grid_flow.return_value = ui
    with patch.object(overlay._active, "counts", counts), patch.object(overlay._active, "points", points):
        overlay.draw_panel(ui, bpy.context)
    assert "Patches with traits  ·  5/6" in [c.kwargs.get("text") for c in ui.operator.call_args_list]
    legend = {c.kwargs["text"] for c in ui.label.call_args_list}
    assert {"Planar · 3", "Rect · 2", "Holed · 1", "Bevel strip · 1", "Band · 1", "Strip · 1"} <= legend
    assert not any("Window" in text for text in legend)
    tags = [("TRAPEZOID",), ("CONICAL",), ("STRIP",), ("BAND",), ("RECTANGLE",), ("PLANAR",)]
    traits = {pid: dict(tags=row) for pid, row in zip(patches, tags, strict=True)}
    points, counts, _ = overlay._geometry(obj, base, graph, traits, names, roles, ())
    assert counts["Patches"] == counts["PatchTotal"] == 6
    assert all(len(points[key]) == 6 for key in ("Trapezoid", "Cone", "Strip", "Band", "Rect", "Planar"))
    traits[next(iter(patches))] = dict(tags=("BRIDGED_CORNERS", "PLANAR"))
    points, counts, _ = overlay._geometry(obj, base, graph, traits, names, roles, ())
    assert counts["Bridged corners"] == 1 and counts["Planar"] == 2
    assert len(points["Bridged corners"]) == 6 and not points["Trapezoid"]


def _overlay_surface_lines(overlay, obj, base, graph, traits, names, roles):
    """A side is drawn by its surface pieces (G0 DD-48, LAT-6a): a surface line Line, with its bends when its
    loop side turns measurably, a surface curve Turns, an unresolved piece Unknown. The loop side status no
    longer draws a curve: a side that is NOT_ONE_SURFACE_LINE but one line piece is a Line."""
    first, second, *rest = graph.loops
    valid = replace(first, side_status=("LINE", "SIDE_TURNS", "NOT_ONE_SURFACE_LINE", "LINE"))
    unknown = replace(second, status="UNRESOLVED", side_status=("LINE", "SIDE_TURNS", "LINE", "SHAPE_UNRESOLVED"))
    graph = replace(graph, loops=(valid, unknown, *rest))
    rel = base.relation_snapshot
    spans = dict(rel.patch_chain_spans)
    kinds = type(spans[first.uses[0].id][0].kind)  # PatchChainShapeKind, read without importing the core
    curve = first.uses[3].id
    spans[curve] = tuple(replace(span, kind=kinds.SURFACE_CURVE) for span in spans[curve])
    for use in second.uses:
        spans[use.id] = tuple(replace(span, kind=kinds.UNRESOLVED) for span in spans[use.id])
    pieces = replace(base, relation_snapshot=replace(rel, patch_chain_spans=spans))
    points, _, labels = overlay._geometry(obj, pieces, graph, traits, names, roles, ())
    lines = {text: segments for text, segments, _ in labels}
    assert points["Line · bends"] == lines[names[first.uses[1].id]]
    assert points["Turns"] == lines[names[curve]]
    assert points["Unknown"] == [p for u in second.uses for p in lines[names[u.id]]]
    assert len(points["Line"]) == 36  # the other 18 sides, the NOT_ONE_SURFACE_LINE line among them


def _overlay_lattice(overlay, view, obj, base, graph):
    """Each run of the lattice is drawn on its own inner track, coloured by the group of its line in its support."""
    from cftuv import envelope_wall_cut as bridge

    assert overlay._LAYERS["Lattice"] == ("Along longest", "Square to it", "No group", "Node pairs")
    assert "Lattice" not in view.hidden and "Conflicts" not in overlay._LAYERS
    widths = {key: overlay._STYLE[key][2] for key in overlay._LAYERS["Lattice"]}
    assert widths["Along longest"] == widths["Square to it"] >= widths["No group"] > 0
    lattice = bridge._scaffold(graph=True).lattice(base, graph)
    patches = lattice.mesh.patches
    assert len(patches) == 6 and lattice.mesh is base.relation_snapshot.line_lattice
    assert all(len(p.supports) == 1 and [line.group for line in p.lines].count(0) == 2 for p in patches)
    # One segment per run: two points. A style holds exactly the runs of the lines whose group it names.
    assert len(view.points["Along longest"]) == len(view.points["Square to it"]) == 24
    assert not view.points["No group"] and not view.points["Node pairs"]
    tracks = overlay._tracks(obj, base, graph, .0075, .3)
    runs = {e.id: e for e in base.relation_snapshot.patch_chain_directional_evidence}

    def segments(points):
        ends = [tuple(round(c, 6) for c in p) for p in points]
        return sorted(sorted(pair) for pair in zip(ends[::2], ends[1::2]))

    drawn = {}
    for group, style in enumerate(("Along longest", "Square to it")):
        expected = [p for patch in patches for line in patch.lines if line.group == group for run in line.run_ids
                    for i in runs[run].segment_indices for p in tracks[runs[run].patch_chain_id][i]]
        drawn[group] = segments(view.points[style])
        assert len(expected) == 24 and drawn[group] == segments(expected)
    assert not any(s in drawn[1] for s in drawn[0])
    # The inner track lies off the pChain track, so both stay legible side by side.
    line = {tuple(round(c, 6) for c in p) for p in view.points["Line"]}
    assert not line.intersection(tuple(round(c, 6) for c in p) for key in ("Along longest", "Square to it")
                                 for p in view.points[key])
    captions = [(text, segments) for text, segments, layers in view.labels if layers == {"Lattice"}]
    # The rim of a face turns with the face behind it, so no line of the cube goes on through a hinge.
    assert sorted(text for text, _ in captions) == sorted(f"L{n}" for n in range(24)) and not lattice.mesh.following
    ui = MagicMock()
    ui.box.return_value = ui.row.return_value = ui.grid_flow.return_value = ui
    overlay.draw_panel(ui, bpy.context)
    rows = {c.kwargs.get("text"): c.kwargs.get("icon") for c in ui.operator.call_args_list}
    assert rows["Patch lattice  ·  6"] == rows["Nodes  ·  8"] == "HIDE_OFF"
    legend = {c.kwargs["text"] for c in ui.label.call_args_list}
    assert {"Along longest · 12", "Square to it · 12", "Node pairs · 120", "Node · 8"} <= legend
    # A lattice row is enabled by its points: a mesh without supports can still hide its grey lines.
    supports = view.counts.pop("Lattice")
    try:
        ui.reset_mock()
        overlay.draw_panel(ui, bpy.context)
        rows = {c.kwargs.get("text"): c.kwargs.get("icon") for c in ui.operator.call_args_list}
        assert rows["Patch lattice"] == "HIDE_OFF"
    finally:
        view.counts["Lattice"] = supports


def _overlay_nodes(overlay, view, obj, base, graph):
    """Every node (LAT-6a): a solid marker inside the mesh, a hollow marker on the border captioned by the turn of
    the border."""
    from cftuv import envelope_wall_cut as bridge

    api = bridge._scaffold(graph=True)
    assert overlay._LAYERS["Nodes"] == ("Node", "Bend", "Border") and "Nodes" not in view.hidden
    assert overlay._STYLE["Node"][2] == overlay._STYLE["Bend"][2] == 0 < overlay._STYLE["Border"][2]
    corners = {tuple(round(c, 5) for c in v.co) for v in obj.data.vertices}
    # The closed cube: eight nodes inside the mesh, each a solid octahedron (8 triangles); no bend and no border.
    assert len(view.points["Node"]) == 8 * 24 and not view.points["Bend"] and not view.points["Border"]
    centres = [sum((view.points["Node"][i + k] for k in range(24)), start=view.points["Node"][i] * 0) / 24
               for i in range(0, len(view.points["Node"]), 24)]
    assert {tuple(round(c, 5) for c in p) for p in centres} == corners
    assert not any(layers == {"Nodes"} for _, _, layers in view.labels)
    # A border node: hollow (the 12 edges of an octahedron), captioned by the turn of the border.
    markers = api.nodes(base)
    assert len(markers) == 8 and all(m.kind == "NODE" and m.turn is None for m in markers)
    border = replace(markers[0], kind="BORDER", turn=1.5707963267948966)
    points, counts, labels = overlay._nodes(obj, base, (border, replace(markers[1], kind="BEND")))
    assert counts == {"Nodes": 2, "Border": 1, "Bend": 1}
    assert len(points["Border"]) == 24 and len(points["Bend"]) == 24
    (text, drawn, layers), = labels
    assert text == "+90°" and drawn == points["Border"] and layers == {"Nodes"}
    straight = overlay._nodes(obj, base, (replace(border, turn=-1e-9), replace(border, turn=-.7853981633974483)))
    assert [text for text, _, _ in straight[2]] == ["0°", "-45°"]


def _overlay_uncertain(overlay, view, obj, base, graph):
    """What rule C marks UNCERTAIN is drawn on tracks of its own; a row with points is enabled."""
    from cftuv import envelope_wall_cut as bridge

    assert overlay._LAYERS["Uncertain"] == ("Corner", "Shape piece", "Lattice pair", "Link")
    assert "Uncertain" not in view.hidden and all(overlay._STYLE[key][2] > 0 for key in overlay._LAYERS["Uncertain"])
    # The exact cube marks nothing: its row is disabled.
    marks = bridge._scaffold(graph=True).uncertain(base, graph, bridge._scaffold(graph=True).lattice(base, graph))
    assert marks == type(marks)() and view.counts["Uncertain"] == 0
    assert not any(view.points[key] for key in overlay._LAYERS["Uncertain"])
    ui = MagicMock()
    ui.box.return_value = ui.row.return_value = ui.grid_flow.return_value = ui
    overlay.draw_panel(ui, bpy.context)
    rows = {c.kwargs.get("text"): c.kwargs.get("icon") for c in ui.operator.call_args_list}
    assert rows["Uncertain  ·  0"] == "HIDE_ON"
    # One record of each kind, at the slot of a side of the cube (one segment each).
    a, b = graph.loops[0].uses[:2]
    marked = replace(marks, corners=(((a.id, 0), (b.id, 0)),), pieces=(((a.id, 0),),), pairs=(((a.id, 0), (b.id, 0)),),
                     links=(((a.id, 0), (b.id, 0)),))
    points, counts = overlay._uncertain(obj, base, graph, marked)
    assert counts == {"Corner": 1, "Shape piece": 1, "Lattice pair": 1, "Link": 1, "Uncertain": 4}
    assert [len(points[key]) for key in overlay._LAYERS["Uncertain"]] == [4, 2, 4, 4]
    # Each on its own track: off the pChain and the lattice strokes; the corner and the link on one track.
    drawn = {tuple(round(c, 6) for c in p) for key in ("Line", "Along longest", "Square to it") for p in view.points[key]}
    assert not drawn.intersection(tuple(round(c, 6) for c in p) for key in overlay._LAYERS["Uncertain"]
                                  for p in points[key])
    assert points["Corner"] == points["Link"] and points["Corner"][:2] == points["Shape piece"]
    assert points["Lattice pair"][:2] != points["Corner"][:2]
    saved_points, saved_counts = {key: view.points[key] for key in points}, dict(view.counts)
    view.points.update(points)
    view.counts.update(counts)
    try:
        ui.reset_mock()
        overlay.draw_panel(ui, bpy.context)
        rows = {c.kwargs.get("text"): c.kwargs.get("icon") for c in ui.operator.call_args_list}
        assert rows["Uncertain  ·  4"] == "HIDE_OFF"
        legend = {c.kwargs["text"] for c in ui.label.call_args_list}
        assert {"Corner · 1", "Shape piece · 1", "Lattice pair · 1", "Link · 1"} <= legend
    finally:
        view.points.update(saved_points)
        view.counts.clear()
        view.counts.update(saved_counts)


def _overlay_joints(overlay, view, obj, toggle):
    """The seams of the accepted plan, hidden until asked; Quilts after it reuses the same solve."""
    from cftuv import envelope_wall_cut as bridge

    styles = ("Sewn", "Must cut", "Cut by rule", "Cut by layout")
    assert list(overlay._LAYERS)[:2] == ["Joints", "Quilts"] and overlay._LAYERS["Joints"] == styles
    assert "Joints" in view.hidden and "Joints" not in view.counts and not any(view.points[key] for key in styles)
    assert all(overlay._STYLE[key][2] > overlay._STYLE["Line"][2] for key in styles)
    # An error of the layer leaves it hidden and the others as they were.
    scaffold = bridge._scaffold

    def failing(*args, **kwargs):
        api = scaffold(*args, **kwargs)
        api.joints = MagicMock(side_effect=ValueError("NO_JOINTS"))
        return api

    with patch.object(bridge, "_scaffold", side_effect=failing):
        try:
            toggle(layer="Joints")
            raise AssertionError("Missing joints rejection")
        except RuntimeError as exc:
            assert "NO_JOINTS" in str(exc)
    assert overlay._active is view and "Joints" in view.hidden and view.counts["Lattice"] == 6
    assert toggle(layer="Joints") == {"FINISHED"} and "Joints" not in view.hidden
    # The cube: the filter cuts its two rims, three sides are sewn, the fourth would close the ring.
    assert [view.counts[key] for key in ("Joints", *styles)] == [12, 3, 0, 8, 1]
    assert [len(view.points[key]) for key in styles] == [6, 0, 16, 2]
    place = lambda p: tuple(round(c, 5) for c in p)
    drawn = [p for key in styles for p in view.points[key]]
    assert {frozenset(map(place, pair)) for pair in zip(drawn[::2], drawn[1::2])} == {
        frozenset(place(obj.data.vertices[v].co) for v in e.vertices) for e in obj.data.edges}
    captions = [text for text, _, layers in view.labels if layers == {"Joints"}]
    assert sorted(captions) == ["outer 90°"] * 3 + ["outer 90° · cycle"] + ["outer 90° · vertical apart from horizontal"] * 8
    for turns, said in (((89.7, 90.2), "outer 90°"), ((38., 90., 60.), "outer 38–90°"), ((-90., -20.), "inner 20–90°"),
                        ((-.4, .4), "flat"), ((0., 12.), "outer 0–12°"), ((-12., 0.), "inner 0–12°"),
                        ((-20., 10.), "inner 20° to outer 10°"), ((180., -180.), "180°"), ((90., None), "not measured"),
                        ((), "not measured")):
        assert overlay._corner([t if t is None else radians(t) for t in turns]) == said
    for hollow, bulge, said in ((79., 0., "concave"), (79., -.4, "concave"), (0., -79., "convex"), (60., -50., "curve"),
                                (.4, 0., "curve")):
        assert overlay._side("curve", (radians(hollow), radians(bulge))) == said
    ui = MagicMock()
    ui.box.return_value = ui.row.return_value = ui.grid_flow.return_value = ui
    overlay.draw_panel(ui, bpy.context)
    assert {"Sewn · 3", "Cut by rule · 8", "Cut by layout · 1"} <= {c.kwargs["text"] for c in ui.label.call_args_list}
    assert toggle(layer="Joints") == {"FINISHED"} and "Joints" in view.hidden


def _overlay_without_marks(overlay, toggle):
    """An error of the marks or of the nodes skips that layer; the lattice and the other layers are drawn and it is
    logged."""
    import contextlib
    import io

    from cftuv import bevel_native, envelope_wall_cut as bridge

    scaffold = bridge._scaffold

    def failing(*args, **kwargs):
        api = scaffold(*args, **kwargs)
        if hasattr(api, "uncertain"):
            api.uncertain = MagicMock(side_effect=RuntimeError("TEST_UNCERTAIN_FAILED"))
        if hasattr(api, "nodes"):
            api.nodes = MagicMock(side_effect=RuntimeError("TEST_NODES_FAILED"))
        return api

    log = io.StringIO()
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")), \
            patch.object(bridge, "_scaffold", side_effect=failing), contextlib.redirect_stdout(log):
        assert toggle() == {"FINISHED"}
    view = overlay._active
    assert view is not None and "Uncertain marks skipped" in log.getvalue() and "TEST_UNCERTAIN_FAILED" in log.getvalue()
    assert view.counts["Uncertain"] == 0 and not any(view.points[key] for key in overlay._LAYERS["Uncertain"])
    assert "Nodes skipped" in log.getvalue() and "TEST_NODES_FAILED" in log.getvalue()
    assert view.counts["Nodes"] == 0 and not any(view.points[key] for key in overlay._LAYERS["Nodes"])
    assert view.counts["Lattice"] == 6 and view.counts["pChains"] == 24 and len(view.points["Line"]) == 48
    assert toggle() == {"FINISHED"} and overlay._active is None


def _overlay_without_lattice(overlay, toggle):
    """An error of the lattice skips its layer; the other layers are drawn and the error is logged."""
    import contextlib
    import io

    from cftuv import bevel_native, envelope_wall_cut as bridge

    scaffold = bridge._scaffold

    def failing(*args, **kwargs):
        api = scaffold(*args, **kwargs)
        if hasattr(api, "lattice"):
            api.lattice = MagicMock(side_effect=RuntimeError("TEST_LATTICE_FAILED"))
        return api

    log = io.StringIO()
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")), \
            patch.object(bridge, "_scaffold", side_effect=failing), contextlib.redirect_stdout(log):
        assert toggle() == {"FINISHED"}
    view = overlay._active
    assert view is not None and "TEST_LATTICE_FAILED" in log.getvalue()
    # The nodes read nothing of the lattice: without it their layer is drawn.
    assert "Nodes skipped" not in log.getvalue() and view.counts["Nodes"] == 8 and len(view.points["Node"]) == 8 * 24
    # The marks are still read without the lattice; the cube has none.
    assert "Uncertain marks skipped" not in log.getvalue() and view.counts["Uncertain"] == 0
    assert view.counts["Lattice"] == 0 and view.counts["pChains"] == 24
    assert not any(view.points[key] for key in overlay._LAYERS["Lattice"])
    assert len(view.points["Line"]) == 48
    assert toggle() == {"FINISHED"} and overlay._active is None


def _overlay(mesh):
    from cftuv import bevel_native, envelope_wall_cut as bridge, scaffold_overlay as overlay

    toggle = bpy.ops.hotspotuv.structure_overlay
    source = bpy.context.active_object
    neighbor = next(o for o in bpy.context.visible_objects if o != source and o.type == "MESH")
    assert source.select_get() and not neighbor.select_get()
    neighbor.select_set(True)
    before = (_maps(mesh), mesh.uv_layers.active_index, list(mesh.attributes.keys()),
              [(e.use_seam, e.select) for e in mesh.edges], set(bpy.data.objects), set(bpy.data.materials))
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")), \
            patch.object(bridge, "solve_rows") as solve, \
            patch.object(overlay, "_geometry", wraps=overlay._geometry) as geometry:
        assert toggle() == {"FINISHED"}
        solve.assert_not_called()
    view = overlay._active
    assert source.hide_get() and neighbor.select_get() and not neighbor.hide_get()
    assert overlay._MASK in bpy.context.view_layer
    with bpy.context.temp_override(active_object=None):
        assert toggle.poll() and view.current(bpy.context)
    overlay._before_save()
    assert not source.hide_get() and source.select_get() and overlay._MASK not in bpy.context.view_layer
    overlay._after_save()
    assert source.hide_get() and overlay._active is view
    assert view.counts == {"Patches": 6, "PatchTotal": 6, "Planar": 6, "Rect": 6, "pChains": 24,
                           "Spines": 6, "Inexact": 0, "Openings": 0,
                           "Lattice": 6, "Along longest": 12, "Square to it": 12, "Node pairs": 120,
                           "Nodes": 8, "Node": 8,
                           "Uncertain": 0}
    assert len(view.points["Rect"]) == 36 and len(view.points["Line"]) == 48
    assert not any(view.points[key] for key in ("Rim", "Rib", "Free", "Inexact"))
    assert view.points["Spine"] == view.points["Line"]  # six rings around the cube, G0 DD-56
    assert overlay._LAYERS["Spines"] == ("Spine", "Rib", "Free", "Inexact")
    obj, base, graph, traits, names, roles, _ = geometry.call_args.args
    assert len(roles.pieces) == 24 and set(roles.pieces.values()) == {("Spine",)} and roles.compound == 6
    _overlay_traits(overlay, obj, base, graph, names, roles)
    _overlay_surface_lines(overlay, obj, base, graph, traits, names, roles)
    chains = [(text, layers) for text, _, layers in view.labels if layers == {"pChains", "Spines"}]
    assert len(chains) == len(names) == 24 and {text for text, _ in chains} == set(names.values())
    _overlay_lattice(overlay, view, obj, base, graph)
    _overlay_nodes(overlay, view, obj, base, graph)
    _overlay_uncertain(overlay, view, obj, base, graph)
    uses = [u for loop in graph.loops for u in loop.uses]
    # One role per piece: a rib, a free side, and a tie marked at its corner.
    a, b, c, d = uses[:4]
    opening = SimpleNamespace(status="THROUGH_OPENING", reveals=(), sides=((a, b),))
    tied = replace(roles, pieces={**roles.pieces, c.id: ("Rib",), d.id: (None,)}, inexact=(((a.id, 0, True), (b.id, 0, False)),))
    points, counts, labels = overlay._geometry(obj, base, graph, traits, names, tied, (opening,))
    assert counts["Spines"] == 6 and counts["Rib"] == counts["Free"] == counts["Inexact"] == 1
    memberships = {text: layers for text, _, layers in labels}
    assert len(memberships) == len(labels) == len(uses)
    assert all(layers == {"pChains", "Spines"} | ({"Openings"} if text in (names[a.id], names[b.id]) else set())
               for text, layers in memberships.items())
    for start in range(0, len(points["Line"]), 8):
        corners = points["Line"][start:start + 8]
        assert all(corners[i - 1] is corners[i] for i in range(0, 8, 2))
    assert len(points["Rim"]) == 4 and all(p is points["Line"][i] for i, p in enumerate(points["Rim"]))
    for key, use in (("Rib", c), ("Free", d)):
        start = 2 * uses.index(use)
        assert len(points[key]) == 2
        assert all(p is points["Line"][start + i] for i, p in enumerate(points[key]))
    assert len(points["Spine"]) == 2 * (len(uses) - 2)
    # The mark starts at the common corner and runs a short way along each side.
    near, first, near_too, second = points["Inexact"]
    assert near is points["Line"][1] and near_too is points["Line"][2] and near == near_too
    for end, far in ((first, points["Line"][0]), (second, points["Line"][3])):
        assert 0 < (end - near).length < .46 * (far - near).length and (end - near).angle(far - near) < 1e-3
    assert overlay._STYLE["Spine"][2] > overlay._STYLE["Rib"][2] > overlay._STYLE["Free"][2]
    assert overlay._STYLE["Rib"][2] > overlay._STYLE["Rim"][2]
    with patch.object(overlay.scaffold_graph, "accepted_quilts", side_effect=ValueError("NO_QUILTS")):
        try:
            toggle(layer="Quilts")
            raise AssertionError("Missing quilt rejection")
        except RuntimeError as exc:
            assert "NO_QUILTS" in str(exc)
        assert overlay._active is view and "Quilts" in view.hidden and view.quilts is None
    with patch.object(overlay.scaffold_graph, "accepted_quilts", wraps=overlay.scaffold_graph.accepted_quilts) as solve:
        _overlay_joints(overlay, view, obj, toggle)
        assert toggle(layer="Quilts") == {"FINISHED"}
        assert view.counts["Quilts"] == len(set(view.quilts["color"])) > 0
        assert len(view.quilts["pos"]) == len(view.quilts["color"]) == 3 * len(mesh.loop_triangles)
        assert view.masked and source.hide_get() and neighbor.select_get()
        assert toggle(layer="Quilts") == toggle(layer="Quilts") == {"FINISHED"}
        solve.assert_called_once()
    with patch.object(overlay, "_inspect") as inspect:
        for name in ("pChains", "Patches", "pChains"):
            assert toggle(layer=name) == {"FINISHED"}
        assert view.hidden == {"Joints", "Patches"} and overlay._active is view
        _controls()
        assert toggle() == {"FINISHED"}
        inspect.assert_not_called()
    assert overlay._active is None and all(fn not in hooks for hooks, fn in overlay._hooks())
    assert overlay._MASK not in bpy.context.view_layer
    assert source.select_get() and not source.hide_get() and bpy.context.active_object == source
    assert neighbor.select_get() and not neighbor.hide_get()
    neighbor.select_set(False)
    assert before == (_maps(mesh), mesh.uv_layers.active_index, list(mesh.attributes.keys()),
                      [(e.use_seam, e.select) for e in mesh.edges], set(bpy.data.objects), set(bpy.data.materials))
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")):
        assert toggle() == {"FINISHED"}
        mesh.update()
        bpy.context.view_layer.update()
        assert overlay._active is None and source.select_get() and not source.hide_get()
        source.select_set(False)
        assert toggle() == {"FINISHED"} and source.hide_get()
        settings = bpy.context.scene.hotspotuv_decal_mesh
        settings.uv_mapping_mode = "LEGACY"
        bpy.context.view_layer.update()
        assert overlay._active is None and not source.hide_get() and not source.select_get()
        settings.uv_mapping_mode = "SCAFFOLD"
        source.select_set(True)
    with patch.object(overlay, "_inspect", side_effect=RuntimeError("TEST_INSPECT_FAILED")):
        try:
            toggle()
        except RuntimeError as exc:
            assert "TEST_INSPECT_FAILED" in str(exc)
        else:
            raise AssertionError("The injected inspection error was lost")
        assert overlay._active is None and source.select_get() and not source.hide_get()
    _overlay_without_lattice(overlay, toggle)
    _overlay_without_marks(overlay, toggle)


def _run():
    uv = bpy.context.scene.hotspotuv_decal_mesh
    assert uv.uv_mapping_mode == "LEGACY" and uv.keep_texel_density is False  # the scale set by hand is kept
    assert (uv.walls_apart, uv.cut_inner_corners) == (True, False)
    for name, default in zip(SWITCH_NAMES, (True, False)):
        prop = uv.bl_rna.properties[name]
        assert prop.default is default and "scene" in prop.description.lower() and prop.description.count("On: ") == 1
    _controls()
    prop = bpy.ops.hotspotuv.unwrap_scaffold.get_rna_type().properties["straighten_strips"]
    assert prop.is_hidden and prop.is_skip_save
    # The button writes into the working map of its own and makes a new one otherwise: no label says "a new map" always.
    button = bpy.ops.hotspotuv.unwrap_scaffold.get_rna_type()
    mode = uv.bl_rna.properties["uv_mapping_mode"].enum_items["SCAFFOLD"]
    for text in (button.name, button.description, mode.description):
        assert "New Map" not in text and "new UV map" not in text and "a new map" not in text, text
    assert "working map" in button.description and "working map" in mode.description
    uv.uv_mapping_mode = "SCAFFOLD"
    uv.uv_height_mode = "NEAREST"
    _controls()

    assert bpy.ops.mesh.primitive_cube_add() == {"FINISHED"}
    mesh = bpy.context.object.data
    mesh.uv_layers.new(name="Lightmap")
    mesh.uv_layers.active_index = 1
    mesh.uv_layers[0].active_render = True
    mesh.uv_layers.active.pin[0].value = True
    seams = [e.use_seam for e in mesh.edges]
    before_redraw = _maps(mesh)
    attributes = list(mesh.attributes.keys())
    _controls()
    assert [e.use_seam for e in mesh.edges] == seams and list(mesh.attributes.keys()) == attributes
    assert _maps(mesh) == before_redraw and mesh.uv_layers.active_index == 1
    before = _maps(mesh)
    uv.uv_mapping_mode = "LEGACY"
    assert bpy.ops.hotspotuv.solve_phase1_preview.poll()
    uv.uv_mapping_mode = "SCAFFOLD"
    assert _maps(mesh) == before and mesh.uv_layers.active_index == 1
    try:
        bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False)
    except RuntimeError as exc:
        assert "SCAFFOLD_UV_INVALID_STRUCTURE TOPOLOGY_PATCH_OUTER_LOOP_COUNT" in str(exc), exc
    else:
        raise AssertionError("The closed cube needs seams before unwrapping")
    assert _maps(mesh) == before and mesh.uv_layers.active_index == 1
    for edge in mesh.edges:
        edge.use_seam = True
    assert bpy.ops.object.mode_set(mode="EDIT") == {"FINISHED"}
    bpy.context.tool_settings.mesh_select_mode = (False, True, False)
    assert not bpy.ops.hotspotuv.unwrap_scaffold.poll()
    uv.uv_mapping_mode = "LEGACY"
    _controls()
    assert bpy.ops.hotspotuv.move_wall_cut.poll()
    uv.uv_mapping_mode = "SCAFFOLD"
    _controls()
    bpy.context.tool_settings.mesh_select_mode = (False, False, True)
    bpy.context.scene.hotspotuv_hotspot.enabled = True
    for mode in ("LEGACY", "SCAFFOLD"):
        uv.uv_mapping_mode = mode
        _controls()
    bpy.context.scene.hotspotuv_hotspot.enabled = False
    bpy.context.tool_settings.mesh_select_mode = (False, True, False)
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    assert uv.uv_height_mode == "NEAREST"
    _overlay(mesh)

    from cftuv import envelope_wall_cut as bridge

    # A late failure must also undo creation of the new map, with the
    # original render map, selection and seam flags intact.
    before = _maps(mesh)
    selection = [(edge.use_seam, edge.select) for edge in mesh.edges]
    with patch.object(bridge, "rows_status", side_effect=ValueError("TEST_LAYOUT_FAILED")):
        try:
            bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False)
        except RuntimeError as exc:
            assert "TEST_LAYOUT_FAILED" in str(exc), exc
        else:
            raise AssertionError("The injected post-layout error was lost")
    assert bpy.context.mode == "OBJECT" and mesh.uv_layers.active_index == 1
    assert _maps(mesh) == before
    assert [(edge.use_seam, edge.select) for edge in mesh.edges] == selection

    with patch.object(bridge, "solve_rows", wraps=bridge.solve_rows) as solve:
        before = _maps(mesh)
        for straighten in (False, True):  # U makes the working map, S writes into it
            assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=straighten) == {"FINISHED"}
            assert _maps(mesh)[:-1] == before and mesh.uv_layers.active_index == len(before)
            uv.uv_mapping_mode = "LEGACY"
            assert _maps(mesh)[:-1] == before and mesh.uv_layers.active_index == len(before)
            uv.uv_mapping_mode = "SCAFFOLD"
        assert solve.call_count == 2
    _buttons(mesh)
    _automatic_bevels()


def _old_marks_are_taken_off():
    """The hidden pairs of the UV marks the product had leave with an accepted press, and only with it."""
    from cftuv import envelope_wall_cut as bridge

    def pair(token):
        return {".cftuv_ref_" + token, ".cftuv_last_" + token}

    # The pair of a live map, by the name it had, and the pair of a deleted one.
    marks = {*pair(blake2s(b"1/Lightmap", digest_size=12).hexdigest()), *pair("0123456789abcdef01234567")}
    others = {".cftuv_ref_" + "ab" * 12, ".cftuv_last_" + "cd" * 12,  # each without its partner
              *pair("abc123"), *pair("ab" * 13), *pair("g" * 24), *pair("AB" * 12)}
    named_maps = {*pair("ef" * 12), ".cftuv_last_" + "ba" * 12}  # UV maps under the names of a pair
    alien = {**dict.fromkeys(named_maps, ("FLOAT2", "CORNER")), **dict.fromkeys(pair("fe" * 12), ("FLOAT_VECTOR", "POINT"))}
    others |= {".cftuv_ref_" + "ba" * 12, *alien}
    assert len(marks) == 4 and len(others) == 16
    assert bpy.ops.mesh.primitive_cube_add() == {"FINISHED"}
    mesh = bpy.context.object.data
    for edge in mesh.edges:
        edge.use_seam = True
    mesh.uv_layers.new(name="Lightmap")
    mesh.uv_layers["UVMap"].active_render = True
    mesh.uv_layers.active_index = 1
    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"

    def state():
        return {name: [tuple(row.vector) for row in mesh.attributes[name].data]
                for name in marks | others if name in mesh.attributes}

    def press(straighten, taken, made):
        for k, name in enumerate(sorted(marks | others)):
            if name not in mesh.attributes:
                mesh.attributes.new(name, *alien.get(name, ("FLOAT_VECTOR", "CORNER")))
            rows = mesh.attributes[name].data
            rows.foreach_set("vector", [i % 7 + k + .5 for i in range(len(rows) * len(rows[0].vector))])
        assert named_maps <= {layer.name for layer in mesh.uv_layers}
        mesh.attributes.active_index = mesh.attributes.find("UVMap")
        assert mesh.attributes.active_index > max(map(mesh.attributes.find, marks))  # the removal moves its index
        before, maps = state(), _maps(mesh)
        assert before.keys() == marks | others
        try:
            assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=straighten) == {"FINISHED"} and taken
        except RuntimeError as exc:
            assert "TEST_LATE_FAILED" in str(exc) and not taken, exc
        assert state() == {name: rows for name, rows in before.items() if name not in taken}
        assert _maps(mesh)[:len(maps)] == maps and len(mesh.uv_layers) == len(maps) + made
        assert mesh.attributes.active.name == "UVMap"

    with patch.object(bridge, "rows_status", side_effect=ValueError("TEST_LATE_FAILED")):
        press(False, set(), 0)
    press(False, marks, 1)
    press(True, marks, 0)  # into the working map


def _buttons(mesh):
    from cftuv import envelope_wall_cut as bridge, bevel_native, bevel_faces as bf, scaffold_uv_operator as unwrap

    uv = bpy.context.scene.hotspotuv_decal_mesh
    settings = bpy.context.scene.hotspotuv_settings
    uv.uv_mapping_mode = "SCAFFOLD"
    uv.uv_height_mode = "OFF"

    def state():
        return (uv.uv_mapping_mode, uv.uv_height_mode, uv.keep_texel_density, settings.straighten_strips,
                settings.target_texel_density, settings.texture_size, settings.uv_scale, settings.uv_range_limit,
                [(edge.use_seam, edge.select) for edge in mesh.edges])

    api = bridge._scaffold(bevels=True)
    button_maps = []
    with patch.object(bridge, "_scaffold", return_value=api), \
            patch.object(api, "features", wraps=api.features) as features, \
            patch.object(api, "layout", wraps=api.layout) as layout, \
            patch.object(api, "stage", wraps=api.stage) as stage:
        for expected, button in zip((False, True), _controls(), strict=True):
            settings.straighten_strips = not expected
            mesh.uv_layers.active_index = 1  # a map of the artist: each button makes a working map of its own
            before, scene = _maps(mesh), state()
            with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")):
                assert bpy.ops.hotspotuv.unwrap_scaffold(**button) == {"FINISHED"}
            assert state() == scene and _maps(mesh)[:-1] == before
            assert features.call_args.kwargs["straighten_strips"] is expected
            assert layout.call_args.kwargs["mode"] == "NEAREST"
            assert stage.call_args.kwargs["constrained"] is True
            assert stage.call_args.kwargs["strip_rows"] is expected
            assert "reset_free" not in stage.call_args.kwargs
            button_maps.append(mesh.uv_layers.active_index)
            before = _maps(mesh)
            with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")):
                assert bpy.ops.hotspotuv.unwrap_scaffold(**button) == {"FINISHED"}
            assert _maps(mesh) == before and mesh.uv_layers.active_index == button_maps[-1]

        # After button S a bare call is button U: it reuses neither the last button nor the scene setting.
        settings.straighten_strips = True
        scene = state()
        with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")):
            assert bpy.ops.hotspotuv.unwrap_scaffold() == {"FINISHED"}
        assert state() == scene
        assert features.call_args.kwargs["straighten_strips"] is False
        assert layout.call_args.kwargs["mode"] == "NEAREST"
        assert stage.call_args.kwargs["constrained"] is True and stage.call_args.kwargs["strip_rows"] is False
        assert unwrap.inspection_mode(mesh) is False and mesh.uv_layers.active_index == button_maps[-1]
        assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=True) == {"FINISHED"}
        assert unwrap.inspection_mode(mesh) is True and mesh.uv_layers.active_index == button_maps[-1]

    _inspection_modes(mesh, button_maps)

    # Do not read rejected native evidence a second time as a G4 request.
    previous = _maps(mesh)[button_maps[0]][2]
    mesh.uv_layers.active_index = 1
    strength = mesh.attributes.new(bf.FACE_STRENGTH_ATTRIBUTE, "INT", "FACE")
    values = (0,) + (16384,) * (len(mesh.polygons) - 1)
    strength.data.foreach_set("value", values)
    with patch.object(api, "read", wraps=api.read) as read, patch.object(bridge, "_scaffold", return_value=api):
        assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
        assert read.call_args.kwargs["include_face_strength"] is False
    assert _maps(mesh)[-1][2] == previous
    assert tuple(row.value for row in mesh.attributes[bf.FACE_STRENGTH_ATTRIBUTE].data) == values


def _inspection_modes(mesh, slots):
    from cftuv import scaffold_graph as graph, scaffold_overlay as overlay, scaffold_uv_operator as uv

    ctx = bpy.context
    before, old = _maps(mesh), mesh.uv_layers.active_index
    try:
        for slot, expected in ((slots[1], True), (slots[0], False), (slots[1], True), (0, False)):
            mesh.uv_layers.active_index = slot
            with patch.object(uv, "_prepare", wraps=uv._prepare) as prepare, \
                    patch.object(uv, "_build", wraps=uv._build) as build:
                overlay._inspect(ctx)
                assert prepare.call_args.kwargs["straighten_strips"] is expected
                build.assert_not_called()
                assert graph.accepted_quilts(ctx)[0]
                assert build.call_args.args[1] is expected
                snapshot = graph.snapshot(ctx)
                assert build.call_args.args[1] is expected
                assert snapshot["mode"] == ("Unwrap + Straighten Strips" if expected else "Unwrap")
                assert mesh.uv_layers.active_index == slot and _maps(mesh) == before
        assert graph.snapshot(ctx, True)["mode"] == "Unwrap + Straighten Strips"
        mesh.uv_layers.active_index = slots[1]
        assert graph.snapshot(ctx, False)["mode"] == "Unwrap"
    finally:
        mesh.uv_layers.active_index = old


def _automatic_bevels():
    from cftuv import bevel_faces as bf, bevel_native as native, scaffold_bevel as bevel

    assert bpy.ops.mesh.primitive_grid_add(x_subdivisions=3, y_subdivisions=3) == {"FINISHED"}
    obj = bpy.context.active_object
    mesh = obj.data
    cuts = frozenset(mesh.loops[i].edge_index for i in mesh.polygons[0].loop_indices)
    network = bf.BevelTopology((frozenset({0}), frozenset({1})), (frozenset({2}),),
                               ((0, 0, (1,)), (1, 0, (2,))), (), ())
    split = bf.BevelSplitV1(frozenset({0, 1}), frozenset({2}), frozenset(),
                            bf.BEVEL_SPLIT_GEOMETRIC, topology=network)
    roles = native.WholeMeshRoles(split, cuts, frozenset(), frozenset(), bf.BEVEL_SELECT_GEOMETRIC, {})
    partial = replace(roles, split=replace(split, topology=replace(network, contacts=network.contacts[:1])))

    def candidate(proposal, warnings=None):
        with patch.object(native, "whole_mesh_roles", return_value=proposal):
            return bevel.query(obj, warnings if warnings is not None else [])

    assert candidate(roles) == (roles, True)
    assert candidate(replace(roles, ambiguous=frozenset({3}))) == (None, False)
    assert candidate(replace(roles, split=replace(split, unresolved=frozenset({3})))) == (None, False)
    assert candidate(partial) == (None, False)
    try:
        candidate(replace(partial, overrides={0: 1}))
    except ValueError as exc:
        assert "BEVEL_BIND_AUTHORED_SCOPE" in str(exc)
    else:
        raise AssertionError("An unprojectable authored strip must retain its failure")
    assert candidate(replace(partial, overrides={1: -1})) == (None, False)
    trusted = replace(partial, source=bf.BEVEL_SELECT_FACE_STRENGTH, marked=split.strip | split.node)
    assert candidate(trusted) == (trusted, False)
    marked = replace(partial, overrides={1: 1})
    assert candidate(marked) == (marked, False)

    # A disconnected first strip can be dropped without losing contacts on
    # the second. Neither a missing cut nor an interrupted strip is safe.
    def face_edges(f):
        return frozenset(mesh.loops[k].edge_index for k in mesh.polygons[f].loop_indices)

    last = len(mesh.polygons) - 1
    orphan = face_edges(last)
    shared = tuple(face_edges(0) & face_edges(1))
    assert len(shared) == 1 and not orphan.intersection(cuts)
    rails = (("OPEN", tuple(orphan), (), (), ()), ("OPEN", tuple(cuts), (), (), ()))
    topo = replace(network, chains=(frozenset({last}), frozenset({0})), junctions=(frozenset({1}),),
                   contacts=((1, 0, shared),), rails=rails)
    part = replace(split, topology=topo, strip=frozenset({0, last}), node=frozenset({1}))
    mixed = replace(roles, split=part, boundary=(cuts | orphan).difference(shared), cuts=frozenset(shared))
    subset, inferred = candidate(mixed)
    assert inferred and subset.split.strip == {0} and subset.split.topology.chains == (frozenset({0}),)
    assert subset.split.topology.rails == rails[1:] and subset.split.topology.contacts == ((0, 0, shared),)
    assert subset.cuts == mixed.cuts and subset.boundary == cuts.difference(shared)
    warnings = []
    subset, inferred = candidate(replace(mixed, overrides={0: 1}), warnings)
    assert not inferred and warnings and subset.split.strip == {0}
    both = replace(mixed, overrides={last: 1})
    assert candidate(both) == (both, False)
    assert candidate(replace(mixed, cuts=frozenset())) == (None, False)
    for change in (dict(interrupted=(0,)), dict(opened=(0,)), dict(bisected=((0, 1, 2),))):
        assert candidate(replace(mixed, split=replace(part, topology=replace(topo, **change)))) == (None, False)

    def unwrap(proposal):
        mesh.uv_layers.active_index = 0  # a map of the artist: every press makes a map
        before = _maps(mesh)
        seams = [e.use_seam for e in mesh.edges]
        with patch.object(native, "whole_mesh_roles", return_value=proposal) as query:
            assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
            query.assert_called_once_with(obj)
        assert [e.use_seam for e in mesh.edges] == seams
        assert _maps(mesh)[:-1] == before
        return _maps(mesh)[-1][2]

    with patch.object(bevel, "prepare") as prepare:
        plain = unwrap(partial)
        prepare.assert_not_called()
    with patch.object(bevel, "bind", side_effect=ValueError("BEVEL_BIND_PATCH_SPLIT")) as bind:
        assert unwrap(roles) == plain
        bind.assert_called_once()
        before = _maps(mesh)
        try:
            unwrap(trusted)
        except RuntimeError as exc:
            assert "BEVEL_BIND_PATCH_SPLIT" in str(exc)
        else:
            raise AssertionError("Explicit bevel evidence must keep its binding error")
        assert _maps(mesh) == before
    binding = SimpleNamespace(contacts=network.contacts, strips=network.chains, junctions=network.junctions)
    from cftuv import envelope_wall_cut as bridge, scaffold_overlay as overlay
    api = bridge._scaffold(graph=True)
    prepare = api.prepare_quilts

    def reject_bound(pipeline, bound, **kwargs):
        if bound:
            raise ValueError("BEVEL_JOIN_PARTIAL_SIDE")
        return prepare(pipeline, bound, **kwargs)

    with (patch.object(bevel, "bind", return_value=binding),
          patch.object(bridge, "_scaffold", return_value=api),
          patch.object(api, "assemble_quilts", wraps=api.assemble_quilts) as plans,
          patch.object(api, "prepare_quilts", side_effect=reject_bound) as join):
        assert unwrap(roles) == plain
        assert [call.args[1] for call in join.call_args_list] == [binding, None]
        plans.assert_called_once()
        accepted = plans.call_args.args[0].context.topology_snapshot
        before = _maps(mesh), [e.use_seam for e in mesh.edges]
        join.reset_mock()
        with (patch.object(native, "whole_mesh_roles", return_value=roles),
              patch.object(api, "read", wraps=api.read) as read,
              patch.object(api, "solve_quilts") as solve, patch.object(api, "stage") as stage,
              patch.object(api, "patch_traits", wraps=api.patch_traits) as inspect_traits,
              patch.object(overlay, "_geometry", wraps=overlay._geometry) as geometry):
            *_, warnings = overlay._inspect(bpy.context)
        assert "BEVEL_JOIN_PARTIAL_SIDE" in warnings
        assert [call.args[1] for call in join.call_args_list] == [binding, None]
        read.assert_called_once()
        plans.assert_called_once()
        solve.assert_not_called()
        stage.assert_not_called()
        _, base, graph, _, labels, *_ = geometry.call_args.args
        inspect_traits.assert_called_once_with(base, graph)
        assert base.topology_snapshot.patches == accepted.patches
        assert labels == api.chain_labels(accepted)
        assert before == (_maps(mesh), [e.use_seam for e in mesh.edges])


def _folded_face_keeps_its_scale():
    """A strip, one face, folded square: sewn it would lie on the wall above the notch, so it is a quilt without pins.

    Its scale comes from its area on the surface. The length of its area vector is a quarter smaller.
    """
    points = ((0, 0, 0), (2, 0, 0), (2, 1, 0), (1, 1, 0), (1, 2, 0), (2, 2, 0), (2, 3, 0), (0, 3, 0),
              (2, 1, .5), (2, 0, .5), (1, 0, .5), (1, 1, .5))
    mesh = bpy.data.meshes.new("notch")
    mesh.from_pydata(points, [], [tuple(range(8)), (3, 2, 8, 9, 10, 11)])
    for edge in mesh.edges:
        edge.use_seam = set(edge.vertices) == {2, 3}
    obj = bpy.data.objects.new("notch", mesh)
    bpy.context.scene.collection.objects.link(obj)
    for other in tuple(bpy.context.selected_objects):
        other.select_set(False)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
    uv = mesh.uv_layers.active.uv
    scales = []
    for polygon in mesh.polygons:
        loops = list(polygon.loop_indices)
        for a, b in zip(loops, loops[1:] + loops[:1]):
            p, q = (mesh.vertices[mesh.loops[i].vertex_index].co for i in (a, b))
            scales.append((uv[a].vector - uv[b].vector).length / (p - q).length)
    assert max(scales) - min(scales) < 1e-4 * max(scales), scales
    bpy.data.objects.remove(obj)
    bpy.data.meshes.remove(mesh)


def _up_is_the_vertical_of_the_scene():
    """A hall without a floor turned as an object is cut like the same hall with the turn applied to its mesh."""
    from math import radians
    from mathutils import Matrix, Vector

    points = [(x, y, z) for x in (0, 12) for y in (0, 10) for z in (0, 4)]
    faces = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (1, 5, 7, 3)]

    def cuts(matrix, apply):
        mesh = bpy.data.meshes.new("hall")
        mesh.from_pydata([matrix @ Vector(p) for p in points] if apply else points, [], faces)
        for edge in mesh.edges:
            edge.use_seam = True
        obj = bpy.data.objects.new("hall", mesh)
        bpy.context.scene.collection.objects.link(obj)
        obj.matrix_world = Matrix() if apply else matrix
        for other in tuple(bpy.context.selected_objects):
            other.select_set(False)
        obj.select_set(True)
        bpy.context.view_layer.objects.active = obj
        bpy.context.view_layer.update()
        try:
            assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
            uv = mesh.uv_layers.active.uv
            sides = {}
            for polygon in mesh.polygons:
                loops = list(polygon.loop_indices)
                for a, b in zip(loops, loops[1:] + loops[:1]):
                    ends = {mesh.loops[i].vertex_index: tuple(uv[i].vector) for i in (a, b)}
                    sides.setdefault(frozenset(ends), []).append(ends)
            return {edge for edge, uses in sides.items() if len(uses) == 2 and uses[0] != uses[1]}
        finally:
            bpy.data.objects.remove(obj)
            bpy.data.meshes.remove(mesh)

    standing, side = Matrix(), Matrix.Rotation(radians(90), 4, "X")
    quarter = Matrix.Rotation(radians(90), 4, "Z")
    mirror = Matrix.Diagonal((-1, 1, 1, 1))
    found = {}
    for name, matrix in (("standing", standing), ("turned", Matrix.Rotation(radians(37), 4, "Z")), ("mirrored", mirror),
                         ("on its side", side), ("on its side and turned", quarter @ side), ("mirrored on its side", side @ mirror), ("tripled", Matrix.Scale(3, 4))):
        found[name] = cuts(matrix, False)
        assert found[name] == cuts(matrix, True), name
    assert found["standing"] == found["turned"] == found["mirrored"] == found["tripled"] != found["on its side"]
    assert found["on its side"] == found["on its side and turned"]
    for matrix, reason in ((Matrix.Diagonal((1, 1, 0, 1)), "SCAFFOLD_UV_INVALID_TRANSFORM zero scale"),
                           (Matrix.Diagonal((1, 1, 1.5, 1)), "HEIGHT_NON_UNIFORM_TRANSFORM")):
        try:
            cuts(matrix, False)
        except RuntimeError as exc:
            assert reason in str(exc), exc
        else:
            raise AssertionError(f"expected {reason}")


def _house():
    """Three separate walls of two faces each, one behind the other, and a floor beside them."""
    points, faces = [], []
    for y, width in ((0., 2.), (4., 3.), (8., 1.)):
        n = len(points)
        points += [(x, y, z) for z in (0., 3.) for x in (0., width / 2, width)]
        faces += [(n, n + 1, n + 4, n + 3), (n + 1, n + 2, n + 5, n + 4)]
    faces.append(tuple(range(len(points), len(points) + 4)))
    points += [(6., 0., 0.), (8., 0., 0.), (8., 5., 0.), (6., 5., 0.)]
    mesh = bpy.data.meshes.new("house")
    mesh.from_pydata(points, [], faces)
    obj = bpy.data.objects.new("house", mesh)
    bpy.context.scene.collection.objects.link(obj)
    _only(obj)
    return mesh


def _only(obj):
    for other in tuple(bpy.context.selected_objects):
        other.select_set(False)
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj


WALL = range(8, 16)  # the corners of the middle wall. The user moves it, then its outer edge grows in the mesh
OUTER = (13, 14)


def _uv(mesh, name=None):
    return [tuple(p.vector) for p in (mesh.uv_layers[name] if name else mesh.uv_layers.active).uv]


def _by_hand(mesh):
    """A quarter turn, half the scale and another place."""
    uv = mesh.uv_layers.active.uv
    for i in WALL:
        u, v = uv[i].vector
        uv[i].vector = 5. - v / 2, 7. + u / 2


def _grow(mesh):
    for i in (8, 11):
        mesh.vertices[i].co.x += 3.
    mesh.update()


def _press(straighten=False, refused=None):
    """The line of the report, or the refusal by its name."""
    from cftuv import scaffold_uv_operator as uv

    seen, build = [], uv._build
    with patch.object(uv, "_build", side_effect=lambda *args: seen.append(build(*args)) or seen[0]):
        try:
            assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=straighten) == {"FINISHED"}
        except RuntimeError as exc:
            assert refused and refused in str(exc), exc
            return None
    assert refused is None, "the press went through"
    return seen[0]


def _whole(mesh, but=()):
    """Every attribute to the bit, UV maps, pins, selection, seams and homes among them, and all that names one."""
    layers, attrs = mesh.uv_layers, mesh.attributes

    def rows(attr):
        key = {"FLOAT2": "vector", "FLOAT_VECTOR": "vector", "FLOAT_COLOR": "color"}.get(attr.data_type, "value")
        return repr([tuple(v) if hasattr(v, "__len__") else v for v in (getattr(row, key) for row in attr.data)])

    return dict(attrs={a.name: (a.data_type, a.domain, rows(a)) for a in attrs if a.name not in but},
                maps=[layer.name for layer in layers if layer.name not in but],
                flags=(layers.active and layers.active.name, attrs.active and attrs.active.name,
                       *([layer.name for layer in layers if getattr(layer, flag)] for flag in ("active_render", "active_clone"))),
                props={k: v.to_dict() if hasattr(v, "to_dict") else v for k, v in mesh.items() if k not in but})


def _started(straighten=False):
    """A house with two maps of the artist, its working map with one wall moved by hand, and the mesh changed since."""
    mesh = _house()
    for name in ("UVMap", "Lightmap"):
        mesh.uv_layers.new(name=name)
    mesh.uv_layers["Lightmap"].active_clone = True
    mesh.uv_layers.active_index = 1
    mesh.attributes.active_index = mesh.attributes.find("UVMap")  # a layer that comes in front of it moves its index
    before = _whole(mesh)
    _press(straighten)
    ours = {"Scaffold", _home_of("Scaffold"), MODES}
    after = _whole(mesh, ours)
    assert mesh.uv_layers.active.name == "Scaffold" and after["flags"][1:] == before["flags"][1:]
    assert {**after, "flags": None} == {**before, "flags": None}
    assert [row[:2] for row in _home(mesh)] == _uv(mesh) and {row[2] for row in _home(mesh)} == {.25}
    for kind, step in (("pin", 2), ("vertex_selection", 3), ("edge_selection", 5)):
        for i in range(0, len(mesh.loops), step):
            getattr(mesh.uv_layers["Scaffold"], kind)[i].value = True
    _by_hand(mesh)
    _grow(mesh)
    return mesh, _uv(mesh)


MODES = "_cftuv_scaffold_modes_v1"


def _home_of(name):
    return ".cftuv_home_" + blake2s(name.encode(), digest_size=12).hexdigest()


def _home(mesh, name="Scaffold"):
    return [tuple(row.vector) for row in mesh.attributes[_home_of(name)].data]


def _grew_in_place(mesh, before):
    """The outer edge of the wall went on along its turned U, by half the setting. No other corner moved."""
    after = _uv(mesh)
    assert [p for i, p in enumerate(after) if i not in WALL] == [p for i, p in enumerate(before[:28]) if i not in WALL] + after[28:]
    for i in WALL:
        assert abs(after[i][0] - before[i][0]) < 1e-5, (i, before[i], after[i])
        assert abs(after[i][1] - before[i][1] - (3. * .25 / 2 if i in OUTER else 0.)) < 1e-5, (i, before[i], after[i])


def _working_map():
    """The button writes into the map it made: every island stays where the user laid it and has its new shape."""
    from cftuv import scaffold_uv_operator as uv

    settings = bpy.context.scene.hotspotuv_settings
    settings.target_texel_density, settings.texture_size, settings.uv_scale = 512, 2048, 1.
    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    ours = {"Scaffold", _home_of("Scaffold"), MODES}
    layers = lambda: [layer.name for layer in mesh.uv_layers]

    def shown():  # what the dependency graph hands to the viewport
        copy = bpy.context.active_object.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
        return _uv(copy, "Scaffold")

    # Nothing of the artist changes. The viewport has the new map. U and S share the map, each leaves its mode.
    for straighten in (False, True):
        mesh, before = _started(straighten)
        whole = _whole(mesh, ours)
        assert shown() == before
        text, _ = _press(not straighten)
        assert _whole(mesh, ours) == whole and shown() == _uv(mesh) and text.startswith("Scaffold | 4 islands")
        _grew_in_place(mesh, before)
        assert uv.inspection_mode(mesh) is not straighten and mesh[MODES].to_dict() == {
            _home_of("Scaffold"): "U" if straighten else "S"}
        whole = _whole(mesh)
        _press(not straighten)
        assert _whole(mesh) == whole

    # Eight maps leave no room for the answer to be checked.
    mesh, before = _started()
    for k in range(5):
        mesh.uv_layers.new(name=f"Extra {k}", do_init=False)
    whole = _whole(mesh)
    _press(refused="SCAFFOLD_UV_NO_FREE_MAP")
    assert _whole(mesh) == whole
    mesh.uv_layers.remove(mesh.uv_layers["Extra 4"])
    _press()
    _grew_in_place(mesh, before)

    # A copy of the working map, and the working map under another name, are maps of the artist.
    mesh, before = _started()
    assert bpy.ops.mesh.uv_texture_add() == {"FINISHED"} and _uv(mesh) == before
    copy = mesh.uv_layers.active.name
    _press()
    assert layers() == ["UVMap", "Lightmap", "Scaffold", copy, "Scaffold.001"]
    assert _uv(mesh, "Scaffold") == _uv(mesh, copy) == before
    assert uv._homes(mesh) == {_home_of("Scaffold"), _home_of("Scaffold.001")} and _home(mesh, "Scaffold.001") != _home(mesh)
    mesh.uv_layers.active = mesh.uv_layers["Scaffold"]
    _press()
    _grew_in_place(mesh, before)
    mesh, before = _started(True)
    mesh.uv_layers.active.name = "Bricks"
    assert uv.inspection_mode(mesh) is False
    _press()  # the new map takes the old name, and a home of its own in place of the one left under it
    assert layers() == ["UVMap", "Lightmap", "Bricks", "Scaffold"] and _uv(mesh, "Bricks") == before
    assert [row[:2] for row in _home(mesh)] == _uv(mesh) != before and uv._homes(mesh) == {_home_of("Scaffold")}

    # The place and the mode do not hang on the slot of the map.
    mesh, before = _started(True)
    mesh.uv_layers.remove(mesh.uv_layers["UVMap"])
    mesh.uv_layers.active = mesh.uv_layers["Scaffold"]
    assert uv.inspection_mode(mesh) is True
    _press(True)
    _grew_in_place(mesh, before)
    assert layers() == ["Lightmap", "Scaffold"] and uv.inspection_mode(mesh) is True

    # An object joined in has no home: its walls are new, the others stay where they lay.
    mesh, before = _started()
    house = bpy.context.active_object
    _house()
    house.select_set(True)
    bpy.context.view_layer.objects.active = house
    assert bpy.ops.object.join() == {"FINISHED"}
    mesh = house.data
    assert len(mesh.loops) == 56 and _uv(mesh)[:28] == before
    assert "replaced" not in _press()[0]
    _grew_in_place(mesh, before)
    assert layers() == ["UVMap", "Lightmap", "Scaffold"] and all(row[2] == .25 for row in _home(mesh))
    assert len(set(_uv(mesh)[28:])) > 8

    # UVs that no button wrote are laid anew as well, but not in silence: the face is one that the user laid, or it came
    # with an object whose own map has the name of the working one.
    mesh, before = _started()
    bm = bmesh.new()
    bm.from_mesh(mesh)
    face = bm.faces.new([bm.verts.new(p) for p in ((20, 0, 0), (22, 0, 0), (22, 0, 3), (20, 0, 3))])
    for loop, place in zip(face.loops, ((9., 9.), (9.5, 9.), (9.5, 9.75), (9., 9.75))):
        loop[bm.loops.layers.uv["Scaffold"]].uv = place
    bm.to_mesh(mesh)
    bm.free()
    text, level = _press()
    assert " | UVs that Scaffold did not write are replaced on faces f7. Ctrl+Z " in text and level == "WARNING", text
    _grew_in_place(mesh, before)
    assert "replaced" not in _press()[0]
    mesh, before = _started()
    working = bpy.context.active_object
    for i, point in enumerate(_house().uv_layers.new(name="Scaffold").uv):
        point.vector = 20. + i // 4 + (i % 4 in (1, 2)), 30. + (i % 4 > 1)
    working.select_set(True)
    house = bpy.context.active_object
    assert bpy.ops.object.join() == {"FINISHED"} and _uv(house.data)[28:] == before
    text, level = _press()
    assert " are replaced on faces f0, f1, f2, f3, f4 +2 more. Ctrl+Z " in text and level == "WARNING", text

    # A shared mesh is refused.
    mesh, before = _started()
    other = bpy.context.active_object.copy()
    bpy.context.scene.collection.objects.link(other)
    whole = _whole(mesh)
    _press(refused="SCAFFOLD_UV_SHARED_DATA")
    assert _whole(mesh) == whole
    bpy.data.objects.remove(other)
    _press()
    _grew_in_place(mesh, before)

    # Neither a map nor a home with a NaN or an infinity can tell a place: the button makes a new map.
    for name, bad in (("Scaffold", float("nan")), ("Scaffold", float("inf")), (_home_of("Scaffold"), float("nan"))):
        mesh, before = _started()
        data = mesh.attributes[name].data
        values = [x for row in data for x in row.vector]
        data.foreach_set("vector", values[:27] + [bad] + values[28:])  # an assignment would clamp it
        whole = _whole(mesh)
        assert whole["attrs"][name][2].count(str(bad)) == 1
        _press()
        assert layers() == ["UVMap", "Lightmap", "Scaffold", "Scaffold.001"] and mesh.uv_layers.active.name == "Scaffold.001"
        assert _whole(mesh, {"Scaffold.001", _home_of("Scaffold.001"), MODES})["attrs"] == whole["attrs"]

    # A home is an attribute of three numbers in the corners. Anything else under its name belongs to the artist.
    for kind in (("FLOAT_VECTOR", "POINT"), ("FLOAT2", "CORNER"), ("FLOAT_COLOR", "CORNER")):
        mesh, before = _started()
        mesh.attributes.remove(mesh.attributes[_home_of("Scaffold")])
        mesh.attributes.new(_home_of("Scaffold"), *kind)
        mesh.uv_layers.active = mesh.uv_layers["Scaffold"]
        whole = _whole(mesh)
        _press()
        new = mesh.uv_layers.active.name
        assert new == "Scaffold.001" and _whole(mesh, {new, _home_of(new), MODES})["attrs"] == whole["attrs"], kind
        # And where the new map itself would need the name, there is no map without a home.
        for name in (new, "Scaffold"):
            mesh.uv_layers.remove(mesh.uv_layers[name])
        mesh.uv_layers.active = mesh.uv_layers["UVMap"]
        whole = _whole(mesh)
        _press(refused="SCAFFOLD_UV_HOME_NAME_TAKEN")
        assert _whole(mesh) == whole

    # Only an accepted press takes the homes without a map, and only homes.
    mesh, before = _started()
    second = mesh.uv_layers.new(name="Second", do_init=False).name
    gone, kept = {_home_of("Gone"), _home_of("Long gone")}, {_home_of(second)}
    for name in gone | kept:
        mesh.attributes.new(name, "FLOAT_VECTOR", "CORNER")
    alien = {_home_of("A"): ("FLOAT_VECTOR", "POINT"), _home_of("B"): ("FLOAT2", "CORNER"),
             _home_of("C")[:-1]: ("FLOAT_VECTOR", "CORNER"), _home_of("D").upper(): ("FLOAT_VECTOR", "CORNER")}
    for name, kind in alien.items():
        mesh.attributes.new(name, *kind)
    mesh.uv_layers.active = mesh.uv_layers["Scaffold"]
    mesh.attributes.active_index = mesh.attributes.find("UVMap")
    whole = _whole(mesh, ours | gone)
    _press()
    _grew_in_place(mesh, before)
    assert _whole(mesh, ours) == whole and not gone & set(mesh.attributes.keys())

    # Another setting scales every island: the one laid by hand around its own middle, and the status says so.
    mesh, before = _started()
    _press()
    before = _uv(mesh)
    settings.uv_scale = 2.
    text, _ = _press()
    settings.uv_scale = 1.
    after = _uv(mesh)
    assert text.startswith("Scaffold | 4 islands | scale ×2 on 1 placed islands")
    middle = [(min(p[k] for p in before[8:16]) + max(p[k] for p in before[8:16])) / 2 for k in (0, 1)]
    for a, b in zip(after[8:16], before[8:16]):
        assert all(abs(a[k] - 2 * b[k] + middle[k]) < 1e-5 for k in (0, 1)), (a, b, middle)

    # Vertices moved by hand are no place: the shape comes back and the faces are named.
    mesh, before = _started()
    data = mesh.uv_layers.active.uv
    data[13].vector[0] += 1.
    data[26].vector[0] += 1.
    text, level = _press()
    assert " | UV edits lost on faces f3, f6: " in text and level == "WARNING", text
    _grew_in_place(mesh, before)

    # Ctrl+Z brings back the map, the home and the mode together. The last case: an undo leaves every reference stale.
    mesh, before = _started()
    name = bpy.context.active_object.name
    bpy.ops.ed.undo_push(message="Moved and grown")
    whole = _whole(mesh)
    _press(True)
    bpy.ops.ed.undo_push(message="Pressed")
    pressed = _whole(mesh)
    assert pressed["props"] != whole["props"] and all(
        pressed["attrs"][key] != whole["attrs"][key] for key in ("Scaffold", _home_of("Scaffold")))
    assert bpy.ops.ed.undo() == {"FINISHED"} and _whole(bpy.data.objects[name].data) == whole
    assert bpy.ops.ed.redo() == {"FINISHED"} and _whole(bpy.data.objects[name].data) == pressed


def _texel_density_switch():
    """A quilt halved by hand and a setting twice as large: the switch off keeps the hand, the switch on gives the setting."""
    from math import dist, hypot

    uv, settings = bpy.context.scene.hotspotuv_decal_mesh, bpy.context.scene.hotspotuv_settings
    settings.target_texel_density, settings.texture_size, settings.uv_scale = 512, 2048, 1.
    uv.uv_mapping_mode = "SCAFFOLD"
    assert uv.keep_texel_density is False
    wall = lambda mesh: [_uv(mesh)[i] for i in WALL]
    diameter = lambda points: max(dist(a, b) for a in points for b in points)
    middle = lambda points: [(min(p[k] for p in points) + max(p[k] for p in points)) / 2 for k in (0, 1)]
    turn = lambda points: [(points[1][k] - points[0][k]) / hypot(points[1][0] - points[0][0], points[1][1] - points[0][1])
                           for k in (0, 1)]
    same = lambda a, b, step=1e-4: all(abs(x - y) < step for x, y in zip(a, b))

    for keep in (False, True):
        uv.keep_texel_density = keep
        settings.uv_scale = 1.
        mesh = _house()
        _press()
        first = wall(mesh)
        _by_hand(mesh)
        hand = wall(mesh)
        assert abs(diameter(hand) - diameter(first) / 2) < 1e-4
        for factor, kept in ((2., 1.), (1., .5)):  # the setting twice as large, and back
            settings.uv_scale = factor
            text, _ = _press()
            now = wall(mesh)
            # Off: the hand times the setting. On: the setting alone. The middle and the turn stay in both.
            assert abs(diameter(now) - diameter(first) * (factor if keep else kept)) < 1e-4, (keep, factor)
            assert same(middle(now), middle(hand)) and same(turn(now), turn(hand), 1e-5), (keep, factor)
        if not keep:
            assert same([c for p in now for c in p], [c for p in hand for c in p])  # x2 and x0.5 give the old place back
            assert "scale ×0.5 on 1 placed islands" in text

    # A quilt that was not moved stands as in a new map at the same scale, whichever the switch and the scale.
    cuts = []
    for keep in (False, True):
        uv.keep_texel_density = keep
        for scale in (1.3, 2.):
            settings.uv_scale = scale
            mesh = _house()
            _press()
            fresh = _uv(mesh)
            text, _ = _press()
            assert "scale ×" not in text, text  # a scale that is not a power of two is no change of scale
            again = _uv(mesh)
            for quilt in (range(0, 8), range(8, 16), range(16, 24), range(24, 28)):
                if [again[i] for i in quilt] != [fresh[i] for i in quilt]:
                    shift = [(again[i][0] - fresh[i][0], again[i][1] - fresh[i][1]) for i in quilt]
                    assert all(s == shift[0] and shift[0][1] == 0 and abs(shift[0][0] * 1024 - round(shift[0][0] * 1024)) < 1e-3
                               for s in shift), shift  # only the offset of a cut, as in the height layout
                    cuts.append((keep, scale, quilt))
            settings.uv_scale = 1.
            _press()  # the scale of the setting changed under a quilt nobody moved
            assert max(abs(a - scale * b) for p, q in zip(fresh, _uv(mesh)) for a, b in zip(p, q)) < 1e-6
            settings.uv_scale = scale
            text, _ = _press()
            assert "scale ×" not in text and _uv(mesh) == fresh, text
    settings.uv_scale = 1.
    uv.keep_texel_density = False
    print("TEXEL_DENSITY_SWITCH quilts that differ only by the offset 1/1024:", len(cuts), cuts)


def _no_step_leaves_half_a_press():
    """An error, or an interrupt, at every line of the press leaves the map, the home and the mode as they were, and no
    map of its own. The mesh has grown, so the press without the error changes all of them."""
    import contextlib
    import io

    from cftuv import scaffold_uv_operator as uv

    old = {".cftuv_ref_" + "ab" * 12, ".cftuv_last_" + "ab" * 12, _home_of("Gone")}

    def litter(mesh):
        for name in sorted(old - set(mesh.attributes.keys())):
            mesh.attributes.new(name, "FLOAT_VECTOR", "CORNER")
        mesh.attributes.active_index = mesh.attributes.find("UVMap")

    def working():
        return _started()[0]

    def renamed():  # the new map finds the home left under its name
        mesh, _ = _started()
        mesh.uv_layers.active.name = "Bricks"
        return mesh

    def first():
        mesh = _house()
        mesh.uv_layers.new(name="UVMap")
        return mesh

    def press(stop, error):
        """Raise at the given line of _unwrap, or of what it calls once all is counted, and count these lines."""
        lines, armed = [], []

        def step(frame, event, _):
            if event == "return" and frame.f_code is uv._place_lines.__code__:
                armed.append(True)
            elif event == "return" and frame.f_code is uv._unwrap.__code__:
                armed.clear()
            elif event == "line" and (armed or frame.f_code is uv._unwrap.__code__):
                lines.append(f"{frame.f_code.co_name}:{frame.f_lineno}")
                if len(lines) == stop:
                    raise error
            return step

        sys.settrace(lambda frame, event, arg: step if frame.f_code.co_filename == uv.__file__ else None)
        try:
            with contextlib.redirect_stdout(io.StringIO()):
                assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=True) == {"FINISHED"}
        except RuntimeError as exc:
            assert stop and "STOPPED" in str(exc), exc
        else:
            assert stop is None, lines
        finally:
            sys.settrace(None)
        return lines

    for start in (working, renamed, first):
        mesh = start()
        litter(mesh)
        whole = _whole(mesh, old)
        lines = press(None, None)
        assert _whole(mesh, old)["props"] != whole["props"] and not old & set(mesh.attributes.keys())
        target = mesh.uv_layers.active.name
        if start is not first:
            assert _whole(mesh)["attrs"][_home_of(target)] != whole["attrs"][_home_of(target)]
        if start is working:
            assert _whole(mesh)["attrs"][target] != whole["attrs"][target]
        assert len(lines) > 60 and {line.partition(":")[0] for line in lines} >= {"_unwrap", "_drop_old_marks", "_show"}
        mesh = start()
        for stop in range(1, len(lines) + 1):
            litter(mesh)
            whole = _whole(mesh, old)
            press(stop, KeyboardInterrupt("STOPPED") if stop % 2 else ValueError("STOPPED"))
            assert _whole(mesh, old) == whole, (start.__name__, lines[stop - 1])
        # And inside: while Blender lays the islands out in Edit Mode, and while the answer is measured.
        for owner, name in ((sys.modules[uv.bridge._scaffold().stage.__module__], "_rescale_loose_charts"), (uv, "_quality_warnings")):
            for error in (KeyboardInterrupt("STOPPED"), ValueError("STOPPED")):
                with patch.object(owner, name, side_effect=error) as fault:
                    _press(refused="STOPPED")
                assert fault.called and _whole(mesh, old) == whole and bpy.context.mode == "OBJECT", (start.__name__, name)
        press(None, None)
        print(f"NO_HALF_PRESS_OK {start.__name__} {len(lines)} steps", flush=True)


def _undo_overlay():
    from cftuv import scaffold_overlay as overlay

    ctx = bpy.context
    if ctx.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    bpy.ops.mesh.primitive_cube_add()
    for edge in ctx.active_object.data.edges:
        edge.use_seam = True
    ctx.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    ctx.view_layer.update()
    bpy.ops.ed.undo_push(message="Visible")
    assert bpy.ops.hotspotuv.structure_overlay() == {"FINISHED"}
    for step in (1, 2):
        ctx.scene["test_overlay_step"] = step
        ctx.view_layer.update()
        assert overlay._active and ctx.view_layer.objects.active.hide_get()
        bpy.ops.ed.undo_push(message=str(step))
    for command, step in ((bpy.ops.ed.undo, 1), (bpy.ops.ed.undo, None), (bpy.ops.ed.redo, 1)):
        assert command() == {"FINISHED"}
        ctx.view_layer.update()
        assert ctx.scene.get("test_overlay_step") == step
        assert overlay._active is None and overlay._MASK not in ctx.view_layer
        assert ctx.active_object.select_get() and not ctx.active_object.hide_get()


# --------------------------------------------------------------------------- the switches of the filters

L_PLAN = ((0., 0.), (6., 0.), (6., 3.), (3., 3.), (3., 6.), (0., 6.))
# A court. The wall at its bottom comes first in the mesh, and an inner corner cuts it off the six others.
U_PLAN = ((6., 3.), (3., 3.), (3., 6.), (0., 6.), (0., 0.), (9., 0.), (9., 6.), (6., 6.))
SWITCHES = [(walls, corners) for walls in (True, False) for corners in (False, True)]
SWITCH_NAMES = ("walls_apart", "cut_inner_corners")


def _switch(walls=True, corners=False):
    settings = bpy.context.scene.hotspotuv_decal_mesh
    settings.walls_apart, settings.cut_inner_corners = walls, corners


def _room(plan=L_PLAN):
    """Five walls on an L-shaped plan, a floor and a roof, a seam on every edge. The wall that would close the plan is
    left out: the walls are no ring, so no cut of a ring can hide the one inner corner of two walls."""
    n = len(plan)
    points = [(x, y, z) for z in (0., 3.) for x, y in plan]
    faces = [(i, i + 1, n + i + 1, n + i) for i in range(n - 1)]
    faces += [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n))]
    mesh = bpy.data.meshes.new("room")
    mesh.from_pydata(points, [], faces)
    obj = bpy.data.objects.new("room", mesh)
    bpy.context.scene.collection.objects.link(obj)
    _only(obj)
    for edge in mesh.edges:
        edge.use_seam = True
    return mesh


def _sides(mesh):
    """The faces on each inner edge."""
    sides = {}
    for polygon in mesh.polygons:
        for edge in {mesh.loops[i].edge_index for i in polygon.loop_indices}:
            sides.setdefault(edge, []).append(polygon)
    return {edge: faces for edge, faces in sides.items() if len(faces) == 2}


def _joints(mesh):
    """The seams of a wall with the floor or the roof, and the inner corners of two walls: read off the normals and
    the places of the faces, never off the answer. A corner is inner where the other face lies in front of this one."""
    apart, inner = set(), set()
    for edge, (a, b) in _sides(mesh).items():
        flat = [abs(face.normal.z) > .5 for face in (a, b)]
        if flat[0] != flat[1]:
            apart.add(edge)
        elif not any(flat) and a.normal.dot(b.center - a.center) > 1e-6:
            inner.add(edge)
    return apart, inner


def _opened(mesh):
    """The inner edges where the UV of the two faces differ at an end: the map as it was written."""
    uv = mesh.uv_layers.active.uv
    ends = {}
    for polygon in mesh.polygons:
        ring = list(polygon.loop_indices)
        for k, loop in enumerate(ring):
            for i in (loop, ring[(k + 1) % len(ring)]):
                ends.setdefault((mesh.loops[loop].edge_index, mesh.loops[i].vertex_index), []).append(uv[i].vector.copy())
    return {edge for edge in _sides(mesh)
            if any((a - b).length > 1e-6 for v in mesh.edges[edge].vertices for a, b in [ends[edge, v]])}


def _quilts(mesh, opened):
    """The faces sewn together by the edges that are not open."""
    root = list(range(len(mesh.polygons)))

    def find(i):
        while root[i] != i:
            i = root[i]
        return i

    for edge, (a, b) in _sides(mesh).items():
        if edge not in opened:
            root[find(a.index)] = find(b.index)
    groups = {}
    for i in range(len(root)):
        groups.setdefault(find(i), set()).add(i)
    return {frozenset(group) for group in groups.values()}


def _graph_cuts(straighten):
    """The record of Inspect UV Graph: the pairs of its chains in state CUT, by their source edges."""
    from cftuv import scaffold_graph as graph

    data = graph.snapshot(bpy.context, straighten)
    chains = {n["id"]: n["attrs"]["source_edge_ids"] for n in data["nodes"] if n["kind"] == "pChain"}
    return {int(e[1:]) for edge in data["lattice"]["edges"] if edge["state"] == "CUT" for e in chains[edge["id"]]}


def _planned_cuts(straighten):
    """The route of the Structure Overlay: `_prepare` with the api of the inspection, the cuts of the plan."""
    from cftuv import envelope_wall_cut as bridge, scaffold_uv_operator as uv

    api, prepared, *_ = uv._prepare(bpy.context, straighten, inspection_api=bridge._scaffold(inspection=True, graph=True))
    return {int(e[1:]) for e in api.assemble_quilts(prepared).topology.uv_cut_source_edge_ids}


def _switches_cut_the_same_everywhere():
    """U, S, Inspect UV Graph and the plan of the overlay open one set of edges, for each of the four settings."""
    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    found = {}
    for walls, corners in SWITCHES:
        _switch(walls, corners)
        records = {}
        for straighten in (False, True):
            mesh = _room()
            _press(straighten)
            records["US"[straighten]] = _opened(mesh)
        _room()
        for straighten in (False, True):
            records["graph " + "US"[straighten]] = _graph_cuts(straighten)
            records["plan " + "US"[straighten]] = _planned_cuts(straighten)
        got = records["U"]
        assert all(record == got for record in records.values()), (walls, corners, records)
        found[walls, corners] = got
    mesh = _room()
    apart, inner = _joints(mesh)
    assert len(apart) == 10 and len(inner) == 1  # the five walls meet the floor and the roof; one inner corner
    quilts = {key: _quilts(mesh, got) for key, got in found.items()}
    # Walls apart: every seam of a wall with the floor or the roof is a cut, the joints of the walls are sewn.
    assert found[True, False] == apart and len(quilts[True, False]) == 3  # the walls, the floor, the roof
    assert found[True, True] == apart | inner and len(quilts[True, True]) == 4
    # Not apart: a wall is sewn to the floor or the roof, no joint of the walls is open without the corner.
    assert found[False, False] < apart and len(quilts[False, False]) < 3
    assert inner <= found[False, True] and found[False, True] - inner < apart
    assert len({frozenset(got) for got in found.values()}) == 4
    _switch()


def _map(mesh):
    return _uv(mesh), [row[:2] for row in _home(mesh)]


def _switch_back_gives_the_map_back():
    """A switch on, a press, the switch off, a press. No quilt was moved. Cut Inner Corners: the map that was before, to
    the bit. Walls Apart off sews the floor and the roof to the walls: the new floor and roof of the press that follows
    keep the corners they shared (G0 2.2, Place), so each is the old one, whole, in another place; the walls are bitwise."""
    from math import dist

    for straighten in (False, True):
        for change in ((True, True), (False, False), (False, True)):
            _switch()
            mesh = _room()
            _press(straighten)
            before = _map(mesh)
            _switch(*change)
            _press(straighten)
            assert _map(mesh) != before, (straighten, change)  # the setting is read
            _switch()
            _press(straighten)
            after = _map(mesh)
            if change == (True, True):
                assert after == before, (straighten, change)
                continue
            for quilt in _quilts(mesh, _opened(mesh)):
                loops = _loops(mesh, quilt)
                if len(quilt) == 5 and change == (False, False):  # the walls: sewn again as they were
                    assert [after[0][i] for i in loops] == [before[0][i] for i in loops], (straighten, change)
                    continue
                # the other quilts: the same sheet, laid by the corners it shared, so another place and turn
                spread = lambda uv: [dist(uv[i], uv[j]) for i in loops for j in loops]
                assert all(abs(x - y) < 1e-4 for x, y in zip(spread(after[0]), spread(before[0]))), (straighten, change)


def _ten_rounds_do_not_walk():
    """A switch, a press, the switch back, a press, ten times, and no quilt moved by hand: after the first round both maps
    are the same to the bit. A sewn quilt goes where its largest part lies: pushed off a smaller part at the cut, that
    part made a place of the gap, and the quilt went on by 1/1024 every round."""
    for plan in (L_PLAN, U_PLAN):
        for straighten in (False, True):
            for change in ((True, True), (False, False), (False, True)):
                _switch()
                mesh, rounds = _room(plan), []
                _press(straighten)
                before = _map(mesh)
                for _ in range(10):
                    for switches in (change, ()):
                        _switch(*switches)
                        _press(straighten)
                        rounds.append(_map(mesh))
                assert rounds == rounds[:2] * 10 and rounds[0] != rounds[1], (len(plan), straighten, change)
                assert change != (True, True) or rounds[1] == before, (len(plan), straighten)


def _hand(point):
    """A quarter turn, half the scale and another place, as `_by_hand`."""
    return 5. - point[1] / 2, 7. + point[0] / 2


def _loops(mesh, faces):
    return [i for f in sorted(faces) for i in mesh.polygons[f].loop_indices]


PLACE_CASES = (  # (settings before, settings after, the faces of the part moved by hand)
    ((True, False), (True, True), {0, 1, 2, 3, 4}),  # the walls, cut at their inner corner
    ((True, True), (True, False), {0, 1, 2}),  # the two parts sewn: the larger part moved
    ((True, True), (True, False), {3, 4}),  # the smaller part moved
    ((True, False), (False, False), {5}),  # the floor moved, then sewn to the walls: it shares less area
    ((True, False), (False, False), {0, 1, 2, 3, 4}),  # the walls moved, then sewn to the floor and the roof
    ((False, False), (True, False), {0, 1, 2, 3, 4, 5, 6}),  # the one quilt moved, then split in three
)


def _quilts_keep_their_place():
    """One quilt moved by hand, then a switch splits quilts or sews them: a new quilt takes the place of the old part it
    shares most mesh area with (G0 2.2). The rule is worked out here on the faces and the corners of the mesh. The new
    quilt is the answer of a press on a fresh room, set where its shared corners were in the old answer (home), then
    moved by the hand if that part was moved. A fresh cut opens by 1/1024; a quilt nobody cut stays to the bit."""
    for straighten in (False, True):
        for first, second, moved in PLACE_CASES:
            _switch(*first)
            mesh = _room()
            _press(straighten)
            home = [row[:2] for row in _home(mesh)]
            assert home == _uv(mesh)
            old_parts = _quilts(mesh, _opened(mesh))
            assert moved in old_parts
            for i in _loops(mesh, moved):
                mesh.uv_layers.active.uv[i].vector = _hand(home[i])
            laid = _uv(mesh)
            _switch(*second)
            _press(straighten)
            after = _uv(mesh)
            fresh = _room()
            _press(straighten)
            answer = _uv(fresh)
            new_parts = _quilts(mesh, _opened(mesh))
            assert new_parts == _quilts(fresh, _opened(fresh)) and new_parts != old_parts
            for new in new_parts:
                share = {part: sum(mesh.polygons[f].area for f in new & part) for part in old_parts}
                best = max(share, key=share.get)
                ranked = sorted(share.values())
                assert len(ranked) == 1 or ranked[-1] > ranked[-2], share  # no tie between two parts
                loops = _loops(mesh, new)
                if new in old_parts:
                    assert [after[i] for i in loops] == [laid[i] for i in loops], (first, second, sorted(new))
                    continue
                shared = _loops(mesh, new & best)
                shifts = {tuple(round(h - a, 4) for h, a in zip(home[i], answer[i])) for i in shared}
                assert len(shifts) == 1, shifts  # the shapes agree: one shift puts the answer where the corners were
                shift, = shifts
                for i in loops:
                    where = tuple(a + s for a, s in zip(answer[i], shift))
                    expected = _hand(where) if best == moved else where
                    assert max(abs(a - b) for a, b in zip(after[i], expected)) < 1 / 1024 + 2e-4, (
                        straighten, first, second, sorted(new), i, after[i], expected)
        _switch()
    _switch()


def _two_rooms():
    """Two cubes with a seam on every edge, as the fixture of the wall cut."""
    from mathutils import Matrix

    bm = bmesh.new()
    for x in (0, 5):
        bmesh.ops.create_cube(bm, size=2.0, matrix=Matrix.Translation((x, 0, 0)), calc_uvs=False)
    for edge in bm.edges:
        edge.seam = True
    mesh = bpy.data.meshes.new("Two rooms")
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("Rooms", mesh)
    bpy.context.scene.collection.objects.link(obj)
    _only(obj)
    return obj


def _cut_wall_at(obj, xy):
    """Move Wall UV Cut to the vertical edge at this place, then back to Object Mode."""
    from test_envelope_debug_bridge import _enter_edge_selection

    _enter_edge_selection(obj, [])
    bm = bmesh.from_edit_mesh(obj.data)
    edge, = (e for e in bm.edges if tuple(e.verts[0].co.xy) == xy and e.verts[0].co.z != e.verts[1].co.z)
    edge.select_set(True)
    bm.select_history.add(edge)
    bmesh.update_edit_mesh(obj.data, destructive=False)
    assert bpy.ops.hotspotuv.move_wall_cut(confirmed=True) == {"FINISHED"}
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}


def _the_wall_cut_has_its_own_options():
    """Move Wall UV Cut builds its own options: every setting of the switches gives the same map, to the bit. The map
    it cuts into was made with the defaults, so the one thing that differs between the runs is the switches."""
    bpy.context.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    maps = []
    for walls, corners in SWITCHES:
        _switch()
        obj = _two_rooms()
        _press()
        before = _uv(obj.data)
        _switch(walls, corners)
        _cut_wall_at(obj, (4., 1.))
        mesh = obj.data
        maps.append((_uv(mesh), _home(mesh), mesh[MODES].to_dict()))
        assert maps[-1][0] != before and len(before) == 48  # the cut changed the map
    assert all(each == maps[0] for each in maps), [i for i, each in enumerate(maps) if each != maps[0]]
    _switch()


def _a_switch_closes_the_overlay():
    """The overlay shows the seams of the old setting: a change closes it. With none open the change is no error."""
    from cftuv import scaffold_overlay as overlay

    ctx = bpy.context
    ctx.scene.hotspotuv_decal_mesh.uv_mapping_mode = "SCAFFOLD"
    _room()
    obj = ctx.active_object
    assert overlay._active is None
    for name in SWITCH_NAMES:
        settings = ctx.scene.hotspotuv_decal_mesh
        setattr(settings, name, getattr(settings, name))  # nothing open
        assert overlay._active is None
        assert bpy.ops.hotspotuv.structure_overlay() == {"FINISHED"}
        assert overlay._active and obj.hide_get()
        setattr(settings, name, not getattr(settings, name))
        assert overlay._active is None and overlay._MASK not in ctx.view_layer
        assert obj.select_get() and not obj.hide_get()
        setattr(settings, name, not getattr(settings, name))  # back to the default, nothing open
        assert overlay._active is None
    _switch()


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    cftuv.register()
    try:
        _run()
        _old_marks_are_taken_off()
        _folded_face_keeps_its_scale()
        _up_is_the_vertical_of_the_scene()
        _working_map()
        _texel_density_switch()
        _switches_cut_the_same_everywhere()
        _switch_back_gives_the_map_back()
        _ten_rounds_do_not_walk()
        _quilts_keep_their_place()
        _a_switch_closes_the_overlay()
        _the_wall_cut_has_its_own_options()
        _no_step_leaves_half_a_press()
        _undo_overlay()
    finally:
        cftuv.unregister()
    print("SCAFFOLD_PANEL_BLENDER_OK")
