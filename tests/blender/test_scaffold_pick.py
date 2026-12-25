"""Run in an empty background Blender. Pick: the ray, the events, the patches and the quilts, what is drawn and every way out."""

from contextlib import contextmanager, nullcontext
from dataclasses import replace
import importlib.util
from math import isclose
from pathlib import Path
import struct
import sys
from types import ModuleType, SimpleNamespace
from unittest.mock import MagicMock, patch

import bmesh
import bpy
from bpy_extras.view3d_utils import location_3d_to_region_2d
from mathutils import Euler, Matrix, Vector

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_scaffold_apart_word as word  # noqa: E402  (puts the repository on the path)
import cftuv  # noqa: E402
from cftuv import operators, scaffold_pick as sp  # noqa: E402

PICK = sp.HOTSPOTUV_OT_PickPatch
NAVIGATION = ("MIDDLEMOUSE", "WHEELUPMOUSE", "WHEELDOWNMOUSE", "WHEELINMOUSE", "WHEELOUTMOUSE", "TRACKPADPAN", "TRACKPADZOOM",
              "NDOF_MOTION", "NUMPAD_1", "NUMPAD_5", "NUMPAD_PERIOD", "NUMPAD_PLUS")
RUNS, SAID = [], []


class HOTSPOTUV_OT_PickAlone(bpy.types.Operator):
    """The operator itself. A background Blender has no events and calls no invoke, so it is called by execute."""
    bl_idname, bl_label, bl_options = "hotspotuv.pick_alone", "Pick Alone", PICK.bl_options
    invoke, modal, cancel, _leave = PICK.invoke, PICK.modal, PICK.cancel, PICK._leave

    def execute(self, context):
        RUNS.append(self)
        return self.invoke(context, None)


class Run:
    """The same functions on an object that keeps what they report."""
    invoke, modal, cancel, _leave = PICK.invoke, PICK.modal, PICK.cancel, PICK._leave

    def report(self, level, text):
        SAID.append((*level, text))


class HOTSPOTUV_OT_PickRun(bpy.types.Operator):
    bl_idname, bl_label, bl_options = "hotspotuv.pick_run", "Pick Run", PICK.bl_options

    def execute(self, context):
        RUNS.append(Run())
        manager = SimpleNamespace(modal_handler_add=lambda _run: context.window_manager.modal_handler_add(self))
        return RUNS[-1].invoke(SimpleNamespace(
            mode=context.mode, area=context.area, active_object=context.active_object, tool_settings=context.tool_settings,
            window_manager=manager), None)

    def modal(self, _context, _event):
        return {"CANCELLED"}


def viewport():
    window = bpy.context.window_manager.windows[0]
    area = next(a for a in window.screen.areas if a.type == "VIEW_3D")
    return window, area, next(r for r in area.regions if r.type == "WINDOW")


@contextmanager
def picking(obj, expected="RUNNING_MODAL"):
    """One run on the active object, in the viewport of the startup file."""
    window, area, region = viewport()
    bpy.context.view_layer.objects.active = obj
    with bpy.context.temp_override(window=window, area=area, region=region):
        SAID.clear()
        assert bpy.ops.hotspotuv.pick_run() == {expected}
        run = RUNS[-1]
        try:
            yield run
        finally:
            if run.pick is sp._active:
                sp.close()


def send(run, kind, at=(0, 0), value="PRESS", **keys):
    """One event at a point of the window."""
    event = dict(type=kind, value=value, mouse_x=at[0], mouse_y=at[1], shift=False, ctrl=False, alt=False)
    return run.modal(bpy.context, SimpleNamespace(**{**event, **keys}))


def over(obj, name):
    """The point of the window over the middle of a wall."""
    _, area, region = viewport()
    middle = obj.matrix_world @ Vector((2 * "abcde".index(name) + 1.1, 0, .8))
    at = location_3d_to_region_2d(region, area.spaces.active.region_3d, middle)
    assert 0 < at.x < region.width and 0 < at.y < region.height, (name, at)
    return at.x + region.x, at.y + region.y


def aside():
    """A point of the viewport beside every mesh, a point of its header and a point of another editor."""
    window, area, region = viewport()
    header = next(r for r in area.regions if r.type == "HEADER")
    other = next(a for a in window.screen.areas if a.type != "VIEW_3D")
    return ((region.x + region.width - 200, region.y + 10), (header.x + 5, header.y + 5), (other.x + 9, other.y + 9))


def row(groups=None):
    """Five walls in a row before the view of the startup file, nothing else in the scene."""
    if bpy.context.mode != "OBJECT":
        bpy.ops.object.mode_set(mode="OBJECT")
    for obj in list(bpy.data.objects):
        bpy.data.objects.remove(obj)
    obj = word.walls(groups)
    obj.location = -5, 0, 0
    word.activate(obj)
    bpy.context.view_layer.update()
    return obj


def edit(obj, kind="FACE", sync=True):
    word.activate(obj)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type=kind)
    bpy.ops.mesh.select_all(action="DESELECT")
    bpy.context.tool_settings.use_uv_select_sync = sync


def chosen(obj):
    """The walls whose faces are all selected. No wall is selected in part."""
    faces = {}
    for face in bmesh.from_edit_mesh(obj.data).faces:
        faces.setdefault(word.letter(face.calc_center_median()), set()).add(face.select)
    assert all(len(found) == 1 for found in faces.values()), faces
    return "".join(sorted(name for name, found in faces.items() if found == {True}))


def content(obj):
    """All of the mesh in Edit Mode: places, faces, seams, UVs and what is selected or hidden."""
    bm = bmesh.from_edit_mesh(obj.data)
    uv = bm.loops.layers.uv.active
    return (obj.mode, tuple(bpy.context.tool_settings.mesh_select_mode), [v.co[:] for v in bm.verts],
            [(e.seam, e.select, e.hide) for e in bm.edges],
            [([v.index for v in f.verts], f.select, f.hide, [c[uv].uv[:] for c in f.loops] if uv else ()) for f in bm.faces],
            [a.name for a in obj.data.attributes])


def groups(labels):
    found = {}
    for face, label in enumerate(labels):
        found.setdefault(label, set()).add(face)
    return set(map(frozenset, found.values()))


def pieces(mesh, level="patch"):
    bm = bmesh.new()
    bm.from_mesh(mesh)
    bm.faces.index_update()
    try:
        return groups(sp.patch_labels(bm, ()) if level == "patch" else sp.quilt_labels(bm, bm.loops.layers.uv.active))
    finally:
        bm.free()


# --------------------------------------------------------------------------- the ray


def view_of(obj, kind):
    """A view on the front of the mesh, with the matrices of a Blender camera: an independent projection gives the points."""
    region = SimpleNamespace(width=900, height=600)
    data = bpy.data.cameras.new("view")
    data.type, data.clip_start, data.clip_end = ("PERSP" if kind == "PERSP" else "ORTHO"), .05, 500.
    eye, target = obj.matrix_world @ Vector((1.2, -9, 1.9)), obj.matrix_world @ Vector((1.5, 0, 1))
    data.ortho_scale = 14.
    camera = bpy.data.objects.new("view", data)
    bpy.context.collection.objects.link(camera)
    window = camera.calc_matrix_camera(bpy.context.evaluated_depsgraph_get(), x=region.width, y=region.height)
    if kind == "USER_ORTHO":  # the view of the numeric pad clips as far behind the eye as before it
        window[2][2], window[2][3] = -1 / 1000, 0.
    view = (Matrix.Translation(eye) @ (target - eye).to_track_quat("-Z", "Y").to_matrix().to_4x4()).inverted()
    return region, SimpleNamespace(view_matrix=view, window_matrix=window, perspective_matrix=window @ view)


def two_walls():
    """A wall of 3 x 2 faces, the same wall two behind it, and none beside them."""
    points = [(x, y, z) for y in (0, 2) for x in range(4) for z in range(3)]
    faces = [(12 * wall + 3 * i + j, 12 * wall + 3 * i + j + 3, 12 * wall + 3 * i + j + 4, 12 * wall + 3 * i + j + 1)
             for wall in range(2) for i in range(3) for j in range(2)]
    mesh = bpy.data.meshes.new("two")
    mesh.from_pydata(points, [], faces)
    obj = bpy.data.objects.new("two", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def the_ray():
    row()
    place = Matrix.Translation((40, -30, 12)) @ Euler((.4, -.7, 2.1)).to_matrix().to_4x4()
    hits = 0
    for matrix in (Matrix(), place, place @ Matrix.Diagonal((.3, 1.5, 2.5, 1)), place @ Matrix.Diagonal((-2, .8, 1, 1))):
        for kind in ("PERSP", "ORTHO", "USER_ORTHO"):
            obj = two_walls()
            obj.matrix_world = matrix
            word.activate(obj)
            bpy.context.view_layer.update()
            region, view = view_of(obj, kind)
            word.activate(obj)
            points = [(i, Vector((i // 2 + dx, 0, i % 2 + dz))) for i in range(6) for dx in (.04, .5, .96) for dz in (.04, .96)]
            # Only a ray through the opening of a hidden face meets the wall behind; there it must be the point it meets.
            for hidden in (False, True):
                bpy.ops.object.mode_set(mode="EDIT")
                bm = bmesh.from_edit_mesh(obj.data)
                bm.faces.ensure_lookup_table()
                bm.faces[2].hide_set(hidden)
                bmesh.update_edit_mesh(obj.data)
                with picking(obj) as run:
                    for face, point in points:
                        at = location_3d_to_region_2d(region, view, matrix @ point)
                        found = run.pick.face_at(region, view, *at)
                        if not hidden or face != 2:
                            assert found == face, (kind, face, found)
                        else:
                            behind = matrix.inverted() @ view.view_matrix.inverted().translation
                            way = point - behind if kind == "PERSP" else (
                                (view.view_matrix @ matrix).to_3x3().inverted() @ Vector((0, 0, -1)))
                            meets = point + way * (2 / way.y)
                            want = 6 + 2 * int(meets.x) + int(meets.z) if 0 < meets.x < 3 and 0 < meets.z < 2 else None
                            assert found == want, (kind, point, found, want)
                            hits += found is not None
                    assert run.pick.face_at(region, view, 3, 3) is None  # the corner of the view, beside the walls
                bpy.ops.object.mode_set(mode="OBJECT")
            bpy.data.objects.remove(obj)
    assert hits > 30, hits


# --------------------------------------------------------------------------- the events


def the_events():
    obj = row()
    empty, header, editor = aside()
    edit(obj, "VERT", sync=False)
    bpy.ops.object.mode_set(mode="OBJECT")
    with picking(obj) as run:
        tools = bpy.context.tool_settings
        assert bpy.context.mode == "EDIT_MESH" and tuple(tools.mesh_select_mode) == (False, False, True) and tools.use_uv_select_sync
        assert SAID == [("INFO", "Pick turned on Edit Mode, face select, UV Sync Selection")]
        before = content(obj)
        assert send(run, "MOUSEMOVE", over(obj, "b"), "NOTHING") == {"PASS_THROUGH"} and run.pick.lit == ("patch", 1)
        assert content(obj) == before and chosen(obj) == ""  # the light selects nothing
        for name, shift, expected in (("b", False, "b"), ("d", True, "bd"), ("d", True, "bd"), ("a", False, "a"), ("c", True, "ac")):
            assert send(run, "LEFTMOUSE", over(obj, name), shift=shift) == {"RUNNING_MODAL"}
            assert send(run, "LEFTMOUSE", over(obj, name), "RELEASE") == {"RUNNING_MODAL"} and chosen(obj) == expected
        for shift in (False, True):
            assert send(run, "LEFTMOUSE", empty, shift=shift) == {"RUNNING_MODAL"} and chosen(obj) == "ac"
        assert run.pick.lit is None

        before = content(obj)
        for kind in ("G", "X", "E", "R", "S", "U", "H", "A", "DEL", "TAB", "RET", "SPACE", "ONE", "F3", "BUTTON4MOUSE"):
            for keys in ({}, dict(ctrl=True), dict(alt=True), dict(shift=True)):
                assert send(run, kind, over(obj, "b"), **keys) == {"RUNNING_MODAL"}, kind
        assert send(run, "Z", over(obj, "b"), ctrl=True) == {"RUNNING_MODAL"}
        for kind in ("NUMPAD_PLUS", "NUMPAD_MINUS", "NUMPAD_0"):  # more, less, another camera
            assert send(run, kind, over(obj, "b"), ctrl=True) == {"RUNNING_MODAL"}, kind
        for kind in NAVIGATION:
            assert send(run, kind, over(obj, "b")) == {"PASS_THROUGH"}, kind
        assert send(run, "NUMPAD_1", over(obj, "b"), ctrl=True) == {"PASS_THROUGH"}
        assert content(obj) == before and chosen(obj) == "ac" and run.pick is sp._active

        inputs = bpy.context.preferences.inputs
        inputs.use_mouse_emulate_3_button = True
        assert send(run, "LEFTMOUSE", over(obj, "e"), alt=True) == {"PASS_THROUGH"} and chosen(obj) == "ac"
        inputs.use_mouse_emulate_3_button = False
        assert send(run, "LEFTMOUSE", over(obj, "e"), alt=True) == {"RUNNING_MODAL"} and chosen(obj) == "e"

        # Outside the view: the cursor lights nothing but goes on, so does the wheel; a click ends the mode and goes on.
        for outside in (header, editor):
            send(run, "MOUSEMOVE", over(obj, "b"), "NOTHING")
            assert run.pick.lit and send(run, "MOUSEMOVE", outside, "NOTHING") == {"PASS_THROUGH"} and run.pick.lit is None
            assert send(run, "WHEELUPMOUSE", outside) == {"PASS_THROUGH"} and run.pick is sp._active
        assert send(run, "LEFTMOUSE", header) == {"FINISHED", "PASS_THROUGH"} and sp._active is None and chosen(obj) == "e"

    for kind, at, expected in (("ESC", over(obj, "b"), set()), ("RIGHTMOUSE", over(obj, "b"), set()),
                               ("LEFTMOUSE", editor, {"PASS_THROUGH"}), ("RIGHTMOUSE", header, {"PASS_THROUGH"})):
        for click in (False, True):  # a run that changed nothing leaves no undo step
            with picking(obj) as run:
                assert not SAID
                if click:
                    send(run, "LEFTMOUSE", over(obj, "c"))
                assert send(run, kind, at, "RELEASE") == {"RUNNING_MODAL"} and run.pick is sp._active
                assert send(run, kind, at) == {"FINISHED" if click else "CANCELLED"} | expected and sp._active is None
        assert chosen(obj) == "c" and bpy.context.mode == "EDIT_MESH"


def the_regions():
    """Four views in one viewport, a side panel over one of them, and the edges of a region."""
    def region(kind, x, y, width=100, height=80):
        return SimpleNamespace(type=kind, x=x, y=y, width=width, height=height)

    panel, views = region("UI", 170, 0, 30, 160), [region("WINDOW", x, y) for x in (0, 100) for y in (0, 80)]
    space = SimpleNamespace(region_quadviews=["a", "b", "c", "d"], region_3d="d")
    for regions, quad in (([panel, *views], True), ([panel, views[2]], False)):
        area = SimpleNamespace(regions=regions, spaces=SimpleNamespace(active=space))
        for x, y, number in ((0, 0, 0), (99, 79, 0), (5, 80, 1), (100, 79, 2), (169, 80, 3), (170, 80, None), (5, 160, None), (-1, 5, None)):
            found = sp._under(area, SimpleNamespace(mouse_x=x, mouse_y=y))
            if quad and number is not None:
                assert found == (views[number], "abcd"[number]), (x, y, found)
            else:
                assert found == ((views[2], "d") if number == 2 else (None, None)), (x, y, found)


def one_undo():
    """The step that Blender pushes for a finished operator with UNDO is pushed here by hand."""
    assert PICK.bl_options == {"UNDO"}
    for mode in ("EDIT", "OBJECT"):
        obj = row()
        name = obj.name
        edit(obj)
        with picking(obj) as run:
            send(run, "LEFTMOUSE", over(obj, "c"))
        bpy.ops.object.mode_set(mode=mode)
        bpy.ops.ed.undo_push(message="Before")
        with picking(obj) as run:
            for wall, shift in (("a", False), ("b", True), ("d", False), ("e", True)):
                send(run, "LEFTMOUSE", over(obj, wall), shift=shift)
            assert send(run, "ESC", over(obj, "a")) == {"FINISHED"} and chosen(obj) == "de"
        bpy.ops.ed.undo_push(message="Pick Patch")
        assert bpy.ops.ed.undo() == {"FINISHED"}
        obj = bpy.data.objects[name]
        assert obj.mode == mode
        if mode == "OBJECT":
            bpy.ops.object.mode_set(mode="EDIT")
        assert chosen(obj) == "c"


def the_keys_of_blender():
    """In the default keymap what goes on to Blender turns the view: no key of it edits, selects or moves a camera."""
    path = Path(bpy.utils.resource_path("LOCAL")) / "scripts/presets/keyconfig/keymap_data/blender_default.py"
    spec = importlib.util.spec_from_file_location("blender_default", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    inputs, went, held = bpy.context.preferences.inputs, set(), set()
    for name, _, keys in module.generate_keymaps(module.Params()):
        if name in {"Window", "Screen", "Frames", "3D View", "3D View Generic", "Mesh", "Object Non-modal"}:
            for command, event, _ in keys["items"]:
                pressed = SimpleNamespace(type=event["type"], ctrl=event.get("ctrl", False), alt=event.get("alt", False))
                (went if sp._navigates(pressed, inputs) else held).add((command, event["type"]))
    view = {"rotate", "move", "zoom", "dolly", "view_axis", "view_orbit", "view_pan", "view_roll", "view_selected", "view_camera",
            "view_persportho", "view_center_pick", "localview", "localview_remove_from", "ndof_orbit_zoom", "ndof_orbit",
            "ndof_pan", "ndof_all", "view_all"}
    away = {command for command, _ in went if command not in {f"view3d.{name}" for name in view}}
    # The frame, the enter key of the file browser and the settings of the 3D mouse.
    assert away <= {"screen.frame_offset", "file.execute", "wm.call_panel", "wm.call_menu", "wm.context_scale_float"}, away
    assert {command for command, _ in went} >= {f"view3d.{name}" for name in ("rotate", "move", "zoom", "view_axis", "view_orbit")}
    assert {command for command, _ in held} >= {"mesh.select_more", "mesh.select_less", "view3d.object_as_camera",
                                                "view3d.camera_to_view", "transform.translate", "ed.undo"}


# --------------------------------------------------------------------------- patches and quilts


def the_patches():
    five = {frozenset(range(12 * i, 12 * i + 12)) for i in range(5)}
    obj = row()
    assert pieces(obj.data) == five
    for edge in obj.data.edges:  # the seam between b and c
        edge.use_seam &= obj.data.vertices[edge.vertices[0]].co.x != 4
    assert pieces(obj.data) == {frozenset(range(12)), frozenset(range(12, 36)), frozenset(range(36, 48)), frozenset(range(48, 60))}

    mesh = bpy.data.meshes.new("three")  # two faces and a third on their edge; two islands without a seam
    mesh.from_pydata([(0, 0, 0), (0, 1, 0), (1, 0, 0), (1, 1, 0), (-1, 0, 0), (-1, 1, 0), (0, 0, 1), (0, 1, 1),
                      (5, 0, 0), (6, 0, 0), (6, 1, 0), (5, 1, 0), (7, 0, 0), (7, 1, 0)], [],
                     [(0, 2, 3, 1), (4, 0, 1, 5), (0, 1, 7, 6), (8, 9, 10, 11), (9, 12, 13, 10)])
    assert pieces(mesh) == {frozenset({0}), frozenset({1}), frozenset({2}), frozenset({3, 4})}

    bpy.ops.mesh.primitive_cube_add()
    cube = bpy.context.active_object.data
    cube.edges[0].use_seam = True  # a seam that separates nothing
    assert pieces(cube) == {frozenset(range(6))}

    # A hidden face joins what lies on both sides of it, and is never selected.
    edit(obj)
    bm = bmesh.from_edit_mesh(obj.data)
    bm.faces.ensure_lookup_table()
    for i in range(3, 6):
        bm.faces[i].hide_set(True)
    bmesh.update_edit_mesh(obj.data)
    with picking(obj) as run:
        send(run, "LEFTMOUSE", over(obj, "a"))
        faces = bmesh.from_edit_mesh(obj.data).faces
        assert [f.index for f in faces if f.select] == [0, 1, 2, *range(6, 12)] and [f.index for f in faces if f.hide] == [3, 4, 5]
        screen = Screen(Matrix())
        screen.draw(run.pick)
        assert len(screen.built[0]) == 9 * 6

    # An empty mesh lights nothing.
    obj = row()
    obj.data = bpy.data.meshes.new("empty")
    with picking(obj) as run:
        assert send(run, "LEFTMOUSE", aside()[0]) == {"RUNNING_MODAL"} and run.pick is sp._active


def the_bevels():
    """A bevel without a seam is a patch for the cursor, each strip and each junction, whether Unwrap cuts it or not. A seam
    of the artist ends a strip. The bevels are read once, on entry, also with a role on a wall: it is no such bevel, and Unwrap
    does not use it. Where the roles are of an older mesh, the seams answer."""
    row()
    mesh, roles = word.partial._bevelled_corners()
    obj, found = bpy.data.objects["bevelled"], roles.split.topology
    walls = [{p.index} for p in mesh.polygons if p.index not in roles.split.strip | roles.split.node]
    assert (len(found.chains), len(found.junctions), len(walls)) == (6, 2, 6)
    read = patch.object(word.bevel_native, "whole_mesh_roles", return_value=roles)
    edit(obj)
    with read as asked, picking(obj) as run:
        assert groups(run.pick.labels["patch"]) == set(map(frozenset, (*found.chains, *found.junctions, *walls)))
        for piece in (found.chains[0], found.junctions[1], found.chains[5]):
            run.pick.light(min(piece))
            run.pick.select(False)
            assert {f.index for f in bmesh.from_edit_mesh(mesh).faces if f.select} == piece
        asked.assert_called_once_with(obj)
    bpy.ops.object.mode_set(mode="OBJECT")
    a, b = sorted(found.chains[0])
    between, = {*mesh.polygons[a].edge_keys} & {*mesh.polygons[b].edge_keys}
    mesh.edges[mesh.edge_keys.index(between)].use_seam = True
    edit(obj)
    strange = replace(roles, overrides={min(walls[0]): 1})
    for read in (read, patch.object(word.bevel_native, "whole_mesh_roles", return_value=strange)):
        with read, picking(obj) as run:
            assert groups(run.pick.labels["patch"]) >= {frozenset((a,)), frozenset((b,)), found.chains[1]}
    stale = patch.object(word.bevel_native, "whole_mesh_roles", side_effect=ValueError("BEVEL_ROLE_STALE"))
    with stale, picking(obj) as run:
        assert len(groups(run.pick.labels["patch"])) == 2
    bpy.ops.object.mode_set(mode="OBJECT")


def next_float32(x):
    return struct.unpack("f", struct.pack("i", struct.unpack("i", struct.pack("f", x))[0] + 1))[0]


def the_quilts():
    for straighten in (False, True):
        for groups_, expected in ((None, "abcde"), ({"b": 1}, "a b cde")):
            obj = row(groups_)
            solved = word.press(obj, straighten)["quilts"]
            found = pieces(obj.data, "quilt")
            assert found == solved and word.spelled(obj, found) == expected and len(pieces(obj.data)) == 5

            # One wall moved in the map is a quilt by itself; the seams did not change. One float32 step is enough.
            uv = obj.data.uv_layers.active.uv
            old = [tuple(item.vector) for item in uv]
            for move in (lambda u: u + .25, next_float32):
                for face in obj.data.polygons:
                    for i in face.loop_indices if word.letter(face.center) == "d" else ():
                        uv[i].vector = move(old[i][0]), old[i][1]
                found = pieces(obj.data, "quilt")
                assert word.spelled(obj, found) == expected.replace("cde", "c d e"), word.spelled(obj, found)
                assert len(pieces(obj.data)) == 5
                for i, value in enumerate(old):
                    uv[i].vector = value
            assert pieces(obj.data, "quilt") == solved

            # A face turned over reads the edge the other way round.
            bm = bmesh.new()
            bm.from_mesh(obj.data)
            bmesh.ops.reverse_faces(bm, faces=[f for f in bm.faces if f.index % 2])
            bm.faces.index_update()
            assert groups(sp.quilt_labels(bm, bm.loops.layers.uv.active)) == solved
            bm.free()

    # Two faces that meet in the map at one end of their edge only are two quilts.
    mesh = bpy.data.meshes.new("hinge")
    mesh.from_pydata([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (2, 0, 0), (2, 1, 0)], [], [(0, 1, 2, 3), (1, 4, 5, 2)])
    mesh.uv_layers.new(name="hinge")
    for gap, count in ((0., 1), (.5, 2)):
        for i, place in enumerate(((0, 0), (1, 0), (1, 1), (0, 1), (1, 0), (2, 0), (2, 1), (1 + gap, 1))):
            mesh.uv_layers.active.uv[i].vector = place
        assert len(pieces(mesh, "quilt")) == count and len(pieces(mesh)) == 1

    # The level in the mode: b apart, c, d and e together.
    with picking(obj) as run:
        send(run, "LEFTMOUSE", over(obj, "d"))
        assert chosen(obj) == "d"
        assert send(run, "TAB", over(obj, "d")) == {"RUNNING_MODAL"} and run.pick.level == "quilt" and obj.mode == "EDIT"
        assert chosen(obj) == "d" and run.pick.lit[0] == "quilt"  # another light, the same selection
        for name, shift, expected in (("d", False, "cde"), ("a", True, "acde"), ("b", False, "b")):
            send(run, "LEFTMOUSE", over(obj, name), shift=shift)
            assert chosen(obj) == expected
        send(run, "TAB", over(obj, "d"))
        send(run, "LEFTMOUSE", over(obj, "d"))
        assert run.pick.level == "patch" and chosen(obj) == "d"
        assert not [text for level, text in SAID if level != "INFO"]

    obj = row()  # no map, no quilts
    with picking(obj) as run:
        assert send(run, "TAB", over(obj, "d")) == {"RUNNING_MODAL"} and run.pick.level == "patch" and obj.mode == "EDIT"
        assert SAID[-1] == ("WARNING", "No active UV map: there are no quilts to pick")
        send(run, "LEFTMOUSE", over(obj, "d"))
        assert chosen(obj) == "d"


def pick_and_detach():
    """The two tools in a row: a click, the button of the panel, the mode again on the quilt that came out."""
    obj = row()
    word.press(obj)
    for name, attach, level, expected in (("c", False, "patch", "ab c de"), ("c", True, "quilt", "abcde")):
        with picking(obj) as run:
            if level == "quilt":
                send(run, "TAB", over(obj, name))
            send(run, "LEFTMOUSE", over(obj, name))
            assert chosen(obj) == name
            assert send(run, "LEFTMOUSE", aside()[1]) == {"FINISHED", "PASS_THROUGH"} and sp._active is None
        assert bpy.ops.hotspotuv.apart_patch(attach=attach) == {"FINISHED"} and chosen(obj) == name
        bpy.ops.object.mode_set(mode="OBJECT")
        assert word.spelled(obj, pieces(obj.data, "quilt")) == expected


def several_objects():
    """The click replaces the selection of every object of this Edit Mode; the ray sees the active one."""
    first = row()
    second = word.walls(y=-3.)
    word.activate(first, second)
    bpy.ops.object.mode_set(mode="EDIT")
    for shift, expected in ((True, True), (False, False)):
        bpy.ops.mesh.select_all(action="SELECT")
        with picking(first) as run:
            send(run, "LEFTMOUSE", over(first, "b"), shift=shift)
        assert all(f.select == expected for f in bmesh.from_edit_mesh(second.data).faces)
        assert chosen(first) == ("abcde" if shift else "b")


def edited_elsewhere():
    """Another window edits the mesh while the mode runs: a click selects what lies under the cursor, not the old number."""
    for delete, quilt in ((True, "bcde"), (False, "abcde")):
        obj = row()
        word.press(obj)
        edit(obj)
        with picking(obj) as run:
            first, screen = run.pick.tree, Screen(Matrix())
            send(run, "MOUSEMOVE", over(obj, "d"), "NOTHING")
            screen.draw(run.pick)
            bm = bmesh.from_edit_mesh(obj.data)
            faces = [f for f in bm.faces if word.letter(f.calc_center_median()) == "a"]
            if delete:
                bmesh.ops.delete(bm, geom=faces, context="FACES")
            else:
                bmesh.ops.subdivide_edges(bm, edges=[*{e for f in faces for e in f.edges}], cuts=1, use_grid_fill=True)
            bmesh.update_edit_mesh(obj.data)
            for level in ("patch", "quilt"):
                for name in "edb":  # without a, e has the number that d had
                    assert send(run, "LEFTMOUSE", over(obj, name)) == {"RUNNING_MODAL"}
                    assert chosen(obj) == (name if level == "patch" else quilt)
                    screen.draw(run.pick)
                    middles = {word.letter(sum(map(Vector, t), Vector()) / 3) for t in zip(*[iter(screen.built[-1])] * 3)}
                    assert middles == {*(name if level == "patch" else quilt)}
                send(run, "TAB", over(obj, "d"))
            second = run.pick.tree
            send(run, "MOUSEMOVE", over(obj, "c"), "NOTHING")
            assert first is not second is run.pick.tree  # read again once, not at every move


# --------------------------------------------------------------------------- what is drawn


class Screen:
    """What a draw callback calls of the gpu module, which a background Blender does not have."""

    def __init__(self, projection):
        self.now = dict(depth_test="ALWAYS", depth_mask=True, blend="ADDITIVE")
        self.before, self.built, self.drawn, self.matrices, self.projections = dict(self.now), [], [], [], []
        gpu, batches = ModuleType("gpu"), ModuleType("gpu_extras.batch")
        gpu.state = SimpleNamespace(**{f"{key}_get": lambda key=key: self.now[key] for key in self.now},
                                    **{f"{key}_set": lambda value, key=key: self.now.update({key: value}) for key in self.now})
        gpu.matrix = SimpleNamespace(get_projection_matrix=projection.copy, push_pop=nullcontext, push_pop_projection=nullcontext,
                                     multiply_matrix=self.matrices.append, load_projection_matrix=self.projections.append)
        gpu.shader = SimpleNamespace(from_builtin=lambda name: MagicMock())
        batches.batch_for_shader = lambda *args: self.build(*args)
        self.modules = patch.dict(sys.modules, {"gpu": gpu, "gpu_extras.batch": batches})

    def build(self, _shader, kind, content):
        assert kind == "TRIS"
        self.built.append(content["pos"])
        return SimpleNamespace(draw=lambda _shader: self.drawn.append((content["pos"], dict(self.now))))

    def draw(self, pick):
        with self.modules:
            pick.draw()
        assert self.now == self.before


def the_drawing():
    obj = row()
    word.press(obj)
    obj.matrix_world = Matrix.Translation((-4, 1, .5)) @ Euler((.1, .05, .2)).to_matrix().to_4x4() @ Matrix.Diagonal((.8, 1, 1.4, 1))
    bpy.context.view_layer.update()
    with picking(obj) as run:
        pick, screen = run.pick, Screen(Matrix())
        screen.draw(pick)
        assert not screen.drawn  # nothing under the cursor yet
        x, y = over(obj, "b")
        for step in range(20):
            send(run, "MOUSEMOVE", (x + step % 5, y + step // 5), "NOTHING")
            screen.draw(pick)
        assert len(screen.drawn) == 20 and len(screen.built) == 1
        # The triangles of the wall in its own space, and the matrix that takes them to the world.
        points = [Vector(p) for p in screen.built[0]]
        assert len(points) == 12 * 2 * 3 and all(2 <= p.x <= 4 and p.y == 0 for p in points)
        area = sum((b - a).cross(c - a).length / 2 for a, b, c in zip(*[iter(points)] * 3))
        assert isclose(area, 3, abs_tol=1e-5) and screen.matrices == [obj.matrix_world] * 20
        assert screen.drawn[0][1] == dict(depth_test="LESS_EQUAL", depth_mask=False, blend="ALPHA")
        for name, built in (("c", 2), ("c", 2), ("b", 3)):
            send(run, "MOUSEMOVE", over(obj, name), "NOTHING")
            screen.draw(pick)
            assert len(screen.built) == built
        send(run, "TAB", over(obj, "b"))
        send(run, "LEFTMOUSE", over(obj, "b"))
        screen.draw(pick)
        assert len(screen.built) == 4 and len(screen.built[3]) == 5 * len(points)
        count = len(screen.drawn)
        window, _, _ = viewport()
        with bpy.context.temp_override(area=next(a for a in window.screen.areas if a.type != "VIEW_3D")):
            screen.draw(pick)  # another viewport has no cursor
        send(run, "MOUSEMOVE", aside()[0], "NOTHING")
        screen.draw(pick)
        assert len(screen.drawn) == count

        # Nearer to the eye than the surface, and at the same place of the screen.
        send(run, "MOUSEMOVE", over(obj, "b"), "NOTHING")
        for kind in ("PERSP", "ORTHO", "USER_ORTHO"):
            _, view = view_of(obj, kind)
            screen = Screen(view.window_matrix)
            screen.draw(pick)
            for distance in (3., 30.):
                at = Vector((.7, .4, -distance, 1))
                old, new = view.window_matrix @ at, screen.projections[0] @ at
                assert new.w == old.w and new.xy == old.xy and new.z < old.z, kind
                ahead = view.window_matrix @ Vector((.7, .4, -distance * .97, 1))
                assert new.z / new.w > ahead.z / ahead.w, kind  # and not through what stands before it


# --------------------------------------------------------------------------- the ways out


def ended(handle):
    assert sp._active is None
    for hooks, watcher in sp._watchers():
        assert watcher not in hooks
    try:
        bpy.types.SpaceView3D.draw_handler_remove(handle, "WINDOW")
    except ValueError:
        return True  # Blender knows no such handler any more
    return False


def the_ways_out():
    def failing(*_args):
        raise RuntimeError("TEST")

    obj = row()
    with picking(obj) as run:  # the check itself: a handler that is still there
        handle = run.pick.handle
        assert all(watcher in hooks for hooks, watcher in sp._watchers())
        sp._active = None
        for hooks, watcher in sp._watchers():
            hooks.remove(watcher)
        assert not ended(handle) and ended(handle)

    def in_the_drawing(run):
        send(run, "MOUSEMOVE", over(obj, "b"), "NOTHING")
        screen = Screen(Matrix())
        screen.build = failing
        screen.draw(run.pick)
        screen.draw(run.pick)
        assert run.pick is sp._active
        assert send(run, "MOUSEMOVE", over(obj, "b"), "NOTHING") == {"CANCELLED", "PASS_THROUGH"}
        assert SAID[-1] == ("ERROR", "Pick failed: RuntimeError: TEST")

    def in_the_ray(run):
        with patch.object(sp._Pick, "face_at", failing):
            assert send(run, "MOUSEMOVE", over(obj, "b"), "NOTHING") == {"CANCELLED"}
        assert SAID[-1] == ("ERROR", "Pick failed: TEST")

    def another_mode(_run):
        bpy.ops.object.mode_set(mode="OBJECT")
        bpy.context.view_layer.update()

    def another_object(_run):
        assert other.mode == obj.mode == "EDIT"
        bpy.context.view_layer.objects.active = other
        bpy.context.view_layer.update()

    def a_step(command, count):  # in one Edit Mode: the object stays, its faces do not
        assert len(bmesh.from_edit_mesh(obj.data).faces) == 300 - count and command() == {"FINISHED"}
        assert bpy.context.active_object == obj and len(bmesh.from_edit_mesh(obj.data).faces) == count

    def a_step_back(_run):
        a_step(bpy.ops.ed.undo, 60)

    def a_step_on(_run):
        a_step(bpy.ops.ed.redo, 240)

    def no_object(_run):
        bpy.data.objects.remove(obj)
        bpy.context.view_layer.update()

    def no_addon(_run):
        cftuv.unregister()
        cftuv.register()

    for way in (lambda run: send(run, "ESC"), lambda run: send(run, "RIGHTMOUSE", over(obj, "a")),
                lambda run: send(run, "LEFTMOUSE", (-9, -9)), lambda run: run.cancel(bpy.context), in_the_drawing, in_the_ray,
                another_mode, another_object, no_object, no_addon, a_step_back, a_step_on):
        obj = row()
        other = word.walls(y=-3.)
        word.activate(obj, other)
        bpy.ops.object.mode_set(mode="EDIT")
        bpy.ops.ed.undo_push(message="Row")
        bpy.ops.mesh.select_all(action="SELECT")
        bpy.ops.mesh.subdivide()
        bpy.ops.ed.undo_push(message="More faces")
        if way is a_step_on:
            bpy.ops.ed.undo()
        with picking(obj) as run:
            handle = run.pick.handle
            way(run)
            assert ended(handle), way
            assert send(run, "MOUSEMOVE", value="NOTHING") <= {"FINISHED", "CANCELLED", "PASS_THROUGH"}

    obj = row()
    with picking(obj) as run:  # a second run ends the first, and the first does not end the second
        first, handle = run, run.pick.handle
        with picking(obj) as second:
            assert send(first, "MOUSEMOVE", value="NOTHING") >= {"PASS_THROUGH"} and sp._active is second.pick
            assert send(second, "ESC") == {"CANCELLED"} and ended(handle)

    with patch.object(sp, "BVHTree", None):  # nothing is left of a run that could not begin
        obj = row()
        with picking(obj, "FINISHED"):
            assert sp._active is None and SAID[-1][0] == "ERROR"

    for load in (lambda: bpy.ops.wm.read_homefile(use_factory_startup=True), lambda: bpy.ops.wm.read_factory_settings(use_empty=True)):
        if bpy.context.mode != "OBJECT":
            bpy.ops.object.mode_set(mode="OBJECT")
        bpy.ops.mesh.primitive_cube_add()
        window, area, region = viewport()
        with bpy.context.temp_override(window=window, area=area, region=region):
            assert bpy.ops.hotspotuv.pick_alone() == {"RUNNING_MODAL"}
            lit, cube = RUNS[-1], bpy.context.active_object
            at = location_3d_to_region_2d(region, area.spaces.active.region_3d, (0, 0, 1))
            assert send(lit, "LEFTMOUSE", (at.x + region.x, at.y + region.y)) == {"RUNNING_MODAL"} and lit.changes[-1] == "selection"
            assert all(face.select for face in bmesh.from_edit_mesh(cube.data).faces)
        handle = sp._active.handle
        load()
        assert ended(handle)


def the_panel():
    obj = row()
    settings = bpy.context.scene.hotspotuv_decal_mesh
    seen = {}
    for mode in ("OBJECT", "EDIT"):
        bpy.ops.object.mode_set(mode=mode)
        for kind in ("SCAFFOLD", "LEGACY"):
            settings.uv_mapping_mode = kind
            ui = MagicMock()
            ui.column.return_value = ui.row.return_value = ui.split.return_value = ui.box.return_value = ui
            operators.HOTSPOTUV_PT_Panel.draw(SimpleNamespace(layout=ui), bpy.context)
            seen[mode, kind] = [call.args[0] for call in ui.operator.call_args_list]
    for (_, kind), shown in seen.items():
        assert (PICK.bl_idname in shown) == (kind == "SCAFFOLD")
        if kind == "SCAFFOLD":  # right after the two buttons of Unwrap
            assert shown[shown.index(PICK.bl_idname) - 2:][:2] == ["hotspotuv.unwrap_scaffold"] * 2
    assert bpy.ops.hotspotuv.pick_patch.get_rna_type()
    window, area, region = viewport()
    other = next(a for a in window.screen.areas if a.type != "VIEW_3D")
    for place, expected in ((area, True), (other, False)):
        with bpy.context.temp_override(window=window, area=place, region=place.regions[0]):
            assert PICK.poll(bpy.context) == expected
    said = []
    for level in ("patch", "quilt"):
        sp._Pick.header(SimpleNamespace(level=level, area=SimpleNamespace(header_text_set=said.append)))
        assert said[-1].startswith(f"Pick {level}") and all(key in said[-1] for key in ("LMB", "Shift+LMB", "Tab", "Esc", "RMB"))


def run():
    assert bpy.app.background
    cftuv.register()
    bpy.utils.register_class(HOTSPOTUV_OT_PickAlone)
    bpy.utils.register_class(HOTSPOTUV_OT_PickRun)
    the_ray()
    the_events()
    the_regions()
    edited_elsewhere()
    one_undo()
    the_keys_of_blender()
    the_patches()
    the_bevels()
    the_quilts()
    pick_and_detach()
    several_objects()
    the_drawing()
    the_panel()
    the_ways_out()  # last: it loads files
    print("SCAFFOLD_PICK_OK")


if __name__ == "__main__":
    run()
