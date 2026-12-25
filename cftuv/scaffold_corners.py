"""Select Corners: select the edges where two patches meet at a seam in an outer or an inner corner, or the faces of the
bevel that stands there instead. Select Faces: the faces that look one way, the reveals of the openings, or the patches like
the selected ones. Select Borders: the edges with one face at the top, the bottom or the sides of a surface (G0 DD-59).

Only the selection and the select mode change. The core answers for the whole mesh, this file picks what was asked and names the rest.
"""

from collections import Counter
from dataclasses import replace
from functools import partial
from types import SimpleNamespace

import bmesh
import bpy

from . import envelope_wall_cut as bridge
from .scaffold_bevel import RoleReview, UVTrace
from .scaffold_uv_operator import _relations, with_bevel_roles

_FOLDS = {"OUTER": "CONVEX", "INNER": "CONCAVE"}
_LEANS = {"VERTICAL": "STRAIGHT", "HORIZONTAL": "RIGHT"}
_FACES = {("STRAIGHT", True): "UP", ("STRAIGHT", False): "DOWN", ("RIGHT", None): "VERTICAL",
          ("OTHER", True): "SLOPE_UP", ("OTHER", False): "SLOPE_DOWN", (None, None): "not measured"}
_BORDERS = {("RIGHT", True): "TOP", ("RIGHT", False): "BOTTOM", ("STRAIGHT", None): "VERTICAL",
            ("OTHER", None): "inclined", ("RIGHT", None): "of level faces", (None, None): "not measured"}


def _read_source(api, obj):
    """The whole mesh, hidden faces too, and how it stands in the scene."""
    to_scene = obj.matrix_world.to_3x3()
    if not to_scene.determinant():
        raise ValueError("SCAFFOLD_UV_INVALID_TRANSFORM zero scale: the object has no vertical")
    source = api.read(SimpleNamespace(object=obj), include_face_strength=False)
    # In Edit Mode the reader takes the selected faces alone.
    return replace(source, selected_face_ids=tuple(source.faces)), to_scene


def _read_mesh(api, obj):
    """What the core is asked about, the mesh, its scene and its bevels; the faces of every bevel that is found; the notes.

    The bevels are read as Unwrap reads them, before it asks what can be sewn. Where a bevel is refused, the seams of the
    user answer.
    """
    source, to_scene = _read_source(api, obj)
    owner, trace, notes = SimpleNamespace(active_object=obj), UVTrace({}), []

    def read(roles, _inferred, warnings):
        review = roles and RoleReview(obj.data, roles)
        context, _, binding = _relations(owner, api, roles, warnings, review, source, joins=False)
        if review:
            review.finish()  # read again without the borders laid around the refused bevels
        return context, () if binding is None else (binding,)

    try:
        context, bevels = with_bevel_roles(owner, read, trace=trace)
    except ValueError as exc:  # a bevel the user marked is refused with all the others
        context, bevels = read(None, False, [])
        notes.append(f"{obj.name}: no bevel is read, {exc}")
    notes += [f"{obj.name}: {line}" for line in trace.told]
    if trace.found is None and not notes:
        notes.append("Bevel detection unavailable")
    return (context, to_scene, *bevels), trace.found or (), notes


def _read(api, obj, count, up=None):
    """The corners of the mesh, how many bevels are refused, and the notes. A corner is (fold, lean, the indices of its
    edges, the indices of the faces of its bevel): one of the two is empty. up asks where its level side looks. A closed part
    without seams blocks Unwrap, not this: the seams of the other parts still answer.
    """
    mesh, found, notes = _read_mesh(api, obj)
    context = mesh[0]
    borders = [bool(patch.loop_ids) for patch in context.topology_snapshot.patches.values()]
    if any(borders) and not all(borders):
        notes.append(f"{obj.name}: closed parts without seams: {borders.count(False)}")
    facts = context.geometry_facts.chain_facts
    sharp = [(fold, lean, [int(facts[seam.chain_id].segments[i].source_edge_id[1:]) for i in row], ())
             for fold, lean, seam, row in api.corners(*mesh, up=up)]
    bevels = api.bevel_corners(*mesh, up=up)
    beveled = [(fold, lean, (), [int(face[1:]) for face in faces]) for fold, lean, _, faces in bevels]
    count["without two walls"] += len({strip.strip.patch.id for fold, _, strip, _ in bevels if fold == "UNDEFINED"})
    known = {face for *_, faces in beveled for face in faces}
    return sharp + beveled, sum(not strip <= known for strip in found), notes


def _read_faces(api, obj, count, which="FACING", samples=None):
    """Where each face looks, how many bevels answer by their faces, and the notes. REVEALS: the faces of the reveals alone,
    the numbers of the reveals and of the openings go into the count. SIMILAR: the faces of the patches like the selected
    ones, `samples` takes these from every mesh, so the answer is given when all of them are read.
    """
    mesh, found, notes = _read_mesh(api, obj)
    sides = {int(face[1:]): "of bevels" for face in mesh[0].source_snapshot.faces}
    sides.update({int(face[1:]): _FACES[lean, up] for lean, up, face in api.face_sides(*mesh)})
    unread = sum(any(sides[face] != "of bevels" for face in strip) for strip in found)
    silent = {face: name for face, name in sides.items() if name == "not measured"}
    if which == "REVEALS":
        patches, *openings = api.reveals(*mesh)
        count.update(dict(zip(("reveals", "openings", "bare", "joined"), (len(patches), *openings))))
        sides = {**silent, **{int(face[1:]): which for patch in patches for face in patch.source_face_ids}}
    if which == "SIMILAR":
        kinds, faces = api.patch_corners(*mesh), bmesh.from_edit_mesh(obj.data).faces
        picked = {f"f{i}" for i, face in enumerate(faces) if face.select}
        patches = [(kinds.get(patch.id, set()), patch.source_face_ids, not picked.isdisjoint(patch.source_face_ids))
                   for patch in mesh[0].topology_snapshot.patches.values()]
        mine = [own for own, _, chosen in patches if chosen]
        samples += filter(None, mine)
        count["samples"] += len(mine)
        if not all(mine):
            notes.append(f"{obj.name}: {_many(mine.count(set()), 'selected patch', 'es')} without measured corners")

        def sides():
            like = [(row, chosen) for own, row, chosen in patches if chosen or any(sample <= own for sample in samples)]
            count["like"] += sum(not chosen for _, chosen in like)
            return {**silent, **{int(face[1:]): which for row, _ in like for face in row}}
    return sides, unread, notes


def _read_borders(api, obj, _count, closed=None):
    """Which border each free edge is. closed: the side that is asked for without the edges of the openings. The bevels are
    read for it alone, to find the reveals behind them.
    """
    source, to_scene = _read_source(api, obj)
    if closed:
        mesh, _, notes = _read_mesh(api, obj)
        unbound = _relations(None, api, None, [], source=source, joins=False)[0] if mesh[2:] else None
        rims = api.opening_edges(*mesh, unbound=unbound)
    else:
        mesh, notes, rims = (api.passes.run_pass_0(source), to_scene), [], ()
    names = ((edge, _BORDERS[lean, top]) for lean, top, edge in api.free_borders(*mesh[:2]))
    return {int(edge[1:]): "of openings" if name == closed and edge in rims else name for edge, name in names}, 0, notes


def _meshes(context, kind, extend, read, count, notes):
    """Every mesh of this Edit Mode with its answers, ready to be selected in.

    A mesh that cannot be read keeps its selected faces, or edges, and is named; what the select mode does not show is
    dropped. The others go on.
    """
    api, found = bridge._scaffold(bevels=True), []
    for obj in context.objects_in_mode_unique_data:
        try:
            answers, unread, said = read(api, obj)
        except Exception as exc:
            notes.append(f"{obj.name} keeps its selected {kind}s: {exc}")
        else:
            found.append((obj, answers))
            count["unread"] += unread
            notes += said
    if not found:
        raise ValueError(" | ".join(notes))
    # In every object of this Edit Mode, the setting alone reaches the active one. Edges selected before stay beside faces.
    bpy.ops.mesh.select_mode(type=kind.upper(), **dict(use_extend=True, action="ENABLE") if kind == "face" and extend else {})
    for obj, answers in found:
        bm = bmesh.from_edit_mesh(obj.data)
        bm.edges.ensure_lookup_table()
        bm.faces.ensure_lookup_table()
        if not extend:
            for element in (*bm.faces, *bm.edges, *bm.verts):
                element.select = False
            bm.select_history.clear()
        yield obj, bm, answers() if callable(answers) else answers
        bm.select_flush_mode()
        bmesh.update_edit_mesh(obj.data, loop_triangles=False, destructive=False)


def _report(said, kind, count, left, notes, unread):
    """What is said of a press, in one line, and the level. unread: how a bevel that was not read answers, how several do."""
    if count["unread"]:
        many = count["unread"] != 1
        said.append(f"{count['unread']} bevel{'s' * many} not read{unread[many]}")
    left = [f"{count[name]} {name}" for name in left if count[name]]
    if left:
        said.append(f"{kind.capitalize()}s not selected: " + ", ".join(left))
    return " | ".join(said + [*dict.fromkeys(notes)]), "WARNING" if notes or not count["selected"] else "INFO"


def _many(number, word, more="s"):
    return f"{number} {word}{more * (number != 1)}"


def _select(context, side, direction, facing, edges, extend):
    """Select the corners of this kind in every mesh of this Edit Mode: what is said of it, and the level."""
    asked, inclined, beveled = (_FOLDS[side], _LEANS[direction]), f"inclined {side.lower()}", edges == "BEVELED"
    kind, count, notes = "face" if beveled else "edge", Counter(), []
    up = {"UP": True, "DOWN": False}.get(facing) if direction == "HORIZONTAL" else None
    for obj, bm, corners in _meshes(context, kind, extend, lambda *mesh: _read(*mesh, count, up), count, notes):
        rest = {edge for edge in bm.edges if edge.seam and len(edge.link_faces) > 1}
        for fold, lean, row, faces in corners:
            row = [bm.edges[i] for i in row if bm.edges[i].is_manifold]  # of three or more faces no two are the sides
            rest.difference_update(row)
            row += [bm.faces[i] for i in faces]
            seen = [element for element in row if not element.hide]
            if bool(faces) != beveled:
                count["other"] += (fold, lean) == asked and bool(seen)
            elif (fold, lean) == asked:
                for element in seen:
                    element.select_set(True)
                count.update(corners=int(bool(seen)), selected=len(seen), hidden=len(row) - len(seen))
            elif fold == "UNDEFINED" and not beveled:
                count["not measured"] += len(row)
            elif fold == asked[0] and lean in ("OTHER", None):
                count[inclined if lean else "neither up nor down"] += len(row)
        for edge in rest if not beveled else ():
            count["inside one patch" if edge.is_manifold else "not measured"] += 1
        if not (beveled or any(edge.seam for edge in bm.edges)):
            notes.append(f"{obj.name} has no seams")
    said = [f"{count['corners']} {side.lower()} {direction.lower()} corner{'s' * (count['corners'] != 1)}"
            f"{'' if up is None else f' facing {facing.lower()}'}, {count['selected']} {kind}{'s' * (count['selected'] != 1)}"]
    if count["other"]:
        said.append(f"{count['other']} more with Edges: {'Sharp' if beveled else 'Beveled'}")
    refused = count["unread"]
    count["unread"] += count["without two walls"]
    left = (inclined, "neither up nor down", "not measured", "inside one patch", "hidden")
    sharp = ": a seam on it answers as Sharp", ": a seam on them answers as Sharp"
    return _report(said, kind, count, left, notes, sharp if count["unread"] == refused else ("", ""))


def _select_sides(context, kind, read, side, left, extend):
    """Select the faces or the borders of one side in every mesh of this Edit Mode: what is said of it, and the level."""
    count, notes = Counter(), []
    for obj, bm, sides in _meshes(context, kind, extend, lambda *mesh: read(*mesh, count), count, notes):
        if side in ("REVEALS", "SIMILAR") and not any(edge.seam for edge in bm.edges):
            notes.append(f"{obj.name} has no seams")
        elements = bm.faces if kind == "face" else bm.edges
        for index, name in sides.items():
            if name == side:
                name = "hidden" if elements[index].hide else "selected"
                elements[index].select_set(name == "selected")
            count[name] += 1
    said = [f"{side.capitalize().replace('_', ' ')}: {_many(count['selected'], 'border ' * (kind == 'edge') + kind)}"]
    if count["samples"]:
        said.append(f"{_many(count['samples'], 'patch', 'es')} selected, {count['like']} more like "
                    + ("it" if count["samples"] == 1 else "them"))
    if count["reveals"]:
        said.append(f"{_many(count['reveals'], 'reveal')} at {_many(count['openings'], 'opening')}")
    if count["joined"]:
        said.append(f"{_many(count['joined'], 'opening')} skipped: no seam between the reveals and the wall")
    if count["bare"]:
        said.append(f"{_many(count['bare'], 'hole')} without reveals")
    unread = ": its faces answer as any other", ": their faces answer as any other"
    return _report(said, kind, count, (*left, "not measured", "hidden"), notes, unread)


_REVEALS = ("Select the patches that line the openings in the walls: the sides, the sill and the top of a window, behind a bevel "
            "too. An opening without a seam between them and the wall is skipped and counted. One that a seam of the wall runs "
            "through is not seen. A door that reaches the foot of its wall is no opening but a part of the outline. Shift adds "
            "to the selection. UVs and seams stay")
_SIMILAR = ("Select the patches like the selected ones: those that have all their kinds of corners, outer or inner, along or across "
            "the vertical, where the patch and the one next to it look, and whether an opening is there. The size is not asked, "
            "the selected patches stay selected. UVs and seams stay")
_EXTEND = bpy.props.BoolProperty(name="Extend", description="Add to the selection instead of replacing it", options={"SKIP_SAVE"})


class _Press:
    """What the buttons of the row Select have in common."""
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, context):
        obj = context.active_object
        return obj is not None and obj.type == "MESH" and obj.mode == "EDIT"

    def invoke(self, context, event):
        self.extend |= event.shift
        return self.execute(context)

    def execute(self, context):
        try:
            status, level = self.select(context)
        except Exception as exc:
            self.report({"ERROR"}, f"{self.bl_label} failed. {exc}")
            return {"CANCELLED"}
        self.report({level}, status)
        return {"FINISHED"}


class HOTSPOTUV_OT_SelectCorners(_Press, bpy.types.Operator):
    bl_idname = "hotspotuv.select_corners"
    bl_label = "Select Corners"
    bl_description = ("Select the edges of all corners of one kind, at the seams where two patches meet, or the faces of the "
                      "bevels between two walls. Shift adds to the selection. UVs and seams stay. Not measured: a face beside "
                      "the edge is turned over or has no area, or more than two faces meet there")

    side: bpy.props.EnumProperty(name="Side", default="OUTER", items=(
        ("OUTER", "Outer", "Like the edge of a cube"), ("INNER", "Inner", "Like the edge of a cube turned inside out")))
    direction: bpy.props.EnumProperty(name="Direction", default="VERTICAL", items=(
        ("VERTICAL", "Vertical", "Along the vertical of the scene"), ("HORIZONTAL", "Horizontal", "Across the vertical of the scene")))
    facing: bpy.props.EnumProperty(name="Facing", default="ANY", items=(
        ("ANY", "Any", "Up, down, and the corners where neither side is level"),
        ("UP", "Up", "Its level side looks up: the floor at a wall, the top of a ledge"),
        ("DOWN", "Down", "Its level side looks down: the ceiling at a wall, the underside of a ledge")))
    edges: bpy.props.EnumProperty(name="Edges", default="SHARP", items=(
        ("SHARP", "Sharp", "The two walls meet at one seam. A bevel that was refused or not found answers here, by each of its seams"),
        ("BEVELED", "Beveled", "A bevel stands between the two walls: its faces are selected")))
    extend: _EXTEND

    def select(self, context):
        return _select(context, self.side, self.direction, self.facing, self.edges, self.extend)

    def draw(self, _context):
        self.layout.use_property_split, self.layout.use_property_decorate = True, False
        for name in ("side", "direction", *["facing"] * (self.direction == "HORIZONTAL"), "edges", "extend"):
            self.layout.prop(self, name)


class HOTSPOTUV_OT_SelectFaces(_Press, bpy.types.Operator):
    bl_idname = "hotspotuv.select_faces"
    bl_label = "Select Faces"
    bl_description = ("Select all faces that look one way in the scene: floors, ceilings, walls or slopes. Each face answers by "
                      "its own normal. The faces of the bevels that were read are left out, they belong to a corner. Shift adds "
                      "to the selection. UVs and seams stay. Not measured: a face without area")

    which: bpy.props.EnumProperty(name="Faces", default="FACING", options={"SKIP_SAVE"}, items=(
        ("FACING", "Facing", "The faces that look one way"),
        ("REVEALS", "Reveals", _REVEALS), ("SIMILAR", "Similar", _SIMILAR)))
    facing: bpy.props.EnumProperty(name="Facing", default="UP", items=(
        ("UP", "Up", "Floors, window sills, the tops of walls"),
        ("DOWN", "Down", "Ceilings, the tops of openings as seen from below"),
        ("VERTICAL", "Vertical", "Walls and the sides of openings"),
        ("SLOPE_UP", "Slope Up", "Inclined and seen from above, as a roof. A bevel that was not read answers here too"),
        ("SLOPE_DOWN", "Slope Down", "Inclined and seen from below, as the underside of a stair")))
    extend: _EXTEND

    def select(self, context):
        if self.which == "SIMILAR" and not any(obj.data.total_face_sel for obj in context.objects_in_mode_unique_data):
            raise ValueError("Similar needs a sample: select a face of a patch first")
        side = self.facing if self.which == "FACING" else self.which
        read = partial(_read_faces, which=self.which, samples=[])
        return _select_sides(context, "face", read, side, ("of bevels",), self.extend)

    @classmethod
    def description(cls, _context, properties):
        return {"REVEALS": _REVEALS, "SIMILAR": _SIMILAR}.get(properties.which, cls.bl_description)

    def draw(self, _context):
        self.layout.use_property_split, self.layout.use_property_decorate = True, False
        for name in ("which", *["facing"] * (self.which == "FACING"), "extend"):
            self.layout.prop(self, name)


class HOTSPOTUV_OT_SelectBorders(_Press, bpy.types.Operator):
    bl_idname = "hotspotuv.select_borders"
    bl_label = "Select Borders"
    bl_description = ("Select the free edges of one side, those with one face: the open rim of a wall or of an opening in it. "
                      "Top is where the surface goes down from the edge, so it takes the lower edge of an opening too. "
                      "Under a roof the top of a wall is a corner, see Corners. Shift adds to the selection. UVs and seams stay. "
                      "Of level faces: the rim of a floor, which has no top. Not measured: an edge without length, or a level "
                      "one whose face has no area")

    side: bpy.props.EnumProperty(name="Side", default="TOP", items=(
        ("TOP", "Top", "The surface goes down from it: the top of a wall, the lower edge of an opening in the wall"),
        ("BOTTOM", "Bottom", "The surface goes up from it: the foot of a wall, the upper edge of an opening in the wall"),
        ("VERTICAL", "Vertical", "The sides of a wall and of the openings in it")))
    openings: bpy.props.BoolProperty(name="Openings", default=True, description="Take the edges of the openings too: those "
                                     "around a hole in a surface and those of the reveals in it. A door that reaches the foot "
                                     "of the wall is a part of its outline")
    extend: _EXTEND

    def select(self, context):
        read = partial(_read_borders, closed=None if self.openings else self.side)
        return _select_sides(context, "edge", read, self.side, ("inclined", "of level faces", "of openings"), self.extend)
