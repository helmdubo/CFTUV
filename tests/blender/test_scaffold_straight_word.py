"""Run in an empty background Blender. The word on straight edges through edits of the mesh, read in both modes."""

from pathlib import Path
import sys
from types import SimpleNamespace

import bmesh
import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "scaffold")]
from cftuv.envelope_wall_cut import _scaffold

CORE = _scaffold(bevels=True)  # the one loader of the core
NAME = "scaffold_straight"
TOP = [(.5 * i, 0., 1.5 + .05 * (-1) ** i) for i in range(7)]  # the wavy top of the wall
WAVE = list(zip(TOP, TOP[1:]))


def wall(marked=True, y=0.):
    points = [(x, y, .5 * j if j < 3 else z) for x, _, z in TOP for j in range(4)]
    faces = [(4 * i + j, 4 * i + j + 4, 4 * i + j + 5, 4 * i + j + 1) for i in range(6) for j in range(3)]
    mesh = bpy.data.meshes.new("wall")
    mesh.from_pydata(points, [], faces)
    if marked:
        values = mesh.attributes.new(NAME, "BOOLEAN", "EDGE").data
        for edge in mesh.edges:
            values[edge.index].value = all(v % 4 == 3 for v in edge.vertices)
    obj = bpy.data.objects.new("wall", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def activate(*objects):
    """Select them; the first one is active."""
    bpy.ops.object.select_all(action="DESELECT")
    for obj in objects:
        obj.select_set(True)
    bpy.context.view_layer.objects.active = objects[0]


def said(obj):
    """The word as the mode shows it now, before anything hands an edit over to the mesh."""
    return {f"e{i}" for i in CORE.said_straight(obj)}


def read(obj):
    source = CORE.read(SimpleNamespace(object=obj))
    return {m.target_id for m in source.marks if m.kind is CORE.mark_kind.STRAIGHT}, source


def on(points, line):
    """Both ends lie on one segment of the line, within the storage of a coordinate."""
    def off(p, a, b):
        along = [y - x for x, y in zip(a, b)]
        t = sum((q - x) * d for q, x, d in zip(p, a, along)) / sum(d * d for d in along)
        return max(abs(x + min(1., max(0., t)) * d - q) for q, x, d in zip(p, a, along))
    return any(all(off(p, *segment) < 1e-5 for p in points) for segment in line)


def check(obj, count, line=WAVE):
    """An edge carries the word exactly when it is a piece of a marked one, and both modes read the same."""
    activate(obj)
    bpy.ops.object.mode_set(mode="EDIT")
    edited, _ = read(obj)
    assert not len(obj.data.attributes[NAME].data)  # why Edit Mode has a way of its own
    bpy.ops.object.mode_set(mode="OBJECT")
    found, source = read(obj)
    places = {e: [source.vertices[v].position for v in ref.vertex_ids] for e, ref in source.edges.items()}
    assert found == edited == {e for e, points in places.items() if on(points, line)}, (found, edited)
    assert len(found) == count < len(places), (len(found), len(places))


def edit(kind, chosen, action):
    """One edit of a fresh wall in Edit Mode; the word read there is the word read after it."""
    obj = wall()
    activate(obj)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type=kind)
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(obj.data)
    picked = [x for x in getattr(bm, {"EDGE": "edges", "FACE": "faces"}[kind]) if chosen([tuple(v.co) for v in x.verts])]
    assert picked
    for item in picked:
        item.select_set(True)
    bmesh.update_edit_mesh(obj.data)
    assert action() == {"FINISHED"}
    live = said(obj)
    before, _ = read(obj)
    assert live == before, (sorted(live), sorted(before))
    edges = bmesh.from_edit_mesh(obj.data).edges
    layer = edges.layers.bool[NAME]
    assert before == {f"e{i}" for i, edge in enumerate(edges) if edge[layer]}
    bpy.ops.object.mode_set(mode="OBJECT")
    assert read(obj)[0] == before
    return obj


def edits():
    ops, every = bpy.ops.mesh, lambda points: True
    top = lambda points: on(points, WAVE)
    right = lambda points: min(p[0] for p in points) > 1.9
    check(wall(), 6)
    check(edit("EDGE", every, lambda: ops.subdivide()), 12)
    check(edit("EDGE", top, lambda: ops.subdivide(number_cuts=2)), 18)
    # One cut across the wall, one along it through the wave.
    check(edit("FACE", every, lambda: ops.bisect(plane_co=(.7, 0., 0.), plane_no=(1., 0., 0.))), 7)
    check(edit("FACE", every, lambda: ops.bisect(plane_co=(0., 0., 1.5), plane_no=(0., 0., 1.))), 12)
    check(edit("FACE", every, lambda: ops.flip_normals()), 6)
    check(edit("FACE", lambda points: right(points) and max(p[2] for p in points) > 1.4, lambda: ops.delete(type="FACE")), 4)
    # The copy of a marked edge is marked and the edge it leaves behind stays so; the ribs between them are not.
    raised = [tuple((x, y, z + .5) for x, y, z in segment) for segment in WAVE]
    up = dict(TRANSFORM_OT_translate={"value": (0., 0., .5)})
    check(edit("EDGE", top, lambda: ops.extrude_region_move(**up)), 12, WAVE + raised)


def joins():
    for order in (1, -1):
        pair = [wall(), wall(marked=False, y=3.)][::order]
        activate(*pair)
        assert bpy.ops.object.join() == {"FINISHED"} and len(pair[0].data.polygons) == 36
        check(pair[0], 6)


def separated():
    before = set(bpy.data.objects)
    whole = edit("FACE", lambda points: min(p[0] for p in points) > 1.9, lambda: bpy.ops.mesh.separate(type="SELECTED"))
    piece, = set(bpy.data.objects) - before - {whole}
    check(whole, 4)
    check(piece, 2)


def dressed():
    """Modifiers and shape keys change the picture of the wall, not the edges the word is read from."""
    for kinds in (("SUBSURF", "MIRROR"), ("DECIMATE", "SOLIDIFY", "TRIANGULATE"), ()):
        obj, bare = wall(), len(bpy.data.meshes)
        for kind in kinds:
            modifier = obj.modifiers.new(kind, kind)
            modifier.show_in_editmode = modifier.show_on_cage = True
            if kind == "DECIMATE":
                modifier.ratio = .4
        if not kinds:
            obj.shape_key_add(name="Basis")
            key = obj.shape_key_add(name="higher")
            key.value, obj.active_shape_key_index, obj.use_shape_key_edit_mode = 1., 1, True
            for point in key.data:
                point.co.z += 3.
        else:
            shown = obj.evaluated_get(bpy.context.evaluated_depsgraph_get()).data
            assert len(shown.edges) != len(obj.data.edges)
        word, _ = read(obj)
        activate(obj)
        bpy.ops.object.mode_set(mode="EDIT")
        assert len(word) == 6 and said(obj) == word and read(obj)[0] == word
        bpy.ops.object.mode_set(mode="OBJECT")
        assert len(bpy.data.meshes) == bare


def taken():
    """A join keeps one attribute of a name. When it is not the word, the reading says so in both modes."""
    for domain, kind in (("POINT", "FLOAT"), ("EDGE", "INT")):
        active, other = wall(marked=False, y=3.), wall()
        active.data.attributes.new(NAME, kind, domain)
        activate(active, other)
        assert bpy.ops.object.join() == {"FINISHED"} and len(active.data.polygons) == 36
        for mode in ("OBJECT", "EDIT"):
            bpy.ops.object.mode_set(mode=mode)
            try:
                read(active)
            except ValueError as exc:
                assert str(exc).startswith(f"LINE_ATTRIBUTE_TAKEN {NAME} is {kind} on {domain}, "), exc
            else:
                raise AssertionError("the word is lost without a name")
        bpy.ops.object.mode_set(mode="OBJECT")


def run():
    assert bpy.app.background
    edits()
    joins()
    separated()
    dressed()
    taken()
    print("STRAIGHT_WORD_OK")


if __name__ == "__main__":
    run()
