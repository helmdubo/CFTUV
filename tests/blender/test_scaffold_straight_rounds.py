"""Run in an empty background Blender. A quilt stands while U and S go in turns, with a line of the user (G0 DD-57) or without.

Under S the bent strip in the middle leaves the quilt, so the two buttons cut it otherwise. The corners of a line are silent
only at a press on a line; if they were silent under U and S too, each would ask other corners and every round would move it."""

import contextlib
import io
from math import cos, pi, radians, sin
from pathlib import Path
import sys

import bmesh
import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "scaffold"), str(Path(__file__).resolve().parent)]
import cftuv
import test_scaffold_apart_word as word
import test_scaffold_detach as detach

COLUMNS, ROWS = 4, 4  # an inner band of one row, the strip, an outer band of two
ROUGH = 0, 4, -3, 2, 0  # degrees


def ring(upright):
    """A flat sector of 120 degrees with a rough end and a seam on both sides of the strip."""
    points = [(r * cos(t), *((0., r * sin(t)) if upright else (r * sin(t), 0.)))
              for i in range(COLUMNS + 1) for k in range(ROWS + 1)
              for r, t in ((1. + .5 * k, radians(120 * i / COLUMNS + (ROUGH[k] if i == COLUMNS else 0))),)]
    at = lambda i, k: i * (ROWS + 1) + k
    mesh = bpy.data.meshes.new("ring")
    mesh.from_pydata(points, [], [(at(i, k), at(i, k + 1), at(i + 1, k + 1), at(i + 1, k)) for i in range(COLUMNS) for k in range(ROWS)])
    for edge in mesh.edges:
        edge.use_seam = arc(edge) in (1, 2)
    obj = bpy.data.objects.new("ring", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def arc(edge):
    """The row of an edge that goes along with the ring."""
    a, b = edge.vertices
    return a % (ROWS + 1) if a % (ROWS + 1) == b % (ROWS + 1) else None


def line(obj, edges, clear):
    """Straighten Edges, or Clear, on these edges in Edit Mode."""
    word.activate(obj)
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_mode(type="EDGE")
    bpy.ops.mesh.select_all(action="DESELECT")
    bm = bmesh.from_edit_mesh(obj.data)
    bm.edges.ensure_lookup_table()
    for index in edges:
        bm.edges[index].select_set(True)
    bmesh.update_edit_mesh(obj.data)
    with contextlib.redirect_stdout(io.StringIO()):
        assert bpy.ops.hotspotuv.scaffold_straight(clear=clear) == {"FINISHED"}
    bpy.ops.object.mode_set(mode="OBJECT")


def uv(obj):
    return [tuple(x.vector) for x in obj.data.uv_layers.active.uv]


def far(one, two):
    return max(abs(x - y) for p, q in zip(one, two) for x, y in zip(p, q))


def turns(obj):
    """S and U three times: every map of a button is the first one of that button."""
    seen = {False: uv(obj)}
    for straighten in (True, False) * 3:
        word.press(obj, straighten)
        assert far(uv(obj), seen.setdefault(straighten, uv(obj))) < 1e-6, (straighten, far(uv(obj), seen[straighten]))
    assert far(seen[True], seen[False]) > .1  # the two buttons do lay it otherwise


def the_line(upright, apart):
    """apart: the row whose patch lies in a quilt of its own meanwhile."""
    obj = ring(upright)
    inner = [edge.index for edge in obj.data.edges if arc(edge) == 0]
    word.press(obj)
    first = uv(obj)
    line(obj, inner, False)
    laid = uv(obj)
    assert far(laid, first) > .05
    if apart is not None:
        detach.edit(obj, [apart], "FACE")
        assert detach.button()
        detach.leave()
    turns(obj)
    if apart is not None:
        detach.edit(obj, [apart], "FACE")
        assert detach.button(attach=True)
        detach.leave()
    assert far(uv(obj), laid) < 1e-5, far(uv(obj), laid)
    line(obj, inner, True)
    assert far(uv(obj), first) < 1e-5, far(uv(obj), first)


def twenty_rounds():
    """Straighten and Clear, twenty times, after U and after S in turn. Every round gives the maps of the first one to the bit,
    and beside the line every column of the wall stands over its foot."""
    columns, rows = 24, 10
    wave = [.1 * sin(2.2 * pi * c / columns) if 0 < c < columns else 0. for c in range(columns + 1)]
    points = [(6. * c / columns, 0., (2.5 + bump) * r / rows) for c, bump in enumerate(wave) for r in range(rows + 1)]
    at = lambda c, r: c * (rows + 1) + r
    mesh = bpy.data.meshes.new("wall")
    mesh.from_pydata(points, [], [(at(c, r), at(c + 1, r), at(c + 1, r + 1), at(c, r + 1)) for c in range(columns) for r in range(rows)])
    obj = bpy.data.objects.new("wall", mesh)
    bpy.context.collection.objects.link(obj)
    top = [edge.index for edge in mesh.edges if all(v % (rows + 1) == rows for v in edge.vertices)]
    seen = {}
    for count in range(20):
        straighten = bool(count % 2)
        word.press(obj, straighten)
        plain = uv(obj)
        line(obj, top, False)
        laid = uv(obj)
        assert seen.setdefault(straighten, (plain, laid)) == (plain, laid), count
        line(obj, top, True)
        assert uv(obj) == plain, count
        places = {loop.vertex_index: at for loop, at in zip(mesh.loops, laid)}
        u = {v: x for v, (x, _) in places.items()}
        off = max(abs(u[at(c, r)] - u[at(c, 0)]) for c in range(columns + 1) for r in range(rows + 1))
        assert off < .001 * abs(u[at(columns, 0)] - u[at(0, 0)]) / columns, (count, off)


def floor():
    """Nobody's word. A floor has no upright, and here S lays it about half a quarter turn from U."""
    rows, rough = 5, (0, 1.2, -.7, -1.2, 0, 0)
    points = [((1. + .5 * k) * cos(t), (1. + .5 * k) * sin(t), 0.) for i in range(5) for k in range(rows + 1)
              for t in (radians(22.5 * i + (rough[k] if i == 4 else 0)),)]
    at = lambda i, k: i * (rows + 1) + k
    mesh = bpy.data.meshes.new("floor")
    mesh.from_pydata(points, [], [(at(i, k), at(i, k + 1), at(i + 1, k + 1), at(i + 1, k)) for i in range(4) for k in range(rows)])
    for edge in mesh.edges:
        a, b = (v % (rows + 1) for v in edge.vertices)
        edge.use_seam = a == b in (2, 3)
    obj = bpy.data.objects.new("floor", mesh)
    bpy.context.collection.objects.link(obj)
    word.press(obj)
    turns(obj)


def refused(upright):
    """Edges that got the word by an edit of the mesh and that no line can take: they lie inside a patch."""
    obj = ring(upright)
    values = obj.data.attributes.new("scaffold_straight", "BOOLEAN", "EDGE").data
    for edge in obj.data.edges:
        values[edge.index].value = arc(edge) == 3
    assert "LINE_INNER_EDGE" in word.press(obj)["text"]
    turns(obj)


def run():
    assert bpy.app.background
    cftuv.register()
    try:
        floor()
        twenty_rounds()
        for upright in (True, False):
            for apart in (None, 0, 2):
                the_line(upright, apart)
            refused(upright)
    finally:
        cftuv.unregister()
    print("STRAIGHT_ROUNDS_OK")


if __name__ == "__main__":
    run()
