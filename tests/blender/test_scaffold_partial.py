"""Run in an empty background Blender. One bad quilt is written and named, or takes its chart of the previous map.

On the working map the previous map is the map itself: a bad quilt keeps its corners there, or is written where it lay."""

from array import array
from collections import Counter
import contextlib
from dataclasses import replace
from math import cos, pi, sin
from pathlib import Path
import random
import re
import sys
from unittest.mock import patch

import bmesh
import bpy

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT / "kernel" / "src"), str(ROOT / "scaffold")]
import cftuv
from cftuv import bevel_faces as bf, bevel_native, scaffold_uv_operator as op

WALL = 12  # faces of the good wall: the first ones of every mesh, 4 loops each


def injected():
    """The write of a sound sheet is mirrored at the final readback."""
    mesh = bpy.data.meshes.new("two independent sheets")
    square = ((0, 0), (1, 0), (1, 1), (0, 1))
    mesh.from_pydata([(x+a, 0., b) for x in (0., 4.) for a, b in square], [], [(0, 1, 2, 3), (4, 5, 6, 7)])
    obj = bpy.data.objects.new("paired", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    verify = op._verify
    records = []

    def fault(api, target, plan, result, info, *args):
        layer = target.uv_layers.active.uv
        for i in range(4):
            x, y = layer[i].vector
            layer[i].vector = (-x, y)
        issues = verify(api, target, plan, result, info, *args)
        records.append(info["quality"])
        return issues

    def attempt():
        with patch.object(op, "_verify", fault):
            assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
        return [r["verdict"] for r in records[-1].values()]

    def read(layer):
        return [tuple(item.vector) for item in layer.uv]

    assert attempt() == ["BROKEN", "ACCEPTED"] and len(mesh.uv_layers) == 1
    fill = read(mesh.uv_layers.active)
    mesh.uv_layers.remove(mesh.uv_layers.active)
    mesh.uv_layers.new(name="Source", do_init=False)
    assert attempt() == ["BROKEN", "ACCEPTED"] and len(mesh.uv_layers) == 2
    assert read(mesh.uv_layers.active) == fill
    mesh.uv_layers.remove(mesh.uv_layers.active)
    points = [(a+i, b) for i in (10., 20.) for a, b in square]
    for item, point in zip(mesh.uv_layers["Source"].uv, points):
        item.vector = point
    mesh.uv_layers.active_index = 0
    assert bpy.ops.ed.undo_push(message="before") == {"FINISHED"}
    assert attempt() == ["RETAINED", "ACCEPTED"] and len(mesh.uv_layers) == 2
    after = read(mesh.uv_layers.active)
    assert next(iter(records[-1].values()))["rejected"]["flipped"] == 2
    assert after[:4] == points[:4] and after[4:] != points[4:]
    assert read(mesh.uv_layers["Source"]) == points
    assert bpy.ops.ed.undo_push(message="after") == {"FINISHED"}
    assert bpy.ops.ed.undo() == {"FINISHED"}
    maps = bpy.data.objects["paired"].data.uv_layers
    assert len(maps) == 1 and read(maps.active) == points


def _wall():
    points = [(.5 * i, 0., float(j)) for j in range(4) for i in range(5)]
    return points, [(k, k + 1, k + 6, k + 5) for j in range(3) for k in range(5 * j, 5 * j + 4)], []


def _box():
    """No lid and no seams: five faces that no sheet holds without a fold. Not lower than the wall."""
    points = [(5. + a, float(b), .5 + c) for c in (0, 1) for b in (0, 1) for a in (0, 1)]
    return points, [(0, 2, 3, 1), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)], []


def _flat():
    """A loose face whose three vertices lie on one line."""
    return [(5., 0., 1.), (6., 0., 1.), (7., 0., 1.)], [(0, 1, 2)], []


def _slit_corner():
    """Two walls at a corner with a seam, the wide one slit from its top, every vertex off by up to 10 um.

    A shell below the wall moves the common zero of the heights: this one stands higher, noise included.
    """
    noise = random.Random(0)
    grid = [(5. + .5 * i, 0., .5 + .5 * j) for j in range(5) for i in range(5)] + [(7., 1., .5 + .5 * j) for j in range(5)]
    points = [tuple(x + noise.uniform(-1e-5, 1e-5) for x in p) for p in grid]
    faces = [(k, k + 1, k + 6, k + 5) for j in range(4) for k in range(5 * j, 5 * j + 4)]
    faces += [(5 * j + 4, 25 + j, 26 + j, 5 * j + 9) for j in range(4)]
    seams = [(5 * j + 2, 5 * j + 7) for j in (1, 2, 3)] + [(5 * j + 4, 5 * j + 9) for j in range(4)]
    return points, faces, seams


def _mesh(*shells, place=(0., 0., 0.)):
    points, faces, seams = [], [], set()
    for xyz, rings, cut in shells:
        n = len(points)
        points += [tuple(a + b for a, b in zip(p, place)) for p in xyz]
        faces += [tuple(i + n for i in ring) for ring in rings]
        seams |= {frozenset((a + n, b + n)) for a, b in cut}
    mesh = bpy.data.meshes.new("shells")
    mesh.from_pydata(points, [], faces)
    for edge in mesh.edges:
        edge.use_seam = frozenset(edge.vertices) in seams
    obj = bpy.data.objects.new("shells", mesh)
    bpy.context.collection.objects.link(obj)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    return mesh


def _bits(layer, faces=None):
    values = array("f", [0.]) * (2 * len(layer.uv))
    layer.uv.foreach_get("vector", values)
    return (values if faces is None else values[8 * faces.start:8 * faces.stop]).tobytes()


def _state(mesh, names=None):
    """All that belongs to the artist. The maps in names only: a finished press adds its own one."""
    names = [layer.name for layer in mesh.uv_layers] if names is None else names
    return dict(seams=[e.use_seam for e in mesh.edges],
                selected=[[x.select for x in items] for items in (mesh.vertices, mesh.edges, mesh.polygons)],
                maps={name: _bits(mesh.uv_layers[name]) for name in names},
                render=[layer.name for layer in mesh.uv_layers if layer.active_render])


def _old_maps(mesh, chart=None):
    """The active map holds the chart, or no chart at all. A second one goes to the render."""
    noise = random.Random(1)
    for name in ("Old", "Render"):
        layer = mesh.uv_layers.new(name=name, do_init=False).uv
        for face in mesh.polygons:
            for i in face.loop_indices:
                xyz = mesh.vertices[mesh.loops[i].vertex_index].co
                layer[i].vector = chart(face.index, *xyz) if chart else (noise.random(), noise.random())
    mesh.uv_layers.active_index = 0
    mesh.uv_layers["Render"].active_render = True
    for items in (mesh.vertices, mesh.edges, mesh.polygons):
        items.foreach_set("select", [False] * len(items))
    mesh.polygons[1].select = True


def _notched_box(bent):
    """A box with an inner corner in plan, every edge a bevel of one face between two seams, every corner a triangle.

    bent: the triangle at the top of the inner corner is three faces about a point off its plane. Returned beside the
    shell: the two edges where the bevels that meet there touch the top.
    """
    plan = {(-1, -1): -1 - 1j, (1, -1): 2 - 1.3j, (1, 1): .1 + 0j, (-1, 1): -1.2 + 1.8j}
    points, faces = [], []
    for corner in range(8):  # its bits are the signs of x, y and z; three points each, on the sides x, y and z
        i, j, k = (1 if corner >> axis & 1 else -1 for axis in range(3))
        at = plan[i, j]
        s, t = ((end - at) / abs(end - at) for end in (plan[i, -j], plan[-i, j]))
        for step, z in ((s, .9), (t, .9), (-(s + t) / (i * j * (s.conjugate() * t).imag), 1.)):
            points.append(((at + .1 * step).real, (at + .1 * step).imag, k * z))
        ring = tuple(3 * corner + axis for axis in range(3))
        faces.append(ring if corner.bit_count() % 2 else ring[::-1])
    for i in range(3):
        j, k = (i + 1) % 3, (i + 2) % 3
        for side in (0, 1):
            low = side << i
            ring = tuple(3 * c + i for c in (low, low | 1 << j, low | 1 << j | 1 << k, low | 1 << k))
            faces.append(ring if side else ring[::-1])
            for other in (0, 1):
                a = low | other << j
                b = a | 1 << k
                ring = 3 * a + i, 3 * a + j, 3 * b + j, 3 * b + i
                faces.append(ring if side == other else ring[::-1])
    seams = {frozenset(pair) for ring in faces for pair in zip(ring, ring[1:] + ring[:1])}
    if bent:
        ring = faces.pop(7)
        x, y, z = (sum(points[v][axis] for v in ring) / 3 for axis in range(3))
        faces += [(a, b, len(points)) for a, b in zip(ring, ring[1:] + ring[:1])]
        points.append((x, y, z + .05))
    return (points, faces, seams), (frozenset((17, 23)), frozenset((20, 23)))


def _asked(mesh, cuts):
    """Pass 3 with the user's SPLIT on these edges beside its own directives."""
    api = op.bridge._scaffold()  # the one loader of the core: its passes, and the module of its filter options
    model, classify = sys.modules[api.filters.__module__], api.passes.run_pass_3_filters
    edges = {f"e{e.index}" for e in mesh.edges if frozenset(e.vertices) in cuts}

    def said(context, options):
        context = classify(context, options)
        if not cuts:
            return context
        chains = context.topology_snapshot.chains
        word = {a.chain_id: model.SeamDirective(a.chain_id, a.first_patch_id, a.second_patch_id,
                                                model.SeamDirectiveKind.SPLIT, model.RULE_USER_CUT)
                for a in context.relation_snapshot.patch_adjacencies.values()
                if edges & set(chains[a.chain_id].source_edge_ids)}
        assert len(word) == len(edges) == len(cuts)
        filters = context.filter_snapshot
        rest = tuple(d for d in filters.directives if d.chain_id not in word)
        return replace(context, filter_snapshot=filters.with_directives("test", (*rest, *word.values())))

    return patch.object(api.passes, "run_pass_3_filters", said)


def _press(mesh, cuts=()):
    """Button U: the status line and the records by the quilt of the wall and of the other shell."""
    seen, verify, build = {}, op._verify, op._build

    def watch(api, target, plan, result, info, *args):
        seen["plan"] = plan
        seen["written"] = _bits(target.uv_layers.active)
        issues = verify(api, target, plan, result, info, *args)
        owner = result.assembly.island_by_patch_id
        seen["owners"] = [owner[result.patch_by_source_face[f"f{i}"]] for i in range(len(target.polygons))]
        seen["records"] = info["quality"]
        measured, _ = api.measure(target, result, set(owner.values()))
        seen["over"] = {f for q in measured.values() for pair in q.overlap_pairs for f in pair}  # in the written map
        return issues

    def report(*args):
        seen["report"] = build(*args)
        return seen["report"]

    with patch.object(op, "_verify", watch), patch.object(op, "_build", report), _asked(mesh, cuts):
        assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
    return seen


def _broken(mesh, seen, reason):
    """The first line of the report names the quilt beside the wall, one of its faces, the reason and the counts."""
    text, level = seen["report"]
    line = re.fullmatch(r"BROKEN (\S+)/f(\d+) (.+): (\d+) flipped, (\d+) collapsed, (\d+) overlapping face pairs"
                        r"(?:, (\d+) flat source triangles)?",
                        text.split(" | ")[2])
    assert level == "WARNING" and line and text.count("BROKEN") == 1, text
    assert line[1] == seen["owners"][WALL] and set(seen["owners"][:WALL]) != {line[1]}
    assert WALL <= int(line[2]) < len(mesh.polygons) and re.fullmatch(reason, line[3]), text
    assert [r["verdict"] for r in seen["records"].values()].count("BROKEN") == 1
    assert seen["records"][line[1]]["verdict"] == "BROKEN" and seen["records"][seen["owners"][0]]["verdict"] == "ACCEPTED"
    return [int(n or 0) for n in line.groups()[3:]]


def beside_a_good_wall():
    wall, other = range(WALL), {}
    for shell, reason in ((_box, "QUILT_INVALID_UV"), (_flat, "QUILT_INVALID_UV"), (_slit_corner, r"SLIT_CROSSED e\d+ v\d+")):
        for place in ((0., 0., 0.), (40., -25., 7.)):
            alone = _mesh(_wall(), place=place)
            assert "BROKEN" not in _press(alone)["report"][0]
            fresh = _mesh(_wall(), shell(), place=place)
            flipped, *_, flat = _broken(fresh, _press(fresh), reason)
            assert (flipped > 0) == (shell is _box) and flat == (shell is _flat)
            assert _bits(fresh.uv_layers.active, wall) == _bits(alone.uv_layers.active)
            other[shell, place] = _bits(fresh.uv_layers.active)

            mesh = _mesh(_wall(), shell(), place=place)
            _old_maps(mesh)
            before = _state(mesh)
            seen = _press(mesh)
            _broken(mesh, seen, reason)
            if shell is _box:  # its five square metres count beside the six of the wall
                assert "UV stretch on 1 islands, 45.5% of area" in seen["report"][0]
            # The old chart was tried and refused: the fill is what the write left, to the bit.
            assert _bits(mesh.uv_layers.active) == seen["written"]
            assert mesh.uv_layers.active.name == "Scaffold" and len(mesh.uv_layers) == 3
            assert _state(mesh, before["maps"]) == before
            assert _bits(mesh.uv_layers.active) == other[shell, place]
    return other[_box, (0., 0., 0.)]


def previous_chart(fill):
    """The box seen from above, its sides spread out: a sheet without a fold."""
    def spread(face, x, y, z):
        k = 2. * z
        return ((x - 5.5) * k, (.5 - y) * k) if face >= WALL else (x, z)

    def torn(face, x, y, z):  # every face is sound, one stands apart
        u, v = spread(face, x, y, z)
        return u + 9. * (face == WALL + 2), v

    box = range(WALL, WALL + 5)
    for chart, fits in ((spread, True), (torn, False), (lambda face, x, y, z: (x, z), False)):
        mesh = _mesh(_wall(), _box())
        _old_maps(mesh, chart)
        before = _state(mesh)
        seen = _press(mesh)
        assert _state(mesh, before["maps"]) == before and len(mesh.uv_layers) == 3
        new = mesh.uv_layers.active
        assert _bits(new, range(WALL)) == fill[:len(_bits(new, range(WALL)))]
        if fits:
            assert "BROKEN" not in seen["report"][0] and "RETAINED_PREVIOUS_UV Old" in seen["report"][0]
            assert seen["records"][seen["owners"][WALL]]["verdict"] == "RETAINED"
            assert _bits(new, box) == _bits(mesh.uv_layers["Old"], box) != fill[-len(_bits(new, box)):]
        else:
            _broken(mesh, seen, "QUILT_INVALID_UV")
            assert _bits(new) == fill


def _home(mesh):
    """Three numbers in each corner, to the bit: what the working map was written from."""
    data = mesh.attributes[op.home_name("Scaffold")].data
    values = array("f", [0.]) * (3 * len(data))
    data.foreach_get("vector", values)
    return [values[i:i + 3].tobytes() for i in range(0, len(values), 3)]


def _corners(mesh):
    return [tuple(item.vector) for item in mesh.uv_layers["Scaffold"].uv]


def _by_hand(mesh, corners):
    uv = mesh.uv_layers["Scaffold"].uv
    for i in corners:
        u, v = uv[i].vector
        uv[i].vector = 5. - v / 2, 7. + u / 2


def _grown(mesh, before, by):
    """The corners in by went so far from where they lay. No other corner moved."""
    after = _corners(mesh)
    assert len(after) == len(before) and by
    for i, (a, b) in enumerate(zip(after, before)):
        assert all(abs(x - y - d) < 1e-5 for x, y, d in zip(a, b, by.get(i, (0., 0.)))), (i, a, b, by.get(i))


def on_the_working_map():
    """A retained quilt keeps its corners and its home through the bad press, so the good press after it finds its place."""
    mesh = _mesh(*(([(x, 0., 0.), (x + 1., 0., 0.), (x + 1., 0., 1.), (x, 0., 1.)], [(0, 1, 2, 3)], []) for x in (0., 4.)))
    verify = op._verify

    def fault(api, target, *args):
        layer = target.uv_layers.active.uv
        for i in range(4):
            x, y = layer[i].vector
            layer[i].vector = (-x, y)
        return verify(api, target, *args)

    unit = _press(mesh) and _corners(mesh)[1][0] - _corners(mesh)[0][0]
    assert unit > 0
    _by_hand(mesh, range(4))
    for i in (5, 6):  # the outer edge of the second sheet
        mesh.vertices[i].co.x += 1.
    before, bits, home = _corners(mesh), _bits(mesh.uv_layers["Scaffold"], range(1)), _home(mesh)
    with patch.object(op, "_verify", fault):
        seen = _press(mesh)
    assert [r["verdict"] for r in seen["records"].values()] == ["RETAINED", "ACCEPTED"] and len(mesh.uv_layers) == 1
    assert "RETAINED_PREVIOUS_UV Scaffold" in seen["report"][0]
    assert _bits(mesh.uv_layers["Scaffold"], range(1)) == bits and _home(mesh)[:4] == home[:4]
    assert _home(mesh)[4:] != home[4:]
    _grown(mesh, before, dict.fromkeys((5, 6), (unit, 0.)))
    for i in (1, 2):  # the outer edge of the first sheet
        mesh.vertices[i].co.x += 1.
    before = _corners(mesh)
    seen = _press(mesh)
    assert [r["verdict"] for r in seen["records"].values()] == ["ACCEPTED", "ACCEPTED"]
    _grown(mesh, before, dict.fromkeys((1, 2), (0., unit / 2)))

    # A fold with no better chart to go back to is written again, where the user laid it, and named.
    def reshape(mesh):
        for j in range(4):  # the outer edge of the wall
            mesh.vertices[5 * j + 4].co.x += 1.
        for v in mesh.vertices[20:]:  # the box is half as deep
            v.co.y /= 2

    mesh = _mesh(_wall(), _box())
    outer, folded = [i for i in range(4 * WALL) if mesh.loops[i].vertex_index % 5 == 4], range(4 * WALL, len(mesh.loops))
    _broken(mesh, _press(mesh), "QUILT_INVALID_UV")
    _by_hand(mesh, folded)
    reshape(mesh)
    before = _corners(mesh)
    _broken(mesh, _press(mesh), "QUILT_INVALID_UV")
    after = _corners(mesh)
    assert len(outer) == 6 and len(mesh.uv_layers) == 1
    _grown(mesh, before[:4 * WALL] + after[4 * WALL:], dict.fromkeys(outer, (unit, 0.)))
    twin = _mesh(_wall(), _box())
    reshape(twin)
    _broken(twin, _press(twin), "QUILT_INVALID_UV")
    _by_hand(twin, folded)
    moves = [[a - b for a, b in zip(after[i], _corners(twin)[i])] for i in folded]
    assert all(abs(a - b) < 1e-5 for move in moves for a, b in zip(move, moves[0])), "not the new fill as the user turned it"
    for k in (0, 1):
        steps = [abs(after[i][k] - before[i][k]) for i in folded]
        assert min(steps) < 1e-6 < 1e-2 < max(steps)  # it changed, and there is a corner that stayed


def lone_box():
    """Not one good quilt: the object is refused and keeps what it had."""
    for maps in (False, True):
        mesh = _mesh(_box())
        if maps:
            _old_maps(mesh)
        before, active = _state(mesh), mesh.uv_layers.active_index
        try:
            bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False)
        except RuntimeError as exc:
            assert "QUILT_INVALID_UV" in str(exc)
        else:
            raise AssertionError("one bad quilt is no map")
        assert _state(mesh) == before and mesh.uv_layers.active_index == active and len(mesh.uv_layers) == 2 * maps


def _from_seams():
    """The native selection names no bevel: they are read from the seams, as for the artist who drew only those."""
    empty = frozenset()
    split = bf.BevelSplitV1(empty, empty, empty, bf.BEVEL_SELECT_GEOMETRIC)
    return bevel_native.WholeMeshRoles(split, empty, empty, empty, bf.BEVEL_SELECT_GEOMETRIC, {})


def _roomy(seen, strips):
    """Every junction is sewn to one strip, and in the written map it lies over nothing."""
    plan, (text, _) = seen["plan"], seen["report"]
    assert len(plan.binding.strips) == strips and "apart" not in text, text
    contacts = Counter(c.junction_index for c in plan.binding.contacts if c.sides[0].use.chain_id in plan.topology.stitched_chain_ids)
    assert contacts == dict.fromkeys(range(len(plan.binding.junctions)), 1)
    assert seen["over"].isdisjoint(f for junction in plan.binding.junctions for f in junction.source_face_ids), text


def two_cuts_at_an_inner_corner():
    """The bevels cut off the top, one of them or both. The junction between them, flat or bent, goes where it has room."""
    for bent in (False, True):
        shell, both = _notched_box(bent)
        for cuts in ((), both[:1], both[1:], both):
            with patch.object(bevel_native, "whole_mesh_roles", return_value=_from_seams()):
                seen = _press(_mesh(shell), cuts)
            _roomy(seen, 12)
            assert not seen["over"] and "BROKEN" not in seen["report"][0]


def _bevelled(bm, width, segments, profile):
    """The sharp edges bevelled by Blender. Beside the mesh the roles of its bevels, by the strength that Blender gave
    their faces."""
    bm.normal_update()
    strength = bm.faces.layers.int.new("__mod_weightednormals_faceweight")
    bmesh.ops.bevel(bm, geom=[e for e in bm.edges if e.calc_face_angle(0.) > 1.], offset=width, segments=segments, profile=profile,
                    affect="EDGES", face_strength_mode="ALL")
    for items in (bm.verts, bm.edges, bm.faces):
        items.index_update()
    groups = {0: [], -16384: []}  # the strips and the junctions
    for face in bm.faces:
        if (rows := groups.get(face[strength])) is None or any(face.index in row for row in rows):
            continue
        rows.append({face.index})
        for f in (todo := [face]):
            todo += [g for e in f.edges for g in e.link_faces if g[strength] == f[strength] and g.index not in rows[-1]
                     and not rows[-1].add(g.index)]
    strips, nodes = ([frozenset(row) for row in groups[key]] for key in (0, -16384))
    contacts, rails = [], []
    for i, strip in enumerate(strips):
        rim = {e: next(f.index for f in e.link_faces if f.index not in strip) for f in bm.faces if f.index in strip for e in f.edges
               if any(g.index not in strip for g in e.link_faces)}
        ends = [(j, tuple(e.index for e, f in rim.items() if f in node)) for j, node in enumerate(nodes) if node & {*rim.values()}]
        contacts += [(i, j, edges) for j, edges in ends]
        rails.append(("OPEN", *((e.index,) for e, f in rim.items() if not any(f in node for node in nodes)), *(edges for _, edges in ends)))
        if len(ends) == 1:  # the other end of the strip is an open edge of the mesh
            rails[-1] += (tuple(e.index for f in bm.faces if f.index in strip for e in f.edges if e.is_boundary),)
    mesh = bpy.data.meshes.new("bevelled")
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("bevelled", mesh)
    bpy.context.collection.objects.link(obj)
    split = bf.BevelSplitV1(frozenset().union(*strips), frozenset().union(*nodes), frozenset(), bf.BEVEL_SELECT_FACE_STRENGTH, (),
                            bf.BevelTopology(tuple(strips), tuple(nodes), tuple(contacts), (), tuple(rails)))
    return mesh, bevel_native.WholeMeshRoles(split, frozenset(e for _, a, b, *_ in rails for e in a + b),
                                             frozenset(e for *_, edges in contacts for e in edges), frozenset(), split.source, {})


def _bevelled_window(corners):
    """A wall with an opening: a strip of two faces at each edge, three faces where three meet. At this many corners of
    the opening a seam goes to the rim: at one the wall stays whole, at four it is cut."""
    rings = ((0., 0.), (4., 0.), (4., 3.), (0., 3.)), ((1.2, .9), (2.6, .9), (2.6, 2.1), (1.2, 2.1))
    bm = bmesh.new()
    front, back = ([[bm.verts.new((x, y, z)) for x, z in ring] for ring in rings] for y in (0., .6))
    for i, j in zip(range(4), (1, 2, 3, 0)):
        for ring in ((front[0][i], front[0][j], front[1][j], front[1][i]), (back[0][j], back[0][i], back[1][i], back[1][j]),
                     (front[0][j], front[0][i], back[0][i], back[0][j]), (front[1][i], front[1][j], back[1][j], back[1][i])):
            bm.faces.new(ring)
    for i in range(corners):
        bm.edges.get((front[0][i], front[1][i])).seam = True
    return _bevelled(bm, .1, 2, .5)


def _bevelled_corners():
    """Two inner corners of a room, apart, each of three walls: a strip of two faces at each edge, three faces where three
    meet, and no seam. The roles are a guess of the search and no word of the artist, so Unwrap may refuse them."""
    bm = bmesh.new()
    for x in (0., 10.):
        o, a, b, c, ab, ac, bc = (bm.verts.new((x + 3. * i, 3. * j, 3. * k)) for i, j, k in (
            (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 0), (1, 0, 1), (0, 1, 1)))
        for ring in ((o, a, ab, b), (o, c, ac, a), (o, b, bc, c)):
            bm.faces.new(ring)
    mesh, roles = _bevelled(bm, .2, 2, .5)
    return mesh, replace(roles, split=replace(roles.split, source=bf.BEVEL_SPLIT_GEOMETRIC), source=bf.BEVEL_SELECT_GEOMETRIC)


def _press_apart(mesh, faces):
    word = mesh.attributes.new("scaffold_apart", "INT", "FACE").data
    for face in faces:
        word[int(face[1:])].value = 1
    return _press(mesh)


def every_patch_off_its_bevels():
    """Each patch that is no bevel detached by itself, on the boxes with an inner corner and on real bevels about an
    opening: it lies alone, every junction finds a contact with room, and nothing lies over it in the written map."""
    for make, strips, count in ((lambda: (_mesh(_notched_box(False)[0]), _from_seams()), 12, 6),
                                (lambda: (_mesh(_notched_box(True)[0]), _from_seams()), 12, 6),
                                *((lambda n=n: _bevelled_window(n), 24, 10 + 3 * (n == 4)) for n in (0, 1, 4))):
        mesh, roles = make()
        bpy.context.view_layer.objects.active = obj = next(o for o in bpy.data.objects if o.data == mesh)
        with patch.object(bevel_native, "whole_mesh_roles", return_value=roles):
            seen = _press(mesh)
            _roomy(seen, strips)
            plan = seen["plan"]
            bevels = {s.patch.id for s in plan.binding.strips} | {j.id for j in plan.binding.junctions}
            patches = [p.source_face_ids for p in plan.context.topology_snapshot.patches.values() if p.id not in bevels]
            assert len(patches) == count and len(bevels) == strips + strips * 2 // 3
            for faces in patches:
                obj.data = mesh.copy()
                seen = _press_apart(obj.data, faces)
                _roomy(seen, strips)
                assert seen["owners"].count(seen["owners"][int(faces[0][1:])]) == len(faces)


def known_limit_of_a_rounded_junction():
    """Stated limit (G0 DD-55), not the wanted answer: the corners of a junction are read in space, and a rounded one
    takes less on the sheet. With the roof of a hexagonal prism off, five of its junctions lie apart, by name, and all of
    them have room: sewn without a look at the corners they cover nothing. At a round profile none falls."""
    islands = sys.modules[op.bridge._scaffold(bevels=True).rigidity.__module__]
    for profile, fallen in ((.7, 5), (.5, 0)):
        bm = bmesh.new()
        low, high = ([bm.verts.new((2. * cos(pi * (i + .5) / 3), 2. * sin(pi * (i + .5) / 3), z)) for i in range(6)] for z in (0., 1.6))
        for ring in (low[::-1], high, *((low[i - 1], low[i], high[i], high[i - 1]) for i in range(6))):
            bm.faces.new(ring)
        mesh, roles = _bevelled(bm, .12, 3, profile)
        roof = [f"f{p.index}" for p in mesh.polygons if p.normal.z > .999]
        assert len(roof) == 1
        for looked in (True, False):
            obj = bpy.data.objects.new("prism", mesh.copy())
            bpy.context.collection.objects.link(obj)
            bpy.context.view_layer.objects.active = obj
            with patch.object(bevel_native, "whole_mesh_roles", return_value=roles):
                with contextlib.nullcontext() if looked else patch.object(islands, "_room", return_value=True):
                    seen = _press_apart(obj.data, roof)
            plan, (text, _) = seen["plan"], seen["report"]
            sewn = Counter(c.junction_index for c in plan.binding.contacts if c.sides[0].use.chain_id in plan.topology.stitched_chain_ids)
            apart = {j.id for i, j in enumerate(plan.binding.junctions) if not sewn[i]}
            assert (len(plan.binding.junctions), len(apart)) == (12, fallen * looked) and max(sewn.values()) == 1, (profile, looked, apart)
            assert {n.split()[1] for n in plan.notes if n.startswith("BEVEL_JOIN_APART_BY_USER ")} == apart
            assert ("Bevels beside a cut lie apart: " in text) == bool(apart) and "BROKEN" not in text and not seen["over"], text


def run():
    assert bpy.app.background
    cftuv.register()
    injected()
    previous_chart(beside_a_good_wall())
    on_the_working_map()
    lone_box()
    two_cuts_at_an_inner_corner()
    every_patch_off_its_bevels()
    known_limit_of_a_rounded_junction()
    print("PARTIAL_OK")


if __name__ == "__main__":
    run()
