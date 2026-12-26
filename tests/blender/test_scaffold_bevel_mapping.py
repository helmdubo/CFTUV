"""Real Seam Bevel and temporary boundaries must yield the same Object Mode UVs."""

import sys
from collections import Counter
from inspect import getmodule
from pathlib import Path
from random import Random
from unittest.mock import patch

import bmesh
import bpy
from mathutils import Vector

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_scaffold_panel import _maps  # noqa: E402
from test_bevel_faces_build import _clean, _enter_face_selection  # noqa: E402
from test_bevel_scaffold_source import _state  # noqa: E402
from test_bevel_select_faces import _modifier_bevel  # noqa: E402

import cftuv  # noqa: E402
from cftuv import bevel_faces, bevel_native, envelope_wall_cut as bridge, scaffold_bevel, scaffold_uv_operator as uv  # noqa: E402


def _cube(segments, strength):
    _clean()
    obj = _modifier_bevel("Beveled", "cube", segments, strength)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)
    layer = obj.data.uv_layers.new(name="Artist")
    layer.uv[0].vector = (0.375, -0.625)
    layer.pin[0].value = True
    settings = bpy.context.scene.hotspotuv_decal_mesh
    settings.uv_mapping_mode = "SCAFFOLD"
    return obj


def _source(obj):
    mesh = obj.data
    strength = mesh.attributes.get(bevel_faces.FACE_STRENGTH_ATTRIBUTE)
    return (_state(obj)[:3], None if strength is None else tuple(item.value for item in strength.data),
            tuple(tuple(v.co) for v in mesh.vertices), tuple(tuple(e.vertices) for e in mesh.edges),
            tuple(tuple(f.vertices) for f in mesh.polygons))


def _unwrap(obj):
    before, maps = _source(obj), _maps(obj.data)
    assert bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False) == {"FINISHED"}
    after = _maps(obj.data)
    assert _source(obj) == before and after[:-1] == maps
    assert obj.data.uv_layers.active_index == len(maps)
    return after[-1][2]


def _physical_seams(segments, native=True):
    obj = _cube(segments, "FSTR_NONE")
    _enter_face_selection(obj, set())
    assert bpy.ops.hotspotuv.select_bevel_faces() == {"FINISHED"}
    assert bpy.ops.hotspotuv.seam_bevel() == {"FINISHED"}
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    assert any(edge.use_seam for edge in obj.data.edges)
    if native:
        return _unwrap(obj)
    with patch.object(bevel_native, "whole_mesh_roles", side_effect=RuntimeError("BEVEL_NATIVE_UNAVAILABLE")) as read:
        result = _unwrap(obj)
        read.assert_called()
    return result


def _artist_cut():
    """A strip that the artist cuts along, and one of triangles, are no bevel to unwrap. With the marks of the artist the box has
    a map all the same, and the status names the faces that are laid as plain ones. The same box without marks is refused as before."""
    fit = " (their sides and ends do not fit the faces beside them)"
    for triangles, marks, strips, islands, why, refusal in (
            (False, "FSTR_ALL", 0, 9, fit, None), (True, "FSTR_ALL", 11, 3, "", None), (True, "FSTR_AFFECTED", 11, 3, "", None),
            (False, "FSTR_NONE", 0, 0, "", "QUILT_INVALID_UV"), (True, "FSTR_NONE", 0, 0, "", "TOPOLOGY_PATCH_OUTER_LOOP_COUNT")):
        obj = _cube(3, marks)
        mesh = obj.data
        strip = bevel_native.whole_mesh_roles(obj).split.topology.chains[0]
        if triangles:
            bm = bmesh.new()
            bm.from_mesh(mesh)
            bm.faces.ensure_lookup_table()
            bmesh.ops.triangulate(bm, faces=[bm.faces[f] for f in strip])
            bm.to_mesh(mesh)
            bm.free()
        else:
            edges = Counter(mesh.loops[i].edge_index for f in strip for i in mesh.polygons[f].loop_indices)
            mesh.edges[next(i for i, n in edges.items() if n == 2)].use_seam = True
        source, maps, active = _source(obj), _maps(mesh), mesh.uv_layers.active_index
        if refusal:
            try:
                bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False)
            except RuntimeError as exc:
                assert refusal in str(exc), exc
            else:
                raise AssertionError("The bevels that nobody marked are refused as before")
            assert (_source(obj), _maps(mesh), mesh.uv_layers.active_index) == (source, maps, active)
            continue
        capture = {}
        text, _ = uv._build(bpy.context, False, capture=capture)
        named = "Bevels not read, laid as plain faces: "
        assert text.startswith(f"Scaffold | {islands} islands | {named}") and text.endswith(why) and text.count(" | ") == 2, text
        binding, quality = capture["quilt_plan"].binding, capture["meta"]["quality"]
        assert len(binding.strips if binding else ()) == strips and len(quality) == islands
        assert {row["verdict"] for row in quality.values()} == {"ACCEPTED"}
        assert _source(obj) == source and _maps(mesh)[:len(maps)] == maps


def _upright_box(marks, offset=.1):
    """A cube without seams, its four upright edges beveled in two segments and marked by Blender."""
    _clean()
    assert bpy.ops.mesh.primitive_cube_add() == {"FINISHED"}
    obj = bpy.context.active_object
    bpy.context.tool_settings.mesh_select_mode = (False, True, False)
    assert bpy.ops.object.mode_set(mode="EDIT") == {"FINISHED"}
    bm = bmesh.from_edit_mesh(obj.data)
    for edge in bm.edges:
        edge.select = abs(edge.verts[0].co.z - edge.verts[1].co.z) > 1.
    bm.select_flush_mode()
    assert bpy.ops.mesh.bevel(offset=offset, segments=2, affect="EDGES", face_strength_mode=marks) == {"FINISHED"}
    assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
    return obj


def _upright_bevels_alone():
    """Only the upright edges of a box are beveled, Blender marks them, and there is no seam: the bevels alone are sound, every wall
    is broken. That is no map: the box is refused as the same one without marks, whose faces are one patch. Its maps stay."""
    for marks, reason in (("ALL", "QUILT_INVALID_UV"), ("NONE", "TOPOLOGY_PATCH_OUTER_LOOP_COUNT")):
        obj = _upright_box(marks)
        mesh = obj.data
        assert len(bevel_native.whole_mesh_roles(obj).split.topology.chains) == 4
        before = _source(obj), _maps(mesh)
        try:
            bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False)
        except RuntimeError as exc:
            assert reason in str(exc), exc
        else:
            raise AssertionError("Sound bevels alone are no map")
        assert (_source(obj), _maps(mesh)) == before


def _one_bevel_leaves():
    """The top and the bottom are cut off by seams. One upright bevel is cut along, so its halves are two bevels side by side, or
    no bevel is found and the user names one row of two a strip. What does not fit leaves by name, the map stays."""
    for marks, offset, strips in (("ALL", .1, 3), ("NEW", .3, 0)):
        obj = _upright_box(marks, offset)
        mesh = obj.data
        level = {f.index for f in mesh.polygons if abs(f.normal.z) > .9}
        faces = {}
        for f in mesh.polygons:
            for key in f.edge_keys:
                faces.setdefault(key, set()).add(f.index)
        if strips:
            left = min(bevel_native.whole_mesh_roles(obj).split.topology.chains, key=min)
        else:
            assert not bevel_native.whole_mesh_roles(obj).split.topology.chains
            left = {next(f.index for f in mesh.polygons if max(map(abs, f.normal)) < .99)}
            _enter_face_selection(obj, left)
            assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
            assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
            assert bevel_native.whole_mesh_roles(obj).split.topology.interrupted
        for edge in mesh.edges:
            edge.use_seam = bool(faces[edge.key] & level) or faces[edge.key] == left
        capture = {}
        text, _ = uv._build(bpy.context, False, capture=capture)
        assert "Bevels not read, laid as plain faces: " + ", ".join(f"f{f}" for f in sorted(left)) + " (" in text, text
        assert "BROKEN" not in text and len(capture["binding"].strips) == strips and text.startswith("Scaffold | 3 islands"), text


def _two_goes():
    """The upright edges of a box are beveled in one go, or two and then the other two; the top and the bottom are cut off by seams.
    Blender marks every face beside no new bevel strong, so the first two bevels have no mark left. They are a guess, as on a mesh
    without marks, and the last two are bevels by their marks. Strong faces alone, set by hand, say nothing of a bevel."""
    for goes, how, known, broken in (("ALL", "", 4, 0), ("ALL ALL", "", 2, 0), ("ALL NONE", "", 2, 0), ("NONE ALL", "", 2, 0),
                                     ("ALL", "joined", 4, 1), ("ALL", "strong", 0, 1), ("NONE", "", 0, 1)):
        _clean()
        bm = bmesh.new()
        bmesh.ops.create_cube(bm, size=2.)
        marks = bm.faces.layers.int.new(bevel_faces.FACE_STRENGTH_ATTRIBUTE)
        for go, mode in enumerate(goes.split()):
            edges = [e for e in bm.edges if min(abs(c) for v in e.verts for c in v.co) == 1. and e.verts[0].co.z != e.verts[1].co.z]
            if " " in goes and not go:
                edges = [e for e in edges if e.verts[0].co.x == e.verts[0].co.y]
            bmesh.ops.bevel(bm, geom=edges, offset=.1, offset_type="OFFSET", segments=2, profile=.5, affect="EDGES",
                            face_strength_mode=mode)
        for face in bm.faces:
            if how == "strong":
                face[marks] = 16384
            for edge in face.edges:
                edge.seam |= abs(face.normal.z) > .9
        mesh = bpy.data.meshes.new("Two goes")
        bm.to_mesh(mesh)
        bm.free()
        obj = bpy.data.objects.new("Two goes", mesh)
        bpy.context.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        if how == "joined":  # with the same box without marks
            other = obj.copy()
            other.data = mesh.copy()
            other.data.attributes.remove(other.data.attributes[bevel_faces.FACE_STRENGTH_ATTRIBUTE])
            other.location.x = 10.
            bpy.context.collection.objects.link(other)
            other.select_set(True)
            assert bpy.ops.object.join() == {"FINISHED"}
        case = goes, how
        found = bevel_native.whole_mesh_roles(obj)
        chains = found.split.topology.chains
        said = [chain for chain in chains if chain <= found.marked]
        assert (len(chains), len(said)) == (8 if how == "joined" else 4, known) and found.marked == frozenset().union(*said), case
        assert {*map(frozenset, scaffold_bevel.asked(obj))} == {*map(frozenset, said)}, case  # Pick and Detach take a whole strip
        capture = {}
        text, _ = uv._build(bpy.context, False, capture=capture)
        strips = capture["binding"].strips if capture["binding"] else ()
        assert {frozenset(int(f[1:]) for f in s.patch.source_face_ids) for s in strips} == {*map(frozenset, said)}, (case, text)
        assert text.count("BROKEN") == broken, (case, text)


def level_box(noise=0.):
    """A box 4 x 1 x 3 on the ground, its upright and upper edges beveled in two segments. The seams of the artist lie on the
    borders of the bevels, on the lower edges and around the box at half its height, over the four upright bevels too."""
    bm = bmesh.new()
    low, high = ([bm.verts.new((x * 2., y * .5, z)) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))] for z in (0., 3.))
    bm.faces.new(low[::-1])
    bm.faces.new(high)
    for i in range(4):
        bm.faces.new((low[i], low[i - 3], high[i - 3], high[i]))
    bmesh.ops.bevel(bm, geom=[e for e in bm.edges if any(v.co.z > 1. for v in e.verts)], offset=.05, offset_type="OFFSET",
                    segments=2, profile=.5, affect="EDGES", material=1)
    bmesh.ops.bisect_plane(bm, geom=[*bm.verts, *bm.edges, *bm.faces], plane_co=(0., 0., 1.5), plane_no=(0., 0., 1.))
    for edge in bm.edges:
        a, b = (v.co.z for v in edge.verts)
        sides = sorted(face.material_index for face in edge.link_faces)
        edge.seam = abs(a - 1.5) + abs(b - 1.5) < 1e-6 or sides == [0, 1] or sides == [0, 0] and max(a, b) < 1e-6
    shift = Random(2)
    for vert in bm.verts:
        vert.co += Vector([shift.uniform(-noise, noise) for _ in range(3)])
    mesh = bpy.data.meshes.new("Level")
    for name in ("Wall", "Bevel"):
        mesh.materials.append(bpy.data.materials.new(name))
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("Level", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def _cut_across():
    """The artist parts the upright bevels level: every piece is read and sewn to its wall, the seam between two stays cut.
    A seam across one of the two segments alone parts nothing, and the program refuses its network."""
    for missing in (0, 1):
        _clean()
        obj = level_box()
        mesh = obj.data
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        bevel = {f.index for f in mesh.polygons if f.material_index}
        sides = {}
        for f in bevel:
            for i in mesh.polygons[f].loop_indices:
                sides.setdefault(mesh.loops[i].edge_index, set()).add(f)
        level = sorted(e for e, faces in sides.items() if len(faces) == 2 and mesh.edges[e].use_seam)
        assert len(level) == 8
        for edge in level[:missing]:
            mesh.edges[edge].use_seam = False
        with patch.object(uv, "_verify", wraps=uv._verify) as verify:
            _unwrap(obj)
        _, _, plan, result, info, *_ = verify.call_args.args
        if missing:
            assert plan.binding is None and len(result.assembly.islands) == 4
            continue
        assert {row["verdict"] for row in info["quality"].values()} == {"ACCEPTED"}
        assert (len(plan.binding.strips), len(plan.binding.junctions), len(result.assembly.islands)) == (12, 4, 3)
        assert {int(f[1:]) for s in plan.binding.strips for f in s.patch.source_face_ids} < bevel
        assert {f"e{e}" for e in level} <= set(result.uv_cut_source_edge_ids)
        ends = [side for s in plan.binding.strips for side in s.start + s.end if int(side.edge_id[1:]) in level]
        assert len(ends) == 16 and all(side.neighbor for side in ends)


def _house(target, x, segments, *levels, foot=True, split=None, over=False):
    """A house 4 x 4 x 6 with a bevel on every edge, seams of the artist around it at the levels, added to the target.
    split: a level without a seam between two of them, and below it one face of a bevel in two triangles. over: the bevel of the
    upper edges is laid later, a ring over the ends of the upright ones, with the seam between them."""
    bm = bmesh.new()
    bmesh.ops.create_cube(bm, size=1.)
    for vert in bm.verts:
        vert.co = vert.co.x * 4. + x, vert.co.y * 4., vert.co.z * 6. + 3.
    first = [e for e in bm.edges if min(v.co.z for v in e.verts) < 1. and (foot or max(v.co.z for v in e.verts) > 1.) or not over]
    bmesh.ops.bevel(bm, geom=first, offset=.1 if over else .05, segments=segments, profile=.5, affect="EDGES", material=1)
    if over:
        top = [e for e in bm.edges if all(v.co.z > 6. - 1e-6 for v in e.verts)]
        bmesh.ops.bevel(bm, geom=top, offset=.02, segments=2, profile=.5, affect="EDGES", material=1)
    for level in (*levels, *((split,) if split else ())):
        bmesh.ops.bisect_plane(bm, geom=[*bm.verts, *bm.edges, *bm.faces], plane_co=(0., 0., level), plane_no=(0., 0., 1.), dist=1e-6)
    for edge in bm.edges:
        edge.seam = (any(all(abs(v.co.z - level) < 1e-5 for v in edge.verts) for level in levels)
                     or len({face.material_index for face in edge.link_faces}) == 2)
    if split:
        faces = [f for f in bm.faces if f.material_index and levels[0] < f.calc_center_median().z < split]
        bmesh.ops.triangulate(bm, faces=[max(faces, key=lambda f: f.calc_center_median().x + f.calc_center_median().y)])
    mesh = bpy.data.meshes.new("House")
    bm.to_mesh(mesh)
    bm.free()
    target.from_mesh(mesh)
    bpy.data.meshes.remove(mesh)


def _unread_pieces():
    """A piece between two seams that is not read is left out alone. The strips beside it are read, and so is the other house."""
    for house, strips, nodes, unread in (
            (dict(segments=2), 24, 16, 0),
            (dict(segments=3, levels=(2., 2.06)), 28, 16, 4),  # shorter than wide: its sides are taken for its ends
            (dict(segments=2, levels=(2., 3.), split=2.5), 31, 16, 1),
            (dict(segments=4, levels=(5.98,), over=True), 20, 12, 1)):  # the ends of four strips at the side of a ring
        _clean()
        bm = bmesh.new()
        _house(bm, 0., 2)
        alone = len(bm.faces)
        _house(bm, 10., house.pop("segments"), *house.pop("levels", ()), **house)
        mesh = bpy.data.meshes.new("Houses")
        for name in ("Wall", "Bevel"):
            mesh.materials.append(bpy.data.materials.new(name))
        bm.to_mesh(mesh)
        bm.free()
        obj = bpy.data.objects.new("Houses", mesh)
        bpy.context.collection.objects.link(obj)
        bpy.context.view_layer.objects.active = obj
        obj.select_set(True)
        found = bevel_native.whole_mesh_roles(obj).split.topology
        with patch.object(uv, "_verify", wraps=uv._verify) as verify:
            _unwrap(obj)
        _, _, plan, _, info, *_ = verify.call_args.args
        binding = plan.binding
        case = strips, nodes, len(found.chains)
        assert (len(binding.strips), len(binding.junctions), len(found.chains) - len(binding.strips)) == (strips, nodes, unread), case
        whole = [min(int(f[1:]) for f in s.patch.source_face_ids) < alone for s in binding.strips]
        assert sum(whole) == 12 and {row["verdict"] for row in info["quality"].values()} == {"ACCEPTED"}, (case, info["quality"])


def _exclude_a_strip(segments):
    """Bevel Review, Exclude, on one upright strip of a box without seams. The strip is one patch with its two walls then.
    The other bevels of its corners stay, also with one of them named, and Auto gives the first map again."""
    obj = _cube(segments, "FSTR_NONE")
    split = bevel_native.whole_mesh_roles(obj).split
    upright = [chain for chain in split.topology.chains
               if all(abs(obj.data.polygons[f].normal.z) < 1e-6 for f in chain)]
    level = next(chain for chain in split.topology.chains if chain not in upright)
    first = _unwrap(obj)
    assert len(upright) == 4

    def told(role, faces):
        _enter_face_selection(obj, faces)
        assert bpy.ops.hotspotuv.bevel_role(role=role) == {"FINISHED"}
        assert bpy.ops.object.mode_set(mode="OBJECT") == {"FINISHED"}
        capture = {}
        text, _ = uv._build(bpy.context, False, capture=capture)
        assert not any(note.startswith("BEVEL_JOIN_APART") for note in capture["quilt_plan"].notes)
        assert "BROKEN" not in text and "Overlapping" not in text, text
        return len(capture["binding"].strips), len(capture["binding"].junctions)

    for named in (False, True):
        if named:
            told("STRIP", level)
        for chain in upright:
            assert told("EXCLUDE", chain) == (11, 8) and told("AUTO", chain) == (12, 8)
    told("AUTO", level)
    for layer in [layer for layer in obj.data.uv_layers if layer.name != "Artist"]:
        obj.data.uv_layers.remove(layer)
    assert _unwrap(obj) == first


def _joined_roles(api, context, binding, result):
    # Read the exact binding supplied by the operator, with no second mesh analysis.
    roles = getmodule(api.bind_bevels).bevel_chain_roles(context, binding)
    assert Counter(r.role.value for r in roles) == {"STRIP_SIDE": 24, "STRIP_END": 24, "JUNCTION_CONTACT": 24}
    assert {(r.strip_index, r.slot, r.edge_ids) for r in roles if r.role.value == "STRIP_SIDE"} == {
        (i, slot, tuple(s.edge_id for s in rail)) for i, strip in enumerate(binding.strips)
        for slot, rail in (("RAIL_A", strip.rail_a), ("RAIL_B", strip.rail_b))
    }
    contacts = {r.use.id: r for r in roles if r.role.value == "JUNCTION_CONTACT"}
    sewn = Counter()
    for end in (r for r in roles if r.role.value == "STRIP_END"):
        node = contacts.pop(end.opposite.id)
        assert node.opposite is end.use and end.opposite is node.use
        assert end.use.patch_id == binding.strips[end.strip_index].patch.id
        assert node.use.patch_id == binding.junctions[node.junction_index].id
        assert (node.strip_index, node.junction_index, node.slot) == (end.strip_index, end.junction_index, end.slot)
        assert len(end.edge_ids) == 3 and set(end.edge_ids) == set(node.edge_ids)
        stitched = end.use.chain_id in result.stitched_chain_ids
        assert all((edge not in result.uv_cut_source_edge_ids) == stitched for edge in end.edge_ids)
        if stitched:
            sewn[node.use.patch_id] += 1
    assert not contacts and sewn == Counter(p.id for p in binding.junctions)
    assert len(result.assembly.islands) == 3


def _joined_and_rejected():
    baseline = _physical_seams(3, native=False)
    obj = _cube(3, "FSTR_ALL")
    api = bridge._scaffold(bevels=True)
    with patch.object(bridge, "_scaffold", return_value=api):
        with (patch.object(api, "prepare_quilts", wraps=api.prepare_quilts) as planner,
              patch.object(api, "measure", wraps=api.measure) as readback):
            joined = _unwrap(obj)
            assert joined != baseline
            planner.assert_called_once()
            readback.assert_called_once()
            assert len(readback.call_args.args[2]) == 3
            _joined_roles(api, *planner.call_args.args, readback.call_args.args[1])
        # A late rejection must abort without another solve or map.
        mesh = obj.data
        before = _source(obj), _maps(mesh), mesh.uv_layers.active_index
        for reason in ("BEVEL_JOIN_BROKEN_EDGE", "UNRELATED_FAILURE"):
            with (patch.object(api, "measure", side_effect=ValueError(reason)) as readback,
                  patch.object(api, "solve_quilts", wraps=api.solve_quilts) as solve,
                  patch.object(api, "stage", wraps=api.stage) as stage):
                try:
                    bpy.ops.hotspotuv.unwrap_scaffold(straighten_strips=False)
                except RuntimeError as exc:
                    assert reason in str(exc)
                else:
                    raise AssertionError("Validation errors must abort the transaction")
                assert readback.call_count == solve.call_count == stage.call_count == 1
            assert (_source(obj), _maps(mesh), mesh.uv_layers.active_index) == before
        assert obj.mode == "OBJECT"
        assert (_source(obj), _maps(mesh), mesh.uv_layers.active_index) == before


if __name__ == "__main__":
    assert bpy.app.background and "--factory-startup" in sys.argv and not bpy.data.filepath
    cftuv.register()
    try:
        for segments in (1, 3):
            expected = _physical_seams(segments)
            for mode in ("FSTR_NONE", "FSTR_NEW", "FSTR_ALL"):
                assert _unwrap(_cube(segments, mode)) == expected, (segments, mode)
        _artist_cut()
        _upright_bevels_alone()
        _two_goes()
        _one_bevel_leaves()
        _cut_across()
        _unread_pieces()
        for segments in (1, 3):
            _exclude_a_strip(segments)
        _joined_and_rejected()
    finally:
        _clean()
        cftuv.unregister()
    print("SCAFFOLD_BEVEL_MAPPING_OK")
