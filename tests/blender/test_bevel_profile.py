"""blender -b --factory-startup --python-exit-code 1 --python tests/blender/test_bevel_profile.py"""

import math
import sys
from pathlib import Path

import bmesh
import bpy

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_bevel_chains import _select
from test_bevel_faces_build import _clean, _cube, _enter_face_selection, _mesh_state, _object
from test_bevel_recognition import _bevel, _edit

import cftuv
from cftuv.bevel_native import face_plan, select_proposal
from cftuv.bevel_review import _preview


def _wall(profile=0.5):
    # After the 0.04 bevel the next panel is only 0.02 wide. Its far edge
    # turns by half a segment, just like the transition onto the true bevel.
    turn = math.radians(90 / 6 / 2)
    y = 0.04 + 0.02
    end = (-math.sin(turn), y + math.cos(turn))
    section = [(-1, 0), (0, 0), (0, y), end, (-1, end[1])]
    bm = bmesh.new()
    columns = [(bm.verts.new((x, y, 0)), bm.verts.new((x, y, 2))) for x, y in section]
    for (a, b), (c, d) in zip(columns, columns[1:] + columns[:1]):
        bm.faces.new((a, c, d, b))
    bm.faces.new([a for a, _ in reversed(columns)])
    bm.faces.new([b for _, b in columns])
    bm.normal_update()
    generated = set(bmesh.ops.bevel(
        bm, geom=[bm.edges.get(columns[1])], offset=0.04, segments=6, profile=profile,
        affect="EDGES", material=1, clamp_overlap=True, face_strength_mode="NONE",
    )["faces"])
    bm.normal_update()
    assert len(generated) == 6
    return _edit("BentWall", bm, generated)


def _refuse(obj, selected, expected):
    _select(obj, selected)
    before = _mesh_state(obj)
    assert before[2] == selected
    points, message = _preview(bpy.context)
    if expected == "BEVEL_PROFILE_CONFLICT":
        assert points[2] and "Supporting panel selected" in message, message
    else:
        assert "Incomplete strip" in message, message
    for side in ("INWARD", "OUTWARD", "BOTH"):
        plan, _, _ = face_plan(obj, side)
        assert plan.refusal == expected, (side, selected, plan)
    assert bpy.ops.hotspotuv.seam_bevel() == {"CANCELLED"}, selected
    assert _mesh_state(obj) == before, selected


def _without_seams():
    for profile in (0.25, 0.5, 0.75):
        _clean()
        obj, bm, truth = _wall(profile)
        assert not any(e.seam for e in bm.edges)
        assert select_proposal(obj, False, 0.04).faces == truth
        assert not select_proposal(obj, False, 0.03).faces
        for seed in sorted(truth):
            _select(obj, {seed})
            assert select_proposal(obj, True, 0.03).faces == truth, (profile, seed)
        bpy.ops.object.mode_set(mode="OBJECT")


def _wide_profiles():
    _clean()
    bm = _cube()
    # Three parallel, disconnected bevels on one solid, with no material,
    # seam or Face Strength hint. Keep the generated faces as ground truth.
    edges = [e for e in bm.edges if abs(e.verts[0].co.z - e.verts[1].co.z) > 1
             and not all(v.co.x > 0 and v.co.y > 0 for v in e.verts)]
    assert len(edges) == 3
    generated = bmesh.ops.bevel(
        bm, geom=edges, offset=0.30, offset_type="OFFSET", segments=3, profile=0.5,
        affect="EDGES", clamp_overlap=True, face_strength_mode="NONE",
    )["faces"]
    bm.normal_update()
    bm.faces.index_update()
    profiles = {}
    for face in generated:
        p = face.calc_center_median()
        profiles.setdefault((p.x > 0, p.y > 0), set()).add(face.index)
    first, second, control = (profiles[key] for key in ((False, False), (True, False), (False, True)))
    assert len(first) == len(second) == len(control) == 3
    obj = _object("WideProfiles", bm)
    seeds = {min(first), min(second)}
    _enter_face_selection(obj, seeds)
    bm = bmesh.from_edit_mesh(obj.data)
    assert {f.index for f in bm.faces if f.select and not f.hide} == seeds
    assert bpy.ops.hotspotuv.select_bevel_faces() == {"FINISHED"}
    selected = {f.index for f in bm.faces if f.select}
    assert selected == first | second, (seeds, selected, profiles)

    # Passing the default explicitly is a hard cap, even with valid seeds.
    _select(obj, seeds)
    before = _mesh_state(obj)
    assert bpy.ops.hotspotuv.select_bevel_faces(max_width=0.25) == {"CANCELLED"}
    assert _mesh_state(obj) == before
    # A supporting panel next to a wide profile cannot relax the default.
    support = next(f.index for f in bm.faces if f.normal.y < -0.999)
    for picked in ({support}, seeds | {support}, {f.index for f in bm.faces}):
        _select(obj, picked)
        before = _mesh_state(obj)
        assert bpy.ops.hotspotuv.select_bevel_faces() == {"CANCELLED"}
        assert _mesh_state(obj) == before
    _select(obj, set())
    assert bpy.ops.hotspotuv.select_bevel_faces(max_width=0.31) == {"FINISHED"}
    assert {f.index for f in bm.faces if f.select} == first | second | control
    bpy.ops.object.mode_set(mode="OBJECT")


def _three_way_miters():
    _clean()
    bm = _cube()
    for v in bm.verts:
        v.co.x += 1.05 * v.co.z
        v.co.y += 0.12 * v.co.z + 0.2 * v.co.x
    bm.normal_update()
    generated = _bevel(bm, bm.edges[:], "NONE", segments=6)
    obj, bm, truth = _edit("SkewBox", bm, generated)
    # Only strip faces have edges spanning an original box side.
    strips = {f.index for f in bm.faces if f.index in truth and any(e.calc_length() > 1 for e in f.edges)}
    assert len(strips) == 12 * 6 and len(truth - strips) == 8 * 27
    assert select_proposal(obj, False, 0.25).faces == truth
    _select(obj, truth)
    plan = face_plan(obj, "BOTH")[0]
    assert not plan.refusal, plan
    assert plan.split.strip == strips and plan.split.node == truth - strips
    graph = plan.split.topology
    assert len(graph.chains) == 12 and len(graph.junctions) == 8
    assert len(graph.contacts) == 24 and all(len(edges) == 6 for _, _, edges in graph.contacts)
    for group in graph.junctions:
        _select(obj, {min(group)})
        assert select_proposal(obj, True, 0.25).faces == truth
    _select(obj, truth)
    assert bpy.ops.hotspotuv.seam_bevel() == {"FINISHED"}
    # Two longitudinal rails per strip, three strip contacts per junction.
    assert sum(e.seam for e in bm.edges) == 2 * 12 + 3 * 6 * 8
    # A misclassified corner cell creates a branch. Never cut its false boundary.
    corner = next(f.index for f in bm.faces if f.index in truth - strips
                  and any(other.index in strips for e in f.edges for other in e.link_faces))
    _select(obj, {corner})
    assert bpy.ops.hotspotuv.bevel_role(role="STRIP") == {"FINISHED"}
    _select(obj, truth)
    before = _mesh_state(obj)
    assert "Branched strip" in _preview(bpy.context)[1]
    assert bpy.ops.hotspotuv.seam_bevel() == {"CANCELLED"}
    assert _mesh_state(obj) == before
    bpy.ops.object.mode_set(mode="OBJECT")


def _main():
    cftuv.register()
    _three_way_miters()
    _without_seams()
    _wide_profiles()
    _clean()
    obj, bm, truth = _wall()
    adjacent = {e.index: {f.index for f in e.link_faces} & truth for e in bm.edges}
    boundary = {i for i, faces in adjacent.items() if len(faces) == 1}
    rails = {e.index for e in bm.edges if e.index in boundary and e.calc_length() > 1}
    assert len(boundary) == 14 and len(rails) == 2
    panel, = [f.index for f in bm.faces if f.index not in truth and f.calc_area() < 0.1]
    internal = next(i for i, faces in adjacent.items() if len(faces) == 2)
    unrelated = next(i for i, faces in adjacent.items() if not faces)
    expected = boundary | {internal, unrelated}
    for gap in sorted(rails):
        for edge in bm.edges:
            edge.seam = edge.index in expected - {gap}
        bmesh.update_edit_mesh(obj.data, destructive=False)
        for seed in (None, *sorted(truth)):
            _select(obj, set() if seed is None else {seed})
            assert bpy.ops.hotspotuv.select_bevel_faces(grow=seed is not None) == {"FINISHED"}
            selected = {f.index for f in bm.faces if f.select}
            assert selected == truth, (seed, selected - truth, truth - selected)
            assert {e.index for e in bm.edges if e.seam} == expected - {gap}
        _refuse(obj, truth - adjacent[gap], "BEVEL_INTERRUPTED_STRIP")
        _refuse(obj, truth | {panel}, "BEVEL_PROFILE_CONFLICT")
        _select(obj, truth)
        plan, _, _ = face_plan(obj, "BOTH")
        assert not plan.refusal and plan.outward_sources == rails, plan
        assert "Internal seams kept 1" in _preview(bpy.context)[1]
        assert bpy.ops.hotspotuv.seam_bevel() == {"FINISHED"}
        assert {e.index for e in bm.edges if e.seam} == expected
        assert {f.index for f in bm.faces if f.select} == truth
    bm.faces.ensure_lookup_table()
    hidden = bm.faces[next(iter(adjacent[gap]))]
    hidden.hide_set(True)
    bmesh.update_edit_mesh(obj.data, destructive=False)
    _refuse(obj, truth - {hidden.index}, "BEVEL_INTERRUPTED_STRIP")
    print("BEVEL_PROFILE_BLENDER_OK", flush=True)


if __name__ == "__main__":
    _main()
