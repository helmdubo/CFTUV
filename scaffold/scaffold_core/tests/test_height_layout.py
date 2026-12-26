"""
Layer: tests

Rules:
- Use already solved UVs so placement is measured independently of unfolding.
- Check the same selection-wide datum for wall cuts, tilted objects and stacked storeys.
"""

from dataclasses import replace
from math import cos, dist, radians, sin
from types import SimpleNamespace

import pytest

from scaffold_core.layer_0_source.snapshot import MeshFaceRef, MeshVertexRef, SourceMeshSnapshot
from scaffold_core.pipeline.height_layout import make_height_layout, resolve_height_axis
from scaffold_core.pipeline.profile_rails import apply_profile_rails
from scaffold_core.pipeline.wall_cut import plan_wall_cut
from scaffold_core.tests.fixtures.detached_parallel_walls import make_detached_parallel_walls_source
from scaffold_core.tests.fixtures.capped_prism import _make_capped_prism_source, make_capped_square_prism_all_seams_source
from scaffold_core.tests.test_profile_rails import _ring, _solve


def _matrix(angle=0, factor=1, z=0):
    c, s = cos(radians(angle)) * factor, sin(radians(angle)) * factor
    return ((factor, 0., 0., 4.), (0., c, -s, 2.), (0., s, c, z), (0., 0., 0., 1.))


def _mesh(positions, faces):
    vertices = {i: MeshVertexRef(i, p) for i, p in enumerate(positions)}
    rows = {fid: MeshFaceRef(fid, tuple(loop), ()) for fid, loop in faces.items()}
    return SourceMeshSnapshot("test", vertices, {}, rows, tuple(rows))


def _result(**charts):
    # Patch IDs can be distinct inside one quilt.
    return SimpleNamespace(patch_by_source_face={f: f for f in charts},
                           assembly=SimpleNamespace(island_by_patch_id=charts))


def test_the_fill_is_guided_by_the_edges_that_are_upright_in_the_scene():
    wall, result = _wall(), _result(f0="a", f1="b")
    edges = {}
    for angle in (0, 30, 90):
        layout = make_height_layout(wall, result, mode="NEAREST", matrix_world=_matrix(angle))
        edges[angle] = {(f, frozenset(wall.faces[f].vertex_ids[i] for i in (a, b))) for f, a, b in layout.axis_edges}
    assert len(edges[0]) == 4 and edges[30] == edges[0]  # a leaning wall keeps its own direction within 45 degrees
    assert edges[90].isdisjoint(edges[0])  # a wall that lies on its back has no upright edge of its own


@pytest.mark.parametrize("angle", (0, 10))
def test_a_belt_of_walls_takes_the_direction_of_its_leaning_walls(angle):
    # The scene vertical as the axis of a leaning belt would leave it without one upright edge (CUT-8h, main at 10 degrees).
    wall, result = _wall(), _result(f0="a", f1="b")
    result.vertices = [SimpleNamespace(patch_id=f, source_vertex_id=v, island_id=i, pinned=True)
                       for f, i in (("f0", "a"), ("f1", "b")) for v in wall.faces[f].vertex_ids]
    layout = make_height_layout(wall, result, mode="NEAREST", matrix_world=_matrix(angle), wall_islands={"a", "b"})
    uv = {f: tuple(wall.vertices[v].position[::2] for v in wall.faces[f].vertex_ids) for f in ("f0", "f1")}
    _, stats = layout(uv)
    assert all(row["aligned"] for row in stats["charts"].values()), stats


def _stationed(direction):
    result = _result(f0="a", f1="b")
    result.constraints = [SimpleNamespace(island_id=i, frame="FRAME_FREE", station_axis=direction, station_origin=0.)
                          for i in ("a", "b")]
    return result


@pytest.mark.parametrize("sign", (1., -1.))
def test_stations_along_the_walls_give_the_axis_whichever_way_they_point(monkeypatch, sign):
    # 0.05 degrees off the edges: the stations were measured, so their direction wins over the vote of the edges.
    direction = (0., sign * sin(radians(.05)), sign * cos(radians(.05)))
    wall, result = _wall(), _stationed(direction)
    uv = {f: tuple((wall.vertices[v].position[0], sign * wall.vertices[v].position[2]) for v in wall.faces[f].vertex_ids)
          for f in ("f0", "f1")}
    monkeypatch.setattr("scaffold_core.pipeline.height_layout._axis", lambda *_: ((0., 0., 1.), ["HEIGHT_AXIS_AMBIGUOUS"]))
    out, stats = make_height_layout(wall, result, mode="NEAREST", matrix_world=_matrix())(uv)
    assert stats["axis"] == pytest.approx(tuple(sign * x for x in direction), abs=1e-12)
    assert stats["diagnostics"] == [] and stats["aligned"] == 2
    assert [v for _, v in out["f0"]] == pytest.approx([0., 0., 3., 3.], abs=1e-5)


def test_stations_across_the_vertical_of_the_scene_are_not_its_axis():
    # The wall lies on its back, so its stations run level.
    stats = make_height_layout(_wall(), _stationed((0., 0., 1.)), mode="NEAREST", matrix_world=_matrix(90)).measure({}, {})
    assert stats["axis"] == (0., 0., 1.)


def test_rotating_a_symmetric_box_with_its_up_axis_in_float32_keeps_its_cuts():
    from struct import pack, unpack
    from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features, run_pass_3_filters
    from scaffold_core.tests.fixtures.planning import plan_quilts
    from scaffold_core.user_filters.model import FilterOptions
    source = make_capped_square_prism_all_seams_source()
    partitions = set()
    for angle in (0, 10, 30, 45, 90):
        c, s = cos(radians(angle)), sin(radians(angle))
        def rotate(x, y, z):
            u, v = .8*x - .6*y, .6*x + .8*y
            return unpack("fff", pack("fff", u, c*v - s*z, s*v + c*z))
        vertices = {k: replace(v, position=rotate(*v.position)) for k, v in source.vertices.items()}
        before = run_pass_2_features(run_pass_1_relations(run_pass_0(replace(source, vertices=vertices))))
        context = run_pass_3_filters(before, FilterOptions(world_up=rotate(0., 0., 1.)))
        assert {c.patch_class.value for c in context.filter_snapshot.patch_classes} == {"HORIZONTAL", "VERTICAL"}
        partitions.add(frozenset(plan_quilts(context).topology.uv_cut_source_edge_ids))
    assert len(partitions) == 1


@pytest.mark.parametrize("mode", ["WORLD", "NEAREST"])
def test_tapered_strip_turns_as_one_chart_only_for_unambiguous_inverted_rows(mode):
    faces = dict(lo=(0, 1, 3, 2), hi=(2, 3, 5, 4))
    xyz = [(x * width, 0., z) for width, z in ((1., 2.), (.8, .85), (.7, 0.)) for x in (-1., 1.)]
    source = _mesh(xyz, faces)
    uv = {f: tuple((i % 2, i // 2) for i in ids) for f, ids in faces.items()}
    turned = {f: tuple((1 - x, 2 - y) for x, y in row) for f, row in uv.items()}
    result = _result(lo="A", hi="A")

    def place(data, coords):
        return make_height_layout(data, result, mode=mode, matrix_world=_matrix())(coords)

    assert place(source, uv)[0] == uv
    result.constraints = (SimpleNamespace(island_id="A", frame="STRIP"),)
    out, info = place(source, uv)
    assert out == turned
    assert info["diagnostics"][-1] == "HEIGHT_STRIP_TURNED A"
    assert info["aligned"] == 0
    assert place(source, turned)[0] == turned
    # The centre row overlaps the height interval of the last row.
    xyz[2:4] = [(-.8, 0., 0.), (.8, 0., 0.)]
    assert place(_mesh(xyz, faces), uv)[0] == uv


def _wall(shared=False):
    points = [(x, 0., z) for z in (0., 3., 3., 6.) for x in (0., 2.)]
    return _mesh(points, dict(f0=(0, 1, 3, 2), f1=(2, 3, 7, 6) if shared else (4, 5, 7, 6)))


UV = {"f0": ((34., -1.), (34., 1.), (31., 1.), (31., -1.)),
      "f1": ((12., 3.), (10., 3.), (10., 0.), (12., 0.))}


def _check_storeys(uv, height=0.75):
    for i, fid in enumerate(("f0", "f1")):
        assert [v for u, v in uv[fid]] == pytest.approx([height * i] * 2 + [height * (i + 1)] * 2)
        assert dist(uv[fid][0], uv[fid][1]) == pytest.approx(2 * height / 3)
        assert uv[fid][0][0] < uv[fid][1][0]  # No mirror.


def test_disabled_does_not_read_the_mesh_or_change_the_write_path():
    assert make_height_layout(None, None, matrix_world=None) is None


@pytest.mark.parametrize("reverse", (False, True))
@pytest.mark.parametrize("straighten", (False, True))
def test_closed_moulding_registers_all_panels_without_changing_the_fill(reverse, straighten):
    source = _ring(change=-.3, reverse=reverse)
    result, _ = apply_profile_rails(*_solve(source, straighten))
    grid, _ = apply_profile_rails(*_solve(source, True))
    initial = _wall_uv(source, grid)
    # The free fill has different widths and a longitudinal slip. Half the
    # panels also arrive with their local axes rotated a quarter turn.
    for f, row in initial.items():
        if not straighten:
            row = tuple((u + v / 4, v * (1 + int(f[1]) / 8)) for u, v in row)
        if int(f[1]) % 2:
            row = tuple((-v, u) for u, v in row)
        initial[f] = row
    layout = make_height_layout(source, result, mode="NEAREST", matrix_world=_matrix(factor=2), scale=.25)
    assert layout.mesh_scale == .5
    out, stats = layout(initial)
    assert all(c["profile_aligned"] for c in stats["charts"].values())
    levels = {}
    for f, row in out.items():
        for i, (v, (_, y)) in enumerate(zip(source.faces[f].vertex_ids, row)):
            levels.setdefault(source.vertices[v].position[2], set()).add(y)
            for j in range(i):
                assert dist(row[i], row[j]) == pytest.approx(dist(initial[f][i], initial[f][j]) / 2, abs=1.e-6)
    assert all(max(levels[z]) < min(levels[z+1]) for z in range(3))
    assert all(len(values) == 1 for values in levels.values()) == straighten
    outcomes = {o.island_id: o.status for o in result.profile_outcomes}
    assert sum(s.profile_rows is not None for s in result.constraints) == (4 if straighten else 2)
    for snapshot in result.constraints:
        assert bool(snapshot.profile_rows) == (outcomes[snapshot.island_id] == "APPLIED")
        assert bool(snapshot.reference_rows) == (outcomes[snapshot.island_id] == "SKIPPED")
        _, rows = snapshot.profile_rows or snapshot.reference_rows
        corners = {r[i] for r in (rows[0], rows[-1]) for i in (0, -1)}
        points = {v: xy for f, row in out.items()
                  if result.assembly.island_by_patch_id[result.patch_by_source_face[f]] == snapshot.island_id
                  for v, xy in zip(source.faces[f].vertex_ids, row) if v in corners}
        assert sum(y for _, y in points.values()) / 4 == pytest.approx(.75)


def test_height_ranges_that_overlap_do_not_define_shared_profile_levels():
    source = _ring()
    result, _ = apply_profile_rails(*_solve(source, True))
    options = dict(mode="WORLD", matrix_world=_matrix(angle=45))
    initial = _wall_uv(source, result)
    original = replace(result, constraints=tuple(replace(s, profile_rows=None) for s in result.constraints))
    assert (make_height_layout(source, result, **options)(initial)
            == make_height_layout(source, original, **options)(initial))


def test_free_panel_keeps_the_register_unless_a_guide_interrupts_the_family():
    source = _ring()
    plan, base, profiles = _solve(source, False)
    result, _ = apply_profile_rails(plan, replace(base, vertices=()), profiles)
    grid, _ = apply_profile_rails(*_solve(source, True))
    initial = _wall_uv(source, grid)

    def aligned(candidate):
        _, info = make_height_layout(source, candidate, mode="WORLD", matrix_world=_matrix())(initial)
        return sum(c.get("profile_aligned", False) for c in info["charts"].values())

    assert not result.vertices and aligned(result) == 4
    assert all(s.reference_rows and not s.profile_rows for s in result.constraints)
    first, *rest = base.constraints
    interrupted, _ = apply_profile_rails(plan, replace(base, constraints=(replace(first, frame="STRIP"), *rest)), profiles)
    assert aligned(interrupted) == 0
    assert not interrupted.constraints[0].reference_rows and not interrupted.constraints[0].profile_rows


def _belt(lean=.4):
    points = [(i + j * lean, 0., 3. + j) for i in range(4) for j in (0, 1)]
    points.extend(((0., 1., 0.), (1., 1., 0.), (0., 2., 0.)))
    faces = dict(a=(0, 2, 3, 1), b=(2, 4, 5, 3), c=(4, 6, 7, 5), floor=(8, 9, 10))
    uv = {f: tuple((4 - 2 * (i % 2), i // 2) for i in faces[f]) for f in "abc"}
    uv["floor"] = ((0, 0), (1, 0), (0, 1))
    anchors = (("a", 0, 1), ("a", 3, 2), ("b", 4, 5), ("c", 7, 6))
    return _mesh(points, faces), _result(a="A", b="A", c="A", floor="B"), uv, anchors


def test_belt_transfers_one_rotation_and_mean_height_without_stretching_or_mirroring():
    source, result, uv, anchors = _belt()
    # The four UV directions lean alternately about their mean. Keep each lean.
    for f in "abc":
        uv[f] = tuple((x, 3 * y + (x == 2) * (-1)**y) for x, y in uv[f])
    options = dict(matrix_world=_matrix(factor=2, z=15), mode="WORLD", scale=.25)
    before, base = make_height_layout(source, result, **options)(uv)
    assert not base["charts"]["A"]["aligned"]
    out, stats = make_height_layout(source, result, **options, belt_anchors=anchors)(uv)
    reverse = tuple((p, b, a) for p, a, b in reversed(anchors))
    assert make_height_layout(source, result, **options, belt_anchors=reverse)(uv) == (out, stats)
    assert stats["origin"] == 15 and stats["axis"] == base["axis"]
    assert stats["charts"]["B"] == base["charts"]["B"] and out["floor"] == before["floor"]
    assert stats["charts"]["A"]["belt_aligned"] and stats["charts"]["A"]["aligned"]
    assert stats["max_error"] == stats["charts"]["A"]["max_error"] == .25
    for f in "abc":
        assert out[f] == tuple((y * .5, 1.25 + (4 - x) * .5) for x, y in uv[f])


def test_belt_keeps_strict_orientation_and_rejects_contradiction():
    source, result, uv, anchors = _belt(lean=0)
    plain = make_height_layout(source, result, matrix_world=_matrix(), mode="WORLD")
    layout = make_height_layout(source, result, matrix_world=_matrix(), mode="WORLD", belt_anchors=anchors)
    assert layout(uv) == plain(uv)
    with pytest.raises(ValueError, match="BELT_HEIGHT_CONFLICT"):
        layout({**uv, "c": tuple((-x, y) for x, y in uv["c"])})


def test_belt_requires_one_chart_and_unambiguous_patch_uvs():
    source, result, uv, anchors = _belt()

    def layout(pairs):
        return make_height_layout(source, result, matrix_world=_matrix(), mode="WORLD", belt_anchors=pairs)

    for pair in (("floor", 8, 9), ("missing", 0, 1), ("a", 6, 7), ("a", 2, 3), ("a", 0, 2)):
        with pytest.raises(ValueError, match="BELT_HEIGHT_"):
            layout((pair, *anchors[1:]))(uv)
    with pytest.raises(ValueError, match="BELT_HEIGHT_AMBIGUOUS_DIRECTION"):
        layout(anchors)({**uv, "c": tuple((-x, y) for x, y in uv["c"])})
    with pytest.raises(ValueError, match="BELT_HEIGHT_INVALID_UV"):
        layout(anchors)({**uv, "a": ((float("nan"), 0), *uv["a"][1:])})
    result.patch_by_source_face["b"] = "a"
    pairs = (*anchors[:2], ("a", 4, 5), anchors[3])
    assert layout(pairs)(uv)[1]["charts"]["A"]["belt_aligned"]
    with pytest.raises(ValueError, match="BELT_HEIGHT_AMBIGUOUS_CORNER"):
        layout(pairs)({**uv, "b": tuple((x, y + 1e-10) for x, y in uv["b"])})


@pytest.mark.parametrize("mode", ["WORLD", "NEAREST"])
def test_keep_common_u_phase_and_vertical_register_despite_opposite_local_uv_axes(mode):
    callback = make_height_layout(_wall(), _result(f0="first", f1="second"), matrix_world=_matrix(z=23),
                                  mode=mode, scale=.25)
    before = UV.copy()
    uv, stats = callback(UV)
    assert (uv, stats) == callback(dict(reversed(UV.items())))
    assert UV == before
    assert stats["origin"] == 23 and stats["aligned"] == 2 and stats["max_error"] == 0
    assert stats["diagnostics"] == []
    assert uv["f0"][0][0] == uv["f1"][0][0] == 0
    _check_storeys(uv)


def test_connected_storeys_keep_their_cut_despite_identical_height_and_width():
    layout = make_height_layout(_wall(True), _result(f0="A", f1="B"), mode="WORLD", matrix_world=_matrix(), scale=.25)
    uv, stats = layout(UV)
    _check_storeys(uv)
    assert uv["f0"][3] != uv["f1"][0] and uv["f0"][2] != uv["f1"][1]
    assert stats["charts"]["B"]["shift_u"] > 0


def test_stitched_storeys_do_not_split():
    uv = {"f0": UV["f0"], "f1": ((31., -1.), (31., 1.), (28., 1.), (28., -1.))}
    layout = make_height_layout(_wall(True), _result(f0="A", f1="A"), mode="WORLD", matrix_world=_matrix(), scale=.25)
    out, stats = layout(uv)
    _check_storeys(out)
    assert stats["aligned"] == 1
    assert out["f0"][3] == out["f1"][0] and out["f0"][2] == out["f1"][1]


@pytest.mark.parametrize("bake", [False, True])
def test_nearest_uses_structure_in_world_space_for_both_rotation_paths(bake):
    source = _wall()
    matrix = _matrix(30)
    if bake:
        verts = {i: replace(v, position=(v.position[0], matrix[1][2] * v.position[2], matrix[2][2] * v.position[2]))
                 for i, v in source.vertices.items()}
        source = replace(source, vertices=verts)
        matrix = _matrix()
    up = resolve_height_axis(source, matrix_world=matrix, mode="NEAREST")
    assert up == pytest.approx((0, -.5, cos(radians(30))))
    uv, stats = make_height_layout(source, _result(f0="A", f1="B"), matrix_world=matrix,
                                    mode="NEAREST", scale=.25)(UV)
    _check_storeys(uv)
    assert stats["axis"] == up
    assert resolve_height_axis(source, matrix_world=matrix, mode="WORLD") == (0, 0, 1)


def test_non_default_up_and_uniform_scale():
    uv, stats = make_height_layout(_wall(), _result(f0="A", f1="B"), matrix_world=_matrix(90, 2),
                                    mode="NEAREST", scale=.25, up=(0, -1, 0))(UV)
    assert stats["origin"] == pytest.approx(-2.)
    _check_storeys(uv, 1.5)


def test_local_wall_uses_the_same_datum_as_the_full_selection():
    callback = make_height_layout(_wall(), _result(f1="B"), matrix_world=_matrix(), mode="WORLD", scale=.25)
    uv, stats = callback({"f1": UV["f1"]})
    assert list(uv) == ["f1"]
    assert stats["origin"] == 0
    assert min(v for _, v in uv["f1"]) == .75
    with pytest.raises(ValueError, match="HEIGHT_INVALID_UV_SCOPE"):
        callback(UV)


def test_diamond_in_an_upright_plane_needs_no_axis_parallel_edge():
    source = _mesh([(0, 0, 1), (1, 0, 0), (2, 0, 1), (1, 0, 2)], dict(f0=(0, 1, 2, 3)))
    uv = dict(f0=((3, 1), (4, 2), (3, 3), (2, 2)))
    out, stats = make_height_layout(source, _result(f0="A"), matrix_world=_matrix(), mode="NEAREST")(uv)
    assert stats["diagnostics"] == ["HEIGHT_AXIS_AMBIGUOUS"]
    assert out["f0"] == ((0, 1), (1, 0), (2, 1), (1, 2))


def test_flat_roof_keeps_its_shape_and_orientation_at_its_elevation():
    source = _mesh([(0, 0, 0), (2, 0, 0), (2, 0, 3), (0, 0, 3), (2, 2, 3), (0, 2, 3)],
                   dict(f0=(0, 1, 2, 3), f1=(3, 2, 4, 5)))
    before = ((0., 2.), (2., 2.), (2., 4.), (0., 4.))
    out, stats = make_height_layout(source, _result(f0="A", f1="B"), matrix_world=_matrix(), mode="WORLD",
                                    scale=.25)({**UV, "f1": before})
    assert out["f1"] == ((0., .5), (.5, .5), (.5, 1.), (0., 1.))
    assert stats["aligned"] == stats["unsupported"] == 1
    assert stats["diagnostics"] == ["HEIGHT_NO_UPRIGHT_EDGE B"]


@pytest.mark.parametrize("capture, face", [("004_selection", "f133"), ("005", "f8")])
def test_tied_supports_choose_the_same_world_direction_after_renumbering_and_rotation(capture, face):
    from struct import pack, unpack

    from scaffold_core.tests.test_layer_5_runtime import _load_capture, _solve as solve
    from scaffold_core.tests.test_structural_identity import _permuted

    data = _load_capture(f"artist_walls_{capture}.json")
    order = data.faces[face].vertex_ids
    ids = {v: v for v in data.vertices}
    before, placed = set(), {}
    for _ in range(3):
        fid = next(f for f, row in data.faces.items() if {ids[v] for v in row.vertex_ids} == set(order))
        result = solve(data)
        result = replace(result, patch_by_source_face={fid: result.patch_by_source_face[fid]})
        uv = _wall_uv(data, result)
        corners = [ids[v] for v in data.faces[fid].vertex_ids]
        i, j = (corners.index(v) for v in order[1:3])
        before.add(uv[fid][j][0] > uv[fid][i][0])
        for angle in (0, 30, 120, 180):
            c, s = cos(radians(angle)), sin(radians(angle))
            matrix = ((c, -s, 0., 0.), (s, c, 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))
            out, info = make_height_layout(data, result, mode="NEAREST", matrix_world=matrix)(uv)
            assert info["unsupported"] == 1
            direction = out[fid][j][0] > out[fid][i][0]
            assert direction == placed.setdefault(angle, direction)
            for k, p in enumerate(out[fid]):
                assert dist(p, out[fid][k-1]) == pytest.approx(dist(uv[fid][k], uv[fid][k-1]), abs=5e-6)
            if angle == 30:
                vertices = {v: replace(ref, position=unpack("fff", pack("fff", c*x-s*y, s*x+c*y, z)))
                            for v, ref in data.vertices.items() for x, y, z in (ref.position,)}
                rotated = replace(data, vertices=vertices)
                trial = replace(solve(rotated), patch_by_source_face=result.patch_by_source_face)
                row = make_height_layout(rotated, trial, mode="NEAREST", matrix_world=_matrix())(
                    _wall_uv(rotated, trial))[0][fid]
                assert (row[j][0] > row[i][0]) == direction
        data, ids = _permuted(data, ids)
    assert len(before) == 2
    assert placed[0] == placed[30] != placed[180]


@pytest.mark.parametrize("angle", (135, 315))
def test_diagonal_support_tie_uses_x_for_baked_and_matrix_float32_rotations(angle):
    from struct import pack, unpack

    from scaffold_core.tests.fixtures.strip_patches import _mesh as mesh
    from scaffold_core.tests.test_layer_5_runtime import _solve as solve

    points = dict(a=(2., 2., 0.), b=(2., 2.5, 0.), c=(3.5, 2.5, 0.), d=(3.5, 2., 0.))
    c, s = unpack("ff", pack("ff", cos(radians(angle)), sin(radians(angle))))
    matrix = ((c, -s, 0., 0.), (s, c, 0., 0.), (0., 0., 1., 0.), (0., 0., 0., 1.))
    baked = {k: unpack("fff", pack("fff", c*x-s*y, s*x+c*y, z)) for k, (x, y, z) in points.items()}
    for vertices, transform in ((points, matrix), (baked, _matrix())):
        source = mesh("diagonal", vertices, {"f": tuple(points)})
        result = solve(source)
        out, _ = make_height_layout(source, result, mode="NEAREST", matrix_world=transform)(_wall_uv(source, result))
        assert (out["f"][2][0] - out["f"][1][0]) * c > 0.


def test_a_level_chart_keeps_its_sign_when_the_second_leader_loses_support():
    from scaffold_core.tests.test_layer_5_runtime import _load_capture, _solve as solve

    source = _load_capture("artist_walls_004_selection.json")
    result = solve(source)
    patch = result.patch_by_source_face["f133"]
    result = replace(result, patch_by_source_face={"f133": patch})
    uv = _wall_uv(source, result)
    snapshot, = (s for s in result.constraints if s.island_id == result.assembly.island_by_patch_id[patch])
    a, b = (r for r in snapshot.runs if r.delta_a_available)
    original, _ = make_height_layout(source, result, mode="WORLD", matrix_world=_matrix())(uv)
    for change in (dict(released_kind=b.kind, kind="FREE"), dict(delta_a=b.delta_a * .99),
                   dict(line_id=a.line_id), dict(issues=("CONTRADICTION_A",))):
        runs = tuple(replace(r, **change) if r is b else r for r in snapshot.runs)
        trial = replace(result, constraints=(replace(snapshot, runs=runs),))
        out, info = make_height_layout(source, trial, mode="NEAREST", matrix_world=_matrix())(uv)
        assert out == original
        assert info["diagnostics"] == [f"HEIGHT_NO_UPRIGHT_EDGE {snapshot.island_id}"]


def test_wrong_unwrap_length_is_reported_not_silently_stretched():
    uv = {"f0": ((1., 2.), (3., 2.), (3., 4.), (1., 4.))}
    out, stats = make_height_layout(_wall(), _result(f0="A"), matrix_world=_matrix(), mode="WORLD")(uv)
    assert dist(out["f0"][0], out["f0"][3]) == 2
    assert stats["max_error"] == 1
    assert stats["diagnostics"][0].startswith("HEIGHT_RESIDUAL A ")


@pytest.mark.parametrize("end_z, mixed", [(1, True), (5, False)], ids=["u-shaped", "both-rising"])
def test_stored_uprights_report_opposing_rises_without_turning_the_chart(end_z, mixed):
    # The longer first jamb sets +V. The lintel contributes length but no height.
    xyz = [(x, y, z) for x, z in ((0, 0), (0, 3), (2, 3), (2, end_z)) for y in (0, 1)]
    faces = dict(left=(0, 1, 3, 2), top=(2, 3, 5, 4), right=(4, 5, 7, 6))
    result = _result(left="A", top="A", right="A")
    layout = make_height_layout(_mesh(xyz, faces), result, mode="NEAREST", matrix_world=_matrix())
    levels = (0, 3, 5, 7)
    uv = {f: tuple((-levels[i // 2], i % 2) for i in vs) for f, vs in faces.items()}
    out, stats = layout(uv)
    assert out == {f: tuple((y, -x) for x, y in row) for f, row in uv.items()}
    assert stats["aligned"] == 1 and stats["max_error"] == 7 - end_z
    assert ("HEIGHT_MIXED_UPRIGHTS A" in stats["diagnostics"]) is mixed


@pytest.mark.parametrize(("options", "code"), [
    ({"mode": "bad"}, "INVALID_MODE"),
    ({"matrix_world": _matrix(factor=0)}, "INVALID_TRANSFORM"),
    ({"matrix_world": _matrix(z=float("inf"))}, "INVALID_TRANSFORM"),
    ({"matrix_world": ((2, 0, 0, 0), *_matrix()[1:])}, "NON_UNIFORM_TRANSFORM"),
    ({"matrix_world": ((1, .3, 0, 0), *_matrix()[1:])}, "NON_UNIFORM_TRANSFORM"),
    ({"up": (0, 0, 0)}, "INVALID_UP"),
    ({"scale": 0}, "INVALID_SCALE"),
    ({"scale": float("nan")}, "INVALID_SCALE"),
])
def test_refusals(options, code):
    with pytest.raises(ValueError, match="^HEIGHT_" + code):
        make_height_layout(_wall(), _result(f0="A"), **{"mode": "WORLD", "matrix_world": _matrix(), **options})


def _wall_uv(source, result):
    uv_by_corner = {(v.patch_id, v.source_vertex_id): v.uv for v in result.vertices}
    return {fid: tuple(uv_by_corner[pid, v] for v in source.faces[fid].vertex_ids)
            for fid, pid in result.patch_by_source_face.items()}


@pytest.mark.parametrize("mode", ["WORLD", "NEAREST"])
@pytest.mark.parametrize("edge", ["e_v0", "e_v1"])
def test_a_tapered_development_keeps_both_sides_up_after_moving_the_cut(mode, edge):
    source = _make_capped_prism_source("ring", 8, (0, 1, 4, 5))
    vertices = dict(source.vertices)
    for key, vertex in source.vertices.items():
        x, y, z = vertex.position
        if z:
            vertices[key] = replace(vertex, position=(.97 * x, .97 * y, z))
    source = replace(source, vertices=vertices)
    result = plan_wall_cut(source, [edge]).result
    assert result.skeletons[0].frame == "DEVELOPED_STRIP"
    uv = _wall_uv(source, result)
    layout = make_height_layout(source, result, matrix_world=_matrix(), mode=mode)
    assert not layout.axis_edges
    messages = set()
    for sign in (1, -1):
        rows = {f: tuple((sign * x, sign * y) for x, y in row) for f, row in uv.items()}
        out, info = layout(rows)
        assert info["aligned"] == 0 and info["unsupported"] == 1
        messages.add(info["diagnostics"][-1].split()[0])
        for fid, (a, b, c, d) in out.items():
            assert min(a[1] - b[1], d[1] - c[1]) > .98
            old = rows[fid]
            for i, (x, y) in enumerate(out[fid]):
                assert dist((x, y), out[fid][i - 1]) == pytest.approx(dist(old[i], old[i - 1]), abs=1e-6)
    assert messages == {"HEIGHT_STRIP_TURNED", "HEIGHT_NO_UPRIGHT_EDGE"}
    # Rotate the same development until one end rises and the other falls.
    # The difference of their equal-length up vectors has opposite dot
    # products with them, so neither end can justify turning the chart.
    sides = []
    for fid, row in uv.items():
        face = source.faces[fid]
        if edge in face.edge_ids:
            i = face.edge_ids.index(edge)
            a, b = (row[0], row[1]) if i == 0 else (row[3], row[2])
            sides.append((a[0] - b[0], a[1] - b[1]))
    x, y = (a - b for a, b in zip(*sides))
    size = dist(sides[0], sides[1])
    tilted = {f: tuple(((y * u - x * v) / size, (x * u + y * v) / size) for u, v in row)
              for f, row in uv.items()}
    assert layout(tilted)[1]["diagnostics"][-1].startswith("HEIGHT_NO_UPRIGHT_EDGE ")


def test_real_local_wall_solve_preserves_stitch_coordinates_and_the_requested_cut():
    source = make_capped_square_prism_all_seams_source()
    result = plan_wall_cut(source, ["e_v0"]).result
    uv = _wall_uv(source, result)
    out, summary = make_height_layout(source, result, matrix_world=_matrix(), mode="WORLD")(uv)
    assert summary["aligned"] == 1 and summary["max_error"] < 1e-6
    by_vertex = {}
    for fid, row in out.items():
        for vid, p in zip(source.faces[fid].vertex_ids, row):
            by_vertex.setdefault(vid, set()).add(p)
    assert {v for v, points in by_vertex.items() if len(points) == 2} == set(source.edges["e_v0"].vertex_ids)


def test_distant_storeys_refuse_float32_loss_before_writing():
    source = make_detached_parallel_walls_source()
    vertices = {i: replace(v, position=(v.position[0], v.position[1], -1.e8 + v.position[2] * 16))
                if i.startswith("a") else v for i, v in source.vertices.items()}
    source = replace(source, vertices=vertices)
    layout = make_height_layout(source, _result(f_a="A", f_b="B"), mode="WORLD", matrix_world=_matrix())
    uv = {"f_a": ((0, 0), (1, 0), (1, 16), (0, 16)), "f_b": ((0, 0), (1, 0), (1, 1), (0, 1))}
    with pytest.raises(ValueError, match="HEIGHT_UV_AREA_LOST f_b"):
        layout(uv)


def test_precision_can_flatten_a_triangle_without_collapsing_any_edge():
    source = _mesh([(0, 0, -1e8), (0, 0, 0), (1, 0, 1), (2, 0, 0)], dict(f0=(0, 1, 2), f1=(1, 2, 3)))
    layout = make_height_layout(source, _result(f1="B"), mode="WORLD", matrix_world=_matrix())
    with pytest.raises(ValueError, match="HEIGHT_UV_AREA_LOST"):
        layout({"f1": ((0, 0), (1, 1), (2, 0))})


@pytest.mark.parametrize("reverse", [False, True])
def test_precision_must_not_reverse_winding_at_a_distant_datum(reverse):
    wall = ((0, -16384), (1, -16384), (1, -16383), (0, -16383))
    triangle = ((0, 0), (.5, .001), (1, .0024))
    if reverse:
        triangle = triangle[::-1]
    source = _mesh([(x, 0, z) for x, z in wall + triangle], dict(f0=(0, 1, 2, 3), f1=(4, 5, 6)))
    layout = make_height_layout(source, _result(f0="A", f1="B"), mode="WORLD", matrix_world=_matrix(), scale=.25)
    with pytest.raises(ValueError, match="HEIGHT_UV_WINDING_REVERSED f1"):
        layout({"f0": ((0, 0), (1, 0), (1, 1), (0, 1)), "f1": triangle})


def test_precision_can_collapse_an_edge_while_leaving_the_face_area_positive():
    source = _mesh([(0, 0, -1e8), (0, 0, 0), (1, 0, 0), (1, 0, 1), (1, 0, 16), (0, 0, 16)],
                   dict(f0=(0, 1, 2), f1=(1, 2, 3, 4, 5)))
    layout = make_height_layout(source, _result(f1="B"), mode="WORLD", matrix_world=_matrix())
    with pytest.raises(ValueError, match="HEIGHT_UV_EDGE_LOST"):
        layout({"f1": ((0, 0), (1, 0), (1, 1), (1, 16), (0, 16))})


def test_already_collapsed_input_is_not_a_layout_failure():
    layout = make_height_layout(_wall(), _result(f0="A"), mode="WORLD", matrix_world=_matrix())
    out, _ = layout({"f0": ((1, 0), (1, 0), (1, 3), (1, 3))})
    assert out["f0"][0] == out["f0"][1]


def test_precision_must_not_turn_an_internal_uv_cut_into_a_stitch():
    source = _mesh([(0, 0, -1e8)] + [(x, 0, z) for z in (0, 16, 32) for x in (0, 1)],
                   dict(f0=(0, 1, 2), f1=(1, 2, 4, 3), f2=(3, 4, 6, 5)))
    layout = make_height_layout(source, _result(f1="A", f2="A"), mode="WORLD", matrix_world=_matrix())
    lower = ((0, 0), (1, 0), (1, 16), (0, 16))
    with pytest.raises(ValueError, match="HEIGHT_UV_CUT_LOST"):
        layout({"f1": lower, "f2": ((0, 17), (1, 17), (1, 33), (0, 33))})
    for gap in (0, 2 ** -60):  # banks that stand apart by less than one float32 step of their edge were closed already
        out, _ = layout({"f1": ((0, -16), (1, -16), (1, 0), (0, 0)), "f2": ((0, gap), (1, 0), (1, 16), (0, 16))})
        assert out["f1"][2] == out["f2"][1] and out["f1"][3] == out["f2"][0]



def test_the_edges_of_a_belt_do_not_vote_for_another_axis_than_up():
    # The plan cut the belt against up. Long edges that lean 20 degrees carry the vote of the mesh.
    source, result, uv, anchors = _belt()
    c, s = cos(radians(20)), sin(radians(20))
    lean = _mesh([(20. + x, y, 0.) for x in (0., 9.) for y in (0., 9.)] + [(20. + x, 40. * s, 40. * c) for x in (0., 9.)], {})
    vertices = dict(source.vertices) | {100 + k: replace(v, id=100 + k) for k, v in lean.vertices.items()}
    faces = dict(source.faces) | {"far": MeshFaceRef("far", (100, 102, 105, 104), ())}
    source = replace(source, vertices=vertices, faces=faces, selected_face_ids=tuple(faces))
    options = dict(matrix_world=_matrix(), mode="NEAREST")
    assert make_height_layout(source, result, **options).measure({}, {})["axis"] != (0., 0., 1.)
    assert make_height_layout(source, result, **options, belt_anchors=anchors).measure({}, {})["axis"] == (0., 0., 1.)


def test_paired_slope_placement_is_rigid_and_independent_of_edge_subdivision():
    def place(stations, bent=False):
        size = len(stations)
        xyz = [(2*t, 0., 1 - abs(t)) for t in stations] + [(2., 1., 0.), (-2., 1., 0.)]
        mesh = _mesh(xyz, {"a": tuple(range(len(xyz)))})
        mesh = replace(mesh, faces={"a": replace(mesh.faces["a"], edge_ids=tuple(range(len(xyz))))})
        layout = make_height_layout(mesh, _result(a="ridge"), mode="WORLD", matrix_world=_matrix(),
                                    band_axes={"ridge": tuple(range(size - 1))})
        initial = tuple((t * 5**.5, float(bent and t == 0)) for t in stations)
        uv = {"a": initial + ((5**.5, 1.), (-5**.5, 1.))}
        out, info = layout(uv)
        assert info["charts"]["ridge"]["reason"] == "SLOPE_BAND_ALIGNED"
        assert all(u == out["a"][0][0] for u, _ in out["a"][:size])
        assert dist(out["a"][0], out["a"][-2]) == pytest.approx(dist(uv["a"][0], uv["a"][-2]))
        return out["a"][0], out["a"][size - 1]

    assert place((-1, 0, 1)) == place((-1, -.5, 0, 1)) == place((-1, 0, .5, 1))
    with pytest.raises(ValueError, match="SLOPE_BAND_DIVERGENT_AXES"):
        place((-1, 0, 1), bent=True)


def test_a_reversed_wall_is_visible_even_if_another_wall_dominates_the_height_fit():
    from scaffold_core.pipeline.height_layout import _wall_scales

    chart = {"fa": ("a", "b"), "fb": ("a", "b")}
    placed = {"fa": ((0., 0.), (0., .5)), "fb": ((1., .5), (1., 0.))}
    anchored = {(p, v) for p in ("A", "B") for v in ("a", "b")}
    scales = _wall_scales(chart, placed, {"a": 0., "b": 2.}, .25, {"fa": "A", "fb": "B"}, anchored)
    assert scales == {"A": 1., "B": -1.}


@pytest.mark.parametrize("off", (0., 2e-4))  # the far rail of a developed strip is not parallel to the last bit
@pytest.mark.parametrize("sign", (1, -1))
def test_two_skew_sides_can_turn_a_sideways_panel_without_rescaling(sign, off):
    source = _mesh([(0, 0, 0), (.1, 0, 0), (.1, .02, 2), (0, .02, 2)], dict(f0=(0, 1, 2, 3)))
    uv = dict(f0=((0., 0.), (0., -.1 * sign), (1.99 * sign, (off - .1) * sign), (1.99 * sign, 0.)))
    out, stats = make_height_layout(source, _result(f0="A"), matrix_world=_matrix(), mode="WORLD")(uv)
    assert stats["charts"]["A"]["reason"] == "HEIGHT_SIDES_TURNED"
    assert out["f0"][3][1] - out["f0"][0][1] == pytest.approx(1.99)
    assert out["f0"][1][0] - out["f0"][0][0] == pytest.approx(.1)


@pytest.mark.parametrize("far, end", [
    (((.1, 0, 0), (.1, 2, .02)), -.1),  # the far side is level
    (((.1, .02, 2), (.1, 0, 0)), -.1),  # and here it goes down
    (((.1, 0, 0), (.1, .02, 2)), -.2),  # here it is not along U: only the near side is, in two edges
])
def test_a_sideways_panel_is_not_turned_unless_both_sides_go_up_the_same_way(far, end):
    source = _mesh([(0, 0, 0), *far, (0, .02, 2), (0, .01, 1)], dict(f0=(0, 1, 2, 3, 4)))
    uv = dict(f0=((0., 0.), (0., -.1), (1.99, end), (1.99, 0.), (1., 1e-5)))
    out, stats = make_height_layout(source, _result(f0="A"), matrix_world=_matrix(), mode="WORLD")(uv)
    assert stats["charts"]["A"]["reason"] == "HEIGHT_NO_UPRIGHT_EDGE"
