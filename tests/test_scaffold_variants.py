"""Layer: host field validation. Synthetic loop triangles and operator readback only."""

from dataclasses import replace
from math import inf, nextafter
from types import SimpleNamespace as NS

import pytest

from tools import blender_scaffold_variants as field


def test_relation_signature_observes_two_banks_and_ignores_a_cyclic_origin():
    def tables(start, kind, twin_face="f1", bank="f0"):
        ring = ["v0", "v1", "v2"]
        order = ring[start:] + ring[:start]
        t = NS(patches={0: NS(source_face_ids=["f0", "f1"])},
               patch_chains={k: NS(chain_id=0) for k in "ab"})
        g = NS(chain_facts={0: NS(source_vertex_run=order + order[:1])},
               patch_chain_facts={k: NS(segment_side_face_ids=[f] * 3)
                                  for k, f in zip("ab", ("f0", twin_face))})
        p = NS(first_run_id="r", second_run_id="r", kind=NS(value=kind))
        r = NS(patch_chain_directional_evidence=[NS(id="r", patch_chain_id="a")], run_endpoint_junctions=[
                   NS(id="n", source_vertex_id="v0")], line_lattice=NS(node_relations={"n": [p]}), patch_chain_spans={})
        c = NS(topology_snapshot=t, geometry_facts=g, relation_snapshot=r, source_snapshot=NS(
            faces={"f0": NS(vertex_ids=ring), "f1": NS(vertex_ids=ring[::-1])}))
        level = NS(sites=[NS(patch=0, vertex="v0", face=bank)])
        plan = NS(context=c, station_plans=[NS(levels=[level])], topology=NS(assembly=NS(decisions=[])))
        result = NS(vertex_by_face_corner={("f0", "v0"): 0, ("f1", "v0"): 1})
        return field.relation_tables(plan, range(2), range(3), result)

    first = tables(0, "ORTHOGONAL")
    assert tables(2, "ORTHOGONAL") == first
    assert tables(2, "OBLIQUE")["nodes"] != first["nodes"]
    assert tables(0, "ORTHOGONAL", "f0")["uses"] != first["uses"]
    assert tables(0, "ORTHOGONAL", bank="f1")["levels"] != first["levels"]


XYZ = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)]
FACES = [(0, 1, 2), (0, 2, 3)]
UV = [(0, 0), (1, 0), (1, 1), (2, 0), (3, 1), (2, 1)]


def split():
    return field.sample(XYZ, FACES, list(enumerate(FACES)), UV, ["a", "b"], [0, 1], range(4), .25)


def test_level_readback_respects_the_face_occurrence_on_a_cut():
    sites = [NS(patch="p", face="f0", vertex="v0"), NS(patch="p", face="f1", vertex="v2")]
    plan = NS(station_plans=[NS(levels=[NS(sites=sites)], declined=(("SLIT_CONTACT", sites),))])
    pin = NS(pinned=True, patch_id="p", vertex_id="a")
    result = NS(vertices=[pin], vertex_by_face_corner={("f0", "v0"): "a", ("f1", "v2"): "b"})
    uv = {(0, 0): (0., 0.), (1, 0): (1., 1.), (1, 2): (1., .0005)}
    assert field.station_coverage(plan, result, uv, .25) == dict(
        groups=1, with_free_site=1, exact=0, declined=1, reasons={"SLIT_CONTACT": 1}, max_mm=2.)


def report():
    return dict(errors=[], quilts=19, max_abs_seam_v_mm=.2, max_seam_spread_mm=.2)


@pytest.mark.parametrize(("tag", "metric", "limit"), [
    ("subdiv", "max_abs_seam_v_mm", .2), ("rotz33", "max_seam_spread_mm", .2),
    ("rotQ1", "max_intra_island_mm", .03), ("rotC4", "max_intra_island_mm", .2),
    ("permL37", "max_intra_island_mm", .2), ("objrotz33", "max_intra_island_mm", .2),
])
def test_facade_limits_are_inclusive_and_the_next_float_fails(tag, metric, limit):
    row = {**report(), metric: limit}
    assert field.regressions(tag, row) == []
    assert field.regressions(tag, {**row, metric: nextafter(limit, inf)}) == [metric]
    del row[metric]
    assert field.regressions(tag, row) == [metric]


def test_quilt_count_is_exact_even_when_every_measurement_is_within_budget():
    for count in (18, 20):
        assert field.regressions("base", dict(report(), quilts=count, max_intra_island_mm=0)) == ["quilts"]


def test_permuted_faces_rotated_corners_and_cut_banks_survive_island_renumbering():
    faces = [(0, 1, 2), (3, 0, 2)]
    vertices = [2, 3, 0, 1]
    # Original face 1 moved by (0, 2), original face 0 by (-1, 0).
    moved = [(3, 3), (2, 3), (2, 2), (0, 0), (0, 1), (-1, 0)]
    other = field.sample([XYZ[i] for i in vertices], faces, list(enumerate(faces)), moved,
                         ["b2", "a2"], [1, 0], vertices, .25)
    assert other.uv[1, 0] == (2, 2) and other.uv[0, 0] == (-1, 0)
    assert field.delta(split(), other) == dict(max_raw_mm=8000, max_intra_island_mm=0)
    assert field.winding(other.uv, split().triangles) == (0, 0)


def test_translation_has_one_vote_per_vertex_but_every_occurrence_is_checked():
    base = replace(split(), islands={0: "a", 1: "a"})
    shifted = {key: (x + (key[1] == 0), y) for key, (x, y) in base.uv.items()}
    assert field.delta(base, replace(base, uv=shifted))["max_intra_island_mm"] == 3000
    shifted[1, 0] = (4, 0)
    assert field.delta(base, replace(base, uv=shifted))["max_intra_island_mm"] == 7000


def test_seam_level_uses_signed_differences_on_both_banks_and_excludes_boundaries():
    uv = {(0, 0): (5, 0), (1, 0): (0, .25), (0, 2): (3, .5), (1, 2): (3, 0)}
    assert field.seam_levels(FACES, {(0, 2), (0, 1)}, [7, 8], uv, .25) == dict(
        paired_seams=1, paired_edges=1, max_abs_seam_v_mm=2000, max_seam_spread_mm=3000)
    with pytest.raises(ValueError, match="seam"):
        field.seam_levels(FACES, {(1, 3)}, [7, 8], uv, .25)


def test_full_matrix_rejects_an_off_diagonal_flip_even_when_both_own_tessellations_pass():
    # A concave UV quad is valid only on the first diagonal.
    def quad(tris, uv):
        return field.sample(XYZ, [range(4)], [(0, tri) for tri in tris], uv, [0], [0], range(4), 1)

    base = quad(FACES, [(0, 0), (1, 0), (.3, .3), (0, 1)])
    alt = quad([(1, 2, 3), (1, 3, 0)], [(0, 0), (1, 0), (1, 1), (0, 1)])
    rows = {tag: report() for tag in field.CASES}
    samples = dict.fromkeys(field.CASES, base)
    samples["rotQ1"] = alt
    result = field.compare(rows, samples)["flips_by_UV_then_triangulation"]
    assert all(result[tag][tag] == 0 for tag in samples)
    assert result["base"]["rotQ1"] == 1 and result["rotQ1"]["base"] == 0
    assert rows["base"]["errors"] == ["winding:rotQ1"]
    assert rows["rotQ1"]["errors"] == ["max_intra_island_mm"]
    assert result["subdiv"] == {"subdiv": 0} and result["rotz33"] == {"rotz33": 0}
    assert len(result["base"]) == len(field.EQUIVALENT) == 10


def test_only_source_degenerate_triangles_are_excluded_and_uv_collapses_fail():
    xyz = XYZ[:3] + [(2, 2, 0)]
    data = field.sample(xyz, FACES, list(enumerate(FACES)), [(0, 0)] * 6, [0, 1], [0, 1], range(4), 1)
    assert len(data.triangles) == 1
    assert field.winding(data.uv, data.triangles) == (0, 1)
    rows = {tag: report() for tag in field.CASES}
    matrix = field.compare(rows, {"base": data})["collapses_by_UV_then_triangulation"]
    assert matrix["base"]["base"] == 1
    assert {"winding:base", "missing:rotQ1"} <= set(rows["base"]["errors"])


def test_missing_corners_wrong_face_triangle_counts_and_changed_partitions_fail():
    with pytest.raises(ValueError):
        field.sample(XYZ, FACES, list(enumerate(FACES)), UV[:-1], [0, 1], [0, 1], range(4), .25)
    with pytest.raises(ValueError, match="triangulation"):
        field.sample(XYZ, FACES, [(0, FACES[0])] * 2, UV, [0, 1], [0, 1], range(4), .25)
    base = split()
    with pytest.raises(ValueError, match="partition"):
        field.delta(base, replace(base, islands={0: "a", 1: "a"}))
    with pytest.raises(ValueError, match="coverage"):
        field.delta(base, replace(base, uv={}))


@pytest.mark.parametrize("bad", [(1, 2, 3), (3, 3, 3), (3, 2, 0)])
def test_quad_requires_an_oriented_partition_even_if_every_corner_occurs(bad):
    tris = [(0, (0, 1, 2)), (0, bad)]
    with pytest.raises(ValueError, match="triangle|triangulation"):
        field.sample(XYZ, [range(4)], tris, UV[:4], [0], [0], range(4), 1.)


def test_correct_total_triangle_count_cannot_hide_the_wrong_quilt():
    tris = [(0, (0, 1, 2)), (0, (0, 2, 3)), (1, (0, 2, 3))]
    records = {"a": dict(triangles=2), "b": dict(triangles=1)}
    assert field._triangle_counts_match(records, ["a", "b"], tris)
    assert not field._triangle_counts_match(records, ["b", "a"], tris)


def test_rebuilding_variants_requires_visible_faces_without_explicit_bevel_inputs():
    mesh = NS(polygons=[NS(hide=False)], attributes={"unrelated": object()})
    field._preflight(mesh)
    mesh.polygons[0].hide = True
    with pytest.raises(ValueError, match="hidden"):
        field._preflight(mesh)
    mesh.polygons[0].hide = False
    for name in ("__mod_weightednormals_faceweight", "cftuv_bevel_role"):
        mesh.attributes = {name: object()}
        with pytest.raises(ValueError, match=name):
            field._preflight(mesh)


def test_failed_operator_still_captures_mesh_triangles_and_uv_before_rollback():
    layers = NS(keys=lambda: (), active=None)
    mesh = NS(uv_layers=layers, loop_triangles=[NS(polygon_index=3, vertices=[1, 5, 6])])

    def reject(*args):
        raise RuntimeError("QUILT_INVALID_UV")

    operator = NS(_verify=reject, _working=lambda _: None)

    def unwrap(*, straighten_strips):
        assert straighten_strips is False
        layers.active = NS(uv=[NS(vector=p) for p in UV[:3]])
        try:
            operator._verify(None, mesh, None, None, {})
        finally:
            layers.active = None

    row = dict(errors=[])
    _, _, uv, triangles = field._observe(unwrap, operator, mesh, False, row)
    assert row["errors"] == ["QUILT_INVALID_UV", "rejected"]
    assert uv == UV[:3] and triangles == [(3, (1, 5, 6))]
    assert layers.active is None and operator._verify is reject


def test_source_readback_excludes_the_new_layer_and_copies_old_buffers_and_selection():
    layer = NS(name="Original", active_render=True, uv=[NS(vector=[0., 1.])])
    pin = NS(value=True)
    mesh = NS(as_pointer=lambda: 17, vertices=[NS(select=False, co=XYZ[0])], edges=[], polygons=[],
              uv_layers=[layer], attributes={".pn.Original": NS(data=[pin])})
    obj = NS(as_pointer=lambda: 8, matrix_world=[[1, 0], [0, 1]], data=mesh)
    ctx = NS(mode="OBJECT", selected_objects=[obj], view_layer=NS(objects=NS(active=obj)))

    def read():
        return field._source(ctx, obj, {"Original"})

    original = read()
    mesh.uv_layers.append(NS(name="Scaffold"))
    assert read() == original and set(mesh.attributes) == {".pn.Original"}
    pin.value = False
    assert read()["maps"] != original["maps"]
    pin.value = True
    layer.uv[0].vector[0] = .25
    assert read()["maps"] != original["maps"]
    layer.uv[0].vector[0] = 0.
    assert read() == original
    obj.data = NS(**{**vars(mesh), "as_pointer": lambda: 19})
    assert read() != original
    obj.data = mesh
    obj.matrix_world[0][0] = -1
    assert read()["world"] != original["world"]
    ctx.selected_objects.clear()
    ctx.view_layer.objects.active = None
    mesh.vertices[0].select = True
    assert all(read()[k] != original[k] for k in ("selected", "active", "elements"))
