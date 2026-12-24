"""
Layer: tests

Rules:
- Inspect the G5 solve before any host transfer, including sites with no pin.
- Exercise cut and stitched occurrences, actual targets and accepted row evidence.
"""

from dataclasses import FrozenInstanceError, replace

import pytest

from scaffold_core.layer_5_runtime.pins import PinChange
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.cylinder_tube import make_segmented_cylinder_tube_without_caps_with_one_seam_source
from scaffold_core.tests.fixtures.planning import run_skeleton_solve
from scaffold_core.tests.fixtures.run_corner_sheets import _sheet, make_folded_cut_corner_source
from scaffold_core.tests.test_layer_5_runtime import _solve
from scaffold_core.tests.test_structural_rows import _notch


def _stitched():
    """Two faces stitched along b-e, and a detached face: two quilts."""
    points = {
        "a": (0., 0., 0.), "b": (2., 0., 0.), "c": (4., 0., 0.),
        "d": (0., 1., 0.), "e": (2., 1., 0.), "f": (4., 1., 0.),
        "g": (7., 0., 0.), "h": (8., 0., 0.), "i": (8., 2., 0.), "j": (7., 2., 0.),
    }
    faces = {"left": tuple("abed"), "right": tuple("bcfe"), "extra": tuple("ghij")}
    mesh = _sheet("sides", points, faces, (("b", "e"),))
    return run_skeleton_solve(run_pass_1_relations(run_pass_0(mesh)))


def _released(result, island_ids):
    """A transfer that keeps no pin of the islands. It records every release."""
    gone = tuple(p for p in result.vertices if p.island_id in island_ids)
    return replace(result, vertices=tuple(p for p in result.vertices if p.island_id not in island_ids),
                   pin_changes=result.pin_changes + tuple(PinChange(p, None, "RELEASED") for p in gone))


def _assert_replay(result):
    active = {(p.vertex_id, p.patch_id): p for p in result.skeleton_vertices}
    for change in result.pin_changes:
        p = change.before or change.after
        key = p.vertex_id, p.patch_id
        assert active.pop(key, None) == change.before
        if change.after is not None:
            assert (change.after.vertex_id, change.after.patch_id) == key
            active[key] = change.after
    assert set(active.values()) == set(result.vertices)


def test_self_seam_keeps_two_distinct_stations_on_oppositely_walked_sides():
    result = _solve(make_segmented_cylinder_tube_without_caps_with_one_seam_source())
    (island,) = result.constraints
    sides = [r for r in island.runs if {r.start.source_vertex_id, r.end.source_vertex_id} == {"v_a_t", "v_a_b"}]
    assert len(sides) == 2
    assert len({r.patch_chain_id for r in sides}) == 2
    assert sides[0].parent_chain_id == sides[1].parent_chain_id
    assert all(set(r.source_edge_ids) == {"e_va_top", "e_va_bot"} for r in sides)
    assert sorted(r.delta_b for r in sides) == pytest.approx([-2., 2.])
    assert abs(sides[0].start.a - sides[1].start.a) == pytest.approx(4 * 2**0.5)
    for r in sides:
        assert r.kind == "SHARED_A" and r.start.a == r.end.a
        (site,) = r.stations
        assert site.source_vertex_id == "v_a_m" and site.fraction == pytest.approx(0.5)
        face = next(f for (f, v), key in result.vertex_by_face_corner.items()
                    if v == r.start.source_vertex_id and key == r.start.vertex_id)
        assert site.vertex_id == result.vertex_by_face_corner[face, "v_a_m"]
        assert site.patch_id == result.patch_by_source_face[face]
    assert sides[0].stations[0].vertex_id != sides[1].stations[0].vertex_id


def test_missing_station_keeps_its_slot_without_borrowing_the_other_seam_side():
    ctx = run_pass_1_relations(run_pass_0(make_segmented_cylinder_tube_without_caps_with_one_seam_source()))
    fans = {key: fan for key, fan in ctx.geometry_facts.local_face_fan_facts.items()
            if not (fan.source_vertex_id == "v_a_m" and "f_ab_top" in fan.source_face_ids)}
    result = run_skeleton_solve(replace(ctx, geometry_facts=replace(ctx.geometry_facts, local_face_fan_facts=fans)))
    (island,) = result.constraints
    (lost,) = [r for r in island.runs if "UNRESOLVED_STATION" in r.issues]
    assert lost.stations == (None,)
    (other,) = [r for r in island.runs if r.parent_chain_id == lost.parent_chain_id and r.run_id != lost.run_id]
    assert other.stations[0].vertex_id == result.vertex_by_face_corner["f_da_top", "v_a_m"]


def test_stitched_sites_keep_both_origins_and_share_a_node_even_after_a_pin_release():
    result = _stitched()
    assert result.constraints == _stitched().constraints
    ends = [(c.island_id, v) for c in result.constraints for r in c.runs
            for v in (r.start, r.end) if v.source_vertex_id == "b"]
    assert len({v.patch_id for _, v in ends}) == 2
    assert len({(i, v.node_id) for i, v in ends}) == 1
    retry = _released(result, frozenset({ends[0][0]}))
    _assert_replay(retry)
    assert len(retry.vertices) < len(result.vertices)
    assert retry.constraints == result.constraints
    assert hash(retry.constraints) == hash(result.constraints)
    with pytest.raises(FrozenInstanceError):
        ends[0][1].a = 42.


@pytest.mark.parametrize("turns,solved", [((45., 45.), True), ((44., 43.), False)])
def test_bridge_retains_both_targets_even_when_the_solve_rejects_them(turns, solved):
    result = _solve(make_folded_cut_corner_source(*turns))
    (island,) = result.constraints
    (bridge,) = [r for r in island.runs if r.kind == "BRIDGE"]
    assert (bridge.delta_a, bridge.delta_b) == pytest.approx(result.skeletons[0].bridge_vector_by_run[bridge.run_id])
    assert bridge.delta_a_available is bridge.delta_b_available is solved
    if not solved:
        assert {"CONTRADICTION_A", "CONTRADICTION_B"} <= set(bridge.issues)


@pytest.mark.parametrize("stitched,already", [(True, False), (False, True)])
def test_row_preserves_both_extensions_and_interpolation_weights(stitched, already):
    ctx = _notch(stitched=stitched, skew=0.000001 if already else 0.00009)
    result = run_skeleton_solve(ctx, structural_rows=True)
    (island,) = result.constraints
    rows = island.rows_a if stitched else island.rows_b
    assert sorted((r.extension_edge_id, r.source_vertex_id) for r in rows) == [("e_e_f", "e"), ("e_g_h", "h")]
    nodes = {v.node_id: v.source_vertex_id for r in island.runs for v in (r.start, r.end)}
    for row in rows:
        assert row.already_aligned is already and row.edge_id == "e_f_g"
        assert row.face_id == "bridge" and row.patch_id == result.patch_by_source_face["bridge"]
        assert row.vertex_id == result.vertex_by_face_corner["bridge", row.source_vertex_id]
        (run,) = [r for r in island.runs if r.run_id == row.run_id]
        assert row.left == ((run.start.node_id, 1.),)
        low, high = {"e": "ai", "h": "dj"}[row.source_vertex_id]
        assert {nodes[n]: w for n, w in row.right} == pytest.approx({low: 1 / 3, high: 2 / 3})


def test_skipped_row_has_diagnostic_but_no_equation():
    result = run_skeleton_solve(_notch(warp=0.0005), structural_rows=True)
    assert result.row_diagnostics[0].startswith("ROW_SKIPPED_NONPLANAR")
    assert all(not c.rows_a and not c.rows_b for c in result.constraints)
