"""
Layer: tests

Rules:
- Rail cut view tests (cut_scaffold_rail over ConnectedDirectionFamily) use in-repo synthetic fixtures only.
- Tests assert Layer 3 evidence contracts, not Layer 5 solve behavior.
- Branches, loops and occurrence ambiguity must remain explicit.
"""

from __future__ import annotations

from types import SimpleNamespace

from scaffold_core.ids import SourceEdgeId
from scaffold_core.layer_3_relations.scaffold_rails import (
    MemberTraceEndpoints,
    cut_scaffold_rail,
    rail_member_endpoints,
)
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.beveled_wall_corner import make_beveled_wall_corner_source
from scaffold_core.tests.fixtures.cylinder_tube import (
    make_cylinder_tube_without_caps_with_two_seams_source,
)
from scaffold_core.tests.fixtures.extruded_cross import make_extruded_cross_source
from scaffold_core.tests.fixtures.l_corridor_tunnel import make_l_corridor_tunnel_seamed_folds_source
from scaffold_core.tests.fixtures.t_vertex_wall import make_t_vertex_wall_source
from scaffold_core.tests.fixtures.tube_with_cap import make_tube_with_cap_source


def test_l_corridor_length_rails_are_open_and_ordered() -> None:
    context = run_pass_1_relations(run_pass_0(make_l_corridor_tunnel_seamed_folds_source()))
    relations = context.relation_snapshot

    length_families = tuple(
        family
        for family in relations.connected_direction_families
        if len(family.member_directional_evidence_ids) == 3
        and _family_patch_ids(relations, family.id)
        == {"patch:seed:f_ceiling", "patch:seed:f_floor", "patch:seed:f_wall"}
    )
    assert len(length_families) == 2
    for family in length_families:
        rail = _whole_rail(relations, family)
        assert rail.is_ordered
        assert rail.diagnostics == ()
        assert len(rail.ordered_member_directional_evidence_ids) == 3
        assert rail.ordered_trace_node_ids[0] != rail.ordered_trace_node_ids[-1]
        assert set(rail.orientation_sign_by_member.values()) <= {-1, 1}


def test_two_seam_cylinder_rings_preserve_loop_ambiguity() -> None:
    context = run_pass_1_relations(run_pass_0(make_cylinder_tube_without_caps_with_two_seams_source()))
    relations = context.relation_snapshot

    ring_families = _ring_families(relations)
    assert len(ring_families) == 2
    for family in ring_families:
        rail = _whole_rail(relations, family)
        assert not rail.is_ordered
        assert rail.diagnostics == ("closed_loop",)
        assert set(rail.orientation_sign_by_member.values()) == {0}


def test_extruded_cross_side_rails_stay_distinct_and_end_where_they_start() -> None:
    context = run_pass_1_relations(run_pass_0(make_extruded_cross_source()))
    relations = context.relation_snapshot

    bottom = _family_with_member_fragment(relations, "patch:seed:f_side_0:0:1")
    top = _family_with_member_fragment(relations, "patch:seed:f_side_0:0:3")

    assert bottom.id != top.id
    for family in (bottom, top):
        rail = _whole_rail(relations, family)
        assert len(rail.ordered_member_directional_evidence_ids) == 12
        assert "closed_loop" not in rail.diagnostics
        # The two ends of the open rail are one occurrence node: nothing closes it.
        assert rail.ordered_trace_node_ids[0] == rail.ordered_trace_node_ids[-1]


def test_tube_with_cap_keeps_cap_and_side_rails_separate() -> None:
    context = run_pass_1_relations(run_pass_0(make_tube_with_cap_source()))
    relations = context.relation_snapshot

    assert not any(
        any("f_cap" in patch_id for patch_id in _family_patch_ids(relations, family.id))
        and any("f0" in patch_id for patch_id in _family_patch_ids(relations, family.id))
        for family in relations.connected_direction_families
    )
    assert len(_families_with_member_fragment(relations, "patch:seed:f_cap:0:0")) == 4


def test_fold_line_rail_is_one_station_of_both_hinge_uses() -> None:
    """The two uses of a hinge cover the same edges: one station, not two members in a row."""

    context = run_pass_1_relations(run_pass_0(make_beveled_wall_corner_source()))
    relations = context.relation_snapshot
    evidence_by_id = {item.id: item for item in relations.patch_chain_directional_evidence}

    fold_families = tuple(
        family
        for family in relations.connected_direction_families
        if len(family.member_directional_evidence_ids) == 2
        and len({evidence_by_id[member].patch_id for member in family.member_directional_evidence_ids}) == 2
        and len({
            frozenset(evidence_by_id[member].source_edge_ids)
            for member in family.member_directional_evidence_ids
        }) == 1
    )
    assert len(fold_families) == 2
    for family in fold_families:
        rail = _whole_rail(relations, family)
        assert rail.is_ordered
        assert rail.diagnostics == ()
        assert sorted(rail.orientation_sign_by_member.values()) == [-1, 1]
        assert rail.ordered_trace_node_ids[0] != rail.ordered_trace_node_ids[-1]
        (station,) = rail.ordered_station_member_ids
        assert set(station) == set(rail.ordered_member_directional_evidence_ids)


def test_rail_orders_hinge_stations_through_their_node() -> None:
    """The T-vertex wall bottom is two hinges in a line: two stations linked at w1."""

    context = run_pass_1_relations(run_pass_0(make_t_vertex_wall_source()))
    relations = context.relation_snapshot
    rail = _whole_rail(relations, _family_with_member_fragment(relations, "patch:seed:f_wall:0:1:"))
    node_by_id = {node.id: node for node in relations.scaffold_nodes}
    evidence_by_id = {item.id: item for item in relations.patch_chain_directional_evidence}

    assert rail.is_ordered
    assert rail.diagnostics == ()
    node_sources = [node_by_id[node_id].source_vertex_ids for node_id in rail.ordered_trace_node_ids]
    assert node_sources in ([("w0",), ("w1",), ("w2",)], [("w2",), ("w1",), ("w0",)])
    members = rail.ordered_member_directional_evidence_ids
    assert len(members) == 4
    for first, second in (members[:2], members[2:]):
        assert set(evidence_by_id[first].source_edge_ids) == set(evidence_by_id[second].source_edge_ids)
        assert rail.orientation_sign_by_member[first] == -rail.orientation_sign_by_member[second]
    wall_signs = {
        rail.orientation_sign_by_member[member]
        for member in members
        if "f_wall" in str(evidence_by_id[member].patch_id)
    }
    assert len(wall_signs) == 1
    # The rail names its stations, so a consumer never regroups hinge uses;
    # each station occupies one step between two consecutive trace nodes.
    assert [set(station) for station in rail.ordered_station_member_ids] == [
        set(members[:2]),
        set(members[2:]),
    ]
    endpoints = rail_member_endpoints(relations.run_endpoint_junctions)
    for index, station in enumerate(rail.ordered_station_member_ids):
        step = set(rail.ordered_trace_node_ids[index:index + 2])
        assert all(
            {endpoints[member].start_trace_node_id, endpoints[member].end_trace_node_id} == step
            for member in station
        )


def test_cut_rail_opens_a_loop_only_where_the_cut_is() -> None:
    context = run_pass_1_relations(run_pass_0(make_cylinder_tube_without_caps_with_two_seams_source()))
    relations = context.relation_snapshot
    endpoints = rail_member_endpoints(relations.run_endpoint_junctions)
    family = _ring_families(relations)[0]
    members = family.member_directional_evidence_ids
    seam_chains = sorted({str(adjacency.chain_id) for adjacency in relations.patch_adjacencies.values()})
    assert len(seam_chains) == 2

    (closed,) = cut_scaffold_rail(family, endpoints, members, seam_chains)
    assert not closed.is_ordered
    assert closed.diagnostics == ("closed_loop",)

    (opened,) = cut_scaffold_rail(family, endpoints, members, seam_chains[:1])
    assert opened.is_ordered
    assert sorted(opened.ordered_member_directional_evidence_ids) == sorted(members)
    assert [
        member for station in opened.ordered_station_member_ids for member in station
    ] == list(opened.ordered_member_directional_evidence_ids)
    assert set(opened.orientation_sign_by_member.values()) <= {-1, 1}

    halves = cut_scaffold_rail(family, endpoints, members, ())
    patch_of = {item.id: item.patch_id for item in relations.patch_chain_directional_evidence}
    assert len(halves) == 2
    assert all(half.is_ordered for half in halves)
    assert all(
        len({patch_of[member] for member in half.ordered_member_directional_evidence_ids}) == 1
        for half in halves
    )


def test_cut_rail_keeps_a_branch_unordered() -> None:
    """A station with three links never picks a continuation (DD-47 draft branch policy)."""

    family = _synthetic_family(
        _node_crossing("m0", "m1", "n1"),
        _node_crossing("m0", "m2", "n2"),
        _node_crossing("m0", "m3", "n2"),
    )
    endpoints = {
        "m0": MemberTraceEndpoints("n1", "n2"),
        "m1": MemberTraceEndpoints("n0", "n1"),
        "m2": MemberTraceEndpoints("n2", "n4"),
        "m3": MemberTraceEndpoints("n2", "n5"),
    }

    (segment,) = cut_scaffold_rail(family, endpoints, family.member_directional_evidence_ids, _all_chains(family))
    assert not segment.is_ordered
    assert "branch:station:m0" in segment.diagnostics
    assert "branch:trace_node:n2" in segment.diagnostics
    assert set(segment.orientation_sign_by_member.values()) == {0}


def test_cut_rail_lists_an_unordered_segment_by_station_id() -> None:
    """A walked path whose member cannot be oriented lists stations by id, not walk order."""

    family = _synthetic_family(_node_crossing("b", "a", "n1"), _node_crossing("a", "c", "n2"))
    endpoints = {
        "a": MemberTraceEndpoints("n9", "n2"),  # its link at n1 is not one of its ends
        "b": MemberTraceEndpoints("n0", "n1"),
        "c": MemberTraceEndpoints("n2", "n3"),
    }

    (segment,) = cut_scaffold_rail(family, endpoints, family.member_directional_evidence_ids, _all_chains(family))
    assert not segment.is_ordered
    assert segment.diagnostics == ("inconsistent_orientation:a",)
    assert segment.ordered_station_member_ids == (("a",), ("b",), ("c",))


def test_cut_rail_keeps_a_rail_that_returns_to_its_own_node_unordered() -> None:
    """A path of stations that comes back to a node it passed is not a line."""

    family = _synthetic_family(_node_crossing("a", "b", "n"), _node_crossing("b", "c", "m"))
    endpoints = {
        "a": MemberTraceEndpoints("x", "n"),
        "b": MemberTraceEndpoints("n", "m"),
        "c": MemberTraceEndpoints("m", "n"),
    }

    (segment,) = cut_scaffold_rail(family, endpoints, family.member_directional_evidence_ids, _all_chains(family))
    assert not segment.is_ordered
    assert segment.diagnostics == ("branch:trace_node:n",)


def test_cut_rail_names_the_branch_where_a_cut_hinge_parts_its_uses() -> None:
    """Cutting the T-vertex wall's right hinge leaves the floor and wall uses
    of e_w12 as two stations, and both continue the left station at w1."""

    context = run_pass_1_relations(run_pass_0(make_t_vertex_wall_source()))
    relations = context.relation_snapshot
    family = _family_with_member_fragment(relations, "patch:seed:f_wall:0:1:")
    evidence_by_id = {item.id: item for item in relations.patch_chain_directional_evidence}
    (cut_chain,) = {
        str(crossing.shared_chain_id)
        for crossing in family.crossing_records
        if crossing.kind == "SHARED_CHAIN"
        and SourceEdgeId("e_w12") in evidence_by_id[crossing.first_directional_evidence_id].source_edge_ids
    }

    (segment,) = cut_scaffold_rail(
        family,
        rail_member_endpoints(relations.run_endpoint_junctions),
        family.member_directional_evidence_ids,
        _all_chains(family) - {cut_chain},
    )
    assert not segment.is_ordered
    assert len(segment.ordered_station_member_ids) == 3
    assert [item for item in segment.diagnostics if item.startswith("branch:")] == [
        "branch:trace_node:scaffold_node:source:w1"
    ]


def _node_crossing(first: str, second: str, node: str) -> SimpleNamespace:
    return SimpleNamespace(
        kind="SCAFFOLD_NODE",
        first_directional_evidence_id=first,
        second_directional_evidence_id=second,
        first_patch_id=f"patch:{first}",
        second_patch_id=f"patch:{second}",
        shared_chain_id=f"chain:{first}:{second}",
        scaffold_node_id=node,
        run_endpoint_junction_id=None,
    )


def _synthetic_family(*crossings: SimpleNamespace) -> SimpleNamespace:
    members = sorted(
        {crossing.first_directional_evidence_id for crossing in crossings}
        | {crossing.second_directional_evidence_id for crossing in crossings}
    )
    return SimpleNamespace(
        id="family:synthetic",
        member_directional_evidence_ids=tuple(members),
        crossing_records=crossings,
    )


def _all_chains(family) -> set[str]:
    return {str(crossing.shared_chain_id) for crossing in family.crossing_records}


def _family_patch_ids(relations, family_id: str) -> set[str]:
    family = next(family for family in relations.connected_direction_families if family.id == family_id)
    return {str(patch_id) for patch_id in family.patch_ids}


def _ring_families(relations):
    """The two rim rings of the two-seam tube: four runs over both halves."""
    return tuple(
        family
        for family in relations.connected_direction_families
        if len(family.member_directional_evidence_ids) == 4
        and _family_patch_ids(relations, family.id) == {"patch:seed:f0", "patch:seed:f2"}
    )


def _whole_rail(relations, family):
    """The family's rail with every member kept and every hinge joined: no cut."""
    (rail,) = cut_scaffold_rail(
        family,
        rail_member_endpoints(relations.run_endpoint_junctions),
        family.member_directional_evidence_ids,
        _all_chains(family),
    )
    return rail


def _families_with_member_fragment(relations, member_fragment: str):
    return tuple(
        family
        for family in relations.connected_direction_families
        if any(member_fragment in member_id for member_id in family.member_directional_evidence_ids)
    )


def _family_with_member_fragment(relations, member_fragment: str):
    families = _families_with_member_fragment(relations, member_fragment)
    assert len(families) == 1
    return families[0]
