"""
Layer: 3 - Relations

Rules:
- Project oriented contacts and cut stations from the same PatchChain spans, turns and crossings.
- Do not mutate topology, ScaffoldEdges, ConnectedDirectionFamily, or directional evidence.
- Do not choose paths through branches or open closed loops without an explicit structural cut.
- Do not derive coordinates, pins, packing, feature labels, world roles, or runtime behavior.

A rail is ordered by stations. The two uses of one hinge Chain (a SHARED_CHAIN
crossing) cover the same source edges, so they form one station rather than two
consecutive members; stations connect through node crossings at trace nodes.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass
from typing import Iterable, Mapping

from scaffold_core.layer_3_relations.model import (
    ConnectedDirectionFamily,
    CrossingRecord,
    PatchChainEndpointRole,
    RelationSnapshot,
    RunEndpointJunction,
    ScaffoldRailSegment,
)
from scaffold_core.layer_3_relations.run_corners import _arriving_leaving


STATION_CROSSING_KIND = "SHARED_CHAIN"


@dataclass(frozen=True)
class MemberTraceEndpoints:
    """Trace nodes at the start and the end of one directional member."""

    start_trace_node_id: str | None
    end_trace_node_id: str | None


def _corners(relations, runs, junctions):
    """Match END to START on the same occurrence, even on a two-use loop."""
    records = defaultdict(list)
    for corner in relations.run_corner_relations:
        pair = _arriving_leaving(corner)
        if not pair:
            continue
        a, b = map(runs.get, pair)
        junction = junctions.get(corner.run_endpoint_junction_id)
        if (a and b and junction and len(corner.vertex_ids) == 1
                and a.patch_id == b.patch_id == corner.patch_id and a.loop_id == b.loop_id
                and a.end_source_vertex_id == b.start_source_vertex_id == junction.source_vertex_id
                and corner.vertex_ids[0] in junction.topology_vertex_ids):
            records[a.patch_chain_id, b.patch_chain_id, corner.vertex_ids[0]].append(corner)
    return records


def span_terminal(spans, uid, end):
    """The run at the start (0) or the end (-1) of a use, by its PatchChainSpans."""
    found = spans.get(uid)
    ids = found[end].directional_evidence_ids if found else ()
    return ids[end] if ids else None


def family_contacts(relations: RelationSnapshot):
    """The family crossings between the terminal runs of two uses: (arriving run, leaving run, crossing).

    Only a transition between the actual terminal spans is a step between uses.
    """
    runs = {e.id: e for e in relations.patch_chain_directional_evidence}
    junctions = {j.id: j for j in relations.run_endpoint_junctions}
    sources = {n.id: n.source_vertex_ids for n in relations.scaffold_nodes}
    spans = relations.patch_chain_spans
    for family in relations.connected_direction_families:
        for c in family.crossing_records:
            if c.kind == STATION_CROSSING_KIND:
                continue
            a, b = runs.get(c.first_directional_evidence_id), runs.get(c.second_directional_evidence_id)
            if (not a or not b or a.parent_chain_id == b.parent_chain_id
                    or (a.patch_chain_id, b.patch_chain_id) != (c.first_patch_chain_id, c.second_patch_chain_id)
                    or (a.patch_id, b.patch_id) != (c.first_patch_id, c.second_patch_id)):
                continue
            if c.kind == "SCAFFOLD_NODE":
                adj = relations.patch_adjacencies.get(c.patch_adjacency_id)
                if (not adj or adj.chain_id != c.shared_chain_id
                        or {a.patch_id, b.patch_id} != {adj.first_patch_id, adj.second_patch_id}):
                    continue
                vertices = sources.get(c.scaffold_node_id, ())
            elif (c.kind == "IN_PATCH_GEODESIC" and c.shared_chain_id is None and a.loop_id == b.loop_id
                  and (junction := junctions.get(c.run_endpoint_junction_id))):
                vertices = (junction.source_vertex_id,)
            else:
                continue
            for left, right in ((a, b), (b, a)):
                if (left.end_source_vertex_id == right.start_source_vertex_id in vertices
                        and left.id == span_terminal(spans, left.patch_chain_id, -1)
                        and right.id == span_terminal(spans, right.patch_chain_id, 0)):
                    yield left, right, c


class PatchChainLines:
    """Indexes over G3 records. A span belongs to one use, even at a shared station."""

    def __init__(self, relations: RelationSnapshot):
        self._relations = relations
        self.runs = {e.id: e for e in relations.patch_chain_directional_evidence}
        self.alignment_by_run = {m: a.id for a in relations.alignment_classes for m in a.member_directional_evidence_ids}
        self.spans = relations.patch_chain_spans
        self.corners = relations.run_corner_relations
        self.bridged = relations.run_bridged_corner_relations
        self.endpoints = rail_member_endpoints(relations.run_endpoint_junctions)
        self._families = relations.connected_direction_families
        self._family_of = {m: f for f in self._families for m in f.member_directional_evidence_ids}
        self._junctions = {j.id: j for j in relations.run_endpoint_junctions}
        self._read_turns = None

    @property
    def _turns(self):
        """The unique corners by use pair and vertex, read when asked (the lattice does not ask)."""
        if self._read_turns is None:
            self._read_turns = _corners(self._relations, self.runs, self._junctions)
        return self._read_turns

    def sections(self, runs, joined_chain_ids):
        """Restrict the existing families by member and hinge, keeping twins distinct.

        A crossing at a local tangent may transfer a line across a bend only
        when both uses have the same partition into directional intervals.
        """
        kept = set(joined_chain_ids)
        partitions = defaultdict(lambda: defaultdict(set))
        members = defaultdict(set)
        families = {}
        for run in runs:
            if run.parent_chain_id in kept:
                partitions[run.parent_chain_id][run.patch_chain_id].add(run.segment_indices)
            family = self._family_of.get(run.id)
            if family is not None:
                families[family.id] = family
                members[family.id].add(run.id)
        for chain, sides in partitions.items():
            if len({frozenset(intervals) for intervals in sides.values()}) > 1:
                kept.remove(chain)
        for key in sorted(members):
            yield families[key], self.endpoints, members[key], kept

    def terminal(self, uid, end):
        return span_terminal(self.spans, uid, end)

    def terminal_turns(self, before, after):
        """Match END to START on the same occurrence, even on a two-use loop."""
        pair = self.terminal(before.id, -1), self.terminal(after.id, 0)
        return tuple(c for c in self._turns.get((before.id, after.id, before.end_vertex_id), ())
                     if _arriving_leaving(c) == pair)

    @property
    def unique_turns(self):
        return {_arriving_leaving(cs[0]): cs[0] for cs in self._turns.values() if len(cs) == 1}

    def contacts(self):
        """Only a transition between the actual terminal spans is a step between uses."""
        return family_contacts(self._relations)


@dataclass(frozen=True)
class _StationRail:
    ordered_member_ids: tuple[str, ...]
    stations: tuple[tuple[str, ...], ...]
    ordered_node_ids: tuple[str, ...]
    signs: Mapping[str, int]
    branch_records: Mapping[str, tuple[str, ...]]
    is_closed_loop: bool
    diagnostics: tuple[str, ...]


def rail_member_endpoints(
    run_endpoint_junctions: tuple[RunEndpointJunction, ...],
) -> dict[str, MemberTraceEndpoints]:
    """Map each directional member to the trace nodes at its start and end."""

    starts: dict[str, str] = {}
    ends: dict[str, str] = {}
    for junction in sorted(run_endpoint_junctions, key=lambda item: item.id):
        trace_node_id = junction.anchor_scaffold_node_id or junction.id
        for member_id, role in junction.incident_run_endpoint_occurrences:
            if role is PatchChainEndpointRole.START:
                starts.setdefault(member_id, trace_node_id)
            elif role is PatchChainEndpointRole.END:
                ends.setdefault(member_id, trace_node_id)
    return {
        member_id: MemberTraceEndpoints(starts.get(member_id), ends.get(member_id))
        for member_id in sorted(set(starts) | set(ends))
    }


def cut_scaffold_rail(
    family: ConnectedDirectionFamily,
    member_endpoints: Mapping[str, MemberTraceEndpoints],
    member_ids: Iterable[str],
    kept_chain_ids: Iterable[str],
) -> tuple[ScaffoldRailSegment, ...]:
    """Cut a family's rail by a caller-supplied structural cut (DD-47 draft).

    The caller keeps a set of members (for example the runs of one island) and
    the Chains its cut keeps joined (for example the island's stitched hinges).
    A crossing survives when both members are kept and it stays in one patch or
    passes a kept Chain. Each connected piece is ordered through its stations
    like a whole rail, so a loop opens exactly where the caller cut it. A branch
    or a loop the cut leaves closed stays unordered with a diagnostic; this
    function never chooses an opening or a branch itself.
    """

    kept_members = set(member_ids)
    kept_chains = {str(chain_id) for chain_id in kept_chain_ids}
    members = sorted(member for member in family.member_directional_evidence_ids if member in kept_members)
    crossings = [
        crossing
        for crossing in family.crossing_records
        if crossing.first_directional_evidence_id in kept_members
        and crossing.second_directional_evidence_id in kept_members
        and (
            crossing.first_patch_id == crossing.second_patch_id
            or str(crossing.shared_chain_id) in kept_chains
        )
    ]
    segments: list[ScaffoldRailSegment] = []
    for piece, piece_crossings in _connected_pieces(members, crossings):
        rail = _station_rail(piece, piece_crossings, member_endpoints)
        diagnostics = list(rail.diagnostics)
        if rail.is_closed_loop:
            diagnostics.append("closed_loop")
        diagnostics.extend(f"branch:{record_id}" for record_id in sorted(rail.branch_records))
        is_ordered = not diagnostics and all(rail.signs.get(member, 0) != 0 for member in piece)
        segments.append(ScaffoldRailSegment(
            direction_family_id=family.id,
            ordered_member_directional_evidence_ids=rail.ordered_member_ids if is_ordered else tuple(piece),
            ordered_station_member_ids=rail.stations if is_ordered else tuple(sorted(rail.stations)),
            ordered_trace_node_ids=rail.ordered_node_ids,
            orientation_sign_by_member=dict(rail.signs) if is_ordered else {member: 0 for member in piece},
            is_ordered=is_ordered,
            diagnostics=tuple(diagnostics),
        ))
    return tuple(segments)


def _connected_pieces(
    members: list[str],
    crossings: list[CrossingRecord],
) -> list[tuple[list[str], list[CrossingRecord]]]:
    parents = {member: member for member in members}

    def find(member: str) -> str:
        while parents[member] != member:
            parents[member] = parents[parents[member]]
            member = parents[member]
        return member

    for crossing in crossings:
        first_root = find(crossing.first_directional_evidence_id)
        second_root = find(crossing.second_directional_evidence_id)
        if first_root != second_root:
            parents[max(first_root, second_root)] = min(first_root, second_root)
    members_by_root: dict[str, list[str]] = {}
    for member in members:
        members_by_root.setdefault(find(member), []).append(member)
    crossings_by_root: dict[str, list[CrossingRecord]] = {}
    for crossing in crossings:
        crossings_by_root.setdefault(find(crossing.first_directional_evidence_id), []).append(crossing)
    return [
        (sorted(members_by_root[root]), crossings_by_root.get(root, []))
        for root in sorted(members_by_root)
    ]


def _station_rail(
    members: list[str],
    crossings: list[CrossingRecord],
    member_endpoints: Mapping[str, MemberTraceEndpoints],
) -> _StationRail:
    """Order one connected member set through its stations.

    Stations are the members joined by SHARED_CHAIN crossings; every other
    crossing links two stations at its trace node. Branches are counted on
    stations, never on the two uses of one hinge.
    """

    parents = {member: member for member in members}

    def find(member: str) -> str:
        while parents[member] != member:
            parents[member] = parents[parents[member]]
            member = parents[member]
        return member

    for crossing in crossings:
        if crossing.kind == STATION_CROSSING_KIND:
            first_root = find(crossing.first_directional_evidence_id)
            second_root = find(crossing.second_directional_evidence_id)
            if first_root != second_root:
                parents[max(first_root, second_root)] = min(first_root, second_root)
    station_of = {member: find(member) for member in members}
    members_of: dict[str, list[str]] = {}
    for member in members:
        members_of.setdefault(station_of[member], []).append(member)

    diagnostics: list[str] = []
    links: dict[str, list[tuple[str, str | None]]] = {station: [] for station in members_of}
    for crossing in crossings:
        if crossing.kind == STATION_CROSSING_KIND:
            continue
        first_id = crossing.first_directional_evidence_id
        second_id = crossing.second_directional_evidence_id
        first_station, second_station = station_of[first_id], station_of[second_id]
        if first_station == second_station:
            diagnostics.append(f"crossing_inside_station:{first_id}:{second_id}:{crossing.kind}")
            continue
        node = crossing.scaffold_node_id or crossing.run_endpoint_junction_id
        if node is None:
            diagnostics.append(f"non_node_crossing:{first_id}:{second_id}:{crossing.kind}")
        if (second_station, node) in links[first_station]:
            continue
        links[first_station].append((second_station, node))
        links[second_station].append((first_station, node))

    branch_records: dict[str, tuple[str, ...]] = {}
    for station, station_links in sorted(links.items()):
        if len(station_links) > 2:
            branch_records[f"station:{station}"] = tuple(sorted({neighbor for neighbor, _ in station_links}))
    stations_by_node: dict[str, set[str]] = {}
    for member in members:
        endpoints = member_endpoints.get(member)
        if endpoints is None:
            continue
        for trace_node_id in (endpoints.start_trace_node_id, endpoints.end_trace_node_id):
            if trace_node_id is not None:
                stations_by_node.setdefault(trace_node_id, set()).add(station_of[member])
    for trace_node_id, station_ids in sorted(stations_by_node.items()):
        if len(station_ids) > 2:
            branch_records[f"trace_node:{trace_node_id}"] = tuple(sorted(station_ids))
    is_closed_loop = len(links) > 1 and all(len(station_links) == 2 for station_links in links.values())

    if branch_records or is_closed_loop or not members:
        return _StationRail(
            tuple(members),
            tuple(tuple(members_of[station]) for station in sorted(members_of)),
            tuple(_unordered_node_ids(tuple(members), member_endpoints)),
            {member: 0 for member in members},
            branch_records,
            is_closed_loop,
            tuple(diagnostics),
        )

    order = _station_order(links)
    if len(order) != len(links):
        diagnostics.append("disconnected_stations")
        order.extend(station for station in sorted(links) if station not in order)
    signs: dict[str, int] = {}
    ordered_nodes: list[str] = []
    for position, station in enumerate(order):
        previous_node = _link_node(links, station, order[position - 1]) if position > 0 else None
        next_node = _link_node(links, station, order[position + 1]) if position + 1 < len(order) else None
        station_members = members_of[station]
        if len(order) == 1:
            station_nodes = _orient_single_station(station_members, member_endpoints, signs, diagnostics)
        else:
            station_nodes = ()
            for member in station_members:
                endpoints = member_endpoints.get(member)
                if endpoints is None:
                    signs[member] = 0
                    diagnostics.append(f"missing_endpoints:{member}")
                    continue
                sign, member_nodes = _member_orientation(member, endpoints, previous_node, next_node, diagnostics)
                signs[member] = sign
                if not station_nodes and sign != 0:
                    station_nodes = member_nodes
        for trace_node_id in station_nodes:
            if not ordered_nodes or ordered_nodes[-1] != trace_node_id:
                ordered_nodes.append(trace_node_id)
    ordered_member_ids = tuple(member for station in order for member in members_of[station])
    return _StationRail(
        ordered_member_ids,
        tuple(tuple(members_of[station]) for station in order),
        tuple(ordered_nodes),
        signs,
        branch_records,
        False,
        tuple(diagnostics),
    )


def _station_order(links: Mapping[str, list[tuple[str, str | None]]]) -> list[str]:
    leaves = sorted(station for station, station_links in links.items() if len(station_links) <= 1)
    if not leaves:
        return []
    order: list[str] = []
    previous: str | None = None
    current: str | None = leaves[0]
    while current is not None and current not in order:
        order.append(current)
        candidates = [neighbor for neighbor, _ in links[current] if neighbor != previous]
        previous, current = current, (candidates[0] if len(candidates) == 1 else None)
    return order


def _link_node(
    links: Mapping[str, list[tuple[str, str | None]]],
    station: str,
    neighbor: str,
) -> str | None:
    for linked_station, trace_node_id in links[station]:
        if linked_station == neighbor:
            return trace_node_id
    return None


def _orient_single_station(
    station_members: list[str],
    member_endpoints: Mapping[str, MemberTraceEndpoints],
    signs: dict[str, int],
    diagnostics: list[str],
) -> tuple[str, ...]:
    """Orient the uses of one station against its first member."""

    reference = member_endpoints.get(station_members[0])
    if reference is None or reference.start_trace_node_id is None or reference.end_trace_node_id is None:
        for member in station_members:
            signs[member] = 0
            diagnostics.append(f"missing_endpoint_node:{member}")
        return ()
    forward = (reference.start_trace_node_id, reference.end_trace_node_id)
    for member in station_members:
        endpoints = member_endpoints.get(member)
        nodes = (endpoints.start_trace_node_id, endpoints.end_trace_node_id) if endpoints else (None, None)
        if nodes == forward:
            signs[member] = 1
        elif nodes == forward[::-1]:
            signs[member] = -1
        else:
            signs[member] = 0
            diagnostics.append(f"inconsistent_orientation:{member}")
    return forward


def _member_orientation(
    member_id: str,
    endpoints: MemberTraceEndpoints,
    previous_crossing_node: str | None,
    next_crossing_node: str | None,
    diagnostics: list[str],
) -> tuple[int, tuple[str, ...]]:
    start_node = endpoints.start_trace_node_id
    end_node = endpoints.end_trace_node_id
    if start_node is None or end_node is None:
        diagnostics.append(f"missing_endpoint_node:{member_id}")
        return 0, tuple(node for node in (start_node, end_node) if node is not None)

    if previous_crossing_node is None and next_crossing_node is None:
        return 1, (start_node, end_node)
    if previous_crossing_node is None:
        if next_crossing_node == end_node:
            return 1, (start_node, end_node)
        if next_crossing_node == start_node:
            return -1, (end_node, start_node)
    elif next_crossing_node is None:
        if previous_crossing_node == start_node:
            return 1, (start_node, end_node)
        if previous_crossing_node == end_node:
            return -1, (end_node, start_node)
    else:
        if previous_crossing_node == start_node and next_crossing_node == end_node:
            return 1, (start_node, end_node)
        if previous_crossing_node == end_node and next_crossing_node == start_node:
            return -1, (end_node, start_node)

    diagnostics.append(f"inconsistent_orientation:{member_id}")
    return 0, (start_node, end_node)


def _unordered_node_ids(
    ordered_member_ids: tuple[str, ...],
    endpoint_by_member_id: Mapping[str, MemberTraceEndpoints],
) -> list[str]:
    node_ids: set[str] = set()
    for member_id in ordered_member_ids:
        endpoints = endpoint_by_member_id.get(member_id)
        if endpoints is None:
            continue
        for trace_node_id in (endpoints.start_trace_node_id, endpoints.end_trace_node_id):
            if trace_node_id is not None:
                node_ids.add(trace_node_id)
    return sorted(node_ids)


