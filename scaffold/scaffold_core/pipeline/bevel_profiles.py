"""
Layer: pipeline

Rules:
- Read confirmed strip roles and the existing ladder profiles from rail A to B.
- Follow the neighbouring use in the support's own loop at each port.
- Preserve every signed turn. No angle threshold, joining decision or solve.
"""

from collections import defaultdict
from dataclasses import dataclass
from math import isfinite, pi

from scaffold_core.ids import PatchId, SourceEdgeId, SourceVertexId
from scaffold_core.layer_1_topology.model import PatchChain
from scaffold_core.pipeline.bevel_binding import BevelBinding, BevelChainKind, BevelTransition, bevel_transitions
from scaffold_core.pipeline.context import PipelineContext


@dataclass(frozen=True)
class BevelPort:
    use: PatchChain
    endpoint: str
    source_vertex_id: SourceVertexId
    rail: PatchChain
    inner_turns: tuple[float, ...] | None = ()


@dataclass(frozen=True)
class BevelProfile:
    strip_id: PatchId
    slot: str
    ports: tuple[BevelPort, ...]
    turns: tuple[float, ...]
    status: str
    junction_id: PatchId | None
    edge_ids: tuple[SourceEdgeId, ...]
    end_use: PatchChain | None = None


def _measured_edges(context, use):
    """A positive fan sum can hide a zero edge. Check the requested range by physical ID."""
    facts = context.geometry_facts.chain_facts.get(use.chain_id)
    if facts is None:
        return set()
    return {s.source_edge_id for s in facts.segments
            if isfinite(s.length) and s.length > 0 and any(s.direction) and all(map(isfinite, s.direction))}


def _inner_turns(context, fans, use, endpoint, vertex):
    facts = context.geometry_facts.chain_facts.get(use.chain_id)
    chain = context.topology_snapshot.chains.get(use.chain_id)
    measured = _measured_edges(context, use)
    edges = chain.source_edge_ids[::use.orientation_sign] if chain else ()
    end = 0 if endpoint == "START" else -1
    if not edges or edges[end] not in measured:
        raise ValueError("PORT_DEGENERATE")
    if not measured.issuperset(edges) or len(facts.source_vertex_run) != len(edges) + 1:
        return None
    run = facts.source_vertex_run[::use.orientation_sign]
    if run[end] != vertex:
        return None
    try:
        return tuple(_angle(fans, use.patch_id, v) - pi for v in run[1:-1])
    except ValueError:
        # The profile at the end is still measured. Only the evidence for
        # crossing the rest of this support use is unavailable.
        return None


def _port(context, roles, vertex, fans):
    topology = context.topology_snapshot
    # The two ends of a belt span must still address one and the same support use.
    if len(roles) != 1:
        raise ValueError("RAIL_UNRESOLVED")
    role = roles[0]
    rail = role.opposite
    if not _measured_edges(context, rail).issuperset(role.edge_ids):
        raise ValueError("RAIL_DEGENERATE")

    # G1 orients each occurrence by the winding of its patch. The use before
    # the rail arrives at its start, the one after leaves from its end.
    first, last = topology.vertices.get(rail.start_vertex_id), topology.vertices.get(rail.end_vertex_id)
    if first is None or last is None:
        raise ValueError("PORT_UNRESOLVED")
    start = vertex in first.source_vertex_ids
    end = vertex in last.source_vertex_ids
    loop = topology.loops[rail.loop_id].patch_chain_ids
    if (start == end or len(loop) < 2 or not 0 <= rail.position_in_loop < len(loop)
            or loop[rail.position_in_loop] != rail.id):
        raise ValueError("PORT_UNRESOLVED")
    neighbour = loop[(rail.position_in_loop + (-1 if start else 1)) % len(loop)]
    use = topology.patch_chains.get(neighbour)
    if (use is None or use.patch_id != rail.patch_id or use.loop_id != rail.loop_id or use.chain_id == rail.chain_id
            or (use.end_vertex_id if start else use.start_vertex_id)
            != (rail.start_vertex_id if start else rail.end_vertex_id)):
        raise ValueError("PORT_UNRESOLVED")
    endpoint = "END" if start else "START"
    turns = _inner_turns(context, fans, use, endpoint, vertex)
    return BevelPort(use, endpoint, vertex, rail, turns)


def _angle(fans, patch, vertex):
    values = fans.get((patch, vertex), ())
    if len(values) != 1 or not isfinite(values[0]) or values[0] <= 0:
        raise ValueError("FAN_UNRESOLVED")
    return values[0]


def _measure(context, transition, slot, edges, fans):
    strip = transition.strip
    terminal = getattr(transition, slot.lower())
    if not terminal or tuple(e for r in terminal for e in r.edge_ids) != edges:
        raise ValueError("PROFILE_UNRESOLVED")
    if any(not _measured_edges(context, r.use).issuperset(r.edge_ids) for r in terminal):
        raise ValueError("PROFILE_DEGENERATE")
    if not transition.supported:
        raise ValueError("RAIL_UNRESOLVED")
    if not transition.whole(slot):
        contact = any(r.slot == slot for r in transition.contacts)
        raise ValueError("CONTACT_UNRESOLVED" if contact else "PROFILE_UNRESOLVED")

    # The caller can swap rails and reverse the column order independently.
    # Reuse G3's complete end walk, including interior vertices of a long use.
    reading = strip.reading
    step = 1 if strip.rail_a[0].edge_id in reading.rail_a_source_edge_ids else -1
    paths = [reading.profile_vertex_ids[i][::step] for i in (0, -1) if reading.profile_edge_ids[i][::step] == edges]
    if len(paths) != 1 or len(paths[0]) != len(edges) + 1 or len(set(paths[0])) != len(paths[0]):
        raise ValueError("PROFILE_UNRESOLVED")
    path = paths[0]
    ports = (_port(context, transition.rail_a, path[0], fans),
             _port(context, transition.rail_b, path[-1], fans))
    angles = [_angle(fans, strip.patch.id, v) for v in path]
    for i, port in zip((0, -1), ports):
        angles[i] += _angle(fans, port.rail.patch_id, port.source_vertex_id)
    junction = terminal[0].opposite.patch_id if terminal[0].junction_index is not None else None
    # A measured profile can span several uses.
    # Expose an occurrence only for a whole end in support traversal order.
    end = terminal[0].use
    order = 1 if ports[0].endpoint == "END" else -1
    if (len(terminal) != 1 or end.patch_id != strip.patch.id
            or context.topology_snapshot.chains[end.chain_id].source_edge_ids[::end.orientation_sign] != edges[::order]):
        end = None
    return BevelProfile(strip.patch.id, slot, ports, tuple(a - pi for a in angles),
                        "MEASURED", junction, edges, end)


def bevel_profiles(context: PipelineContext, binding: BevelBinding, *, roles=None) -> tuple[BevelProfile, ...]:
    """Report both ends in binding order. An unresolved end cannot connect two supports."""
    if roles is not None:
        roles = tuple(roles)
        if any(type(r.strip_index) is not int or not 0 <= r.strip_index < len(binding.strips)
               for r in roles if r.role is not BevelChainKind.JUNCTION_BOUNDARY):
            raise ValueError("BEVEL_PROFILE_STRIP_INDEX")
    return transition_profiles(context, bevel_transitions(context, binding, roles=roles))


def transition_profiles(context: PipelineContext, transitions: tuple[BevelTransition, ...]) -> tuple[BevelProfile, ...]:
    """Read the same whole-slot evidence as the semantic graph and seam planner."""
    if not transitions:
        return ()
    fans = defaultdict(list)
    for fan in context.geometry_facts.local_face_fan_facts.values():
        fans[fan.patch_id, fan.source_vertex_id].append(fan.interior_angle_sum)

    records = []
    for transition in transitions:
        strip = transition.strip
        for slot, sides in (("START", strip.start), ("END", strip.end)):
            edges = tuple(s.edge_id for s in sides)
            try:
                if strip.reading.is_closed:
                    raise ValueError("RING")
                records.append(_measure(context, transition, slot, edges, fans))
            except ValueError as exc:
                records.append(BevelProfile(strip.patch.id, slot, (), (), str(exc), None, edges))
    return tuple(records)
