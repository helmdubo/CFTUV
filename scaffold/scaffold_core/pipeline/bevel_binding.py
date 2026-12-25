"""
Layer: pipeline

Rules:
- Bind confirmed groups to existing patches, uses and optional ladder readings.
- Project the bound strip slots and junction contacts onto their oriented uses.
- No classification, segmentation or feature decisions. Fail on partial or
  ambiguous matches. Preserve caller order and refer to the original facts.
"""

from collections import defaultdict
from dataclasses import dataclass
from enum import Enum
from math import dist

from scaffold_core.ids import SourceEdgeId
from scaffold_core.layer_1_topology.build import selected_edge_incidence, selected_face_ids
from scaffold_core.layer_1_topology.model import Patch, PatchChain
from scaffold_core.layer_1_topology.queries import patch_chains_in_loop
from scaffold_core.layer_3_relations.model import PatchQuadLadderReading
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.layer_4_features.bevel_boundaries import seam_network, strip_boundary
from scaffold_core.layer_4_features.model import BevelBoundary, BevelEvidenceSource, BoundBevelRole
from scaffold_core.pipeline.context import PipelineContext


@dataclass(frozen=True)
class SideBinding:
    edge_id: SourceEdgeId
    use: PatchChain
    opposite: PatchChain | None
    neighbor: Patch | None


@dataclass(frozen=True)
class StripBinding:
    patch: Patch
    reading: PatchQuadLadderReading | BevelBoundary
    rail_a: tuple[SideBinding, ...]
    rail_b: tuple[SideBinding, ...]
    start: tuple[SideBinding, ...]
    end: tuple[SideBinding, ...]


@dataclass(frozen=True)
class ContactBinding:
    """One external pair. BOTH retains the strip's START sides followed by its END sides."""

    strip_index: int
    junction_index: int
    end: str
    sides: tuple[SideBinding, ...]


@dataclass(frozen=True)
class BevelBinding:
    strips: tuple[StripBinding, ...]
    junctions: tuple[Patch, ...]
    contacts: tuple[ContactBinding, ...]
    feature_roles: tuple[BoundBevelRole, ...] = ()
    excluded_borders: frozenset[str] = frozenset()  # the three answers of `excluded_borders`
    excluded_places: frozenset[str] = frozenset()
    excluded_patches: frozenset[str] = frozenset()

    @property
    def joined_junctions(self):
        """A standalone junction is boundary evidence but has no join request."""
        active = {c.junction_index for c in self.contacts}
        return tuple(p for i, p in enumerate(self.junctions) if i in active)


class BevelChainKind(str, Enum):
    STRIP_SIDE = "STRIP_SIDE"
    STRIP_END = "STRIP_END"
    FREE_END = "FREE_END"
    JUNCTION_CONTACT = "JUNCTION_CONTACT"
    JUNCTION_BOUNDARY = "JUNCTION_BOUNDARY"


@dataclass(frozen=True)
class BevelChainRole:
    """A use may cover multiple slots. The edge range follows the bound strip on both sides."""

    use: PatchChain
    opposite: PatchChain | None
    edge_ids: tuple[SourceEdgeId, ...]
    role: BevelChainKind
    slot: str
    strip_index: int | None
    junction_index: int | None


@dataclass(frozen=True)
class BevelTransition:
    """Bound slots retain partial evidence. Only whole rails have corresponding stations."""

    strip: StripBinding
    rail_a: tuple[BevelChainRole, ...]
    rail_b: tuple[BevelChainRole, ...]
    start: tuple[BevelChainRole, ...]
    end: tuple[BevelChainRole, ...]
    contacts: tuple[BevelChainRole, ...]
    whole_slots: frozenset[str]
    stations: tuple[tuple[SideBinding, SideBinding], ...]
    supported: bool

    def whole(self, slot: str) -> bool:
        return slot in self.whole_slots


_SLOTS = ("RAIL_A", "RAIL_B", "START", "END")


def _contact_slots(binding):
    slots = {}
    for contact in binding.contacts:
        i, j = contact.strip_index, contact.junction_index
        if (type(i) is not int or type(j) is not int
                or not 0 <= i < len(binding.strips) or not 0 <= j < len(binding.junctions)):
            raise ValueError(f"BEVEL_JOIN_INCOMPLETE strip={i} junction={j}")
        strip = binding.strips[i]
        ends = {"START": strip.start, "END": strip.end}
        expected = []
        for slot in ("START", "END") if contact.end == "BOTH" else (contact.end,):
            if not ends.get(slot) or (i, slot) in slots:
                raise ValueError(f"BEVEL_JOIN_CONTACT strip={i} slot={slot}")
            slots[i, slot] = j
            expected.extend(ends[slot])
        if len(contact.sides) != len(expected) or any(a is not b for a, b in zip(contact.sides, expected)):
            raise ValueError(f"BEVEL_JOIN_CONTACT strip={i} junction={j}")
    return slots


def _use_groups(sides):
    groups = defaultdict(list)
    for side in sides:
        groups[side.use.id].append(side)
    return groups.values()


def _side_ranges(topology, patch, sides):
    for group in _use_groups(sides):
        use, other = group[0].use, group[0].opposite
        chain = topology.chains.get(use.chain_id)
        edges = tuple(s.edge_id for s in group)
        covered = set(edges)
        if (use.patch_id != patch.id or topology.patch_chains.get(use.id) is not use
                or chain is None or len(covered) != len(edges) or not covered.issubset(chain.source_edge_ids)
                or (other is not None and (topology.patch_chains.get(other.id) is not other
                                           or other.chain_id != use.chain_id
                                           or other.orientation_sign == use.orientation_sign))
                or any(s.use is not use or s.opposite is not other
                       or (s.neighbor.id if s.neighbor else None) != (other.patch_id if other else None)
                       for s in group)):
            raise ValueError(f"BEVEL_JOIN_PARTIAL_SIDE {patch.id} {use.chain_id}")
        yield use, other, edges


def bevel_chain_roles(context: PipelineContext, binding: BevelBinding) -> tuple[BevelChainRole, ...]:
    """Read the binding before any join policy. A free end can still have an ordinary neighbour."""

    topology = context.topology_snapshot
    if topology is None:
        raise ValueError("BEVEL_BIND_CONTEXT missing topology")
    contacts = _contact_slots(binding)
    junctions = {patch.id: j for j, patch in enumerate(binding.junctions)}
    roles, covered = [], defaultdict(set)
    for i, strip in enumerate(binding.strips):
        for slot in _SLOTS:
            j = contacts.get((i, slot))
            for use, other, edges in _side_ranges(topology, strip.patch, getattr(strip, slot.lower())):
                if (junctions.get(other.patch_id) if other else None) != j:
                    raise ValueError(f"BEVEL_JOIN_CONTACT strip={i} slot={slot}")
                if j is not None and covered[other.id].intersection(edges):
                    raise ValueError(f"BEVEL_JOIN_CONTACT strip={i} slot={slot}")
                if covered[use.id].intersection(edges):
                    raise ValueError(f"BEVEL_JOIN_PARTIAL_SIDE {strip.patch.id} {use.chain_id}")
                covered[use.id].update(edges)
                if j is None:
                    role = BevelChainKind.STRIP_SIDE if slot in ("RAIL_A", "RAIL_B") else BevelChainKind.FREE_END
                    roles.append(BevelChainRole(use, other, edges, role, slot, i, None))
                else:
                    roles.append(BevelChainRole(use, other, edges, BevelChainKind.STRIP_END, slot, i, j))
                    roles.append(BevelChainRole(other, use, edges, BevelChainKind.JUNCTION_CONTACT, slot, i, j))
                    covered[other.id].update(edges)

    # A junction can have perimeter beyond its contacts, including an ordinary seam.
    incidence = None
    for j, patch in enumerate(binding.junctions):
        for loop in patch.loop_ids:
            for use in patch_chains_in_loop(topology, loop):
                if use.patch_id != patch.id:
                    raise ValueError(f"BEVEL_BIND_EDGE_USE patch={patch.id} chain={use.chain_id}")
                run = topology.chains[use.chain_id].source_edge_ids[::use.orientation_sign]
                edges = tuple(e for e in run if e not in covered[use.id])
                if not edges:
                    continue
                if incidence is None:
                    incidence = build_chain_patch_chain_incidence_index(topology)
                others = [u for u in incidence[use.chain_id] if u is not use]
                if len(others) > 1:
                    raise ValueError(f"BEVEL_BIND_EDGE_USE patch={patch.id} chain={use.chain_id}")
                roles.append(BevelChainRole(use, others[0] if others else None, edges,
                                            BevelChainKind.JUNCTION_BOUNDARY, "", None, j))
    return tuple(roles)


def exact_patches(groups, owner):
    used = set()
    for i, faces in enumerate(groups):
        if not isinstance(faces, frozenset) or not faces or not faces <= owner.keys():
            raise ValueError(f"BEVEL_BIND_FACE_SCOPE group={i}")
        if used.intersection(faces):
            raise ValueError(f"BEVEL_BIND_OVERLAP group={i}")
        used.update(faces)
        patch = owner[min(faces)]
        if any(owner[f] is not patch for f in faces):
            raise ValueError(f"BEVEL_BIND_PATCH_SPLIT group={i}")
        if faces != frozenset(patch.source_face_ids):
            raise ValueError(f"BEVEL_BIND_PATCH_PARTIAL group={i} patch={patch.id}")
        yield patch


def _ordered_slots(reading, rails):
    """Orient all four expected slots together, even when a supplied side is incomplete."""

    kind, a, b, start, end = rails
    if reading.is_closed != (kind == "RING"):
        return None
    x, y = reading.rail_a_source_edge_ids, reading.rail_b_source_edge_ids
    p, q = reading.end_a_source_edge_ids, reading.end_b_source_edge_ids
    u, v = reading.rail_a_patch_chain_ids, reading.rail_b_patch_chain_ids
    s, t = reading.end_a_patch_chain_ids, reading.end_b_patch_chain_ids
    if (a and a[0] in y) or (not a and b and b[0] in x):
        x, y, u, v = y, x, v, u
        p, q = p[::-1], q[::-1]
    if reading.is_closed:
        if start or end or not a or a[0] not in x:
            return None
        i = x.index(a[0])
        x, y = x[i:] + x[:i], y[i:] + y[:i]
        if (a, b) != (x, y):
            x, y = x[:1] + x[:0:-1], y[:1] + y[:0:-1]
    elif start == q or end == p:
        x, y, p, q, s, t = x[::-1], y[::-1], q, p, t, s
    return (x, y, p, q), (u, v, s, t)


def _match(reading, rails):
    ordered = _ordered_slots(reading, rails)
    return ordered[1] if ordered and rails[1:] == ordered[0] else None


def _whole_slot(top, incidence, sides, records, mirrors, slot, junction):
    """All ranges must name whole, unique occurrences and their exact reciprocal sides."""
    if not records or len(mirrors) != (len(records) if junction is not None else 0):
        return False
    expected = (BevelChainKind.STRIP_SIDE if slot in ("RAIL_A", "RAIL_B") else
                BevelChainKind.FREE_END if junction is None else BevelChainKind.STRIP_END)
    groups = _use_groups(sides)
    if len(groups) != len(records):
        return False
    for i, (group, role) in enumerate(zip(groups, records)):
        use, other = role.use, role.opposite
        chain = top.chains[group[0].use.chain_id]
        peers = incidence[chain.id]
        if (role.role is not expected or role.junction_index != junction
                or any(s.use is not use or s.opposite is not other for s in group)
                or role.edge_ids != tuple(s.edge_id for s in group)
                or len(role.edge_ids) != len(chain.source_edge_ids)
                or set(role.edge_ids) != set(chain.source_edge_ids)
                or len(peers) != (1 if other is None else 2)
                or any(p is not use and p is not other for p in peers)):
            return False
        if mirrors:
            mirror = mirrors[i]
            if (mirror.use is not other or mirror.opposite is not use
                    or mirror.edge_ids != role.edge_ids or mirror.junction_index != junction):
                return False
    return True


def bevel_transitions(context: PipelineContext, binding: BevelBinding) -> tuple[BevelTransition, ...]:
    """Keep strip order and the caller's station direction, independent of role enumeration."""
    if not binding.strips:
        return ()
    top = context.topology_snapshot
    if top is None:
        raise ValueError("BEVEL_BIND_CONTEXT missing topology")
    incidence = build_chain_patch_chain_incidence_index(top)
    junctions = _contact_slots(binding)
    bevels = {s.patch.id for s in binding.strips} | {p.id for p in binding.junctions}
    by_slot = defaultdict(list)
    for role in bevel_chain_roles(context, binding):
        if role.role is not BevelChainKind.JUNCTION_BOUNDARY:
            by_slot[role.strip_index, role.slot, role.role is BevelChainKind.JUNCTION_CONTACT].append(role)

    result = []
    for i, strip in enumerate(binding.strips):
        sides = tuple(getattr(strip, slot.lower()) for slot in _SLOTS)
        edges = tuple(tuple(s.edge_id for s in side) for side in sides)
        ordered = _ordered_slots(strip.reading, ("RING" if strip.reading.is_closed else "OPEN", *edges))
        order = {e: j for row in edges for j, e in enumerate(row)}

        def station(r):
            return order.get(r.edge_ids[0], -1) if r.edge_ids else -1

        whole, slots, contacts = set(), [], []
        for k, slot in enumerate(_SLOTS):
            records = tuple(sorted(by_slot[i, slot, False], key=station))
            mirrors = sorted(by_slot[i, slot, True], key=station)
            slots.append(records)
            contacts.extend(mirrors)
            if (ordered and edges[k] == ordered[0][k] and {r.use.id for r in records} == set(ordered[1][k])
                    and _whole_slot(top, incidence, sides[k], records, mirrors, slot, junctions.get((i, slot)))):
                whole.add(slot)
        stations = tuple(zip(strip.rail_a, strip.rail_b, strict=True)) if {"RAIL_A", "RAIL_B"} <= whole else ()
        supported = bool(stations) and all(r.opposite and r.opposite.patch_id not in bevels
                                           for r in slots[0] + slots[1])
        result.append(BevelTransition(strip, *slots, tuple(contacts), frozenset(whole), stations, supported))
    return tuple(result)


def _ring_phase(context, boundary):
    """With no end or ladder to anchor a ring, require unique reciprocal nearest edge centres."""
    top, facts = context.topology_snapshot, context.geometry_facts
    if facts is None:
        return False
    centres = {s.source_edge_id: tuple((x + y) / 2 for x, y in zip(s.start_position, s.end_position))
               for k in boundary.rail_a_patch_chain_ids + boundary.rail_b_patch_chain_ids
               for s in facts.chain_facts[top.patch_chains[k].chain_id].segments}
    a, b = boundary.rail_a_source_edge_ids, boundary.rail_b_source_edge_ids
    for left, right in ((a, b), (b, a)):
        for x, y in zip(left, right):
            distance = dist(centres[x], centres[y])
            if any(dist(centres[x], centres[z]) <= distance for z in right if z != y):
                return False
    return True


def _reading(context, patch, readings, rails):
    if not isinstance(rails, tuple) or len(rails) != 5 or rails[0] not in ("OPEN", "RING"):
        raise ValueError(f"BEVEL_BIND_RAILS patch={patch.id}")
    if not all(isinstance(side, tuple) and all(isinstance(e, str) for e in side) for side in rails[1:]):
        raise ValueError(f"BEVEL_BIND_RAILS patch={patch.id}")
    edges = rails[1] + rails[2] + rails[3] + rails[4]
    if not rails[1] or not rails[2] or len(edges) != len(set(edges)):
        raise ValueError(f"BEVEL_BIND_RAILS patch={patch.id}")
    if not readings:
        perimeter = strip_boundary(context.topology_snapshot, context.source_snapshot, patch, rails)
        if not perimeter or (perimeter.is_closed and not _ring_phase(context, perimeter)):
            raise ValueError(f"BEVEL_BIND_BOUNDARY_MISMATCH patch={patch.id}")
        return perimeter, _match(perimeter, rails)
    matches = [(r, uses) for r in readings if (uses := _match(r, rails)) is not None]
    if len(matches) != 1:
        code = "AMBIGUOUS" if matches else "MISMATCH"
        raise ValueError(f"BEVEL_BIND_LADDER_{code} patch={patch.id} matches={len(matches)}")
    return matches[0]


def _side(patch, edges, expected, uses, adjacent, topology):
    bound = []
    for edge in edges:
        both = uses[edge]
        own = [use for use in both if use.patch_id == patch.id]
        if (len(own) != 1 or len(both) > 2
                or sorted(use.patch_id for use in both) != sorted(adjacent.get(edge, ()))):
            raise ValueError(f"BEVEL_BIND_EDGE_USE patch={patch.id} edge={edge}")
        use = own[0]
        opposite = next((other for other in both if other is not use), None)
        if opposite and (opposite.chain_id != use.chain_id or opposite.orientation_sign == use.orientation_sign):
            raise ValueError(f"BEVEL_BIND_OPPOSITE patch={patch.id} edge={edge}")
        neighbor = topology.patches[opposite.patch_id] if opposite else None
        bound.append(SideBinding(edge, use, opposite, neighbor))
    if {side.use.id for side in bound} != set(expected):
        raise ValueError(f"BEVEL_BIND_SIDE_USES patch={patch.id} edges={edges}")
    return tuple(bound)


def _contacts(contacts, strips, junctions, adjacent):
    strip_index = {s.patch.id: i for i, s in enumerate(strips)}
    junction_index = {p.id: i for i, p in enumerate(junctions)}
    shared = defaultdict(set)
    for edge, owners in adjacent.items():
        if len(owners) < 2:
            continue
        strip_ids = {strip_index[p] for p in owners if p in strip_index}
        node_ids = {junction_index[p] for p in owners if p in junction_index}
        if len(node_ids) > 1:  # two strips meet here end to end: a rail beside a bevel is refused before
            raise ValueError(f"BEVEL_BIND_GROUP_SPLIT edge={edge}")
        if strip_ids and node_ids:
            shared[strip_ids.pop(), node_ids.pop()].add(edge)
    for k, entry in enumerate(contacts):
        if not isinstance(entry, tuple) or len(entry) != 3:
            raise ValueError(f"BEVEL_BIND_CONTACT_INPUT contact={k}")
        i, j, edges = entry
        if (type(i) is not int or type(j) is not int or not isinstance(edges, tuple)
                or not edges or not all(isinstance(e, str) for e in edges)):
            raise ValueError(f"BEVEL_BIND_CONTACT_INPUT contact={k}")
        contact = set(edges)
        if len(edges) != len(contact) or shared.pop((i, j), None) != contact:
            raise ValueError(f"BEVEL_BIND_CONTACT_EDGES strip={i} junction={j}")
        start, end = strips[i].start, strips[i].end
        if {s.edge_id for s in start} == contact:
            yield ContactBinding(i, j, "START", start)
        elif {s.edge_id for s in end} == contact:
            yield ContactBinding(i, j, "END", end)
        elif start and end and {s.edge_id for s in start + end} == contact:
            yield ContactBinding(i, j, "BOTH", start + end)
        else:
            raise ValueError(f"BEVEL_BIND_CONTACT_END strip={i} junction={j}")
    if shared:
        i, j = min(shared)
        raise ValueError(f"BEVEL_BIND_CONTACT_MISSING strip={i} junction={j}")


@dataclass(frozen=True)
class BevelIndex:
    """Shared by role components of one pass-1 snapshot only."""

    context: PipelineContext
    owner: dict
    adjacent: dict
    readings: dict
    uses: dict


def patch_owners(source, topology):
    owner = {}
    for patch in topology.patches.values():
        for face in patch.source_face_ids:
            if face in owner:
                raise ValueError(f"BEVEL_BIND_PATCH_AMBIGUOUS face={face}")
            owner[face] = patch
    selected = selected_face_ids(source)
    if owner.keys() != set(selected) or not owner.keys() <= source.faces.keys():
        raise ValueError("BEVEL_BIND_SCOPE patch coverage differs from selection")
    return owner


def excluded_borders(source, topology, junctions, excluded):
    """The Chains of these junctions with a face the user excluded (Bevel Review) across every edge: each is a cut, not a
    missing contact. Then those of them where the patch across is made of such faces alone: a junction has a place there.
    Last every patch with such a face: it is what the word of the user made it.
    """
    chains = {topology.patch_chains[use].chain_id for patch in junctions for loop in patch.loop_ids
              for use in topology.loops[loop].patch_chain_ids}
    alone = {f for p in topology.patches.values() if excluded.issuperset(p.source_face_ids) for f in p.source_face_ids}
    across = ({e for f in faces for e in source.faces[f].edge_ids} for faces in (excluded, alone))
    said = frozenset(p.id for p in topology.patches.values() if not excluded.isdisjoint(p.source_face_ids))
    return *(frozenset(c for c in chains if edges.issuperset(topology.chains[c].source_edge_ids)) for edges in across), said


def bevel_index(context: PipelineContext) -> BevelIndex:
    """Index face, edge and ladder ownership once, before validating individual scopes."""

    source, topology, relations = context.source_snapshot, context.topology_snapshot, context.relation_snapshot
    if source is None or topology is None or relations is None:
        raise ValueError("BEVEL_BIND_CONTEXT requires pass 1")
    owner = patch_owners(source, topology)
    incidence = selected_edge_incidence(source, selected_face_ids(source))
    adjacent = {e: tuple(owner[f].id for f in faces) for e, faces in incidence.items()}
    readings, uses = defaultdict(list), defaultdict(list)
    for relation in relations.patch_quad_ladder_relations:
        readings[relation.patch_id].extend(relation.readings)
    for use in topology.patch_chains.values():
        for edge in topology.chains[use.chain_id].source_edge_ids:
            uses[edge].append(use)
    return BevelIndex(context, owner, adjacent, readings, uses)


def _seam_request(context, network):
    patches = context.topology_snapshot.patches
    nodes = tuple(dict.fromkeys(n for ends, _ in network.values() for n in ends))
    index = {p: j for j, p in enumerate(nodes)}
    strips = tuple(frozenset(patches[p].source_face_ids) for p in network)
    junctions = tuple(frozenset(patches[p].source_face_ids) for p in nodes)
    rails = tuple(row for _, row in network.values())
    contacts = tuple((i, index[n], edges) for i, (ends, row) in enumerate(network.values())
                     for n, edges in zip(ends, row[3:]))
    return strips, junctions, rails, contacts


def bind_bevels(context: PipelineContext, *, strips, junctions, rails, contacts, authored_faces=None,
                excluded_faces=frozenset(), infer_from_seams=False,
                index: BevelIndex | None = None) -> BevelBinding:
    """Resolve external source IDs against the selection after the relation pass."""
    if index is not None and index.context is not context:
        raise ValueError("BEVEL_BIND_CONTEXT stale source index")
    if not all(isinstance(items, tuple) for items in (strips, junctions, rails, contacts)) or len(rails) != len(strips):
        raise ValueError("BEVEL_BIND_INPUT expected one rail tuple per strip")
    if infer_from_seams and (authored_faces or strips or junctions or contacts):
        raise ValueError("BEVEL_BIND_DUPLICATE_SOURCE seam network")
    if not strips and not junctions and not contacts:
        if context.source_snapshot is None or context.topology_snapshot is None or context.relation_snapshot is None:
            raise ValueError("BEVEL_BIND_CONTEXT requires pass 1")
        if not infer_from_seams or not (network := seam_network(context.topology_snapshot, context.relation_snapshot)):
            return BevelBinding((), (), ())
        strips, junctions, rails, contacts = _seam_request(context, network)
        authored_faces = frozenset()
    if index is None:
        index = bevel_index(context)
    topology = context.topology_snapshot
    patches = tuple(exact_patches(strips + junctions, index.owner))
    bevel_ids = {p.id for p in patches}
    adjacent = {e: index.adjacent[e] for p in patches for f in p.source_face_ids
                for e in context.source_snapshot.faces[f].edge_ids}
    readings, uses = index.readings, index.uses
    result = []
    for patch, request in zip(patches, rails):
        reading, expected = _reading(context, patch, readings[patch.id], request)
        sides = tuple(_side(patch, edges, ids, uses, adjacent, topology) for edges, ids in zip(request[1:], expected))
        for side in sides[0] + sides[1]:
            if side.neighbor and side.neighbor.id in bevel_ids:
                error = ValueError(f"BEVEL_BIND_RAIL_NEIGHBOR patch={patch.id} edge={side.edge_id}")
                error.patch_ids = patch.id, side.neighbor.id
                raise error
        result.append(StripBinding(patch, reading, *sides))
    nodes = patches[len(strips):]
    roles = []
    if authored_faces is not None:
        for i, patch in enumerate(patches):
            reading = result[i].reading if i < len(result) else None
            reading_index = readings[patch.id].index(reading) if isinstance(reading, PatchQuadLadderReading) else None
            origin = (BevelEvidenceSource.BOUND_INFERRED if authored_faces.isdisjoint(patch.source_face_ids)
                      else BevelEvidenceSource.BOUND_AUTHORED)
            if infer_from_seams:
                origin = BevelEvidenceSource.SEAM_NETWORK
            roles.append(BoundBevelRole(patch.id, reading_index, origin,
                                        reading if isinstance(reading, BevelBoundary) else None))
    borders, *excluded = excluded_borders(context.source_snapshot, topology, nodes, excluded_faces)
    # The user marked these junctions: a side of them without a bevel is a cut, not a missing contact.
    if marked := [p for p in nodes if authored_faces and not authored_faces.isdisjoint(p.source_face_ids)]:
        plain = index.owner.keys() - {f for p in patches for f in p.source_face_ids}
        borders |= excluded_borders(context.source_snapshot, topology, marked, plain)[0]
    return BevelBinding(tuple(result), nodes, tuple(_contacts(contacts, result, nodes, adjacent)), tuple(roles), borders, *excluded)
