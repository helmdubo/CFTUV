"""
Layer: 4 - Features

Rules:
- Verify a supplied strip perimeter on original, whole, oriented pChains.
- Infer only closed networks with reciprocal strip ends and support incidence.
- No new cuts, inferred faces, interior diagonals or solve instructions.
"""

from collections import Counter

from scaffold_core.layer_1_topology.queries import patch_chains_in_loop
from scaffold_core.layer_3_relations.model import DihedralKind
from scaffold_core.layer_4_features.model import BevelBoundary


def _run(topology, use):
    return topology.chains[use.chain_id].source_edge_ids[::use.orientation_sign]


def open_slots(topology, perimeter):
    """Start along rail A. Both end walks run from rail A to rail B."""
    rail_a, end_b, rail_b, end_a = (_run(topology, use) for use in perimeter)
    return "OPEN", rail_a, rail_b[::-1], end_a[::-1], end_b


def _rotated(row, first):
    i = row.index(first)
    return row[i:] + row[:i]


def strip_boundary(topology, source, patch, rails) -> BevelBoundary | None:
    """Check both walks in one winding. An open end, unlike a ring, fixes the station phase."""
    kind, a, b, start, end = rails
    closed = kind == "RING"
    if len(a) != len(b) or len(patch.loop_ids) != (2 if closed else 1):
        return None
    if (closed and (start or end)) or (not closed and not (start and end)):
        return None
    loops, by_edge = [], {}
    for loop in patch.loop_ids:
        row = []
        for use in patch_chains_in_loop(topology, loop):
            for e in _run(topology, use):
                if e in by_edge:  # A self seam gives two occurrences of one physical edge.
                    return None
                by_edge[e] = use.id
                row.append(e)
        loops.append(tuple(row))
    if set(a + b + start + end) != by_edge.keys():
        return None
    uses = tuple(tuple(dict.fromkeys(by_edge[e] for e in side)) for side in rails[1:])
    if sum(map(len, uses)) != len(set(by_edge.values())):
        return None  # A side would split a pChain.
    if a[0] not in loops[0]:
        loops.reverse()
    requested = (a, b[::-1]) if closed else (a + end + b[::-1] + start[::-1],)
    if not any(all(walk[0] in row and _rotated(row[::sign], walk[0]) == walk
                   for walk, row in zip(requested, loops)) for sign in (1, -1)):
        return None
    profiles = ()
    if not closed:
        cycle, = requested
        corners = [set(source.edges[e].vertex_ids) & set(source.edges[cycle[i - 1]].vertex_ids)
                   for i, e in enumerate(cycle)]
        if any(len(pair) != 1 for pair in corners):
            return None
        vertices = tuple(next(iter(pair)) for pair in corners)
        if len(set(vertices)) != len(vertices):
            return None
        profiles = ((vertices[0],) + vertices[-len(start):][::-1], vertices[len(a):len(a) + len(end) + 1])
    return BevelBoundary(closed, a, b, start, end, *uses, profiles)


def _strip_between_nodes(topology, perimeter, neighbours, nodes):
    """Two opposite contacts, two distinct supports with the same signed fold."""
    if len(perimeter) != 4:
        return None
    across = tuple(neighbours.get(use.id) for use in perimeter)
    if not all(across) or len({p for p, _ in across}) != 4:
        return None
    if across[0][0] in nodes:
        perimeter = perimeter[1:] + perimeter[:1]
        across = across[1:] + across[:1]
    (left, a), (finish, _), (right, b), (start, _) = across
    if (left in nodes or right in nodes or start not in nodes or finish not in nodes
            or a.dihedral_kind not in (DihedralKind.CONVEX, DihedralKind.CONCAVE)
            or a.dihedral_kind != b.dihedral_kind):
        return None
    rails = open_slots(topology, perimeter)
    if len(rails[1]) != len(rails[2]):
        return None
    return (left, right), (start, finish), rails


def seam_network(topology, relations):
    """A trivalent corner is bounded entirely by ends. Its three support pairs form a cycle.

    Drop incomplete components together. A narrow patch, two parallel rails, or an
    isolated triangular cap is insufficient evidence to change the seam policy.
    """
    loops = {p.id: tuple(patch_chains_in_loop(topology, p.loop_ids[0]))
             for p in topology.patches.values() if len(p.loop_ids) == 1}
    nodes = {p for p, uses in loops.items() if len(uses) == 3
             and all(len(_run(topology, u)) == 1 for u in uses)}
    if not nodes:
        return {}
    neighbours = {}
    for adj in relations.patch_adjacencies.values():
        neighbours[adj.first_patch_chain_id] = (adj.second_patch_id, adj)
        neighbours[adj.second_patch_chain_id] = (adj.first_patch_id, adj)
    strips = {p: match for p, uses in loops.items()
              if (match := _strip_between_nodes(topology, uses, neighbours, nodes))}
    incident, invalid = {}, set()
    for node in nodes:
        ends = {neighbours[u.id][0] for u in loops[node] if u.id in neighbours}
        incident[node] = ends & strips.keys()
        supports = Counter(s for p in incident[node] for s in strips[p][0])
        if (len(incident[node]) != 3 or len(supports) != 3 or set(supports.values()) != {2}
                or not supports.keys().isdisjoint(strips)):
            invalid.add(node)
    while invalid:
        node = invalid.pop()
        for p in incident[node]:
            if p in strips:
                _, ends, _ = strips.pop(p)
                invalid.update(ends)
    return {p: (ends, rails) for p, (_, ends, rails) in strips.items()}
