"""
Layer: 3 - Relations

Rules:
- A ruling joins occurrences on one surface. A twin links the two sides of a physical profile.
- Retain face witnesses through cuts. No global altitude buckets or panel placement.
"""

from collections import defaultdict
from dataclasses import dataclass
from math import sin

from scaffold_core.layer_2_geometry.measures import dot, normalize, subtract
from scaffold_core.layer_3_relations.direction_families import GEODESIC_STRAIGHT_TOLERANCE


@dataclass(frozen=True, order=True)
class LevelSite:
    patch: str
    vertex: str
    face: str


@dataclass(frozen=True)
class PanelLevels:
    groups: tuple[tuple[LevelSite, ...], ...] = ()
    # Only a complete traversal of all profiles certifies an order.
    order: tuple[int, ...] = ()


def _components(graph):
    left = set(graph)
    for seed in sorted(graph):
        if seed not in left:
            continue
        left.remove(seed)
        stack, group = [seed], [seed]
        while stack:
            neighbours = graph[stack.pop()] & left
            left.difference_update(neighbours)
            stack.extend(neighbours)
            group.extend(neighbours)
        yield tuple(sorted(group))


def _order(groups, traces, patches, complete):
    # The actual walk disambiguates an outgoing step and its shelf even
    # when they have identical projection on the family axis.
    if not complete or not groups or any({s.patch for s in group} != patches for group in groups):
        return ()
    by_site = {(s.patch, s.vertex): i for i, group in enumerate(groups) for s in group}
    walks = {tuple(by_site.get((p, v)) for v in trace) for p, trace in traces}
    if len(walks) != 1:
        return ()
    walk, = walks
    return walk if len(walk) == len(groups) and set(walk) == set(range(len(groups))) else ()


def _rulings(source, patch, along, axis):
    # A longitudinal section witnesses two generators of each incident quad.
    # Continue at the opposite section, across intermediate strips and bevels.
    # Traversing the actual polygon excludes tessellation diagonals.
    steps = defaultdict(list)
    for fid in patch.source_face_ids:
        edges = source.faces[fid].edge_ids
        if len(edges) == 4:
            for i, e in enumerate(edges):
                steps[e].append((edges[i-2], edges[i-1], edges[(i+1) % 4]))

    def transverse(edge):
        v, w = source.edges[edge].vertex_ids
        direction = normalize(subtract(source.vertices[v].position, source.vertices[w].position))
        return any(direction) and abs(dot(direction, axis)) <= sin(GEODESIC_STRAIGHT_TOLERANCE)

    frontier = along.intersection(steps)
    sections, across = set(frontier), set()
    while frontier:
        for other, a, b in steps[frontier.pop()]:
            across.update((a, b))
            if other not in sections:
                sections.add(other)
                frontier.add(other)
    # A return can present both walks through the same quad. Never promote
    # a disputed direction by using an angle to break the topological tie.
    return (e for e in across - sections if transverse(e))


def panel_levels(source, top, geometry, axis, sides, supports):
    """Follow transverse source edges, including vertices outside the pChain graph."""
    patches = {u.patch_id for u in sides}
    traces, twins, along = [], defaultdict(set), set()
    for use in sides:
        chain = geometry.chain_facts[use.chain_id]
        ordered = chain.source_vertex_run[::1 if dot(axis, chain.chord_direction) > 0 else -1]
        traces.append((use.patch_id, ordered))
        along.update(top.chains[use.chain_id].source_edge_ids)
        for v in ordered:
            twins[use.chain_id, v].add(use.patch_id)
    for support in supports:
        along.update(top.chains[support.chain_id].source_edge_ids[i] for i in support.segment_indices)

    graph, sites, blocked = defaultdict(set), {}, set()
    for fan in geometry.local_face_fan_facts.values():
        if fan.patch_id in patches:
            key = fan.patch_id, fan.source_vertex_id
            if key in sites or any(len(source.faces[f].vertex_ids) != 4 for f in fan.source_face_ids):
                blocked.add(key)
            sites[key] = LevelSite(*key, min(fan.source_face_ids))
    # A missing twin cannot grant the remaining bank an independent measure.
    for (_, v), owners in twins.items():
        if any((p, v) in blocked or (p, v) not in sites for p in owners):
            blocked.update((p, v) for p in owners)
    # The opposite-edge relation stops at an ambiguous fan or a polygon
    # without a unique opposite. Its original pChain measure remains valid.
    for patch in sorted(patches):
        for edge in _rulings(source, top.patches[patch], along, axis):
            v, w = source.edges[edge].vertex_ids
            a, b = (patch, v), (patch, w)
            if a in blocked or b in blocked or a not in sites or b not in sites:
                continue
            graph[sites[a]].add(sites[b])
            graph[sites[b]].add(sites[a])

    for (_, v), owners in twins.items():
        pair = [sites[p, v] for p in owners if (p, v) in sites and (p, v) not in blocked]
        if len(pair) == 2:
            a, b = pair
            graph[a].add(b)
            graph[b].add(a)
    groups = tuple(_components(graph))
    order = _order(groups, traces, patches, len(graph) == len(sites))
    return PanelLevels(groups, order)
