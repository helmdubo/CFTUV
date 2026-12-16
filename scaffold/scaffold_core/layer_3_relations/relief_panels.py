"""
Layer: 3 - Relations

Rules:
- A ruling joins occurrences on one surface. A twin links the two sides of a physical profile.
- Retain face witnesses through cuts. No global altitude buckets or panel placement.
"""

from collections import defaultdict
from dataclasses import dataclass
from math import cos

from scaffold_core.layer_2_geometry.measures import cross, dot, normalize, subtract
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
            if key in sites:
                blocked.add(key)
            sites[key] = LevelSite(*key, min(fan.source_face_ids))
    # A cut inside a patch can open a source vertex into multiple sites.
    # Carry no equality through it without an unambiguous occurrence.
    for patch in sorted(patches):
        normal = geometry.patch_facts[patch].normal
        if not normal:
            continue
        tangent = normalize(cross(axis, normal))
        edges = {e for f in top.patches[patch].source_face_ids for e in source.faces[f].edge_ids}
        for edge in edges - along:
            v, w = source.edges[edge].vertex_ids
            a, b = (patch, v), (patch, w)
            if a in blocked or b in blocked or a not in sites or b not in sites:
                continue
            direction = normalize(subtract(source.vertices[v].position, source.vertices[w].position))
            if any(direction) and abs(dot(direction, tangent)) >= cos(GEODESIC_STRAIGHT_TOLERANCE):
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
