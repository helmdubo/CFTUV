"""
Layer: 3 - Relations

Rules:
- A ruling joins occurrences on one surface. A twin links the two sides of a physical profile.
- Retain face witnesses through cuts. No global altitude buckets or panel placement.
"""

from collections import Counter, defaultdict
from dataclasses import dataclass
from math import cos, sin

from scaffold_core.layer_2_geometry.measures import COLLINEAR_SINE, EPSILON, cross, dot, length, normalize, subtract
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
    slit_contacts: frozenset[tuple[str, str]] = frozenset()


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


def _ordered_rulings(source, patch, runs, axis):
    """Independent of face arity. Both profile walks must witness every row in order."""
    if len(patch.loop_ids) != 1 or len(runs) not in (1, 2):
        return None
    # On an inclined panel an outer walk can be unresolved as a surface
    # line. The remaining boundary can still witness the order (not the
    # measure) when it pairs exactly and all rulings are parallel.
    inferred = len(runs) == 1
    if inferred:
        counts = Counter(e for f in patch.source_face_ids for e in source.faces[f].edge_ids)
        rim = defaultdict(set)
        for e, n in counts.items():
            if n == 1:
                a, b = source.edges[e].vertex_ids
                rim[a].add(b)
                rim[b].add(a)
        run, = runs
        if len(rim) != 2 * len(run) or any(len(pair) != 2 for pair in rim.values()):
            return None
        seen, opposite = set(run), []
        a = run[0]
        for _ in run:
            choice = rim[a] - seen
            if len(choice) != 1:
                return None
            a, = choice
            opposite.append(a)
            seen.add(a)
        if run[-1] not in rim[a]:
            return None
        runs = run, opposite
    elif len(runs[0]) != len(runs[1]):
        return None
    # An interior subdivision belongs to a row only if it lies on the actual
    # connected path between these two stations. A gap or a fork is inconclusive.
    neighbours = defaultdict(set)
    for f in patch.source_face_ids:
        for e in source.faces[f].edge_ids:
            a, b = source.edges[e].vertex_ids
            neighbours[a].add((b, e))
            neighbours[b].add((a, e))
    seen, edges, directions = set(), set(), []
    for a, b in zip(*runs):
        goal = source.vertices[b].position
        direction = normalize(subtract(goal, source.vertices[a].position))
        if abs(dot(direction, axis)) >= length(cross(direction, axis)):
            return None
        directions.append(direction)
        while a != b:
            if a in seen:
                return None
            seen.add(a)
            origin = source.vertices[a].position
            choices = [(w, e) for w, e in neighbours[a]
                       if dot(normalize(subtract(source.vertices[w].position, origin)), direction) > 0
                       and length(cross(normalize(subtract(source.vertices[w].position, origin)), direction))
                       <= COLLINEAR_SINE]
            if len(choices) != 1:
                return None
            a, e = choices[0]
            edges.add(e)
        if b in seen:
            return None
        seen.add(b)
    if inferred or any(abs(dot(d, axis)) > sin(GEODESIC_STRAIGHT_TOLERANCE) for d in directions):
        if any(dot(d, directions[0]) <= 0 or length(cross(d, directions[0])) > COLLINEAR_SINE
               for d in directions):
            return None
    return edges if seen == neighbours.keys() else None


def _opposed_steps(source, faces, along, axis):
    """Two incident sectors must prefer the same pairing of ordered support edges."""
    sectors, claims = defaultdict(list), defaultdict(list)
    for fid in faces:
        face = source.faces[fid]
        if len(face.edge_ids) == 4:
            yield face.edge_ids, (fid,)
        if len(face.edge_ids) == 3:
            for i, e in enumerate(face.edge_ids):
                if e not in along:
                    sectors[e].append((fid, face.edge_ids[i - 2], face.edge_ids[i - 1], face.vertex_ids[i - 1]))

    def vector(v, w):
        return subtract(source.vertices[w].position, source.vertices[v].position)

    def candidate(row, edges):
        if along.intersection(edges[1::2]):
            return None
        a, b, c, d = row
        supports = vector(a, b), vector(d, c)
        cross_steps = vector(a, d), vector(b, c)
        u, v = (dot(normalize(step), axis) for step in supports)
        w, z = map(length, cross_steps)
        if (u*v <= 0 or min(abs(u), abs(v)) < .5 or dot(*cross_steps) <= 0 or
                min(w, z) < .75 * max(w, z)):
            return None
        tilt = max(abs(dot(normalize(step), axis)) for step in cross_steps)
        # Broad recognition only. An oblique return can invalidate another
        # walk, but only a transverse edge can ever assert a level.
        return tilt if tilt <= .8 else None

    for e, pair in sectors.items():
        if len(pair) != 2:
            continue
        (f, a, b, v), (g, c, d, w) = pair
        i, j = source.edges[e].vertex_ids
        if i not in source.edges[a].vertex_ids:
            i, j = j, i
        if j not in source.edges[c].vertex_ids or v == w:
            continue
        edges, row = (a, b, c, d), (i, v, j, w)
        matches = []
        for _ in (0, 1):
            cost = candidate(row, edges)
            if cost is not None:
                matches.append((cost, edges, row))
            edges, row = edges[1:] + edges[:1], row[1:] + row[:1]
        if not matches:
            continue
        choice = min(matches, key=lambda x: x[0])
        item = (*choice, (f, g))
        claims[f].append(item)
        claims[g].append(item)

    chosen = {}
    for f, options in claims.items():
        best = min(options, key=lambda x: x[0])
        if all(o is best or o[0] > best[0] + EPSILON for o in options):
            chosen[f] = best
    confirmed = {f for f, item in chosen.items() if all(chosen.get(g) is item for g in item[-1])}

    def interrupted(edge, v, w, b, c):
        # A split step with an unmatched corner can expose a shorter
        # diagonal in place of the ruling. Never skip that corner.
        for f, _, _, x in sectors[edge]:
            if f in confirmed:
                continue
            for i, j, k in ((v, w, c), (w, v, b)):
                if (dot(normalize(vector(k, i)), normalize(vector(i, x))) > cos(GEODESIC_STRAIGHT_TOLERANCE)
                        and abs(dot(normalize(vector(x, j)), axis)) < abs(dot(normalize(vector(i, j)), axis))):
                    return True
        return False

    for f in confirmed:
        _, edges, row, pair = chosen[f]
        if f == pair[0] and not any(interrupted(edges[i], *(row[i:]+row[:i])) for i in (1, 3)):
            yield edges, pair


def _rulings(source, patch, along, axis, runs, repeated, contacts):
    direct = _ordered_rulings(source, patch, runs, axis)
    if direct is not None:
        return direct, set()

    steps, uncovered = defaultdict(list), set(patch.source_face_ids)
    for edges, witnesses in _opposed_steps(source, patch.source_face_ids, along, axis):
        uncovered.difference_update(witnesses)
        for i, e in enumerate(edges):
            steps[e].append((edges[i-2], edges[i-1], edges[(i+1) % 4]))
            if e in repeated:
                contacts.update((e, v) for v in source.edges[edges[i-2]].vertex_ids)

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
    return {e for e in across - sections if transverse(e)}, uncovered


def panel_levels(source, top, geometry, axis, sides, supports):
    """Follow transverse source edges, including vertices outside the pChain graph."""
    patches = {u.patch_id for u in sides}
    traces, twins, along = [], defaultdict(set), set()
    runs = defaultdict(list)
    for use in sides:
        chain = geometry.chain_facts[use.chain_id]
        ordered = chain.source_vertex_run[::1 if dot(axis, chain.chord_direction) > 0 else -1]
        traces.append((use.patch_id, ordered))
        runs[use.patch_id].append(ordered)
        along.update(top.chains[use.chain_id].source_edge_ids)
        for v in ordered:
            twins[use.chain_id, v].add(use.patch_id)
    for support in supports:
        along.update(top.chains[support.chain_id].source_edge_ids[i] for i in support.segment_indices)

        chain = geometry.chain_facts[support.chain_id]
        indices = support.segment_indices
        vertices = tuple(chain.segments[i].start_source_vertex_id for i in indices)
        vertices += (chain.segments[indices[-1]].end_source_vertex_id,)
        if dot(axis, subtract(source.vertices[vertices[-1]].position, source.vertices[vertices[0]].position)) < 0:
            vertices = vertices[::-1]
        runs[support.patch_id].append(vertices)

    repeated = {e for chain in top.chains.values() for e, count in Counter(chain.source_edge_ids).items()
                if count > 1}
    contacts, rulings = set(), {}
    for patch in patches:
        rulings[patch] = _rulings(source, top.patches[patch], along, axis, runs[patch], repeated, contacts)
    graph, sites, blocked = defaultdict(set), {}, set()
    for fan in geometry.local_face_fan_facts.values():
        if fan.patch_id in patches:
            key = fan.patch_id, fan.source_vertex_id
            if key in sites or not rulings[fan.patch_id][1].isdisjoint(fan.source_face_ids):
                blocked.add(key)
            sites[key] = LevelSite(*key, min(fan.source_face_ids))
    # A missing twin cannot grant the remaining bank an independent measure.
    for (_, v), owners in twins.items():
        if any((p, v) in blocked or (p, v) not in sites for p in owners):
            blocked.update((p, v) for p in owners)
    # The opposite-edge relation stops at an ambiguous fan or a polygon
    # without a unique opposite. Its original pChain measure remains valid.
    for patch in sorted(patches):
        for edge in rulings[patch][0]:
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
    return PanelLevels(groups, order, frozenset(contacts))
