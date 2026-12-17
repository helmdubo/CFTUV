"""
Layer: 3 - Relations

Rules:
- A ruling joins occurrences on one surface. A twin links the two sides of a physical profile.
- Retain face witnesses through cuts. No global altitude buckets or panel placement.
"""

from collections import Counter, defaultdict
from dataclasses import dataclass
from math import cos, fsum, sin
from statistics import median

from scaffold_core.layer_2_geometry.measures import COLLINEAR_SINE, EPSILON, cross, dot, length, normalize, scale, vertex_vector
from scaffold_core.layer_3_relations.direction_families import GEODESIC_STRAIGHT_TOLERANCE


@dataclass(frozen=True, order=True)
class LevelSite:
    patch: str
    vertex: str
    face: str


@dataclass(frozen=True)
class PanelTurn:
    """An interior profile witnessed across a whole incident strip of a PatchChain."""
    use: str
    patch: str
    faces: frozenset
    vertices: tuple
    normals: tuple
    lost_width: float


@dataclass(frozen=True)
class PanelLevels:
    groups: tuple[tuple[LevelSite, ...], ...] = ()
    # Only a complete traversal of all profiles certifies an order.
    order: tuple[int, ...] = ()
    slit_contacts: frozenset[tuple[str, str]] = frozenset()
    turns: tuple[PanelTurn, ...] = ()
    # A terminal extension may carry an extra station but cannot rotate
    # the measure of the repeated rows.
    bank_normals: tuple = ()
    profile_steps: tuple = ()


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
        direction = normalize(vertex_vector(source.vertices, a, b))
        if abs(dot(direction, axis)) >= length(cross(direction, axis)):
            return None
        directions.append(direction)
        while a != b:
            if a in seen:
                return None
            seen.add(a)
            choices = [(w, e) for w, e in neighbours[a]
                       for ray in (normalize(vertex_vector(source.vertices, a, w)),)
                       if dot(ray, direction) > 0 and length(cross(ray, direction)) <= COLLINEAR_SINE]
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
        return vertex_vector(source.vertices, v, w)

    def candidate(row, edges):
        if along.intersection(edges[1::2]):
            return None
        a, b, c, d = row
        supports = vector(a, b), vector(d, c)
        cross_steps = vector(a, d), vector(b, c)
        u, v = (dot(normalize(step), axis) for step in supports)
        w, z = map(length, cross_steps)
        if u*v <= 0 or min(abs(u), abs(v)) < .5 or dot(*cross_steps) <= 0:
            return None
        # Parallel opposite rows can bound a tapered cell at any width.
        # Mutual pairing and the path to a support are still required.
        if min(w, z) < .75 * max(w, z) and length(cross(*cross_steps)) > COLLINEAR_SINE * w * z:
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

    chosen, preferred = {}, {}
    for f, options in claims.items():
        best = min(options, key=lambda x: x[0])
        preferred[f] = [o for o in options if o[0] <= best[0] + EPSILON]
        if len(preferred[f]) == 1:
            chosen[f] = best
    # On a subdivided ruling a second diagonal can have the same tilt.
    # A simple even path of mutually preferred pairs has a unique cover,
    # forced from either end. Require a measured support on this path.
    peers = defaultdict(dict)
    for f, options in preferred.items():
        for item in options:
            a, b = item[-1]
            g = b if a == f else a
            if item in preferred[g]:
                peers[f][g] = item
    for group in _components({f: set(row) for f, row in peers.items()}):
        ends = [f for f in group if len(peers[f]) == 1]
        if len(group) < 4 or len(group) % 2 or len(ends) != 2 or any(len(peers[f]) > 2 for f in group):
            continue
        path = [ends[0]]
        while path[-1] != ends[1]:
            step, = peers[path[-1]].keys() - set(path[-2:])
            path.append(step)
        pairs = [peers[f][g] for f, g in zip(path[::2], path[1::2])]
        if any(along.intersection(item[1][::2]) for item in pairs):
            chosen.update((f, item) for item in pairs for f in item[-1])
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


def _transverse(source, edge, axis):
    v, w = source.edges[edge].vertex_ids
    direction = normalize(vertex_vector(source.vertices, w, v))
    return any(direction) and abs(dot(direction, axis)) <= sin(GEODESIC_STRAIGHT_TOLERANCE)


def _step_index(source, patch, along, axis):
    steps, uncovered = defaultdict(list), set(patch.source_face_ids)
    for edges, faces in _opposed_steps(source, patch.source_face_ids, along, axis):
        uncovered.difference_update(faces)
        for i, edge in enumerate(edges):
            steps[edge].append((edges[i-2], edges[i-1], edges[(i+1) % 4], faces))
    return steps, uncovered


def _rulings(source, patch, along, axis, runs, repeated, contacts):
    direct = _ordered_rulings(source, patch, runs, axis)
    if direct is not None:
        return direct, set(), None

    steps, uncovered = _step_index(source, patch, along, axis)
    for e in repeated.intersection(steps):
        for opposite, *_ in steps[e]:
            contacts.update((e, v) for v in source.edges[opposite].vertex_ids)

    frontier = along.intersection(steps)
    sections, across = set(frontier), set()
    while frontier:
        for other, a, b, _ in steps[frontier.pop()]:
            across.update((a, b))
            if other not in sections:
                sections.add(other)
                frontier.add(other)
    # A return can present both walks through the same quad. Never promote
    # a disputed direction by using an angle to break the topological tie.
    return {e for e in across - sections if _transverse(source, e, axis)}, uncovered, steps


def _bank_normal(patch, facts, faces):
    vectors = (scale(n, area) for f, (n, _), area in zip(
        patch.source_face_ids, facts.face_normals, facts.face_areas) if f in faces)
    return normalize(tuple(map(fsum, zip(*vectors))))


def _end_cells(source, axis, boundary, uncovered, tips):
    """Only an unpaired end past a transverse ruling at a slit mouth.

    A terminal can extend the hinge by one interior edge. It has no
    opposite step, so it cannot set the normal of the repeated profile.
    """
    ends = {}
    if not tips:
        return ends
    # A triangulation may subdivide a terminal. Its internal diagonals
    # neither extend the hinge nor supply an extra transverse contact.
    links = {f: set() for f in uncovered}
    across = {}
    for f in uncovered:
        for e in set(source.faces[f].edge_ids) - boundary:
            g = across.setdefault(e, f)
            if g != f:
                links[f].add(g)
                links[g].add(f)
    for group in _components(links):
        # Multiple unpaired faces must be a triangulation without interior sites.
        if len(group) > 1 and (any(len(source.faces[f].edge_ids) != 3 for f in group)
                               or len({v for f in group for v in source.faces[f].vertex_ids}) != len(group) + 2):
            continue
        counts = Counter(e for f in group for e in source.faces[f].edge_ids)
        rim = {e for e, n in counts.items() if n == 1} - boundary
        contacts = [e for e in rim if not tips.isdisjoint(source.edges[e].vertex_ids)
                    and _transverse(source, e, axis)]
        if len(rim) <= 2 and len(contacts) == 1:
            ends.update(dict.fromkeys(group, contacts[0]))
    return ends


def _turned_panel(source, patch, facts, axis, use, rail, steps, boundary, end_cells):
    """Follow each rung through the run losing most of its projected width."""
    tangent = normalize(cross(axis, facts.normal))
    region, stops, losses = set(), set(), []
    for edge in rail:
        visited, paths, direction = set(), {}, None
        while True:
            next_rows = [row for row in steps[edge] if visited.isdisjoint(row[-1])]
            if len(next_rows) != 1:
                break
            opposite, a, b, faces = next_rows[0]
            # A transverse slit may border a rung. Never cross it or count
            # either bank as an interior step, even within the same Patch.
            if opposite in boundary:
                break
            rungs = [source.edges[k].vertex_ids for k in (a, b)]
            legs = [vertex_vector(source.vertices, *rung) for rung in rungs]
            if all(2 * abs(dot(tangent, d)) < length(cross(axis, d)) for d in legs):
                if any(abs(dot(axis, normalize(d))) > sin(GEODESIC_STRAIGHT_TOLERANCE) for d in legs):
                    return None
                if not paths:
                    paths = {v: v for v in source.edges[edge].vertex_ids}
                    direction = normalize(legs[0])
                if any(abs(dot(direction, normalize(d))) < cos(GEODESIC_STRAIGHT_TOLERANCE) for d in legs):
                    return None
                links = {v: w for pair in rungs for v, w in (pair, pair[::-1])}
                paths = {v: links[w] for v, w in paths.items()}
            elif paths:
                break
            visited.update(faces)
            edge = opposite
        if not paths:
            return None
        # Internal subdivisions of a straight ruling carry no independent vote.
        for v, w in paths.items():
            delta = vertex_vector(source.vertices, v, w)
            losses.append(length(cross(axis, delta)) - abs(dot(tangent, delta)))
        region.update(visited)
        stops.add(edge)
    # A mitred terminal can leave a single cell bounded by two traced sides.
    # Require one unbranched interior contour, advancing along the family.
    rim = Counter(e for f in region for e in source.faces[f].edge_ids)
    other = set(patch.source_face_ids) - region
    # Count contacts per recovered cell, including both triangles of
    # the same step when its diagonal separates the two contacts.
    for e, count in rim.items():
        if count == 1:
            for opposite, a, b, faces in steps[e]:
                if any(rim[k] == 1 for k in (opposite, a, b)) and other.issuperset(faces):
                    region.update(faces)
    region.update(f for f in other if sum(rim[e] == 1 for e in source.faces[f].edge_ids) >= 2)
    other.difference_update(region)
    rim = {e for f in region for e in source.faces[f].edge_ids}
    caps = {f for f, edge in end_cells.items() if edge in rim and f in other}
    other.difference_update(caps)
    interior = {e for f in other for e in source.faces[f].edge_ids} & (
        rim | {e for f in caps for e in source.faces[f].edge_ids if e not in boundary})
    if len(stops) != len(rail) or not stops <= interior or not interior.isdisjoint(boundary):
        return None
    links = defaultdict(set)
    for e in interior:
        a, b = source.edges[e].vertex_ids
        links[a].add(b)
        links[b].add(a)
    ends = [v for v in links if len(links[v]) == 1]
    if len(ends) != 2 or any(len(row) > 2 for row in links.values()):
        return None
    path = [ends[0] if dot(axis, vertex_vector(source.vertices, *ends)) > 0 else ends[1]]
    while links[path[-1]]:
        v, = links[path[-1]]
        links[v].remove(path[-1])
        if dot(axis, vertex_vector(source.vertices, path[-1], v)) <= 0:
            return None
        path.append(v)
    normals = tuple(_bank_normal(patch, facts, bank) for bank in (region, other))
    if (len(path) != len(interior) + 1 or not all(any(n) for n in normals)
            or abs(dot(*normals)) > sin(GEODESIC_STRAIGHT_TOLERANCE)):
        return None
    return PanelTurn(use.id, patch.id, frozenset(region), tuple(path), normals, median(losses))


def _turns(source, top, geometry, axis, sides, along, repeated, rulings):
    by_patch = defaultdict(list)
    for use in sides:
        by_patch[use.patch_id].append(use)
    turns, normals, bends = [], [], defaultdict(list)
    for p, uses in by_patch.items():
        patch = top.patches[p]
        boundary = {e for loop in patch.loop_ids for u in top.loops[loop].patch_chain_ids
                    for e in top.chains[top.patch_chains[u].chain_id].source_edge_ids}
        rows, uncovered, steps = rulings[p]
        if steps is None:
            steps, uncovered = _step_index(source, patch, along, axis)
        # The two rows incident to a longitudinal edge measure its depth
        # on this bank. The other witness may be on either side of a cut.
        for e, cells in steps.items():
            for _, a, b, _ in cells:
                if a in rows and b in rows:
                    u, w = (vertex_vector(source.vertices, *source.edges[k].vertex_ids) for k in (a, b))
                    sign = 1 if dot(u, w) >= 0 else -1
                    ray = tuple(x + sign*y for x, y in zip(u, w))
                    bends[e].append(normalize(cross(axis, ray)))
        mouths = {v for e in repeated & boundary for v in source.edges[e].vertex_ids}
        tips = {geometry.chain_facts[u.chain_id].source_vertex_run[i] for u in uses for i in (0, -1)}
        ends = _end_cells(source, axis, boundary, uncovered, tips & mouths)
        observed = [_turned_panel(source, patch, geometry.patch_facts[p], axis, use,
                                  top.chains[use.chain_id].source_edge_ids, steps, boundary, ends) for use in uses]
        found = [turn for turn in observed if turn]
        if len(found) == 1:
            turns.extend(found)
        elif not found and ends and steps:
            bank = set(patch.source_face_ids) - ends.keys()
            normals.append((p, _bank_normal(patch, geometry.patch_facts[p], bank)))
    profiles = tuple((e, tuple(pair)) for e, pair in sorted(bends.items())
                     if len(pair) == 2 and all(map(any, pair)) and abs(dot(*pair)) < cos(GEODESIC_STRAIGHT_TOLERANCE))
    return tuple(turns), tuple(normals), profiles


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
        if dot(axis, vertex_vector(source.vertices, vertices[0], vertices[-1])) < 0:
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
    turns, normals, profiles = (
        _turns(source, top, geometry, axis, sides, along, repeated, rulings) if supports and not order else ((), (), ()))
    return PanelLevels(groups, order, frozenset(contacts), turns, normals, profiles)
