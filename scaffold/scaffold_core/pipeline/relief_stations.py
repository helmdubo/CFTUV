"""
Layer: pipeline

Rules:
- Compile shared longitudinal stations from measured intervals before solving.
- Transfer only across an established family, keeping each cut bank independent.
- Preserve the original solve and record conflicting supports and every replacement.
"""

from bisect import bisect_right
from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from math import copysign, fsum, hypot
from statistics import median

from scaffold_core.layer_2_geometry.measures import cross, dot, normalize, scale, vertex_vector
from scaffold_core.layer_3_relations.patch_chain_incidence import build_chain_patch_chain_incidence_index
from scaffold_core.layer_3_relations.relief import SharedInterval, relief_families
from scaffold_core.layer_5_runtime.constraints import LevelAnchor
from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE_PER_SPAN
from scaffold_core.layer_5_runtime.pins import PinChange, PinnedVertex
from scaffold_core.layer_5_runtime.self_seams import SELF_SEAM_REL_TOLERANCE, self_seam_edges
from scaffold_core.layer_5_runtime.slit_fill import slit_drift
from scaffold_core.layer_5_runtime.uv_quality import storage_step
from scaffold_core.pipeline.relief_levels import Level, ordered_levels, partial_levels


# Incomplete walks must stay inside both banks' bounds. A complete,
# advancing order can retain an overrun with the measured residual.
STEP_LIMIT = 4 / 3
SPAN_DRIFT = .05


@dataclass(frozen=True)
class StationInterval:
    use: str
    start: str
    end: str
    own: float
    inherited: float
    ratio: float

    @property
    def residual(self):
        return self.inherited - self.own

    @property
    def over_budget(self):
        return max(self.ratio, 1. / self.ratio) > STEP_LIMIT * (1 + 1e-12)


@dataclass(frozen=True)
class StationPlan:
    axis: tuple
    datum: float
    samples: tuple
    spans: tuple[StationInterval, ...]
    supports: tuple
    conflicts: int
    intervals: tuple[SharedInterval, ...]
    stations: tuple = ()
    charts: tuple = ()
    levels: tuple[Level, ...] = ()
    declined: tuple = ()
    ordered: bool = False
    crossings: frozenset = frozenset()
    continued: frozenset = frozenset()
    turns: tuple = ()

    @property
    def centre(self):
        # Minimise the largest coordinate rounded by Blender before layout.
        # Both banks share this origin even when the panels differ in height.
        return .5 * (self.levels[-1].value if self.ordered else self.samples[-1][1])

    def height(self, point):
        d = dot(self.axis, point)
        i = max(0, bisect_right(self.samples, (d, float("inf"))) - 1)
        z, h, slope = self.samples[i]
        return h + (d - z) * slope


# A missing ruling falls back locally. It never changes the evidence on
# another interval or inserts a breakpoint into a stronger measurement.
_BANK, _CLEAN, _RULING = range(3)


def _integrate(steps):
    # Sweep the union of projected breakpoints. Each physical support gets
    # one vote per interval, regardless of its subdivision on either side.
    events = defaultdict(list)
    for i, (a, b, own, kind) in enumerate(steps):
        lo, hi = sorted((a, b))
        if hi > lo:
            # One event per physical edge. With no clean support, keep both
            # mitre estimates in the median; averaging them first biases it.
            lengths = own if isinstance(own, tuple) else (own,)
            events[lo].append((kind, i, tuple(size / (hi - lo) for size in lengths)))
            events[hi].append((kind, i, None))
    active = ({}, {}, {})
    rows, conflicts = [], 0
    height = 0.
    for z in sorted(events):
        for kind, i, slope in events[z]:
            if slope is None:
                del active[kind][i]
            else:
                active[kind][i] = slope
        current = active[_CLEAN] or active[_RULING] or active[_BANK]
        votes = [v for group in current.values() for v in group]
        if len(active[_CLEAN]) > 1 and max(votes) - min(votes) > RESIDUAL_TOLERANCE_PER_SPAN:
            conflicts += 1
        slope = median(votes) if votes else 1.
        if rows:
            if current and slope == rows[-1][2]:
                continue
            height += (z - rows[-1][0]) * rows[-1][2]
        rows.append((z, height, slope))
    return tuple(rows), conflicts


def _bounded_stations(reference, lengths):
    """Reachable intervals with both terminal levels fixed, in either direction."""
    if reference[-1] < reference[0]:
        answer = _bounded_stations(reference[::-1], lengths[::-1])
        return answer[::-1] if answer else None
    total = reference[-1] - reference[0]
    for bank in zip(*lengths):
        if abs(total / fsum(bank) - 1.) > SPAN_DRIFT:
            return None
    limits = [(max(pair) / STEP_LIMIT, min(pair) * STEP_LIMIT) for pair in lengths]
    if any(low > high for low, high in limits):
        return None
    if not fsum(low for low, _ in limits) <= total <= fsum(high for _, high in limits):
        return None
    # Neither end has priority. The mean of two feasible walks obeys the
    # same step bounds because each step lies in a shared interval.
    forward = _station_walk(reference, limits)
    backward = _station_walk([-h for h in reversed(reference)], limits[::-1])
    middle = [.5 * (a - b) for a, b in zip(forward, reversed(backward), strict=True)]
    return [reference[0], *middle, reference[-1]]


def _station_walk(reference, limits):
    """Choose interior stations from the low end while keeping the high end reachable."""
    reach = [(reference[-1], reference[-1])]
    for low, high in limits[:0:-1]:
        reach.append((reach[-1][0] - high, reach[-1][1] - low))
    levels = [reference[0]]
    for target, (low, high), (a, b) in zip(reference[1:-1], limits[:-1], reach[:0:-1], strict=True):
        levels.append(min(max(target, a, levels[-1] + low), b, levels[-1] + high))
    return levels[1:]


def _through_traces(traces, continued, owners, geometry):
    """Keep the physical walk and the same two banks over a transverse subdivision."""
    at = defaultdict(list)
    for key in traces:
        run = geometry.chain_facts[key].source_vertex_run
        for v in (run[0], run[-1]):
            at[v].append(key)
    visited = set()
    if any(len(at[v]) != 2 for v in continued):
        return
    for start, keys in at.items():
        if start in continued:
            continue
        for key in keys:
            if key in visited:
                continue
            vertices, lengths = [start], []
            first = None
            while key not in visited:
                visited.add(key)
                run = geometry.chain_facts[key].source_vertex_run
                sign = 1 if run[0] == vertices[-1] else -1
                vertices.extend(run[::sign][1:])
                for _, sides, sizes in traces[key][::sign]:
                    if first is None:
                        first = owners[sides[0][0]]
                    lengths.append(sizes if owners[sides[0][0]] == first else sizes[::-1])
                end = vertices[-1]
                if end not in continued:
                    break
                key, = (k for k in at[end] if k != key)
            yield vertices, lengths


def _normal(geometry, patches):
    if len(patches) == 1:
        return geometry.patch_facts[next(iter(patches))].normal
    facts = (geometry.patch_facts[p] for p in patches)
    vectors = [scale(f.normal, f.area_vector_length) for f in facts]
    return normalize(tuple(map(fsum, zip(*vectors))))


def _measure(family, geometry, source, protected, crossings):
    axis = family.direction
    steps, depths, seen = [], {}, set()
    # A transverse cut can preserve the longitudinal measure even while
    # each bank keeps its own gauge. This is not UV connectivity.
    patches = {u.patch_id: {u.patch_id} for u in family.sides}
    for a, b in crossings.values():
        union = patches[a] | patches[b]
        for p in union:
            patches[p] = union
    banks = {u.id: patches[u.patch_id] for u in family.sides}
    continued = frozenset(v for k in crossings for v in (
        geometry.chain_facts[k].source_vertex_run[0], geometry.chain_facts[k].source_vertex_run[-1]))
    for support in family.supports:
        chain = geometry.chain_facts[support.chain_id]
        for i in support.segment_indices:
            edge = chain.segments[i]
            if edge.source_edge_id in seen:
                continue
            seen.add(edge.source_edge_id)
            steps.append((dot(axis, edge.start_position), dot(axis, edge.end_position), edge.length, _CLEAN))
    for edge, pair in family.levels.profile_steps:
        v, w = source.edges[edge].vertex_ids
        a, b = (dot(axis, source.vertices[k].position) for k in (v, w))
        d = vertex_vector(source.vertices, v, w)
        steps.append((a, b, tuple(hypot(b - a, dot(d, n)) for n in pair), _RULING))
    # Removing a seam through a right turn leaves both physical readings
    # intact. Use its interior walk for measurement only, never as a cut.
    turns = {t.patch: t for t in family.levels.turns if len(patches[t.patch]) == 1}
    interior = []
    for turn in turns.values():
        local = [normalize(cross(axis, cross(n, axis))) for n in turn.normals]
        sizes = []
        for v, w in zip(turn.vertices, turn.vertices[1:]):
            a, b = (dot(axis, source.vertices[k].position) for k in (v, w))
            d = vertex_vector(source.vertices, v, w)
            pair = tuple(hypot(b - a, dot(d, n)) for n in local)
            steps.append((a, b, pair, _BANK))
            sizes.append(pair)
        interior.append((turn.vertices, sizes))
    normals = dict(family.levels.bank_normals)
    for uid, bank in banks.items():
        # Remove the lateral mitre travel from the measurement of this side.
        normal = _normal(geometry, bank)
        if len(bank) == 1:
            patch, = bank
            normal = normals.get(patch, normal)
            if turn := turns.get(patch):
                normal = turn.normals[uid != turn.use]
        if not normal or not any(cross(normal, axis)):
            return None
        depths[uid] = normalize(cross(axis, cross(normal, axis)))
    traces = defaultdict(list)
    for interval in family.intervals:
        chain = geometry.chain_facts[interval.chain_id]
        for i in interval.segment_indices:
            edge = chain.segments[i]
            a, b = dot(axis, edge.start_position), dot(axis, edge.end_position)
            lengths = tuple(hypot(b - a, dot(edge.vector, depths[uid])) for uid, _ in interval.sides)
            steps.append((a, b, lengths, _BANK))
            traces[interval.chain_id].append((edge, interval.sides, lengths))
    samples, conflicts = _integrate(steps)
    plan = StationPlan(axis, samples[0][0], samples, (), family.supports, conflicts, family.intervals,
                       crossings=frozenset(crossings), continued=continued, turns=tuple(turns.values()))
    if family.levels.order:
        levels = ordered_levels(family.levels, traces, STEP_LIMIT, SPAN_DRIFT, axis, source)
        if not levels:
            return None
        origin = plan.datum
        if levels[0].offsets:
            origin = fsum(dot(source.vertices[v].position, axis)
                          for v, _ in levels[0].offsets) / len(levels[0].offsets)
        plan = replace(plan, levels=levels, ordered=True, datum=origin)
        ordered = {s.vertex: level.height(s.vertex) for level in levels for s in level.sites}
    # Span breaks identify the two owners, but do not create extra fixed
    # levels. Bound each step on both banks and drift over the whole trace.
    stations = {}
    for run, lengths in _through_traces(traces, continued, banks, geometry):
        reference = [ordered[v] if plan.ordered else plan.height(source.vertices[v].position) for v in run]
        if not all((b-a)*(reference[-1]-reference[0]) > 0 for a, b in zip(reference, reference[1:])):
            return None
        selected = reference if plan.ordered else _bounded_stations(reference, lengths)
        if not selected:
            return None
        for v, h in zip(run, selected, strict=True):
            if stations.setdefault(v, h) != h:
                return None
    segments = [(uid, edge.start_source_vertex_id, edge.end_source_vertex_id, own)
                for rows in traces.values() for edge, sides, lengths in rows
                for (uid, _), own in zip(sides, lengths, strict=True)]
    if any(a not in stations or b not in stations for _, a, b, _ in segments):
        return None
    if not plan.ordered:
        # Interior witnesses keep the same vote and bounds at a ruling.
        # They introduce neither a boundary pin nor a separate UV island.
        fixed, readings = stations.copy(), list(segments)
        for run, lengths in interior:
            selected = _bounded_stations([plan.height(source.vertices[v].position) for v in run], lengths)
            if not selected or not fixed.keys().isdisjoint(run):
                return None
            fixed.update(zip(run, selected))
            readings.extend((side, v, w, size) for v, w, pair in zip(run, run[1:], lengths)
                            for side, size in enumerate(pair))
        selected, levels, declined = partial_levels(family.levels, source, plan, fixed, readings, STEP_LIMIT, protected)
        stations = {v: selected[v] for v in stations}
        plan = replace(plan, levels=levels, declined=declined)
    spans = []
    for uid, a, b, own in segments:
        size = abs(stations[b] - stations[a])
        spans.append(StationInterval(uid, a, b, own, size, size / own))
    return replace(plan, spans=tuple(spans), stations=tuple(sorted(stations.items())))


def plan_stations(context, topology, excluded):
    top, geometry = context.topology_snapshot, context.geometry_facts
    families = tuple(relief_families(top, geometry, context.relation_snapshot, context.source_snapshot))
    if not families:
        return (), ()
    # A slit has two independent banks. Its incident polygons already
    # own the contacts at their tips, including after subdivision.
    slits = {edge.source_edge_id: edge.faces for edge in self_seam_edges(context) if edge.slit}
    protected = {v for faces in slits.values() for f in faces
                 if f is not None for v in context.source_snapshot.faces[f].vertex_ids}
    owners = topology.assembly.island_by_patch_id
    islands = {q.id: q for q in topology.assembly.islands}
    cuts = frozenset(topology.uv_cut_chain_ids)
    pairs = build_chain_patch_chain_incidence_index(top)
    extensions = {d.corner_support[1] for d in topology.assembly.decisions
                  if d.corner_support and d.chain_id in cuts and d.corner_support[0] in cuts
                  and d.corner_support[1] in topology.stitched_chain_ids}
    claims = [frozenset(owners[u.patch_id] for u in f.sides) for f in families]
    counts = Counter(k for group in claims for k in group)
    plans, notes = [], []
    for family, keys in zip(families, claims):
        scope = " ".join(sorted(keys))
        if any(counts[k] > 1 for k in keys):
            notes.append(f"RELIEF_AMBIGUOUS_FAMILY {scope}")
            continue
        charts = tuple(islands[k] for k in sorted(keys))
        # A sewn ruling needs witnesses from both patch fans at every
        # station, plus continuation on both ends. An end attachment is
        # different: its contact still fixes the transverse gauge.
        groups = {(s.patch, s.vertex): i for i, group in enumerate(family.levels.groups) for s in group}
        crossings = {}
        for k, _ in family.crossings:
            if k in cuts or k in topology.stitched_chain_ids:
                witnesses = {groups.get((u.patch_id, v)) for u in pairs[k]
                             for v in geometry.chain_facts[k].source_vertex_run}
                if len(witnesses) == 1 and None not in witnesses:
                    crossings[k] = tuple(u.patch_id for u in pairs[k])
        if (keys & excluded or any(u.chain_id not in cuts for u in family.sides)
                or any(set(q.stitched_chain_ids) - extensions - crossings.keys() for q in charts)):
            notes.append(f"RELIEF_EXISTING_GUIDE {scope}")
            continue
        contacts = {v for edge, v in family.levels.slit_contacts if edge in slits}
        proposal = _measure(family, geometry, context.source_snapshot, protected | contacts, crossings)
        if proposal is None:
            notes.append(f"RELIEF_MEASURE_INCOMPATIBLE {scope}")
            continue
        for turn in proposal.turns:
            notes.append(f"RELIEF_PANEL_TURN {turn.patch} STEPS {len(turn.vertices)-1} WIDTH {turn.lost_width:.8g}")
        excess = [max(s.ratio, 1. / s.ratio) for s in proposal.spans if s.over_budget]
        if excess:
            notes.append(f"RELIEF_STEP_OVERRUN {len(excess)} MAX {max(excess):.8g} LIMIT {STEP_LIMIT:.8g} {scope}")
        if proposal.ordered:
            totals = defaultdict(list)
            for s in proposal.spans:
                totals[s.use].append(s)
            for uid, rows in totals.items():
                own, accepted = fsum(r.own for r in rows), fsum(r.inherited for r in rows)
                if abs(accepted / own - 1.) > SPAN_DRIFT:
                    notes.append(f"RELIEF_SPAN_OVERRUN {uid} RATIO {accepted/own:.8g} RESIDUAL {accepted-own:.8g}")
            if proposal.levels[0].offsets:
                notes.append(f"RELIEF_INCLINED_LEVELS {len(proposal.levels)} {scope}")
        for reason, count in sorted(Counter(k for k, _ in proposal.declined).items()):
            notes.append(f"RELIEF_LEVEL_CONFLICT {reason} {count} {scope}")
        plans.append(replace(proposal, charts=charts))
    return tuple(plans), tuple(notes)


def _bank_pins(context, result, proposal, pins, sewn, slits):
    # A slit terminal can have two distinct corner fans at the same level.
    # Use the same local drift as straight slits. Here the sewn occurrence
    # and the level are fixed, so only the free side can open transversely.
    source = context.source_snapshot
    for edge in slits:
        for v, w in (edge.vertices, edge.vertices[::-1]):
            banks = [(edge.patch_id, result.vertex_by_face_corner[f, v]) for f in edge.faces]
            if banks[0] == banks[1] or not any(bank in pins for bank in banks):
                continue
            if all(bank in sewn for bank in banks):
                raise ValueError("SLIT_ALREADY_FIXED")
            index = 0 if banks[1] in sewn or banks[0] not in pins else 1
            bank, other = banks[index], pins[banks[1-index]]
            ring = source.faces[edge.faces[index]].vertex_ids
            order = 1 if ring[(ring.index(v) + 1) % len(ring)] == w else -1
            u, h = other.uv
            step = proposal.height(source.vertices[w].position) - proposal.centre - h
            if not step:
                raise ValueError("TRANSVERSE_SLIT")
            # The banks must remain distinct after layout and float32 storage.
            # Keep the gap inside the same local displacement budget.
            # Uniform scaling can halve the separation in stored steps.
            gap = max(4 * storage_step(max(abs(u), abs(step))), abs(step) * SELF_SEAM_REL_TOLERANCE)
            delta = min(slit_drift(source, (edge,)), gap)
            if not delta:
                raise ValueError(f"SLIT_NO_SUPPORT {edge.source_edge_id}")
            pins[bank] = replace(other, vertex_id=bank[1], uv=(u - order * copysign(delta, step), h))


def _pins(context, result, plan, island, uses, stitched, slits, measured):
    top, geometry = context.topology_snapshot, context.geometry_facts
    patches = {top.patch_chains[u].patch_id for u in uses}
    normal = _normal(geometry, patches)
    tangent = normalize(cross(plan.axis, normal))
    if not any(tangent):
        raise ValueError("NO_TRANSVERSE")
    targets, ends, sewn = {}, Counter(), set()
    offsets = {}
    for turn in plan.turns:
        if turn.use in uses:
            pc = top.patch_chains[turn.use]
            sense = pc.orientation_sign * dot(plan.axis, geometry.chain_facts[pc.chain_id].chord_direction)
            offsets[turn.use] = copysign(turn.lost_width, sense)

    def add(use, indices, shared=False):
        pc = top.patch_chains[use]
        side = geometry.patch_chain_facts[use]
        for i in indices:
            step = geometry.chain_facts[pc.chain_id].segments[i]
            face = side.segment_side_face_ids[i]
            for v in (step.start_source_vertex_id, step.end_source_vertex_id):
                site = result.vertex_by_face_corner[face, v]
                pos = context.source_snapshot.vertices[v].position
                u = dot(tangent, pos) + offsets.get(use, 0.)
                targets[pc.patch_id, site] = (v, u, measured[v] if v in measured else plan.height(pos))
                if shared:
                    sewn.add((pc.patch_id, site))

    for use in sorted(uses):
        chain = geometry.chain_facts[top.patch_chains[use].chain_id]
        ends.update((chain.source_vertex_run[0], chain.source_vertex_run[-1]))
        add(use, range(len(chain.segments)))
    for s in plan.supports:
        if s.patch_id in patches:
            add(s.patch_chain_id, s.segment_indices)
    for pc in stitched:
        if pc.chain_id not in plan.crossings:
            add(pc.id, range(len(geometry.chain_facts[pc.chain_id].segments)), True)
    interior, confirmed = [], {}
    for level in plan.levels:
        for s in level.sites:
            if s.patch in patches:
                site = result.vertex_by_face_corner[s.face, s.vertex]
                height = level.height(s.vertex)
                if (s.patch, site) in targets:
                    confirmed[s.patch, site] = height
                else:
                    interior.append(LevelAnchor(s.patch, site, height - plan.centre))
    left = min(u for _, u, _ in targets.values())
    pins = {}
    for (patch, site), (v, u, h) in targets.items():
        terminal = ends[v] and not (v in plan.continued and ends[v] == 2)
        if terminal or (patch, site) in sewn:
            source = "RELIEF_END"
        elif v in measured:
            source = "RELIEF"
        else:
            source = "RELIEF_LEVEL" if (patch, site) in confirmed else "RELIEF_SUPPORT"
        h = confirmed.get((patch, site), h)
        pins[patch, site] = PinnedVertex(v, island, patch, (u - left, h - plan.centre), True, site, source)
    _bank_pins(context, result, plan, pins, sewn, slits)
    return pins, tuple(interior)


def apply_stations(context, result, plans):
    top = context.topology_snapshot
    owners = result.assembly.island_by_patch_id
    original, stitched, slits = defaultdict(dict), defaultdict(list), defaultdict(list)
    joined = set(result.stitched_chain_ids)
    for pc in top.patch_chains.values():
        if pc.chain_id in joined:
            stitched[owners[pc.patch_id]].append(pc)
    for edge in result.self_seam_edges:
        if edge.slit:
            slits[owners[edge.patch_id]].append(edge)
    for pin in result.vertices:
        original[pin.island_id][pin.patch_id, pin.vertex_id] = pin
    snapshots = {s.island_id: s for s in result.constraints}
    charts = {q.id: q for q in result.assembly.islands}
    cuts = frozenset(result.uv_cut_chain_ids)
    changes, notes, revised = list(result.pin_changes), [], {}
    for plan in plans:
        groups = defaultdict(set)
        pending, measured = {}, dict(plan.stations)
        try:
            available = {(uid, span.segment_indices): span
                         for q in plan.charts for uid, span in snapshots[q.id].surface_spans
                         if owners[top.patch_chains[uid].patch_id] == q.id}
            supports = {(uid, indices[::top.patch_chains[uid].orientation_sign])
                        for (uid, indices), span in available.items()
                        if span.one_sided and span.directional_evidence_ids}
            if any((s.patch_chain_id, s.segment_indices) not in supports for s in plan.supports):
                raise ValueError("SUPPORT_SPAN_MISMATCH")
            if any(available.get((uid, span.segment_indices)) != span
                   for interval in plan.intervals for uid, span in interval.sides):
                raise ValueError("TWIN_SPAN_MISMATCH")
            for span in plan.spans:
                use = top.patch_chains[span.use]
                if use.chain_id not in cuts:
                    raise ValueError("CUT_MISMATCH")
                groups[owners[use.patch_id]].add(span.use)
            if groups.keys() != {q.id for q in plan.charts} or groups.keys() & revised.keys():
                raise ValueError("OWNER_MISMATCH")
            for chart in plan.charts:
                key = chart.id
                if charts[key] != chart or not set(chart.stitched_chain_ids) <= joined:
                    raise ValueError("CUT_MISMATCH")
                s = snapshots[key]
                # A near-planar standalone sheet may supply an automatic
                # frame. Require complete coverage of its real corner fans,
                # with no sewn frame, independent rows or external guides.
                if s.frame == "UNFOLDED" and plan.ordered and len(chart.patch_ids) == 1 and not chart.frame:
                    patch, = chart.patch_ids
                    covered = {result.vertex_by_face_corner[t.face, t.vertex] for level in plan.levels
                               for t in level.sites if t.patch == patch}
                    complete = covered == {result.vertex_by_face_corner[f, v] for f in top.patches[patch].source_face_ids
                                           for v in context.source_snapshot.faces[f].vertex_ids}
                else:
                    complete = s.frame in ("FRAME_FREE", "STRIP")
                if (not complete or s.rows_a or s.rows_b or s.ladder_ties
                        or s.ladder_pins or s.profile_rows or s.profile_grid_pinned or s.station_axis
                        or result.has_invalid_skeleton({key})):
                    raise ValueError("EXISTING_GUIDE")
                pending[key] = _pins(context, result, plan, key, groups[key], stitched[key], slits[key], measured)
        except (KeyError, ValueError) as exc:
            reason = "OCCURRENCE_MISMATCH" if isinstance(exc, KeyError) else str(exc)
            notes.append(f"RELIEF_REFUSED {reason}")
            continue
        for key, (pins, anchors) in pending.items():
            previous = original[key]
            for identity in sorted(pins.keys() | previous.keys()):
                changes.append(PinChange(previous.get(identity), pins.get(identity), "RELIEF"))
            revised[key] = tuple(pins.values())
            snapshots[key] = replace(snapshots[key], station_axis=plan.axis, station_origin=plan.datum + plan.centre,
                                     level_anchors=anchors)
        notes.append(f"RELIEF_STATIONS {len(measured)} SCOPE {len(pending)} SUPPORT_SPREAD {plan.conflicts}")
    if not revised:
        return result, tuple(notes)
    return replace(result, vertices=tuple(p for p in result.vertices if p.island_id not in revised)
                   + tuple(p for key in sorted(revised) for p in revised[key]), pin_changes=tuple(changes),
                   constraints=tuple(snapshots.values())), tuple(notes)
