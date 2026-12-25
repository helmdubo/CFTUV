"""
Layer: 5 - Runtime

Rules:
- Refine one already stitched chart at a time in the skeleton frame.
- Resolve each site by patch and occurrence. Blender's actual continuous
  edges determine the sharing of variables, never coincident points.
- Compare with the original fill after layout and float32 conversion.
  A rejected trial never reaches the UV writer.
- The inside of a patch beside a line of the user laid by the shape of the wall stands in columns (fill_lines).
  A later repair may move it along the axis on which the line slid, not across.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass, replace
from functools import cache
from math import dist, fsum, hypot, log, sqrt

from scaffold_core.layer_2_geometry.measures import (
    RESIDUAL_TOLERANCE_PER_SPAN, cross, dot, float32_half_widths, length, subtract,
)
from scaffold_core.layer_5_runtime.axis_solve import RESIDUAL_TOLERANCE
from scaffold_core.layer_5_runtime.conformal import DEFAULT_PROXIMITY, edge_components, solve_conformal
from scaffold_core.layer_5_runtime.islands import _triangles_overlap
from scaffold_core.layer_5_runtime.lines import held_sites, patches_in_columns
from scaffold_core.layer_5_runtime.relief_fill import (
    contour_checks, contour_fold, guard_contours, seed_levels, support_contours,
)
from scaffold_core.layer_5_runtime.self_seams import slit_paths
from scaffold_core.layer_5_runtime.slit_fill import refine_slits
from scaffold_core.layer_5_runtime.uv_quality import (
    comparison_triangulations, preserves_overlap, score_chart as _score, source_area, storage_step as _step,
    edge_sites, signed_double_area, stored_uv as _stored, edge_uses, uv_sites,
)


def _leans(run):
    """An axis run that leaves its axis: its stations divide a straight segment, but no coordinate is shared."""
    return run.kind == "BRIDGE" and run.axis_role in ("AXIS_A", "AXIS_B")


def _groups(snapshot, sites, triangles, protected=None, spans=None):
    groups = [set(), set()]
    paths, starts, released = set(), {}, []
    # Three vertices of a tessellation triangle cannot share one coordinate.
    # Release only the automatic intermediate stations of a conflicting run.
    incident = defaultdict(list)
    for tri in triangles:
        for i in tri:
            incident[i].append(tri)
    for run in snapshot.runs:
        if run.kind not in ("SHARED_A", "SHARED_B") and not _leans(run):
            continue
        axis = int(run.kind == "SHARED_B")
        line = tuple(sites.get((s.patch_id, s.vertex_id)) if s else None
                     for s in (run.start, *run.stations, run.end))
        if None in line or len(set(line)) < len(line):
            continue
        starts[run.run_id] = line[0]
        if len(line) > 2:
            ids = set(line)
            if any(ids.issuperset(tri) for i in line for tri in incident[i]):
                released.append(run)
                line = line[0], line[-1]
        if _leans(run):
            continue
        if spans is not None and len(line) == len(run.stations) + 2:
            target = run.delta_a if axis else run.delta_b
            if target is not None and run.line_id is not None:
                fractions = (0., *(s.fraction for s in run.stations), 1.)
                for i, j, x, y in zip(line, line[1:], fractions, fractions[1:]):
                    step = target * (y - x)
                    spans[1 - axis][i, j].add((run.line_id, step))
                    spans[1 - axis][j, i].add((run.line_id, -step))
        path = min(line, line[::-1])
        groups[axis].add(path)
        paths.add(path)
    for axis, rows in enumerate((snapshot.rows_a, snapshot.rows_b)):
        for row in rows:
            a = starts.get(row.run_id)
            b = sites.get((row.patch_id, row.vertex_id))
            if a is None or b is None:
                return None
            if a != b:
                groups[axis].add((a, b))
                if protected is not None:
                    protected.add(tuple(sorted((a, b))))
    return sorted(groups[0]), sorted(groups[1]), sorted(paths), released


def _slope_anchors(xyz, faces, uv, groups, spans, protected):
    """Close unequal row targets from a square support. Continue only on
    the same two signed rows across complete UV edges up to the cut.
    """
    anchors, slopes = {}, []
    for axis, lines in enumerate(groups):
        auto = {line for line in lines if len(line) == 2} - protected
        rows = spans[axis]
        if not auto or not rows:
            continue
        starts, links = [], {}
        for face in faces:
            if len(face) != 4:
                continue
            for i in range(4):
                a, b, c, d = face[i:] + face[:i]
                if len(rows.get((a, d), ())) != 1 or len(rows.get((b, c), ())) != 1:
                    continue
                (first, x), = rows[a, d]
                (second, y), = rows[b, c]
                if first == second or x * y <= 0:
                    continue
                h, leg = dist(xyz[a], xyz[b]), dist(xyz[c], xyz[d])
                span = max(h, leg, abs(x), abs(y))
                tolerance = RESIDUAL_TOLERANCE * span
                key = a, b, first, second
                if abs(x - y) <= RESIDUAL_TOLERANCE_PER_SPAN * span:
                    links[key] = d, c, x, y
                # The support and both diagonals must agree with a right
                # trapezoid. A length difference by itself proves no angle.
                elif (leg > h + tolerance and abs(hypot(h, x - y) - leg) <= tolerance
                      and abs(hypot(h, x) - dist(xyz[b], xyz[d])) <= tolerance
                      and abs(hypot(h, y) - dist(xyz[a], xyz[c])) <= tolerance):
                    starts.append((key, (d, c, x, y)))
        proposals = []
        for (a, b, first, second), step in starts:
            offsets, free = {a: 0., b: 0.}, []
            while step:
                d, c, x, y = step
                edge = tuple(sorted((d, c)))
                if edge not in auto or c in offsets or d in offsets:
                    break
                offsets[d], offsets[c] = offsets[a] + x, offsets[b] + y
                free.append((d, c))
                a, b = d, c
                step = links.get((a, b, first, second))
            else:
                proposals.append((offsets, free))
        # Two roots claiming the same site do not determine one continuation.
        claims = Counter(i for offsets, _ in proposals for i in offsets)
        for offsets, free in proposals:
            if any(claims[i] != 1 for i in offsets):
                continue
            shift = sum(uv[i][axis] - dx for i, dx in offsets.items()) / len(offsets)
            for i, dx in offsets.items():
                anchors.setdefault(i, [None, None])[axis] = shift + dx
            for d, c in free:
                lines.remove(tuple(sorted((d, c))))
                slopes.append((axis, d, c, offsets[c] - offsets[d]))
    return anchors, slopes


def _flips(uv, triangles):
    for i, tri in enumerate(triangles):
        if signed_double_area(uv, tri) < 0:
            yield i


def _improved(before, after, *, strict_stretch=False):
    if after.source_degenerate != before.source_degenerate or after.flipped or after.collapsed:
        return False
    if before.flipped or before.collapsed:
        return after.overlap_pairs <= before.overlap_pairs and after.invalid_faces <= before.invalid_faces
    if after.overlaps and not (after.overlaps < before.overlaps and
                               after.invalid_faces <= before.invalid_faces):
        return False
    if not before.valid and after.valid:
        return True
    if strict_stretch:
        return after.stretch_max < before.stretch_max and after.stretch_p95 <= before.stretch_p95
    return (after.stretch_max <= before.stretch_max * 1.001 and
            after.stretch_p95 <= before.stretch_p95 * 1.001)


def _stable_slide(points, charts, initial, candidate):
    # The two full charts alone miss mixed diagonals. For each quad,
    # compare its two ordered samples under both possible triangulations.
    # This bounds the global order statistics for every mixed chart.
    scores = []
    for cells in charts:
        before, after = _score(points, cells, initial), _score(points, cells, candidate)
        if not _improved(before, after):
            return False
        scores.append((before.cell_stretch, after.cell_stretch))
    if not scores or not all(a and b for a, b in scores):
        return True
    pairs = defaultdict(list)
    for i, (first, second) in enumerate(zip(*charts)):
        pairs[frozenset(first + second)].append(i)

    def bound(first, second, combine):
        values = []
        for indices in pairs.values():
            a = sorted(first[i] for i in indices)
            b = sorted(second[i] for i in indices)
            values.extend(map(combine, a, b))
        return sorted(values)

    (before_a, after_a), (before_b, after_b) = scores
    lower = bound(before_a, before_b, min)
    upper = bound(after_a, after_b, max)
    return all(upper[i] <= lower[i] * 1.001 for i in (-1, int(.95 * len(upper))))


@dataclass(frozen=True)
class _ContourChart:
    points: list
    triangles: list
    coords: list
    rings: dict
    roles: dict
    comparisons: tuple
    cycles: list
    protected: set
    skipped: int

    def values(self, output):
        return [output[f][i] for f, i in self.coords]


def _restore_orientation(points, triangles, initial, *, keep_middle=False, reliable_first=False):
    """A shared station can expose a flipped neighbour. Require strict progress."""
    placed = list(initial)
    previous = len(triangles)
    reliable, uncertain = [], False
    while True:
        bad = []
        for tri in triangles:
            signed = signed_double_area(placed, tri)
            if signed <= 0:
                area = source_area([points[i] for i in tri])
                if area:
                    bad.append((tri, area))
                    if reliable_first:
                        if _uncertain_tip(points, tri) is not None:
                            uncertain = True
                        elif signed < 0:
                            reliable.append((tri, area))
        if not bad:
            return tuple(placed)
        if len(bad) >= previous:
            return None
        if reliable_first:
            # A shared tip can fix a neighbouring sliver by itself. Rebuild
            # the failures once before moving any rounding-sensitive tips.
            if not reliable or not uncertain:
                return None
            bad, reliable_first = reliable, False
        else:
            previous = len(bad)
        for tri, area in bad:
            _develop_tip(points, tri, area, placed, keep_middle)


def _develop_tip(points, tri, area, placed, keep_middle, *, movable=None):
    """Release a failed automatic station using the opposite edge as a support.

    Use the longest source edge for conditioning. Develop only its third site,
    with the original winding and intrinsic along-edge and height ratios. A
    site is already shared by its entire sewn fan. Never cross a cut here.
    """
    order = ([tri.index(movable)] if movable is not None else
             sorted(range(3), key=lambda j: dist(points[tri[j-2]], points[tri[j-1]]), reverse=True))
    for k in order[:2]:
        i, j, tip = tri[k-2], tri[k-1], tri[k]
        x, y, z = points[i], points[j], points[tip]
        length2 = dist(x, y) ** 2
        along = (length2 + dist(x, z) ** 2 - dist(y, z) ** 2) / (2 * length2)
        a, b = placed[i], placed[j]
        du, dv = b[0]-a[0], b[1]-a[1]
        if not (du or dv):
            continue
        u, v = a[0] + along * du, a[1] + along * dv
        # A thin positive height must survive storage as a Blender float.
        rounding = abs(dv) * _step(u) + abs(du) * _step(v)
        # Below one stored step preserve the middle station of this nearly
        # straight row. Develop the nearer endpoint on the remaining support.
        if keep_middle and k == order[0] and area * (du * du + dv * dv) < rounding * length2:
            continue
        height = max(area / length2, rounding / (du * du + dv * dv))
        placed[tip] = _stored((u - dv * height, v + du * height))
        return


def _uncertain_tip(points, tri):
    """A long diagonal can put a tessellation tip inside source rounding error."""
    k = max(range(3), key=lambda k: dist(points[tri[k-2]], points[tri[k-1]]))
    a, b, m = tri[k-2], tri[k-1], tri[k]
    area = source_area([points[i] for i in tri])
    if not area:
        return None
    # Only uncertainty along the altitude can hide a real slope. Moving
    # a wall far along an unrelated coordinate must not relax the test.
    edge = subtract(points[b], points[a])
    normal = cross(edge, cross(subtract(points[m], points[a]), edge))

    def radius(i):
        return dot(tuple(map(abs, normal)), float32_half_widths(points[i]))

    if area * length(normal) > (radius(m) + max(radius(a), radius(b))) * length(edge):
        return None
    return m


def _precision_target(points, tris, quality, snapshot, sites, pins, guides, protected_sites=()):
    if not quality.exceeds_guide_budget or quality.worst_face is None:
        return None
    tri = tris[quality.worst_face]
    m = _uncertain_tip(points, tri)
    if m is None:
        return None
    locked = defaultdict(list)
    for pin in pins:
        locked[sites.get((pin.patch_id, pin.vertex_id))].append(pin)
    groups = _groups(snapshot, sites, tris)
    if None in locked or groups is None or any(None in run.stations for run in snapshot.runs):
        return None
    protected = {i for line in (*groups[0], *groups[1], *guides) for i in line}
    protected.update(protected_sites)
    protected.update(sites.get((end.patch_id, end.vertex_id)) for run in snapshot.runs
                     for end in (run.start, run.end) if end)
    # Tied maxima cannot designate a unique rail by tessellation order.
    tied = len(quality.stretches) > 1 and quality.stretches[-2] == quality.stretch_max
    if tied or m not in locked:
        protected.update(locked)
        protected.update(sites.get((s.patch_id, s.vertex_id)) for run in snapshot.runs for s in run.stations)
        return (), protected
    # Reconstruct only intermediate pins of one proven rail. The two end
    # pins, any other guide and the transverse coordinate must stay fixed.
    claims = Counter(sites.get((s.patch_id, s.vertex_id)) for run in snapshot.runs for s in run.stations)
    for run in snapshot.runs:
        if run.kind not in ("SHARED_A", "SHARED_B") or not run.stations:
            continue
        line = tuple(sites.get((p.patch_id, p.vertex_id)) if p else None
                     for p in (run.start, *run.stations, run.end))
        if (not set(tri).issubset(line) or m not in line[1:-1] or None in line
                or len(set(line)) != len(line) or any(i not in locked for i in line)
                or run.issues):
            continue
        if all(i not in protected and claims[i] == len(locked[i]) == 1 and locked[i][0].source == "STATION"
               and station.bridge_offset is None for i, station in zip(line[1:-1], run.stations)):
            return tuple(zip(line, (0., *(s.fraction for s in run.stations), 1.))), protected
    return None


def _precision_fans(points, tris, trial, protected, before):
    """Test each possible support against every triangle sharing the moving site."""
    fans = defaultdict(list)
    targets = []
    for tri in tris:
        for i in tri:
            fans[i].append(tri)
        if _uncertain_tip(points, tri) is not None:
            quality = _score(points, [tri], trial)
            if quality.exceeds_guide_budget:
                targets.append((quality.stretch_max, tri))
    # The most distorted incident triangle nominates a site once. Rescoring
    # an entire fan for every one of its spokes would be cubic in valence.
    visited = set(protected)
    for _, tri in sorted(targets, key=lambda item: (-item[0], sorted(points[j] for j in item[1]))):
        best = None
        area = source_area([points[i] for i in tri])
        for i in tri:
            if i in visited:
                continue
            visited.add(i)
            local = fans[i]
            old = _score(points, local, trial)
            saved = trial[i]
            try:
                _develop_tip(points, tri, area, trial, False, movable=i)
            except OverflowError:
                continue
            new = _score(points, local, trial)
            position, trial[i] = trial[i], saved
            if (new.flipped or new.collapsed or new.source_degenerate or new.stretch_max >= old.stretch_max
                    or not new.overlap_pairs <= old.overlap_pairs
                    or sum(s > before.stretch_p95 for s in new.stretches)
                    > sum(s > before.stretch_p95 for s in old.stretches)):
                continue
            gain = fsum(map(log, old.stretches)) - fsum(map(log, new.stretches))
            if gain > 0 and (best is None or gain > best[0]):
                best = gain, i, position
        if best:
            trial[best[1]] = best[2]


def _restore_precision(points, tris, stored, target, before):
    rail, protected = target
    trial = list(stored)
    if rail:
        a, b = stored[rail[0][0]], stored[rail[-1][0]]
        axis = int(abs(b[1] - a[1]) > abs(b[0] - a[0]))
        across = [stored[i][1-axis] for i, _ in rail]
        if any(i in protected for i, _ in rail[1:-1]) or max(across) - min(across) > max(map(_step, across)):
            return None
        step = b[axis] - a[axis]
        for i, fraction in rail[1:-1]:
            value = list(stored[i])
            value[axis] = a[axis] + step * fraction
            trial[i] = _stored(value)
        if any((trial[j][axis] - trial[i][axis]) * step <= 0
               for (i, _), (j, _) in zip(rail, rail[1:])):
            return None
    else:
        _precision_fans(points, tris, trial, protected, before)
    after = _score(points, tris, trial)
    if (not after.flipped and not after.collapsed
            and after.stretch_max < before.stretch_max and after.stretch_p95 <= before.stretch_p95
            and preserves_overlap(tris, stored, trial, before, after)):
        return trial, after
    return None


def _profile(snapshot, xyz, triangles, uv, sites, faces):
    """Use the two existing rails as the limits of a regular quad lattice."""
    from scaffold_core.layer_5_runtime.uv_quality import strip_grid

    closed_ends = not any(run.kind == "FREE" for run in snapshot.runs)
    before = _score(xyz, triangles, uv)
    if closed_ends and not (before.flipped or before.collapsed):
        return None, "UNCHANGED"
    groups = _groups(snapshot, sites, triangles)
    if not groups:
        return None, "UNRESOLVED_ROW"
    rails = {tuple(sorted(pair)) for row in groups[1] for pair in zip(row, row[1:])}
    rows = strip_grid(faces, rails)
    if not rows:
        return None, "INCOMPLETE_GRID"
    columns = tuple(zip(*rows))
    # Bias neither side when the middle runs through a face rather than a line.
    # With both ends constrained a folded interior cell needs the full
    # correspondence of the two rails. A free end can still taper.
    guides = list(columns) if closed_ends else [columns[0], columns[-1]]
    if not closed_ends and len(columns) % 2:
        guides.append(columns[len(columns) // 2])
    solved = solve_conformal(xyz, triangles, uv, equal_u=guides, equal_v=rows,
                             ordered=(*rows, *columns), density=1.)
    if solved.reason:
        return None, solved.reason
    stored = tuple(map(_stored, solved.uv))
    if not _improved(before, _score(xyz, triangles, stored)):
        return None, "QUALITY"
    return stored, f"SLIDING_GRID {len(rows)} rows, {len(guides)} guides"


def _reverse_runs(snapshot, sites):
    """Two consecutive steps on the same line cannot leave a site in the same direction."""
    ends = defaultdict(dict)
    for run in snapshot.runs:
        if run.kind not in ("SHARED_A", "SHARED_B") or not run.line_id or run.issues:
            continue
        if run.kind == "SHARED_A":
            delta = run.delta_b if run.delta_b_available else None
        else:
            delta = run.delta_a if run.delta_a_available else None
        if not delta:
            continue
        a, b = (sites.get((point.patch_id, point.vertex_id)) for point in (run.start, run.end))
        if a is None or b is None or a == b:
            continue
        for site, peer, step in ((a, b, delta), (b, a, -delta)):
            ends[run.start.patch_id, run.line_id, run.kind, site, step > 0][run.run_id] = peer
    return {key for group in ends.values() if len(set(group.values())) > 1 for key in group}


def _local(xyz, triangles, uv, targets, free, base, tied, *, strict_stretch=False):
    # Preserve the surrounding graph down to Blender rounding. Reimposing
    # equality on hard pins can turn roundoff into conflicting anchors.
    solved = solve_conformal(xyz, triangles, uv, density=1., shape_faces=targets,
                             anchors={i: tied.get(i) if i in free else p for i, p in enumerate(uv) if i not in free or i in tied},
                             shape_steps=4, shape_weight=12., proximity=0.01)
    if not solved.reason:
        placed = tuple(map(_stored, solved.uv))
        if _improved(base, _score(xyz, triangles, placed), strict_stretch=strict_stretch):
            return placed
    return None


def _source_domain(xyz, triangles, base):
    """The solve, slit banks and precision repair share the same fixed contacts."""
    if not base.source_degenerate:
        return triangles, set()
    usable, fixed = [], set()
    for tri in triangles:
        if source_area([xyz[i] for i in tri]):
            usable.append(tri)
        else:
            fixed.update(tri)
    return usable, fixed


def _trial(snapshot, xyz, triangles, uv, sites, guides, pins, faces, base, usable, fixed, sloped, tied):
    if not base.source_degenerate:
        return _fit(snapshot, xyz, triangles, uv, sites, guides, pins, faces, base, fixed, sloped, tied)
    # A zero-area bridge may leave several fans touching at just one site.
    if len({i for tri in usable for i in tri}) != len(uv):
        return None, "SOURCE_DEGENERATE"
    components = defaultdict(set)
    for label, tri in zip(edge_components(usable), usable):
        components[label].update(uv[i] for i in tri if i in fixed)
    if any(len(points) < 2 for points in components.values()):
        return None, "SOURCE_DEGENERATE MISSING_GAUGE"
    # Local shape targets use triangle indices in this reduced energy only.
    placed, reason = _fit(snapshot, xyz, usable, uv, sites, guides, pins, faces,
                          _score(xyz, usable, uv), fixed, sloped, tied)
    if placed and not _improved(base, _score(xyz, triangles, placed), strict_stretch=reason == "LOCAL_FREE"):
        placed, reason = None, "QUALITY"
    return placed, f"{reason} SOURCE_ISOLATED {base.source_degenerate}/{len(triangles)}"


def _fit(snapshot, xyz, triangles, uv, sites, guides, pins, faces, base, fixed, sloped=None, tied={}):
    if getattr(snapshot, "station_axis", None):
        # The projected levels already constrain this fill. Keep a valid
        # seed until the stored contour and both quad diagonals are checked.
        levels = getattr(snapshot, "level_anchors", ()) or any(p.source == "RELIEF_LEVEL" for p in pins or ())
        if base.valid and levels:
            return None, "RELIEF_LEVEL_SEED"
        # A complete, sound station transfer has no fabric left to fill.
        # Fitting again would let the choice of diagonal move a measured rail.
        if base.valid and not base.exceeds_guide_budget and pins and {
                sites.get((p.patch_id, p.vertex_id)) for p in pins
                if p.source in ("RELIEF", "RELIEF_END")} == set(range(len(uv))):
            return None, "RELIEF_STATION_SEED"
        # Only the station coordinate is structural. Let the energy choose
        # the transverse motion, keeping slit banks and the gauge distinct.
        anchors = {i: uv[i] for i in fixed}
        if levels:
            # A panel ends at a non-quad. A different ear of that polygon
            # must not pull the neighbouring panel into a different frame.
            anchors.update((i, uv[i]) for face in faces if len(face) != 4 for i in face)
        for pin in pins or ():
            i = sites.get((pin.patch_id, pin.vertex_id))
            if i is None:
                return None, "RELIEF_SITE_AMBIGUOUS"
            if pin.source == "RELIEF_END":
                anchors[i] = uv[i]
            else:
                anchors.setdefault(i, (None, uv[i][1]))
        charts = comparison_triangulations(xyz, triangles, faces)
        # Average the two legal quad diagonals in the same energy. Each
        # non-quad appears twice as well, so double the proximity term.
        if charts:
            fit = solve_conformal(xyz, charts[0] + charts[1], uv, anchors=anchors, density=1.,
                                  proximity=2 * DEFAULT_PROXIMITY)
        else:
            fit = solve_conformal(xyz, triangles, uv, anchors=anchors, density=1.)
        if fit.reason:
            return None, f"RELIEF_STATIONS {fit.reason}"
        candidate = tuple(map(_stored, fit.uv))
        if _improved(base, _score(xyz, triangles, candidate)):
            if not _stable_slide(xyz, charts, uv, candidate):
                return None, "RELIEF_DIAGONAL_QUALITY"
            return candidate, "RELIEF_SLIDING"
        return None, "RELIEF_STATIONS QUALITY"
    protected = set(guides)
    spans = (defaultdict(set), defaultdict(set)) if snapshot.frame == "FRAME_FREE" else None
    groups = _groups(snapshot, sites, triangles, protected, spans)
    if groups is None:
        return None, "UNRESOLVED_ROW"
    u, v, paths, released = groups
    anchors, slopes = _slope_anchors(xyz, faces, uv, (u, v), spans, protected) if spans else ({}, ())
    if sloped is not None:
        sloped.update(k for k, face in enumerate(faces) if any({d, c} <= {*face} for _, d, c, _ in slopes))
    for i in fixed:
        if i in anchors and any(a is not None and a != b for a, b in zip(anchors[i], uv[i])):
            return None, "ANCHOR_CONFLICT"
        anchors[i] = uv[i]
    for i, place in tied.items():
        anchors.setdefault(i, place)
    # A valid free chart with no solved direction may have arbitrary
    # orientation. Its raw A/B names cannot fix a direction in this frame.
    if base.valid and not any(map(_leans, released)) and (not pins or not slopes and not any(
            abs(uv[i][a] - uv[g[0]][a]) > 1.e-5
            for a, lines in enumerate((u, v)) for g in lines for i in g)):
        # A satisfied skeleton can still enclose a badly stretched triangle.
        # Preserve all pins, rows and already satisfied height guides.
        if pins and base.exceeds_guide_budget and base.worst_face is not None:
            locked = {sites.get((p.patch_id, p.vertex_id)) for p in pins}
            tri = set(triangles[base.worst_face])
            aligned = [(i, j) for i, j in guides if uv[i][0] == uv[j][0] or uv[i][1] == uv[j][1]]
            free = tri.difference(locked, fixed, *u, *v, *aligned)
            if None not in locked and free:
                placed = _local(xyz, triangles, uv, (base.worst_face,), free, base, tied, strict_stretch=True)
                if placed:
                    return placed, "LOCAL_FREE"
        return None, "UNCHANGED"
    # An isolated inversion with an otherwise satisfied skeleton needs no
    # change of gauge. Hold its surroundings fixed during the local step.
    bad = tuple(_flips(uv, triangles))
    if bad and not slopes and not base.collapsed:
        free = {i for k in bad for i in triangles[k]} - fixed
        if free and not any(i in free for line in u + v for i in line):
            placed = _local(xyz, triangles, uv, bad, free, base, tied)
            if placed:
                return placed, "LOCAL"
    if not (u or v):
        return None, "NO_AXES"
    if guides:
        # Choose the common axis once for the chart. Never rotate a single
        # patch independently of the connected skeleton.
        axis = min((0, 1), key=lambda k: sum(abs(uv[i][k] - uv[j][k]) for i, j in guides))
        (u, v)[axis].extend(guides)
    solved = solve_conformal(xyz, triangles, uv, equal_u=u, equal_v=v, ordered=paths, density=1., anchors=anchors)
    if solved.reason:
        return None, solved.reason
    placed = tuple(map(_stored, solved.uv))
    if any((placed[c][axis] - placed[d][axis]) * step <= 0 for axis, d, c, step in slopes):
        return None, "SLOPE_LOST"
    if not _improved(base, _score(xyz, triangles, placed)):
        return None, "QUALITY"
    if slopes:
        return placed, f"SLIDING_SLOPES {len(slopes)}"
    return placed, "SLIDING" if not released else f"SLIDING_RELEASED {len(released)}"


def _keeps_station(role, stored, fixed, resolution=0.):
    # Only an interior support can use the contour's numerical resolution.
    # Shared stations are exact and endpoints also fix the transverse gauge.
    if role == "RELIEF_END":
        return fixed == stored
    if role == "RELIEF_SUPPORT":
        return abs(fixed[1] - stored[1]) <= max(_step(stored[1]), resolution)
    return fixed[1] == stored[1]


def _width(ring):
    """The least transverse reach of a source face over its own edges."""
    return min((max(length(cross(subtract(b, a), subtract(p, a))) for p in ring) / dist(a, b)
                for a, b in zip(ring, ring[1:] + ring[:1]) if dist(a, b)), default=0.)


def _within_budget(points, tris, uv, widths, before, after):
    """A repair may touch a neighbour as far as the assembly may: its budget on the narrower of two source faces."""
    density = sqrt(sum(abs(signed_double_area(uv, t)) for t in tris)
                   / sum(source_area([points[i] for i in t]) for t in tris))
    new = after.overlap_pairs - before.overlap_pairs
    if any(_triangles_overlap(*([uv[i] for i in tris[k]] for k in pair),
                              RESIDUAL_TOLERANCE_PER_SPAN * density * min(widths[k] for k in pair)) for pair in new):
        return after
    return replace(after, overlaps=after.overlaps - len(new), overlap_pairs=after.overlap_pairs - new,
                   invalid_faces=after.invalid_faces & before.invalid_faces)


def _best_orientation(points, tris, stored, before, widths):
    """Use a common frame and protect every previously unaffected triangle."""
    candidate = best = accepted = None
    for keep, retry in ((True, False), (False, False), (False, True)):
        if retry and (candidate or not before.flipped or before.flipped + before.collapsed < 2):
            break
        try:
            fixed = _restore_orientation(points, tris, stored, keep_middle=keep, reliable_first=retry)
        except OverflowError:
            continue
        if fixed and fixed != candidate:
            quality = _score(points, tris, fixed)
            key = quality.overlaps, quality.stretch_max, quality.stretch_p95
            if (best is None or key < best) and _improved(
                    before, _within_budget(points, tris, fixed, widths, before, quality)):
                candidate, best, accepted = fixed, key, quality
    if candidate and before.collapsed and best[1] > before.stretch_max:
        # A full tip displacement can transfer a collapse to the opposite
        # incident face. Test a shared displacement in the stored grid.
        middle = tuple(_stored(((a + c) / 2, (b + d) / 2))
                       for (a, b), (c, d) in zip(stored, candidate))
        quality = _score(points, tris, middle)
        judged = _within_budget(points, tris, middle, widths, before, quality)
        if (_improved(before, judged) and quality.overlaps <= best[0]
                and quality.stretch_max < best[1] and quality.stretch_p95 <= best[2]):
            return middle, quality
    return candidate, accepted


def _released_runs(snapshot, sites, seed, fixed, *, placed=None):
    """Report exactly which shared coordinates lose equality in the local frame."""
    for run in snapshot.runs:
        if run.kind not in ("SHARED_A", "SHARED_B"):
            continue
        axis = int(run.kind == "SHARED_B")
        indices = [sites.get((v.patch_id, v.vertex_id)) for v in (run.start, *run.stations, run.end) if v]
        ids = [i for i in indices if i is not None]
        if len(ids) < 2 or len({seed[i][axis] for i in ids}) != 1:
            continue
        if placed is None:
            released = len({fixed[i][axis] for i in ids}) > 1
        else:
            # A similarity can rotate a row. Compare the transverse component
            # of the correction, cancelling the common translation and stored roundoff.
            a, b = placed[ids[0]], placed[ids[-1]]
            dx, dy = b[0] - a[0], b[1] - a[1]
            released = len({dx * (fixed[i][1] - placed[i][1]) - dy * (fixed[i][0] - placed[i][0])
                            for i in ids}) > 1
        if released:
            yield run.run_id


def fill_lines(result, faces, xyz, triangles, uv, standing):
    """The map with the inside of every patch beside a line laid by its shape filled by the conformal weighted by area, between
    its pins and its border; the axes along which its lines slid; and the numbers of the lines beside a patch whose fill
    refused: it keeps the fill of Blender. standing: the lines whose own pins this map has."""
    patch_of, lines, charts = result.patch_by_source_face, patches_in_columns(result, standing), defaultdict(list)
    pins, placed, columns = {(pin.patch_id, pin.vertex_id) for pin in result.vertices if pin.pinned}, dict(uv), {}
    for f in faces:
        charts[patch_of[f]].append(f)
    for patch in sorted(set().union(*lines.values())):
        fs = charts[patch]
        ids = iter(uv_sites([faces[f] for f in fs], [at for f in fs for at in uv[f]]))
        rings = {f: [next(ids) for _ in faces[f]] for f in fs}
        at = {j: (xyz[v], here) for f in fs for j, v, here in zip(rings[f], faces[f], uv[f])}
        uses = Counter(frozenset(pair) for ring in rings.values() for pair in zip(ring, ring[1:] + ring[:1]))
        hold = {j for f in fs for j, v in zip(rings[f], faces[f]) if (patch, result.vertex_by_face_corner.get((f, f"v{v}"))) in pins}
        hold.update(j for pair, count in uses.items() if count == 1 for j in pair)
        cells = [[rings[f][i] for i in cell] for f in fs for cell in triangles[f]]
        cells = [cell for cell in cells if source_area([at[j][0] for j in cell])]
        number = {j: k for k, j in enumerate(dict.fromkeys(j for cell in cells for j in cell))}
        if inside := number.keys() - hold:
            fit = solve_conformal([at[j][0] for j in number], [[number[j] for j in cell] for cell in cells], [at[j][1] for j in number],
                                  shape_weight=0., proximity=0., anchors={number[j]: at[j][1] for j in hold & number.keys()})
            if fit.reason:
                continue
            for f in fs:
                placed[f] = tuple(_stored(fit.uv[number[j]]) if j in inside else here for j, here in zip(rings[f], uv[f]))
        columns[patch] = {result.line_outcomes[line].slide for line, beside in lines.items() if patch in beside}
    return placed, columns, {line for line, beside in lines.items() if not beside <= columns.keys()}


def refine_quilts(result, faces, xyz, triangles, uv, layout, *, strip_rows=False,
                  released_runs=None, cyclic=None, lost_slopes=None, columns={}):
    """Faces and triangle corners use source face IDs and polygon-local indices."""
    owners = {f: result.assembly.island_by_patch_id[result.patch_by_source_face[f]] for f in faces}
    charts = defaultdict(list)
    for f, island in owners.items():
        charts[island].append(f)
    corner_owner = [owners[f] for f in faces for _ in faces[f]]
    size, uses = edge_uses(faces.values())
    unsafe = {corner_owner[i] for sides in uses.values() if len(sides) > 2 for i, _ in sides}

    def partition(mapped):
        return edge_sites(size, uses, [p for f in faces for p in mapped[f]])

    def rows(rings, values):
        return {f: tuple(values[i] for i in ring) for f, ring in rings.items()}

    support = defaultdict(list)
    for f, i, j in getattr(layout, "axis_edges", ()):
        support[f].append((i, j))
    supported = defaultdict(list)
    for pin in result.vertices:
        if pin.pinned:
            supported[pin.island_id].append(pin)
    seed = seed_levels(result, faces, uv, supported)
    if seed is not uv and partition(seed) != partition(uv):
        raise ValueError("RELIEF_LEVEL_CUT_CHANGED")
    uv = seed
    original, base_info = layout(uv) if layout else (uv, {})
    trial, diagnostics, checks = dict(uv), {}, {}
    releases, repairs, contours = {}, {}, {}
    slits, slit_data = defaultdict(list), {}
    for edge in getattr(result, "self_seam_edges", ()):
        if edge.slit:
            slits[result.assembly.island_by_patch_id[edge.patch_id]].append(edge)
    conflicts = {s.island_id for s in getattr(result, "skeletons", ()) if s.line_frame_conflicts}
    held = held_sites(result) if getattr(result, "line_outcomes", ()) else ()
    lost_slopes = {} if lost_slopes is None else lost_slopes
    for snapshot in result.constraints:
        island = snapshot.island_id
        if island in unsafe:
            diagnostics[island] = "NONMANIFOLD"
            continue
        if getattr(snapshot, "profile_grid_pinned", False):
            continue
        profile = snapshot.frame == "STRIP" and not getattr(snapshot, "station_axis", None)
        if profile and not strip_rows:
            continue
        fs = charts[island]
        corners = [(f, i) for f in fs for i in range(len(faces[f]))]
        flat = [uv[f][i] for f, i in corners]
        ids = uv_sites([faces[f] for f in fs], flat)
        reps = sorted(set(ids))
        dense = {n: j for j, n in enumerate(reps)}
        index = {key: dense[n] for key, n in zip(corners, ids)}
        sites = {}
        for (f, i), j in index.items():
            vid = result.vertex_by_face_corner.get((f, f"v{faces[f][i]}"))
            if vid is not None:
                key = result.patch_by_source_face[f], vid
                if sites.setdefault(key, j) != j:
                    sites[key] = None
        coords = [corners[n] for n in reps]
        points = [xyz[faces[f][i]] for f, i in coords]
        tris = [tuple(index[f, i] for i in triplet) for f in fs for triplet in triangles[f]]
        if not tris or len(tris) != len(corners) - 2 * len(fs):
            diagnostics[island] = "INCOMPLETE_TESSELLATION"
            continue
        guides = sorted({tuple(sorted((index[f, i], index[f, j]))) for f in fs for i, j in support[f]})
        try:
            initial = [flat[n] for n in reps]
            rings = {f: tuple(index[f, i] for i in range(len(faces[f]))) for f in fs}
            polygons = tuple(rings.values())
            if profile:
                candidate, reason = _profile(snapshot, points, tris, initial, sites, polygons)
            else:
                base = _score(points, tris, initial)
                stations = getattr(snapshot, "station_axis", None)
                if stations and cyclic:
                    roles = {sites.get((p.patch_id, p.vertex_id)): p.source for p in supported[island]}
                    contours[island] = _ContourChart(
                        points, tris, coords, rings, roles,
                        comparison_triangulations(points, tris, polygons),
                        *contour_checks(points, tris, polygons, cyclic))
                usable, contacts = _source_domain(points, tris, base)
                contacts |= {sites[key] for key in sites.keys() & held} - {None}
                mesh_scale = getattr(layout, "mesh_scale", None) if stations else None
                if island in slits and (base.overlaps or mesh_scale):
                    keys = {(f, f"v{faces[f][i]}"): (j, f"v{faces[f][(i+1) % len(faces[f])]}")
                            for (f, i), j in index.items()}
                    paths = tuple(slit_paths(slits[island], keys))
                    locked = {sites.get((p.patch_id, p.vertex_id)) for p in supported.get(island, ())}
                    locked.update(sites.get((s.patch_id, s.vertex_id)) if s else None for run in snapshot.runs
                                  if run.kind in ("SHARED_A", "SHARED_B") for s in (run.start, *run.stations, run.end))
                    groups = _groups(snapshot, sites, tris)
                    if paths and None not in locked and groups is not None:
                        locked.update(i for line in groups[0] + groups[1] for i in line)
                        locked.update(contacts)
                        slit_data[island] = points, tris, coords, rings, paths, locked, guides, mesh_scale
                sloped, tied = set(), {}  # tied: what holds of the place of a vertex in columns
                for (f, _), j in index.items():
                    if axes := columns.get(result.patch_by_source_face[f]):
                        tied[j] = initial[j][0] if "AXIS_B" in axes else None, initial[j][1] if "AXIS_A" in axes else None
                trial_args = points, tris, initial, sites, guides, supported.get(island), polygons, base, usable, contacts, sloped, tied
                candidate, reason = _trial(snapshot, *trial_args)
                # The frame and the ordered rail disagree. A reversal only
                # licenses a retry when the current UV actually folds over.
                if (candidate is None and island in conflicts and snapshot.frame == "UNFOLDED"
                        and not guides and not snapshot.rows_a and not snapshot.rows_b
                        and next(_flips(initial, tris), None) is not None):
                    blocked = _reverse_runs(snapshot, sites)
                    if blocked:
                        relaxed = replace(snapshot, runs=tuple(r for r in snapshot.runs if r.run_id not in blocked))
                        candidate, reason = _trial(relaxed, *trial_args)
                        reason += f" RAIL_REVERSAL_RELEASED {len(blocked)}"
                lost_slopes[island] = tuple(fs[k] for k in sorted(sloped))
                if candidate is None and island in supported:
                    banks = (sites.get((edge.patch_id, result.vertex_by_face_corner.get((f, v))))
                             for edge in slits.get(island, ()) for f in edge.faces for v in edge.vertices)
                    target = _precision_target(points, tris, base, snapshot, sites, supported[island],
                                               guides, contacts.union(banks))
                    if target and reason == "UNCHANGED":
                        reason = "BASE_FILL"
                    # The common station datum is a second float32 write.
                    # A thin ear may lose its sign only at that last write.
                    orientation = base
                    if getattr(snapshot, "station_axis", None) and not (base.flipped or base.collapsed):
                        orientation = _score(points, tris, [original[f][i] for f, i in coords])
                    orient = 0 < orientation.flipped + orientation.collapsed < len(tris) - base.source_degenerate
                    if island in contours and contour_fold(contours[island].cycles, contours[island].values(original)):
                        # Avoid a preliminary move driven by one arbitrary
                        # tessellation. All ears get a single shared correction.
                        orient = False
                    if target or orient:
                        # Wait for the final layout. Blender's temporary island
                        # offsets and rotation are not the final float32 grid.
                        widths = [w for f in fs for w in [_width([xyz[v] for v in faces[f]])] * len(triangles[f])]
                        repairs[island] = snapshot, sites, rings, orient, target, contacts, widths
                        checks[island] = points, tris, coords
        except OverflowError:
            candidate, reason = None, "FLOAT32_OVERFLOW"
        if reason != "UNCHANGED":
            diagnostics[island] = reason
        if candidate is None:
            continue
        releases[island] = tuple(_released_runs(snapshot, sites, initial, candidate))
        checks[island] = points, tris, coords
        trial.update(rows(rings, candidate))

    if not checks and not slit_data and not contours:
        return original, base_info, diagnostics
    baseline = partition(original)

    def changed_cuts(mapped):
        return {corner_owner[k] for a, b in zip(baseline, partition(mapped), strict=True) if a != b for k in (a, b)}

    def place(active):
        data = {f: trial[f] if owners[f] in active else uv[f] for f in faces}
        return layout(data) if layout else (data, {})

    @cache
    def judge(island, stored):
        """One stored UV, one answer: nothing else read here changes between the passes of this call.

        A pass writes diagnostics only for the quilts it drops."""
        points, tris, coords = checks[island]
        seed_map = [original[f][i] for f, i in coords]
        before = _score(points, tris, seed_map)
        if island in repairs:
            snapshot, sites, rings, orient, target, contacts, widths = repairs[island]
            fixed, quality, turned, improved = None, before, False, None
            if orient:
                fixed, quality = _best_orientation(points, tris, stored, before, widths)
                turned = bool(fixed)
            if target and quality and not (quality.flipped or quality.collapsed):
                improved = _restore_precision(points, tris, fixed or stored, target, quality)
                if improved:
                    fixed, quality = improved
            if fixed is None:
                return "STORED_QUALITY", quality, None
            if any(fixed[i] != stored[i] for i in contacts):
                return "SOURCE_CONTACT_MOVED", quality, None
            if getattr(snapshot, "station_axis", None):
                for pin in supported[island]:
                    i = sites.get((pin.patch_id, pin.vertex_id))
                    if i is None or not _keeps_station(pin.source, stored[i], fixed[i]):
                        return "RELIEF_STATION_MOVED", quality, None
            seed = [uv[f][i] for f, i in coords]
            released = tuple(_released_runs(snapshot, sites, seed, fixed, placed=stored))
            return None, quality, (rows(rings, fixed), released, turned, bool(improved))
        quality, reason = _score(points, tris, stored), None
        if not _improved(before, quality, strict_stretch=diagnostics[island].startswith("LOCAL_FREE")):
            reason = "STORED_QUALITY"
        # Never restore a folded seed just because the improved chart
        # still needs the common contour pass. All ears and both quad
        # diagonals are mandatory again after that pass.
        elif before.valid and island in contours and contour_fold(contours[island].cycles, stored):
            reason = "STORED_CONTOUR_FOLD"
        elif island in contours and not _stable_slide(points, contours[island].comparisons, seed_map, stored):
            reason = "STORED_DIAGONAL_QUALITY"
        return reason, quality, None

    active = set(checks)
    while active:
        try:
            output, info = place(active)
        except ValueError:
            # Placement has no per-chart error contract. Isolate refusals only
            # on this exceptional path, never invoking Blender or solving again.
            kept = set()
            for island in sorted(active):
                try:
                    place(kept | {island})
                except ValueError as exc:
                    diagnostics[island] = f"LAYOUT_REFUSED {exc}"
                else:
                    kept.add(island)
            if active == kept:
                raise
            active = kept
            continue
        rejected, corrected, reoriented, measured = {}, set(), set(), {}
        output = dict(output)
        for island in active:
            reason, quality, repair = judge(island, tuple(output[f][i] for f, i in checks[island][2]))
            if reason:
                rejected[island] = reason
            if repair:
                moved, releases[island], turned, improved = repair
                output.update(moved)
                if turned:
                    reoriented.add(island)
                if improved:
                    corrected.add(island)
            if island in slit_data:
                measured[island] = quality
        changed = changed_cuts(output)
        if changed:
            rejected.update(dict.fromkeys(active.intersection(changed) or active, "CUT_CHANGED"))
        if not rejected:
            break
        for island, reason in rejected.items():
            prior = diagnostics[island]
            diagnostics[island] = f"{reason} {prior}" if "SOURCE_" in prior else reason
        active.difference_update(rejected)
    else:
        output, info = dict(original), base_info
        corrected, reoriented, measured = set(), set(), {}
    proposals = {}
    for island, chart in contours.items():
        stored = chart.values(output)
        if None in chart.roles:
            diagnostics[island] = f"CONTOUR_SITE_AMBIGUOUS {diagnostics.get(island, 'BASE_FILL')}"
            continue
        limits = {}
        shared = support_contours(chart.points, chart.triangles, chart.roles, cyclic)
        covered = [set(r) for r, _ in shared]
        checks = shared + [(r, m) for r, m in chart.cycles if not any(c.issuperset(r) for c in covered)]
        fixed, note = guard_contours(chart.points, chart.triangles, checks, stored, chart.roles,
                                     chart.protected, support_limits=limits, required=chart.cycles if shared else ())
        if shared and note:
            note = f"SUPPORT_CONTOUR {note}"
        if chart.skipped:
            note = f"CYCLIC_LIMIT {chart.skipped} {note}".strip()
        if note:
            diagnostics[island] = f"{note} {diagnostics.get(island, 'BASE_FILL')}"
        if fixed is None:
            continue
        seed = chart.values(original)
        if any(not _keeps_station(role, stored[i], fixed[i], limits.get(i, 0.)) or
               (role == "RELIEF_SUPPORT" and not _keeps_station(role, seed[i], fixed[i], limits.get(i, 0.)))
               for i, role in chart.roles.items()):
            diagnostics[island] = f"CONTOUR_STATION_MOVED {diagnostics[island]}"
            continue
        proposals[island] = rows(chart.rings, fixed)
    # The stored contour can resolve unrelated crossings. Judge both banks
    # against that accepted map, retaining its contacts and alternative ears.
    slit_updates = set()
    for island, (points, tris, coords, rings, paths, locked, guides, scale) in slit_data.items():
        mapped = proposals.get(island, output)
        stored = [mapped[f][i] for f, i in coords]
        chart = contours.get(island)
        if chart:
            locked.update(chart.protected)
        for i, j in guides:
            if stored[i][0] == stored[j][0] or stored[i][1] == stored[j][1]:
                locked.update((i, j))
        quality = None if island in proposals else measured.get(island)
        try:
            fixed = refine_slits(points, tris, stored, paths, locked, quality or _score(points, tris, stored),
                                 mesh_scale=scale, comparisons=chart.comparisons if chart else ())
        except OverflowError:
            diagnostics[island] = f"SLIT_FLOAT32_OVERFLOW {diagnostics.get(island, 'BASE_FILL')}"
            continue
        if fixed is None or (chart and contour_fold(chart.cycles, fixed)):
            continue
        proposals[island] = rows(rings, fixed)
        slit_updates.add(island)
    # Verify the global cut once. On contact, withdraw only affected
    # proposals and check again against the restored neighbours.
    while proposals:
        placed = dict(output)
        for update in proposals.values():
            placed.update(update)
        changed = changed_cuts(placed)
        if not changed:
            output = placed
            break
        for island in (proposals.keys() & changed) or set(proposals):
            del proposals[island]
            code = "SLIT_CUT_CHANGED" if island in slit_updates else "CONTOUR_CUT_CHANGED"
            diagnostics[island] = f"{code} {diagnostics.get(island, 'BASE_FILL')}"
    for island, chart in contours.items():
        final = chart.values(output)
        if contour_fold(chart.cycles, final):
            raise ValueError(f"CONTOUR_FOLD {island} {diagnostics.get(island, 'BASE_FILL')}")
        if any(not _score(chart.points, cells, final).valid for cells in chart.comparisons):
            raise ValueError(f"CONTOUR_QUAD_QUALITY {island} {diagnostics.get(island, 'BASE_FILL')}")
    for island in active.difference(repairs):  # its trial is in the map, and the slopes in it
        lost_slopes.pop(island, None)
    if (proposals or active.intersection(repairs)) and hasattr(layout, "measure"):
        info = layout.measure(output, info["charts"])
    for island in reoriented:
        diagnostics[island] = f"LOCAL_ORIENTATION {diagnostics[island]}"
    for island in corrected:
        diagnostics[island] = f"LOCAL_PRECISION {diagnostics[island]}"
    for island in slit_updates.intersection(proposals):
        diagnostics[island] = f"LOCAL_SLIT_BANKS {diagnostics.get(island, 'BASE_FILL')}"
    if released_runs is not None:
        released_runs.update((k, v) for k, v in releases.items() if k in active and v)
    return output, info, diagnostics
