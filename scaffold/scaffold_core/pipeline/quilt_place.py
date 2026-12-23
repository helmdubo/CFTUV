"""
Layer: pipeline

Rules:
- Place a verified quilt where the user left it in the working map. Similarities only: no shape comes from the map.
- Home is the answer the map was written from, with the scale of the setting then. Map against home is the hand of the
  user, whatever became of the mesh, the cuts or the setting since.
- What the word of this press cut or joined is solved in another frame, and the user did not ask for a turn: it keeps
  the turn it had, and its home is the new answer. A switch or an edit of the mesh gives the pose of the answer.
- The exact half of the mesh area and the float32 step decide, and the order of the mesh breaks a tie.
- A sewn quilt goes where its largest part lies, so of the parts of a cut one the largest stays: `_larger_first` at both.
"""

from __future__ import annotations

from bisect import bisect_left
from collections import Counter, defaultdict
from itertools import accumulate, count
from math import fsum, ldexp

from scaffold_core.layer_5_runtime.axis_solve import component_roots
from scaffold_core.layer_5_runtime.uv_quality import closed, stored_uv
from scaffold_core.pipeline.height_layout import _area, _edge_keys, _f32, visible_residual
from scaffold_core.pipeline.seam_plan import _equal


def _pairs(points, mirrored=False):
    return [(z.real, -z.imag if mirrored else z.imag) for z in points]


def _same(points, others):
    return closed(_pairs(points), _pairs(others))


def _halves(samples):
    """Where half of the weight is reached and where it is passed: one value unless they part in two exact halves."""
    order = sorted(samples)
    twice = list(accumulate(2 * w for _, w in order))
    return [order[bisect_left(twice, half)][0] for half in (twice[-1] // 2, twice[-1] // 2 + 1)]


def _axes(samples):
    return [(z.real, w) for z, w in samples], [(z.imag, w) for z, w in samples]


def _middle(samples):
    """The weighted median of each axis. Of two exact halves, the side of the first corner: the way back undoes it."""
    return complex(*(low if axis[0][0] <= low else high for axis in _axes(samples) for low, high in (_halves(axis),)))


def _mean(samples):
    total = sum(w for _, w in samples)
    return complex(*(fsum(x * w for x, w in axis) / total for axis in _axes(samples)))


def _least_squares(corners):
    a, b = _mean([(p, w) for p, _, w in corners]), _mean([(q, w) for _, q, w in corners])
    size = _mean([(abs(p - a)**2, w) for p, _, w in corners]).real
    turn = _mean([((q - b) * (p - a).conjugate(), w) for p, q, w in corners]) / size if size else 0j
    return turn, b - turn * a


def _corners(faces, start, goal, weight):
    return [(p, q, weight[f]) for f in faces for p, q in zip(start[f], goal[f])]


def _turns(faces, start, goal, weight):
    """What each side of each face was multiplied by."""
    return [((q - goal[f][i-1]) / (p - start[f][i-1]), weight[f])
            for f in faces for i, (p, q) in enumerate(zip(start[f], goal[f])) if p != start[f][i-1]]


def _quarter(turn):
    return max((1, 1j, -1, -1j), key=lambda q: (turn * q.conjugate()).real)


def _hand(faces, home, uv, weight):
    """map = turn * home + shift, V negated if mirrored. Exactly 1 and 0 while a half or more lies as it was written."""
    still = not _halves([(p != q, w) for p, q, w in _corners(faces, home, uv, weight)])[0]
    reach, trials = max(abs(x) for f in faces for q in _pairs(uv[f]) for x in q), []
    for mirrored in (False, True):
        goal = {f: [q.conjugate() if mirrored else q for q in uv[f]] for f in faces}
        corners = _corners(faces, home, goal, weight)

        def shifted(turn):
            return turn, _middle([(q - turn * p, w) for p, q, w in corners])

        fit = _least_squares(corners)
        for turn, shift in (shifted(_quarter(fit[0])), fit):  # A plain shift and a quarter turn leave no noise.
            if _same([turn * p + shift for p, _, _ in corners], [q for _, q, _ in corners]):
                return (1, 0, False) if still and not mirrored else (turn, shift, mirrored)
        # Edited corners: the half of the quilt that agrees best. Two exact halves of the sides are tried in turn.
        real, imag = (dict.fromkeys(_halves(axis)) for axis in _axes(_turns(faces, home, goal, weight)))
        for turn, shift in (shifted(complex(x, y)) for x in real for y in imag):
            far = [(abs(turn * p + shift - q), w) for p, q, w in corners]
            half, _ = _halves(far)
            turn, shift = _least_squares([corner for (x, _), corner in zip(far, corners) if x <= half])
            far = [(0. if _same((p, reach), (q, reach)) else abs(p - q), w)
                   for p, q, w in ((turn * p + shift, q, w) for p, q, w in corners)]
            trials.append((_halves(far)[1], _mean(far).real, len(trials), (turn, shift, mirrored)))
    return (1, 0, False) if still else min(trials)[-1]


def _sides(source, faces, rows):
    """Each side of each face: its edge, with both ends where the rows hold them."""
    return {(f, i): (edge, frozenset((ends[i], ends[i + 1 - len(ends)])))
            for f in faces for ends in (tuple(zip(source.faces[f].vertex_ids, rows[f])),)
            for i, edge in enumerate(source.faces[f].edge_ids)}


def _sewn(sides, faces):
    """The first face of the piece of each face. Sides of one edge at one place are sewn, however many there are."""
    banks = defaultdict(list)
    for (f, _), side in sides.items():
        banks[side].append(f)
    return component_roots(((fs[0], f) for fs in banks.values() for f in fs[1:]), faces)


def _larger_first(left):
    """Take the largest one left. Of those equal to it within the tolerance, the first in the order given."""
    while left:
        top = max(left.values())
        yield (key := next(key for key, size in left.items() if _equal((top - size) / (top or 1))))
        del left[key]


def _near(first, second):
    """A turn leaves a rounding error, and that is no gap: these are equal on the scale of the tile."""
    return all(_equal(abs(x - y)) for p, q in zip(first, second) for x, y in zip(p, q))


def _meet(sides, a, others, b, near=closed):
    """No float32 coordinate tells the two sides of one edge apart."""
    return a in sides and b in others and near(*zip(*((p, dict(others[b][1])[v]) for v, p in sides[a][1])))


def place_quilts(source, result, aligned, fresh, uv, home, areas, scale, retained=(), density=False, said=()):
    """The rows of the map, the rows of its home and the notes (code, quilt, detail). All rows are read from float32.

    fresh: the verified answer. uv: the map before the press. home: (u, v, scale it was written with).
    areas: of the faces in the mesh. density: the hand gives up its scale.
    said: the faces whose word this press changed."""
    quilts, banks = defaultdict(list), defaultdict(list)
    for f in (f for f in source.faces if f in result.patch_by_source_face):
        quilts[result.assembly.island_by_patch_id[result.patch_by_source_face[f]]].append(f)
    setting, _ = stored_uv((scale, scale))
    was = {f: tuple(p[:2] for p in home[f]) for faces in quilts.values() for f in faces}
    # A corner at scale 0 was never written. Areas are whole numbers of the least float32, so their half is exact.
    weight = {f: int(ldexp(areas[f], 149)) for f in was if areas[f] and _area(was[f]) and all(s for _, _, s in home[f])}
    start, goal, pose = ({f: [complex(*p) for p in row] for f, row in rows.items()} for rows in (was, uv, fresh))
    in_map, in_home = _sides(source, weight, uv), _sides(source, weight, was)
    old, piece_of = _sewn(in_home, weight), _sewn({a: (in_map[a], in_home[a]) for a in in_map}, weight)
    placed, written, notes, waiting, members = {}, {}, [], {}, Counter(old.values())

    parted = {old[f] for f in said if f in weight}
    spoken = {key for key, faces in quilts.items() if not parted.isdisjoint(map(old.get, faces))}

    def take(sides, rows, back):
        for a, (edge, _) in sides.items():
            banks[edge].append((a, sides))
        placed.update(rows)
        written.update(back)

    def settle(key, rows, mirrored, back, trials):
        """Where no side lies on a side of another quilt, unless it was the user who laid the two together."""
        last, near = None, _near if key in spoken else closed
        for trial in trials:
            laid = {f: _f32([(x + trial / 1024 if trial else x, y) for x, y in row]) for f, row in rows.items()}
            sides = _sides(source, rows, laid)
            if laid == last and trial:  # so far from zero that no float32 step is as small as the gap
                return False
            if laid == last:
                notes.append(("PLACE_ROUNDED", key, "HEIGHT_CUT_COLLISION"))
            elif any(_meet(sides, a, others, b, near)
                     and (_meet(in_home, a, in_home, b, near) or not _meet(in_map, a, in_map, b, near))
                     for a, (edge, _) in sides.items() for b, others in banks[edge]):
                last = laid
                continue
            take(sides, laid, {f: tuple((*p, setting) for p in row) for f, row in (back or laid).items()})
            try:
                _edge_keys({f: source.faces[f].vertex_ids for f in rows},
                           {f: [(u, -v if mirrored else v) for u, v in fresh[f]] for f in rows}, laid)
            except ValueError as exc:  # The home keeps the shape.
                notes.append(("PLACE_ROUNDED", key, str(exc)))
            return True

    for faces in map(quilts.pop, retained):
        take(_sides(source, faces, uv), {f: uv[f] for f in faces}, {f: home[f] for f in faces})
    for key, faces in quilts.items():
        pieces, hands, strays = defaultdict(list), {}, {f: None for f in faces if f in weight}
        for f in strays:
            pieces[piece_of[f]].append(f)
        held = {root: sum(map(weight.get, piece)) for root, piece in pieces.items() if any(_area(uv[f]) for f in piece)}
        # An old quilt has the hand of its largest piece here, none without area in the map. The first places the quilt.
        for root in _larger_first(held):
            if old[root] not in hands and (hand := _hand(pieces[root], start, goal, weight))[0]:
                turn, shift, mirrored = hand
                unit = _middle([(s, weight[f]) for f in pieces[root] for _, _, s in home[f]]).real
                hands[old[root]] = pieces[root], unit, hand
                for f in [f for f in strays if old[f] == old[root]]:
                    row = [complex(*p) for p in _pairs((turn * p + shift for p in start[f]), mirrored)]
                    if not any(visible_residual(abs(p - q), unit * abs(turn)) for p, q in zip(row, goal[f])) or (
                            _same(row, goal[f])):  # so far from zero that a step of float32 is visible
                        del strays[f]
        if strays:
            notes.append(("PLACE_RESHAPED", key, tuple(strays)))
        bits, rows, back, mirrored, piece = {f: uv[f] for f in faces}, {f: fresh[f] for f in faces}, None, False, ()
        if not hands:
            notes.append(("PLACE_NEW", key, None))
        else:
            piece, unit, hand = next(iter(hands.values()))
            (turn, shift, mirrored), moved, ratio = hand, hand != (1, 0, False), setting / unit
            # A chart without a height of its own may be solved in another frame than the last time.
            free = moved or key in spoken
            turns = _turns(piece, pose, start, weight) if free or not aligned[key] else ()
            frame = _middle(turns) if turns else 1
            quarter = frame / abs(frame) if key in spoken and frame else _quarter(frame)
            base = {f: [quarter * p for p in pose[f]] for f in faces}
            # The corners that the mesh did not move stay where they lay.
            drift = _middle([(ratio * p - q, w) for p, q, w in _corners(piece, start, base, weight)])
            drift = complex(drift.real, 0. if aligned[key] and not free else drift.imag)
            flat = [p for row in base.values() for p in row]
            drift = 0 if _same(flat, [p + drift for p in flat]) else drift
            if key in spoken and (changed := tuple(f for f in piece if any(  # home against answer: no hand is in it
                    visible_residual(abs(p + drift - ratio * q), setting) for p, q in zip(base[f], start[f])))):
                notes.append(("PLACE_SOLVED_ANEW", key, changed))
            if free:
                back = {f: _pairs(row) for f, row in (pose if key in spoken else base).items()}
            if moved:
                size = abs(turn) if density else 1
                # Another scale grows the quilt around its own middle.
                shift += (1 - ratio / size) * turn * _mean([(p, weight[f]) for f in piece for p in start[f]])
                turn /= size
                if ratio != 1:
                    notes.append(("PLACE_SCALED", key, ratio))
            rows = {f: _pairs((turn * (p + drift) + shift for p in row), mirrored) for f, row in base.items()}
        # The bits of the map stay if they are the new ones and leave no new joint open.
        same = closed([p for row in rows.values() for p in _f32(row)], [p for row in bits.values() for p in row]) and (
            len({*_sides(source, faces, bits).values()}) <= len({*_sides(source, faces, fresh).values()}))
        cut = sum(members[root] for root in {old[f] for f in pieces}) > sum(map(len, pieces.values()))
        if cut or not (same and settle(key, bits, mirrored, back, (0,))):
            waiting[(piece or faces)[0]] = sum(map(weight.get, piece)), (key, bits if same else rows, mirrored, back)
    # The parts of cut quilts and the new places, the larger first. One that no gap can open waits for all the others.
    order = _larger_first({f: waiting[f][0] for f in source.faces if f in waiting})
    for f in [f for f in order if not settle(*waiting[f][1], count())]:
        settle(*waiting[f][1], (0, 0))
    for key, faces in quilts.items():
        # Blender leaves a corner of a new face at 0. Elsewhere it was laid: by the user, a primitive or another object.
        if laid := tuple(f for f in faces if _area(uv[f]) and not closed(placed[f], uv[f])
                         and any(not s and any(p) for p, (_, _, s) in zip(uv[f], home[f]))):
            notes.append(("PLACE_UNRECORDED", key, laid))
    return placed, written, tuple(notes)
