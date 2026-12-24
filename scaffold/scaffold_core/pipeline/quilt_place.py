"""
Layer: pipeline

Rules:
- Place a verified quilt where the user left it in the working map. Similarities only: no shape comes from the map.
- Home is where the quilt was laid but for the hand, with the scale of the setting then. Map against home is the hand of
  the user, whatever became of the mesh, the cuts or the setting since.
- What the word of this press cut or joined is solved in another frame, and the user did not ask for a turn: it lies as
  it lay. That pose is of the word, not of the hand: the home holds it with its scale below zero. It lasts while the
  quilt has the same faces. Whatever else cuts or sews it, a switch or the seams, gives the pose of the answer.
- The exact half of the mesh area and the float32 step decide, and the order of the mesh breaks a tie.
- A sewn quilt goes where its largest part lies, so of the parts of a cut one the largest stays: `_larger_first` at both.
  The gap of a cut is no place: sewn again, the quilt goes back by the steps between its parts.
"""

from __future__ import annotations

from bisect import bisect_left
from cmath import phase, rect
from collections import Counter, defaultdict
from itertools import accumulate, count
from math import fsum, ldexp

from scaffold_core.layer_5_runtime.axis_solve import component_roots
from scaffold_core.layer_5_runtime.uv_quality import closed, stored_uv
from scaffold_core.pipeline.height_layout import _area, _edge_keys, _f32, moved_corners, visible_residual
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


def _angle(turns, near):
    """The weighted median of the angles, as a turn. The way back undoes it, but not the medians of the two axes."""
    return near / abs(near) * rect(1, _middle([(complex(phase(z / near)), w) for z, w in turns]).real)


def _quarter(turn, lead):
    """The quarter nearest to a turn of size 1 or less. Of equal ones, where rounding would decide, the one nearest to the lead."""
    near = {q: (turn * q.conjugate()).real for q in (1, 1j, -1, -1j)}
    return max((q for q in near if _equal(max(near.values()) - near[q])), key=lambda q: (lead * q.conjugate()).real)


def _lead(faces, start, goal):
    """The quarter between the axes nearest to the longest side here and there, of two equal axes the one clockwise.
    An axis turns with its quilt, so the way back undoes the quarter wherever the quilt lies. The turn alone cannot do that."""
    sides = {(f, i): (p - start[f][i-1], q - goal[f][i-1]) for f in faces for i, (p, q) in enumerate(zip(start[f], goal[f]))}
    longest = next(_larger_first({side: abs(p * q) for side, (p, q) in sides.items()}))
    here, there = (_quarter(p / (abs(p) or 1), -1j * p) for p in sides[longest])
    return there * here.conjugate()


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
        for turn, shift in (shifted(_quarter(fit[0], fit[0])), fit):  # A plain shift and a quarter turn leave no noise.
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


def _meet(sides, a, others, b, steps=0):
    """The two sides of one edge are equal on the scale of the tile but for so many gaps: Blender takes them for sewn."""
    return a in sides and b in others and all(
        _equal(abs(x - y - gap)) for v, p in sides[a][1] for x, y, gap in zip(p, dict(others[b][1])[v], (steps / 1024, 0)))


def _steps(source, sides, part_of, lead, most):
    """How many gaps the lead lies to the right of the leftmost part that gaps alone keep from it."""
    banks, at, reached = defaultdict(list), {lead: 0}, [lead]
    for f in part_of:
        for i, edge in enumerate(source.faces[f].edge_ids):
            banks[edge].append((f, i))
    joints = [(part_of[a[0]], part_of[b[0]], k) for pair in banks.values() for a in pair for b in pair
              if part_of[a[0]] != part_of[b[0]] for k in range(most) if _meet(sides, a, sides, b, k)]
    for part in reached:
        for a, b, k in joints:
            for one, other, step in ((a, b, -k), (b, a, k)):
                if one == part and other not in at:
                    at[other] = at[part] + step
                    reached.append(other)
    return -min(at.values())


def place_quilts(source, result, aligned, fresh, uv, home, areas, scale, retained=(), density=False, said=(), word=()):
    """The rows of the map, the rows of its home and the notes (code, quilt, detail). All rows are read from float32.

    fresh: the verified answer. uv: the map before the press. home: (u, v, scale it was written with, below 0 if the
    pose is of the word).
    areas: of the faces in the mesh. density: the hand gives up its scale.
    said: the faces that this press detached or attached. word: at a press that calls edges straight, or no more, these
    and all others that are called so."""
    quilts, banks = defaultdict(list), defaultdict(list)
    for f in (f for f in source.faces if f in result.patch_by_source_face):
        quilts[result.assembly.island_by_patch_id[result.patch_by_source_face[f]]].append(f)
    # The word votes neither when its line comes nor when it goes, or every round would move the quilt.
    asked = {key for key, faces in quilts.items() if word and any(not word.isdisjoint(source.faces[f].edge_ids) for f in faces)}
    mute = moved_corners(source, result, word, asked) if asked else ()
    setting, _ = stored_uv((scale, scale))
    was = {f: tuple(p[:2] for p in home[f]) for faces in quilts.values() for f in faces}
    # A corner at scale 0 was never written. Areas are whole numbers of the least float32, so their half is exact.
    weight = {f: int(ldexp(areas[f], 149)) for f in was if areas[f] and _area(was[f]) and all(s for _, _, s in home[f])}
    start, goal, pose = ({f: [complex(*p) for p in row] for f, row in rows.items()} for rows in (was, uv, fresh))
    in_map, in_home = _sides(source, weight, uv), _sides(source, weight, was)
    old, piece_of = _sewn(in_home, weight), _sewn({a: (in_map[a], in_home[a]) for a in in_map}, weight)
    placed, written, notes, waiting, members = {}, {}, [], {}, Counter(old.values())

    parted = {old[f] for f in said if f in weight}
    parts = {key: {old[f] for f in faces if f in weight} for key, faces in quilts.items()}
    # Without a face of the word, a quilt with a part that the word did not touch was sewn by something else.
    spoken = {key for key, faces in quilts.items() if parts[key] and parts[key] <= parted or not {*said}.isdisjoint(faces)}

    def take(sides, rows, back):
        for a, (edge, _) in sides.items():
            banks[edge].append((a, sides))
        placed.update(rows)
        written.update(back)

    def settle(key, rows, mirrored, back, turn, unit, trials):
        """Where no side lies on a side of another quilt, unless it was the user who laid the two together."""
        last = None
        for trial in trials:
            laid = {f: _f32([(x + trial / 1024 if trial else x, y) for x, y in row]) for f, row in rows.items()}
            sides = _sides(source, rows, laid)
            if laid == last and trial:  # so far from zero that no float32 step is as small as the gap
                return False
            if laid == last:
                notes.append(("PLACE_ROUNDED", key, "HEIGHT_CUT_COLLISION"))
            elif any(_meet(sides, a, others, b) and (_meet(in_home, a, in_home, b) or not _meet(in_map, a, in_map, b))
                     for a, (edge, _) in sides.items() for b, others in banks[edge]):
                last = laid
                continue
            stand = laid
            if back:  # With its gap: two parts that the hand moved as one are two in the home as well.
                stand = {f: _pairs(p + trial / 1024 / turn for p in row) for f, row in back.items()}
                if closed([p for row in stand.values() for p in row], [p for f in stand for p in was[f]]):
                    stand = {f: was[f] for f in stand}
            take(sides, laid, {f: tuple((*p, unit) for p in row) for f, row in stand.items()})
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
                    if not any(visible_residual(abs(p - q), abs(unit * turn)) for p, q in zip(row, goal[f])) or (
                            _same(row, goal[f])):  # so far from zero that a step of float32 is visible
                        del strays[f]
        if strays:
            notes.append(("PLACE_RESHAPED", key, tuple(strays)))
        bits, rows, back, mirrored, piece = {f: uv[f] for f in faces}, {f: fresh[f] for f in faces}, None, False, ()
        cut, signed, turn = sum(members[root] for root in parts[key]) > sum(map(len, pieces.values())), setting, 1
        if not hands:
            notes.append(("PLACE_NEW", key, None))
        else:
            piece, unit, hand = next(iter(hands.values()))
            (turn, shift, mirrored), moved, ratio = hand, hand != (1, 0, False), setting / abs(unit)
            worded = key in spoken or unit < 0 and not cut and len(parts[key]) == 1
            # A chart without a height of its own may be solved in another frame than the last time.
            upright = aligned[key] and (worded or unit < 0 or not moved)
            turns = _turns(piece, pose, start, weight) if worded or not upright else ()
            frame = _middle(turns) if turns else 1

            def posed(quarter, level):
                base = {f: [quarter * p for p in pose[f]] for f in faces}
                # The corners that the mesh did not move stay where they lay.
                votes = [(ratio * p - q, w) for p, q, w in _corners(piece, start, base, weight)]
                corners = [(f, v) for f in piece for v in source.faces[f].vertex_ids]
                drift = _middle([x for at, x in zip(corners, votes) if at not in mute] or votes)
                drift = complex(drift.real, 0. if level else drift.imag)
                flat = [p for row in base.values() for p in row]
                there = [p + drift for p in flat]
                return (base, 0, flat) if _same(flat, there) else (base, drift, there)

            # A mean of the turns, not a median: the way back gives its conjugate, so U and S in turns undo each other's quarter.
            units = [(z / abs(z), w) for z, w in turns if z] or [(1, 1)]
            base, drift, there = posed(1 if upright else _quarter(_mean(units), _lead(piece, pose, start)), aligned[key] and not moved)
            as_it_lay = posed(_angle(turns, frame), False) if worded and frame else (base, drift, there)
            # Nearer than Blender tells apart it is the pose of the answer, and the word leaves no mark.
            if not all(_equal(abs(p - q)) for p, q in zip(there, as_it_lay[2])):
                (base, drift, _), signed = as_it_lay, -setting
            if key in spoken and (changed := tuple(f for f in piece if any(  # home against answer: no hand is in it
                    visible_residual(abs(p + drift - ratio * q), setting) for p, q in zip(base[f], start[f])))):
                notes.append(("PLACE_SOLVED_ANEW", key, changed))
            if moved:
                size = abs(turn) if density else 1
                # Another scale grows the quilt around its own middle.
                shift += (1 - ratio / size) * turn * _mean([(p, weight[f]) for f in piece for p in start[f]])
                turn /= size
                if ratio != 1:
                    notes.append(("PLACE_SCALED", key, ratio))
            if len(parts[key]) > 1:  # Two parts of which the user moved one alone lie as the user wants them.
                drift -= _steps(source, in_map, {f: old[f] for f in faces if old.get(f) in hands and (
                    hands[old[f]][2] != (1, 0, False)) == moved}, old[piece[0]], len(members)) / 1024 / turn
            if moved:
                back = {f: [p + drift for p in row] for f, row in base.items()}
            rows = {f: _pairs((turn * (p + drift) + shift for p in row), mirrored) for f, row in base.items()}
        # The bits of the map stay if they are the new ones and leave no new joint open.
        same = closed([p for row in rows.values() for p in _f32(row)], [p for row in bits.values() for p in row]) and (
            len({*_sides(source, faces, bits).values()}) <= len({*_sides(source, faces, fresh).values()}))
        if cut or not (same and settle(key, bits, mirrored, back, turn, signed, (0,))):
            waiting[(piece or faces)[0]] = sum(map(weight.get, piece)), (
                key, bits if same else rows, mirrored, back, turn, signed)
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
