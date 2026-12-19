"""
Layer: tests

Rules:
- Editing a turn can change every dependent line, but cannot reach an unrelated support.
- A coarse alignment alone cannot make two measured sides parallel.
"""

from itertools import permutations
from math import cos, pi, sin, sqrt
from types import SimpleNamespace as Record

from scaffold_core.layer_3_relations.line_lattice import partition_lines
from scaffold_core.layer_3_relations.model import RunCornerKind


def _corners(links):
    return tuple(Record(kind=RunCornerKind.RIGHT, first_directional_evidence_id=a,
                        second_directional_evidence_id=b) for a, b in links)


def _turns(lengths, links, anchor=None):
    runs = tuple(Record(id=k) for k in lengths)
    return partition_lines(runs, {k: k for k in lengths}, lengths, _corners(links), anchor=anchor)


def test_removing_redirecting_and_restoring_one_turn_reconsiders_the_entire_branch():
    lengths = dict(a=12., b=8., c=5., d=3., e=2., f=4., x=3., y=2.)
    rest = ("fa", "ab", "cd", "de", "xy")
    stable = dict(f=1, a=0, b=1)
    original = _turns(lengths, (*rest, "bc"))
    assert original == dict(stable, c=0, d=1, e=0)
    assert _turns(lengths, rest) == stable
    assert _turns(lengths, (*rest, "ac")) == dict(stable, c=1, d=0, e=1)
    assert _turns(lengths, ("cb", *reversed(rest))) == original
    for edit in ((), ("bc",), ("ac",)):
        assert _turns(lengths, (*rest, *edit), anchor="x") == {"x": 0, "y": 1}


def test_a_conflicting_turn_stops_at_the_weaker_line_or_both_equal_lines():
    for strength, expected in ((4., dict(a=0, b=1, c=None)), (8., dict(a=0, b=None, c=None)),
                               (9., dict(a=0, b=None, c=1, d=0, e=1))):
        lengths = dict(a=12., b=8., c=strength, d=3., e=2.)
        for triangle in permutations(("ab", "ac", "bc")):
            assert _turns(lengths, (*triangle, "cd", "de")) == expected
        assert _turns(lengths, ("ab", "bc", "cd", "de")) == dict(a=0, b=1, c=0, d=1, e=0)


def test_opposite_votes_on_parallel_lines_conflict_even_when_a_third_line_comes_first():
    lengths = dict(p=10., t=9., a=5., b=5., c=5.)
    for order in permutations("abc"):
        runs = [Record(id=k, patch_id="P", length=lengths[k], direction=(1., 0., 0.))
                for k in ("p", "t", *order)]

        def partition(links):
            return partition_lines(runs, {k: k for k in lengths}, lengths, _corners(links), flat={"P"},
                                   direction_by_run=dict.fromkeys("ptabc", ("P", 0, 0)), chords=set(order))

        assert partition(("pa", "pt", "tb")) == dict(p=0, t=1, a=None, b=None)
        assert partition(("pa", "pt", "pb")) == dict(p=0, t=1, a=1, b=1, c=1)


def _flat(lengths, angles, ids="abc", drift=.005, anchor=None):
    line_of = dict(zip(ids, lengths))
    runs = tuple(Record(id=k, patch_id="p", length=lengths[line], direction=(cos(t), sin(t), 0.))
                 for (k, line), t in zip(line_of.items(), angles))
    return partition_lines(runs, line_of, lengths, (), flat={"p"}, chords=set(line_of), drift=drift, anchor=anchor,
                           direction_by_run=dict.fromkeys(line_of, ("p", 0, 0)))


def test_an_oblique_return_cannot_hide_parallel_sides_in_the_same_direction():
    for width in (4., 5.):
        for rotation in (0., 1.25):
            angles = (rotation, rotation + pi, rotation + .05)
            supported = dict(x=width, y=3.)
            expected = _flat(supported, angles)
            assert expected == {"x": 0, "y": 0}
            for ids in permutations("abc"):
                assert _flat(dict(supported, z=5.), angles, ids) == expected


def test_nearly_parallel_contacts_cannot_accumulate_drift_by_transitivity():
    # Adjacent offsets are 3 and 2.25 mm, but the ends disagree by 4.5 mm.
    assert _flat(dict(x=5., y=4., z=3.), (0., .00075, .0015), drift=.004) == {"x": 0, "y": 0}


def test_equal_supports_must_agree_before_the_middle_can_join_both_ends():
    for step, expected in ((.00075, {"y": 0}), (.0003, dict(x=0, y=0, z=0))):
        angles = dict(x=0., y=step, z=2 * step)
        for offset in (0., .002, .004, .007):
            for order in permutations(angles):
                rotated = [angles[k] + offset for k in order]
                lengths = {k: sqrt((5*cos(t))**2 + (5*sin(t))**2) for k, t in zip(order, rotated)}
                assert _flat(lengths, rotated, order, drift=.004, anchor="y") == expected
                assert _flat(lengths, rotated, order, drift=.004) == ({order[0]: 0} if len(expected) == 1 else expected)
                # Equal lines: the first given is the seed, and its neighbours turn against it.
                assert _turns(lengths, ("xy", "yz")) == {k: int((k == "y") != (order[0] == "y")) for k in angles}


def test_folded_outline_needs_the_other_loop_to_connect_parallel_returns():
    facts = {"p": Record(face_normals=(((0., 1., 0.), 0.), ((0., 0., 1.), 0.)))}
    lengths = dict(x=5., y=5., z=3.)

    def partition(order, links=()):
        runs = [Record(id=k, patch_id="p", loop_id="hole" if k == "z" else "outer",
                       length=lengths[k], direction=(1., 0., 0.)) for k in order]
        return partition_lines(runs, {k: k for k in order}, {k: lengths[k] for k in order}, _corners(links),
                               anchor="x", chords=set("xyz"), direction_by_run=dict.fromkeys("xyz", ("p", 0, 0)),
                               patch_facts=facts)

    for order in permutations(lengths):
        assert partition(order) == dict(x=0, y=0, z=0)
        assert partition([k for k in order if k != "z"]) == {"x": 0}

    # Three right turns contradict the hole's alignment. It cannot carry x to y.
    lengths.update(a=4., b=4.)
    assert partition(lengths, ("xa", "ab", "bz")) == dict(x=0, a=1, b=0, z=None)
