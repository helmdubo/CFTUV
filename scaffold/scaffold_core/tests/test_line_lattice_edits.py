"""
Layer: tests

Rules:
- Editing a turn can change every dependent line, but cannot reach an unrelated support.
- A coarse alignment alone cannot make two measured sides parallel.
"""

from itertools import islice, permutations
from math import cos, pi, sin, sqrt
from types import SimpleNamespace as Record

from scaffold_core.layer_3_relations import line_lattice
from scaffold_core.layer_3_relations.line_lattice import colour_lines
from scaffold_core.layer_3_relations.model import RunCornerKind
from scaffold_core.layer_5_runtime.frame_free import island_groups


def _corners(links):
    return tuple(Record(kind=RunCornerKind.RIGHT, first_directional_evidence_id=a,
                        second_directional_evidence_id=b) for a, b in links)


def _groups(runs, line_of, lengths, corners, **measures):
    """The axes of an island as groups: 0 the seed's, 1 the other, None a conflict."""
    roles = island_groups(runs, line_of, lengths, corners, (), [], **measures)
    return {line: {"AXIS_A": 0, "AXIS_B": 1, "OBLIQUE": None}[role] for line, role in roles.items()}


def _turns(lengths, links):
    runs = tuple(Record(id=k) for k in lengths)
    return _groups(runs, {k: k for k in lengths}, lengths, _corners(links))


def test_removing_redirecting_and_restoring_one_turn_reconsiders_the_entire_branch():
    lengths = dict(a=12., b=8., c=5., d=3., e=2., f=4., x=3., y=2.)
    rest = ("fa", "ab", "cd", "de", "xy")
    stable = dict(f=1, a=0, b=1)
    original = _turns(lengths, (*rest, "bc"))
    assert original == dict(stable, c=0, d=1, e=0)
    assert _turns(lengths, rest) == stable
    assert _turns(lengths, (*rest, "ac")) == dict(stable, c=1, d=0, e=1)
    assert _turns(lengths, ("cb", *reversed(rest))) == original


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
            return _groups(runs, {k: k for k in lengths}, lengths, _corners(links), flat={"P"},
                           direction_by_run=dict.fromkeys("ptabc", ("P", 0, 0)), chords=set(order))

        assert partition(("pa", "pt", "tb")) == dict(p=0, t=1, a=None, b=None)
        assert partition(("pa", "pt", "pb")) == dict(p=0, t=1, a=1, b=1, c=1)


def _flat(lengths, angles, ids="abc", drift=.005):
    line_of = dict(zip(ids, lengths))
    runs = tuple(Record(id=k, patch_id="p", length=lengths[line], direction=(cos(t), sin(t), 0.))
                 for (k, line), t in zip(line_of.items(), angles))
    return _groups(runs, line_of, lengths, (), flat={"p"}, chords=set(line_of), drift=drift,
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


def test_of_equal_runs_the_first_in_source_order_is_the_support_whatever_the_float_noise():
    # The ends x and z part by 7.5 mm, the middle y by 3.75 mm from either: an end never joins the other end's set.
    for step, near in ((.00075, dict(x="xy", y="xyz", z="yz")), (.0003, dict.fromkeys("xyz", "xyz"))):
        angles = dict(x=0., y=step, z=2 * step)
        for offset in (0., .002, .004, .007):
            for order in permutations(angles):
                rotated = [angles[k] + offset for k in order]
                lengths = {k: sqrt((5*cos(t))**2 + (5*sin(t))**2) for k, t in zip(order, rotated)}
                assert _flat(lengths, rotated, order, drift=.004) == dict.fromkeys(near[order[0]], 0)
                # Equal lines: the first given is the seed, and its neighbours turn against it.
                assert _turns(lengths, ("xy", "yz")) == {k: int((k == "y") != (order[0] == "y")) for k in angles}


def test_folded_outline_needs_the_other_loop_to_connect_parallel_returns():
    facts = {"p": Record(face_normals=(((0., 1., 0.), 0.), ((0., 0., 1.), 0.)))}
    lengths = dict(x=5., y=5., z=3.)

    def partition(order, links=()):
        runs = [Record(id=k, patch_id="p", loop_id="hole" if k == "z" else "outer",
                       length=lengths[k], direction=(1., 0., 0.)) for k in order]
        return _groups(runs, {k: k for k in order}, {k: lengths[k] for k in order}, _corners(links),
                       chords=set("xyz"), direction_by_run=dict.fromkeys("xyz", ("p", 0, 0)),
                       patch_facts=facts)

    for order in permutations(lengths):
        assert partition(order) == dict(x=0, y=0, z=0)
        first, second = [k for k in order if k != "z"]
        assert partition((first, second)) == {first: 0}

    # Three right turns contradict the hole's alignment. It cannot carry x to y.
    lengths.update(a=4., b=4.)
    assert partition(lengths, ("xa", "ab", "bz")) == dict(x=0, a=1, b=0, z=None)


def test_the_colouring_reads_the_order_of_lines_and_never_their_names():
    # Two ties (p q and a b c d), a contradiction inside the tie, a line behind it, and a second component.
    lines = dict(p=9., q=9., a=4., b=4., c=4., d=4., e=2., x=9., y=1.)
    pairs = [("p", "q", 1), ("q", "a", 1), ("p", "b", 1), ("b", "a", 0), ("a", "c", 1), ("b", "d", 1), ("d", "e", 0),
             ("x", "y", 0)]
    expected = [(dict(p=0, q=1, a=None, b=None)), dict(x=0, y=0)]
    assert [groups for _, groups in colour_lines(lines, pairs)] == expected
    seen = set()
    for names in islice(permutations(lines), 0, None, 997):
        name = dict(zip(lines, names))
        for tangled in (pairs, pairs[::-1]):
            renamed = list(colour_lines({name[k]: v for k, v in lines.items()},
                                        [(name[b], name[a], parity) for a, b, parity in tangled]))
            # The same lines in the same places, the order of the groups included: a diagnostic follows it.
            assert [list(groups.items()) for _, groups in renamed] == \
                [[(name[k], group) for k, group in groups.items()] for groups in expected]
            assert [seed for (seed, *_), _ in renamed] == [name["p"], name["x"]]
        seen.add(names)
    assert len(seen) > 300
    # Of two equal lines the first in source order is the seed: it alone can turn, by its place.
    assert [next(iter(g)) for _, g in colour_lines(dict(q=9., p=9.), [("p", "q", 1)])] == ["q"]


def test_the_colouring_gives_every_component_the_heaviest_seed_first_and_its_lines_behind_a_conflict():
    lines = dict(s=1., a=5., b=3., c=3., d=2., t=7., u=1.)
    found = list(colour_lines(lines, [("a", "b", 1), ("a", "c", 1), ("b", "c", 1), ("c", "d", 1), ("t", "u", 0)]))
    assert [(members[0], set(members)) for members, _ in found] == [("t", {"t", "u"}), ("a", {*"abcd"}), ("s", {"s"})]
    # d stands behind the contradiction: in the component, in no group.
    assert [groups for _, groups in found] == [dict(t=0, u=0), dict(a=0, b=None, c=None), dict(s=0)]


def test_a_line_of_a_parallel_class_votes_for_every_line_of_it():
    # The anchor p of the class is contradicted by its corners: the class still holds a and b together.
    lines = dict(r=9., s=8., p=5., a=4., b=3.)
    clique = [("p", "a", 0), ("p", "b", 0), ("a", "b", 0)]
    corners = [("r", "s", 1), ("r", "p", 1), ("s", "p", 1), ("r", "a", 1)]
    (_, groups), = colour_lines(lines, corners + clique)
    assert groups == dict(r=0, s=1, p=None, a=1, b=1)


def _sheet(name):
    """Two flat patches with one weight and one longest side; three runs of each tie in one lattice direction, the
    middle one beside either end only. name gives every run, line, loop and patch its id."""
    runs, line_of, lengths, directions, links = [], {}, {}, {}, []
    for patch in "PQ":
        for key, angle, size in (("long", pi / 2, 9.), ("end", 0., 5.), ("middle", .00075, 5.), ("far", .0015, 5.)):
            run, line = name(f"r{patch}{key}"), name(f"l{patch}{key}")
            runs.append(Record(id=run, patch_id=name(patch), loop_id=name(patch + "loop"), length=size,
                               direction=(cos(angle), sin(angle), 0.)))
            line_of[run], lengths[line], directions[run] = line, size, (name(patch), 0, int(key == "long"))
        links.append((name(f"r{patch}long"), name(f"r{patch}end")))
    roles = island_groups(runs, line_of, lengths, _corners(links), (), [], chords=set(line_of), drift=.004,
                          direction_by_run=directions, flat={name("P"), name("Q")})
    return list(roles.items())


def test_the_axes_of_an_island_do_not_read_the_names_of_its_runs_and_lines():
    expected = [("lPlong", "AXIS_A"), ("lPend", "AXIS_B"), ("lPmiddle", "AXIS_B")]
    assert _sheet(str) == expected  # the first patch of two equal ones, the first end of two equal ones
    for salt in range(40):
        def name(key):
            return f"{(sum(map(ord, key)) * 7919 + salt * 104729 * len(key)) % 9973}:{key}"
        assert _sheet(name) == [(name(line), role) for line, role in expected]


def test_a_pair_a_declared_form_lays_parallel_ties_its_lines_whatever_their_directions():
    runs = tuple(Record(id=k) for k in "abc")
    lengths = dict(a=3., b=2., c=1.)
    for opposed, expected in (((), dict(a=0, c=1)), ((("a", "b"),), dict(a=0, b=0, c=1))):
        assert _groups(runs, {k: k for k in "abc"}, lengths, _corners(["ac"]), opposed=opposed) == expected


def test_across_a_fold_only_a_common_tangent_of_its_faces_ties_two_loops():
    # Both loops run along one lattice direction, but beyond tau it leaves the second face of the fold.
    facts = {"p": Record(face_normals=(((0., 1., 0.), 0.), ((0., 0., 1.), 0.)))}
    for lean, expected in ((0., dict(x=0, y=0)), (.00005, dict(x=0, y=0)), (.0005, dict(x=0))):
        runs = [Record(id=k, patch_id="p", loop_id=k, length=size, direction=(cos(lean), 0., sin(lean)))
                for k, size in (("x", 1.), ("y", .9))]
        assert _groups(runs, dict(x="x", y="y"), dict(x=1., y=.9), (), chords={"x", "y"}, patch_facts=facts,
                       direction_by_run=dict.fromkeys("xy", ("p", 0, 0))) == expected
    assert not _groups(runs, dict(x="x", y="y"), {}, (), chords=())


def test_the_lattice_keeps_a_parallel_class_whose_longest_side_its_corners_contradict():
    # The same lines as the lattice of a patch: the record holds a star of the class, the colouring every pair.
    strength = dict(r=9., s=8., p=5., a=4., b=3.)
    place = {line: (i,) for i, line in enumerate(strength)}
    corners = tuple(Record(kind=RunCornerKind.RIGHT, first_directional_evidence_id=a, second_directional_evidence_id=b,
                           interior_angle_sum=pi / 2, uncertain=False) for a, b in ("rs", "rp", "sp", "ra"))
    view = line_lattice._PatchLines((), corners, (), {k: k for k in strength}, {k: (k,) for k in strength}, frozenset(),
                                    place, place, tuple(strength), strength, strength,
                                    {k: (-v, place[k]) for k, v in strength.items()}, frozenset(), {},
                                    {k: k for k in strength}, dict.fromkeys(strength, False))
    record = line_lattice._patch_record("P", view, ((("p", "p"), ("a", "a"), ("b", "b")),), None, {})
    assert {line.id: line.group for line in record.lines} == dict(r=0, s=1, p=None, a=1, b=1)
    assert [(r.first_run_id, r.second_run_id) for r in record.relations if r.parity == 0] == [("p", "a"), ("p", "b")]
    assert record.supports[0].seed_line_id == "r" and record.supports[0].odd_cycle is not None
