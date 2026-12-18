"""
Layer: tests

Rules:
- Every graph of up to four lines, each pair unrelated or in one of the three carrying relations, from every seed.
- The answer comes from the definition of DD-56 alone: a line is in the support when relations reach it, it enters
  by the weakest relation on its strongest path, and a colouring exists or an odd cycle is named.
- No decision of the product is repeated here.
- Not checked: which odd cycle is named when there are several, and the groups themselves (test_patch_lattice).
"""

from itertools import combinations, product
from math import pi

from scaffold_core.layer_3_relations.line_lattice import LatticeRelation, LatticeRelationKind, _entries, _odd_cycle
from scaffold_core.layer_3_relations.model import RunCornerKind

STRONGEST_FIRST = (LatticeRelationKind.CORNER, LatticeRelationKind.BRIDGED_CORNER, LatticeRelationKind.PARALLEL)
SWAPS = {LatticeRelationKind.CORNER: 1, LatticeRelationKind.BRIDGED_CORNER: 1, LatticeRelationKind.PARALLEL: 0}


def _graphs():
    for count in range(1, 5):
        nodes = "abcd"[:count]
        pairs = tuple(combinations(nodes, 2))
        for kinds in product((None, *STRONGEST_FIRST), repeat=len(pairs)):
            yield nodes, tuple((a, b, kind) for (a, b), kind in zip(pairs, kinds) if kind)


def _reached(seed, edges, allowed):
    found, before = {seed}, set()
    while found != before:
        before = set(found)
        for a, b, kind in edges:
            if kind in allowed and found & {a, b}:
                found |= {a, b}
    return found


def _expected(nodes, edges, seed):
    """The entry of every line of the support, and whether two groups can hold it."""
    entry = {seed: None}
    for i, kind in enumerate(STRONGEST_FIRST):
        for line in _reached(seed, edges, STRONGEST_FIRST[:i + 1]):
            entry.setdefault(line, kind)
    inside = [(a, b, SWAPS[kind]) for a, b, kind in edges if a in entry]
    colourable = any(all(group[a] ^ group[b] == swap for a, b, swap in inside)
                     for group in (dict(zip(nodes, bits)) for bits in product((0, 1), repeat=len(nodes))))
    return entry, colourable


def _check(nodes, edges, seed):
    adjacent, ends = {}, {}
    for a, b, kind in edges:
        right = kind is not LatticeRelationKind.PARALLEL
        relation = LatticeRelation(kind, a, b, pi / 2 if right else None, RunCornerKind.RIGHT if right else None, True)
        assert relation.parity == SWAPS[kind]
        ends[id(relation)] = {a, b}
        adjacent.setdefault(a, []).append((b, relation))
        adjacent.setdefault(b, []).append((a, relation))
    entry, colourable = _expected(nodes, edges, seed)
    assert _entries(seed, adjacent) == entry, (edges, seed)
    cycle = _odd_cycle(seed, adjacent)
    assert (cycle is None) == colourable, (edges, seed)
    if cycle:
        lines, relations = cycle.line_ids, cycle.relations
        assert len(lines) == len(set(lines)) == len(relations) >= 2 and set(lines) <= entry.keys(), (edges, seed)
        assert len(set(map(id, relations))) == len(relations), (edges, seed)
        assert all(ends[id(relation)] == {a, b} for a, b, relation in zip(lines, lines[1:] + lines[:1], relations))
        assert sum(SWAPS[relation.kind] for relation in relations) % 2 == 1, (edges, seed)
    return colourable


def test_every_support_of_up_to_four_lines_is_entered_and_coloured_as_dd_56_defines():
    results = [_check(nodes, edges, seed) for nodes, edges in _graphs() for seed in nodes]
    assert len(results) == 16585 and {True, False} == set(results)
    # Two lines in two relations at once: the shortest cycle.
    assert not _check("ab", (("a", "b", LatticeRelationKind.PARALLEL), ("a", "b", LatticeRelationKind.CORNER)), "a")
