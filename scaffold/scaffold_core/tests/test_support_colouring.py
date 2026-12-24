"""
Layer: tests

Rules:
- Every graph of up to four lines, each pair unrelated, in one group or in two, with equal lengths and with different
  ones, coloured by the one colouring of lines (colour_lines).
- The answer comes from the definition of DD-56 alone: two groups can hold a component or they cannot.
- No decision of the product is repeated here.
- Not checked: which lines of a contradictory component keep a group, and which group (test_patch_lattice).
"""

from itertools import combinations, product
from math import pi

from scaffold_core.layer_3_relations.line_lattice import LatticeRelation, LatticeRelationKind, colour_lines
from scaffold_core.layer_3_relations.model import RunCornerKind

SWAPS = {LatticeRelationKind.CORNER: 1, LatticeRelationKind.BRIDGED_CORNER: 1, LatticeRelationKind.PARALLEL: 0}
EQUAL, DIFFERENT = dict.fromkeys("abcd", 1.), dict(zip("abcd", (4., 3., 2., 1.)))


def _graphs():
    """All graphs on up to four labelled lines: so with DIFFERENT lengths every order of the lines is met."""
    for count in range(1, 5):
        nodes = "abcd"[:count]
        pairs = tuple(combinations(nodes, 2))
        for swaps in product((None, 0, 1), repeat=len(pairs)):
            yield nodes, tuple((a, b, swap) for (a, b), swap in zip(pairs, swaps) if swap is not None)


def _reached(seed, edges):
    found, before = {seed}, set()
    while found != before:
        before = set(found)
        for a, b, _ in edges:
            if found & {a, b}:
                found |= {a, b}
    return found


def _expected(nodes, edges, seed):
    """The lines of the component, and whether two groups can hold it."""
    component = _reached(seed, edges)
    inside = [(a, b, swap) for a, b, swap in edges if a in component]
    colourable = any(all(group[a] ^ group[b] == swap for a, b, swap in inside)
                     for group in (dict(zip(nodes, bits)) for bits in product((0, 1), repeat=len(nodes))))
    return component, colourable


def _check(nodes, edges, lengths):
    """Whether two groups hold each component of the graph."""
    strength, found, seen = {node: lengths[node] for node in nodes}, [], []
    for lines, groups in colour_lines(strength, edges):
        seed = lines[0]
        component, colourable = _expected(nodes, edges, seed)
        assert set(lines) == component and len(lines) == len(component), (edges, lengths)
        assert strength[seed] == max(map(strength.get, lines)) and groups[seed] == 0, (edges, lengths)
        assert all(groups.get(line) is not None for line in lines) == colourable, (edges, lengths)
        assert all(groups[a] ^ groups[b] == swap for a, b, swap in edges
                   if groups.get(a) is not None and groups.get(b) is not None), (edges, lengths)
        seen.extend(lines)
        found.append(colourable)
    assert sorted(seen) == list(nodes), (edges, lengths)
    return found


def test_every_component_of_up_to_four_lines_is_coloured_as_dd_56_defines():
    # The group change each relation that carries stands for.
    for kind, swap in SWAPS.items():
        right = kind is not LatticeRelationKind.PARALLEL
        relation = LatticeRelation(kind, "a", "b", pi / 2 if right else None,
                                   RunCornerKind.RIGHT if right else None, True)
        assert relation.parity == swap
    results = [_check(nodes, edges, lengths) for nodes, edges in _graphs() for lengths in (EQUAL, DIFFERENT)]
    assert len(results) == 2 * 760 and {True, False} == {held for found in results for held in found}
    # Two lines in two relations at once: no two groups hold them.
    assert _check("ab", (("a", "b", 0), ("a", "b", 1)), EQUAL) == [False]
