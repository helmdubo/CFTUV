"""
Layer: tests

Rules:
- The role of a pChain in the display is what the lattice carries (G0 DD-56): small meshes on both sides of each rule.
- The planner never reads a role, and its own spine still needs an exact closure.
"""

import ast
from math import cos, pi, radians, sin, tan
from pathlib import Path

import pytest

from scaffold_core.pipeline.chain_relations import patch_chain_roles
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.strip_patches import _mesh


def _roles(points, faces, seams=()):
    """The roles of a mesh and the role of each piece by its patch's first face and its source edges."""
    context = run_pass_1_relations(run_pass_0(_mesh("roles", points, faces, seams)))
    top, spans = context.topology_snapshot, context.relation_snapshot.patch_chain_spans
    roles = patch_chain_roles(context.relation_snapshot)
    assert roles.pieces.keys() == top.patch_chains.keys()
    found = {}
    for uid, pieces in roles.pieces.items():
        use = top.patch_chains[uid]
        face, edges = top.patches[use.patch_id].source_face_ids[0], top.chains[use.chain_id].source_edge_ids
        for span, role in zip(spans[uid], pieces, strict=True):
            found[str(face), frozenset(str(edges[i]) for i in span.segment_indices)] = role
    return context, roles, found


def _edge(*corners):
    return frozenset("e_" + "_".join(sorted(pair)) for pair in zip(corners, corners[1:]))


OUTLINE = dict(a=(0, 0), b=(6, 0), c=(6, 4), d=(4, 4), e=(4, 1), f=(2, 1), g=(2, 4), h=(0, 4))


def _opening():
    """Both sides of a wall with a notch open at the top, its two reveals, no sill and no header (107P and 120P of
    building.005)."""
    points = {k: (x, 0., z) for k, (x, z) in OUTLINE.items()} | {k.upper(): (x, 1., z) for k, (x, z) in OUTLINE.items()}
    faces = dict(front=tuple("abcdefgh"), back=tuple("HGFEDCBA"), right=tuple("edDE"), left=tuple("gfFG"))
    return points, faces, [("e", "d"), ("E", "D"), ("f", "g"), ("F", "G")]


def test_every_side_of_a_door_opening_has_a_role():
    _, roles, found = _roles(*_opening())
    assert None not in found.values() and len(found) == 2 * 8 + 2 * 4
    # The top of the wall goes on over each reveal to the other side of the wall: two lines of three sides.
    tops = {("front", _edge("h", "g")), ("left", _edge("g", "G")), ("back", _edge("G", "H")),
            ("front", _edge("c", "d")), ("right", _edge("d", "D")), ("back", _edge("D", "C"))}
    assert {key for key, role in found.items() if role == "Spine"} == tops and roles.compound == 2
    # The bottom of a reveal would fold back on the threshold (360 degrees): the lattice does not carry it.
    assert found["front", _edge("e", "f")] == found["right", _edge("e", "E")] == "Rib"
    assert roles.inexact == ()


def test_the_joints_inside_a_stepped_side_tie_its_five_pieces():
    points = {k: (x, y, 0.) for k, (x, y) in OUTLINE.items()} | dict(i=(6., 6., 0.), j=(0., 6., 0.))
    step = "hgfedc"
    _, roles, found = _roles(points, dict(low=tuple("abcdefgh"), high=tuple(step + "ij")), list(zip(step, step[1:])))
    for face in ("low", "high"):
        assert [found[face, _edge(*pair)] for pair in zip(step, step[1:])] == ["Rib"] * 5
    assert roles.inexact == ()


@pytest.mark.parametrize("degrees,compound,marked", [(0., 2, 0), (1.85, 2, 1), (7., 1, 0)])
def test_the_class_ties_a_sloped_threshold_and_the_closure_only_marks_it(degrees, compound, marked):
    drop = -4. * tan(radians(degrees))
    points = dict(a=(0., 0., 0.), b=(4., 0., 0.), c=(8., drop, 0.), d=(8., 2., 0.), e=(4., 2., 0.), f=(0., 2., 0.))
    context, roles, found = _roles(points, dict(one=tuple("abef"), two=tuple("bcde")), [("b", "e")])
    assert roles.compound == compound
    assert found["two", _edge("b", "c")] == ("Spine" if compound == 2 else None)
    # Among the marked ties, the straight joint of the bottom.
    top = context.topology_snapshot
    joint = [{top.chains[top.patch_chains[use].chain_id].source_edge_ids[i] for use, i, _ in tie} for tie in roles.inexact]
    assert joint.count({"e_a_b", "e_b_c"}) == marked
    assert bool(roles.inexact) == bool(marked)
    if marked:
        # The mark lies at the joint: the end of one walk and the start of the other.
        assert all(sorted(last for _, _, last in tie) == [False, True] for tie in roles.inexact)


@pytest.mark.parametrize("points", [
    [(0., 0.), (2., 0.), (3., 3 ** .5), (1., 3 ** .5)],                       # a rhombus of 60 degrees
    [(cos(i * pi / 6), sin(i * pi / 6)) for i in range(12)],                  # a disc
])
def test_parallels_and_curves_tie_nothing(points):
    names = "abcdefghijkl"[:len(points)]
    _, roles, found = _roles({k: (*p, 0.) for k, p in zip(names, points)}, dict(f=tuple(names)))
    assert found and set(found.values()) == {None} and roles.compound == 0 and roles.inexact == ()


def test_an_arc_is_no_line_and_the_line_square_to_it_alone_stays_free():
    # A half disc: the diameter stands square to both ends of the arc, but the arc is a curve on its surface.
    points = {f"p{i:02d}": (cos(i * pi / 12), sin(i * pi / 12), 0.) for i in range(13)}
    _, roles, found = _roles(points, dict(f=tuple(points)))
    assert set(found.values()) == {None}


def test_the_chamfer_between_two_square_lines_is_tied_over_its_bridge():
    points = dict(a=(0., 0., 0.), b=(4., 0., 0.), c=(4., 2.9, 0.), d=(3.9, 3., 0.), e=(0., 3., 0.))
    context, _, found = _roles(points, dict(f=tuple("abcde")))
    assert len(context.relation_snapshot.run_bridged_corner_relations) == 1
    assert found.pop(("f", _edge("c", "d"))) is None
    assert set(found.values()) == {"Rib"}


def test_the_planner_keeps_its_exact_spine_where_the_role_goes_on():
    # Half a degree: the line of the display has two sides, the planner's path ends at the joint.
    points = dict(a=(0., 0., 0.), b=(4., 0., 0.), c=(8., -4. * tan(radians(.5)), 0.), d=(8., 2., 0.), e=(4., 2., 0.),
                  f=(0., 2., 0.))
    context, roles, _ = _roles(points, dict(one=tuple("abef"), two=tuple("bcde")), [("b", "e")])
    assert roles.compound == 2
    assert sum(len(s.uses) > 1 for s in inspect_chain_structure(context).spines) == 1


def test_only_the_uv_graph_reads_the_roles_in_the_core():
    core = Path(__file__).resolve().parents[1]
    readers = set()
    for path in core.rglob("*.py"):
        if "tests" in path.parts:
            continue
        names = {n.id if isinstance(n, ast.Name) else n.attr if isinstance(n, ast.Attribute) else n.name
                 for n in ast.walk(ast.parse(path.read_text(encoding="utf-8")))
                 if isinstance(n, (ast.Name, ast.Attribute, ast.alias))}
        if names & {"patch_chain_roles", "ChainRoles"}:
            readers.add(path.relative_to(core).as_posix())
    assert readers == {"pipeline/chain_relations.py", "pipeline/uv_graph.py"}
