"""
Layer: tests

Rules:
- The role of a pChain in the display is what the lattice carries (G0 DD-56): small meshes on both sides of each rule.
- The planner never reads a role, and its own spine still needs an exact closure.
"""

import ast
from math import cos, degrees, pi, radians, sin, tan
from pathlib import Path

import pytest

from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline.display.chain_relations import patch_chain_roles
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.display.spines import surface_spines
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations, run_pass_2_features
from scaffold_core.pipeline.display.uv_graph import build_uv_graph
from scaffold_core.tests.fixtures.planning import plan_belt_cut, plan_bevel_joins
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_bevel_joins import _curved_input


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
    context, roles, found = _roles(points, dict(low=tuple("abcdefgh"), high=tuple(step + "ij")), list(zip(step, step[1:])))
    for face in ("low", "high"):
        assert [found[face, _edge(*pair)] for pair in zip(step, step[1:])] == ["Rib"] * 5
    assert roles.inexact == ()
    # The UV graph shows the same pieces on both sides of the seam, each in the order of its own walk.
    context = run_pass_2_features(context)
    graph = build_uv_graph(context, None, run_skeleton_solve(context))
    sides = [n["attrs"] for n in graph["nodes"] if n["kind"] == "pChain" and "e_e_f" in n["attrs"]["source_edge_ids"]]
    assert sorted(side["orientation_sign"] for side in sides) == [-1, 1]
    for side in sides:
        assert side["structure_roles"] == [] and len(side["structure_intervals"]) == 5
        assert [side["source_edge_ids"][i] for part in side["structure_intervals"] for i in part["segments"]] == \
            side["source_edge_ids"]


@pytest.mark.parametrize("turn", [1, -1])
@pytest.mark.parametrize("angle,compound,marked", [(0., 2, 0), (1.85, 2, 1), (7., 1, 0)])
def test_the_class_ties_a_sloped_threshold_and_the_closure_only_marks_it(angle, compound, marked, turn):
    slope = -tan(radians(angle))
    # The sides of the bottom have two edges each (m, n), so a mark must find the edge at the joint.
    points = dict(a=(0., 0., 0.), m=(1., 0., 0.), b=(4., 0., 0.), n=(5., slope, 0.), c=(8., 4. * slope, 0.),
                  d=(8., 2., 0.), e=(4., 2., 0.), f=(0., 2., 0.))
    faces = dict(one=tuple("ambef")[::turn], two=tuple("bncde")[::turn])
    context, roles, found = _roles(points, faces, [("b", "e")])
    assert roles.compound == compound
    assert found["two", _edge("b", "n", "c")] == ("Spine" if compound == 2 else None)
    assert bool(roles.inexact) == bool(marked)
    top, joint = context.topology_snapshot, []
    for tie in roles.inexact:
        marks = []
        for uid, i, last in tie:
            use = top.patch_chains[uid]
            run = context.geometry_facts.chain_facts[use.chain_id].source_vertex_run
            marks.append((top.chains[use.chain_id].source_edge_ids[i], run[i + (last == (use.orientation_sign > 0))]))
        (_, at), (_, other) = marks
        assert at == other  # both strokes start at the corner of the tie
        joint.append({edge for edge, _ in marks})
    assert joint.count({"e_b_m", "e_b_n"}) == marked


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
    points = {f"p{i:02d}": (cos(i * pi / 40), sin(i * pi / 40), 0.) for i in range(41)}
    context, _, found = _roles(points, dict(f=tuple(points)))
    assert sum(c.kind.value == "RIGHT" for c in context.relation_snapshot.run_corner_relations) == 2
    assert len(found) == 2
    assert set(found.values()) == {None}


def test_lines_square_over_a_chamfer_are_tied():
    # One cut corner: the two lines beside the chamfer are square over it, the chamfer itself is tied to nothing.
    points = dict(a=(0., 0., 0.), b=(4., 0., 0.), c=(4., 2.9, 0.), d=(3.9, 3., 0.), e=(0., 3., 0.))
    _, _, found = _roles(points, dict(f=tuple("abcde")))
    assert found.pop(("f", _edge("c", "d"))) is None and set(found.values()) == {"Rib"}
    # Every corner cut, as the head of the opening of walls.003: no right corner is left, the bridged corners alone
    # tie the four lines, and the four chamfers over them.
    points = dict(a=(.1, 0.), b=(3.9, 0.), c=(4., .1), d=(4., 2.9), e=(3.9, 3.), f=(.1, 3.), g=(0., 2.9), h=(0., .1))
    context, roles, found = _roles({k: (*p, 0.) for k, p in points.items()}, dict(f=tuple(points)))
    assert {c.kind.value for c in context.relation_snapshot.run_corner_relations} == {"OTHER"}
    assert len(found) == 8 and set(found.values()) == {"Rib"} and roles.compound == 0


def test_the_planner_keeps_its_exact_spine_where_the_role_goes_on():
    # Half a degree: the line of the display has two sides, the planner's path ends at the joint.
    points = dict(a=(0., 0., 0.), b=(4., 0., 0.), c=(8., -4. * tan(radians(.5)), 0.), d=(8., 2., 0.), e=(4., 2., 0.),
                  f=(0., 2., 0.))
    context, roles, _ = _roles(points, dict(one=tuple("abef"), two=tuple("bcde")), [("b", "e")])
    assert roles.compound == 2
    assert sum(len(s.uses) > 1 for s in surface_spines(context, inspect_chain_structure(context))) == 1


def test_a_belt_keeps_its_cut_where_a_straight_joint_is_a_few_degrees_off():
    # Around the lower end of the wall base10 the belt goes straight over a joint that closes 4.6 degrees off: one
    # line of the display, marked; a turn of the planner, whose cut of the belt stays.
    context, binding = _curved_input(bend=.0087)
    top, roles = context.topology_snapshot, patch_chain_roles(context.relation_snapshot)
    joint = {"chain:e_v11_v51", "chain:e_v51_v52"}
    link, = (link for link in inspect_chain_structure(context, binding).links if link.hinge
             and {link.before.chain_id, link.after.chain_id} == joint and link.before.patch_id == "patch:seed:base10")
    assert link.status == "TURN" and 4.5 < degrees(link.relation.closure.residual) < 4.8
    assert roles.pieces[link.before.id] == roles.pieces[link.after.id] == ("Spine",)
    assert {link.before.id, link.after.id} in [{use for use, _, _ in tie} for tie in roles.inexact]
    proposal = plan_belt_cut(plan_bevel_joins(context, binding), binding)
    assert proposal.outer_cuts == {"chain:e_v11_v51", "chain:e_v31_v71"}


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
    assert readers == {"pipeline/display/chain_relations.py", "pipeline/display/uv_graph.py"}
