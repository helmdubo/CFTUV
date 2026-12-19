"""
Layer: tests

Rules:
- Relations and features consume measurements. They do not sample source positions.
- Check actual decisions as well as the boundary between layers.
"""

import ast
from itertools import permutations
from pathlib import Path

from scaffold_core.layer_5_runtime.pins import run_skeleton_solve
from scaffold_core.pipeline import passes, quilt_plan
from scaffold_core.tests.fixtures.quad_ladders import _mesh
from scaffold_core.tests.test_noisy_hinges import _ring
from scaffold_core.user_filters.model import FilterOptions

ROOT = Path(__file__).resolve().parents[1]


def test_surface_classification_cannot_read_absolute_coordinates():
    violations = []
    for layer in ("layer_3_relations", "layer_4_features", "user_filters"):
        for path in sorted((ROOT / layer).rglob("*.py")):
            for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
                if isinstance(node, ast.Attribute) and node.attr in {"start_position", "end_position", "position"}:
                    violations.append(f"{path.name}:{node.lineno} reads {node.attr}")
    assert not violations, violations


def test_automatic_path_never_reinterprets_a_filter_request_as_measured_support():
    for path in [*(ROOT / "pipeline").glob("*.py"), *(ROOT / "layer_5_runtime").glob("*.py")]:
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            assert not (isinstance(node, ast.Attribute) and node.attr == "world_up"), path.name


def test_layer_5_reads_no_option_of_the_filters():
    options = {"FilterOptions", "world_up", "horizontal_angle_degrees", "intrinsic"}
    for path in (ROOT / "layer_5_runtime").glob("*.py"):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            names = {getattr(node, "attr", None), getattr(node, "id", None), getattr(node, "name", None)}
            names |= {node.value} if isinstance(node, ast.Constant) and isinstance(node.value, str) else set()
            assert not names & options, f"{path.name}:{node.lineno}"


def test_supported_ring_keeps_the_same_relations_cut_roles_and_pins():
    def signature(noise, offset=0):
        ctx = passes.run_pass_3_filters(_ring(2, noise, 11, offset), FilterOptions(intrinsic=True))
        plan = quilt_plan.assemble_quilts(quilt_plan.prepare_quilts(ctx))
        solved, _ = quilt_plan.solve_quilts(plan, structural_rows=True)
        links = {(link.before.id, link.after.id, link.status) for link in plan.structure.links}
        roles = {k: v for skeleton in solved.skeletons for k, v in skeleton.axis_role_by_run.items()}
        pins = {(v.patch_id, v.vertex_id) for v in solved.vertices if v.pinned}
        return links, solved.uv_cut_chain_ids, roles, pins

    expected = signature(0)
    assert all(expected) and len(expected[1]) == 1
    for offset in (0, 64, 1024):
        assert signature(10, offset) == expected
    assert len(signature(1000)[1]) > 1


def test_three_mutually_perpendicular_lines_yield_by_support_not_face_order():
    for z, expected in ((3., {"de", "ef"}), (2., {"bc", "cd", "de", "ef"})):
        # Lengths 5,4,3 or 4,3,3. Three right turns cannot all survive in two dimensions.
        points = {"0": (0., 0., 0.), "a": (1., 0., 0.), "b": (1., 2., 0.), "c": (0., 2., 0.),
                  "d": (0., 2., z), "e": (0., 0., z), "f": (1., 0., z)}
        for order in permutations(("0abc", "0cde", "0efa")):
            source = _mesh("corner", points, [tuple(face) for face in order])
            ctx = passes.run_pass_1_relations(passes.run_pass_0(source))
            sk, = run_skeleton_solve(ctx).skeletons
            oblique = {"".join(sorted((e.start_source_vertex_id, e.end_source_vertex_id)))
                       for e in ctx.relation_snapshot.patch_chain_directional_evidence
                       if sk.axis_role_by_run[e.id] == "OBLIQUE"}
            assert oblique == expected
            assert any("bipartition conflict" in note for note in sk.diagnostics)
