"""
Layer: tests

Rules:
- A row is witnessed by two ordered supports, including across a narrow shelf.
- Source connectivity and occurrence identities survive changes of tessellation.
"""

import pytest

from scaffold_core.layer_3_relations.relief import relief_families
from scaffold_core.layer_3_relations.relief_panels import _rulings
from scaffold_core.pipeline.passes import run_pass_0, run_pass_1_relations
from scaffold_core.tests.fixtures.strip_patches import _mesh
from scaffold_core.tests.test_panel_levels import panel_case


def _retessellate(source, mode):
    points = {v: ref.position for v, ref in source.vertices.items()}
    seams = [source.edges[mark.target_id].vertex_ids for mark in source.marks]
    faces = {}
    for i, face in enumerate(source.faces.values()):
        vs = face.vertex_ids
        if mode == "mixed" and {"m0_2", "r0_2"}.issubset(vs):
            # Subdivide just one ruling on a genuine five-sided polygon.
            k = next(i for i, v in enumerate(vs) if {v, vs[i-1]} == {"m0_2", "r0_2"})
            points["extra_2"] = tuple(.7*a + .3*b for a, b in zip(points["m0_2"], points["r0_2"]))
            faces[face.id] = vs[:k] + ("extra_2",) + vs[k:]
            continue
        if mode == "mixed" and i % 3 == 0:
            faces[face.id] = vs
            continue
        if mode == "other" or mode == "mixed" and i % 2:
            vs = vs[1:] + vs[:1]
        a, b, c, d = vs
        faces[face.id] = a, b, c
        faces[face.id + "_split"] = a, c, d
    return run_pass_1_relations(run_pass_0(_mesh("mixed", points, faces, seams)))


@pytest.mark.parametrize("mode", ["first", "other", "mixed"])
@pytest.mark.parametrize("rectangular", [False, True])
@pytest.mark.parametrize("reverse", [False, True])
def test_two_bank_rulings_survive_diagonals_and_irregular_sampling(mode, rectangular, reverse):
    context = panel_case(middle=True, rectangular=rectangular, reverse=reverse)
    original = context.source_snapshot
    after = _retessellate(original, mode)

    def groups(ctx):
        family, = relief_families(ctx.topology_snapshot, ctx.geometry_facts, ctx.relation_snapshot,
                                  ctx.source_snapshot)
        ordered = [family.levels.groups[i] for i in family.levels.order]
        assert len(ordered) == 6
        for group in ordered:
            assert len({s.vertex.split("_")[1] for s in group}) == 1
            assert all(s.vertex in ctx.source_snapshot.faces[s.face].vertex_ids for s in group)
        return sorted(sorted(s.vertex for s in group if s.vertex in original.vertices) for group in ordered)

    assert groups(context) == groups(after)
    if mode == "mixed":
        assert {len(f.vertex_ids) for f in after.source_snapshot.faces.values()} == {3, 4, 5}
    else:
        assert not after.relation_snapshot.patch_quad_ladder_relations


def test_a_transverse_diagonal_cannot_bridge_an_opening():
    points = {f"{bank}{i}": (x, 0., z)
              for bank, x in (("a", 0.), ("b", 10.)) for i, z in enumerate((0., .01, .02, .03))}
    source = _mesh("notch", points, {"left": ("a0", "b0", "b1", "a1"),
                                     "slit": ("a1", "b1", "a2"), "right": ("a2", "b2", "b3", "a3")})
    selected = {"e_a0_a1", "e_a1_a2", "e_a2_a3", "e_b0_b1", "e_b2_b3"}
    ctx = run_pass_0(source)
    for patch in ctx.topology_snapshot.patches.values():
        edges, _, _ = _rulings(source, patch, selected, (0., 0., 1.), (), set(), set())
        assert edges <= {"e_a0_b0", "e_a1_b1", "e_a2_b2", "e_a3_b3"}
        assert "e_a2_b1" not in edges
