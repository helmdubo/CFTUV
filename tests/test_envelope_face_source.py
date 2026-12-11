"""Native face snapshots provide the same indices to the bevel retry policy."""

from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from cftuv import bevel_faces_blender as bevel
from cftuv.bevel_faces import BOTH, INWARD, OUTWARD, BevelFacesPlanV1, scope_digest
from cftuv.envelope_face_source import host_meta
from cftuv.surface_ir import SourceRevision


def _build(side):
    base = SourceRevision("row", "a" * 64)
    sources = frozenset() if side == INWARD else frozenset({12, 18})
    selected = frozenset({10, 11}) if side == INWARD else frozenset({6})
    plan = BevelFacesPlanV1(side, selected, (10, 11), outward_sources=sources)
    return bevel.FaceBuildV1(plan, base, replace(base, digest=scope_digest(base.digest, plan)))


@pytest.mark.parametrize("side", [INWARD, OUTWARD, BOTH])
def test_face_metadata_is_compact_repeatable_and_independent_of_the_wire_rows(side):
    build = _build(side)
    sources = [1, 8, 10] if side == INWARD else sorted(build.plan.outward_sources)
    patches = [(2, [10]), (7, [11])]
    triangles = [(3, 10), (4, 10), (133, 11)]
    meta = host_meta(build, (sources, patches, triangles))
    patches[0][1].clear()
    triangles.clear()
    assert meta.build is build and meta.sources == frozenset(sources)
    assert meta.copy_patch == 8 and len(meta.patch_graph.nodes) == 2
    assert meta.patch_graph.face_to_patch == {10: 2, 11: 7}
    assert meta.patch_graph.nodes[7].face_indices == (11,)
    for _ in range(2):
        assert {t.triangle_id: t.source_face_id for t in meta.patch_surface.triangles} == {3: 10, 4: 10, 133: 11}


def test_named_triangle_isolates_the_right_face_then_counts_the_new_pieces(monkeypatch):
    build = _build(BOTH)
    sources = build.plan.outward_sources
    initial = host_meta(build, (sources, [(7, [10, 11])], [(17, 10), (133, 11)]))
    refusal = NS(patch_id=7, outcome="SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE",
                 detail="the offset normal opposes the normal of its triangle host-triangle:host-source:abc:row:133 (depth 0.1)")
    faces = {10: (0, 1, 4, 3), 11: (1, 2, 5, 4)}

    def patch_faces(bm, world, ids):
        assert ids == {10, 11}
        return faces, {}

    class Edges(list):
        def ensure_lookup_table(self):
            pass

    def retry(item):
        assert item.plan.cut_edges == {9}
        result = host_meta(item, (sources, [(20, [10]), (24, [11])], [(17, 10), (133, 11)]))
        return result, result.sources, NS(results=[NS(patch_id=24, outcome="OTHER_REFUSAL", is_materialized=False)])

    monkeypatch.setattr(bevel, "_patch_faces", patch_faces)
    bm = NS(edges=Edges([NS(index=9, verts=[NS(index=1), NS(index=4)])]))
    final, meta, selected, _, split = bevel.split_refused_patches(
        build, bm, NS(matrix_world=None), initial, sources, NS(results=[refusal]), retry,
    )
    assert final == build.with_cuts({9}) and meta.copy_patch == 25 and selected == sources
    assert split == bevel.PatchSplitV1(1, 2, 1, (("OTHER_REFUSAL", 1),), 0, 1)
