"""Compare the production domain constructor with the frozen Python builder."""

from __future__ import annotations

import argparse
import hashlib
import inspect
import json
import sys
from contextlib import ExitStack
from dataclasses import replace
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
FIELD = (
    "building_002_full_selection_v1",
    "building_002_point_contact_v1",
    "building_002_weighted_normals_v1",
    "building_patch10_density4_v1",
    "mesh2_patch0_cut_fans_v1",
    "sagging_wall_convex_partition_v1",
    "wall_noise_top_rung_clip_v1",
)
REFERENCE_HELPERS = (
    "_constraint_edges",
    "_chain_segment_records",
    "_normalize_loop_winding",
    "_validate_closed_loop",
    "_loop_segment",
    "_build_boundary_loop",
    "_explicit_barrier_segments",
    "_reach_wall_segment",
    "_band_boundary_loop",
    "_band_domain_geometry",
    "_concave_outer_vertex_keys",
)


def field_cases():
    from cftuv_envelope import AnalysisSnapshotCodecV1, DecalRequestCodecV1

    for name in FIELD:
        folder = ROOT / "kernel/fixtures" / name
        data = (folder / "analysis_snapshot.json").read_bytes()
        if name == "building_patch10_density4_v1":
            loaded = AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(data)
            assert loaded.compatibility_receipt.positive_scaled_normal_compat_hits == 1
            snapshot = loaded.record
        else:
            snapshot = AnalysisSnapshotCodecV1.loads(data)
        yield (
            name,
            snapshot,
            DecalRequestCodecV1.loads((folder / "decal_request.json").read_bytes()),
        )


def shape_cases():
    import band_factories
    from cftuv_envelope import (
        BoundaryConstraintId,
        BoundaryConstraintKind,
        BoundaryConstraintV1,
        PhysicalEdgeSequenceConstraintTargetV1,
    )
    from materialize_factories import with_affine_metric
    from reference_factories import straight_snapshot

    def square(x, y):
        return ((x, y), (x + 2, y), (x + 2, y + 2), (x, y + 2))

    def case(faces):
        return straight_snapshot(
            faces=faces, source_routes=({"name": "source", "points": ((0, 0), (2, 0))},)
        )

    ring = tuple(square(x, y) for x in (0, 2, 4) for y in (0, 2, 4) if (x, y) != (2, 2))
    snapshot, request = case(ring)
    (domain,) = snapshot.patch_domains
    (frame,) = snapshot.surface_metric_descriptors
    points = {
        row.source_vertex_id: (row.domain_coordinate.x, row.domain_coordinate.y)
        for row in frame.source_vertex_coordinates
    }
    (edge,) = (
        row
        for row in snapshot.surface_ir.source_edges
        if {points[row.vertex_a_id], points[row.vertex_b_id]} == {(2, 0), (2, 2)}
    )
    barrier = BoundaryConstraintV1(
        BoundaryConstraintId("gate-internal-barrier"),
        domain.patch_domain_id,
        BoundaryConstraintKind.PHYSICAL_DOMAIN_BARRIER,
        PhysicalEdgeSequenceConstraintTargetV1((edge.edge_id,), False),
        None,
        False,
        True,
    )
    domain = replace(
        domain,
        boundary_constraint_ids=domain.boundary_constraint_ids
        | {barrier.boundary_constraint_id},
    )
    yield (
        "hole_and_internal_barrier",
        with_affine_metric(
            replace(
                snapshot,
                patch_domains=frozenset({domain}),
                boundary_constraints=snapshot.boundary_constraints | {barrier},
            )
        ),
        request,
    )
    yield "disconnected_outer_refusal", *case((square(0, 0), square(6, 0)))
    for name, shape in (
        (
            "open_arch_band",
            band_factories.arch_intrados(cols=8, barrel_rows=8, apse_rows=3),
        ),
        ("periodic_column_band", band_factories.column_top()),
    ):
        snapshot, request, _ = band_factories.band_domain(shape, reach_cap="1/2")
        certificate = next(
            iter(snapshot.surface_metric_descriptors)
        ).planarity_certificate
        assert type(certificate).__name__ == "DevelopableBandChartCertificateV1"
        yield name, snapshot, request


def neighboring_grid():
    from reference_factories import straight_snapshot

    # Ring on the left of the directed lower edge of the hole, center on the right.
    grid, _ = straight_snapshot(
        faces=tuple(
            ((x, y), (x + 2, y), (x + 2, y + 2), (x, y + 2))
            for y in (0, 2, 4)
            for x in (0, 2, 4)
        ),
        source_routes=(
            {
                "name": "physical-seam",
                "points": ((4, 2), (2, 2)),
                "kind": "PHYSICAL_SEAM",
                "uses": (("a", "A_START_TO_END"), ("b", "B_START_TO_END")),
            },
        ),
    )
    return grid


def neighboring_cases():
    """Give the physical-seam fixture a ring patch surrounding its neighbor."""
    import cftuv_envelope as kernel
    from reference_factories import (
        _with_authoritative_sparse_boundaries,
        physical_seam_snapshot,
    )

    seam, request, (ring_id, center_id) = physical_seam_snapshot(cross_junction=True)
    grid = neighboring_grid()
    owners = {d.patch_domain_id: d.owner_patch_id for d in seam.patch_domains}
    faces = frozenset(
        replace(
            f, patch_id=owners[center_id if f.face_id.value == "face-4" else ring_id]
        )
        for f in grid.surface_ir.source_faces
    )
    (flat,) = grid.surface_metric_descriptors
    frames = {
        f.patch_domain_id: replace(
            f,
            source_vertex_coordinates=frozenset(
                p
                for p in flat.source_vertex_coordinates
                if any(
                    p.source_vertex_id in face.vertex_cycle
                    for face in faces
                    if face.patch_id == owners[f.patch_domain_id]
                )
            ),
        )
        for f in seam.surface_metric_descriptors
    }
    selected = frozenset(
        u for u in seam.chain_uses if u.chain_use_id in request.selected_chain_use_ids
    )
    (chain_id,) = {u.physical_chain_id for u in selected}
    chain = next(c for c in grid.physical_chains if c.physical_chain_id == chain_id)
    start, end = chain.ordered_source_vertex_ids
    points = {
        p.source_vertex_id: (p.domain_coordinate.x, p.domain_coordinate.y)
        for p in flat.source_vertex_coordinates
    }
    (barrier_edge,) = (
        e.edge_id
        for e in grid.surface_ir.source_edges
        if {points[e.vertex_a_id], points[e.vertex_b_id]} == {(2, 0), (2, 2)}
    )
    barrier = kernel.BoundaryConstraintV1(
        kernel.BoundaryConstraintId("ring-only-barrier"),
        ring_id,
        kernel.BoundaryConstraintKind.PHYSICAL_DOMAIN_BARRIER,
        kernel.PhysicalEdgeSequenceConstraintTargetV1((barrier_edge,), False),
        None,
        False,
        True,
    )
    snapshot = _with_authoritative_sparse_boundaries(
        replace(
            seam,
            source_vertices=grid.source_vertices,
            surface_ir=replace(
                grid.surface_ir,
                source_faces=faces,
                source_revision=seam.source_revision,
            ),
            surface_metric_descriptors=frozenset(frames.values()),
            physical_chains=frozenset({chain}),
            chain_uses=selected,
            boundary_constraints=frozenset(
                c
                for c in seam.boundary_constraints
                if c.originating_chain_use_id in request.selected_chain_use_ids
            )
            | {barrier},
            terminal_relations=frozenset(
                replace(t, source_vertex_id=start) for t in seam.terminal_relations
            ),
            junction_relations=frozenset(
                replace(j, source_vertex_id=end) for j in seam.junction_relations
            ),
        )
    )
    snapshot = replace(
        snapshot,
        surface_metric_descriptors=frozenset(
            kernel.build_rational_affine_planar_metric(
                source_revision=snapshot.source_revision,
                patch_domain_id=domain,
                owner_patch_id=owner,
                source_vertices=snapshot.source_vertices,
                source_faces=faces,
                surface_triangles=snapshot.surface_ir.surface_triangles,
            )
            for domain, owner in owners.items()
        ),
    )
    assert not kernel.validate_analysis_snapshot(snapshot)
    for domain_id in (ring_id, center_id):
        (use,) = (u for u in selected if u.patch_domain_id == domain_id)
        scoped = replace(
            request,
            decal_request_id=kernel.DecalRequestId(f"seam-request-{domain_id.value}"),
            selected_chain_use_ids=frozenset({use.chain_use_id}),
        )
        assert not kernel.validate_snapshot_request_references(snapshot, scoped)
        yield f"neighbor_{domain_id.value}", snapshot, scoped


def check_neighbor(snapshot, request, geometry):
    from cftuv_envelope import AnalysisSnapshotCodecV1

    (use,) = (
        u
        for u in snapshot.chain_uses
        if u.chain_use_id in request.selected_chain_use_ids
    )
    local_id = use.patch_domain_id
    (local,) = (d for d in snapshot.patch_domains if d.patch_domain_id == local_id)
    assert geometry.patch_domain_id == local_id
    assert geometry.source_face_contributor_ids == {
        f.face_id
        for f in snapshot.surface_ir.source_faces
        if f.patch_id == local.owner_patch_id
    }
    local_constraints = {cid.value for cid in local.boundary_constraint_ids}
    local_uses = {
        u.chain_use_id.value
        for u in snapshot.chain_uses
        if u.patch_domain_id == local_id
    }
    for provenance in geometry.boundary_provenance:
        assert provenance.patch_domain_ids == {local_id.value}
        assert provenance.chain_use_ids <= local_uses
        assert provenance.boundary_constraint_ids <= local_constraints
    (shared,) = (
        p
        for p in geometry.boundary_provenance
        if use.physical_chain_id.value in p.physical_chain_ids
    )
    assert shared.chain_use_ids == {use.chain_use_id.value}
    assert (
        use.launch_locus.boundary_constraint_id.value in shared.boundary_constraint_ids
    )
    (chain,) = (
        c
        for c in snapshot.physical_chains
        if c.physical_chain_id == use.physical_chain_id
    )
    assert shared.physical_edge_ids == {
        e.value for e in chain.ordered_physical_edge_ids
    }
    assert shared.lineage_ids == {s.value for s in chain.source_lineage}
    (junction,) = snapshot.junction_relations
    assert junction.relation_kind.value == "CROSS_PATCH"
    incident_domains = {
        u.patch_domain_id
        for u in snapshot.chain_uses
        if u.chain_use_id in junction.incident_chain_use_ids
    }
    assert len(incident_domains) == 2 and local_id in incident_domains
    expected_holes = {
        l.boundary_loop_id.value
        for l in snapshot.boundary_loops
        if l.patch_domain_id == local_id and l.kind.value == "HOLE"
    }
    assert {l.loop_id for l in geometry.hole_loops} == expected_holes
    ring = local_id.value == "domain-a"
    assert (len(expected_holes), len(geometry.explicit_barriers)) == (
        int(ring),
        int(ring),
    )
    if ring:
        assert geometry.explicit_barriers[0].segment.boundary_constraint_ids == {
            "ring-only-barrier"
        }
    return {
        "snapshot_sha256": hashlib.sha256(
            AnalysisSnapshotCodecV1.dumps(snapshot)
        ).hexdigest(),
        "request_id": request.decal_request_id.value,
        "junction_anchor": junction.shared_semantic_anchor_id.value,
        "owner_patch": local.owner_patch_id.value,
        "contributors": len(geometry.source_face_contributor_ids),
        "shared_edge": sorted(shared.physical_edge_ids),
        "shared_chain": use.physical_chain_id.value,
        "local_use": use.chain_use_id.value,
        "local_launch": use.launch_locus.boundary_constraint_id.value,
    }


def prepare(snapshot, request, backend):
    from cftuv_envelope.reference.common import ReferenceGeometryError
    from cftuv_envelope.wavefront import conveyor

    from cftuv.envelope_production_task import prepare_for_production_recorded

    observed = []
    original = conveyor.build_domain_geometry

    def capture(context):
        try:
            result = original(context)
        except ReferenceGeometryError as exc:
            observed.append(("refused", exc.outcome.value, str(exc)))
            raise
        observed.append(("built", result))
        return result

    with patch.object(conveyor, "build_domain_geometry", capture):
        prepared, record = prepare_for_production_recorded(
            snapshot, request, backend=backend
        )
    assert len(observed) == 1, (
        backend,
        prepared.outcome,
        prepared.detail,
        len(observed),
    )
    return observed[0], prepared.outcome.value, prepared.detail, record


def verify_case(name, snapshot, request, core):
    from cftuv_envelope.reference import domain_geometry

    with patch.object(
        core,
        "build_domain_topology_v1",
        side_effect=AssertionError("PYTHON called Rust"),
    ) as forbidden:
        oracle, outcome, detail, _ = prepare(snapshot, request, "PYTHON")
        forbidden.assert_not_called()
    with ExitStack() as scope:
        guards = []
        for helper in REFERENCE_HELPERS:
            guards.append(
                scope.enter_context(
                    patch.object(
                        domain_geometry, helper, side_effect=AssertionError(helper)
                    )
                )
            )
        raw = core.build_domain_topology_v1
        assert inspect.isbuiltin(raw), "expected the compiled extension function"
        probe = scope.enter_context(
            patch.object(core, "build_domain_topology_v1", wraps=raw)
        )
        actual, actual_outcome, actual_detail, record = prepare(
            snapshot, request, "NATIVE"
        )
        if actual[0] == "built":
            native_regions = actual[1].domain_regions
            native_blocking = actual[1].blocking_segments
        assert probe.call_count == 1, (name, "native ABI calls", probe.call_count)
        assert record.domain_topology_native_calls == probe.call_count
        for guard in guards:
            guard.assert_not_called()
    assert actual == oracle, (name, "domain result differs", actual, oracle)
    assert (actual_outcome, actual_detail) == (outcome, detail), (
        actual_outcome,
        actual_detail,
        outcome,
        detail,
    )
    row = {
        "case": name,
        "prepare": outcome,
        "domain": actual[0],
        "native_calls": probe.call_count,
    }
    if actual[0] == "built":
        native, reference = actual[1], oracle[1]
        assert native_regions == reference.domain_regions
        assert native_blocking == reference.blocking_segments
        row.update(
            segments=native.boundary_segment_count,
            holes=len(native.hole_loops),
            barriers=len(native.explicit_barriers),
        )
        if name == "hole_and_internal_barrier":
            assert (row["holes"], row["barriers"]) == (1, 1)
        if name.startswith("neighbor_"):
            row.update(check_neighbor(snapshot, request, native))
    else:
        row.update(reason=actual[1], detail=actual[2])
    if name == "disconnected_outer_refusal":
        assert actual[0:2] == ("refused", "REFERENCE_INPUT_CONTRACT_INVALID")
    else:
        assert (actual[0], actual_outcome) == ("built", "EXACT")
    return row


def main():
    if not __debug__:
        raise RuntimeError("Run the gate with Python assertions enabled")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--native-root",
        type=Path,
        required=True,
        help="folder containing the installed cftuv_native package",
    )
    args = parser.parse_args()
    sys.path[:0] = [
        str(args.native_root.resolve()),
        str(ROOT),
        str(ROOT / "kernel/src"),
        str(ROOT / "kernel/tests"),
    ]
    from cftuv_envelope import backend

    module, reason = backend._native()
    assert module is not None, reason
    core = module._core
    binary = Path(core.__file__).resolve()
    assert binary.parent == args.native_root.resolve() / "cftuv_native", binary
    report = {
        "binary": str(binary),
        "sha256": hashlib.sha256(binary.read_bytes()).hexdigest(),
        "checks": [],
    }
    for name, snapshot, request in (
        *field_cases(),
        *shape_cases(),
        *neighboring_cases(),
    ):
        try:
            row = verify_case(name, snapshot, request, core)
        except Exception as exc:  # noqa: BLE001 - report every failing fixture before exit.
            row = {"case": name, "error": f"{type(exc).__name__}: {exc}"}
        report["checks"].append(row)
    print(json.dumps(report, indent=2))
    return int(any("error" in row for row in report["checks"]))


if __name__ == "__main__":
    raise SystemExit(main())
