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
    for name, snapshot, request in (*field_cases(), *shape_cases()):
        try:
            row = verify_case(name, snapshot, request, core)
        except Exception as exc:  # noqa: BLE001 - report every failing fixture before exit.
            row = {"case": name, "error": f"{type(exc).__name__}: {exc}"}
        report["checks"].append(row)
    print(json.dumps(report, indent=2))
    return int(any("error" in row for row in report["checks"]))


if __name__ == "__main__":
    raise SystemExit(main())
