"""Production replay carries host facts; each worker evaluates its own native state."""

import json
import pickle
from dataclasses import replace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_domain_owner_survives_transport_via_inputs_and_preserves_exact_widths(monkeypatch):
    pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FACE_PARTITION_SCHEMA", None) != 1:
        pytest.skip("requires the native support owner")
    from cftuv.envelope_native_preparation import NativeProductionPreparationV1, restore_preparation
    from cftuv.envelope_production_task import prepare_for_production, prepare_for_production_recorded, produce_domain
    from cftuv.envelope_slots_pickle import dumps
    from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1, GeometryBatchCodecV1
    from cftuv_envelope.materialize import step
    from cftuv_envelope.reference import domain_topology_native, evaluation_geometry
    from cftuv_envelope.reference.common import GeometryContext
    from cftuv_envelope.wavefront import conveyor

    fixture = ROOT / "kernel/fixtures/building_002_weighted_normals_v1"
    snapshot = AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = DecalRequestCodecV1.loads((fixture / "decal_request.json").read_bytes())
    old = prepare_for_production(snapshot, request, backend="PYTHON")
    def result(prepared, width, backend):
        domain = prepared.compilation.plan_key.patch_domain_id.value
        reply = produce_domain(0, domain, prepared, width, backend=backend)
        assert reply.outcome == "MATERIALIZED", reply.detail
        return GeometryBatchCodecV1.dumps(reply.batch), reply.vertex_normals, reply.content_digest

    widths = ("0.25", "0.27")
    expected = [result(old, width, "PYTHON") for width in widths]
    def forbidden(*args, **kwargs):
        pytest.fail("A production width evaluation recomputed strip names in Python")

    monkeypatch.setattr(conveyor, "strip_envelope_instance_id", forbidden)
    monkeypatch.setattr(step, "strip_envelope_instance_id", forbidden)

    def python_chart(*args, **kwargs):
        pytest.fail("Native preparation rebuilt the chart in Python")

    topology = domain_topology_native.domain_topology_compute
    def resident_topology(request, geometry):
        assert hasattr(geometry, "segments")
        assert {"points", "edges", "faces", "chains"}.isdisjoint(json.loads(request))
        return topology(request, geometry)

    monkeypatch.setattr(evaluation_geometry, "_bound_coordinate", python_chart)
    monkeypatch.setattr(evaluation_geometry, "_declared_straight_chains", python_chart)
    monkeypatch.setattr(GeometryContext, "_source_support_segments", forbidden)
    monkeypatch.setattr(domain_topology_native, "domain_topology_compute", resident_topology)
    local, record = prepare_for_production_recorded(snapshot, request)
    assert isinstance(local, NativeProductionPreparationV1)
    assert local.context.native_support_view.geometry.support_bindings
    assert record.domain_geometry_native_calls == 1
    assert local.compilation.evaluation_geometry_binding == old.compilation.evaluation_geometry_binding
    assert local.partition_binding.recovery_inputs() == (
        AnalysisSnapshotCodecV1.dumps(snapshot), DecalRequestCodecV1.dumps(request),
    )
    assert [result(local, width, "NATIVE") for width in widths] == expected
    assert local.partition_binding.stats()[1] > 0
    blob = dumps(local)
    assert b"FacePartitionV1" not in blob and b"ConveyorPreparationV1" not in blob
    restored = pickle.loads(blob)
    assert restored.native_owner is not local.native_owner
    assert [result(restored, width, "NATIVE") for width in widths] == expected
    with pytest.raises(ValueError, match="DOMAIN_PREPARATION_RECIPE_INCOMPATIBLE"):
        restore_preparation(0, (), (), b"", b"")


def test_native_faces_consume_the_skeleton_before_any_python_projection(monkeypatch):
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FACE_PARTITION_SCHEMA", None) != 1:
        pytest.skip("requires the retained region bridge")
    from cftuv.envelope_production_task import prepare_for_production_recorded
    from cftuv_envelope.reference.domain_topology_native import NativePatchDomain
    from cftuv_envelope.wavefront.region_preparation import NativeRegionBridge
    from cftuv_envelope.wavefront import conveyor

    fixture = ROOT / "kernel/fixtures/building_002_weighted_normals_v1"
    snapshot = kernel.AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = kernel.DecalRequestCodecV1.loads((fixture / "decal_request.json").read_bytes())
    reference, _ = prepare_for_production_recorded(snapshot, request, backend="PYTHON")
    events = []
    original_report = NativeRegionBridge.report.func
    original_skeleton = native.build_skeleton

    def project_report(bridge):
        assert events == ["skeleton"]
        events.append("report")
        return original_report(bridge)

    def run_skeleton(operand, **options):
        assert type(operand).__name__ == "OwnedRegionBridge"
        result = original_skeleton(operand, **options)
        assert operand.face_status == "EXACT"
        events.append("skeleton")
        return result

    def projected_domain(*args, **kwargs):
        pytest.fail("Python topology entered the direct preparation path")

    monkeypatch.setattr(NativePatchDomain, "project_geometry", projected_domain)
    monkeypatch.setattr(conveyor, "reference_region_bridge", projected_domain)
    monkeypatch.setattr(conveyor, "build_faces_traced", projected_domain)
    monkeypatch.setattr(NativeRegionBridge, "report", property(project_report))
    monkeypatch.setattr(native, "build_skeleton", run_skeleton)
    candidate, receipt = prepare_for_production_recorded(snapshot, request)
    assert candidate.outcome == reference.outcome
    assert events == ["skeleton", "report"]
    assert receipt.skeleton_native_calls == 1
    assert candidate.regions[0].bridge == reference.regions[0].bridge
    assert candidate.regions[0].partition == reference.regions[0].partition
    assert candidate.work_budget.counters() == reference.work_budget.counters()
    region, = candidate.regions
    oracle, = reference.regions
    expected = tuple(dict(oracle.owner_by_edge).get(face.owner, "") for face in oracle.partition.faces)
    assert region.face_spec_ids == expected and any(expected)
    assert replace(region, partition=replace(region.partition)).face_spec_ids is None
    from fractions import Fraction

    instances = {spec: "instance-" + spec for spec in expected if spec}
    width = Fraction(1, 4)
    assert conveyor._region_coverage(replace(region, owner_by_edge=()), width, instances) == (
        conveyor._region_coverage(oracle, width, instances)
    )


def test_face_normal_preserves_both_radicals_of_the_unit_tangent():
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FACE_PARTITION_SCHEMA", None) != 1:
        pytest.skip("requires the native support owner")
    from cftuv.envelope_production_task import prepare_for_production

    fixture = ROOT / "kernel/fixtures/sem_clb_02_lost_domains_v1/cases/building_003_single_edge_patch_000_named_outcome_v1"
    snapshot = kernel.AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = kernel.DecalRequestCodecV1.loads((fixture / "decal_request.json").read_bytes())
    reference = prepare_for_production(snapshot, request, backend="PYTHON")
    candidate = prepare_for_production(snapshot, request, backend="NATIVE")
    assert candidate.context.native_support_view.geometry.support_bindings
    strips = [spec for spec in reference.compilation.envelope_specs if isinstance(spec, kernel.StripEnvelopeSpec)]
    assert len(strips) == 1
    strip = strips[0]
    use_id = next(seed.chain_use_id for seed in reference.compilation.seeds if seed.seed_id == strip.source_seed_id)
    args = use_id, strip.envelope_spec_id.value
    assert reference.context.support_segments_for_use(*args) == candidate.context.support_segments_for_use(*args)
    for ctx in (reference.context, candidate.context):
        point = next(iter(ctx.points_by_id.values()))
        altered = replace(ctx, points_by_id=dict.fromkeys(ctx.points_by_id, point), support_segment_cache={})
        with pytest.raises(ValueError, match="(zero vector has no metric length|non-positive Gram norm)"):
            altered.support_segments_for_use(*args)
    assert reference.context.support_segments_for_use(*args) == candidate.context.support_segments_for_use(*args)

def test_density_corner_fan_uses_resident_endpoints_on_both_charts(monkeypatch):
    from fractions import Fraction

    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FACE_PARTITION_SCHEMA", None) != 1:
        pytest.skip("requires the native angular fan")
    from cftuv.envelope_production_task import prepare_for_production
    from cftuv_envelope.domain_preparation import building
    from cftuv_envelope.reference import angular
    from cftuv_envelope.reference.common import GeometryContext, ReferenceGeometryError
    from cftuv_envelope.reference.evaluation_binding_noise import _corner_ids

    fixture = ROOT / "kernel/fixtures/binding_noise_canonical_v1/building_patch114"
    snapshot = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(
        (fixture / "analysis_snapshot.json").read_bytes()).record
    request = kernel.DecalRequestCodecV1.loads((fixture / "decal_request_density4.json").read_bytes())
    prepared = prepare_for_production(snapshot, request, backend="NATIVE")
    bound = prepared.context
    assert bound.native_support_view.geometry.angular_fans
    with building() as builder:
        builder.geometry = bound.native_support_view.geometry
        source = GeometryContext.build(replace(bound.compilation, evaluation_geometry_binding=None),
                                       bound.frame, require_evaluation_binding=False)
    spec = next(item for item in bound.compilation.envelope_specs if isinstance(item, kernel.AngularEnvelopeSpec))
    relation, sector = _corner_ids(bound, spec)
    policies = [(count, {}) for count in range(6)]
    policies.extend([(2, {"canonical_excess_over_pi": Fraction(1, 2)}),
                     (2, {"rational_rotation": ((4, 1), (3, 2))})])
    for ctx in (source, bound):
        reference = replace(ctx, native_support_view=None, support_segment_cache={})
        expected = [angular._corner_fan(reference, relation, sector, count, **kw) for count, kw in policies]
        wrong = replace(sector, ordered_incident_chain_use_ids=sector.ordered_incident_chain_use_ids[::-1])
        with pytest.raises(ReferenceGeometryError) as refusal:
            angular._corner_fan(reference, relation, wrong, 2)
        with monkeypatch.context() as patch:
            def forbidden(*args, **kwargs):
                pytest.fail("the native corner fan projected the incident strips into Python")
            patch.setattr(angular, "_incident_normal", forbidden)
            assert [angular._corner_fan(ctx, relation, sector, count, **kw) for count, kw in policies] == expected
            with pytest.raises(ReferenceGeometryError) as native_refusal:
                angular._corner_fan(ctx, relation, wrong, 2)
            assert native_refusal.value.outcome == refusal.value.outcome
            assert str(native_refusal.value) == str(refusal.value)

def test_resident_density_report_matches_raw_memo_and_named_fallback(monkeypatch):
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FACE_PARTITION_SCHEMA", None) != 1:
        pytest.skip("requires the native density corner")
    from cftuv.envelope_production_task import prepare_for_production_recorded
    from cftuv_envelope.reference import density_raw_v1
    from cftuv_envelope.reference.density_resident_v1 import ResidentDensityBatchV1, ResidentDensitySpecInputV1

    fixture = ROOT / "kernel/fixtures/building_patch10_density4_v1"
    snapshot = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(
        (fixture / "analysis_snapshot.json").read_bytes()).record
    request = kernel.DecalRequestCodecV1.loads((fixture / "decal_request.json").read_bytes())
    compute = native.density_compute_with_memo
    measured = []

    def compare(batch, snapshot):
        assert type(batch) is ResidentDensityBatchV1
        assert all(type(item) is ResidentDensitySpecInputV1 for item in batch.specs)
        assert all("evaluation_coordinates" not in dict(item.canonical.noise_policy_declaration) for item in batch.specs)
        measured.append((batch, snapshot, compute(batch, snapshot)))
        return measured[-1][2]

    monkeypatch.setattr(native, "density_compute_with_memo", compare)
    def forbidden(*args):
        pytest.fail("Density reconstructed incident geometry or exported noise coordinates through Python")
    with monkeypatch.context() as patch:
        patch.setattr(density_raw_v1, "_geometry", forbidden)
        patch.setattr(density_raw_v1, "_noise_coordinate_rows", forbidden)
        exact, receipt = prepare_for_production_recorded(snapshot, request)
    assert measured and receipt.density_native_calls
    for resident, memo, answer in measured:
        assert compute(resident.as_raw(), memo) == answer

    def decline(batch, memo):
        assert type(batch) is ResidentDensityBatchV1
        raise native.NativePortUnsupported("named Density port refusal")
    monkeypatch.setattr(native, "density_compute_with_memo", decline)
    restored, receipt = prepare_for_production_recorded(snapshot, request)
    assert receipt.density_python_calls and receipt.density_fallbacks
    assert restored.outcome == exact.outcome and restored.compilation == exact.compilation

def test_native_vector_projection_cache_keeps_law_and_tangent_norm_separate(monkeypatch):
    pytest.importorskip("cftuv_envelope")
    from cftuv_envelope.reference import support_directions_native as projection
    from cftuv_envelope.reference.symbolic_backend import SymbolicBackendV1

    projection._cached_unit.cache_clear()
    row = [["1", "1"], ["1", "1"], ["2", "1"]]
    first = projection._unit(row, False)
    assert projection._unit([pair[:] for pair in row], False) is first
    for density, tangent in ((True, None), (True, ["2", "1"]), (False, ["2", "1"])):
        assert projection._unit(row, density, tangent) is not first
    assert projection._cached_unit.cache_info().currsize == 4
    from cftuv_envelope.reference import symbolic_backend
    monkeypatch.setattr(symbolic_backend, "backend_mode", lambda: SymbolicBackendV1.SHADOW)
    assert projection._unit(row, False) is not first


def test_late_refusal_survives_actual_worker_pickle(monkeypatch):
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "FACE_PARTITION_SCHEMA", None) != 1:
        pytest.skip("requires the native region bridge")
    from cftuv.envelope_production_task import prepare_for_production
    from cftuv.envelope_slots_pickle import dumps
    from cftuv_envelope.wavefront import conveyor
    from cftuv_envelope.reference.domain_geometry import SparsePatchDomainGeometryV1

    fixture = ROOT / "kernel/fixtures/building_002_weighted_normals_v1"
    snapshot = kernel.AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = kernel.DecalRequestCodecV1.loads((fixture / "decal_request.json").read_bytes())
    reason = conveyor.ConveyorOutcome.FACES_DID_NOT_ASSEMBLE, "face refusal from worker"
    monkeypatch.setattr(conveyor, "_preparation_outcome", lambda regions: reason)
    prepared = prepare_for_production(snapshot, request, backend="NATIVE")
    restored = pickle.loads(dumps(prepared))
    assert (restored.outcome, restored.detail) == reason
    assert isinstance(restored.domain, SparsePatchDomainGeometryV1)
    assert restored.domain == prepared.domain
    assert restored.context.native_support_view is None

@pytest.mark.parametrize("defer,lean", [(False, False), (True, False), (True, True)])
def test_mesh_and_uv_are_projected_from_the_native_operand(defer, lean, monkeypatch):
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "MESH_MATERIALIZATION_SCHEMA", None) != 1:
        pytest.skip("requires retained native mesh buffers")
    from cftuv.envelope_production_task import prepare_for_production, produce_domain
    from cftuv.envelope_production_view import build_domain_view, structure_token
    from cftuv.envelope_view_bytes import encode_view

    fixture = ROOT / "kernel/fixtures/building_002_weighted_normals_v1"
    snap = kernel.AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    req = kernel.DecalRequestCodecV1.loads((fixture / "decal_request.json").read_bytes())
    prep = prepare_for_production(snap, req, backend="PYTHON")
    domain = prep.compilation.plan_key.patch_domain_id.value
    expected = build_domain_view(produce_domain(0, domain, prep, "0.25", backend="PYTHON"))
    expected_bytes = encode_view(expected, structure_token(expected))
    projected = []
    original = native.domain_view_bytes

    def from_operand(batch, *args, **kwargs):
        assert native.materialized_buffer_operand(batch) is not None
        projected.append(1)
        return original(batch, *args, **kwargs)

    monkeypatch.setattr(native, "domain_view_bytes", from_operand)
    prep = prepare_for_production(snap, req, backend="NATIVE")
    result = produce_domain(0, domain, prep, "0.25", backend="NATIVE", defer=defer, lean=lean)
    assert result.is_materialized, result.detail
    assert result.__dict__["view_bytes"] == expected_bytes
    assert projected == [1]
    assert "view_bytes" not in result.with_changes(patch_id=1).__dict__
