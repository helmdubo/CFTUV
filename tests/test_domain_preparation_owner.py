"""Production replay carries host facts; each worker evaluates its own native state."""

import pickle
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]


def test_domain_owner_survives_transport_via_inputs_and_preserves_exact_widths(monkeypatch):
    pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "DOMAIN_PREPARATION_SCHEMA", None) != 1:
        pytest.skip("requires the domain preparation extension")
    from cftuv.envelope_native_preparation import NativeProductionPreparationV1, restore_preparation
    from cftuv.envelope_production_task import prepare_for_production, produce_domain
    from cftuv.envelope_slots_pickle import dumps
    from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1, GeometryBatchCodecV1
    from cftuv_envelope.materialize import step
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
    local = prepare_for_production(snapshot, request)
    assert isinstance(local, NativeProductionPreparationV1)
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
