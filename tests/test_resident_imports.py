"""A native run can build directly from mesh rows without the reference conveyor or worker transport."""

import os
import subprocess
import sys
from pathlib import Path

import pytest


@pytest.mark.parametrize("pins", ["auto", "exact"])
def test_native_run_and_lift_policy_do_not_load_worker_transport(pins):
    env = dict(os.environ, CFTUV_NATIVE_PINS=pins)
    subprocess.run([sys.executable, "-B", __file__], env=env, check=True)


@pytest.mark.parametrize("options", [("NATIVE",) * 4, ("PYTHON",) * 4, ("NATIVE", "PYTHON", None, "PYTHON")])
def test_preparation_identity_preserves_replay_and_request_bytes(options):
    from cftuv.envelope_content_key import code_identity, preparation_identity
    from cftuv.envelope_kernel_backend import stage_orders
    from cftuv.envelope_native_preparation import _identity
    from cftuv_envelope.backend import stage_identity

    master, skeleton, embedding, density = options
    stages = stage_orders(master, skeleton, embedding, density_backend=density)
    expected = (code_identity(), stage_identity(master), stages.as_arguments(), tuple(stages.as_keywords().items()))
    assert preparation_identity is _identity
    assert preparation_identity(options) == expected
    assert repr(preparation_identity(options)) == repr(expected)


def _native_button(blocked):
    import conftest  # noqa: F401 - Blender stubs for this fresh interpreter
    from types import SimpleNamespace

    from test_analysis_source_buffers import _source
    from cftuv import envelope_resident as resident
    from cftuv.envelope_content_key import preparation_identity
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController

    if not resident.direct("NATIVE"):
        preparation_identity(("NATIVE",) * 4)
        return
    if os.environ["CFTUV_NATIVE_PINS"] == "exact":
        # Exact per-function pin checks inspect the reference conveyor.
        preparation_identity(("NATIVE",) * 4)
        blocked.remove("cftuv_envelope.wavefront.conveyor")
    settings = SimpleNamespace(
        envelope_debug_alpha=0.25, envelope_debug_fan_density="1", envelope_debug_max_stretch=20,
        envelope_debug_dissolve_uv_tolerance=0.390625,
    )
    _, run = resident.from_mesh(
        EnvelopeDebugSessionController(), _source("OBJECT", []), [1], settings, SimpleNamespace(offset=0.02),
    )
    try:
        pin = resident.tick._module().pin
        assert pin.certified() == (os.environ["CFTUV_NATIVE_PINS"] == "auto"), pin.reference_status()
        assert run.resident.seed.count == 2
        assert run.resident.answer[1]["failure_count"] == 0
    finally:
        run.resident.seed.engine.release()


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    sys.path[:0] = [str(root), str(root / "kernel" / "src"), str(root / "tests")]
    blocked = {
        "cftuv.envelope_domain_pool", "cftuv.envelope_worker_store", "cftuv.envelope_queue_pool",
        "cftuv.envelope_pool_pipes", "cftuv.envelope_pool_worker_start", "cftuv.envelope_cold_reply",
        "cftuv.envelope_slots_pickle", "cftuv.envelope_production_stream", "cftuv.envelope_byte_check_background",
        "cftuv.envelope_native_preparation", "cftuv_envelope.wavefront.conveyor",
    }

    if os.environ["CFTUV_NATIVE_PINS"] == "auto":
        # The native button checks the offset in contracts.metric only.
        blocked.update({
            "cftuv_envelope.contracts.analysis", "cftuv_envelope.contracts.geometry_batch",
            "cftuv_envelope.contracts.plan", "cftuv_envelope.contracts.envelopes",
        })

    class RejectTransport:
        def find_spec(self, fullname, path=None, target=None):
            if fullname in blocked:
                raise AssertionError(fullname)

    sys.meta_path.insert(0, RejectTransport())
    from cftuv.envelope_tick_domain import lift_law
    from cftuv.surface_ir import HOST_NEAR_PLANAR_LIFT_POLICY

    assert lift_law() == HOST_NEAR_PLANAR_LIFT_POLICY.value
    from cftuv import envelope_production_export as export
    from cftuv import envelope_production_result as result
    from cftuv import envelope_production_task as task

    assert export.ProductionDomainResultV1 is result.ProductionDomainResultV1
    assert export.ProductionInputV1 is result.ProductionInputV1
    assert export.solve_production_task is task.solve_production_task
    assert export.ProductionRunV1((), "revision", True, None, 0.0).results == ()
    _native_button(blocked)
    assert not blocked.intersection(sys.modules)
