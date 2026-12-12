"""A native run can import its result types and lift policy without the worker transport."""

import subprocess
import sys
from pathlib import Path


def test_native_run_and_lift_policy_do_not_load_worker_transport():
    subprocess.run([sys.executable, "-B", __file__], check=True)


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[1]
    sys.path[:0] = [str(root), str(root / "kernel" / "src")]
    blocked = {
        "cftuv.envelope_domain_pool", "cftuv.envelope_worker_store", "cftuv.envelope_queue_pool",
        "cftuv.envelope_pool_pipes", "cftuv.envelope_pool_worker_start", "cftuv.envelope_cold_reply",
        "cftuv.envelope_slots_pickle", "cftuv.envelope_production_stream", "cftuv.envelope_byte_check_background",
    }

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
    assert not blocked.intersection(sys.modules)
