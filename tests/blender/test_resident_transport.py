"""Exercise the real Blender lifecycle with every worker transport import forbidden."""

from pathlib import Path
import runpy
import sys


class RejectWorkerTransport:
    modules = {
        "cftuv.envelope_" + name for name in (
            "domain_pool", "queue_pool", "pool_pipes", "pool_worker_start", "pool_prewarm", "press_pool",
            "worker_store", "slots_pickle", "cold_reply", "production_stream",
        )
    }

    def find_spec(self, fullname, path=None, target=None):
        if fullname in self.modules:
            raise AssertionError(f"Resident session imported {fullname}")


if __name__ == "__main__":
    blocker = RejectWorkerTransport()
    assert not blocker.modules.intersection(sys.modules)
    sys.meta_path.insert(0, blocker)
    try:
        runpy.run_path(str(Path(__file__).with_name("test_resident_history_blender.py")), run_name="__main__")
        assert not blocker.modules.intersection(sys.modules)
    finally:
        sys.meta_path.remove(blocker)
    print("RESIDENT_TRANSPORT_FREE_OK")
