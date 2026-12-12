"""The contracts package keeps its eager exports without loading them for a leaf import."""

import importlib
import subprocess
import sys

import pytest


@pytest.mark.parametrize("first", ["named", "star", "dir"])
def test_contract_exports_in_fresh_interpreter(first):
    from kernel_test_paths import PACKAGE_ROOT

    subprocess.run([sys.executable, "-B", __file__, str(PACKAGE_ROOT.parent), first], check=True)


def _check(first):
    package = importlib.import_module("cftuv_envelope.contracts")
    from cftuv_envelope.contracts import metric
    from cftuv_envelope.contracts.metric import DEFAULT_DECAL_OFFSET

    assert metric.DEFAULT_DECAL_OFFSET is DEFAULT_DECAL_OFFSET
    assert {name for name in sys.modules if name.startswith(package.__name__ + ".")} == {metric.__name__}

    if first == "named":
        from cftuv_envelope.contracts import AnalysisSnapshotV1, DEFAULT_DECAL_OFFSET_V1

        assert DEFAULT_DECAL_OFFSET_V1 is metric.DEFAULT_DECAL_OFFSET_V1
        assert AnalysisSnapshotV1 is package.analysis.AnalysisSnapshotV1
    if first == "dir":
        assert "CompiledPatchEvaluationPlan" in dir(package)

    namespace = {}
    exec("from cftuv_envelope.contracts import *", namespace)
    namespace.pop("__builtins__")
    expected = {}
    for leaf in (
        "analysis", "coverage", "debug", "envelopes", "events", "geometry_batch",
        "metric", "ownership", "plan", "request", "seeds", "surface", "tessellation",
    ):
        expected[leaf] = importlib.import_module(f"cftuv_envelope.contracts.{leaf}")
        exec(f"from cftuv_envelope.contracts.{leaf} import *", expected)
    expected.pop("__builtins__")
    expected["chain_station"] = importlib.import_module("cftuv_envelope.contracts.chain_station")
    assert namespace.keys() == expected.keys() == {key for key in dir(package) if not key.startswith("_")}
    for name, value in expected.items():
        assert namespace[name] is getattr(package, name) is value, name
    assert not hasattr(package, "missing_contract")


if __name__ == "__main__":
    sys.path.insert(0, sys.argv[1])
    _check(sys.argv[2])
