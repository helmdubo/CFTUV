"""PREPARATION_PICKLES_AS_VALUES_V1: a queue preparation built under the native domain topology crosses a process boundary as values.

With the wheel, `prepare_conveyor` (the debug QUEUE button, its worker tasks and the alpha slider) leaves handles of THIS process in the
preparation: the support view of a resident chart (`SupportView`, its `OwnedGeometry`), the PatchDomain on its Rust owner
(`NativePatchDomain`) and the lazily bound normals of a Density fan (`ResidentNormals`, closures). On main they made every such preparation
unpicklable: every worker reply of the debug button was an error after the work was done (`ENVELOPE_DOMAIN_POOL_TASK_FALLBACK`, the domain
computed again in the parent), and every later press of Build Decal Mesh on the same session could ship none of them
(`preparation cannot be shipped`, the whole press sequential). Measured in headless Blender 4.5 on `cover.008`: 1043 of 1051 domains.

Held here, on the wheel only (strict CI fails instead of skipping): (1) the handles are there before the pickle (the test has teeth);
(2) the pickle of the pool (`envelope_slots_pickle.dumps`) and plain `pickle` both pass, and what they load holds no handle of the wheel;
(3) the loaded preparation answers what the original answers: the same coverage, and on an exact domain the same geometry batch bytes.
"""

from __future__ import annotations

import pickle
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
KERNEL_SRC = ROOT / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

import native_gate  # noqa: E402

cftuv_native = pytest.importorskip("cftuv_native")
native_gate.skip_unless_available(cftuv_native, "domain_topology")

import cftuv_envelope as kernel  # noqa: E402
from cftuv.envelope_queue_export import cover_prepared, run_queue_domain  # noqa: E402
from cftuv.envelope_slots_pickle import dumps as slots_dumps  # noqa: E402

FIXTURES = ROOT / "kernel" / "fixtures"
HANDLES = ("SupportView", "NativePatchDomain", "ResidentNormals")
CASES = [
    pytest.param("building_patch17_crowded_v1", "decal_request_density3.json", id="density-fan"),
    pytest.param("building_patch10_density4_v1", "decal_request.json", id="density4"),
    pytest.param("mesh2_patch0_cut_fans_v1", "decal_request.json", id="cut-fans"),
]


def _handles(value, seen=None, found=None, depth=0) -> set:
    """Names of the process-local objects reachable from `value`: the three kernel wrappers and any object of the wheel's module."""

    seen = set() if seen is None else seen
    found = set() if found is None else found
    if id(value) in seen or depth > 80 or isinstance(value, (str, bytes, int, float, bool, type(None))):
        return found
    seen.add(id(value))
    kind = type(value)
    if kind.__name__ in HANDLES or kind.__module__.startswith("cftuv_native"):
        found.add(kind.__name__)
    if isinstance(value, dict):
        items = [*value.keys(), *value.values()]
    elif isinstance(value, (list, tuple, set, frozenset)):
        items = list(value)
    else:
        items = [getattr(value, name) for cls in kind.__mro__ for name in getattr(cls, "__slots__", ()) if hasattr(value, name)]
        items += list(getattr(value, "__dict__", {}).values())
    for item in items:
        _handles(item, seen, found, depth + 1)
    return found


def _prepared(fixture, request_name):
    snapshot = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt((FIXTURES / fixture / "analysis_snapshot.json").read_bytes()).record
    request = kernel.DecalRequestCodecV1.loads((FIXTURES / fixture / request_name).read_bytes())
    domain_id = next(iter(snapshot.patch_domains)).patch_domain_id.value
    prepared, _domain = run_queue_domain(0, domain_id, snapshot, request, "0.25", backend="NATIVE")
    return domain_id, prepared


def _answer(domain_id, prepared):
    domain = cover_prepared(0, domain_id, prepared, "0.25")
    return (domain.preparation_outcome, domain.coverage_outcome, domain.detail, domain.law_names, domain.regions, domain.faces, domain.segments)


@pytest.mark.parametrize("fixture, request_name", CASES)
def test_a_native_queue_preparation_pickles_as_values_and_answers_the_same(fixture, request_name):
    domain_id, prepared = _prepared(fixture, request_name)
    before = _handles(prepared)
    assert {"SupportView", "OwnedGeometry"} <= before, before

    for loaded in (pickle.loads(slots_dumps(prepared)), pickle.loads(pickle.dumps(prepared, protocol=5))):
        assert not _handles(loaded)
        assert _answer(domain_id, loaded) == _answer(domain_id, prepared)


def test_a_density_fan_with_bound_normals_is_among_the_cases():
    """The closures of `ResidentNormals` were the second cause (88 of the 1043 domains of `cover.008`): one case must carry them."""

    found = set()
    for case in CASES:
        found |= _handles(_prepared(*case.values)[1])
    assert "ResidentNormals" in found, found


def test_an_exact_domain_materializes_the_same_batch_from_the_loaded_preparation():
    from cftuv.envelope_production_task import produce_domain
    from cftuv_envelope.codec import GeometryBatchCodecV1

    domain_id, prepared = _prepared("building_patch17_crowded_v1", "decal_request_density3.json")
    loaded = pickle.loads(slots_dumps(prepared))
    original = produce_domain(0, domain_id, prepared, "0.25", backend="NATIVE")
    copy = produce_domain(0, domain_id, loaded, "0.25", backend="NATIVE")
    assert original.batch is not None
    assert (copy.outcome, copy.detail, GeometryBatchCodecV1.dumps(copy.batch)) == (original.outcome, original.detail, GeometryBatchCodecV1.dumps(original.batch))
