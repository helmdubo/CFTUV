"""DENSITY_BINDINGS_NATIVE_V1: Rust answers the Density binding check of a resident principal fan, or yields to the reference.

`angular._angular_support_data_uncached` asks the resident fan whether `verify_huber_density_direction_bindings` passes before it
runs the SymPy re-derivation. Every fan of the fixture charts is asked for both turns and every `q`: a fan Rust certifies is one the
frozen reference passes, and the preparation with the native check is the preparation with the reference alone. A fan Rust cannot
prove (another chart, a supplied certificate, a moved oracle, a wrong cardinality) is deferred by name.
"""

from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "kernel" / "fixtures"
PREPARED = ("outcome", "detail", "lattice", "law_names", "counters", "regions", "compilation")
#: the fixtures whose preparation reads the Density binding check on resident fans: one hidden ray (`q = 4`, exact ties at
#: `pi / 4`) and fans without hidden rays (`q = 2`)
DIFFERENTIAL = [
    ("density4_exact_limit_v1/building_patch20", "decal_request_density2.json"),
    ("density4_exact_limit_v1/building_patch3", "decal_request_density2.json"),
    ("density4_exact_limit_v1/mesh2_patch2", "decal_request_density2.json"),
    ("building_patch89_fold_miter_v1", "decal_request_density2.json"),
    ("sagging_wall_convex_partition_v1", "decal_request.json"),
    ("wall_noise_top_join_density4_v1/wall_noise_top_patch1", "decal_request.json"),
]


def _native():
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "DENSITY_BINDINGS_SCHEMA", None) != 1:
        pytest.skip("requires the native Density binding check")
    return kernel


def _load(kernel, fixture, request_name):
    snapshot = FIXTURES / fixture / "analysis_snapshot.json"
    record = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(snapshot.read_bytes()).record
    return record, kernel.DecalRequestCodecV1.loads((FIXTURES / fixture / request_name).read_bytes())


def _bound_context(kernel, fixture, request_name):
    from cftuv.envelope_production_task import prepare_for_production

    snapshot, request = _load(kernel, fixture, request_name)
    context = prepare_for_production(snapshot, request, backend="NATIVE").context
    if context is None or context.native_support_view is None or not context._density_bounded():
        pytest.skip("fixture has no resident Density chart")
    return context


def _reference_passes(metric, fan, orientation, certificates, q):
    from cftuv_envelope.reference.direction_binding import verify_huber_density_direction_bindings

    try:
        verify_huber_density_direction_bindings(metric, fan, orientation, certificates, q)
    except Exception:  # noqa: BLE001 - every refusal of the reference is a failed check here
        return False
    return True


@pytest.mark.parametrize("fixture, request_name", DIFFERENTIAL)
def test_a_certified_fan_is_one_the_reference_passes(fixture, request_name):
    kernel = _native()
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.reference import density_binding_native

    context = _bound_context(kernel, fixture, request_name)
    metric = context.metric
    fans = [fan for fan in context.native_support_view.geometry.angular_fans.values() if fan.handle is not None]
    if not fans:
        pytest.skip("requires the resident fan handle")
    certified = refused = 0
    for fan in fans:
        certificates = (None,) * (len(fan) - 2)
        for orientation in (TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION, TurnOrientation.CW_IN_OWNER_PATCH_ORIENTATION):
            for q in range(2, 7):
                native = density_binding_native.density_bindings_certified(metric, fan, orientation, certificates, q)
                passes = _reference_passes(metric, fan, orientation, certificates, q)
                assert passes or not native, (fan.reply, orientation, q)
                certified += native
                refused += not passes
    assert certified, "no fan of this fixture was certified"
    assert refused, "no fan of this fixture was refused by the reference"


def _prepare(kernel, fixture, request_name, monkeypatch, native: bool):
    from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
    from cftuv_envelope.codec import GeometryBatchCodecV1
    from cftuv_envelope.reference import density_binding_native

    snapshot, request = _load(kernel, fixture, request_name)
    before = density_binding_native.OUTCOMES["CERTIFIED"]
    with monkeypatch.context() as patch:
        if not native:
            patch.setattr(density_binding_native, "density_bindings_certified", lambda *args: False)
        try:
            prepared, _ = prepare_for_production_recorded(snapshot, request, backend="NATIVE")
        except Exception as exc:  # noqa: BLE001 - the refusal itself is compared
            return ("RAISED", type(exc).__name__, str(getattr(exc, "outcome", "")), str(exc)), 0
        certified = density_binding_native.OUTCOMES["CERTIFIED"] - before
        fields = tuple(getattr(prepared, name) for name in PREPARED)
        if prepared.compilation is None:
            return ("PREPARED", fields), certified
        reply = produce_domain(0, prepared.compilation.plan_key.patch_domain_id.value, prepared, "0.25", backend="NATIVE")
        batch = None if reply.batch is None else GeometryBatchCodecV1.dumps(reply.batch)
        return ("PREPARED", fields, reply.outcome, reply.detail, batch, reply.vertex_normals), certified


@pytest.mark.parametrize("fixture, request_name", DIFFERENTIAL)
def test_the_native_check_leaves_the_preparation_unchanged(fixture, request_name, monkeypatch):
    kernel = _native()
    actual, certified = _prepare(kernel, fixture, request_name, monkeypatch, native=True)
    if not certified:
        pytest.skip("no Density binding of this fixture is checked on a resident fan")
    expected, _ = _prepare(kernel, fixture, request_name, monkeypatch, native=False)
    assert actual == expected


def test_a_fan_rust_cannot_prove_is_deferred_by_name(monkeypatch):
    kernel = _native()
    cftuv_native = pytest.importorskip("cftuv_native")
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.reference import density_binding_native
    from cftuv_envelope.reference.density_binding_native import OUTCOMES, _wire, density_bindings_certified

    context = _bound_context(kernel, "density4_exact_limit_v1/building_patch20", "decal_request_density2.json")
    metric = context.metric
    turns = (TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION, TurnOrientation.CW_IN_OWNER_PATCH_ORIENTATION)
    fan, turn, q = next(
        (fan, turn, q)
        for fan in context.native_support_view.geometry.angular_fans.values()
        for turn in turns
        for q in range(2, 7)
        if fan.handle is not None and len(fan) > 2 and density_bindings_certified(metric, fan, turn, (None,) * (len(fan) - 2), q)
    )
    hidden, handle = len(fan) - 2, fan.handle
    gram, inverse, owner = _wire(metric.gram), _wire(metric.inverse_gram), metric.owner_orientation_sign
    e = 1 if turn is turns[0] else -1
    assert handle.density_bindings(gram, inverse, owner, e, q, hidden) is None
    assert handle.density_bindings(gram, inverse, owner, -e, q, hidden) == "CANONICAL_FAN_INVALID"
    assert handle.density_bindings(gram, inverse, owner, e, q, hidden + 1) == "CARDINALITY_MISMATCH"
    assert handle.density_bindings(gram, inverse, -owner, e, q, hidden) == "OWNER_ORIENTATION_MISMATCH"
    assert handle.density_bindings(gram, [(str(2 * int(n)), d) for n, d in inverse], owner, e, q, hidden) == "INVERSE_GRAM_MISMATCH"
    assert handle.density_bindings([(str(2 * int(n)), d) for n, d in gram], inverse, owner, e, q, hidden) == "GRAM_MISMATCH"
    assert handle.density_bindings(gram[:3], inverse, owner, e, q, hidden) == "INVALID_OPERANDS"
    assert handle.density_bindings(gram, inverse, owner, e, 7, hidden) == "UNSUPPORTED_DECLARATION"
    # the glue: a supplied certificate and a moved oracle are the reference's
    before = OUTCOMES.copy()
    assert not density_bindings_certified(metric, fan, turn, (object(),) * hidden, q)
    assert OUTCOMES["SUPPLIED_CERTIFICATE"] == before["SUPPLIED_CERTIFICATE"] + 1
    monkeypatch.setattr(cftuv_native.cost, "_DENSITY_BINDINGS_ORACLE", [False])
    assert not density_bindings_certified(metric, fan, turn, (None,) * hidden, q)
    assert OUTCOMES["ORACLE_MOVED"] == before["ORACLE_MOVED"] + 1
    assert not density_binding_native.density_bindings_certified(metric, tuple(fan), turn, (None,) * hidden, q)


def test_the_mirrored_reference_functions_did_not_move():
    """DENSITY_BINDINGS_NATIVE_V1 mirrors the functions of `cost.DENSITY_BINDINGS_FUNCTIONS` (read once per process); when they moved the fan
    defers `ORACLE_MOVED` and the reference checks it."""

    _native()
    cost = pytest.importorskip("cftuv_native").cost

    parsed = {}
    moved = [f"{module}:{name}" for module, name, wanted in cost.DENSITY_BINDINGS_FUNCTIONS if cost.oracle_digest(module, name, parsed) != wanted]
    assert not moved, f"compare `bindings.rs` with the moved reference and renew `DENSITY_BINDINGS_FUNCTIONS`: {moved}"
