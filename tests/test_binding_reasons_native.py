"""EVALUATION_BINDING_REASONS_NATIVE_V1: Rust certifies binding reasons on the resident charts or yields to the reference.

Every fixture pair of the repository (snapshot and request) is prepared twice under NATIVE: with the native check and with it
forced off. The compilation, the cold batch and every refusal must be the same object. The ray verdicts of Rust are compared
with what the SymPy reference answers on the fans of both charts, and a forged reason must still refuse by its own name.
"""

import json
from dataclasses import replace
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "kernel" / "fixtures"


def _native():
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "BINDING_REASONS_SCHEMA", None) not in (1, 2):
        pytest.skip("requires the native binding reasons")
    return kernel


def _lift_native():
    kernel = _native()
    if pytest.importorskip("cftuv_native").BINDING_REASONS_SCHEMA != 2:
        pytest.skip("requires the native strict-lift witness (EVALUATION_SUBTURN_LIFT_NATIVE_V1)")
    return kernel


def _pairs():
    pairs = []
    for snapshot in sorted(FIXTURES.rglob("analysis_snapshot.json")):
        for request in sorted(snapshot.parent.glob("decal_request*.json")):
            pairs.append(pytest.param(snapshot, request, id=str(request.relative_to(FIXTURES))))
    return pairs


def _load(kernel, snapshot, request):
    record = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(snapshot.read_bytes()).record
    return record, kernel.DecalRequestCodecV1.loads(request.read_bytes())


def _prepare(snapshot, request, monkeypatch, native: bool):
    from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
    from cftuv_envelope.codec import GeometryBatchCodecV1
    from cftuv_envelope.reference import binding_reasons_native

    replies = []
    with monkeypatch.context() as patch:
        if native:
            certified = binding_reasons_native.NativeBindingReasons.certified

            def recorded(self, spec, hidden):
                answer = certified(self, spec, hidden)
                replies.append(self.context.evaluation_noise_cache[(binding_reasons_native.CACHE_KEY, spec.envelope_spec_id.value)])
                return answer

            patch.setattr(binding_reasons_native.NativeBindingReasons, "certified", recorded)
        else:
            patch.setattr(binding_reasons_native, "native_binding_reasons", lambda *args: None)
        try:
            prepared, _ = prepare_for_production_recorded(snapshot, request, backend="NATIVE")
        except Exception as exc:  # noqa: BLE001 - the refusal itself is compared
            return ("RAISED", type(exc).__name__, str(getattr(exc, "outcome", "")), str(exc)), replies
        compilation = getattr(prepared, "compilation", None)
        if compilation is None:
            return ("PREPARED", getattr(prepared, "outcome", None), getattr(prepared, "detail", None)), replies
        reply = produce_domain(0, compilation.plan_key.patch_domain_id.value, prepared, "0.25", backend="NATIVE")
        batch = None if reply.batch is None else GeometryBatchCodecV1.dumps(reply.batch)
        return ("PREPARED", getattr(prepared, "outcome", None), compilation, reply.outcome, reply.detail, batch,
                reply.vertex_normals), replies


@pytest.mark.parametrize("snapshot_path, request_path", _pairs())
def test_native_binding_reasons_leave_every_fixture_unchanged(snapshot_path, request_path, monkeypatch):
    kernel = _native()
    snapshot, request = _load(kernel, snapshot_path, request_path)
    expected, _ = _prepare(snapshot, request, monkeypatch, native=False)
    actual, replies = _prepare(snapshot, request, monkeypatch, native=True)
    assert actual == expected
    for reply in replies:
        assert reply["outcome"] in ("CERTIFIED", "DEFER")
        assert (reply["why"] is None) == (reply["outcome"] == "CERTIFIED")


def test_native_binding_reasons_certify_the_canonical_noise_corners(monkeypatch):
    kernel = _native()
    snapshot, request = _load(kernel, FIXTURES / "binding_noise_canonical_v1/building_patch114/analysis_snapshot.json",
                              FIXTURES / "binding_noise_canonical_v1/building_patch114/decal_request_density2.json")
    from cftuv_envelope.reference import angular

    reference_specs = []
    reasons = angular._verify_evaluation_binding_reasons

    def watched(context, source_context, spec, *args):
        reference_specs.append(spec.envelope_spec_id.value)
        return reasons(context, source_context, spec, *args)

    monkeypatch.setattr(angular, "_verify_evaluation_binding_reasons", watched)
    _, replies = _prepare(snapshot, request, monkeypatch, native=True)
    assert any(reply["outcome"] == "CERTIFIED" for reply in replies), replies
    # only a deferred spec re-derives its source fan through the SymPy reference
    assert len(reference_specs) == sum(reply["outcome"] == "DEFER" for reply in replies)


def _bound_context(kernel, monkeypatch, fixture, request_name):
    from cftuv.envelope_production_task import prepare_for_production

    snapshot, request = _load(kernel, FIXTURES / fixture / "analysis_snapshot.json", FIXTURES / fixture / request_name)
    prepared = prepare_for_production(snapshot, request, backend="NATIVE")
    return prepared.context


@pytest.mark.parametrize("fixture, request_name", [
    ("binding_noise_canonical_v1/building_patch114", "decal_request_density4.json"),
    ("binding_noise_canonical_v1/building004_patch0", "decal_request_density2.json"),
    ("building_patch17_crowded_v1", "decal_request_density3.json"),
])
def test_rust_ray_verdicts_are_what_sympy_answers_on_both_charts(fixture, request_name, monkeypatch):
    kernel = _native()
    from cftuv_envelope.domain_preparation import building
    from cftuv_envelope.reference import angular
    from cftuv_envelope.reference.common import GeometryContext
    from cftuv_envelope.reference.compile import _density_ideal_is_subturn_feasible
    from cftuv_envelope.reference.density_binding_values import has_rational_density_support_direction
    from cftuv_envelope.reference.evaluation_binding_noise import _corner_ids

    bound = _bound_context(kernel, monkeypatch, fixture, request_name)
    view = bound.native_support_view
    if view is None or bound.compilation.evaluation_geometry_binding is None:
        pytest.skip("fixture has no resident evaluation binding")
    with building() as builder:
        builder.geometry = view.geometry
        source = GeometryContext.build(replace(bound.compilation, evaluation_geometry_binding=None), bound.frame,
                                       require_evaluation_binding=False)
    owner = view.owner(bound)
    checked = 0
    for spec in (item for item in bound.compilation.envelope_specs if isinstance(item, kernel.AngularEnvelopeSpec)):
        relation, sector = _corner_ids(bound, spec)
        orientation = 1 if sector.turn_orientation is kernel.TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION else -1
        for count in range(1, 4):
            for canonical in (None, Fraction(1, 2), Fraction(2, 3), Fraction(3, 4)):
                facts = {"first": sector.ordered_incident_chain_use_ids[0].value, "last": sector.ordered_incident_chain_use_ids[-1].value,
                         "anchor": relation.source_vertex_id.value, "orientation": orientation, "count": count, "q": 4,
                         "source_authority": False, "source_restoration": False,
                         "bound_canonical": None if canonical is None else [str(canonical.numerator), str(canonical.denominator)],
                         "count_law": None, "reasons": {"kind": "adaptive", "reasons": [None] * count}}
                reply = json.loads(owner.binding_reasons(json.dumps(facts).encode()))
                rays = reply["rays"]
                if "source" not in rays:
                    continue
                kwargs = {} if canonical is None else {"canonical_excess_over_pi": canonical}
                for ctx, name, extra in ((source, "source", {}), (bound, "bound", kwargs)):
                    ideal = angular._corner_fan(ctx, relation, sector, count, **extra)[2]
                    for ordinal, verdict in enumerate(rays[name], start=1):
                        if verdict == "DEFER":
                            continue
                        expected = has_rational_density_support_direction(ctx.metric, ideal[ordinal])
                        assert (verdict == "RATIONAL") == expected, (spec.envelope_spec_id, name, count, canonical, ordinal)
                        checked += 1
                if "source_feasible" in rays:
                    ideal = angular._corner_fan(source, relation, sector, count)[2]
                    assert rays["source_feasible"] == _density_ideal_is_subturn_feasible(source.metric, ideal, 4)
    assert checked


def test_a_forged_reason_still_refuses_by_the_reference_name(monkeypatch):
    kernel = _native()
    from cftuv_envelope.contracts.envelopes import AdaptiveMinimalRationalFanAuthorityV2, DirectionBindingReasonV1
    from cftuv_envelope.domain_preparation import building
    from cftuv_envelope.reference import angular, binding_reasons_native
    from cftuv_envelope.reference.common import GeometryContext, ReferenceGeometryError

    bound = _bound_context(kernel, monkeypatch, "building_patch17_crowded_v1", "decal_request_density2.json")
    if bound.native_support_view is None:
        pytest.skip("fixture has no resident evaluation binding")
    specs = list(bound.compilation.envelope_specs)
    index = next((i for i, item in enumerate(specs)
                  if type(getattr(item, "direction_fan_authority", None)) is AdaptiveMinimalRationalFanAuthorityV2), None)
    if index is None:
        pytest.skip("fixture has no adaptive minimal fan")
    authority = specs[index].direction_fan_authority
    flipped = tuple(DirectionBindingReasonV1.SOURCE_DIRECTION_IRRATIONAL if reason is None else None
                    for reason in authority.binding_reasons)
    specs[index] = replace(specs[index], direction_fan_authority=replace(authority, binding_reasons=flipped))
    forged = replace(bound.compilation, envelope_specs=tuple(specs))

    replies = []

    def outcome(native):
        with monkeypatch.context() as patch:
            if not native:
                patch.setattr(binding_reasons_native, "native_binding_reasons", lambda *args: None)
            else:
                certified = binding_reasons_native.NativeBindingReasons.certified

                def recorded(self, spec, hidden):
                    answer = certified(self, spec, hidden)
                    replies.append(self.context.evaluation_noise_cache[(binding_reasons_native.CACHE_KEY, spec.envelope_spec_id.value)])
                    return answer

                patch.setattr(binding_reasons_native.NativeBindingReasons, "certified", recorded)
            with building() as builder:
                builder.geometry = bound.native_support_view.geometry
                with pytest.raises(ReferenceGeometryError) as refusal:
                    context = GeometryContext.build(forged, bound.frame, require_certified_bound_supports=False)
                    angular.verify_evaluation_direction_binding_reasons(context)
        return refusal.value.outcome, str(refusal.value)

    assert outcome(True) == outcome(False)
    # the forged spec reached Rust and was yielded by name, not certified
    assert any(reply["why"] == "REASON_FALSE" for reply in replies), replies


def _field_density4(kernel):
    """`building_002_full_selection_v1` at Density 4 (`q = 6`): two strict lifts and two canonical-limit lifts
    (`kernel/tests/test_adaptive_density_fan_authority.py`, `test_the_conveyor_emits_the_spec_count_per_fan_under_the_canonical_law`)."""

    from cftuv_envelope.contracts.request import AngularProfileSelectionPolicyId, MaxSubturnParameterId, MaxSubturnValueId
    from cftuv_envelope.numeric import ExactAngleSymbol, ExactAngleV1

    field = FIXTURES / "building_002_full_selection_v1"
    snapshot, request = _load(kernel, field / "analysis_snapshot.json", field / "decal_request.json")
    return snapshot, replace(
        request,
        angular_profile_selection_policy_id=AngularProfileSelectionPolicyId.HUBER_EMANATED_COUNT_DENSITY_A_V1,
        max_subturn_parameter_id=MaxSubturnParameterId.LINEAR_REFLEX_DENSITY_A_V1,
        max_subturn_value_id=MaxSubturnValueId.LINEAR_REFLEX_DENSITY_4_V1,
        max_subturn_exact_value=ExactAngleV1(ExactAngleSymbol.PI_OVER_6),
    )


def _strict(kernel, spec) -> bool:
    lift = getattr(spec, "evaluation_subturn_count_lift", None)
    return lift is not None and lift.lift_law is kernel.EvaluationGeometrySubturnCountLiftLawV1.EVALUATION_GEOMETRY_SUBTURN_COUNT_LIFTED_V1


def test_strict_lifts_are_certified_on_the_bound_turn_and_change_nothing(monkeypatch):
    """EVALUATION_SUBTURN_LIFT_NATIVE_V1: a strict lift is no longer a fallback; the preparation is the reference's object."""

    kernel = _lift_native()
    snapshot, request = _field_density4(kernel)
    expected, _ = _prepare(snapshot, request, monkeypatch, native=False)
    actual, replies = _prepare(snapshot, request, monkeypatch, native=True)
    assert actual == expected
    lifted = [reply for reply in replies if reply["rays"].get("lift") == "WITNESS_HOLDS"]
    assert len(lifted) == 2 and all(reply["outcome"] == "CERTIFIED" for reply in lifted), replies


def test_a_forged_lift_witness_still_refuses_by_the_reference_name(monkeypatch):
    """A strict lift whose record cites another turn passes the record checks (its counts stay feasible and minimal), reaches Rust,
    is yielded by name and is refused by the reference exactly as without the native check."""

    kernel = _lift_native()
    from fractions import Fraction

    from cftuv.envelope_production_task import prepare_for_production
    from cftuv_envelope.domain_preparation import building
    from cftuv_envelope.numeric import ExactRatioV1
    from cftuv_envelope.reference import angular, binding_reasons_native
    from cftuv_envelope.reference.common import GeometryContext, ReferenceGeometryError

    snapshot, request = _field_density4(kernel)
    bound = prepare_for_production(snapshot, request, backend="NATIVE").context
    if bound.native_support_view is None or bound.compilation.evaluation_geometry_binding is None:
        pytest.skip("fixture has no resident evaluation binding")
    specs = list(bound.compilation.envelope_specs)
    index = next(i for i, item in enumerate(specs) if _strict(kernel, item))
    lift = specs[index].evaluation_subturn_count_lift
    witness = lift.evaluation_turn_cosine_squared
    moved = Fraction(witness.numerator, witness.denominator) + Fraction(1, 10**12)
    forged_lift = replace(lift, evaluation_turn_cosine_squared=ExactRatioV1(moved.numerator, moved.denominator))
    for count in (lift.effective_hidden_edge_count, lift.source_hidden_edge_count, lift.minimality_predecessor_hidden_edge_count):
        assert angular._lift_count_is_feasible(forged_lift, count) == angular._lift_count_is_feasible(lift, count)
    specs[index] = replace(specs[index], evaluation_subturn_count_lift=forged_lift)
    forged = replace(bound.compilation, envelope_specs=tuple(specs))

    replies = []

    def outcome(native):
        with monkeypatch.context() as patch:
            if not native:
                patch.setattr(binding_reasons_native, "native_binding_reasons", lambda *args: None)
            else:
                certified = binding_reasons_native.NativeBindingReasons.certified

                def recorded(self, spec, hidden):
                    answer = certified(self, spec, hidden)
                    replies.append(self.context.evaluation_noise_cache[(binding_reasons_native.CACHE_KEY, spec.envelope_spec_id.value)])
                    return answer

                patch.setattr(binding_reasons_native.NativeBindingReasons, "certified", recorded)
            with building() as builder:
                builder.geometry = bound.native_support_view.geometry
                with pytest.raises(ReferenceGeometryError) as refusal:
                    context = GeometryContext.build(forged, bound.frame, require_certified_bound_supports=False)
                    angular.verify_evaluation_direction_binding_reasons(context)
        return refusal.value.outcome, str(refusal.value)

    assert outcome(True) == outcome(False)
    assert "exact turn witness is false" in outcome(False)[1]
    assert any(reply["why"] == "LIFT_TURN_WITNESS_FALSE" for reply in replies), replies


def test_the_mirrored_lift_functions_did_not_move():
    """EVALUATION_SUBTURN_LIFT_NATIVE_V1 copies the record checks of `cost.BINDING_LIFT_FUNCTIONS` and reads their turn witness in Rust; when
    the reference moved, a lifted spec is not sent and the reference decides it (`binding_lift_oracle_unchanged`)."""

    _native()
    cost = pytest.importorskip("cftuv_native").cost
    parsed = {}
    moved = [f"{module}:{name}" for module, name, wanted in cost.BINDING_LIFT_FUNCTIONS if cost.oracle_digest(module, name, parsed) != wanted]
    assert not moved, f"compare `binding_reasons_native._strict_lift` and `reasons.rs` with the moved reference and renew `BINDING_LIFT_FUNCTIONS`: {moved}"


#: LIFT_WITNESS_GRAPH_V1: what the Rust turn witness replaces of `_verify_evaluation_subturn_count_lift`, which that function's own digest
#: names only (an import inside its body, a function or a class read by name).
LIFT_GRAPH = (
    ("reference.adaptive_density_fan", "_covectors"),
    ("reference.adaptive_density_fan", "_dual_dot"),
    ("reference.density_sign", "_density_exact_sign"),
    ("reference.planar_types", "exact_quadratic_value"),
    ("_density_policy", "density_interval_enclosure"),
    ("reference.metric", "ExactPlanarMetric.density_expressions"),
    ("numeric", "ExactRatioV1"),
)


def _live(module: str, qualified: str):
    import importlib

    value = importlib.import_module("cftuv_envelope." + module)
    for part in qualified.split("."):
        value = getattr(value, part)
    return value


def test_the_lift_digests_are_the_mirrored_digests_of_what_rust_replaces():
    """Every definition of `BINDING_LIFT_FUNCTIONS` is held by `pin.mirrored_digest` of it; `_dual_dot`, which the reference imports from
    `adaptive_density_fan` and that module imports from `density_projective`, by that import and the mirrored digest of what it names
    (IMPORTED_ORACLE_V1)."""

    _native()
    native = pytest.importorskip("cftuv_native")
    cost, pin = native.cost, native.pin
    listed = {(module, name): wanted for module, name, wanted in cost.BINDING_LIFT_FUNCTIONS}
    assert set(LIFT_GRAPH) <= set(listed)
    for (module, name), wanted in listed.items():
        value = _live(module, name)
        defined = value.__module__ == "cftuv_envelope." + module
        assert cost.oracle_digest(value.__module__.removeprefix("cftuv_envelope."), value.__qualname__) == pin.mirrored_digest(value), name
        if defined:
            assert wanted == pin.mirrored_digest(value), name
        else:
            assert (module, name) == ("reference.adaptive_density_fan", "_dual_dot")
            assert value.__module__ == "cftuv_envelope.reference.density_projective"
            assert wanted == cost._imported_digest(module, name, {}) != pin.mirrored_digest(value)


def _edited_source(module: str, qualified: str):
    """The module and its source with one statement added at the end of the body of `qualified` (an edit of the file)."""

    import ast
    import importlib
    import inspect

    live = importlib.import_module("cftuv_envelope." + module)
    source = inspect.getsource(live).replace("\r\n", "\n")
    body, node = ast.parse(source).body, None
    for part in qualified.split("."):
        node = [item for item in body if isinstance(item, (ast.FunctionDef, ast.ClassDef)) and item.name == part][-1]
        body = node.body
    lines = source.splitlines(keepends=True)
    lines.insert(node.end_lineno, " " * node.body[-1].col_offset + "_edited = None\n")
    return live, "".join(lines)


def _lift_oracle(cost, monkeypatch) -> bool:
    monkeypatch.setattr(cost, "_BINDING_LIFT_ORACLE", [])
    return cost.binding_lift_oracle_unchanged()


def _read_as(monkeypatch, pin, live, source) -> None:
    import inspect

    getsource = inspect.getsource
    monkeypatch.setattr(pin, "_READ_TREES", {})
    monkeypatch.setattr(inspect, "getsource", lambda value, *a, **k: source if value is live else getsource(value, *a, **k))


@pytest.mark.parametrize("module, qualified", [*LIFT_GRAPH[:1], ("reference.density_projective", "_dual_dot"), *LIFT_GRAPH[2:]])
def test_an_edited_lift_dependency_withholds_the_lifts(module, qualified, monkeypatch):
    """An edit of any definition the Rust witness replaces (`_dual_dot` where it is defined) moves `binding_lift_oracle_unchanged`: lifted
    specs are then not sent and the reference decides them."""

    _native()
    native = pytest.importorskip("cftuv_native")
    cost, pin = native.cost, native.pin
    if not cost.reference_packages_pinned():
        pytest.skip("SymPy and mpmath are not the versions the mirrors were compared with")
    assert _lift_oracle(cost, monkeypatch)
    live, edited = _edited_source(module, qualified)
    _read_as(monkeypatch, pin, live, edited)
    assert not _lift_oracle(cost, monkeypatch)


def test_a_repointed_or_rebound_dual_dot_withholds_the_lifts(monkeypatch):
    """`_dual_dot` is read through `adaptive_density_fan`: importing it there from another module, or rebinding the name in the live
    module, moves the lift oracle; a wrapper that keeps the function (`functools.wraps`) does not, and neither does a tool's wrapper
    around a definition (MIRRORED_READS_V1: the corpus tools count calls that way)."""

    import functools

    _native()
    native = pytest.importorskip("cftuv_native")
    cost, pin = native.cost, native.pin
    if not cost.reference_packages_pinned():
        pytest.skip("SymPy and mpmath are not the versions the mirrors were compared with")
    from cftuv_envelope.reference import adaptive_density_fan, density_projective

    assert _lift_oracle(cost, monkeypatch)
    with monkeypatch.context() as patch:
        import inspect

        source = inspect.getsource(adaptive_density_fan).replace("\r\n", "\n")
        assert source.count("    _dual_dot,\n") == 1
        source = source.replace("    _dual_dot,\n", "") + "\nfrom .direction_binding import _dual_dot\n"
        _read_as(patch, pin, adaptive_density_fan, source)
        assert not _lift_oracle(cost, patch)
    with monkeypatch.context() as patch:
        patch.setattr(adaptive_density_fan, "_dual_dot", lambda metric, left, right: 0)
        assert not _lift_oracle(cost, patch)
    with monkeypatch.context() as patch:
        dual_dot = density_projective._dual_dot
        patch.setattr(adaptive_density_fan, "_dual_dot", functools.wraps(dual_dot)(lambda *args: dual_dot(*args)))
        assert _lift_oracle(cost, patch)
    with monkeypatch.context() as patch:
        covectors = adaptive_density_fan._covectors
        patch.setattr(adaptive_density_fan, "_covectors", lambda *args, **kwargs: covectors(*args, **kwargs))
        assert _lift_oracle(cost, patch)
    assert _lift_oracle(cost, monkeypatch)
