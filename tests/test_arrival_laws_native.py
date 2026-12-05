"""ARRIVAL_LAWS_NATIVE_V1: Rust reads the arrival laws on the resident supports or yields to the reference.

Every fixture pair of the repository whose chart is resident is prepared twice under NATIVE: with the native reading, and
with the frozen reference exactly as it ran before (native reading off, resident fans and support segments projected into
SymPy at once). The preparation, the cold batch and every refusal must be the same. The records Rust reads are compared one by
one with what SymPy reads on the same segments and fans, and a fan Rust cannot prove is deferred by name. The turn witness of
a resident fan (TURN_WITNESS_NATIVE_V1) is the one SymPy derives from its two boundary rays.
"""

import json
import pickle
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
FIXTURES = ROOT / "kernel" / "fixtures"
PREPARED = ("outcome", "detail", "lattice", "law_names", "counters", "regions", "compilation")
DIFFERENTIAL = [
    ("building_patch17_crowded_v1", "decal_request_density2.json"),
    ("building_patch17_crowded_v1", "decal_request_density4.json"),
    ("building_patch10_density4_v1", "decal_request.json"),
    ("mesh2_patch0_cut_fans_v1", "decal_request.json"),
    ("density4_exact_limit_v1/building_patch20", "decal_request_density4.json"),
    ("binding_noise_canonical_v1/building_patch114", "decal_request_density3.json"),
]


def _native():
    kernel = pytest.importorskip("cftuv_envelope")
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "ARRIVAL_LAWS_SCHEMA", None) != 1:
        pytest.skip("requires the native arrival laws")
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


def _as_before(patch):
    """The reference path as it ran before the slice: no native reading, every resident fan and segment projected at once."""

    from cftuv_envelope.reference import angular_fan_native, support_directions_native
    from cftuv_envelope.wavefront import conveyor

    patch.setattr(conveyor, "resident_strip_laws", lambda *args: None)
    patch.setattr(conveyor, "resident_fan_supports", lambda *args: None)
    owned, project = angular_fan_native.owned_fan, support_directions_native._project

    def eager_fan(*args):
        answer = owned(*args)
        return answer if answer is None else (*answer[:2], answer[2].rays())

    def eager_segment(*args):
        segment = project(*args)
        segment.tangent, segment.owner_normal  # noqa: B018 - projected at once, as before
        return segment

    patch.setattr(angular_fan_native, "owned_fan", eager_fan)
    patch.setattr(support_directions_native, "_project", eager_segment)


def _recording(patch, answered):
    from cftuv_envelope.wavefront import conveyor

    for name in ("resident_strip_laws", "resident_fan_supports"):
        read = getattr(conveyor, name)

        def recorded(*args, read=read, name=name):
            answer = read(*args)
            answered.append((name, answer is not None))
            return answer

        patch.setattr(conveyor, name, recorded)


def _prepare(snapshot, request, monkeypatch, native: bool):
    from cftuv.envelope_production_task import prepare_for_production_recorded, produce_domain
    from cftuv_envelope.codec import GeometryBatchCodecV1

    answered = []
    with monkeypatch.context() as patch:
        if native:
            _recording(patch, answered)
        else:
            _as_before(patch)
        try:
            prepared, _ = prepare_for_production_recorded(snapshot, request, backend="NATIVE")
        except Exception as exc:  # noqa: BLE001 - the refusal itself is compared
            return ("RAISED", type(exc).__name__, str(getattr(exc, "outcome", "")), str(exc)), answered
        fields = tuple(getattr(prepared, name) for name in PREPARED)
        if prepared.compilation is None:
            return ("PREPARED", fields), answered
        reply = produce_domain(0, prepared.compilation.plan_key.patch_domain_id.value, prepared, "0.25", backend="NATIVE")
        batch = None if reply.batch is None else GeometryBatchCodecV1.dumps(reply.batch)
        return ("PREPARED", fields, reply.outcome, reply.detail, batch, reply.vertex_normals), answered


@pytest.mark.parametrize("snapshot_path, request_path", _pairs())
def test_native_arrival_laws_leave_every_fixture_unchanged(snapshot_path, request_path, monkeypatch):
    kernel = _native()
    snapshot, request = _load(kernel, snapshot_path, request_path)
    actual, answered = _prepare(snapshot, request, monkeypatch, native=True)
    if not any(native for _, native in answered):
        pytest.skip("no arrival law of this fixture is read on a resident chart")
    expected, _ = _prepare(snapshot, request, monkeypatch, native=False)
    assert actual == expected


def _bound_context(kernel, fixture, request_name):
    from cftuv.envelope_production_task import prepare_for_production

    snapshot, request = _load(kernel, FIXTURES / fixture / "analysis_snapshot.json", FIXTURES / fixture / request_name)
    context = prepare_for_production(snapshot, request, backend="NATIVE").context
    if context is None or context.native_support_view is None or not context._density_bounded():
        pytest.skip("fixture has no resident Density chart")
    return context


def _speed_squared(context):
    from cftuv_envelope.interactions.arrival import STRIP_FRONT_NORMAL_SPEED

    speed = context.metric.density_expression(STRIP_FRONT_NORMAL_SPEED)
    return speed * speed


@pytest.mark.parametrize("fixture, request_name", DIFFERENTIAL)
def test_rust_strip_records_are_the_sympy_reading(fixture, request_name):
    kernel = _native()
    from cftuv_envelope.interactions.arrival import strip_front_support_line
    from cftuv_envelope.wavefront import arrival_native, conveyor
    from cftuv_envelope.wavefront.wall_creep import with_support_extent

    context = _bound_context(kernel, fixture, request_name)
    metric, speed_squared = context.metric, _speed_squared(context)
    compilation = context.compilation
    read = 0
    for spec in sorted((item for item in compilation.envelope_specs if isinstance(item, kernel.StripEnvelopeSpec)),
                       key=lambda item: item.envelope_spec_id.value):
        name = spec.envelope_spec_id.value
        seed = next(item for item in compilation.seeds if getattr(item, "seed_id", None) == spec.source_seed_id)
        sources = context.support_segments_for_use(seed.chain_use_id, name)
        laws, rescaled = arrival_native.resident_strip_laws(context, seed.chain_use_id, name, sources, speed_squared)
        expected_rescaled = 0
        for law, source in zip(laws, sources, strict=True):
            normal, constant = strip_front_support_line(context, source)
            reference, was_rescaled, issue = conveyor._read_arrival_law(name, normal, constant, speed_squared, metric)
            assert reference is not None, issue
            reference = with_support_extent(reference, source, metric)
            assert law == reference
            # `span` and `motion` are not part of the law's equality; the wall creep reads them
            assert law.span == reference.span and tuple(law.motion) == reference.motion
            expected_rescaled += was_rescaled
            read += 1
        assert rescaled == expected_rescaled
    assert read


@pytest.mark.parametrize("fixture, request_name", DIFFERENTIAL)
def test_rust_fan_supports_are_the_sympy_reading(fixture, request_name, monkeypatch):
    kernel = _native()
    from cftuv_envelope.wavefront import arrival_native, conveyor

    context = _bound_context(kernel, fixture, request_name)
    speed_squared = _speed_squared(context)
    native = 0
    for spec in context.compilation.envelope_specs:
        if not isinstance(spec, kernel.AngularEnvelopeSpec) or spec.resolved_hidden_edge_count == 0:
            continue
        answered = []
        with monkeypatch.context() as patch:
            _recording(patch, answered)
            actual = conveyor._one_fan(context, spec, speed_squared)
        with monkeypatch.context() as patch:
            patch.setattr(conveyor, "resident_fan_supports", lambda *args: None)
            expected = conveyor._one_fan(context, spec, speed_squared)
        assert actual == expected, spec.envelope_spec_id
        native += sum(answer for _, answer in answered)
    if not native:
        pytest.skip("no fan of this fixture has bound covectors only")


@pytest.mark.parametrize("fixture, request_name", [
    *DIFFERENTIAL,
    ("binding_noise_canonical_v1/building_patch114", "decal_request_density2.json"),
    ("binding_noise_canonical_v1/building004_patch0", "decal_request_density2.json"),
    ("binding_noise_canonical_v1/building_patch4", "decal_request_density2.json"),
])
def test_the_turn_witness_of_a_resident_fan_is_the_sympy_witness(fixture, request_name):
    # TURN_WITNESS_NATIVE_V1: every resident fan the preparation asked for, principal, canonical and table alike.
    kernel = _native()
    from cftuv_envelope.reference.angular_fan_native import resident_turn_witness
    from cftuv_envelope.reference.compile import _exact_turn_witness
    from cftuv_envelope.reference.evaluation_binding_noise import _turn_witness

    context = _bound_context(kernel, fixture, request_name)
    modes = set()
    for fan in context.native_support_view.geometry.angular_fans.values():
        if resident_turn_witness(fan) is None:
            assert not fan.reply["turns"]
            continue
        assert _turn_witness(context, fan) == _exact_turn_witness(fan.metric, fan.rays())
        modes.add(fan.reply["mode"])
    assert "principal" in modes


def test_a_fan_rust_cannot_prove_is_deferred_by_name(monkeypatch):
    kernel = _native()
    from cftuv_envelope.wavefront import arrival_native, conveyor

    context = _bound_context(kernel, "building_patch17_crowded_v1", "decal_request_density3.json")
    asked = []
    ask = arrival_native._ask

    def recorded(owner, operation, *args):
        if operation == "fan_laws":
            asked.append((owner, json.loads(args[0])))
        return ask(owner, operation, *args)

    monkeypatch.setattr(arrival_native, "_ask", recorded)
    conveyor._arrival_laws(context)
    assert asked
    owner, facts = asked[0]

    def reply(**changes):
        return json.loads(owner.fan_laws(json.dumps(dict(facts, **changes)).encode()))

    assert reply()["outcome"] == "EXACT"
    doubled = [[str(2 * int(numerator)), denominator] for numerator, denominator in facts["inverse_gram"]]
    assert reply(inverse_gram=doubled) == {"outcome": "DEFER", "why": "INVERSE_GRAM_MISMATCH"}
    assert reply(bound=facts["bound"][1:]) == {"outcome": "DEFER", "why": "RAY_IS_NOT_BOUND"}
    assert reply(bound=facts["bound"] + facts["bound"][:1]) == {"outcome": "DEFER", "why": "RAY_IS_NOT_BOUND"}
    assert reply(bound=[[ordinal, [0, 0]] for ordinal, _ in facts["bound"]]) == {"outcome": "DEFER", "why": "DEGENERATE_BOUND_VECTOR"}
    with pytest.raises(ValueError):
        owner.fan_laws(json.dumps(dict(facts, extra=1)).encode())


def test_resident_rays_and_segments_stand_for_their_values():
    kernel = _native()
    from cftuv_envelope.reference import angular
    from cftuv_envelope.reference.angular_fan_native import ResidentFan, ResidentNormals
    from cftuv_envelope.reference.common import SourceSupportSegment
    from cftuv_envelope.reference.support_directions_native import ResidentSupportSegment

    context = _bound_context(kernel, "building_patch17_crowded_v1", "decal_request_density3.json")
    lazy = [angular.angular_support_data(context, spec)[3] for spec in context.compilation.envelope_specs
            if isinstance(spec, kernel.AngularEnvelopeSpec) and spec.resolved_hidden_edge_count]
    lazy = [item for item in lazy if isinstance(item, (ResidentFan, ResidentNormals))]
    assert lazy
    for rays in lazy:
        values = tuple(rays)
        assert len(rays) == len(values) and rays == values and values == rays and hash(rays) == hash(values)
        assert rays[-1] == values[-1] and rays[1:-1] == values[1:-1]
        with pytest.raises(IndexError):
            rays[len(values)]

    spec = next(item for item in context.compilation.envelope_specs if isinstance(item, kernel.StripEnvelopeSpec))
    seed = next(item for item in context.compilation.seeds if getattr(item, "seed_id", None) == spec.source_seed_id)
    segment = context.support_segments_for_use(seed.chain_use_id, spec.envelope_spec_id.value)[0]
    assert type(segment) is ResidentSupportSegment
    plain = pickle.loads(pickle.dumps(segment))
    assert type(plain) is SourceSupportSegment
    assert plain == segment and segment == plain and hash(plain) == hash(segment)
    assert plain.tangent == segment.tangent and plain.owner_normal == segment.owner_normal


@pytest.mark.parametrize("fixture, request_name, kinds", [
    # an anisotropic chart: no covector of the box has a square radicand, every record is rescaled
    ("building_patch17_crowded_v1", "decal_request_density3.json", {True}),
    # an isotropic chart: (0, 1), (3, 4), ... have a square radicand and are read as they are
    ("building_patch89_fold_miter_v1", "decal_request_density2.json", {True, False}),
])
def test_rust_reads_every_bound_covector_as_sympy_does(fixture, request_name, kinds):
    # Synthetic covectors on a resident chart: every primitive w in a box, through two chart points.
    kernel = _native()
    from math import gcd

    from cftuv_envelope.interactions.arrival import _density_support_line
    from cftuv_envelope.reference.density_binding_values import bound_unit_normal_from_vector
    from cftuv_envelope.wavefront import arrival_native, conveyor
    from cftuv_envelope.wavefront.wall_creep import _rational_point

    context = _bound_context(kernel, fixture, request_name)
    metric, speed_squared = context.metric, _speed_squared(context)
    owner = arrival_native._owner(context, "fan_laws")
    inverse = [arrival_native._wire(metric.inverse_gram[i][j]) for i, j in ((0, 0), (0, 1), (1, 0), (1, 1))]
    points = [(point, _rational_point(point, metric)) for point in context.points_by_id.values()]
    points = [item for item in points if item[1] is not None][:2]
    assert points
    read = set()
    for point, rational in points:
        for w in ((x, y) for x in range(-5, 6) for y in range(-5, 6) if gcd(x, y) == 1):
            facts = {"count": 1, "point": [arrival_native._wire(value) for value in rational], "inverse_gram": inverse,
                     "bound": [[1, list(w)]]}
            reply = json.loads(owner.fan_laws(json.dumps(facts).encode()))
            normal, constant = _density_support_line(context, bound_unit_normal_from_vector(metric, w), point)
            law, rescaled, issue = conveyor._read_arrival_law("w", normal, constant, speed_squared, metric)
            assert law is not None, issue
            (support,) = reply["supports"]
            q = Fraction(int(support["q"][0]), int(support["q"][1]))
            assert (int(support["a"]), int(support["b"]), q) == conveyor._integer_normal(law), w
            assert support["rescaled"] == rescaled, w
            read.add(rescaled)
    assert read == kinds
