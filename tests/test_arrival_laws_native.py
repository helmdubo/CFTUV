"""ARRIVAL_LAWS_NATIVE_V1: Rust reads the arrival laws on the resident supports or yields to the reference.

Every fixture pair of the repository whose chart is resident is prepared twice under NATIVE: with the native reading, and
with the frozen reference exactly as it ran before (native reading off, resident fans and support segments projected into
SymPy at once). The preparation, the cold batch and every refusal must be the same. The records Rust reads are compared one by
one with what SymPy reads on the same segments and fans, and a fan Rust cannot prove is deferred by name. The turn witness of
a resident fan (TURN_WITNESS_NATIVE_V1) is the one SymPy derives from its two boundary rays. A resident fan handle
(RESIDENT_FAN_NATIVE_V1) answers the rationality of its rays, its canonical sectors and rotations and the arrival supports of
its quarter-turn rays exactly as SymPy reads them on the projected rays, or not at all.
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


def _bound_fans(kernel, context):
    """`(spec, anchor point, normals)` of every angular spec whose hidden rays are all bound integer covectors."""

    from cftuv_envelope.reference import angular
    from cftuv_envelope.reference.angular_fan_native import ResidentNormals
    from cftuv_envelope.wavefront.wall_creep import _rational_point

    for spec in sorted(context.compilation.envelope_specs, key=lambda item: item.envelope_spec_id.value):
        if not isinstance(spec, kernel.AngularEnvelopeSpec) or not spec.resolved_hidden_edge_count:
            continue
        relation, anchor, _, normals = angular.angular_support_data(context, spec)
        if type(normals) is ResidentNormals and len(normals.vectors()) == spec.resolved_hidden_edge_count:
            yield spec, _rational_point(anchor, context.metric), normals


def test_a_fan_rust_cannot_prove_is_deferred_by_name():
    kernel = _native()
    from cftuv_envelope.wavefront import arrival_native

    context = _bound_context(kernel, "building_patch17_crowded_v1", "decal_request_density3.json")
    spec, point, normals = next(_bound_fans(kernel, context))
    owner = arrival_native._owner(context, "fan_laws")
    inverse = context.metric.inverse_gram
    vectors = normals.vectors()
    facts = {
        "count": spec.resolved_hidden_edge_count,
        "point": [arrival_native._wire(point[0]), arrival_native._wire(point[1])],
        "inverse_gram": [arrival_native._wire(inverse[i][j]) for i, j in ((0, 0), (0, 1), (1, 0), (1, 1))],
        "bound": [[ordinal, [int(vectors[ordinal][0]), int(vectors[ordinal][1])]] for ordinal in sorted(vectors)],
    }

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


def _handle_or_skip(fan):
    native = pytest.importorskip("cftuv_native")
    if getattr(native, "RESIDENT_FAN_SCHEMA", None) != 1 or fan.handle is None:
        pytest.skip("requires the resident fan handle")
    return fan.handle


def test_a_resident_fan_defers_the_supports_it_cannot_read_by_name():
    kernel = _native()
    from cftuv_envelope.wavefront import arrival_native

    context = _bound_context(kernel, "building_patch17_crowded_v1", "decal_request_density3.json")
    spec, point, normals = next(_bound_fans(kernel, context))
    handle = _handle_or_skip(normals.fan)
    inverse = [arrival_native._pair(context.metric.inverse_gram[i][j]) for i, j in ((0, 0), (0, 1), (1, 0), (1, 1))]
    at = [arrival_native._pair(point[0]), arrival_native._pair(point[1])]
    bound = [(ordinal, str(int(x)), str(int(y))) for ordinal, (x, y) in sorted(normals.vectors().items())]

    def why(**changes):
        operands = {"point": at, "inverse": inverse, "bound": bound, **changes}
        return handle.arrival_supports(operands["point"], operands["inverse"], operands["bound"])[1]

    assert why() is None
    assert why(inverse=[(str(2 * int(n)), d) for n, d in inverse]) == "INVERSE_GRAM_MISMATCH"
    assert why(bound=bound + bound[:1]) == "RAY_BOUND_TWICE"
    assert why(bound=[(ordinal, "0", "0") for ordinal, _, _ in bound]) == "DEGENERATE_SUPPORT_VECTOR"
    assert why(point=at[:1]) == "INVALID_OPERANDS"
    assert why(bound=[(ordinal, "x", "1") for ordinal, _, _ in bound]) == "INVALID_INTEGER"
    # an unbound principal ray of this anisotropic chart is outside the quarter-turn set
    assert why(bound=bound[1:]) == "RAY_OUTSIDE_THE_QUARTER_TURN_SET"


#: Fixture pairs and the questions their resident fans must answer (canonical eighth turns, principal right angles).
CANONICAL = ("rays", "sectors", "rotation", "supports")
RESIDENT = [
    *((fixture, request_name, ("rays",)) for fixture, request_name in DIFFERENTIAL if not fixture.startswith("mesh2")),
    ("mesh2_patch0_cut_fans_v1", "decal_request.json", CANONICAL),
    ("binding_noise_canonical_v1/building_patch114", "decal_request_density2.json", CANONICAL),
    ("binding_noise_canonical_v1/building_patch4", "decal_request_density2.json", CANONICAL),
    ("building_patch17_crowded_v1", "decal_request_density2.json", CANONICAL),
    ("density4_exact_limit_v1/building_patch20", "decal_request_density2.json", ("rays", "supports")),
    ("building_patch89_fold_miter_v1", "decal_request_density2.json", ()),
]


@pytest.mark.parametrize("fixture, request_name, questions", RESIDENT)
def test_resident_fan_answers_are_the_sympy_answers(fixture, request_name, questions):
    # RESIDENT_FAN_NATIVE_V1: every fan the preparation asked for, every question its consumers ask, against the projection.
    kernel = _native()
    from cftuv_envelope.interactions.arrival import _density_support_line
    from cftuv_envelope.reference.adaptive_density_fan import _covectors, _rotate_q, _subturn
    from cftuv_envelope.reference.angular import _density_directions_agree
    from cftuv_envelope.reference.direction_binding import has_rational_density_support_direction
    from cftuv_envelope.reference.evaluation_binding_noise import canonical_count_is_feasible
    from cftuv_envelope.reference.subturn_exact_limit import density_count_is_feasible
    from cftuv_envelope.wavefront import arrival_native, conveyor
    from cftuv_envelope.wavefront.wall_creep import _rational_point

    context = _bound_context(kernel, fixture, request_name)
    metric, speed_squared = context.metric, _speed_squared(context)
    fans = list(context.native_support_view.geometry.angular_fans.values())
    if not fans or fans[0].handle is None:
        pytest.skip("requires the resident fan handle")
    inverse = [arrival_native._pair(metric.inverse_gram[i][j]) for i, j in ((0, 0), (0, 1), (1, 0), (1, 1))]
    points = [(point, _rational_point(point, metric)) for point in context.points_by_id.values()]
    points = [item for item in points if item[1] is not None][:2]
    answered = {"rays": 0, "sectors": 0, "rotation": 0, "supports": 0}
    for fan in fans:
        handle = fan.handle
        hidden = fan[1:-1]
        rational = handle.rays_rational()
        if rational is not None:
            assert rational == all(has_rational_density_support_direction(metric, ray) for ray in hidden)
            answered["rays"] += 1
        covectors = _covectors(metric, fan.rays())
        for q in range(2, 7):
            held = handle.sectors_hold(q)
            if held is not None:
                assert held == all(_subturn(metric, covectors[i], covectors[i + 1], q) for i in range(len(covectors) - 2))
                if hidden:
                    # the count law of a canonical fan in the quarter-turn set reads the same answer
                    assert canonical_count_is_feasible(context, fan, q) == held == (
                        held and density_count_is_feasible(metric, fan.rays(), q))
                answered["sectors"] += 1
        for expected in (-1, 1):
            for denominator in range(2, 7):
                if handle.rotation_holds(expected, denominator):
                    assert all(_density_directions_agree(metric, _rotate_q(metric, covectors[k - 1], expected, denominator),
                                                         covectors[k]) for k in range(1, len(hidden) + 1))
                    answered["rotation"] += 1
        for point, rational_point in points:
            supports, _ = handle.arrival_supports([arrival_native._pair(v) for v in rational_point], inverse, [])
            if supports is None:
                continue
            for (a, b, n, d, rescaled), ray in zip(supports, hidden, strict=True):
                normal, constant = _density_support_line(context, ray, point)
                law, was_rescaled, issue = conveyor._read_arrival_law("ray", normal, constant, speed_squared, metric)
                assert law is not None, issue
                assert (int(a), int(b), Fraction(int(n), int(d))) == conveyor._integer_normal(law)
                assert rescaled == was_rescaled
                answered["supports"] += 1
    assert all(answered[question] for question in questions), answered


def test_a_resident_fan_certifies_only_the_turn_sympy_certifies_on_a_mirrored_skew_chart(monkeypatch):
    """ROTATION_HOLDS_EXACT_V1 on a chart of owner orientation -1 with a skew Gram: the resident fan certifies a canonical subturn fan only where
    the reference's `_rotate_q` loop holds, and never the opposite turn, which the reference refuses (`REFERENCE_CANONICAL_SUBTURN_FAN_INVALID`)
    with the native rotation on and off."""

    kernel = _native()
    from cftuv_envelope.contracts.analysis import TurnOrientation
    from cftuv_envelope.reference import angular, angular_fan_native
    from cftuv_envelope.reference.adaptive_density_fan import _covectors, _rotate_q
    from cftuv_envelope.reference.common import ReferenceGeometryError
    from cftuv_envelope.reference.contracts import ReferenceOutcome
    from cftuv_envelope.reference.density_projective import _expected_orientation

    context = _bound_context(kernel, "binding_noise_canonical_v1/building_patch114", "decal_request_density2.json")
    metric = context.metric
    assert metric.owner_orientation_sign == -1 and metric.gram[0][1] != 0 and metric.gram[0][0] != metric.gram[1][1]

    def reference_holds(spec, orientation, ideal, q, *, native):
        with monkeypatch.context() as patch:
            if not native:
                patch.setattr(angular_fan_native, "resident_rotation_holds", lambda *args: None)
            try:
                angular._verify_canonical_subturn_fan(context, spec, orientation, ideal, q)
            except ReferenceGeometryError as exc:
                assert exc.outcome is ReferenceOutcome.REFERENCE_CANONICAL_SUBTURN_FAN_INVALID, exc
                return False
        return True

    certified = refused = 0
    for spec in sorted(context.compilation.envelope_specs, key=lambda item: item.envelope_spec_id.value):
        if not isinstance(spec, kernel.AngularEnvelopeSpec) or not context.canonical_subturn_fan.get(spec.envelope_spec_id.value):
            continue
        _, sector, _, _, _, ideal = angular._ideal_angular_support_data(context, spec)
        _handle_or_skip(ideal)
        selection = next(item for item in context.compilation.profile_selection_certificates if item.certificate_id == spec.selection_certificate_id)
        q = angular.huber_density_value_contract(selection.max_subturn_value_id)[0]
        covectors = _covectors(metric, ideal)
        for orientation in (TurnOrientation.CCW_IN_OWNER_PATCH_ORIENTATION, TurnOrientation.CW_IN_OWNER_PATCH_ORIENTATION):
            expected = _expected_orientation(orientation)
            native = {denominator: angular_fan_native.resident_rotation_holds(ideal, expected, denominator) for denominator in range(2, 7)}
            for denominator, holds in native.items():
                if holds is not None:
                    assert holds == all(angular._density_directions_agree(metric, _rotate_q(metric, covectors[k - 1], expected, denominator), covectors[k])
                                        for k in range(1, spec.resolved_hidden_edge_count + 1))
            held = reference_holds(spec, orientation, ideal, q, native=False)
            assert reference_holds(spec, orientation, ideal, q, native=True) == held
            if orientation is sector.turn_orientation:
                assert held and True in native.values(), native
                certified += 1
            else:
                assert not held and True not in native.values(), native
                refused += 1
    assert certified and refused


def test_a_resident_fan_pickles_as_its_wire():
    kernel = _native()
    from cftuv_envelope.reference.angular_fan_native import ResidentFan

    context = _bound_context(kernel, "binding_noise_canonical_v1/building_patch114", "decal_request_density2.json")
    fan = next(iter(context.native_support_view.geometry.angular_fans.values()))
    _handle_or_skip(fan)
    copy = pickle.loads(pickle.dumps(fan))
    assert type(copy) is ResidentFan and copy.handle is None
    assert copy.reply == fan.reply and len(copy) == len(fan) and copy == fan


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
