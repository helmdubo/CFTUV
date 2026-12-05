"""The coverage template of a recording pass, recorded by the native coverage in the same call (TEMPLATE_RECORD_NATIVE_V1,
`native/cftuv-core/src/coverage_template.rs`), against `wavefront.coverage_template.build_template`: the same faces, kinds, kept points, cut points
(coefficient types included), arrival limits and counts, or a named reason the oracle records the template itself; and the width step answers the
same with the recorder on and off.

The values: every recording pass of the kernel's fixtures (field domains, developable strips) at the requested width and a quarter wider, plus the
synthetic edges of the record (read once, its own partition and width, no store, a price over the cap, an untraced call).
"""

from __future__ import annotations

import sys
from collections import Counter
from decimal import Decimal
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT / "kernel" / "src", ROOT / "kernel" / "tests", ROOT / "tests"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

from cftuv_envelope.wavefront.coverage_template import TEMPLATE_RECORD_SCHEMA  # noqa: E402 - after the path setup

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "TEMPLATE_RECORD_SCHEMA", 0) != TEMPLATE_RECORD_SCHEMA,
    reason="расширение cftuv_native не собрано (или собрано без recorded_template схемы ядра)",
)

FIELD = ("building_002_full_selection_v1", "building_002_point_contact_v1", "mesh2_patch0_cut_fans_v1", "sagging_wall_convex_partition_v1", "wall_noise_top_rung_clip_v1")


def _laws(certified: bool):
    from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
    from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1

    if certified:
        return (NearPlanarLiftLawV1.SOURCE_TRIANGLES_CLIPPED_V1, DecalTopologyLawV1.PLANAR_POLYGONS_V1)
    return (NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1, DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1)


def _cases():
    """`(build, laws, alpha text)`: a builder of a fresh preparation (the width step keeps its certificate on it)."""

    import developable_factories as df
    import materialize_factories as factories
    from developable_route import developable_domain
    from materialize_factories import prepare_and_cover

    from cftuv_envelope.wavefront import prepare_conveyor

    def field(name):
        def build():
            snapshot, request = factories.load_fixture(name)
            return prepare_conveyor(snapshot, request)

        return build

    def developable(make):
        def build():
            snapshot, request = developable_domain(make(), ("r0a", "r0b"), alpha="1")
            return prepare_and_cover(snapshot, request)[0]

        return build

    cases = [(field(name), _laws(False), None) for name in FIELD]
    cases += [(developable(make), _laws(True), alpha) for make, alpha in ((df.fold_strip, "0.3"), (df.slant_fold, "0.7"), (df.quarter_cylinder, "0.7"))]
    return cases


def _step(prepared, text, laws, parametric=False):
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.step import step_domain

    request = materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1")
    return step_domain(prepared, text, request=request, near_planar_lift_law=laws[0], decal_topology_law=laws[1], digests=False, parametric=parametric)


def _widths(prepared, given):
    base = str(prepared.requested_alpha.value) if given is None else given
    return (base, str(Decimal(base) * Decimal("1.001")), str(Decimal(base) * Decimal("1.25")))


def _sum(value):
    return tuple((radicand, type(coefficient).__name__, coefficient) for radicand, coefficient in value.terms)


def _view(template):
    """Everything of a template, coefficient types and float limits included."""

    def item(entry):
        if type(entry) is int:
            return entry
        return (_sum(entry.base_x), _sum(entry.base_y), _sum(entry.slope_x), _sum(entry.slope_y), entry.limits)

    faces = tuple(
        (face.owner, face.kind, tuple(item(entry) for entry in face.items), None if face.area is None else _sum(face.area), face.cuts) for face in template.faces
    )
    return (faces, template.polygon_doubled_area, template.cuts, template.price)


def _identities(template):
    """Which slopes of the cut points are the same OBJECT: the reach of a cut point is found by `id(slope_x)` (`parametric._cut_point_limits`, which intersects the
    reach of points that share one), and the oracle's arithmetic builds a fresh object per slope, zeros included."""

    seen: dict = {}
    return tuple(
        (seen.setdefault(id(entry.slope_x), len(seen)), seen.setdefault(id(entry.slope_y), len(seen)))
        for face in template.faces
        for entry in face.items
        if type(entry) is not int
    )


@needs_native
def test_every_recorded_template_is_the_oracles(monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import step as step_module
    from cftuv_envelope.wavefront.coverage_template import build_template

    calls = []
    compared = []
    zeros = set()
    left = Counter()
    real_compute, real_native = backend.coverage_compute, step_module.native_template

    def capture(partition, alpha, work_budget=None, store=None, traces=None):
        result = real_compute(partition, alpha, work_budget, store, traces)
        calls.append((partition, alpha, work_budget, store, traces))
        return result

    def checking(partition, coverage, recorded):
        template = real_native(partition, coverage, recorded)
        if template is None:
            left[recorded if type(recorded) is str else repr(recorded)] += 1
            return None
        found, alpha, work_budget, store, traces = calls[-1]
        assert found is partition
        fork = None if work_budget is None else work_budget.forked(work_budget.stage)
        oracle = build_template(partition, alpha, fork, store, coverage, traces)
        assert _view(template) == _view(oracle)
        assert _identities(template) == _identities(oracle)
        flags = [entry.slope_x.is_zero for face in template.faces for entry in face.items if type(entry) is not int]
        zeros.update(flags)
        zeros.add("several" if sum(flags) >= 2 else None)
        compared.append(template)
        return template

    monkeypatch.setattr(backend, "coverage_compute", capture)
    monkeypatch.setattr(step_module, "native_template", checking)
    with backend.use_backend("NATIVE"):
        for build, laws, given in _cases():
            prepared = build()
            for text in _widths(prepared, given):
                _step(prepared, text, laws)
    assert len(compared) >= 8, left
    assert sum(template.cuts for template in compared) >= 1
    assert {face.kind for template in compared for face in template.faces} >= {"BEHIND", "CUT"}
    # a template with several zero slopes: one shared zero object would intersect their reach (the identity check above sees it)
    assert {False, True, "several"} <= zeros, "no template recorded several zero slopes: the identity check would prove nothing"
    # every template the recorder left has a name (the fixtures' recording passes are traced, stored and priced within the cap)
    assert all(type(name) is str and name.isupper() for name in left), left


@needs_native
def test_the_width_step_answers_the_same_with_the_recorder_off(monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import step as step_module
    from cftuv_envelope.materialize.step import STEP_COUNTERS, answer_differences

    from test_native_surface_lift import _certificate_fields

    def run(cases):
        before = Counter(STEP_COUNTERS)
        answers = []
        with backend.use_backend("NATIVE"):
            for build, laws, given in cases:
                prepared = build()
                answers.extend(_step(prepared, text, laws, parametric=True) for text in _widths(prepared, given))
        return answers, Counter(STEP_COUNTERS) - before

    cases = _cases()
    on, on_counts = run(cases)
    monkeypatch.setattr(step_module, "_native_recorded", lambda partition, alpha, serial=None: step_module._NO_NATIVE)
    off, off_counts = run(cases)
    assert len(on) == len(off)
    limited = 0
    for mine, theirs in zip(on, off):
        assert mine.path == theirs.path
        assert answer_differences(mine.result, theirs.result) == ()
        assert mine.result.counters == theirs.result.counters
        # the drag certificate's reach of each vertex (VERTEX_ALPHA_LIMITS_V1) is found by the identity of the template's slope objects
        assert _certificate_fields(mine.result.parametric) == _certificate_fields(theirs.result.parametric)
        limited += mine.result.parametric is not None and any(value != float("inf") for value in mine.result.parametric.vertex_limit_widths)
    assert limited, "no certificate carried a finite reach: the test would prove nothing"
    assert on_counts == off_counts


def _partition_and_alpha():
    import materialize_factories as factories

    from cftuv_envelope.wavefront import prepare_conveyor
    from cftuv_envelope.wavefront.faces import FaceOutcome

    snapshot, request = factories.load_fixture("building_002_full_selection_v1")
    prepared = prepare_conveyor(snapshot, request)
    scale = 1 if prepared.lattice is None else prepared.lattice.scale
    partition = next(region.partition for region in prepared.regions if region.partition is not None and region.partition.outcome is FaceOutcome.EXACT)
    return partition, Fraction(str(prepared.requested_alpha.value)) * scale


@needs_native
def test_the_record_is_read_once_and_belongs_to_its_partition_and_width():
    from cftuv_envelope.exact_sqrt_sum import isolated_factorization_memory

    partition, alpha = _partition_and_alpha()
    with isolated_factorization_memory():
        store = {}
        cftuv_native.coverage_at(partition, alpha, None, store, [])
        first = cftuv_native.recorded_template(partition, alpha)
        assert type(first) is tuple and len(first) == len(partition.faces)
        assert all(row[0] in (0, 1, 2) for row in first)
        assert cftuv_native.recorded_template(partition, alpha) is None
        cftuv_native.coverage_at(partition, alpha, None, store, [])
        assert cftuv_native.recorded_template(partition, alpha + 1) is None
        cftuv_native.coverage_at(partition, alpha, None, store)
        assert cftuv_native.recorded_template(partition, alpha) is None, "an untraced call is no recording pass"
        cftuv_native.coverage_at(partition, alpha, None, None, [])
        assert cftuv_native.recorded_template(partition, alpha) == "NO_STORE"


@needs_native
def test_a_record_of_an_earlier_call_is_never_read():
    """Schema 2: the step takes `coverage_serial()` before its own coverage call; when that call left no record (the port declined, the oracle ran), the
    record an earlier native call left for the same partition and width is not read."""

    from cftuv_envelope.exact_sqrt_sum import isolated_factorization_memory

    partition, alpha = _partition_and_alpha()
    with isolated_factorization_memory():
        before = cftuv_native.coverage_serial()
        cftuv_native.coverage_at(partition, alpha, None, {}, [])
        assert cftuv_native.coverage_serial() == before + 1
        assert type(cftuv_native.recorded_template(partition, alpha, before)) is tuple, "the record of the reader's own call is read"
        cftuv_native.coverage_at(partition, alpha, None, {}, [])
        # the next pass takes its serial, and its own coverage call never reaches the native host
        serial = cftuv_native.coverage_serial()
        assert cftuv_native.recorded_template(partition, alpha, serial) is None
        assert cftuv_native.recorded_template(partition, alpha) is None, "the stale record was consumed, not kept"


@needs_native
def test_the_step_reads_no_record_of_a_call_that_declined(monkeypatch):
    """A recording pass whose coverage the oracle answered (the port declined) records its template by `build_template`, whatever an earlier call left."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import step as step_module
    from cftuv_envelope.wavefront.coverage_template import NATIVE_RECORD_COUNTS

    partition, alpha = _partition_and_alpha()
    cftuv_native.coverage_at(partition, alpha, None, {}, [])  # an unread record of an earlier call, same partition and width
    oracle = backend._python_coverage()
    monkeypatch.setattr(backend, "coverage_compute", lambda partition, alpha, work_budget=None, store=None, traces=None: oracle(partition, alpha, work_budget, store, traces))
    before = NATIVE_RECORD_COUNTS["NOT_RECORDED"]
    with backend.use_backend("NATIVE"):
        recorder = step_module._Recorder()
        recorder.coverage(partition, alpha, None, {})
    assert NATIVE_RECORD_COUNTS["NOT_RECORDED"] == before + 1
    assert id(partition) in recorder.templates, "build_template recorded it"


@needs_native
def test_a_price_the_cap_does_not_hold_twice_is_left_to_the_oracle():
    """The template's universe replays the store record into a fork of the budget after the coverage: a cap that holds the coverage but not the
    replay is the oracle's miss (it rebuilds the universe and rewrites the store), so the recorder names it."""

    from cftuv_envelope.exact_sqrt_sum import ExactWorkBudgetModeV1, ExactWorkBudgetV1, isolated_factorization_memory

    partition, alpha = _partition_and_alpha()

    def budget(cap):
        return ExactWorkBudgetV1(mode=ExactWorkBudgetModeV1.BOUNDED, cap=cap, stage="TEST")

    with isolated_factorization_memory():
        probe = budget(10**12)
        cftuv_native.coverage_at(partition, alpha, probe, {}, [])
        cftuv_native.recorded_template(partition, alpha)
    spent = probe.spent
    with isolated_factorization_memory():
        store = {}
        cftuv_native.coverage_at(partition, alpha, budget(spent), store, [])
        price = sum(next(iter(store.values()))[2])
        recorded = cftuv_native.recorded_template(partition, alpha)
    assert price > 0, "a cold memory pays for the universe"
    assert recorded == "PRICE_OVER_CAP"
    with isolated_factorization_memory():
        cftuv_native.coverage_at(partition, alpha, budget(spent + price), {}, [])
        assert type(cftuv_native.recorded_template(partition, alpha)) is tuple

@needs_native
def test_the_recorder_answers_only_for_the_oracle_it_was_compared_with(monkeypatch):
    """The functions the recorder mirrors live in files the coverage pin does not hold whole: their source digests are read once per process, and a
    template of an oracle that moved is left to it by name (`ORACLE_MOVED`), the record consumed all the same."""

    from cftuv_native import cost

    assert cost.template_oracle_unchanged()
    partition, alpha = _partition_and_alpha()
    monkeypatch.setattr(cost, "_TEMPLATE_ORACLE", [False])
    cftuv_native.coverage_at(partition, alpha, None, {}, [])
    assert cftuv_native.recorded_template(partition, alpha) == "ORACLE_MOVED"
    assert cftuv_native.recorded_template(partition, alpha) is None
