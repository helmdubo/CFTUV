"""COVERED_REGIONS_NATIVE_V1: `materialize.domain._covered_regions` (the merged faces of every region of a domain) in Rust (`cftuv_mesh::coalesce`,
`covered_regions.rs`), against the reference.

From the same process state (`native_corpus.capture_state` / `restore_state`) the port and the reference give the same answer with the type of every node
(the records, the line and the source key set of every item, in order), the same clock marks, the same budget articles, `SIGN_COUNTS` and canonicalization
memory. A decline of the port leaves all of that as it was, and the reference then answers or raises by its own name. Sources: every `_build` call of
synthetic kernel fixtures that merge, synthetic regions that show each outcome of the merge (a pair, three in a row, a corner, a fan, another chain, no
chain, another envelope, faces apart, a twin edge, a twisted contour, a face empty after the clip, irrational coordinates), and a mutation for every decline.
"""

from __future__ import annotations

import dataclasses
import sys
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
for _path in (ROOT / "kernel" / "src", ROOT / "kernel" / "tests", ROOT / "tests", ROOT / "tools"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "COVERED_REGIONS_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без COVERED_REGIONS_NATIVE_V1)"
)

#: Fixtures whose domains merge faces of one chain (separators, groups): `building_patch89_fold_miter_v1` (2, 2), `sagging_wall_rung_chord_v1` (3, 1),
#: `mesh2_patch0_cut_fans_v1` (10, 2); `building_002_weighted_normals_v1` merges nothing.
FIXTURES = (
    ("building_patch89_fold_miter_v1", "decal_request_density1.json"),
    ("sagging_wall_rung_chord_v1", "decal_request_alpha_0.4.json"),
    ("mesh2_patch0_cut_fans_v1", "decal_request.json"),
    ("building_002_weighted_normals_v1", "decal_request.json"),
)


class _Clock:
    def __init__(self):
        self.laps = []

    def lap(self, name):
        self.laps.append(name)


def _view(found):
    """The answer as the canonical writer sees it (type and value of every node) and the iteration order of every source key set."""

    import native_corpus as nc

    items, stats, match = found
    return nc.canonical((items, stats, match)), [list(item[3]) for item in items]


def _reference(call):
    import native_corpus as nc

    from cftuv_envelope.materialize import domain

    prepared, coverage, spans, state = call
    budget, _store = nc.restore_state(state)
    clock = _Clock()
    try:
        found = ("ANSWER", _view(domain._covered_regions(prepared, coverage, None, spans, budget, clock)))
    except Exception as raised:  # noqa: BLE001 - the reference's outcome is the answer
        found = ("RAISED", type(raised).__name__, str(raised))
    return found, clock.laps, nc.capture_state(budget, None)


def _port(call, mirror=None, forced=None):
    import native_corpus as nc

    from cftuv_native import materialize_w1_op

    prepared, coverage, spans, state = call
    budget, _store = nc.restore_state(state)
    mirror = cftuv_native.default_mirror() if mirror is None else mirror
    if forced is not None:
        mirror.force_refusal(forced)
    try:
        items, stats, match, laps = materialize_w1_op.covered_regions(mirror, prepared, coverage, spans, budget)
    except cftuv_native.NATIVE_REFUSALS as refused:
        return ("DECLINED", type(refused).__name__, str(refused)), None, nc.capture_state(budget, None)
    return ("ANSWER", _view((items, stats, match))), ["CONTOURS"] * laps + ["COALESCE"], nc.capture_state(budget, None)


def _same(call):
    """The port answers as the reference does, from the same state; returns the reference's outcome."""

    expected = _reference(call)
    found = _port(call)
    assert found[0][0] == "ANSWER", found[0]
    assert expected[0][0] == "ANSWER", expected[0]
    assert found[0] == expected[0]
    assert found[1] == expected[1]
    assert found[2] == expected[2]
    return expected


def _declined(call, why):
    """The port declines with `why` in its text and moves nothing; the reference then answers or raises on the same state."""

    state = call[3]
    found = _port(call)
    assert found[0][0] == "DECLINED" and found[0][1] == "NativePortUnsupported", found[0]
    assert why in found[0][2], found[0][2]
    assert found[2] == state, "a decline of the port moved the process state"
    return _reference(call)


@pytest.fixture
def approved():
    from cftuv_native import materialize_w1_op, pin

    pin.refresh()
    assert materialize_w1_op.covered_regions_verdict() == ("available",)
    yield
    pin.refresh()


# --------------------------------------------------------------------------
# the fixtures
# --------------------------------------------------------------------------


def _captured():
    """`(prepared, coverage, spans, state before)` of every `_covered_regions` call the fixtures make under the PYTHON stage."""

    import cftuv_envelope as kernel
    import native_corpus as nc

    from cftuv_envelope import backend
    from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
    from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1
    from cftuv_envelope.materialize import domain
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.wavefront import conveyor_coverage, prepare_conveyor

    calls = []
    real = domain._covered_regions

    def capture(prepared, coverage, table, spans, budget, clock):
        calls.append((prepared, coverage, spans, nc.capture_state(budget, None)))
        return real(prepared, coverage, table, spans, budget, clock)

    domain._covered_regions = capture
    try:
        for name, request_name in FIXTURES:
            folder = ROOT / "kernel" / "fixtures" / name
            snapshot = kernel.AnalysisSnapshotCodecV1.loads((folder / "analysis_snapshot.json").read_bytes())
            request = kernel.DecalRequestCodecV1.loads((folder / request_name).read_bytes())
            prepared = prepare_conveyor(snapshot, request)
            coverage = conveyor_coverage(prepared, str(prepared.requested_alpha.value))
            with backend.use_backend("PYTHON", materialize_backend="PYTHON"), memo_disabled():
                domain.materialize_domain(
                    prepared, coverage, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"),
                    near_planar_lift_law=NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1, decal_topology_law=DecalTopologyLawV1.PLANAR_POLYGONS_V1,
                )
    finally:
        domain._covered_regions = real
    return calls


@pytest.fixture(scope="module")
def captured():
    if cftuv_native is None:
        pytest.skip("cftuv_native не собрано")
    return _captured()


@needs_native
def test_every_call_of_the_fixtures_is_the_references(approved, captured):
    from cftuv_envelope.materialize import domain

    assert len(captured) >= len(FIXTURES)
    groups = separators = 0
    for call in captured:
        _same(call)
        prepared, coverage, spans, state = call
        import native_corpus as nc

        budget, _store = nc.restore_state(state)
        _items, stats, _match = domain._covered_regions(prepared, coverage, None, spans, budget, _Clock())
        groups += stats.merged_groups
        separators += stats.merged_separators
    assert groups >= 5 and separators >= 15, (groups, separators)


@needs_native
def test_the_ordered_stage_answers_natively_and_the_domain_is_the_same(approved, captured, monkeypatch):
    """`_build` under the W1 stage NATIVE takes the port's records; the domain answers as under PYTHON (`answer_differences`, counters)."""

    import cftuv_envelope as kernel

    from cftuv_envelope import backend
    from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
    from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1
    from cftuv_envelope.materialize import domain
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import answer_differences
    from cftuv_envelope.wavefront import conveyor_coverage, prepare_conveyor

    ported = []
    real = cftuv_native.covered_regions
    monkeypatch.setattr(cftuv_native, "covered_regions", lambda *arguments: ported.append(1) or real(*arguments))
    name, request_name = FIXTURES[2]
    folder = ROOT / "kernel" / "fixtures" / name
    snapshot = kernel.AnalysisSnapshotCodecV1.loads((folder / "analysis_snapshot.json").read_bytes())
    request = kernel.DecalRequestCodecV1.loads((folder / request_name).read_bytes())
    found = {}
    for stage in ("PYTHON", "NATIVE"):
        prepared = prepare_conveyor(snapshot, request)
        coverage = conveyor_coverage(prepared, str(prepared.requested_alpha.value))
        with backend.use_backend("PYTHON", materialize_backend=stage) as ledger, memo_disabled():
            found[stage] = domain.materialize_domain(
                prepared, coverage, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"),
                near_planar_lift_law=NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1, decal_topology_law=DecalTopologyLawV1.PLANAR_POLYGONS_V1,
            )
        if stage == "NATIVE":
            assert not ledger.record().materialize_fallbacks, ledger.record().materialize_fallbacks
    assert ported, "the NATIVE stage never reached the port"
    assert answer_differences(found["PYTHON"], found["NATIVE"]) == ()
    assert found["PYTHON"].counters == found["NATIVE"].counters


# --------------------------------------------------------------------------
# synthetic regions: every outcome of the merge
# --------------------------------------------------------------------------


def _number(value):
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    if isinstance(value, tuple):  # (rational part, coefficient, radicand)
        return SqrtSumV1.rational(Fraction(value[0])) + SqrtSumV1.radical(Fraction(value[1]), value[2])
    return SqrtSumV1.rational(Fraction(value))


def _doubled(points):
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    total = SqrtSumV1.zero()
    for index, (x0, y0) in enumerate(points):
        x1, y1 = points[(index + 1) % len(points)]
        total = total + (x0 * y1) - (x1 * y0)
    return total


def _region(name, faces, *, chains=None, ambiguous=((9, 9), (9, 8))):
    """`(prepared region, coverage region, spans)` of one region: `faces` are `(owner, points, spec, instance)`; `chains` maps an owner to its chain
    (default: every 4-item owner on `CHAIN`)."""

    from cftuv_envelope.materialize.coalesce import undirected_span

    named, contours, lines = [], [], []
    spans = {}
    total = None
    for owner, points, spec, instance in faces:
        contour = tuple((_number(x), _number(y)) for x, y in points)
        area = _doubled(contour) if len(contour) >= 3 else _number(0)
        total = area if total is None else total + area
        named.append(SimpleNamespace(region_id=name, owner=owner, envelope_spec_id=spec, envelope_instance_id=instance, doubled_area=area))
        contours.append(SimpleNamespace(owner=owner, points=contour))
        lines.append(SimpleNamespace(owner=owner, line=("line", owner)))
        span = undirected_span(owner)
        chain = "chain:one" if chains is None else chains.get(owner)
        if span is not None and chain is not None:
            spans[span] = chain
    partition = SimpleNamespace(faces=tuple(lines))
    owner_by_edge = tuple(((index, index + 1), f"edge{index}") for index in range(len(faces)))
    prepared = SimpleNamespace(region_id=name, partition=partition, owner_by_edge=owner_by_edge, ambiguous_owner_spans=ambiguous)
    covered = SimpleNamespace(region_id=name, faces=tuple(named), contours=tuple(contours), doubled_area=total)
    return prepared, covered, spans


def _domain(*regions):
    """`(prepared, coverage, spans, state)` of the regions."""

    import native_corpus as nc

    from cftuv_envelope.exact_sqrt_sum import exact_work_budget

    spans = {}
    for prepared, _covered, region_spans in regions:
        spans[prepared.region_id] = region_spans
    prepared = SimpleNamespace(regions=tuple(item[0] for item in regions))
    coverage = SimpleNamespace(regions=tuple(item[1] for item in regions), lattice_alpha=Fraction(1, 2))
    budget = exact_work_budget(stage="MATERIALIZE", domain_id="synthetic")
    return prepared, coverage, spans, nc.capture_state(budget, None)


def _face(owner, points, spec="strip", instance=None):
    return (owner, points, spec, instance)


LEFT = _face((0, 0, 2, 0), ((0, 0), (2, 0), (2, 1), (0, 1)))
RIGHT = _face((2, 0, 4, 0), ((2, 0), (4, 0), (4, 1), (2, 1)))
FAR = _face((4, 0, 6, 0), ((4, 0), (6, 0), (6, 1), (4, 1)))
CORNER = _face((2, 1, 2, 0), ((2, 1), (2, 0), (4, 0), (4, 1)))
FAN = _face((2, 1, 2, 1, 1), ((2, 1), (2, 0), (4, 0), (4, 1)))
APART = _face((10, 0, 12, 0), ((10, 0), (12, 0), (12, 1), (10, 1)))
TWIN = _face((4, 0, 6, 0), ((2, 0), (4, 0), (4, 1), (2, 1)))
TWISTED = _face((2, 0, 4, 0), ((2, 0), (4, 0), (4, 2), (3, -1), (2, 1)))
EMPTY = _face((6, 0, 8, 0), ())


def _irrational(face):
    """The face under `(x, y) -> (x + x*sqrt(2), y + y*sqrt(3))` (positive scales: the same adjacency, orientation and crossings): the merge on numbers that
    are not rational, whose products are radicals the memory has not met (`sqrt(6)`)."""

    owner, points, spec, instance = face
    return (owner, tuple(((x, x, 2), (y, y, 3)) for x, y in points), spec, instance)


SYNTHETIC = {
    # (faces, chains, (separators, groups, unresolved))
    "pair": ((LEFT, RIGHT), None, (1, 1, 0)),
    "pair, the smaller owner second": ((RIGHT, LEFT), None, (1, 1, 0)),
    "three in a row": ((RIGHT, FAR, LEFT), None, (2, 1, 0)),
    "corner": ((LEFT, CORNER), None, (0, 0, 0)),
    "fan": ((LEFT, FAN), None, (0, 0, 0)),
    "other chain": ((LEFT, RIGHT), {LEFT[0]: "chain:one", RIGHT[0]: "chain:two"}, (0, 0, 0)),
    "no chain": ((LEFT, RIGHT), {}, (0, 0, 0)),
    "other envelope": ((LEFT, _face(RIGHT[0], RIGHT[1], "strip", "strip@2")), None, (0, 0, 0)),
    "other spec": ((LEFT, _face(RIGHT[0], RIGHT[1], "other")), None, (0, 0, 0)),
    "apart": ((LEFT, APART), None, (0, 0, 0)),
    "twin edge": ((LEFT, RIGHT, TWIN), None, (0, 0, 1)),
    "twisted": ((LEFT, TWISTED), None, (0, 0, 1)),
    "empty after the clip": ((LEFT, EMPTY, RIGHT), None, (1, 1, 0)),
    "two groups and a plain face": ((LEFT, CORNER, RIGHT, _face((0, 1, 0, 3), ((0, 1), (0, 3), (-1, 3), (-1, 1))), _face((0, 3, 0, 5), ((0, 3), (0, 5), (-1, 5), (-1, 3)))), None, (2, 2, 0)),
    "irrational": ((_irrational(LEFT), _irrational(RIGHT), _irrational(FAR)), None, (2, 1, 0)),
    "irrational twisted": ((_irrational(LEFT), _irrational(TWISTED)), None, (0, 0, 1)),
}


@needs_native
@pytest.mark.parametrize("case", sorted(SYNTHETIC))
def test_a_synthetic_region_is_merged_as_the_reference_merges_it(approved, case):
    from cftuv_envelope.materialize import domain

    faces, chains, expected = SYNTHETIC[case]
    call = _domain(_region("region", faces, chains=chains), _region("second", (LEFT, RIGHT, FAR)))
    _same(call)
    import native_corpus as nc

    budget, _store = nc.restore_state(call[3])
    _items, stats, _match = domain._covered_regions(*call[:2], None, call[2], budget, _Clock())
    # the second region (three in a row) adds two separators and one group
    assert (stats.merged_separators, stats.merged_groups, stats.unresolved_groups) == (expected[0] + 2, expected[1] + 1, expected[2])


@needs_native
def test_the_records_reuse_the_objects_of_the_reference(approved):
    """Plain records carry the very owner items, point tuples and areas the reference carries; one source key set per region, in the reference's order."""

    call = _domain(_region("region", (LEFT, RIGHT, CORNER)))
    import native_corpus as nc

    from cftuv_native import materialize_w1_op

    budget, _store = nc.restore_state(call[3])
    items, _stats, _match, laps = materialize_w1_op.covered_regions(cftuv_native.default_mirror(), *call[:3], budget)
    assert laps == 1
    covered = call[1].regions[0]
    plain = [face for _region_id, face, _line, _keys in items if not face.merged_owners]
    assert [face.owner for face in plain] == [CORNER[0]]
    assert plain[0].points is covered.contours[2].points and plain[0].doubled_area is covered.faces[2].doubled_area
    assert all(a is b for a, b in zip(plain[0].owner, covered.faces[2].owner))
    merged = items[0][1]
    assert merged.parts[0].owner == LEFT[0] and merged.merged_owners == (RIGHT[0],)
    assert items[0][3] is items[1][3] and items[0][2] is call[0].regions[0].partition.faces[0].line


# --------------------------------------------------------------------------
# the declines: nothing applied, the reference names it
# --------------------------------------------------------------------------


def _mutated(**changes):
    """The synthetic domain of a merged pair with one region changed: `prepared=`, `covered=`, `extra_covered=`, `spans=`."""

    prepared, covered, spans = _region("region", (LEFT, RIGHT, CORNER))
    prepared = changes.get("prepared", lambda item: item)(prepared)
    covered = changes.get("covered", lambda item: item)(covered)
    regions = [(prepared, covered, spans)]
    call = _domain(*regions)
    if "extra_covered" in changes:
        coverage = SimpleNamespace(regions=(*call[1].regions, changes["extra_covered"]), lattice_alpha=call[1].lattice_alpha)
        call = (call[0], coverage, call[2], call[3])
    return call


def _with(item, **changes):
    found = SimpleNamespace(**vars(item))
    for key, value in changes.items():
        setattr(found, key, value)
    return found


class _Spec(str):
    """A spec id the reference turns into a `str` and the port does not read."""


DECLINES = {
    # the reference counts the contours again from the partition (a synthetic one it cannot count): only the decline is checked here
    "contours missing": (dict(covered=lambda c: _with(c, contours=None)), "without contours", None),
    "a face without a contour": (dict(covered=lambda c: _with(c, contours=c.contours[:-1])), "CONTOUR_MISSING", "RAISED"),
    "a contour of another owner": (dict(covered=lambda c: _with(c, contours=(_with(c.contours[0], owner=(7, 7, 8, 8)), *c.contours[1:]))), "OWNER_MISMATCH", "RAISED"),
    "a short contour with an area": (dict(covered=lambda c: _with(c, contours=(*c.contours[:2], _with(c.contours[2], points=c.contours[2].points[:2])))), "SHORT_CONTOUR", "RAISED"),
    "a contour without a face": (dict(covered=lambda c: _with(c, contours=(*c.contours, c.contours[0]))), "CONTOUR_WITHOUT_COVERAGE_FACE", "RAISED"),
    "an area that does not close": (dict(covered=lambda c: _with(c, doubled_area=c.doubled_area + _number(1))), "AREA_DOES_NOT_CLOSE", "RAISED"),
    "no partition": (dict(prepared=lambda p: _with(p, partition=None)), "REGION_WITHOUT_PARTITION", "RAISED"),
    "an owner without a line": (dict(prepared=lambda p: _with(p, partition=_with(p.partition, faces=p.partition.faces[1:]))), "without a line", "RAISED"),
    "a coverage region not prepared": (dict(extra_covered=SimpleNamespace(region_id="ghost", faces=(), contours=(), doubled_area=None)), "COVERAGE_REGION_NOT_PREPARED", "RAISED"),
    "a spec id that is not a str": (
        dict(covered=lambda c: _with(c, faces=(_with(c.faces[0], envelope_spec_id=_Spec("strip")), *c.faces[1:]))), "must be a str", "ANSWER",
    ),
    "an owner item that is not an int": (
        dict(covered=lambda c: _with(c, faces=(_with(c.faces[0], owner=(Fraction(0), 0, 2, 0)), *c.faces[1:]),
                                     contours=(_with(c.contours[0], owner=(Fraction(0), 0, 2, 0)), *c.contours[1:]))),
        "must be an int", "ANSWER",
    ),
}


@needs_native
@pytest.mark.parametrize("case", sorted(DECLINES))
def test_a_decline_applies_nothing_and_the_reference_answers_or_raises(approved, case):
    changes, why, reference = DECLINES[case]
    expected = _declined(_mutated(**changes), why)
    assert reference is None or expected[0][0] == reference, expected[0]


@needs_native
def test_a_coverage_of_a_fixture_without_contours_is_declined_and_the_reference_counts_them_again(approved, captured):
    prepared, coverage, spans, state = captured[0]
    coverage = dataclasses.replace(coverage, regions=tuple(dataclasses.replace(item, contours=None) for item in coverage.regions))
    expected = _declined((prepared, coverage, spans, state), "without contours")
    assert expected[0][0] == "ANSWER", expected[0]


@needs_native
def test_a_region_without_coverage_is_declined(approved):
    prepared, coverage, spans, state = _mutated()
    second = _region("second", (LEFT,))[0]
    expected = _declined((SimpleNamespace(regions=(*prepared.regions, second)), coverage, spans, state), "REGION_WITHOUT_COVERAGE")
    assert expected[0][0] == "RAISED" and "REGION_WITHOUT_COVERAGE:second" in expected[0][2]


@needs_native
def test_a_bounded_budget_of_nothing_answers_as_the_reference(approved):
    """The signs of the simplicity of a union pay no article here (canonical radicals, no factorization): a BOUNDED budget of 0 answers on both, the
    same; an exact-layer refusal of the port (the knob below) is a decline."""

    import native_corpus as nc

    from cftuv_envelope.exact_sqrt_sum import exact_work_budget

    prepared, coverage, spans, state = _domain(_region("region", (_irrational(LEFT), _irrational(TWISTED))), _region("second", (_irrational(LEFT), _irrational(RIGHT))))
    bounded = dataclasses.replace(state, budget=nc.budget_state(exact_work_budget(stage="MATERIALIZE", domain_id="synthetic", cap=0)))
    expected = _same((prepared, coverage, spans, bounded))
    assert expected[2].budget["articles"] == bounded.budget["articles"]


@needs_native
@pytest.mark.parametrize("kind", ["unsupported", "invalid_input", "internal", "diverged", "panic"])
def test_a_forced_refusal_after_the_computation_leaves_every_state_as_it_was(approved, kind):
    call = _domain(_region("region", (_irrational(LEFT), _irrational(TWISTED))), _region("second", (_irrational(LEFT), _irrational(RIGHT))))
    mirror = cftuv_native.new_mirror()
    if kind == "panic":
        import native_corpus as nc

        from cftuv_native import materialize_w1_op

        budget, _store = nc.restore_state(call[3])
        mirror.force_refusal("panic")
        with pytest.raises(RuntimeError, match="native panic"):
            materialize_w1_op.covered_regions(mirror, *call[:3], budget)
        assert nc.capture_state(budget, None) == call[3]
    else:
        found = _port(call, mirror, kind)
        assert found[0][0] == "DECLINED", found[0]
        assert found[0][1] == ("NativeDivisionDiverged" if kind == "diverged" else "NativePortUnsupported")
        assert found[2] == call[3]
    # and the mirror answers the next call as the reference does
    expected = _reference(call)
    assert _port(call, mirror)[0] == expected[0]


# --------------------------------------------------------------------------
# the dispatcher and the verdict
# --------------------------------------------------------------------------


@needs_native
def test_the_reference_answers_by_name_when_the_port_is_not_ordered_or_stale(approved, monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import domain
    from cftuv_native import materialize_w1_op, pin

    import native_corpus as nc

    prepared, coverage, spans, state = _domain(_region("region", (LEFT, RIGHT)))
    budget, _store = nc.restore_state(state)
    # the stage not ordered: no ledger, the reference
    assert domain._native_covered(prepared, coverage, spans, budget, _Clock()) is None
    with backend.use_backend("PYTHON", materialize_backend="PYTHON"):
        assert domain._native_covered(prepared, coverage, spans, budget, _Clock()) is None
    # ordered: the port, counted as its own operation (like `station_radicals`): no W1 call, so the record of a domain is the one before the port
    clock = _Clock()
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        found = domain._native_covered(prepared, coverage, spans, budget, clock)
    assert found is not None and clock.laps == ["CONTOURS", "COALESCE"]
    assert ledger.native == {backend.COVERED_REGIONS: 1}, ledger.native
    assert ledger.record().materialize_native_calls == ledger.record().materialize_python_calls == 0 and not ledger.record().materialize_fallbacks
    # a wheel without the schema: the reference, without a word
    monkeypatch.setattr(cftuv_native, "COVERED_REGIONS_SCHEMA", 0)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert domain._native_covered(prepared, coverage, spans, budget, _Clock()) is None
    monkeypatch.setattr(cftuv_native, "COVERED_REGIONS_SCHEMA", 1)
    # a moved reference: the port is stale, the fallback named
    monkeypatch.setattr(materialize_w1_op, "COVERED_REGIONS_FUNCTIONS", (("materialize/domain.py", "_covered_regions", "0" * 64),))
    pin.refresh()
    assert materialize_w1_op.covered_regions_verdict() == ("stale", ("materialize/domain.py:_covered_regions",))
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert domain._native_covered(prepared, coverage, spans, budget, _Clock()) is None
    assert [item[:2] for item in ledger.record().materialize_fallbacks] == [("NATIVE_PORT_STALE", backend.COVERED_REGIONS)]


@needs_native
def test_the_verdict_is_a_key_of_the_native_status():
    from cftuv_native import materialize_w1_op

    found = dict(cftuv_native.native_status())[materialize_w1_op.COVERED_REGIONS_OPERATION]
    assert found == "available" or found.startswith("stale(") or found == "unsupported_python", found


def test_the_build_asks_the_port_before_the_reference():
    text = (ROOT / "kernel/src/cftuv_envelope/materialize/domain.py").read_text(encoding="utf-8").replace("\r\n", "\n")
    assert "found = _native_covered(prepared, coverage, spans, budget, clock)\n        items, stats, match = found if found is not None else _covered_regions(" in text
