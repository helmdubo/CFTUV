"""STATION_FLOWS_NATIVE_V1: `materialize.stations._flow_tables` (the runs, the edge records, the restarts, the flows, the frames and the joins of the chain
station table of a domain, with the radicals of its lengths) in Rust (`station_flows.rs`), against the reference.

From the same process state (`native_corpus.capture_state` / `restore_state`) the port and the reference give the same answer with the type of every node
(the dicts in their order, the sets with their iteration order, what the reference appends to `skips`, `unnamed` and `cuts`), the same sharing of the
lengths between the records (a new object wherever the reference makes one), the input objects reused where the reference reuses them, the same budget
articles, `SIGN_COUNTS` and canonicalization memory. A decline of the port leaves all of that as it was, and the reference then answers or raises by its own
name. An exhausted budget and a negative length are the reference's outcomes (STATION_FLOWS_ORACLE_OUTCOMES_V1): the port raises the same exception after
the same effects, with no fallback. Sources: every `_flow_tables` call of kernel fixtures, the whole station table of those fixtures under both stages,
synthetic chains that show each outcome (one run, bends, edges against the use, a restart, a zero edge, a flow of two uses, a closed flow, a closed chain,
every skip, irrational lengths, repeated radicands), a mutation for every decline, every cap of a costly metric, the reference's texts read live and a
second thread on the same session.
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
    cftuv_native is None or getattr(cftuv_native, "STATION_FLOWS_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без STATION_FLOWS_NATIVE_V1)"
)

#: Kernel fixtures whose station tables have runs, bends, flows and skips.
FIXTURES = (
    ("building_patch89_fold_miter_v1", "decal_request_density1.json"),
    ("sagging_wall_rung_chord_v1", "decal_request_alpha_0.4.json"),
    ("mesh2_patch0_cut_fans_v1", "decal_request.json"),
    ("building_002_weighted_normals_v1", "decal_request.json"),
    ("wall_noise_top_rung_clip_v1", "decal_request.json"),
)


def _lengths_and_inputs(answer, call):
    """The sharing of the lengths (`s_origin`, `inverse_length`, the values of `joins`) as first-seen numbers, and whether the records hold the input
    objects (the nodes, names and ids of the loop edges, the lineage tuple shared by the runs of a use)."""

    runs, edges, _restarted, _flow_of_run, _frame_of_run, joins = answer[:6]
    numbers: dict = {}
    sharing = []
    for run in runs.values():
        for value in (run.s_origin, run.inverse_length):
            sharing.append(numbers.setdefault(id(value), len(numbers)))
    for value in joins.values():
        sharing.append(numbers.setdefault(id(value), len(numbers)))
    lineage = {}
    for run in runs.values():
        lineage.setdefault(run.chain_use_id, set()).add(id(run.lineage_ids))
    inputs = {id(item) for loop_edges in call[2].values() for edge in loop_edges for item in (edge.start, edge.end, edge.region_id, edge.key, edge.chain_id, edge.physical_edge_id)}
    reused = all(id(record.start) in inputs and id(record.end) in inputs and id(record.chain_id) in inputs and id(record.physical_edge_id) in inputs for record in edges.values())
    reused = reused and all(id(slot[0]) in inputs and id(slot[1]) in inputs for slot in edges)
    return sharing, reused and all(len(ids) == 1 for ids in lineage.values())


def _view(answer, call):
    import native_corpus as nc

    from cftuv_envelope.materialize import stations

    runs, edges, restarted, flow_of_run, frame_of_run, joins, skips, unnamed, cuts = answer
    if isinstance(unnamed, list):
        # the port answers what the reference adds to its set, in its order; the table updates its set with it, as the reference does
        unnamed, added = set(), unnamed
        unnamed.update(added)
    constants =(stations.SKIP_USE_NOT_IN_SNAPSHOT, stations.SKIP_USE_EDGE_VERTEX_UNNAMED, stations.SKIP_USE_EDGE_PAIR_UNRESOLVED)
    return (
        nc.canonical((runs, edges, flow_of_run, frame_of_run, joins, skips, cuts)),
        nc.canonical(restarted), list(restarted), nc.canonical(unnamed), list(unnamed),
        _lengths_and_inputs(answer, call),
        # a skip names its reason by the module's constant, as the reference appends it
        [any(reason is constant for constant in constants) for _use_id, reason in skips],
    )


def _reference(call):
    import native_corpus as nc

    from cftuv_envelope.materialize import stations

    context, uses, by_use, flows, gram, state = call
    budget, _store = nc.restore_state(state)
    skips, unnamed, cuts = [], set(), []
    try:
        found = stations._flow_tables(context, uses, by_use, flows, gram, budget, skips, unnamed, cuts)
        found = ("ANSWER", _view((*found, skips, unnamed, cuts), call))
    except Exception as raised:  # noqa: BLE001 - the reference's outcome is the answer
        found = ("RAISED", type(raised).__name__, str(raised))
    return found, nc.capture_state(budget, None)


def _port(call, mirror=None, forced=None):
    import native_corpus as nc

    from cftuv_native import materialize_w1_op

    context, uses, by_use, flows, gram, state = call
    budget, _store = nc.restore_state(state)
    mirror = cftuv_native.default_mirror() if mirror is None else mirror
    if forced is not None:
        mirror.force_refusal(forced)
    try:
        found = materialize_w1_op.station_flows(mirror, context, uses, by_use, flows, gram, budget)
    except cftuv_native.NATIVE_REFUSALS as refused:
        return ("DECLINED", type(refused).__name__, str(refused)), nc.capture_state(budget, None)
    except Exception as raised:  # noqa: BLE001 - an outcome of the reference, raised by the port
        return ("RAISED", type(raised).__name__, str(raised)), nc.capture_state(budget, None)
    return ("ANSWER", _view(found, call)), nc.capture_state(budget, None)


def _same(call):
    """The port answers as the reference does, from the same state; returns the reference's outcome."""

    expected = _reference(call)
    found = _port(call)
    assert expected[0][0] == "ANSWER", expected[0]
    assert found[0][0] == "ANSWER", found[0]
    assert found[0] == expected[0]
    assert found[0][1][5][1], "the records do not reuse the input objects"
    assert found[1] == expected[1]
    return expected


def _declined(call, why):
    """The port declines with `why` in its text and moves nothing; the reference then answers or raises on the same state."""

    found = _port(call)
    assert found[0][0] == "DECLINED" and found[0][1] == "NativePortUnsupported", found[0]
    assert why in found[0][2], found[0][2]
    assert found[1] == call[5], "a decline of the port moved the process state"
    return _reference(call)


@pytest.fixture
def approved():
    """The port runs on this interpreter (no digest of the reference guards it at run time: these tests and the wheel-free
    `test_station_flows_reference_is_the_ported_one` of `tests/test_architecture.py` are its guard, in CI)."""

    from cftuv_native import pin

    if not pin.python_supported():
        pytest.skip("the native station flows need the CPython floor of the ports")


# --------------------------------------------------------------------------
# the fixtures
# --------------------------------------------------------------------------


def _fixture(name, request_name):
    import cftuv_envelope as kernel

    folder = ROOT / "kernel" / "fixtures" / name
    snapshot = kernel.AnalysisSnapshotCodecV1.loads((folder / "analysis_snapshot.json").read_bytes())
    request = kernel.DecalRequestCodecV1.loads((folder / request_name).read_bytes())
    return snapshot, request


def _captured():
    """`(context, uses, by_use, flows, gram, state before)` of every `_flow_tables` call of the fixtures' station tables under the PYTHON stage."""

    import native_corpus as nc

    from cftuv_envelope import backend
    from cftuv_envelope.exact_sqrt_sum import isolated_factorization_memory
    from cftuv_envelope.materialize import stations
    from cftuv_envelope.wavefront import prepare_conveyor

    calls = []
    real = stations._flow_tables

    def capture(context, uses, by_use, flows, gram, budget, skips, unnamed, cuts):
        calls.append((context, uses, by_use, flows, gram, nc.capture_state(budget, None)))
        return real(context, uses, by_use, flows, gram, budget, skips, unnamed, cuts)

    stations._flow_tables = capture
    try:
        for name, request_name in FIXTURES:
            prepared = prepare_conveyor(*_fixture(name, request_name))
            with backend.use_backend("PYTHON", materialize_backend="PYTHON"), isolated_factorization_memory():
                stations.chain_station_table(prepared, _budget(10**12))
    finally:
        stations._flow_tables = real
    return calls


def _budget(cap=None):
    from cftuv_envelope.exact_sqrt_sum import exact_work_budget

    return exact_work_budget(stage="MATERIALIZE", domain_id="synthetic", **({} if cap is None else {"cap": cap}))


@pytest.fixture(scope="module")
def captured():
    if cftuv_native is None:
        pytest.skip("cftuv_native не собрано")
    return _captured()


@needs_native
def test_every_call_of_the_fixtures_is_the_references(approved, captured):
    import native_corpus as nc

    from cftuv_envelope.materialize import stations

    assert len(captured) == len(FIXTURES)
    runs = edges = flows = 0
    for call in captured:
        _same(call)
        budget, _store = nc.restore_state(call[5])
        found = stations._flow_tables(*call[:5], budget, [], set(), [])
        runs += len(found[0])
        edges += len(found[1])
        flows += len(found[3])
    assert runs >= 40 and edges >= 80, (runs, edges)


@needs_native
@pytest.mark.parametrize("fixture", FIXTURES, ids=[name for name, _ in FIXTURES])
def test_the_station_table_under_the_native_stage_is_the_references(approved, fixture, monkeypatch):
    """`chain_station_table` asks the port (one call, its own operation, no W1 call, no fallback) and the table is the reference's: every field (those
    outside the dataclass comparison too), the counters, the skips, and the budget articles, sign counts and memory it leaves."""

    import native_corpus as nc

    from cftuv_envelope import backend
    from cftuv_envelope.exact_sqrt_sum import isolated_factorization_memory
    from cftuv_envelope.materialize import stations
    from cftuv_envelope.wavefront import prepare_conveyor

    ported = []
    real = cftuv_native.station_flows
    monkeypatch.setattr(cftuv_native, "station_flows", lambda *arguments: ported.append(1) or real(*arguments))
    found = {}
    for stage in ("PYTHON", "NATIVE"):
        prepared = prepare_conveyor(*_fixture(*fixture))
        with backend.use_backend("PYTHON", materialize_backend=stage) as ledger, isolated_factorization_memory():
            budget = _budget(10**12)
            before = nc.capture_state(budget, None)
            table = stations.chain_station_table(prepared, budget)
            state = nc.capture_state(budget, None)
        fields = {item.name: getattr(table, item.name) for item in dataclasses.fields(table)}
        # `SIGN_COUNTS` is a process counter: what the table spent of it
        signs = {key: value - before.sign_counts.get(key, 0) for key, value in state.sign_counts.items()}
        found[stage] = (nc.canonical(fields), list(table.unnamed_chain_ids), list(table.restart_chain_ids), state.budget, signs, state.squarefree)
        if stage == "NATIVE":
            record = ledger.record()
            assert ledger.native.get(backend.STATION_FLOWS) == 1, ledger.native
            assert record.materialize_native_calls == record.materialize_python_calls == 0 and not record.materialize_fallbacks, record
    assert ported == [1]
    assert found["NATIVE"] == found["PYTHON"]


# --------------------------------------------------------------------------
# synthetic chains: every outcome of the flow loop
# --------------------------------------------------------------------------


@dataclasses.dataclass(frozen=True)
class _ChainId:
    value: str


def _named(value):
    return SimpleNamespace(value=value)


class _Context:
    """What `_flow_tables` reads of a `ReferenceContextV1`: the chains by id and the directed vertices of a use."""

    def __init__(self, chains, vertices):
        self.chains_by_id = chains
        self._vertices = vertices

    def directed_chain_vertices(self, chain_use):
        return tuple(_named(name) for name in self._vertices[chain_use.chain_use_id.value])


#: The Gram matrix of a map that is not orthonormal: the lengths are irrational.
GRAM = (Fraction(2), Fraction(1, 3), Fraction(5, 7))


def _use(name, nodes, *, chain=None, names=None, against=False, drop=(), closed=False, lineage=("lin:b", "lin:a"), region="region"):
    """A use `name` of the chain `chain` along the lattice `nodes` (vertices `names`, `v0, v1, ...` by default): its loop edges (in the loop's order: the
    last first, every one reversed when `against`, without the positions in `drop`), its chain use, its chain and its directed vertices."""

    chain = chain or f"chain:{name}"
    names = list(names or (f"{name}.v{index}" for index in range(len(nodes))))
    count = len(nodes) if closed else len(nodes) - 1
    edges = []
    for index in range(count):
        if index in drop:
            continue
        start, end = tuple(nodes[index]), tuple(nodes[(index + 1) % len(nodes)])
        first, second = names[index], names[(index + 1) % len(names)]
        if against:
            start, end, first, second = end, start, second, first
        edges.append(stations_module()._LoopEdge(region, (*start, *end), start, end, first, second, chain, name, f"edge:{name}:{index}"))
    edges.reverse()
    chain_use = SimpleNamespace(chain_use_id=_named(name), physical_chain_id=_ChainId(chain))
    record = SimpleNamespace(is_closed=closed, source_lineage=tuple(_named(item) for item in lineage))
    return edges, chain_use, record, names


def stations_module():
    from cftuv_envelope.materialize import stations

    return stations


def _call(*specs, flows=None, gram=GRAM, budget=None, missing=(), vertices=None):
    """`(context, uses, by_use, flows, gram, state)` of the uses `specs` (`_use` results), one flow per use unless `flows` is given; the uses named in `missing`
    are not in the snapshot."""

    import native_corpus as nc

    from cftuv_envelope.exact_sqrt_sum import isolated_factorization_memory

    by_use, uses, chains, directed = {}, {}, {}, {}
    for edges, chain_use, chain, names in specs:
        name = chain_use.chain_use_id.value
        by_use[name] = edges
        if name not in missing:
            uses[name] = chain_use
        chains[chain_use.physical_chain_id] = chain
        directed[name] = names
    directed.update(vertices or {})
    flows = [([name], False) for name in by_use] if flows is None else flows
    with isolated_factorization_memory():
        state = nc.capture_state(_budget() if budget is None else budget, None)
    return _Context(chains, directed), uses, by_use, flows, gram, state


STRAIGHT = ((0, 0), (1, 0), (2, 0), (3, 0))
BEND = ((0, 0), (2, 0), (2, 3), (5, 3), (5, 4))
SQUARE = ((0, 0), (4, 0), (4, 4), (0, 4))

SYNTHETIC = {
    "one run": lambda: _call(_use("u1", STRAIGHT)),
    "bends": lambda: _call(_use("u1", BEND)),
    "against the use": lambda: _call(_use("u1", BEND, against=True)),
    "a restart": lambda: _call(_use("u1", BEND, drop=(1,))),
    "a restart at the start": lambda: _call(_use("u1", BEND, drop=(0,))),
    "a zero edge": lambda: _call(_use("u1", ((0, 0), (2, 0), (2, 0), (2, 3)))),
    "a closed chain": lambda: _call(_use("u1", SQUARE, closed=True)),
    "a flow of two uses": lambda: _call(
        _use("u1", BEND, chain="chain:c", names=("a", "b", "c", "d", "e")), _use("u2", ((5, 4), (7, 4), (7, 6)), chain="chain:c2", names=("e", "f", "g")),
        flows=[(["u1", "u2"], False)],
    ),
    "a flow broken by a restart": lambda: _call(
        _use("u1", BEND, names=("a", "b", "c", "d", "e")), _use("u2", ((5, 4), (7, 4), (7, 6), (9, 6)), names=("e", "f", "g", "h"), drop=(0,)),
        flows=[(["u1", "u2"], False)],
    ),
    "a closed flow": lambda: _call(
        _use("u1", ((0, 0), (4, 0), (4, 4)), names=("a", "b", "c")), _use("u2", ((4, 4), (0, 4), (0, 0)), names=("c", "d", "a")),
        flows=[(["u1", "u2"], True)],
    ),
    "a use not in the snapshot": lambda: _call(_use("u1", BEND), _use("u2", STRAIGHT), missing=("u1",)),
    "a flow through a use not in the snapshot": lambda: _call(
        _use("u1", BEND, names=("a", "b", "c", "d", "e")), _use("u2", ((5, 4), (7, 4)), names=("e", "f")), _use("u3", ((7, 4), (7, 9)), names=("f", "g")),
        flows=[(["u1", "u2", "u3"], False)], missing=("u2",),
    ),
    "an unnamed vertex": lambda: _call(_use("u1", BEND, names=("a", "b", None, "d", "e")), _use("u2", STRAIGHT), vertices={"u1": ("a", "b", "c", "d", "e")}),
    "an ambiguous pair": lambda: _call(_use("u1", STRAIGHT, names=("a", "b", "a", "b")), _use("u2", BEND)),
    "an edge outside the vertices of its chain": lambda: _call(_use("u1", STRAIGHT), vertices={"u1": ("u1.v0", "u1.v1")}),
    "an edge twice in the loop": lambda: (lambda call: _replaced(call, by_use={"u1": [*call[2]["u1"], call[2]["u1"][0]]}))(_call(_use("u1", BEND))),
    "repeated radicands": lambda: _call(_use("u1", STRAIGHT), _use("u2", ((0, 5), (1, 5), (2, 5))), _use("u3", ((0, 0), (0, 3), (1, 3)))),
    "a rational metric": lambda: _call(_use("u1", BEND), gram=(Fraction(1), Fraction(0), Fraction(1))),
    "nothing": lambda: _call(),
}


@needs_native
@pytest.mark.parametrize("case", sorted(SYNTHETIC))
def test_every_outcome_of_the_flow_loop_is_the_references(approved, case):
    _same(SYNTHETIC[case]())


@needs_native
def test_the_synthetic_chains_show_what_they_claim(approved):
    import native_corpus as nc

    from cftuv_envelope.materialize import stations

    def table(case):
        call = SYNTHETIC[case]()
        budget, _store = nc.restore_state(call[5])
        skips, unnamed, cuts = [], set(), []
        return (*stations._flow_tables(*call[:5], budget, skips, unnamed, cuts), skips, unnamed, cuts)

    assert len(table("one run")[0]) == 1 and len(table("bends")[0]) == 4
    assert table("a restart")[2] == {"chain:u1"} and table("a restart at the start")[2] == {"chain:u1"}
    flow = table("a flow of two uses")
    assert len(flow[5]) == 1 and set(flow[3].values()) == {"flow:u1"}
    assert len(table("a flow broken by a restart")[5]) == 0
    closed = table("a closed flow")
    assert closed[8] == [("flow:u1", "u2", "u1", "chain:u1")] and set(closed[4].values()) == {"flow:u1@opening", "flow:u1"}
    assert [reason for _where, reason in table("a use not in the snapshot")[6]] == ["CHAIN_USE_NOT_IN_SNAPSHOT"]
    assert [reason for _where, reason in table("an unnamed vertex")[6]] == ["USE_EDGE_VERTEX_UNNAMED"]
    assert [reason for _where, reason in table("an ambiguous pair")[6]] == ["USE_EDGE_PAIR_UNRESOLVED"]
    assert [reason for _where, reason in table("an edge outside the vertices of its chain")[6]] == ["USE_EDGE_PAIR_UNRESOLVED"]
    assert [reason for _where, reason in table("an edge twice in the loop")[6]] == ["USE_EDGE_PAIR_UNRESOLVED"]
    zero = table("a zero edge")
    assert any(not run.inverse_length.terms for run in zero[0].values())


def _replaced(call, **changes):
    context, uses, by_use, flows, gram, state = call
    found = {"context": context, "uses": uses, "by_use": by_use, "flows": flows, "gram": gram, "state": state}
    found.update(changes)
    return found["context"], found["uses"], found["by_use"], found["flows"], found["gram"], found["state"]


def _edges_with(call, **fields):
    return {name: [dataclasses.replace(edge, **fields) for edge in edges] for name, edges in call[2].items()}


#: `case: (call, the text of the decline, the reference's outcome)`.
DECLINES = {
    "a closed flow whose first use is not in the snapshot": (
        lambda: _call(_use("u1", BEND), missing=("u1",), flows=[(["u1"], True)]), "closed flow whose first use", "RAISED",
    ),
    "a chain the context does not hold": (lambda: _replaced(_call(_use("u1", BEND)), context=_Context({}, {"u1": ("u1.v0",)})), "chain the context does not hold", "RAISED"),
    "a closed chain without vertices": (lambda: _call(_use("u1", SQUARE, closed=True), vertices={"u1": ()}), "closed chain without vertices", "RAISED"),
    "a use without loop edges": (lambda: _call(_use("u1", BEND), flows=[(["u1", "u9"], False)]), "without loop edges", "RAISED"),
    "an empty flow": (lambda: _call(_use("u1", BEND), flows=[([], False)]), "an empty flow", "RAISED"),
    "a Gram entry that is an int": (lambda: _call(_use("u1", BEND), gram=(1, Fraction(0), Fraction(1))), "a Gram entry must be a Fraction", "ANSWER"),
    "a node of Fractions": (
        lambda: (lambda call: _replaced(call, by_use=_edges_with(call, start=(Fraction(0), Fraction(0)))))(_call(_use("u1", STRAIGHT))), "must be an int", "ANSWER",
    ),
    "a vertex name that is not a str": (lambda: _call(_use("u1", BEND), vertices={"u1": (0, 1, 2, 3, 4)}), "a vertex id value must be a str", "ANSWER"),
    "flows that are a tuple": (lambda: (lambda call: _replaced(call, flows=tuple(call[3])))(_call(_use("u1", BEND))), "the flows must be a list", "ANSWER"),
    "a use id that is a str subclass": (
        lambda: (lambda call: _replaced(call, flows=[([_Text("u1")], False)]))(_call(_use("u1", BEND))), "a use id of a flow must be a str", "ANSWER",
    ),
}


class _Text(str):
    """A use id the port does not read (not exactly a `str`)."""


@needs_native
@pytest.mark.parametrize("case", sorted(DECLINES))
def test_every_input_the_reference_raises_on_or_the_port_does_not_read_is_declined(approved, case):
    make, why, reference = DECLINES[case]
    expected = _declined(make(), why)
    assert expected[0][0] == reference, expected[0]


def _raised_as_the_reference(call):
    """The port raises the reference's exception (type and text) and leaves the reference's effects; returns the outcome."""

    expected = _reference(call)
    found = _port(call)
    assert found == expected, (found[0], expected[0])
    return expected


#: A metric whose radicals cost (`1000003 * 1000033` is a product of two primes past the trial division).
COSTLY_GRAM = (Fraction(2), Fraction(0), Fraction(1000003 * 1000033))


@needs_native
def test_a_negative_length_is_the_references_exception_after_its_effects(approved):
    """STATION_FLOWS_ORACLE_OUTCOMES_V1: the first radicand is negative: `NegativeRadicandError` of the reference, raised by the port, nothing declined."""

    expected = _raised_as_the_reference(_call(_use("u1", BEND), gram=(Fraction(-1), Fraction(0), Fraction(-1))))
    assert expected[0][:2] == ("RAISED", "NegativeRadicandError"), expected[0]


@needs_native
def test_an_exhausted_budget_is_the_references_exception_at_every_cap(approved):
    """STATION_FLOWS_ORACLE_OUTCOMES_V1: at every cap from 0 to 500 the port raises what the reference raises (or answers what it answers), with the same
    budget articles, sign counts and memory; the dispatcher lets the exception through without a fallback."""

    import native_corpus as nc

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import stations

    raised = answered = 0
    for cap in range(0, 501):
        call = _call(_use("u1", BEND), _use("u2", ((0, 0), (3, 7), (11, 13), (1013, 2027))), gram=COSTLY_GRAM, budget=_budget(cap))
        expected = _raised_as_the_reference(call)
        if expected[0][0] == "RAISED":
            assert expected[0][1] == "ExactCanonicalizationWorkBudgetExhausted", (cap, expected[0])
            raised += 1
        else:
            answered += 1
    assert raised >= 100, (raised, answered)
    call = _call(_use("u1", BEND), _use("u2", ((0, 0), (3, 7), (11, 13), (1013, 2027))), gram=COSTLY_GRAM, budget=_budget(0))
    expected = _reference(call)
    budget, _store = nc.restore_state(call[5])
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        with pytest.raises(Exception) as caught:
            stations._native_flows(*call[:5], budget)
    assert ("RAISED", type(caught.value).__name__, str(caught.value)) == expected[0]
    assert nc.capture_state(budget, None) == expected[1]
    # an outcome of the reference is no fallback (and, raised, no answer of the port is counted)
    assert not ledger.fallbacks and not ledger.record().materialize_fallbacks, ledger.record()


@needs_native
def test_the_texts_of_the_records_are_the_references_constants_read_live(approved, monkeypatch):
    """The port takes `OPENING_FRAME_SUFFIX` and the `SKIP_USE_*` of the reference at the call: changed, the port follows, and a skip holds the very object."""

    from cftuv_envelope.materialize import stations

    monkeypatch.setattr(stations, "OPENING_FRAME_SUFFIX", "#open-" + "ing")
    monkeypatch.setattr(stations, "SKIP_USE_NOT_IN_SNAPSHOT", "".join(("NOT_", "IN_", "THIS_", "SNAPSHOT")))
    monkeypatch.setattr(stations, "SKIP_USE_EDGE_PAIR_UNRESOLVED", "".join(("PAIR_", "NOT_", "FOUND")))
    for case in ("a closed flow", "a use not in the snapshot", "an ambiguous pair"):
        call = SYNTHETIC[case]()
        _same(call)
        found = _port(call)
        assert all(found[0][1][6]), "a skip does not hold the reference's constant"
    context, uses, by_use, flows, gram, state = SYNTHETIC["a closed flow"]()
    import native_corpus as nc

    from cftuv_native import materialize_w1_op

    budget, _store = nc.restore_state(state)
    answer = materialize_w1_op.station_flows(cftuv_native.default_mirror(), context, uses, by_use, flows, gram, budget)
    assert set(answer[4].values()) == {"flow:u1#open-ing", "flow:u1"}
    budget, _store = nc.restore_state(SYNTHETIC["a use not in the snapshot"]()[5])
    skips = materialize_w1_op.station_flows(cftuv_native.default_mirror(), *SYNTHETIC["a use not in the snapshot"]()[:5], budget)[6]
    assert [reason for _use_id, reason in skips] == ["NOT_IN_THIS_SNAPSHOT"] and skips[0][1] is stations.SKIP_USE_NOT_IN_SNAPSHOT


@needs_native
def test_the_texts_must_be_exact_strings(approved, monkeypatch):
    from cftuv_envelope.materialize import stations

    monkeypatch.setattr(stations, "OPENING_FRAME_SUFFIX", _Text("@opening"))
    call = SYNTHETIC["a closed flow"]()
    found = _port(call)
    assert found[0][:2] == ("DECLINED", "NativePortUnsupported") and "a text of the reference must be a str" in found[0][2], found[0]
    assert found[1] == call[5]


@needs_native
def test_the_ports_hold_the_native_lock(approved):
    """The extension releases the GIL around the radicals (and around the merges of `covered_regions`): both shims run under `cost.NATIVE_LOCK`, so a call of
    another thread on the same session waits."""

    from cftuv_native import cost, materialize_w1_op

    assert hasattr(materialize_w1_op.station_flows, "__wrapped__") and hasattr(materialize_w1_op.covered_regions, "__wrapped__")
    import native_corpus as nc

    mirror = cftuv_native.new_mirror()
    unguarded = []
    session = mirror._session

    class Spy:
        def __getattr__(self, name):
            member = getattr(session, name)
            if not callable(member):
                return member

            def spied(*arguments, **keywords):
                if not cost.NATIVE_LOCK._is_owned():
                    unguarded.append(name)
                return member(*arguments, **keywords)

            return spied

    mirror._session = Spy()
    call = SYNTHETIC["bends"]()
    budget, _store = nc.restore_state(call[5])
    materialize_w1_op.station_flows(mirror, *call[:5], budget)
    assert not unguarded, unguarded


@needs_native
def test_a_second_thread_on_the_session_meets_no_unnamed_error_and_the_answer_is_the_one_alone(approved):
    """A long call of the port in one thread and the native radicals in another (the review's `p5_threads`): no `RuntimeError` of a borrowed session, and
    the port answers what it answers alone."""

    import random
    import threading

    import native_corpus as nc

    from cftuv_native import materialize_w1_op

    rng = random.Random(5)
    nodes = [(0, 0)]
    for _ in range(400):
        nodes.append((nodes[-1][0] + rng.randint(1, 60), nodes[-1][1] + rng.randint(1, 60)))
    gram = (Fraction(1000000007 * 998244353), Fraction(0), Fraction(1000000009 * 999999937))
    context, uses, by_use, flows, gram, state = _call(_use("u1", nodes), gram=gram, budget=_budget(10**13))
    budget, _store = nc.restore_state(state)
    alone = nc.canonical(materialize_w1_op.station_flows(cftuv_native.default_mirror(), context, uses, by_use, flows, gram, budget)[:2])
    budget, _store = nc.restore_state(state)
    found: dict = {}
    seen: dict = {}

    def first():
        try:
            found["answer"] = materialize_w1_op.station_flows(cftuv_native.default_mirror(), context, uses, by_use, flows, gram, budget)
        except BaseException as error:  # noqa: BLE001 - the outcome is what the test reads
            found["error"] = f"{type(error).__name__}: {error}"

    def second():
        other = _budget(10**9)
        count = 0
        while thread.is_alive() and count < 2000:
            count += 1
            try:
                cftuv_native.radicals([Fraction(1000003 + 2 * count)], other)
                key = "ok"
            except BaseException as error:  # noqa: BLE001 - the outcome is what the test reads
                key = f"{type(error).__name__}: {str(error)[:120]}"
            seen[key] = seen.get(key, 0) + 1

    thread = threading.Thread(target=first)
    helper = threading.Thread(target=second)
    thread.start()
    helper.start()
    thread.join()
    helper.join()
    assert "error" not in found, found["error"]
    assert nc.canonical(found["answer"][:2]) == alone
    assert set(seen) <= {"ok"}, seen
    _same(SYNTHETIC["bends"]())


@needs_native
def test_record_classes_the_port_does_not_build_are_declined_before_the_call(approved, monkeypatch):
    from cftuv_envelope.materialize import stations

    call = _call(_use("u1", BEND))
    monkeypatch.setattr(stations, "StationEdgeV1", lambda **fields: SimpleNamespace(**fields))
    found = _port(call)
    assert found[0][:2] == ("DECLINED", "NativePortUnsupported") and "record classes" in found[0][2], found[0]
    assert found[1] == call[5]


@needs_native
@pytest.mark.parametrize("kind", ["unsupported", "invalid_input", "internal", "diverged", "panic"])
def test_a_forced_refusal_after_the_computation_leaves_every_state_as_it_was(approved, kind):
    call = _call(_use("u1", BEND), _use("u2", STRAIGHT))
    mirror = cftuv_native.new_mirror()
    if kind == "panic":
        import native_corpus as nc

        from cftuv_native import materialize_w1_op

        budget, _store = nc.restore_state(call[5])
        mirror.force_refusal("panic")
        with pytest.raises(RuntimeError, match="native panic"):
            materialize_w1_op.station_flows(mirror, *call[:5], budget)
        assert nc.capture_state(budget, None) == call[5]
    else:
        found = _port(call, mirror, kind)
        assert found[0][0] == "DECLINED", found[0]
        assert found[0][1] == ("NativeDivisionDiverged" if kind == "diverged" else "NativePortUnsupported")
        assert found[1] == call[5]
    # and the mirror answers the next call as the reference does
    assert _port(call, mirror)[0] == _reference(call)[0]


# --------------------------------------------------------------------------
# the dispatcher and the source
# --------------------------------------------------------------------------


@needs_native
def test_the_reference_answers_by_name_when_the_port_is_not_ordered_or_declines(approved, monkeypatch):
    import native_corpus as nc

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import stations

    context, uses, by_use, flows, gram, state = _call(_use("u1", BEND))
    budget, _store = nc.restore_state(state)
    # the stage not ordered: no ledger, the reference
    assert stations._native_flows(context, uses, by_use, flows, gram, budget) is None
    with backend.use_backend("PYTHON", materialize_backend="PYTHON"):
        assert stations._native_flows(context, uses, by_use, flows, gram, budget) is None
    # ordered: the port, counted as its own operation (like `station_radicals`): no W1 call, so the record of a domain is the one before the port
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        found = stations._native_flows(context, uses, by_use, flows, gram, budget)
    assert found is not None and len(found) == 9
    assert ledger.native == {backend.STATION_FLOWS: 1}, ledger.native
    assert ledger.record().materialize_native_calls == ledger.record().materialize_python_calls == 0 and not ledger.record().materialize_fallbacks
    # no flow: nothing to ask
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert stations._native_flows(context, uses, by_use, [], gram, budget) is None
    assert not ledger.native
    # a wheel without the schema: the reference, without a word
    monkeypatch.setattr(cftuv_native, "STATION_FLOWS_SCHEMA", 0)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert stations._native_flows(context, uses, by_use, flows, gram, budget) is None
    assert not ledger.native and not ledger.fallbacks
    monkeypatch.setattr(cftuv_native, "STATION_FLOWS_SCHEMA", 1)
    # a decline of the port: the reference answers, the fallback named as a W1 fallback
    monkeypatch.setattr(stations, "StationEdgeV1", lambda **fields: SimpleNamespace(**fields))
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert stations._native_flows(context, uses, by_use, flows, gram, budget) is None
    assert [item[:2] for item in ledger.record().materialize_fallbacks] == [("NATIVE_PORT_UNSUPPORTED", backend.STATION_FLOWS)]


def test_the_station_table_asks_the_port_before_the_reference():
    text = (ROOT / "kernel/src/cftuv_envelope/materialize/stations.py").read_text(encoding="utf-8").replace("\r\n", "\n")
    body = text.split("def chain_station_table(", 1)[1].split("\ndef ", 1)[0]
    assert body.count("_native_flows(context, uses, by_use, flows, gram, budget)") == 1
    assert body.count("_flow_tables(context, uses, by_use, flows, gram, budget, skips, unnamed, cuts)") == 1
    assert body.index("_native_flows(") < body.index("_flow_tables(")
