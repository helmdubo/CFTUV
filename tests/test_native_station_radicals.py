"""STATION_RADICALS_NATIVE_V1: the radicals of the chain station table in ONE native cost script that stops at its first failure
(`cftuv-core/src/session.rs::OPTION_STOP_AT_FAILURE`, `cftuv_native.radicals`), against the reference loop `stations._station_radicals`.

The contract: the same values in the same order (coefficient types included), the same canonicalization memory (ordered), the same budget articles and
sign counts, the same exception after the effects of the radicals before it and of the failing one, nothing after it; and the same station table with
the dispatcher on and off. An older wheel (no `STATION_RADICALS_SCHEMA`) and the PYTHON backend run the reference loop by rule, no fallback named.
"""

from __future__ import annotations

import sys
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

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "STATION_RADICALS_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без STATION_RADICALS_SCHEMA)"
)

#: Synthetic radicands as the station table asks them (`|d|^2` of a lattice edge in a Gram metric and its inverse): squares, fractions, repeats, and
#: semiprimes the Pollard-Brent step has to split (the memory and the price of a repeat differ from the first time).
RADICANDS = (
    Fraction(4), Fraction(2), Fraction(1, 2), Fraction(25, 9), Fraction(2), Fraction(18, 7), Fraction(7, 18),
    Fraction(1_000_003 * 1_000_033), Fraction(1, 1_000_003 * 1_000_033), Fraction(3 * 104_729 ** 2, 5), Fraction(999_983 * 1_000_037, 11),
)


def _sum(value):
    return tuple((radicand, type(coefficient).__name__, coefficient) for radicand, coefficient in value.terms)


def _state():
    from cftuv_envelope import exact_sqrt_sum as exact

    return (
        dict(exact.SIGN_COUNTS), list(exact._KNOWN_PRIMES), list(exact._FACTORIZATION_MEMO.items()), list(exact._SQUAREFREE_MEMO.items()),
        list(exact._PRIME_SUPPORT_MEMO.items()),
    )


def _budget(cap):
    from cftuv_envelope.exact_sqrt_sum import ExactWorkBudgetModeV1, ExactWorkBudgetV1

    return ExactWorkBudgetV1(mode=ExactWorkBudgetModeV1.BOUNDED, cap=cap, stage="TEST")


def _run(function, radicands, cap):
    """`(answer or exception, budget articles, memory)` of one run on a cold memory."""

    from cftuv_envelope.exact_sqrt_sum import isolated_factorization_memory

    budget = None if cap is False else _budget(cap)
    with isolated_factorization_memory():
        try:
            answer = ("answer", tuple(_sum(value) for value in function(radicands, budget)))
        except Exception as raised:  # noqa: BLE001 - the oracle's outcome is part of the answer
            answer = (type(raised).__name__, str(raised))
        return answer, None if budget is None else budget.spent_by_article(), _state()


@needs_native
def test_the_radicals_are_the_reference_loops_values_memory_and_price():
    from cftuv_envelope.materialize.stations import _station_radicals

    for cap in (False, 10**12):
        expected = _run(_station_radicals, RADICANDS, cap)
        assert expected[0][0] == "answer"
        assert _run(cftuv_native.radicals, RADICANDS, cap) == expected


@needs_native
def test_an_exhaustion_stops_the_script_where_the_loop_stops():
    from cftuv_envelope.materialize.stations import _station_radicals

    full = _run(_station_radicals, RADICANDS, 10**12)
    spent = sum(full[1])
    stopped = set()
    # every cap below the whole price stops the loop at some radical: the native script stops at the same one, with the same text and the same effects
    for cap in sorted({0, 1, spent // 7, spent // 3, spent // 2, spent - 1}):
        expected = _run(_station_radicals, RADICANDS, cap)
        assert expected[0][0] == "ExactCanonicalizationWorkBudgetExhausted", (cap, expected[0])
        assert _run(cftuv_native.radicals, RADICANDS, cap) == expected
        stopped.add(expected[0][1])
    assert len(stopped) >= 2, "the caps stopped the loop at one radical only: the test would prove little"


@needs_native
def test_a_negative_radicand_is_the_loops_exception_after_the_radicals_before_it():
    from cftuv_envelope.materialize.stations import _station_radicals

    radicands = (*RADICANDS[:4], Fraction(-3), *RADICANDS[4:])
    expected = _run(_station_radicals, radicands, 10**12)
    assert expected[0][0] == "NegativeRadicandError"
    assert _run(cftuv_native.radicals, radicands, 10**12) == expected


def _tables(backend_name):
    """The chain station tables of the kernel's field fixtures under `backend_name`, with the budget each one spent and the memory after it."""

    import materialize_factories as factories

    from cftuv_envelope import backend
    from cftuv_envelope.exact_sqrt_sum import isolated_factorization_memory
    from cftuv_envelope.materialize.stations import chain_station_table
    from cftuv_envelope.wavefront import prepare_conveyor

    found = []
    with backend.use_backend("PYTHON", materialize_backend=backend_name) as ledger:
        for name in ("building_002_full_selection_v1", "mesh2_patch0_cut_fans_v1", "sagging_wall_convex_partition_v1", "wall_noise_top_rung_clip_v1"):
            snapshot, request = factories.load_fixture(name)
            prepared = prepare_conveyor(snapshot, request)
            with isolated_factorization_memory():
                budget = _budget(10**12)
                signs = _state()[0]
                table = chain_station_table(prepared, budget)
                runs = tuple(
                    (key, _sum(run.s_origin), _sum(run.inverse_length), run.covector, run.direction, run.physical_edge_ids) for key, run in table.runs.items()
                )
                after = _state()
                # the sign counters are the process's: the table's own share is compared, the four memory tables whole (they are isolated)
                gained = {key: value - signs.get(key, 0) for key, value in after[0].items()}
                found.append((runs, tuple(table.edges.items()), table.counters, budget.spent_by_article(), gained, after[1:]))
    return found, ledger


@needs_native
def test_the_station_table_is_the_same_with_the_native_radicals(monkeypatch):
    calls = []
    real = cftuv_native.radicals
    monkeypatch.setattr(cftuv_native, "radicals", lambda radicands, budget=None: calls.append(len(radicands)) or real(radicands, budget))
    # the port of the flows (STATION_FLOWS_NATIVE_V1) answers the whole loop with its own radicals: off here, so the reference loop asks them natively
    monkeypatch.setattr(cftuv_native, "STATION_FLOWS_SCHEMA", 0)
    native, ledger = _tables("NATIVE")
    assert calls and sum(calls) >= 10, "the fixtures asked no radicals natively: the test would prove nothing"
    assert not [item for item in ledger.fallbacks if "radicals" in repr(item)], ledger.fallbacks
    reference, _ledger = _tables("PYTHON")
    assert native == reference


@needs_native
def test_an_older_wheel_runs_the_reference_loop_by_rule(monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize.stations import _station_radicals, station_radicals_compute

    monkeypatch.setattr(cftuv_native, "STATION_RADICALS_SCHEMA", 0)
    monkeypatch.setattr(cftuv_native, "radicals", lambda *arguments: pytest.fail("an older wheel has no `radicals` to call"))
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        values = station_radicals_compute(list(RADICANDS[:3]), None)
    assert [_sum(value) for value in values] == [_sum(value) for value in _station_radicals(list(RADICANDS[:3]), None)]
    assert not ledger.fallbacks


def test_the_station_table_asks_its_radicals_through_one_dispatcher_call():
    text = (ROOT / "kernel/src/cftuv_envelope/materialize/stations.py").read_text(encoding="utf-8").replace("\r\n", "\n")
    plan = text.split("def _planned_flows(", 1)[1].split("\ndef ", 1)[0]
    assert plan.count("station_radicals_compute(radicands, budget)") == 2
    # the loop of the table asks no radical of its own: every length goes through the plan, the radicals and the build (the reference loop is
    # `_flow_tables`, which the table runs when the port of the flows, STATION_FLOWS_NATIVE_V1, does not answer)
    body = text.split("def chain_station_table(", 1)[1].split("\ndef ", 1)[0]
    tables = text.split("def _flow_tables(", 1)[1].split("\ndef ", 1)[0]
    assert "_planned_flows(" in tables and "_flow_tables(" in body and "_native_flows(" in body
    assert not any(name in part for part in (body, tables) for name in ("SqrtSumV1.radical(", "_use_runs_from("))


@needs_native
def test_a_port_refusal_after_the_first_effects_refuses_the_domain_by_name(monkeypatch):
    """The insurance belt of the radicals (`backend._attempt` with `_effects_snapshot(budget)`, operation `STATION_RADICALS`): a refusal of the port after the op-log
    of the list op (STATION_RADICALS_LIST_V1: one `EXACT_SQUAREFREE_SPLITS` for the unique missed keys) was applied cannot fall back to the reference loop (it
    would apply those effects twice), so the domain is refused
    `NATIVE_PARTIAL_EFFECTS_REFUSED` by name; a refusal before any effect is a named fallback of `station_radicals` and the reference loop answers. Neither is a
    W1 call (`materialize_native_calls` / `materialize_python_calls`); both are in the W1 fallbacks. A `NativeMirrorError` is no refusal of the port: it goes as is."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize.stations import _station_radicals, station_radicals_compute
    from cftuv_native import cost

    real = cost.CostMirror._apply_entries
    radicands = [RADICANDS[7], *RADICANDS]  # a semiprime first: its op-log certainly writes the memory

    def failing_at(call, error, after):
        seen = [0]

        def apply(exact, entries):
            seen[0] += 1
            if seen[0] == call:
                if after:
                    real(exact, entries)
                raise error
            return real(exact, entries)

        return staticmethod(apply)

    monkeypatch.setattr(cost.CostMirror, "_apply_entries", failing_at(1, cftuv_native.NativePortUnsupported("test: after the list op's op-log"), True))
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        refused = _run(station_radicals_compute, radicands, 10**12)
    assert refused[0][0] == "NativeDomainRefused" and refused[0][1].startswith("station_radicals: "), refused[0]
    record = ledger.record()
    assert [item[:2] for item in record.materialize_fallbacks] == [("NATIVE_PARTIAL_EFFECTS_REFUSED", "station_radicals")], record.materialize_fallbacks
    assert ledger.refusal[0] == "NATIVE_PARTIAL_EFFECTS_REFUSED" and record.materialize_native_calls == record.materialize_python_calls == 0

    monkeypatch.setattr(cost.CostMirror, "_apply_entries", failing_at(1, cftuv_native.NativePortUnsupported("test: before the list op's op-log"), False))
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert _run(station_radicals_compute, radicands, 10**12) == _run(_station_radicals, radicands, 10**12)
    record = ledger.record()
    assert [item[:3] for item in record.materialize_fallbacks] == [("NATIVE_PORT_UNSUPPORTED", "station_radicals", 1)], record.materialize_fallbacks
    assert ledger.refusal is None and record.materialize_native_calls == record.materialize_python_calls == 0

    monkeypatch.setattr(cost.CostMirror, "_apply_entries", failing_at(1, cost.NativeMirrorError("test: a broken op-log"), True))
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert _run(station_radicals_compute, radicands, 10**12)[0] == ("NativeMirrorError", "test: a broken op-log")
    assert not ledger.fallbacks and ledger.refusal is None


def test_the_build_after_the_radicals_cannot_raise():
    """The table asks ALL its radicals first and builds after (`_use_runs_built`): an exception of the build would come after the radicals of the whole table,
    where the reference loop raised it after those of its own use. So the build only calls what cannot raise on the plan's values: `SqrtSumV1.zero`, `next`
    of the radicals (exactly as many as the plan asked), list appends, `tuple`, `enumerate` and `StationRunV1` (a frozen dataclass without `__post_init__`),
    and adds `SqrtSumV1` values (a merge of canonical terms). The edge records, which the reference built between the radicals, are built in the plan
    (`_use_steps`). A new call here drops this test: it belongs in the plan."""

    import ast
    import dataclasses
    import inspect
    import textwrap

    from cftuv_envelope.materialize import stations

    tree = ast.parse(textwrap.dedent(inspect.getsource(stations._use_runs_built)))
    called = {ast.unparse(node.func) for node in ast.walk(tree) if isinstance(node, ast.Call)}
    assert called == {"SqrtSumV1.zero", "next", "raw_runs.append", "run_edges.append", "records.append", "StationRunV1", "tuple", "enumerate"}, called
    operators = {type(node.op).__name__ for node in ast.walk(tree) if isinstance(node, (ast.BinOp, ast.AugAssign))}
    assert operators == {"Add"}, operators  # `accumulated + next(radicals)`
    assert dataclasses.is_dataclass(stations.StationRunV1) and "__post_init__" not in vars(stations.StationRunV1)
    assert "StationEdgeV1(" in inspect.getsource(stations._use_steps) and "StationEdgeV1(" not in inspect.getsource(stations._use_runs_built)


class _RecordFailed(Exception):
    """The test's failure of the k-th edge record."""


def _failing_records(real, at):
    built = [0]

    def record(**fields):
        built[0] += 1
        if built[0] == at:
            raise _RecordFailed(at)
        return real(**fields)

    return record


def _old_use_loop(stations, ask, chain_use, chain, ordered, gram):
    """The loop of `_use_runs_from` before STATION_RADICALS_NATIVE_V1 split it (c6077166), verbatim but for `ask` (its radicals) and the module's names: the order
    of the radicals and of everything that can raise in it, which the plan and the build must keep."""

    lineage = tuple(sorted(item.value for item in chain.source_lineage))
    use_id = chain_use.chain_use_id.value
    g00, g01, g11 = gram
    raw_runs, records = [], []
    accumulated = stations.SqrtSumV1.zero()
    previous_class = None
    run_edges = []
    for edge, along, restart in ordered:
        if restart:
            accumulated = stations.SqrtSumV1.zero()
            previous_class = None
        use_start, use_end = (edge.start, edge.end) if along else (edge.end, edge.start)
        vector = (use_end[0] - use_start[0], use_end[1] - use_start[1])
        line = stations.integer_line_class((use_start[0], use_start[1], use_end[0], use_end[1]))
        squared = stations.length_squared_g(gram, vector)
        if line is None or line != previous_class:
            run_edges = []
            inverse = ask(Fraction(1) / squared) if squared else stations.SqrtSumV1.zero()
            covector = (g00 * vector[0] + g01 * vector[1], g01 * vector[0] + g11 * vector[1])
            raw_runs.append((use_start, vector, accumulated, inverse, covector, run_edges))
            previous_class = line
        run_edges.append(edge.physical_edge_id)
        records.append((
            (edge.region_id, edge.key),
            stations.StationEdgeV1(
                run_id=f"{use_id}#run{len(raw_runs) - 1}", chain_id=edge.chain_id, chain_use_id=use_id, physical_edge_id=edge.physical_edge_id, start=edge.start,
                end=edge.end, start_vertex_id=edge.start_vertex_id, end_vertex_id=edge.end_vertex_id, along_chain_use=along,
            ),
        ))
        if squared:
            accumulated = accumulated + ask(squared)
    runs = tuple(
        stations.StationRunV1(
            run_id=f"{use_id}#run{number}", chain_id=ordered[0][0].chain_id, chain_use_id=use_id, run_index=number, origin=origin, direction=vector,
            s_origin=origin_station, inverse_length=inverse, covector=covector, physical_edge_ids=tuple(names), lineage_ids=lineage,
        )
        for number, (origin, vector, origin_station, inverse, covector, names) in enumerate(raw_runs)
    )
    return runs, records, accumulated


@pytest.mark.parametrize("name", ("mesh2_patch0_cut_fans_v1", "wall_noise_top_rung_clip_v1"))
def test_a_record_that_raises_raises_after_the_radicals_the_old_loop_asked(monkeypatch, name):
    """An exception of the pure part (here: the k-th edge record, at several k and at none) comes after exactly the radicals the reference loop asked before it,
    in its order, and the native script (`station_radicals_compute`) leaves the same budget articles, sign counts and memory as the reference."""

    import materialize_factories as factories

    from cftuv_envelope import backend
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1, isolated_factorization_memory
    from cftuv_envelope.materialize import stations
    from cftuv_envelope.wavefront import prepare_conveyor

    snapshot, request = factories.load_fixture(name)
    prepared = prepare_conveyor(snapshot, request)
    real_steps, real_record, real_radicals = stations._use_steps, stations.StationEdgeV1, stations._station_radicals
    uses = []
    monkeypatch.setattr(stations, "_use_steps", lambda chain_use, chain, ordered, gram, radicands: uses.append((chain_use, chain, ordered, gram)) or real_steps(
        chain_use, chain, ordered, gram, radicands))
    with backend.use_backend("PYTHON", materialize_backend="PYTHON"), isolated_factorization_memory():
        stations.chain_station_table(prepared, None)
    monkeypatch.setattr(stations, "_use_steps", real_steps)
    edges = sum(len(ordered) for _use, _chain, ordered, _gram in uses)
    assert edges >= 10, "the fixture has too few edges: the test would prove little"
    batches = []
    monkeypatch.setattr(stations, "_station_radicals", lambda radicands, budget: batches.append(list(radicands)) or real_radicals(radicands, budget))
    native = cftuv_native is not None and getattr(cftuv_native, "STATION_RADICALS_SCHEMA", 0) == 1
    for at in sorted({1, 2, 3, edges // 3, edges // 2, edges - 1, edges, edges + 1}):
        asked = []

        def ask(value):
            asked.append(value)
            return SqrtSumV1.radical(1, value, None)

        monkeypatch.setattr(stations, "StationEdgeV1", _failing_records(real_record, at))
        with isolated_factorization_memory():
            try:
                for chain_use, chain, ordered, gram in uses:
                    _old_use_loop(stations, ask, chain_use, chain, ordered, gram)
                old = "built"
            except _RecordFailed:
                old = "raised"
        assert old == ("raised" if at <= edges else "built"), at
        effects = {}
        for backend_name in ("PYTHON", "NATIVE") if native else ("PYTHON",):
            del batches[:]
            monkeypatch.setattr(stations, "StationEdgeV1", _failing_records(real_record, at))
            with backend.use_backend("PYTHON", materialize_backend=backend_name), isolated_factorization_memory():
                budget = _budget(10**12)
                signs = _state()[0]
                try:
                    stations.chain_station_table(prepared, budget)
                    outcome = "built"
                except _RecordFailed:
                    outcome = "raised"
                after = _state()
                effects[backend_name] = (outcome, budget.spent_by_article(), {key: value - signs.get(key, 0) for key, value in after[0].items()}, after[1:])
            if backend_name == "PYTHON":
                assert outcome == old and [value for batch in batches for value in batch] == asked, at
        assert len(set(map(repr, effects.values()))) == 1, at
