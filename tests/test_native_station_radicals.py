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
    # the loop of the table asks no radical of its own: every length goes through the plan, the radicals and the build
    body = text.split("def chain_station_table(", 1)[1].split("\ndef ", 1)[0]
    assert "_planned_flows(" in body and "SqrtSumV1.radical(" not in body and "_use_runs_from(" not in body
