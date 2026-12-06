"""The fused tail of `materialize.domain._assemble` (SHAPED_TAIL_NATIVE_V1, `native/cftuv-python/src/shaped_tail.rs`) against the staged tail `_staged_tail`: under
SILHOUETTE_TOPOLOGY_V1 and UV_DIRECT_STRIP_V1 the pass, `map_straight_uv`, the frozen pass and the records of the batch run in ONE native call, and every step of
the kernel's fixtures (field domains, cut fans, a sagging wall, developable folds and a quarter cylinder under both topology laws, two widths each, with and
without the drag certificate) answers bit for bit as the stages answer it: the batch, the counters, the diagnostics, the digests, the certificate, and the
ledger of the backend (the fused call is noted as the four W1 calls it replaces). A tail the port does not carry is a named decline with nothing applied and the
stages answer; an older wheel (`SHAPED_TAIL_SCHEMA` 0), the PYTHON stage and a moved reference (`TAIL_FUNCTIONS`) take the stages by rule.
"""

from __future__ import annotations

import ast
import dataclasses
import math
import sys
from decimal import Decimal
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

from test_native_straight_uv import UNENCODABLE, _preparations, _renamed, canon  # noqa: E402

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "SHAPED_TAIL_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без shaped_tail)"
)


@pytest.fixture
def approved():
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    assert op.status() == "available", op.status()
    assert op.tail_verdict() == ("available",), op.tail_verdict()
    yield
    op.refresh()


def _answer(step) -> list:
    """Everything a step answers, structurally (`canon`), the seconds aside."""

    r = step.result
    return canon((
        step.path, step.structure_switched, r.outcome, r.batch, r.detail, r.counters, r.diagnostics, r.content_digest, r.vertex_normals, r.offset_normal_law,
        r.offset_normals_digest, r.decal_topology_law, r.digests_deferred, r.interval, r.structure, r.coverage_bounds, r.parametric,
    ))


def _steps(monkeypatch, fused: bool, cases=None, materialize: str = "NATIVE") -> tuple:
    """`(answers, ledgers, fused calls, values, traces)` of every step of the fixtures, the fused tail on (`fused`) or forced off; a fused call is `True` when it
    answered; the values are what a step answers as Python compares it (a frozenset by its items, not by the order it was built in); the traces are the declines
    of the fused tail a step's ledger names under `backend.SHAPED_TAIL` (SHAPED_TAIL_DECLINE_TRACED_V1), `(outcome, count, detail)`, taken out of the ledger
    before it is compared with the stages'."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import domain
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import step_domain

    real = domain._native_tail
    calls = []

    def native_tail(*arguments):
        found = real(*arguments) if fused else None
        calls.append(found is not None)
        return found

    monkeypatch.setattr(domain, "_native_tail", native_tail)
    answers, ledgers, values, traces = [], [], [], []
    for prepare, laws, alpha in _preparations() if cases is None else cases:
        with backend.use_backend("PYTHON", materialize_backend=materialize):
            prepared = prepare()
        text = str(prepared.requested_alpha.value) if alpha is None else alpha
        with memo_disabled():
            for width, parametric in ((text, True), (str(Decimal(text) * Decimal("0.5")), False)):
                with backend.use_backend("PYTHON", materialize_backend=materialize) as ledger:
                    step = step_domain(
                        prepared, width, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"), near_planar_lift_law=laws[0],
                        decal_topology_law=laws[1], parametric=parametric,
                    )
                answers.append(_answer(step))
                r = step.result
                values.append((step.path, r.outcome, r.batch, r.detail, r.counters, r.diagnostics, r.content_digest, r.vertex_normals, r.offset_normals_digest))
                own = [] if ledger is None else sorted(key for key in ledger.fallbacks if key[1] == backend.SHAPED_TAIL)
                traces.append(tuple((key[0], *ledger.fallbacks.pop(key)) for key in own))
                ledgers.append(None if ledger is None else canon((sorted(ledger.native.items()), sorted(ledger.python.items()), ledger.record())))
    monkeypatch.setattr(domain, "_native_tail", real)
    return answers, ledgers, calls, values, traces


@needs_native
def test_the_fused_tail_answers_every_step_of_the_fixtures_as_the_stages_do(approved, monkeypatch):
    from cftuv_native import materialize_hot_op as op

    declines = dict(op.TAIL_DECLINES)
    staged = _steps(monkeypatch, fused=False)
    fused = _steps(monkeypatch, fused=True)
    assert len(fused[2]) >= 10 and all(fused[2]), fused[2]
    assert op.TAIL_DECLINES == declines, op.TAIL_DECLINES
    assert not any(fused[4]) and not any(staged[4]), fused[4]
    assert len(fused[0]) == len(staged[0])
    for index, (found, expected) in enumerate(zip(fused[0], staged[0])):
        assert found == expected, index
    assert fused[1] == staged[1]


def _first_host_case():
    return [case for case in _preparations() if case[1][1].name == "SILHOUETTE_TOPOLOGY_V1"][:1]


#: The articles of a work budget (and of `UNBUDGETED_WORK.spent_by_article()`), in their order.
ARTICLES = ("modular_squarings", "gcd_operations", "miller_rabin_rounds", "pollard_attempts", "radical_materializations", "exact_position_hydrations")


def _state(budget, lines, ledger) -> dict:
    """Everything a tail call may move: the budget's articles, the canonicalization memory, the sign counts, the unbudgeted work, the lines, the ledger."""

    from cftuv_envelope import exact_sqrt_sum as exact

    return {
        "articles": tuple(getattr(budget, name) for name in ARTICLES), "primes": list(exact._KNOWN_PRIMES), "prime_set": sorted(exact._KNOWN_PRIME_SET),
        "factorization": list(exact._FACTORIZATION_MEMO.items()), "squarefree": list(exact._SQUAREFREE_MEMO.items()), "support": list(exact._PRIME_SUPPORT_MEMO.items()),
        "signs": list(exact.SIGN_COUNTS.items()), "unbudgeted": tuple(exact.UNBUDGETED_WORK.spent_by_article()), "lines": list(lines),
        "native": dict(ledger.native), "python": dict(ledger.python), "fallbacks": {key: list(slot) for key, slot in ledger.fallbacks.items()}, "refusal": ledger.refusal,
    }


def _restore(state: dict, budget, lines, ledger) -> None:
    from cftuv_envelope import exact_sqrt_sum as exact

    for name, value in zip(ARTICLES, state["articles"]):
        setattr(budget, name, value)
    exact._KNOWN_PRIMES[:] = state["primes"]
    exact._KNOWN_PRIME_SET.clear()
    exact._KNOWN_PRIME_SET.update(state["prime_set"])
    for table, key in ((exact._FACTORIZATION_MEMO, "factorization"), (exact._SQUAREFREE_MEMO, "squarefree"), (exact._PRIME_SUPPORT_MEMO, "support")):
        table.clear()
        table.update(state[key])
    exact.SIGN_COUNTS.clear()
    exact.SIGN_COUNTS.update(state["signs"])
    for name, value in zip(ARTICLES, state["unbudgeted"]):
        setattr(exact.UNBUDGETED_WORK, name, value)
    lines[:] = state["lines"]
    for mine, key in ((ledger.native, "native"), (ledger.python, "python")):
        mine.clear()
        mine.update(state[key])
    ledger.fallbacks.clear()
    ledger.fallbacks.update({key: list(slot) for key, slot in state["fallbacks"].items()})
    ledger.refusal = state["refusal"]


def _outcome(call) -> tuple:
    try:
        return ("ok", canon(call()))
    except BaseException as error:  # noqa: BLE001 - the exception is the outcome
        return ("raised", type(error).__name__, str(error))


def _at_first_tail(monkeypatch, body):
    """`body(real _tail, its arguments)` at the first fused tail of the first host case (one step, the drag certificate on), from the state the step reached; the
    body leaves that state as it found it and the step goes on."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import domain
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import step_domain

    real, found = domain._tail, []

    def tail(*arguments):
        setting = arguments[2]
        if not found and setting[2] and setting[4] is None:
            found.append(body(real, *arguments))
        return real(*arguments)

    monkeypatch.setattr(domain, "_tail", tail)
    prepare, laws, alpha = _first_host_case()[0]
    with backend.use_backend("PYTHON", materialize_backend="NATIVE"):
        prepared = prepare()
    text = str(prepared.requested_alpha.value) if alpha is None else alpha
    with memo_disabled(), backend.use_backend("PYTHON", materialize_backend="NATIVE"):
        step_domain(prepared, text, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"), near_planar_lift_law=laws[0], decal_topology_law=laws[1], parametric=True)
    monkeypatch.setattr(domain, "_tail", real)
    assert found, "the case has no fused tail"
    return found[0]


def _pell(radicand: int, bits: int) -> tuple:
    """A convergent `p/q` of `sqrt(radicand)` whose `q` has `bits` bits: `q*sqrt(radicand) - p` is below `1/q`, a sign near it costs exact work."""

    root = math.isqrt(radicand)
    m, d, a, p0, p1, q0, q1 = 0, 1, root, 1, root, 0, 1
    while q1.bit_length() < bits:
        m = d * a - m
        d = (radicand - m * m) // d
        a = (root + m) // d
        p0, p1, q0, q1 = p1, a * p1 + p0, q1, a * q1 + q0
    return p1, q1


@needs_native
def test_the_budget_replay_of_the_fused_tail_is_the_stages_at_every_cap(approved, monkeypatch):
    """The chart points moved by Pell residues near 2^-80 (synthetic, Fable's `probe_budget_rad.py`): the tail spends exact work, and at every cap from the spend so
    far to one past the tail's whole spend the fused tail answers (or raises) and leaves the budget, the memory, the sign counts, the lines and the ledger as the
    stages do."""

    from cftuv_envelope import backend
    from cftuv_envelope import exact_sqrt_sum as exact
    from cftuv_envelope.materialize import domain

    radical, rational = exact.SqrtSumV1.radical, exact.SqrtSumV1.rational
    (p2, q2), (p3, q3) = _pell(2, 80), _pell(3, 80)
    tiny = (radical(q2, 2) - rational(p2), radical(q3, 3) - rational(p3))

    def body(real, clock, budget, setting, mesh, frame, straight, lines, source_loci, diagnostics):
        points = {key: (x + tiny[0] * rational(n * 7 % 5 - 2), y + tiny[1] * rational(n * 3 % 7 - 3)) for n, (key, (x, y)) in enumerate(frame[0].items())}
        frame = (points, *frame[1:])
        ledger = backend._SCOPE.get()
        start, cap = _state(budget, lines, ledger), budget.cap
        staged = lambda: domain._staged_tail(clock, budget, setting[:5], mesh, frame, straight, lines, source_loci, diagnostics)  # noqa: E731
        _outcome(staged)
        spend, found = sum(budget.spent_by_article()) - sum(start["articles"]), []
        for extra in range(spend + 2):
            runs = []
            for call in (staged, lambda: real(clock, budget, setting, mesh, frame, straight, lines, source_loci, diagnostics)):
                _restore(start, budget, lines, ledger)
                budget.cap = sum(start["articles"]) + extra
                runs.append((_outcome(call), _state(budget, lines, ledger)))
            found.append((extra, *runs))
        budget.cap = cap
        _restore(start, budget, lines, ledger)
        return spend, found

    spend, found = _at_first_tail(monkeypatch, body)
    assert spend > 40, spend
    for extra, staged, fused in found:
        assert fused == staged, extra
    # the cap moves the answer (a sampling skipped for the budget): the replay is exercised on both sides of it
    assert len({repr(staged[0]) for _extra, staged, _fused in found}) >= 2


@needs_native
def test_an_input_the_assembly_raises_on_leaves_the_state_the_stages_leave(approved, monkeypatch):
    """SHAPED_TAIL_RAISES_AS_STAGED_V1 (Fable's `probe_order.py`): the edge faces and the diagnostics are read by the assembly, after the three stages before it.
    When they raise, the fused tail raises the same exception and leaves the budget, the memory, the sign counts and the ledger as the stages leave them: the
    edge faces are a named decline before any attempt (the stages raise at their point), the diagnostics are read after the native call applied its effects
    (the three stages' W1 calls are noted)."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import domain

    def body(real, clock, budget, setting, mesh, frame, straight, lines, source_loci, diagnostics):
        ledger = backend._SCOPE.get()
        start, found = _state(budget, lines, ledger), {}
        for case in ("edge faces", "diagnostics"):

            def boom(*_arguments, case=case):
                raise KeyError(f"no {case}")

            with monkeypatch.context() as patch:
                if case == "edge faces":
                    patch.setattr(domain, "_edge_faces", boom)
                read = boom if case == "diagnostics" else diagnostics
                for path, call in (("staged", lambda: domain._staged_tail(clock, budget, setting[:5], mesh, frame, straight, lines, source_loci, read)),
                                   ("fused", lambda: real(clock, budget, setting, mesh, frame, straight, lines, source_loci, read))):
                    _restore(start, budget, lines, ledger)
                    answer = _outcome(call)
                    state = _state(budget, lines, ledger)
                    traces = {key[0]: state["fallbacks"].pop(key) for key in list(state["fallbacks"]) if key[1] == backend.SHAPED_TAIL}
                    found[case, path] = (answer, state, traces, state["native"].get(backend.MATERIALIZE_W1, 0) - start["native"].get(backend.MATERIALIZE_W1, 0))
        _restore(start, budget, lines, ledger)
        return found

    found = _at_first_tail(monkeypatch, body)
    for case in ("edge faces", "diagnostics"):
        staged, fused = found[case, "staged"], found[case, "fused"]
        assert staged[0] == fused[0] == ("raised", "KeyError", f"'no {case}'"), (staged[0], fused[0])
        assert staged[1] == fused[1] and staged[3] == fused[3] == 3, case
        assert not staged[2]
    assert list(found["edge faces", "fused"][2]) == ["NATIVE_PORT_UNSUPPORTED"] and not found["diagnostics", "fused"][2]


@needs_native
def test_a_tail_the_port_does_not_carry_is_declined_by_name_and_the_stages_answer(approved, monkeypatch):
    """A vertex key UTF-8 cannot encode, renamed in every table of the source: the port declines by name before anything moved (`materialize_hot.rs::utf8`),
    `_native_tail` answers `None` and the staged tail answers - the same steps and the same ledger as the stages alone."""

    from cftuv_native import materialize_hot_op as op

    cases = _first_host_case()
    expected = _steps(monkeypatch, fused=False, cases=cases)
    real = cftuv_native.shaped_tail
    raised = []

    def renamed(source, *rest):
        old = next(iter(source.positions))
        tables = {name: _renamed(getattr(source, name), old, UNENCODABLE) for name in ("polygons", "cycles", "vertex_cycles", "positions", "points", "facts", "free")}
        try:
            return real(dataclasses.replace(source, **tables), *rest)
        except BaseException as error:
            raised.append(error)
            raise

    monkeypatch.setattr(cftuv_native, "shaped_tail", renamed)
    before = sum(count for text, count in op.TAIL_DECLINES.items() if "UTF-8" in text)
    found = _steps(monkeypatch, fused=True, cases=cases)
    assert raised and all(isinstance(error, cftuv_native.NativePortUnsupported) and "UTF-8" in str(error) for error in raised), raised
    assert sum(count for text, count in op.TAIL_DECLINES.items() if "UTF-8" in text) == before + len(raised)
    assert not any(found[2]) and len(found[2]) == len(raised)
    assert found[0] == expected[0] and found[1] == expected[1]
    # every decline is named in its step's ledger (SHAPED_TAIL_DECLINE_TRACED_V1), the W1 counts are the stages'
    assert sum(count for trace in found[4] for _outcome, count, _detail in trace) == len(raised)
    assert all(outcome == "NATIVE_PORT_UNSUPPORTED" and "UTF-8" in detail for trace in found[4] for outcome, _count, detail in trace), found[4]


@needs_native
def test_an_older_wheel_the_python_stage_and_a_moved_reference_take_the_stages(approved, monkeypatch):
    from cftuv_native import materialize_hot_op as op

    cases = _first_host_case()
    expected = _steps(monkeypatch, fused=False, cases=cases)
    real = cftuv_native.shaped_tail
    calls = []
    monkeypatch.setattr(cftuv_native, "shaped_tail", lambda *args: calls.append(args) or real(*args))
    assert _steps(monkeypatch, fused=True, cases=cases)[:2] == expected[:2] and len(calls) == 2
    # the PYTHON stage: the stages answer, the port is not asked (its assembly builds the frozensets of the batch in another order: equal, not the same repr)
    assert _steps(monkeypatch, fused=True, cases=cases, materialize="PYTHON")[3] == expected[3] and len(calls) == 2
    # an older wheel: the port is not asked
    monkeypatch.setattr(cftuv_native, "SHAPED_TAIL_SCHEMA", 0)
    assert _steps(monkeypatch, fused=True, cases=cases)[:2] == expected[:2] and len(calls) == 2
    monkeypatch.setattr(cftuv_native, "SHAPED_TAIL_SCHEMA", 1)
    # a moved reference: the tail is stale (the stages still answer natively), the ledger is the stages' and names the stale tail; the port is not attempted
    file, name, digest = op.TAIL_FUNCTIONS[0]
    monkeypatch.setattr(op, "TAIL_FUNCTIONS", ((file, name, "0" * len(digest)),) + op.TAIL_FUNCTIONS[1:])
    op.refresh()
    assert op.tail_verdict() == ("stale", (f"{file}:{name}",))
    assert op.status() == "available" and cftuv_native.native_status()[op.TAIL_OPERATION] == f"stale({file}:{name})"
    found = _steps(monkeypatch, fused=True, cases=cases)
    assert found[:2] == expected[:2] and len(calls) == 2 and not any(found[2])
    assert all(trace == (("NATIVE_PORT_STALE", 1, f"the fused tail is stale: {file}:{name}"),) for trace in found[4]) and len(found[4]) == len(found[2]), found[4]


@needs_native
def test_a_stale_tail_is_named_and_nothing_of_the_port_runs(approved, monkeypatch):
    """A name `_silhouette_input` reads, rebound in the live module, stales the fused tail (MIRRORED_READS_V1): every step takes the stages and names the decline
    under `backend.SHAPED_TAIL` (SHAPED_TAIL_DECLINE_TRACED_V1), and nothing of the port runs - no shim entry, no `invalidate` of the session's mirror beyond the
    stages' own."""

    from cftuv_envelope.materialize import domain
    from cftuv_native import cost
    from cftuv_native import materialize_hot_op as op

    cases = _first_host_case()
    forgotten = []
    real_invalidate = cost.CostMirror.invalidate
    monkeypatch.setattr(cost.CostMirror, "invalidate", lambda self: forgotten.append(self) or real_invalidate(self))
    expected = _steps(monkeypatch, fused=False, cases=cases)
    staged_forgotten = len(forgotten)
    real_free = domain.free_vertices
    monkeypatch.setattr(domain, "free_vertices", lambda plans: real_free(plans))
    op.refresh()
    state = op.tail_verdict()
    assert state[0] == "stale" and "materialize/domain.py:_silhouette_input" in state[1] and op.status() == "available", state
    entered = []
    monkeypatch.setattr(cftuv_native, "shaped_tail", lambda *args: entered.append(args))
    found = _steps(monkeypatch, fused=True, cases=cases)
    assert found[:2] == expected[:2] and not entered and len(forgotten) == 2 * staged_forgotten
    assert all(len(trace) == 1 and trace[0][:2] == ("NATIVE_PORT_STALE", 1) and "_silhouette_input" in trace[0][2] for trace in found[4]) and found[4], found[4]


@needs_native
def test_the_fused_tail_laps_the_stages_of_the_staged_clock(approved, monkeypatch):
    """SHAPED_TAIL_STAGE_CLOCK_V1: a fused step laps the stages the staged step laps, in its order, and the seconds after the pass (the straightening, the frozen
    pass and the records in Rust, the batch in the shim) are the `ASSEMBLE` lap, not a part of `SILHOUETTE`."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import domain
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import step_domain

    real, answered, laps = domain._native_tail, [], {}
    prepare, laws, alpha = _first_host_case()[0]
    with backend.use_backend("PYTHON", materialize_backend="NATIVE"):
        prepared = prepare()
    text = str(prepared.requested_alpha.value) if alpha is None else alpha
    for fused in (False, True):

        def native_tail(*arguments, fused=fused):
            found = real(*arguments) if fused else None
            answered.append((fused, found is not None))
            return found

        monkeypatch.setattr(domain, "_native_tail", native_tail)
        with memo_disabled(), backend.use_backend("PYTHON", materialize_backend="NATIVE"):
            step = step_domain(
                prepared, text, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"), near_planar_lift_law=laws[0],
                decal_topology_law=laws[1], parametric=True,
            )
        laps[fused] = step.result.timings
    monkeypatch.setattr(domain, "_native_tail", real)
    assert (True, True) in answered and (True, False) not in answered, answered
    assert [name for name, _seconds in laps[True]] == [name for name, _seconds in laps[False]], (laps[True], laps[False])
    native = cftuv_native.default_mirror().last_tail_timings
    assembled = dict(laps[True])["ASSEMBLE"]
    assert assembled >= (native[2] + native[3] + native[4]) / 1e9 > 0, (assembled, native)


def test_the_tail_dispatches_the_fused_call_or_the_stages():
    text = (ROOT / "kernel/src/cftuv_envelope/materialize/domain.py").read_text(encoding="utf-8")
    tree = ast.parse(text)
    functions = {node.name: node for node in tree.body if isinstance(node, ast.FunctionDef)}
    called = {node.func.id for node in ast.walk(functions["_tail"]) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)}
    assert called == {"_native_tail", "_staged_tail"}, called
    native = ast.unparse(functions["_native_tail"])
    for needed in ("SHAPED_TAIL_SCHEMA", "backend.MATERIALIZE_W1", "NATIVE_REFUSALS", "materialize_native", "_effects_snapshot"):
        assert needed in native, needed
    # the staged tail is the reference the fused call mirrors, and every function it calls by name in this module is pinned by digest (`TAIL_FUNCTIONS`)
    shim = ast.parse((ROOT / "native/cftuv-python/python/cftuv_native/materialize_hot_op.py").read_text(encoding="utf-8"))
    entries = next(node.value for node in shim.body if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "TAIL_FUNCTIONS" for t in node.targets))
    pinned = {(item.elts[0].value, item.elts[1].value) for item in entries.elts}
    staged = {node.func.id for node in ast.walk(functions["_staged_tail"]) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)}
    own = {name for name in staged if name in functions and name != "_edge_faces"}
    assert {("materialize/domain.py", name) for name in own | {"_staged_tail", "_silhouette_input"}} <= pinned, own
    assert ("materialize/uv_straighten.py", "map_straight_uv") in pinned
    # SHAPED_TAIL_DISPATCH_PINNED_V1: the dispatch each stage goes through (one W1 call noted per stage) is pinned too; `apply_silhouette` and `assemble_batch`
    # are in files the operation pins whole
    dispatch = {("backend.py", "silhouette_compute"), ("backend.py", "assemble_compute"), ("backend.py", "_attempt"), ("materialize/uv_straighten.py", "_native_straight")}
    assert dispatch <= pinned, dispatch - pinned
    approved = ast.parse((ROOT / "native/cftuv-python/python/cftuv_native/materialize_hot_approved_pins.py").read_text(encoding="utf-8"))
    files = next(ast.literal_eval(node.value) for node in approved.body if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "APPROVED" for t in node.targets))
    assert {"materialize/silhouette.py", "materialize/assemble.py"} <= set(files)
