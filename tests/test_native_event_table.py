"""The native table of alpha events (EVENT_TABLE_NATIVE_V1, `native/cftuv-core/src/event_table.rs`) against the reference `interval._build_table`: the same
`EventTableV1` float for float (bit patterns, the sign of a zero included) on every table the kernel's cases build at two widths, clipped and not; the
reference's refusals by their reasons. Where the reference raises, or reads what the port does not carry, the port declines by name and the reference
answers; an older wheel (`EVENT_TABLE_SCHEMA` 0), the PYTHON stage and a moved reference (`EVENT_TABLE_FUNCTIONS`) take the reference by rule.
"""

from __future__ import annotations

import ast
import dataclasses
import sys
from decimal import Decimal
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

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
    cftuv_native is None or getattr(cftuv_native, "EVENT_TABLE_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без event_table)"
)


@pytest.fixture
def approved():
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    assert op.status() == "available", op.status()
    assert op.event_table_verdict() == ("available",)
    yield
    op.refresh()


def _bits(table) -> tuple:
    """The table with every float as its bit pattern: `-0.0` and `0.0` differ, `nan` equals itself."""

    def floats(values):
        return tuple(value.hex() for value in values)

    return tuple(floats(item) if isinstance(item, tuple) else item for item in (getattr(table, field.name) for field in dataclasses.fields(table)))


def _outcome(function, *arguments):
    try:
        return ("ok", _bits(function(*arguments)))
    except Exception as exc:  # noqa: BLE001 - the kind of the exception is the outcome
        return ("raise", type(exc).__name__)


def _compared(monkeypatch):
    """Every `_build_table` the cases' steps ask under the W1 stage NATIVE: `(arguments, reference outcome, port outcome)`, both at the call."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import interval
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import step_domain
    from test_native_straight_uv import _preparations

    calls = []

    def compare(prepared, triangles, scale):
        reference = _outcome(interval._build_table, prepared, triangles, scale)
        calls.append(((prepared, triangles, scale), reference, _outcome(cftuv_native.event_table, prepared, triangles, scale)))
        return None

    monkeypatch.setattr(interval, "_native_table", compare)
    with backend.use_backend("NATIVE", materialize_backend="NATIVE"), memo_disabled():
        for prepare, laws, alpha in _preparations():
            prepared = prepare()
            text = str(prepared.requested_alpha.value) if alpha is None else alpha
            for width in (text, str(Decimal(text) * Decimal("1.001"))):
                step_domain(
                    prepared, width, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"), near_planar_lift_law=laws[0],
                    decal_topology_law=laws[1], digests=False, parametric=True,
                )
    return calls


@pytest.fixture(scope="module")
def captured():
    if cftuv_native is None or getattr(cftuv_native, "EVENT_TABLE_SCHEMA", 0) != 1:
        pytest.skip("no event_table in the wheel")
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    patch = pytest.MonkeyPatch()
    try:
        return _compared(patch)
    finally:
        patch.undo()
        op.refresh()


@needs_native
def test_every_event_table_of_the_cases_is_the_references(approved, captured):
    assert len(captured) >= 8, len(captured)
    seen = {"clipped": 0, "clip_events": 0, "vertex_events": 0}
    for (_prepared, triangles, _scale), reference, native in captured:
        assert reference[0] == "ok", reference
        assert native == reference
        fields = dict(zip((field.name for field in dataclasses.fields(__import__("cftuv_envelope.materialize.interval", fromlist=["x"]).EventTableV1)), reference[1]))
        assert not fields["refusal"]
        seen["clipped"] += bool(triangles)
        seen["clip_events"] += fields["clip_events"]
        seen["vertex_events"] += fields["vertex_events"]
    assert seen["clipped"] >= 4 and seen["clip_events"] > 50 and seen["vertex_events"] > 100, seen


@needs_native
def test_the_refusals_of_the_reference_are_its_reasons(approved, captured):
    from cftuv_envelope.materialize import interval

    prepared, triangles, scale = next(item[0] for item in captured if item[0][1])
    region = prepared.regions[0]
    cases = (
        (SimpleNamespace(regions=(SimpleNamespace(partition=None),)), triangles, interval.REASON_PARTITION),
        (SimpleNamespace(regions=(*prepared.regions, SimpleNamespace(partition=SimpleNamespace(outcome=SimpleNamespace(value="NOT_EXACT"))))), triangles, interval.REASON_PARTITION),
        (prepared, (*triangles, SimpleNamespace(chart=((Fraction(1, 2), Fraction(0)), (Fraction(1), Fraction(0)), (Fraction(0), Fraction(1))))), interval.REASON_LINES),
        (prepared, (*triangles, SimpleNamespace(chart=((Fraction(1 << 40), Fraction(0)), (Fraction(1), Fraction(0)), (Fraction(0), Fraction(1))))), interval.REASON_LINES),
        # EVENT_GRID_CELL_LIMIT_V1: a source line whose box spans ~2^39 lattice units each way walks far more than `MAX_GRID_CELLS` cells of the grid
        # (step ~ a face): both sides refuse it by name before the grid is walked (before this guard the reference filled the memory)
        (prepared, (*triangles, SimpleNamespace(chart=((Fraction(0), Fraction(0)), (Fraction(1 << 39), Fraction(0)), (Fraction(0), Fraction(1 << 39))))), interval.REASON_GRID),
    )
    assert region.partition is not None
    for subject, charts, reason in cases:
        expected = _outcome(interval._build_table, subject, charts, scale)
        assert expected[0] == "ok" and reason in expected[1], expected
        assert _outcome(cftuv_native.event_table, subject, charts, scale) == expected


@needs_native
def test_where_the_reference_raises_or_reads_what_the_port_does_not_carry_the_port_declines(approved, captured):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import interval
    from cftuv_native import materialize_hot_op as op

    prepared, triangles, scale = next(item[0] for item in captured if item[0][1])
    before = sum(op.EVENT_TABLE_DECLINES.values())
    # a zero lattice scale: the reference divides by it (ZeroDivisionError), the port declines by name
    assert _outcome(interval._build_table, prepared, triangles, 0) == ("raise", "ZeroDivisionError")
    with pytest.raises(cftuv_native.NativePortUnsupported, match="zero divisor"):
        cftuv_native.event_table(prepared, triangles, 0)
    # a list of triangles: the reference reads it, the port carries a tuple only; under the stage NATIVE the reference answers and the ledger names it
    with pytest.raises(cftuv_native.NativePortUnsupported, match="not a tuple"):
        cftuv_native.event_table(prepared, list(triangles), scale)
    with backend.use_backend("NATIVE", materialize_backend="NATIVE") as ledger:
        assert interval._native_table(prepared, list(triangles), scale) is None
    fallbacks = ledger.record().materialize_fallbacks
    assert any(item[0] == "NATIVE_PORT_UNSUPPORTED" and "event_table" in item[-1] for item in fallbacks), fallbacks
    assert _outcome(interval._build_table, prepared, list(triangles), scale) == _outcome(interval._build_table, prepared, triangles, scale)
    assert sum(op.EVENT_TABLE_DECLINES.values()) == before + 3


@needs_native
def test_an_older_wheel_the_python_stage_and_a_moved_reference_take_the_reference(approved, captured, monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import interval
    from cftuv_native import materialize_hot_op as op

    arguments = next(item[0] for item in captured if item[0][1])
    expected = _outcome(interval._build_table, *arguments)
    real = cftuv_native.event_table
    calls = []
    monkeypatch.setattr(cftuv_native, "event_table", lambda *args: calls.append(args) or real(*args))
    with backend.use_backend("NATIVE", materialize_backend="NATIVE") as ledger:
        assert _outcome(interval._native_table, *arguments) == expected
    assert len(calls) == 1 and ledger.record().materialize_native_calls == 1 and not ledger.record().materialize_fallbacks
    with backend.use_backend("NATIVE", materialize_backend="PYTHON"):
        assert interval._native_table(*arguments) is None
    monkeypatch.setattr(cftuv_native, "EVENT_TABLE_SCHEMA", 0)
    with backend.use_backend("NATIVE", materialize_backend="NATIVE") as ledger:
        assert interval._native_table(*arguments) is None
    assert len(calls) == 1 and not ledger.record().materialize_fallbacks
    monkeypatch.setattr(cftuv_native, "EVENT_TABLE_SCHEMA", 1)
    # a moved reference: the table is stale (`NativePortStale`), the reference answers and the ledger names it; the rest of `materialize_hot` stays available
    file, name, digest = op.EVENT_TABLE_FUNCTIONS[0]
    monkeypatch.setattr(op, "EVENT_TABLE_FUNCTIONS", ((file, name, "0" * len(digest)),) + op.EVENT_TABLE_FUNCTIONS[1:])
    op.refresh()
    assert op.event_table_verdict() == ("stale", (f"{file}:{name}",))
    assert op.status() == "available"
    with backend.use_backend("NATIVE", materialize_backend="NATIVE") as ledger:
        assert interval._native_table(*arguments) is None
    fallbacks = ledger.record().materialize_fallbacks
    assert len(calls) == 2 and any(item[0] == "NATIVE_PORT_STALE" for item in fallbacks), fallbacks


def test_the_table_dispatches_the_port_or_the_reference_and_pins_what_the_reference_calls():
    text = (ROOT / "kernel/src/cftuv_envelope/materialize/interval.py").read_text(encoding="utf-8")
    tree = ast.parse(text)
    functions = {node.name: node for node in tree.body if isinstance(node, ast.FunctionDef)}
    classes = {node.name: node for node in tree.body if isinstance(node, ast.ClassDef)}
    compute = next(node for node in ast.walk(functions["event_table"]) if isinstance(node, ast.FunctionDef) and node.name == "compute")
    assert [node.func.id for node in ast.walk(compute) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)] == ["_native_table", "_build_table"]
    native = ast.unparse(functions["_native_table"])
    for needed in ("EVENT_TABLE_SCHEMA", "backend.MATERIALIZE_W1", "materialize_native", "backend._attempt"):
        assert needed in native, needed
    # every function and method of the module the reference reaches from `_build_table` is pinned by digest (`EVENT_TABLE_FUNCTIONS`)
    shim = ast.parse((ROOT / "native/cftuv-python/python/cftuv_native/materialize_hot_op.py").read_text(encoding="utf-8"))
    entries = next(node.value for node in shim.body if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "EVENT_TABLE_FUNCTIONS" for t in node.targets))
    pinned = {(item.elts[0].value, item.elts[1].value) for item in entries.elts}
    methods = {f"{name}.{item.name}": item for name, node in classes.items() for item in node.body if isinstance(item, ast.FunctionDef)}
    reached, queue = set(), ["_build_table"]
    while queue:
        name = queue.pop()
        if name in reached:
            continue
        reached.add(name)
        body = functions.get(name) or methods.get(name) or classes[name]
        for node in ast.walk(body):
            if isinstance(node, ast.Name) and node.id in functions:
                queue.append(node.id)
            if isinstance(node, ast.Name) and node.id in classes:
                own = [f"{node.id}.{item.name}" for item in classes[node.id].body if isinstance(item, ast.FunctionDef)]
                queue.extend(own or [node.id])
    # a class the reference reads is pinned by its methods (the grid) or, without methods (a dataclass it builds by position), as a class: a class read is
    # a `definition` in the digest of who reads it
    assert {("materialize/interval.py", name) for name in reached} <= pinned, sorted(reached)
    assert {"_Line", "EventTableV1", "_Grid.query"} <= reached and len(reached) >= 20, sorted(reached)
    # the candidates of a grid query are visited in ascending number order: the order of the events within equal low ends is the port's too
    clip = ast.unparse(functions["_clip_events"])
    assert "sorted(grid_lines.query(" in clip and "sorted(inside)" in clip
