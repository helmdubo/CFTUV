"""MIRRORED_READS_V1 (the review of COLD-3): the digest of a function the Rust code mirrors covers what it reads from its module.

A module constant (`uv_straighten._ANCHORED`, `parametric._ZERO_PAIR`) or an import (`hypot`, `sqrt_sum_binary64`) that moved - in the file or in the live
module - is a moved function (a function the module defines is read by its name: a tool's counter around it moves nothing): `materialize_hot` is `stale(<file>:<function>)` at the next verdict and the dispatcher answers by the
reference with the named fallback; every other digest list (`SHAPE_FUNCTIONS` of the shims, `cost.*_FUNCTIONS`) sees the moved function the same way
(`NATIVE_PORT_STALE`, `ORACLE_MOVED` or `reference_drift`, as its operation names a moved function).
"""

from __future__ import annotations

import importlib
import importlib.util
import sys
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
    cftuv_native is None or getattr(cftuv_native, "STRAIGHT_UV_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без straight_uv)"
)

MOVED = "MIRRORED_READS_V1 moved"


@pytest.fixture
def approved():
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    assert op.status() == "available", op.status()
    yield op
    op.refresh()


def _moved_values():
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1
    from cftuv_envelope.materialize import parametric, uv_straighten

    one = SqrtSumV1.rational(1)
    return (
        (uv_straighten, "_ANCHORED", (one, uv_straighten.ZERO, uv_straighten.ZERO), "materialize/uv_straighten.py:_straight_uv"),
        (uv_straighten, "hypot", lambda *arguments: 0.0, "materialize/uv_straighten.py:"),
        (uv_straighten, "sqrt_sum_binary64", lambda value: 0.0, "materialize/uv_straighten.py:"),
        (parametric, "_ZERO_PAIR", (parametric._ZERO, one), "materialize/parametric.py:_fact_slopes_of"),
    )


@needs_native
def test_a_moved_constant_or_import_of_a_mirrored_function_stales_materialize_hot(approved, monkeypatch):
    op = approved
    for module, name, value, named in _moved_values():
        monkeypatch.setattr(module, name, value)
        assert op.status() == "available", "the verdict is kept until a refresh, as for a pinned file"
        op.refresh()
        status = op.status()
        assert status.startswith("stale(") and named in status, (name, status)
        with pytest.raises(cftuv_native.NativePortStale, match=named):
            op._require()
        monkeypatch.undo()
        op.refresh()
        assert op.status() == "available", (name, op.status())


@needs_native
def test_the_reviewers_repro_answers_by_the_reference_with_a_named_fallback(approved, monkeypatch):
    """Fable's repro: `_ANCHORED` moved in the live module and `refresh()`. `map_straight_uv` answers what the reference answers with the moved constant
    and records `NATIVE_PORT_STALE` naming the function; before, the port answered other forms and recorded nothing."""

    from test_native_straight_uv import _compared, canon

    from cftuv_envelope import backend
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1
    from cftuv_envelope.materialize import uv_straighten

    arguments, _reference, _native = _compared(monkeypatch)[0]
    monkeypatch.undo()
    monkeypatch.setattr(uv_straighten, "_ANCHORED", (SqrtSumV1.rational(1), uv_straighten.ZERO, uv_straighten.ZERO))
    approved.refresh()
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        found = uv_straighten.map_straight_uv(*arguments)
    expected = uv_straighten._straight_uv(*arguments)
    assert canon(found) == canon(expected)
    fallbacks = ledger.record().materialize_fallbacks
    assert any(item[0] == "NATIVE_PORT_STALE" and "materialize/uv_straighten.py:_straight_uv" in item[-1] for item in fallbacks), fallbacks


def _lists():
    """`(label, table, digest of an entry)` of every list of mirrored functions: `((file or module, name, digest), ...)`."""

    from cftuv_native import cost, effective_alpha_op, frame_op, materialize_hot_op, materialize_w1_op, snapshot_check_op

    def resolve(file, name):
        found = importlib.import_module("cftuv_envelope." + file[: -len(".py")].replace("/", "."))
        for part in name.split("."):
            found = getattr(found, part)
        return found

    shims = (materialize_hot_op, materialize_w1_op, snapshot_check_op, frame_op, effective_alpha_op)
    found = [(shim.__name__, shim.SHAPE_FUNCTIONS, lambda file, name, shim=shim: shim.source_digest(resolve(file, name)), lambda file: file[: -len(".py")].replace("/", ".")) for shim in shims]
    for label in ("TEMPLATE_RECORD_FUNCTIONS", "RESOLVE_ALPHAS_FUNCTIONS", "DENSITY_BINDINGS_FUNCTIONS", "DENSITY_TURN_FUNCTIONS"):
        found.append((label, getattr(cost, label), cost.oracle_digest, lambda module: module))
    return found


@needs_native
def test_every_list_of_mirrored_functions_covers_what_its_functions_read(monkeypatch):
    """In every list, the digest of a function that reads a module-level name moves with that name (here: rebound in the live module) and is the pinned one
    again after it; the pinned digests are the ones of this tree."""

    from cftuv_native import pin

    for label, table, digest, module_of in _lists():
        chosen = None
        for file, name, wanted in table:
            if not name:
                continue
            module = importlib.import_module("cftuv_envelope." + module_of(file))
            reads = pin.definition_reads(module, name)
            if reads:
                chosen = (file, name, wanted, module, reads.split("\n", 1)[0][len("# reads ") :])
                break
        assert chosen is not None, f"{label}: no function of the list reads a module-level name"
        file, name, wanted, module, read = chosen
        assert digest(file, name) == wanted, f"{label}: {file}:{name} is not at its pin"
        monkeypatch.setattr(module, read, MOVED)
        assert digest(file, name) != wanted, f"{label}: {file}:{name} does not see {read} moved"
        monkeypatch.undo()
        assert digest(file, name) == wanted


@needs_native
def test_a_moved_constant_of_a_cost_list_is_oracle_moved(monkeypatch):
    """`cost.template_oracle_unchanged()` (TEMPLATE_RECORD_NATIVE_V1: otherwise the recorder defers `ORACLE_MOVED`) and its kind: a constant the mirrored
    `_points_of` reads that moved is a moved oracle."""

    from cftuv_native import cost

    from cftuv_envelope.wavefront import coverage_template

    monkeypatch.setattr(cost, "_TEMPLATE_ORACLE", [])
    assert cost.template_oracle_unchanged()
    monkeypatch.setattr(cost, "_TEMPLATE_ORACLE", [])
    monkeypatch.setattr(coverage_template, "KIND_AHEAD", MOVED)
    assert not cost.template_oracle_unchanged()


def test_a_value_is_frozen_in_full_and_state_by_its_type():
    """The frozen values: numbers, strings, records and tuples in full; types, modules and callables by name (a wrapper that keeps the name is the function
    it wraps: a counter does not move the reference); a mutable container is state (a memory, a counter) - its type, never its content."""

    import functools
    import math
    from fractions import Fraction

    spec = importlib.util.spec_from_file_location("_cftuv_native_pin_frozen", ROOT / "native" / "cftuv-python" / "python" / "cftuv_native" / "pin.py")
    pin = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pin)

    @functools.wraps(math.hypot)
    def counted(*arguments):
        return math.hypot(*arguments)

    assert pin.frozen_value((1, "a", Fraction(1, 3), 0.5)) == ["tuple", "tuple", 1, "a", ["rational", 1, 3], ["float", (0.5).hex()]]
    assert pin.frozen_value(counted) == pin.frozen_value(math.hypot) != pin.frozen_value(lambda *arguments: 0.0)
    assert pin.frozen_value({"filled": 1}) == pin.frozen_value({}) == ["state", "builtins", "dict"]
    assert pin.frozen_value(math) == ["module", "math"]
