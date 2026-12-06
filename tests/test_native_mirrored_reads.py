"""MIRRORED_READS_V1 (the review of COLD-3): the digest of a function the Rust code mirrors covers what it reads from its module.

A module constant (`uv_straighten._ANCHORED`, `parametric._ZERO_PAIR`) or an import (`hypot`, `sqrt_sum_binary64`) that moved - in the file or in the live
module - is a moved function (a function the module defines is read by its name: a tool's counter around it moves nothing): `materialize_hot` is `stale(<file>:<function>)` at the next verdict and the dispatcher answers by the
reference with the named fallback; every other digest list (`SHAPE_FUNCTIONS` of the shims, `cost.*_FUNCTIONS`) sees the moved function the same way
(`NATIVE_PORT_STALE`, `ORACLE_MOVED` or `reference_drift`, as its operation names a moved function).

MIRRORED_READS_PORTABLE_V1: the text is the same on every interpreter, platform and set of packages (a probe package of every kind is pinned by a literal);
a name whose form would be the interpreter's (a C function, a numpy function, an optional import) is read by its statement, and an import by its identity.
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
    found.append(("materialize_hot_op.TAIL_FUNCTIONS", materialize_hot_op.TAIL_FUNCTIONS, lambda file, name: materialize_hot_op.source_digest(resolve(file, name)), lambda file: file[: -len(".py")].replace("/", ".")))
    found.append(("materialize_hot_op.EVENT_TABLE_FUNCTIONS", materialize_hot_op.EVENT_TABLE_FUNCTIONS, lambda file, name: materialize_hot_op.source_digest(resolve(file, name)), lambda file: file[: -len(".py")].replace("/", ".")))
    found.append(("materialize_hot_op.HANDLE_FUNCTIONS", materialize_hot_op.HANDLE_FUNCTIONS, lambda file, name: materialize_hot_op.source_digest(resolve(file, name)), lambda file: file[: -len(".py")].replace("/", ".")))
    found.append(("materialize_w1_op.COVERED_REGIONS_FUNCTIONS", materialize_w1_op.COVERED_REGIONS_FUNCTIONS, lambda file, name: materialize_w1_op.source_digest(resolve(file, name)), lambda file: file[: -len(".py")].replace("/", ".")))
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
            # a name the module only defines is read by its name (its body is its own digest): the first name read by its value is the one that moves
            moving = [block.partition("\n")[0] for block in reads.split("# reads ")[1:] if not block.rstrip().endswith("# = definition")]
            if moving:
                chosen = (file, name, wanted, module, moving[0])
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


def _pin():
    """The pin loaded by its path (no extension needed: the host job has none)."""

    spec = importlib.util.spec_from_file_location("_cftuv_native_pin_frozen", ROOT / "native" / "cftuv-python" / "python" / "cftuv_native" / "pin.py")
    pin = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(pin)
    return pin


def test_a_value_is_frozen_in_full_and_state_by_its_type():
    """MIRRORED_READS_PORTABLE_V1: data in full; a record, a class, a function or a module of the tree by its name (a wrapper that keeps the name is the
    function it wraps: a counter does not move the reference); a mutable container is state, never its content; a C function, a foreign module or class
    and any other object are opaque - their names are the interpreter's (`decimal.localcontext` is `_decimal` on 3.13 and `decimal` on 3.11)."""

    import decimal
    import functools
    import math
    from fractions import Fraction

    from cftuv_envelope import _cpython311
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    pin = _pin()

    @functools.wraps(_cpython311.left_fold_sum)
    def counted(*arguments):
        return _cpython311.left_fold_sum(*arguments)

    assert pin.frozen_value((1, "a", Fraction(1, 3), 0.5, None, True)) == ["tuple", 1, "a", ["rational", 1, 3], ["float", (0.5).hex()], None, True]
    assert pin.frozen_value(counted) == pin.frozen_value(_cpython311.left_fold_sum) == ["callable", "cftuv_envelope._cpython311", "left_fold_sum"]
    assert pin.frozen_value(lambda *arguments: 0.0) == ["opaque"]
    assert pin.frozen_value({"filled": 1}) == pin.frozen_value([]) == ["state"]
    assert pin.frozen_value(_cpython311) == ["module", "cftuv_envelope._cpython311"]
    assert pin.frozen_value(SqrtSumV1) == ["type", "cftuv_envelope.exact_sqrt_sum", "SqrtSumV1"]
    for foreign in (math, math.hypot, decimal.localcontext, decimal.Decimal, functools.partial(math.hypot, 1.0), object()):
        assert pin.frozen_value(foreign) == ["opaque"], foreign


#: A package of every kind of name a mirrored function reads, written to a temporary directory: its canonical text and digest are literals below, so an
#: interpreter, a platform or a package version that renders one of the kinds otherwise fails here, on every CI job (MIRRORED_READS_PORTABLE_V1).
PROBE = {
    "__init__.py": "",
    "values.py": 'BITS = 53\n\n\ndef helper(value):\n    return value\n',
    "reader.py": '''"""Every kind of module-level name a mirrored function reads."""

import struct
from dataclasses import dataclass
from decimal import ROUND_HALF_EVEN, Context, Decimal, localcontext
from enum import Enum
from fractions import Fraction
from math import hypot

from . import values
from .values import BITS, helper

try:
    import _mirrored_canon_probe_absent as optional
except ImportError:
    optional = None


class Kind(Enum):
    A = "a"


@dataclass(frozen=True)
class Point:
    x: int
    y: Fraction


LIMIT = 7
NAME = "probe"
SCALE = 0.1
WIDE = 1j
RAW = b"\\x00\\x01"
TENTH = Decimal("0.1")
CONTEXT = Context(prec=40, rounding=ROUND_HALF_EVEN, Emin=-999, Emax=999, traps=[])
PAIR = (1, Fraction(1, 3), Kind.A, None, True)
ORIGIN = Point(0, Fraction(1, 2))
FLAGS = frozenset({2, 1})
CACHE: dict = {}
PACKER = struct.Struct("<d")
KINDS = Kind
SHAPE = helper
if LIMIT > 3:
    BRANCH = 1
else:
    BRANCH = 2
COUNT = 1
COUNT += 1


def own(value):
    return value


def reader(value):
    with localcontext(CONTEXT):
        tenth = Decimal(value) * TENTH
    return (
        LIMIT, NAME, SCALE, WIDE, RAW, tenth, PAIR, ORIGIN, FLAGS, CACHE, PACKER, KINDS, SHAPE, BRANCH, COUNT, optional, hypot(3, 4), own(value), Kind, Point,
        values.BITS, values.helper, BITS, helper, struct.pack, Fraction,
    )
''',
}
PROBE_READS = r'''# reads BITS
from .values import BITS, helper
# = 53
# reads BRANCH
    BRANCH = 1
    BRANCH = 2
# = conditional
# reads CACHE
CACHE: dict = {}
# = ["state"]
# reads CONTEXT
CONTEXT = Context(prec=40, rounding=ROUND_HALF_EVEN, Emin=-999, Emax=999, traps=[])
# = ["decimal context",40,"ROUND_HALF_EVEN",-999,999,1,0,[]]
# reads COUNT
COUNT = 1
COUNT += 1
# = conditional
# reads Decimal
from decimal import ROUND_HALF_EVEN, Context, Decimal, localcontext
# = "imported"
# reads FLAGS
FLAGS = frozenset({2, 1})
# = ["frozenset",1,2]
# reads Fraction
from fractions import Fraction
# = "imported"
# reads KINDS
KINDS = Kind
# = ["type","_mirrored_canon_probe.reader","Kind"]
# reads Kind
ClassDef Kind
# = definition
# reads LIMIT
LIMIT = 7
# = 7
# reads NAME
NAME = "probe"
# = "probe"
# reads ORIGIN
ORIGIN = Point(0, Fraction(1, 2))
# = ["record","_mirrored_canon_probe.reader","Point",["x",0],["y",["rational",1,2]]]
# reads PACKER
PACKER = struct.Struct("<d")
# = ["opaque"]
# reads PAIR
PAIR = (1, Fraction(1, 3), Kind.A, None, True)
# = ["tuple",1,["rational",1,3],["enum","_mirrored_canon_probe.reader","Kind","A"],null,true]
# reads Point
ClassDef Point
# = definition
# reads RAW
RAW = b"\x00\x01"
# = ["bytes","0001"]
# reads SCALE
SCALE = 0.1
# = ["float","0x1.999999999999ap-4"]
# reads SHAPE
SHAPE = helper
# = ["callable","_mirrored_canon_probe.values","helper"]
# reads TENTH
TENTH = Decimal("0.1")
# = ["decimal","0.1"]
# reads WIDE
WIDE = 1j
# = ["complex","0x0.0p+0","0x1.0000000000000p+0"]
# reads helper
from .values import BITS, helper
# = ["callable","_mirrored_canon_probe.values","helper"]
# reads hypot
from math import hypot
# = "imported"
# reads localcontext
from decimal import ROUND_HALF_EVEN, Context, Decimal, localcontext
# = "imported"
# reads optional
    import _mirrored_canon_probe_absent as optional
    optional = None
# = conditional
# reads own
FunctionDef own
# = definition
# reads struct
import struct
# = "imported"
# reads values
from . import values
# = ["module","_mirrored_canon_probe.values"]
# reads values.BITS = 53
# reads values.helper = ["callable","_mirrored_canon_probe.values","helper"]
'''
PROBE_DIGEST = "0bc65ecefe7b1a25931fbf331a1fd435d344a299e421f5576f5d9b01f9fb0eda"


def _probe(directory: Path):
    """The probe package written to `directory` and imported (on `sys.path` while it is imported); the caller forgets its modules."""

    package = directory / "_mirrored_canon_probe"
    package.mkdir()
    for name, text in PROBE.items():
        (package / name).write_bytes(text.encode("utf-8"))
    sys.path.insert(0, str(directory))
    importlib.invalidate_caches()
    try:
        return importlib.import_module("_mirrored_canon_probe.reader")
    finally:
        sys.path.remove(str(directory))


def _forget_probe() -> None:
    for name in [name for name in sys.modules if name.split(".")[0] == "_mirrored_canon_probe"]:
        del sys.modules[name]


def test_the_canonical_text_of_every_kind_is_a_literal(tmp_path, monkeypatch):
    """The text and the digest of the probe are the same on 3.10, 3.11 and 3.13, on Windows and Linux, with or without the extension; the live check still
    sees a rebound import (`hypot`), a moved constant (`LIMIT`) and a moved own import (`BITS`), and a wrapper of an own function moves nothing."""

    import functools

    pin = _pin()
    _forget_probe()
    try:
        probe = _probe(tmp_path)
        assert pin.definition_reads(probe, "reader") == PROBE_READS
        assert pin.mirrored_digest(probe.reader) == PROBE_DIGEST
        for name, value in (("hypot", lambda *arguments: 0.0), ("LIMIT", 8), ("BITS", 54), ("localcontext", lambda context: context)):
            monkeypatch.setattr(probe, name, value)
            assert pin.mirrored_digest(probe.reader) != PROBE_DIGEST, name
            monkeypatch.undo()
        monkeypatch.setattr(probe, "helper", functools.wraps(probe.helper)(lambda value: value))
        assert pin.mirrored_digest(probe.reader) == PROBE_DIGEST
    finally:
        _forget_probe()
