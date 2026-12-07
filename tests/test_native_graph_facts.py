"""SNAPSHOT_HANDLE_V1: факты графа из байтов `graph_pack` портом (`cftuv_native.graph_facts`) против эталона питона (`envelope_snapshot_handle.evaluate_path`).

Держится одно: ответ порта на каждом пути РАВЕН ответу эталона на графе, который упакован (тот же порядок элементов: порт читает их в порядке буфера, а
буфер пишет порядок обхода упакованного `frozenset`), и путь, на который эталон отвечает `ValueError`, порт отказывает по имени (`NativePortUnsupported`).
Буфер, который `graph_unpack` не строит (неверный `Decimal`, член перечисления, которого нет, член множества, который не хешируется, ссылка на запись,
поля которой ещё читаются), и буфер, чьё множество питон соберёт меньшим (равные члены: `1` и `1.0`, дважды одна запись), порт отказывает по имени;
на испорченных буферах порт либо отказывает, либо отвечает как эталон на графе `graph_unpack`. Эталон держит пин времени выполнения
(`cftuv_native.host_oracle`): сдвинулся эталон - порт отказывает `NativePortStale`. На настоящих снапшотах корпуса слепок проверки и признак карты-полосы,
прочитанные из байтов, равны прочитанным на объекте.
"""

from __future__ import annotations

import dataclasses
import decimal
import enum
import random
import struct
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
KERNEL_SRC = ROOT / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

try:
    import cftuv_native
except ImportError:  # pragma: no cover - the extension is not built here
    cftuv_native = None

from cftuv import envelope_snapshot_handle as handle  # noqa: E402

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "GRAPH_FACTS_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без graph_facts)"
)


@needs_native
def test_the_oracle_of_the_port_is_the_pinned_one():
    """Пин времени выполнения: каждая функция эталона, которую повторяет порт, - та, с которой он снят (отпечаток - `pin.mirrored_digest`)."""

    from cftuv_native import host_oracle

    live = host_oracle.live_digests(host_oracle.GRAPH_FACTS_FUNCTIONS, handle.evaluate_path)
    moved = [f"{file}:{name}" for file, name, wanted in host_oracle.GRAPH_FACTS_FUNCTIONS if live[(file, name)] != wanted]
    assert not moved, f"{moved} changed: port the change to native/cftuv-python/src/graph_facts.rs, then update host_oracle.GRAPH_FACTS_FUNCTIONS"
    assert host_oracle.verdict(host_oracle.GRAPH_FACTS_OPERATION, host_oracle.GRAPH_FACTS_FUNCTIONS, handle.evaluate_path) == ("available",)


class Colour(str, enum.Enum):
    RED = "red"
    BLUE = "blue"


@dataclasses.dataclass(frozen=True, slots=True)
class Leaf:
    name: str
    amount: decimal.Decimal
    colour: Colour
    raw: bytes = b""


@dataclasses.dataclass(frozen=True, slots=True)
class Node:
    leaves: frozenset
    order: tuple
    weight: float
    flag: bool
    count: int
    extra: object = None
    names: frozenset = frozenset()


def _leaf(rng: random.Random, number: int) -> Leaf:
    return Leaf(f"leaf-{number}-é", decimal.Decimal(rng.choice(("1.5", "-0", "7"))), rng.choice(list(Colour)), bytes(rng.randrange(4)))


def _graph(rng: random.Random, depth: int = 0) -> Node:
    leaves = [_leaf(rng, number) for number in range(rng.randrange(4))]
    shared = leaves[0] if leaves else None
    child = _graph(rng, depth + 1) if depth < 2 and rng.random() < 0.6 else None
    return Node(
        frozenset(leaves),
        (*leaves, shared, child) if rng.random() < 0.5 else (),
        rng.choice((0.0, -0.0, 1.25, float("inf"))),
        rng.random() < 0.5,
        rng.randrange(-5, 5),
        child if rng.random() < 0.5 else rng.choice((None, "text", 3, 2.5, True)),
        frozenset(f"n{index}" for index in range(rng.randrange(3))),
    )


#: Пути, на которые эталон отвечает либо отказывает: поля, обход, длины, размеры множеств, классы, отсутствующее поле, лишний шаг.
PATHS = (
    (), ("?",), ("@",), ("count",), ("flag",), ("weight",), ("leaves", "#"), ("names", "#"), ("order", "#"), ("leaves", "*", "name"),
    ("leaves", "*", "name", "#"), ("leaves", "*", "colour", "@"), ("leaves", "*", "amount"), ("leaves", "*", "raw", "#"), ("leaves", "*", "@"),
    ("order", "*", "@"), ("order", "*", "name"), ("extra",), ("extra", "@"), ("extra", "?"), ("extra", "count"), ("extra", "leaves", "*", "name"),
    ("missing", "@"), ("missing",), ("missing", "name"), ("names", "*"), ("leaves", "?"), ("count", "#"), ("weight", "@"), ("leaves", "*", "colour"),
    ("extra", "extra", "order", "*", "colour", "@"), ("@", "@"), ("*",), ("#",),
)


def _oracle(value, path):
    try:
        return ("answer", handle.evaluate_path(value, path))
    except ValueError:
        return ("refused",)


def _port(data, path):
    try:
        return ("answer", cftuv_native.graph_facts(data, (path,), handle.evaluate_path)[0])
    except cftuv_native.NativePortUnsupported:
        return ("refused",)


def _same(found, wanted) -> bool:
    """Равенство ответов с типами (`True` не `1`, `-0.0` не `0.0`)."""

    if type(found) is not type(wanted):
        return False
    if isinstance(found, (list, tuple)):
        return len(found) == len(wanted) and all(_same(one, other) for one, other in zip(found, wanted))
    if isinstance(found, float):
        return repr(found) == repr(wanted)
    return found == wanted


@needs_native
@pytest.mark.parametrize("seed", range(40))
def test_every_path_answers_as_the_oracle_on_the_packed_graph(seed):
    rng = random.Random(seed)
    value = _graph(rng)
    data = cftuv_native.graph_pack(value)
    for path in PATHS:
        found, wanted = _port(data, path), _oracle(value, path)
        assert _same(found, wanted), (path, found, wanted)
    # одним вызовом - тот же ответ, что по одному
    answerable = [path for path in PATHS if _oracle(value, path)[0] == "answer"]
    together = cftuv_native.graph_facts(data, tuple(answerable), handle.evaluate_path)
    assert all(_same(one, handle.evaluate_path(value, path)) for one, path in zip(together, answerable))


@needs_native
def test_a_buffer_the_unpacker_refuses_is_a_named_refusal():
    data = cftuv_native.graph_pack(_graph(random.Random(3)))
    for broken in (b"", b"CGP1", data[:-1], data + b"\x00", b"XXXX" + data[4:], bytearray(data), memoryview(data)):
        with pytest.raises(cftuv_native.NativePortUnsupported, match="graph_facts"):
            if isinstance(broken, (bytearray, memoryview)):
                cftuv_native.graph_facts(broken, (("count", "?"),), handle.evaluate_path)  # не `bytes` - отказ по имени, а не голая ошибка
            else:
                cftuv_native.graph_facts(broken, ((),), handle.evaluate_path)
    for paths in (("count",), ((1,),), (("count", None),), None, 5):
        with pytest.raises(cftuv_native.NativePortUnsupported, match="graph_facts"):
            cftuv_native.graph_facts(data, paths, handle.evaluate_path)


# --------------------------------------------------------------------------
# Буферы, собранные руками: что `graph_unpack` не строит или строит меньшим
# --------------------------------------------------------------------------


def _varint(number: int) -> bytes:
    out = bytearray()
    while True:
        low, number = number & 0x7F, number >> 7
        out.append(low | (0x80 if number else 0))
        if not number:
            return bytes(out)


def _text(value: str) -> bytes:
    raw = value.encode("utf-8")
    return _varint(len(raw)) + raw


def _buffer(value: bytes, *classes) -> bytes:
    """`b"CGP1"`, таблица классов `(kind, класс)` и значение."""

    out = b"CGP1" + _varint(len(classes))
    for kind, cls in classes:
        names = [item.name for item in dataclasses.fields(cls)] if kind == 0 else []
        out += bytes([kind]) + _text(cls.__module__) + _text(cls.__qualname__) + _varint(len(names)) + b"".join(_text(name) for name in names)
    return out + value


def _int(number):
    return b"\x03" + struct.pack("<q", number)


def _float(number):
    return b"\x04" + struct.pack("<d", number)


def _str(text):
    return b"\x05" + _text(text)


def _tuple(*items):
    return b"\x07" + _varint(len(items)) + b"".join(items)


def _set(*items):
    return b"\x08" + _varint(len(items)) + b"".join(items)


def _decimal(text):
    return b"\x09" + _text(text)


def _member(index, held):
    return b"\x0a" + _varint(index) + held


def _record(index, *fields):
    return b"\x0b" + _varint(index) + b"".join(fields)


def _ref(index):
    return b"\x0c" + _varint(index)


_TRUE = b"\x02"
_NONE = b"\x00"


class Level(enum.IntEnum):
    LOW = 1
    HIGH = 2


@dataclasses.dataclass(frozen=True, slots=True)
class Pair:
    left: object
    right: object


@dataclasses.dataclass(frozen=True, slots=True, eq=False)
class Token:
    label: object


@dataclasses.dataclass(frozen=True, slots=True)
class OwnHash:
    label: object

    def __hash__(self):
        raise TypeError("OwnHash refuses to hash")


@dataclasses.dataclass(frozen=True, slots=True)
class OwnEquality:
    label: object

    def __eq__(self, other):
        return True

    def __hash__(self):
        return 0


def _unpacked(data):
    try:
        return ("built", cftuv_native.graph_unpack(data))
    except Exception as error:  # noqa: BLE001 - любой отказ сборки
        return ("refused", type(error).__name__)


#: `(имя, буфер)`: множества, которые питон соберёт меньшим, чем перечисляет буфер (равные члены).
_COLLAPSING = (
    ("int and float", _buffer(_set(_int(1), _float(1.0)))),
    ("int and bool", _buffer(_set(_int(1), _TRUE))),
    ("the same str twice", _buffer(_set(_str("a"), _ref(0)))),
    ("equal str", _buffer(_set(_str("a"), _str("a")))),
    ("int and Decimal", _buffer(_set(_decimal("1.0"), _int(1)))),
    ("float and Decimal", _buffer(_set(_decimal("0.5"), _float(0.5)))),
    ("-0.0 and 0", _buffer(_set(_float(-0.0), _int(0)))),
    ("int and IntEnum", _buffer(_set(_member(0, _int(2)), _int(2)), (1, Level))),
    ("one enum member twice", _buffer(_set(_member(0, _str("red")), _member(0, _str("red"))), (1, Colour))),
    ("equal tuples", _buffer(_set(_tuple(_int(1), _str("x")), _tuple(_float(1.0), _str("x"))))),
    ("equal records", _buffer(_set(_record(0, _int(1), _str("x")), _record(0, _int(1), _str("x"))), (0, Pair))),
    ("one record twice", _buffer(_set(_record(0, _int(1), _NONE), _ref(0)), (0, Pair))),
    ("equal sets", _buffer(_set(_set(_int(1), _int(2)), _set(_int(2), _int(1))))),
    ("a collapsing set in a field", _buffer(_record(0, _set(_int(3), _float(3.0)), _NONE), (0, Pair))),
)

#: `(имя, буфер)`: буферы, которые `graph_unpack` не строит.
_UNBUILT = (
    ("a Decimal text", _buffer(_decimal("one and a half"))),
    ("an enum value that is not a member", _buffer(_member(0, _str("green")), (1, Colour))),
    ("an enum value that is a record", _buffer(_member(1, _record(0, _int(1), _int(2))), (0, Pair), (1, Colour))),
    ("a signalling NaN in a set", _buffer(_set(_decimal("sNaN")))),
    ("a record whose hash raises in a set", _buffer(_set(_record(0, _str("x"))), (0, OwnHash))),
    ("a set holding the record being read", _buffer(_record(0, _set(_ref(0)), _NONE), (0, Pair))),
)


@needs_native
@pytest.mark.parametrize("name,data", _COLLAPSING, ids=[name for name, _ in _COLLAPSING])
def test_a_set_python_would_build_smaller_is_refused_by_name(name, data):
    kind, built = _unpacked(data)
    assert kind == "built", built
    with pytest.raises(cftuv_native.NativePortUnsupported, match="frozenset"):
        cftuv_native.graph_facts(data, (("#",), ("?",)), handle.evaluate_path)


@needs_native
@pytest.mark.parametrize("name,data", _UNBUILT, ids=[name for name, _ in _UNBUILT])
def test_a_buffer_graph_unpack_does_not_build_is_refused_by_name(name, data):
    assert _unpacked(data)[0] == "refused"
    with pytest.raises(cftuv_native.NativePortUnsupported, match="graph_facts"):
        cftuv_native.graph_facts(data, ((),), handle.evaluate_path)


@needs_native
def test_sets_of_unequal_members_are_answered_as_python_builds_them():
    """Члены, которые питон различает (два NaN - два объекта, записи по тождеству, `1` и `"1"`, `Level.LOW` и `2`), считаются, как в собранном множестве."""

    nan = float("nan")
    cases = (
        _buffer(_set(_float(nan), _float(nan))),
        _buffer(_set(_record(0, _int(1)), _record(0, _int(1))), (0, Token)),
        _buffer(_set(_int(1), _str("1"), _decimal("1.5"), _float(2.5), _NONE, _tuple())),
        _buffer(_set(_member(0, _int(1)), _int(2), _decimal("NaN"), _decimal("NaN")), (1, Level)),
        _buffer(_set(_member(0, _str("red")), _member(0, _str("blue")), _str("green")), (1, Colour)),
        _buffer(_set(_set(_int(1)), _set(_int(2)), _tuple(_int(1)))),
    )
    for data in cases:
        built = cftuv_native.graph_unpack(data)
        assert cftuv_native.graph_facts(data, (("#",),), handle.evaluate_path) == [len(built)] == [handle.evaluate_path(built, ("#",))]


@needs_native
def test_a_set_of_members_whose_equality_is_their_own_is_refused():
    data = _buffer(_set(_record(0, _int(1)), _record(0, _int(2))), (0, OwnEquality))
    assert len(cftuv_native.graph_unpack(data)) == 1  # своё `__eq__` всё равняет
    with pytest.raises(cftuv_native.NativePortUnsupported, match="frozenset"):
        cftuv_native.graph_facts(data, (("#",),), handle.evaluate_path)


def _norm(value, unordered: bool = False):
    """Ответ для сравнения: числа с типом и битами, списки по порядку (`unordered` - как мультимножество: обход `frozenset`)."""

    if isinstance(value, float):
        return ("float", struct.pack("<d", value))
    if isinstance(value, (list, tuple)):
        items = [_norm(item) for item in value]
        return (type(value).__name__, tuple(sorted(items, key=repr)) if unordered else tuple(items))
    return (type(value).__name__, value)


#: Пути разбора испорченных буферов: поля `Node`, обходы, длины, классы.
_FUZZ_PATHS = (
    (), ("#",), ("?",), ("@",), ("*",), ("*", "#"), ("*", "@"), ("count",), ("weight",), ("flag",), ("leaves", "#"), ("leaves", "*", "name"),
    ("leaves", "*", "amount"), ("leaves", "*", "colour", "@"), ("order", "*", "@"), ("extra", "@"), ("extra", "count"), ("names", "*"), ("leaves", "?"),
)


@needs_native
def test_a_mutated_buffer_is_refused_by_name_or_answered_as_the_graph_graph_unpack_builds():
    """Испорченные буферы (замена, вставка, удаление байта, обрезка): порт либо отказывает `NativePortUnsupported`, либо буфер строится и ответ равен
    ответу эталона на собранном графе (обход `frozenset` - как мультимножество). Ни одной голой ошибки."""

    rng = random.Random(20261206)
    answered = 0
    for seed in range(60):
        data = cftuv_native.graph_pack(_graph(random.Random(seed)))
        for _ in range(60):
            mutated = bytearray(data)
            choice = rng.randrange(4)
            at = rng.randrange(4, len(mutated))
            if choice == 0:
                mutated[at] = rng.randrange(256)
            elif choice == 1:
                del mutated[at]
            elif choice == 2:
                mutated.insert(at, rng.randrange(256))
            else:
                mutated = mutated[:at]
            mutated = bytes(mutated)
            for path in _FUZZ_PATHS:
                try:
                    (found,) = cftuv_native.graph_facts(mutated, (path,), handle.evaluate_path)
                except cftuv_native.NativePortUnsupported:
                    continue
                kind, built = _unpacked(mutated)
                assert kind == "built", (path, built, mutated.hex())
                unordered = "*" in path
                assert _norm(found, unordered) == _norm(handle.evaluate_path(built, path), unordered), (path, mutated.hex())
                answered += 1
    assert answered > 1000


# --------------------------------------------------------------------------
# Настоящие снапшоты: слепок и карта-полоса из байтов
# --------------------------------------------------------------------------


def _big_ints(value, seen=None) -> int:
    """Число `int` шире 64 бит в графе снапшота (точные дроби сертификатов метрики: `ExactRationalV1`)."""

    seen = set() if seen is None else seen
    if type(value) is int:
        return int(not -(2**63) <= value < 2**63)
    if value is None or isinstance(value, (bool, float, str, bytes)) or id(value) in seen:
        return 0
    seen.add(id(value))
    if isinstance(value, (tuple, frozenset)):
        return sum(_big_ints(item, seen) for item in value)
    if dataclasses.is_dataclass(value):
        return sum(_big_ints(getattr(value, item.name), seen) for item in dataclasses.fields(value))
    return 0


def _field_snapshot_paths():
    if str(ROOT / "tests") not in sys.path:
        sys.path.insert(0, str(ROOT / "tests"))
    from envelope_fixture_bundles import host_exported_snapshot_paths

    unfolded = ("building_patch89_fold_miter_v1", "sagging_wall_convex_partition_v1", "wall_noise_top_rung_clip_v1")
    return (*host_exported_snapshot_paths(), *(ROOT / "kernel" / "fixtures" / name / "analysis_snapshot.json" for name in unfolded))


@needs_native
@pytest.mark.parametrize("path", _field_snapshot_paths(), ids=lambda path: path.parent.name)
def test_the_witness_and_the_band_read_from_the_bytes_of_a_field_snapshot_as_on_the_object(path):
    from surface_adjacency_field_corpus import load_snapshot

    from cftuv.envelope_scan_memo import BAND_PATHS, carries_band
    from cftuv.envelope_snapshot_check import WITNESS_PATHS, snapshot_witness

    snapshot = load_snapshot(path.parent)
    if _big_ints(snapshot):
        # SNAPSHOT_HANDLE_BIG_INT_DECLINE_V1: упаковка не несёт `int` шире 64 бит (точные дроби сертификатов метрики) и отказывает ПО ИМЕНИ;
        # снапшот едет пиклом, читать из байтов нечего. Отказ проверяется, а не пропускается.
        with pytest.raises(cftuv_native.NativePortUnsupported, match="an int beyond 64 bits"):
            cftuv_native.snapshot_pack(snapshot)
        return
    data = cftuv_native.snapshot_pack(snapshot)
    for paths in (WITNESS_PATHS, BAND_PATHS):
        assert all(_same(one, handle.evaluate_path(snapshot, item)) for one, item in zip(cftuv_native.graph_facts(data, paths, handle.evaluate_path), paths))
    before = dict(handle.COUNTS)
    lazy = handle.lazy_snapshot(data)
    assert snapshot_witness(lazy) == snapshot_witness(snapshot)
    assert carries_band(lazy) is carries_band(snapshot)
    assert handle.COUNTS["materialized"] == before["materialized"] and handle.COUNTS["facts"] == before["facts"] + 2
