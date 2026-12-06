"""SNAPSHOT_HANDLE_V1: факты графа из байтов `graph_pack` портом (`cftuv_native.graph_facts`) против эталона питона (`envelope_snapshot_handle.evaluate_path`).

Держится одно: ответ порта на каждом пути РАВЕН ответу эталона на графе, который упакован (тот же порядок элементов: порт читает их в порядке буфера, а
буфер пишет порядок обхода упакованного `frozenset`), и путь, на который эталон отвечает `ValueError`, порт отказывает по имени (`NativePortUnsupported`).
Эталон сверяется по отпечатку исходника: сдвинулся эталон - порт надо догнать. На настоящих снапшотах корпуса слепок проверки и признак карты-полосы,
прочитанные из байтов, равны прочитанным на объекте.
"""

from __future__ import annotations

import dataclasses
import decimal
import enum
import hashlib
import inspect
import random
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

#: Отпечаток эталона, с которого снят порт (`graph_facts.rs`): исходники функций, которые он повторяет. Другой - эталон сдвинулся без порта.
ORACLE = ("evaluate_path", "_field_names", "_absent_class")
ORACLE_DIGEST = "df09fb140a4dc63f7916a890212e725a382ca0dea944e30e6243655b7f1c7733"

_PIN: list = []


def _reads(module, name: str) -> str:
    """What `name` reads from its module (`cftuv_native.pin.definition_reads`, MIRRORED_READS_V1; the pin loaded without the extension)."""

    import importlib.util

    if not _PIN:
        spec = importlib.util.spec_from_file_location("_cftuv_native_pin_reads", ROOT / "native" / "cftuv-python" / "python" / "cftuv_native" / "pin.py")
        found = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(found)
        _PIN.append(found)
    return _PIN[0].definition_reads(module, name)


def _oracle_digest() -> str:
    digest = hashlib.sha256()
    for name in ORACLE:
        digest.update((inspect.getsource(getattr(handle, name)).replace("\r\n", "\n") + _reads(handle, name)).encode("utf-8"))
    return digest.hexdigest()


def test_the_oracle_of_the_port_did_not_move():
    assert _oracle_digest() == ORACLE_DIGEST, "evaluate_path (or a function it calls) changed: port the change to native/cftuv-python/src/graph_facts.rs, then update ORACLE_DIGEST"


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
        return ("answer", cftuv_native.graph_facts(data, (path,))[0])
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
    together = cftuv_native.graph_facts(data, tuple(answerable))
    assert all(_same(one, handle.evaluate_path(value, path)) for one, path in zip(together, answerable))


@needs_native
def test_a_buffer_the_unpacker_refuses_is_a_named_refusal():
    data = cftuv_native.graph_pack(_graph(random.Random(3)))
    for broken in (b"", b"CGP1", data[:-1], data + b"\x00", b"XXXX" + data[4:]):
        with pytest.raises(cftuv_native.NativePortUnsupported, match="graph_facts"):
            cftuv_native.graph_facts(broken, ((),))
    with pytest.raises(cftuv_native.NativePortUnsupported, match="not a tuple"):
        cftuv_native.graph_facts(data, ("count",))


# --------------------------------------------------------------------------
# Настоящие снапшоты: слепок и карта-полоса из байтов
# --------------------------------------------------------------------------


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
    try:
        data = cftuv_native.snapshot_pack(snapshot)
    except cftuv_native.NativePortUnsupported as error:  # граф, которого упаковка не несёт: снапшот едет пиклом, и читать из байтов нечего
        pytest.skip(str(error))
    for paths in (WITNESS_PATHS, BAND_PATHS):
        assert all(_same(one, handle.evaluate_path(snapshot, item)) for one, item in zip(cftuv_native.graph_facts(data, paths), paths))
    before = dict(handle.COUNTS)
    lazy = handle.lazy_snapshot(data)
    assert snapshot_witness(lazy) == snapshot_witness(snapshot)
    assert carries_band(lazy) is carries_band(snapshot)
    assert handle.COUNTS["materialized"] == before["materialized"] and handle.COUNTS["facts"] == before["facts"] + 2
