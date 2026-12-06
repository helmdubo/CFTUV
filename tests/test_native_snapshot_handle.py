"""SNAPSHOT_HANDLE_V1: снапшот холодного ответа байтами - тот же снапшот, пока его не читают, и обычный снапшот, как только читают.

Держится: (1) слепок проверки и признак карты-полосы путями фактов на объекте равны прежнему чтению (`snapshot_witness`, `carries_band`) - на
настоящих снапшотах корпуса; (2) ответ холодного домена несёт снапшот байтами только при заказе `NATIVE`, бэкенде задачи `NATIVE` и колесе с
`graph_facts`, и исход упаковки - счётчик домена; (3) снапшот байтами после пикла ответа - подкласс с тем же именем без развёрнутых полей, а чтение
поля, сравнение, хеш, пикл и копия дают ровно обычный снапшот.
"""

from __future__ import annotations

import copy
import pickle
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[1]
KERNEL_SRC = ROOT / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

from cftuv import envelope_snapshot_handle as handle  # noqa: E402
from cftuv.envelope_scan_memo import BAND_PATHS, carries_band  # noqa: E402
from cftuv.envelope_slots_pickle import dumps as slots_dumps  # noqa: E402
from cftuv.envelope_snapshot_check import WITNESS_PATHS, snapshot_witness  # noqa: E402
from envelope_fixture_bundles import host_exported_snapshot_paths  # noqa: E402
from surface_adjacency_field_corpus import load_snapshot  # noqa: E402

try:
    import cftuv_native
except ImportError:  # pragma: no cover - the extension is not built here
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "GRAPH_FACTS_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без graph_facts)"
)

UNFOLDED = ("building_patch89_fold_miter_v1", "sagging_wall_convex_partition_v1", "wall_noise_top_rung_clip_v1")
SNAPSHOT_PATHS = (*host_exported_snapshot_paths(), *(ROOT / "kernel" / "fixtures" / name / "analysis_snapshot.json" for name in UNFOLDED))


def _band_by_objects(snapshot) -> bool:
    from cftuv.envelope_chart_band import band_certificate_type

    band = band_certificate_type()
    return any(type(getattr(metric, "planarity_certificate", None)) is band for metric in snapshot.surface_metric_descriptors)


@pytest.mark.parametrize("path", SNAPSHOT_PATHS, ids=lambda path: path.parent.name)
def test_the_fact_paths_read_on_the_objects_what_the_witness_and_the_band_read(path):
    snapshot = load_snapshot(path.parent)
    revision, domains, sizes, surface = (handle.evaluate_path(snapshot, item) for item in WITNESS_PATHS)
    assert (revision, tuple(sorted(domains)), sizes, surface) == snapshot_witness(snapshot)
    (classes,) = (handle.evaluate_path(snapshot, item) for item in BAND_PATHS)
    from cftuv.envelope_chart_band import band_certificate_type

    band = band_certificate_type()
    assert ((band.__module__, band.__qualname__) in classes) is _band_by_objects(snapshot) is carries_band(snapshot)


def _task(backend="NATIVE"):
    return SimpleNamespace(backend=backend, domain_id="PD:7")


def _result(snapshot):
    return SimpleNamespace(snapshot=snapshot, export_counters=())


def _outcome(fields) -> str:
    (counter,) = fields["export_counters"]
    assert counter.value == 1 and counter.patch_domain_id == "PD:7"
    return counter.name


def test_a_reply_without_a_snapshot_is_untouched():
    assert handle.reply_fields(_task(), _result(None)) == {}


def test_the_snapshot_rides_pickled_when_the_order_or_the_backend_says_so(monkeypatch):
    snapshot = load_snapshot(SNAPSHOT_PATHS[0].parent)
    monkeypatch.setenv(handle.HANDLE_ENVIRONMENT, "pickle")
    fields = handle.reply_fields(_task(), _result(snapshot))
    assert "snapshot" not in fields and _outcome(fields) == handle.HANDLE_PICKLED
    monkeypatch.delenv(handle.HANDLE_ENVIRONMENT)
    fields = handle.reply_fields(_task("PYTHON"), _result(snapshot))
    assert "snapshot" not in fields and _outcome(fields) == handle.HANDLE_PICKLED
    monkeypatch.setenv(handle.HANDLE_ENVIRONMENT, "bytes")
    with pytest.raises(ValueError, match=handle.HANDLE_ENVIRONMENT):
        handle.reply_fields(_task(), _result(snapshot))


def test_without_the_reader_the_snapshot_rides_pickled_and_the_decline_is_named(monkeypatch):
    from cftuv_envelope import backend

    monkeypatch.setattr(backend, "_native", lambda: (None, "no wheel here"))
    handle.FALLBACKS.clear()
    snapshot = load_snapshot(SNAPSHOT_PATHS[0].parent)
    fields = handle.reply_fields(_task(), _result(snapshot))
    assert "snapshot" not in fields and _outcome(fields) == handle.HANDLE_DECLINED
    assert any(operation == "snapshot_pack" for _outcome_name, operation in handle.FALLBACKS)


def _received(snapshot):
    """Снапшот, как его получает родитель: ответ воркера со снапшотом байтами, пикл ответа (`slots_dumps`) и распикливание."""

    fields = handle.reply_fields(_task(), _result(snapshot))
    assert _outcome(fields) == handle.HANDLE_PACKED
    return pickle.loads(slots_dumps((fields["snapshot"], "the rest of the reply")))[0]


@needs_native
@pytest.mark.parametrize("path", SNAPSHOT_PATHS[:3] + SNAPSHOT_PATHS[-3:], ids=lambda path: path.parent.name)
def test_a_received_snapshot_is_bytes_until_read_and_then_the_same_snapshot(path):
    from cftuv_envelope.contracts.analysis import AnalysisSnapshotV1

    snapshot = load_snapshot(path.parent)
    try:
        cftuv_native.snapshot_pack(snapshot)
    except cftuv_native.NativePortUnsupported as error:
        pytest.skip(str(error))
    before = dict(handle.COUNTS)
    lazy = _received(snapshot)
    assert type(lazy) is handle.lazy_class() and isinstance(lazy, AnalysisSnapshotV1) and type(lazy).__name__ == "AnalysisSnapshotV1"
    assert handle.COUNTS["received"] == before["received"] + 1
    assert snapshot_witness(lazy) == snapshot_witness(snapshot) and carries_band(lazy) is carries_band(snapshot)
    assert handle.COUNTS["materialized"] == before["materialized"]
    # чтение поля разворачивает: дальше это тот же снапшот
    assert lazy.source_revision == snapshot.source_revision
    assert handle.COUNTS["materialized"] == before["materialized"] + 1 and handle.packed_bytes(lazy) is None
    assert lazy == snapshot and snapshot == lazy and hash(lazy) == hash(snapshot)
    assert snapshot_witness(lazy) == snapshot_witness(snapshot)
    for twin in (pickle.loads(pickle.dumps(lazy, protocol=5)), pickle.loads(slots_dumps(lazy)), copy.copy(lazy), copy.deepcopy(lazy)):
        assert type(twin) is AnalysisSnapshotV1 and twin == snapshot
    # развёрнутый снапшот байтами - байт в байт граф одного пикла снапшота воркера (его родитель получал прежде), и его пикл - пикл того графа: родитель
    # шлёт его воркеру как прежде (сравнивается пикл, а не порядок: порядок обхода `frozenset` зависит от истории вставок, а не только от элементов)
    received = pickle.loads(pickle.dumps(snapshot, protocol=5))
    assert pickle.dumps(lazy.plain(), protocol=5) == pickle.dumps(received, protocol=5)
    assert pickle.dumps(pickle.loads(pickle.dumps(lazy, protocol=5)), protocol=5) == pickle.dumps(pickle.loads(pickle.dumps(received, protocol=5)), protocol=5)


@needs_native
def test_a_received_snapshot_compares_and_hashes_by_value_before_it_is_read():
    snapshot = load_snapshot(SNAPSHOT_PATHS[0].parent)
    assert hash(_received(snapshot)) == hash(snapshot)
    assert _received(snapshot) == snapshot and snapshot == _received(snapshot)
    assert handle.lazy_class() is handle.lazy_class()
