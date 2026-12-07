"""SNAPSHOT_HANDLE_V1: снапшот холодного ответа байтами - тот же снапшот, пока его не читают, и обычный снапшот, как только читают.

Держится: (1) слепок проверки и признак карты-полосы путями фактов на объекте равны прежнему чтению (`snapshot_witness`, `carries_band`) - на
настоящих снапшотах корпуса; (2) ответ холодного домена несёт снапшот байтами только при заказе `NATIVE`, бэкенде задачи `NATIVE` и колесе с
`graph_facts`, и исход упаковки - счётчик домена; (3) снапшот байтами после пикла ответа - подкласс с тем же именем без развёрнутых полей, а чтение
поля, сравнение, хеш, пикл и копия дают ровно обычный снапшот; (4) любому читателю, кроме фактов, он - обычный снапшот (общий приём «обычной формы»
BATCH_HANDLE_NATIVE_V1): `__class__`, `replace`, конструктор, писатель кодека, подготовка в родителе (её байты восстановления - байты обычного снапшота),
пикл любого протокола и пикл записей (`slots_dumps`, пикл подготовок для воркеров `PreparationBlobsV1`) - байт в байт байты обычного; (5) разворот -
один на снапшот: читатели разных потоков видят одни и те же объекты.
"""

from __future__ import annotations

import copy
import dataclasses
import pickle
import sys
import threading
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


@needs_native
@pytest.mark.parametrize("path", SNAPSHOT_PATHS[:3], ids=lambda path: path.parent.name)
def test_a_received_snapshot_is_bytes_until_read_and_then_the_same_snapshot(path):
    from cftuv_envelope.contracts.analysis import AnalysisSnapshotV1

    snapshot = load_snapshot(path.parent)
    assert _big_ints(snapshot) == 0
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
@pytest.mark.parametrize("path", SNAPSHOT_PATHS[-3:], ids=lambda path: path.parent.name)
def test_a_snapshot_with_an_int_beyond_64_bits_rides_pickled_and_the_decline_is_named(path):
    """Точная дробь сертификата метрики шире 64 бит (near-planar, развёртка) - законный снапшот, который `graph_pack` не несёт: он едет пиклом, как до
    ручки, домен несёт счётчик `HANDLE_DECLINED`, откат назван (`FALLBACKS`, операция `snapshot_pack`, причина), а родитель получает тот же снапшот.
    Не пропуск: это объявленный исход ручки (корпус EXPORT: building 10 из 122 ответов, cover008 26 из 1053)."""

    from cftuv_envelope.contracts.analysis import AnalysisSnapshotV1

    snapshot = load_snapshot(path.parent)
    assert _big_ints(snapshot) > 0
    with pytest.raises(cftuv_native.NativePortUnsupported, match="an int beyond 64 bits"):
        cftuv_native.snapshot_pack(snapshot)
    handle.FALLBACKS.clear()
    before = dict(handle.COUNTS)
    fields = handle.reply_fields(_task(), _result(snapshot))
    assert "snapshot" not in fields and _outcome(fields) == handle.HANDLE_DECLINED
    ((_outcome_name, operation), (count, detail)) = handle.FALLBACKS.popitem()
    assert operation == "snapshot_pack" and count == 1 and "an int beyond 64 bits" in detail and not handle.FALLBACKS
    # ответ без поля `snapshot` в изменениях несёт сам снапшот: родитель распикливает обычный снапшот
    received = pickle.loads(slots_dumps((_result(snapshot).snapshot, "the rest of the reply")))[0]
    assert type(received) is AnalysisSnapshotV1 and received == snapshot and handle.COUNTS == before


@needs_native
def test_a_received_snapshot_compares_and_hashes_by_value_before_it_is_read():
    snapshot = load_snapshot(SNAPSHOT_PATHS[0].parent)
    assert hash(_received(snapshot)) == hash(snapshot)
    assert _received(snapshot) == snapshot and snapshot == _received(snapshot)
    assert handle.lazy_class() is handle.lazy_class()


# --------------------------------------------------------------------------
# Обычная форма: снапшот байтами - обычный снапшот любому читателю, кроме фактов
# --------------------------------------------------------------------------

_PATCH10 = ROOT / "kernel" / "fixtures" / "building_patch10_density4_v1"


def _patch10():
    """Снапшот и запрос фикстуры ядра, снапшот байтами `graph_pack` и обычный граф тех же байтов (`graph_unpack`: граф, который развернёт снапшот байтами)."""

    import cftuv_envelope as kernel

    snapshot = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt((_PATCH10 / "analysis_snapshot.json").read_bytes()).record
    request = kernel.DecalRequestCodecV1.loads((_PATCH10 / "decal_request.json").read_bytes())
    blob = cftuv_native.snapshot_pack(snapshot)
    return snapshot, request, blob


@needs_native
def test_a_snapshot_of_bytes_is_the_plain_snapshot_to_replace_the_constructor_and_the_writer():
    import cftuv_envelope as kernel
    from cftuv_envelope._metric_wire import canonicalize_metric_wire_record
    from cftuv_envelope.contracts.analysis import AnalysisSnapshotV1

    snapshot, request, blob = _patch10()
    lazy = handle.lazy_snapshot(blob)
    assert lazy.__class__ is AnalysisSnapshotV1 and type(lazy) is handle.lazy_class() and handle.packed_bytes(lazy) == blob
    names = [item.name for item in dataclasses.fields(AnalysisSnapshotV1)]
    copies = [dataclasses.replace(lazy), type(lazy)(**{name: getattr(snapshot, name) for name in names})]
    if hasattr(copy, "replace"):  # 3.13
        copies.append(copy.replace(lazy))
    for found in copies:
        assert type(found) is AnalysisSnapshotV1 and found == snapshot
    fresh = handle.lazy_snapshot(blob)
    assert kernel.AnalysisSnapshotCodecV1.dumps(fresh) == kernel.AnalysisSnapshotCodecV1.dumps(snapshot)
    canonical, receipt = canonicalize_metric_wire_record(handle.lazy_snapshot(blob))
    wanted, wanted_receipt = canonicalize_metric_wire_record(snapshot)
    assert type(canonical) is AnalysisSnapshotV1 and canonical == wanted and receipt == wanted_receipt


@needs_native
def test_every_pickle_of_a_snapshot_of_bytes_is_the_plain_graphs_bytes():
    """Пикл каждого протокола, пикл записей (`slots_dumps`) и пикл подготовки для воркеров (`PreparationBlobsV1`, `envelope_queue_pool`) - байты обычного
    графа тех же байтов, до чтения и после; снапшот, встреченный дважды, пиклится как один объект."""

    _snapshot, _request, blob = _patch10()
    plain = cftuv_native.graph_unpack(blob)
    for read in (False, True):
        lazy = handle.lazy_snapshot(blob)
        if read:
            lazy.source_revision  # noqa: B018 - чтение поля разворачивает
        for protocol in range(pickle.HIGHEST_PROTOCOL + 1):
            assert pickle.dumps(lazy, protocol=protocol) == pickle.dumps(plain, protocol=protocol), (read, protocol)
        assert slots_dumps(lazy) == slots_dumps(plain)
        assert slots_dumps((lazy, "between", lazy)) == slots_dumps((plain, "between", plain))
        assert pickle.dumps([lazy, lazy], protocol=5) == pickle.dumps([plain, plain], protocol=5)
    assert cftuv_native.graph_pack((lazy, lazy)) == cftuv_native.graph_pack((plain, plain))


@needs_native
def test_a_parent_side_preparation_of_a_snapshot_of_bytes_is_the_plain_snapshots_preparation():
    """Ревью HOST-2: холодный домен, который считает родитель (`_produce_cold_in_parent`, контекст UV Hotspot, отладочная сессия), готовится из снапшота
    байтами. Подготовка - та же, что из обычного снапшота: исход, запись нативной подготовки (её писатель прежде отказывал ручке по имени) и пикл
    подготовки для воркеров (`PreparationBlobsV1`) без замеров времени (`timings` - часы, не ответ)."""

    from cftuv.envelope_production_task import prepare_for_production_recorded
    from cftuv.envelope_queue_pool import PreparationBlobsV1

    _snapshot, request, blob = _patch10()
    for backend in ("PYTHON", "NATIVE"):
        # the first preparation of a process fills the process caches and spends more exact work than any later one: both compared ones come after it
        prepare_for_production_recorded(cftuv_native.graph_unpack(blob), request, backend=backend)
        of_plain, plain_record = prepare_for_production_recorded(cftuv_native.graph_unpack(blob), request, backend=backend)
        of_lazy, lazy_record = prepare_for_production_recorded(handle.lazy_snapshot(blob), request, backend=backend)
        assert of_plain.outcome.value == of_lazy.outcome.value == "EXACT", (backend, of_plain.detail, of_lazy.detail)
        assert type(of_lazy) is type(of_plain) and lazy_record == plain_record and (lazy_record is None) == (backend == "PYTHON")
        of_plain, of_lazy = dataclasses.replace(of_plain, timings=()), dataclasses.replace(of_lazy, timings=())
        assert PreparationBlobsV1().blob_of(of_lazy) == PreparationBlobsV1().blob_of(of_plain), backend
        assert pickle.dumps(of_lazy, protocol=5) == pickle.dumps(of_plain, protocol=5), backend


@needs_native
def test_one_materialization_per_snapshot_whatever_the_threads(monkeypatch):
    """Ревью HOST-2: первый разворот шёл без замка - два потока разворачивали каждый своё и держали разные объекты. Теперь разворот один, и все потоки
    видят одни и те же поля; `unpack(None)` не бывает."""

    from cftuv import envelope_batch_pack

    _snapshot, _request, blob = _patch10()
    real = envelope_batch_pack.unpack
    calls = []

    def unpack(data):
        assert data is not None
        calls.append(1)
        return real(data)

    monkeypatch.setattr(envelope_batch_pack, "unpack", unpack)
    switch = sys.getswitchinterval()
    sys.setswitchinterval(1e-6)
    try:
        for _round in range(40):
            lazy = handle.lazy_snapshot(blob)
            gate = threading.Barrier(6)
            seen = []

            def read():
                gate.wait()
                seen.append((id(lazy.surface_metric_descriptors), id(lazy.patch_domains), id(lazy.plain())))

            threads = [threading.Thread(target=read) for _ in range(6)]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join()
            assert len(set(seen)) == 1, seen
    finally:
        sys.setswitchinterval(switch)
    assert len(calls) == 40
