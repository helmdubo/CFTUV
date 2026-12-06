"""SNAPSHOT_HANDLE_V1 at the kernel's boundary: a snapshot that stands for its plain record (the parent's snapshot of a cold reply, whose fields are read from
bytes at the first read: `cftuv/envelope_snapshot_handle.py`) is the plain snapshot to every kernel reader the parent runs on it.

The handle here is the add-on's pattern without the bytes (its fields are copied from a plain snapshot at the first read): a subclass named as the record,
`__class__` the record class, `__cftuv_plain_form__` and `plain()`, registered with the writer (`codec.register_plain_form`). A preparation of the handle is the
preparation of the plain snapshot (the same pickle bytes), and the recovery records of the parent's native preparation, the writer and the metric wire read
the plain record (the review of HOST-2: the writer refused the handle by name, so every parent-side cold domain was raised).
"""

from __future__ import annotations

import copy
import dataclasses
import pickle
from pathlib import Path
from types import SimpleNamespace

import pytest

import cftuv_envelope as kernel
from cftuv_envelope import codec, domain_preparation
from cftuv_envelope._metric_wire import canonicalize_metric_wire_record
from cftuv_envelope.contracts.analysis import AnalysisSnapshotV1

_PATCH10 = Path(__file__).parents[1] / "fixtures" / "building_patch10_density4_v1"
_NAMES = tuple(item.name for item in dataclasses.fields(AnalysisSnapshotV1))


def _inputs():
    snapshot = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt((_PATCH10 / "analysis_snapshot.json").read_bytes()).record
    request = kernel.DecalRequestCodecV1.loads((_PATCH10 / "decal_request.json").read_bytes())
    return snapshot, request


class AnalysisSnapshotV1Handle(AnalysisSnapshotV1):
    __slots__ = ("_source", "_plain")
    __cftuv_plain_form__ = AnalysisSnapshotV1

    def __new__(cls, *args, **kwargs):
        return AnalysisSnapshotV1(*args, **kwargs)

    @property
    def __class__(self):
        return AnalysisSnapshotV1

    def __getattr__(self, name):
        if name in _NAMES:
            source = object.__getattribute__(self, "_source")
            for field in _NAMES:
                object.__setattr__(self, field, getattr(source, field))
            return object.__getattribute__(self, name)
        raise AttributeError(name)

    def __eq__(self, other):
        if isinstance(other, AnalysisSnapshotV1):
            return tuple(getattr(self, name) for name in _NAMES) == tuple(getattr(other, name) for name in _NAMES)
        return NotImplemented

    __hash__ = AnalysisSnapshotV1.__hash__

    def plain(self):
        try:
            return object.__getattribute__(self, "_plain")
        except AttributeError:
            pass
        found = object.__new__(AnalysisSnapshotV1)
        for name in _NAMES:
            object.__setattr__(found, name, getattr(self, name))
        object.__setattr__(self, "_plain", found)
        return found

    def __reduce_ex__(self, protocol):
        return self.plain().__reduce_ex__(protocol)


AnalysisSnapshotV1Handle.__name__ = AnalysisSnapshotV1Handle.__qualname__ = "AnalysisSnapshotV1"


@pytest.fixture
def handle(monkeypatch):
    monkeypatch.setattr(codec, "_PLAIN_FORMS", dict(codec._PLAIN_FORMS))
    codec.register_plain_form(AnalysisSnapshotV1Handle, AnalysisSnapshotV1)
    snapshot, request = _inputs()
    found = object.__new__(AnalysisSnapshotV1Handle)
    object.__setattr__(found, "_source", snapshot)
    return found, snapshot, request


def test_a_parent_side_preparation_of_a_handle_is_the_preparation_of_the_plain_snapshot(handle):
    from cftuv_envelope.wavefront import prepare_conveyor

    lazy, snapshot, request = handle
    # the first preparation of a process fills the process caches and spends more exact work (`work_budget`, the budgets of the regions) than any later
    # one: the two compared preparations both come after it
    prepare_conveyor(snapshot, request)
    of_plain = prepare_conveyor(snapshot, request)
    of_handle = prepare_conveyor(lazy, request)
    assert of_plain.outcome.value == of_handle.outcome.value == "EXACT", (of_plain.detail, of_handle.detail)
    # the same pickle bytes but for the clock (`timings`: seconds, not the answer)
    assert pickle.dumps(dataclasses.replace(of_handle, timings=()), protocol=5) == pickle.dumps(dataclasses.replace(of_plain, timings=()), protocol=5)


def test_the_recovery_records_the_writer_and_the_metric_wire_read_the_plain_snapshot(handle):
    lazy, snapshot, request = handle
    oracle = SimpleNamespace(NATIVE_REFUSALS=())
    assert domain_preparation.recovery_records(oracle, lazy, request) == domain_preparation.recovery_records(oracle, snapshot, request)
    assert kernel.AnalysisSnapshotCodecV1.dumps(lazy) == kernel.AnalysisSnapshotCodecV1.dumps(snapshot)
    canonical, receipt = canonicalize_metric_wire_record(lazy)
    wanted, wanted_receipt = canonicalize_metric_wire_record(snapshot)
    assert type(canonical) is AnalysisSnapshotV1 and canonical == wanted and receipt == wanted_receipt


def test_replace_copy_pickle_and_the_constructor_of_a_handle_give_the_plain_snapshot(handle):
    lazy, snapshot, _request = handle
    copies = [dataclasses.replace(lazy), copy.copy(lazy), copy.deepcopy(lazy), pickle.loads(pickle.dumps(lazy, protocol=5)), type(lazy)(*(getattr(snapshot, name) for name in _NAMES))]
    if hasattr(copy, "replace"):  # 3.13
        copies.append(copy.replace(lazy))
    for found in copies:
        assert type(found) is AnalysisSnapshotV1 and found == snapshot
    for protocol in range(pickle.HIGHEST_PROTOCOL + 1):
        assert pickle.dumps(lazy, protocol=protocol) == pickle.dumps(lazy.plain(), protocol=protocol)
