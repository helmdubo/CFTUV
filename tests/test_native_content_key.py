"""CONTENT_KEY_NATIVE_V1: ключ содержимого домена пишет Rust (`cftuv_native.content_key_digest`) байт в байт, как `_Encoder` (эталон).

Держится: (1) на каждом значении, которое эталон пишет, порт даёт тот же sha256 либо отказывает по имени (тогда ключ пишет эталон), а на значении,
которое эталон отказывает (`ContentKeyUnsupported`) или на котором падает, порт отказывает: скаляры на краях, контейнеры, перечисления, записи с номерами
патчей и словарём патчей, случайные деревья; (2) ключ каждого домена каждой фикстуры под каждой политикой, бэкендом `NATIVE`, - тот же, что пишет эталон,
и пишет его порт (счёт `COUNTS`, ни одного отката); (3) эталон закреплён пином времени выполнения (`cftuv_native.host_oracle`): сдвинулся эталон - порт
отказывает `NativePortStale`, названный и сосчитанный, и ключ пишет кодировщик (проверка правкой копии в свежем интерпретаторе -
`tests/test_native_host_oracle_flip.py`); (4) член перечисления, чьё имя не `str` (`Flag(0)`), порт отказывает по имени, и ключ пишет кодировщик.
"""

from __future__ import annotations

import dataclasses
import enum
import hashlib
import itertools
import random
import sys
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
KERNEL_SRC = ROOT / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

import test_envelope_content_key_encoder as reference  # noqa: E402

from cftuv import envelope_content_key as content_key  # noqa: E402
from cftuv.envelope_export_input import build_host_export_input  # noqa: E402
from cftuv.envelope_metric_export import band_key_of  # noqa: E402
from cftuv.envelope_request_export import EnvelopeHostAdapterError  # noqa: E402

try:
    import cftuv_native
except ImportError:  # pragma: no cover - the extension is not built here
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "CONTENT_KEY_NATIVE_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без content_key_digest)"
)

@needs_native
def test_the_oracle_of_the_port_is_the_pinned_one():
    """Пин времени выполнения: каждое определение кодировщика, которое повторяет порт, - то, с которого он снят (`pin.mirrored_digest`: исходник и что оно
    читает из модуля - константы, `_HANDLERS`)."""

    from cftuv_native import host_oracle

    live = host_oracle.live_digests(host_oracle.CONTENT_KEY_FUNCTIONS, content_key._fields)
    moved = [f"{file}:{name}" for file, name, wanted in host_oracle.CONTENT_KEY_FUNCTIONS if live[(file, name)] != wanted]
    assert not moved, f"{moved} changed: port the change to native/cftuv-python/src/content_key.rs, then update host_oracle.CONTENT_KEY_FUNCTIONS"
    assert host_oracle.verdict(host_oracle.CONTENT_KEY_OPERATION, host_oracle.CONTENT_KEY_FUNCTIONS, content_key._fields) == ("available",)


class Shade(enum.Flag):
    LIGHT = 1
    DARK = 2


@needs_native
def test_an_enum_member_whose_name_is_not_a_str_is_declined_by_name_and_the_encoder_writes_the_key(monkeypatch):
    """Ревью HOST-2: у `Flag(0)` имя `None` (у составного члена 3.11 - тоже не всегда `str`); эталон пишет его f-строкой, порт падал голым `TypeError`."""

    zero = Shade(0)
    assert zero.name is None  # 3.11 и 3.13
    for value in (zero, (1, zero), reference.Holder(5, {7: zero}, (), "l")):
        found = _port(value)
        assert found[0] == "declined" and "whose name is not a str" in found[1], found
        assert _oracle(value)[0] == "answer"
    bundle = reference.quad_row_bundle(3)
    topology, patch_ids, request_id, by_domain = reference.domains(bundle)
    export = build_host_export_input(topology, patch_ids[0], alpha=0.25, request_id=request_id, density="1")
    selected = frozenset(by_domain[topology.patch_domain_id_by_patch[patch_ids[0]]])
    poisoned = dataclasses.replace(export, silhouette_uv_slide=zero)
    content_key.FALLBACKS.clear()
    before = dict(content_key.COUNTS)
    key = content_key.domain_content_key(poisoned, selected, None, "NATIVE")
    assert [(str(getattr(outcome, "value", outcome)), operation) for outcome, operation in content_key.FALLBACKS] == [("NATIVE_PORT_UNSUPPORTED", "content_key_digest")]
    monkeypatch.setenv(content_key.CONTENT_KEY_ENVIRONMENT, "PYTHON")
    assert key == content_key.domain_content_key(poisoned, selected, None, "NATIVE")
    assert content_key.COUNTS["python"] - before["python"] == 2 and content_key.COUNTS["native"] == before["native"]
    assert len(content_key.FALLBACKS) == 1


def _oracle(value, revision=reference.REVISION, patches=None):
    patches = reference.PATCHES if patches is None else patches
    try:
        text = "head\x1e" + "value=" + content_key._Encoder(revision, patches).encode(value)
        return ("answer", hashlib.sha256(text.encode("utf-8")).hexdigest())
    except Exception as exc:  # noqa: BLE001 - отказ эталона (`ContentKeyUnsupported`) либо его падение: порт обязан отказать
        return ("refused", type(exc).__name__)


def _port(value, revision=reference.REVISION, patches=None):
    patches = reference.PATCHES if patches is None else patches
    try:
        return ("answer", cftuv_native.content_key_digest(["head"], [("value=", value)], revision, patches, content_key._fields))
    except cftuv_native.NativePortUnsupported as exc:
        return ("declined", str(exc))


#: Отказы порта на значениях, которые эталон пишет: номер патча шире 64 бит (эталон пишет отрицательный как есть).
_PORT_ONLY_DECLINES = ("beyond 64 bits",)


def _check(value, revision=reference.REVISION, patches=None) -> str:
    wanted, found = _oracle(value, revision, patches), _port(value, revision, patches)
    if wanted[0] == "refused":
        assert found[0] == "declined", (value, wanted, found)
        return "refused"
    if found[0] == "declined":
        assert any(reason in found[1] for reason in _PORT_ONLY_DECLINES), (value, found)
        return "declined"
    assert found == wanted, value
    return "same"


@needs_native
@pytest.mark.parametrize("value", (*reference.SCALARS, *reference.SEQUENCES), ids=repr)
def test_every_scalar_and_sequence_is_written_as_the_oracle_writes_it(value):
    assert _check(value) in ("same", "refused")


@needs_native
def test_containers_revisions_records_and_patch_numbers_are_written_as_the_oracle_writes_them():
    values = [
        frozenset({1, 2.5, "x", None}), {3, 1, 2}, {"b": 1, "a": (2, 3), 4: None}, {}, frozenset(), set(),
        "the revision host-source:abc123:building.002 inside", "", "é∂ host-source:abc123:building.002host-source:abc123:building.002",
        reference.Color.RED, reference.Level.HIGH, reference.Tag.ONE, Fraction(-7, 3),
        reference.Holder(5, {7: reference.Leaf(1, 2.0), 9: None, -1: "x"}, (reference.Leaf(-3, -0.0),), "l"),
        reference.Holder(-4, ("nodes", "not a dict"), ()), reference.Holder(8, None, ()), reference.Holder(True, None, ()),
        reference.Holder(5, {7: 1, 6: 2}, ()), reference.Holder(-(2**70), None, ()),
    ]
    for value in values:
        _check(value)
    for revision in ("", reference.REVISION):
        _check("a string", revision)
    assert _check(reference.Holder(-(2**70), None, ())) == "declined"


@needs_native
@pytest.mark.parametrize("seed", range(150))
def test_random_trees_are_written_as_the_oracle_writes_them_or_declined(seed):
    _check(reference.random_value(random.Random(seed), 0))


@needs_native
def test_the_key_of_every_domain_of_every_fixture_is_the_oracle_key_and_the_port_wrote_it(monkeypatch):
    compared = 0
    content_key.FALLBACKS.clear()
    before = dict(content_key.COUNTS)
    for bundle in reference.fixture_bundles():
        try:
            topology, patch_ids, request_id, by_domain = reference.domains(bundle)
        except EnvelopeHostAdapterError:
            continue
        for density, budget in itertools.product(("0", "2", None), (None, Fraction(1, 5))):
            narrowed = topology.with_developable_stretch_budget(budget).with_chart_band(None, frozenset())
            for patch in patch_ids:
                export = build_host_export_input(narrowed, patch, alpha=0.25, request_id=request_id, density=density)
                selected = frozenset(by_domain[narrowed.patch_domain_id_by_patch[patch]])
                band = band_key_of(narrowed, patch)
                monkeypatch.setenv(content_key.CONTENT_KEY_ENVIRONMENT, "PYTHON")
                wanted = content_key.domain_content_key(export, selected, band, "NATIVE")
                monkeypatch.delenv(content_key.CONTENT_KEY_ENVIRONMENT)
                assert content_key.domain_content_key(export, selected, band, "NATIVE") == wanted
                compared += 1
    assert compared >= 90
    assert content_key.COUNTS["native"] - before["native"] == compared and not content_key.FALLBACKS


def test_the_python_backend_and_the_python_order_write_with_the_encoder(monkeypatch):
    bundle = reference.quad_row_bundle(3)
    topology, patch_ids, request_id, by_domain = reference.domains(bundle)
    patch = patch_ids[0]
    export = build_host_export_input(topology, patch, alpha=0.25, request_id=request_id, density="1")
    selected = frozenset(by_domain[topology.patch_domain_id_by_patch[patch]])
    before = dict(content_key.COUNTS)
    content_key.domain_content_key(export, selected, None, "PYTHON")
    monkeypatch.setenv(content_key.CONTENT_KEY_ENVIRONMENT, "python")
    content_key.domain_content_key(export, selected, None, "NATIVE")
    assert content_key.COUNTS["python"] - before["python"] == 2 and content_key.COUNTS["native"] == before["native"]
    monkeypatch.setenv(content_key.CONTENT_KEY_ENVIRONMENT, "rust")
    with pytest.raises(ValueError, match=content_key.CONTENT_KEY_ENVIRONMENT):
        content_key.domain_content_key(export, selected, None, "NATIVE")


@needs_native
def test_a_key_the_encoder_refuses_is_its_refusal_and_not_a_fallback_of_the_port():
    bundle = reference.quad_row_bundle(3)
    topology, patch_ids, request_id, by_domain = reference.domains(bundle)
    patch = patch_ids[0]
    export = build_host_export_input(topology, patch, alpha=0.25, request_id=request_id, density="1")
    selected = frozenset(by_domain[topology.patch_domain_id_by_patch[patch]])
    content_key.FALLBACKS.clear()
    before = dict(content_key.COUNTS)
    for poisoned in (dataclasses.replace(export, chart_reach_cap=object()), dataclasses.replace(export, silhouette_uv_slide=(1, 2.5j))):
        with pytest.raises(content_key.ContentKeyUnsupported, match="is not encodable"):
            content_key.domain_content_key(poisoned, selected, None, "NATIVE")
    assert content_key.COUNTS["refused"] - before["refused"] == 2 and content_key.COUNTS["python"] == before["python"] and not content_key.FALLBACKS
