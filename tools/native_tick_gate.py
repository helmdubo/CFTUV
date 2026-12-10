"""Сверка тика домена (TICK_DOMAIN_NATIVE_V1) по ПРОЕКЦИИ ПРОДУКТА (NATIVE_PATH_PRODUCT_CONTRACT_V1): у КАЖДОГО домена корпуса на нескольких ширинах.

Каждый домен корпуса готовится один раз (как держит подготовку воркер), затем считается lean-тиком (`produce_domain(lean=True)`) на ширинах подряд:
холодная ширина задачи, x1.005, x1.01, x0.99 и три ширины из зерна домена. Порядок один и тот же, поэтому память шага у прогона та же: вторая ширина
проверяет состояние памяти шага, а не только холодный счёт. Затем история перетаскивания (TICK_GATE_DRAG_HISTORY_V1, `drag_widths`, `fresh_widths`;
без неё - `--no-drag`): повтор ширины, вытеснение сертификата и возврат, а на свежей памяти - приход фронта трижды и обычная ширина.

ЧТО СВЕРЯЕТСЯ (проекция продукта, схема `tick-gate.v2`). На ширину: имя исхода; кто ответил (`REFERENCE`, `NATIVE` или `DECLINED:<причина>` - отказ тика
по имени, домен считал эталон); вид домена (VIEW_BYTES_V1: формат точно, содержимое - SEMANTIC_DECAL_EQUIVALENCE_V1 плюс нормали смещения на общих
вершинах); заверенный интервал шага (`alpha_interval`) и аффинный сертификат перетаскивания (`parametric`) - ЗДРАВЫЕ: равные эталону, уже (только под
именем решения `--narrower-named`) либо шире (ошибка). Свободны (контракт): деталь и диагностики, служебные счётчики, путь и метки памяти шага,
триангуляция внутри регионов, порядок вершин и граней. Байты вида и сертификата лежат рядом с прогоном (`<out>.side.zip`) и разбираются, только когда
их sha256 расходятся. Ширина, на которую ОТВЕТИЛ тик (`NATIVE`), сверх того сверяется БАЙТАМИ: TICK_BUFFERS_V1 тика равны байтам эталона
(`encode_tick_buffers`) везде, кроме полей `TICK_BYTES_NORMALIZED`; иначе - `TICK_BYTES_DIFFER` с первым разошедшимся участком.

`--mode reference` - эталон питона. `--mode native` - тот же тик через шим нативного тика (`cftuv/envelope_tick_domain.py`) по проводу, который
написал бы воркер (`product_wire_of`): отказ тика - ответ эталона с названной причиной; колесо без тика - код 2 (прогон, который молча считает эталон, выдал бы
себя за сверку). Каждая запись несёт режим и личность колеса (`native_build_id()`, `NO_WHEEL` без колеса).

`compare ЭТАЛОН КАНДИДАТ` - провал (код 1): другое имя исхода (отказ по ресурсу против материализации - RESOURCE_POLICY, провал без
`--allow-resource`), GEOMETRY_ERROR и NOT_VERIFIABLE вида, интервал или сертификат шире эталона, уже без имени, другой закон или наклоны, ноль ширин
MATERIALIZED, сторона-натив, у которой тик отказал на ВСЕХ ширинах, домен второй стороны, сменивший путь между ширинами не по закону
(`backend_path`: возврат к тику после эталона либо уход от тика без имени `AT_WIDTH:`), файл с несколькими колёсами, режимами или смещениями
либо без личности, два файла с разными смещениями, а с `--cross-wheel` - одно колесо по обе стороны. Отказы тика и законные переходы тика к
эталону (`TICK_TRANSITIONS_AT_WIDTH`, по причине) печатаются отдельно. Меньше двух путей - код 2. `--decal-offset` - смещение декали прогона
(десятичное либо `p/q`, текстом хоста `decal_offset_text`), одно на эталон и тик; в записи - поле `offset`.

    python tools/native_tick_gate.py run <tasks.xz> --out ref.jsonl [--mode reference|native] [--limit N] [--start K] [--decal-offset 1/200] [--no-drag] [--offset-history]
    python tools/native_tick_gate.py compare ref.jsonl other.jsonl [--cross-wheel] [--allow-resource] [--narrower-named DECISION]
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
import time
import zipfile
from collections import Counter
from decimal import Decimal
from fractions import Fraction
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = "tick-gate.v2"
#: Множители ширины тика после холодной ширины: шаг внутрь интервала, шаг дальше, шаг вниз; потом три ширины из зерна домена.
TICK_FACTORS = ("1.005", "1.01", "0.99")
SEEDED_WIDTHS = 3
#: Личность прогона без колеса: эталон питона без `cftuv_native`.
NO_WHEEL = "NO_WHEEL"
MATERIALIZED = "MATERIALIZED"
REFERENCE = "REFERENCE"
NATIVE = "NATIVE"
DECLINED = "DECLINED:"
#: Вердикты интервала и сертификата кандидата против эталона.
EQUAL, NARROWER, WIDER, DIFFERS, UNVERIFIED = "EQUAL", "NARROWER", "WIDER", "DIFFERS", "UNVERIFIED"
#: TICK_BYTES_NORMALIZED_V1: что сверка БАЙТОВ тика (TICK_BUFFERS_V1) не сравнивает - свойства пути счёта, а не ответа (ни перетаскивание, ни превью,
#: ни меш на них не ветвятся): строки результата по имени (путь шага, метка памяти резки) и строки сертификата по имени (метка памяти наклонов,
#: PARAMETRIC_SLOPE_MEMO_V1) пишутся пустыми, счётчики результата с этими префиксами (статьи точного бюджета, RUST_DOMAIN_WORK_BUDGET_V1) выпадают.
#: Всё остальное - байт в байт.
TICK_BYTES_NORMALIZED = {"texts": ("step_path", "clip_memo"), "certificate_texts": ("memo",), "counter_prefixes": ("EXACT_WORK_",)}


def wheel_identity() -> str:
    """`native_build_id()` установленного колеса (содержимое исходников Rust и шима), `NO_WHEEL` без колеса."""

    try:
        import cftuv_native
    except ImportError:
        return NO_WHEEL
    return str(cftuv_native.native_build_id())


def seeded_factors(domain_id: str) -> tuple[str, ...]:
    """Три множителя ширины домена из sha256 его имени: от 0.600 до 1.400 с шагом 0.001 (детерминированно, без генератора процесса)."""

    digest = hashlib.sha256(domain_id.encode("utf-8")).digest()
    return tuple(str(Decimal(600 + int.from_bytes(digest[2 * i:2 * i + 2], "big") % 801) / Decimal(1000)) for i in range(SEEDED_WIDTHS))


def widths_of(alpha_text: str, domain_id: str, drag: bool = False) -> list[tuple[str, str]]:
    """`(метка, ширина)` прогона домена: холодная, тики и зерно; ширина - десятичная строка (как у задачи). `drag` - и история перетаскивания
    (`drag_widths`) после них."""

    base = Decimal(alpha_text)
    found = [("cold", alpha_text)]
    found += [(f"x{factor}", str(base * Decimal(factor))) for factor in TICK_FACTORS]
    found += [(f"s{factor}", str(base * Decimal(factor))) for factor in seeded_factors(domain_id)]
    return found + (drag_widths(alpha_text, found[-1][1]) if drag else [])


#: TICK_GATE_DRAG_HISTORY_V1: история перетаскивания после ширин домена - та же ширина второй раз подряд, CERTIFICATE_LIMIT + 1 ширин в других
#: интервалах (сертификат холодного интервала вытеснен из памяти шага) и возврат в холодный интервал (запись заново); затем на СВЕЖЕЙ памяти
#: подготовки и свежей стороне тика (`FRESH`) три тика на приходе фронта (конец заверенного интервала холодной ширины: AT_EVENT, попытка записи
#: без сертификата) и обычная ширина (попытки исчерпаны, сертификата нет: `FALLBACK:TEMPLATE_UNAVAILABLE`). Истории эталона и тика РАВНЫ, поэтому
#: ширины сертификата (`certificate.widths`) сверяются байтами.
DRAG_FAR_FACTORS = ("0.5", "0.7", "1.6", "2.2")
DRAG_RETURN_FACTOR = "1.002"
DRAG_ARRIVAL_TICKS = 3
#: Метки ширин на свежей памяти: путь домена (`backend_path`) у них свой.
FRESH = "fresh:"


def drag_widths(alpha_text: str, last: str) -> list[tuple[str, str]]:
    """Ширины истории перетаскивания на памяти прогона (TICK_GATE_DRAG_HISTORY_V1): повтор последней ширины, дальние ширины, возврат."""

    base = Decimal(alpha_text)
    found = [("d:again", last)]
    found += [(f"d:far{factor}", str(base * Decimal(factor))) for factor in DRAG_FAR_FACTORS]
    return found + [("d:return", str(base * Decimal(DRAG_RETURN_FACTOR)))]


def arrival_of(result) -> str | None:
    """Ширина на приходе фронта у результата холодной ширины: десятичная запись конца его заверенного интервала (верхнего, иначе нижнего выше
    нуля), `None` - интервала нет или он не заверен."""

    interval = getattr(result, "alpha_interval", None)
    if interval is None or str(getattr(interval.status, "value", interval.status)) != "CERTIFIED":
        return None
    end = interval.high if interval.high is not None else (interval.low if interval.low > 0 else None)
    return None if end is None else repr(float(end))


def fresh_widths(arrival: str, alpha_text: str) -> list[tuple[str, str]]:
    """Ширины на свежей памяти (TICK_GATE_DRAG_HISTORY_V1): `DRAG_ARRIVAL_TICKS` тиков на приходе фронта, затем холодная ширина."""

    return [(f"{FRESH}arrive{index}", arrival) for index in range(1, DRAG_ARRIVAL_TICKS + 1)] + [(f"{FRESH}normal", alpha_text)]


#: TICK_GATE_OFFSET_HISTORY_V1 (`--offset-history`): ОДНА подготовка и ОДНА сторона тика на свежей памяти, у которых смещение декали меняется вдоль
#: истории вместе с шириной (шлюз держит одно смещение на прогон: слоты, зависящие от смещения запроса - планы станций хорды, подъём на смещении, суд
#: противостояния, - иначе не видели бы смену смещения). Шаги: `(смещение текстом хоста до нормализации, множитель ширины)`: опорное, дальние и
#: ближние смещения, оба склона переключения суда противостояния (0.0071 / 0.0072), верхний предел закона (0.5) и возврат. Метка шага - `MIX`.
OFFSET_HISTORY = (
    ("", "1"), ("0.005", "1.01"), ("", "1"), ("0.0125", "0.9"), ("0.005", "0.9"), ("0.0001", "1.2"), ("0.0072", "1"), ("0.0071", "1"),
    ("0.03", "0.7"), ("0.0003", "1.3"), ("", "1.3"), ("0.0071", "1.001"), ("0.0072", "1.001"), ("0.019999", "1"), ("0.5", "0.8"), ("0.0001", "1"),
)
MIX = "mix:"


def offset_history_widths(alpha_text: str) -> list[tuple[str, str, str]]:
    """`(метка, ширина, смещение)` истории со сменой смещения (TICK_GATE_OFFSET_HISTORY_V1); смещение - десятичный текст, пустой - опорное."""

    base = Decimal(alpha_text)
    return [(f"{MIX}{index}", str(base * Decimal(factor)), offset) for index, (offset, factor) in enumerate(OFFSET_HISTORY)]


def history_segments(widths: list) -> list[list]:
    """Ширины домена по историям: ширины прогона, затем ширины на свежей памяти (`FRESH`), затем история со сменой смещения (`MIX`)."""

    runs = [item for item in widths if not item["label"].startswith((FRESH, MIX))]
    fresh = [item for item in widths if item["label"].startswith(FRESH)]
    mixed = [item for item in widths if item["label"].startswith(MIX)]
    return [segment for segment in (runs, fresh, mixed) if segment]


def _laws(task) -> dict:
    cold = task.cold
    return {name: getattr(cold, name) for name in ("uv_policy_id", "topology_law") if getattr(cold, name, None) is not None}


# --------------------------------------------------------------------------
# The projection of one answer
# --------------------------------------------------------------------------


def _hex(value) -> str | None:
    return None if value is None else float(value).hex()


def interval_of(result) -> list | None:
    """`[статус, low, high]` заверенного интервала шага (binary64 hex; `high` - `None`, когда интервал не ограничен сверху)."""

    interval = getattr(result, "alpha_interval", None)
    if interval is None:
        return None
    return [str(interval.status), _hex(interval.low), _hex(interval.high)]


def certificate_of(result) -> dict | None:
    """Что перетаскивание читает из аффинного сертификата: закон, ширина, масштаб, маркеры, приближённые части, наклоны и границы вершин (binary64 hex)."""

    certificate = getattr(result, "parametric", None)
    if certificate is None:
        return None
    alpha = Fraction(certificate.alpha)
    return {
        "law": str(certificate.law), "alpha": f"{alpha.numerator}/{alpha.denominator}", "scale": str(certificate.scale),
        "markers": [str(item) for item in certificate.markers], "approximate": sorted(str(item) for item in certificate.approximate),
        "slopes": [float(value).hex() for value in certificate.position_slopes], "loop_slopes": [float(value).hex() for value in certificate.loop_slopes],
        "limits": [float(value).hex() for value in certificate.vertex_limit_widths], "floors": [float(value).hex() for value in certificate.vertex_floor_widths],
    }


def _digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _canonical(value) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode("utf-8")


class _TickBytes:
    """Чтение TICK_BUFFERS_V1 участками `(имя, байты)` в порядке раскладки (`cftuv/envelope_tick_buffers.py`); короткие байты - `ValueError`."""

    def __init__(self, data: bytes) -> None:
        self.data, self.at, self.parts = bytes(data), 0, []

    def take(self, size: int) -> bytes:
        if self.at + size > len(self.data):
            raise ValueError("the tick bytes end early")
        part = self.data[self.at:self.at + size]
        self.at += size
        return part

    def count(self) -> int:
        return int.from_bytes(self.take(4), "little")

    def text(self) -> bytes:
        size = self.take(4)
        return size + self.take(int.from_bytes(size, "little"))

    def texts(self) -> bytes:
        size = self.take(4)
        return size + b"".join(self.text() for _ in range(int.from_bytes(size, "little")))

    def counters(self) -> list:
        return [(self.text(), self.take(8)) for _ in range(self.count())]

    def reals(self) -> bytes:
        size = self.take(4)
        return size + self.take(8 * int.from_bytes(size, "little"))

    def part(self, name: str, data: bytes) -> None:
        self.parts.append((name, data))


def tick_sections(data: bytes) -> list:
    """Участки байтов тика `(имя, байты)`: заголовок, строки по имени, нормали, счётчики (`(имя, значение)` байтами), диагностики, интервал, сертификат,
    вид. Хвост за раскладкой - участок `tail`."""

    from cftuv.envelope_tick_buffers import _CERTIFICATE, _HEAD, _INTERVAL, _MATERIALIZED, _NORMAL, _SOURCE_NORMAL, _TEXT_FIELDS

    read = _TickBytes(data)
    head = read.take(_HEAD.size)
    flags = _HEAD.unpack(head)[2]
    read.part("head", head)
    for name in _TEXT_FIELDS:
        read.part(name, read.text())
    for flag, name in ((_NORMAL, "normal"), (_SOURCE_NORMAL, "source_normal")):
        if flags & flag:
            read.part(name, read.take(24))
    read.part("counters", read.counters())
    read.part("diagnostics", read.texts())
    if flags & _INTERVAL:
        read.part("interval", read.text() + read.text() + read.take(8 + 8 + 1 + 8 + 8 + 8))
    if flags & _CERTIFICATE:
        # the certificate in three parts: its numbers, the label of its slope memory (`certificate.memo`) and the limits and floors of its vertices
        found = [read.text() for _ in range(4)] + [read.texts(), read.text(), read.take(16), read.reals(), read.reals()]
        counters = read.counters()
        found += [len(counters).to_bytes(4, "little") + b"".join(name + value for name, value in counters), read.texts(), read.take(8)]
        read.part("certificate", b"".join(found))
        read.part("certificate.memo", read.text())
        read.part("certificate.widths", read.reals() + read.reals())
    if flags & _MATERIALIZED:
        size = read.take(4)
        read.part("view", size + read.take(int.from_bytes(size, "little")))
    if read.at != len(read.data):
        read.part("tail", read.data[read.at:])
    return read.parts


def normalized_tick_bytes(data: bytes) -> bytes:
    """Байты тика без полей TICK_BYTES_NORMALIZED: строки из списка - пустые, счётчики результата с префиксами списка - выброшены; остальное дословно."""

    prefixes = TICK_BYTES_NORMALIZED["counter_prefixes"]
    texts = (*TICK_BYTES_NORMALIZED["texts"], *(f"certificate.{name}" for name in TICK_BYTES_NORMALIZED["certificate_texts"]))
    out = []
    for name, part in tick_sections(data):
        if name in texts:
            part = (0).to_bytes(4, "little")
        elif name == "counters":
            kept = [(key, value) for key, value in part if not key[4:].decode("utf-8", "replace").startswith(prefixes)]
            part = len(kept).to_bytes(4, "little") + b"".join(key + value for key, value in kept)
        out.append(part)
    return b"".join(out)


def tick_bytes_difference(reference: bytes, candidate: bytes) -> str:
    """Первый участок, где нормализованные байты тика расходятся (`""` - равны)."""

    try:
        found = [dict((name, part) for name, part in tick_sections(normalized_tick_bytes(data))) for data in (reference, candidate)]
    except ValueError as exc:
        return f"unreadable: {exc}"
    for name in dict.fromkeys([*found[0], *found[1]]):
        if found[0].get(name) != found[1].get(name):
            return name
    return ""


def tick_bytes_of(result, raw: bytes | None) -> bytes | None:
    """Байты тика ответа: сырые байты нативного тика либо `encode_tick_buffers` эталона; результат, который байты не повторили бы, - `None`."""

    if raw is not None:
        return bytes(raw)
    from cftuv.envelope_tick_buffers import TickBuffersUnsupported, encode_tick_buffers

    try:
        return encode_tick_buffers(result)
    except TickBuffersUnsupported:
        return None


def project(result, backend: str, side: dict, key: str, raw: bytes | None = None) -> dict:
    """Проекция ответа одной ширины (`backend` - кто ответил: `REFERENCE`, `NATIVE` либо `DECLINED:<причина>` шима): поля записи; байты вида и сертификат - в `side` под `key` (их читает `compare` при расхождении sha256).

    `tick` - sha256 НОРМАЛИЗОВАННЫХ байтов тика (TICK_BYTES_NORMALIZED); сами байты - в `side` под `<key>/tick`. `raw` - байты, которые вернул нативный тик."""

    from cftuv.envelope_view_bytes import decode_view

    record = {"outcome": str(result.outcome), "backend": backend, "view": None, "token": None, "interval": interval_of(result), "cert": None, "tick": None}
    tick = tick_bytes_of(result, raw)
    if tick is not None:
        record["tick"] = _digest(normalized_tick_bytes(tick))
        side[f"{key}/tick"] = tick
    view = result.__dict__.get("view_bytes")
    if view is not None:
        view = bytes(view)
        record["view"] = _digest(view)
        record["token"] = decode_view(view).token
        side[f"{key}/view"] = view
    certificate = certificate_of(result)
    if certificate is not None:
        data = _canonical(certificate)
        record["cert"] = _digest(data)
        side[f"{key}/cert"] = data
    return record


def _tick_holder(prepared):
    """Тиковая сторона подготовки для `--mode native`: провод, который написал бы воркер (`product_wire_of`: провод подготовки либо провод
    отказа PREPARE, PREPARED_WIRE_REFUSAL_V1); провода нет - отказ с именем причины."""

    from cftuv.envelope_prepared_wire import WireRefused, product_wire_of
    from cftuv.envelope_tick_domain import DomainTickV1

    class RecordingTick(DomainTickV1):
        """Сторона тика, которая помнит сырые байты последнего ответа расширения (`raw`): сверка байтов сравнивает их, а не перекодированный ответ."""

        __slots__ = ("raw",)

        def settle(self, data, *args):
            self.raw = data
            return super().settle(data, *args)

    try:
        holder = RecordingTick(product_wire_of(prepared)[0])
    except WireRefused as refusal:
        holder = RecordingTick(None)
        holder.declined = f"INPUT:{refusal.name}"
    holder.raw = None
    return holder


def _fresh_memo(prepared) -> None:
    """Память подготовки как у только что подготовленной (`clear_live_memos` одной подготовки): история шага с нуля у эталона; тику - свежая сторона."""

    from cftuv_envelope.materialize.memo import memo_of

    memo = memo_of(prepared)
    if memo is not None:
        memo.entries.clear()
        memo.slots.clear()
        memo.hits = memo.misses = 0
        memo.parametric = None


def run_domain(task, inputs, mode: str, wheel: str, number: int, side: dict, offset: str = "", drag: bool = True, mixed: bool = False) -> dict:
    """Подготовка домена и его тики на всех ширинах: `{"domain", "widths": [{метка, исход, ответил, вид, токен, интервал, сертификат} ...]}`.

    `offset` - смещение декали прогона текстом хоста (`decal_offset_text`, `p/q`; пусто - опорное), одно на эталон и тик. `drag` - и история
    перетаскивания (TICK_GATE_DRAG_HISTORY_V1): `drag_widths` на памяти прогона, затем `fresh_widths` на свежей. `mixed` - и история со сменой
    смещения (TICK_GATE_OFFSET_HISTORY_V1, `offset_history_widths`) на свежей памяти и свежей стороне тика; смещение шага - в его записи."""

    from cftuv import envelope_production_task as task_module

    record = {"schema": SCHEMA, "domain": task.domain_id, "mode": mode, "wheel": wheel, "offset": offset, "widths": []}
    try:
        prepared, _ = task_module.prepare_for_production_recorded(
            inputs.snapshot, inputs.request, backend="NATIVE", skeleton_backend=None, embedding_backend=None, density_backend=None, checker=inputs.checker,
        )
    except Exception as exc:  # noqa: BLE001 - подготовка отказала: домена у тика нет
        record["prepare"] = f"{type(exc).__name__}: {getattr(exc, 'outcome', '')}"
        return record
    holder = _tick_holder(prepared) if mode == "native" else None
    laws = _laws(task)

    def tick(index, label, alpha, at=offset):
        def reference():
            return task_module.produce_domain(
                task.patch_id, task.domain_id, prepared, alpha, lean=True, backend="NATIVE", skeleton_backend=None, embedding_backend=None,
                density_backend=None, decal_offset=at, **laws,
            )

        raw = None
        if holder is None:
            result, backend = reference(), REFERENCE
        else:
            from cftuv.envelope_production_result import PRODUCTION_TOPOLOGY_LAW, PRODUCTION_UV_POLICY
            from cftuv.envelope_tick_domain import ticked

            holder.raw = None
            result, backend = ticked(
                holder, reference, task.patch_id, task.domain_id, alpha, uv_policy_id=laws.get("uv_policy_id", PRODUCTION_UV_POLICY),
                topology_law=laws.get("topology_law", PRODUCTION_TOPOLOGY_LAW), decal_offset=at,
            )
            raw = holder.raw if backend == NATIVE else None
        # the side entry is keyed by the width's place: three seeded factors of one domain may repeat a label
        record["widths"].append({"label": label, **({"offset": at} if at != offset else {}), **project(result, backend, side, f"{number}/{index}", raw)})
        return result

    found = widths_of(task.alpha_text, task.domain_id, drag)
    cold = None
    for index, (label, alpha) in enumerate(found):
        result = tick(index, label, alpha)
        cold = result if index == 0 else cold
    arrival = arrival_of(cold) if drag else None
    if arrival is not None:
        _fresh_memo(prepared)
        holder = _tick_holder(prepared) if mode == "native" else None
        for index, (label, alpha) in enumerate(fresh_widths(arrival, task.alpha_text), start=len(found)):
            tick(index, label, alpha)
    if mixed:
        from cftuv.envelope_content_key import decal_offset_text

        _fresh_memo(prepared)
        holder = _tick_holder(prepared) if mode == "native" else None
        for index, (label, alpha, moved) in enumerate(offset_history_widths(task.alpha_text), start=len(record["widths"])):
            tick(index, label, alpha, decal_offset_text(moved))
    return record


def run(argv) -> int:
    parser = argparse.ArgumentParser(prog="native_tick_gate run")
    parser.add_argument("tasks")
    parser.add_argument("--out", required=True)
    parser.add_argument("--mode", choices=("reference", "native"), default="reference")
    parser.add_argument("--limit", type=int, default=0)
    parser.add_argument("--start", type=int, default=0)
    parser.add_argument("--decal-offset", default="", help="the decal offset in metres (decimal or p/q; empty: the reference offset)")
    parser.add_argument("--no-drag", action="store_true", help="without the drag history (TICK_GATE_DRAG_HISTORY_V1)")
    parser.add_argument("--offset-history", action="store_true", help="and one history on fresh memory whose decal offset moves with the width (TICK_GATE_OFFSET_HISTORY_V1)")
    args = parser.parse_args(argv)
    sys.path[:0] = [str(ROOT / "kernel" / "src"), str(ROOT)]
    from cftuv.envelope_content_key import decal_offset_text

    offset = decal_offset_text(args.decal_offset)  # the host's text: `p/q`, empty for the reference offset; outside the law it raises
    if args.mode == "native":
        from cftuv.envelope_tick_domain import TICK_DOMAIN_SCHEMA, tick_available

        if not tick_available():
            print(f"native_tick_gate: --mode native needs a wheel with the native tick (TICK_DOMAIN_SCHEMA {TICK_DOMAIN_SCHEMA})", file=sys.stderr)
            return 2
    from cftuv.envelope_export_input import task_inputs
    from cftuv.envelope_kernel_backend import entered_backend

    from tools import native_snapshot_check_corpus as corpus

    tasks = [task for _, task in corpus.read_tasks(args.tasks)][args.start:]
    if args.limit:
        tasks = tasks[: args.limit]
    wheel = wheel_identity()
    started = time.perf_counter()
    with open(args.out, "w", encoding="utf-8") as out, zipfile.ZipFile(side_path(args.out), "w", zipfile.ZIP_DEFLATED) as archive:
        for number, task in enumerate(tasks):
            with entered_backend("NATIVE", None, None, density_backend=None):
                inputs = task_inputs(task)
            if getattr(inputs, "snapshot", None) is None or getattr(inputs, "request", None) is None:
                skipped = {"schema": SCHEMA, "domain": task.domain_id, "mode": args.mode, "wheel": wheel, "offset": offset, "skipped": True}
                out.write(json.dumps(skipped) + "\n")
                continue
            side: dict = {}
            out.write(json.dumps(run_domain(task, inputs, args.mode, wheel, number, side, offset, not args.no_drag, args.offset_history)) + "\n")
            for name, data in side.items():
                archive.writestr(name, data)
    print(json.dumps({"tasks": len(tasks), "mode": args.mode, "wheel": wheel, "offset": offset, "seconds": round(time.perf_counter() - started, 1)}))
    return 0


def side_path(path: str) -> str:
    return f"{path}.side.zip"


# --------------------------------------------------------------------------
# Compare
# --------------------------------------------------------------------------


def _records(path: str) -> dict:
    """`{(номер задачи, домен): запись}`: задача корпуса может повторять домен, поэтому ключ - и номер строки."""

    with open(path, encoding="utf-8") as lines:
        return {(number, record["domain"]): record for number, record in enumerate(map(json.loads, lines))}


def _identity(records: dict, path: str) -> tuple[str, str, str]:
    """`(колесо, режим, смещение)` файла: одно на все записи, иначе файл не сверяется; запись не этой схемы - тоже (без смещения - опорное)."""

    if any(record.get("schema") != SCHEMA for record in records.values()):
        raise SystemExit(f"native_tick_gate compare: {path} is not a {SCHEMA} run (written by another gate version): run it again")
    found = {(record.get("wheel"), record.get("mode"), record.get("offset", "")) for record in records.values()}
    if len(found) != 1:
        raise SystemExit(f"native_tick_gate compare: {path} mixes wheels, modes or offsets {sorted(map(str, found))}")
    wheel, mode, offset = found.pop()
    if wheel is None or mode is None:
        raise SystemExit(f"native_tick_gate compare: {path} has no wheel identity: run it again")
    return wheel, mode, offset


#: Путь домена по ширинам: законный переход тика к эталону (TICK_DOMAIN_NATIVE_V1) и перескок, которого не бывает.
TRANSITION, FLIPPED = "TRANSITION", "FLIPPED"
AT_WIDTH = "AT_WIDTH:"
RUN_DECLINE = "RUN:"


def backend_path(backends) -> str:
    """Путь домена второй стороны по ширинам (отказы закона прогона `RUN:` - вне пути): `""` - один путь; TRANSITION - тик ответил, затем
    ОДНОСТОРОННИЙ названный переход к эталону (`DECLINED:AT_WIDTH:<причина>` и дальше только эталон); FLIPPED - всё остальное: возврат к тику
    после эталона либо уход от тика без имени перехода."""

    path = [item for item in backends if not item.startswith(DECLINED + RUN_DECLINE)]
    left = next((index for index, item in enumerate(path) if item != NATIVE), None)
    if left is None or left == 0 and NATIVE not in path:
        return ""
    if left == 0 or NATIVE in path[left:] or not path[left].startswith(DECLINED + AT_WIDTH):
        return FLIPPED
    return TRANSITION


def _exact(text: str | None) -> Fraction | None:
    return None if text is None else Fraction(float.fromhex(text))


def interval_verdict(reference: list | None, candidate: list | None) -> str:
    """Заверенный интервал кандидата против эталона: EQUAL, NARROWER (кандидат обещает меньше - здраво), WIDER (обещает больше - ошибка), DIFFERS."""

    if reference == candidate:
        return EQUAL
    if reference is None or candidate is None:
        return NARROWER if candidate is None else WIDER
    if reference[0] != candidate[0]:
        return DIFFERS
    low_a, low_b = _exact(reference[1]), _exact(candidate[1])
    high_a, high_b = _exact(reference[2]), _exact(candidate[2])
    if low_a is None or low_b is None:
        return DIFFERS
    # `high` None: not bounded above. The candidate is sound when its interval lies inside the reference's.
    below_high = high_a is None or (high_b is not None and high_b <= high_a)
    return NARROWER if low_b >= low_a and below_high else WIDER


def certificate_verdict(reference: dict, candidate: dict, same_view: bool) -> tuple[str, str]:
    """Сертификат кандидата против эталона: закон, ширина, масштаб, маркеры и приближённые части - равны; наклоны - равны (вершины в порядке вида: без
    равных байтов вида их не сопоставить - UNVERIFIED); границы вершин: выше предела или ниже пола эталона - WIDER, внутри - NARROWER."""

    for name in ("law", "alpha", "scale", "markers", "approximate"):
        if reference[name] != candidate[name]:
            return DIFFERS, f"{name} differs"
    if (reference["slopes"], reference["loop_slopes"]) != (candidate["slopes"], candidate["loop_slopes"]):
        return (DIFFERS, "the slopes differ") if same_view else (UNVERIFIED, "the slopes differ on views that are not byte-equal (no vertex map)")
    if len(reference["limits"]) != len(candidate["limits"]) or len(reference["floors"]) != len(candidate["floors"]):
        return UNVERIFIED, "the vertex bounds have other lengths"
    verdict = EQUAL
    for name, wider in (("limits", lambda a, b: b > a), ("floors", lambda a, b: b < a)):
        for a, b in zip(reference[name], candidate[name]):
            a, b = float.fromhex(a), float.fromhex(b)
            if a == b:
                continue
            if wider(a, b):
                return WIDER, f"a vertex {name[:-1]} is wider than the reference"
            verdict = NARROWER
    return verdict, ""


def _press(view) -> dict:
    from tools.semantic_decal_equivalence import SCHEMA as DECAL_SCHEMA, view_record

    return {"schema": DECAL_SCHEMA, "domains": {"0": {"outcome": MATERIALIZED, "detail": "", "diagnostics": [], "view": view_record(view)}}, "mesh": None}


def view_verdict(reference: bytes, candidate: bytes) -> tuple[str, str]:
    """Вид кандидата против эталона: формат VIEW_BYTES_V1 точно; содержимое - SEMANTIC_DECAL_EQUIVALENCE_V1; нормали смещения - равны на общих вершинах."""

    from cftuv.envelope_view_bytes import ViewBytesUnsupported, decode_view
    from tools.semantic_decal_equivalence import GEOMETRY_ERROR, compare_press_records

    try:
        view_a, view_b = decode_view(reference), decode_view(candidate)
    except (ViewBytesUnsupported, ValueError, IndexError) as exc:
        return GEOMETRY_ERROR, f"not VIEW_BYTES_V1: {exc}"
    report = compare_press_records(_press(view_a), _press(view_b))
    if report.verdict != "EQUAL" and report.verdict != "EQUIVALENT":
        return report.verdict, "; ".join(item.line() for item in report.findings[:3])
    if view_a.vertices is not None and view_b.vertices is not None:
        normals_a = dict(zip(view_a.vertices.positions, view_a.vertices.normals))
        normals_b = dict(zip(view_b.vertices.positions, view_b.vertices.normals))
        moved = [point for point in normals_a.keys() & normals_b.keys() if normals_a[point] != normals_b[point]]
        if moved:
            return GEOMETRY_ERROR, f"the offset normal differs at {len(moved)} shared vertices"
    return report.verdict, ""


class _Side:
    def __init__(self, path: str) -> None:
        self.path = side_path(path)
        self.archive = None

    def read(self, name: str) -> bytes:
        if self.archive is None:
            self.archive = zipfile.ZipFile(self.path)
        return self.archive.read(name)


def _decision_named(name: str) -> bool:
    text = (ROOT / "DECISIONS.md").read_text(encoding="utf-8")
    return re.search(rf"— {re.escape(name)}\b", text) is not None


def _tick_bytes_found(wa: dict, wb: dict, sides, name: str, verdicts: Counter) -> list:
    """TICK_BYTES_NORMALIZED_V1: ширина, на которую ответил тик, байт в байт равна эталону, кроме нормализованных полей; находки - `[(вид, почему)]`."""

    tick_a, tick_b = wa.get("tick"), wb.get("tick")
    if tick_a is None or tick_b is None:
        verdicts["tick bytes UNVERIFIED"] += 1
        return [("TICK_BYTES_UNVERIFIED", "the reference run has no tick bytes" if tick_a is None else "the tick answered no bytes")]
    if tick_a == tick_b:
        verdicts["tick bytes EQUAL"] += 1
        return []
    verdicts["tick bytes DIFFERS"] += 1
    return [("TICK_BYTES_DIFFER", f"first at {tick_bytes_difference(sides[0].read(name), sides[1].read(name))}")]


def compare(argv) -> int:
    """Сверка двух прогонов по проекции продукта; счёт по сторонам и вердиктам, расхождения перечислены (первые 20). Код 1 - провал."""

    parser = argparse.ArgumentParser(prog="native_tick_gate compare")
    parser.add_argument("paths", nargs="*")
    parser.add_argument("--cross-wheel", action="store_true", help="the two runs must come from two different wheels")
    parser.add_argument("--allow-resource", action="store_true", help="a resource refusal against a materialization is RESOURCE_POLICY, not a failure")
    parser.add_argument("--narrower-named", default="", help="the DECISIONS.md line that allows a narrower certificate or interval")
    args = parser.parse_args(argv)
    if len(args.paths) != 2:
        print("native_tick_gate compare: give exactly two run files (reference first), e.g. compare ref.jsonl other.jsonl [--cross-wheel]", file=sys.stderr)
        return 2
    if args.narrower_named and not _decision_named(args.narrower_named):
        print(f"native_tick_gate compare: --narrower-named {args.narrower_named} is not a DECISIONS.md line", file=sys.stderr)
        return 2
    from tools.semantic_decal_equivalence import resource_policy

    first, second = (_records(path) for path in args.paths)
    identities = [_identity(records, path) for records, path in zip((first, second), args.paths)]
    if args.cross_wheel and identities[0][0] == identities[1][0]:
        raise SystemExit(f"native_tick_gate compare: --cross-wheel, but both runs come from the wheel {identities[0][0]}")
    if identities[0][2] != identities[1][2]:
        raise SystemExit(f"native_tick_gate compare: the runs have other decal offsets {identities[0][2]!r} and {identities[1][2]!r}")
    sides = [_Side(path) for path in args.paths]
    tallies = [Counter(), Counter()]
    backends = [Counter(), Counter()]
    verdicts = Counter()
    differing = []
    flipped = []  # домены второй стороны, сменившие путь не по закону (`backend_path`): возврат к тику либо уход от него без имени перехода
    transitions = Counter()  # законные переходы тика к эталону по причине (`DECLINED:AT_WIDTH:...`)
    widths = 0
    for key in sorted(set(first) | set(second)):
        a, b = first.get(key), second.get(key)
        if a is None or b is None:
            differing.append((key, "MISSING", a is None, b is None))
            continue
        if a.get("prepare") != b.get("prepare") or [w["label"] for w in a.get("widths", ())] != [w["label"] for w in b.get("widths", ())]:
            differing.append((key, "PREPARE", a.get("prepare"), b.get("prepare")))
            continue
        for index, (wa, wb) in enumerate(zip(a.get("widths", ()), b.get("widths", ()))):
            widths += 1
            for tally, count, item in ((tallies[0], backends[0], wa), (tallies[1], backends[1], wb)):
                tally[item["outcome"]] += 1
                count[item["backend"]] += 1
            where = (key[0], key[1], wa["label"])
            found = []
            if wa["outcome"] != wb["outcome"]:
                materialized = MATERIALIZED in (wa["outcome"], wb["outcome"])
                other = wb["outcome"] if wa["outcome"] == MATERIALIZED else wa["outcome"]
                found.append(("RESOURCE_POLICY" if materialized and resource_policy(other) else "OUTCOME", f"{wa['outcome']} != {wb['outcome']}"))
            elif wa["outcome"] == MATERIALIZED:
                same_view = wa["view"] == wb["view"]
                if same_view:
                    verdicts["view EQUAL"] += 1
                else:
                    verdict, why = view_verdict(sides[0].read(f"{key[0]}/{index}/view"), sides[1].read(f"{key[0]}/{index}/view"))
                    verdicts[f"view {verdict}"] += 1
                    if verdict not in ("EQUAL", "EQUIVALENT"):
                        found.append((f"VIEW_{verdict}", why))
                interval = interval_verdict(wa["interval"], wb["interval"])
                verdicts[f"interval {interval}"] += 1
                if interval != EQUAL and not (interval == NARROWER and args.narrower_named):
                    found.append((f"INTERVAL_{interval}", f"{wa['interval']} -> {wb['interval']}"))
                if wa["cert"] != wb["cert"]:
                    if wa["cert"] is None or wb["cert"] is None:
                        certificate, why = (NARROWER, "no certificate") if wb["cert"] is None else (WIDER, "a certificate the reference has not")
                    else:
                        cert_a = json.loads(sides[0].read(f"{key[0]}/{index}/cert"))
                        cert_b = json.loads(sides[1].read(f"{key[0]}/{index}/cert"))
                        certificate, why = certificate_verdict(cert_a, cert_b, same_view)
                    verdicts[f"certificate {certificate}"] += 1
                    if certificate != EQUAL and not (certificate == NARROWER and args.narrower_named):
                        found.append((f"CERTIFICATE_{certificate}", why))
                else:
                    verdicts["certificate EQUAL"] += 1
            if wb["backend"] == NATIVE and not found:
                found.extend(_tick_bytes_found(wa, wb, sides, f"{key[0]}/{index}/tick", verdicts))
            if found and not all(kind == "RESOURCE_POLICY" and args.allow_resource for kind, _ in found):
                differing.append((*where, *found[0]))
        # TICK_GATE_DRAG_HISTORY_V1: the widths on a fresh memo are a history of their own (a fresh side of the tick)
        for segment in history_segments(b.get("widths", [])):
            path = [width["backend"] for width in segment]
            verdict = backend_path(path)
            if verdict == FLIPPED:
                flipped.append(key)
            elif verdict == TRANSITION:
                transitions[next(item for item in path if item.startswith(DECLINED + AT_WIDTH)).split(": ", 1)[0]] += 1
    summary = {
        "domains": len(set(first) | set(second)), "widths": widths, "differing": len(differing), "verdicts": dict(sorted(verdicts.items())),
        "offset": identities[0][2],
        "sides": [{"wheel": wheel, "mode": mode, "outcomes": dict(sorted(tally.items())), "backends": dict(sorted(count.items()))}
                  for (wheel, mode, _offset), tally, count in zip(identities, tallies, backends)],
    }
    print(json.dumps(summary))
    for item in differing[:20]:
        print("DIFF", json.dumps(item))
    declines = {name: count for name, count in backends[1].items() if name.startswith(DECLINED)}
    if declines:
        print("TICK_DECLINES", json.dumps(dict(sorted(declines.items()))))
        # by NAME alone (the text before ": "): a decline whose detail carries a width or a vertex is one name, not one line per width
        names = Counter()
        for name, count in declines.items():
            names[name.split(": ", 1)[0]] += count
        print("TICK_DECLINE_NAMES", json.dumps(dict(sorted(names.items()))))
    if transitions:
        print("TICK_TRANSITIONS_AT_WIDTH", json.dumps(dict(sorted(transitions.items()))))
    failures = []
    if differing:
        failures.append(f"{len(differing)} differing")
    for side, tally in zip(("first", "second"), tallies):
        if not tally.get(MATERIALIZED):
            failures.append(f"{side}: no MATERIALIZED width")
    if identities[1][1] == "native" and not backends[1].get(NATIVE):
        failures.append("second: the native tick answered no width (every width declined)")
    if flipped:
        print("TICK_BACKEND_FLIPPED", json.dumps([list(key) for key in flipped[:20]]))
        failures.append(f"second: {len(flipped)} domains changed their backend between widths")
    for failure in failures:
        print("FAIL", failure)
    return 1 if failures else 0


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if not argv or argv[0] not in ("run", "compare"):
        print(__doc__)
        return 2
    return run(argv[1:]) if argv[0] == "run" else compare(argv[1:])


if __name__ == "__main__":
    raise SystemExit(main())
