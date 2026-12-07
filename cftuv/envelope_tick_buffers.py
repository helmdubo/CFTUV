"""Ответ тика ОДНОГО домена одной строкой байтов (TICK_BUFFERS_V1): то, что lean-результат несёт хосту, в порядке, который пишет и нативный тик.

ЗАЧЕМ. Тик домена (TICK-1) - один вызов Rust без питона внутри: ответ приходит байтами, а не объектами. Эталон - lean-результат продуктового пути
(`produce_domain(lean=True)`): `encode_tick_buffers` пишет его в те же байты, что пишет тик, поэтому сверка тика с эталоном - равенство sha256 байтов
домена (`tick_buffers_digest`) и имени исхода, без зеркал отдельных стадий. `decode_tick_buffers` - обратный путь шима: lean-результат из байтов тика.

ЧТО ВХОДИТ. Всё, что lean-результат несёт хосту и что является ответом либо записанным фактом шага: исход и деталь, путь шага, метка памяти резки,
ориентация карты, закон и дайджест нормалей смещения, закон топологии, подпись структуры, закон UV, нормаль домена и нормаль источника, счётчики,
диагностики, заверенный интервал ширины, аффинный сертификат перетаскивания (наклоны - binary64 байтами) и вид домена (VIEW_BYTES_V1 дословно).
Не входят: номера патча и домена (вход тика), секунды, размещение, метки идентичностей и запись бэкенда (свойства запуска).

РАСКЛАДКА (little-endian). Заголовок `<4sHH` (магия, версия, флаги); строки - `u32` длины и UTF-8; числа - `f64` и `i64`; списки - `u32` счёта и
элементы; массивы наклонов - `u32` счёта и `f64` подряд; вид - `u32` длины и байты. Значение, которое байты не повторили бы точно (счётчик не `int`,
наклон не `float`, целое вне `i64`, длина вне `u32`, точный сертификат), не кодируется (`TickBuffersUnsupported`). Байты, которые не читаются
как TICK_BUFFERS_V1 (коротки, не UTF-8, нулевой знаменатель, флаг вида не по исходу, хвост), - тоже `TickBuffersUnsupported`, с названной причиной.
"""

from __future__ import annotations

import struct
from array import array
from fractions import Fraction
from hashlib import sha256

TICK_BUFFERS_VERSION = 1
_MAGIC = b"CFTK"
_HEAD = struct.Struct("<4sHH")
_MATERIALIZED = 1
_CERTIFICATE = 2
_INTERVAL = 4
_NORMAL = 8
_SOURCE_NORMAL = 16
_I64 = (-(1 << 63), (1 << 63) - 1)
_U32 = (1 << 32) - 1
#: Строковые поля результата в порядке байтов.
_TEXT_FIELDS = (
    "outcome", "detail", "step_path", "clip_memo", "chart_orientation", "offset_normal_law", "offset_normals_digest",
    "decal_topology_law", "structure_digest", "uv_policy_id",
)


class TickBuffersUnsupported(ValueError):
    """Результат, который байты тика не повторили бы точно, либо байты не этой версии."""


def _length(value: int) -> bytes:
    if value > _U32:
        raise TickBuffersUnsupported(f"a length of {value} is beyond u32")
    return struct.pack("<I", value)


class _Writer:
    def __init__(self) -> None:
        self.parts: list[bytes] = []

    def text(self, value) -> None:
        if type(value) is not str:
            raise TickBuffersUnsupported(f"a text is a {type(value).__name__}")
        try:
            data = value.encode("utf-8")
        except UnicodeEncodeError as exc:
            raise TickBuffersUnsupported("a text is not encodable as UTF-8 (a lone surrogate)") from exc
        self.parts.append(_length(len(data)) + data)

    def texts(self, values) -> None:
        values = tuple(values)
        self.parts.append(_length(len(values)))
        for value in values:
            self.text(value)

    def real(self, value) -> None:
        if type(value) is not float:
            raise TickBuffersUnsupported(f"a number is a {type(value).__name__}")
        self.parts.append(struct.pack("<d", value))

    def integer(self, value) -> None:
        if type(value) is not int:
            raise TickBuffersUnsupported(f"an integer is a {type(value).__name__}")
        if not _I64[0] <= value <= _I64[1]:
            raise TickBuffersUnsupported(f"the integer {value} is beyond i64")
        self.parts.append(struct.pack("<q", value))

    def counters(self, pairs) -> None:
        pairs = tuple(pairs)
        self.parts.append(_length(len(pairs)))
        for name, value in pairs:
            self.text(name)
            self.integer(value)

    def reals(self, values) -> None:
        if isinstance(values, array):
            if values.typecode != "d":
                raise TickBuffersUnsupported(f"slopes of type {values.typecode!r}")
            data = values
        else:
            values = tuple(values)
            if not all(type(value) is float for value in values):
                raise TickBuffersUnsupported("a slope is not a float")
            data = array("d", values)
        self.parts.append(_length(len(data)) + data.tobytes())

    def blob(self, data: bytes) -> None:
        self.parts.append(_length(len(data)) + bytes(data))


def encode_tick_buffers(result) -> bytes:
    """Байты тика lean-результата (`lean_result`) либо отказа домена (`ProductionDomainResultV1` без батча)."""

    state = result.__dict__
    view = state.get("view_bytes")
    materialized = result.outcome == "MATERIALIZED"
    if materialized and view is None:
        raise TickBuffersUnsupported("a materialized result without view bytes (not a lean result, or its view travels as an object)")
    certificate = getattr(result, "parametric", None)
    interval = getattr(result, "alpha_interval", None)
    flags = (
        (_MATERIALIZED if materialized else 0)
        | (_CERTIFICATE if certificate is not None else 0)
        | (_INTERVAL if interval is not None else 0)
        | (_NORMAL if result.normal is not None else 0)
        | (_SOURCE_NORMAL if result.source_normal is not None else 0)
    )
    out = _Writer()
    out.parts.append(_HEAD.pack(_MAGIC, TICK_BUFFERS_VERSION, flags))
    for name in _TEXT_FIELDS:
        out.text(getattr(result, name))
    for normal in (result.normal, result.source_normal):
        if normal is not None:
            if len(normal) != 3:
                raise TickBuffersUnsupported("a normal is not three numbers")
            for axis in normal:
                out.real(axis)
    out.counters(result.counters)
    out.texts(result.diagnostics)
    if interval is not None:
        _write_interval(out, interval)
    if certificate is not None:
        _write_certificate(out, certificate)
    if materialized:
        out.blob(view)
    return b"".join(out.parts)


def _write_interval(out: _Writer, interval) -> None:
    out.text(interval.status)
    out.text(interval.reason)
    out.real(interval.alpha)
    out.real(interval.low)
    out.parts.append(struct.pack("<B", interval.high is not None))
    out.real(0.0 if interval.high is None else interval.high)
    out.integer(interval.events)
    out.integer(interval.clip_events)


def _write_certificate(out: _Writer, certificate) -> None:
    if certificate.exact is not None:
        raise TickBuffersUnsupported("an exact drag certificate (theorem tests only)")
    alpha = certificate.alpha
    if type(alpha) is not Fraction:
        raise TickBuffersUnsupported("the certificate width is not a Fraction")
    out.text(certificate.law)
    out.text(str(alpha.numerator))
    out.text(str(alpha.denominator))
    if type(certificate.scale) is not int:
        raise TickBuffersUnsupported("the certificate scale is not an int")
    out.text(str(certificate.scale))
    out.texts(certificate.markers)
    out.text(certificate.detail)
    out.integer(certificate.vertex_count)
    out.integer(certificate.loop_count)
    out.reals(certificate.position_slopes)
    out.reals(certificate.loop_slopes)
    out.counters(certificate.counters)
    out.texts(certificate.approximate)
    out.real(certificate.approximate_rate)
    out.text(certificate.memo)
    out.reals(certificate.vertex_limit_widths)
    out.reals(certificate.vertex_floor_widths)


def tick_buffers_digest(data: bytes) -> str:
    """sha256 байтов тика: мерка сверки тика с эталоном (TICK_DOMAIN_NATIVE_V1)."""

    return sha256(data).hexdigest()


class _Reader:
    def __init__(self, data: bytes) -> None:
        self.data = memoryview(data)
        self.at = 0

    def take(self, size: int) -> memoryview:
        end = self.at + size
        if end > len(self.data):
            raise TickBuffersUnsupported("the tick bytes end early")
        part = self.data[self.at:end]
        self.at = end
        return part

    def count(self) -> int:
        return struct.unpack("<I", self.take(4))[0]

    def text(self) -> str:
        try:
            return bytes(self.take(self.count())).decode("utf-8")
        except UnicodeDecodeError as exc:
            raise TickBuffersUnsupported("a text of the tick bytes is not UTF-8") from exc

    def texts(self) -> tuple:
        return tuple(self.text() for _ in range(self.count()))

    def real(self) -> float:
        return struct.unpack("<d", self.take(8))[0]

    def integer(self) -> int:
        return struct.unpack("<q", self.take(8))[0]

    def counters(self) -> tuple:
        return tuple((self.text(), self.integer()) for _ in range(self.count()))

    def flag(self) -> bool:
        value = self.take(1)[0]
        if value > 1:
            raise TickBuffersUnsupported(f"a presence byte is {value}, not 0 or 1")
        return bool(value)

    def decimal(self) -> int:
        text = self.text()
        if not text or not (text.isascii() and (text.isdigit() or (text[0] == "-" and text[1:].isdigit()))):
            raise TickBuffersUnsupported(f"{text[:40]!r} is not a decimal integer")
        return int(text)

    def reals(self) -> array:
        values = array("d")
        values.frombytes(self.take(8 * self.count()))
        return values

    def blob(self) -> bytes:
        return bytes(self.take(self.count()))


def decode_tick_buffers(data: bytes, patch_id: int, domain_id: str):
    """`ProductionDomainResultV1` из байтов тика: lean-результат (вид байтами) либо отказ домена - те же поля, что у эталона."""

    from cftuv_envelope.materialize.interval import AlphaIntervalV1
    from cftuv_envelope.materialize.parametric import ParametricCertificateV1

    from .envelope_production_result import ProductionDomainResultV1

    if len(data) < _HEAD.size:
        raise TickBuffersUnsupported(f"{len(data)} bytes are shorter than the TICK_BUFFERS_V{TICK_BUFFERS_VERSION} header")
    magic, version, flags = _HEAD.unpack_from(data, 0)
    if magic != _MAGIC or version != TICK_BUFFERS_VERSION:
        raise TickBuffersUnsupported(f"not TICK_BUFFERS_V{TICK_BUFFERS_VERSION} bytes")
    if flags & ~(_MATERIALIZED | _CERTIFICATE | _INTERVAL | _NORMAL | _SOURCE_NORMAL):
        raise TickBuffersUnsupported(f"unknown flags {flags:#x}")
    read = _Reader(data)
    read.take(_HEAD.size)
    texts = {name: read.text() for name in _TEXT_FIELDS}
    if bool(flags & _MATERIALIZED) != (texts["outcome"] == "MATERIALIZED"):
        raise TickBuffersUnsupported(f"the view flag disagrees with the outcome {texts['outcome'][:60]!r}")
    normal = (read.real(), read.real(), read.real()) if flags & _NORMAL else None
    source_normal = (read.real(), read.real(), read.real()) if flags & _SOURCE_NORMAL else None
    counters = read.counters()
    diagnostics = read.texts()
    interval = None
    if flags & _INTERVAL:
        status, reason, alpha, low = read.text(), read.text(), read.real(), read.real()
        has_high = read.flag()
        high = read.real()
        interval = AlphaIntervalV1(status, reason, alpha, low, high if has_high else None, read.integer(), read.integer())
    certificate = None
    if flags & _CERTIFICATE:
        law = read.text()
        numerator, denominator = read.decimal(), read.decimal()
        if denominator <= 0:
            raise TickBuffersUnsupported(f"the certificate width has the denominator {denominator}")
        alpha = Fraction(numerator, denominator)
        scale = read.decimal()
        markers, detail = read.texts(), read.text()
        vertex_count, loop_count = read.integer(), read.integer()
        position_slopes, loop_slopes = read.reals(), read.reals()
        certificate_counters, approximate, rate, memo = read.counters(), read.texts(), read.real(), read.text()
        certificate = ParametricCertificateV1(
            law, alpha, scale, markers, detail, vertex_count, loop_count, position_slopes, loop_slopes, counters=certificate_counters,
            approximate=approximate, approximate_rate=rate, memo=memo, vertex_limit_widths=read.reals(), vertex_floor_widths=read.reals(),
        )
    view = read.blob() if flags & _MATERIALIZED else None
    if read.at != len(read.data):
        raise TickBuffersUnsupported("the tick bytes carry a tail")
    result = ProductionDomainResultV1(
        patch_id=int(patch_id),
        domain_id=str(domain_id),
        outcome=texts["outcome"],
        batch=None,
        detail=texts["detail"],
        counters=counters,
        normal=normal,
        diagnostics=diagnostics,
        source_normal=source_normal,
        chart_orientation=texts["chart_orientation"],
        offset_normal_law=texts["offset_normal_law"],
        offset_normals_digest=texts["offset_normals_digest"],
        decal_topology_law=texts["decal_topology_law"],
        clip_memo=texts["clip_memo"],
        alpha_interval=interval,
        structure_digest=texts["structure_digest"],
        step_path=texts["step_path"],
        parametric=certificate,
        uv_policy_id=texts["uv_policy_id"],
    )
    if view is None:
        return result
    state = dict(result.__dict__)
    for name in ("batch", "vertex_normals", "content_digest", "view"):
        state.pop(name, None)
    state["view_bytes"] = view
    state["lean"] = True
    copy = object.__new__(ProductionDomainResultV1)
    copy.__dict__.update(state)
    return copy


__all__ = ("TICK_BUFFERS_VERSION", "TickBuffersUnsupported", "decode_tick_buffers", "encode_tick_buffers", "tick_buffers_digest")
