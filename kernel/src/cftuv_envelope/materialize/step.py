"""Шаг ширины ДОМЕНА: покрытие и имена экземпляров из сертификата внутри заверенного интервала, остальное - тем же кодом, что при полном счёте.

ЗАЧЕМ. Живая ширина (`cftuv/envelope_width_live`) считает каждый домен заново на каждом шаге ползунка. Полный счёт - покрытие
(`wavefront.conveyor_coverage`, затем `materialize_domain` на нём), и в покрытии две дорогие части, обе подчинены ширине очень слабо.
(1) Отсечение граней скелета фронтом: точная арифметика, а точки отсечения аффинны по ширине (`wavefront.coverage_template`). Пока ширина
внутри интервала событий покрытия (`interval.coverage_interval`: фронт не проходит ни одной вершины грани скелета), образец знаков у
каждой грани тот же, а точка отсечения - `A + alpha * B` с ТОЧНЫМИ коэффициентами: покрытие воспроизводится без отсечения и делений, и
значение РАВНО полному (каноническая форма `SqrtSumV1` единственна). (2) Имена экземпляров юбок (`conveyor._instance_ids_by_spec`) выводит
резолвер границы (`reference.boundary.resolve_component_alphas`: sympy, около 0.7 мс на домен), и от запрошенной ширины его ход
зависит ТОЛЬКО знаками «alpha контакта против запрошенной» (`trace`): пока ни один знак не сменился, у каждой спеки та же эффективная alpha
(равная запрошенной либо константа укорочения), а имя - тот же `strip_envelope_instance_id` на новой ширине. Это окно имён, оно отдельно
от окна покрытия: за ним резолвер считает сам, ответ тот же.

ЧТО ЭТО НЕ ДЕЛАЕТ. Решающие стадии (тесселяция, разбиение, закон положения вершин `src:`, силуэт, станции, резка источника) НЕ
заменяются: они идут своим кодом на тех же точных значениях, что и при полном счёте, поэтому их решения, счётчики и числа - те же
побитово, а не угаданные по соседней ширине. Подпись структуры батча (`structure.batch_structure`) считается каждый шаг и называет
переключение структуры относительно записанной ширины (`INTERVAL_STRUCTURE_SWITCH`), но на ответ не влияет: ответ - полный счёт.
Номера `region:N` и `claim:N` выводит `Layout` из отсортированных имён (имена - выше), поэтому перенумерация идёт сама; станции, граничные и
интерфейсные цепи называются от ключей вершин и регионов, а не от alpha.

ЧТО ЗАПИСЫВАЕТСЯ. Каждый полный счёт домена (первый, промах) кладёт СЕРТИФИКАТ в память подготовки воркера (`memo`): ширину alpha0, границы
интервала покрытия, шаблоны покрытия разбиений и окно имён. Пикл подготовки несёт память пустой, поэтому сертификат живёт в воркере,
который держит подготовку, и по трубе ничего не едет. Шаг внутри ЛЮБОГО из последних `CERTIFICATE_LIMIT` сертификатов - попадание.

ИСХОДЫ. Попадание (`FAST_HIT`) либо полный счёт под ИМЕНЕМ причины (`NO_CERTIFICATE`, `OUTSIDE_BELOW`, `OUTSIDE_ABOVE`, `OUTSIDE_BETWEEN`,
`TEMPLATE_UNAVAILABLE`, `PARTIAL_TEMPLATE`, `COVERAGE_REFUSED`, `DISABLED`): счёт попаданий и промахов по причинам ведёт `STEP_COUNTERS`, а
хост - счётчики профиля прогона. Сверка (`CFTUV_INTERVAL_VERIFY=1`) после каждого попадания считает полный путь заново и сравнивает ответы и цену покрытия
(`coverage_price`); расхождение называется (`VERIFY_MISMATCH:<части>`), а возвращается ПОЛНЫЙ ответ.
`CFTUV_INTERVAL_STEP=0` выключает быстрый путь целиком (замер «до», сверка «с ним и без него»).
"""

from __future__ import annotations

import os
from collections import Counter
from dataclasses import dataclass, replace
from fractions import Fraction
from functools import lru_cache

from ..codec import canonical_json_bytes
from ..contracts.envelopes import StripEnvelopeSpec
from ..reference.native_exact import ExactScalarTextCanonUnsupported
from ..reference.planar_types import ExactScalar
from ..reference.strip import strip_envelope_instance_id
from .. import wavefront as wavefront_package
from ..wavefront.conveyor import ConveyorOutcome, requested_alpha_fraction
from .. import backend
from ..wavefront.coverage import CoverageOutcome, coverage_source
from ..wavefront.coverage_template import NATIVE_RECORD_COUNTS, TEMPLATE_RECORD_SCHEMA, build_template, instantiate, native_template
from . import domain as domain_module
from .domain import MaterializationV1
from .interval import CERTIFIED
from .memo import memo_enabled, memo_of
from .parametric import ParametricRequestV1, parametric_enabled

ENVIRONMENT_SWITCH = "CFTUV_INTERVAL_STEP"
ENVIRONMENT_VERIFY = "CFTUV_INTERVAL_VERIFY"
#: Сертификатов на подготовку и закон: ширина ходит туда-обратно, и новый интервал не должен вытеснять только что полезный.
CERTIFICATE_LIMIT = 3
#: Попыток записать шаблон на подготовку, после которых запись прекращается (шаблон отказал: домен идёт полным путём под своим именем).
TEMPLATE_ATTEMPT_LIMIT = 3

PATH_FAST = "FAST_HIT"
FALLBACK_NO_CERTIFICATE = "NO_CERTIFICATE"
FALLBACK_BELOW = "OUTSIDE_BELOW"
FALLBACK_ABOVE = "OUTSIDE_ABOVE"
FALLBACK_BETWEEN = "OUTSIDE_BETWEEN"
FALLBACK_REFUSED = "COVERAGE_REFUSED"
FALLBACK_TEMPLATE = "TEMPLATE_UNAVAILABLE"
FALLBACK_DISABLED = "DISABLED"
FALLBACK_PARTIAL = "PARTIAL_TEMPLATE"
VERIFY_MISMATCH = "VERIFY_MISMATCH"
TEMPLATE_ERROR = "TEMPLATE_ERROR"
STRUCTURE_SWITCH = "INTERVAL_STRUCTURE_SWITCH"
#: `INTERVAL_FAST_HITS` и `INTERVAL_FALLBACK_<причина>`: счёт процесса (воркера), а не ответ.
STEP_COUNTERS: Counter = Counter()


def step_enabled() -> bool:
    return os.environ.get(ENVIRONMENT_SWITCH, "1").strip().lower() not in ("0", "off", "false", "no")


def verify_enabled() -> bool:
    return os.environ.get(ENVIRONMENT_VERIFY, "0").strip().lower() in ("1", "on", "true", "yes")


@dataclass(slots=True, eq=False)
class StepCertificateV1:
    """Запись полного счёта домена при alpha0: интервал покрытия и шаблоны покрытия разбиений (по `id` разбиения)."""

    alpha: object
    low: float
    high: float | None
    templates: dict
    #: Разбиения, на которых записаны шаблоны: пока сертификат держит их, `id` не переиспользуется.
    partitions: tuple
    cuts: int
    signature: object | None = None
    #: Имена экземпляров юбок: `{спека: None}` - эффективная alpha равна запрошенной (имя считается на новой ширине), `{спека: имя}` -
    #: спека укорочена резолвером до константы. Верны, пока ни один знак контакта против запрошенной alpha не сменился: открытый
    #: интервал `(names_low, names_high)` (метры, точные дроби; `names_high` `None` - сверху нет). `names` `None` - не заверены, и
    #: резолвер границы идёт каждый шаг.
    names: dict | None = None
    names_low: Fraction | None = None
    names_high: Fraction | None = None

    def covers(self, alpha) -> bool:
        """`alpha` (точная дробь, метры) строго внутри интервала покрытия: сравнение точное, границы - их `binary64` как дроби."""

        return Fraction(self.low) < alpha and (self.high is None or alpha < Fraction(self.high))

    def names_hold(self, alpha) -> bool:
        return self.names is not None and self.names_low < alpha and (self.names_high is None or alpha < self.names_high)


class _Recorder:
    """Источник покрытия записывающего прохода: полный счёт и шаблон по каждому разбиению."""

    def __init__(self) -> None:
        self.templates: dict = {}
        self.partitions: list = []
        self.refused = False
        self.names: dict | None = None
        self.names_window: tuple | None = None

    def record_names(self, prepared, alpha_value, kinds, trace) -> None:
        """Исход резолвера границы: имена и окно ширины, в котором ни один знак контакта против запрошенной alpha не меняется."""

        self.names = None
        self.names_window = _contact_window(trace, Fraction(str(alpha_value.value)))
        if self.names_window is not None:
            self.names = dict(kinds)

    def coverage(self, partition, alpha, work_budget, store):
        traces: list = []
        spent = None if work_budget is None else work_budget.spent_by_article()
        serial = _native_serial()
        result = backend.coverage_compute(partition, alpha, work_budget, store, traces)
        if result.outcome is not CoverageOutcome.EXACT:
            return result
        # Цена вычисления - цена полного счёта; запись шаблона (деления на точки отсечения) платит копии счёта и в цену не входит.
        price = None if spent is None else tuple(after - was for after, was in zip(work_budget.spent_by_article(), spent))
        try:
            # TEMPLATE_RECORD_NATIVE_V1: the native coverage recorded the template in the same call; a template it left is recorded here.
            recorded = _native_recorded(partition, alpha, serial)
            template = None if recorded is _NO_NATIVE else native_template(partition, result, recorded)
            if template is None:
                recording = None if work_budget is None else work_budget.forked(work_budget.stage)
                template = build_template(partition, alpha, recording, store, result, traces)
        except Exception:  # noqa: BLE001 - запись шаблона не вправе уронить полный счёт: исход назван (`TEMPLATE_ERROR`), домен считается как прежде
            STEP_COUNTERS["INTERVAL_" + TEMPLATE_ERROR] += 1
            template = None
        if template is None:
            self.refused = True
        else:
            self.templates[id(partition)] = replace(template, price=price)
            self.partitions.append(partition)
        return result


_NO_NATIVE = object()


def _recorder():
    """The native module whose coverage records templates of the schema this kernel reads, else `None`."""

    ledger = backend._SCOPE.get()
    if ledger is None or not ledger.coverage_clip_native:
        return None
    module, _ = backend._native()
    if module is None or getattr(module, "TEMPLATE_RECORD_SCHEMA", 0) != TEMPLATE_RECORD_SCHEMA:
        return None
    return module


def _native_serial():
    """`coverage_serial()` of the recorder before a recording pass's own coverage call (TEMPLATE_RECORD_NATIVE_V1, schema 2), else `None`."""

    module = _recorder()
    if module is None:
        return None
    try:
        return module.coverage_serial()
    except Exception:  # noqa: BLE001 - the recorder is a shortcut: its failure is named in `_native_recorded`
        return None


def _native_recorded(partition, alpha, serial=None):
    """What the native coverage that just computed `partition` at `alpha` recorded as its template (`cftuv_native.recorded_template`); `_NO_NATIVE`
    when the coverage is not native or the wheel has no recorder (`build_template` records it, as before). `serial` - `_native_serial()` taken before
    the call: a record of an earlier call (this one declined or ran on the oracle) is no record of it (`NOT_RECORDED`)."""

    module = _recorder()
    if module is None:
        return _NO_NATIVE
    if serial is None:
        NATIVE_RECORD_COUNTS["NATIVE_ERROR"] += 1
        return None
    try:
        return module.recorded_template(partition, alpha, serial)
    except Exception:  # noqa: BLE001 - the recorder is a shortcut: its failure is named and the template is recorded by `build_template`
        NATIVE_RECORD_COUNTS["NATIVE_ERROR"] += 1
        return None


class _Instantiator:
    """Источник покрытия попадания: покрытие из шаблона; разбиение без шаблона считает `coverage_at` сам (и это названо)."""

    def __init__(self, certificate: StepCertificateV1) -> None:
        self.certificate = certificate
        self.misses = 0

    def instance_ids(self, prepared, alpha_value):
        """Имена экземпляров юбок из сертификата, пока знаки контактов те же (иначе `None`: резолвер границы считает сам)."""

        certificate = self.certificate
        if certificate.names is None or not certificate.names_hold(Fraction(str(alpha_value.value))):
            return None
        requested = _requested(str(alpha_value.value))
        owner = getattr(prepared, "native_owner", None)
        if owner is not None:
            names = owner.certified_strip_instances(requested.expression, certificate.names)
            return None if names is None else (names, "")
        names = {}
        for spec in prepared.compilation.envelope_specs:
            if not isinstance(spec, StripEnvelopeSpec):
                continue
            kind = certificate.names.get(spec.envelope_spec_id.value, "")
            if kind == "":
                return None
            names[spec.envelope_spec_id.value] = strip_envelope_instance_id(spec, requested) if kind is None else kind
        return names, ""

    def coverage(self, partition, alpha, work_budget, store):
        template = self.certificate.templates.get(id(partition))
        # Покрытие из шаблона - `instantiate`, порт - MATERIALIZE_INSTANTIATE_NATIVE_V1.
        produced = None if template is None else backend.instantiate_compute(instantiate, template, partition, alpha, work_budget)
        if produced is None:
            self.misses += 1
        return produced


def _miss_side(certificates, alpha) -> str:
    """Где ширина относительно ВСЕХ сертификатов: ниже всех, выше всех либо между непересекающимися интервалами."""

    if all(alpha <= Fraction(item.low) for item in certificates):
        return FALLBACK_BELOW
    if all(item.high is not None and alpha >= Fraction(item.high) for item in certificates):
        return FALLBACK_ABOVE
    return FALLBACK_BETWEEN


@lru_cache(maxsize=64)
def _requested(text: str):
    """Запрошенная alpha как `ExactScalar` (та же запись, что даёт резолверу `sympy.Rational` от той же десятичной строки): одна на шаг на процесс.

    `strip_envelope_instance_id` берёт её как есть (`ExactScalar.from_value` возвращает `ExactScalar` нетронутым), поэтому `sympy` на имя не нужен.
    """

    return ExactScalar.from_value(Fraction(text))


def _contact_window(trace, alpha: Fraction):
    """`(низ, верх)` открытого окна ширины вокруг `alpha`, в котором знаки всех контактов трассы против запрошенной alpha те же, либо `None`.

    Оболочка контакта `[lo, hi]` - строгая (точные дроби): контакт строго ниже `alpha`, если `hi < alpha`, строго выше, если `lo > alpha`;
    оболочка, накрывшая `alpha` (равенство), либо контакт без оболочки - окна нет, и имена не заверены.
    """

    low, high = Fraction(0), None
    for bounds in trace:
        if bounds is None:
            return None
        first, last = bounds
        if first <= alpha <= last:
            return None
        if last < alpha:
            low = max(low, last)
        else:
            high = first if high is None else min(high, first)
    return low, high


@dataclass(frozen=True, slots=True)
class StepV1:
    """Итог шага: материализация, путь (`FAST_HIT` либо `FALLBACK:<причина>`) и числа сверки."""

    result: MaterializationV1
    path: str
    #: Подпись структуры отличается от подписи записанной ширины (только у попадания): запись, а не ответ.
    structure_switched: bool = False

    @property
    def is_hit(self) -> bool:
        return self.path == PATH_FAST


def _materialize(prepared, coverage, arguments, templates=None, exact=False) -> MaterializationV1:
    """Материализация домена на покрытии; `templates` (`{id(разбиение): шаблон}`) заказывает аффинный сертификат перетаскивания (`parametric`) из ЭТОГО прогона."""

    # `(запрос, закон подъёма, закон топологии, дайджесты[, отложить проверки lean-тика])`: без пятого — проверки на месте.
    request, lift_law, topology_law, digests, *rest = arguments
    defer_checks = bool(rest and rest[0])
    # Только при заказе: подменная стадия без этого параметра (отказ ядра в тестах хоста) продолжает работать.
    extra = {} if templates is None else {"parametric": ParametricRequestV1(templates, exact)}
    if defer_checks:
        extra["defer_checks"] = True
    if len(rest) > 1 and rest[1] is not None:
        extra["uv_context"] = rest[1]
    # Через модуль, а не по имени: подмена стадии (отказ ядра в тестах хоста, сверка) должна действовать и здесь.
    return domain_module.materialize_domain(
        prepared,
        coverage,
        request=request,
        near_planar_lift_law=lift_law,
        decal_topology_law=topology_law,
        digests=digests,
        certify=True,
        **extra,
    )


def answer_differences(first: MaterializationV1, second: MaterializationV1) -> tuple[str, ...]:
    """Названия частей ответа, в которых два результата расходятся (пусто - ответы равны); секунды, метки и записанные факты не в счёте."""

    found = []
    for name in ("outcome", "detail", "counters", "diagnostics", "vertex_normals", "offset_normal_law", "offset_normals_digest",
                 "decal_topology_law", "content_digest", "digests_deferred"):
        if getattr(first, name) != getattr(second, name):
            found.append(name)
    if (first.batch is None) != (second.batch is None):
        found.append("batch")
    elif first.batch is not None and canonical_json_bytes(first.batch) != canonical_json_bytes(second.batch):
        found.append("batch")
    return tuple(found)


def coverage_price_differences(first, second) -> tuple[str, ...]:
    """`("coverage_price",)`, если два покрытия одного домена и одной ширины стоят по-разному (шесть статей бюджета вычисления); иначе пусто.

    Цена покрытия на шаге ширины (из шаблона) обязана равняться цене полного счёта: вычисление домена стоит одно и то же на любом пути.
    """

    def articles(coverage):
        return None if coverage.work_budget is None else coverage.work_budget.spent_by_article()

    return () if articles(first) == articles(second) else ("coverage_price",)


def _coverage(prepared, alpha_text):
    """Покрытие домена; через пакет `wavefront`, а не по имени: подмена стадии (проба, сверка) действует и здесь."""

    return wavefront_package.conveyor_coverage(prepared, alpha_text)


def _full(prepared, alpha_text, arguments) -> MaterializationV1:
    return _materialize(prepared, _coverage(prepared, alpha_text), arguments)


def _recorded(prepared, alpha_text, alpha, arguments, memo, key, certificates, ordered=None):
    """Полный счёт с записью шаблона: `(результат, сертификат либо None)`; `ordered` - `None` либо флаг точного режима - заказ аффинного сертификата перетаскивания."""

    recorder = _Recorder()
    with coverage_source(recorder):
        coverage = _coverage(prepared, alpha_text)
    result = _materialize(prepared, coverage, arguments, None if ordered is None else recorder.templates, bool(ordered))
    bounds = result.coverage_bounds
    if (
        not result.is_materialized
        or bounds is None
        or bounds.status != CERTIFIED
        or recorder.refused
        or len(recorder.templates) != len(prepared.regions)
    ):
        return result, None
    certificate = StepCertificateV1(
        alpha,
        bounds.low,
        bounds.high,
        recorder.templates,
        tuple(recorder.partitions),
        sum(item.cuts for item in recorder.templates.values()),
        None if result.structure is None else result.structure.digest,
        recorder.names,
        None if recorder.names_window is None else recorder.names_window[0],
        None if recorder.names_window is None else recorder.names_window[1],
    )
    memo.put(key, (certificate, *certificates)[:CERTIFICATE_LIMIT])
    return result, certificate


def step_domain(prepared, alpha_text, *, request, near_planar_lift_law, decal_topology_law, digests=True, parametric=False, parametric_exact=False, defer_checks=False, uv_context=None) -> StepV1:
    """Шаг ширины (`_step_domain`) с именованным отказом: величина без канонической строки V2 даёт исход `EXACT_SCALAR_TEXT_CANON_UNSUPPORTED`.

    Покрытие (`wavefront.coverage`, закреплено за Rust) исключение не называет: оно выходит из шага и именуется ЗДЕСЬ, на границе ядра. Путь шага у
    такого отказа — `FALLBACK:COVERAGE_REFUSED` (домен отказан), а счётчик промаха растёт, как у любого другого отказа покрытия.
    """

    try:
        return _step_domain(
            prepared, alpha_text, request=request, near_planar_lift_law=near_planar_lift_law,
            decal_topology_law=decal_topology_law, digests=digests, parametric=parametric, parametric_exact=parametric_exact, defer_checks=defer_checks, uv_context=uv_context,
        )
    except ExactScalarTextCanonUnsupported as unsupported:
        STEP_COUNTERS["INTERVAL_FALLBACK_" + FALLBACK_REFUSED] += 1
        return StepV1(domain_module.canon_unsupported_refusal(unsupported), "FALLBACK:" + FALLBACK_REFUSED)


def _step_domain(prepared, alpha_text, *, request, near_planar_lift_law, decal_topology_law, digests=True, parametric=False, parametric_exact=False, defer_checks=False, uv_context=None) -> StepV1:
    """Покрытие и материализация домена при `alpha_text`: из шаблона внутри заверенного интервала, иначе полным путём с записью шаблона.

    Ответ (`StepV1.result`) равен ответу `materialize_domain(prepared, conveyor_coverage(prepared, alpha_text), ...)` с `certify=True`, и цена
    та же: покрытие из шаблона платит записанную цену полного счёта (`CoverageTemplateV1.price`), а бюджет подготовки не трогает ни один путь.
    """

    # `defer_checks` - lean-тик (LEAN_TICK_DIAGNOSTICS_DEFERRED_V1): проверка и аудит батча отложены до COMMIT, кроме выборки.
    arguments = (request, near_planar_lift_law, decal_topology_law, digests, defer_checks)
    if uv_context is not None:
        arguments = (*arguments, uv_context)
    # Заказ аффинного сертификата перетаскивания: `None` - не заказан, иначе флаг точного режима (тесты теоремы).
    ordered = bool(parametric_exact) if (parametric or parametric_exact) and parametric_enabled() else None
    memo = memo_of(prepared)
    if memo is None or not memo_enabled() or not step_enabled():
        STEP_COUNTERS["INTERVAL_FALLBACK_" + FALLBACK_DISABLED] += 1
        return StepV1(_full(prepared, alpha_text, arguments), "FALLBACK:" + FALLBACK_DISABLED)
    alpha = requested_alpha_fraction(alpha_text)
    key = ("step", near_planar_lift_law.value, decal_topology_law.value)
    certificates = memo.fetch(key) or ()
    chosen = next((item for item in certificates if item.covers(alpha)), None)
    if chosen is None:
        reason = FALLBACK_NO_CERTIFICATE if not certificates else _miss_side(certificates, alpha)
        attempts = memo.fetch(key + ("attempts",)) or 0
        if attempts >= TEMPLATE_ATTEMPT_LIMIT and not certificates:
            STEP_COUNTERS["INTERVAL_FALLBACK_" + FALLBACK_TEMPLATE] += 1
            return StepV1(_full(prepared, alpha_text, arguments), "FALLBACK:" + FALLBACK_TEMPLATE)
        result, certificate = _recorded(prepared, alpha_text, alpha, arguments, memo, key, certificates, ordered)
        if certificate is None and result.is_materialized:
            memo.put(key + ("attempts",), attempts + 1)
        STEP_COUNTERS["INTERVAL_FALLBACK_" + reason] += 1
        return StepV1(result, "FALLBACK:" + reason)
    source = _Instantiator(chosen)
    with coverage_source(source):
        coverage = _coverage(prepared, alpha_text)
    result = _materialize(prepared, coverage, arguments, None if ordered is None else chosen.templates, bool(ordered))
    if coverage.outcome is not ConveyorOutcome.EXACT:
        STEP_COUNTERS["INTERVAL_FALLBACK_" + FALLBACK_REFUSED] += 1
        return StepV1(result, "FALLBACK:" + FALLBACK_REFUSED)
    if source.misses:
        STEP_COUNTERS["INTERVAL_FALLBACK_" + FALLBACK_PARTIAL] += 1
        return StepV1(result, "FALLBACK:" + FALLBACK_PARTIAL)
    switched = result.structure is not None and chosen.signature is not None and result.structure.digest != chosen.signature
    if verify_enabled():
        full_coverage = _coverage(prepared, alpha_text)
        full = _materialize(prepared, full_coverage, arguments)
        differing = answer_differences(result, full) + coverage_price_differences(coverage, full_coverage)
        if differing:
            STEP_COUNTERS[VERIFY_MISMATCH] += 1
            return StepV1(full, VERIFY_MISMATCH + ":" + ",".join(differing), switched)
    STEP_COUNTERS["INTERVAL_FAST_HITS"] += 1
    if switched:
        STEP_COUNTERS[STRUCTURE_SWITCH] += 1
    return StepV1(result, PATH_FAST, switched)
