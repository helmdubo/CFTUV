"""Проверка снапшота домена, сделанная воркером, и её принятие родителем (ADOPT_REUSES_WORKER_SNAPSHOT_ISSUES_V1).

Холодный домен пула выгружает снапшот ВОРКЕР и проверяет его там же: `build_envelope_decal_request` зовёт
`validate_analysis_snapshot(снапшот, developable_stretch_budget=<допуск запроса>)`, и непустой ответ - отказ домена.
Родитель принимает снапшот как метрику домена и собирает запрос на нём заново, а память замечаний сессии ключуется
ОБЪЕКТОМ снапшота: пришедший по трубе объект новый, и та же проверка шла второй раз. На кривых патчах это пересборка
карты развёртки в родителе (1.9 с из 5.7 с кнопки `rounded_wall_noise_top`, 1.65 с из 28 с `cover.008`).

Родитель пропускает проверку, только когда это ТА ЖЕ проверка ТОГО ЖЕ снапшота, и каждый пункт ниже проверяется кодом:

* ЧИСТО, А НЕ «ЕСТЬ ЗАМЕЧАНИЯ». Воркер кладёт в ответ `SnapshotCleanV1` лишь когда `validate_analysis_snapshot` вернула ПУСТОЙ
  кортеж. Непустые замечания не едут: их порядок зависит от обхода `frozenset`, а он у процессов разный. Запрос с ними отказан,
  и родитель повторяет проверку и получает отказ сам.
* ТОТ ЖЕ ВЫЗОВ. Воркер зовёт ту же функцию с тем же аргументом, что и родитель (`budget_key` - единственное преобразование
  допуска у обоих), и записывает допуск в `SnapshotCleanV1.budget`. Память родителя ключуется `(объект снапшота, допуск)`:
  запрос с другим допуском не находит запись и проверяет сам.
* ТОТ ЖЕ СНАПШОТ. Запись едет в одном объекте ответа со снапшотом, который воркер проверил и вернул (замороженные записи, после
  проверки он не менялся); родитель принимает запись только вместе с ЭТИМ объектом ответа и только если слепок (`snapshot_witness`:
  ревизия источника, домены, размеры всех множеств) сошёлся со слепком воркера и с тем, что родитель заказал (ревизия и домен).
  Слепок не доказательство равенства содержимого, а сторож от подмены и обрыва; равенство даёт пикл замороженных значений
  (`Decimal`, `Fraction`, перечисления, кортежи и множества восстанавливаются равными), и тест сверяет его на настоящих снапшотах.
* ТОТ ЖЕ КОД. Идентичность исполнения (`active_execution`: отпечатки ядра и хоста плюс бэкенды всех стадий с `native_build_id`)
  снимается воркером там, где шла проверка, и родителем там, где она шла бы; не равны - проверка идёт как раньше.

Любое иное - проверка как раньше, а исход назван счётчиком профиля (`SNAPSHOT_CHECK_COUNTERS`): принятая и отвергнутая с причиной.
Принимает только продуктовый путь (`worker_export_hooks`): память замечаний читает он, а профиль отладки от размещения не зависит.

ТА ЖЕ ПРОВЕРКА ВНУТРИ ВОРКЕРА (WORKER_REUSES_ITS_SNAPSHOT_CHECK_V1). Проверку `validate_analysis_snapshot(снапшот, допуск запроса)` воркер делал дважды: в
`build_envelope_decal_request` (`WorkerSnapshotCheck`) и снова в `compile_reference_envelopes` подготовки, на том же объекте. Второй вызов получает
готовые замечания (`WorkerSnapshotCheck.clean_issues_for` -> `snapshot_issues=` подготовки) только когда это ТА ЖЕ проверка: тот же ОБЪЕКТ снапшота (`is`),
тот же допуск (`budget_key` запроса), замечаний не было, и идентичность исполнения (`active_execution`) в точке подготовки равна той, под которой шла проверка.
Иначе `None`, и подготовка проверяет сама, как раньше. Проверка снапшота без допуска (`validate_exported_snapshot`) и проверка ДЕКОДИРОВАННОГО объекта - другие проверки
и здесь не участвуют.
"""

from __future__ import annotations

from dataclasses import dataclass, fields
from fractions import Fraction
from functools import cache

SNAPSHOT_CHECK_ADOPTED = "PRODUCTION_SNAPSHOT_CHECK_ADOPTED"
#: Причины, по которым запись воркера не принята (каждая - счётчик профиля): записи нет, исполнение другое, слепок снапшота не
#: сошёлся, слепок называет другие ревизию либо домен, чем заказал родитель.
REASON_NOT_ATTESTED = "NOT_ATTESTED"
REASON_EXECUTION_DIFFERS = "EXECUTION_DIFFERS"
REASON_SNAPSHOT_DIFFERS = "SNAPSHOT_DIFFERS"
REASON_DOMAIN_DIFFERS = "DOMAIN_DIFFERS"
#: Исход принятия (`""` - принята, иначе причина) -> счётчик профиля прогона.
SNAPSHOT_CHECK_COUNTERS = {
    "": SNAPSHOT_CHECK_ADOPTED,
    **{
        reason: f"PRODUCTION_SNAPSHOT_CHECK_{reason}"
        for reason in (REASON_NOT_ATTESTED, REASON_EXECUTION_DIFFERS, REASON_SNAPSHOT_DIFFERS, REASON_DOMAIN_DIFFERS)
    },
}


@dataclass(frozen=True, slots=True)
class SnapshotCleanV1:
    """`validate_analysis_snapshot(снапшот, developable_stretch_budget=budget)` вернула пустой кортеж, исполнение `execution`, слепок `witness`."""

    budget: Fraction | None
    execution: tuple
    witness: tuple


def budget_key(stretch_budget) -> Fraction | None:
    """Допуск растяжения как ключ проверки: `None` - допуск самого снапшота, иначе точная дробь (любое число с `numerator`/`denominator`)."""

    return None if stretch_budget is None else Fraction(stretch_budget.numerator, stretch_budget.denominator)


@cache
def _field_names(record_type) -> tuple:
    """Имена полей типа записи (один раз на тип): `dataclasses.fields` на каждый снапшот стоил ~20 мкс на домен приёма."""

    return tuple(item.name for item in fields(record_type))


def _sizes(record) -> tuple:
    return tuple(len(value) for name in _field_names(type(record)) if isinstance(value := getattr(record, name), frozenset))


#: Слепок путями фактов (`envelope_snapshot_handle.evaluate_path`): так он читается из байтов снапшота, который родитель ещё не развернул (SNAPSHOT_HANDLE_V1).
WITNESS_PATHS = (("source_revision", "value"), ("patch_domains", "*", "patch_domain_id", "value"), ("?",), ("surface_ir", "?"))


def snapshot_witness(snapshot) -> tuple:
    """Слепок снапшота: `(ревизия источника, номера доменов, размеры множеств снапшота, размеры множеств его поверхности)`.

    Снапшот байтами (`envelope_snapshot_handle`) отвечает путями `WITNESS_PATHS` из байтов, не разворачиваясь; ответ тот же (тест сверяет оба чтения).
    """

    from .envelope_snapshot_handle import facts_of, packed_bytes

    if packed_bytes(snapshot) is not None:
        revision, domains, sizes, surface = facts_of(snapshot, WITNESS_PATHS)
        return (revision, tuple(sorted(domains)), sizes, surface)
    return (
        snapshot.source_revision.value,
        tuple(sorted(item.patch_domain_id.value for item in snapshot.patch_domains)),
        _sizes(snapshot),
        _sizes(snapshot.surface_ir),
    )


def active_execution() -> tuple | None:
    """Идентичность исполнения ЭТОГО потока сейчас: отпечатки ядра и хоста, бэкенды стадий блока `use_backend`; `None`, если её не определить."""

    try:
        from cftuv_envelope import backend

        from .envelope_content_key import ContentKeyUnsupported, execution_identity
    except ImportError:
        return None
    try:
        return execution_identity(
            backend.active_backend().value,
            backend.active_skeleton_backend().value,
            backend.active_embedding_backend().value,
            density_backend=backend.active_density_backend().value,
        )
    except ContentKeyUnsupported:
        return None


def request_snapshot_issues(kernel, snapshot, budget) -> tuple:
    """ШОВ ДИСПЕТЧЕРИЗАЦИИ `snapshot_check` (замечания снапшота под допуском запроса): `validate_analysis_snapshot(снапшот, developable_stretch_budget=budget)` как кортеж.

    Единственное место, где воркер считает эти замечания для запроса; чистый ответ, а не замечания, записывает `WorkerSnapshotCheck`. Сначала диспетчер стадии `snapshot_check`
    (`cftuv_envelope.backend.snapshot_check_compute`): нативная проверка доказывает, что замечаний нет, и тогда ответ `()`; иначе (стадия не заказана, колеса нет, снапшот, которого порт не несёт)
    замечания считает валидатор Python, как раньше. Допуск запроса нативной проверке не нужен: он читается только развёрткой, которой порт не несёт.
    """

    from cftuv_envelope import backend

    if backend.snapshot_check_compute(snapshot, backend.SNAPSHOT_CHECK_ANALYSIS):
        return ()
    return tuple(kernel.validate_analysis_snapshot(snapshot, developable_stretch_budget=budget))


class WorkerSnapshotCheck:
    """`snapshot_issues_of` воркера: проверка, которую `validate_snapshot_request_references` сделала бы сама, плюс запись чистого ответа.

    Считает РОВНО ОДИН раз (вместо внутреннего вызова) и отдаёт замечания запросу как есть; `clean` - запись, если их нет.
    """

    __slots__ = ("clean", "_snapshot")

    def __init__(self) -> None:
        self.clean: SnapshotCleanV1 | None = None
        self._snapshot = None

    def __call__(self, snapshot, stretch_budget) -> tuple:
        from .envelope_request_export import _load_kernel

        kernel, _ = _load_kernel(sympy_module=False)
        budget = budget_key(stretch_budget)
        issues = request_snapshot_issues(kernel, snapshot, budget)
        execution = None if issues else active_execution()
        self.clean = None if execution is None else SnapshotCleanV1(budget, execution, snapshot_witness(snapshot))
        self._snapshot = snapshot
        return issues

    def clean_issues_for(self, snapshot, stretch_budget) -> tuple | None:
        """`()` - ЭТА проверка (этот объект снапшота, этот допуск, это исполнение) уже сделана и замечаний не дала; `None` - не доказано, проверять заново."""

        clean = self.clean
        if clean is None or snapshot is not self._snapshot or budget_key(stretch_budget) != clean.budget:
            return None
        return () if clean.execution == active_execution() else None


def refusal_reason(snapshot, clean: SnapshotCleanV1 | None, *, revision: str, domain_id: str) -> str:
    """`""` - запись воркера принимается для этого снапшота; иначе имя причины (`REASON_*`).

    `revision` и `domain_id` - то, что родитель заказал воркеру: слепок снапшота обязан называть именно их.
    """

    if clean is None:
        return REASON_NOT_ATTESTED
    if clean.execution != active_execution():
        return REASON_EXECUTION_DIFFERS
    witness = snapshot_witness(snapshot)
    if witness != clean.witness:
        return REASON_SNAPSHOT_DIFFERS
    if witness[0] != revision or witness[1] != (domain_id,):
        return REASON_DOMAIN_DIFFERS
    return ""


__all__ = (
    "REASON_DOMAIN_DIFFERS",
    "REASON_EXECUTION_DIFFERS",
    "REASON_NOT_ATTESTED",
    "REASON_SNAPSHOT_DIFFERS",
    "SNAPSHOT_CHECK_ADOPTED",
    "SNAPSHOT_CHECK_COUNTERS",
    "SnapshotCleanV1",
    "WITNESS_PATHS",
    "WorkerSnapshotCheck",
    "active_execution",
    "budget_key",
    "refusal_reason",
    "request_snapshot_issues",
    "snapshot_witness",
)
