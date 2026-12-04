"""Frozen Python oracle for the certified per-corner angular profile."""

from __future__ import annotations

from fractions import Fraction

from .._density_policy import huber_density_value_contract
from ..contracts.analysis import CertifiedReflexAngleMeasureV1
from ..contracts.envelopes import (
    AdmissibilityUpperBound,
    AngularRegressionFixtureId,
    HuberDensitySelectionIntervalCertificateV1,
    IntervalBoundKind,
    MinimalityLowerBound,
    SelectionIntervalCertificateV1,
    SelectionLaw,
)
from ..contracts.request import AngularProfileSelectionPolicyId
from ..numeric import IntervalEndpointKind
from .source_plan_records import ResolvedAngularProfileSelection


def _strictly_above(interval, threshold: Fraction) -> bool:
    lower = Fraction(interval.lower)
    return lower > threshold or (
        lower == threshold and interval.lower_kind is IntervalEndpointKind.OPEN
    )


def _at_most(interval, threshold: Fraction) -> bool:
    return Fraction(interval.upper) <= threshold


def _resolve_hidden_edge_count(measure: CertifiedReflexAngleMeasureV1) -> int | None:
    """Закон счёта на СЫРОЙ мере. Селектор ходит дверью, а не сюда.

    Шов оставлен нарочно: он и есть то, что карточка обещала не менять, и
    заморожен регрессией на сырых числах (`test_angle_measure_certificate`).
    """

    return _resolve_hidden_edge_count_interval(measure.reflex_excess_over_pi)


def _resolve_hidden_edge_count_interval(interval) -> int | None:
    """Прежний legacy-закон; принимает любую Fraction-совместимую оболочку."""

    for hidden_count in range(3):
        lower = Fraction(hidden_count, 3)
        upper = Fraction(hidden_count + 1, 3)
        lower_proven = hidden_count == 0 or _strictly_above(interval, lower)
        if lower_proven and _at_most(interval, upper):
            return hidden_count
    return None


def _resolve_huber_density_bucket(
    measure: CertifiedReflexAngleMeasureV1,
    q: int,
) -> int | None:
    """Доказать единственный `C` для `(C-1)/q < u <= C/q` на СЫРОЙ мере.

    Тот же шов, что и у legacy-закона: матрица границ ячеек заморожена на
    сырых числах (`test_density_selection_policy`), и восстановление её не
    касается — оно происходит выше, у двери селектора.
    """

    return _resolve_huber_density_bucket_interval(
        measure.reflex_excess_over_pi,
        q,
    )


def _resolve_huber_density_bucket_interval(interval, q: int) -> int | None:
    """Точное ядро селектора; принимает любую Fraction-совместимую оболочку."""

    for bucket_c in range(1, q + 1):
        lower = Fraction(bucket_c - 1, q)
        upper = Fraction(bucket_c, q)
        if _strictly_above(interval, lower) and _at_most(interval, upper):
            return bucket_c
    return None


def resolve_angular_profile_selection(request, measure, selector_reflex_excess_interval):
    """Выбор профиля по сырому угловому факту в Python-эталоне.

    Восстановление канонического отношения стоит ЗДЕСЬ, а не у каждого
    закона по отдельности: тогда «одна реализация на все плотности d0–d4 и на
    legacy-закон» — свойство структуры, а не обещание. Ниже этой строки сырого
    числа больше нет: обе ветви читают `interval`.
    """

    interval, canonical_restoration = selector_reflex_excess_interval(
        measure.reflex_excess_over_pi
    )
    policy = request.angular_profile_selection_policy_id
    if policy is AngularProfileSelectionPolicyId.MIN_K_FOR_MAX_SUBTURN_V1:
        hidden_count = _resolve_hidden_edge_count_interval(interval)
        if hidden_count is None:
            return None
        return ResolvedAngularProfileSelection(
            hidden_count,
            SelectionLaw.MIN_K_FOR_MAX_SUBTURN,
            MinimalityLowerBound.K_ZERO_OR_STRICT_LOWER,
            AdmissibilityUpperBound.CLOSED_UPPER,
            SelectionIntervalCertificateV1(
                IntervalBoundKind.OPEN,
                hidden_count,
                IntervalBoundKind.CLOSED,
                hidden_count + 1,
            ),
            (
                AngularRegressionFixtureId.K0
                if hidden_count == 0
                else AngularRegressionFixtureId.K1
                if hidden_count == 1
                else None
            ),
            canonical_restoration,
        )
    density_contract = huber_density_value_contract(
        request.max_subturn_value_id
    )
    if (
        policy
        is not AngularProfileSelectionPolicyId.HUBER_EMANATED_COUNT_DENSITY_A_V1
        or density_contract is None
    ):
        return None
    bucket_c = _resolve_huber_density_bucket_interval(
        interval,
        density_contract[0],
    )
    if bucket_c is None:
        return None
    hidden_count = max(1, bucket_c - 1)
    return ResolvedAngularProfileSelection(
        hidden_count,
        SelectionLaw.HUBER_EMANATED_DENSITY_FLOOR_V1,
        MinimalityLowerBound.HUBER_DENSITY_BUCKET_OPEN_LOWER,
        AdmissibilityUpperBound.HUBER_DENSITY_BUCKET_CLOSED_UPPER,
        HuberDensitySelectionIntervalCertificateV1(
            density_contract[0],
            bucket_c,
            IntervalBoundKind.OPEN,
            bucket_c - 1,
            IntervalBoundKind.CLOSED,
            bucket_c,
        ),
        None,
        canonical_restoration,
    )
