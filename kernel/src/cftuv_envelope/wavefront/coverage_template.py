"""Шаблон покрытия: точки отсечения фронта как `A + alpha * B`, чтобы внутри заверенного интервала не резать грани заново.

ЗАЧЕМ. Покрытие (`coverage.coverage_at`) режет каждую грань скелета полуплоскостью `a*x + b*y - c <= alpha*sqrt(q)`; новая вершина
рождается на ребре грани как `x0 + (x1 - x0) * v0 / (v0 - v1)` (деление `SqrtSumV1` на `SqrtSumV1` - самая дорогая операция покрытия). Но
`v0 = u0 - alpha*sqrt(q)`, `v1 = u1 - alpha*sqrt(q)`, а делитель `v0 - v1 = u0 - u1` от alpha НЕ зависит. Поэтому доля `v0 / (v0 - v1)`
- ТОЧНО аффинная функция alpha, а точка отсечения - `A + alpha * B` с `B = (x1 - x0) * (-sqrt(q) / (u0 - u1))`. Тождество, а не
приближение: коэффициенты - точные `SqrtSumV1`, и значение при любой alpha равно ровно тому, что дал бы полный счёт (каноническая форма
единственна).

ЧТО ЗАВИСИТ ОТ alpha, А ЧТО НЕТ. Комбинаторика отсечения - знаки вершин грани у её фронта - меняется только когда фронт проходит
вершину грани: корень в замкнутой форме, и это заверенный интервал `materialize.interval` (события прихода). Внутри него у каждой
грани один и тот же образец знаков: тот же перечень вершин (исходные и новые на тех же рёбрах), поэтому шаблон - перечень «исходная
вершина i» либо «точка отсечения на ребре (i, j) с коэффициентами». Площадь грани, целиком позади фронта, от alpha не зависит и
берётся готовой; площадь отсечённой грани считается тем же `doubled_shoelace`, что и в полном пути.

САМОПРОВЕРКА. Шаблон записывается только если его воспроизведение при той же alpha равно полному покрытию ТОЧНО (грань за гранью); иначе
шаблона нет, и шаг ширины идёт полным путём (причина названа выше, в `materialize.step`).
"""

from __future__ import annotations

import math
from collections import Counter
from dataclasses import dataclass
from fractions import Fraction

from .._cpython311 import left_fold_sum
from ..exact_sqrt_sum import (
    ExactWorkBudgetV1,
    SqrtSumV1,
    _divide_with_prime_universe,
    _prime_universe_from_q_values,
    prime_universe_remembered,
)
from .coverage import CoverageOutcome, CoverageV1, FaceCoverageV1
from .faces import FaceOutcome, FacePartitionV1, doubled_shoelace

#: Грань целиком позади фронта (все знаки не положительны): контур - исходные точки грани, площадь не зависит от alpha.
KIND_BEHIND = "BEHIND"
#: Фронт ещё не дошёл до грани (все знаки не отрицательны): покрытия нет.
KIND_AHEAD = "AHEAD"
#: Фронт режет грань: перечень исходных вершин и точек отсечения.
KIND_CUT = "CUT"


@dataclass(frozen=True, slots=True)
class CutPointV1:
    """Точка отсечения на ребре грани: координаты `base + alpha * slope` (alpha - решётки), точные.

    `limits` - VERTEX_ALPHA_LIMITS_V1: `(low, high)` alpha решётки (float), при которых точка доходит до конца своего ребра - того, что позади фронта (сужение), и того,
    что впереди (расширение): корень `alpha = u_k / sqrt(q)` вершины k, тот же, что даёт событие прихода в таблице интервала. Выход за край патча и встреча со
    встречным фронтом - одно это событие. Запись для кадра перетаскивания, а не ответ: в покрытие и резку она не входит. Пусто - точка не движется (`q = 0`).
    """

    base_x: SqrtSumV1
    base_y: SqrtSumV1
    slope_x: SqrtSumV1
    slope_y: SqrtSumV1
    limits: tuple = ()

    def at(self, alpha: Fraction) -> tuple[SqrtSumV1, SqrtSumV1]:
        return (self.base_x + self.slope_x.scaled(alpha), self.base_y + self.slope_y.scaled(alpha))


@dataclass(frozen=True, slots=True)
class FaceTemplateV1:
    """Образец отсечения одной грани: `items` - индекс исходной вершины либо `CutPointV1`, в порядке контура покрытия."""

    owner: object
    kind: str
    items: tuple = ()
    #: Площадь грани, когда она от alpha не зависит (`KIND_BEHIND`); у остальных пуста.
    area: SqrtSumV1 | None = None
    #: Точек отсечения в образце (для счёта).
    cuts: int = 0


@dataclass(frozen=True, slots=True)
class CoverageTemplateV1:
    """Шаблоны покрытия одного разбиения: по грани разбиения, в том же порядке."""

    faces: tuple
    polygon_doubled_area: int
    cuts: int
    #: Цена ПОЛНОГО счёта этого разбиения (разность шести статей бюджета вокруг `_coverage_at`), записанная при записи шаблона: покрытие из
    #: шаблона платит её же (`instantiate`), поэтому вычисление домена стоит одно и то же на полном пути и на шаге ширины. Цена зависит от
    #: состава радикандов, а он внутри заверенного интервала тот же (знаки вершин у фронта те же). `None` - шаблон собран мимо записи цены.
    price: tuple | None = None


def _face_template(face, line, alpha, clipped, covered_area, signs, values, universe, budget) -> FaceTemplateV1 | None:
    """Образец одной грани по знакам и значениям её вершин либо `None`: фронт на вершине (событие) или самопроверка не сошлась."""

    # Грань с фронтом и меньше чем тремя точками в таблице событий интервала (`interval._build_table`) не числится: её образец не заверен.
    if line.q != 0 and len(face.points) < 3:
        return None
    if all(sign <= 0 for sign in signs):
        return FaceTemplateV1(face.owner, KIND_BEHIND, (), covered_area)
    if all(sign >= 0 for sign in signs):
        return FaceTemplateV1(face.owner, KIND_AHEAD)
    if line.q != 0 and any(sign == 0 for sign in signs):
        return None  # фронт на вершине - событие: окрестности нет
    root = SqrtSumV1.radical(1, line.q, budget)
    negative_root = -root
    size = len(face.points)
    items: list = []
    cuts = 0
    for index in range(size):
        current, following = index, (index + 1) % size
        if signs[current] <= 0:
            items.append(current)
        if signs[current] == 0 or signs[following] == 0:
            continue
        if (signs[current] > 0) == (signs[following] > 0):
            continue
        items.append((current, following))
        cuts += 1
    if len(items) != len(clipped):
        return None
    bound: list = []
    for item, point in zip(items, clipped):
        if type(item) is int:
            if point != face.points[item]:
                return None
            bound.append(item)
            continue
        current, following = item
        x0, y0 = face.points[current]
        x1, y1 = face.points[following]
        if root.is_zero:
            share_slope = SqrtSumV1.zero()
        else:
            divisor = values[current] - values[following]
            share_slope = _divide_with_prime_universe(negative_root, divisor, universe, budget)
        slope_x, slope_y = (x1 - x0) * share_slope, (y1 - y0) * share_slope
        limits = () if root.is_zero else _arrival_limits(alpha, line.q, values[current], values[following])
        bound.append(CutPointV1(point[0] - slope_x.scaled(alpha), point[1] - slope_y.scaled(alpha), slope_x, slope_y, limits))
    template = FaceTemplateV1(face.owner, KIND_CUT, tuple(bound), None, cuts)
    return template if _points_of(template, face, alpha) == clipped else None


def _approximate(value: SqrtSumV1) -> float:
    """Float величины для записи кадра (не для ответа): левая свёртка `c * sqrt(m)` по термам, одна и та же на любом интерпретаторе."""

    return left_fold_sum(float(coefficient) * math.sqrt(radicand) for radicand, coefficient in value.terms) if value.terms else 0.0


def _arrival_limits(alpha: Fraction, q, first: SqrtSumV1, second: SqrtSumV1) -> tuple:
    """`(low, high)` alpha решётки прихода фронта в концы ребра: `alpha + v_k / sqrt(q)` (`v_k = u_k - alpha * sqrt(q)` при alpha шаблона; у концов отсечённого ребра знаки разные)."""

    root = math.sqrt(float(q))
    one, two = float(alpha) + _approximate(first) / root, float(alpha) + _approximate(second) / root
    return (one, two) if one <= two else (two, one)


def _points_of(template: FaceTemplateV1, face, alpha: Fraction):
    if template.kind == KIND_BEHIND:
        return face.points
    if template.kind == KIND_AHEAD:
        return ()
    return tuple(face.points[item] if type(item) is int else item.at(alpha) for item in template.items)


def build_template(partition: FacePartitionV1, alpha: Fraction, work_budget, store, coverage: CoverageV1, traces: list):
    """Шаблон покрытия разбиения при `alpha` по ПОЛНОМУ покрытию и записи знаков (`traces`, по грани), либо `None`."""

    if partition.outcome is not FaceOutcome.EXACT or coverage.outcome is not CoverageOutcome.EXACT:
        return None
    if len(traces) != len(partition.faces) or len(coverage.faces) != len(partition.faces):
        return None
    lines = tuple(face.line for face in partition.faces)
    if any(line is None for line in lines):
        return None
    universe = prime_universe_remembered(tuple(line.q for line in lines), work_budget, store, _prime_universe_from_q_values)
    faces = []
    cuts = 0
    for face, line, covered, (signs, values) in zip(partition.faces, lines, coverage.faces, traces):
        template = _face_template(face, line, alpha, covered.points, covered.doubled_area, signs, values, universe, work_budget)
        if template is None:
            return None
        faces.append(template)
        cuts += template.cuts
    return CoverageTemplateV1(tuple(faces), partition.polygon_doubled_area, cuts)


#: TEMPLATE_RECORD_NATIVE_V1: the schema of `cftuv_native.recorded_template` this module reads. Schema 2: the reader takes `coverage_serial()` before its
#: call and the record of an earlier call is never read (a call the port declined or the oracle answered left no record of its own).
TEMPLATE_RECORD_SCHEMA = 2
#: Templates the native coverage recorded (`NATIVE`) and why it left the others to `build_template` (the name of the reason). A count of the process, not an answer.
NATIVE_RECORD_COUNTS: Counter = Counter()


def native_template(partition: FacePartitionV1, coverage: CoverageV1, recorded) -> CoverageTemplateV1 | None:
    """`build_template` of this coverage, recorded in Rust by the call that computed it (TEMPLATE_RECORD_NATIVE_V1), else `None`.

    The recording pass divides `-sqrt(q)` by `v(cur) - v(next)` on a fork of the budget whose price is discarded: its answer is the canonical value, and
    its only effect is a refusal by exhaustion. `native/cftuv-core/src/coverage_template.rs` makes the same division from the conjugation plan of the
    divisor and answers only where the oracle would pay nothing (every split it would ask is in the memory the coverage left, the store record replays
    under the cap); everything else is named and left to `build_template`, unchanged. `recorded` is what `cftuv_native.recorded_template` answered.
    """

    if recorded is None or type(recorded) is str:
        NATIVE_RECORD_COUNTS[recorded or "NOT_RECORDED"] += 1
        return None
    if len(recorded) != len(partition.faces) or len(coverage.faces) != len(partition.faces):
        NATIVE_RECORD_COUNTS["FACES_DISAGREE"] += 1
        return None
    faces = []
    cuts = 0
    for face, covered, row in zip(partition.faces, coverage.faces, recorded):
        if row[0] == 0:
            faces.append(FaceTemplateV1(face.owner, KIND_BEHIND, (), covered.doubled_area))
        elif row[0] == 1:
            faces.append(FaceTemplateV1(face.owner, KIND_AHEAD))
        else:
            items = tuple(item if type(item) is int else CutPointV1(*item) for item in row[1])
            count = sum(type(item) is not int for item in items)
            faces.append(FaceTemplateV1(face.owner, KIND_CUT, items, None, count))
            cuts += count
    NATIVE_RECORD_COUNTS["NATIVE"] += 1
    return CoverageTemplateV1(tuple(faces), partition.polygon_doubled_area, cuts)

def instantiate(template: CoverageTemplateV1, partition: FacePartitionV1, alpha: Fraction, work_budget) -> CoverageV1 | None:
    """Покрытие при `alpha` из шаблона: то же значение, что `coverage_at`, без отсечения и делений; `None` - шаблон не про это разбиение."""

    if partition.outcome is not FaceOutcome.EXACT or alpha < 0 or len(template.faces) != len(partition.faces):
        return None
    if template.polygon_doubled_area != partition.polygon_doubled_area:
        return None
    if any(pattern.owner != face.owner for face, pattern in zip(partition.faces, template.faces)):
        return None
    covered = []
    total = SqrtSumV1.zero()
    for face, pattern in zip(partition.faces, template.faces):
        points = _points_of(pattern, face, alpha)
        if pattern.kind == KIND_BEHIND:
            doubled = pattern.area
        else:
            doubled = doubled_shoelace(points) if len(points) >= 3 else SqrtSumV1.zero()
        covered.append(FaceCoverageV1(face.owner, points, doubled))
        total = total + doubled
    # Цена платится ПОСЛЕДНЕЙ, когда ответ уже готов: отказ раньше не оставляет следов в счёте. Записанная цена, не влезающая в остаток
    # потолка, не повторяется: шаблон отказывает, и разбиение считает полный путь, который упадёт на той же операции, что и без шаблона.
    if work_budget is not None and template.price is not None and not work_budget.replay(template.price):
        return None
    return CoverageV1(
        CoverageOutcome.EXACT,
        alpha,
        tuple(covered),
        total,
        partition.polygon_doubled_area,
        work_budget=work_budget,
    )
