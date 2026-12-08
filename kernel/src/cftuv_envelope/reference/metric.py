"""Metric-aware exact operations for planar affine coordinates."""

from __future__ import annotations

from dataclasses import dataclass, field
from fractions import Fraction
import math
from typing import TYPE_CHECKING

from .._lazy_sympy import sp

from ..exact_sqrt_sum import SqrtSumV1
from ..contracts.analysis import PlanarPatchFrameV1
from ..contracts.metric import (
    AffineChartOrientationV1,
    ExactMatrix2V1,
    ExactRationalV1,
    RationalAffinePlanarMetricV2,
)
from ..robust.grid import GridSpecV1, record_snap
from . import symbolic_backend as _backend
from .native_exact import (
    OutsideNativeField,
    RadicalSumV1,
    from_sympy as _native_from_sympy,
)
from .symbolic_backend import SymbolicBackendV1
from .planar_types import (
    ConstructionCertificate,
    ExactPlanarPoint,
    ExactPlanarVector,
    ExactScalar,
    IntervalEnclosureUnsupported,
    OrientedSupportLine,
    exact_normalize,
    exact_sign,
    interval_enclosure,
    point_add,
    vector_scale,
)

if TYPE_CHECKING:
    from .density_shell_events import DensityFanBindingMemoEntry


def _scalar(value: ExactRationalV1) -> sp.Rational:
    return sp.Rational(value.numerator, value.denominator)


def _matrix(value: ExactMatrix2V1) -> tuple[tuple[sp.Expr, sp.Expr], ...]:
    return (
        (_scalar(value.m00), _scalar(value.m01)),
        (_scalar(value.m10), _scalar(value.m11)),
    )


def _native_pair(vector) -> tuple[RadicalSumV1, RadicalSumV1]:
    """Компоненты вектора в родной арифметике: свои `natives()` либо прочтение выражений sympy."""

    if type(vector) is tuple:
        # Родная проволока (`boundary_native.points_difference`): компоненты уже `RadicalSumV1`, ни текста, ни sympy.
        return vector
    natives = getattr(vector, "natives", None)
    if natives is not None:
        return natives()
    x, y = vector.expressions()
    return _native_from_sympy(x), _native_from_sympy(y)


def _product(left: RadicalSumV1, right: RadicalSumV1) -> RadicalSumV1:
    """`left * right`; рациональный левый множитель — те же члены с теми же представителями, без разбора классов.

    Классы `right` различны по инварианту (`right` — результат `_freeze`), поэтому общий `__mul__` с левым радикандом 1 лишь
    переписывает каждый член `right` на `left`-кратный (как `RadicalSumV1.scaled`, без его проверок и копии дроби), не вызывая
    `_accumulate` и `_class_ratio`. Нуль слева или справа — нуль, как в `__mul__`.
    """

    terms = left.terms
    if len(terms) == 1 and terms[0][0] == 1:
        factor = terms[0][1]
        return RadicalSumV1(tuple((radicand, value * factor) for radicand, value in right.terms)) if right.terms else RadicalSumV1.zero()
    return left * right


def _shadow_against_native(site: str, legacy: sp.Expr, compute_native) -> None:
    """Теневая сверка одного значения: ответ sympy остаётся ответом, родной сверяется по значению."""

    try:
        native = compute_native()
        expected = _native_from_sympy(legacy)
    except OutsideNativeField:
        _backend.count(site, "shadow_outside_field")
        return
    _backend.count(site, "shadow_checked")
    if (native - expected).terms:
        _backend.disagreement(site, f"native {native!r} != sympy {sp.srepr(legacy)}")


class SnapDisplacementExceedsBudget(ValueError):
    """Привязка сдвинула точку дальше объявленного бюджета."""


def _floor_exact(expression: sp.Expr) -> int:
    """Целая часть точного значения. Сначала фильтр, потом точный путь.

    Оболочка округляется наружу, поэтому совпадение целых частей у обеих её
    границ ДОКАЗЫВАЕТ целую часть; несовпадение уступает символьному
    `sp.floor`. Порога здесь нет — есть сертификат либо уступка.
    """

    if expression.is_Rational:
        return int(sp.floor(expression))
    try:
        enclosure = interval_enclosure(expression)
    except (IntervalEnclosureUnsupported, ArithmeticError, ValueError, TypeError):
        enclosure = None
    if enclosure is not None:
        lower, upper = math.floor(enclosure.a), math.floor(enclosure.b)
        if lower == upper:
            return int(lower)
    return int(sp.floor(expression))


def _residual_bound(expression: sp.Expr) -> Fraction:
    """Верхняя граница `|expression|` дробью, для счётчика сдвига.

    Счётчик — наблюдение, а не сертификат, и величина в нём объявлена
    границей: у алгебраической невязки точной дроби не существует, а врать про
    неё нельзя. Границу даёт та же оболочка, что и целую часть.
    """

    if expression.is_Rational:
        return Fraction(int(expression.p), int(expression.q))
    try:
        enclosure = interval_enclosure(expression)
    except (IntervalEnclosureUnsupported, ArithmeticError, ValueError, TypeError):
        return Fraction(1, 2)
    bound = max(abs(float(enclosure.a)), abs(float(enclosure.b)))
    if not math.isfinite(bound):
        return Fraction(1, 2)
    return min(Fraction(1, 2), Fraction(*float(bound).as_integer_ratio()))


def snap_exact_point(
    point: ExactPlanarPoint,
    grid: GridSpecV1,
    squared_budget: Fraction | None,
    law: str,
) -> ExactPlanarPoint:
    """Привязать точную (в общем случае алгебраическую) точку к решётке карты.

    Узел решается точно: `floor(v·scale + 1/2)` — то же правило «половина
    вверх», что и у `snap_value`, только вычисленное там, где дроби нет.
    """

    x, y = point.expressions()
    scale = grid.scale
    node_x = _floor_exact(x * scale + sp.Rational(1, 2))
    node_y = _floor_exact(y * scale + sp.Rational(1, 2))
    residual_x = _residual_bound(x * scale - node_x)
    residual_y = _residual_bound(y * scale - node_y)
    squared = (
        residual_x * residual_x + residual_y * residual_y
    ) / Fraction(scale * scale)
    record_snap(
        (node_x, node_y),
        (point.x.expression, point.y.expression),
        squared,
        bool(residual_x or residual_y),
    )
    if squared_budget is not None and squared > squared_budget:
        raise SnapDisplacementExceedsBudget(
            f"{law}: сдвиг привязки {squared} превысил бюджет {squared_budget}"
        )
    return ExactPlanarPoint.from_values(
        sp.Rational(node_x, scale), sp.Rational(node_y, scale)
    )


def _floor_exact_quadratic(value: SqrtSumV1) -> int:
    """Целая часть quadratic-field значения без материализации SymPy."""

    for bits in (64, 128, 256, 512, 1024, 2048, 4096):
        lower, upper = value.enclosure(bits)
        lower_floor = lower.numerator // lower.denominator
        upper_floor = upper.numerator // upper.denominator
        if lower_floor == upper_floor:
            return lower_floor
        if upper_floor - lower_floor <= 2:
            for candidate in range(lower_floor, upper_floor + 1):
                if (
                    value - SqrtSumV1.rational(candidate)
                ).is_zero:
                    return candidate
    raise CertifiedPredicateUndecidable(
        "REFERENCE_EXACT_QUADRATIC_FLOOR_UNDECIDABLE"
    )


def _quadratic_residual_bound(value: SqrtSumV1) -> Fraction:
    lower, upper = value.enclosure(80)
    bound = max(abs(float(lower)), abs(float(upper)))
    if not math.isfinite(bound):
        return Fraction(1, 2)
    return min(Fraction(1, 2), Fraction(*bound.as_integer_ratio()))


def snap_exact_quadratic_point(
    x: SqrtSumV1,
    y: SqrtSumV1,
    grid: GridSpecV1,
    squared_budget: Fraction | None,
    law: str,
) -> ExactPlanarPoint:
    """Привязать quadratic-field точку, не разворачивая её в SymPy."""

    scale = grid.scale
    half = SqrtSumV1.rational(Fraction(1, 2))
    scaled_x = x.scaled(scale)
    scaled_y = y.scaled(scale)
    node_x = _floor_exact_quadratic(scaled_x + half)
    node_y = _floor_exact_quadratic(scaled_y + half)
    residual_x = _quadratic_residual_bound(
        scaled_x - SqrtSumV1.rational(node_x)
    )
    residual_y = _quadratic_residual_bound(
        scaled_y - SqrtSumV1.rational(node_y)
    )
    squared = (
        residual_x * residual_x + residual_y * residual_y
    ) / Fraction(scale * scale)
    record_snap(
        (node_x, node_y),
        (x.terms, y.terms),
        squared,
        bool(residual_x or residual_y),
    )
    if squared_budget is not None and squared > squared_budget:
        raise SnapDisplacementExceedsBudget(
            f"{law}: сдвиг привязки {squared} превысил бюджет {squared_budget}"
        )
    return ExactPlanarPoint.from_values(
        sp.Rational(node_x, scale), sp.Rational(node_y, scale)
    )


def _chart_grid(
    descriptor: RationalAffinePlanarMetricV2, gram
) -> tuple[GridSpecV1 | None, Fraction | None]:
    """Решётка карты и шаг решётки источника — по РАЗНЫМ свойствам закона.

    Две величины, и они принадлежат двум разным привязкам:

    - `chart_grid` — привязка КОНСТРУКЦИЙ. Существует только у
      `INTEGER_GRID_SNAP_V1`; именно её `SOURCE_ONLY_GRID_SNAP_V1` и снимает.
    - `source_step` — шаг, которым двигали ИСТОЧНИК, в метрах. Существует у
      всякого закона, который источник двигает. Его читает проверка
      `alpha >= 4 x шаг`, и она обязана работать и без решётки карты:
      источник сдвинут на половину ячейки этого шага, поэтому полоса тоньше
      четырёх его ячеек тоньше внесённого самой привязкой сдвига.

    Возвращать их одним условием значило бы объявить, что привязок одна.
    """

    certificate = descriptor.grid_certificate
    law = certificate.snapping_law
    if not law.snaps_source:
        return None, None
    step = Fraction(
        certificate.window_step.numerator, certificate.window_step.denominator
    )
    if not law.snaps_constructions:
        return None, step
    from ..source_grid import chart_grid_for

    return chart_grid_for(gram, step), step


class _DensityExactMemo:
    """Mutable cache, владелец которого — один ExactPlanarMetric."""

    __slots__ = (
        "expressions",
        "dual_dots",
        "crosses",
        "intervals",
        "signs",
        "sreprs",
        "subturns",
        "support_segments",
        "native_gram",
        "dot_expressions",
        "unit_vectors",
        "turn_atoms",
        "fans",
        "covector_rows",
        "fan_bindings",
        "density_attempt_memo",
        "shell_event_capture",
        "settled",
    )

    def __init__(self) -> None:
        self.expressions: dict[str, sp.Expr] = {}
        self.dual_dots: dict[tuple, sp.Expr] = {}
        self.crosses: dict[tuple, sp.Expr] = {}
        self.intervals: dict[sp.Expr, object] = {}
        self.signs: dict[sp.Expr, int] = {}
        self.sreprs: dict[sp.Expr, str] = {}
        self.subturns: dict[tuple, bool] = {}
        self.support_segments: dict[tuple, tuple] = {}
        # Грамм в `Fraction` для родной арифметики (ключ `"gram"`); считается по требованию.
        self.native_gram: dict[str, tuple] = {}
        # Память чистых функций Density над ВЫРАЖЕНИЯМИ (`angular`): скалярное произведение, единичный
        # вектор из квадрата, «атом» угла (всё, что не зависит от числа скрытых лучей) и готовый веер.
        # Как и остальные, владеет ею один метрик транзакции: Грамм в ключ не кладётся, а вход каждой
        # записи — сами выражения, поэтому запись по сути значение, а не наблюдение.
        self.dot_expressions: dict[tuple, sp.Expr] = {}
        self.unit_vectors: dict[tuple, object] = {}
        self.turn_atoms: dict[tuple, object] = {}
        self.fans: dict[tuple, tuple] = {}
        self.covector_rows: dict[tuple, tuple] = {}
        # Результат `density_fan_binding.bind_density_fan` по ЗНАЧЕНИЮ входов (Грамм, лучи идеала, ориентация, q,
        # причины привязки, закон окна): угол с теми же значениями на другом углу домена получает ту же власть.
        self.fan_bindings: dict[tuple, DensityFanBindingMemoEntry] = {}
        # Портативные success-only receipts принадлежат host-транзакции и пиклятся пустыми.
        self.density_attempt_memo: dict = {}
        # Только временный per-build capture; итоговые uses принадлежат compilation.
        self.shell_event_capture: dict | None = None
        # Результаты чистых проверок и планов по ТОЖДЕСТВУ их неизменяемых входов (`common.settled_result`):
        # ключ - `id` входов, запись держит сами входы живыми, поэтому чужой объект на том же адресе её не прочтёт.
        self.settled: dict[tuple, tuple] = {}

    def __reduce__(self):
        # Кэш — не часть значения, и пересылается ПУСТЫМ. Причина не
        # гигиеническая, а измеренная: `intervals` держит интервалы `mpmath`,
        # которые не пиклятся, и из-за них не пиклилась вся
        # `ConveyorPreparationV1` (а с ней не уходила в другой процесс).
        # Значение памятью не определяется: покрытие пересланной подготовки
        # при другой alpha побитово то же (`test_conveyor_preparation_pickle`).
        # `__reduce__`, а не пара `__getstate__`/`__setstate__`: пустое
        # состояние ложно, и pickle тогда не зовёт `__setstate__` вовсе —
        # слоты остались бы незаполненными.
        return (type(self), ())


@dataclass(frozen=True, slots=True)
class ExactPlanarMetric:
    gram: tuple[tuple[sp.Expr, sp.Expr], tuple[sp.Expr, sp.Expr]]
    inverse_gram: tuple[
        tuple[sp.Expr, sp.Expr], tuple[sp.Expr, sp.Expr]
    ]
    owner_orientation_sign: int
    # Решётка карты: `None` у всякого закона, который конструкций не
    # привязывает, то есть у `UNSNAPPED_EXACT_V1` и `SOURCE_ONLY_GRID_SNAP_V1`.
    chart_grid: GridSpecV1 | None = None
    # Шаг решётки ИСТОЧНИКА в метрах: `None` только у `UNSNAPPED_EXACT_V1`.
    source_step: Fraction | None = None
    # Density exact-predicate memo принадлежит конкретному metric/context.
    # Он не участвует ни в идентичности, ни в хеше и умирает вместе с
    # compile/prepare-транзакцией: process-global cache здесь запрещён.
    _density_exact_memo: _DensityExactMemo = field(
        default_factory=_DensityExactMemo,
        compare=False,
        hash=False,
        repr=False,
    )

    @classmethod
    def from_descriptor(
        cls,
        descriptor: PlanarPatchFrameV1 | RationalAffinePlanarMetricV2,
        *,
        density_exact_memo: _DensityExactMemo | None = None,
    ) -> ExactPlanarMetric:
        memo = (
            _DensityExactMemo()
            if density_exact_memo is None
            else density_exact_memo
        )
        if isinstance(descriptor, PlanarPatchFrameV1):
            identity = (
                (sp.Integer(1), sp.Integer(0)),
                (sp.Integer(0), sp.Integer(1)),
            )
            return cls(
                identity,
                identity,
                1,
                _density_exact_memo=memo,
            )
        orientation = (
            1
            if descriptor.chart_orientation
            is AffineChartOrientationV1.COORDINATE_CCW_MATCHES_OWNER_PATCH
            else -1
        )
        gram = _matrix(descriptor.exact_gram_matrix)
        chart_grid, source_step = _chart_grid(descriptor, gram)
        return cls(
            gram,
            _matrix(descriptor.exact_inverse_gram_matrix),
            orientation,
            chart_grid,
            source_step,
            memo,
        )

    @property
    def squared_snap_budget(self) -> Fraction | None:
        """Объявленный бюджет сдвига привязки, в координатах карты.

        Привязка к решётке двигает точку не больше чем на половину ячейки по
        каждой оси, поэтому бюджет равен `2·(1/(2·scale))²`. На задуманном пути
        он не срабатывает никогда — и это не делает его лишним: функция
        объявляет границу, и её собственный результат обязан ей удовлетворять,
        иначе граница существует как заявление, которого никто не проверил.
        """

        if self.chart_grid is None:
            return None
        return Fraction(1, 2 * self.chart_grid.scale * self.chart_grid.scale)

    def dot_g(
        self, left: ExactPlanarVector, right: ExactPlanarVector
    ) -> sp.Expr:
        lx, ly = left.expressions()
        rx, ry = right.expressions()
        gx = self.gram[0][0] * rx + self.gram[0][1] * ry
        gy = self.gram[1][0] * rx + self.gram[1][1] * ry
        result = exact_normalize(lx * gx + ly * gy)
        if _backend.backend_mode() is SymbolicBackendV1.SHADOW:
            _shadow_against_native("dot_g", result, lambda: self.dot_g_native(left, right))
        return result

    def _native_gram(self) -> tuple:
        remembered = self._density_exact_memo.native_gram
        cached = remembered.get("gram")
        if cached is None:
            cached = remembered["gram"] = tuple(
                tuple(Fraction(int(entry.p), int(entry.q)) for entry in row)
                for row in self.gram
            )
        return cached

    def covector_g_native(self, vector) -> tuple[RadicalSumV1, RadicalSumV1]:
        """`G·vector` в родной арифметике: правый множитель `dot_g_native`, его считают один раз на вектор, а не на каждое произведение."""

        rx, ry = _native_pair(vector)
        (g00, g01), (g10, g11) = self._native_gram()
        return rx.scaled(g00) + ry.scaled(g01), rx.scaled(g10) + ry.scaled(g11)

    def dot_covector_native(self, left, covector) -> RadicalSumV1:
        """`left · (G·right)` по готовому `covector_g_native(right)`: те же операции над теми же значениями, что в `dot_g_native`."""

        lx, ly = _native_pair(left)
        gx, gy = covector
        return _product(lx, gx) + _product(ly, gy)

    def dot_g_native(self, left, right) -> RadicalSumV1:
        """`dot_g` в родной арифметике: то же значение, без sympy и без `factor`."""

        return self.dot_covector_native(left, self.covector_g_native(right))

    def length_g_native(self, vector) -> RadicalSumV1:
        """`length_g` в родной арифметике; корень из нерационального — вне поля (уступка sympy)."""

        squared = self.dot_g_native(vector, vector)
        if squared.signum() <= 0:
            raise ValueError("zero vector has no metric length")
        rational = squared.as_rational()
        if rational is None:
            raise OutsideNativeField("metric length of an irrational square")
        return RadicalSumV1.sqrt_of_rational(rational)

    def density_expressions(
        self,
        value: ExactPlanarPoint | ExactPlanarVector,
    ) -> tuple[sp.Expr, sp.Expr]:
        """Разобрать Density scalar только внутри memo этой транзакции."""

        return value.expressions(self._density_exact_memo.expressions)

    def density_expression(self, value: ExactScalar) -> sp.Expr:
        """Разобрать один Density scalar внутри той же transaction memo."""

        return value.as_expr(self._density_exact_memo.expressions)

    def length_g(self, vector: ExactPlanarVector) -> sp.Expr:
        squared = self.dot_g(vector, vector)
        if exact_sign(squared) <= 0:
            raise ValueError("zero vector has no metric length")
        result = sp.sqrt(exact_normalize(squared))
        if _backend.backend_mode() is SymbolicBackendV1.SHADOW:
            _shadow_against_native("length_g", result, lambda: self.length_g_native(vector))
        return result

    def unit_g(self, vector: ExactPlanarVector) -> ExactPlanarVector:
        return vector_scale(vector, 1 / self.length_g(vector))

    def oriented_cross(
        self, left: ExactPlanarVector, right: ExactPlanarVector
    ) -> sp.Expr:
        lx, ly = left.expressions()
        rx, ry = right.expressions()
        return exact_normalize(
            self.owner_orientation_sign * (lx * ry - ly * rx)
        )

    def owner_normal_g(
        self,
        tangent: ExactPlanarVector,
        *,
        owner_left: bool,
        normalize: bool = True,
    ) -> ExactPlanarVector:
        tx, ty = tangent.expressions()
        covector_x = self.gram[0][0] * tx + self.gram[0][1] * ty
        covector_y = self.gram[1][0] * tx + self.gram[1][1] * ty
        sign = self.owner_orientation_sign
        normal = ExactPlanarVector.from_values(
            -sign * covector_y,
            sign * covector_x,
        )
        if not owner_left:
            normal = vector_scale(normal, -1)
        return self.unit_g(normal) if normalize else normal

    def distance_to_support_g(
        self,
        point: ExactPlanarPoint,
        support_point: ExactPlanarPoint,
        unit_normal: ExactPlanarVector,
    ) -> sp.Expr:
        px, py = point.expressions()
        sx, sy = support_point.expressions()
        return self.dot_g(
            ExactPlanarVector.from_values(px - sx, py - sy),
            unit_normal,
        )

    def offset_support_g(
        self,
        point: ExactPlanarPoint,
        unit_normal: ExactPlanarVector,
        distance: object,
    ) -> ExactPlanarPoint:
        """Сместить опору на `distance` вдоль единичной нормали.

        Здесь и рождается радикал: `unit_normal` несёт `sqrt`, поэтому каждая
        построенная вершина огибающей алгебраична, и дальше это течёт во всё.
        Привязка ставится ВНУТРИ, один раз: функцию зовут из пяти мест
        (`strip.py:58,61`, `angular.py:209,210`, `cap.py:39`), и привязка в
        каждом из них была бы пятью разными законами вместо одного.
        """

        moved = point_add(point, vector_scale(unit_normal, distance))
        if self.chart_grid is None:
            return moved
        return snap_exact_point(
            moved, self.chart_grid, self.squared_snap_budget, "offset_support_g"
        )

    def support_covector_g(
        self, unit_normal: ExactPlanarVector
    ) -> ExactPlanarVector:
        nx, ny = unit_normal.expressions()
        return ExactPlanarVector.from_values(
            self.gram[0][0] * nx + self.gram[0][1] * ny,
            self.gram[1][0] * nx + self.gram[1][1] * ny,
        )

    def line_through_point_g(
        self,
        support_id: str,
        point: ExactPlanarPoint,
        unit_normal: ExactPlanarVector,
        construction: ConstructionCertificate,
        *,
        normal_speed: object = 1,
    ) -> OrientedSupportLine:
        px, py = point.expressions()
        covector = self.support_covector_g(unit_normal)
        cx, cy = covector.expressions()
        return OrientedSupportLine(
            support_id=support_id,
            normal=covector,
            constant=ExactScalar.from_value(cx * px + cy * py),
            normal_speed=ExactScalar.from_value(normal_speed),
            construction=construction,
        )

    def angle_g(
        self,
        incoming: ExactPlanarVector,
        outgoing: ExactPlanarVector,
    ) -> tuple[sp.Expr, sp.Expr]:
        left = self.unit_g(incoming)
        right = self.unit_g(outgoing)
        cosine = self.dot_g(left, right)
        determinant = exact_normalize(
            self.gram[0][0] * self.gram[1][1]
            - self.gram[0][1] * self.gram[1][0]
        )
        sine = exact_normalize(
            sp.sqrt(determinant) * self.oriented_cross(left, right)
        )
        return cosine, sine


def dot_G(
    metric: ExactPlanarMetric,
    left: ExactPlanarVector,
    right: ExactPlanarVector,
) -> sp.Expr:
    return metric.dot_g(left, right)


def length_G(
    metric: ExactPlanarMetric,
    vector: ExactPlanarVector,
) -> sp.Expr:
    return metric.length_g(vector)


def unit_G(
    metric: ExactPlanarMetric,
    vector: ExactPlanarVector,
) -> ExactPlanarVector:
    return metric.unit_g(vector)


def owner_normal_G(
    metric: ExactPlanarMetric,
    tangent: ExactPlanarVector,
    *,
    owner_left: bool,
    normalize: bool = True,
) -> ExactPlanarVector:
    return metric.owner_normal_g(
        tangent,
        owner_left=owner_left,
        normalize=normalize,
    )


def distance_to_support_G(
    metric: ExactPlanarMetric,
    point: ExactPlanarPoint,
    support_point: ExactPlanarPoint,
    unit_normal: ExactPlanarVector,
) -> sp.Expr:
    return metric.distance_to_support_g(point, support_point, unit_normal)


def offset_support_G(
    metric: ExactPlanarMetric,
    point: ExactPlanarPoint,
    unit_normal: ExactPlanarVector,
    distance: object,
) -> ExactPlanarPoint:
    return metric.offset_support_g(point, unit_normal, distance)


def angle_G(
    metric: ExactPlanarMetric,
    incoming: ExactPlanarVector,
    outgoing: ExactPlanarVector,
) -> tuple[sp.Expr, sp.Expr]:
    return metric.angle_g(incoming, outgoing)
