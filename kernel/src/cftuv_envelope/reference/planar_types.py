"""Точные Blender-free примитивы planar reference evaluator.

Координаты хранятся как канонические SymPy expressions.  SymPy здесь служит
алгебраическим числовым backend, но не Boolean/arrangement backend: разбиение
сегментов, история кривых и union принадлежат этому пакету.
"""

from __future__ import annotations

from dataclasses import dataclass
from decimal import Decimal
from enum import Enum
from fractions import Fraction
from functools import lru_cache
import re
from typing import Iterable

from .._lazy_sympy import sp
from mpmath import iv

from .._cpython311 import sorted_as_cpython311
from ..exact_sqrt_sum import SqrtSumV1
from . import symbolic_backend as _backend
from .native_exact import (
    CANON_V2_TEXT,
    ExactScalarTextCanonUnsupported,
    NativeSignUndecided,
    OutsideNativeField,
    RadicalSumV1,
    _NATIVE_OF_TEXT,
    canonical_text as _canonical_text,
    from_sympy as _native_from_sympy,
    to_sympy as _native_to_sympy,
)
from .symbolic_backend import SymbolicBackendV1


class CertifiedPredicateUndecidable(ValueError):
    """Exact sign/equality could not be proven; tolerance fallback is forbidden."""


class ExactQuadraticFieldUnsupported(CertifiedPredicateUndecidable):
    """Exact scalar is outside the finite quadratic field used by arrangement."""


def _expr(value: ExactScalar | sp.Expr | Decimal | Fraction | int | float | str) -> sp.Expr:
    if isinstance(value, ExactScalar):
        return value.as_expr()
    if isinstance(value, sp.Expr):
        return value
    if type(value) is RadicalSumV1:
        return _native_to_sympy(value)
    if isinstance(value, Decimal):
        return sp.Rational(str(value))
    if isinstance(value, Fraction):
        return sp.Rational(value.numerator, value.denominator)
    if isinstance(value, float):
        return sp.Rational(str(value))
    if isinstance(value, int):
        return sp.Integer(value)
    if isinstance(value, str):
        return _parse_expr(value)
    return sp.sympify(value)


# Сколько раз пришлось уйти на символьный путь. Ноль означает, что вся
# арифметика осталась рациональной; рост счётчика — сигнал, что в предикаты
# протекли радикалы (см. ROADMAP, Фаза 2, пункт «развести предикаты и
# конструкции»). Только наблюдение, на поведение не влияет.
SYMBOLIC_FALLBACK_COUNTS = {
    "canonical": 0,
    "sign": 0,
    "normalize": 0,
    # Сколько раз интервальный фильтр не смог доказать знак и пришлось
    # разворачивать полный символьный путь.
    "exact_sign_symbolic": 0,
}


def exact_normalize(value: sp.Expr) -> sp.Expr:
    """Канонизировать точное значение, не платя за факторизацию числа.

    Заменяет прямые вызовы `sp.factor(...)` по всему evaluator'у. Семантика
    та же: для рационального результата `factor` возвращает его же, потому что
    SymPy сокращает дробь и нормализует знак уже при конструировании. Разница
    только в цене — `factor` запускает полиномиальную факторизацию там, где
    делить нечего.

    Символьный путь сохранён без изменений: выражения с радикалами
    (`length_g`, `unit_g`, `angle_g`) по-прежнему проходят через `factor`.
    """

    if type(value) is RadicalSumV1:
        # Родная величина канонична по построению: нормализовать нечего.
        return value
    if value.is_Rational:
        return value
    SYMBOLIC_FALLBACK_COUNTS["normalize"] += 1
    result = sp.factor(value)
    if _backend.backend_mode() is SymbolicBackendV1.SHADOW:
        _shadow_same_value("exact_normalize", value, result)
    return result


# srepr рационального числа — это ровно `Integer(n)` или `Rational(p, q)`:
# составное выражение всегда начинается с имени внешнего узла (`Add(`, `Mul(`,
# `Pow(`, …), поэтому якорные шаблоны ниже не могут совпасть с чем-то другим.
_INTEGER_SREPR = re.compile(r"\AInteger\((-?\d+)\)\Z")
_RATIONAL_SREPR = re.compile(r"\ARational\((-?\d+), (-?\d+)\)\Z")


def _rational_srepr(value: sp.Expr) -> str:
    """`sp.srepr` для рационального, собранный напрямую.

    `sp.srepr` идёт через общий обход дерева и стоит 4.2 мкс; здесь та же
    строка получается за 0.25 мкс. Эквивалентность проверяется в
    `kernel/tests/test_exact_numeric_fast_path.py`.
    """

    if value.is_Integer:
        return f"Integer({value.p})"
    return f"Rational({value.p}, {value.q})"


def _canonical_expr(value: sp.Expr) -> str:
    # Рациональное число уже канонично: SymPy нормализует знак и сокращает
    # дробь при конструировании, поэтому factor(cancel(x)) возвращает ровно x,
    # а srepr — ту же строку. Замерено на реальных входах evaluator'а: 100%
    # вызовов приходят сюда с Rational/Integer, и factor на них — чистая
    # трата (40% времени ядра по профилю).
    if value.is_Rational:
        return _rational_srepr(value)
    SYMBOLIC_FALLBACK_COUNTS["canonical"] += 1
    simplified = sp.factor(sp.cancel(value))
    return sp.srepr(simplified)


def _parse_expr_uncached(expression: str) -> sp.Expr:
    # Обратная сторона `_rational_srepr`: разбор рациональной формы напрямую,
    # без общего парсера SymPy. Шаблоны якорные, поэтому составное выражение
    # сюда не проваливается.
    match = _INTEGER_SREPR.match(expression)
    if match is not None:
        return sp.Integer(int(match.group(1)))
    match = _RATIONAL_SREPR.match(expression)
    if match is not None:
        return sp.Rational(int(match.group(1)), int(match.group(2)))
    # Строка V2 (`Sqrt(Rational(P, Q))`) не `srepr`: `sympify` прочёл бы её как неопределённую функцию `Sqrt`, а не как число.
    match = CANON_V2_TEXT.match(expression)
    if match is not None:
        root = sp.sqrt(sp.Rational(int(match.group("p")), int(match.group("q"))))
        return -root if match.group("neg") else root
    return sp.sympify(expression)


@lru_cache(maxsize=32768)
def _parse_expr(expression: str) -> sp.Expr:
    return _parse_expr_uncached(expression)


def _canon_text_counted(value: RadicalSumV1, route: str) -> str:
    """Строка V2 величины; событие учтено под своим именем, отказ — тоже (тихого отказа нет)."""

    try:
        text = _canonical_text(value)
    except ExactScalarTextCanonUnsupported:
        _backend.count("exact_scalar_text", "canon_unsupported")
        raise
    _backend.count("exact_scalar_text", route)
    return text


@dataclass(frozen=True, slots=True)
class ExactScalar:
    expression: str

    @classmethod
    def from_value(
        cls,
        value: ExactScalar | RadicalSumV1 | sp.Expr | Decimal | Fraction | int | float | str,
    ) -> ExactScalar:
        """Величина со строкой: родная (`RadicalSumV1`) — по канону V2, остальное — прежним `srepr(factor(cancel(...)))`.

        Строка канона V2 зависит только от значения; прежняя форма `sympy` — от вида выражения и истории процесса. Где строка
        называет событие или экземпляр и значение может прийти любым путём, зовут `canonical`.
        """

        if isinstance(value, cls):
            return value
        if type(value) is RadicalSumV1:
            return cls(_canon_text_counted(value, "native"))
        expression = _expr(value)
        result = cls(_canonical_expr(expression))
        if _backend.backend_mode() is SymbolicBackendV1.SHADOW and not expression.is_Rational:
            _shadow_text(expression, result.expression)
        return result

    @classmethod
    def canonical(
        cls,
        value: ExactScalar | RadicalSumV1 | sp.Expr | Decimal | Fraction | int | float | str,
    ) -> ExactScalar:
        """Величина со строкой канона V2 (EXACT_SCALAR_TEXT_CANON_V2): равные значения дают равные строки при любом пути прихода.

        Родная величина, выражение `sympy` и `ExactScalar` (в том числе с прежней строкой) читаются в `RadicalSumV1` и пишутся одной
        функцией `canonical_text`: без `factor`, без `sp.sqrt` радиканта, без памяти разложений. Вне родного поля либо больше одного
        члена — `ExactScalarTextCanonUnsupported` (`EXACT_SCALAR_TEXT_CANON_UNSUPPORTED`), прежней формы в ответ не будет.
        """

        if type(value) is RadicalSumV1:
            return cls(_canon_text_counted(value, "native"))
        try:
            if isinstance(value, cls):
                native = value.native()
            elif isinstance(value, str):
                native = _NATIVE_OF_TEXT(value)
            else:
                expression = _expr(value)
                if expression.is_Rational:
                    return cls(_rational_srepr(expression))
                native = _native_from_sympy(expression)
        except OutsideNativeField as outside:
            _backend.count("exact_scalar_text", "canon_unsupported")
            raise ExactScalarTextCanonUnsupported(f"outside the native field: {outside.detail}") from None
        return cls(_canon_text_counted(native, "canonical"))

    def native(self) -> RadicalSumV1:
        """Значение в родной арифметике (память по строке); вне поля — `OutsideNativeField`."""

        return _NATIVE_OF_TEXT(self.expression)

    def as_expr(
        self,
        transaction_memo: dict[str, sp.Expr] | None = None,
    ) -> sp.Expr:
        if transaction_memo is None:
            return _parse_expr(self.expression)
        cached = transaction_memo.get(self.expression)
        if cached is not None:
            return cached
        result = _parse_expr_uncached(self.expression)
        transaction_memo[self.expression] = result
        return result


class IntervalEnclosureUnsupported(Exception):
    """Узел выражения, для которого нет интервального правила."""


def interval_enclosure(expression: sp.Expr):
    """Строгая интервальная оболочка выражения при текущей `iv.prec`.

    Каждая операция расширяет интервал наружу, поэтому истинное значение
    гарантированно лежит внутри результата. Это не оценка и не порог: если
    оболочка не содержит нуля, знак **доказан**.
    """

    if expression.is_Integer:
        return iv.mpf(int(expression))
    if expression.is_Rational:
        return iv.mpf(int(expression.p)) / iv.mpf(int(expression.q))
    if expression.is_Add:
        total = iv.mpf(0)
        for term in expression.args:
            total = total + interval_enclosure(term)
        return total
    if expression.is_Mul:
        product = iv.mpf(1)
        for term in expression.args:
            product = product * interval_enclosure(term)
        return product
    if expression.is_Pow:
        base, exponent = expression.args
        enclosure = interval_enclosure(base)
        if exponent.is_Integer:
            return enclosure ** int(exponent)
        if exponent.is_Rational and exponent.q == 2:
            root = iv.sqrt(enclosure)
            return root if exponent.p == 1 else root ** int(exponent.p)
    raise IntervalEnclosureUnsupported(str(expression))


def _certified_interval_sign(expression: sp.Expr, precision: int = 80) -> int | None:
    """Знак, доказанный интервальной оболочкой, либо None.

    Возвращает результат только когда оболочка целиком лежит по одну сторону
    от нуля. Настоящий ноль и всё, что оболочка не разделяет, уходит в точный
    символьный путь без изменений — тождество доказать интервалом нельзя.

    Это тот же приём, которым пользуются промышленные геометрические ядра:
    дешёвый фильтр отвечает в подавляющем большинстве случаев, точная
    арифметика остаётся для спорных. Порога здесь нет — есть сертификат.
    """

    saved = iv.prec
    iv.prec = precision
    try:
        enclosure = interval_enclosure(expression)
    except (IntervalEnclosureUnsupported, ArithmeticError, ValueError, TypeError):
        return None
    finally:
        iv.prec = saved
    if enclosure.a > 0:
        return 1
    if enclosure.b < 0:
        return -1
    return None


def _shadow_same_value(site: str, left: sp.Expr, right: sp.Expr) -> None:
    """Теневая сверка «функция сохранила значение»: оба выражения читаются родной арифметикой."""

    try:
        same = not (_native_from_sympy(left) - _native_from_sympy(right)).terms
    except OutsideNativeField:
        _backend.count(site, "shadow_outside_field")
        return
    _backend.count(site, "shadow_checked")
    if not same:
        _backend.disagreement(site, f"{sp.srepr(left)} != {sp.srepr(right)}")


#: Образцы строк V2, которые НЕ читаются обратно в то же значение (дефект канона): пусты, пока канон верен. Прежняя форма `sympy`
#: у обычного `from_value` от канона V2 отличается по замыслу и сюда не попадает (счёт `text_legacy_form`).
TEXT_DIFFERENCES: list[tuple[str, str]] = []
#: То же, но только для ОДНОЧЛЕННЫХ величин.
SINGLE_TERM_TEXT_DIFFERENCES: list[tuple[str, str]] = []


def _shadow_text(expression: sp.Expr, legacy_text: str) -> None:
    """Сверка строки `ExactScalar`: значение строки обязано совпасть со значением выражения; форма — отдельным счётом.

    `legacy_text` — то, что вернул обычный `from_value` (форма `sympy`). Канон V2 она повторяет только у рациональных; у одночленных
    отличается по замыслу (`text_legacy_form`), у многочленных канона нет (`text_multi_term`). Строка V2 самой величины обязана
    читаться обратно в неё (`canon_round_trip`): иначе это расхождение значений.
    """

    site = "exact_scalar_text"
    try:
        native = _native_from_sympy(expression)
        legacy_value = _NATIVE_OF_TEXT(legacy_text)
    except OutsideNativeField:
        _backend.count(site, "shadow_outside_field")
        return
    _backend.count(site, "shadow_checked")
    if (native - legacy_value).terms:
        _backend.disagreement(site, f"value of {legacy_text}")
        return
    try:
        text = _canonical_text(native)
    except ExactScalarTextCanonUnsupported:
        _backend.count(site, "text_multi_term")
        return
    if (_NATIVE_OF_TEXT(text) - native).terms:
        _backend.disagreement(site, f"canon text {text} reads back as another value than {legacy_text}")
        if len(TEXT_DIFFERENCES) < 100:
            TEXT_DIFFERENCES.append((legacy_text, text))
        if len(SINGLE_TERM_TEXT_DIFFERENCES) < 50:
            SINGLE_TERM_TEXT_DIFFERENCES.append((legacy_text, text))
        return
    _backend.count(site, "text_equal" if text == legacy_text else "text_legacy_form")


def _native_sign_or_none(value: RadicalSumV1, site: str) -> int | None:
    try:
        return value.signum()
    except NativeSignUndecided:
        _backend.count(site, "sign_undecided")
        return None


def _exact_sign_symbolic(expression: sp.Expr) -> int:
    SYMBOLIC_FALLBACK_COUNTS["sign"] += 1
    # Сначала пробуем доказать знак дешёвой интервальной оболочкой; точный
    # символьный путь ниже остаётся для случаев, где оболочка накрывает ноль.
    certified = _certified_interval_sign(expression)
    if certified is not None:
        return certified
    SYMBOLIC_FALLBACK_COUNTS["exact_sign_symbolic"] += 1
    candidate = sp.factor(sp.cancel(expression))
    if candidate == 0 or candidate.is_zero is True:
        return 0
    if candidate.is_positive is True:
        return 1
    if candidate.is_negative is True:
        return -1
    equals_zero = candidate.equals(0)
    if equals_zero is True:
        return 0
    positive = sp.ask(sp.Q.positive(candidate))
    negative = sp.ask(sp.Q.negative(candidate))
    if positive is True:
        return 1
    if negative is True:
        return -1
    raise CertifiedPredicateUndecidable(f"cannot prove sign of {sp.srepr(candidate)}")


def _exact_sign_of_irrational(expression: sp.Expr) -> int:
    """Знак нерационального выражения под выбранным символьным бэкендом."""

    mode = _backend.backend_mode()
    if mode is SymbolicBackendV1.SYMPY:
        return _exact_sign_symbolic(expression)
    try:
        native = _native_from_sympy(expression)
    except OutsideNativeField:
        _backend.count("exact_sign", "outside_field")
        return _exact_sign_symbolic(expression)
    sign = _native_sign_or_none(native, "exact_sign")
    if mode is SymbolicBackendV1.NATIVE_EXACT:
        if sign is None:
            return _exact_sign_symbolic(expression)
        _backend.count("exact_sign", "native")
        return sign
    legacy = _exact_sign_symbolic(expression)
    if sign is not None:
        _backend.count("exact_sign", "shadow_checked")
        if sign != legacy:
            _backend.disagreement("exact_sign", f"{sp.srepr(expression)}: native {sign}, sympy {legacy}")
    return legacy


def exact_sign(value: ExactScalar | RadicalSumV1 | sp.Expr | Decimal | Fraction | int | float | str) -> int:
    if type(value) is RadicalSumV1:
        # Родная величина решается родной арифметикой в любом режиме; уступка sympy — по имени.
        sign = _native_sign_or_none(value, "exact_sign")
        if sign is not None:
            return sign
        return _exact_sign_symbolic(_native_to_sympy(value))
    expression = _expr(value)
    # Знак рационального числа решается сравнением числителя с нулём и не
    # требует ни факторизации, ни машины предположений SymPy. Это ~99.8%
    # вызовов в реальном прогоне evaluator'а.
    if expression.is_Rational:
        # Знак берётся из числителя напрямую. `expression.is_positive` даёт тот
        # же ответ, но запускает машину предположений SymPy: на ЕЩЁ НЕ
        # ВИДЕННОМ числе это 39 мкс против 0.03 мкс у `.p` — 400x. В поле
        # каждая точка пересечения уникальна, поэтому «ещё не виденное» — это
        # почти каждый вызов; в микробенчмарке на одном и том же значении
        # разницы не видно, потому что SymPy кеширует вывод на объекте.
        # Знаменатель Rational всегда положителен, знак живёт в числителе.
        return (expression.p > 0) - (expression.p < 0)
    return _exact_sign_of_irrational(expression)


def exact_equal(left: ExactScalar | sp.Expr, right: ExactScalar | sp.Expr) -> bool:
    return exact_sign(_expr(left) - _expr(right)) == 0


@lru_cache(maxsize=32768)
def exact_quadratic_value(expression: sp.Expr) -> SqrtSumV1:
    """Строго прочитать SymPy-выражение как конечную сумму квадратных корней.

    Это внутреннее представление предикатов, а не новый публичный контракт:
    снаружи `ExactScalar` по-прежнему сериализуется прежним canonical `srepr`.
    Неподдержанное алгебраическое поле не уходит в float или неограниченный
    `simplify`, а даёт именованный fail-closed исход evaluator'а.
    """

    if expression.is_Rational:
        return SqrtSumV1.rational(
            Fraction(int(expression.p), int(expression.q))
        )
    if expression.is_Add:
        result = SqrtSumV1.zero()
        for term in expression.args:
            result += exact_quadratic_value(term)
        return result
    if expression.is_Mul:
        result = SqrtSumV1.rational(1)
        for factor in expression.args:
            result *= exact_quadratic_value(factor)
        return result
    if expression.is_Pow:
        base, exponent = expression.args
        if exponent.is_Integer:
            power = int(exponent)
            result = SqrtSumV1.rational(1)
            factor = exact_quadratic_value(base)
            for _ in range(abs(power)):
                result *= factor
            return (
                result
                if power >= 0
                else SqrtSumV1.rational(1) / result
            )
        if (
            exponent.is_Rational
            and exponent.q == 2
            and base.is_Rational
            and exact_sign(base) >= 0
        ):
            power = int(exponent.p)
            root = SqrtSumV1.radical(
                1,
                Fraction(int(base.p), int(base.q)),
            )
            result = SqrtSumV1.rational(1)
            for _ in range(abs(power)):
                result *= root
            return (
                result
                if power >= 0
                else SqrtSumV1.rational(1) / result
            )
    raise ExactQuadraticFieldUnsupported(
        "REFERENCE_EXACT_QUADRATIC_FIELD_UNSUPPORTED: "
        + sp.srepr(expression)
    )


def exact_quadratic_expr(value: SqrtSumV1) -> sp.Expr:
    """Вернуть точное SymPy-представление без изменения публичного формата."""

    return sp.Add(
        *(
            sp.Rational(coefficient.numerator, coefficient.denominator)
            * (
                sp.Integer(1)
                if radicand == 1
                else sp.sqrt(sp.Integer(radicand))
            )
            for radicand, coefficient in value.terms
        )
    )


@dataclass(frozen=True, slots=True)
class ExactPlanarPoint:
    x: ExactScalar
    y: ExactScalar

    @classmethod
    def from_values(cls, x: object, y: object) -> ExactPlanarPoint:
        return cls(ExactScalar.from_value(x), ExactScalar.from_value(y))

    def natives(self) -> tuple[RadicalSumV1, RadicalSumV1]:
        return self.x.native(), self.y.native()

    def expressions(
        self,
        transaction_memo: dict[str, sp.Expr] | None = None,
    ) -> tuple[sp.Expr, sp.Expr]:
        return (
            self.x.as_expr(transaction_memo),
            self.y.as_expr(transaction_memo),
        )


@dataclass(frozen=True, slots=True)
class ExactPlanarVector:
    x: ExactScalar
    y: ExactScalar

    @classmethod
    def from_values(cls, x: object, y: object) -> ExactPlanarVector:
        return cls(ExactScalar.from_value(x), ExactScalar.from_value(y))

    def natives(self) -> tuple[RadicalSumV1, RadicalSumV1]:
        return self.x.native(), self.y.native()

    def expressions(
        self,
        transaction_memo: dict[str, sp.Expr] | None = None,
    ) -> tuple[sp.Expr, sp.Expr]:
        return (
            self.x.as_expr(transaction_memo),
            self.y.as_expr(transaction_memo),
        )


def point_add(point: ExactPlanarPoint, vector: ExactPlanarVector) -> ExactPlanarPoint:
    px, py = point.expressions()
    vx, vy = vector.expressions()
    return ExactPlanarPoint.from_values(px + vx, py + vy)


def point_sub(left: ExactPlanarPoint, right: ExactPlanarPoint) -> ExactPlanarVector:
    lx, ly = left.expressions()
    rx, ry = right.expressions()
    return ExactPlanarVector.from_values(lx - rx, ly - ry)


def vector_scale(vector: ExactPlanarVector, scalar: object) -> ExactPlanarVector:
    vx, vy = vector.expressions()
    factor = _expr(scalar)
    return ExactPlanarVector.from_values(vx * factor, vy * factor)


def dot(left: ExactPlanarVector, right: ExactPlanarVector) -> sp.Expr:
    lx, ly = left.expressions()
    rx, ry = right.expressions()
    return exact_normalize(lx * rx + ly * ry)


def cross(left: ExactPlanarVector, right: ExactPlanarVector) -> sp.Expr:
    lx, ly = left.expressions()
    rx, ry = right.expressions()
    return exact_normalize(lx * ry - ly * rx)


def squared_length(vector: ExactPlanarVector) -> sp.Expr:
    return dot(vector, vector)


def unit(vector: ExactPlanarVector) -> ExactPlanarVector:
    length_squared = squared_length(vector)
    if exact_sign(length_squared) <= 0:
        raise ValueError("zero planar vector has no unit direction")
    return vector_scale(vector, 1 / sp.sqrt(length_squared))


def left_normal(vector: ExactPlanarVector) -> ExactPlanarVector:
    x, y = vector.expressions()
    return ExactPlanarVector.from_values(-y, x)


def right_normal(vector: ExactPlanarVector) -> ExactPlanarVector:
    x, y = vector.expressions()
    return ExactPlanarVector.from_values(y, -x)


class ConstructionKind(str, Enum):
    SOURCE_VERTEX = "SOURCE_VERTEX"
    SUPPORT_SUPPORT_INTERSECTION = "SUPPORT_SUPPORT_INTERSECTION"
    SUPPORT_BOUNDARY_INTERSECTION = "SUPPORT_BOUNDARY_INTERSECTION"
    BOUNDARY_BOUNDARY_INTERSECTION = "BOUNDARY_BOUNDARY_INTERSECTION"
    EVENT_ANCHOR = "EVENT_ANCHOR"


@dataclass(frozen=True, slots=True)
class ConstructionCertificate:
    kind: ConstructionKind
    source_vertex_ids: frozenset[str] = frozenset()
    support_ids: frozenset[str] = frozenset()
    boundary_constraint_ids: frozenset[str] = frozenset()
    physical_edge_ids: frozenset[str] = frozenset()
    event_key: str | None = None
    generator_segment_ids: frozenset[str] = frozenset()


@dataclass(frozen=True, slots=True)
class OrientedSupportLine:
    support_id: str
    normal: ExactPlanarVector
    constant: ExactScalar
    normal_speed: ExactScalar
    construction: ConstructionCertificate

    def at_alpha(self, alpha: object) -> OrientedSupportLine:
        return OrientedSupportLine(
            support_id=self.support_id,
            normal=self.normal,
            constant=ExactScalar.from_value(
                self.constant.as_expr() + self.normal_speed.as_expr() * _expr(alpha)
            ),
            normal_speed=self.normal_speed,
            construction=self.construction,
        )


@dataclass(frozen=True, slots=True)
class BoundedSupportSegment:
    segment_id: str
    start: ExactPlanarPoint
    end: ExactPlanarPoint
    support_ids: frozenset[str]
    boundary_constraint_ids: frozenset[str]
    provenance: object
    start_constructions: frozenset[ConstructionCertificate]
    end_constructions: frozenset[ConstructionCertificate]

    def reversed(self) -> BoundedSupportSegment:
        return BoundedSupportSegment(
            segment_id=self.segment_id,
            start=self.end,
            end=self.start,
            support_ids=self.support_ids,
            boundary_constraint_ids=self.boundary_constraint_ids,
            provenance=self.provenance,
            start_constructions=self.end_constructions,
            end_constructions=self.start_constructions,
        )


@dataclass(frozen=True, slots=True)
class PlanarLoop:
    loop_id: str
    segments: tuple[BoundedSupportSegment, ...]

    @property
    def points(self) -> tuple[ExactPlanarPoint, ...]:
        return tuple(segment.start for segment in self.segments)


@dataclass(frozen=True, slots=True)
class PlanarRegion:
    region_id: str
    outer: PlanarLoop
    holes: tuple[PlanarLoop, ...] = ()
    contributor_instance_ids: frozenset[str] = frozenset()
    contributor_spec_ids: frozenset[str] = frozenset()


def line_through_point(
    support_id: str,
    point: ExactPlanarPoint,
    normal: ExactPlanarVector,
    construction: ConstructionCertificate,
    *,
    normal_speed: object = 1,
) -> OrientedSupportLine:
    px, py = point.expressions()
    nx, ny = normal.expressions()
    return OrientedSupportLine(
        support_id=support_id,
        normal=normal,
        constant=ExactScalar.from_value(nx * px + ny * py),
        normal_speed=ExactScalar.from_value(normal_speed),
        construction=construction,
    )


def support_intersection(
    left: OrientedSupportLine, right: OrientedSupportLine
) -> ExactPlanarPoint:
    a, b = left.normal.expressions()
    c, d = right.normal.expressions()
    e = left.constant.as_expr()
    f = right.constant.as_expr()
    determinant = exact_normalize(a * d - b * c)
    if exact_sign(determinant) == 0:
        raise ValueError("parallel supports have no unique intersection")
    return ExactPlanarPoint.from_values(
        (e * d - b * f) / determinant,
        (a * f - e * c) / determinant,
    )


def point_key(point: ExactPlanarPoint) -> tuple[str, str]:
    return point.x.expression, point.y.expression


def points_equal(left: ExactPlanarPoint, right: ExactPlanarPoint) -> bool:
    lx, ly = left.expressions()
    rx, ry = right.expressions()
    return exact_sign(lx - rx) == 0 and exact_sign(ly - ry) == 0


def polygon_signed_area(points: Iterable[ExactPlanarPoint]) -> sp.Expr:
    vertices = tuple(points)
    if len(vertices) < 3:
        return sp.Integer(0)
    twice_area = sp.Integer(0)
    for start, end in zip(vertices, vertices[1:] + vertices[:1]):
        sx, sy = start.expressions()
        ex, ey = end.expressions()
        twice_area += sx * ey - sy * ex
    return exact_normalize(twice_area / 2)


def _half(vector: ExactPlanarVector) -> int:
    x, y = vector.expressions()
    sy = exact_sign(y)
    sx = exact_sign(x)
    return 0 if sy > 0 or (sy == 0 and sx >= 0) else 1


def compare_directions(left: ExactPlanarVector, right: ExactPlanarVector) -> int:
    left_half = _half(left)
    right_half = _half(right)
    if left_half != right_half:
        return -1 if left_half < right_half else 1
    turn = exact_sign(cross(left, right))
    if turn:
        return -1 if turn > 0 else 1
    return 0


def sort_points_around(
    center: ExactPlanarPoint, points: Iterable[ExactPlanarPoint]
) -> tuple[ExactPlanarPoint, ...]:
    return tuple(
        sorted_as_cpython311(
            points,
            lambda left, right: compare_directions(
                point_sub(left, center), point_sub(right, center)
            ),
        )
    )
