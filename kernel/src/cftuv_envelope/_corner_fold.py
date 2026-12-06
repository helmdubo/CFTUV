"""Мера излома окрестности вершины угла: факт закона «МИТРА НА ИЗЛОМЕ» (`CORNER_MITER_ON_FOLD_V1`).

Чистый лист без `reference` (как `_corner_treatment`): мерой пользуются и компиляция, и проверяющий плана.

ЗАЧЕМ. Закон JOIN (`CORNER_JOIN_SAME_PCHAIN_V1`) решает тождество цепи и ведёт полосу через излом ОДНОЙ цепи. Угол между
РАЗНЫМИ цепями (либо излом, который JOIN не берёт) остаётся веером под счётом плотности. На ПЛОСКОМ патче веер
правильный (он даёт полосе обойти вогнутую вершину), но на СКЛАДКЕ патча (стена, которая гнётся у угла: кривые
`sagging_wall`, `rounded_wall`) веер лежит на разных плоскостях источника, и его края режут грани поверх складки.
Владелец (2026-10-05) хочет в такой вершине митру со швом на биссектрисе, а не веер: `k = 0`, потока нет, шов на
биссектрисе — то же состояние, что у снятого JOIN (`JOIN_WITHDRAWN_AT_STATION_CONFLICT`).

МЕРА. `sin^2` двугранного угла между двумя треугольниками источника кольца-1 вершины УГЛА ВНУТРИ патча-владельца
угла, максимум по всем парам: `|n1 x n2|^2 / (|n1|^2 |n2|^2)`. Нормаль треугольника — векторное произведение двух
его рёбер в ТОЧНЫХ рациональных позициях снапшота (`Fraction(float)` точна); ни одного числа с плавающей точкой,
ни корня, ни тригонометрии: мера рациональна. На точной плоскости `n1 x n2 = 0` ТОЖДЕСТВЕННО, и мера нуль. Бюджет
`CORNER_FOLD_SIN2_BUDGET` — запись реестра допусков (AUTHORING_INTENT, меняет топологию: складка свыше бюджета
берёт митру вместо веера).

ЧЕГО МЕРА НЕ ЗНАЕТ, И ЭТО НАЗВАНО. Нет позиций (координатно-свободные фикстуры), нет ни одного невырожденного
треугольника кольца в патче владельца — меры нет (`None`), и закон инертен: угол решается прежним законом, ответ тот
же. Вырожденный (нулевой нормали) треугольник нормали не имеет и в пары не идёт. Кольцо с одним невырожденным
треугольником даёт нуль: складки там нет, пар нет.
"""

from __future__ import annotations

from contextlib import contextmanager
from contextvars import ContextVar
from fractions import Fraction
from math import gcd, lcm

from .numeric import LocalPoint3V1

#: БЮДЖЕТ ИЗЛОМА ОКРЕСТНОСТИ: `sin^2` двугранного угла кольца-1 вершины угла, выше которого угол берёт митру со швом
#: вместо веера. Это `sin^2(1 градус) = 3.0459e-4`, округлённый ВНИЗ до рационального `3/10000` (0.992 градуса): шум
#: представления (1e-30 и меньше) и плавная кривизна кольца (десятые доли градуса) под бюджетом, настоящий излом
#: (на здании `building` вершина 46 патча 89: 2.045 градуса) над ним. Запись реестра допусков.
CORNER_FOLD_SIN2_BUDGET = Fraction(3, 10000)


def _cross(left, right):
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def _norm_squared(vector):
    return vector[0] * vector[0] + vector[1] * vector[1] + vector[2] * vector[2]


def triangle_normal(corners):
    """Нормаль (не единичная) треугольника по трём точным углам: `(b - a) x (c - a)`."""

    first = tuple(b - a for a, b in zip(corners[0], corners[1]))
    second = tuple(b - a for a, b in zip(corners[0], corners[2]))
    return _cross(first, second)


def _ratio(value) -> tuple:
    """Точная пара `(числитель, знаменатель)` координаты: та же дробь, что `Fraction(value)`."""

    return value.as_integer_ratio() if type(value) is float else Fraction(value).as_integer_ratio()


def _scaled_integer_normal(ratios) -> tuple:
    """Нормаль `triangle_normal` трёх углов из девяти пар `_ratio`, умноженная на положительное число: целый вектор, сокращённый на НОД."""

    scale = lcm(*(denominator for _numerator, denominator in ratios))
    a0, a1, a2, b0, b1, b2, c0, c1, c2 = (numerator * (scale // denominator) for numerator, denominator in ratios)
    normal = _cross((b0 - a0, b1 - a1, b2 - a2), (c0 - a0, c1 - a1, c2 - a2))
    common = gcd(*normal)
    return normal if common <= 1 else tuple(component // common for component in normal)


def _integer_vectors(normals) -> bool:
    """`normals` — список или кортеж списков либо кортежей, каждая компонента которых — ровно `int` (не `bool`, не подкласс)."""

    return type(normals) in (list, tuple) and all(
        type(item) in (list, tuple) and all(type(component) is int for component in item) for item in normals
    )


def max_fold_sin2(normals) -> Fraction:
    """Максимум `sin^2` угла между парами ненулевых нормалей `normals` (точно); нуль, если пар нет.

    CORNER_FOLD_INTEGER_PAIRS_V1: на нормалях из ровно `int` (`_integer_vectors`: так их отдаёт `CornerFoldFacts._normal`) пары сравниваются
    перекрёстным умножением `n1 * d2 > n2 * d1`, а дробь собирается один раз, из победившей пары: то же значение, что максимум дробей по
    парам. Любой другой вход — `float`, `Fraction`, `bool`, `Decimal`, строка, итератор, набор с нулевой нормалью — считает прежний счёт
    (`_max_fold_sin2_fractions`) в собственной арифметике входа: ответ и исключение те же, что до PREPARE-5 (ревью PREPARE-5, H2).
    """

    if not _integer_vectors(normals):
        return _max_fold_sin2_fractions(normals)
    squared = [_norm_squared(item) for item in normals]
    if len(normals) > 1 and not all(squared):
        return _max_fold_sin2_fractions(normals)
    best_numerator, best_denominator = 0, 1
    for first in range(len(normals)):
        for second in range(first + 1, len(normals)):
            numerator = _norm_squared(_cross(normals[first], normals[second]))
            denominator = squared[first] * squared[second]
            if numerator * best_denominator > best_numerator * denominator:
                best_numerator, best_denominator = numerator, denominator
    return Fraction(best_numerator, best_denominator)


def _max_fold_sin2_fractions(normals) -> Fraction:
    """Прежний счёт `max_fold_sin2` на дробях пары за парой."""

    worst = Fraction(0)
    squared = [_norm_squared(item) for item in normals]
    for first in range(len(normals)):
        for second in range(first + 1, len(normals)):
            value = Fraction(_norm_squared(_cross(normals[first], normals[second]))) / (
                Fraction(squared[first]) * Fraction(squared[second])
            )
            if value > worst:
                worst = value
    return worst


#: Общая память мер одной транзакции (`shared_per_transaction`): `{"facts": (снапшот, (поверхность, позиции, кольца, нормали, меры))}` внутри
#: области, `None` вне её. Переменная контекста, а не глобальная запись: память живёт ровно столько, сколько область, в своём потоке.
_SHARED: ContextVar = ContextVar("cftuv_corner_fold_shared", default=None)


@contextmanager
def shared_per_transaction():
    """CORNER_FOLD_SHARED_PER_SNAPSHOT_V1: двери, открытые внутри (компиляция, сверка записей, проверяющий плана), делят меры одного
    снапшота; на выходе память уходит вместе с областью (ревью PREPARE-5, H3: последний снапшот больше не живёт до конца процесса).
    Вложенная область — та же память внешней."""

    if _SHARED.get() is not None:
        yield
        return
    token = _SHARED.set({})
    try:
        yield
    finally:
        _SHARED.reset(token)


class CornerFoldFacts:
    """Меры излома окрестностей вершин снапшота: кольцо-1 строится один раз и лениво, нормали считаются по запросу.

    Один экземпляр на снапшот и на дверь (компиляция, сверка записей, проверяющий плана): состояния, видимого
    снаружи, нет, ответ зависит только от снапшота; внутри `shared_per_transaction` двери одного снапшота делят память мер.
    """

    def __init__(self, snapshot) -> None:
        # CORNER_FOLD_SHARED_PER_SNAPSHOT_V1: компиляция и сверка записей одной подготовки (`prepare_conveyor` открывает область) открывают по
        # двери на ОДИН снапшот; меры — чистая функция неизменяемого снапшота, поэтому двери последнего снапшота области делят кольца, нормали
        # и меры (запись держит сам снапшот: адрес не достанется другому объекту). Ответ тот же, счёт один. Вне области — свой счёт двери.
        shared = _SHARED.get()
        entry = None if shared is None else shared.get("facts")
        if entry is not None and entry[0] is snapshot:
            self._surface, self._positions, self._memory, self._normals, self._measures = entry[1]
            return
        self._surface = snapshot.surface_ir
        self._positions = {item.vertex_id: item.position for item in snapshot.source_vertices}
        self._memory = {}
        self._normals = {}
        self._measures = {}
        if shared is not None:
            shared["facts"] = (snapshot, (self._surface, self._positions, self._memory, self._normals, self._measures))

    def _ring(self, vertex_id, patch_id) -> list:
        rings = self._memory.get("rings")
        if rings is None:
            patch_of_face = {item.face_id: item.patch_id for item in self._surface.source_faces}
            rings = {}
            for triangle in self._surface.surface_triangles:
                patch = patch_of_face.get(triangle.source_face_id)
                if patch is None:
                    continue
                for vertex in triangle.vertex_ids:
                    rings.setdefault((vertex, patch), []).append(triangle)
            self._memory["rings"] = rings
        return rings.get((vertex_id, patch_id), [])

    def _normal(self, triangle):
        """Точная нормаль треугольника целым вектором; `None` — позиции недоступны; нулевая — вырожденный.

        CORNER_FOLD_INTEGER_PAIRS_V1: координаты треугольника приводятся к общему знаменателю (у `float` он степень двойки), и нормаль
        считается на целых, сокращённая на НОД компонент: положительное кратное `triangle_normal` точных дробей углов. Мера излома от
        положительного множителя нормали не меняется, нуль остаётся нулём — ответ тот же.
        """

        if triangle.triangle_id in self._normals:
            return self._normals[triangle.triangle_id]
        ratios = []
        for vertex in triangle.vertex_ids:
            position = self._positions.get(vertex)
            if not isinstance(position, LocalPoint3V1):
                ratios = None
                break
            ratios.extend(_ratio(value) for value in (position.x, position.y, position.z))
        normal = None if ratios is None else _scaled_integer_normal(ratios)
        self._normals[triangle.triangle_id] = normal
        return normal

    def sin2_at(self, vertex_id, patch_id) -> Fraction | None:
        """Мера излома вершины в патче; `None` — меры нет (позиций нет либо кольцо в патче пусто)."""

        key = (vertex_id, patch_id)
        if key in self._measures:
            return self._measures[key]
        measure = self._measure(vertex_id, patch_id)
        self._measures[key] = measure
        return measure

    def _measure(self, vertex_id, patch_id) -> Fraction | None:
        ring = self._ring(vertex_id, patch_id)
        if not ring:
            return None
        normals = []
        for triangle in ring:
            normal = self._normal(triangle)
            if normal is None:
                return None
            if any(component != 0 for component in normal):
                normals.append(normal)
        if not normals:
            return None
        return max_fold_sin2(normals)
