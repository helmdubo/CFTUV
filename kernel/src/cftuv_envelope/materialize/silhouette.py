"""Закон `SILHOUETTE_TOPOLOGY_V1` (срез S1): рёбра и вершины декали остаются, только если они рисуют силуэт.

ЗАПРОС ВЛАДЕЛЬЦА: «я хочу сетку, где рёбра и вершины декали создают какой-то силуэт, а всё что не влияет на силуэт геометрии,
должны либо раствориться, либо не появиться». Закон `PLANAR_POLYGONS_V1` оставляет многоугольник целым, пока контур прост, а UV
аффинна, но куски резки и перекладины потока всё равно остаются отдельными гранями: ребро между двумя гранями одного региона в
одной плоскости и с одной аффинной UV ничего не рисует, а вершина на прямой между двумя рёбрами — тем более.

ГДЕ ЭТО ДЕЛАЕТСЯ. Пост-проход материализатора, ПОСЛЕ резки (`clip`), закона топологии и положения вершин `src:` и ДО цепей и
дайджестов (`assemble_batch`): цепи, станции, происхождение и дайджест строятся уже по растворённой сетке, поэтому батч и меш
хоста тождественны (хост ничего не чинит, ширина декали переписывает меш тем же путём). Позиции судятся ДО смещения хоста.
Закон — отдельный член `DecalTopologyLawV1` (надмножество `PLANAR_POLYGONS_V1`): прежние три закона побитово те же.

ЗАКОН.

1. РЁБРА. Остаются: контур (ребро одной грани), шов и граница между регионами. Растворяется внутреннее ребро одного региона,
   когда (а) объединение двух граней — простой контур (грани делят ровно это ребро и больше ни одной вершины; сетка домена без
   T-стыков, поэтому объединение двух простых граней по одному ребру проста), (б) UV в объединении аффинна по положению на
   карте В ПРЕДЕЛАХ ДОПУСКА `silhouette_uv_slide` = ε: ОДНА аффинная карта `A` (наименьшие квадраты по вершинам объединения; любая карта
   годится) приближает UV каждой вершины не хуже ε, и тогда триангуляция показа и прежняя кусочная UV граней отстоят от `A` внутри не
   больше ε, то есть друг от друга не больше 2ε (остаток записан, `uv_fit_residual`); при ε = 0 карта не подбирается, и правило прежнее:
   UV ТОЧНО аффинна (`uv_is_affine_in_chart`; билинейные объединения не сливаются), (в) каждая вершина меньшей грани отстоит от плоскости
   большей не дальше `CLIP_DIAGONAL_CHORD_BUDGET` (5 мм, запись реестра `CLIP_DIAGONAL_CHORD_DEPTH_V1`) и все вершины объединения —
   не дальше от плоскости объединения (грань не дрейфует: плоскость пересчитывается по каждому слиянию). Порядок жадный
   и детерминированный: самое плоское первым (двугранный угол по возрастанию, затем ключи вершин). Порога по углу нет: суд —
   глубина хорды. Невыпуклый плоский многоугольник с аффинной UV законен (`PLANAR_AFFINE_UV_POLYGON_V1`: любая триангуляция
   показа даёт ту же поверхность и ту же UV).
2. ВЕРШИНЫ. Вершина двух рёбер (степень 2), не лежащая на цепи источника или стены (`boundary:SOURCE`, `boundary:WALL`) и не
   имеющая двойника-копии (разрез кольца), растворяется, когда ВСЕ растворённые между её соседями вершины отстоят от
   выпрямленного ребра не дальше глубины хорды, а UV, которую даёт интерполяция вдоль выпрямленного ребра, отличается от
   прежней не больше `DecalRequestV1.silhouette_uv_slide` (запись реестра `SILHOUETTE_UV_SLIDE_V1`, политика запроса, доля alpha). Грани после
   растворения — простые контуры (точно), а в треугольнике выпрямления нет ни одной чужой вершины, поэтому грани не наезжают.
   Вершины цепей источника и стены этот проход решает ТОЛЬКО по плану станций цепей (`CHAIN_STATION_PLAN_V1`, пункт ниже): они общие с
   соседними доменами по `location:src:`, и решение «по сетке домена» открыло бы шов (`ADAPTER_SEAM_T_JUNCTIONS`: у соседа вершина
   осталась бы). Остальные вершины цепей остаются всегда; вершины `clip:` внутри домена свободны.

ЧТО ПИШЕТСЯ. Любой отказ растворить назван счётчиком (`KEPT_*`), а наибольшие глубина хорды и сдвиг UV, на которые закон пошёл,
записаны (нанометры и тысячные alpha; остаток UV слияний в пределах допуска — `MAX_UV_RESIDUAL_MILLI_ALPHA`). Нулевые числа в счётчики не пишутся: домен, где ничего не растворилось, не получает
новых строк. Исчерпание бюджета точной работы внутри прохода не отказывает домен: проход берёт свой отрезок бюджета, и если он
кончился, сетка остаётся ровно той, что была, под названным счётчиком `SKIPPED_WORK_BUDGET`.

ПРЕДЕЛ ЗАКОНА, ИЗМЕРЕННЫЙ. Точная аффинность UV объединения (ε = 0) отсекает почти все слияния на кривых доменах: ребро между
гранями одного региона с НЕПРЕРЫВНОЙ, но изломанной UV (смена пробега, перекладина JOIN, билинейная грань) в плоскости лежит, но
слияние отдало бы выбор UV триангуляции показа Blender'а. `sagging_wall` alpha 0.987: из 91 пары-кандидата патча 1 аффинны 13. Эти
рёбра остаются (`KEPT_NOT_AFFINE`), каждое посчитано; чем больше ε, тем больше слияний (`EDGES_WITHIN_UV_TOLERANCE`).

ПЛАН СТАНЦИЙ ЦЕПЕЙ (срез S2). Какие вершины цепи источника и стены декаль не несёт, решено при компиляции (`_chain_station`, по сырому
снапшоту и один раз на цепь: оба домена общей цепи читают одну запись), а не по сетке домена после построения (прежний общий проход
`SILHOUETTE_SOURCE_DOTS_V1` над готовыми батчами всех доменов прогона удалён). Вершина `FREE` плана, внутренняя для цепи границы
(оба граничных полуребра — SOURCE либо оба WALL; конец цепи границы декали — её угол, плана там нет), растворяется как точка на прямой, но
по правилам плана, а не закона вершин: допуск ХОРДЫ остаётся (проверка по всей растворённой цепочке между несомыми вершинами, как у прежнего
прохода), допуск UV НЕ действует (UV — не решение плана; сдвиг записан, `STATION_PLAN_MAX_UV_SLIDE_MILLI_ALPHA`), простота граней остаётся.
Вершина-копия разреза кольца, вершина с прикреплённым ребром (степень не два, больше одной грани), хорда за допуском и непростая грань
названы счётчиком (`STATION_PLAN_KEPT_*`): молчаливого выживания нет, а проверка пересчитывает число выживших `FREE` по итоговой сетке и равна
сумме этих счётчиков (`STATION_PLAN_VIOLATED`).

ЦЕПИ ПО ИТОГОВЫМ ГРАНЯМ (срез S1c). Контур слитой грани описывает грань ДО растворения: вершина, в которой сходятся контуры
нескольких слитых граней одного региона (после растворения рёбер между ними она стала вершиной двух рёбер), в контурах остаётся
узлом, хотя в сетке она вершина двух рёбер, и срез S1 её оставлял (`KEPT_JUNCTION`, 5/4/3/11/19 вершин на поле). Цепи теперь
строятся по кольцам ИТОГОВЫХ граней (`assemble.chains_of_faces`), поэтому такая вершина — обычная вершина степени два и
растворяется под теми же условиями, что любая: хорда и сдвиг UV, простота граней. Растворённая вершина уходит и из контуров (их
читает только происхождение вершин), и из `vertex_cycles`, и из позиций и фактов станций.

ШОВ ТАМ, ГДЕ UV РВЁТСЯ (срез SEAM). Хост метит швом ровно интерфейсные цепи батча, а интерфейс — общее ребро граней двух регионов:
между двумя секторами одного веера (разные огибающие, один кадр веера) у ребра ОДНИ факты `(s, r)` на обоих концах, UV с обеих
сторон та же, а шов ставился (на `building` 8 рёбер: острова UV рвались ни за чем). Под законом силуэта общее ребро регионов с
ТОЧНО равными фактами на концах не интерфейс (`chains_of_faces`); число таких рёбер записано
(`MATERIALIZE_SILHOUETTE_CONTINUOUS_INTERFACE_EDGES`, нулевое не пишется) и пересчитано проверкой независимым обходом граней.

ПРОВЕРКА. `verify_silhouette` пересчитывает независимо от прохода: ни одна растворённая вершина не лежала на цепи источника или
стены (по `chains_of` исходной сетки), у уцелевших вершин факты `(s, r)` те же точно, глубина хорды и сдвиг UV каждой растворённой
вершины относительно ребра, которое её заменило в итоговой сетке (в каждом регионе граней ребра), не больше записанных
максимумов, а те — не больше допусков (остаток каждого слияния в пределах допуска пересчитан тем же подбором карты), растворённые вершины покрыты рёбрами итога ровно по разу, грани образуют многообразие
(полурёбра попарно разные, граница сократилась ровно растворёнными вершинами), граница итоговых граней равна рёбрам граничных
цепей, а интерфейсные цепи — рёбра между регионами с разрывной UV (рёбра с непрерывной UV посчитаны заново и равны записанному
числу). Любое расхождение — отказ `BATCH_DID_NOT_VALIDATE` с именем `SILHOUETTE:*`.
"""

from __future__ import annotations

import dataclasses
import math
from collections import Counter, defaultdict
from dataclasses import dataclass
from fractions import Fraction

from .._cpython311 import left_fold_sum
from ..exact_sqrt_sum import ExactCanonicalizationWorkBudgetExhausted, exact_work_budget
from ..float_filter import affine_map_violated, centre_and_bound
from ..validation_issues import ValidationCode
from ..wavefront.faces import orientation, segments_cross
from .admit import MaterializationOutcome
from .assemble import CONTINUOUS_INTERFACE_EDGES, chains_of, chains_of_faces, edge_kind
from .audit import location_key
from .clip_cells import CLIP_DIAGONAL_CHORD_BUDGET
from .frames import MaterializationRefusal
from .tessellate import affine_frame, uv_vertex_on_affine_map
from .uv_law import uv_direct_strip_v1

LAW = "SILHOUETTE_TOPOLOGY_V1"

#: Имена чисел закона (они же ключи счётчиков материализатора). Нулевые числа в счётчики не пишутся.
EDGES_DISSOLVED = "MATERIALIZE_SILHOUETTE_EDGES_DISSOLVED"
VERTICES_DISSOLVED = "MATERIALIZE_SILHOUETTE_VERTICES_DISSOLVED"
KEPT_UV = "MATERIALIZE_SILHOUETTE_KEPT_UV"
KEPT_CHORD = "MATERIALIZE_SILHOUETTE_KEPT_CHORD"
KEPT_NOT_AFFINE = "MATERIALIZE_SILHOUETTE_KEPT_NOT_AFFINE"
KEPT_NOT_SIMPLE = "MATERIALIZE_SILHOUETTE_KEPT_NOT_SIMPLE"
EDGES_WITHIN_UV_TOLERANCE = "MATERIALIZE_SILHOUETTE_EDGES_WITHIN_UV_TOLERANCE"
MAX_UV_RESIDUAL_MILLI_ALPHA = "MATERIALIZE_SILHOUETTE_MAX_UV_RESIDUAL_MILLI_ALPHA"
MAX_UV_SLIDE_MILLI_ALPHA = "MATERIALIZE_SILHOUETTE_MAX_UV_SLIDE_MILLI_ALPHA"
MAX_CHORD_NM = "MATERIALIZE_SILHOUETTE_MAX_CHORD_NM"
SKIPPED_WORK_BUDGET = "MATERIALIZE_SILHOUETTE_SKIPPED_WORK_BUDGET"
SKIPPED_NOT_MANIFOLD = "MATERIALIZE_SILHOUETTE_SKIPPED_NOT_MANIFOLD"
#: Числа плана станций цепей: растворённые `FREE`-вершины, выжившие под именем, наибольший сдвиг UV растворённых (допуска UV у плана нет).
PLAN_DISSOLVED = "MATERIALIZE_STATION_PLAN_DISSOLVED"
PLAN_KEPT_TWINNED = "MATERIALIZE_STATION_PLAN_KEPT_TWINNED"
PLAN_KEPT_ATTACHED = "MATERIALIZE_STATION_PLAN_KEPT_ATTACHED"
PLAN_KEPT_CHORD = "MATERIALIZE_STATION_PLAN_KEPT_CHORD"
PLAN_KEPT_NOT_SIMPLE = "MATERIALIZE_STATION_PLAN_KEPT_NOT_SIMPLE"
PLAN_KEPT_NO_UV_FACTS = "MATERIALIZE_STATION_PLAN_KEPT_NO_UV_FACTS"
PLAN_MAX_UV_SLIDE_MILLI_ALPHA = "MATERIALIZE_STATION_PLAN_MAX_UV_SLIDE_MILLI_ALPHA"
PLAN_KEPT_NAMES = (PLAN_KEPT_TWINNED, PLAN_KEPT_ATTACHED, PLAN_KEPT_CHORD, PLAN_KEPT_NOT_SIMPLE, PLAN_KEPT_NO_UV_FACTS)
STATION_PLAN_VIOLATED = ValidationCode.STATION_PLAN_VIOLATED.value
COUNTER_NAMES = (
    EDGES_DISSOLVED,
    VERTICES_DISSOLVED,
    KEPT_UV,
    KEPT_CHORD,
    KEPT_NOT_AFFINE,
    KEPT_NOT_SIMPLE,
    EDGES_WITHIN_UV_TOLERANCE,
    MAX_UV_RESIDUAL_MILLI_ALPHA,
    MAX_UV_SLIDE_MILLI_ALPHA,
    MAX_CHORD_NM,
    SKIPPED_WORK_BUDGET,
    SKIPPED_NOT_MANIFOLD,
    PLAN_DISSOLVED,
    *PLAN_KEPT_NAMES,
    PLAN_MAX_UV_SLIDE_MILLI_ALPHA,
    CONTINUOUS_INTERFACE_EDGES,
)

NANOMETRES_PER_METRE = 10**9
MILLI_ALPHA_PER_ALPHA = 1000
#: Глубина хорды закона — та же запись реестра, что у диагонали резки: одно число, одно место.
CHORD_BUDGET = CLIP_DIAGONAL_CHORD_BUDGET
UNIFORM_SAMPLED = "UV_UNIFORM_DIRECT_FOOTPRINT_SAMPLED_V1"
UNIFORM_NONAFFINE = "UV_UNIFORM_DIRECT_FOOTPRINT_NONAFFINE_FACES"
UNIFORM_RESIDUAL = "UV_UNIFORM_DIRECT_FOOTPRINT_MAX_RESIDUAL_MILLI_ALPHA"
UNIFORM_EXCEEDS = "UV_UNIFORM_DIRECT_FOOTPRINT_EXCEEDS_PHYSICAL_UV_SLIDE"
UNIFORM_UNRESOLVED = "UV_UNIFORM_DIRECT_FOOTPRINT_FIT_UNRESOLVED"
UNIFORM_SKIPPED = "UV_UNIFORM_DIRECT_FOOTPRINT_SAMPLING_SKIPPED_WORK_BUDGET"


@dataclass(frozen=True, slots=True)
class SilhouetteInputV1:
    """Сетка домена перед проходом: всё, что закон читает (ничего не меняет)."""

    polygons: list
    cycles: list
    vertex_cycles: object
    positions: dict
    points: dict
    facts: dict
    frame_faces: list
    layout: object
    lattice_alpha: Fraction
    uv_slide: Fraction
    #: Кольца граней обходятся против контуров (CW-карта, `tessellate_faces(reverse=...)`): цепи идут в направлении контуров.
    reverse: bool = False
    #: Ключи вершин `src:<id>`, которые план станций цепей (`CHAIN_STATION_PLAN_V1`) назвал `FREE` (декаль их не несёт); пусто — плана нет.
    free: frozenset = frozenset()
    #: Отдельные UV-числители нового закона; физические `(s,r)` остаются в `facts`.
    uv_numerators: dict | None = None
    #: Только выборка UV на УЖЕ зафиксированном физическом силуэте DIRECT: геометрия не меняется.
    freeze_geometry: bool = False
    #: Допуск глубины хорды запроса (`clip_cells.chord_budget`, CHORD_BUDGET_FROM_OFFSET_V1); `None` — опорный `CHORD_BUDGET` (читается живым).
    chord_budget: Fraction | None = None


def chord_of(source) -> Fraction:
    """Допуск глубины хорды прохода: у входа с допуском запроса — его, иначе опорный `CHORD_BUDGET` (читается живым)."""

    found = getattr(source, "chord_budget", None)
    return CHORD_BUDGET if found is None else found


@dataclass(frozen=True, slots=True)
class SilhouetteV1:
    """Итог прохода: сетка после растворения и числа закона."""

    polygons: list
    cycles: list
    vertex_cycles: object
    positions: dict
    facts: dict
    #: `{(номер слитой грани, многоугольник): (номера остальных слитых граней)}`: объединённая грань наследует происхождение всех.
    merged_frames: dict
    dissolved: frozenset
    counters: tuple
    note: str
    #: Сетка изменилась (растворено хоть одно ребро или вершина).
    changed: bool = False
    #: Рёбра, заменившие цепочки растворённых вершин: `((сосед до, сосед после, (растворённые вершины)), ...)`.
    runs: tuple = ()
    #: Слияния рёбер в пределах допуска UV (не точно аффинные): `((регион, кольцо объединения), ...)` — проверка пересчитывает их остаток.
    fits: tuple = ()
    #: Цепи батча по КОЛЬЦАМ итоговых граней (`assemble.chains_of_faces`), а не по контурам граней до растворения; `None` —
    #: сетка не многообразна, цепей по кольцам нет, их строят контуры (`assemble.chains_of`).
    boundary_chains: frozenset | None = None
    interface_chains: frozenset | None = None


class _Facts:
    """Факты `(s, r)` одного региона как отображение `ключ -> (s, r)` для точных тождеств аффинности."""

    __slots__ = ("facts", "region")

    def __init__(self, facts, region) -> None:
        self.facts = facts
        self.region = region

    def __getitem__(self, key):
        return self.facts[(self.region, key)]


def _uv_facts(source):
    return source.facts if source.uv_numerators is None else source.uv_numerators


class _Face:
    """Грань сетки: кольцо ключей, регион, номера слитых граней (происхождение) и места."""

    __slots__ = ("ring", "region", "frames", "order", "cert", "plane", "repeats")

    def __init__(self, ring, region, frames, order) -> None:
        self.ring = ring
        self.region = region
        self.frames = frames
        self.order = order
        #: Аффинная карта UV грани: `None` — не считалась, `False` — не аффинна, иначе `(основа, кадр)`.
        self.cert = None
        self.plane = None
        self.repeats = len(set(ring)) != len(ring)


def _pairs(ring):
    return zip(ring, ring[1:] + ring[:1])


def _plane_of(points):
    """`(центр, единичная нормаль, удвоенная площадь)` кольца точек 3D (Ньюэлл от центра) либо `None`: нормали нет."""

    count = len(points)
    cx = left_fold_sum(point[0] for point in points) / count
    cy = left_fold_sum(point[1] for point in points) / count
    cz = left_fold_sum(point[2] for point in points) / count
    nx = ny = nz = 0.0
    for first, second in _pairs(tuple(points)):
        ax, ay, az = first[0] - cx, first[1] - cy, first[2] - cz
        bx, by, bz = second[0] - cx, second[1] - cy, second[2] - cz
        nx += ay * bz - az * by
        ny += az * bx - ax * bz
        nz += ax * by - ay * bx
    length = math.sqrt(nx * nx + ny * ny + nz * nz)
    if not length > 0.0 or not math.isfinite(length):
        return None
    return (cx, cy, cz), (nx / length, ny / length, nz / length), length


def _distance_to_plane(plane, point) -> float:
    (cx, cy, cz), (nx, ny, nz), _area = plane
    return abs((point[0] - cx) * nx + (point[1] - cy) * ny + (point[2] - cz) * nz)


def _along(first, second, point):
    """`(параметр, расстояние)` точки `point` до отрезка `first - second`: проекция с зажимом в `[0, 1]`."""

    dx, dy, dz = second[0] - first[0], second[1] - first[1], second[2] - first[2]
    length_squared = dx * dx + dy * dy + dz * dz
    px, py, pz = point[0] - first[0], point[1] - first[1], point[2] - first[2]
    share = 0.0 if length_squared == 0.0 else max(0.0, min(1.0, (px * dx + py * dy + pz * dz) / length_squared))
    ex, ey, ez = px - dx * share, py - dy * share, pz - dz * share
    return share, math.sqrt(ex * ex + ey * ey + ez * ez)


def uv_fit_residual(chart, uvs):
    """Наибольшее `|UV(v) - A(v)|` у аффинной карты `A`, подобранной наименьшими квадратами по вершинам `(chart[i], uvs[i])`; `None` — карты нет.

    Нормальные уравнения решаются в центрированных и отнормированных координатах карты (две компоненты UV независимо, формулы
    Крамера). Вершины на одной прямой (определитель не положителен) карты не задают. Остаток — оценка в binary64, как и сам допуск.
    """

    count = len(chart)
    mean_x = left_fold_sum(point[0] for point in chart) / count
    mean_y = left_fold_sum(point[1] for point in chart) / count
    scale = max(max(abs(point[0] - mean_x), abs(point[1] - mean_y)) for point in chart)
    if not scale > 0.0:
        return None
    xs = [(point[0] - mean_x) / scale for point in chart]
    ys = [(point[1] - mean_y) / scale for point in chart]
    sxx = left_fold_sum(x * x for x in xs)
    sxy = left_fold_sum(x * y for x, y in zip(xs, ys))
    syy = left_fold_sum(y * y for y in ys)
    determinant = sxx * syy - sxy * sxy
    if not determinant > 0.0:
        return None
    residuals = []
    for component in (0, 1):
        values = [uv[component] for uv in uvs]
        centre = left_fold_sum(values) / count
        shifted = [value - centre for value in values]
        right_x = left_fold_sum(x * value for x, value in zip(xs, shifted))
        right_y = left_fold_sum(y * value for y, value in zip(ys, shifted))
        slope_x = (right_x * syy - right_y * sxy) / determinant
        slope_y = (sxx * right_y - sxy * right_x) / determinant
        residuals.append([value - (slope_x * x + slope_y * y) for value, x, y in zip(shifted, xs, ys)])
    worst = max(math.hypot(first, second) for first, second in zip(*residuals))
    return worst if math.isfinite(worst) else None


def _on_map(points, values, base, frame, key) -> bool:
    """Вершина `key` лежит на аффинной карте UV (`base`, `frame`): точно; нарушение, доказанное в binary64, платит не точным путём."""

    return not affine_map_violated(points, values, base, key) and uv_vertex_on_affine_map(points, values, base, frame, key)


def _on_open_segment(first, second, other, budget) -> bool:
    """Точка `other` лежит на ОТКРЫТОМ отрезке `first - second` (коллинеарна и строго между концами). Точно."""

    if orientation(first, second, other, budget):
        return False
    along = ((second[0] - first[0]) * (other[0] - first[0]) + (second[1] - first[1]) * (other[1] - first[1])).sign(budget=budget)
    beyond = ((first[0] - second[0]) * (other[0] - second[0]) + (first[1] - second[1]) * (other[1] - second[1])).sign(budget=budget)
    return along > 0 and beyond > 0


def _within(value: float, budget: Fraction) -> bool:
    """Конечное число не больше точного допуска (сравнение дробей, без округления допуска)."""

    return math.isfinite(value) and Fraction(value) <= budget


def _nanometres(metres: float) -> int:
    return math.ceil(Fraction(metres) * NANOMETRES_PER_METRE)


def _milli_alpha(slide: float) -> int:
    return math.ceil(Fraction(slide) * MILLI_ALPHA_PER_ALPHA)


class _Mesh:
    """Сетка домена по граням: рёбра, плоскости, карты UV; растворяет рёбра, затем вершины."""

    def __init__(self, source: SilhouetteInputV1, budget) -> None:
        self.source = source
        self.budget = budget
        self.tally: Counter = Counter()
        self.max_chord = 0.0
        self.max_slide = 0.0
        self.max_residual = 0.0
        self.fits: list = []
        self.planned: set = set()
        self.plan_slide = 0.0
        self.faces: dict = {}
        self.half: dict = {}
        self.manifold = True
        self._xyz: dict = {}
        self._uv: dict = {}
        number = 0
        for index, face_polygons in enumerate(source.polygons):
            region = source.layout.region_of(source.frame_faces[index])
            for place, ring in enumerate(face_polygons):
                self.faces[number] = _Face(tuple(ring), region, (index,), (index, place))
                for edge in _pairs(self.faces[number].ring):
                    self.manifold = self.manifold and edge not in self.half
                    self.half[edge] = number
                number += 1
        self.next_id = number

    # -- величины -----------------------------------------------------------------------------

    def xyz(self, key):
        found = self._xyz.get(key)
        if found is None:
            point = self.source.positions[key]
            found = self._xyz[key] = (point.x, point.y, point.z)
        return found

    def uv(self, region, key):
        found = self._uv.get((region, key))
        if found is None:
            s, r = _uv_facts(self.source)[(region, key)]
            point = uv_direct_strip_v1(s, r, self.source.lattice_alpha)
            found = self._uv[(region, key)] = (point.u, point.v)
        return found

    def box(self, keys):
        """Охватывающий прямоугольник точек карты `(x0, x1, y0, y1)` по доказанным границам binary64, либо `None`, если число фильтр не берёт."""

        found = []
        for key in keys:
            for coordinate in self.source.points[key]:
                bounded = centre_and_bound(coordinate)
                if bounded is None:
                    return None
                found.append(bounded)
        xs, ys = found[0::2], found[1::2]
        return (
            min(c - e for c, e in xs),
            max(c + e for c, e in xs),
            min(c - e for c, e in ys),
            max(c + e for c, e in ys),
        )

    def plane(self, face):
        if face.plane is None:
            face.plane = _plane_of([self.xyz(key) for key in face.ring]) or False
        return face.plane

    def dihedral(self, first, second) -> float:
        """Угол между нормалями двух граней (радианы), `atan2` от синуса и косинуса: малые углы различимы; нормали нет — бесконечность."""

        one, two = self.plane(first), self.plane(second)
        if not one or not two:
            return math.inf
        (ax, ay, az), (bx, by, bz) = one[1], two[1]
        cross = math.sqrt((ay * bz - az * by) ** 2 + (az * bx - ax * bz) ** 2 + (ax * by - ay * bx) ** 2)
        return math.atan2(cross, ax * bx + ay * by + az * bz)

    def certificate(self, face):
        """Карта UV грани: `(основа, кадр)` либо `False` (UV не аффинна по положению на карте). Точно; память на грани."""

        if face.cert is None:
            face.cert = self._solve(face)
        return face.cert

    def _solve(self, face):
        points, ring, values = self.source.points, face.ring, _Facts(_uv_facts(self.source), face.region)
        base = None
        for second in range(1, len(ring)):
            for third in range(second + 1, len(ring)):
                if orientation(points[ring[0]], points[ring[second]], points[ring[third]], self.budget):
                    base = (ring[0], ring[second], ring[third])
                    break
            if base is not None:
                break
        if base is None:
            return False
        frame = affine_frame(points, base)
        if all(_on_map(points, values, base, frame, key) for key in ring if key not in base):
            return base, frame
        return False

    # -- рёбра --------------------------------------------------------------------------------

    def dissolve_edges(self) -> None:
        candidates = []
        for (first, second), number in self.half.items():
            other = self.half.get((second, first))
            if first >= second or other is None or other == number:
                continue
            one, two = self.faces[number], self.faces[other]
            if one.region == two.region:
                candidates.append((self.dihedral(one, two), first, second))
        for _angle, first, second in sorted(candidates):
            self._try_merge(first, second)

    def _try_merge(self, first, second) -> None:
        one_id, two_id = self.half.get((first, second)), self.half.get((second, first))
        if one_id is None or two_id is None or one_id == two_id:
            return
        one, two = self.faces[one_id], self.faces[two_id]
        if one.repeats or two.repeats or set(one.ring) & set(two.ring) != {first, second}:
            self.tally[KEPT_NOT_SIMPLE] += 1
            return
        union = self._union(one, two, first, second)
        depth = self._merge_depth(one, two, union)
        if depth is None or not _within(depth, chord_of(self.source)):
            self.tally[KEPT_CHORD] += 1
            return
        cert = self._affine_union(one, two)
        residual = 0.0
        if not cert:
            residual = self._tolerated(one.region, union)
            if residual is None:
                self.tally[KEPT_NOT_AFFINE] += 1
                return
            self.tally[EDGES_WITHIN_UV_TOLERANCE] += 1
            self.max_residual = max(self.max_residual, residual)
            self.fits.append((one.region, union))
        merged = _Face(union, one.region, tuple(sorted({*one.frames, *two.frames})), min(one.order, two.order))
        merged.cert = cert
        for number, face in ((one_id, one), (two_id, two)):
            for edge in _pairs(face.ring):
                del self.half[edge]
            del self.faces[number]
        self.faces[self.next_id] = merged
        for edge in _pairs(union):
            self.half[edge] = self.next_id
        self.next_id += 1
        self.tally[EDGES_DISSOLVED] += 1
        self.max_chord = max(self.max_chord, depth)

    @staticmethod
    def _union(one, two, first, second):
        """Кольцо объединения двух граней по общему ребру `first -> second` (в `one`) и `second -> first` (в `two`)."""

        at = one.ring.index(second)
        start = one.ring[at:] + one.ring[:at]
        at = two.ring.index(first)
        rest = two.ring[at:] + two.ring[:at]
        return start + rest[1:-1]

    def _merge_depth(self, one, two, union):
        """Наибольшее отклонение от плоскости при слиянии (метры) либо `None`, если нормали нет."""

        big, small = (one, two) if self._twice_area(one) >= self._twice_area(two) else (two, one)
        plane = self.plane(big)
        if not plane:
            return None
        depth = max(_distance_to_plane(plane, self.xyz(key)) for key in small.ring)
        # Грань объединения лежит в допуске и от СОБСТВЕННОЙ плоскости: иначе цепочка слияний по медленно изгибающейся
        # поверхности уводила бы первые вершины грани от её плоскости без предела.
        fit = _plane_of([self.xyz(key) for key in union])
        if fit is None:
            return None
        return max(depth, max(_distance_to_plane(fit, self.xyz(key)) for key in union))

    def _twice_area(self, face) -> float:
        plane = self.plane(face)
        return plane[2] if plane else 0.0

    def _affine_union(self, one, two):
        """Карта UV объединения либо `False`: вершины второй грани вне первой лежат на карте первой (точно).

        Объединение аффинно ровно тогда, когда аффинна грань с картой и вершины второй лежат на ней: вторая тогда имеет ту же
        карту (три её неколлинеарные вершины на ней лежат), поэтому собственная карта второй не нужна. Грань с готовой картой
        берётся основой; у обеих нет — большая по числу вершин.
        """

        if one.cert is None and (two.cert or len(two.ring) > len(one.ring)):
            one, two = two, one
        cert = self.certificate(one)
        if not cert:
            return False
        base, frame = cert
        points, values, known = self.source.points, _Facts(_uv_facts(self.source), one.region), set(one.ring)
        if all(_on_map(points, values, base, frame, key) for key in two.ring if key not in known):
            return cert
        return False

    def _tolerated(self, region, union):
        """Остаток UV объединения (доли alpha), если одна аффинная карта приближает UV всех его вершин не хуже допуска запроса, иначе `None`.

        Допуск — тот же `silhouette_uv_slide`, что у растворения вершин: один бюджет. Карта `A` подбирается наименьшими квадратами по
        вершинам объединения (`uv_fit_residual`); остаток — наибольшее `|UV(v) - A(v)|`. ЛЮБАЯ аффинная карта с остатком до допуска
        годится: триангуляция показа Blender'а даёт UV вершин, продолженную линейно, то есть не дальше остатка от `A` внутри
        каждого треугольника, и исходная кусочная UV граней (она вершинная же) — тоже, поэтому внутри объединённой грани UV показа
        и прежняя различаются не больше чем на удвоенный допуск. Допуск нуль — прежнее точное правило (карта не подбирается).
        """

        if not self.source.uv_slide:
            return None
        residual = self._fit_residual(region, union)
        return residual if residual is not None and _within(residual, self.source.uv_slide) else None

    def _fit_residual(self, region, union):
        chart = []
        for key in union:
            found = [centre_and_bound(coordinate) for coordinate in self.source.points[key]]
            if None in found:
                return None
            chart.append((found[0][0], found[1][0]))
        residual = uv_fit_residual(chart, [self.uv(region, key) for key in union])
        return residual

    # -- вершины ------------------------------------------------------------------------------

    def dissolve_vertices(self):
        """`(растворённые вершины, {ребро: цепочка растворённых между его концами})`."""

        incident: dict = defaultdict(set)
        for number, face in self.faces.items():
            for key in face.ring:
                incident[key].add(number)
        fixed = self._fixed_vertices(incident)
        covered: dict = {}
        order = []
        for key in sorted(incident):
            found = None if key in fixed else self._line(key, incident)
            if found is not None:
                order.append((_along(self.xyz(found[0]), self.xyz(found[1]), self.xyz(key))[1], key))
            elif key in self.planned and key not in fixed:
                self.tally[PLAN_KEPT_ATTACHED] += 1
        gone: set = set()
        for _sag, key in sorted(order):
            if self._try_dissolve(key, incident, covered, gone):
                gone.add(key)
        return frozenset(gone), covered

    def _fixed_vertices(self, incident) -> set:
        """Вершины, которые закон не растворяет: цепи источника и стены, вершины с двойником-копией (разрез кольца).

        Исключение — `FREE` плана станций цепей, внутренние для цепи границы (`chain_interior`): они решаются по плану, а не остаются.
        Копия разреза кольца остаётся и у них (названа `STATION_PLAN_KEPT_TWINNED`).
        """

        fixed: set = set()
        for (first, second), number in self.half.items():
            if (second, first) in self.half:
                continue
            region = self.faces[number].region
            if edge_kind(self.source.facts, region, first, second, self.source.lattice_alpha) != "RIM":
                fixed.update((first, second))
        by_place: dict = defaultdict(set)
        for key in incident:
            by_place[location_key(key)].add(key)
        twinned = {key for keys in by_place.values() if len(keys) > 1 for key in keys}
        interior = self.chain_interior(incident)
        self.planned = interior - twinned
        self.tally[PLAN_KEPT_TWINNED] += len(interior & twinned)
        fixed -= self.planned
        fixed.update(twinned)
        return fixed

    def chain_interior(self, incident) -> set:
        """`FREE` плана, внутренние для цепи границы: ровно одно входящее и одно исходящее граничное полуребро, оба SOURCE либо оба WALL.

        Конец цепи границы декали (граничное полуребро другого вида или фронт) — угол декали, плана там нет.
        """

        if not self.source.free:
            return set()
        into: dict = defaultdict(list)
        out: dict = defaultdict(list)
        for (first, second), number in self.half.items():
            if (second, first) in self.half:
                continue
            kind = edge_kind(self.source.facts, self.faces[number].region, first, second, self.source.lattice_alpha)
            out[first].append(kind)
            into[second].append(kind)
        return {
            key
            for key in self.source.free
            if key in incident and len(into[key]) == 1 and len(out[key]) == 1 and into[key] == out[key] and into[key][0] != "RIM"
        }

    def _line(self, key, incident):
        """`(сосед до, сосед после)` вершины двух рёбер либо `None`: степень не два, чужие грани, повтор вершины."""

        numbers = incident[key]
        if not 1 <= len(numbers) <= 2:
            return None
        around = []
        for number in sorted(numbers):
            face = self.faces[number]
            if face.repeats:
                return None
            at = face.ring.index(key)
            around.append((face.ring[at - 1], face.ring[(at + 1) % len(face.ring)]))
        before, after = around[0]
        if len(around) == 2 and around[1] != (after, before):
            return None
        return before, after

    def _try_dissolve(self, key, incident, covered, gone) -> bool:
        line = self._line(key, incident)
        planned = key in self.planned
        if line is None:
            if planned:
                self.tally[PLAN_KEPT_ATTACHED] += 1
            return False
        before, after = line
        left, right = frozenset((before, key)), frozenset((key, after))
        run = (*covered.get(left, ()), *covered.get(right, ()), key)
        low, high = sorted((before, after))  # концы по ключам: те же числа, что у проверки (обход ребра на округление не влияет)
        start, end = self.xyz(low), self.xyz(high)
        worst = max(_along(start, end, self.xyz(item))[1] for item in run)
        if not _within(worst, chord_of(self.source)):
            self.tally[PLAN_KEPT_CHORD if planned else KEPT_CHORD] += 1
            return False
        slide = self._slide(incident[key], low, high, run)
        if slide is None:
            self.tally[PLAN_KEPT_NO_UV_FACTS if planned else KEPT_UV] += 1
            return False
        if not planned and not _within(slide, self.source.uv_slide):
            self.tally[KEPT_UV] += 1
            return False
        if not self._removable(key, before, after, incident, gone):
            self.tally[PLAN_KEPT_NOT_SIMPLE if planned else KEPT_NOT_SIMPLE] += 1
            return False
        for number in incident.pop(key):
            face = self.faces[number]
            for edge in _pairs(face.ring):
                del self.half[edge]
            face.ring = tuple(item for item in face.ring if item != key)
            for edge in _pairs(face.ring):
                self.half[edge] = number
        covered.pop(left, None)
        covered.pop(right, None)
        covered[frozenset((before, after))] = run
        self.max_chord = max(self.max_chord, worst)
        if planned:
            self.tally[PLAN_DISSOLVED] += 1
            self.plan_slide = max(self.plan_slide, slide)
        else:
            self.tally[VERTICES_DISSOLVED] += 1
            self.max_slide = max(self.max_slide, slide)
        return True

    def _slide(self, numbers, before, after, run):
        """Наибольший сдвиг UV (расстояние в единицах alpha) растворённых вершин `run` относительно выпрямленного ребра; `None` — фактов нет."""

        start, end, worst = self.xyz(before), self.xyz(after), 0.0
        for number in numbers:
            region = self.faces[number].region
            if any((region, item) not in self.source.facts for item in (before, after, *run)):
                return None
            (u0, v0), (u1, v1) = self.uv(region, before), self.uv(region, after)
            for item in run:
                share = _along(start, end, self.xyz(item))[0]
                u, v = self.uv(region, item)
                worst = max(worst, math.hypot(u - (u0 + (u1 - u0) * share), v - (v0 + (v1 - v0) * share)))
        return worst

    def _removable(self, key, before, after, incident, gone) -> bool:
        """Грани без вершины остаются простыми, а в треугольнике выпрямления нет чужих вершин. Точно.

        Ребро `before - after` новым быть обязано без отдельной проверки: уже стоящее ребро замкнуло бы с ломаной
        `before - key - after` треугольник, а он заполнен гранью степени два (грань-треугольник `key` схлопнулась бы: размер кольца).
        """

        points = self.source.points
        for number in incident[key]:
            if not self._shortcut_is_simple(self.faces[number].ring, key):
                return False
        corner = (points[before], points[key], points[after])
        if not orientation(corner[0], corner[1], corner[2], self.budget):
            return True
        around = self.box((before, key, after))
        for other, numbers in incident.items():
            if other in (before, key, after) or not numbers or other in gone:
                continue
            far = None if around is None else self.box((other,))
            if far is not None and (far[1] < around[0] or far[0] > around[1] or far[3] < around[2] or far[2] > around[3]):
                continue
            if self._in_corner(points, corner, points[other]):
                return False
        return True

    def _shortcut_is_simple(self, ring, key) -> bool:
        """Простое кольцо `ring` остаётся простым без вершины `key`: новое ребро не пересекает и не касается остальных. Точно.

        Кольцо без вершины простое ровно тогда, когда ребро `before - after` не пересекает трансверсально ни одно из остальных
        рёбер и не проходит через их вершины; из трёх вершин остаётся треугольник, он обязан иметь площадь.
        """

        points, at = self.source.points, ring.index(key)
        before, after = ring[at - 1], ring[(at + 1) % len(ring)]
        rest = tuple(item for item in ring if item != key)
        if len(rest) < 3:
            return False
        start, end = points[before], points[after]
        if len(rest) == 3:
            return bool(orientation(points[rest[0]], points[rest[1]], points[rest[2]], self.budget))
        for first, second in _pairs(rest):
            if before in (first, second) or after in (first, second):
                continue
            if segments_cross(start, end, points[first], points[second], self.budget):
                return False
        return not any(
            _on_open_segment(start, end, points[item], self.budget) for item in rest if item not in (before, after)
        )

    def _in_corner(self, points, corner, point) -> bool:
        """Точка в ЗАМКНУТОМ треугольнике `corner`: три знака ориентации не противоречат друг другу."""

        signs = [orientation(corner[at], corner[(at + 1) % 3], point, self.budget) for at in range(3)]
        return all(sign >= 0 for sign in signs) or all(sign <= 0 for sign in signs)

    # -- итог ---------------------------------------------------------------------------------

    def result(self, gone, covered, faces_before: int) -> SilhouetteV1:
        source = self.source
        polygons = [[] for _ in source.polygons]
        merged: dict = {}
        for number in sorted(self.faces, key=lambda item: self.faces[item].order):
            face = self.faces[number]
            index = face.order[0]
            polygons[index].append(face.ring)
            if len(face.frames) > 1:
                merged[(index, face.ring)] = tuple(item for item in face.frames if item != index)
        facts = {slot: value for slot, value in source.facts.items() if slot[1] not in gone}
        boundary, interface, continuous = _chains(source, polygons, facts)
        self.tally[CONTINUOUS_INTERFACE_EDGES] = continuous
        counters = _counters(self.tally, self.max_chord, self.max_slide, self.max_residual, self.plan_slide)
        changed = bool(self.tally[EDGES_DISSOLVED] or self.tally[VERTICES_DISSOLVED] or self.tally[PLAN_DISSOLVED])
        plan_kept = sum(self.tally[name] for name in PLAN_KEPT_NAMES)
        plan = f"plan_dissolved={self.tally[PLAN_DISSOLVED]} plan_kept={plan_kept} " if self.tally[PLAN_DISSOLVED] or plan_kept else ""
        note = "" if not changed else (
            f"{LAW}: faces {faces_before} -> {len(self.faces)} edges_dissolved={self.tally[EDGES_DISSOLVED]} "
            f"vertices_dissolved={self.tally[VERTICES_DISSOLVED]} {plan}kept_uv={self.tally[KEPT_UV]} "
            f"kept_chord={self.tally[KEPT_CHORD]} kept_not_affine={self.tally[KEPT_NOT_AFFINE]} "
            f"kept_not_simple={self.tally[KEPT_NOT_SIMPLE]} max_chord_nm={_nanometres(self.max_chord)} "
            f"max_uv_slide_milli_alpha={_milli_alpha(self.max_slide)} within_uv_tolerance={self.tally[EDGES_WITHIN_UV_TOLERANCE]} "
            f"max_uv_residual_milli_alpha={_milli_alpha(self.max_residual)}"
        )
        return SilhouetteV1(
            polygons,
            [[item for item in cycle if item[0] not in gone] for cycle in source.cycles],
            None
            if source.vertex_cycles is None
            else [[item for item in cycle if item[0] not in gone] for cycle in source.vertex_cycles],
            {key: value for key, value in source.positions.items() if key not in gone},
            facts,
            merged,
            gone,
            counters,
            note,
            changed,
            tuple(sorted((*sorted(edge), run) for edge, run in covered.items())),
            tuple(self.fits),
            boundary,
            interface,
        )


def _chains(source: SilhouetteInputV1, polygons, facts) -> tuple:
    """`(граничные цепи, интерфейсные цепи, число рёбер с непрерывной UV)` по кольцам граней `polygons` (`assemble.chains_of_faces`)."""

    continuous: Counter = Counter()
    boundary, interface = chains_of_faces(
        source.frame_faces, polygons, source.layout, facts, source.lattice_alpha, continuous, source.reverse, source.uv_numerators
    )
    return boundary, interface, continuous[CONTINUOUS_INTERFACE_EDGES]


def _counters(tally, max_chord: float, max_slide: float, max_residual: float = 0.0, plan_slide: float = 0.0) -> tuple:
    """Числа закона, только ненулевые: домен, где закон ничего не сделал, не получает новых строк."""

    values = {name: tally[name] for name in COUNTER_NAMES}
    if tally[EDGES_DISSOLVED] or tally[VERTICES_DISSOLVED] or tally[PLAN_DISSOLVED]:
        values[MAX_CHORD_NM] = _nanometres(max_chord)
        values[MAX_UV_SLIDE_MILLI_ALPHA] = _milli_alpha(max_slide)
        values[MAX_UV_RESIDUAL_MILLI_ALPHA] = _milli_alpha(max_residual)
        values[PLAN_MAX_UV_SLIDE_MILLI_ALPHA] = _milli_alpha(plan_slide)
    return tuple((name, values[name]) for name in COUNTER_NAMES if values[name])


def _unchanged(source: SilhouetteInputV1, counters: tuple, manifold: bool = True) -> SilhouetteV1:
    """Сетка как была. Цепи — по её кольцам; сетка, где полуребро в двух гранях, цепей по кольцам не имеет (их строят контуры, как раньше)."""

    boundary, interface, continuous = _chains(source, source.polygons, source.facts) if manifold else (None, None, 0)
    return SilhouetteV1(
        source.polygons,
        source.cycles,
        source.vertex_cycles,
        source.positions,
        source.facts,
        {},
        frozenset(),
        (*counters, (CONTINUOUS_INTERFACE_EDGES, continuous)) if continuous else counters,
        "",
        boundary_chains=boundary,
        interface_chains=interface,
    )


def dissolve_silhouette(source: SilhouetteInputV1, budget) -> SilhouetteV1:
    """Закон `SILHOUETTE_TOPOLOGY_V1`: сетка домена после растворения рёбер и вершин, не влияющих на силуэт.

    Проход берёт свой отрезок бюджета точной работы (остаток домена): если он кончился, сетка остаётся прежней под счётчиком
    `SKIPPED_WORK_BUDGET`, а бюджет домена не тронут; иначе потраченное списывается из бюджета домена.
    """

    mesh = _Mesh(source, budget)
    if not mesh.manifold:
        return _unchanged(source, ((SKIPPED_NOT_MANIFOLD, 1),), manifold=False)
    inner = budget if budget.cap is None else exact_work_budget(stage="MATERIALIZE", domain_id=budget.domain_id, cap=max(budget.remaining, 0))
    mesh.budget = inner
    faces_before = len(mesh.faces)
    try:
        mesh.dissolve_edges()
        gone, covered = mesh.dissolve_vertices()
    except ExactCanonicalizationWorkBudgetExhausted:
        return _unchanged(source, ((SKIPPED_WORK_BUDGET, 1),))
    if inner is not budget:
        budget.replay(inner.spent_by_article())
    return mesh.result(gone, covered, faces_before)


def verify_silhouette(source: SilhouetteInputV1, result: SilhouetteV1) -> tuple:
    """Независимый пересчёт: имена нарушений (пусто — закон выполнен). Читает исходную сетку и итог, проход не зовёт."""

    if getattr(source, "freeze_geometry", False):
        geometry = result.polygons == source.polygons and result.positions == source.positions and result.facts == source.facts and not result.dissolved
        return (*(() if geometry else ("FROZEN_DIRECT_FOOTPRINT_CHANGED",)), *_verify_chains(source, result))
    if not result.changed:
        return (*_verify_plan(source, result), *_verify_chains(source, result))
    problems: list = []
    walls = {
        key
        for chain in chains_of(source.frame_faces, source.cycles, source.layout, source.facts, source.lattice_alpha)[0]
        if chain.semantic_boundary_id.value.split(":")[1] in ("SOURCE", "WALL")
        for key in (item.value for item in chain.ordered_vert_keys)
    }
    if (walls & result.dissolved) - source.free:
        problems.append("SOURCE_OR_WALL_VERTEX_DISSOLVED")
    kept = {slot: value for slot, value in source.facts.items() if slot[1] not in result.dissolved}
    if kept != result.facts:
        problems.append("KEPT_VERTEX_CHANGED_ITS_STATION_OR_UV")
    problems.extend(_verify_runs(source, result))
    problems.extend(_verify_fits(source, result))
    problems.extend(_verify_topology(source, result))
    problems.extend(_verify_plan(source, result))
    problems.extend(_verify_chains(source, result))
    return tuple(problems)


def _verify_plan(source, result) -> list:
    """План станций цепей исполнен: каждая `FREE`-вершина, внутренняя для цепи границы ИТОГОВОЙ сетки, названа выжившей, и других выживших нет.

    Число таких вершин в итоговой сетке (пересчёт по кольцам итоговых граней, копии разреза кольца не в счёте — они названы отдельно)
    равно сумме счётчиков `STATION_PLAN_KEPT_*` без копий; растворённые `FREE`-вершины в итоговой сетке не стоят.
    """

    counters = dict(result.counters)
    if not source.free or SKIPPED_WORK_BUDGET in counters or SKIPPED_NOT_MANIFOLD in counters:
        return []
    final = _Mesh(
        dataclasses.replace(
            source, polygons=result.polygons, facts=result.facts, positions=result.positions, cycles=result.cycles
        ),
        None,
    )
    incident: dict = defaultdict(set)
    for number, face in final.faces.items():
        for key in face.ring:
            incident[key].add(number)
    interior = final.chain_interior(incident)
    named = sum(value for name, value in result.counters if name in PLAN_KEPT_NAMES)
    if len(interior) != named or interior & result.dissolved:
        return [STATION_PLAN_VIOLATED]
    return []


def _verify_runs(source, result) -> list:
    """Растворённые вершины покрыты рёбрами итога ровно по разу; глубина хорды и сдвиг UV каждой относительно своего ребра не больше записанных максимумов."""

    recorded = dict(result.counters)
    mesh = _Mesh(source, None)
    regions: dict = defaultdict(set)
    for index, face_polygons in enumerate(result.polygons):
        region = source.layout.region_of(source.frame_faces[index])
        for ring in face_polygons:
            for edge in _pairs(tuple(ring)):
                regions[frozenset(edge)].add(region)
    found, covered = [], []
    worst_chord = worst_slide = plan_slide = 0.0
    for before, after, run in result.runs:
        covered.extend(run)
        start, end = mesh.xyz(before), mesh.xyz(after)
        planned = all(item in source.free for item in run)
        for region in regions.get(frozenset((before, after)), ()):
            if any((region, item) not in source.facts for item in (before, after, *run)):
                found.append("RUN_VERTEX_HAS_NO_FACT")
                continue
            (u0, v0), (u1, v1) = mesh.uv(region, before), mesh.uv(region, after)
            for item in run:
                share, _distance = _along(start, end, mesh.xyz(item))
                u, v = mesh.uv(region, item)
                slide = math.hypot(u - (u0 + (u1 - u0) * share), v - (v0 + (v1 - v0) * share))
                if planned:
                    plan_slide = max(plan_slide, slide)
                else:
                    worst_slide = max(worst_slide, slide)
        if frozenset((before, after)) not in regions:
            found.append("RUN_EDGE_IS_NOT_IN_THE_RESULT")
        for item in run:
            worst_chord = max(worst_chord, _along(start, end, mesh.xyz(item))[1])
    if sorted(covered) != sorted(result.dissolved):
        found.append("RUNS_DO_NOT_COVER_THE_DISSOLVED_VERTICES")
    if _nanometres(worst_chord) > recorded.get(MAX_CHORD_NM, 0) or not _within(worst_chord, chord_of(source)):
        found.append("CHORD_DEPTH_BEYOND_RECORDED_MAXIMUM")
    if _milli_alpha(worst_slide) > recorded.get(MAX_UV_SLIDE_MILLI_ALPHA, 0) or not _within(worst_slide, source.uv_slide):
        found.append("UV_SLIDE_BEYOND_RECORDED_MAXIMUM")
    if _milli_alpha(plan_slide) > recorded.get(PLAN_MAX_UV_SLIDE_MILLI_ALPHA, 0):
        found.append("PLAN_UV_SLIDE_BEYOND_RECORDED_MAXIMUM")
    return found


def _verify_fits(source, result) -> list:
    """Каждое слияние в пределах допуска UV пересчитано: остаток аффинной карты не больше записанного максимума, а он — не больше допуска."""

    if not result.fits:
        return []
    mesh = _Mesh(source, None)
    worst = 0.0
    for region, ring in result.fits:
        chart = []
        for key in ring:
            found = [centre_and_bound(coordinate) for coordinate in source.points[key]]
            if None in found:
                return ["UV_FIT_UNVERIFIABLE"]
            chart.append((found[0][0], found[1][0]))
        residual = uv_fit_residual(chart, [mesh.uv(region, key) for key in ring])
        if residual is None:
            return ["UV_FIT_HAS_NO_AFFINE_MAP"]
        worst = max(worst, residual)
    recorded = dict(result.counters).get(MAX_UV_RESIDUAL_MILLI_ALPHA, 0)
    if _milli_alpha(worst) > recorded or not _within(worst, source.uv_slide):
        return ["UV_RESIDUAL_BEYOND_RECORDED_MAXIMUM"]
    return []


def _directed(polygons) -> Counter:
    """Направленные рёбра граней по МЕСТАМ вершин (две копии вершины разреза кольца — одно место, как у аудита сетки)."""

    found: Counter = Counter()
    for face_polygons in polygons:
        for ring in face_polygons:
            found.update((location_key(a), location_key(b)) for a, b in _pairs(tuple(ring)))
    return found


def _outline(directed) -> set:
    return {frozenset(edge) for edge in directed if (edge[1], edge[0]) not in directed}


def _chain_edges(chains) -> set:
    return {
        frozenset((location_key(keys[at].value), location_key(keys[at + 1].value)))
        for keys in (chain.ordered_vert_keys for chain in chains)
        for at in range(len(keys) - 1)
    }


def _verify_chains(source, result) -> list:
    """Граница итоговых граней — ровно рёбра граничных цепей, а интерфейсные цепи — ровно рёбра с разрывной UV (независимый обход граней).

    Граница считается из полурёбер колец итога (тот же закон, что у аудита сетки); интерфейс — общие рёбра граней разных регионов
    с неравными фактами на концах и ребра разреза кольца (у них копии вершин разные), а рёбра между регионами с ТОЧНО равными
    фактами (UV одна) — не интерфейс, и их число равно записанному. Сетка без цепей по кольцам (`None`) проверять нечего.
    """

    if result.boundary_chains is None:
        return []
    found = []
    if _outline(_directed(result.polygons)) != _chain_edges(result.boundary_chains):
        found.append("OUTLINE_DOES_NOT_MATCH_THE_BOUNDARY_CHAINS")
    owner: dict = {}
    for index, face_polygons in enumerate(result.polygons):
        region = source.layout.region_of(source.frame_faces[index])
        for ring in face_polygons:
            for a, b in _pairs(tuple(ring)):
                owner[(location_key(a), location_key(b))] = (region, index, a, b)
    cut = source.layout.cut_pairs(source.frame_faces)
    uv = result.facts if source.uv_numerators is None else source.uv_numerators
    expected, continuous = set(), set()
    for (place_a, place_b), (region, index, a, b) in owner.items():
        other = owner.get((place_b, place_a))
        if other is None:
            continue
        other_region, other_index, other_a, other_b = other
        edge = frozenset((place_a, place_b))
        if region == other_region:
            if index != other_index and (a, b) != (other_b, other_a):
                expected.add(edge)
        elif all(uv[(region, key)] == uv[(other_region, twin)] for key, twin in ((a, other_b), (b, other_a))):
            if frozenset((region, other_region)) not in cut:
                continuous.add(edge)
        else:
            expected.add(edge)
    if expected != _chain_edges(result.interface_chains):
        found.append("INTERFACE_DOES_NOT_MATCH_THE_UV_DISCONTINUITIES")
    if len(continuous) != dict(result.counters).get(CONTINUOUS_INTERFACE_EDGES, 0):
        found.append("CONTINUOUS_INTERFACE_EDGES_DO_NOT_MATCH_THE_RECORDED_NUMBER")
    return found


def _verify_topology(source, result) -> list:
    """Итоговые грани — многообразие: вершины живы, полурёбра разные, граница сократилась ровно растворёнными вершинами."""

    found = []
    live = set(result.positions)
    for face_polygons in result.polygons:
        for ring in face_polygons:
            if len(ring) < 3 or len(set(ring)) != len(ring) or any(key not in live for key in ring):
                found.append("FACE_IS_DEGENERATE_OR_USES_A_DISSOLVED_VERTEX")
                break
    after, before = _directed(result.polygons), _directed(source.polygons)
    if any(count > 1 for count in after.values()):
        found.append("HALF_EDGE_DUPLICATED")
    outline_before, outline_after = _outline(before), _outline(after)
    on_outline = {place for edge in outline_before for place in edge} & {location_key(key) for key in result.dissolved}
    if len(outline_after) != len(outline_before) - len(on_outline):
        found.append("OUTLINE_DOES_NOT_CONTRACT_BY_DISSOLVED_VERTICES")
    return found


def _uniform_fit_statistics(mesh):
    nonaffine = exceeds = unresolved = 0
    worst = 0.0
    for face in mesh.faces.values():
        if mesh.certificate(face):
            continue
        nonaffine += 1
        residual = mesh._fit_residual(face.region, face.ring)
        if residual is None:
            unresolved += 1
        else:
            worst = max(worst, residual)
            exceeds += not _within(residual, mesh.source.uv_slide)
    return nonaffine, worst, exceeds, unresolved


def _sample_uniform_frozen(source, budget):
    """N,r в сохранённых углах DIRECT; внутри прежнего ngon остаётся прежняя интерполяция Blender, не единичный Якобиан."""

    if source.uv_numerators is None:
        raise MaterializationRefusal(MaterializationOutcome.UV_UNIFORM_MAPPING_UNSUPPORTED, "FROZEN_DIRECT_FOOTPRINT_HAS_NO_UV_MAP")
    inner = budget if budget.cap is None else exact_work_budget(stage="MATERIALIZE", domain_id=budget.domain_id, cap=max(budget.remaining, 0))
    mesh = _Mesh(source, inner)
    skipped = 0
    try:
        nonaffine, worst, exceeds, unresolved = _uniform_fit_statistics(mesh)
    except ExactCanonicalizationWorkBudgetExhausted:
        nonaffine, worst, exceeds, unresolved = 0, 0.0, 0, len(mesh.faces)
        skipped = 1
    else:
        if inner is not budget:
            budget.replay(inner.spent_by_article())
    counters = ((UNIFORM_SAMPLED, 1), (UNIFORM_NONAFFINE, nonaffine), (UNIFORM_RESIDUAL, _milli_alpha(worst)),
                (UNIFORM_EXCEEDS, exceeds), (UNIFORM_UNRESOLVED, unresolved), (UNIFORM_SKIPPED, skipped))
    result = _unchanged(source, counters, manifold=mesh.manifold)
    note = f"{UNIFORM_SAMPLED}: nonaffine_faces={nonaffine} max_residual_milli_alpha={_milli_alpha(worst)} exceeds_physical_uv_slide={exceeds} fit_unresolved={unresolved} sampling_skipped_work_budget={skipped}"
    return dataclasses.replace(result, note=note)


def apply_silhouette(source: SilhouetteInputV1, budget) -> SilhouetteV1:
    """Проход и независимая проверка: любое нарушение — отказ `BATCH_DID_NOT_VALIDATE` с именем `SILHOUETTE:*` и числами."""

    result = _sample_uniform_frozen(source, budget) if getattr(source, "freeze_geometry", False) else dissolve_silhouette(source, budget)
    problems = verify_silhouette(source, result)
    if problems:
        raise MaterializationRefusal(
            MaterializationOutcome.BATCH_DID_NOT_VALIDATE,
            "SILHOUETTE:" + ",".join(problems),
            result.counters,
        )
    return result
