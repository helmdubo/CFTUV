"""Публичный вход очереди: снапшот и запрос — в покрытие с владельцами.

Рецепт входа очереди до этого модуля существовал только приватным хелпером
теста (`_field_bridge_input` в `test_wavefront_differential.py`) и проходил
через `evaluate_reference_raw_coverage`, то есть платил за СОЮЗ, который
очереди не нужен вовсе. Здесь тот же рецепт становится входом ядра и теряет
союз; всё остальное — те же функции, что и были.

ЦЕНА, ИЗМЕРЕННАЯ НА `building_002_point_contact_v1` (3 источника, 12 рёбер):

| ступень | было | стало |
|---|---:|---:|
| `evaluate_reference_raw_coverage` целиком | 171 мс | не вызывается |
| в т.ч. `DOMAIN_CLIP` | 69 мс | не вызывается |
| в т.ч. `RAW_UNION` | 50 мс | не вызывается |
| `compile_arrival_models` (активность юбок) | 56 мс | не вызывается |
| перевод sympy → `Fraction` (24 координаты + 12 полей закона) | 304 мс | 0.1 мс |
| `prepare` целиком | — | 59 мс |
| `coverage` на тёплой подготовке | — | 9 мс |

ГДЕ ПРОХОДИТ РАЗРЕЗ И ПОЧЕМУ ИМЕННО ТАМ. Закон прихода Strip есть ковектор
нормали опоры и его константа (`strip_front_support_line`) — обе величины
выводятся из `GeometryContext` и спеки, и ни юбки, ни её клипа о домен, ни
союза в этот вывод не входит. Это ПРОВЕРЕНО, а не предположено: множество
законов, собранных здесь, совпадает с множеством законов
`compile_arrival_models` на фикстуре поточечно (три закона, те же дроби).

Разница между путями при этом есть, и она названа, а не спрятана. Полный путь
эмитит закон только если у юбки нашёлся сегмент НА ФРОНТЕ при эффективной
alpha; здесь такого отбора нет — берутся все опорные сегменты всех Strip-спек.
Лишний закон не исчезает молча: мост отвечает `ARRIVAL_LAW_IS_NOT_A_DOMAIN_EDGE`
или `MORE_ARRIVAL_LAWS_THAN_EDGES_ON_ONE_LINE`, то есть отказ приходит с
именем и числом. На фикстуре отбор не отбрасывает ничего (по одному опорному
сегменту на каждую из трёх Strip-спек), и оба пути дают три закона.

ALPHA ВХОДИТ РОВНО В ДВУХ МЕСТАХ, и оба измерены:

1. усечение граней по времени (`coverage_at`) — то, ради чего разрез и сделан;
2. ИМЯ экземпляра юбки. `strip_envelope_instance_id` стоит на ЭФФЕКТИВНОЙ
   alpha, поэтому при alpha 0.25 и 0.5 три имени различны все три. Гипотеза
   «alpha входит только в `coverage_at`» этим ОПРОВЕРГНУТА, и опровержение
   стоило одной ступени: имена экземпляров выводятся в alpha-зависимой части,
   а alpha-независимая знает владельца по `envelope_spec_id`.

Геометрия же от alpha не зависит ни в чём: петли домена, законы, решётка карты,
мост, скелет и разбиение при alpha 0.25 и 0.5 совпадают ПОБИТОВО, включая
`semantic_digest` скелета. Поэтому `prepare` кэшируем, а `coverage` — нет.

ЧЕГО ЗДЕСЬ НЕТ. `resolve_coverage_interactions` и `policy_b` не вызываются:
попарный крой на этом же домене теряет ВСЮ площадь покрытия
(`test_wavefront_differential.py`), и очередь существует именно вместо него.
`exact_union` не вызывается ни разу — ни один из четырёх бэкендов
`ExactSegmentArrangementBackend` в этот путь не входит.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace
from decimal import Decimal
from enum import Enum
from fractions import Fraction
from math import gcd

from .._lazy_sympy import sp

from ..contracts.envelopes import (
    AdaptiveBoundHiddenSupportSpecV2,
    AngularEnvelopeSpec,
    CanonicalRationalRotationFanAuthorityV1,
    CertifiedBoundHiddenSupportSpecV1,
    EvaluationGeometrySubturnCountLiftLawV1,
    SelectionLaw,
    StripEnvelopeSpec,
    ZERO_SUPPORT_SELECTION_LAWS,
)
from .._corner_fold import shared_per_transaction
from .._corner_treatment import density_zero_counters
from ..contracts.analysis import AnalysisSnapshotV1
from ..contracts.metric import DevelopableBandChartCertificateV1, band_is_reach_limited
from ..contracts.request import (
    AngularProfileSelectionPolicyId,
    DecalRequestV1,
)
from ..exact_sqrt_sum import (
    ExactCanonicalizationWorkBudgetExhausted,
    ExactWorkBudgetV1,
    exact_work_budget,
    isolated_factorization_memory,
)
from ..ids import PatchDomainId
from ..materialize.memo import MaterializeMemoV1
from ..interactions.arrival import (
    ANGULAR_PROFILE_NORMAL_SPEED,
    STRIP_FRONT_NORMAL_SPEED,
    angular_hidden_support_lines,
    strip_front_support_line,
)
from ..numeric import LocalLengthV1
from ..reference.boundary import (
    ContactCandidatesMemoV1,
    build_domain_geometry,
    resolve_component_alphas,
)
from ..reference.angular import angular_support_data, seal_angular_support_cache
from ..reference.common import GeometryContext, ReferenceGeometryError
from ..reference.compile import compile_reference_envelopes, settled_geometry_payload
from ..reference.contracts import ReferenceOutcome
from ..reference.metric import ExactPlanarMetric, _DensityExactMemo
from ..reference.evaluation_geometry import (
    EvaluationGeometryBindingInvalid,
    chart_lattice_for_frame,
    evaluation_geometry_binding_residual,
    evaluation_geometry_lattice,
    verify_evaluation_geometry_binding,
)
from ..reference import symbolic_backend as _backend
from ..reference.native_exact import NativeExactError, rational_ratio
from ..reference.symbolic_backend import SymbolicBackendV1
from ..reference.planar_types import (
    CertifiedPredicateUndecidable,
    exact_sign,
)
from ..reference.raw_coverage import (
    normalize_requested_alpha,
    spec_effective_alpha,
)
from ..reference.strip import strip_envelope_instance_id
from ..robust.grid import GridSpecV1
from .. import backend
from ..domain_preparation import resident_strip_names, resolved_strip_names, with_native_preparation
from .bridge import (
    BridgeOutcome,
    BridgeReportV1,
    PlainArrivalLawV1,
)
from .coverage import CoverageOutcome, current_coverage_source
from .hole_channel import needs_hole_channels
from .wall_creep import drop_wall_faces, needs_creeping_walls, wall_creep_counters, with_support_extent
from .arrival_native import resident_fan_supports, resident_strip_laws
from .faces import (
    CrowdedChainsV1,
    EdgeKey,
    FaceOutcome,
    FacePartitionV1,
    build_faces_traced,
)
from .region_preparation import finish_region, native_region_bridge, reference_region_bridge, retry_face_operand
from .skeleton import SkeletonOutcome, SkeletonV1
from .sqrt_sum import SqrtSumV1


class ConveyorOutcome(str, Enum):
    """Чем кончился вход очереди. Тихого «не получилось» здесь нет.

    Исход называет СТУПЕНЬ, на которой путь остановился; собственный отказ
    ступени лежит рядом своим типом (`BridgeOutcome`, `SkeletonOutcome`,
    `FaceOutcome`, `CoverageOutcome`) и в строку не сплющивается.
    """

    EXACT = "EXACT"
    # План не скомпилировался — дальше идти не с чем.
    PLAN_IS_NOT_COMPILED = "PLAN_IS_NOT_COMPILED"
    # У домена нет планарного кадра: координат нет, значит нет и петель.
    DOMAIN_FRAME_IS_UNAVAILABLE = "DOMAIN_FRAME_IS_UNAVAILABLE"
    # Геометрия домена построилась, а регионов в ней ноль. Отличается от
    # «регион пуст»: пустой список регионов означает, что резать нечего.
    DOMAIN_HAS_NO_REGIONS = "DOMAIN_HAS_NO_REGIONS"
    # Координата домена не рациональна. Порога здесь быть не может: `PolygonV1`
    # живёт на решётке, а к решётке привязывают ДРОБЬ, не корень.
    DOMAIN_POINT_IS_NOT_RATIONAL = "DOMAIN_POINT_IS_NOT_RATIONAL"
    # Поле закона прихода не рационально. То же самое и по той же причине:
    # `PlainArrivalLawV1` объявлен в точных дробях.
    ARRIVAL_LAW_IS_NOT_RATIONAL = "ARRIVAL_LAW_IS_NOT_RATIONAL"
    # В плане нет ни одной Strip-спеки, то есть источника фронта нет вовсе.
    NO_STRIP_SOURCE_IN_THE_PLAN = "NO_STRIP_SOURCE_IN_THE_PLAN"
    # У кадра патча нет сертификата решётки, то есть решётку карты выводить не
    # из чего. Подобрать её здесь нельзя: масштаб определяет, какой домен
    # вообще отобразится, и выбранный «на глаз» превратил бы ответ в свойство
    # выбора. Кадром без сертификата бывает `PlanarPatchFrameV1` — путь,
    # объявленный до закона решётки.
    CHART_LATTICE_IS_NOT_DECLARED = "CHART_LATTICE_IS_NOT_DECLARED"
    # Геометрия домена отказала своим исходом (`ReferenceOutcome`), и он лежит
    # в `reference_outcome`, а не пересказан словами.
    DOMAIN_GEOMETRY_REFUSED = "DOMAIN_GEOMETRY_REFUSED"
    # Explicit Density не имеет права молча превратиться в старый митр:
    # запрошен полный веер, значит недействительная sealed-власть — отказ.
    DENSITY_SEALED_FAN_INVALID = "DENSITY_SEALED_FAN_INVALID"
    BRIDGE_DID_NOT_MAP = "BRIDGE_DID_NOT_MAP"
    SKELETON_DID_NOT_CLOSE = "SKELETON_DID_NOT_CLOSE"
    FACES_DID_NOT_ASSEMBLE = "FACES_DID_NOT_ASSEMBLE"
    # Покрытие спрошено у подготовки, которая сама не `EXACT`.
    PREPARATION_IS_NOT_EXACT = "PREPARATION_IS_NOT_EXACT"
    COVERAGE_DID_NOT_CLOSE = "COVERAGE_DID_NOT_CLOSE"
    # Вектор эффективных alpha у одной огибающей неоднороден. Имя экземпляра
    # стоит на эффективной alpha, поэтому двух alpha ему мало не бывает.
    SHARED_ENVELOPE_MIXED_ALPHA_UNPROVEN = (
        "SHARED_ENVELOPE_MIXED_ALPHA_UNPROVEN"
    )
    # Точная канонизация исчерпала объявленный бюджет работы. Это НЕ «не
    # получилось»: домен назван, стадия названа, потраченная работа сосчитана,
    # и разбор свипов группирует такие домены по (исход, деталь). До этого
    # исхода тот же вход просто не возвращался — десять минут в поле без
    # единого имени, что прямо нарушало п.4 AGENTS.md.
    EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED = (
        "EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED"
    )
    # Домен покрыт картой-ПОЛОСОЙ (`DevelopableBandChartCertificateV1`), а alpha покрытия больше её досягаемости
    # (`chart_reach_cap`): стена досягаемости усекла бы фронт. Имя то же, что у отказа запроса в ядре и в хосте.
    REQUEST_ALPHA_EXCEEDS_CHART_REACH = "REQUEST_ALPHA_EXCEEDS_CHART_REACH"


Counters = tuple[tuple[str, int], ...]
Timings = tuple[tuple[str, float], ...]


class _Clock:
    """Часы стадий. Ни одна ступень не проходит без своей строки времени."""

    __slots__ = ("_marks",)

    def __init__(self) -> None:
        self._marks: dict[str, float] = {}

    def add(self, stage: str, started: float) -> None:
        self._marks[stage] = self._marks.get(stage, 0.0) + (
            time.perf_counter() - started
        )

    def timings(self) -> Timings:
        return tuple(self._marks.items())


def exact_rational(expression) -> Fraction | None:
    """Точная дробь из выражения SymPy, БЕЗ `nsimplify`.

    `nsimplify` здесь стоил 304 мс на 36 значений фикстуры — по 8.5 мс на
    значение, — и всё это на числах, которые уже были `Rational`: он ИЩЕТ
    рациональное приближение, а искать нечего. Прямое чтение `p/q` даёт те же
    36 значений за 0.1 мс, и совпадение проверено поэлементно, а не по сумме.

    ЦЕНА БЫЛА НЕ ЕДИНСТВЕННОЙ БЕДОЙ, и вторая тяжелее. Прежний рецепт
    `Fraction(*map(int, sp.fraction(sp.nsimplify(x))))` на ИРРАЦИОНАЛЬНОМ
    входе не падает — он молча усекает: `sqrt(2)/2` даёт `(sqrt(2), 2)`, а
    `int(sqrt(2))` есть 1, то есть ответ `1/2` при истинном `0.7071...`,
    ошибка 29 %. Тихого исхода здесь быть не должно, поэтому

    `None` — выражение не рационально. Это ответ, а не сбой: вызывающий обязан
    назвать исход (`DOMAIN_POINT_IS_NOT_RATIONAL`, `ARRIVAL_LAW_IS_NOT_RATIONAL`)
    вместо того, чтобы округлить. Исход достижим не в теории: на треугольнике
    `straight_snapshot` нормаль гипотенузы иррациональна, и вход отвечает
    именем, а прежний хелпер ответил бы числом, которого нет.
    """

    value = sp.sympify(expression)
    if not value.is_Rational:
        return None
    return Fraction(int(value.p), int(value.q))


@dataclass(frozen=True, slots=True)
class DegradedMiterCornerV1:
    """Вогнутая вершина, оставленная МИТРОВАННОЙ, потому что веер не записался.

    ПОЧЕМУ ЭТО НАХОДКА, А НЕ ОТКАЗ ДОМЕНА. Прежде такая вершина отвечала
    `ANGULAR_PROFILE_DIRECTION_IS_NOT_RATIONAL` на весь домен, и на полевом входе
    `building_002_full_selection_v1` это ИЗМЕРЕНО как одна вершина из четырёх:
    три рациональных веера пропадали вместе с четвёртой, а владелец не получал
    домена вовсе. Решение владельца: домен обязан строиться. Мягкий угол на такой
    вершине вернёт ступень «сертифицированная привязка направлений»; до неё вершина
    остаётся острой — но НАЗВАННОЙ.

    ТИХОЙ ПОДМЕНЫ ПРИ ЭТОМ НЕ ПОЯВИЛОСЬ, и это главное свойство типа. Митр вместо
    мягкого угла — другой продукт, а не приближение к нему, поэтому деградация
    выходит наружу дважды: счётчиком `CONVEYOR_DEGRADED_MITER_CORNERS` и этой
    записью на КОНКРЕТНОЙ вершине. Счётчик отвечает «сколько», запись — «где и
    почему»; одного числа было бы мало ровно там, где вершин несколько и лечить
    надо не любую, а свою.

    `anchor` — якорь угла точными дробями либо `None`, если не рационален и он.
    Причин деградации ровно две (нерациональный якорь и нерациональное направление
    опоры), они не взаимоисключающие, и `reason` перечисляет ВСЕ сработавшие через
    `; `. Оставить одну значило бы, что у вершины с обеими бедами вторая невидима,
    и лечение искали бы не там.
    """

    envelope_spec_id: str
    corner_relation_id: str
    anchor: tuple[Fraction, Fraction] | None
    reason: str


@dataclass(frozen=True, slots=True)
class PreparedRegionV1:
    """Один регион домена, доведённый до разбиения. Отказ — тоже результат."""

    region_id: str
    bridge: BridgeReportV1
    skeleton: SkeletonV1 | None
    partition: FacePartitionV1 | None
    bridge_outcome: BridgeOutcome
    skeleton_outcome: SkeletonOutcome | None
    face_outcome: FaceOutcome | None
    # Владелец каждого ребра-источника — `envelope_spec_id`, имя, от alpha
    # НЕ зависящее. Имя экземпляра (`envelope_instance_id`) выводится ступенью
    # покрытия, потому что зависит.
    owner_by_edge: tuple[tuple[EdgeKey, str], ...]
    # Рёбра домена без закона прихода: у них грани нет, фронт от них не идёт.
    wall_spans: tuple[EdgeKey, ...]
    wall_edge_count: int
    # Рёбра, у которых источник есть, а КОТОРЫЙ именно — по входу не записано.
    ambiguous_owner_spans: tuple[EdgeKey, ...]
    # Вогнутые вершины, оставшиеся острыми: веер требовался, а записан не был.
    # Поле, а не строка в `detail`, по той же причине, что и `ambiguous_owner_spans`:
    # хосту нужно знать, КАКУЮ вершину он видит острой, а не сколько их.
    # Без значения по умолчанию намеренно: пустой кортеж «на всякий случай» дал бы
    # будущему месту сборки региона право забыть деградацию молча.
    degraded_miter_corners: tuple[DegradedMiterCornerV1, ...]
    # Что сделала ветка `crowded` сборщика граней на этом регионе (две дуги у
    # пары рёбер, `faces.py`). Поле отдельное, а не часть `partition`: разбиение
    # входит в отпечатки равенства ответа целиком, и новое поле сдвинуло бы их у
    # всех доменов ради одного. `None` — сборка граней не доходила.
    crowded_chains: CrowdedChainsV1 | None = None
    _face_owners: tuple[FacePartitionV1, tuple[str, ...]] | None = field(default=None, compare=False, repr=False)

    @property
    def face_spec_ids(self) -> tuple[str, ...] | None:
        binding = getattr(self, "_face_owners", None)
        return binding[1] if binding is not None and binding[0] is self.partition else None

    @property
    def is_exact(self) -> bool:
        return (
            self.bridge_outcome is BridgeOutcome.EXACT
            and self.skeleton_outcome is SkeletonOutcome.EXACT
            and self.face_outcome is FaceOutcome.EXACT
        )


@dataclass(frozen=True, slots=True)
class ConveyorPreparationV1:
    """Alpha-НЕЗАВИСИМАЯ часть входа очереди. Её и следует кэшировать.

    Независимость измерена, а не объявлена: при alpha запроса 0.25 и 0.5
    `semantic_digest` скелета, состав граней и `owner_by_edge` совпадают
    побитово. Что от alpha зависит — имена экземпляров — сюда не входит.
    """

    outcome: ConveyorOutcome
    regions: tuple[PreparedRegionV1, ...]
    lattice: GridSpecV1 | None
    law_names: tuple[str, ...]
    counters: Counters
    timings: Timings
    detail: str = ""
    # Внутренние опоры alpha-зависимой ступени. Они здесь не для читателя, а
    # потому что второй раз строить их было бы вторым способом их построить.
    compilation: object | None = None
    context: GeometryContext | None = None
    domain: object | None = None
    requested_alpha: LocalLengthV1 | None = None
    # Бюджет точной работы ТРАНЗАКЦИИ ДОМЕНА в состоянии, которым кончилась
    # подготовка (`PREPARE`). Покрытие продолжает его на КОПИИ (`forked`) и
    # подготовку не меняет: обе ступени считают одну и ту же геометрию, и
    # обнуление на границе сделало бы кап границей стадии, а не домена, но
    # счёт, копящийся на самой подготовке, сделал бы цену вычисления
    # свойством истории (`ConveyorCoverageV1.work_budget`). `None` — прогон
    # без названного бюджета.
    work_budget: ExactWorkBudgetV1 | None = None
    # Контакты источников с границей домена: alpha-независимы, считаются на первом
    # покрытии и ездят с подготовкой (`ContactCandidatesMemoV1`). Не часть значения:
    # ни равенства, ни представления, ни ответа покрытие от неё не меняет.
    contact_memo: ContactCandidatesMemoV1 | None = field(
        default=None, compare=False, repr=False
    )
    # Alpha-независимая работа материализатора (таблица станций цепей, подъём домена, таблица событий alpha): считается
    # на первой материализации и живёт с подготовкой. Пикл несёт её пустой (`MaterializeMemoV1.__reduce__`), в равенство и
    # представление не входит: ни ответа, ни ключа пикла она не меняет.
    materialize_memo: MaterializeMemoV1 | None = field(
        default=None, compare=False, repr=False
    )

    def counter(self, name: str) -> int:
        return dict(self.counters).get(name, 0)

    def timing(self, stage: str) -> float:
        return dict(self.timings).get(stage, 0.0)


@dataclass(frozen=True, slots=True)
class ConveyorFaceCoverageV1:
    """Кусок покрытия и его владелец, названный обоими именами."""

    region_id: str
    owner: EdgeKey
    envelope_spec_id: str
    # Имя экземпляра юбки при ЭТОЙ alpha. `None` — вывести не удалось, и
    # причина лежит в исходе всего результата, а не подменена пустой строкой.
    envelope_instance_id: str | None
    doubled_area: SqrtSumV1


@dataclass(frozen=True, slots=True)
class ConveyorRegionCoverageV1:
    """Покрытие одного региона домена к моменту alpha."""

    region_id: str
    outcome: CoverageOutcome
    faces: tuple[ConveyorFaceCoverageV1, ...]
    doubled_area: SqrtSumV1
    polygon_doubled_area: int
    wall_spans: tuple[EdgeKey, ...]
    # Усечённые по времени контуры граней региона, в порядке разбиения: ТЕ ЖЕ `FaceCoverageV1`, из которых взяты площади `faces`.
    # Материализатор и экспорт хоста берут контуры отсюда (`coalesce.region_contours`), а не вторым вызовом `coverage_at`: памяти
    # покрытий между вычислениями нет, и цена вычисления не зависит от того, лежало ли покрытие в процессной памяти. `None` - запись
    # собрана мимо `conveyor_coverage`, контуры считаются заново. Не часть значения: площади и владельцы выше те же.
    contours: tuple | None = field(default=None, compare=False, repr=False)


@dataclass(frozen=True, slots=True)
class ConveyorCoverageV1:
    """Покрытие всего домена плана очередью, с владельцем у каждого куска."""

    outcome: ConveyorOutcome
    alpha: Fraction
    # Та же alpha в единицах привязанной решётки: `alpha * lattice.scale`.
    lattice_alpha: Fraction
    regions: tuple[ConveyorRegionCoverageV1, ...]
    doubled_area: SqrtSumV1
    polygon_doubled_area: int
    preparation: ConveyorPreparationV1
    counters: Counters
    timings: Timings
    detail: str = ""
    # Бюджет ЭТОГО вычисления: копия состояния подготовки (`ExactWorkBudgetV1.forked`) на стадии `COVERAGE`, после покрытия. Цена покрытия -
    # его `spent` минус `spent` подготовки. Подготовка покрытием не меняется. Не часть значения (цена, не ответ).
    work_budget: ExactWorkBudgetV1 | None = field(default=None, compare=False, repr=False)

    @property
    def faces(self) -> tuple[ConveyorFaceCoverageV1, ...]:
        return tuple(face for region in self.regions for face in region.faces)

    def counter(self, name: str) -> int:
        return dict(self.counters).get(name, 0)

    def timing(self, stage: str) -> float:
        return dict(self.timings).get(stage, 0.0)


def _refused(
    outcome: ConveyorOutcome,
    detail: str,
    clock: _Clock,
    counters: Counters = (),
) -> ConveyorPreparationV1:
    """Отказ подготовки, несущий то, что успел узнать.

    `counters` не для симметрии. Пере-масштабирование закона происходит ДО
    решётки и до моста, поэтому отказ на любой из поздних ступеней иначе унёс
    бы вместе с собой единственное свидетельство того, что законы вообще
    пришлось переписывать, — а «законы были рациональны» и «законы спасены
    масштабом, а споткнулись мы дальше» лечатся по-разному.
    """

    return ConveyorPreparationV1(
        outcome=outcome,
        regions=(),
        lattice=None,
        law_names=(),
        counters=counters,
        timings=clock.timings(),
        detail=detail,
    )


def _positive_common_factor(normal_x, normal_y):
    """Положительный множитель записи закона: первая ненулевая компонента нормали.

    Положительный, а не первый попавшийся, и это НЕ вкус. Деление всей записи
    на отрицательное число перевернуло бы нормаль, то есть поменяло сторону,
    в которую идёт материал, — а сторона у фронта и есть половина ответа.
    Знак снимается точным предикатом ядра (`exact_sign`), поэтому «первая
    ненулевая» здесь означает доказанно ненулевую, а не «не похожая на ноль».

    `None` — либо нормаль нулевая (прямой у закона нет вовсе, и мост скажет
    это своим именем), либо знак компоненты не доказуем. Второе отличимо от
    первого текстом, потому что лечится оно по-разному.
    """

    for value in (normal_x, normal_y):
        try:
            sign = exact_sign(value)
        except CertifiedPredicateUndecidable as exc:
            return None, f"знак компоненты нормали не доказан ({exc})"
        if sign == 0:
            continue
        return (value if sign > 0 else -value), ""
    return None, "нормаль закона нулевая, прямой у него нет"


def _rational_after_scaling(value, scale) -> Fraction | None:
    """Точная дробь без расширения множества ответов прежнего доказательства.

    Родной предикат сильнее `radsimp`: он раскрывает произведения сумм,
    которые прежний путь мог отвергнуть. Поэтому быстрый путь ограничен
    одночленами `c*sqrt(q)` и рациональными числами. Само частное уже должно
    быть `Rational`, а обратная подстановка — структурным нулём. На этой
    форме `radsimp(Rational)` и `simplify(0)` тождественны; это проверка
    совместимости, а не дополнительное приближение или новый допуск.

    Остальные формы идут прежним путём с именем `legacy_shape`, включая
    не-SymPy аргументы: их исключения и частичная канонизация тоже контракт.
    Никакие произведения сумм не раскрываются ради родного предиката.
    `SYMPY` — прежний путь; `SHADOW` сверяет быстрый ответ и возвращает
    прежний. `None` по-прежнему сохраняет именованный отказ вызывающего.
    """

    mode = _backend.backend_mode()
    if mode is SymbolicBackendV1.SYMPY:
        return _rational_after_scaling_sympy(value, scale)

    def _simple_term(expression):
        if isinstance(expression, sp.Rational):
            return True
        if not isinstance(expression, sp.Expr):
            return False
        if expression.is_Mul and len(expression.args) == 2:
            coefficient, expression = expression.args
            if not isinstance(coefficient, sp.Rational):
                return False
        if not expression.is_Pow:
            return False
        base, exponent = expression.args
        return isinstance(base, sp.Rational) and base > 0 and exponent * 2 == 1

    if not (_simple_term(value) and _simple_term(scale)):
        _backend.count("arrival_law_rescale", "legacy_shape")
        return _rational_after_scaling_sympy(value, scale)
    quotient = value / scale
    if not isinstance(quotient, sp.Rational) or value - quotient * scale is not sp.S.Zero:
        _backend.count("arrival_law_rescale", "legacy_shape")
        return _rational_after_scaling_sympy(value, scale)
    try:
        native = rational_ratio(value, scale)
    except NativeExactError:
        _backend.count("arrival_law_rescale", "outside_field")
        return _rational_after_scaling_sympy(value, scale)
    if mode is SymbolicBackendV1.NATIVE_EXACT:
        _backend.count("arrival_law_rescale", "native")
        return native
    legacy = _rational_after_scaling_sympy(value, scale)
    _backend.count("arrival_law_rescale", "shadow_checked")
    if native != legacy:
        _backend.disagreement(
            "arrival_law_rescale",
            f"{sp.srepr(value)} / {sp.srepr(scale)}: native {native}, sympy {legacy}",
        )
    return legacy


def _rational_after_scaling_sympy(value, scale) -> Fraction | None:
    """Прежнее доказательство: найденная дробь `r` возвращается, только если
    `value - r*scale` обращается в ноль ТОЧНО (`is_zero is True`, а не «не
    отличается от нуля»). Оракул режимов `SYMPY` и `SHADOW` и уступка для
    выражений вне поля родной арифметики.
    """

    candidate = exact_rational(sp.radsimp(value / scale))
    if candidate is None:
        return None
    residue = sp.simplify(
        value - sp.Rational(candidate.numerator, candidate.denominator) * scale
    )
    return candidate if residue.is_zero is True else None


def _read_arrival_law(
    name: str, normal, constant, speed_squared, density_metric=None
) -> tuple[PlainArrivalLawV1 | None, bool, str]:
    """Запись закона в точных дробях: как есть либо пере-масштабированная.

    ПОЧЕМУ ПЕРЕ-МАСШТАБИРОВАНИЕ ЗАКОННО. Закон прихода есть равенство
    `n*p = c + t*s`, и умножение всего равенства на положительное число даёт
    ТО ЖЕ множество точек в те же моменты времени: прямая та же, движение то
    же, сторона та же. Значит запись `(n, c, s)` — не сам закон, а одна из его
    записей, и выбор записи вызывающему ничего не стоит.

    ЗАЧЕМ ОНА НУЖНА. У полевых законов `s = 1` тождественно, и на доменах
    `building_002_weighted_normals_v1` нормаль при этом ИРРАЦИОНАЛЬНА:
    `n = (-sqrt(426753013)/8192, 0)`, `c = -sqrt(426753013)/8192`. Очередь же
    живёт в точных дробях. Деление всей записи на `|λ| = sqrt(426753013)/8192`
    даёт `n' = (-1, 0)`, `c' = -1`, `s'^2 = 67108864/426753013` — всё
    рационально, потому что `λ^2` рационально, даже когда сам `λ` нет.

    ЧТО ПРИ ЭТОМ НЕ ДВИГАЕТСЯ, и это главное. Мост берёт у закона ровно две
    вещи: класс несущей прямой (`line_class`, нормировка делением на модуль
    первой ненулевой компоненты) и отношение `(s/|n|)^2`. Обе инвариантны
    относительно умножения записи на положительное число — у отношения
    множитель сокращается в числителе и знаменателе, у класса он снимается
    самой нормировкой. Поэтому пере-масштабирование меняет ЗАПИСЬ и не может
    изменить ни сопоставление закона с ребром, ни `q` этого ребра.

    Порядок попыток тоже не косметика: сначала читается запись как есть, и
    только на её отказе пробуется масштаб. Отсюда следует, что на входах, где
    законы уже рациональны, счётчик `CONVEYOR_RESCALED_ARRIVAL_LAWS` равен
    нулю — и это проверяемое утверждение, а не намерение.
    """

    if density_metric is None:
        normal_x, normal_y = normal.expressions()
        law_constant = constant.as_expr()
    else:
        normal_x, normal_y = density_metric.density_expressions(normal)
        law_constant = density_metric.density_expression(constant)
    plain = (
        exact_rational(normal_x),
        exact_rational(normal_y),
        exact_rational(law_constant),
        exact_rational(speed_squared),
    )
    if all(item is not None for item in plain):
        return _plain_law(name, plain), False, ""

    scale, issue = _positive_common_factor(normal_x, normal_y)
    if scale is None:
        return None, False, issue
    scaled = tuple(
        _rational_after_scaling(value, divisor)
        for value, divisor in (
            (normal_x, scale),
            (normal_y, scale),
            (law_constant, scale),
            (speed_squared, scale * scale),
        )
    )
    if any(item is None for item in scaled):
        return None, False, "запись закона не рациональна и после масштаба"
    return _plain_law(name, scaled), True, ""


def _plain_law(name: str, fields) -> PlainArrivalLawV1:
    normal_x, normal_y, law_constant, speed_squared = fields
    return PlainArrivalLawV1(
        name=name,
        normal_x=normal_x,
        normal_y=normal_y,
        constant=law_constant,
        speed_squared=speed_squared,
    )


def _integer_normal(
    law: PlainArrivalLawV1,
) -> tuple[int, int, Fraction]:
    """Запись закона с ЦЕЛОЙ нормалью: `(a, b, q)` для несущей прямой очереди.

    Очередь живёт с целыми `a`, `b` (все её предикаты — целочисленные
    определители) и рациональным `q` под корнем. Закон приходит с рациональной
    нормалью, поэтому её надо умножить на общий знаменатель, а `q` — на КВАДРАТ
    того же множителя: прямая `n*p = c + t*s` при замене `n -> λn` движется на
    `s/|n|` за единицу времени по-прежнему, и чтобы `sqrt(q)/|λn|` дало то же
    число, нужно `q = (λs)^2`.

    Дальше `(a, b)` сокращается на свой НОД, и `q` — на его квадрат. Это не
    косметика: `q` входит в `line_key`, ключ прямой попадает в дайджест, и две
    записи одной прямой давали бы два разных дайджеста при одной геометрии.
    """

    scale = (
        law.normal_x.denominator * law.normal_y.denominator
        // gcd(law.normal_x.denominator, law.normal_y.denominator)
    )
    a = int(law.normal_x * scale)
    b = int(law.normal_y * scale)
    common = gcd(abs(a), abs(b)) or 1
    a, b = a // common, b // common
    return a, b, law.speed_squared * Fraction(scale, common) ** 2


def computation_loop_supports(
    supports: tuple[tuple[int, int, Fraction], ...],
    owner_orientation_sign: int,
) -> tuple[tuple[int, int, Fraction], ...]:
    """ЗАКОН ПОРЯДКА ОПОР ВЕЕРА: смысл обхода задаёт ПЕТЛЯ ВЫЧИСЛЕНИЯ.

    Вращательный смысл опор веера обязан совпадать со смыслом обхода
    нормированной петли очереди, а не со смыслом обхода патча-ВЛАДЕЛЬЦА.
    `reference/angular.py` строит направления вторым смыслом: `_interpolated_normals`
    сверяет поворот `oriented_cross`, а тот домножен на `owner_orientation_sign`,
    то есть отвечает про обход владельца. На ЗЕРКАЛЬНОЙ карте
    (`COORDINATE_CW_MATCHES_OWNER_PATCH`, `owner_orientation_sign < 0`) эти два
    смысла ПРОТИВОПОЛОЖНЫ, и цепочка `(n_вх, s1..sk, n_исх)` приходит в полигон
    развёрнутой: соседние опоры вращаются наружу вогнутого сектора, а не внутрь.

    Измерено на `building_patch10_density4_v1` (зеркальная карта, четыре веера):
    векторные произведения соседних опор ВСЕХ четырёх вееров положительны
    (`(-27,-25)->(-36,-35)` = +45, `(-36,-35)->(-35,-36)` = +71, `(7,8)->(2,3)`
    = +5, `(1474,1711)->(738,1399)` = +799408), тогда как `PolygonV1` требует
    строго отрицательного вращения всей цепочки. На трёх прямых картах
    (`building_002_*`, `COORDINATE_CCW_MATCHES_OWNER_PATCH`) те же произведения
    отрицательны.

    ПРИВЯЗКА К РЕШЁТКЕ ЗДЕСЬ НИ ПРИ ЧЁМ, и это не рассуждение: нарушение
    измерено между двумя ОПОРАМИ, а опоры решётка не двигает — она двигает
    вершины. Сырая внешняя петля решёточного домена вышла CCW
    (`2S = +255156622028`), то есть `PolygonV1.build` её даже не разворачивал.

    Разворот сделан ВЛАСТЬЮ ОРИЕНТАЦИИ КАРТЫ и только ею: перебирать порядок «до
    зелёного» в мосту значило бы придумывать вход, а сортировать опоры в полигоне
    прямо запрещено (`polygon.py`: порядок опор — часть входа).
    """

    return supports if owner_orientation_sign > 0 else tuple(reversed(supports))


@dataclass(frozen=True, slots=True)
class PlainVertexFanV1:
    """Веер вогнутой вершины домена в ТОЧНЫХ ДРОБЯХ, до всякой решётки.

    `point` — якорь угла (вершина домена), `supports` — целые нормали скрытых
    опор с их `q`, в порядке ОБХОДА ПЕТЛИ ВЫЧИСЛЕНИЯ (`computation_loop_supports`).
    На прямой карте он совпадает с порядком «от входящей опоры к исходящей», на
    зеркальной он ему обратен, и это не оформление: полигон очереди проверяет
    поворот в координатах КАРТЫ, а рецепт направлений строит его в обходе
    владельца. Константа прямой здесь не хранится намеренно: после привязки к
    решётке якорь СДВИГАЕТСЯ, и константа, посчитанная до привязки, описывала бы
    прямую, не проходящую через вершину. Прямая веера определена тем, что
    проходит через СВОЮ вершину, и это определение переживает привязку, а
    константа нет.
    """

    name: str
    point: tuple[Fraction, Fraction]
    supports: tuple[tuple[int, int, Fraction], ...]


@dataclass(frozen=True, slots=True)
class _ArrivalLawsV1:
    """Законы плана, счёт пере-масштабированных и причина отказа, если он есть."""

    laws: tuple[PlainArrivalLawV1, ...]
    rescaled_count: int
    detail: str | None
    #: Вееры вогнутых вершин, чьи направления РАЦИОНАЛЬНЫ (после рескейла).
    fans: tuple[PlainVertexFanV1, ...] = ()
    #: Вершины, чей веер записать не удалось: они остаются острыми, и каждая
    #: названа поимённо (`DegradedMiterCornerV1`). Домен от этого не отказывает —
    #: рациональные вееры того же домена сеются как раньше.
    degraded_corners: tuple[DegradedMiterCornerV1, ...] = ()
    #: Вогнутые вершины, у которых профиль выбрал `k = 0`. Веера у них нет, и это
    #: не отказ: митрованный угол есть законный член семейства.
    mitered_corner_count: int = 0
    #: Plan-authority направления, реально потреблённые посеянными веерами.
    bound_direction_count: int = 0
    #: Вееры, чей счёт поднят законом «на пределе подшага» (иррациональный
    #: скрытый луч при подшаге ровно `pi/q`). Счётчик выходит только когда он
    #: ненулевой: ворота равенства ответа заморозили структурные счётчики.
    exact_limit_lifted_count: int = 0
    #: Канонические углы на тугом пороге, где закон шума привязки НЕ применён
    #: (причина названа в диагностике ядра) и счёт решил знак шума. Счётчик
    #: выходит только когда он ненулевой.
    noise_law_refused_count: int = 0
    #: Вееры лифтованных канонических углов, чьи лучи поставлены таблицей
    #: поворотов (`CANONICAL_FAN_RAYS_ON_CANONICAL_ANGLE_V1`), и углы, где закон
    #: рациональных лучей отказал по названной причине. Оба счётчика выходят
    #: только когда ненулевые.
    canonical_rays_fan_count: int = 0
    canonical_rays_refused_count: int = 0
    #: Вееры, чьи лучи узкая полоса поворота привязать не смогла (причина названа в
    #: диагностике ядра), и они привязаны в прежнем окне Вороного. Счётчик выходит
    #: только когда ненулевой.
    narrow_band_refused_count: int = 0
    #: Углы закона митры на изломе из `mitered_corner_count`; счётчик выходит только когда ненулевой.
    fold_mitered_count: int = 0
    #: Счётчики закона митры при нулевой плотности (`_corner_treatment.density_zero_counters`), только ненулевые.
    density_zero_counters: tuple = ()


_EXACT_LIMIT_LIFT_LAWS = frozenset(
    {
        EvaluationGeometrySubturnCountLiftLawV1.EVALUATION_GEOMETRY_SUBTURN_COUNT_LIFTED_AT_EXACT_LIMIT_V1,
        EvaluationGeometrySubturnCountLiftLawV1.EVALUATION_GEOMETRY_SUBTURN_COUNT_LIFTED_AT_CANONICAL_EXACT_LIMIT_V1,
    }
)


def _arrival_laws(context: GeometryContext) -> _ArrivalLawsV1:
    """Законы прихода Strip-источников плана и ВЕЕРЫ вогнутых вершин.

    Имя закона — `envelope_spec_id`, а не `envelope_instance_id`, и это не
    удобство: имя экземпляра стоит на эффективной alpha и потому alpha-зависимо
    (измерено: три различных имени при 0.25 против 0.5). Спека же — сама
    идентичность источника, и она от alpha не двигается.

    ANGULAR-СПЕКИ БОЛЬШЕ НЕ ОТБРАСЫВАЮТСЯ. Прежде здесь стояло
    `isinstance(spec, StripEnvelopeSpec)` и всё, что им не было, исчезало молча,
    — то есть очередь считала МИТРОВАННЫЙ угол там, где продукт требует мягкий,
    и разницу нечем было заметить. Теперь скрытые опоры угла идут отдельным
    каналом: они проходят не через ребро домена (их прямые пересекаются в самой
    вершине), а через пер-вершинную разметку `PlainVertexFanV1`.
    """

    compilation = context.compilation
    laws: list[PlainArrivalLawV1] = []
    rescaled_count = 0
    speed = (
        context.metric.density_expression(STRIP_FRONT_NORMAL_SPEED)
        if context._density_bounded()
        else STRIP_FRONT_NORMAL_SPEED.as_expr()
    )
    speed_squared = speed * speed
    for spec in sorted(
        compilation.envelope_specs, key=lambda item: item.envelope_spec_id.value
    ):
        if not isinstance(spec, StripEnvelopeSpec):
            continue
        seed = next(item for item in compilation.seeds if getattr(item, "seed_id", None) == spec.source_seed_id)
        sources = context.support_segments_for_use(seed.chain_use_id, spec.envelope_spec_id.value)
        native = resident_strip_laws(context, seed.chain_use_id, spec.envelope_spec_id.value, sources, speed_squared)
        if native is not None:  # ARRIVAL_LAWS_NATIVE_V1: the same records, read in Rust on the resident supports
            laws.extend(native[0])
            rescaled_count += native[1]
            continue
        for source in sources:
            normal, constant = strip_front_support_line(context, source)
            law, rescaled, issue = _read_arrival_law(
                spec.envelope_spec_id.value,
                normal,
                constant,
                speed_squared,
                context.metric if context._density_bounded() else None,
            )
            if law is None:
                return _ArrivalLawsV1(
                    (),
                    rescaled_count,
                    f"{spec.envelope_spec_id.value}/{source.support_id}: "
                    f"{issue}",
                )
            laws.append(with_support_extent(law, source, context.metric if context._density_bounded() else None))
            rescaled_count += int(rescaled)
    fans = _angular_fans(context)
    return _ArrivalLawsV1(
        tuple(laws),
        rescaled_count + fans.rescaled_count,
        None,
        fans.fans,
        fans.degraded_corners,
        fans.mitered_corner_count,
        fans.bound_direction_count,
        fans.exact_limit_lifted_count,
        sum(
            item.outcome
            is ReferenceOutcome.EVALUATION_BINDING_NOISE_LAW_NOT_APPLIED
            for item in context.compilation.diagnostics
        ),
        fans.canonical_rays_count,
        sum(
            item.outcome
            is ReferenceOutcome.CANONICAL_FAN_RAYS_LAW_NOT_APPLIED
            for item in context.compilation.diagnostics
        ),
        sum(
            item.outcome
            is ReferenceOutcome.ADAPTIVE_FAN_NARROW_BAND_NOT_APPLIED
            for item in context.compilation.diagnostics
        ),
        fans.fold_mitered_count,
        density_zero_counters(context.compilation.corner_treatments),
    )


@dataclass(frozen=True, slots=True)
class _AngularFansV1:
    """Вееры плана, деградировавшие вершины и счёт законно митрованных углов."""

    fans: tuple[PlainVertexFanV1, ...]
    rescaled_count: int
    degraded_corners: tuple[DegradedMiterCornerV1, ...]
    mitered_corner_count: int
    bound_direction_count: int
    exact_limit_lifted_count: int
    canonical_rays_count: int
    #: Из `mitered_corner_count` — углы закона митры на изломе (`CORNER_MITER_ON_FOLD_V1`); счётчик выходит только
    #: когда он ненулевой (ворота равенства ответа заморозили структурные счётчики).
    fold_mitered_count: int = 0


def _zero_support_law(context: GeometryContext, spec):
    """Закон угла, которым сертификат селекции спеки решил `k = 0` (JOIN либо митра на изломе), либо `None`."""

    return next(
        (
            item.selection_law
            for item in context.compilation.profile_selection_certificates
            if item.certificate_id == spec.selection_certificate_id
            and item.selection_law in ZERO_SUPPORT_SELECTION_LAWS
        ),
        None,
    )


def _angular_fans(context: GeometryContext) -> _AngularFansV1:
    """Веер каждой вогнутой вершины домена — ТЕМ ЖЕ рецептом, что у эталона.

    Направления берутся у `angular_hidden_support_lines`, то есть у общего
    `angular_support_data` эталона с перепроверкой plan-authority binding.
    Второй реализации поворота здесь нет.

    РАЦИОНАЛЬНОСТЬ ПРОВЕРЯЕТСЯ ПОСЛЕ РЕСКЕЙЛА, и это не мелочь. Биссектриса
    перпендикулярного угла есть сумма двух единичных нормалей, каждая из которых
    иррациональна, а их сумма после деления на общий множитель — целый вектор:
    `(-1/sqrt(2), -1/sqrt(2))` даёт `(-1, -1)` при `q = 2`. Проверять до
    рескейла значило бы отклонять весь полевой корпус на записи, а не на
    геометрии.

    ОТКЛОНЁННЫЙ ВЕЕР ОСТАВЛЯЕТ ВЕРШИНУ ОСТРОЙ, И ЭТО ВИДНО. Прежде он валил весь
    домен именем `ANGULAR_PROFILE_DIRECTION_IS_NOT_RATIONAL`, и на полевом входе
    `building_002_full_selection_v1` цена этого измерена: ОДНА вершина из четырёх
    уносила с собой три рациональных веера и весь домен. Решением владельца домен
    обязан строиться, поэтому веер такой вершины просто не сеется — а вершина
    попадает в `degraded_corners` со своим именем спеки, именем углового отношения
    и причиной. Тихой подмены мягкого угла митром от этого не появилось: подменой
    было бы посчитать острый угол БЕЗ следа, а здесь след двойной — счётчик и
    пер-вершинная запись.

    Рескейлы деградировавшей вершины наверх НЕ уходят. Счётчик
    `CONVEYOR_RESCALED_ARRIVAL_LAWS` считает законы, попавшие в очередь; веер с
    двумя опорами, из которых первая переписалась масштабом, а вторая не
    записалась вовсе, добавил бы к нему единицу за закон, которого в очереди нет.
    """

    speed = (
        context.metric.density_expression(ANGULAR_PROFILE_NORMAL_SPEED)
        if context._density_bounded()
        else ANGULAR_PROFILE_NORMAL_SPEED.as_expr()
    )
    speed_squared = speed * speed
    fans: list[PlainVertexFanV1] = []
    rescaled_count = 0
    degraded: list[DegradedMiterCornerV1] = []
    mitered = 0
    fold_mitered = 0
    bound_directions = 0
    exact_limit_lifted = 0
    canonical_rays = 0
    explicit_density = (
        context.compilation.decal_request.angular_profile_selection_policy_id
        is AngularProfileSelectionPolicyId.HUBER_EMANATED_COUNT_DENSITY_A_V1
    )
    for spec in sorted(
        context.compilation.envelope_specs,
        key=lambda item: item.envelope_spec_id.value,
    ):
        if not isinstance(spec, AngularEnvelopeSpec):
            continue
        if spec.resolved_hidden_edge_count == 0:
            zero_support_law = _zero_support_law(context, spec)
            if explicit_density and zero_support_law is None:
                raise ReferenceGeometryError(
                    ReferenceOutcome.DENSITY_SEALED_FAN_INVALID,
                    "explicit Density emitted a zero-support angular fan",
                )
            # `k = 0` — тот самый митрованный угол, и он законный член
            # семейства: скрытых опор нет, вставлять в фронт нечего. JOIN
            # мягкого излома (`CORNER_JOIN_SOFT_BEND_V1`) и митра на изломе
            # (`CORNER_MITER_ON_FOLD_V1`) — та же митра.
            mitered += 1
            fold_mitered += zero_support_law is SelectionLaw.CORNER_MITER_ON_FOLD_V1
            continue
        fan, rescaled, corner = _one_fan(context, spec, speed_squared)
        if fan is None:
            if explicit_density:
                raise ReferenceGeometryError(
                    ReferenceOutcome.DENSITY_SEALED_FAN_INVALID,
                    (
                        f"{corner.envelope_spec_id}: "
                        f"{corner.reason}"
                    ),
                )
            degraded.append(corner)
            continue
        rescaled_count += rescaled
        bound_directions += sum(
            isinstance(
                item,
                (
                    CertifiedBoundHiddenSupportSpecV1,
                    AdaptiveBoundHiddenSupportSpecV2,
                ),
            )
            for item in spec.hidden_supports
        )
        lift = getattr(spec, "evaluation_subturn_count_lift", None)
        # Предел на вычислительном веере и предел на каноническом — один счёт
        # «подшаг ровно pi/q, луч иррационален»; закон лифта различает основание.
        exact_limit_lifted += (
            lift is not None
            and lift.lift_law in _EXACT_LIMIT_LIFT_LAWS
        )
        canonical_rays += (
            type(getattr(spec, "direction_fan_authority", None))
            is CanonicalRationalRotationFanAuthorityV1
        )
        fans.append(fan)
    return _AngularFansV1(
        tuple(fans),
        rescaled_count,
        tuple(degraded),
        mitered,
        bound_directions,
        exact_limit_lifted,
        canonical_rays,
        fold_mitered,
    )


def _one_fan(context: GeometryContext, spec, speed_squared):
    """Веер одной вершины: либо запись в точных дробях, либо названная деградация.

    Возвращает `(веер, сколько его опор переписано масштабом, None)` либо
    `(None, 0, DegradedMiterCornerV1)`. Два выхода вместо одного и `None`-полей
    затем, что второй случай несёт СВОИ данные — вершину и причину, — а не
    отсутствие первых.

    Нерациональный якорь проверяется ПЕРВЫМ и не читает bound-support вовсе:
    привязка направления не способна сделать координату вершины рациональной.
    Только после этого потребляется plan-authority направление; старый
    контроль деградации «якорь не рационален» поэтому остаётся независимым.

    Пустой список опор при пустом списке причин здесь невозможен: `k >= 1` по
    построению вызывающего, а `angular_hidden_support_lines` эмитит опору на
    каждый ordinal от `1` до `k`. Поэтому отдельной ветки «опор нет» нет — она
    была бы кодом, который не сработал бы ни на одном входе.

    ПОРЯДОК ОПОР ЗАКРЕПЛЯЕТСЯ ЗДЕСЬ, потому что здесь и только здесь встречаются
    оба его источника: направления, построенные в обходе патча-владельца, и
    ориентация карты (`computation_loop_supports`). Ниже по течению карты уже нет
    — мост живёт в дробях домена, полигон в узлах решётки, — поэтому отложить
    закон некуда, а поднять выше значило бы переписать рецепт направлений под
    вторую систему отсчёта.
    """

    name = spec.envelope_spec_id.value
    relation = next(
        item
        for item in context.snapshot.corner_relations
        if item.corner_relation_id == spec.source_relation_id
    )
    anchor = context.points_by_id[relation.source_vertex_id]
    point = (
        _rational_point(anchor, context.metric)
        if context._density_bounded()
        else _rational_point(anchor)
    )
    if point is None:
        return (
            None,
            0,
            DegradedMiterCornerV1(
                envelope_spec_id=name,
                corner_relation_id=spec.source_relation_id.value,
                anchor=None,
                reason="якорь не рационален",
            ),
        )
    native = resident_fan_supports(context, spec, point, speed_squared, angular_support_data(context, spec)[3])
    if native is not None:  # ARRIVAL_LAWS_NATIVE_V1: bound covectors read in Rust
        return PlainVertexFanV1(name, point, computation_loop_supports(native[0], context.metric.owner_orientation_sign)), native[1], None
    _, _, hidden = angular_hidden_support_lines(context, spec)
    supports: list[tuple[int, int, Fraction]] = []
    rescaled_count = 0
    reasons: list[str] = []
    for support_id, normal, constant in hidden:
        law, rescaled, issue = _read_arrival_law(
            f"{name}/{support_id}",
            normal,
            constant,
            speed_squared,
            context.metric if context._density_bounded() else None,
        )
        if law is None:
            reasons.append(f"{support_id}: {issue}")
            break
        rescaled_count += int(rescaled)
        supports.append(_integer_normal(law))
    if reasons:
        return (
            None,
            0,
            DegradedMiterCornerV1(
                envelope_spec_id=name,
                corner_relation_id=spec.source_relation_id.value,
                anchor=point,
                reason="; ".join(reasons),
            ),
        )
    return (
        PlainVertexFanV1(
            name,
            point,
            computation_loop_supports(
                tuple(supports), context.metric.owner_orientation_sign
            ),
        ),
        rescaled_count,
        None,
    )


def _rational_point(point, density_metric=None) -> tuple[Fraction, Fraction] | None:
    if density_metric is None:
        x_value, y_value = point.expressions()
    else:
        x_value, y_value = density_metric.density_expressions(point)
    x = exact_rational(x_value)
    y = exact_rational(y_value)
    return None if x is None or y is None else (x, y)


def _region_loops(region):
    """Петли региона точными дробями: внешняя первой, дальше дыры."""

    loops: list[tuple[tuple[Fraction, Fraction], ...]] = []
    for source in (region.outer, *region.holes):
        points: list[tuple[Fraction, Fraction]] = []
        for point in source.points:
            x = exact_rational(point.x.as_expr())
            y = exact_rational(point.y.as_expr())
            if x is None or y is None:
                return None, f"{region.region_id}: координата не рациональна"
            points.append((x, y))
        loops.append(tuple(points))
    return tuple(loops), None


def _prepare_region(
    region,
    reading: _ArrivalLawsV1,
    lattice: GridSpecV1,
    binding_residual: Fraction,
    clock: _Clock,
    work_budget: ExactWorkBudgetV1 | None = None,
    dense_hydration: bool = False,
    creeping_walls: bool = False,
    hole_channels: bool = False,
) -> tuple[PreparedRegionV1 | None, str | None]:
    """`creeping_walls` (WALL_CREEP_V1): второй проход домена, чьи неподвижные стены не закрылись (`needs_creeping_walls`);
    `hole_channels` (HOLE_CHANNEL_V1): третий, когда и ползущие стены не закрыли домен с дырами."""

    owner = getattr(region, "native_region_owner", None)
    native = None
    face_operand = None
    native_faces = owner is not None and backend.active_skeleton_backend() is backend.KernelBackendV1.NATIVE
    if owner is not None and not (creeping_walls or hole_channels):
        native = native_region_bridge(owner, reading, lattice, binding_residual, clock)
    if native is None:
        if owner is not None:
            (region,) = region.domain_regions
        report, issue = reference_region_bridge(
            region, reading, lattice, binding_residual, clock, creeping_walls, hole_channels, _region_loops,
        )
        if report is None:
            return None, issue
        polygon = report.polygon
        region_id = region.region_id
        if native_faces and polygon is not None:
            face_operand = retry_face_operand(owner, report, clock)
    else:
        polygon = native.handle
        if native_faces:
            face_operand = polygon
        region_id = region.native_region_id

    if face_operand is not None:
        face_operand.request_faces()
    skeleton = None
    if polygon is not None:
        started = time.perf_counter()
        skeleton = backend.skeleton_compute(
            face_operand if face_operand is not None else polygon,
            work_budget=work_budget, dense_hydration=dense_hydration,
            reference_polygon=lambda: native.report.polygon if native is not None else polygon,
        )
        clock.add("SKELETON", started)
    if native is not None:
        started = time.perf_counter()
        report = native.report
        clock.add("BRIDGE_PROJECTION", started)
    prepared = PreparedRegionV1(
        region_id=region_id,
        bridge=report,
        skeleton=None,
        partition=None,
        bridge_outcome=report.outcome,
        skeleton_outcome=None,
        face_outcome=None,
        owner_by_edge=report.owner_by_edge,
        wall_spans=report.wall_spans,
        wall_edge_count=report.wall_edge_count,
        ambiguous_owner_spans=report.ambiguous_owner_spans,
        degraded_miter_corners=reading.degraded_corners,
    )
    if skeleton is None:
        return prepared, None
    if skeleton.outcome is not SkeletonOutcome.EXACT:
        return finish_region(prepared, skeleton, None), None

    started = time.perf_counter()
    if face_operand is not None:
        result = face_operand.face_result(work_budget)
        if result is not None:
            partition, crowded, spec_ids = result
            clock.add("FACES_NATIVE", started)
            return finish_region(prepared, skeleton, partition, crowded, spec_ids), None
        clock.add(f"FACES_REFERENCE_REQUIRED: {face_operand.face_status}", started)
        started = time.perf_counter()
    partition, crowded = build_faces_traced(report.polygon, skeleton, work_budget)
    clock.add("FACES", started)
    return finish_region(prepared, skeleton, drop_wall_faces(partition, report), crowded), None


def _preparation_outcome(
    regions: tuple[PreparedRegionV1, ...],
) -> tuple[ConveyorOutcome, str]:
    """Первый неудавшийся регион называет ступень; исход ступени лежит при нём.

    Порядок проверок совпадает с порядком ступеней, и другого быть не может:
    скелет без полигона не строится, грани без скелета — тоже.
    """

    for region in regions:
        if region.bridge_outcome is not BridgeOutcome.EXACT:
            return (
                ConveyorOutcome.BRIDGE_DID_NOT_MAP,
                f"{region.region_id}: {region.bridge_outcome.value}",
            )
        if region.skeleton_outcome is not SkeletonOutcome.EXACT:
            return (
                ConveyorOutcome.SKELETON_DID_NOT_CLOSE,
                f"{region.region_id}: {region.skeleton_outcome}",
            )
        if region.face_outcome is not FaceOutcome.EXACT:
            # Причина отказа живёт в `partition.detail` (числом, а не словом); без неё
            # хост видел только имя исхода, и диагноз приходилось восстанавливать.
            detail = "" if region.partition is None else region.partition.detail
            return (
                ConveyorOutcome.FACES_DID_NOT_ASSEMBLE,
                f"{region.region_id}: {region.face_outcome}"
                + (f"; {detail}" if detail else ""),
            )
    return ConveyorOutcome.EXACT, ""


def _law_counters(reading: _ArrivalLawsV1) -> Counters:
    """Всё, что известно про законы и вееры, ДО первого региона.

    Переживает любой поздний отказ: «законы были рациональны», «законы спасены
    масштабом» и «веер отклонён» лечатся по-разному, и без счётчика поздний
    отказ унёс бы это различение с собой.

    ТРИ СЧЁТЧИКА НА ТРИ СУДЬБЫ ВОГНУТОЙ ВЕРШИНЫ, и сумма их равна числу угловых
    спек плана: веер посеян (`RATIONAL_VERTEX_FANS`), профиль выбрал `k = 0`
    (`MITERED_CORNERS` — законный митр), веер потребовался и не записался
    (`DEGRADED_MITER_CORNERS` — митр вынужденный). Свести последние два в один
    было бы нельзя ни при какой экономии: первый есть ответ продукта, второй —
    его отсутствие, и различает их только имя.

    Счёт деградаций стоит на ДОМЕННОМ чтении, а не на сумме по регионам, хотя
    сама запись лежит в регионе. Причина арифметическая: вееры выводятся один раз
    на домен, и сумма по регионам умножила бы одну вершину на число регионов.
    """

    return (
        ("CONVEYOR_ARRIVAL_LAWS", len(reading.laws)),
        ("CONVEYOR_RESCALED_ARRIVAL_LAWS", reading.rescaled_count),
        ("CONVEYOR_RATIONAL_VERTEX_FANS", len(reading.fans)),
        ("CONVEYOR_DEGRADED_MITER_CORNERS", len(reading.degraded_corners)),
        ("CONVEYOR_MITERED_CORNERS", reading.mitered_corner_count),
        ("CONVEYOR_BOUND_FAN_DIRECTIONS", reading.bound_direction_count),
        (
            "CONVEYOR_FAN_SUPPORTS",
            sum(len(fan.supports) for fan in reading.fans),
        ),
    ) + (
        (("CONVEYOR_EXACT_LIMIT_LIFTED_FANS", reading.exact_limit_lifted_count),)
        if reading.exact_limit_lifted_count
        else ()
    ) + (
        (("CONVEYOR_BINDING_NOISE_LAW_REFUSED", reading.noise_law_refused_count),)
        if reading.noise_law_refused_count
        else ()
    ) + (
        (("CONVEYOR_CANONICAL_FAN_RAYS_FANS", reading.canonical_rays_fan_count),)
        if reading.canonical_rays_fan_count
        else ()
    ) + (
        (
            (
                "CONVEYOR_CANONICAL_FAN_RAYS_LAW_REFUSED",
                reading.canonical_rays_refused_count,
            ),
        )
        if reading.canonical_rays_refused_count
        else ()
    ) + (
        (
            (
                "CONVEYOR_FAN_NARROW_BAND_REFUSED",
                reading.narrow_band_refused_count,
            ),
        )
        if reading.narrow_band_refused_count
        else ()
    ) + (
        (("CONVEYOR_FOLD_MITERED_CORNERS", reading.fold_mitered_count),)
        if reading.fold_mitered_count
        else ()
    ) + reading.density_zero_counters


def _preparation_counters(
    regions: tuple[PreparedRegionV1, ...],
    reading: _ArrivalLawsV1,
    lattice: GridSpecV1,
) -> Counters:
    return _law_counters(reading) + (
        ("CONVEYOR_DOMAIN_REGIONS", len(regions)),
        ("CONVEYOR_LATTICE_SCALE", lattice.scale),
        (
            "CONVEYOR_FAN_EDGES",
            sum(item.bridge.fan_edge_count for item in regions),
        ),
        ("CONVEYOR_DOMAIN_EDGES", sum(item.bridge.edge_count for item in regions)),
        (
            "CONVEYOR_SOURCE_EDGES",
            sum(item.bridge.matched_edge_count for item in regions),
        ),
        ("CONVEYOR_WALL_EDGES", sum(item.wall_edge_count for item in regions)),
        (
            "CONVEYOR_AMBIGUOUS_OWNER_EDGES",
            sum(len(item.ambiguous_owner_spans) for item in regions),
        ),
        (
            "CONVEYOR_WEIGHTED_SOURCE_EDGES",
            sum(item.bridge.weighted_edge_count for item in regions),
        ),
        (
            "CONVEYOR_SKELETON_NODES",
            sum(
                (skeleton.node_count if hasattr(skeleton, "node_count") else len(skeleton.nodes))
                for item in regions if (skeleton := item.skeleton) is not None
            ),
        ),
        (
            "CONVEYOR_FACES",
            sum(
                0 if item.partition is None else len(item.partition.faces)
                for item in regions
            ),
        ),
    ) + _crowded_counters(regions) + wall_creep_counters(regions)


def _crowded_counters(regions: tuple[PreparedRegionV1, ...]) -> Counters:
    """Счётчики ветки `crowded` по всем регионам; пусты, пока ветка не входилась.

    Пустота намеренна: структурные счётчики подготовки заморожены тестами и
    воротами равенства ответа, и нули у каждого из доменов, где ветка не
    срабатывает, сдвинули бы все ради одного.
    """

    traces = [
        item.crowded_chains
        for item in regions
        if item.crowded_chains is not None
    ]
    return CrowdedChainsV1(
        sum(item.faces for item in traces),
        sum(item.paths for item in traces),
        sum(item.combinations for item in traces),
        sum(item.selected for item in traces),
    ).counters()


@with_native_preparation
@shared_per_transaction()  # CORNER_FOLD_SHARED_PER_SNAPSHOT_V1: the corner fold doors of one preparation share their measures, and only it
def prepare_conveyor(
    snapshot: AnalysisSnapshotV1,
    request: DecalRequestV1,
    *,
    patch_domain_id: PatchDomainId | None = None,
    work_budget: ExactWorkBudgetV1 | None = None,
    dense_hydration: bool = False,
    snapshot_issues: tuple | None = None,
) -> ConveyorPreparationV1:
    """Alpha-независимая подготовка очереди для домена плана.

    `snapshot_issues` - готовая проверка ЭТОГО снапшота под допуском ЭТОГО запроса (как у `compile_reference_envelopes`); `None` - считается там.

    `dense_hydration` — эталонная сторона теневой сверки ленивой гидратации.
    Он не меняет ни одного ответа по построению (см. `PositionMemoV1`), и
    ровно это утверждение проверяется прогоном обоих режимов на корпусе и в
    поле. Продуктовый путь его не называет.

    Союз не считается, попарный крой не зовётся, `exact_union` не вызывается ни
    разу.

    Проходятся ВСЕ регионы домена, а не первый: хелпер теста брал
    `domain_regions[0]`, и разница была невидима, то есть непроверяема. Сколько
    их на самом деле — ИЗМЕРЕНО, и ответ сильнее фикстуры:
    `SparsePatchDomainGeometryV1.domain_regions` возвращает РОВНО ОДИН регион
    по построению, а при нескольких внешних петлях отказывает
    `REFERENCE_INPUT_CONTRACT_INVALID`. То есть в v1 второго региона не бывает
    вовсе, и цикл здесь — не запас на будущее, а отсутствие молчаливой
    зависимости от этого контракта. Число регионов лежит счётчиком
    `CONVEYOR_DOMAIN_REGIONS`, и оно на фикстуре равно 1 не случайно.
    """

    clock = _Clock()
    inputs, refusal = _prepare_inputs(snapshot, request, patch_domain_id, clock, snapshot_issues)
    if inputs is None:
        return refusal
    compilation, context, domain, reading, lattice, binding_residual = inputs
    laws = reading.laws
    # Всё, что уже известно про законы и вееры, переживает любой поздний отказ.
    law_counters: Counters = _law_counters(reading)
    budget = _domain_work_budget(work_budget, compilation)

    prepared_regions: list[PreparedRegionV1] = []
    regions_to_prepare = (domain,) if getattr(domain, "native_region_owner", None) is not None else domain.domain_regions
    for region in regions_to_prepare:
        try:
            arguments = (region, reading, lattice, binding_residual, clock, budget, dense_hydration)
            prepared, issue = _prepare_region(*arguments)
            if needs_creeping_walls(prepared):  # WALL_CREEP_V1: неподвижные стены не закрылись
                prepared, issue = _prepare_region(*arguments, creeping_walls=True)
            if needs_hole_channels(prepared):  # HOLE_CHANNEL_V1: и ползущие стены не закрыли домен с дырами
                prepared, issue = _prepare_region(*arguments, creeping_walls=True, hole_channels=True)
        except ExactCanonicalizationWorkBudgetExhausted as exhausted:
            # Строки времени у этого отказа нет намеренно: `_prepare_region`
            # ставит её сама на выходе, а выхода тут не было. Ноль секунд был
            # бы измерением, которого не делали, — а расход НАЗВАН счётчиками
            # бюджета ниже, и он воспроизводим, в отличие от секунды.
            return _refused(
                ConveyorOutcome.EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED,
                str(exhausted),
                clock,
                law_counters + budget.counters(),
            )
        if prepared is None:
            return _refused(
                ConveyorOutcome.DOMAIN_POINT_IS_NOT_RATIONAL,
                issue or "",
                clock,
                law_counters,
            )
        prepared_regions.append(prepared)

    regions = tuple(prepared_regions)
    outcome, detail = _preparation_outcome(regions)
    return ConveyorPreparationV1(
        outcome=outcome,
        regions=regions,
        lattice=lattice,
        law_names=tuple(law.name for law in laws),
        # Счётчики подготовки — утверждение о ГЕОМЕТРИИ домена, и три теста
        # фиксируют их состав целиком. Работа бюджета туда не идёт: цена и
        # геометрия — разные величины, и слить их значило бы привязать
        # замороженное утверждение о домене к закону оплаты. Расход доступен
        # через `work_budget`, а на отказе — ещё и в счётчиках и в детали.
        counters=_preparation_counters(regions, reading, lattice),
        timings=clock.timings(),
        detail=detail,
        compilation=compilation,
        context=context,
        domain=domain,
        requested_alpha=normalize_requested_alpha(request.requested_alpha),
        work_budget=budget,
        contact_memo=ContactCandidatesMemoV1(),
        materialize_memo=MaterializeMemoV1(),
    )


def _domain_work_budget(
    work_budget: ExactWorkBudgetV1 | None,
    compilation,
) -> ExactWorkBudgetV1:
    """Бюджет транзакции домена: свой, если вызывающий назвал, иначе штатный.

    Идентичность домена кладётся в бюджет ЗДЕСЬ и один раз: отказ обязан
    называть, у какого домена кончилась работа, а ниже по конвейеру эта
    идентичность уже не видна — там только полигон на решётке.
    """

    if work_budget is not None:
        return work_budget.at_stage("PREPARE")
    domain_id = ""
    if compilation is not None:
        domain_id = str(compilation.plan_key.patch_domain_id)
    return exact_work_budget(stage="PREPARE", domain_id=domain_id)


def _density_transaction_memo(request):
    return (
        _DensityExactMemo()
        if request.angular_profile_selection_policy_id
        is AngularProfileSelectionPolicyId.HUBER_EMANATED_COUNT_DENSITY_A_V1
        else None
    )


def _prepare_inputs(snapshot, request, patch_domain_id, clock: _Clock, snapshot_issues=None):
    """Всё, что нужно очереди до первого региона: план, домен, законы, решётка.

    Вынесено из `prepare_conveyor` не ради красоты, а потому что ступеней тут
    пять и каждая со своим именованным отказом; вместе с циклом по регионам
    функция перевалила объявленный предел в 120 строк. Предел — храповик, и
    поднимать его вместо разбиения значило бы менять правило под код.

    Возвращает либо `(inputs, None)`, либо `(None, отказ)`. Два значения, а не
    исключение: отказ здесь — обычный ответ подготовки, несущий тайминги и
    счётчики, а не аварийная ситуация.
    """

    density_exact_memo = _density_transaction_memo(request)
    started = time.perf_counter()
    compiled = compile_reference_envelopes(snapshot, request, patch_domain_id, _density_exact_memo=density_exact_memo, snapshot_issues=snapshot_issues)
    clock.add("PLAN_COMPILE", started)
    compilation = compiled.compilation
    if compilation is None:
        return None, _refused(
            ConveyorOutcome.PLAN_IS_NOT_COMPILED, compiled.outcome.value, clock
        )

    started = time.perf_counter()
    frame, payload_diagnostics = settled_geometry_payload(
        compilation.analysis_snapshot,
        compilation.plan_key.patch_domain_id,
        density_bounded=(
            request.angular_profile_selection_policy_id
            is AngularProfileSelectionPolicyId.HUBER_EMANATED_COUNT_DENSITY_A_V1
        ),
        density_exact_memo=density_exact_memo,
    )
    if frame is None:
        clock.add("DOMAIN_BUILD", started)
        return None, _refused(
            ConveyorOutcome.DOMAIN_FRAME_IS_UNAVAILABLE,
            payload_diagnostics[0].outcome.value,
            clock,
        )
    try:
        context = GeometryContext.build(
            compilation,
            frame,
            density_exact_memo=density_exact_memo,
        )
        seal_angular_support_cache(context)
        domain = build_domain_geometry(context)
    except ReferenceGeometryError as exc:
        clock.add("DOMAIN_BUILD", started)
        return None, _refused(
            _geometry_refusal_outcome(exc), _geometry_refusal_detail(exc), clock
        )
    clock.add("DOMAIN_BUILD", started)
    if getattr(domain, "native_region_owner", None) is None and not domain.domain_regions:
        return None, _refused(
            ConveyorOutcome.DOMAIN_HAS_NO_REGIONS,
            str(compilation.plan_key.patch_domain_id),
            clock,
        )

    started = time.perf_counter()
    try:
        reading = _arrival_laws(context)
    except ReferenceGeometryError as exc:
        clock.add("ARRIVAL_LAWS", started)
        return None, _refused(
            _geometry_refusal_outcome(exc), _geometry_refusal_detail(exc), clock
        )
    clock.add("ARRIVAL_LAWS", started)
    if reading.detail is not None:
        return None, _refused(
            ConveyorOutcome.ARRIVAL_LAW_IS_NOT_RATIONAL, reading.detail, clock
        )
    law_counters: Counters = _law_counters(reading)
    if not reading.laws:
        return None, _refused(
            ConveyorOutcome.NO_STRIP_SOURCE_IN_THE_PLAN,
            str(compilation.plan_key.patch_domain_id),
            clock,
            law_counters,
        )

    started = time.perf_counter()
    try:
        verify_evaluation_geometry_binding(
            compilation.evaluation_geometry_binding,
            compilation,
            frame,
        )
        lattice = evaluation_geometry_lattice(
            frame,
            compilation.evaluation_geometry_binding,
        )
    except EvaluationGeometryBindingInvalid:
        clock.add("CHART_LATTICE", started)
        return None, _refused(
            ConveyorOutcome.DOMAIN_GEOMETRY_REFUSED,
            "REFERENCE_EVALUATION_GEOMETRY_BINDING_INVALID",
            clock,
            law_counters,
        )
    clock.add("CHART_LATTICE", started)
    if lattice is None:
        return None, _refused(
            ConveyorOutcome.CHART_LATTICE_IS_NOT_DECLARED,
            type(frame).__name__,
            clock,
            law_counters,
        )
    binding_residual = evaluation_geometry_binding_residual(
        frame, compilation.evaluation_geometry_binding
    )
    return (
        compilation,
        context,
        domain,
        reading,
        lattice,
        binding_residual,
    ), None


def _geometry_refusal_detail(exc: ReferenceGeometryError) -> str:
    """Имя исхода и причина отказа геометрии: одно имя исхода владельцу не называет, какой предикат не доказан."""

    reason = " ".join(str(exc).split())
    return f"{exc.outcome.value}: {reason[:240]}" if reason else exc.outcome.value


def _geometry_refusal_outcome(
    exc: ReferenceGeometryError,
) -> ConveyorOutcome:
    if exc.outcome is ReferenceOutcome.DENSITY_SEALED_FAN_INVALID:
        return ConveyorOutcome.DENSITY_SEALED_FAN_INVALID
    return ConveyorOutcome.DOMAIN_GEOMETRY_REFUSED


def _instance_ids_by_spec(
    prepared: ConveyorPreparationV1, alpha_value: LocalLengthV1
) -> tuple[dict[str, str] | None, str]:
    """Имена экземпляров по эффективной ширине после ограничения фронта.

    В сертифицированном интервале источник покрытия переиспользует доказанные
    ограничения. На промахе резолвер вычисляет их и передаёт записи сертификату.
    """

    source = current_coverage_source()
    provided = None if source is None or not hasattr(source, "instance_ids") else source.instance_ids(prepared, alpha_value)
    if provided is not None:
        return provided
    recording = source is not None and hasattr(source, "record_names")
    if (resident := resident_strip_names(prepared, alpha_value, source if recording else None)) is not None:  # else the reference below
        return resident, ""
    trace: list | None = [] if recording else None
    resolutions, _ = resolve_component_alphas(
        prepared.context, alpha_value, prepared.domain, prepared.contact_memo, trace
    )
    owner = getattr(prepared, "native_owner", None)
    if owner is not None:
        names, kinds = resolved_strip_names(owner, Fraction(str(alpha_value.value)), resolutions)
        if recording:
            source.record_names(prepared, alpha_value, kinds, trace)
        return names, ""
    names: dict[str, str] = {}
    kinds: dict[str, str | None] = {}
    requested = sp.Rational(str(alpha_value.value)) if recording else None
    for spec in prepared.compilation.envelope_specs:
        if not isinstance(spec, StripEnvelopeSpec):
            continue
        effective = spec_effective_alpha(
            prepared.compilation, spec, resolutions, alpha_value
        )
        if effective is None:
            return None, spec.envelope_spec_id.value
        names[spec.envelope_spec_id.value] = strip_envelope_instance_id(
            spec, effective
        )
        if recording:
            # `None` - эффективная alpha = запрошенная (имя считается на новой ширине); иначе имя укороченной спеки (константа).
            kinds[spec.envelope_spec_id.value] = None if effective == requested else names[spec.envelope_spec_id.value]
    if recording:
        source.record_names(prepared, alpha_value, kinds, trace)
    return names, ""


def _region_coverage(
    region: PreparedRegionV1,
    lattice_alpha: Fraction,
    instance_ids: dict[str, str],
    work_budget: ExactWorkBudgetV1 | None = None,
    store: dict | None = None,
) -> ConveyorRegionCoverageV1:
    # Цена покрытия региона - функция региона и alpha, а не процесса: память канонизации внутри холодная (как после сброса на границе
    # домена у хоста), память вызывающего возвращается нетронутой.
    with isolated_factorization_memory():
        covered = backend.covered_at(region.partition, lattice_alpha, work_budget, store)
    spec_ids = getattr(region, "face_spec_ids", None)
    if spec_ids is None:
        owner_names = dict(region.owner_by_edge)
        spec_ids = tuple(owner_names.get(face.owner, "") for face in covered.faces)
    elif not covered.faces:
        spec_ids = ()
    faces = tuple(
        ConveyorFaceCoverageV1(
            region_id=region.region_id,
            owner=face.owner,
            envelope_spec_id=spec_id,
            envelope_instance_id=instance_ids.get(spec_id),
            doubled_area=face.doubled_area,
        )
        for face, spec_id in zip(covered.faces, spec_ids, strict=True)
    )
    return ConveyorRegionCoverageV1(
        region_id=region.region_id,
        outcome=covered.outcome,
        faces=faces,
        doubled_area=covered.doubled_area,
        polygon_doubled_area=covered.polygon_doubled_area,
        wall_spans=region.wall_spans,
        contours=covered.faces,
    )


# Типы alpha, объявленные входом. Список тот же, что у
# `evaluate_reference_raw_coverage`, и совпадение не случайно: два входа ядра,
# принимающие alpha по-разному, разошлись бы на первом же хосте.
DECLARED_ALPHA_TYPES = (LocalLengthV1, Decimal, int, str)

_ALPHA_CONTRACT = (
    "alpha объявлена ДЕСЯТИЧНОЙ: LocalLengthV1, Decimal, int или str "
    '(и None — взять alpha запроса). Дробь со знаменателем вида 2^a*5^b '
    'передаётся строкой без потерь: conveyor_coverage(prepared, "0.25").'
)


def _require_declared_alpha(alpha) -> None:
    """Тип alpha проверяется НА ГРАНИЦЕ, и отказ носит имя.

    Без этой проверки `Fraction(1, 4)` уходил вглубь и падал голым
    `decimal.InvalidOperation` из `Decimal(str(alpha))` — трассой про
    десятичный модуль вместо ответа про контракт. Соседний `coverage_at` в
    этом же пакете `Fraction` принимает, поэтому контраст тем более обязан
    объясняться сам, а не через чтение стека.

    `Fraction` и `float` отвергаются по ОДНОЙ причине, и она не в удобстве:
    оба переводятся в `Decimal` с молчаливой подменой значения, а дальше ядро
    считает ТОЧНО — то есть точно не то число, которое имел в виду
    вызывающий. У дроби подмена от округления, у double — от того, что его
    десятичная запись не равна ему самому.
    """

    if alpha is None or isinstance(alpha, DECLARED_ALPHA_TYPES):
        return
    if isinstance(alpha, Fraction):
        reason = (
            "перевод произвольной дроби в Decimal округляет: 1/3 стало бы "
            "двадцатью восемью девятками, и расхождение с эталонным путём "
            "было бы тихим"
        )
    elif isinstance(alpha, float):
        reason = (
            "double не равен своей десятичной записи: 0.1 есть "
            "0.1000000000000000055511151231257827, а Decimal(str(0.1)) — "
            "ровно 1/10, то есть ДРУГОЕ число, и считаться дальше оно будет "
            "точно"
        )
    else:
        reason = "перевод в Decimal для этого типа не объявлен"
    raise TypeError(
        f"{type(alpha).__name__} не принимается как alpha: {reason}. "
        f"{_ALPHA_CONTRACT}"
    )


def _declared_alpha(alpha) -> LocalLengthV1:
    """alpha объявленного типа и читаемого значения, либо именованный отказ.

    Неразбираемая строка — тот же случай, что и чужой тип: `Decimal("шире")`
    бросает `InvalidOperation`, и на границе это снова трасса про десятичный
    модуль вместо ответа про контракт.
    """

    _require_declared_alpha(alpha)
    try:
        return normalize_requested_alpha(alpha)
    except (ArithmeticError, ValueError) as exc:
        raise ValueError(
            f"alpha {alpha!r} не читается десятичной записью ({exc}). "
            f"{_ALPHA_CONTRACT}"
        ) from exc


def requested_alpha_fraction(alpha: LocalLengthV1 | Decimal | int | str) -> Fraction:
    """alpha (метры) точной дробью - ТА ЖЕ величина, что берёт `conveyor_coverage`; ошибки типа и записи - те же, что у него."""

    return Fraction(str(_declared_alpha(alpha).value))


def _empty_coverage(
    outcome: ConveyorOutcome,
    detail: str,
    prepared: ConveyorPreparationV1,
    alpha: Fraction,
    lattice_alpha: Fraction,
    clock: _Clock,
    work_budget: ExactWorkBudgetV1 | None = None,
) -> ConveyorCoverageV1:
    return ConveyorCoverageV1(
        outcome=outcome,
        alpha=alpha,
        lattice_alpha=lattice_alpha,
        regions=(),
        doubled_area=SqrtSumV1.zero(),
        polygon_doubled_area=0,
        preparation=prepared,
        counters=(),
        timings=clock.timings(),
        detail=detail,
        work_budget=work_budget,
    )


def _coverage_refusal(prepared, alpha: Fraction) -> tuple[ConveyorOutcome, str] | None:
    """`(исход, деталь)`, если покрытие спрашивать нельзя, иначе `None`.

    Подготовка не `EXACT` - покрывать нечего. Домен покрыт картой-полосой, а alpha (метры) больше её досягаемости -
    стена досягаемости усекла бы фронт: отказ, а не усечённое покрытие. У карты целого патча (и у целого кольца,
    разрезанного по пути) стены досягаемости нет.
    """

    if prepared.outcome is not ConveyorOutcome.EXACT:
        return ConveyorOutcome.PREPARATION_IS_NOT_EXACT, prepared.outcome.value
    certificate = getattr(getattr(prepared.context, "frame", None), "planarity_certificate", None)
    if type(certificate) is not DevelopableBandChartCertificateV1 or not band_is_reach_limited(certificate):
        return None
    reach = Fraction(certificate.reach_cap.numerator, certificate.reach_cap.denominator)
    if alpha <= reach:
        return None
    return (
        ConveyorOutcome.REQUEST_ALPHA_EXCEEDS_CHART_REACH,
        f"alpha={float(alpha):.6g} m is beyond the chart reach cap {float(reach):.6g} m of the band chart",
    )


def conveyor_coverage(
    prepared: ConveyorPreparationV1,
    alpha: LocalLengthV1 | Decimal | int | str | None = None,
) -> ConveyorCoverageV1:
    """Покрытие домена очередью к моменту alpha на готовом разбиении.

    `alpha=None` берёт alpha запроса, ту же, что видела подготовка. Alpha
    переводится в единицы решётки умножением на `lattice.scale`: полигон
    привязан к ней, поэтому и время фронта считается в её единицах.

    Тип alpha — тот же, что у `evaluate_reference_raw_coverage`, и ни
    `Fraction`, ни `float` в него намеренно не входят: оба переводятся в
    `Decimal` с молчаливой подменой значения. Проверка стоит на границе и
    отвечает `TypeError`, называющим контракт (`_require_declared_alpha`), —
    голой трассы из `decimal` здесь быть не должно, тем более что соседний
    `coverage_at` в этом же пакете `Fraction` принимает.
    """

    clock = _Clock()
    if alpha is None:
        alpha_value = prepared.requested_alpha
    else:
        alpha_value = _declared_alpha(alpha)
    alpha_fraction = (
        Fraction(0) if alpha_value is None else Fraction(str(alpha_value.value))
    )
    scale = 1 if prepared.lattice is None else prepared.lattice.scale
    lattice_alpha = alpha_fraction * scale

    refusal = _coverage_refusal(prepared, alpha_fraction)
    if refusal is not None:
        return _empty_coverage(*refusal, prepared, alpha_fraction, lattice_alpha, clock)

    started = time.perf_counter()
    instance_ids, issue = _instance_ids_by_spec(prepared, alpha_value)
    clock.add("EFFECTIVE_ALPHA", started)
    if instance_ids is None:
        return _empty_coverage(
            ConveyorOutcome.SHARED_ENVELOPE_MIXED_ALPHA_UNPROVEN,
            issue,
            prepared,
            alpha_fraction,
            lattice_alpha,
            clock,
        )

    started = time.perf_counter()
    # Каждое покрытие начинается с КОПИИ состояния подготовки: сама подготовка (в кэше сессии, в пикле воркера) не меняется, поэтому цена
    # вычисления не зависит ни от числа прежних вычислений на ней, ни от того, где (родитель, воркер) оно идёт.
    budget = None if prepared.work_budget is None else prepared.work_budget.forked("COVERAGE")
    try:
        store = None if prepared.contact_memo is None else prepared.contact_memo.entries
        regions = tuple(
            _region_coverage(region, lattice_alpha, instance_ids, budget, store)
            for region in prepared.regions
        )
    except ExactCanonicalizationWorkBudgetExhausted as exhausted:
        clock.add("COVERAGE_CLIP", started)
        return _empty_coverage(
            ConveyorOutcome.EXACT_CANONICALIZATION_WORK_BUDGET_EXHAUSTED,
            str(exhausted),
            prepared,
            alpha_fraction,
            lattice_alpha,
            clock,
            budget,
        )
    clock.add("COVERAGE_CLIP", started)

    total = SqrtSumV1.zero()
    for region in regions:
        total = total + region.doubled_area
    refused = tuple(
        region
        for region in regions
        if region.outcome is not CoverageOutcome.EXACT
    )
    outcome = (
        ConveyorOutcome.EXACT
        if not refused
        else ConveyorOutcome.COVERAGE_DID_NOT_CLOSE
    )
    return ConveyorCoverageV1(
        outcome=outcome,
        alpha=alpha_fraction,
        lattice_alpha=lattice_alpha,
        regions=regions,
        doubled_area=total,
        polygon_doubled_area=sum(
            region.polygon_doubled_area for region in regions
        ),
        preparation=prepared,
        counters=(
            ("CONVEYOR_COVERED_REGIONS", len(regions)),
            (
                "CONVEYOR_COVERED_FACES",
                sum(len(region.faces) for region in regions),
            ),
            ("CONVEYOR_COVERAGE_TERMS", len(total.terms)),
            (
                "CONVEYOR_NAMED_OWNERS",
                sum(
                    1
                    for region in regions
                    for face in region.faces
                    if face.envelope_instance_id
                ),
            ),
            (
                "CONVEYOR_WALL_EDGES",
                sum(len(region.wall_spans) for region in regions),
            ),
        ),
        timings=clock.timings(),
        detail="" if not refused else refused[0].outcome.value,
        work_budget=budget,
    )


def evaluate_conveyor_coverage(
    snapshot: AnalysisSnapshotV1,
    request: DecalRequestV1,
    *,
    alpha: LocalLengthV1 | Decimal | int | str | None = None,
    patch_domain_id: PatchDomainId | None = None,
) -> ConveyorCoverageV1:
    """Обе ступени подряд, для вызывающего, которому кэш не нужен.

    Разрез при этом не исчезает: `prepare_conveyor` остаётся отдельным входом
    именно потому, что стоит 53 мс против 7 мс у покрытия, и хост, считающий
    несколько alpha на одном домене, платит подготовку один раз.

    Тип alpha проверяется ДО подготовки, а не внутри неё. Иначе неверный тип
    стоил бы 53 мс на скелет, который заведомо будет выброшен, — и хост,
    перебирающий alpha в цикле, платил бы за каждую свою опечатку полную
    подготовку.
    """

    _require_declared_alpha(alpha)
    return conveyor_coverage(
        prepare_conveyor(snapshot, request, patch_domain_id=patch_domain_id),
        alpha,
    )
