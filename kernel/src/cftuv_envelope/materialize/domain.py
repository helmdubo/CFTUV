"""`materialize_domain`: покрытие домена очереди -> `GeometryBatchV1`.

Ключ исполнения — ВЕСЬ домен: все источники и все регионы считаются вместе
(AGENTS.md, п.2 envelope-ядра). Материализации по одной цепи с последующей
сшивкой здесь нет: слияние, станции, вершины и цепи берут грани всего домена.

Стадии (каждая под именем в `timings`, под ОДНИМ бюджетом точной работы
`stage="MATERIALIZE"`):

1. допуск (`admit`): покрытие `EXACT`, плоскость, UV-закон — три отказа до работы;
2. таблица станций (`stations`): `s0` по цепям, пробеги, углы петель;
3. контуры и слияние (`coalesce`): ТОТ ЖЕ код, что у отладочной картинки, но
   с другим ответом на потерю: каждая грань покрытия учтена (`FaceMatchV1`), и
   любая потеря — именованный отказ `COVERAGE_FACE_LOST` (картинке пропавшая
   грань — нерисованный кусок, мешу — дыра, которую не видит ни валидатор, ни
   аудит сетки); площадь слитых граней региона сверяется с площадью его
   покрытия точно;
4. кадры (`frames`): огибающая и система `(s, r)` каждой слитой грани;
5. вершины, факты `(s, r)`, UV (`assemble`, `uv_law`): точно, одно округление;
6. тесселяция (`tessellate`): отсечение ушей, сумма площадей — точное равенство;
   под `QUAD_STRIPS_V1` строго выпуклый четырёхугольник ленты остаётся одной
   гранью (веера, невыпуклые и слитые пробеги — треугольники, и каждый такой
   случай назван счётчиком); под `PLANAR_POLYGONS_V1` слитый пробег режется по
   перекладинам обратно в грани рёбер-источников, а лента на точной плоскости
   остаётся одним многоугольником любой длины, выпуклым или нет, если контур
   прост и UV в нём аффинен по положению на карте (`PLANAR_AFFINE_UV_POLYGON_V1`,
   точно; иначе отсечение ушей под своим счётчиком), веера — треугольники;
7. подъём вершин (по одному разу) и закон `QUAD_IN_ONE_SOURCE_TRIANGLE_V1`
   (`settle_topology`): четырёхгранья, лёгшие на разные треугольники источника
   либо смещаемые по разным нормалям (развёртка), режутся каноническим `fan_out`,
   чтобы не выдать непланарную грань;
8. под `SILHOUETTE_TOPOLOGY_V1` — пост-проход `silhouette` (после положения вершин, до цепей и дайджестов): ребро между
   гранями одного региона в одной плоскости с точно аффинной UV (в допуске запроса) и вершина на прямой, не лежащая на цепи
   источника или стены, растворяются; цепи батча строятся по кольцам итоговых граней, а ребро между регионами с равными
   фактами `(s, r)` не интерфейс (числа — `MATERIALIZE_SILHOUETTE_*`; остальные законы топологии побитово прежние). Вершины цепей
   источника и стены решает план станций цепей (`CHAIN_STATION_PLAN_V1`, компиляция): резка по граням не режет по инертным рёбрам
   `FREE`-вершин (`clip`, `_inert_pairs`), а проход растворяет сами `FREE`-вершины (`MATERIALIZE_STATION_PLAN_*`);
9. сборка, валидация `validate_geometry_batch`, дайджесты.

Исход всегда назван (`MaterializationOutcome`). Бюджет кончился — именованный
`EXACT_WORK_BUDGET_EXHAUSTED`, а не зависание; батч не прошёл валидатор —
`BATCH_DID_NOT_VALIDATE` с пересчётом замечаний в `detail`. Отказ несёт числа,
которые стадии успели посчитать (`counters`): отказ без чисел не отличить от
«не дошли».

Каждая материализация считается с ХОЛОДНОЙ памятью канонизации, поэтому статьи
`EXACT_WORK_*` — свойство входа, а не истории процесса. Резка (`clip`) идёт через точную
память по содержимому её входа (`clip_memo`): попавшая резка воспроизводит цену и записи
памяти канонизации промаха, поэтому и `EXACT_WORK_*`, и всё остальное те же; как резка
получена, говорит метка `MaterializationV1.clip_memo` (не ответ).

ВСЁ ПИКЛИТСЯ: результат — замороженные записи из чисел, строк и множеств, а
вход (`prepared`, `coverage`) воркер пула держит у себя, поэтому вызов можно
делать прямо в воркере после покрытия.
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field, replace
from fractions import Fraction
from hashlib import sha256
from typing import NamedTuple

from .. import backend
from .._chain_station import chain_station_plans, free_vertices, inert_face_pairs
from ..canonical import sealed_geometry_batch
from ..codec import canonical_json_bytes
from ..contracts.geometry_batch import (
    GEOMETRY_BATCH_SCHEMA_V1,
    DecalTopologyLawV1,
    GeometryDiagnosticSeverity,
    GeometryDiagnosticV1,
)
from ..contracts.metric import AffineChartOrientationV1, DevelopableBandChartCertificateV1, NearPlanarLiftLawV1
from ..exact_sqrt_sum import (
    ExactCanonicalizationWorkBudgetExhausted,
    SqrtSumV1,
    exact_work_budget,
)
from ..ids import GeometryDiagnosticId, LineageId
from ..outcomes import NamedOutcome
from ..reference.native_exact import ExactScalarTextCanonUnsupported
from ..reference.density_shell_events import density_shell_materialization_facts
from .admit import MaterializationOutcome, PlanarityKind, admit_domain
from .audit import batch_shape_counters
from .assemble import Layout, assemble_batch, lift_vertices, settle_topology
from .batch_readers import batch_readers
from .chord_station import station_chord_vertices
from .clip import cut_domain, piece_triangles
from .clip_cells import CLIP_DIAGONAL_CHORD_BUDGET, chord_budget
from .coalesce import FaceMatchV1, MergeStatsV1
from .coalesce import match_region_faces, merge_same_chain_faces, region_contours
from .frames import MaterializationRefusal, resolve_frame
from .interval import alpha_interval, coverage_interval
from .lift import plane_lift_of
from .mesh import RUNG_CHORD_STATIONS, RUNG_STATIONS_CONSUMED_PIECE, RUNG_STATIONS_FROM_CHAIN_VERTEX, canonical_triangles, exact_mesh
from .memo import memo_enabled, memo_of
from .offset_normal import OFFSET_NORMAL_LAW, OFFSET_REFERENCE_METRES, offset_normals_digest
from .parametric import capture_inputs, certificate_of
from .lift_surface import surface_lift_of
from .silhouette import SilhouetteInputV1, apply_silhouette
from .source_lift import (
    host_positions_of,
    lift_source_vertices,
    rebind_offset_normals,
    settle_emitted_faces,
    source_step_of,
)
from .stations import (
    SKIP_JOIN_BEND_BEYOND_QUARTER_TURN,
    SKIP_JOIN_CORNER_NOT_ADJACENT,
    SKIP_JOIN_WITHDRAWN_AT_STATION_CONFLICT,
    chain_station_table,
    junction_to_withdraw,
    shared_region_loops,
    source_chain_by_span,
)
from .uv_law import UV_DIRECT_STRIP_V1, UV_UNIFORM_TRIM_FAN_V1
from .uv_phase import station_basis
from .uv_straighten import map_straight_uv
from .uv_uniform import UniformUvRefusal, build_uniform_plan, map_uniform_uv, plan_from_context

MATERIALIZER_CONTRACT = "cftuv.envelope.materializer.v1"

#: CHORD_BUDGET_FROM_OFFSET_V1: допуск глубины хорды запроса (нанометры) и число планов станций цепей, посчитанных под ним (только у закона
#: силуэта - остальные законы планов не читают); только у запроса, чей допуск не опорный (у опорного счётчиков нет, и ответ побитово прежний).
#: Взяты ли планы из памяти подготовки, говорит метка `MaterializationV1.station_memo`, а не счётчик: счётчик - ответ, память - история процесса.
CHORD_BUDGET_NM = "MATERIALIZE_CHORD_BUDGET_NM"
STATION_PLANS_AT_REQUEST_BUDGET = "MATERIALIZE_STATION_PLANS_AT_REQUEST_BUDGET"


def _request_chord(request) -> Fraction:
    """Допуск глубины хорды запроса (`clip_cells.chord_budget(decal_offset)`); опорный - тот же объект `CLIP_DIAGONAL_CHORD_BUDGET`."""

    return chord_budget(getattr(request, "decal_offset", None))


def _is_reference_chord(chord) -> bool:
    return chord == CLIP_DIAGONAL_CHORD_BUDGET


def _station_plans(prepared, chord) -> frozenset:
    """Планы станций цепей домена под допуском `chord`: опорный - планы компиляции (подготовка их уже несёт), иной - пересчёт на снапшоте
    подготовки, один раз на подготовку и допуск (`memo`, ключ `("station_plans", допуск)`; память ограничена числом записей подготовки).

    Планы читает только материализация (`_inert_pairs`, `_silhouette_input`): покрытие, тик и подготовка их не читают, поэтому смещение
    запроса - поле выходной политики (`admit.OUTPUT_POLICY_FIELDS`), и подготовка у смещений общая.
    """

    if _is_reference_chord(chord):
        return prepared.compilation.chain_station_plans
    snapshot, domain_id = prepared.context.snapshot, prepared.compilation.plan_key.patch_domain_id

    def compute():
        return backend.chain_station_compute(snapshot, domain_id, chain_station_plans, budget=chord)

    memo = memo_of(prepared)
    return compute() if memo is None else memo.remembered(("station_plans", chord), compute, replaceable=True)


def _station_memo(prepared, request, silhouette: bool) -> str:
    """Метка запуска `MaterializationV1.station_memo`: `HIT` - планы станций под допуском запроса уже в памяти подготовки, `MISS` - эта
    материализация их посчитает, `OFF` - памяти нет; пусто - планы под допуском запроса не читаются (опорный допуск либо закон не силуэта)."""

    chord = _request_chord(request)
    if not silhouette or _is_reference_chord(chord):
        return ""
    memo = memo_of(prepared)
    if memo is None or not memo_enabled():
        return "OFF"
    return "MISS" if memo.fetch(("station_plans", chord)) is None else "HIT"


def _chord_counters(prepared, chord, silhouette: bool) -> tuple:
    """Счётчики допуска запроса (`CHORD_BUDGET_NM`, у закона силуэта и `STATION_PLANS_AT_REQUEST_BUDGET`); у опорного допуска пусто.

    Планы читает только закон силуэта (`_inert_pairs`, `_silhouette_input`), и к счётчикам они уже в памяти; у остальных законов счётчик планов не
    пишется, чтобы счёт не заказывал пересчёт, который ответу не нужен."""

    if _is_reference_chord(chord):
        return ()
    nanometres = (CHORD_BUDGET_NM, int(-((-chord * 10**9) // 1)))
    return (nanometres, (STATION_PLANS_AT_REQUEST_BUDGET, len(_station_plans(prepared, chord)))) if silhouette else (nanometres,)


@dataclass(frozen=True, slots=True)
class MaterializationV1:
    """Исход материализации домена: батч либо именованный отказ, с числами."""

    outcome: MaterializationOutcome
    batch: object | None
    detail: str
    counters: tuple[tuple[str, int], ...]
    timings: tuple[tuple[str, float], ...]
    #: Читаемые строки диагностик батча (сами диагностики лежат в нём).
    diagnostics: tuple[str, ...]
    #: sha256 канонических байтов ПОЛНОГО батча (с триангуляцией). Пусто у отказа.
    content_digest: str
    #: Нормаль смещения КАЖДОЙ вершины батча (`vert_key`, единичная нормаль) у домена
    #: развёртки, по закону `offset_normal_law`; у плоского и near-planar домена пусто:
    #: там одна нормаль плоскости на домен. В дайджест батча не входит, поэтому у них свой
    #: `offset_normals_digest` (побитовый sha256 нормалей): писатель хоста сдвигает вершины
    #: меша ими, и без собственного дайджеста сверка прогонов их не видела бы.
    vertex_normals: tuple = ()
    offset_normal_law: str = ""
    offset_normals_digest: str = ""
    #: Закон топологии, КОТОРЫЙ ПРОСИЛИ (и у отказа тоже): поле результата, а не
    #: диагностики и не `contract_versions` батча — те входят в семантический
    #: дайджест, а он тесселяции не видит.
    decal_topology_law: DecalTopologyLawV1 = DecalTopologyLawV1.TRIANGLES_V1
    #: Как получена резка домена (`clip_memo.HIT/MISS/OFF/BYPASS`; пусто — резки нет): метка запуска, как секунды, а не
    #: ответ, поэтому в сравнение не входит и в счётчики ответа не пишется.
    clip_memo: str = field(default="", compare=False)
    #: Как получены планы станций под допуском запроса (`_station_memo`: `HIT/MISS/OFF`; пусто - не читались): метка запуска, как `clip_memo`.
    station_memo: str = field(default="", compare=False)
    #: Материализация шла с `digests=False`: `batch.semantic_digest` — `PENDING_SEMANTIC_DIGEST`, `content_digest` пуст у
    #: материализованного домена. Дайджесты — чистые функции батча: `finalize_digests` считает их те же, что eager-путь.
    digests_deferred: bool = False
    #: ЗАПИСАННЫЕ факты шага ширины (`certify=True`), не ответ и не часть дайджеста: заверенный интервал ширины, внутри которого
    #: структура покрытия и резки домена та же (`interval.AlphaIntervalV1`), и подпись структуры батча по содержанию
    #: (`structure.StructureSignatureV1`). Пусто, когда материализация шла без `certify` и у отказа.
    interval: object | None = field(default=None, compare=False)
    structure: object | None = field(default=None, compare=False)
    #: Интервал ширины ТОЛЬКО по событиям покрытия (`interval.coverage_interval`): внутри него покрытие воспроизводится из шаблона
    #: (`materialize.step`). Записанный факт, как `interval`.
    coverage_bounds: object | None = field(default=None, compare=False)
    #: Аффинный сертификат перетаскивания ширины (`parametric.ParametricCertificateV1`): наклон по ширине каждой вершины и петли UV, причины, по которым его нет. Записанный факт, как `interval`:
    #: ответа не двигает (счётчики, батч, дайджесты те же побитово). Пусто, когда сертификат не заказан (`materialize_domain(parametric=...)`) и у отказа.
    parametric: object | None = field(default=None, compare=False)

    @property
    def is_materialized(self) -> bool:
        return self.outcome is MaterializationOutcome.MATERIALIZED


class _Clock:
    def __init__(self) -> None:
        self.marks: list[tuple[str, float]] = []
        self._started = time.perf_counter()

    def lap(self, stage: str) -> None:
        now = time.perf_counter()
        self.marks.append((stage, now - self._started))
        self._started = now

    def split(self, stage: str, rest: str, rest_seconds: float) -> None:
        """Два отрезка из одного: `rest` - `rest_seconds`, измеренные внутри него (не больше всего отрезка), `stage` - остаток (SHAPED_TAIL_STAGE_CLOCK_V1)."""

        now = time.perf_counter()
        total = now - self._started
        rest_seconds = min(max(rest_seconds, 0.0), total)
        self.marks.append((stage, total - rest_seconds))
        self.marks.append((rest, rest_seconds))
        self._started = now


def _refused(outcome, detail, clock, counters=()) -> MaterializationV1:
    return MaterializationV1(
        outcome=outcome,
        batch=None,
        detail=detail,
        counters=tuple(counters),
        timings=tuple(clock.marks),
        diagnostics=(),
        content_digest="",
    )


def canon_unsupported_refusal(unsupported: ExactScalarTextCanonUnsupported, counters=()) -> MaterializationV1:
    """Отказ домена `EXACT_SCALAR_TEXT_CANON_UNSUPPORTED`: у точной величины нет канонической строки V2 (больше одного члена либо вне поля).

    Исключение называется там, где оно случилось (материализация, шаг ширины); хост получает исход по имени вместо общего `PRODUCTION_DOMAIN_RAISED`.
    Прежней формы `sympy` в ответ не будет: имя события или экземпляра, зависящее от истории процесса, и есть то, от чего канон V2 избавляет.
    """

    return _refused(MaterializationOutcome.EXACT_SCALAR_TEXT_CANON_UNSUPPORTED, str(unsupported), _Clock(), counters)


def _edge_faces(context) -> dict[str, tuple[str, ...]]:
    """`физическое ребро -> исходные грани, его несущие` (по циклам рёбер)."""

    found: dict[str, list[str]] = {}
    for face_id, face in context.source_faces_by_id.items():
        for edge in face.edge_cycle:
            found.setdefault(edge.value, []).append(face_id.value)
    return {edge: tuple(sorted(names)) for edge, names in found.items()}


def _diagnostics(
    prepared,
    table,
    planarity,
    lines,
    lift_law: NearPlanarLiftLawV1 = NearPlanarLiftLawV1.CERTIFIED_PLANE_V1,
    lift_note: str = "",
    gap_note: str = "",
    sourced=None,
    clip_note: str = "",
    chords=None,
    opposition_note: str = "",
):
    """Диагностики батча: near-planar, рестарт `u`, деградировавшие митры, положение вершин `src:`."""

    result = []

    def add(severity, outcome, token, lineage, text):
        result.append(
            GeometryDiagnosticV1(
                GeometryDiagnosticId(f"diagnostic:{outcome.value}:{token}"),
                severity,
                outcome,
                frozenset(LineageId(item) for item in lineage),
            )
        )
        lines.append(f"{outcome.value}: {text}")

    if planarity is PlanarityKind.NEAR_PLANAR:
        certificate = prepared.context.frame.planarity_certificate
        onto_surface = lift_law.onto_surface
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.NEAR_PLANAR_LIFT_ONTO_SOURCE_TRIANGLES
            if onto_surface
            else NamedOutcome.NEAR_PLANAR_LIFT_ON_CERTIFIED_PLANE,
            "domain",
            (),
            _near_planar_numbers(certificate, onto_surface, lift_note),
        )
    if planarity is PlanarityKind.DEVELOPABLE_UNFOLDED:
        _developable_diagnostics(
            prepared.context.frame.planarity_certificate, lift_note, gap_note, opposition_note, add
        )
    if clip_note:
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.SOURCE_EDGES_LIFTED_ONTO_SURFACE,
            "domain",
            (),
            clip_note,
        )
    if chords is not None and chords.placed:
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.SOURCE_VERTEX_STATIONED_ON_CHORD_V1,
            "domain",
            (),
            chords.placed_note(),
        )
    if chords is not None and (chords.skipped or chords.not_in_coverage):
        add(
            GeometryDiagnosticSeverity.WARNING,
            NamedOutcome.SOURCE_VERTEX_CHORD_STATION_SKIPPED,
            "domain",
            (),
            chords.skipped_note(),
        )
    if sourced is not None:
        _lift_diagnostics(sourced, add)
    _table_diagnostics(table, add)
    for region in prepared.regions:
        for corner in region.degraded_miter_corners:
            add(
                GeometryDiagnosticSeverity.WARNING,
                NamedOutcome.DEGRADED_MITER_CORNER_IN_GEOMETRY,
                corner.corner_relation_id,
                (corner.corner_relation_id,),
                f"{corner.corner_relation_id}: {corner.reason}",
            )
    return result


def _developable_diagnostics(certificate, lift_note, gap_note, opposition_note, add) -> None:
    """Диагностики домена-развёртки: числа растяжения, зазор смещения, допущенное противостояние нормалей."""

    add(
        GeometryDiagnosticSeverity.INFO,
        NamedOutcome.DEVELOPABLE_LIFT_ONTO_UNFOLDED_SOURCE_TRIANGLES,
        "domain",
        (),
        _developable_numbers(certificate, lift_note),
    )
    for note, outcome in (
        (gap_note, NamedOutcome.DEVELOPABLE_OFFSET_MIN_GAP_COSINE),
        (opposition_note, NamedOutcome.SURFACE_OFFSET_OPPOSITION_TOLERATED),
    ):
        if note:
            add(GeometryDiagnosticSeverity.INFO, outcome, "domain", (), note)
    if type(certificate) is DevelopableBandChartCertificateV1:
        _band_diagnostics(certificate, add)


def _band_diagnostics(certificate, add) -> None:
    """Диагностики карты-полосы: суженная досягаемость, грани вне носителя и записанные числа разреза кольца."""

    if certificate.tightened is not None:
        asked = certificate.tightened.requested_reach_cap
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.CHART_REACH_TIGHTENED_FOR_SEAM,
            "domain",
            (),
            f"requested_reach_cap_m={asked.numerator / asked.denominator:.6g} "
            f"reach_cap_m={certificate.reach_cap.numerator / certificate.reach_cap.denominator:.6g} "
            f"after={certificate.tightened.refused_outcome}",
        )
    # Грани патча вне носителя полосы не вошли в карту: названо, а не молча отброшено (числа - в сертификате).
    if certificate.excluded_triangle_count:
        number = certificate.chart_reach_margin_squared
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.FACE_BEYOND_CHART_REACH,
            "domain",
            (),
            f"excluded_triangles={certificate.excluded_triangle_count} "
            f"first={certificate.first_excluded_triangle_id.value} "
            f"support_triangles={len(certificate.support_triangle_ids)} "
            f"reach_cap_m={certificate.reach_cap.numerator / certificate.reach_cap.denominator:.6g} "
            f"reach_margin_m={(number.numerator / number.denominator) ** 0.5:.6g}",
        )
    cut = certificate.cut
    if cut is None:
        return
    residual, deviation = cut.seam_residual_squared, cut.bisector_deviation_sine_squared
    where = f"cut_vertex={cut.cut_vertex_id.value} path_edges={len(cut.path_vertex_ids) - 1}"
    add(
        GeometryDiagnosticSeverity.INFO,
        NamedOutcome.PERIODIC_CUT_SEAM_RESIDUAL,
        "domain",
        (),
        f"{where} seam_residual_m={(residual.numerator / residual.denominator) ** 0.5:.6g}",
    )
    add(
        GeometryDiagnosticSeverity.INFO,
        NamedOutcome.PERIODIC_CUT_BISECTOR_DEVIATION,
        "domain",
        (),
        f"{where} bisector_sine={(deviation.numerator / deviation.denominator) ** 0.5:.6g}",
    )


def _lift_diagnostics(sourced, add) -> None:
    """Диагностики закона положения вершин `src:`: подвинутые, оставленные, возвращённые, узлы-спутники."""

    steps = (
        (
            sourced.moved,
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1,
            sourced.lifted_note,
        ),
        (
            sourced.displaced,
            GeometryDiagnosticSeverity.WARNING,
            NamedOutcome.SOURCE_VERTEX_DISPLACED_BY_LATTICE,
            sourced.displaced_note,
        ),
        (
            sourced.kept_for_orientation,
            GeometryDiagnosticSeverity.WARNING,
            NamedOutcome.SOURCE_VERTEX_LIFT_REFUSED_BY_FACE_ORIENTATION,
            sourced.orientation_note,
        ),
        (
            sourced.followed,
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.SOURCE_VERTEX_LIFT_NODES_FOLLOWED,
            sourced.followed_note,
        ),
    )
    for count, severity, outcome, note in steps:
        if count:
            add(severity, outcome, "domain", (), note())


def _table_diagnostics(table, add) -> None:
    """Диагностики таблицы станций: рестарт `u` у границы домена и разрез замкнутого потока."""

    for chain_id in sorted(table.restart_chain_ids):
        add(
            GeometryDiagnosticSeverity.WARNING,
            NamedOutcome.U_RESTARTS_AT_DOMAIN_BORDER,
            chain_id,
            (chain_id,),
            chain_id,
        )
    for flow_key, closing, opening, chain_id in table.cuts:
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.U_RESTARTS_AT_CLOSED_FLOW_OPENING,
            flow_key,
            (chain_id,),
            f"{flow_key}: the closed flow is opened at {opening}; the corner {closing} -> {opening} is the cut",
        )
    same_chain = getattr(table, "same_chain_joins", ())
    skips = getattr(table, "skips", ())
    refused = {
        reason: sum(1 for _where, name in skips if name == reason)
        for reason in (
            SKIP_JOIN_BEND_BEYOND_QUARTER_TURN,
            SKIP_JOIN_CORNER_NOT_ADJACENT,
            SKIP_JOIN_WITHDRAWN_AT_STATION_CONFLICT,
        )
    }
    if same_chain or any(refused.values()):
        kinds = {}
        for _vertex, _first, _second, kind in same_chain:
            kinds[kind] = kinds.get(kind, 0) + 1
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.CORNER_JOIN_SAME_PCHAIN_V1,
            "domain",
            (),
            f"{len(same_chain)} junctions of one host chain continued without a seam "
            f"({', '.join(f'{name}={kinds[name]}' for name in sorted(kinds)) or 'none'}); "
            f"kept as corners: {', '.join(f'{name}={count}' for name, count in refused.items())}",
        )
    miters = getattr(table, "fold_miters", ())
    if miters:
        shown = ", ".join(sorted(miters)[:6])
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.CORNER_MITER_ON_FOLD_V1,
            "domain",
            (),
            f"{len(miters)} concave corners on a folded neighbourhood mitered with a seam on the bisector, no flow: "
            f"{shown}" + (f" (+{len(miters) - 6} more)" if len(miters) > 6 else ""),
        )
    zero_miters = getattr(table, "density_zero_miters", ())
    if zero_miters:
        shown = ", ".join(sorted(zero_miters)[:6])
        add(
            GeometryDiagnosticSeverity.INFO,
            NamedOutcome.CORNER_MITER_AT_DENSITY_ZERO_V1,
            "domain",
            (),
            f"{len(zero_miters)} concave corners at fan density 0 mitered with a seam on the bisector instead of a bevel: "
            f"{shown}" + (f" (+{len(zero_miters) - 6} more)" if len(zero_miters) > 6 else ""),
        )


def _near_planar_numbers(certificate, onto_surface: bool, lift_note: str) -> str:
    """Числа диагностики near-planar.

    На сертифицированной плоскости — прежний текст, побитово. На поверхности
    источника — искажение ширины (то, чем судят) и невязка плоскости (запись,
    а не суд), в читаемых числах; точные величины лежат в сертификате.
    """

    if not onto_surface:
        return (
            f"residual_budget={certificate.residual_budget} "
            f"max_residual_squared={certificate.max_residual_squared}"
        )

    def number(value) -> float:
        return value.numerator / value.denominator

    sigma = certificate.width_distortion
    return (
        f"min_cos_squared={number(sigma.min_cos_squared):.9g} "
        f"width_budget={number(sigma.width_budget):.6g} "
        f"triangles_measured={sigma.triangles_measured} "
        f"max_residual_squared={number(certificate.max_residual_squared):.6g} "
        f"(recorded, not judging; residual_budget="
        f"{number(certificate.residual_budget):.6g}) {lift_note}"
    )


def _developable_numbers(certificate, lift_note: str) -> str:
    """Числа диагностики развёртки: растяжение (то, чем судят), ярлыки, привязка карты."""

    def number(value) -> float:
        return value.numerator / value.denominator

    stretch = certificate.stretch
    classes = {}
    for item in certificate.vertex_classes:
        classes[item.developability_class.value] = (
            classes.get(item.developability_class.value, 0) + 1
        )
    labels = " ".join(f"{name}={classes[name]}" for name in sorted(classes)) or "none"
    hinge = certificate.hinge_chart_worst_band_squared_upper
    rival = certificate.arap_chart_worst_band_squared_upper
    chart = "ARAP" if certificate.proposal_law.value.startswith("ARAP") else "HINGE"
    return (
        f"worst_band_squared<={number(stretch.worst_band_squared_upper):.9g} "
        f"stretch_budget={number(stretch.stretch_budget):.6g} "
        f"triangles_measured={stretch.triangles_measured} "
        f"proposal={chart} proposal_selection={certificate.proposal_selection_law.value} "
        f"hinge_band_squared<={'none' if hinge is None else format(number(hinge), '.9g')} "
        f"arap_band_squared<={'none' if rival is None else format(number(rival), '.9g')} "
        f"arap_refusal={certificate.arap_refusal or 'none'} "
        f"chart_scale={certificate.chart_scale} "
        f"chart_scale_trials={certificate.chart_scale_trials} "
        f"proposal_snapped_vertices={certificate.snapped_vertex_count} "
        f"proposal_snap_residual_cells={number(certificate.snap_residual):.6g} "
        f"interior_vertices[{labels}] "
        f"previous_refusals={list(certificate.previous_refusals)} "
        f"offset_normal_law={OFFSET_NORMAL_LAW} {lift_note}"
    )


def _merged_area_gap(merged, covered) -> bool:
    """Слитые грани региона НЕ дают площади покрытия: ТОЧНОЕ сравнение сумм.

    Независимая от счёта граней проверка той же потери: потерянный кусок с
    площадью сдвинул бы сумму, как бы ни сошёлся счёт, а слияние, потерявшее
    грань, сдвинуло бы её тоже. Ни одного порога: `SqrtSumV1` канонична.
    """

    total = SqrtSumV1.zero()
    for face in merged:
        total = total + face.doubled_area
    return not (total - covered.doubled_area).is_zero


def _covered_regions(prepared, coverage, table, spans, budget, clock):
    """Слитые грани ВСЕХ регионов домена: `(items, stats, match)`.

    НИ ОДНА грань покрытия не пропадает без счёта. Для картинки отладки
    пропавшая грань — нерисованный кусок; для меша — ДЫРА, которую не видит ни
    `validate_geometry_batch`, ни аудит сетки (её полурёбра станут «стеной»).
    Поэтому любая потеря здесь — именованный отказ `COVERAGE_FACE_LOST` с
    причиной в `detail` и числами в `counters`; отказ собирается по ВСЕМ
    регионам разом, чтобы одна потеря не прятала другую.

    Потерей считаются: регион подготовки без записи покрытия или без
    разбиения, запись покрытия, которой в подготовке нет, грань покрытия без
    контура (`FaceMatchV1`) и слияние/сопоставление, после которых площадь
    региона уже не равна площади его покрытия.
    """

    covered_by_region = {item.region_id: item for item in coverage.regions}
    prepared_ids = {region.region_id for region in prepared.regions}
    lattice_alpha = coverage.lattice_alpha
    items = []
    stats = MergeStatsV1()
    match = FaceMatchV1()
    problems = [
        f"COVERAGE_REGION_NOT_PREPARED:{name}"
        for name in sorted(set(covered_by_region) - prepared_ids)
    ]
    for region in prepared.regions:
        covered = covered_by_region.get(region.region_id)
        if covered is None:
            problems.append(f"REGION_WITHOUT_COVERAGE:{region.region_id}")
            continue
        if region.partition is None:
            problems.append(f"REGION_WITHOUT_PARTITION:{region.region_id}")
            continue
        contours = region_contours(region, lattice_alpha, budget, covered)
        clock.lap("CONTOURS")
        plain, region_match = match_region_faces(
            covered, contours, spans.get(region.region_id, {})
        )
        match = match + region_match
        if region_match.lost_total:
            problems.append(f"{region.region_id}:{region_match.describe_losses()}")
            continue
        merged, region_stats = merge_same_chain_faces(plain, budget)
        stats = stats + region_stats
        if _merged_area_gap(merged, covered):
            problems.append(f"{region.region_id}:AREA_DOES_NOT_CLOSE")
            continue
        lines = {face.owner: face.line for face in region.partition.faces}
        source_keys = frozenset(key for key, _name in region.owner_by_edge) | frozenset(
            region.ambiguous_owner_spans
        )
        for face in merged:
            items.append((region.region_id, face, lines[face.owner], source_keys))
    clock.lap("COALESCE")
    if problems:
        shown = "; ".join(problems[:4])
        more = len(problems) - 4
        raise MaterializationRefusal(
            MaterializationOutcome.COVERAGE_FACE_LOST,
            shown + (f"; +{more} more" if more > 0 else ""),
            (*match.counters(), ("MATERIALIZE_DOMAIN_REGIONS", len(prepared.regions))),
        )
    return items, stats, match


def _native_covered(prepared, coverage, spans, budget, clock):
    """`_covered_regions(...)` одним нативным вызовом W1 (COVERED_REGIONS_NATIVE_V1, `cftuv_native.covered_regions`): те же записи `CoveredFaceV1`,
    `MergeStatsV1`, `FaceMatchV1` и метки часов (`CONTOURS` на регион, затем `COALESCE`), знаки простоты слитых контуров - на бюджете домена.
    `None` - отвечает эталон: стадия PYTHON и колесо без `COVERED_REGIONS_SCHEMA` по правилу, отказ порта по имени (потеря грани, площадь,
    контуры мимо очереди: эталон назовёт их сам, на том же состоянии). Исчерпанный бюджет слияния - исход эталона: то же исключение после тех же эффектов
    (COVERED_REGIONS_ORACLE_OUTCOMES_V1), метки часов при нём не ставятся. Своя операция `COVERED_REGIONS` (вызовом W1 не считается), откаты - в откатах W1."""

    ledger = backend._SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return None
    module, _detail = backend._native()
    if module is None or getattr(module, "COVERED_REGIONS_SCHEMA", 0) != 1:
        return None
    done, answer = backend._attempt(
        ledger, backend.COVERED_REGIONS, lambda native: native.covered_regions(prepared, coverage, spans, budget), lambda: backend._effects_snapshot(budget)
    )
    if not done:
        return None
    items, stats, match, laps = answer
    for _region in range(laps):
        clock.lap("CONTOURS")
    clock.lap("COALESCE")
    return items, stats, match


class _Built(NamedTuple):
    """Всё, что стадия сборки отдаёт материализатору вместе с батчем."""

    batch: object
    frame_faces: list
    stats: MergeStatsV1
    match: FaceMatchV1
    table: object
    lines: tuple
    region_count: int
    dropped_names: int
    lift_counters: tuple = ()
    lift: object = None
    topology_counters: tuple = ()
    clip_memo: str = ""
    #: Ссылки на объекты стадий для сертификата перетаскивания (`parametric.ParametricInputsV1`); `None` - сертификат не заказан.
    parametric_inputs: object = None


def _shape_counters(batch):
    """`batch_shape_counters`: у батча, чьи записи - нативные строки (BATCH_HANDLE_NATIVE_V1), по строкам, без постройки записей."""

    counted = getattr(batch, "shape_counters", None)
    return batch_shape_counters(batch) if counted is None else counted()


def _counters(built: _Built, budget):
    batch, frame_faces = built.batch, built.frame_faces
    return (
        *built.match.counters(),
        ("MATERIALIZE_DOMAIN_REGIONS", built.region_count),
        ("MATERIALIZE_FACES_MERGED", len(frame_faces)),
        ("MATERIALIZE_SEPARATORS_MERGED", built.stats.merged_separators),
        ("MATERIALIZE_MERGE_UNRESOLVED", built.stats.unresolved_groups),
        ("MATERIALIZE_FAN_FACES", sum(1 for item in frame_faces if item.is_fan)),
        ("MATERIALIZE_VERTEX_SOURCE_NAMES_DROPPED", built.dropped_names),
        *_shape_counters(batch),
        *built.table.counters,
        *built.lift_counters,
        *built.topology_counters,
        *budget.counters(),
    )


def _source_normal(prepared) -> tuple[float, float, float]:
    """Нормаль первой исходной грани владельца (по имени грани): меркой для аудита."""

    snapshot = prepared.context.snapshot
    owner = prepared.compilation.owner_patch_id
    faces = sorted(
        (item for item in snapshot.surface_ir.source_faces if item.patch_id == owner),
        key=lambda item: item.face_id.value,
    )
    normal = faces[0].polygon_normal if faces else None
    return (0.0, 0.0, 0.0) if normal is None else (normal.x, normal.y, normal.z)


def _on_exact_plane(admission) -> bool:
    """Укладка домена — ТОЧНАЯ плоскость (аффинный подъём), а не треугольники источника."""

    return not admission.lift_law.onto_surface


def _lift_of(prepared, admission, scale, budget, offset=None):
    """Подъём домена по ДЕЙСТВУЮЩЕМУ закону укладки (`admission.lift_law`); `offset` - смещение запроса (метры, точная дробь; `None` - опорное),
    на котором судится глубина противостояния нормалей смещения (`offset_normal`)."""

    context = prepared.context
    # Противостояние нормалей судится на min(смещение запроса, опорное): ниже опорного - на настоящем, выше - как прежде на опорном, и
    # смещение крупнее опорного не отказывает доменов, которые опорное допускало (тогда и запись памяти - опорная).
    offset = None if offset is None or offset >= OFFSET_REFERENCE_METRES else offset
    if not _on_exact_plane(admission):
        memo = memo_of(prepared)

        def compute():
            return surface_lift_of(
                context.frame,
                context.snapshot,
                prepared.compilation.owner_patch_id,
                scale,
                *(() if offset is None else (offset,)),
            )

        # Подъём домена - значение подготовки и масштаба (alpha в него не входит), без цены бюджета: память отдаёт то же. Смещение запроса,
        # отличное от опорного, - в ключе (CHORD_BUDGET_FROM_OFFSET_V1); у опорного ключ прежний.
        key = ("surface_lift", scale) if offset is None else ("surface_lift", scale, offset)
        lift = compute() if memo is None else memo.remembered(key, compute, replaceable=offset is not None)
        return lift.bind(budget)
    return plane_lift_of(context.frame, scale)


def _tessellation_law(clipped: bool, law):
    """Закон тесселяции: под резкой `PLANAR_POLYGONS_V1` при ЛЮБОМ запрошенном законе.

    На вход резки идёт целый простой многоугольник с аффинной UV (как на плоскости), а плоским в 3D его
    делает резка: каждый кусок лежит в одном треугольнике источника. Запрошенный закон решает потом
    только форму кусков, поэтому вершины `clip:`, цепи и семантический дайджест у законов одни и те же.
    Следствия, которые нельзя вывести из кода: (1) числа закона топологии (`MATERIALIZE_POLYGON_FACES_*`,
    `FAN_*`, `QUADS_REFUSED_NOT_CONVEX`) описывают ТЕССЕЛЯЦИЮ ДО резки и идут по `PLANAR_POLYGONS_V1`
    при любом запрошенном законе; (2) срезанный соседом веер на кривом домене — один многоугольник
    (`exact_plane`), его режет резка, а не разрез от вершины веера (`FAN_FACE_TRIANGULATED_FROM_APEX_V1`
    его не видит); (3) имена подъёма под резкой обнулены (`names`), поэтому счёт `QUADS_SPLIT_*`
    нулевой по построению и доказательством не служит.
    """

    return DecalTopologyLawV1.PLANAR_POLYGONS_V1 if clipped else law


def _is_clipped(admission) -> bool:
    """Укладка домена — треугольники источника С РЕЗКОЙ граней (`SOURCE_TRIANGLES_CLIPPED_V1`, `SOURCE_FACES_CLIPPED_V1`)."""

    return admission.lift_law.clips


def _lifted(plane, points, cut):
    """`(позиции, записи об источнике)` вершин: узлы подъёмом, новые вершины резки — как они подняты.

    Вершины `src:`, привязанные к углу карты перед резкой (`cut.snapped`, `clip_snap`), поднимаются в угле: в домене
    у вершины ОДНА точка карты, и уши выпущенных кусков, положение вершин и сварка с соседом читают её же.
    """

    positions, names = backend.lift_vertices_compute(lift_vertices, points if cut is None else {**points, **cut.snapped}, plane)
    if cut is not None:
        positions.update((key, lifted[0]) for key, lifted in cut.lifted.items())
        names.update((key, lifted[1]) for key, lifted in cut.lifted.items())
    return positions, names


def _at_host_positions(prepared, plane, faces, lifted, canonical, budget, chart_cw):
    """Закон `SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1` и проверка выпущенных граней: `(грани, итог, числа граней)`.

    Позиции не вправе зависеть от закона: ориентация сверяется по каноническим треугольникам
    `TRIANGLES_V1` слитых граней (`source_lift`), а не по выпущенным. Под резкой к ним добавлены уши
    ВЫПУЩЕННЫХ кусков: обрезок у вершины на ячейку, которого нет среди канонических, тоже обязан
    остаться гранью, когда вершина `src:` встаёт в позицию хоста.
    """

    frame_faces, cycles, points = faces
    positions, polygons, cut = lifted
    return backend.source_lift_compute(
        _sourced,
        plane,
        positions,
        [triangle for face in canonical for triangle in face]
        + ([] if cut is None else backend.piece_triangles_compute(piece_triangles, cut.polygons, points, budget)),
        host_positions_of(prepared.context.snapshot),
        source_step_of(prepared.context.frame),
        polygons if cut is None else cut.polygons,
        points,
        budget,
        chart_cw,
    )


def _sourced(plane, positions, triangles, host_positions, step, polygons, points, budget, chart_cw):
    """`(грани, итог, числа граней)`: закон `SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1`, нормали смещения за переставленными вершинами, проверка выпущенных граней (эталон)."""

    sourced = lift_source_vertices(positions, triangles, host_positions, step)
    rebind_offset_normals(plane, positions, sourced)
    final, faces_after = settle_emitted_faces(polygons, positions, sourced, points, budget, chart_cw)
    return final, sourced, faces_after


def _inert_pairs(prepared, silhouette: bool, admission, chord=CLIP_DIAGONAL_CHORD_BUDGET) -> frozenset:
    """Пары граней источника, по рёбрам которых резка не режет: план станций цепей (`CHAIN_STATION_PLAN_V1`) под допуском запроса, закон
    `SILHOUETTE_TOPOLOGY_V1`.

    Только у резки по граням под законом силуэта: остальные законы план не читают (их ответы побитово прежние).
    """

    if silhouette and _is_clipped(admission) and admission.lift_law.clips_by_faces:
        return inert_face_pairs(_station_plans(prepared, chord))
    return frozenset()


def _cut(plane, budget, admission, stage, tally, inert=frozenset(), chord=None):
    """Резка домена (закон `SOURCE_TRIANGLES_CLIPPED_V1`): `ClippedV1` либо `None`, если укладка без резки.

    `stage` — `(слитые грани, контуры, точки, многоугольники, факты, раскладка, таблица, alpha решётки, закон)`;
    `inert` — пары граней плана станций цепей (`_inert_pairs`); `chord` — допуск глубины хорды запроса (`None` - опорный).
    """

    frame_faces, cycles, points, polygons, facts, layout, table, lattice_alpha, law = stage
    if not _is_clipped(admission):
        return None
    return cut_domain(
        plane,
        budget,
        frame_faces=frame_faces,
        cycles=cycles,
        points=points,
        polygons=polygons,
        facts=facts,
        layout=layout,
        table=table,
        lattice_alpha=lattice_alpha,
        law=law,
        by_faces=admission.lift_law.clips_by_faces,
        tally=tally,
        inert=inert,
        chord=chord,
    )


def _shaped(clock, budget, request, prepared, silhouette, mesh, frame, reverse, uv_numerators=None):
    """Закон `SILHOUETTE_TOPOLOGY_V1`: сетка домена после растворения рёбер и вершин, не влияющих на силуэт, с проверкой; `None` вне закона.

    `mesh` — `(грани, контуры, вершины граней, позиции)`, `frame` — `(точки карты, факты, слитые грани, раскладка, alpha решётки)`;
    сдвиг UV берётся у запроса (`DecalRequestV1.silhouette_uv_slide`), `reverse` — кольца граней обходятся против контуров (CW-карта).
    Вершины `src:<id>`, которые план станций цепей (`CHAIN_STATION_PLAN_V1`) назвал `FREE`, проход растворяет по плану.
    """

    if not silhouette:
        return None
    shaped = backend.silhouette_compute(apply_silhouette, _silhouette_input(request, prepared, mesh, frame, reverse, uv_numerators), budget)
    clock.lap("SILHOUETTE")
    return shaped


def _silhouette_input(request, prepared, mesh, frame, reverse, uv_numerators=None):
    """Вход прохода силуэта (`_shaped`): сетка, кадр, сдвиг UV запроса, направление колец и `FREE`-вершины плана станций цепей."""

    slide = request.silhouette_uv_slide
    chord = _request_chord(request)
    free = frozenset(f"src:{vertex}" for vertex in free_vertices(_station_plans(prepared, chord)))
    return SilhouetteInputV1(
        *mesh, *frame, Fraction(slide.numerator, slide.denominator), reverse, free, uv_numerators, chord_budget=None if _is_reference_chord(chord) else chord
    )


def _uniform_plan(prepared, table, budget, request, uv_context):
    """План UV-карт домена (UV_UNIFORM_TRIM_FAN_V1) либо `None` у другого закона.

    UNIFORM_UV_PER_DOMAIN_REFUSAL_V1: план - функция подготовки и контекста фаз, alpha в него не входит, поэтому он
    считается сразу после первой таблицы станций (память канонизации там - функция подготовки) и лежит в памяти
    подготовки с ценой (`priced`): шаги ширины и перетаскивание не пересчитывают граф опор.
    """

    if request.uv_policy_id != UV_UNIFORM_TRIM_FAN_V1:
        return None

    memo = memo_of(prepared)
    if memo is None or uv_context is None:
        return plan_from_context(prepared, table, budget, uv_context)
    # Базис проверяется на КАЖДОМ шаге (контекст мог смениться при том же digest только подменой); сам базис помнит подготовка.
    key, expected = memo.remembered(("uniform_station_basis",), lambda: station_basis(prepared, table))
    uv_context.validate_basis_value(key, expected)
    return memo.priced(
        ("uniform_plan", str(uv_context.digest), expected), budget,
        lambda: build_uniform_plan(prepared, table, budget, phase_offsets_metres=uv_context.offsets(), cut_ids=uv_context.cut_ids),
    )


def _uniform_mapping(plan, budget, stage, lines, source_loci=None):
    if plan is None:
        return None, None
    values, forms = map_uniform_uv(plan, *stage, source_loci=source_loci)
    lines.extend(f"{name}: {key}" for name, key in plan.cuts)
    return values, forms


def _uniform_shaped(shaped, budget, request, frame, reverse, uv_values):
    """UV не выбирает физический силуэт: второй проход только по сохранённым кольцам DIRECT."""

    if shaped is None or uv_values is None:
        return shaped
    slide = request.silhouette_uv_slide
    chord = _request_chord(request)
    sampled = backend.silhouette_compute(
        apply_silhouette,
        SilhouetteInputV1(shaped.polygons, shaped.cycles, shaped.vertex_cycles, shaped.positions, *frame,
                          Fraction(slide.numerator, slide.denominator), reverse, uv_numerators=uv_values, freeze_geometry=True,
                          chord_budget=None if _is_reference_chord(chord) else chord),
        budget,
    )
    continuous = "MATERIALIZE_SILHOUETTE_CONTINUOUS_INTERFACE_EDGES"
    counters = tuple(pair for pair in shaped.counters if pair[0] != continuous) + sampled.counters
    return replace(shaped, counters=counters, note=f"{shaped.note} {sampled.note}".strip(),
                   boundary_chains=sampled.boundary_chains, interface_chains=sampled.interface_chains)


def _assemble(prepared, coverage, request, admission, budget, clock, parts, law, silhouette=False, capture=False, uv_context=None):
    """Кадры, вершины, станции, тесселяция, батч — по слитым граням домена.

    `capture` - оставить сертификату перетаскивания ссылки на объекты стадий (`parametric.ParametricInputsV1`, седьмой элемент ответа); ответ от него не зависит.
    """

    items, table, lines, notes, chords, uv_plan = parts
    frame_faces = [
        resolve_frame(table, region_id, face, line, source_keys)
        for region_id, face, line, source_keys in items
    ]
    clock.lap("FRAMES")
    layout = Layout(frame_faces)
    lattice_alpha = coverage.lattice_alpha
    chart_cw = (
        prepared.context.frame.chart_orientation
        is AffineChartOrientationV1.COORDINATE_CW_MATCHES_OWNER_PATCH
    )
    clipped = _is_clipped(admission)
    tessellation_law = _tessellation_law(clipped, law)
    exact = backend.exact_mesh_compute(
        exact_mesh,
        frame_faces,
        [item[0] for item in items],
        layout,
        table,
        notes,
        chords.names,
        lattice_alpha,
        budget,
        chart_cw,
        tessellation_law,
        _on_exact_plane(admission) or clipped,
        clock.lap,
        request.uv_policy_id == UV_DIRECT_STRIP_V1,
    )
    cycles, points, facts, polygons, tally, rungs = exact.cycles, exact.points, exact.facts, exact.polygons, exact.tally, exact.rungs
    source_loci = {slot: points[slot[1]] for slot, pair in facts.items() if slot[1].startswith("src:") and pair[1].is_zero} if request.uv_policy_id == UV_UNIFORM_TRIM_FAN_V1 else None
    chord = _request_chord(request)
    reference = _is_reference_chord(chord)
    offset = None if reference else Fraction(request.decal_offset.numerator, request.decal_offset.denominator)
    plane =_lift_of(prepared, admission, table.scale, budget, offset)
    inert = _inert_pairs(prepared, silhouette, admission, chord)
    points_before, facts_before, cut_polygons = (points, dict(facts), polygons) if capture else (None, None, None)
    cut = _cut(plane, budget, admission, (frame_faces, cycles, points, polygons, facts, layout, table, lattice_alpha, law), tally, inert, None if reference else chord)
    if clipped:
        clock.lap("CLIP")
    positions, names = _lifted(plane, points, cut)
    lifted_names = dict(names) if capture else None
    if cut is not None:
        points = {**points, **cut.snapped, **cut.points}
        # Счёт закона топологии идёт по ТЕССЕЛЯЦИИ (входу резки); режет и называет куски резка, поэтому
        # здесь ни один многоугольник не делится по записи об источнике.
        names = {key: (None, None) for key in names}
    polygons, topology = settle_topology(
        frame_faces, cycles, polygons, names, tessellation_law, tally
    )
    canonical = _canonical(law, cut, polygons, frame_faces, cycles, budget, chart_cw)
    lattice = dict(positions) if request.uv_policy_id == UV_DIRECT_STRIP_V1 else None  # UNFOLD_ALONG_U_V1 решает по решёточным позициям: подъём к хосту их в копии не трогает
    polygons, sourced, faces_after = _at_host_positions(
        prepared, plane, (frame_faces, cycles, points), (positions, polygons, cut), canonical, budget, chart_cw
    )
    mesh = (polygons, cycles if cut is None else cut.cycles, None if cut is None else cut.vertex_lists, sourced.positions)
    # Лениво: счётчики продолжений копятся при подъёме вершин, запись — после него.
    diagnostics = lambda: _diagnostics(  # noqa: E731
        prepared, table, admission.planarity, lines, admission.lift_law, plane.note(), plane.gap_note(), sourced, "" if cut is None else cut.note, chords, plane.opposition_note(),
    )
    batch, shaped_counters, straight_counters, uv_values, uv_forms = _tail(
        clock, budget, (request, prepared, silhouette, chart_cw, uv_plan, capture), mesh, (points, facts, frame_faces, layout, lattice_alpha), (canonical, lattice, table.scale),
        lines, source_loci, diagnostics,
    )
    inputs = (
        capture_inputs((plane, frame_faces, cycles, cut_polygons, layout, table, rungs), (points_before, points), (facts_before, facts), (coverage.alpha, lattice_alpha, law, admission.lift_law.clips_by_faces, inert, None if reference else chord), cut, lifted_names,
                       uv_numerators=uv_values, uv_forms=uv_forms, uv_anchored=request.uv_policy_id == UV_DIRECT_STRIP_V1)
        if capture
        else None
    )
    return (
        batch,
        frame_faces,
        _lift_counters(plane, sourced, faces_after, cut, tally, shaped_counters + straight_counters + _chord_counters(prepared, chord, silhouette)),
        plane,
        topology,
        "" if cut is None else cut.memo,
        inputs,
    )


#: Вызовы W1, которые заменяет слитый хвост: проход силуэта, UV-закон, замороженный проход, сборка (последняя).
_TAIL_STAGES = 4


def _tail(clock, budget, setting, mesh, frame, straight, lines, source_loci, diagnostics):
    """Хвост `_assemble` после подъёма к хосту: силуэт, UV, замороженный проход, сборка батча - `(батч, счётчики силуэта, счётчики UV, числители UV, формы UV)`.

    Под `SILHOUETTE_TOPOLOGY_V1` и `UV_DIRECT_STRIP_V1` продуктовая дорога (SHAPED_TAIL_NATIVE_V1) - весь хвост одним нативным вызовом (`_native_tail`),
    эталон - `_staged_tail`, стадия за стадией.
    """

    request, prepared, silhouette, chart_cw, uv_plan, capture = setting
    if silhouette and uv_plan is None and request.uv_policy_id == UV_DIRECT_STRIP_V1:
        found = _native_tail(budget, (request, prepared, chart_cw, capture), mesh, frame, straight, diagnostics)
        if found is not None:
            batch, counters, note, straight_counters, uv_values, uv_forms, *after = found
            if note:
                lines.append(note)
            # SHAPED_TAIL_STAGE_CLOCK_V1: отрезки как у стадий - `SILHOUETTE` проход, `ASSEMBLE` всё после него (секунды стадий после прохода меряет порт)
            clock.split("SILHOUETTE", "ASSEMBLE", after[0] if after else 0.0)
            return batch, counters, straight_counters, uv_values, uv_forms
    return _staged_tail(clock, budget, (request, prepared, silhouette, chart_cw, uv_plan), mesh, frame, straight, lines, source_loci, diagnostics)


def _native_tail(budget, setting, mesh, frame, straight, diagnostics):
    """`_staged_tail(...)` под SILHOUETTE_TOPOLOGY_V1 и UV_DIRECT_STRIP_V1 одним нативным вызовом (`cftuv_native.shaped_tail`), числа - эталона бит в бит.
    `None` - отвечает эталон стадия за стадией, и журнал бэкенда пишут его стадии: бэкенд PYTHON, колесо без `SHAPED_TAIL_SCHEMA` и отказ порта по имени
    (состояние как до вызова). Удачный вызов записан как четыре нативных вызова W1, которые он заменяет (проход, UV, замороженный проход, сборка).

    SHAPED_TAIL_DECLINE_TRACED_V1: каждый отказ хвоста назван в откатах под `backend.SHAPED_TAIL` (счёт вызовов W1 не тронут: его пишут стадии). Устаревший
    вердикт `TAIL_FUNCTIONS` (`shaped_tail_verdict`) - отказ `NATIVE_PORT_STALE` ДО попытки: ни входа порта, ни зеркала сессии.

    SHAPED_TAIL_RAISES_AS_STAGED_V1: входы последней стадии (сборки) эталон читает после эффектов трёх стадий до неё. Рёбра граней (`_edge_faces`), на которых он
    бросает, - отказ хвоста по имени до попытки: стадии встретят исключение в своей точке. Диагностики шим читает только после того, как нативный вызов применил
    эффекты; исключение оттуда и дальше - исключение сборки: вызовы трёх стадий до неё записаны так, как их записали бы стадии, и исключение уходит как есть."""

    ledger = backend._SCOPE.get()
    if ledger is None or not ledger.materialize_native:
        return None
    module, _detail = backend._native()
    if module is None or getattr(module, "SHAPED_TAIL_SCHEMA", 0) != 1:
        return None
    verdict = getattr(module, "shaped_tail_verdict", None)
    found = ("available",) if verdict is None else verdict()
    if found[0] != "available":
        ledger.note_decline(backend.SHAPED_TAIL, backend.BackendOutcomeV1.NATIVE_PORT_STALE, "the fused tail is stale: " + ", ".join(found[1]))
        return None
    request, prepared, chart_cw, capture = setting
    canonical, lattice, scale = straight
    source = _silhouette_input(request, prepared, mesh, frame, chart_cw)
    try:
        edge_faces = _edge_faces(prepared.context)
    except Exception as exc:  # noqa: BLE001 - сборка стадий бросит его сама, в своей точке
        ledger.note_decline(backend.SHAPED_TAIL, backend.BackendOutcomeV1.NATIVE_PORT_UNSUPPORTED, f"the edge faces of the assembly raise {type(exc).__name__}: {exc}")
        return None
    applied = []

    def assembled_diagnostics():
        applied.append(True)  # шим читает диагностики только после эффектов нативного вызова
        return diagnostics()

    assembly = (
        edge_faces, request, prepared.context.snapshot.source_revision, prepared.compilation.plan_key.patch_domain_id,
        (GEOMETRY_BATCH_SCHEMA_V1, MATERIALIZER_CONTRACT, f"cftuv.envelope.uv_policy.{request.uv_policy_id.value}"), assembled_diagnostics,
    )
    before = backend._effects_snapshot(budget)
    try:
        found = module.shaped_tail(source, budget, (canonical, lattice, scale), assembly, capture)
    except BaseException as exc:
        if applied:
            for _stage in range(_TAIL_STAGES - 1):
                ledger.note_native(backend.MATERIALIZE_W1)
            raise
        if isinstance(exc, module.NATIVE_REFUSALS):
            return _tail_declined(ledger, budget, before, exc, backend._port_outcome(module, exc))
        if isinstance(exc, Exception) and backend._is_native_defect(exc):
            return _tail_declined(ledger, budget, before, exc, backend.BackendOutcomeV1.NATIVE_INTERNAL_ERROR)
        raise
    for _stage in range(_TAIL_STAGES):
        ledger.note_native(backend.MATERIALIZE_W1)
    return found


def _tail_declined(ledger, budget, before, exc, outcome):
    """Отказ порта хвоста: стадии считают сами и пишут журнал сами, отказ назван `outcome` под `backend.SHAPED_TAIL`. Страховочный пояс отката - как у
    `backend._attempt`: сдвинутое состояние - отказ домена."""

    if backend._effects_snapshot(budget) != before:
        refused = backend.BackendOutcomeV1.NATIVE_PARTIAL_EFFECTS_REFUSED
        ledger.note_refusal(backend.MATERIALIZE_W1, refused, f"{type(exc).__name__}: {exc}")
        raise backend.NativeDomainRefused(refused, f"{backend.MATERIALIZE_W1}: the native tail declined after partial effects ({exc})") from exc
    ledger.note_decline(backend.SHAPED_TAIL, outcome, f"{type(exc).__name__}: {exc}")
    return None


def _staged_tail(clock, budget, setting, mesh, frame, straight, lines, source_loci, diagnostics):
    """Эталон хвоста `_assemble`: проход силуэта, UV-закон, замороженный проход UV, сборка батча."""

    request, prepared, silhouette, chart_cw, uv_plan = setting
    polygons, cycles, vertex_cycles, positions = mesh
    points, facts, frame_faces, layout, lattice_alpha = frame
    canonical, lattice, scale = straight
    shaped = _shaped(clock, budget, request, prepared, silhouette, mesh, frame, chart_cw)
    uv_values, uv_forms = _uniform_mapping(uv_plan, budget, (frame_faces, layout, polygons, points, facts), lines, source_loci)
    uv_values, uv_forms, straight_counters = map_straight_uv(
        frame_faces, layout, canonical, polygons if shaped is None else shaped.polygons, points, facts, facts if shaped is None else shaped.facts, lattice, scale,
    ) if request.uv_policy_id == UV_DIRECT_STRIP_V1 else (uv_values, uv_forms, ())
    shaped = _uniform_shaped(shaped, budget, request, (points, shaped.facts if shaped is not None else facts, frame_faces, layout, lattice_alpha), chart_cw, uv_values)
    batch = backend.assemble_compute(
        assemble_batch,
        frame_faces=frame_faces,
        cycles=cycles if shaped is None else shaped.cycles,
        vertex_cycles=vertex_cycles if shaped is None else shaped.vertex_cycles,
        positions=positions if shaped is None else shaped.positions,
        polygons=polygons if shaped is None else shaped.polygons,
        facts=facts if shaped is None else shaped.facts,
        merged_frames=None if shaped is None else shaped.merged_frames,
        chains=None if shaped is None or shaped.boundary_chains is None else (shaped.boundary_chains, shaped.interface_chains),
        layout=layout,
        scale=scale,
        lattice_alpha=lattice_alpha,
        edge_faces=_edge_faces(prepared.context),
        request=request,
        source_revision=prepared.context.snapshot.source_revision,
        patch_domain_id=prepared.compilation.plan_key.patch_domain_id,
        contract_versions=(
            GEOMETRY_BATCH_SCHEMA_V1,
            MATERIALIZER_CONTRACT,
            f"cftuv.envelope.uv_policy.{request.uv_policy_id.value}",
        ),
        diagnostics=diagnostics,
        **({} if uv_values is None else {"uv_numerators": uv_values}),
    )
    if shaped is not None and shaped.note:
        lines.append(shaped.note)
    clock.lap("ASSEMBLE")
    return batch, () if shaped is None else shaped.counters, straight_counters, uv_values, uv_forms


def _canonical(law, cut, polygons, frame_faces, cycles, budget, chart_cw):
    """Канонические треугольники `TRIANGLES_V1` слитых граней до резки: вход UNFOLD_ALONG_U_V1 и подъёма; без резки у закона треугольников это сами многоугольники."""

    if law is DecalTopologyLawV1.TRIANGLES_V1 and cut is None:
        return polygons
    return backend.canonical_triangles_compute(canonical_triangles, frame_faces, cycles, budget, chart_cw)


def _lift_counters(plane, sourced, faces_after, cut, tally, shaped=()) -> tuple:
    """Числа подъёма, привязки позиций хоста, граней, резки, ступеней станций и закона силуэта: в порядке, в котором они пишутся в ответ."""

    return (
        *plane.counters(),
        *sourced.counters(),
        *faces_after.counters(),
        *(() if cut is None else cut.counters),
        *((name, tally[name]) for name in (RUNG_STATIONS_FROM_CHAIN_VERTEX, RUNG_CHORD_STATIONS, RUNG_STATIONS_CONSUMED_PIECE)),
        *shaped,
    )


def _stations_of(prepared, budget, withdrawn):
    """`(таблица станций цепей, карта отрезков к цепям)` домена: значение подготовки, alpha в него не входит.

    Первый круг `_build` идёт при ХОЛОДНОЙ памяти канонизации (сброс стоит перед бюджетом домена), поэтому цена его
    счёта - функция подготовки, и память (`memo`) повторяет её (`priced`). Повторный круг (снятый стык `withdrawn`)
    считает при памяти, которую заполнил первый, - его цена от истории круга зависит, и он идёт мимо памяти. Решёточные петли
    регионов таблица и карта берут из одного обхода (`shared_region_loops`, REGION_LOOPS_SHARED_V1).
    """

    def compute():
        with shared_region_loops(prepared):
            table = (
                chain_station_table(prepared, budget, withdrawn)
                if withdrawn
                else chain_station_table(prepared, budget)
            )
            return table, source_chain_by_span(prepared)

    memo = memo_of(prepared)
    if memo is None or withdrawn:
        return compute()
    return memo.priced(("stations",), budget, compute)


def _build(prepared, coverage, request, admission, budget, clock, law, silhouette=False, capture=False, uv_context=None) -> _Built:
    withdrawn: frozenset = frozenset()
    uv_plan = None
    planned = False
    while True:
        table, spans = _stations_of(prepared, budget, withdrawn)
        if not planned:
            # UV-план привязан к статической таблице запроса; снятый физический JOIN не меняет его фазы.
            uv_plan = _uniform_plan(prepared, table, budget, request, uv_context)
            planned = True
        clock.lap("STATIONS")
        found = _native_covered(prepared, coverage, spans, budget, clock)
        items, stats, match = found if found is not None else _covered_regions(
            prepared, coverage, table, spans, budget, clock
        )
        items, chords = station_chord_vertices(prepared, items, table)
        clock.lap("CHORD_STATIONS")
        lines: list[str] = []
        notes: list[str] = []
        try:
            batch, frame_faces, lift_counters, lift, topology, clip_memo, parametric_inputs = _assemble(
                prepared, coverage, request, admission, budget, clock,
                (items, table, lines, notes, chords, uv_plan), law, silhouette, capture, uv_context,
            )
            break
        except MaterializationRefusal as refusal:
            # Конфликт станций, который сводится к стыку потока (закон `CORNER_JOIN_SAME_PCHAIN_V1` либо JOIN плана),
            # снимает этот стык (он остаётся углом, пропуск назван) и строит домен заново; иначе отказ идёт дальше
            # как был. Домен не отказывает из-за стыка: сперва конфликт пытаются свести перекладиной и ребром
            # (`station_values`), и лишь потом стык снимается.
            vertex = junction_to_withdraw(table, refusal.station_conflict)
            if vertex is not None and vertex not in withdrawn:
                withdrawn = withdrawn | {vertex}
                continue
            # Отказ поздней стадии несёт числа ранних: сколько граней пришло и куда
            # они ушли, что станция пропустила и почему. Для `STATION_CHAIN_UNNAMED`
            # причину пропуска пишем в деталь: сама грань её не знает.
            extra = (
                table.skip_text()
                if refusal.outcome is MaterializationOutcome.STATION_CHAIN_UNNAMED
                else ""
            )
            raise refusal.augmented(
                extra, (*match.counters(), *table.counters, *chords.counters())
            ) from None
    lines.extend(notes)
    return _Built(
        batch,
        frame_faces,
        stats,
        match,
        table,
        tuple(lines),
        len(prepared.regions),
        len(notes),
        (*chords.counters(), *lift_counters),
        lift,
        topology,
        clip_memo,
        parametric_inputs,
    )


def materialize_domain(
    prepared,
    coverage,
    *,
    request=None,
    work_budget=None,
    near_planar_lift_law: NearPlanarLiftLawV1 = (
        NearPlanarLiftLawV1.CERTIFIED_PLANE_V1
    ),
    decal_topology_law: DecalTopologyLawV1 = DecalTopologyLawV1.TRIANGLES_V1,
    digests: bool = True,
    certify: bool = False,
    parametric=None,
    defer_checks: bool = False,
    uv_context=None,
) -> MaterializationV1:
    """Материализует ОДИН домен очереди. Исход назван, отказ не бросает исключение.

    `request` по умолчанию — запрос самой подготовки; материализатору нужны из
    него только идентичность запроса и два политических идентификатора
    (материал, UV-закон). `work_budget` по умолчанию — свежий бюджет
    транзакции `MATERIALIZE` домена. `near_planar_lift_law` — на что кладётся
    near-planar домен: по умолчанию на сертифицированную плоскость (поведение
    не менялось), `SOURCE_TRIANGLES_V1` — на треугольники источника,
    `SOURCE_TRIANGLES_CLIPPED_V1` — на них же с РЕЗКОЙ граней рёбрами источника (`clip`):
    каждый кусок в одном треугольнике; домен развёртки при этом тоже режется.
    `decal_topology_law` — из каких граней собирается сетка: по умолчанию
    только треугольники (`TRIANGLES_V1`), и закон записан в поле результата.
    `digests=False` — не считать ни `semantic_digest` батча, ни `content_digest` (оба — чистые функции батча, ~18 % CPU
    домена): батч идёт с `PENDING_SEMANTIC_DIGEST`, валидатор не сверяет дайджест, результат помечен `digests_deferred`, и
    дайджесты считает `finalize_digests` тот, кому они нужны. Остальной ответ побитово тот же.
    `certify=True` — записать факты шага ширины (`MaterializationV1.interval` и `.structure`): они читаются из подготовки,
    подъёма и батча, ничего в ответе не двигают (счётчики, батч и дайджесты те же побитово).
    `parametric` (`parametric.ParametricRequestV1`, нужен `certify=True`) — записать аффинный сертификат перетаскивания ширины (`MaterializationV1.parametric`): наклон по ширине
    каждой вершины и петли UV из ЭТОГО прогона; считается ПОСЛЕ ответа, на своём бюджете, и ничего в ответе не двигает.
    `defer_checks=True` — lean-тик перетаскивания (LEAN_TICK_DIAGNOSTICS_DEFERRED_V1): проверка батча (`validate_geometry_batch`) и аудит
    (`audit_batch`) отложены до COMMIT, кроме домена выборки (`lean_tick_checks_sampled`, один из `LEAN_TICK_CHECK_SAMPLE`); счётчик
    `LEAN_TICK_CHECKS_DEFERRED` либо `LEAN_TICK_CHECKS_SAMPLED` называет, что сделано. Остальной ответ тот же.
    """

    silhouette = decal_topology_law is DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1
    result = _materialize_domain(
        prepared,
        coverage,
        request,
        work_budget,
        near_planar_lift_law,
        DecalTopologyLawV1.PLANAR_POLYGONS_V1 if silhouette else decal_topology_law,
        silhouette,
        digests,
        certify,
        parametric,
        defer_checks,
        uv_context,
    )
    return replace(result, decal_topology_law=decal_topology_law)


#: LEAN_TICK_DIAGNOSTICS_DEFERRED_V1: на lean-тике проверку и аудит батча проходит один домен из стольких (выборка по домену и ширине).
LEAN_TICK_CHECK_SAMPLE = 16
#: Домен lean-тика, чьи проверка и аудит отложены до COMMIT.
LEAN_TICK_CHECKS_DEFERRED = "LEAN_TICK_CHECKS_DEFERRED"
#: Домен lean-тика из выборки: проверка и аудит выполнены, как на COMMIT.
LEAN_TICK_CHECKS_SAMPLED = "LEAN_TICK_CHECKS_SAMPLED"


def lean_tick_comparable(counters) -> tuple:
    """Числа домена без того, что lean-тик меняет по LEAN_TICK_DIAGNOSTICS_DEFERRED_V1 (числа аудита и отметка отложенной либо выборочной проверки):
    у lean-тика и COMMIT одной ширины они обязаны совпасть."""

    from .audit import AUDIT_COUNTER_NAMES

    return tuple(item for item in counters if item[0] not in AUDIT_COUNTER_NAMES and item[0] not in (LEAN_TICK_CHECKS_DEFERRED, LEAN_TICK_CHECKS_SAMPLED))


def lean_tick_checks_sampled(domain_id: str, alpha) -> bool:
    """Домен в выборке lean-тика: первые четыре байта `sha256("<домен>|<alpha>")` делятся на `LEAN_TICK_CHECK_SAMPLE` — выборка детерминирована и с шириной
    обходит домены (не CRC: он линеен, и смена ширины одной длины сдвигала бы все домены одинаково)."""

    return int.from_bytes(sha256(f"{domain_id}|{alpha}".encode("utf-8")).digest()[:4], "big") % LEAN_TICK_CHECK_SAMPLE == 0


def finalize_digests(result: MaterializationV1) -> MaterializationV1:
    """Результат `digests=False` с настоящими дайджестами: те же, что посчитал бы eager-путь (чистые функции батча).

    Результат с уже посчитанными дайджестами, отказ и результат без батча возвращаются как есть.
    """

    if not result.digests_deferred or not result.is_materialized or result.batch is None:
        return result
    batch = sealed_geometry_batch(result.batch)
    return replace(
        result,
        batch=batch,
        content_digest=sha256(canonical_json_bytes(batch)).hexdigest(),
        digests_deferred=False,
    )


def _step_facts(prepared, coverage, built, admission):
    """`(заверенный интервал ширины, интервал покрытия)` материализованного домена; в ответ они не входят (подпись структуры батча считает `batch_readers`)."""

    triangles = tuple(getattr(built.lift, "triangles", ())) if _is_clipped(admission) else ()
    interval = alpha_interval(prepared, coverage.alpha, triangles, admission.lift_law.value)
    bounds = coverage_interval(prepared, coverage.alpha, triangles, admission.lift_law.value)
    return interval, bounds


def _offset_vertices(batch):
    """Вершины батча, как их читает `offset_normals` (`vert_key.value`, `position`): у батча, чьи записи - нативные строки (BATCH_HANDLE_NATIVE_V1), без постройки записей."""

    views = getattr(batch, "vertex_views", None)
    return batch.vertices if views is None else views()


def _materialize_domain(
    prepared, coverage, request, work_budget, near_planar_lift_law, law, silhouette=False, digests=True, certify=False, parametric=None, defer_checks=False, uv_context=None
) -> MaterializationV1:
    clock = _Clock()
    request = request if request is not None else prepared.compilation.decal_request
    admission = admit_domain(prepared, coverage, request, near_planar_lift_law)
    clock.lap("ADMIT")
    if admission.outcome is not None:
        return _refused(admission.outcome, admission.detail, clock)
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    # КАЖДАЯ материализация считается с холодной памятью канонизации, как и
    # подготовка с покрытием (`run_queue_domain`): попадание в процессную память
    # разложений возвращается до любой оплаты, и статьи `EXACT_WORK_*` зависели
    # бы от того, какие домены процесс видел раньше (в пуле — от раскладки задач
    # по воркерам). Сброс меняет цену, а не ответ; потолок бюджета — авторитет
    # отказа, и он не может быть свойством истории процесса. Память сессии нативного ядра сбрасывается с ней (EXACT_MEMORY_RESET_TOGETHER_V1).
    backend.reset_exact_memory()
    budget = (
        work_budget
        if work_budget is not None
        else exact_work_budget(stage="MATERIALIZE", domain_id=domain_id)
    )
    station_memo = _station_memo(prepared, request, silhouette)
    try:
        built = _build(prepared, coverage, request, admission, budget, clock, law, silhouette, certify and parametric is not None, uv_context)
    except UniformUvRefusal as refusal:
        return _refused(MaterializationOutcome.__members__.get(refusal.name, MaterializationOutcome.UV_UNIFORM_MAPPING_UNSUPPORTED),
                        str(refusal), clock, (*refusal.counters, *budget.counters()))
    except MaterializationRefusal as refusal:
        return _refused(
            refusal.outcome,
            refusal.detail,
            clock,
            (*refusal.counters, *budget.counters()),
        )
    except ExactCanonicalizationWorkBudgetExhausted as exhausted:
        return _refused(
            MaterializationOutcome.EXACT_WORK_BUDGET_EXHAUSTED,
            str(exhausted),
            clock,
            budget.counters(),
        )
    except ExactScalarTextCanonUnsupported as unsupported:
        return canon_unsupported_refusal(unsupported, budget.counters())
    batch = built.batch
    if digests:
        batch = sealed_geometry_batch(batch)
        clock.lap("SEMANTIC_DIGEST")
    checked = not defer_checks or lean_tick_checks_sampled(domain_id, coverage.alpha)
    offset_normals = (
        built.lift.offset_normals(_offset_vertices(batch))
        if getattr(built.lift, "has_offset_normals", False)
        else ()
    )
    # BATCH_READERS_NATIVE_V1: проверка, аудит и подпись структуры (шаг ширины) - один проход порта; эталон - `validate_geometry_batch`, `audit_batch`, `batch_structure`
    issues, audit, structure = batch_readers(
        batch,
        _source_normal(prepared) if checked else None,
        dict(offset_normals) if offset_normals else None,
        validate=checked,
        audit=checked,
        structure=certify,
        check_semantic_digest=digests,
    )
    clock.lap("VALIDATE")
    counters = _counters(built, budget)
    if checked:
        clock.lap("AUDIT")
        counters = counters + audit.counters()
    if defer_checks:
        counters = counters + ((LEAN_TICK_CHECKS_SAMPLED if checked else LEAN_TICK_CHECKS_DEFERRED, 1),)
    if issues:
        shown = "; ".join(
            f"{item.code.value}@{'/'.join(map(str, item.path))}" for item in issues[:8]
        )
        return _refused(
            MaterializationOutcome.BATCH_DID_NOT_VALIDATE,
            f"{len(issues)} issues: {shown}",
            clock,
            counters,
        )
    if audit is not None and audit.problems():
        return _refused(
            MaterializationOutcome.BATCH_DID_NOT_VALIDATE,
            "AUDIT:" + ",".join(audit.problems()),
            clock,
            counters,
        )
    digest = sha256(backend.canonical_bytes_compute(canonical_json_bytes, batch)).hexdigest() if digests else ""
    clock.lap("DIGEST")
    interval, bounds = _step_facts(prepared, coverage, built, admission) if certify else (None, None)
    if certify:
        clock.lap("CERTIFY")
    certificate = None
    if certify and parametric is not None and built.parametric_inputs is not None:
        certificate = certificate_of(built.parametric_inputs, batch, interval, parametric, bool(offset_normals), prepared, coverage)
        clock.lap("PARAMETRIC")
    shell_counters, shell_lines = density_shell_materialization_facts(prepared.compilation.diagnostics)
    return MaterializationV1(
        outcome=MaterializationOutcome.MATERIALIZED,
        batch=batch,
        detail="",
        counters=counters + shell_counters,
        timings=tuple(clock.marks),
        diagnostics=built.lines + shell_lines,
        content_digest=digest,
        vertex_normals=offset_normals,
        offset_normal_law=OFFSET_NORMAL_LAW if offset_normals else "",
        offset_normals_digest=offset_normals_digest(offset_normals),
        clip_memo=built.clip_memo,
        station_memo=station_memo,
        digests_deferred=not digests,
        interval=interval,
        structure=structure,
        coverage_bounds=bounds,
        parametric=certificate,
    )
