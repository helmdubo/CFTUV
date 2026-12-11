"""PREPARED_DOMAIN_WIRE_V1: one prepared domain as the versioned wire `PreparedDomainV1` (`native/cftuv-prepared`).

ЗАЧЕМ. Родитель держал подготовку холодного домена пиклом-рецептом: разворот пикла - это ПОВТОР подготовки (`restore_preparation`, ~12 мс на
домен, 31.7 с отладочного нажатия на `cover.008`), и сделать его без GIL нельзя. Провод - те же данные значениями: воркер пишет его после
PREPARE рядом с пиклом (`cold_preparation_fields`), родитель хранит байты (`LazyPreparationV1.wire`), Rust читает их без Python
(`prepared_wire_decode_v1`, `prepared_wire_decode_all_v1`). Это вход тика домена на потоках Rust (THREAD-1); вычисление тика - не здесь.

ЧТО НА ПРОВОДЕ. Строки читаются здесь с живой подготовки (`prepared_rows`), программа покрытия - факты, из которых собраны её резидентные ручки
(их держит расширение). Скелета, отчёта моста, памяти плана и Python-кэшей на проводе нет: продукт их не читает либо они - кэши чистых функций.
Исключение - MATERIALIZE (PREPARED_DOMAIN_WIRE_MATERIALIZE_V1, `materialize_row`, схема секции 8): факты сертификата плоскости, которые судит
`admit_domain`, и таблица станций цепей с ценой промаха (память `("stations",)` либо тот же счёт здесь, на холодной памяти): тик судит допуск и
платит за таблицу сам. Схема 4 добавляет входы закона станций цепей (`station_law_row`): тик сам строит планы станций под допуском хорды
запроса, отличным от опорного (TICK_CHORD_OFFSET_V1). Схема 5 - подъём на треугольники источника кадра не на точной плоскости (`surface_row`,
SURFACE_LIFT_ON_WIRE_V1), построенный здесь на опорном смещении, либо имя, почему его нет; схема 6 - тексты диагностик сертификата кадра к нему
(`surface_notes_row`, SURFACE_NOTES_ON_WIRE_V1); схема 7 - записи памяти канонизации, которые оставил счёт таблицы (`stations_memory_row`,
STATIONS_MEMORY_ON_WIRE_V1): попадание памяти с ценой возвращает их вместе с ценой, и тик - тоже. Провод схемы 8 - провод отказа подготовки
(`product_wire_of`, PREPARED_WIRE_REFUSAL_V1: одна секция PREPARATION_REFUSED с исходом и подробностью отказа PREPARE); схема 9 (секция
MATERIALIZE схемы 8) - факты судьи противостояния нормалей смещения вместо противостояний, допущенных на опорном смещении
(`opposition_facts`, OPPOSITION_FACTS_ON_WIRE_V1): тик судит подъём на смещении запроса сам. Таблица в секции есть всегда: без неё кодер
отказывает по имени, и провода нет. Провод без секции тик называет
(`INPUT:PREPARED_WIRE_SCHEMA`); секцию чужой схемы читатель отказывает вместе с проводом.

ИМЕНОВАННЫЕ ИСХОДЫ. Подготовка, которую провод не несёт, - названная причина (`PREPARED_WIRE_*`), а не сбой задачи: пикл остаётся
запасным путём. Причина едет в ответе воркера (`DomainTaskResultV1.prepared_wire_outcome`), и родитель считает исходы нажатия по имени
(`record_wire_outcomes`: счётчики `PRODUCTION_POOL_PREPARED_WIRE_*`); `WIRE_OUTCOMES` - тот же счёт внутри процесса воркера. Паника кодера
(`PanicException` pyo3 - `BaseException`) - тоже названная причина (`PREPARED_WIRE_ENCODE_REFUSED`), а не смерть воркера. Порченый провод -
названный отказ расширения (`PREPARED_WIRE_*`), а не частичное значение. Подготовке, которую посчитал сам родитель (нет пула, малая партия, упавшая
задача), провод пишет тот же писатель (`wire_and_outcome`, PARENT_PREPARED_WIRE_V1) после её первого расчёта; исход - счётчик `PRODUCTION_PARENT_*`.

ДОКАЗАТЕЛЬСТВО ПОЛНОТЫ (`rebuild_at_edge`): подготовка собирается второй раз только из провода - вход (план, контекст, домен) из записанного
рецепта (`RECOVERY`), регионы и разбиения из `REGIONS`, владелец и опоры повтором `COVERAGE_PROGRAM` в Rust, - и продукт обеих сверяется
семантическим компаратором (`tools/native_prepared_wire_corpus.py`, `tests/test_native_prepared_wire.py`).
"""

from __future__ import annotations

from dataclasses import fields as dataclass_fields
from decimal import Decimal
from enum import Enum
from fractions import Fraction

WIRE_SCHEMA = 9

#: Исход воркера, написавшего провод.
WIRE_WRITTEN = "PREPARED_WIRE_WRITTEN"
#: Исход воркера, написавшего провод отказа подготовки (PREPARED_WIRE_REFUSAL_V1, `product_wire_of`).
REFUSAL_WRITTEN = "PREPARED_WIRE_REFUSAL_WRITTEN"
#: Сколько проводов воркер написал (`WIRE_WRITTEN`) и почему не написал остальные (имя причины `PREPARED_WIRE_*`), за процесс: не более
#: `WIRE_OUTCOME_NAMES` имён, остальное под `OTHER`.
WIRE_OUTCOMES: dict = {}
WIRE_OUTCOME_NAMES = 32
#: Счётчик нажатия родителя на исход провода: префикс и имя исхода (`PRODUCTION_POOL_PREPARED_WIRE_WRITTEN`, `..._ENCODE_REFUSED`, ...).
WIRE_OUTCOME_COUNTER_PREFIX = "PRODUCTION_POOL_"


class WireRefused(ValueError):
    """Подготовка, которую провод не несёт: `name` - имя причины (`PREPARED_WIRE_*`), текст - где."""

    def __init__(self, name: str, detail: str = "") -> None:
        super().__init__(f"{name}: {detail}" if detail else name)
        self.name = name


def _module():
    from cftuv_envelope.backend import _native

    module, _ = _native()
    return module if getattr(module, "PREPARED_WIRE_SCHEMA", None) == WIRE_SCHEMA else None


def _note(name: str) -> None:
    if name not in WIRE_OUTCOMES and len(WIRE_OUTCOMES) >= WIRE_OUTCOME_NAMES:
        name = "OTHER"
    WIRE_OUTCOMES[name] = WIRE_OUTCOMES.get(name, 0) + 1


# ---- rows off the live preparation ------------------------------------------------------------------------------


def _q(value) -> Fraction:
    """`ExactRationalV1` (или число) точной дробью."""

    if isinstance(value, (int, Fraction)):
        return Fraction(value)
    return Fraction(value.numerator, value.denominator)


def _ids(items) -> tuple:
    return tuple(item.value for item in items)


def _enum(value):
    return None if value is None else value.value


_SKIP = object()


def _law(value):
    """Скалярное поле запроса значением провода (`None`, `bool`, `int`, `Fraction`, `float`, строка) либо `_SKIP` (множества, записи)."""

    if value is None or isinstance(value, (bool, int, float, str, Fraction)):
        return value
    if isinstance(value, Enum):
        return value.value if isinstance(value.value, str) else str(value.value)
    if isinstance(value, Decimal):
        return Fraction(value)
    if hasattr(value, "numerator") and hasattr(value, "denominator"):
        return Fraction(value.numerator, value.denominator)
    for name in ("value", "symbol"):
        if hasattr(value, name):
            return _law(getattr(value, name))
    return _SKIP


def identity_row(prepared) -> tuple:
    compilation = prepared.compilation
    return (
        compilation.plan_key.patch_domain_id.value,
        compilation.owner_patch_id.value,
        compilation.source_revision.value,
        compilation.plan_key.decal_request_id.value,
        repr(prepared._identity_at_build),
        tuple("" if item is None else str(item) for item in prepared._options),
    )


def budget_row(budget) -> tuple | None:
    if budget is None:
        return None
    return (budget.mode.name, budget.cap, budget.stage, budget.domain_id, budget.superlevel, tuple(budget.spent_by_article()))


def _face_row(face) -> tuple:
    line = face.line
    return (
        tuple(face.owner), tuple(face.source_start), tuple(face.source_end), tuple((x, y) for x, y in face.points), face.doubled_area,
        None if line is None else (line.a, line.b, line.c, line.q),
    )


def _partition_row(partition) -> tuple | None:
    if partition is None:
        return None
    return (_enum(partition.outcome), tuple(_face_row(face) for face in partition.faces), partition.doubled_area, partition.polygon_doubled_area, partition.detail)


def region_row(region) -> tuple:
    crowded = region.crowded_chains
    return (
        region.region_id, _enum(region.bridge_outcome), _enum(region.skeleton_outcome), _enum(region.face_outcome),
        tuple((tuple(key), spec) for key, spec in region.owner_by_edge), tuple(tuple(key) for key in region.wall_spans), region.wall_edge_count,
        tuple(tuple(key) for key in region.ambiguous_owner_spans),
        tuple((item.envelope_spec_id, item.corner_relation_id, item.anchor, item.reason) for item in region.degraded_miter_corners),
        None if crowded is None else (crowded.faces, crowded.paths, crowded.combinations, crowded.selected),
        region.face_spec_ids, _partition_row(region.partition),
    )


def frame_row(prepared) -> tuple:
    from cftuv_envelope.contracts.metric import DevelopableBandChartCertificateV1, RationalAffinePlanarMetricV2, band_is_reach_limited
    from cftuv_envelope.materialize.domain import _source_normal
    from cftuv_envelope.materialize.lift import plane_normal_binary64

    frame = prepared.context.frame
    certificate = getattr(frame, "planarity_certificate", None)
    if type(certificate) is DevelopableBandChartCertificateV1 and band_is_reach_limited(certificate):
        # стена досягаемости полосы (`conveyor._coverage_refusal`) проводом не едет: тик домена прочесть её не может, домен считает эталон
        raise WireRefused("PREPARED_WIRE_REACH_LIMITED", type(certificate).__name__)
    metric = getattr(frame, "metric", frame)
    if type(metric) is not RationalAffinePlanarMetricV2:
        raise WireRefused("PREPARED_WIRE_FRAME_UNSUPPORTED", type(frame).__name__)
    try:
        normal = plane_normal_binary64(metric)
        plane = (normal.x, normal.y, normal.z)
    except ValueError:  # развёртка: у карты нет плоскости источника (`_refuse_unfolded`)
        plane = None
    point = lambda item: (_q(item.x), _q(item.y), _q(item.z))  # noqa: E731
    matrix = lambda item: (_q(item.m00), _q(item.m01), _q(item.m10), _q(item.m11))  # noqa: E731
    coordinates = sorted(
        (item.source_vertex_id.value, _q(item.domain_coordinate.x), _q(item.domain_coordinate.y)) for item in metric.exact_source_vertex_coordinates
    )
    lattice = prepared.lattice
    return (
        type(frame).__name__, metric.chart_orientation.value, point(metric.exact_origin), point(metric.exact_basis_a), point(metric.exact_basis_b),
        matrix(metric.exact_gram_matrix), matrix(metric.exact_inverse_gram_matrix), plane, tuple(_source_normal(prepared)),
        None if lattice is None else lattice.scale, tuple(coordinates),
    )


def plan_row(prepared) -> tuple:
    from cftuv_envelope._chain_station import free_vertices, inert_face_pairs
    from cftuv_envelope.contracts.envelopes import StripEnvelopeSpec
    from cftuv_envelope.reference.density_shell_events import density_shell_materialization_facts

    compilation = prepared.compilation
    request = compilation.decal_request
    laws = tuple(
        (item.name, value) for item in dataclass_fields(request) if (value := _law(getattr(request, item.name))) is not _SKIP
    )
    seeds = {getattr(item, "seed_id", None): item for item in compilation.seeds}
    strips = []
    for spec in sorted((item for item in compilation.envelope_specs if isinstance(item, StripEnvelopeSpec)), key=lambda item: item.envelope_spec_id.value):
        seed = seeds.get(spec.source_seed_id)
        if seed is None:
            continue
        components = sorted(item.front_component_id.value for item in compilation.front_components if item.chain_use_id == seed.chain_use_id)
        strips.extend((spec.envelope_spec_id.value, seed.chain_use_id.value, component) for component in components)
    plans = compilation.chain_station_plans
    counters, lines = density_shell_materialization_facts(compilation.diagnostics)
    return (
        laws, tuple(strips), tuple(sorted(free_vertices(plans))), tuple(sorted(tuple(sorted(pair)) for pair in inert_face_pairs(plans))),
        tuple(counters), tuple(lines),
    )


def snapshot_row(snapshot) -> tuple:
    from cftuv_envelope.numeric import LocalPoint3V1

    surface = snapshot.surface_ir

    def position(vertex):
        # the Python law's own test (`isinstance`): a stand-in with x, y, z is not a position (the reference reads none from it)
        point = vertex.position
        return (point.x, point.y, point.z) if isinstance(point, LocalPoint3V1) else None

    def normal(face):
        item = face.polygon_normal
        return (item.x, item.y, item.z)

    return (
        tuple(sorted((item.vertex_id.value, position(item)) for item in snapshot.source_vertices)),
        tuple(sorted((item.edge_id.value, item.vertex_a_id.value, item.vertex_b_id.value) for item in surface.source_edges)),
        tuple(sorted((item.face_id.value, item.patch_id.value, _ids(item.vertex_cycle), _ids(item.edge_cycle), normal(item)) for item in surface.source_faces)),
        tuple(sorted(
            (item.physical_chain_id.value, item.is_closed, _ids(item.ordered_source_vertex_ids), _ids(item.ordered_physical_edge_ids))
            for item in snapshot.physical_chains
        )),
        tuple(sorted(
            (item.chain_use_id.value, item.physical_chain_id.value, item.owner_patch_id.value, item.patch_domain_id.value,
             None if item.boundary_loop_id is None else item.boundary_loop_id.value, item.orientation.value)
            for item in snapshot.chain_uses
        )),
        tuple(sorted(
            (item.boundary_loop_id.value, item.patch_domain_id.value, item.kind.value, _ids(item.ordered_chain_use_ids))
            for item in snapshot.boundary_loops
        )),
    )


def _named(item):
    return None if item is None else item.value


def _stretch_row(stretch) -> tuple:
    """`DevelopableStretchCertificateV1`: всё, что читают `stretch_violations` и `stretch_refusal_text`."""

    return (
        stretch.law.value, _q(stretch.stretch_budget), stretch.triangles_measured, stretch.triangles_outside_budget,
        _named(stretch.first_outside_triangle_id), _named(stretch.worst_triangle_id), _q(stretch.worst_band_squared_upper),
        stretch.chart_degenerate_triangle_count, stretch.chart_flipped_triangle_count, _named(stretch.first_flipped_triangle_id),
    )


def _triangle_pair(triangle, face, what: str):
    """`(треугольник, грань)` текста отказа ширины: треугольник без грани текст не напишет (эталон упал бы на нём) - названная причина."""

    if triangle is None:
        return None
    if face is None:
        raise WireRefused("PREPARED_WIRE_ADMISSION_UNSUPPORTED", f"{what} {triangle.value} without its face")
    return (triangle.value, face.value)


def _width_row(width) -> tuple:
    """`NearPlanarWidthDistortionCertificateV1`: всё, что читают `width_distortion_violations` и `width_distortion_refusal_text`."""

    return (
        width.law.value, _q(width.width_budget), _q(width.min_cos_squared), width.triangles_measured,
        _triangle_pair(width.worst_triangle_id, width.worst_face_id, "the worst triangle"), width.degenerate_triangle_count,
        _named(width.first_degenerate_triangle_id), width.folded_triangle_count,
        _triangle_pair(width.first_folded_triangle_id, width.first_folded_face_id, "the first folded triangle"),
    )


def admission_row(prepared) -> tuple:
    """`(planar_metric, certificate, planarity, stretch, boundary_overlaps, width)`: то, что `admit_domain` судит после смещения, - метрика
    `RationalAffinePlanarMetricV2`, вид сертификата плоскости и записи его судей (растяжение и перекрытия развёртки, искажение ширины near-planar)."""

    from cftuv_envelope.contracts.metric import (
        ExactSourcePlaneCertificateV1,
        NearPlanarProjectionCertificateV1,
        RationalAffinePlanarMetricV2,
        is_unfolded_certificate,
    )

    frame = prepared.context.frame
    certificate = getattr(frame, "planarity_certificate", None)
    if not isinstance(frame, RationalAffinePlanarMetricV2):
        return (False, type(certificate).__name__, None, None, 0, None)
    if isinstance(certificate, ExactSourcePlaneCertificateV1):
        return (True, type(certificate).__name__, "PLANAR_EXACT", None, 0, None)
    if isinstance(certificate, NearPlanarProjectionCertificateV1):
        width = certificate.width_distortion
        return (True, type(certificate).__name__, "NEAR_PLANAR", None, 0, None if width is None else _width_row(width))
    if is_unfolded_certificate(certificate):
        return (
            True, type(certificate).__name__, "DEVELOPABLE_UNFOLDED", _stretch_row(certificate.stretch), certificate.chart_boundary_overlap_count, None,
        )
    return (True, type(certificate).__name__, None, None, 0, None)


def _stations_counted(prepared):
    """`(таблица, карта отрезков, цена, память)` первого круга `_stations_of`, посчитанные здесь так, как их считает материализация: эталоном на
    ХОЛОДНОЙ памяти канонизации (память вызывающего возвращается) под неограниченным бюджетом, цена - разность статей, память - то, что счёт в
    ней оставил (`factorization_memory_delta`, как её пишет `memo.priced`)."""

    from cftuv_envelope import backend
    from cftuv_envelope.exact_sqrt_sum import (
        factorization_memory_delta,
        factorization_memory_marker,
        isolated_factorization_memory,
        unlimited_reference_budget,
    )
    from cftuv_envelope.materialize.stations import chain_station_table, shared_region_loops, source_chain_by_span

    budget = unlimited_reference_budget(stage="MATERIALIZE", domain_id=prepared.compilation.plan_key.patch_domain_id.value)
    with backend.use_backend("PYTHON"), isolated_factorization_memory(), shared_region_loops(prepared):
        marker = factorization_memory_marker()
        before = budget.spent_by_article()
        table = chain_station_table(prepared, budget)
        spans = source_chain_by_span(prepared)
        spent = tuple(after - was for after, was in zip(budget.spent_by_article(), before))
        memory = factorization_memory_delta(marker)
    return table, spans, spent, memory


def _stations_entry(prepared):
    """`(таблица, карта отрезков, цена, память)`: запись памяти `("stations",)` (материализация уже прошла), иначе тот же счёт здесь."""

    from cftuv_envelope.materialize.memo import memo_of

    memo = memo_of(prepared)
    found = None if memo is None else memo.fetch(("stations",))
    if found is not None:
        (table, spans), spent, memory = found
        return table, spans, tuple(spent), memory
    return _stations_counted(prepared)


def stations_memory_row(memory) -> tuple:
    """`FactorizationMemoryDeltaV1` счёта таблицы станций строкой провода (STATIONS_MEMORY_ON_WIRE_V1, MATERIALIZE схема 7): `(разложения,
    бесквадратные расщепления, носители, простые)`, каждая таблица в порядке вставки. Попадание `memo.priced` возвращает эти записи в память
    канонизации вместе с ценой, и стадии после таблицы (точная сетка) снимают её простые делением; тик возвращает их в свою память так же."""

    return (
        tuple((key, tuple(tuple(pair) for pair in pairs)) for key, pairs in memory.factorizations),
        tuple((key, tuple(split)) for key, split in memory.squarefree),
        tuple((key, tuple(support)) for key, support in memory.supports),
        tuple(memory.primes),
    )


def _station_rows(table) -> tuple:
    """`ChainStationTableV1` строкой провода: словари - парами в их порядке, множества - отсортированными."""

    runs = []
    for run_id, run in table.runs.items():
        if run_id != run.run_id:
            raise WireRefused("PREPARED_WIRE_STATIONS_UNSUPPORTED", f"run {run.run_id} under the key {run_id}")
        runs.append((
            run.run_id, run.chain_id, run.chain_use_id, run.run_index, tuple(run.origin), tuple(run.direction), run.s_origin, run.inverse_length,
            tuple(run.covector), tuple(run.physical_edge_ids), tuple(run.lineage_ids),
        ))
    edges = tuple(
        (region, tuple(key), edge.run_id, edge.chain_id, edge.chain_use_id, edge.physical_edge_id, tuple(edge.start), tuple(edge.end),
         edge.start_vertex_id, edge.end_vertex_id, bool(edge.along_chain_use))
        for (region, key), edge in table.edges.items()
    )
    corners = tuple(
        ((region, tuple(node)), tuple((item.region_id, tuple(item.node), item.vertex_id, tuple(item.incoming), tuple(item.outgoing)) for item in found))
        for (region, node), found in table.corners.items()
    )
    return (
        table.scale, tuple(table.gram), tuple(runs), edges, corners,
        tuple(((region, tuple(node)), vertex) for (region, node), vertex in table.node_vertex_ids.items()),
        tuple(sorted(table.unnamed_chain_ids)), tuple(sorted(table.restart_chain_ids)), tuple(table.counters), tuple(table.skips),
        tuple(table.flow_of_run.items()), tuple((tuple(runs_of), station) for runs_of, station in table.joins.items()), tuple(table.frame_of_run.items()),
        tuple(table.cuts), tuple(table.same_chain_joins), tuple(table.plan_joins), tuple(table.fold_miters), tuple(table.density_zero_miters),
    )


def grid_row(prepared) -> tuple:
    """`(window_step, snap_notes)`: ячейка источника домена (`source_step_of`: `Fraction` либо `None` без решётки источника) и диагностики закона
    масштаба (`snap_scale_notes`), которые ответ домена дописывает к своим (MATERIALIZE схема 3)."""

    from cftuv_envelope.materialize.source_lift import source_step_of

    from .envelope_snap_retry import snap_scale_notes

    return source_step_of(prepared.context.frame), tuple(snap_scale_notes(prepared))


def chord_row(prepared) -> tuple | None:
    """`(refinement_power, chains)`: то, что `station_chord_vertices` (`chord_station._plan`) читает из привязки прямых цепей
    `ChainStraightEvaluationGeometryBindingV2`, - цепи по id, у цепи `(id, refined_endpoint_span_k, base_start_node, primitive_direction,
    assignments)`, назначения по `ordinal`: `(ordinal, source_vertex_id, projection_k_gram, selected_k, assigned_refined_node)`. Иная привязка
    либо её нет - `None` (закон проходит без изменений). MATERIALIZE схема 3."""

    from cftuv_envelope.contracts.plan import ChainStraightEvaluationGeometryBindingV2

    binding = prepared.compilation.evaluation_geometry_binding
    if not isinstance(binding, ChainStraightEvaluationGeometryBindingV2):
        return None
    chains = sorted(binding.straight_chain_bindings, key=lambda item: item.physical_chain_id.value)
    return binding.refinement_power, tuple(
        (
            chain.physical_chain_id.value, chain.refined_endpoint_span_k, tuple(chain.base_start_node), tuple(chain.primitive_direction),
            tuple(
                (item.ordinal, item.source_vertex_id.value, _q(item.projection_k_gram), item.selected_k, tuple(item.assigned_refined_node))
                for item in sorted(chain.internal_assignments, key=lambda item: item.ordinal)
            ),
        )
        for chain in chains
    )


def station_law_row(prepared) -> tuple:
    """`(full, bend, kinds, corners, neighbours)`: что закон станций цепей (`_chain_station.chain_station_plans`) читает в снапшоте сверх строки
    снапшота (MATERIALIZE схема 4, TICK_CHORD_OFFSET_V1): режим полезной нагрузки поверхности (`FULL_HOST_SURFACE`), предел изгиба закона
    (`BEND_LIMIT`), имя вида каждой физической цепи в порядке строки снапшота (по id), вершины угловых и стыковых отношений (множество по id) и
    соседние грани шва `(id грани, id патча, id вершин, позиции)`, позиция - `(x, y, z)` либо `None`, если она не `LocalPoint3V1`. Тик по ним
    сам строит планы станций под допуском хорды запроса, отличным от опорного (`domain._station_plans`); опорный допуск читает планы компиляции.
    Значение, которое закон отказал бы, провод несёт как есть: отказ - дело тика, по имени."""

    from cftuv_envelope._chain_station import BEND_LIMIT
    from cftuv_envelope.contracts.surface import SurfacePayloadMode
    from cftuv_envelope.numeric import LocalPoint3V1

    snapshot = prepared.context.snapshot

    def point(item):
        return (item.x, item.y, item.z) if type(item) is LocalPoint3V1 else None

    chains = sorted(snapshot.physical_chains, key=lambda item: item.physical_chain_id.value)
    corners = {item.source_vertex_id.value for relations in (snapshot.corner_relations, snapshot.junction_relations) for item in relations}
    neighbours = sorted(
        ((item.face_id.value, item.patch_id.value, _ids(item.vertex_ids), tuple(point(position) for position in item.positions))
         for item in snapshot.seam_neighbour_faces),
        key=lambda row: (row[0], row[1], row[2], tuple((1, *position) if position is not None else (0,) for position in row[3])),
    )
    return (
        snapshot.surface_ir.payload_mode is SurfacePayloadMode.FULL_HOST_SURFACE, BEND_LIMIT, tuple(item.kind.name for item in chains),
        tuple(sorted(corners)), tuple(neighbours),
    )


#: Метка строки допущенного противостояния в диагностиках сертификата (`surface_notes_row`): её место на проводе, текст пишет тик.
OPPOSITION_LINE = "\x00OPPOSITION_LINE\x00"
#: Исход `offset_normal._refusal`: отказ нормалей смещения (до суда и самого суда).
OPPOSES = "SURFACE_OFFSET_NORMAL_OPPOSES_TRIANGLE"


def surface_notes_row(certificate, near: bool, lift) -> tuple:
    """Диагностики сертификата кадра (SURFACE_NOTES_ON_WIRE_V1): `(исход, текст без заметки подъёма, ((исход, токен, текст), ...), противостояние)`
    - то, что `domain._diagnostics` пишет из сертификата плоскости под продуктовым законом укладки (`SOURCE_FACES_CLIPPED_V1`, на поверхность), теми
    же функциями эталона. Заметку подъёма (`plane.note()`, счётчики нахождений тика) текст не несёт: эталон ставит её в самый конец, и тик дописывает
    свою. Строку допущенного противостояния текст тоже не несёт (OPPOSITION_FACTS_ON_WIRE_V1): её число - глубина на смещении запроса, - только
    место `(at, исход, токен)` среди строк после первой (метка `OPPOSITION_LINE`), либо `None`, если допускать нечего; текст пишет тик."""

    from cftuv_envelope.materialize import domain

    lines = []

    def add(_severity, outcome, token, _lineage, text):
        lines.append((outcome.value, token, text))

    if near:
        add(None, domain.NamedOutcome.NEAR_PLANAR_LIFT_ONTO_SOURCE_TRIANGLES, "domain", (), domain._near_planar_numbers(certificate, True, ""))
    else:
        bound = lift.bind(None)
        domain._developable_diagnostics(certificate, "", bound.gap_note(), OPPOSITION_LINE if lift.opposition else "", add)
    (outcome, _token, head), *after = lines
    places = [index for index, line in enumerate(after) if line[2] == OPPOSITION_LINE]
    opposition = None
    if places:
        at = places[0]
        opposition = (at, after[at][0], after[at][1])
        del after[at]
    return outcome, head, tuple(after), opposition


def surface_lift_row(lift, notes: tuple) -> tuple:
    """`SurfaceLiftV1` строкой провода: `("LIFT", scale, triangles, degenerate, snapped, residual, collapsed, notes)`, треугольник - `(name, chart,
    corners, normals | None, face)` без производных полей (`twice_area`, `box` - функции карты), `notes` - `surface_notes_row`. Допущенных
    противостояний строка не несёт: их судит тик по фактам судьи (`opposition_facts`)."""

    triangles = tuple(
        (item.name, tuple((Fraction(x), Fraction(y)) for x, y in item.chart), tuple(tuple(Fraction(axis) for axis in corner) for corner in item.corners),
         tuple(tuple(normal) for normal in item.normals) if item.normals else None, item.face)
        for item in lift.triangles
    )
    return (
        "LIFT", lift.scale, triangles, lift.degenerate_projections, lift.snapped_vertices, Fraction(lift.snap_residual), lift.collapsed_by_snapping,
        notes,
    )


def opposition_facts(frame, snapshot, owner_patch_id) -> tuple:
    """Факты судьи противостояния нормалей смещения (OPPOSITION_FACTS_ON_WIRE_V1): `(facts, before)`. `facts` - `((triangle, vertex, worst,
    floor | None), ...)`: треугольники, до которых доходит `offset_normal._judge_opposition`, в порядке суда - первая противостоящая вершина,
    худший косинус и пол `μ` (`None` - границы нет: суд отказывает на любом смещении и дальше не идёт). `before` - подробность отказа нормалей ДО
    суда (он от смещения не зависит; фактов тогда нет), иначе `None`. Пролог `lift_surface.surface_lift_of` и `source_vertex_normals` повторены
    теми же выражениями (те же binary64); сверку с эталоном делает `surface_row`. Кадр не развёртка - нормалей нет: `((), None)`."""

    import math

    from cftuv_envelope.contracts.metric import DevelopableBandChartCertificateV1, is_unfolded_certificate
    from cftuv_envelope.materialize import offset_normal as law
    from cftuv_envelope.materialize.lift_surface import _fraction

    certificate = frame.planarity_certificate
    if not is_unfolded_certificate(certificate):
        return (), None
    position = {
        item.source_vertex_id: tuple(_fraction(axis) for axis in (item.position.x, item.position.y, item.position.z))
        for item in certificate.snapped_source_positions
    }
    support = certificate.support_triangle_ids if type(certificate) is DevelopableBandChartCertificateV1 else None
    owner_faces = {face.face_id for face in snapshot.surface_ir.source_faces if face.patch_id == owner_patch_id}
    owned = sorted(
        (item for item in snapshot.surface_ir.surface_triangles
         if item.source_face_id in owner_faces and (support is None or item.triangle_id in support)),
        key=lambda item: item.triangle_id.value,
    )
    corners = {item.triangle_id: tuple(tuple(float(axis) for axis in position[vertex]) for vertex in item.vertex_ids) for item in owned}
    unit, total = {}, {}
    for item in owned:
        points = corners[item.triangle_id]
        normal = law._cross(law._vector(points[0], points[1]), law._vector(points[0], points[2]))
        if not law._length(normal):
            return (), f"triangle {item.triangle_id.value} has no normal"
        unit[item.triangle_id] = law._unit(normal)
        for index, vertex in enumerate(item.vertex_ids):
            first = law._vector(points[index], points[(index + 1) % 3])
            second = law._vector(points[index], points[(index + 2) % 3])
            angle = math.atan2(law._length(law._cross(first, second)), law._dot(first, second))
            weighted = tuple(angle * axis for axis in unit[item.triangle_id])
            total[vertex] = tuple(a + b for a, b in zip(total.get(vertex, (0.0, 0.0, 0.0)), weighted))
    result = {}
    for vertex, vector in sorted(total.items(), key=lambda entry: entry[0].value):
        if not law._length(vector):
            return (), f"the angle-weighted normal of vertex {vertex.value} is zero"
        result[vertex] = law._unit(vector)
    facts = []
    for item in owned:
        normals = tuple(result[vertex] for vertex in item.vertex_ids)
        triangle_normal = unit[item.triangle_id]
        opposing = [vertex for vertex, normal in zip(item.vertex_ids, normals) if not law._dot(normal, triangle_normal) > 0.0]
        if not opposing:
            continue
        worst = min(law._dot(normal, triangle_normal) for normal in normals)
        summed = tuple(normals[0][axis] + normals[1][axis] + normals[2][axis] for axis in range(3))
        floor = None
        if law._length(summed):
            mean = law._unit(summed)
            lowest = min(law._dot(normal, mean) for normal in normals)
            floor = lowest if lowest > 0.0 else None  # `not floor > 0.0` - границы нет (и у NaN)
        facts.append((item.triangle_id.value, opposing[0].value, worst, floor))
        if floor is None:
            break
    return tuple(facts), None


def judged_offset(facts) -> Fraction:
    """Смещение, на котором пишется подъём (OPPOSITION_FACTS_ON_WIRE_V1): наибольшее не выше опорного, где суд допускает каждое ограниченное
    противостояние, - `min(опорное, tolerance * μ / D)` по треугольникам с `D > 0`. Подъём от смещения иначе не зависит."""

    from cftuv_envelope.materialize.offset_normal import OFFSET_OPPOSITION_DEPTH_TOLERANCE, OFFSET_REFERENCE_METRES

    at = OFFSET_REFERENCE_METRES
    for _triangle, _vertex, worst, floor in facts:
        reach = max(0.0, -worst)
        if floor is not None and reach > 0.0:
            at = min(at, OFFSET_OPPOSITION_DEPTH_TOLERANCE * Fraction(floor) / Fraction(reach))
    return at


def _judge_differs(facts, before, at, refusal=None, tolerated=()) -> str | None:
    """Сверка фактов судьи с эталоном на смещении `at`: подъём - его допущенные противостояния те же, что даёт суд по фактам (треугольник,
    вершина, косинус, глубина, смещение - побитово); отказ - тот, что даёт суд (до суда, безграничный треугольник), а иной отказ - не нормалей.
    `None` - совпало, иначе текст расхождения."""

    unbounded = bool(facts) and facts[-1][3] is None
    expected = before
    if expected is None and unbounded:
        expected = f"the offset normal of vertex {facts[-1][1]} opposes the normal of its triangle {facts[-1][0]}"
    if refusal is not None:
        found = (refusal.outcome.value, refusal.detail)
        if found == (OPPOSES, expected) or (expected is None and found[0] != OPPOSES):
            return None
        return f"the reference refuses {found[0]}: {found[1]}"[:160]
    if expected is not None:
        return f"the reference lifts where the judge refuses: {expected}"[:160]

    def bits(row):
        return tuple(value.hex() if isinstance(value, float) else value for value in row)

    judged = tuple(bits((triangle, vertex, worst, float(at) * max(0.0, -worst) / floor, at)) for triangle, vertex, worst, floor in facts)
    found = tuple(bits((item.triangle, item.vertex, item.cosine, item.depth, Fraction(item.offset))) for item in tolerated)
    return None if judged == found else f"{len(found)} oppositions tolerated, the judge tolerates {len(judged)}"


def surface_row(prepared, scale: int) -> tuple:
    """`(row, facts)`: подъём на треугольники источника (MATERIALIZE схема 5, SURFACE_LIFT_ON_WIRE_V1; схема 6 - тексты диагностик
    `surface_notes_row`; схема 8 - факты судьи `opposition_facts`, OPPOSITION_FACTS_ON_WIRE_V1) - `lift_surface.surface_lift_of(frame, snapshot,
    owner, scale)` на смещении `judged_offset` (опорном, если противостояний в нём нет), - то, что материализация домена не на точной плоскости
    кладёт в память плана (`domain._lift_of`; ширина и смещение в него иначе не входят). `None` - кадр, который эталон кладёт на плоскость либо не
    допускает до подъёма (не near-planar с записью искажения ширины и не развёртка). Отказ подъёма эталона (`MaterializationRefusal`) -
    `("REFUSED", outcome, detail)`: исход домена на каждой ширине, дошедшей до подъёма, если суд по фактам на смещении запроса не отказывает
    раньше; иной сбой и расхождение фактов с эталоном - `("UNAVAILABLE", имя)` без фактов: тик называет отказ сам, провод пишется. Запись памяти
    плана `("surface_lift", scale)` (материализация на опорном смещении уже прошла) читается, а не считается заново; посчитанное здесь в память
    не кладётся (как `_stations_entry`)."""

    from cftuv_envelope.contracts.metric import NearPlanarProjectionCertificateV1, RationalAffinePlanarMetricV2, is_unfolded_certificate
    from cftuv_envelope.materialize.frames import MaterializationRefusal
    from cftuv_envelope.materialize.lift_surface import surface_lift_of
    from cftuv_envelope.materialize.memo import memo_of
    from cftuv_envelope.materialize.offset_normal import OFFSET_REFERENCE_METRES

    frame = prepared.context.frame
    certificate = getattr(frame, "planarity_certificate", None)
    if not isinstance(frame, RationalAffinePlanarMetricV2):
        return None, ()
    near = isinstance(certificate, NearPlanarProjectionCertificateV1) and certificate.width_distortion is not None
    if not (near or is_unfolded_certificate(certificate)):
        return None, ()
    snapshot, owner = prepared.context.snapshot, prepared.compilation.owner_patch_id
    try:
        facts, before = ((), None) if near else opposition_facts(frame, snapshot, owner)
    except Exception as exc:  # noqa: BLE001 - факты, которые провод не несёт, - названная причина: тик подъём не отвечает
        return ("UNAVAILABLE", f"OPPOSITION_FACTS: {type(exc).__name__}: {exc}"[:200]), ()
    at = judged_offset(facts)
    memo = memo_of(prepared) if at == OFFSET_REFERENCE_METRES else None
    lift = None if memo is None else memo.fetch(("surface_lift", scale))
    if lift is None:
        try:
            lift = surface_lift_of(frame, snapshot, owner, scale, *(() if at == OFFSET_REFERENCE_METRES else (at,)))
        except MaterializationRefusal as refusal:
            differs = _judge_differs(facts, before, at, refusal)
            if differs is not None:
                return ("UNAVAILABLE", f"OPPOSITION_FACTS_DIFFER: {differs}"), ()
            return ("REFUSED", refusal.outcome.value, refusal.detail), facts
        except Exception as exc:  # noqa: BLE001 - подъём, который провод не несёт, - названная причина, а не провод без секции
            return ("UNAVAILABLE", f"{type(exc).__name__}: {exc}"[:200]), ()
    differs = _judge_differs(facts, before, at, tolerated=lift.opposition)
    if differs is not None:
        return ("UNAVAILABLE", f"OPPOSITION_FACTS_DIFFER: {differs}"), ()
    try:
        notes = surface_notes_row(certificate, near, lift)
    except Exception as exc:  # noqa: BLE001 - диагностика, которую провод не несёт, - названная причина: тик подъём не отвечает
        return ("UNAVAILABLE", f"SURFACE_NOTES: {type(exc).__name__}: {exc}"[:200]), ()
    return surface_lift_row(lift, notes), facts


def materialize_row(prepared) -> tuple:
    """`(admission, stations, grid, chords, station_law, surface, opposed)`: факты допуска (`admission_row`), таблица станций цепей с ценой
    промаха `(price, nested, table, spans, memory)` (PREPARED_DOMAIN_WIRE_MATERIALIZE_V1; `memory` - записи памяти канонизации, которые счёт
    таблицы оставил, `stations_memory_row`), ячейка источника и заметки закона масштаба (`grid_row`), привязка прямых цепей (`chord_row`), входы
    закона станций цепей (`station_law_row`), подъём на треугольники источника и факты судьи его противостояний (`surface_row`, масштаб таблицы
    станций, как его читает `_assemble`). Вложенных цен у таблицы нет (`nested` пуст)."""

    table, spans, spent, memory = _stations_entry(prepared)
    # отрезок без направления `((x0, y0), (x1, y1))` (`undirected_span`) - четвёркой `(x0, y0, x1, y1)`, как ключ ребра
    spans_row = tuple(
        (region, tuple(((*start, *end), chain) for (start, end), chain in by_span.items())) for region, by_span in spans.items()
    )
    surface, opposed = surface_row(prepared, table.scale)
    return (
        admission_row(prepared), (spent, (), _station_rows(table), spans_row, stations_memory_row(memory)), grid_row(prepared), chord_row(prepared),
        station_law_row(prepared), surface, opposed,
    )


def prepared_rows(prepared, *, recovery: bool = False) -> tuple:
    """`(identity, budget, regions, frame, plan, snapshot, recovery, materialize)`: строки провода живой подготовки, в форме `PreparedWire.rows`."""

    return (
        identity_row(prepared), budget_row(prepared.work_budget), tuple(region_row(item) for item in prepared.regions), frame_row(prepared),
        plan_row(prepared), snapshot_row(prepared.context.snapshot), tuple(prepared.partition_binding.recovery_inputs()) if recovery else None,
        materialize_row(prepared),
    )


def _supports(prepared):
    """Резидентные опоры карты (`SupportView.owner`): подготовленные продуктом либо подготовленные сейчас тем же вызовом, что продукт."""

    view = getattr(prepared.context, "native_support_view", None)
    if view is None:
        return None
    try:
        return view.owner(prepared.context)
    except Exception as exc:  # noqa: BLE001 - любой отказ подготовки опор - названная причина, провод не пишется
        raise WireRefused("PREPARED_WIRE_SUPPORTS_REFUSED", f"{type(exc).__name__}: {exc}"[:200]) from exc


def wire_of(prepared, *, recovery: bool = False) -> bytes:
    """Провод живой подготовки (`recovery`: с рецептом, для доказательства полноты), либо `WireRefused` с именем причины."""

    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    from .envelope_native_preparation import NativeProductionPreparationV1

    module = _module()
    if module is None:
        raise WireRefused("PREPARED_WIRE_NATIVE_UNAVAILABLE")
    outcome = getattr(getattr(prepared, "outcome", None), "value", "EXACT")
    if outcome != "EXACT":  # отказ PREPARE: подготовленного домена нет; воркер пишет провод отказа (`product_wire_of`), доказательству полноты нечего собирать
        raise WireRefused("PREPARED_WIRE_PREPARATION_REFUSED", str(outcome))
    if not isinstance(prepared, NativeProductionPreparationV1):
        raise WireRefused("PREPARED_WIRE_NOT_NATIVE", type(prepared).__name__)
    rows = prepared_rows(prepared, recovery=recovery)
    try:
        return module.prepared_wire_encode_v1(prepared.native_owner, _supports(prepared), Fraction, SqrtSumV1, rows)
    except (TypeError, ValueError, OverflowError, RuntimeError) as exc:
        text = str(exc)
        name = text.split(":", 1)[0] if text.startswith("PREPARED_WIRE_") else "PREPARED_WIRE_ENCODE_REFUSED"
        raise WireRefused(name, text[:200]) from exc


def preparation_refusal(prepared) -> tuple | None:
    """PREPARED_WIRE_REFUSAL_V1: `(исход, подробность)` отказа PREPARE ровно так, как их читает ответ домена (`admit_domain`:
    `preparation:<исход>` и `: <подробность>`, если она есть), либо `None` у подготовки `EXACT`."""

    outcome = getattr(getattr(prepared, "outcome", None), "value", "EXACT")
    if outcome == "EXACT":
        return None
    inner = getattr(prepared, "detail", "")
    return f"{outcome}", (f"{inner}" if inner else "")


def product_wire_of(prepared) -> tuple:
    """`(провод, исход)`, которые воркер отдаёт родителю: провод подготовки (`wire_of`, `WIRE_WRITTEN`) либо, у подготовки, которую отказал
    PREPARE, провод её отказа (`REFUSAL_WRITTEN`, PREPARED_WIRE_REFUSAL_V1: исход и подробность - всё, что читает ответ домена при любой ширине;
    тик отвечает им сам). Провода нет - `WireRefused` с именем причины."""

    refusal = preparation_refusal(prepared)
    if refusal is None:
        return wire_of(prepared), WIRE_WRITTEN
    module = _module()
    if module is None:
        raise WireRefused("PREPARED_WIRE_NATIVE_UNAVAILABLE")
    try:
        return module.prepared_wire_refusal_encode_v1(*refusal), REFUSAL_WRITTEN
    except (TypeError, ValueError) as exc:  # текст, который не кодируется UTF-8, либо отказ, который читатель отказал бы
        text = str(exc)
        name = text.split(":", 1)[0] if text.startswith("PREPARED_WIRE_") else "PREPARED_WIRE_ENCODE_REFUSED"
        raise WireRefused(name, text[:200]) from exc


def cold_preparation_fields(prepared) -> dict:
    """Поля ответа холодного домена, которые воркер снимает с подготовки: факты карт-полос, провод и исход провода (`WIRE_WRITTEN`,
    `REFUSAL_WRITTEN` либо имя причины, по которой провода нет). Зовётся вне `try` кадра ответа (`_reply_frame`): отсюда не выходит ничего,
    кроме прерываний процесса."""

    try:
        from .envelope_chart_band import band_facts_of

        facts = band_facts_of(prepared.context.snapshot)
    except Exception:  # noqa: BLE001 - без фактов родитель разворачивает пикл, когда факты нужны: ответ тот же
        facts = None
    wire, outcome = wire_and_outcome(prepared)
    request = getattr(getattr(prepared, "compilation", None), "decal_request", None)
    material = getattr(getattr(request, "material_policy_id", None), "value", None)
    return {"prepared_facts": facts, "prepared_wire": wire, "prepared_wire_outcome": outcome, "commit_material": material}


def wire_and_outcome(prepared) -> tuple:
    """`(провод | None, исход)` подготовки ОДНИМ писателем воркера и родителя (`product_wire_of`): исход - `WIRE_WRITTEN`, `REFUSAL_WRITTEN` либо имя
    причины, по которой провода нет (сбой писателя и паника Rust - тоже имена, не исключения); исход посчитан в `WIRE_OUTCOMES` процесса."""

    wire = None
    try:
        wire, outcome = product_wire_of(prepared)
    except WireRefused as refusal:
        outcome = refusal.name
    except (KeyboardInterrupt, SystemExit, GeneratorExit):
        raise
    except Exception as exc:  # noqa: BLE001 - провод - ускорение: его сбой - названная причина, а не сбой задачи
        outcome = f"PREPARED_WIRE_FAILED: {type(exc).__name__}"
    except BaseException:  # noqa: BLE001 - паника Rust (`PanicException` pyo3) - `BaseException`: кодер отказал, воркер жив
        outcome = "PREPARED_WIRE_ENCODE_REFUSED"
    _note(outcome)
    return wire, outcome


#: Счётчик нажатия на исход провода, который написал родитель подготовке, посчитанной у себя (PARENT_PREPARED_WIRE_V1): те же имена исходов.
WIRE_PARENT_COUNTER_PREFIX = "PRODUCTION_PARENT_"


def record_parent_wire_outcome(profile, outcome: str) -> None:
    """Исход провода подготовки родителя - счётчик профиля нажатия по имени исхода (`WIRE_PARENT_COUNTER_PREFIX` + имя до `:`); без профиля - ничего."""

    if profile is not None and outcome:
        profile.add_counter(WIRE_PARENT_COUNTER_PREFIX + outcome.split(":", 1)[0], 1)


def record_wire_outcomes(profile, replies) -> None:
    """Родитель: исходы провода ответов прогона пула (`prepared_wire_outcome`, у холодных ответов) - счётчики профиля нажатия по имени исхода
    (`WIRE_OUTCOME_COUNTER_PREFIX` + имя до `:`). Складываются по вызовам пула за нажатие, как POOL_COUNTERS_PER_PRESS_V1."""

    for reply in replies:
        outcome = getattr(reply, "prepared_wire_outcome", "")
        if outcome:
            profile.add_counter(WIRE_OUTCOME_COUNTER_PREFIX + outcome.split(":", 1)[0], 1)


# ---- the completeness proof: the preparation rebuilt from the wire only -------------------------------------------


def _number(value: Fraction):
    return int(value) if value.denominator == 1 else value


def _region(row):
    from cftuv_envelope.wavefront.bridge import BridgeOutcome
    from cftuv_envelope.wavefront.conveyor import DegradedMiterCornerV1, PreparedRegionV1
    from cftuv_envelope.wavefront.event_time import SupportLineV1
    from cftuv_envelope.wavefront.faces import CrowdedChainsV1, FaceOutcome, FacePartitionV1, FaceV1
    from cftuv_envelope.wavefront.skeleton import SkeletonOutcome

    region_id, bridge, skeleton, face, owners, walls, wall_count, ambiguous, corners, crowded, spec_ids, partition = row
    if partition is not None:
        outcome, faces, area, polygon_area, detail = partition
        partition = FacePartitionV1(
            outcome=FaceOutcome(outcome),
            faces=tuple(
                FaceV1(
                    owner=owner, source_start=start, source_end=end, points=points, doubled_area=face_area,
                    line=None if line is None else SupportLineV1(*(_number(item) for item in line)),
                )
                for owner, start, end, points, face_area, line in faces
            ),
            doubled_area=area, polygon_doubled_area=polygon_area, detail=detail,
        )
    return PreparedRegionV1(
        region_id=region_id, bridge=None, skeleton=None, partition=partition, bridge_outcome=BridgeOutcome(bridge),
        skeleton_outcome=None if skeleton is None else SkeletonOutcome(skeleton), face_outcome=None if face is None else FaceOutcome(face),
        owner_by_edge=owners, wall_spans=walls, wall_edge_count=wall_count, ambiguous_owner_spans=ambiguous,
        degraded_miter_corners=tuple(DegradedMiterCornerV1(*item) for item in corners),
        crowded_chains=None if crowded is None else CrowdedChainsV1(*crowded),
        _face_owners=None if spec_ids is None or partition is None else (partition, spec_ids),
    )


def _budget(row):
    from cftuv_envelope.exact_sqrt_sum import ExactWorkBudgetModeV1, ExactWorkBudgetV1

    if row is None:
        return None
    mode, cap, stage, domain_id, superlevel, spent = row
    budget = ExactWorkBudgetV1(mode=ExactWorkBudgetModeV1[mode], cap=cap, stage=stage, domain_id=domain_id, superlevel=superlevel)
    (budget.modular_squarings, budget.gcd_operations, budget.miller_rabin_rounds, budget.pollard_attempts,
     budget.radical_materializations, budget.exact_position_hydrations) = spent
    return budget


def _rebuilt(handle, rows, snapshot, request, options):
    from cftuv_envelope import backend
    from cftuv_envelope.domain_preparation import building
    from cftuv_envelope.reference.domain_topology_native import NativePatchDomain
    from cftuv_envelope.wavefront import conveyor
    from cftuv_envelope.reference.raw_coverage import normalize_requested_alpha

    from .envelope_native_preparation import NativeProductionPreparationV1, _identity

    _identity_row, budget, regions, _frame, _plan, _snapshot, _recovery, _materialize = rows
    owner, supports = handle.program()
    with building(direct_regions=True):
        inputs, refusal = conveyor._prepare_inputs(snapshot, request, None, conveyor._Clock())
    if inputs is None:
        raise WireRefused("PREPARED_WIRE_INPUTS_REFUSED", f"{refusal.outcome.value}: {refusal.detail}")
    compilation, context, domain, reading, lattice, _residual = inputs
    view = context.native_support_view
    if view is not None:
        view.geometry.support_bindings = {} if supports is None else {context._density_bounded(): supports}
    if isinstance(domain, NativePatchDomain):
        domain = NativePatchDomain(owner, domain.patch_domain_id, domain.native_region_id, domain._points)
    regions = tuple(_region(row) for row in regions)
    return NativeProductionPreparationV1(
        outcome=conveyor.ConveyorOutcome.EXACT, regions=regions, lattice=lattice, law_names=tuple(law.name for law in reading.laws),
        counters=(), timings=(), detail="", compilation=compilation, context=context, domain=domain,
        requested_alpha=normalize_requested_alpha(request.requested_alpha), work_budget=_budget(budget),
        contact_memo=conveyor.ContactCandidatesMemoV1(), materialize_memo=conveyor.MaterializeMemoV1(),
        native_owner=owner, partition_binding=backend.bind_domain_partitions(owner, regions, snapshot, request),
        _identity_at_build=_identity(options), _options=options,
    )


def rebuild_at_edge(wire: bytes):
    """B доказательства полноты: подготовка, собранная ТОЛЬКО из провода с рецептом (`wire_of(..., recovery=True)`).

    Вход (план, контекст, домен) выводится из записанного рецепта без скелета (`_prepare_inputs`); регионы и их разбиения - из `REGIONS`; владелец
    топологии и резидентные опоры - повтор `COVERAGE_PROGRAM` в Rust (живые ручки входа заменяются ими); бюджет - записанный `PREPARE`.
    """

    from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1
    from cftuv_envelope.exact_sqrt_sum import SqrtSumV1

    from .envelope_kernel_backend import prepared_under_backend

    module = _module()
    if module is None:
        raise WireRefused("PREPARED_WIRE_NATIVE_UNAVAILABLE")
    handle = module.prepared_wire_decode_v1(wire)
    rows = handle.rows(Fraction, SqrtSumV1)
    if rows[6] is None:
        raise WireRefused("PREPARED_WIRE_RECOVERY_MISSING")
    snapshot, request = AnalysisSnapshotCodecV1.loads(rows[6][0]), DecalRequestCodecV1.loads(rows[6][1])
    options = tuple(item or None for item in rows[0][5])
    prepared, _record = prepared_under_backend(
        lambda: _rebuilt(handle, rows, snapshot, request, options), *options[:3], density_backend=options[3],
    )
    return prepared


__all__ = (
    "REFUSAL_WRITTEN",
    "WIRE_OUTCOMES",
    "WIRE_OUTCOME_COUNTER_PREFIX",
    "WIRE_SCHEMA",
    "WIRE_WRITTEN",
    "WireRefused",
    "admission_row",
    "cold_preparation_fields",
    "materialize_row",
    "preparation_refusal",
    "prepared_rows",
    "product_wire_of",
    "rebuild_at_edge",
    "record_wire_outcomes",
    "wire_of",
)
