"""PREPARED_DOMAIN_WIRE_V1: one prepared domain as the versioned wire `PreparedDomainV1` (`native/cftuv-prepared`).

ЗАЧЕМ. Родитель держал подготовку холодного домена пиклом-рецептом: разворот пикла - это ПОВТОР подготовки (`restore_preparation`, ~12 мс на
домен, 31.7 с отладочного нажатия на `cover.008`), и сделать его без GIL нельзя. Провод - те же данные значениями: воркер пишет его после
PREPARE рядом с пиклом (`cold_preparation_fields`), родитель хранит байты (`LazyPreparationV1.wire`), Rust читает их без Python
(`prepared_wire_decode_v1`, `prepared_wire_decode_all_v1`). Это вход тика домена на потоках Rust (THREAD-1); вычисление тика - не здесь.

ЧТО НА ПРОВОДЕ. Строки читаются здесь с живой подготовки (`prepared_rows`), программа покрытия - факты, из которых собраны её резидентные ручки
(их держит расширение). Скелета, отчёта моста, памяти плана и Python-кэшей на проводе нет: продукт их не читает либо они - кэши чистых функций.

ИМЕНОВАННЫЕ ИСХОДЫ. Подготовка, которую провод не несёт, - названная причина (`PREPARED_WIRE_*`), а не сбой задачи: пикл остаётся
запасным путём. Причина едет в ответе воркера (`DomainTaskResultV1.prepared_wire_outcome`), и родитель считает исходы нажатия по имени
(`record_wire_outcomes`: счётчики `PRODUCTION_POOL_PREPARED_WIRE_*`); `WIRE_OUTCOMES` - тот же счёт внутри процесса воркера. Паника кодера
(`PanicException` pyo3 - `BaseException`) - тоже названная причина (`PREPARED_WIRE_ENCODE_REFUSED`), а не смерть воркера. Порченый провод -
названный отказ расширения (`PREPARED_WIRE_*`), а не частичное значение.

ДОКАЗАТЕЛЬСТВО ПОЛНОТЫ (`rebuild_at_edge`): подготовка собирается второй раз только из провода - вход (план, контекст, домен) из записанного
рецепта (`RECOVERY`), регионы и разбиения из `REGIONS`, владелец и опоры повтором `COVERAGE_PROGRAM` в Rust, - и продукт обеих сверяется
семантическим компаратором (`tools/native_prepared_wire_corpus.py`, `tests/test_native_prepared_wire.py`).
"""

from __future__ import annotations

from dataclasses import fields as dataclass_fields
from decimal import Decimal
from enum import Enum
from fractions import Fraction

WIRE_SCHEMA = 1

#: Исход воркера, написавшего провод.
WIRE_WRITTEN = "PREPARED_WIRE_WRITTEN"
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
    surface = snapshot.surface_ir

    def position(vertex):
        point = vertex.position
        return (point.x, point.y, point.z) if all(hasattr(point, name) for name in "xyz") else None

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


def prepared_rows(prepared, *, recovery: bool = False) -> tuple:
    """`(identity, budget, regions, frame, plan, snapshot, recovery)`: строки провода живой подготовки, в форме `PreparedWire.rows`."""

    return (
        identity_row(prepared), budget_row(prepared.work_budget), tuple(region_row(item) for item in prepared.regions), frame_row(prepared),
        plan_row(prepared), snapshot_row(prepared.context.snapshot), tuple(prepared.partition_binding.recovery_inputs()) if recovery else None,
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
    if outcome != "EXACT":  # отказ PREPARE (продукт - `COVERAGE_IS_NOT_EXACT` при любой ширине): проводу нести нечего, исход едет пиклом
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


def cold_preparation_fields(prepared) -> dict:
    """Поля ответа холодного домена, которые воркер снимает с подготовки: факты карт-полос, провод и исход провода (`WIRE_WRITTEN` либо имя
    причины, по которой провода нет). Зовётся вне `try` кадра ответа (`_reply_frame`): отсюда не выходит ничего, кроме прерываний процесса."""

    try:
        from .envelope_chart_band import band_facts_of

        facts = band_facts_of(prepared.context.snapshot)
    except Exception:  # noqa: BLE001 - без фактов родитель разворачивает пикл, когда факты нужны: ответ тот же
        facts = None
    wire = None
    try:
        wire, outcome = wire_of(prepared), WIRE_WRITTEN
    except WireRefused as refusal:
        outcome = refusal.name
    except (KeyboardInterrupt, SystemExit, GeneratorExit):
        raise
    except Exception as exc:  # noqa: BLE001 - провод - ускорение: его сбой - названная причина, а не сбой задачи
        outcome = f"PREPARED_WIRE_FAILED: {type(exc).__name__}"
    except BaseException:  # noqa: BLE001 - паника Rust (`PanicException` pyo3) - `BaseException`: кодер отказал, воркер жив
        outcome = "PREPARED_WIRE_ENCODE_REFUSED"
    _note(outcome)
    return {"prepared_facts": facts, "prepared_wire": wire, "prepared_wire_outcome": outcome}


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

    _identity_row, budget, regions, _frame, _plan, _snapshot, _recovery = rows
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
    "WIRE_OUTCOMES",
    "WIRE_OUTCOME_COUNTER_PREFIX",
    "WIRE_SCHEMA",
    "WIRE_WRITTEN",
    "WireRefused",
    "cold_preparation_fields",
    "prepared_rows",
    "rebuild_at_edge",
    "record_wire_outcomes",
    "wire_of",
)
