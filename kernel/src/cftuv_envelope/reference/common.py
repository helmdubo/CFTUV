"""Shared exact geometry extraction for EC2 Envelope variants."""

from __future__ import annotations

from dataclasses import dataclass, field
from hashlib import sha256

from .._lazy_sympy import sp

from ..contracts.analysis import (
    AnalysisSnapshotV1,
    CertifiedPlanarSupportDirectionV1,
    ChainUseOrientation,
    ChainUseV1,
    OrientedOwnerSectorV1,
    PlanarPatchFrameV1,
)
from ..contracts.metric import (
    CertifiedAffineSupportDirectionV2,
    RationalAffinePlanarMetricV2,
)
from ..contracts.request import AngularProfileSelectionPolicyId
from .._canonical_angle import (
    canonical_angle_restoration_error,
    canonical_reflex_excess_restoration,
)
from .._annulus_cut import chart_cycle, chart_side_ends
from .._chain_station import chain_station_plans
from .._chain_station import plan_errors as chain_station_plan_errors
from ..ids import ChainUseId, PhysicalEdgeId, SourceVertexId
from ..robust.grid import reset_snap_counts, set_active_grid
from .contracts import ReferenceEnvelopeCompilationV1, ReferenceOutcome
from .corner_treatment import corner_treatment_errors
from .planar_types import (
    BoundedSupportSegment,
    ConstructionCertificate,
    ConstructionKind,
    ExactPlanarPoint,
    ExactPlanarVector,
    PlanarLoop,
    PlanarRegion,
    exact_normalize,
    exact_sign,
    point_add,
    point_sub,
    polygon_signed_area,
    vector_scale,
)
from .metric import ExactPlanarMetric, _DensityExactMemo
from .provenance import (
    ReferenceProvenanceV1,
    make_reference_provenance,
    merge_provenance,
)


class ReferenceGeometryError(ValueError):
    def __init__(self, outcome: ReferenceOutcome, message: str):
        super().__init__(message)
        self.outcome = outcome


def stable_id(kind: str, *parts: object) -> str:
    payload = "\x1f".join((kind, *(str(part) for part in parts))).encode("utf-8")
    return f"{kind}:{sha256(payload).hexdigest()[:24]}"


def settled_result(memo, name: str, subjects: tuple, compute):
    """Результат чистой функции от неизменяемых `subjects` внутри транзакции: повтор берётся из памяти.

    Ключ - `id` входов; запись держит сами входы, поэтому адрес освободиться и достаться другому объекту не может, а
    подменённый вход (`replace(...)` с другим значением) - другой объект и считается заново. Отказ (исключение) в
    память не пишется. Без памяти (`memo is None`) - прежнее прямое вычисление.
    """

    if memo is None:
        return compute()
    key = (name, *map(id, subjects))
    entry = memo.settled.get(key)
    if entry is not None and all(kept is subject for kept, subject in zip(entry[0], subjects)):
        return entry[1]
    result = compute()
    memo.settled[key] = (subjects, result)
    return result


def station_plans_of(snapshot, patch_domain_id, memo):
    """Планы станций домена (`chain_station_plans`): один раз на снапшот и домен транзакции, а не на каждую проверку."""

    from ..backend import chain_station_compute

    return settled_result(memo, "station-plans", (snapshot, patch_domain_id), lambda: chain_station_compute(snapshot, patch_domain_id, chain_station_plans))


def _verify_plan_inputs(compilation, memo) -> None:
    """Записи плана честны перед сырым снапшотом: углы, затем станции цепей; первое расхождение - названный отказ.

    Обе проверки - чистые функции неизменяемых входов, а одна транзакция строит контекст не раз (геометрия вычисления и
    геометрия источника, затем область): повтор берётся из памяти транзакции, ответ и отказ те же.
    """

    snapshot = compilation.analysis_snapshot
    verify_canonical_angle_restorations(compilation)
    treatment_errors = settled_result(
        memo,
        "corner-treatment-errors",
        (snapshot, compilation.profile_selection_certificates, compilation.corner_treatments),
        lambda: corner_treatment_errors(compilation),
    )
    if treatment_errors:
        raise ReferenceGeometryError(ReferenceOutcome.CORNER_TREATMENT_INVALID, treatment_errors[0])
    domain_id = compilation.plan_key.patch_domain_id
    station_errors = settled_result(
        memo,
        "station-plan-errors",
        (snapshot, domain_id, compilation.chain_station_plans),
        lambda: chain_station_plan_errors(
            snapshot,
            domain_id,
            compilation.chain_station_plans,
            recompute=lambda: station_plans_of(snapshot, domain_id, memo),
        ),
    )
    if station_errors:
        raise ReferenceGeometryError(ReferenceOutcome.CHAIN_STATION_PLAN_INVALID, station_errors[0])


def verify_canonical_angle_restorations(
    compilation: ReferenceEnvelopeCompilationV1,
) -> None:
    """Записи восстановления обязаны следовать из сырых углов снапшота.

    Проверяются ОБЕ стороны, и это важно: запись, которой нет там, где закон
    её требует, — такая же подделка, как запись там, где закон её запрещает.
    Односторонняя проверка позволяла бы снять восстановление у одного угла
    стены и получить обратно расщеплённый счёт, ничего при этом не нарушив.
    """

    restorations = compilation.canonical_angle_restorations
    recorded = {}
    for record in restorations:
        if record.selection_certificate_id in recorded:
            raise ReferenceGeometryError(
                ReferenceOutcome.REFERENCE_CANONICAL_ANGLE_RESTORATION_INVALID,
                "two canonical angle restorations for one selection certificate",
            )
        recorded[record.selection_certificate_id] = record
    angles = {
        item.certificate_id: item
        for item in compilation.analysis_snapshot.reflex_angle_certificates
    }
    for selection in sorted(
        compilation.profile_selection_certificates,
        key=lambda item: item.certificate_id.value,
    ):
        angle = angles.get(selection.reflex_angle_certificate_id)
        payload = getattr(angle, "measure_payload", None)
        interval = getattr(payload, "reflex_excess_over_pi", None)
        record = recorded.pop(selection.certificate_id, None)
        if interval is None:
            if record is not None:
                raise ReferenceGeometryError(
                    ReferenceOutcome.REFERENCE_CANONICAL_ANGLE_RESTORATION_INVALID,
                    "canonical angle restoration cites an angle without a "
                    f"certified measure: {selection.certificate_id}",
                )
            continue
        expected = canonical_reflex_excess_restoration(interval)
        if (expected is None) != (record is None):
            raise ReferenceGeometryError(
                ReferenceOutcome.REFERENCE_CANONICAL_ANGLE_RESTORATION_INVALID,
                "canonical angle restoration record contradicts the law for "
                f"{selection.certificate_id}: "
                + ("recorded but not restorable" if expected is None else "restorable but not recorded"),
            )
        if record is None:
            continue
        error = canonical_angle_restoration_error(record, interval)
        if error is not None:
            raise ReferenceGeometryError(
                ReferenceOutcome.REFERENCE_CANONICAL_ANGLE_RESTORATION_INVALID,
                f"{error}: {selection.certificate_id}",
            )
        if (
            record.corner_relation_id != selection.corner_relation_id
            or record.reflex_angle_certificate_id
            != selection.reflex_angle_certificate_id
        ):
            raise ReferenceGeometryError(
                ReferenceOutcome.REFERENCE_CANONICAL_ANGLE_RESTORATION_INVALID,
                "canonical angle restoration differs from its selection "
                f"certificate: {selection.certificate_id}",
            )
    if recorded:
        raise ReferenceGeometryError(
            ReferenceOutcome.REFERENCE_CANONICAL_ANGLE_RESTORATION_INVALID,
            "canonical angle restoration has no selection certificate: "
            + ", ".join(sorted(item.value for item in recorded)),
        )


@dataclass(frozen=True, slots=True)
class SourceSupportSegment:
    chain_use_id: ChainUseId
    physical_edge_id: PhysicalEdgeId
    source_vertex_start_id: SourceVertexId
    source_vertex_end_id: SourceVertexId
    start: ExactPlanarPoint
    end: ExactPlanarPoint
    tangent: ExactPlanarVector
    owner_normal: ExactPlanarVector
    support_id: str
    front_component_id: str
    provenance: ReferenceProvenanceV1
    #: Имена КАРТЫ концов сегмента (у разреза кольца у вершины две копии): ими называются вершины в сертификатах
    #: построения; `source_vertex_*_id` остаются именами источника, как их читают контракты (чтения фронта, углы).
    chart_start_id: SourceVertexId | None = None
    chart_end_id: SourceVertexId | None = None

    @property
    def start_certificate_id(self) -> SourceVertexId:
        return self.source_vertex_start_id if self.chart_start_id is None else self.chart_start_id

    @property
    def end_certificate_id(self) -> SourceVertexId:
        return self.source_vertex_end_id if self.chart_end_id is None else self.chart_end_id


@dataclass(frozen=True, slots=True)
class GeometryContext:
    compilation: ReferenceEnvelopeCompilationV1
    snapshot: AnalysisSnapshotV1
    frame: PlanarPatchFrameV1 | RationalAffinePlanarMetricV2
    metric: ExactPlanarMetric
    points_by_id: dict[SourceVertexId, ExactPlanarPoint]
    uses_by_id: dict
    chains_by_id: dict
    source_edges_by_id: dict
    source_faces_by_id: dict
    provenance_by_spec_id: dict[str, ReferenceProvenanceV1]
    angular_ideal_cache: dict[object, tuple]
    # Спеки, чей веер построен КАНОНИЧЕСКИМ подшагом. Наблюдение, а не решение:
    # закон живёт в `angular._canonical_subturn_fan_or_source`, здесь только
    # запоминается его исход, чтобы власть можно было записать один раз и не
    # пересчитывать сырой веер второй раз.
    canonical_subturn_fan: dict[str, bool]
    angular_support_cache: dict[object, tuple]
    support_segment_cache: dict[tuple[ChainUseId, str], tuple]
    support_geometry_key: tuple
    # Требовать ли записанную власть канонического веера там, где закон её
    # применил. Ложно ровно в одном месте — внутри самой транзакции вывода
    # направлений, где власть ещё НЕ записана, потому что её как раз выводят.
    # Тот же приём и та же причина, что у `require_certified_bound_supports`.
    require_canonical_fan_authority: bool = True
    # Память закона шума привязки на каноническом угле (канон, граница смещений,
    # канонический веер): входы контекста не меняются, пересчёт был бы повтором.
    evaluation_noise_cache: dict = field(default_factory=dict)
    # Углы разреза кольца (`BandCutV1.right_corners`) как множество пар: читается один раз.
    chart_name_cache: dict = field(default_factory=dict)
    # Индекс «цепочка -> первая её полоса» (`angular._incident_normal`): строится по `compilation` один раз.
    # Запись несёт сам `compilation` и читается только при тождестве объекта, поэтому копия контекста с
    # подменённой записью (`replace(context, compilation=...)`) чужого индекса не получает.
    strip_index_cache: dict = field(default_factory=dict)
    native_support_view: object | None = field(default=None, repr=False, compare=False)

    @classmethod
    def build(
        cls,
        compilation: ReferenceEnvelopeCompilationV1,
        frame: PlanarPatchFrameV1 | RationalAffinePlanarMetricV2,
        *,
        require_evaluation_binding: bool = True,
        require_certified_bound_supports: bool = True,
        require_canonical_fan_authority: bool = True,
        density_exact_memo: _DensityExactMemo | None = None,
    ) -> GeometryContext:
        snapshot = compilation.analysis_snapshot
        _verify_plan_inputs(compilation, density_exact_memo)
        from .evaluation_geometry import (
            EvaluationGeometryBindingInvalid,
            verify_evaluation_geometry_binding,
        )
        from ..domain_preparation import geometry_for

        binding = compilation.evaluation_geometry_binding
        if binding is not None or require_evaluation_binding:
            try:
                verify_evaluation_geometry_binding(
                    binding,
                    compilation,
                    frame,
                    require_certified_bound_supports=(
                        require_certified_bound_supports
                    ),
                )
            except EvaluationGeometryBindingInvalid as exc:
                raise ReferenceGeometryError(
                    ReferenceOutcome.REFERENCE_EVALUATION_GEOMETRY_BINDING_INVALID,
                    str(exc),
                ) from exc
        if binding is not None:
            coordinate_records = binding.source_vertex_coordinates
        elif isinstance(frame, PlanarPatchFrameV1):
            coordinate_records = frame.source_vertex_coordinates
        else:
            coordinate_records = frame.exact_source_vertex_coordinates
        geometry = geometry_for(compilation, frame)
        saved_points = None if geometry is None else (geometry.source_points if binding is None else geometry.points)
        if saved_points is not None:
            points = saved_points.copy()
        else:
            points = {}
            for item in coordinate_records:
                coordinate = item.domain_coordinate
                if isinstance(frame, PlanarPatchFrameV1):
                    x, y = coordinate.x, coordinate.y
                else:
                    x = sp.Rational(coordinate.x.numerator, coordinate.x.denominator)
                    y = sp.Rational(coordinate.y.numerator, coordinate.y.denominator)
                points[item.source_vertex_id] = ExactPlanarPoint.from_values(x, y)
            if geometry is not None:
                saved_points = points.copy()
                if binding is None:
                    geometry.source_points = saved_points
                else:
                    geometry.points = saved_points
        metric = ExactPlanarMetric.from_descriptor(
            frame,
            density_exact_memo=density_exact_memo,
        )
        # Граница домена. Слияние осмысленно только внутри одного домена,
        # поэтому наблюдение обнуляется здесь, а решётка объявляется здесь же:
        # метрика — её единственный источник, всё остальное её только читает.
        reset_snap_counts()
        set_active_grid(metric.chart_grid)
        from .support_directions_native import SupportView

        context = cls(
            compilation=compilation,
            snapshot=snapshot,
            frame=frame,
            metric=metric,
            native_support_view=SupportView(geometry, compilation, metric, saved_points) if geometry is not None else None,
            points_by_id=points,
            uses_by_id={item.chain_use_id: item for item in snapshot.chain_uses},
            chains_by_id={item.physical_chain_id: item for item in snapshot.physical_chains},
            source_edges_by_id={item.edge_id: item for item in snapshot.surface_ir.source_edges},
            source_faces_by_id={item.face_id: item for item in snapshot.surface_ir.source_faces},
            provenance_by_spec_id={
                item.envelope_spec_id: item.provenance
                for item in compilation.source_provenance
            },
            angular_ideal_cache={},
            canonical_subturn_fan={},
            angular_support_cache={},
            support_segment_cache=(
                {}
                if density_exact_memo is None
                else density_exact_memo.support_segments
            ),
            require_canonical_fan_authority=require_canonical_fan_authority,
            support_geometry_key=tuple(
                sorted(
                    (
                        vertex_id.value,
                        point.x.expression,
                        point.y.expression,
                    )
                    for vertex_id, point in points.items()
                )
            ),
        )
        if binding is not None and require_certified_bound_supports:
            from .angular import verify_evaluation_direction_binding_reasons

            verify_evaluation_direction_binding_reasons(context)
        return context

    def _ring_cut(self):
        """Разрез кольца карты-полосы (`BandCutV1`) либо `None`: у всех прочих карт вершины карты - вершины источника."""

        return getattr(self.frame.planarity_certificate, "cut", None)

    def chart_cycle_of(self, face) -> tuple:
        """Цикл вершин грани в именах карты: у кольца с разрезом вершина пути на правой стороне - правая копия."""

        cut = self._ring_cut()
        if cut is None:
            return face.vertex_cycle
        corners = self.chart_name_cache.get("corners")
        if corners is None:
            corners = self.chart_name_cache["corners"] = frozenset(
                (item.triangle_id, item.vertex_id) for item in cut.right_corners
            )
        return chart_cycle(face.vertex_cycle, face.triangle_ids, corners)

    def chart_ends_of(self, start: SourceVertexId, end: SourceVertexId) -> tuple:
        """Имена карты концов ребра границы `start -> end`: у разреза кольца у вершины две копии, и ребро знает свою."""

        if self._ring_cut() is None:
            return start, end
        return chart_side_ends(self.frame.planarity_certificate.strip_boundary, start, end)

    def _chart_segment_points(self, start_id: SourceVertexId, end_id: SourceVertexId) -> tuple:
        """`(имя карты начала, имя карты конца, точка начала, точка конца)` ребра цепи на карте метрики."""

        chart_start, chart_end = self.chart_ends_of(start_id, end_id)
        if chart_start not in self.points_by_id or chart_end not in self.points_by_id:
            raise ReferenceGeometryError(
                ReferenceOutcome.REFERENCE_PLANAR_FRAME_REQUIRED,
                f"planar metric lacks chain coordinate {start_id}->{end_id}",
            )
        return chart_start, chart_end, self.points_by_id[chart_start], self.points_by_id[chart_end]

    def directed_chain_vertices(self, chain_use: ChainUseV1) -> tuple[SourceVertexId, ...]:
        chain = self.chains_by_id[chain_use.physical_chain_id]
        vertices = chain.ordered_source_vertex_ids
        if chain_use.orientation is ChainUseOrientation.B_START_TO_END:
            vertices = tuple(reversed(vertices))
        return vertices

    def _density_bounded(self) -> bool:
        return (
            self.compilation.decal_request.angular_profile_selection_policy_id
            is AngularProfileSelectionPolicyId.HUBER_EMANATED_COUNT_DENSITY_A_V1
        )

    def _sign(self, expression) -> int:
        if not self._density_bounded():
            return exact_sign(expression)
        from .angular import _density_exact_sign

        return _density_exact_sign(expression, self.metric)

    def _dot_g(self, left, right):
        if not self._density_bounded():
            return self.metric.dot_g(left, right)
        from .angular import _density_dot_expression

        return _density_dot_expression(self.metric, left, right)

    def _oriented_cross(self, left, right):
        if not self._density_bounded():
            return self.metric.oriented_cross(left, right)
        lx, ly = self.metric.density_expressions(left)
        rx, ry = self.metric.density_expressions(right)
        return self.metric.owner_orientation_sign * (lx * ry - ly * rx)

    def _unit_g(self, vector):
        if not self._density_bounded():
            return self.metric.unit_g(vector)
        from .angular import (
            _density_dot_expression,
            _density_unit_from_squared,
        )

        return _density_unit_from_squared(
            vector,
            _density_dot_expression(self.metric, vector, vector),
            self.metric,
        )

    def _owner_normal_g(self, tangent, *, owner_left, normalize=True):
        if not self._density_bounded():
            return self.metric.owner_normal_g(
                tangent,
                owner_left=owner_left,
                normalize=normalize,
            )
        from .angular import (
            _density_dot_expression,
            _density_runtime_vector,
            _density_unit_from_squared,
        )

        tx, ty = self.metric.density_expressions(tangent)
        gram = self.metric.gram
        covector_x = gram[0][0] * tx + gram[0][1] * ty
        covector_y = gram[1][0] * tx + gram[1][1] * ty
        side = self.metric.owner_orientation_sign * (1 if owner_left else -1)
        normal = _density_runtime_vector(
            -side * covector_y,
            side * covector_x,
        )
        if not normalize:
            return normal
        return _density_unit_from_squared(
            normal,
            _density_dot_expression(self.metric, normal, normal),
            self.metric,
        )

    def _edge_for_pair(
        self, chain, start: SourceVertexId, end: SourceVertexId
    ) -> PhysicalEdgeId:
        allowed = set(chain.ordered_physical_edge_ids)
        matches = [
            edge.edge_id
            for edge in self.snapshot.surface_ir.source_edges
            if edge.edge_id in allowed
            and {edge.vertex_a_id, edge.vertex_b_id} == {start, end}
        ]
        if len(matches) != 1:
            raise ReferenceGeometryError(
                ReferenceOutcome.PHYSICAL_EDGE_PROVENANCE_INCOMPLETE,
                f"physical chain edge provenance is not total for {start}->{end}",
            )
        return matches[0]

    def _analysis_direction(
        self, chain_use_id: ChainUseId, source_vertex_id: SourceVertexId | None = None
    ) -> ExactPlanarVector | None:
        candidates = []
        for sector in self.snapshot.angular_owner_sectors:
            for reference in (sector.incoming_support_ref, sector.outgoing_support_ref):
                if reference.chain_use_id != chain_use_id:
                    continue
                payload = reference.direction_payload
                if isinstance(payload, CertifiedPlanarSupportDirectionV1):
                    candidates.append(
                        ExactPlanarVector.from_values(
                            payload.direction_in_domain.x,
                            payload.direction_in_domain.y,
                        )
                    )
                elif isinstance(payload, CertifiedAffineSupportDirectionV2):
                    if (
                        not isinstance(
                            self.frame, RationalAffinePlanarMetricV2
                        )
                        or payload.reference_metric_id
                        != self.frame.reference_metric_id
                    ):
                        raise ReferenceGeometryError(
                            ReferenceOutcome.PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED,
                            "affine support direction references another metric",
                        )
                    candidates.append(
                        ExactPlanarVector.from_values(
                            sp.Rational(
                                payload.direction_in_domain.x.numerator,
                                payload.direction_in_domain.x.denominator,
                            ),
                            sp.Rational(
                                payload.direction_in_domain.y.numerator,
                                payload.direction_in_domain.y.denominator,
                            ),
                        )
                    )
        if not candidates:
            return None
        first = self._unit_g(candidates[0])
        for candidate in candidates[1:]:
            normalized = self._unit_g(candidate)
            if (
                self._sign(self._oriented_cross(first, normalized)) != 0
                or self._sign(self._dot_g(first, normalized)) <= 0
            ):
                raise ReferenceGeometryError(
                    ReferenceOutcome.PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED,
                    f"conflicting certified support directions for {chain_use_id}",
                )
        return first

    def _face_side_normal(
        self,
        chain_use: ChainUseV1,
        edge_id: PhysicalEdgeId,
        start: ExactPlanarPoint,
        end: ExactPlanarPoint,
        tangent: ExactPlanarVector,
    ) -> ExactPlanarVector | None:
        owner_patch = chain_use.owner_patch_id
        adjacent_faces = [
            face
            for face in self.snapshot.surface_ir.source_faces
            if face.patch_id == owner_patch and edge_id in face.edge_cycle
        ]
        cycle_normals = []
        for face in adjacent_faces:
            edge_ordinal = face.edge_cycle.index(edge_id)
            names = self.chart_cycle_of(face)
            cycle_start = self.points_by_id[names[edge_ordinal]]
            cycle_end = self.points_by_id[names[(edge_ordinal + 1) % len(names)]]
            cycle_points = tuple(self.points_by_id[item] for item in names)
            cycle_area_sign = self._sign(
                self._polygon_signed_area(cycle_points)
            )
            same_direction = (
                self._sign(
                    self._dot_g(
                        tangent, self._point_sub(cycle_end, cycle_start)
                    )
                )
                > 0
            )
            coordinate_interior_is_left = (
                cycle_area_sign > 0
            ) == same_direction
            interior_is_left = coordinate_interior_is_left == (
                self.metric.owner_orientation_sign > 0
            )
            cycle_normals.append(
                self._owner_normal_g(
                    tangent,
                    owner_left=interior_is_left,
                    normalize=False,
                )
            )
        if len(cycle_normals) == 1:
            return cycle_normals[0]
        if cycle_normals:
            first = cycle_normals[0]
            if all(
                self._sign(self._oriented_cross(first, item)) == 0
                and self._sign(self._dot_g(first, item)) > 0
                for item in cycle_normals[1:]
            ):
                return first
        if chain_use.orientation in (
            ChainUseOrientation.A_START_TO_END,
            ChainUseOrientation.B_START_TO_END,
        ):
            # B reverses the directed physical path above; owner interior remains
            # the left side of the semantic direction for both patch-side uses.
            return self._owner_normal_g(
                tangent,
                owner_left=True,
                normalize=False,
            )
        return None

    def _polygon_signed_area(self, points) -> sp.Expr:
        """Площадь Density читает через memo текущей geometry-транзакции."""

        if not self._density_bounded():
            return polygon_signed_area(points)
        vertices = tuple(points)
        if len(vertices) < 3:
            return sp.Integer(0)
        twice_area = sp.Integer(0)
        for start, end in zip(vertices, vertices[1:] + vertices[:1]):
            sx, sy = self.metric.density_expressions(start)
            ex, ey = self.metric.density_expressions(end)
            twice_area += sx * ey - sy * ex
        return exact_normalize(twice_area / 2)

    def _point_sub(
        self,
        left: ExactPlanarPoint,
        right: ExactPlanarPoint,
    ) -> ExactPlanarVector:
        """Разность Density-точек не пересекает process-global parser."""

        if not self._density_bounded():
            return point_sub(left, right)
        lx, ly = self.metric.density_expressions(left)
        rx, ry = self.metric.density_expressions(right)
        return ExactPlanarVector.from_values(lx - rx, ly - ry)

    def _validate_segment_corners(
        self,
        segments: list[SourceSupportSegment],
        *,
        chain_is_closed: bool,
        chain_use_id: ChainUseId,
    ) -> None:
        """Проверить нелинейные стыки сегментов против объявленных углов."""

        adjacent = tuple(zip(segments, segments[1:]))
        if chain_is_closed and len(segments) > 1:
            adjacent += ((segments[-1], segments[0]),)
        sectors_by_id = {
            item.owner_sector_id: item
            for item in self.snapshot.angular_owner_sectors
        }
        declared_corner_vertices = {
            relation.source_vertex_id
            for relation in self.snapshot.corner_relations
            if relation.owner_sector_id in sectors_by_id
            and chain_use_id
            in sectors_by_id[
                relation.owner_sector_id
            ].ordered_incident_chain_use_ids
        }
        for incoming, outgoing in adjacent:
            if self._sign(
                self._oriented_cross(
                    incoming.tangent, outgoing.tangent
                )
            ) == 0:
                continue
            if incoming.source_vertex_end_id not in declared_corner_vertices:
                raise ReferenceGeometryError(
                    ReferenceOutcome.PLANAR_CHAIN_SUPPORT_NOT_LINEAR,
                    "non-linear ChainUse requires an explicit segment-corner "
                    f"support relation at {incoming.source_vertex_end_id}",
                )

    def support_segments_for_use(
        self, chain_use_id: ChainUseId, spec_id: str
    ) -> tuple[SourceSupportSegment, ...]:
        chain_use = self.uses_by_id[chain_use_id]
        chain = self.chains_by_id[chain_use.physical_chain_id]
        if not chain.is_closed and len(chain.ordered_source_vertex_ids) < 2:
            raise ReferenceGeometryError(
                ReferenceOutcome.PLANAR_CHAIN_SUPPORT_NOT_LINEAR,
                f"ChainUse {chain_use_id} has no bounded support segments",
            )
        component_ids = sorted(
            (
                item.front_component_id.value
                for item in self.compilation.front_components
                if item.chain_use_id == chain_use_id
            )
        )
        if len(component_ids) != 1:
            raise ReferenceGeometryError(
                ReferenceOutcome.PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED,
                f"v1 geometry requires one owner-interior component for {chain_use_id}",
            )
        base_provenance = self.provenance_by_spec_id[spec_id]
        view = self.native_support_view
        if view is not None and view.matches(self, chain_use_id, chain_use, chain):
            return view.segments(self, chain_use_id, component_ids[0], base_provenance)
        cache_key = (
            self.support_geometry_key,
            chain_use_id,
            spec_id,
            base_provenance,
            tuple(component_ids),
        )
        cache = self.support_segment_cache if view is None else {}
        cached = cache.get(cache_key)
        if cached is not None:
            return cached
        sealed = self._source_support_segments(chain_use_id, chain_use, chain, component_ids[0], base_provenance)
        cache[cache_key] = sealed
        return sealed

    def _source_support_segments(self, chain_use_id, chain_use, chain, component_id, base_provenance):
        vertices = self.directed_chain_vertices(chain_use)
        pairs = tuple(zip(vertices, vertices[1:]))
        if chain.is_closed:
            pairs += ((vertices[-1], vertices[0]),)
        # Chart-lattice binding двигает концы физического ребра и тем самым
        # объявляет НОВУЮ evaluation-прямую. Analysis direction остаётся
        # сертификатом исходной геометрии и после такого сдвига уже не обязана
        # быть точно касательной/нормалью новой прямой. Сторону owner'а берём
        # из того же face-cycle, но нормаль выводим из bound edge один раз для
        # обоих consumers.
        analysis_direction = (
            None
            if self.compilation.evaluation_geometry_binding is not None
            else self._analysis_direction(chain_use_id)
        )
        result = []
        for ordinal, (start_id, end_id) in enumerate(pairs):
            chart_start, chart_end, start, end = self._chart_segment_points(start_id, end_id)
            edge_id = self._edge_for_pair(chain, start_id, end_id)
            tangent = self._unit_g(self._point_sub(end, start))
            face_normal = self._face_side_normal(chain_use, edge_id, start, end, tangent)
            normal = None
            if analysis_direction is not None:
                if self._sign(
                    self._dot_g(analysis_direction, tangent)
                ) == 0:
                    normal = analysis_direction
                elif self._sign(
                    self._oriented_cross(
                        analysis_direction, tangent
                    )
                ) == 0:
                    normal = face_normal
                else:
                    raise ReferenceGeometryError(
                        ReferenceOutcome.PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED,
                        f"certified support direction is neither tangent nor normal for {edge_id}",
                    )
            normal = normal or face_normal
            if normal is None:
                raise ReferenceGeometryError(
                    ReferenceOutcome.PLANAR_OWNER_INTERIOR_DIRECTION_REQUIRED,
                    f"owner-interior normal is ambiguous for {edge_id}",
                )
            normal = self._unit_g(normal)
            support_id = stable_id("source-support", chain_use_id, edge_id)
            source_faces = frozenset(
                face.face_id.value
                for face in self.snapshot.surface_ir.source_faces
                if edge_id in face.edge_cycle
            )
            provenance = merge_provenance(
                base_provenance,
                make_reference_provenance(
                    support_ids=frozenset({support_id}),
                    physical_edge_ids=frozenset({edge_id.value}),
                    source_face_ids=source_faces,
                ),
            )
            result.append(
                SourceSupportSegment(
                    chain_use_id=chain_use_id,
                    physical_edge_id=edge_id,
                    source_vertex_start_id=start_id,
                    source_vertex_end_id=end_id,
                    chart_start_id=chart_start,
                    chart_end_id=chart_end,
                    start=start,
                    end=end,
                    tangent=tangent,
                    owner_normal=normal,
                    support_id=support_id,
                    front_component_id=component_id,
                    provenance=provenance,
                )
            )
        self._validate_segment_corners(
            result,
            chain_is_closed=chain.is_closed,
            chain_use_id=chain_use_id,
        )
        return tuple(result)


def source_vertex_certificate(source_vertex_id: SourceVertexId) -> ConstructionCertificate:
    return ConstructionCertificate(
        kind=ConstructionKind.SOURCE_VERTEX,
        source_vertex_ids=frozenset({source_vertex_id.value}),
    )


def support_vertex_certificate(*support_ids: str) -> ConstructionCertificate:
    return ConstructionCertificate(
        kind=ConstructionKind.SUPPORT_SUPPORT_INTERSECTION,
        support_ids=frozenset(support_ids),
    )


def make_segment(
    segment_id: str,
    start: ExactPlanarPoint,
    end: ExactPlanarPoint,
    *,
    support_ids: frozenset[str],
    provenance: ReferenceProvenanceV1,
    start_certificates: frozenset[ConstructionCertificate],
    end_certificates: frozenset[ConstructionCertificate],
    boundary_constraint_ids: frozenset[str] = frozenset(),
) -> BoundedSupportSegment:
    return BoundedSupportSegment(
        segment_id=segment_id,
        start=start,
        end=end,
        support_ids=support_ids,
        boundary_constraint_ids=boundary_constraint_ids,
        provenance=provenance,
        start_constructions=start_certificates,
        end_constructions=end_certificates,
    )


def make_region(
    region_id: str,
    segments: tuple[BoundedSupportSegment, ...],
    *,
    instance_id: str,
    spec_id: str,
) -> PlanarRegion | None:
    area = polygon_signed_area(segment.start for segment in segments)
    sign = exact_sign(area)
    if sign == 0:
        return None
    if sign < 0:
        segments = tuple(segment.reversed() for segment in reversed(segments))
    return PlanarRegion(
        region_id=region_id,
        outer=PlanarLoop(stable_id("envelope-loop", region_id), segments),
        contributor_instance_ids=frozenset({instance_id}),
        contributor_spec_ids=frozenset({spec_id}),
    )


def offset_point(
    point: ExactPlanarPoint, normal: ExactPlanarVector, alpha: sp.Expr
) -> ExactPlanarPoint:
    return point_add(point, vector_scale(normal, alpha))
