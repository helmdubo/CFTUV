"""Compile exact front-arrival laws from Session C source supports."""

from __future__ import annotations

from collections import defaultdict

from ..contracts.envelopes import (
    AngularEnvelopeSpec,
    CapEnvelopeSpec,
    JunctionEnvelopeSpec,
    StripEnvelopeSpec,
)
from ..ids import (
    ActiveDomainCertificateId,
    ArrivalModelId,
    EnvelopeInstanceId,
    EnvelopeSpecId,
    ExactRegionId,
    ExactSegmentId,
    FrontComponentId,
    FrontReadingId,
    InteractionComponentId,
    InteractionRelationId,
    LawId,
    LineageId,
    SourceSupportId,
)
from ..reference.angular import angular_support_data
from ..reference.arrangement import (
    ExactSegmentArrangementBackend,
    bound_evaluation_arrangement,
)
from ..reference.boundary import build_domain_geometry
from ..reference.common import GeometryContext, make_segment, stable_id
from ..reference.contracts import (
    BoundaryResolvedEnvelopeV1,
    ReferenceEnvelopeCompilationV1,
)
from ..reference.planar_types import (
    BoundedSupportSegment,
    ExactScalar,
    exact_sign,
)
from ..reference.validation import validate_compilation_geometry_payload
from .contracts import (
    ActiveDomainCertificateV1,
    AngularProfileArrivalModelV1,
    ArrivalModelKind,
    ArrivalModelV1,
    CapArrivalModelV1,
    ExactFrontArrivalLawV1,
    FrontArrivalReadingV1,
    InteractionComponentV1,
    InteractionDiagnosticSeverity,
    InteractionDiagnosticV1,
    InteractionOutcome,
    StripArrivalModelV1,
    UnsupportedJunctionArrivalModelV1,
)


_ARRANGEMENT = ExactSegmentArrangementBackend()


def _line_constant(normal, point) -> ExactScalar:
    nx, ny = normal.expressions()
    px, py = point.expressions()
    return ExactScalar.from_value(nx * px + ny * py)


def _density_support_line(context, normal, point):
    from ..reference.angular import _density_exact_vector, _density_srepr

    nx, ny = context.metric.density_expressions(normal)
    gram = context.metric.gram
    covector = _density_exact_vector(
        gram[0][0] * nx + gram[0][1] * ny,
        gram[1][0] * nx + gram[1][1] * ny,
        context.metric,
    )
    cx, cy = context.metric.density_expressions(covector)
    px, py = context.metric.density_expressions(point)
    return covector, ExactScalar(
        _density_srepr(cx * px + cy * py, context.metric)
    )


# Скорость фронта Strip. Единица здесь не значение по умолчанию, а запись
# самого закона `n*p = c + alpha*s`: у Strip параметр `alpha` и есть смещение
# вдоль ковектора нормали, поэтому `s = 1` тождественно. Константа объявлена
# затем, чтобы второй путь (`wavefront/conveyor.py`) брал её отсюда, а не
# вписывал единицу у себя: вписанная единица — это гипотеза о чужом законе.
STRIP_FRONT_NORMAL_SPEED = ExactScalar("Integer(1)")  # `ExactScalar.from_value(1)` своей строкой: загрузка модуля не импортирует SymPy (SYMPY_LAZY_IMPORT_V1)


def strip_front_support_line(context: GeometryContext, source):
    """Несущая прямая фронта опорного сегмента: ковектор нормали и константа.

    Весь геометрический смысл закона прихода Strip — эти две величины; всё
    остальное в `StripArrivalModelV1` есть идентичность и активность, то есть
    ответ на вопрос «чей закон» и «где он ещё жив», а не сам закон.

    Разрез сделан ради второго вызывающего. Вход очереди событий строит ТЕ ЖЕ
    законы, но ему не нужны ни юбки, ни их клип о домен, ни союз: измерено на
    `building_002_point_contact_v1` — прямая сборка законов 0.8 мс против
    DOMAIN_CLIP 69 мс плюс RAW_UNION 50 мс плюс 56 мс на активность в
    `compile_arrival_models`. Копия этих двух строк у второго пути означала бы,
    что расхождение законов между путями возможно и притом молча.
    """

    if context._density_bounded():
        return _density_support_line(
            context,
            source.owner_normal,
            source.start,
        )
    normal = context.metric.support_covector_g(source.owner_normal)
    return normal, _line_constant(normal, source.start)


# Скорость фронта скрытой опоры веера. Единица здесь — свойство профиля
# `LINEAR_REFLEX_EQUAL_V1` (`AngularEnvelopeSpec.all_support_normal_speed`), а
# не умолчание записи, и объявлена она затем же, зачем `STRIP_FRONT_NORMAL_SPEED`:
# второй путь обязан взять её отсюда, а не вписать единицу у себя.
ANGULAR_PROFILE_NORMAL_SPEED = ExactScalar("Integer(1)")  # то же, что `ExactScalar.from_value(1)` (SYMPY_LAZY_IMPORT_V1)


def angular_hidden_support_lines(
    context: GeometryContext, spec: AngularEnvelopeSpec
):
    """Несущие прямые СКРЫТЫХ опор веера: якорь, ковектор нормали и константа.

    Тот же разрез, что у `strip_front_support_line`, и ровно по той же причине:
    вход очереди событий строит ТЕ ЖЕ прямые, но ни юбки, ни клипа, ни союза ему
    не нужно. Направления берутся у общего `angular_support_data`, который
    перепроверяет plan-authority binding; второй реализации поворота здесь нет.

    Возвращаются ТОЛЬКО скрытые опоры, без входящей и исходящей: те две уже
    несут собственные Strip-законы своих рёбер, и повторить их здесь значило бы
    подать очереди по два претендента на одну прямую.
    """

    relation, anchor, support_ids, normals = angular_support_data(context, spec)
    hidden = []
    for ordinal in range(1, spec.resolved_hidden_edge_count + 1):
        if context._density_bounded():
            normal, constant = _density_support_line(
                context,
                normals[ordinal],
                anchor,
            )
        else:
            normal = context.metric.support_covector_g(normals[ordinal])
            constant = _line_constant(normal, anchor)
        hidden.append(
            (support_ids[ordinal], normal, constant)
        )
    return relation, anchor, tuple(hidden)


def _segment_on_front(
    segment: BoundedSupportSegment,
    law: ExactFrontArrivalLawV1,
    effective_alpha: ExactScalar,
) -> bool:
    nx, ny = law.normal.expressions()
    expected = (
        law.source_constant.as_expr()
        + law.normal_speed.as_expr() * effective_alpha.as_expr()
    )
    for point in (segment.start, segment.end):
        px, py = point.expressions()
        if exact_sign(nx * px + ny * py - expected) != 0:
            return False
    return True


def _component_boundary_segments(
    component: InteractionComponentV1,
    resolved_by_instance: dict[str, BoundaryResolvedEnvelopeV1],
    domain_regions,
) -> tuple[BoundedSupportSegment, ...]:
    contribution_regions = tuple(
        region
        for instance_id in component.envelope_instance_ids
        if instance_id.value in resolved_by_instance
        for region in resolved_by_instance[
            instance_id.value
        ].envelope_instance.regions
    )
    if not contribution_regions:
        return ()
    reachability = {
        instance_id.value: resolved_by_instance[
            instance_id.value
        ].reachability
        for instance_id in component.envelope_instance_ids
        if instance_id.value in resolved_by_instance
    }
    union = _ARRANGEMENT.exact_union(
        contribution_regions, domain_regions, reachability
    )
    vertices = {item.vertex_id: item for item in union.vertices}
    return tuple(
        make_segment(
            item.edge_id,
            vertices[item.start_vertex_id].point,
            vertices[item.end_vertex_id].point,
            support_ids=item.provenance.support_ids,
            boundary_constraint_ids=item.provenance.boundary_constraint_ids,
            provenance=item.provenance,
            start_certificates=vertices[
                item.start_vertex_id
            ].construction_certificates,
            end_certificates=vertices[item.end_vertex_id].construction_certificates,
        )
        for item in sorted(union.edges, key=lambda edge: edge.edge_id)
    )


def _front_reading_declaration(
    compilation: ReferenceEnvelopeCompilationV1,
    front_component_id: FrontComponentId,
    source_support_id: SourceSupportId,
):
    matches = tuple(
        item
        for item in compilation.front_reading_declarations
        if item.front_component_id == front_component_id
        and item.source_support_id == source_support_id
    )
    if len(matches) != 1:
        return None, InteractionDiagnosticV1(
            outcome=InteractionOutcome.SELF_CONTACT_READING_IDENTITY_UNPROVEN,
            severity=InteractionDiagnosticSeverity.UNSUPPORTED,
            message=(
                f"{front_component_id} has {len(matches)} declarations for "
                f"source support {source_support_id}"
            ),
            interaction_component_ids=frozenset(),
        )
    return matches[0], None


def _select_cap_incident_reading(
    *,
    cap_spec_id: EnvelopeSpecId,
    component_id: InteractionComponentId,
    source_support_id: SourceSupportId,
    incident_models: tuple[StripArrivalModelV1, ...],
) -> tuple[
    StripArrivalModelV1 | None,
    InteractionDiagnosticV1 | None,
]:
    exact_matches = tuple(
        item
        for item in incident_models
        if item.arrival_law.support_id == source_support_id
    )
    if not exact_matches:
        return None, InteractionDiagnosticV1(
            InteractionOutcome.INTERACTION_MISSING_FRONT_READING,
            InteractionDiagnosticSeverity.UNSUPPORTED,
            f"Cap {cap_spec_id} has no exact incident Strip reading "
            f"for {source_support_id}",
            frozenset({component_id}),
        )
    if len(exact_matches) != 1:
        return None, InteractionDiagnosticV1(
            InteractionOutcome.INTERACTION_CAP_READING_AMBIGUOUS,
            InteractionDiagnosticSeverity.UNSUPPORTED,
            f"Cap {cap_spec_id} has {len(exact_matches)} exact incident "
            f"Strip readings for {source_support_id}",
            frozenset({component_id}),
            frozenset(
                item.arrival_model_id for item in exact_matches
            ),
        )
    return exact_matches[0], None


def compile_arrival_models(
    compilation: ReferenceEnvelopeCompilationV1,
    components: tuple[InteractionComponentV1, ...],
    boundary_resolved_envelopes: tuple[BoundaryResolvedEnvelopeV1, ...],
) -> tuple[tuple[ArrivalModelV1, ...], tuple[InteractionDiagnosticV1, ...]]:
    """Компилировать модели в режиме, объявленном compilation binding."""

    with bound_evaluation_arrangement(
        compilation.evaluation_geometry_binding is not None
    ):
        return _compile_arrival_models(
            compilation,
            components,
            boundary_resolved_envelopes,
        )


def _compile_arrival_models(
    compilation: ReferenceEnvelopeCompilationV1,
    components: tuple[InteractionComponentV1, ...],
    boundary_resolved_envelopes: tuple[BoundaryResolvedEnvelopeV1, ...],
) -> tuple[tuple[ArrivalModelV1, ...], tuple[InteractionDiagnosticV1, ...]]:
    """Build laws from source supports; emitted regions only certify active reach."""

    frame, payload_diagnostics = validate_compilation_geometry_payload(compilation)
    if frame is None:
        return (), (
            InteractionDiagnosticV1(
                InteractionOutcome.INTERACTION_INPUT_CONTRACT_INVALID,
                InteractionDiagnosticSeverity.UNSUPPORTED,
                payload_diagnostics[0].message,
            ),
        )
    context = GeometryContext.build(compilation, frame)
    domain = build_domain_geometry(context)
    resolved_by_instance = {
        item.envelope_instance.envelope_instance_id: item
        for item in boundary_resolved_envelopes
    }
    resolved_by_spec = {
        item.envelope_instance.envelope_spec_id: item
        for item in boundary_resolved_envelopes
    }
    component_by_spec = {
        spec_id.value: component
        for component in components
        for spec_id in component.envelope_spec_ids
    }
    boundary_by_component = {
        component.interaction_component_id: _component_boundary_segments(
            component, resolved_by_instance, domain.domain_regions
        )
        for component in components
    }
    models: list[ArrivalModelV1] = []
    diagnostics: list[InteractionDiagnosticV1] = []
    strip_models_by_spec: dict[str, list[StripArrivalModelV1]] = defaultdict(list)
    explicit_self_reading_ids = frozenset(
        reading_id
        for declaration in compilation.self_contact_pair_declarations
        for reading_id in (
            declaration.left_front_reading_id,
            declaration.right_front_reading_id,
        )
    )

    variant_order = {
        StripEnvelopeSpec: 0,
        AngularEnvelopeSpec: 1,
        CapEnvelopeSpec: 2,
        JunctionEnvelopeSpec: 3,
    }
    for spec in sorted(
        compilation.envelope_specs,
        key=lambda item: (
            variant_order[type(item)],
            item.envelope_spec_id.value,
        ),
    ):
        spec_id = spec.envelope_spec_id.value
        component = component_by_spec[spec_id]
        component_boundary = boundary_by_component[
            component.interaction_component_id
        ]
        resolved = resolved_by_spec.get(spec_id)
        if isinstance(spec, JunctionEnvelopeSpec):
            model = UnsupportedJunctionArrivalModelV1(
                arrival_model_id=ArrivalModelId(stable_id(
                    "junction-arrival-unproven", component.interaction_component_id, spec_id
                )),
                model_kind=ArrivalModelKind.UNSUPPORTED_JUNCTION,
                interaction_component_id=component.interaction_component_id,
                decal_request_id=spec.decal_request_id,
                patch_domain_id=spec.patch_domain_id,
                envelope_spec_id=spec.envelope_spec_id,
                envelope_instance_id=(
                    EnvelopeInstanceId(
                        resolved.envelope_instance.envelope_instance_id
                    )
                    if resolved is not None
                    else None
                ),
                source_relation_id=InteractionRelationId(
                    spec.source_relation_id.value
                ),
                outcome=InteractionOutcome.INTERACTION_JUNCTION_ARRIVAL_UNPROVEN,
                message="Session C-R1 has no accepted exact Junction support law",
            )
            models.append(model)
            continue
        if resolved is None:
            diagnostics.append(
                InteractionDiagnosticV1(
                    InteractionOutcome.INTERACTION_INPUT_CONTRACT_INVALID,
                    InteractionDiagnosticSeverity.UNSUPPORTED,
                    f"BoundaryResolvedEnvelope is missing for {spec_id}",
                    frozenset({component.interaction_component_id}),
                )
            )
            continue

        instance = resolved.envelope_instance
        if isinstance(spec, StripEnvelopeSpec):
            seed = next(
                item
                for item in compilation.seeds
                if getattr(item, "seed_id", None) == spec.source_seed_id
            )
            source_segments = context.support_segments_for_use(
                seed.chain_use_id, spec_id
            )
            for source in source_segments:
                support_id = SourceSupportId(source.support_id)
                front_component_id = FrontComponentId(
                    source.front_component_id
                )
                declaration, issue = _front_reading_declaration(
                    compilation,
                    front_component_id,
                    support_id,
                )
                if issue is not None:
                    diagnostics.append(
                        InteractionDiagnosticV1(
                            issue.outcome,
                            issue.severity,
                            issue.message,
                            frozenset(
                                {component.interaction_component_id}
                            ),
                        )
                    )
                    continue
                line_normal, constant = strip_front_support_line(
                    context, source
                )
                law = ExactFrontArrivalLawV1(
                    law_id=declaration.arrival_law_id,
                    support_id=support_id,
                    normal=line_normal,
                    source_constant=constant,
                    normal_speed=STRIP_FRONT_NORMAL_SPEED,
                )
                moved_support_id = stable_id("moving-support", source.support_id)
                active_boundary = (
                    instance.exposed_segments
                    if declaration.front_reading_id
                    in explicit_self_reading_ids
                    else component_boundary
                )
                active = tuple(
                    segment
                    for segment in active_boundary
                    if moved_support_id in segment.support_ids
                    and _segment_on_front(segment, law, resolved.effective_alpha)
                )
                if not active:
                    continue
                model = StripArrivalModelV1(
                    arrival_model_id=ArrivalModelId(stable_id(
                        "strip-arrival-model",
                        component.interaction_component_id,
                        spec_id,
                        support_id,
                    )),
                    model_kind=ArrivalModelKind.STRIP,
                    interaction_component_id=component.interaction_component_id,
                    decal_request_id=spec.decal_request_id,
                    patch_domain_id=spec.patch_domain_id,
                    envelope_spec_id=spec.envelope_spec_id,
                    envelope_instance_id=EnvelopeInstanceId(
                        instance.envelope_instance_id
                    ),
                    front_component_id=front_component_id,
                    front_reading_id=declaration.front_reading_id,
                    source_lineage_ids=frozenset(
                        LineageId(item.value)
                        for item in spec.source_lineage_ids
                    ),
                    arrival_law=law,
                    active_segments=tuple(
                        sorted(active, key=lambda item: item.segment_id)
                    ),
                    active_regions=instance.regions,
                    effective_alpha=resolved.effective_alpha,
                    reachability=resolved.reachability,
                )
                models.append(model)
                strip_models_by_spec[spec_id].append(model)
            continue

        if isinstance(spec, AngularEnvelopeSpec):
            relation, anchor, support_ids, normals = angular_support_data(
                context, spec
            )
            profile_laws = tuple(
                ExactFrontArrivalLawV1(
                    law_id=LawId(stable_id(
                        "angular-profile-arrival-law", spec_id, ordinal, support_id
                    )),
                    support_id=SourceSupportId(support_id),
                    normal=context.metric.support_covector_g(normal),
                    source_constant=_line_constant(
                        context.metric.support_covector_g(normal), anchor
                    ),
                    normal_speed=ANGULAR_PROFILE_NORMAL_SPEED,
                )
                for ordinal, (support_id, normal) in enumerate(
                    zip(support_ids, normals, strict=True)
                )
            )
            for ordinal, law in enumerate(profile_laws):
                support_id = law.support_id
                active = tuple(
                    segment
                    for segment in component_boundary
                    if support_id.value in segment.support_ids
                    and _segment_on_front(segment, law, resolved.effective_alpha)
                )
                if not active:
                    continue
                reading_id = FrontReadingId(stable_id(
                    "angular-profile-front-reading",
                    component.interaction_component_id,
                    support_id,
                ))
                models.append(
                    AngularProfileArrivalModelV1(
                        arrival_model_id=ArrivalModelId(stable_id(
                            "angular-profile-arrival-model",
                            component.interaction_component_id,
                            spec_id,
                            ordinal,
                        )),
                        model_kind=ArrivalModelKind.ANGULAR_PROFILE,
                        interaction_component_id=component.interaction_component_id,
                        decal_request_id=spec.decal_request_id,
                        patch_domain_id=spec.patch_domain_id,
                        envelope_spec_id=spec.envelope_spec_id,
                        envelope_instance_id=EnvelopeInstanceId(
                            instance.envelope_instance_id
                        ),
                        front_component_ids=spec.incident_front_component_ids,
                        front_reading_id=reading_id,
                        source_relation_id=InteractionRelationId(
                            relation.corner_relation_id.value
                        ),
                        profile_support_ordinal=ordinal,
                        source_lineage_ids=frozenset(
                            LineageId(item.value)
                            for item in spec.source_lineage_ids
                        ),
                        arrival_law=law,
                        component_profile_arrival_laws=profile_laws,
                        active_segments=tuple(
                            sorted(active, key=lambda item: item.segment_id)
                        ),
                        active_regions=instance.regions,
                        effective_alpha=resolved.effective_alpha,
                        reachability=resolved.reachability,
                        exposed_on_component_boundary=True,
                    )
                )
            continue

        if isinstance(spec, CapEnvelopeSpec):
            incident_models = strip_models_by_spec.get(
                spec.incident_strip_spec_id.value, ()
            )
            source_segments = context.support_segments_for_use(
                spec.incident_chain_use_id, spec.incident_strip_spec_id.value
            )
            source = (
                source_segments[0]
                if spec.endpoint_role.value == "START"
                else source_segments[-1]
            )
            source_support_id = SourceSupportId(source.support_id)
            incident, issue = _select_cap_incident_reading(
                cap_spec_id=spec.envelope_spec_id,
                component_id=component.interaction_component_id,
                source_support_id=source_support_id,
                incident_models=tuple(incident_models),
            )
            if issue is not None:
                diagnostics.append(issue)
                continue
            assert incident is not None
            terminal_support_id = stable_id(
                "terminal-support",
                source.support_id,
                spec.endpoint_role.value.lower(),
            )
            active = tuple(
                segment
                for segment in component_boundary
                if terminal_support_id in segment.support_ids
            )
            if not active:
                continue
            models.append(
                CapArrivalModelV1(
                    arrival_model_id=ArrivalModelId(stable_id(
                        "cap-arrival-model",
                        component.interaction_component_id,
                        spec_id,
                    )),
                    model_kind=ArrivalModelKind.CAP,
                    interaction_component_id=component.interaction_component_id,
                    decal_request_id=spec.decal_request_id,
                    patch_domain_id=spec.patch_domain_id,
                    envelope_spec_id=spec.envelope_spec_id,
                    envelope_instance_id=EnvelopeInstanceId(
                        instance.envelope_instance_id
                    ),
                    incident_strip_spec_id=spec.incident_strip_spec_id,
                    front_component_id=incident.front_component_id,
                    front_reading_id=incident.front_reading_id,
                    source_lineage_ids=frozenset(
                        LineageId(item.value)
                        for item in spec.source_lineage_ids
                    ),
                    arrival_law=incident.arrival_law,
                    active_segments=tuple(
                        sorted(active, key=lambda item: item.segment_id)
                    ),
                    active_regions=incident.active_regions,
                    effective_alpha=incident.effective_alpha,
                    reachability=incident.reachability,
                    inherits_incident_strip_reading=True,
                )
            )

    return (
        tuple(
            sorted(models, key=lambda item: item.arrival_model_id.value)
        ),
        tuple(diagnostics),
    )


def front_arrival_reading(model) -> FrontArrivalReadingV1:
    return FrontArrivalReadingV1(
        front_reading_id=model.front_reading_id,
        arrival_model_id=model.arrival_model_id,
        interaction_component_id=model.interaction_component_id,
        envelope_spec_id=model.envelope_spec_id,
        envelope_instance_id=model.envelope_instance_id,
        arrival_law=model.arrival_law,
        effective_alpha=model.effective_alpha,
        active_segment_ids=tuple(
            ExactSegmentId(segment.segment_id)
            for segment in sorted(
                model.active_segments,
                key=lambda item: item.segment_id,
            )
        ),
    )


def active_domain_certificate(model, locus_reachable: bool) -> ActiveDomainCertificateV1:
    return ActiveDomainCertificateV1(
        certificate_id=ActiveDomainCertificateId(stable_id(
            "active-domain-certificate",
            model.arrival_model_id,
            *(sorted(segment.segment_id for segment in model.active_segments)),
        )),
        arrival_model_id=model.arrival_model_id,
        active_region_ids=tuple(
            ExactRegionId(region.region_id)
            for region in sorted(
                model.active_regions,
                key=lambda item: item.region_id,
            )
        ),
        active_segment_ids=tuple(
            ExactSegmentId(segment.segment_id)
            for segment in sorted(
                model.active_segments,
                key=lambda item: item.segment_id,
            )
        ),
        locus_reachable=locus_reachable,
    )
