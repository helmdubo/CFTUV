"""Production preparation and its replayable, value-only worker transport."""

from dataclasses import dataclass, field, fields, replace

from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1
from cftuv_envelope.wavefront.conveyor import ConveyorPreparationV1

from .envelope_content_key import code_identity
from .envelope_kernel_backend import stage_orders


def _identity(options):
    from cftuv_envelope.backend import stage_identity

    master, skeleton, embedding, density = options
    orders = stage_orders(master, skeleton, embedding, density_backend=density)
    return (code_identity(), stage_identity(master), orders.as_arguments(), tuple(orders.as_keywords().items()))


@dataclass(frozen=True, slots=True, eq=False)
class NativeProductionPreparationV1(ConveyorPreparationV1):
    native_owner: object = field(kw_only=True, repr=False, compare=False)
    partition_binding: object = field(kw_only=True, repr=False, compare=False)
    _identity_at_build: tuple = field(kw_only=True, repr=False, compare=False)
    _options: tuple = field(kw_only=True, repr=False, compare=False)

    def __reduce_ex__(self, protocol):
        snapshot, request = self.partition_binding.recovery_inputs()
        return restore_preparation, (
            1, self._identity_at_build, self._options, snapshot, request,
        )


def restore_preparation(version, identity, options, snapshot_data, request_data):
    if version != 1 or identity != _identity(options):
        raise ValueError("DOMAIN_PREPARATION_RECIPE_INCOMPATIBLE")
    from .envelope_production_task import prepare_for_production_recorded

    master, skeleton, embedding, density = options
    snapshot = AnalysisSnapshotCodecV1.loads(snapshot_data)
    request = DecalRequestCodecV1.loads(request_data)
    prepared, _record = prepare_for_production_recorded(
        snapshot, request, backend=master, skeleton_backend=skeleton,
        embedding_backend=embedding, density_backend=density,
    )
    if not isinstance(prepared, NativeProductionPreparationV1):
        raise ValueError("DOMAIN_PREPARATION_RESTORE_REFUSED: " + str(prepared.detail))
    return prepared


def production_builder(build, snapshot, request, options):
    from cftuv_envelope import backend
    from cftuv_envelope.domain_preparation import building

    if not backend.domain_topology_is_native():
        return build()
    with building(direct_regions=True) as builder:
        prepared = build()
    if prepared.outcome.value != "EXACT":
        from cftuv_envelope.reference.domain_topology_native import NativePatchDomain

        context, domain = prepared.context, prepared.domain
        if context is not None and context.native_support_view is not None:
            context = replace(context, native_support_view=None)
        if isinstance(domain, NativePatchDomain):
            domain = domain.project_geometry()
        return replace(prepared, context=context, domain=domain)
    if builder.owner is None:
        raise RuntimeError("DOMAIN_PREPARATION_OWNER_MISSING")
    return NativeProductionPreparationV1(
        **{item.name: getattr(prepared, item.name) for item in fields(ConveyorPreparationV1)},
        native_owner=builder.owner,
        # PARTITION_RECOVERY_NATIVE_V1: the recovery is `dumps` of both records, its bytes encoded by the wheel's canonical encoder
        partition_binding=backend.bind_domain_partitions(
            builder.owner, prepared.regions, AnalysisSnapshotCodecV1.canonical_record(snapshot), DecalRequestCodecV1.canonical_record(request),
        ),
        _identity_at_build=_identity(options), _options=options,
    )
