"""Lifetime of the native preparation while a production domain is compiled or evaluated."""

from contextlib import contextmanager
from contextvars import ContextVar
from functools import wraps


class DomainBuilder:
    def __init__(self, *, direct_regions=False):
        self.direct_regions = direct_regions
        self.sources = None
        self.owner = None
        self.geometry = None

    def compile_sources(self, prepare, facts):
        self.geometry = None
        self.sources = prepare(facts)
        return self.sources.response()

    def topology(self, facts, geometry=None):
        if self.sources is None:
            raise ValueError("DOMAIN_PREPARATION_SOURCES_MISSING")
        operand = self.sources if geometry is None else geometry
        self.owner = operand.bind_topology(facts)
        if self.direct_regions:
            return self.owner
        return self.owner.topology_response()


BUILDING = ContextVar("native_domain_preparation_builder", default=None)
_EVALUATING = ContextVar("native_domain_preparation_evaluating", default=None)


@contextmanager
def building(*, direct_regions=False):
    builder = DomainBuilder(direct_regions=direct_regions)
    token = BUILDING.set(builder)
    try:
        yield builder
    finally:
        BUILDING.reset(token)


def with_native_preparation(operation):
    """Low-level NATIVE compilation shares the same owner as production Build."""

    @wraps(operation)
    def run(*args, **kwargs):
        from .backend import domain_topology_is_native

        if BUILDING.get() is not None or not domain_topology_is_native():
            return operation(*args, **kwargs)
        with building():
            return operation(*args, **kwargs)

    return run


def geometry_for(compilation, frame):
    builder = BUILDING.get()
    geometry = None if builder is None else builder.geometry
    if geometry is not None and geometry.matches(compilation, frame):
        return geometry
    return None


@contextmanager
def evaluating(prepared):
    owner = getattr(prepared, "native_owner", None)
    token = _EVALUATING.set(None if owner is None else (prepared.domain, owner))
    try:
        if owner is None:
            yield
        else:
            from .backend import domain_coverage_scope

            with domain_coverage_scope(prepared.partition_binding):
                yield
    finally:
        _EVALUATING.reset(token)


def owner_for(domain):
    active = _EVALUATING.get()
    return active[1] if active is not None and active[0] is domain else None


def contact_boundaries(domain, boundaries, edge):
    owner = owner_for(domain)
    if owner is None:
        return (item for item in boundaries if edge not in item.segment.provenance.physical_edge_ids)
    return (boundaries[index] for index in owner.contact_boundary_indices(edge))


def resolved_strip_names(owner, alpha, resolutions):
    from .reference.planar_types import ExactScalar

    requested = ExactScalar.from_value(alpha).expression
    resolved = {
        key: value.effective_alpha.expression if value.effective_alpha.expression == requested
        else ExactScalar.canonical(value.effective_alpha).expression
        for key, value in resolutions.items()
    }
    return owner.strip_instances(requested, resolved)


def materialized_buffer_module():
    from .backend import _native

    module, _ = _native()
    return module if getattr(module, "MESH_MATERIALIZATION_SCHEMA", None) == 1 else None


def prepare_retry_faces(owner, report):
    from .backend import _native

    module, _ = _native()
    walls = report.wall_spans if report.creeping_wall_count else ()
    return module.prepare_retry_faces(owner, report.polygon, report.owner_by_edge, walls)


def has_domain_preparation(module):
    return (
        getattr(module, "DOMAIN_PREPARATION_SCHEMA", None) == 1
        and getattr(module, "EVALUATION_GEOMETRY_SCHEMA", None) == 1
        and getattr(module, "SUPPORT_DIRECTIONS_SCHEMA", None) == 1
        and getattr(module, "ANGULAR_FAN_SCHEMA", None) == 1
        and getattr(module, "REGION_BRIDGE_SCHEMA", None) == 1
        and getattr(module, "FACE_PARTITION_SCHEMA", None) == 1
        and getattr(module, "DENSITY_CORNER_SCHEMA", None) == 1
        and all(callable(getattr(module, name, None))
                for name in ("prepare_domain_sources_v1", "bind_domain_partitions", "domain_coverage_scope"))
    )


def compute(operation, request, ledger, module, detail, geometry=None):
    """Run a mandatory operation and retain its name on the preparation receipt."""

    from .backend import BackendOutcomeV1, DOMAIN_GEOMETRY, DOMAIN_PLAN, DOMAIN_PLAN_SCHEMA, NativeDomainRefused, _port_outcome

    builder = BUILDING.get()
    target = builder.sources if builder is not None and operation == DOMAIN_GEOMETRY else module
    function = getattr(target, operation, None)
    if function is None:
        outcome = BackendOutcomeV1.NATIVE_UNAVAILABLE
        detail = detail or f"installed native wheel lacks {operation}"
    elif operation == DOMAIN_PLAN and getattr(module, "DOMAIN_SOURCE_PLAN_SCHEMA", None) != DOMAIN_PLAN_SCHEMA:
        outcome, detail = BackendOutcomeV1.NATIVE_PORT_STALE, f"expected domain source plan schema {DOMAIN_PLAN_SCHEMA}"
    elif builder is not None and not has_domain_preparation(module):
        outcome, detail = BackendOutcomeV1.NATIVE_PORT_STALE, "prepare_domain_sources_v1, evaluation geometry schema 1, support directions schema 1, angular fan schema 1, density corner schema 1, region bridge schema 1 and face partition schema 1 are required"
    else:
        try:
            if builder is None:
                response = function(request)
            elif operation == DOMAIN_PLAN:
                response = builder.compile_sources(module.prepare_domain_sources_v1, request)
            elif operation == DOMAIN_GEOMETRY:
                receipt = function(request)
                response = receipt, receipt.response()
            else:
                response = builder.topology(request, geometry)
        except module.NATIVE_REFUSALS as exc:
            outcome, detail = _port_outcome(module, exc), str(exc)
        except (ValueError, RuntimeError) as exc:
            outcome, detail = BackendOutcomeV1.NATIVE_INTERNAL_ERROR, str(exc)
        else:
            ledger.note_native(operation)
            return response
    ledger.note_refusal(operation, outcome, detail)
    raise NativeDomainRefused(outcome, f"{operation}: {detail}")


def production_step(prepared, alpha_text, **options):
    from .materialize.step import step_domain

    with evaluating(prepared):
        return step_domain(prepared, alpha_text, **options)


def bind_partitions(ledger, module, owner, regions, snapshot, request):
    from .backend import BackendOutcomeV1, DOMAIN_TOPOLOGY, NativeDomainRefused, _port_outcome

    try:
        return module.bind_domain_partitions(owner, regions, snapshot, request)
    except module.NATIVE_REFUSALS as exc:
        outcome, message = _port_outcome(module, exc), str(exc)
    except (ValueError, RuntimeError) as exc:
        outcome, message = BackendOutcomeV1.NATIVE_INTERNAL_ERROR, str(exc)
    detail = "bind_domain_partitions: " + message
    ledger.note_refusal(DOMAIN_TOPOLOGY, outcome, detail)
    raise NativeDomainRefused(outcome, detail)
