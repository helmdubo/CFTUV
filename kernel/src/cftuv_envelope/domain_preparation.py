"""Lifetime of the native preparation while a production domain is compiled or evaluated."""

from contextlib import contextmanager
from contextvars import ContextVar


class DomainBuilder:
    def __init__(self):
        self.sources = None
        self.owner = None

    def compile_sources(self, prepare, facts):
        self.sources = prepare(facts)
        return self.sources.response()

    def topology(self, facts):
        if self.sources is None:
            raise ValueError("DOMAIN_PREPARATION_SOURCES_MISSING")
        self.owner = self.sources.bind_topology(facts)
        return self.owner.topology_response()


BUILDING = ContextVar("native_domain_preparation_builder", default=None)
_EVALUATING = ContextVar("native_domain_preparation_evaluating", default=None)


@contextmanager
def building():
    builder = DomainBuilder()
    token = BUILDING.set(builder)
    try:
        yield builder
    finally:
        BUILDING.reset(token)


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


def has_domain_preparation(module):
    return getattr(module, "DOMAIN_PREPARATION_SCHEMA", None) == 1 and all(
        callable(getattr(module, name, None))
        for name in ("prepare_domain_sources_v1", "bind_domain_partitions", "domain_coverage_scope")
    )


def compute(operation, request, ledger, module, detail):
    """Run a mandatory operation and retain its name on the preparation receipt."""

    from .backend import BackendOutcomeV1, DOMAIN_PLAN, DOMAIN_PLAN_SCHEMA, NativeDomainRefused, _port_outcome

    builder = BUILDING.get()
    function = getattr(module, operation, None)
    if function is None:
        outcome = BackendOutcomeV1.NATIVE_UNAVAILABLE
        detail = detail or f"installed native wheel lacks {operation}"
    elif operation == DOMAIN_PLAN and getattr(module, "DOMAIN_SOURCE_PLAN_SCHEMA", None) != DOMAIN_PLAN_SCHEMA:
        outcome, detail = BackendOutcomeV1.NATIVE_PORT_STALE, f"expected domain source plan schema {DOMAIN_PLAN_SCHEMA}"
    elif builder is not None and not has_domain_preparation(module):
        outcome, detail = BackendOutcomeV1.NATIVE_PORT_STALE, "prepare_domain_sources_v1 schema 1 is required"
    else:
        try:
            if builder is None:
                response = function(request)
            elif operation == DOMAIN_PLAN:
                response = builder.compile_sources(module.prepare_domain_sources_v1, request)
            else:
                response = builder.topology(request)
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
