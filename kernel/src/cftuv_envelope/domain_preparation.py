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


#: Why the native resolver left a domain to the reference (RESOLVE_ALPHAS_NATIVE_V1), per process: the name of the Rust `Defer` (its text before the first
#: `:`; `ORACLE_MOVED` when the reference functions it mirrors are not the ones it was compared with), at most `RESOLVE_ALPHAS_DEFERRAL_NAMES` names, the rest
#: counted under `OTHER`.
RESOLVE_ALPHAS_DEFERRALS: dict = {}
RESOLVE_ALPHAS_DEFERRAL_NAMES = 32


def window_trace(window) -> list:
    """The trace `materialize.step._contact_window` reads, from the window the Rust resolver already reduced.

    `None` (an enclosure covers the requested width) is `[None]`; otherwise the two binding enclosures `(low, low)` and `(high, high)`: the window
    `_contact_window` derives from them is the window of all the contacts.
    """

    from fractions import Fraction

    if window is None:
        return [None]
    low_numerator, low_denominator, high = window
    trace = []
    low = Fraction(int(low_numerator), int(low_denominator))
    if low:
        trace.append((low, low))
    if high is not None:
        value = Fraction(int(high[0]), int(high[1]))
        trace.append((value, value))
    return trace


def _resolve_alphas(owner, supports, specs, requested, requested_text):
    """`owner.resolve_alphas` under the EFFECTIVE_ALPHA order of the backend ledger: `(names, kinds, window)` or `None`.

    `None`: no ledger, the PYTHON leaf ordered, a wheel without `RESOLVE_ALPHAS_SCHEMA`, or a named `Defer` (counted under `resolve_alphas.deferred`
    and kept in `RESOLVE_ALPHAS_DEFERRALS`): `reference.boundary.resolve_component_alphas` resolves, with its own native leaf per pair. The reference
    functions the resolver mirrors are checked by the digest of their source first: when they moved, the domain defers `ORACLE_MOVED`.
    """

    from . import backend

    ledger = backend._SCOPE.get()
    if ledger is None or not ledger.effective_alpha_native:
        return None
    module, _ = backend._native()
    if module is None or getattr(module, "RESOLVE_ALPHAS_SCHEMA", None) != 1 or not callable(getattr(owner, "resolve_alphas", None)):
        return None

    def call(module):
        unchanged = getattr(module, "resolve_alphas_oracle_unchanged", None)
        if unchanged is None or not unchanged():
            return None, None, None, "ORACLE_MOVED"
        return owner.resolve_alphas(supports, specs, str(requested.numerator), str(requested.denominator), requested_text)

    done, answer = backend._attempt(ledger, backend.EFFECTIVE_ALPHA, call)
    if not done:
        return None
    names, kinds, window, why = answer
    if why is not None:
        from .reference import symbolic_backend

        symbolic_backend.count("resolve_alphas", "deferred")
        name = why.split(":", 1)[0]
        if name not in RESOLVE_ALPHAS_DEFERRALS and len(RESOLVE_ALPHAS_DEFERRALS) >= RESOLVE_ALPHAS_DEFERRAL_NAMES:
            name = "OTHER"
        RESOLVE_ALPHAS_DEFERRALS[name] = RESOLVE_ALPHAS_DEFERRALS.get(name, 0) + 1
        return None
    return names, kinds, window


def resident_strip_names(prepared, alpha_value, recorder=None):
    """RESOLVE_ALPHAS_NATIVE_V1: the strip instance names of the owner path from the Rust resolver, or `None` (the reference resolves).

    `recorder` (the step certificate's `_Recorder`) gets the certificate kinds and the window as the trace `_contact_window` reads.
    """

    resolution = resident_resolution(prepared, alpha_value)
    if resolution is None:
        return None
    names, kinds, window = resolution
    if recorder is not None:
        recorder.record_names(prepared, alpha_value, kinds, window_trace(window))
    return names


def resident_resolution(prepared, alpha_value):
    """`(names, kinds, window)` of the Rust resolver, or `None`.

    The gate is the resident one of `support_segments_for_use`: NATIVE_EXACT arithmetic, the evaluation chart, the domain topology and every strip
    source on the same Rust owner, one component per ChainUse. Anything else, and every case the Rust side defers by name, keeps the reference.
    """

    owner = getattr(prepared, "native_owner", None)
    if owner is None:
        return None
    from fractions import Fraction

    from .contracts.envelopes import StripEnvelopeSpec
    from .reference import symbolic_backend
    from .reference.planar_types import ExactScalar

    if symbolic_backend.backend_mode() is not symbolic_backend.SymbolicBackendV1.NATIVE_EXACT:
        return None
    context = prepared.context
    compilation = context.compilation
    view = getattr(context, "native_support_view", None)
    if view is None or compilation.evaluation_geometry_binding is None:
        return None
    if getattr(prepared.domain, "native_region_owner", None) is not owner:
        return None
    specs = []
    strips = sorted((item for item in compilation.envelope_specs if isinstance(item, StripEnvelopeSpec)), key=lambda item: item.envelope_spec_id.value)
    for spec in strips:
        seed = next((item for item in compilation.seeds if getattr(item, "seed_id", None) == spec.source_seed_id), None)
        if seed is None:
            return None
        use_id = seed.chain_use_id
        chain_use = context.uses_by_id.get(use_id)
        chain = None if chain_use is None else context.chains_by_id.get(chain_use.physical_chain_id)
        if chain is None:
            return None
        components = sorted(item.front_component_id.value for item in compilation.front_components if item.chain_use_id == use_id)
        if len(components) != 1 or not view.matches(context, use_id, chain_use, chain):
            return None
        specs.append((spec.envelope_spec_id.value, use_id.value, components[0]))
    requested = Fraction(str(alpha_value.value))
    return _resolve_alphas(owner, view.owner(context), specs, requested, ExactScalar.from_value(requested).expression)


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


#: PARTITION_RECOVERY_NATIVE_V1: how the bytes of each recovery record were encoded, per process: `"native"`, or the NAME of the reason the
#: wheel's encoder yielded and `codec.canonical_json_bytes` encoded them (the exception type and its text before the first `:` after the operation's
#: prefix: the declined value is not in the name), at most `RECOVERY_ENCODING_NAMES` names, the rest counted under `OTHER`.
RECOVERY_ENCODINGS: dict = {}
RECOVERY_ENCODING_NAMES = 32


def recovery_bytes(module, record):
    """`codec.canonical_json_bytes(record)` of a recovery record (PARTITION_RECOVERY_NATIVE_V1).

    The wheel's canonical encoder (`canonical_json.rs`, the port of `codec.canonical_json_bytes` whose source the W1 pin holds) writes the same
    bytes or yields by name before anything changed, and then the oracle writes them (or raises what it raises); a wheel without the encoder
    takes the oracle.
    """

    from .backend import _is_native_defect

    encode = getattr(module, "canonical_json_bytes", None)
    if encode is not None:
        try:
            found = encode(record)
        except Exception as exc:  # noqa: BLE001 - a refusal or a defect of the port (nothing changed): the oracle encodes; anything else goes as is
            if not isinstance(exc, module.NATIVE_REFUSALS) and not _is_native_defect(exc):
                raise
            text = str(exc).removeprefix("canonical_json_bytes: ")
            reason = f"{type(exc).__name__}: {text.split(':', 1)[0]}"[:120]
        else:
            RECOVERY_ENCODINGS["native"] = RECOVERY_ENCODINGS.get("native", 0) + 1
            return found
    else:
        reason = "WHEEL_HAS_NO_CANONICAL_ENCODER"
    if reason not in RECOVERY_ENCODINGS and len(RECOVERY_ENCODINGS) >= RECOVERY_ENCODING_NAMES:
        reason = "OTHER"
    RECOVERY_ENCODINGS[reason] = RECOVERY_ENCODINGS.get(reason, 0) + 1
    from .codec import canonical_json_bytes

    return canonical_json_bytes(record)


def recovery_records(module, snapshot, request):
    """`(AnalysisSnapshotCodecV1.dumps(snapshot), DecalRequestCodecV1.dumps(request))`, raising what those raised in the order they raised it: the
    snapshot's type check and its bytes, then the request's (`canonical_record`, then `recovery_bytes`)."""

    from .codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1

    snapshot = recovery_bytes(module, AnalysisSnapshotCodecV1.canonical_record(snapshot))
    return snapshot, recovery_bytes(module, DecalRequestCodecV1.canonical_record(request))


def bind_partitions(ledger, module, owner, regions, snapshot, request):
    """`module.bind_domain_partitions` of the records `snapshot` and `request` (their recovery bytes: `recovery_records`)."""

    from .backend import BackendOutcomeV1, DOMAIN_TOPOLOGY, NativeDomainRefused, _port_outcome

    snapshot, request = recovery_records(module, snapshot, request)
    try:
        return module.bind_domain_partitions(owner, regions, snapshot, request)
    except module.NATIVE_REFUSALS as exc:
        outcome, message = _port_outcome(module, exc), str(exc)
    except (ValueError, RuntimeError) as exc:
        outcome, message = BackendOutcomeV1.NATIVE_INTERNAL_ERROR, str(exc)
    detail = "bind_domain_partitions: " + message
    ledger.note_refusal(DOMAIN_TOPOLOGY, outcome, detail)
    raise NativeDomainRefused(outcome, detail)
