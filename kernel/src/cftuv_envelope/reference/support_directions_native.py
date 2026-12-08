"""Project exact support segments from the domain's native source and evaluation charts."""

import json
from decimal import Decimal
from fractions import Fraction
from functools import lru_cache

from .._lazy_sympy import sp

from ..backend import BackendOutcomeV1, NativeDomainRefused
from ..contracts.analysis import CertifiedPlanarSupportDirectionV1
from ..contracts.metric import CertifiedAffineSupportDirectionV2
from ..ids import PhysicalEdgeId, SourceVertexId
from .common import ReferenceGeometryError, SourceSupportSegment
from .contracts import ReferenceOutcome
from .density_vectors import _density_runtime_vector
from .planar_types import ExactPlanarVector
from .provenance import make_reference_provenance, merge_provenance


def _ratio(value):
    if not hasattr(value, "numerator"):
        value = Fraction(value)
    return (str(Decimal(value.numerator)), str(Decimal(value.denominator)))


def _declarations(snapshot):
    result = {}
    for sector in sorted(snapshot.angular_owner_sectors, key=lambda item: item.owner_sector_id.value):
        for side in (sector.incoming_support_ref, sector.outgoing_support_ref):
            payload = side.direction_payload
            if not isinstance(payload, (CertifiedPlanarSupportDirectionV1, CertifiedAffineSupportDirectionV2)):
                continue
            metric = payload.reference_metric_id.value if isinstance(payload, CertifiedAffineSupportDirectionV2) else None
            v = payload.direction_in_domain
            result.setdefault(side.chain_use_id.value, []).append({"metric": metric, "vector": [_ratio(v.x), _ratio(v.y)]})
    return result


def _chart_ends(context):
    result = []
    if context._ring_cut() is not None:
        for edge in sorted(context.snapshot.surface_ir.source_edges, key=lambda item: item.edge_id.value):
            for start, end in ((edge.vertex_a_id, edge.vertex_b_id), (edge.vertex_b_id, edge.vertex_a_id)):
                a, b = context.chart_ends_of(start, end)
                if (a, b) != (start, end):
                    result.append([start.value, end.value, a.value, b.value])
    return result


def _facts(context):
    surface = context.snapshot.surface_ir
    return {
        "domain": context.compilation.plan_key.patch_domain_id.value,
        "owner_patch": context.compilation.owner_patch_id.value,
        "orientation_sign": context.metric.owner_orientation_sign,
        "metric_id": context.frame.reference_metric_id.value,
        "edges": {e.edge_id.value: [e.vertex_a_id.value, e.vertex_b_id.value] for e in surface.source_edges},
        "faces": [{"id": f.face_id.value, "patch": f.patch_id.value, "edges": [e.value for e in f.edge_cycle],
                   "vertices": [v.value for v in context.chart_cycle_of(f)]} for f in sorted(surface.source_faces, key=lambda item: item.face_id.value)],
        "chart_ends": _chart_ends(context),
        "declarations": _declarations(context.snapshot),
        "density": context._density_bounded(),
    }


def _rational(pair):
    return sp.Rational(int(Decimal(pair[0])), int(Decimal(pair[1])))


def _unit(wire, density, tangent_squared=None):
    from .symbolic_backend import SymbolicBackendV1, backend_mode

    if not density and backend_mode() is SymbolicBackendV1.SHADOW:
        return _project_unit(wire, density, tangent_squared)
    return _cached_unit(tuple(map(tuple, wire)), density, None if tangent_squared is None else tuple(tangent_squared))


def _project_unit(wire, density, tangent_squared):
    x, y, q = map(_rational, wire)
    if tangent_squared is not None:
        # ExactScalar text includes the two radicals of a face normal derived from a unit tangent.
        previous = _rational(tangent_squared)
        length = sp.sqrt(previous)
        x, y, q = x / length, y / length, q / previous
    denominator = sp.sqrt(q)
    vector = _density_runtime_vector if density else ExactPlanarVector.from_values
    return vector(x / denominator, y / denominator)


# The wire triples are complete exact operands. A worker reads the same vectors on both
# charts, in adjacent domains, and on restored preparations. Keep only a bounded working set.
_cached_unit = lru_cache(maxsize=256)(_project_unit)


def _call(owner, operation, *args):
    method = getattr(owner, operation, None)
    if method is None:
        raise NativeDomainRefused(BackendOutcomeV1.NATIVE_PORT_STALE, f"missing support operation {operation}")
    try:
        return method(*args)
    except (RuntimeError, ValueError) as exc:
        raise NativeDomainRefused(BackendOutcomeV1.NATIVE_INTERNAL_ERROR, f"{operation}: {exc}") from exc


_SLOTS = {name: SourceSupportSegment.__dict__[name] for name in SourceSupportSegment.__slots__}


def _projected(name):
    slot = _SLOTS[name]

    def read(self):
        try:
            return slot.__get__(self, ResidentSupportSegment)
        except AttributeError:
            row, density = self._wire
            if name == "tangent":
                value = _unit(row["tangent"], density)
            else:
                value = _unit(row["normal"], density, row["tangent"][2] if row["face_normal"] else None)
            slot.__set__(self, value)
            return value

    return property(read, slot.__set__)


class ResidentSupportSegment(SourceSupportSegment):
    """A support segment of a resident chart whose unit vectors become SymPy only when read (ARRIVAL_LAWS_NATIVE_V1).

    Ids, points and provenance are the reference's, built at once; `tangent` and `owner_normal` are `_unit` of the Rust wire
    triples, projected on the first read and kept. Consumers that read the same numbers in Rust (the arrival laws) never ask.
    A copy or a pickle carries the projected values as a plain `SourceSupportSegment`.
    """

    __slots__ = ("_wire",)
    tangent = _projected("tangent")
    owner_normal = _projected("owner_normal")

    def __reduce__(self):
        return SourceSupportSegment, tuple(getattr(self, name) for name in SourceSupportSegment.__slots__)

    def __eq__(self, other):  # equal to the plain segment of the same values, as the eager projection was
        if not isinstance(other, SourceSupportSegment):
            return NotImplemented
        return all(getattr(self, name) == getattr(other, name) for name in SourceSupportSegment.__slots__)

    __hash__ = SourceSupportSegment.__hash__


def _project(context, row, use_id, component, base, density):
    edge = row["edge"]
    support = row["support"]
    a, b = SourceVertexId(row["chart_start"]), SourceVertexId(row["chart_end"])
    fields = dict(
        chain_use_id=use_id, physical_edge_id=PhysicalEdgeId(edge),
        source_vertex_start_id=SourceVertexId(row["start"]), source_vertex_end_id=SourceVertexId(row["end"]),
        chart_start_id=a, chart_end_id=b, start=context.points_by_id[a], end=context.points_by_id[b],
        support_id=support, front_component_id=component,
        provenance=merge_provenance(base, make_reference_provenance(
            support_ids=frozenset({support}), physical_edge_ids=frozenset({edge}), source_face_ids=frozenset(row["faces"]),
        )),
    )
    segment = object.__new__(ResidentSupportSegment)
    for name, value in fields.items():
        _SLOTS[name].__set__(segment, value)
    object.__setattr__(segment, "_wire", (row, density))
    return segment


def _response(owner, operation, *args):
    reply = json.loads(_call(owner, operation, *args))
    if reply["outcome"] == "REFUSED":
        if reply["code"] == "ValueError":
            raise ValueError(reply["detail"])
        if reply["code"] == "KeyError":
            raise KeyError(SourceVertexId(reply["detail"]))
        if reply["code"] == "IndexError":
            raise IndexError(reply["detail"])
        raise ReferenceGeometryError(ReferenceOutcome(reply["code"]), reply["detail"])
    if reply["outcome"] != "EXACT":
        raise ValueError("DOMAIN_SUPPORT_DIRECTIONS_RESPONSE_INVALID")
    return reply


def _no_view():
    return None


class SupportView:
    """The support directions of one resident chart, read from its Rust owner (`geometry.receipt`) of this process.

    PREPARATION_PICKLES_AS_VALUES_V1: a pickle carries no view (`None`): the owner lives in this process only, and a preparation
    without a view takes the reference path (`domain_preparation.resident_resolution`) with the same answer.
    """

    def __init__(self, geometry, compilation, metric, points):
        self.geometry = geometry
        self.compilation = compilation
        self.metric = metric
        self.points = points

    def __reduce__(self):
        return _no_view, ()

    def matches(self, context, use_id, chain_use, chain):
        current = context.compilation
        binding = current.evaluation_geometry_binding
        original = self.compilation.evaluation_geometry_binding
        chart_matches = binding is original or (
            original is not None and binding is not None and binding is self.geometry.validated
        )
        return (
            chart_matches and self.geometry.matches(current, context.frame)
            and context.snapshot is self.geometry.snapshot and self.metric is context.metric
            and current.owner_patch_id == self.geometry.owner_patch_id
            and chain_use.patch_domain_id == current.plan_key.patch_domain_id
            and chain_use.owner_patch_id == current.owner_patch_id
            and chain_use.chain_use_id == use_id and chain.physical_chain_id == chain_use.physical_chain_id
            and self.points == context.points_by_id
            and chain_use in context.snapshot.chain_uses and chain in context.snapshot.physical_chains
        )

    def segments(self, context, use_id, component, base):
        density = context._density_bounded()
        source = context.compilation.evaluation_geometry_binding is None
        key = density, source, use_id, component, base
        cached = self.geometry.support_segments.get(key)
        if cached is not None:
            return cached
        owner = self.owner(context)
        reply = _response(owner, "segments", use_id.value, source)
        projected = tuple(_project(context, row, use_id, component, base, density) for row in reply["segments"])
        self.geometry.support_segments[key] = projected
        return projected

    def owner(self, context):
        density = context._density_bounded()
        owner = self.geometry.support_bindings.get(density)
        if owner is None:
            # the snapshot's sets are iterated in id order in `_facts` and the keys sorted here: the same bytes under any `PYTHONHASHSEED`
            facts = json.dumps(_facts(context), separators=(",", ":"), sort_keys=True).encode()
            owner = _call(self.geometry.receipt, "prepare_supports", facts)
            self.geometry.support_bindings[density] = owner
        return owner
