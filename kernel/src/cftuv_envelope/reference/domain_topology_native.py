"""Translate the snapshot and the binary PatchDomain result at the kernel ABI."""

from __future__ import annotations

import json

from ..backend import domain_topology_compute
from ..domain_preparation import geometry_for
from ..contracts.analysis import (
    BoundaryConstraintKind,
    BoundaryLoopConstraintTargetV1,
    ChainUseConstraintTargetV1,
    ChainUseOrientation,
    PhysicalEdgeSequenceConstraintTargetV1,
)
from ..contracts.metric import DevelopableBandChartCertificateV1
from ..ids import SourceFaceId, SourceVertexId
from .common import GeometryContext, ReferenceGeometryError, make_segment, source_vertex_certificate
from .contracts import ReferenceOutcome
from .domain_geometry import BlockingBoundarySegment, BoundaryRole, SparsePatchDomainGeometryV1
from .planar_types import PlanarLoop, point_key
from .provenance import make_reference_provenance


def _ids(items):
    return [item.value for item in items]


def _optional_id(item):
    return None if item is None else item.value


def _constraint(item):
    target = item.target
    if isinstance(target, PhysicalEdgeSequenceConstraintTargetV1):
        kind, ids = "EDGES", _ids(target.ordered_physical_edge_ids)
    elif isinstance(target, ChainUseConstraintTargetV1):
        kind, ids = "USE", [target.chain_use_id.value]
    elif isinstance(target, BoundaryLoopConstraintTargetV1):
        kind, ids = "LOOP", [target.boundary_loop_id.value]
    else:
        kind, ids = "OTHER", []
    return {
        "id": item.boundary_constraint_id.value, "domain": item.patch_domain_id.value,
        "barrier": item.constraint_kind is BoundaryConstraintKind.PHYSICAL_DOMAIN_BARRIER,
        "kind": kind, "ids": ids,
    }


def _band(certificate):
    if type(certificate) is not DevelopableBandChartCertificateV1:
        return None
    return {
        "support": sorted(_ids(certificate.support_triangle_ids)),
        "sides": [{
            "edge": side.physical_edge_id.value, "start": side.start_vertex_id.value,
            "end": side.end_vertex_id.value, "role": side.role.value, "use_id": _optional_id(side.chain_use_id),
        } for side in certificate.strip_boundary],
    }


def _snapshot_facts(context, *, resident_points=False, resident_supports=False):
    snapshot = context.snapshot
    surface = snapshot.surface_ir
    facts = {
        "domain": context.compilation.plan_key.patch_domain_id.value,
        "owner_patch": context.compilation.owner_patch_id.value,
        "uses": {u.chain_use_id.value: {
            "domain": u.patch_domain_id.value, "chain": u.physical_chain_id.value,
            "loop_id": _optional_id(u.boundary_loop_id), "reverse": u.orientation is ChainUseOrientation.B_START_TO_END,
        } for u in snapshot.chain_uses},
        "loops": {loop.boundary_loop_id.value: {
            "domain": loop.patch_domain_id.value, "kind": loop.kind.value, "uses": _ids(loop.ordered_chain_use_ids),
        } for loop in snapshot.boundary_loops},
        "constraints": sorted((_constraint(item) for item in snapshot.boundary_constraints), key=lambda row: row["id"]),
        "triangles": sorted([t.triangle_id.value, t.source_face_id.value] for t in surface.surface_triangles),
        "band": _band(context.frame.planarity_certificate),
    }
    if not resident_supports:
        facts["edges"] = {e.edge_id.value: [e.vertex_a_id.value, e.vertex_b_id.value] for e in surface.source_edges}
        facts["chains"] = {c.physical_chain_id.value: {
            "vertices": _ids(c.ordered_source_vertex_ids), "edges": _ids(c.ordered_physical_edge_ids),
            "closed": c.is_closed, "lineage": sorted(_ids(c.source_lineage)),
        } for c in snapshot.physical_chains}
        facts["faces"] = sorted([f.face_id.value, f.patch_id.value] for f in surface.source_faces)
    if not resident_points:
        facts["points"] = {key.value: point_key(point) for key, point in context.points_by_id.items()}
    return facts


def _value(geometry):
    return geometry


class NativePatchDomain:
    """Keep topology on its Rust owner until a consumer asks for the Python geometry.

    PREPARATION_PICKLES_AS_VALUES_V1: a pickle carries the projected geometry (`SparsePatchDomainGeometryV1`), not the owner.
    """

    def __reduce__(self):
        return _value, (self.project_geometry(),)

    def __init__(self, owner, domain_id, region_id, points):
        self.native_region_owner = owner
        self.native_region_id = region_id
        self.patch_domain_id = domain_id
        self._points = points.copy()
        self._geometry = None

    def project_geometry(self):
        if self._geometry is None:
            response = json.loads(self.native_region_owner.topology_response())
            self._geometry = _project_geometry(self.patch_domain_id, self._points, response["geometry"])
        return self._geometry

    def __getattr__(self, name):
        if name.startswith("__") or not hasattr(SparsePatchDomainGeometryV1, name):
            raise AttributeError(name)
        return getattr(self.project_geometry(), name)

    def __eq__(self, other):
        if self is other:
            return True
        if isinstance(other, NativePatchDomain):
            other = other.project_geometry()
        return self.project_geometry() == other

    def __hash__(self):
        return hash(self.project_geometry())


def build_native_domain(context: GeometryContext) -> SparsePatchDomainGeometryV1 | NativePatchDomain:
    geometry = geometry_for(context.compilation, context.frame)
    resident = (
        geometry is not None
        and context.compilation.evaluation_geometry_binding is not None
        and context.compilation.evaluation_geometry_binding is geometry.validated
        and context.points_by_id == geometry.points
        and context.snapshot is geometry.snapshot
    )
    supports = geometry.support_bindings.get(context._density_bounded()) if resident else None
    facts = _snapshot_facts(context, resident_points=resident, resident_supports=supports is not None)
    owner = supports if supports is not None else geometry.receipt if resident else None
    # set-derived lists are sorted in `_snapshot_facts` and the keys here: the same bytes under any `PYTHONHASHSEED` (PREPARED_DOMAIN_WIRE_V1)
    payload = domain_topology_compute(json.dumps(facts, separators=(",", ":"), sort_keys=True).encode("utf-8"), owner)
    domain_id = context.compilation.plan_key.patch_domain_id
    if not isinstance(payload, bytes):
        outcome, detail, outer_count, region_id = payload.topology_status()
        if outcome != "EXACT":
            raise ReferenceGeometryError(ReferenceOutcome(outcome), detail)
        if outer_count != 1:
            raise ReferenceGeometryError(ReferenceOutcome.REFERENCE_INPUT_CONTRACT_INVALID,
                                         "SparsePatchDomainGeometryV1 requires exactly one connected outer loop")
        return NativePatchDomain(payload, domain_id, region_id, context.points_by_id)
    response = json.loads(payload)
    if response["outcome"] != "EXACT":
        raise ReferenceGeometryError(ReferenceOutcome(response["outcome"]), response["detail"])

    return _project_geometry(domain_id, context.points_by_id, response["geometry"])


def _project_geometry(domain_id, points, result):

    def segment(item):
        start, end = SourceVertexId(item["start"]), SourceVertexId(item["end"])
        supports, constraints = frozenset({item["support"]}), frozenset(item["constraints"])
        provenance = make_reference_provenance(
            support_ids=supports, boundary_constraint_ids=constraints, patch_domain_ids=frozenset({domain_id.value}),
            physical_edge_ids=frozenset({item["edge"]}), physical_chain_ids=frozenset(item["chains"]),
            boundary_loop_ids=frozenset(item["loops"]), chain_use_ids=frozenset(item["uses"]),
            lineage_ids=frozenset(item["lineage"]),
        )
        return make_segment(
            item["id"], points[start], points[end], support_ids=supports, provenance=provenance,
            start_certificates=frozenset({source_vertex_certificate(start)}),
            end_certificates=frozenset({source_vertex_certificate(end)}), boundary_constraint_ids=constraints,
        )

    def loop(item):
        return PlanarLoop(item["id"], tuple(segment(edge) for edge in item["segments"]))

    return SparsePatchDomainGeometryV1(
        patch_domain_id=domain_id,
        outer_loops=tuple(loop(item) for item in result["outer"]),
        hole_loops=tuple(loop(item) for item in result["holes"]),
        explicit_barriers=tuple(
            BlockingBoundarySegment(segment(item), BoundaryRole.EXPLICIT_BARRIER) for item in result["barriers"]
        ),
        source_face_contributor_ids=frozenset(SourceFaceId(item) for item in result["contributors"]),
        _outer_concavity=tuple(
            frozenset(point_key(points[SourceVertexId(vertex)]) for vertex in item["concave"]) for item in result["outer"]
        ),
    )
