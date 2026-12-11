"""Read the geometry records returned by the full-check Rust COMMIT operation."""

from __future__ import annotations

import json
import pickle
import struct
import zlib
from dataclasses import dataclass
from decimal import Decimal
from functools import lru_cache

from .envelope_production_result import HEAVY_COMPRESSION_LEVEL, MATERIALIZED, PICKLE_PROTOCOL
from .envelope_view_bytes import TICK_ANSWER_FIELD


_MAGIC = b"CFCB\x01"
_LENGTH = struct.Struct("<I")


def _header(data: bytes):
    """Read the identity, five dispatch laws and body extent without instantiating records."""
    if type(data) is not bytes or not data.startswith(_MAGIC):
        raise ValueError("NATIVE_COMMIT_ROWS_MISSING")
    offset = len(_MAGIC)
    labels = []
    for _ in range(8):
        size, = _LENGTH.unpack_from(data, offset)
        offset += _LENGTH.size
        end = offset + size
        if end > len(data):
            raise ValueError("NATIVE_COMMIT_HEADER_TRUNCATED")
        labels.append(data[offset:end].decode("utf8"))
        offset = end
    size, = _LENGTH.unpack_from(data, offset)
    offset += _LENGTH.size
    if size < 2 or offset + size != len(data) or data[offset] != ord("[") or data[-1] != ord("]"):
        raise ValueError("NATIVE_COMMIT_ROWS_INCOMPLETE")
    return tuple(labels), offset


@dataclass(frozen=True)
class _CommitRows:
    data: bytes
    material: str

    def __reduce__(self):
        # The standard heavy pickle unpacks directly to (GeometryBatchV1, vertex_normals).
        return unpack_rows, (self.data, self.material)


def unpack_rows(data: bytes, material_id: str):
    """Decode CFCB v1 to the public kernel contracts using only the bytes in the pickle."""
    from cftuv_envelope import ids
    from cftuv_envelope.canonical import PENDING_SEMANTIC_DIGEST
    from cftuv_envelope.contracts import geometry_batch as g
    from cftuv_envelope.contracts.envelopes import StationModelId
    from cftuv_envelope.numeric import LocalCoordinateV1, LocalPoint3V1, UvPoint2V1
    from cftuv_envelope.outcomes import NamedOutcome

    labels, offset = _header(data)
    revision, request, domain, _, uv_policy, *_ = labels
    vertices, faces, stations, regions, boundaries, interfaces, diagnostics, normals = json.loads(data[offset:])
    material = ids.MaterialId(material_id)

    def provenance(row):
        source_faces, edges, uses, lineages = row
        return g.GeometryProvenanceV1(
            frozenset(map(ids.SourceFaceId, source_faces)), frozenset(map(ids.PhysicalEdgeId, edges)),
            frozenset(map(ids.ChainUseId, uses)), frozenset(map(ids.LineageId, lineages)),
        )

    def face(row):
        face_id, keys, uvs, region, claim, origin = row
        cycle = tuple(map(ids.VertexKey, keys))
        return g.GeometryFaceV1(
            ids.GeometryFaceId(face_id), cycle,
            tuple(g.GeometryUvFactV1(key, UvPoint2V1(*uv)) for key, uv in zip(cycle, uvs, strict=True)),
            ids.SemanticRegionId(region), ids.OwnershipClaimId(claim), provenance(origin), material,
        )

    # Contract versions are part of this format version, including the UV policy in the header.
    versions = (g.GEOMETRY_BATCH_SCHEMA_V1, "cftuv.envelope.materializer.v1", f"cftuv.envelope.uv_policy.{uv_policy}")
    batch = g.GeometryBatchV1(
        schema_version=g.GEOMETRY_BATCH_SCHEMA_V1,
        source_revision=ids.SourceRevision(revision), decal_request_id=ids.DecalRequestId(request),
        patch_domain_id=ids.PatchDomainId(domain),
        vertices=frozenset(
            g.GeometryVertexV1(ids.VertexKey(key), LocalPoint3V1(*xyz), ids.SemanticLocationId(location), provenance(origin))
            for key, xyz, location, origin in vertices
        ),
        faces=tuple(map(face, faces)),
        station_facts=frozenset(
            g.GeometryStationFactV1(
                ids.GeometryStationFactId(station), ids.VertexKey(key), ids.SemanticRegionId(region),
                ids.OwnershipClaimId(claim), LocalCoordinateV1(Decimal(s)), LocalCoordinateV1(Decimal(r)),
                StationModelId(model), frozenset(map(ids.LineageId, lineages)),
            ) for station, key, region, claim, s, r, model, lineages in stations
        ),
        semantic_regions=frozenset(
            g.GeometrySemanticRegionV1(ids.SemanticRegionId(region), ids.OwnershipClaimId(claim), material, provenance(origin))
            for region, claim, origin in regions
        ),
        boundary_chains=frozenset(
            g.GeometryBoundaryChainV1(ids.SemanticBoundaryId(chain), tuple(map(ids.VertexKey, keys))) for chain, keys in boundaries
        ),
        interface_chains=frozenset(
            g.GeometryInterfaceChainV1(ids.SemanticInterfaceId(chain), tuple(map(ids.VertexKey, keys))) for chain, keys in interfaces
        ),
        diagnostics=frozenset(
            g.GeometryDiagnosticV1(ids.GeometryDiagnosticId(name), g.GeometryDiagnosticSeverity(severity),
                                   NamedOutcome(outcome), frozenset(map(ids.LineageId, lineages)))
            for name, severity, outcome, lineages in diagnostics
        ),
        contract_versions=frozenset(map(ids.ContractVersionId, versions)),
        semantic_digest=ids.SemanticDigestValue(PENDING_SEMANTIC_DIGEST),
    )
    return batch, tuple((key, tuple(xyz)) for key, xyz in normals)


@lru_cache(maxsize=64, typed=True)
def _effective_request_id(revision, base, density, stretch, reach, slide):
    from .envelope_request_export import _load_kernel, _typed_value
    from .envelope_request_policy import envelope_angular_policy, envelope_decal_request_id_value

    if type(base) is not str or not base:
        raise ValueError("NATIVE_COMMIT_REQUEST_UNBOUND")
    kernel, _ = _load_kernel(sympy_module=False)
    policy = envelope_angular_policy(kernel, density, stretch, reach, slide)
    # The explicit selection ID was computed by the current run's stage_domain_inputs.
    return envelope_decal_request_id_value(_typed_value, revision, (), base, policy)


def committed_result(thin, item, run, heavy, frame):
    """Bind one fully validated native result to the run and drop its process-local view handle."""
    from .envelope_request_policy import topology_chart_reach_cap
    from .envelope_tick_domain import frame_laws, patch_mismatch, tick_entry

    laws = frame_laws(run.alpha_text, run.uv_policy_id, run.topology_law, run.decal_offset)
    if (thin.patch_id, thin.domain_id) != (item.patch_id, item.domain_id):
        raise ValueError("NATIVE_COMMIT_DOMAIN_MISMATCH")
    if thin.outcome != MATERIALIZED or not thin.lean:
        raise ValueError("NATIVE_COMMIT_MATERIALIZED_ANSWER_REQUIRED")
    answer = tick_entry(thin)
    if frame is None or answer is None or answer.frame_id != frame.frame_id or frame.frame_id != run.frame_id or answer.laws != laws:
        raise ValueError("NATIVE_COMMIT_FRAME_MISMATCH")
    if thin.uv_policy_id != run.uv_policy_id or thin.decal_topology_law != run.topology_law:
        raise ValueError("NATIVE_COMMIT_POLICY_MISMATCH")
    if reason := patch_mismatch(thin, item.patch_id):
        raise ValueError(reason)
    labels, _ = _header(heavy)
    if item.inputs is None:
        raise ValueError("NATIVE_COMMIT_REQUEST_UNBOUND")
    request = item.inputs[1]
    topology = run.topology_export
    expected = _effective_request_id(
        run.revision, run.request_id, run.density, getattr(topology, "developable_stretch_budget", None),
        topology_chart_reach_cap(topology), getattr(topology, "silhouette_uv_slide", None),
    )
    if request.decal_request_id.value != expected:
        raise ValueError("NATIVE_COMMIT_REQUEST_MISMATCH")
    if labels != (run.revision, expected, item.domain_id, *laws):
        raise ValueError("NATIVE_COMMIT_ROWS_MISMATCH")
    material = request.material_policy_id.value
    if type(material) is not str or not material.strip() or material != item.prepared.commit_material:
        raise ValueError("NATIVE_COMMIT_MATERIAL_MISMATCH")
    view = answer.view_bytes()
    if not view:
        raise ValueError("NATIVE_COMMIT_VIEW_MISSING")
    result = thin.with_changes(lean=False)
    state = vars(result)
    state.pop(TICK_ANSWER_FIELD)
    packed = pickle.dumps(_CommitRows(heavy, material), protocol=PICKLE_PROTOCOL)
    state.update(view_bytes=view, heavy=zlib.compress(packed, HEAVY_COMPRESSION_LEVEL))
    return result
