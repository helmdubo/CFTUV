"""The first native region consumer only needs the retained owner and its identifier."""

from cftuv_envelope.ids import PatchDomainId, SourceFaceId
from cftuv_envelope.reference.domain_topology_native import NativePatchDomain
from cftuv_envelope.reference.domain_geometry import SparsePatchDomainGeometryV1


def test_sparse_projection_is_deferred_and_shared_by_remaining_readers():
    class Owner:
        calls = 0

        def topology_response(self):
            self.calls += 1
            return b'{"geometry":{"outer":[],"holes":[],"barriers":[],"contributors":["f"]}}'

    domain_id = PatchDomainId("d")
    owner = Owner()
    domain = NativePatchDomain(owner, domain_id, "r", {})
    assert domain.patch_domain_id == domain_id
    assert domain.native_region_owner is owner
    assert domain.native_region_id == "r"
    assert not hasattr(domain, "unsupported_attribute")
    assert owner.calls == 0
    oracle = SparsePatchDomainGeometryV1(domain_id, (), (), (), frozenset({SourceFaceId("f")}))
    assert domain.source_face_contributor_ids == oracle.source_face_contributor_ids
    assert domain.sparse_segment_count == 0
    assert domain == oracle and oracle == domain and hash(domain) == hash(oracle)
    assert owner.calls == 1
