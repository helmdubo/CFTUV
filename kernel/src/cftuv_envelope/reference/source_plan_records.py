"""Records crossing the structural source-plan / angular-geometry boundary."""

from dataclasses import dataclass, field

from .._canonical_angle import CanonicalAngleRestorationV1
from ..contracts.analysis import CornerRelationV1, OrientedOwnerSectorV1
from ..contracts.envelopes import (
    AdmissibilityUpperBound,
    AngularRegressionFixtureId,
    HuberDensitySelectionIntervalCertificateV1,
    MinimalityLowerBound,
    SelectionIntervalCertificateV1,
    SelectionLaw,
)
from ..ids import (
    ChainUseId,
    CornerSeedId,
    EnvelopeSpecId,
    FrontComponentId,
    LineageId,
    SelectionCertificateId,
)


@dataclass(frozen=True, slots=True)
class ResolvedAngularProfileSelection:
    hidden_count: int
    selection_law: SelectionLaw
    minimality_lower_bound: MinimalityLowerBound
    admissibility_upper_bound: AdmissibilityUpperBound
    interval_certificate: (
        SelectionIntervalCertificateV1 | HuberDensitySelectionIntervalCertificateV1
    )
    regression_fixture_id: AngularRegressionFixtureId | None
    canonical_restoration: CanonicalAngleRestorationV1 | None


@dataclass(frozen=True, slots=True)
class AngularSource:
    relation: CornerRelationV1
    sector: OrientedOwnerSectorV1
    selection_id: SelectionCertificateId
    seed_id: CornerSeedId
    spec_id: EnvelopeSpecId
    uses: tuple[ChainUseId, ...]
    components: tuple[FrontComponentId, ...]
    lineage: frozenset[LineageId]
    edges: frozenset[str]
    profile: ResolvedAngularProfileSelection | None = None


@dataclass(slots=True)
class SourceDeclarations:
    seeds: set = field(default_factory=set)
    components: set = field(default_factory=set)
    specs: set = field(default_factory=set)
    provenance: dict = field(default_factory=dict)
    selections: set = field(default_factory=set)
    restorations: set = field(default_factory=set)
    treatments: set = field(default_factory=set)
