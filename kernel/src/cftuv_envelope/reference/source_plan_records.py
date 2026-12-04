"""Records crossing the structural source-plan / angular-geometry boundary."""

from dataclasses import dataclass, field

from ..contracts.analysis import CornerRelationV1, OrientedOwnerSectorV1
from ..ids import (
    ChainUseId,
    CornerSeedId,
    EnvelopeSpecId,
    FrontComponentId,
    LineageId,
    SelectionCertificateId,
)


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


@dataclass(slots=True)
class SourceDeclarations:
    seeds: set = field(default_factory=set)
    components: set = field(default_factory=set)
    specs: set = field(default_factory=set)
    provenance: dict = field(default_factory=dict)
    selections: set = field(default_factory=set)
    restorations: set = field(default_factory=set)
    treatments: set = field(default_factory=set)
