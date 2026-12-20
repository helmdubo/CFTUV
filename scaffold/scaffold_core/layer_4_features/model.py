"""
Layer: 4 - Features

Rules:
- Frozen feature model only: candidates, instances, declared forms, options.
- Candidates are evidence (G0 DD-15); suppressed instances are retained with
  their reason (DD-20).
- A DeclaredForm (G0 DD-18, DD-26, DD-50, DD-54) is the only channel into the Layer 5 solve. The relations it
  answers for are the sheet beside it; the measured relations stay as they are.
- No world axes, no H/V, no surface-role vocabulary.
- Bevel records (BevelInstance) are evidence for later user-option filters;
  Layer 5 never reads them.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

from scaffold_core.core.diagnostics import Diagnostic
from scaffold_core.layer_3_relations.model import PatchQuadLadderReading, RelationSnapshot
from scaffold_core.ids import BoundaryLoopId, ChainId, PatchChainId, PatchId, SourceEdgeId, SourceVertexId


class FeatureKind(str, Enum):
    STRIP = "STRIP"
    BEVEL_STRIP = "BEVEL_STRIP"
    BEVEL_JUNCTION = "BEVEL_JUNCTION"


class FeatureInstanceStatus(str, Enum):
    ACCEPTED = "ACCEPTED"
    SUPPRESSED = "SUPPRESSED"


class FeatureSuppressionReason(str, Enum):
    OPTION_OFF = "option off"
    RAIL_TRIANGLE = "straightening the rail would collapse a source triangle"
    BOUNDARY_RETURN = "internal return on an open boundary adds a side"
    ALREADY_RECTANGLE = "already a rectangle"
    LONG_SIDES_STRAIGHT = "long sides are straight on the surface"
    NO_RAIL_PAIR = "no curved opposite sides bend the same way (mirrored or unlike)"
    BEVEL_STRIP_AND_JUNCTION_FACES = "strip and junction faces in one patch"
    BEVEL_NOT_ISOLATED = "bevel faces not isolated by seams"


class BevelEvidenceSource(str, Enum):
    """Keep externally bound roles distinct from local marks and structural candidates."""

    SOURCE_MARK = "SOURCE_MARK"
    STRUCTURE = "STRUCTURE"
    BOUND_AUTHORED = "BOUND_AUTHORED"
    BOUND_INFERRED = "BOUND_INFERRED"
    SEAM_NETWORK = "SEAM_NETWORK"


@dataclass(frozen=True)
class BevelBoundary:
    """Ordered strip perimeter on existing uses, without assumptions about interior faces."""

    is_closed: bool
    rail_a_source_edge_ids: tuple[SourceEdgeId, ...]
    rail_b_source_edge_ids: tuple[SourceEdgeId, ...]
    end_a_source_edge_ids: tuple[SourceEdgeId, ...]
    end_b_source_edge_ids: tuple[SourceEdgeId, ...]
    rail_a_patch_chain_ids: tuple[PatchChainId, ...]
    rail_b_patch_chain_ids: tuple[PatchChainId, ...]
    end_a_patch_chain_ids: tuple[PatchChainId, ...]
    end_b_patch_chain_ids: tuple[PatchChainId, ...]
    profile_vertex_ids: tuple[tuple[SourceVertexId, ...], ...]

    @property
    def profile_edge_ids(self):
        return () if self.is_closed else (self.end_a_source_edge_ids, self.end_b_source_edge_ids)


@dataclass(frozen=True)
class BoundBevelRole:
    """A strip has a ladder reading or a verified perimeter. A junction has neither."""

    patch_id: PatchId
    reading_index: int | None
    source: BevelEvidenceSource
    boundary: BevelBoundary | None = None


class BevelCornerKind(str, Enum):
    """The corner a bevel strip replaces, from Layer 3 PatchAdjacency.dihedral_kind of its rail seams.

    CONVEX or CONCAVE when every non-coplanar rail seam agrees, MIXED when
    they disagree, UNDEFINED when none is convex or concave. PatchAdjacency
    uses the normals beside each physical edge of the seam.
    """

    CONVEX = "CONVEX"
    CONCAVE = "CONCAVE"
    MIXED = "MIXED"
    UNDEFINED = "UNDEFINED"


@dataclass(frozen=True)
class FeatureOptions:
    """straighten_strips (off by default) gives a strip with rails curved on the surface a declared form (form.py).

    A bevel strip by role or mark gets the same form; without the option nothing is straightened.
    """

    straighten_strips: bool = False


@dataclass(frozen=True)
class StripSection:
    """One oriented occurrence and its stations on the logical side."""

    patch_chain_id: PatchChainId
    chain_id: ChainId
    source_edge_ids: tuple[SourceEdgeId, ...]
    start: float
    end: float


@dataclass(frozen=True)
class StripSide:
    """A logical side, identified by its first occurrence in loop order."""

    patch_chain_id: PatchChainId
    chain_id: ChainId
    position_in_loop: int
    length: float  # Sum of 3D lengths of all sections.
    is_surface_line: bool  # Each section is a SURFACE_LINE, with proved straight contacts.
    # Layer 2 area vector of the Chain closed by its chord, as the use walks
    # the loop; None when that area is zero within rounding.
    chord_area_vector: tuple[float, float, float] | None = None
    sections: tuple[StripSection, ...] = ()
    contains_triangle: bool = False

    @property
    def patch_chain_ids(self):
        return tuple(s.patch_chain_id for s in self.sections) or (self.patch_chain_id,)


@dataclass(frozen=True)
class FeatureCandidate:
    """A structural pattern match; evidence, not a decision."""

    id: str
    kind: FeatureKind
    patch_id: PatchId
    loop_id: BoundaryLoopId
    sides: tuple[StripSide, ...]
    boundary_return_patch_chain_ids: tuple[PatchChainId, ...] = ()


@dataclass(frozen=True)
class FeatureInstance:
    """The resolver's verdict on one candidate."""

    id: str
    candidate_id: str
    kind: FeatureKind
    patch_id: PatchId
    status: FeatureInstanceStatus
    suppression_reason: FeatureSuppressionReason | None = None


@dataclass(frozen=True)
class WindowProfile:
    """Two open profiles across a perforated patch, both walked from rail A to rail B.

    Each rail lists the exterior support first, then whole supports of
    the same orientation on hole boundaries. The PatchChain carries the
    loop identity. The two profiles can have unequal lengths.
    """

    rail_a_patch_chain_ids: tuple[PatchChainId, ...]
    rail_b_patch_chain_ids: tuple[PatchChainId, ...]
    end_a_patch_chain_ids: tuple[PatchChainId, ...]
    end_b_patch_chain_ids: tuple[PatchChainId, ...]
    end_a_vertex_ids: tuple[SourceVertexId, ...]
    end_b_vertex_ids: tuple[SourceVertexId, ...]
    hole_loop_ids: tuple[BoundaryLoopId, ...]


@dataclass(frozen=True)
class Transition:
    """Conditional frame transport across whole supports, never a pin or join request."""

    id: str
    instance_id: str
    patch_id: PatchId
    patch_chain_ids: tuple[PatchChainId, ...]
    target_lengths: tuple[float, float]
    reading: PatchQuadLadderReading | WindowProfile
    rail_a_supports: tuple[PatchId, ...]
    rail_b_supports: tuple[PatchId, ...]
    origin: str


@dataclass(frozen=True)
class BevelJunctionContact:
    """One bevel strip a junction joins, at an end of the strip's chosen reading.

    A junction never lies across a rail of a strip's chosen reading (by
    mark a rail has no bevel-marked face across; by structure a rail edge
    breaks a junction), so a contact is always on an end.
    """

    strip_patch_id: PatchId


@dataclass(frozen=True)
class BevelInstance:
    """A patch that is a bevel strip or a bevel junction (or a bevel-marked patch that cannot be one).

    One record type for both kinds: they share id, status, reason and
    source, and a suppressed record names the kind its marks point to
    (BEVEL_STRIP when any face is MEDIUM, else BEVEL_JUNCTION). Strip
    sides come from a chosen ladder reading or verified perimeter. Only
    a ladder has reading_index and face columns. Junction fields: the accepted bevel strips
    met along the boundary loops in loop order, the other neighbour patches
    and whether a boundary edge lies on the mesh border. No position,
    length, normal or world axis is stored or read.
    """

    id: str
    kind: FeatureKind
    patch_id: PatchId
    status: FeatureInstanceStatus
    source: BevelEvidenceSource
    suppression_reason: FeatureSuppressionReason | None = None
    # bevel strip
    reading_index: int | None = None
    faces_per_column: int | None = None
    column_count: int | None = None
    is_closed: bool | None = None
    rail_a_patch_chain_ids: tuple[PatchChainId, ...] = ()
    rail_b_patch_chain_ids: tuple[PatchChainId, ...] = ()
    end_a_patch_chain_ids: tuple[PatchChainId, ...] = ()
    end_b_patch_chain_ids: tuple[PatchChainId, ...] = ()
    rail_a_neighbour_patch_ids: tuple[PatchId, ...] = ()
    rail_b_neighbour_patch_ids: tuple[PatchId, ...] = ()
    corner_kind: BevelCornerKind = BevelCornerKind.UNDEFINED
    # bevel junction
    joined_strips: tuple[BevelJunctionContact, ...] = ()
    other_neighbour_patch_ids: tuple[PatchId, ...] = ()
    touches_mesh_border: bool = False


@dataclass(frozen=True)
class DeclaredForm:
    """The two rails of a patch are straight and parallel on the sheet; the ends keep what they measure (form.py).

    rails: the uses of each rail in the walk of their loop, so the two are walked opposite ways.
    """

    patch_id: PatchId
    rails: tuple[tuple[PatchChainId, ...], tuple[PatchChainId, ...]]


@dataclass(frozen=True)
class FeatureSnapshot:
    options: FeatureOptions = FeatureOptions()
    candidates: tuple[FeatureCandidate, ...] = ()
    instances: tuple[FeatureInstance, ...] = ()
    forms: tuple[DeclaredForm, ...] = ()
    # The relations with the forms read into them, for the solver alone (form.sheet_relations); None without a form.
    sheet: RelationSnapshot | None = None
    bevels: tuple[BevelInstance, ...] = ()
    diagnostics: tuple[Diagnostic, ...] = ()
    # Transport is conditional on two supports. Standalone shape constraints remain separate.
    transitions: tuple[Transition, ...] = ()
