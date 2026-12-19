"""
Layer: 3 - Relations

Rules:
- Frozen derived relation dataclasses only.
- No topology or geometry mutation.
- No feature, runtime, solve, UV, API, UI, or Blender logic.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import TYPE_CHECKING, Mapping

from scaffold_core.core.diagnostics import Diagnostic
from scaffold_core.core.evidence import Evidence
from scaffold_core.ids import (
    BoundaryLoopId,
    ChainId,
    PatchChainId,
    PatchId,
    SourceEdgeId,
    SourceFaceId,
    SourceVertexId,
    VertexId,
)
from scaffold_core.layer_2_geometry.facts import Vector3

if TYPE_CHECKING:  # the lattice records live beside their builder, which reads this module
    from scaffold_core.layer_3_relations.line_lattice import MeshLattice


class DihedralKind(str, Enum):
    """Coarse signed dihedral classification for adjacent Patches."""

    UNDEFINED = "UNDEFINED"
    COPLANAR = "COPLANAR"
    CONVEX = "CONVEX"
    CONCAVE = "CONCAVE"


class AlignmentClassKind(str, Enum):
    """Conservative G3c2 alignment grouping kind."""

    LINEAR = "LINEAR"
    UNKNOWN = "UNKNOWN"


class PatchAxisSource(str, Enum):
    """Conservative G3c3 patch-axis selection source."""

    DUAL_ALIGNMENT = "DUAL_ALIGNMENT"
    SINGLE_ALIGNMENT = "SINGLE_ALIGNMENT"
    NO_ALIGNMENT = "NO_ALIGNMENT"


class PatchChainEndpointRole(str, Enum):
    """One end of a directional run in the walk of its use."""

    START = "START"
    END = "END"


@dataclass(frozen=True)
class SegmentDihedral:
    """Normals on the two uses and rotation around the first use's oriented edge."""

    source_edge_id: SourceEdgeId
    axis: Vector3
    first_normal: Vector3 | None
    second_normal: Vector3 | None
    signed_angle_radians: float | None
    angle_error_radians: float = 0.0


@dataclass(frozen=True)
class PatchAdjacency:
    id: str
    first_patch_id: PatchId
    second_patch_id: PatchId
    chain_id: ChainId
    first_patch_chain_id: PatchChainId
    second_patch_chain_id: PatchChainId
    shared_length: float
    signed_angle_radians: float
    dihedral_kind: DihedralKind
    segment_dihedrals: tuple[SegmentDihedral, ...] = ()
    dihedral_status: str = "UNMEASURED"


@dataclass(frozen=True)
class ChainDirectionalRun:
    id: str
    parent_chain_id: ChainId
    source_edge_ids: tuple[SourceEdgeId, ...]
    segment_indices: tuple[int, ...]
    start_source_vertex_id: SourceVertexId
    end_source_vertex_id: SourceVertexId
    length: float
    direction: Vector3
    is_closed: bool
    confidence: float
    evidence: tuple[Evidence, ...] = ()
    patch_chain_ids: tuple[PatchChainId, ...] = ()


@dataclass(frozen=True)
class PatchChainDirectionalEvidence:
    """Derived directional evidence for a PatchChain; not PatchChain identity."""

    id: str
    directional_run_id: str
    parent_chain_id: ChainId
    patch_chain_id: PatchChainId
    patch_id: PatchId
    loop_id: BoundaryLoopId
    position_in_loop: int
    orientation_sign: int
    source_edge_ids: tuple[SourceEdgeId, ...]
    segment_indices: tuple[int, ...]
    start_source_vertex_id: SourceVertexId
    end_source_vertex_id: SourceVertexId
    length: float
    direction: Vector3
    confidence: float
    evidence: tuple[Evidence, ...] = ()
    shape_kind: PatchChainShapeKind | None = None
    shape_relation_id: str | None = None


@dataclass(frozen=True)
class AlignmentClass:
    id: str
    member_directional_evidence_ids: tuple[str, ...]
    patch_ids: tuple[PatchId, ...]
    dominant_direction: Vector3
    kind: AlignmentClassKind
    confidence: float
    evidence: tuple[Evidence, ...] = ()


@dataclass(frozen=True)
class PatchAxes:
    patch_id: PatchId
    primary_alignment_class_id: str | None
    secondary_alignment_class_id: str | None
    primary_direction: Vector3
    secondary_direction: Vector3
    source: PatchAxisSource
    confidence: float
    evidence: tuple[Evidence, ...] = ()


@dataclass(frozen=True)
class LoopCorner:
    id: str
    patch_id: PatchId
    loop_id: BoundaryLoopId
    vertex_id: VertexId
    previous_patch_chain_id: PatchChainId
    next_patch_chain_id: PatchChainId
    position_in_loop: int
    evidence: tuple[Evidence, ...] = ()


@dataclass(frozen=True)
class RunEndpointJunction:
    """The ends of directional runs at one source vertex: a node of the lattice (G0 DD-56)."""

    id: str
    source_vertex_id: SourceVertexId
    incident_run_endpoint_occurrences: tuple[tuple[str, PatchChainEndpointRole], ...]


class PatchChainShapeKind(str, Enum):
    """Shape of one PatchChain piece on its own patch surface (evidence only)."""

    SURFACE_LINE = "SURFACE_LINE"
    SURFACE_CURVE = "SURFACE_CURVE"
    UNRESOLVED = "UNRESOLVED"


@dataclass(frozen=True)
class PatchChainShapeRelation:
    """Evidence-only shape record for one piece of one PatchChain use.

    A piece is a maximal part of the Chain between surface corners on this
    side. Chain refinement reads the intervals and carries the piece's
    identity and kind onto that use's directional evidence. Segment
    indices and source vertex ids follow the underlying Chain. On a closed
    walk the first interval can begin at a real corner or the cut.
    """

    id: str
    patch_chain_id: PatchChainId
    chain_id: ChainId
    patch_id: PatchId
    kind: PatchChainShapeKind
    segment_indices: tuple[int, ...]
    start_source_vertex_id: SourceVertexId
    end_source_vertex_id: SourceVertexId
    length: float
    surface_turn_max: float
    surface_turning_total: float
    tilt_min: float | None
    tilt_max: float | None
    is_planar: bool
    law_error_max: float
    confidence: float
    evidence: tuple[Evidence, ...] = ()
    # Interior fan turns and absolute angular error bounds in segment order.
    measured_turns: tuple[tuple[float, float], ...] = ()
    tangent_arc: bool = False
    # Rule C mark: a decision that shaped this piece (its kind, its line
    # precision, a corner or tangent arc that bounds it) lies within the
    # measurement error of its tolerance. The tolerance decided; no decision reads this.
    uncertain: bool = False


class RunCornerKind(str, Enum):
    """Interior angle class of two run ends meeting in one patch (evidence only)."""

    STRAIGHT = "STRAIGHT"
    RIGHT = "RIGHT"
    OTHER = "OTHER"


@dataclass(frozen=True)
class PatchChainSpan:
    """Runs on one surface piece, ordered along the parent use. Indices address the physical Chain."""

    segment_indices: tuple[int, ...]
    directional_evidence_ids: tuple[str, ...]
    kind: PatchChainShapeKind
    turn_after: RunCornerKind | None
    one_sided: bool
    # End vertices distinguish the directed side. The edge witnesses also
    # disambiguate two visits to the same vertex on a returning contour.
    endpoints: tuple[SourceVertexId, SourceVertexId] | None = None
    terminal_edges: tuple[SourceEdgeId, SourceEdgeId] | None = None
    # (surface turn, angular uncertainty) in physical Chain order on this interval.
    measured_turns: tuple[tuple[float, float], ...] = ()

    @property
    def key(self):
        """Scoped by occurrence. Independent of piece and directional run numbering."""
        return self.endpoints, self.terminal_edges


@dataclass(frozen=True)
class RunCornerRelation:
    """Evidence-only corner between two directional-run ends in one patch-use view.

    The END of a run and the START of the next run in the walk of their loop.
    interior_angle_sum is the angle of the patch's own face fan between them,
    with its Layer 2 error. It creates no family, crossing, rail or node.
    """

    id: str
    kind: RunCornerKind
    patch_id: PatchId
    source_vertex_id: SourceVertexId
    first_directional_evidence_id: str
    first_endpoint_role: PatchChainEndpointRole
    second_directional_evidence_id: str
    second_endpoint_role: PatchChainEndpointRole
    interior_angle_sum: float
    angle_error_radians: float
    confidence: float
    evidence: tuple[Evidence, ...] = ()
    # Rule C mark: the angle lies within its measurement error of the corner
    # tolerance, so rounding could change the kind. No decision reads this.
    uncertain: bool = False


@dataclass(frozen=True)
class RunBridgedCornerRelation:
    """Evidence-only right corner over a chamfer or a measured curved span.

    In one patch and loop the arriving run's END meets the bridge run's START
    and the bridge's END meets the leaving run's START, both at a
    RunCornerRelation of kind OTHER. A run is straight on the surface, so the
    boundary turns only at the two corners; interior_angle_sum is the angle
    the two corners make together (first + second - pi): within the DD-45
    tolerance of pi/2 (convex) or 3*pi/2 (reflex), as for a RIGHT corner.
    A curved bridge also includes all interior turns in the angle and names
    its runs in walk order. It sets no role and
    creates no family, crossing, rail or node.
    """

    id: str
    patch_id: PatchId
    arriving_directional_evidence_id: str
    bridge_directional_evidence_id: str | None
    leaving_directional_evidence_id: str
    arriving_corner_id: str
    leaving_corner_id: str
    arriving_interior_angle_sum: float
    leaving_interior_angle_sum: float
    interior_angle_sum: float
    confidence: float
    evidence: tuple[Evidence, ...] = ()
    bridge_path: tuple[str, ...] = ()


@dataclass(frozen=True)
class PatchQuadLadderReading:
    """One way to read an all-quad patch as a ladder of edge-ring columns.

    Pure topology: no position, length, normal or direction is read. Each
    column is an edge-ring walk across the patch from a rail A boundary edge
    to a rail B boundary edge (source faces in walk order, rail A first);
    every patch face lies in exactly one column and every column has
    faces_per_column faces. Consecutive columns share one whole profile line.
    profile_vertex_ids[i] runs from rail A vertex i to rail B vertex i over
    the profile edges profile_edge_ids[i] (faces_per_column edges); rail A
    edge i joins profile lines i and i + 1. An open reading has one more
    profile line than columns, and its first and last lines are the two ends;
    a closed reading (a ring) has one profile line per column and no ends.
    A profile line may be a closed walk: read along a ring cut by one full
    seam, each column runs around from one side of the seam to the other,
    so its profile lines start and end at the same source vertex.
    The patch_chain_ids name the uses each side lies on, in side order;
    shared_patch_chain_ids are uses that lie on more than one side.
    Which side is rail A or B, which end is end A or B, and where the
    columns start are id-based tie rules (patch face order, then source edge
    order) with no meaning of their own.
    """

    columns: tuple[tuple[SourceFaceId, ...], ...]
    faces_per_column: int
    is_closed: bool
    rail_a_source_edge_ids: tuple[SourceEdgeId, ...]
    rail_b_source_edge_ids: tuple[SourceEdgeId, ...]
    rail_a_patch_chain_ids: tuple[PatchChainId, ...]
    rail_b_patch_chain_ids: tuple[PatchChainId, ...]
    end_a_source_edge_ids: tuple[SourceEdgeId, ...]
    end_b_source_edge_ids: tuple[SourceEdgeId, ...]
    end_a_patch_chain_ids: tuple[PatchChainId, ...]
    end_b_patch_chain_ids: tuple[PatchChainId, ...]
    profile_vertex_ids: tuple[tuple[SourceVertexId, ...], ...]
    profile_edge_ids: tuple[tuple[SourceEdgeId, ...], ...]
    shared_patch_chain_ids: tuple[PatchChainId, ...]


@dataclass(frozen=True)
class PatchQuadLadderRelation:
    """Evidence-only ladder readings of one all-quad patch (zero, one or two).

    A patch whose faces are all quads may be crossed by edge-ring columns in
    up to two ways (a quad grid has two: across and along). All readings are
    kept, in a fixed order: more columns first, then by the first face of the
    first column, then by the first rail A edge (patch face order and source
    edge order). This order has no meaning: a tie in column count is decided
    by ids. Layer 3 does not choose a reading. Edge rings of the patch that
    close on themselves (an annulus read along its length) are never ladder
    columns. A Moebius ring has no closed
    reading (its columns cannot be oriented one way). Only patches with at
    least one reading get a record. It reads the Layer 0 faces of the patch
    (vertex cycles and edges) and Layer 1 chains and uses; it sets no role
    and reads no geometry.
    """

    id: str
    patch_id: PatchId
    face_count: int
    readings: tuple[PatchQuadLadderReading, ...]
    confidence: float
    evidence: tuple[Evidence, ...] = ()


@dataclass(frozen=True)
class RelationSnapshot:
    """The stored relations of Layer 3. The runs of the Chains are built in build_relation_snapshot and not stored:
    a run lives on as the directional evidence of its uses. The lattice of the mesh (G0 DD-56) is built once, last:
    the plan, the solver, the overlay and the inspection read that record."""

    patch_adjacencies: Mapping[str, PatchAdjacency] = field(default_factory=dict)
    patch_chain_directional_evidence: tuple[PatchChainDirectionalEvidence, ...] = ()
    loop_corners: tuple[LoopCorner, ...] = ()
    run_endpoint_junctions: tuple[RunEndpointJunction, ...] = ()
    run_corner_relations: tuple[RunCornerRelation, ...] = ()
    run_bridged_corner_relations: tuple[RunBridgedCornerRelation, ...] = ()
    alignment_classes: tuple[AlignmentClass, ...] = ()
    patch_axes: Mapping[PatchId, PatchAxes] = field(default_factory=dict)
    patch_chain_shape_relations: tuple[PatchChainShapeRelation, ...] = ()
    patch_quad_ladder_relations: tuple[PatchQuadLadderRelation, ...] = ()
    diagnostics: tuple[Diagnostic, ...] = ()
    patch_chain_spans: Mapping[PatchChainId, tuple[PatchChainSpan, ...]] = field(default_factory=dict)
    # The lattice of the mesh (G0 DD-56), built last from the records above and the Layer 0 source order;
    # None when the snapshot is built without the source.
    line_lattice: MeshLattice | None = None

