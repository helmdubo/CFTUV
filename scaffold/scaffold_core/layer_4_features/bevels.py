"""
Layer: 4 - Features

Rules:
- The bevel kinds BEVEL_STRIP / BEVEL_JUNCTION (G0 DD-54), as plain functions;
  build.py assembles them into the FeatureSnapshot.
- Read Layers 0-3 read-only; never write Layer 3 (G0 DD-25) and never import
  Layer 5.
- The bevel rule reads Layer 0 face marks and face/edge incidence, Layer 1
  patches, chains and uses, and Layer 3 quad ladders and PatchAdjacency;
  no position, length, normal, world axis, UV or island.
"""

from __future__ import annotations

from collections import defaultdict

from scaffold_core.core.diagnostics import Diagnostic, DiagnosticSeverity
from scaffold_core.ids import PatchId, SourceEdgeId, SourceFaceId
from scaffold_core.layer_0_source.marks import SourceFaceStrength
from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import SurfaceModel
from scaffold_core.layer_1_topology.queries import patch_chains_in_loop
from scaffold_core.layer_3_relations.model import (
    DihedralKind,
    PatchQuadLadderReading,
    RelationSnapshot,
)
from scaffold_core.layer_4_features.bevel_boundaries import open_slots, strip_boundary
from scaffold_core.layer_4_features.model import (
    BevelCornerKind,
    BevelEvidenceSource,
    BevelInstance,
    BevelJunctionContact,
    BoundBevelRole,
    FeatureInstanceStatus,
    FeatureKind,
    FeatureSuppressionReason,
)


# ---------------------------------------------------------------- BEVEL rule
#
# A patch is a bevel by the role bound to it or, by Rule A, by the marks of
# its faces. Any other patch gets no record: the mesh alone makes no bevel.
#
# Known limit of Rule A (behaviour by design): a marked strip whose end lies
# on an unbevelled face (a partial bevel, e.g. only the vertical edges of a
# pillar chamfered, its caps STRONG or unmarked) fits no reading, and so do
# marked strips whose junction faces are unmarked: such a strip is kept as a
# bevel strip with no direction (reading None) and a diagnostic.

BEVEL_FACE_MARKS = frozenset((SourceFaceStrength.MEDIUM, SourceFaceStrength.WEAK))
BEVEL_UNRESOLVED_CODE = "FEATURE_BEVEL_STRIP_READING_UNRESOLVED"
UNRESOLVED_NO_LADDER = "no quad ladder relation"
UNRESOLVED_NO_READING_FITS_MARKS = "no ladder reading fits the marks"
UNRESOLVED_TWO_READINGS_FIT_MARKS = "two ladder readings fit the marks"

# What lies across a boundary edge of a patch (_BevelMesh.across).
ACROSS_BORDER = "border"  # no other face: the mesh border
ACROSS_SELF = "self"  # the patch's own face, across a seam
ACROSS_PATCH = "patch"  # exactly one face, of one other patch
ACROSS_SEVERAL = "several"  # a non-manifold edge


def bevel_instances(
    topology: SurfaceModel,
    relations: RelationSnapshot,
    source: SourceMeshSnapshot | None,
    bound_roles: tuple[BoundBevelRole, ...] = (),
) -> tuple[tuple[BevelInstance, ...], tuple[Diagnostic, ...]]:
    """Bevel strips and junctions by mark (Rule A) or by a bound role, in patch order."""

    if source is None:
        return (), ()
    mesh = _BevelMesh(topology, relations, source)
    bound = {role.patch_id: role for role in bound_roles}
    found: dict[PatchId, tuple[BevelInstance, str | None]] = {}
    for patch_id in mesh.patch_ids:
        marks = {mesh.mark(face_id) for face_id in topology.patches[patch_id].source_face_ids}
        role = bound.get(patch_id)
        if role is not None:
            if marks != {None}:
                raise ValueError(f"BEVEL_BIND_DUPLICATE_SOURCE {patch_id}")
            record = (_bevel_record(patch_id, FeatureKind.BEVEL_JUNCTION, role.source)
                      if role.reading_index is None and role.boundary is None
                      else _strip_record(mesh, patch_id, role.source, role.reading_index, role.boundary))
            found[patch_id] = record, None
            continue
        by_mark = _bevel_by_mark(mesh, patch_id, marks)
        if by_mark is not None:
            found[patch_id] = by_mark

    accepted_strips = {
        patch_id: record
        for patch_id, (record, _note) in found.items()
        if record.kind is FeatureKind.BEVEL_STRIP and record.status is FeatureInstanceStatus.ACCEPTED
    }
    records = []
    diagnostics = []
    for patch_id in mesh.patch_ids:
        if patch_id not in found:
            continue
        record, note = found[patch_id]
        if record.kind is FeatureKind.BEVEL_JUNCTION and record.status is FeatureInstanceStatus.ACCEPTED:
            record = _with_junction_contacts(mesh, record, accepted_strips)
        records.append(record)
        if note is not None:
            diagnostics.append(
                Diagnostic(
                    code=BEVEL_UNRESOLVED_CODE,
                    severity=DiagnosticSeverity.WARNING,
                    message=f"Bevel strip {patch_id}: ladder direction unresolved ({note}).",
                    source="layer_4_features.bevel_instances",
                    entity_ids=(str(patch_id),),
                    evidence={"reason": note, "source": record.source.value},
                )
            )
    return tuple(records), tuple(diagnostics)


def _bevel_by_mark(mesh, patch_id: PatchId, marks: set) -> tuple[BevelInstance, str | None] | None:
    """Rule A: all MEDIUM is a strip, all WEAK a junction; mixed bevel marks are suppressed."""

    bevel_marks = marks & BEVEL_FACE_MARKS
    if not bevel_marks:
        return None  # STRONG or unmarked faces only: not a bevel
    kind = FeatureKind.BEVEL_STRIP if SourceFaceStrength.MEDIUM in bevel_marks else FeatureKind.BEVEL_JUNCTION
    reason = None
    if marks - BEVEL_FACE_MARKS:
        reason = FeatureSuppressionReason.BEVEL_NOT_ISOLATED
    elif len(bevel_marks) == 2:
        reason = FeatureSuppressionReason.BEVEL_STRIP_AND_JUNCTION_FACES
    if reason is not None:
        return _bevel_record(patch_id, kind, BevelEvidenceSource.SOURCE_MARK, reason=reason), None
    if kind is FeatureKind.BEVEL_JUNCTION:
        return _bevel_record(patch_id, kind, BevelEvidenceSource.SOURCE_MARK), None
    relation = mesh.ladders.get(patch_id)
    if relation is None:
        boundary = _marked_perimeter(mesh, patch_id)
        if boundary:
            return _strip_record(mesh, patch_id, BevelEvidenceSource.SOURCE_MARK, None, boundary), UNRESOLVED_NO_LADDER
        return _bevel_record(patch_id, kind, BevelEvidenceSource.SOURCE_MARK), UNRESOLVED_NO_LADDER
    fitting = [index for index, reading in enumerate(relation.readings) if mesh.fits_marks(reading)]
    if len(fitting) != 1:
        note = UNRESOLVED_NO_READING_FITS_MARKS if not fitting else UNRESOLVED_TWO_READINGS_FIT_MARKS
        return _bevel_record(patch_id, kind, BevelEvidenceSource.SOURCE_MARK), note
    return _strip_record(mesh, patch_id, BevelEvidenceSource.SOURCE_MARK, fitting[0]), None


def _marked_perimeter(mesh, patch_id):
    """A MEDIUM patch can retain its two marked or free ends without a ladder."""
    top = mesh.topology
    patch = top.patches[patch_id]
    if len(patch.loop_ids) != 1:
        return None
    uses = patch_chains_in_loop(top, patch.loop_ids[0])
    if len(uses) != 4:
        return None
    support = []
    for use in uses:
        labels = set()
        for edge in top.chains[use.chain_id].source_edge_ids:
            kind, other = mesh.across(patch_id, edge)
            if kind not in (ACROSS_PATCH, ACROSS_BORDER):
                return None
            labels.update(mesh.mark(f) not in BEVEL_FACE_MARKS for f in mesh.faces_of_edge[edge]
                          if mesh.patch_of_face[f] == other)
            if kind == ACROSS_BORDER:
                labels.add(False)
        if len(labels) != 1:
            return None
        support.append(labels.pop())
    if support == [False, True, False, True]:
        uses = uses[1:] + uses[:1]
    elif support != [True, False, True, False]:
        return None
    return strip_boundary(top, mesh.source, patch, open_slots(top, uses))


def _bevel_record(patch_id, kind, source, *, reason=None) -> BevelInstance:
    name = "bevel_strip" if kind is FeatureKind.BEVEL_STRIP else "bevel_junction"
    return BevelInstance(
        id=f"feature_instance:{name}:{patch_id}",
        kind=kind,
        patch_id=patch_id,
        status=FeatureInstanceStatus.ACCEPTED if reason is None else FeatureInstanceStatus.SUPPRESSED,
        source=source,
        suppression_reason=reason,
    )


def _strip_record(mesh, patch_id: PatchId, source: BevelEvidenceSource, reading_index: int | None,
                  boundary=None) -> BevelInstance:
    """Only a chosen quad reading supplies columns. Both kinds of evidence supply sides."""

    reading = boundary or mesh.ladders[patch_id].readings[reading_index]
    rail_a = mesh.neighbour_patches(patch_id, reading.rail_a_source_edge_ids)
    rail_b = mesh.neighbour_patches(patch_id, reading.rail_b_source_edge_ids)
    base = _bevel_record(patch_id, FeatureKind.BEVEL_STRIP, source)
    return BevelInstance(
        id=base.id,
        kind=base.kind,
        patch_id=patch_id,
        status=base.status,
        source=source,
        reading_index=reading_index,
        faces_per_column=reading.faces_per_column if boundary is None else None,
        is_closed=reading.is_closed,
        rail_a_patch_chain_ids=reading.rail_a_patch_chain_ids,
        rail_b_patch_chain_ids=reading.rail_b_patch_chain_ids,
        end_a_patch_chain_ids=reading.end_a_patch_chain_ids,
        end_b_patch_chain_ids=reading.end_b_patch_chain_ids,
        rail_a_neighbour_patch_ids=rail_a,
        rail_b_neighbour_patch_ids=rail_b,
        corner_kind=mesh.corner_kind(
            reading.rail_a_patch_chain_ids + reading.rail_b_patch_chain_ids,
            set(rail_a) | set(rail_b),
        ),
    )


def _with_junction_contacts(mesh, record: BevelInstance, accepted_strips: dict) -> BevelInstance:
    """The accepted bevel strips met along each boundary loop in loop order.

    By mark a rail of a strip's chosen reading has no bevel-marked face
    across, so a contact is on an end of the reading.
    """

    contacts: list[BevelJunctionContact] = []
    for loop_edges in mesh.loop_edges(record.patch_id):
        loop_contacts: list[BevelJunctionContact] = []
        for edge_id in loop_edges:
            kind, other = mesh.across(record.patch_id, edge_id)
            if kind == ACROSS_PATCH and other in accepted_strips:
                contact = BevelJunctionContact(other)
                if not loop_contacts or loop_contacts[-1] != contact:
                    loop_contacts.append(contact)
        if len(loop_contacts) > 1 and loop_contacts[0] == loop_contacts[-1]:
            loop_contacts.pop()
        contacts.extend(loop_contacts)
    return BevelInstance(
        id=record.id,
        kind=record.kind,
        patch_id=record.patch_id,
        status=record.status,
        source=record.source,
        joined_strips=tuple(contacts),
    )


class _BevelMesh:
    """Face/edge incidence of the model's faces for the bevel rule; a short-lived working set, not a record."""

    def __init__(self, topology: SurfaceModel, relations: RelationSnapshot, source: SourceMeshSnapshot):
        self.topology = topology
        self.source = source
        self.patch_ids = tuple(sorted(topology.patches, key=str))
        self.ladders = {relation.patch_id: relation for relation in relations.patch_quad_ladder_relations}
        self.patch_of_face: dict[SourceFaceId, PatchId] = {}
        self.faces_of_edge: dict[SourceEdgeId, list[SourceFaceId]] = defaultdict(list)
        for patch_id in self.patch_ids:
            for face_id in topology.patches[patch_id].source_face_ids:
                self.patch_of_face[face_id] = patch_id
                face = source.faces.get(face_id)
                for edge_id in face.edge_ids if face is not None else ():
                    self.faces_of_edge[edge_id].append(face_id)
        self.adjacencies_by_use = defaultdict(list)
        for adjacency in relations.patch_adjacencies.values():
            self.adjacencies_by_use[adjacency.first_patch_chain_id].append((adjacency, adjacency.second_patch_id))
            self.adjacencies_by_use[adjacency.second_patch_chain_id].append((adjacency, adjacency.first_patch_id))

    def mark(self, face_id: SourceFaceId) -> SourceFaceStrength | None:
        face = self.source.faces.get(face_id)
        return face.face_strength if face is not None else None

    def loop_edges(self, patch_id: PatchId) -> list[list[SourceEdgeId]]:
        """Per boundary loop, its source edges in loop order (each use walked in its direction)."""

        out = []
        for loop_id in self.topology.patches[patch_id].loop_ids:
            uses = sorted(
                (self.topology.patch_chains[use_id] for use_id in self.topology.loops[loop_id].patch_chain_ids),
                key=lambda use: use.position_in_loop,
            )
            edges: list[SourceEdgeId] = []
            for use in uses:
                chain_edges = list(self.topology.chains[use.chain_id].source_edge_ids)
                edges.extend(reversed(chain_edges) if use.orientation_sign < 0 else chain_edges)
            out.append(edges)
        return out

    def across(self, patch_id: PatchId, edge_id: SourceEdgeId) -> tuple[str, PatchId | None]:
        """What lies across boundary edge edge_id of the patch."""

        faces = self.faces_of_edge.get(edge_id, ())
        own = [face_id for face_id in faces if self.patch_of_face[face_id] == patch_id]
        other = [face_id for face_id in faces if self.patch_of_face[face_id] != patch_id]
        if not other:
            return (ACROSS_SELF, None) if len(own) >= 2 else (ACROSS_BORDER, None)
        if len(other) == 1 and len(own) == 1:
            return ACROSS_PATCH, self.patch_of_face[other[0]]
        return ACROSS_SEVERAL, None

    def neighbour_patches(self, patch_id: PatchId, edge_ids) -> tuple[PatchId, ...]:
        seen: dict[PatchId, None] = {}
        for edge_id in edge_ids:
            kind, other = self.across(patch_id, edge_id)
            if kind == ACROSS_PATCH:
                seen.setdefault(other, None)
        return tuple(seen)

    def fits_marks(self, reading: PatchQuadLadderReading) -> bool:
        """No rail edge has a bevel-marked face across; every end edge has one, or no face (mesh border)."""

        for column, rail_a, rail_b in zip(reading.columns, reading.rail_a_source_edge_ids, reading.rail_b_source_edge_ids):
            for face_id, edge_id in ((column[0], rail_a), (column[-1], rail_b)):
                if any(self.mark(other) in BEVEL_FACE_MARKS for other in self._faces_across(face_id, edge_id)):
                    return False
        if reading.is_closed:
            return True
        first, last = reading.columns[0], reading.columns[-1]
        for faces, edges in ((first, reading.end_a_source_edge_ids), (last, reading.end_b_source_edge_ids)):
            for face_id, edge_id in zip(faces, edges):
                across = self._faces_across(face_id, edge_id)
                if across and not any(self.mark(other) in BEVEL_FACE_MARKS for other in across):
                    return False
        return True

    def _faces_across(self, face_id: SourceFaceId, edge_id: SourceEdgeId) -> list[SourceFaceId]:
        faces = list(self.faces_of_edge.get(edge_id, ()))
        if face_id in faces:
            faces.remove(face_id)
        return faces

    def corner_kind(self, rail_use_ids, rail_neighbours: set) -> BevelCornerKind:
        """CONVEX / CONCAVE from the rail seams' PatchAdjacency.dihedral_kind; COPLANAR and UNDEFINED ignored."""

        kinds = set()
        for use_id in rail_use_ids:
            for adjacency, other in self.adjacencies_by_use.get(use_id, ()):
                if other in rail_neighbours and adjacency.dihedral_kind in (DihedralKind.CONVEX, DihedralKind.CONCAVE):
                    kinds.add(adjacency.dihedral_kind)
        if len(kinds) == 2:
            return BevelCornerKind.MIXED
        if kinds == {DihedralKind.CONVEX}:
            return BevelCornerKind.CONVEX
        if kinds == {DihedralKind.CONCAVE}:
            return BevelCornerKind.CONCAVE
        return BevelCornerKind.UNDEFINED
