"""
Layer: pipeline

Rules:
- Owns debug/inspection orchestration for G1 pipeline data.
- May import layers.
- Does not contain topology, geometry, relation, feature, or runtime logic.
- Does not import Blender directly; Blender mesh reading stays in Layer 0.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
from math import fsum, pi, sin
from typing import Any

from scaffold_core.layer_0_source.snapshot import SourceMeshSnapshot
from scaffold_core.layer_1_topology.model import PatchChain, SurfaceModel
from scaffold_core.layer_1_topology.queries import patch_chain_vertices
from scaffold_core.layer_2_geometry.facts import GeometryFactSnapshot
from scaffold_core.layer_2_geometry.measures import EPSILON
from scaffold_core.layer_3_relations.chain_refinement import build_chain_directional_runs
from scaffold_core.layer_3_relations.line_lattice import MeshLattice, NodeDefect, edge_sides, walks
from scaffold_core.layer_3_relations.model import (
    PatchChainEndpointRole, PatchChainShapeKind, RelationSnapshot, RunCornerKind,
)
from scaffold_core.layer_3_relations.quad_ladders import is_ladder_quad
from scaffold_core.layer_3_relations.roundoff import in_tau
from scaffold_core.layer_4_features.model import FeatureInstanceStatus, FeatureKind, FeatureSnapshot
from scaffold_core.pipeline.bevel_binding import BevelBinding
from scaffold_core.layer_3_relations.chain_plane import oriented_segments
from scaffold_core.pipeline.chain_relations import chain_relations
from scaffold_core.pipeline.chain_structure import inspect_chain_structure
from scaffold_core.pipeline.compound_structures import compound_structures
from scaffold_core.pipeline.context import PipelineContext
from scaffold_core.pipeline.patch_traits import patch_traits


InspectionDict = dict[str, object]


def inspect_semantics(context, graph):
    """Reuse the pre-cut graph. The runtime only needs its structural sections."""
    relations = chain_relations(context, graph)
    traits = patch_traits(context, graph, relations)
    groups = tuple(compound_structures(context, graph, relations, traits))
    return relations, traits, groups


@dataclass(frozen=True)
class LatticeView:
    """The lattice of a mesh (G0 DD-56), the one the relation snapshot stores, as the overlay draws it.

    Display and inspection only: the patch lattices, the skeleton colouring, the conflicts and the node defects
    are read from mesh; ring_holonomy is that of each ring (ring_holonomy). Pairs of a node are shown as a count
    only.
    """

    mesh: MeshLattice
    ring_holonomy: tuple[tuple[float | None, float | None], ...] = ()

    @property
    def seed_line_ids(self) -> tuple[str, ...]:
        """The seed of each skeleton region: its strongest support's seed, group 0."""
        return tuple(region.seed_line_id for region in self.mesh.regions)

    @property
    def line_numbers(self) -> dict[str, int]:
        """The number of the line of the mesh each run lies on: the patch lines that go on through hinges share one."""
        following = {run: into for run, (into, _) in self.mesh.following.items()}
        runs = [run for lattice in self.mesh.patches for line in lattice.lines for run in line.run_ids]
        return {run: number for number, (ids, _) in enumerate(walks(runs, following)) for run in ids}

    @property
    def odd_cycle_runs(self) -> tuple[tuple[str, ...], ...]:
        """The runs of the relations of each witness cycle."""
        return tuple(tuple(dict.fromkeys(run for r in c.relations for run in (r.first_run_id, r.second_run_id)))
                     for c in self.mesh.odd_cycles)

    @property
    def ring_runs(self) -> tuple[tuple[str, ...], ...]:
        """The runs of the lines of each ring."""
        runs = {line.id: line.run_ids for lattice in self.mesh.patches for line in lattice.lines}
        return tuple(tuple(run for line in ring.line_ids for run in runs[line]) for ring in self.mesh.rings)

    @property
    def defects(self) -> tuple[NodeDefect, ...]:
        """The defects shown: present (by the corner tolerance) at a node of the skeleton, where at least two
        carrying relations between lines with a group meet. The mesh records a defect at every vertex on a
        patch boundary inside it; defects_total counts the present ones."""
        groups = self.mesh.group_by_run

        def carrying(node):
            return sum(r.carries and groups.get(r.first_run_id) is not None and groups.get(r.second_run_id) is not None
                       for r in self.mesh.node_relations.get(node, ()))

        return tuple(d for d in self.mesh.defects if d.present and d.node_id is not None and carrying(d.node_id) > 1)

    @property
    def defects_total(self) -> int:
        """The vertices on patch boundaries inside the mesh whose defect is present, shown or not."""
        return sum(d.present for d in self.mesh.defects)

    @property
    def node_pair_count(self) -> int:
        return sum(len(pairs) for pairs in self.mesh.node_relations.values())


def inspect_lattice(context, graph) -> LatticeView:
    """The lattice of the mesh by Layer 3: the one the relation snapshot stores (G0 DD-56), built from the
    relation records, the Layer 2 facts and the Layer 0 source order; it reads no
    drift, chord, quilt or solver frame. Only the holonomy of its rings is computed here, to be shown."""
    graph.require_topology(context)
    mesh = context.relation_snapshot.line_lattice
    if mesh is None:
        raise ValueError("LINE_LATTICE_REQUIRES_SOURCE")
    return LatticeView(mesh, ring_holonomy(context.relation_snapshot, mesh))


def ring_holonomy(relations, mesh) -> tuple[tuple[float | None, float | None], ...]:
    """Per ring of the lattice its rotation (radians) and its drift (a fraction of the perimeter): walked around
    by the lengths of its lines and turned at each relation by pi minus the angle of its closure (left of a run
    that arrives at the node, right of one that leaves it), the walk returns turned and shifted sideways by
    them. None where a relation has no closure or the ring no relation. Display only."""
    runs = {e.id: e for e in relations.patch_chain_directional_evidence}
    lines = {line.id: line for p in mesh.patches for line in p.lines}
    line_of = {run: line.id for line in lines.values() for run in line.run_ids}
    vertex_of = {junction.id: junction.source_vertex_id for junction in relations.run_endpoint_junctions}

    def walk(ring):
        pairs = [[line_of[run] for run in (r.first_run_id, r.second_run_id)] for r in ring.relations]
        if not pairs or any(r.closure is None for r in ring.relations):
            return None, None
        # It starts on the line its first and last relations share.
        current = next((line for line in pairs[-1] if line in pairs[0]), pairs[0][0])
        heading = y = perimeter = 0.
        for relation, pair in zip(ring.relations, pairs):
            arriving = runs[relation.first_run_id if pair[0] == current else relation.second_run_id]
            at = vertex_of[relation.node_id]
            if current not in pair or (arriving.end_source_vertex_id == at) == (arriving.start_source_vertex_id == at):
                return None, None
            length = lines[current].length
            y, perimeter = y + length * sin(heading), perimeter + length
            heading += (pi - relation.closure.angle) * (1 if arriving.end_source_vertex_id == at else -1)
            current = pair[1] if pair[0] == current else pair[0]
        return heading, y / perimeter

    return tuple(walk(ring) for ring in mesh.rings)


@dataclass(frozen=True)
class NodeMarker:
    """One node of the lattice as the Nodes layer of the overlay draws it, at its source vertex.

    kind: NODE a corner of a loop inside the mesh, BEND a junction of runs inside a Chain, BORDER either of them on
    the border of the mesh or of the selection. defect: 2 pi minus the face angles where the lattice shows a
    defect of the skeleton (LatticeView.defects), else None. turn: the turn of the border at a BORDER node, pi
    minus the face angles there (0 along a straight border of a flat sheet); None off the border and where the
    border passes the vertex more than once, which has no single turn.
    """

    source_vertex_id: str
    kind: str
    defect: float | None = None
    turn: float | None = None


def inspect_nodes(context, lattice: LatticeView) -> tuple[NodeMarker, ...]:
    """Every node of the lattice as the overlay draws it: the corners of the loops, then the junctions of runs inside
    a Chain, each once by source vertex. Display only."""
    relations, geometry = context.relation_snapshot, context.geometry_facts
    sides, ends = edge_sides(relations, geometry)
    border = Counter(v for edge, count in sides.items() if count == 1 for v in ends[edge])
    angles = defaultdict(list)
    for fan in geometry.local_face_fan_facts.values():
        angles[fan.source_vertex_id].append(fan.interior_angle_sum)
    defects = {d.source_vertex_id: d.defect for d in lattice.defects}
    vertices = context.topology_snapshot.vertices
    kinds = {v: "NODE" for v in sorted(v for c in relations.loop_corners for v in vertices[c.vertex_id].source_vertex_ids)}
    for junction in relations.run_endpoint_junctions:
        kinds.setdefault(junction.source_vertex_id, "BEND")
    return tuple(NodeMarker(v, "BORDER", turn=pi - fsum(angles[v]) if border[v] == 2 else None) if v in border
                 else NodeMarker(v, kind, defect=defects.get(v)) for v, kind in kinds.items())


@dataclass(frozen=True)
class UncertainView:
    """What rule C marks UNCERTAIN (LAT-3), as the edge slots the Structure Overlay draws.

    Display only: no decision reads a mark. Each item lists the (use, physical
    segment index) slots of one marked record. corners: the end segments of the
    two runs of a RunCornerRelation; pieces: the segments of a
    PatchChainShapeRelation; pairs: the segments of the two runs of a lattice
    relation, in a patch or at a node, each pair once; links: the end segments
    of the two uses a SurfaceLink joins.
    """

    corners: tuple[tuple[tuple[str, int], ...], ...] = ()
    pieces: tuple[tuple[tuple[str, int], ...], ...] = ()
    pairs: tuple[tuple[tuple[str, int], ...], ...] = ()
    links: tuple[tuple[tuple[str, int], ...], ...] = ()


def inspect_uncertain(context, graph, lattice: LatticeView | None = None) -> UncertainView:
    """The records rule C marks: corners and pieces of Layer 3, the pairs of the lattice (none without it) and the
    surface links of the drawn structure."""
    graph.require_topology(context)
    relations, chains = context.relation_snapshot, context.geometry_facts.chain_facts
    runs = {e.id: e for e in relations.patch_chain_directional_evidence}

    def end(run, role):
        e = runs[run]
        return e.patch_chain_id, e.segment_indices[0 if (role is PatchChainEndpointRole.START) == (
            e.orientation_sign > 0) else -1]

    def walk_end(use, last):
        return use.id, len(chains[use.chain_id].segments) - 1 if last == (use.orientation_sign > 0) else 0

    corners = tuple((end(c.first_directional_evidence_id, c.first_endpoint_role),
                     end(c.second_directional_evidence_id, c.second_endpoint_role))
                    for c in relations.run_corner_relations if c.uncertain)
    pieces = tuple(tuple((s.patch_chain_id, i) for i in s.segment_indices)
                   for s in relations.patch_chain_shape_relations if s.uncertain)
    mesh = lattice.mesh if lattice is not None else None
    paired = () if mesh is None else (*(r for p in mesh.patches for r in p.relations),
                                      *(r for pairs in mesh.node_relations.values() for r in pairs))
    marked = dict.fromkeys(tuple(sorted((r.first_run_id, r.second_run_id))) for r in paired if r.uncertain)
    pairs = tuple(tuple((runs[run].patch_chain_id, i) for run in pair for i in runs[run].segment_indices)
                  for pair in marked)
    links = tuple((walk_end(link.before, True), walk_end(link.after, False)) for link in graph.links if link.uncertain)
    return UncertainView(corners, pieces, pairs, links)


def _structure_report(context, graph):
    """Cross-reference patch, path and opening membership without duplicating G1."""
    top = context.topology_snapshot
    relations, traits, groups = inspect_semantics(context, graph)
    patches = {p.id: dict(faces=p.source_face_ids, loops=p.loop_ids, spines=[], openings=[], reveals=[],
                          traits=traits[p.id])
               for p in top.patches.values()}
    spines = []
    index = {}
    for i, spine in enumerate(graph.spines):
        for use, span in spine.portions():
            if span is None:
                index[use.id] = i
        for patch in dict.fromkeys(u.patch_id for u in spine.uses):
            patches[patch]["spines"].append(i)
        plane = spine.plane
        spines.append(dict(status=spine.status, uses=plane.use_ids, ribs=[u.id for u in spine.ribs],
                           member_intervals=[s.key if s else None for s in spine.member_spans],
                           rib_intervals=[s.key if s else None for s in spine.rib_spans],
                           deviations=[u.id for u in spine.deviations],
                           plane=plane.status, deviation=plane.deviation, roundoff=plane.roundoff,
                           plane_reason=plane.reason, straighten_candidate=spine.straighten_candidate))
    observations = []
    for i, item in enumerate(graph.openings):
        centers = [b.center for b in item.pair.belts if b.center is not None]
        if item.status == "THROUGH_OPENING":
            for center in centers:
                patches[center.patch_id]["openings"].append(i)
            for reveal in item.reveals:
                patches[reveal.id]["reveals"].append(i)
        observations.append(dict(status=item.status, centers=[loop.id for loop in centers],
                                 reveals=[p.id for p in item.reveals], sides=[(a.id, b.id) for a, b in item.sides]))
    return {
        "patches": patches,
        "compounds": [asdict(group) for group in groups],
        "uses": {u.id: dict(patch=u.patch_id, loop=u.loop_id, chain=u.chain_id, sign=u.orientation_sign,
                            edges=oriented_segments(top, context.geometry_facts, u)[0],
                            relations=asdict(relations[u.id]))
                 for u in top.patch_chains.values()},
        "loops": {s.loop.id: dict(uses=s.loop.patch_chain_ids, angles_radians=s.angles, lengths=s.lengths,
                                  angle_errors_radians=s.angle_errors, length_errors=s.length_errors,
                                  status=s.status, reason=s.reason, side_status=s.side_status,
                                  surface_lines=s.surface_lines,
                                  opposites=[(a.id, b.id) for a, b in s.opposites], rectangular=s.rectangular)
                  for s in graph.loops},
        "links": [dict(before=l.before.id, after=l.after.id, hinge=l.hinge, angle_radians=l.angle,
                       closure=_closure_to_dict(l.relation.closure if l.relation else None),
                       before_span=l.before_span.key if l.before_span else None,
                       after_span=l.after_span.key if l.after_span else None,
                       status=l.status,
                       plane=l.plane.status, goes_on=l.goes_on)
                  for l in graph.links],
        "spines": spines,
        "opposite_spines": [(index[a.uses[0].id], index[b.uses[0].id]) for a, b in graph.opposite_spines],
        "spine_sections": [dict(first=s.first.id, second=s.second.id, start=s.start.id, end=s.end.id)
                           for s in graph.spine_sections],
        "opening_observations": observations,
    }


def _lattice_counts(mesh: MeshLattice | None) -> InspectionDict:
    """The size of the stored lattice (G0 DD-56) in a relation summary."""
    if mesh is None:
        return {}
    kinds: dict[str, int] = {}
    for relations in mesh.node_relations.values():
        for relation in relations:
            kinds[relation.kind.value] = kinds.get(relation.kind.value, 0) + 1
    return {
        "lattice_line_count": sum(len(p.lines) for p in mesh.patches),
        "lattice_node_relation_kind_counts": dict(sorted(kinds.items())),
        "lattice_region_count": len(mesh.regions),
        "lattice_ring_count": len(mesh.rings),
        "lattice_defect_count": len(mesh.defects),
    }


def _closure_to_dict(closure) -> InspectionDict | None:
    """Why a pair closes or not: its angle on the chords of its runs and the residual in units of tau, levered."""
    return None if closure is None else {
        "angle": closure.angle, "residual_tau": in_tau(closure.residual), "lever": closure.lever,
        "exact": closure.exact, "uncertain": closure.uncertain,
    }


def _lattice_relation_to_dict(relation) -> InspectionDict:
    return {
        "kind": relation.kind.value, "first_run_id": relation.first_run_id, "second_run_id": relation.second_run_id,
        "angle": relation.angle, "angle_kind": None if relation.angle_kind is None else relation.angle_kind.value,
        "carries": relation.carries,
        "hinge_chain_id": None if relation.hinge_chain_id is None else str(relation.hinge_chain_id),
        "node_id": relation.node_id, "uncertain": relation.uncertain, "closure": _closure_to_dict(relation.closure),
    }


def _lattice_to_dict(mesh: MeshLattice | None) -> InspectionDict | None:
    """The stored lattice (G0 DD-56) in a full dump: lines per patch, node relations, rings and regions."""
    if mesh is None:
        return None
    return {
        "patches": [{
            "patch_id": str(p.patch_id),
            "lines": [{"id": line.id, "run_ids": list(line.run_ids), "length": line.length, "group": line.group,
                       "closed": line.closed} for line in p.lines],
            "supports": [{"seed_line_id": s.seed_line_id, "line_ids": list(s.line_ids), "uncertain": s.uncertain}
                         for s in p.supports],
        } for p in mesh.patches],
        "node_relations": {node: [_lattice_relation_to_dict(r) for r in relations]
                           for node, relations in sorted(mesh.node_relations.items())},
        "rings": [{"line_ids": list(ring.line_ids), "uncertain": ring.uncertain} for ring in mesh.rings],
        "regions": [{"seed_line_id": region.seed_line_id, "uncertain": region.uncertain} for region in mesh.regions],
    }


def inspect_pipeline_context(
    context: PipelineContext, detail: str = "compact", *, binding: BevelBinding | None = None,
) -> InspectionDict:
    """Return JSON-serializable inspection data for available pipeline snapshots."""

    report: InspectionDict = {}
    if detail == "structure":
        report["structure"] = _structure_report(context, inspect_chain_structure(context, binding))
    if context.topology_snapshot is not None and detail == "full":
        report.update(topology_tree_to_dict(context.topology_snapshot, context.source_snapshot))
    if context.geometry_facts is not None:
        report["geometry"] = geometry_summary_to_dict(context.geometry_facts, detail=detail)
    relations = context.relation_snapshot
    if relations is not None and context.topology_snapshot is not None and context.geometry_facts is not None:
        runs = build_chain_directional_runs(
            context.topology_snapshot, context.geometry_facts, relations.patch_chain_shape_relations)
        report["relations"] = relation_summary_to_dict(relations, runs, detail=detail)
        if context.source_snapshot is not None:
            report["relations"].update(_quad_ladder_absence_counts(context))
    if context.source_snapshot is not None:
        face_strength_counts = _face_strength_counts(context.source_snapshot)
        if face_strength_counts:
            report["source_face_strength_counts"] = face_strength_counts
    if context.feature_snapshot is not None:
        report["features"] = feature_summary_to_dict(context.feature_snapshot)
    if context.filter_snapshot is not None and detail == "full":
        report["patch_classes"] = [asdict(c) for c in context.filter_snapshot.patch_classes]
    if context.pass_timings:
        report["pass_timings"] = [
            {"name": timing.name, "elapsed_seconds": timing.elapsed_seconds}
            for timing in context.pass_timings
        ]
    report["diagnostics"] = _diagnostics_to_list(context)
    return report


def feature_summary_to_dict(features: FeatureSnapshot) -> InspectionDict:
    """Pass 2 counts: candidates, accepted and suppressed instances by reason, constraints."""

    suppressed: dict[str, int] = {}
    for instance in features.instances:
        if instance.suppression_reason is not None:
            key = instance.suppression_reason.value
            suppressed[key] = suppressed.get(key, 0) + 1
    return {
        "options": {
            "straighten_strips": features.options.straighten_strips,
            "straighten_bevel_strips": features.options.straighten_bevel_strips,
        },
        "candidate_count": len(features.candidates),
        "accepted_count": sum(
            1 for instance in features.instances if instance.status is FeatureInstanceStatus.ACCEPTED
        ),
        "suppressed_by_reason": dict(sorted(suppressed.items())),
        "constraint_count": len(features.constraints),
        "constraints": [
            {
                "id": constraint.id,
                "kind": constraint.kind.value,
                "patch_id": str(constraint.patch_id),
                "patch_chain_ids": [str(pc_id) for pc_id in constraint.patch_chain_ids],
                "target_lengths": list(constraint.target_lengths),
            }
            for constraint in features.constraints
        ],
        "bevels": _bevel_counts(features),
    }


def _bevel_counts(features: FeatureSnapshot) -> InspectionDict:
    """Bevel records by kind, source and status or reason; strips without a chosen reading; corner kinds."""

    by_kind: dict[str, dict[str, int]] = {}
    unresolved = 0
    corners: dict[str, int] = {}
    for record in features.bevels:
        status = record.suppression_reason.value if record.suppression_reason is not None else record.status.value
        row = by_kind.setdefault(record.kind.value, {})
        key = f"{record.source.value} {status}"
        row[key] = row.get(key, 0) + 1
        if record.status is FeatureInstanceStatus.ACCEPTED and record.kind is FeatureKind.BEVEL_STRIP:
            corners[record.corner_kind.value] = corners.get(record.corner_kind.value, 0) + 1
            if record.reading_index is None:
                unresolved += 1
    return {
        "record_count": len(features.bevels),
        "by_kind": {kind: dict(sorted(row.items())) for kind, row in sorted(by_kind.items())},
        "unresolved_strip_readings": unresolved,
        "strip_corner_kinds": dict(sorted(corners.items())),
    }


def topology_tree_to_dict(
    model: SurfaceModel,
    source: SourceMeshSnapshot | None = None,
) -> InspectionDict:
    """Return nested SurfaceModel -> Shell -> Patch -> Loop -> PatchChain data."""

    return {
        "surface_model": {
            "id": str(model.id),
            "shells": [
                {
                    "id": str(shell.id),
                    "patches": [
                        _patch_to_dict(model, patch_id, source)
                        for patch_id in sorted(shell.patch_ids, key=str)
                    ],
                }
                for shell in sorted(model.shells.values(), key=lambda item: str(item.id))
            ],
        }
    }


def geometry_summary_to_dict(geometry: GeometryFactSnapshot, detail: str = "compact") -> InspectionDict:
    """Return compact geometry fact summary."""

    summary: InspectionDict = {
        "patch_count": len(geometry.patch_facts),
        "chain_count": len(geometry.chain_facts),
        "vertex_count": len(geometry.vertex_facts),
        "local_face_fan_count": len(geometry.local_face_fan_facts),
        "patch_chain_fact_count": len(geometry.patch_chain_facts),
    }
    if detail != "full":
        return summary
    summary.update({
        "patches": [
            {
                "id": str(facts.patch_id),
                "area": facts.area,
                "normal": list(facts.normal),
                "centroid": list(facts.centroid),
            }
            for facts in sorted(geometry.patch_facts.values(), key=lambda item: str(item.patch_id))
        ],
        "chains": [
            {
                "id": str(facts.chain_id),
                "length": facts.length,
                "chord_length": facts.chord_length,
                "shape_hint": str(facts.shape_hint.value),
                "plane_normal": list(facts.plane_normal) if facts.plane_normal is not None else None,
                "plane_deviation": facts.plane_deviation,
                "chord_deviation": facts.chord_deviation,
                "is_closed": facts.chord_length <= EPSILON,
                "source_vertex_run": [
                    str(source_vertex_id)
                    for source_vertex_id in facts.source_vertex_run
                ],
                "segments": [
                    {
                        "source_edge_id": str(segment.source_edge_id),
                        "segment_index": segment.segment_index,
                        "start_source_vertex_id": str(segment.start_source_vertex_id),
                        "end_source_vertex_id": str(segment.end_source_vertex_id),
                        "length": segment.length,
                        "direction": list(segment.direction),
                    }
                    for segment in facts.segments
                ],
            }
            for facts in sorted(geometry.chain_facts.values(), key=lambda item: str(item.chain_id))
        ],
        "vertices": [
            {
                "id": str(facts.vertex_id),
                "position": list(facts.position),
                "interior_angle_sum": facts.interior_angle_sum,
                "angle_defect": facts.angle_defect,
                "is_boundary": facts.is_boundary,
            }
            for facts in sorted(geometry.vertex_facts.values(), key=lambda item: str(item.vertex_id))
        ],
        "local_face_fans": [
            _local_face_fan_to_dict(facts)
            for facts in sorted(geometry.local_face_fan_facts.values(), key=lambda item: item.id)
        ],
    })
    return summary


def relation_summary_to_dict(
    relations: RelationSnapshot, chain_directional_runs, detail: str = "compact",
) -> InspectionDict:
    """Return compact relation snapshot summary. chain_directional_runs: the runs of the Chains, which the
    snapshot does not store."""

    summary: InspectionDict = {
        "patch_adjacency_count": len(relations.patch_adjacencies),
        "chain_directional_run_count": len(chain_directional_runs),
        "patch_chain_directional_evidence_count": len(relations.patch_chain_directional_evidence),
        "alignment_class_count": len(relations.alignment_classes),
        "patch_axes_count": len(relations.patch_axes),
        "loop_corner_count": len(relations.loop_corners),
        "patch_chain_shape_relation_count": len(relations.patch_chain_shape_relations),
        "patch_chain_shape_kind_counts": _patch_chain_shape_kind_counts(relations),
        "run_corner_relation_count": len(relations.run_corner_relations),
        "run_corner_kind_counts": _run_corner_kind_counts(relations),
        "run_bridged_corner_relation_count": len(relations.run_bridged_corner_relations),
        "patch_quad_ladder_relation_count": len(relations.patch_quad_ladder_relations),
        "patch_quad_ladder_two_reading_count": sum(
            1 for relation in relations.patch_quad_ladder_relations if len(relation.readings) == 2
        ),
        "patch_quad_ladder_closed_count": sum(
            1
            for relation in relations.patch_quad_ladder_relations
            if any(reading.is_closed for reading in relation.readings)
        ),
        **_lattice_counts(relations.line_lattice),
    }
    if detail != "full":
        return summary
    summary.update({
        "line_lattice": _lattice_to_dict(relations.line_lattice),
        "patch_chain_shape_relations": [
            _patch_chain_shape_relation_to_dict(relation)
            for relation in sorted(relations.patch_chain_shape_relations, key=lambda item: item.id)
        ],
        "patch_adjacencies": [
            {
                "id": adjacency.id,
                "first_patch_id": str(adjacency.first_patch_id),
                "second_patch_id": str(adjacency.second_patch_id),
                "chain_id": str(adjacency.chain_id),
                "dihedral_kind": str(adjacency.dihedral_kind.value),
                "dihedral_status": adjacency.dihedral_status,
                "signed_angle_radians": adjacency.signed_angle_radians,
                "segment_dihedrals": [asdict(s) for s in adjacency.segment_dihedrals],
            }
            for adjacency in sorted(relations.patch_adjacencies.values(), key=lambda item: item.id)
        ],
        "chain_directional_runs": [
            {
                "id": run.id,
                "parent_chain_id": str(run.parent_chain_id),
                "source_edge_ids": [str(source_edge_id) for source_edge_id in run.source_edge_ids],
                "segment_indices": list(run.segment_indices),
                "start_source_vertex_id": str(run.start_source_vertex_id),
                "end_source_vertex_id": str(run.end_source_vertex_id),
                "length": run.length,
                "direction": list(run.direction),
                "is_closed": run.is_closed,
                "confidence": run.confidence,
            }
            for run in sorted(
                chain_directional_runs,
                key=lambda item: item.id,
            )
        ],
        "patch_chain_directional_evidence": [
            {
                "id": directional_evidence.id,
                "directional_run_id": directional_evidence.directional_run_id,
                "parent_chain_id": str(directional_evidence.parent_chain_id),
                "patch_chain_id": str(directional_evidence.patch_chain_id),
                "patch_id": str(directional_evidence.patch_id),
                "loop_id": str(directional_evidence.loop_id),
                "position_in_loop": directional_evidence.position_in_loop,
                "orientation_sign": directional_evidence.orientation_sign,
                "source_edge_ids": [str(source_edge_id) for source_edge_id in directional_evidence.source_edge_ids],
                "segment_indices": list(directional_evidence.segment_indices),
                "start_source_vertex_id": str(directional_evidence.start_source_vertex_id),
                "end_source_vertex_id": str(directional_evidence.end_source_vertex_id),
                "length": directional_evidence.length,
                "direction": list(directional_evidence.direction),
                "confidence": directional_evidence.confidence,
            }
            for directional_evidence in sorted(
                relations.patch_chain_directional_evidence,
                key=lambda item: item.id,
            )
        ],
        "alignment_classes": [
            {
                "id": alignment_class.id,
                "kind": str(alignment_class.kind.value),
                "member_directional_evidence_ids": list(alignment_class.member_directional_evidence_ids),
                "patch_ids": [str(patch_id) for patch_id in alignment_class.patch_ids],
                "dominant_direction": list(alignment_class.dominant_direction),
                "confidence": alignment_class.confidence,
            }
            for alignment_class in sorted(
                relations.alignment_classes,
                key=lambda item: item.id,
            )
        ],
        "loop_corners": [
            _loop_corner_to_dict(corner)
            for corner in sorted(relations.loop_corners, key=lambda item: item.id)
        ],
        "run_endpoint_junction_count": len(relations.run_endpoint_junctions),
        "run_endpoint_junctions": [
            _run_endpoint_junction_to_dict(junction)
            for junction in sorted(relations.run_endpoint_junctions, key=lambda item: item.id)
        ],
        "patch_axes": [
            {
                "patch_id": str(patch_axes.patch_id),
                "source": str(patch_axes.source.value),
                "primary_alignment_class_id": patch_axes.primary_alignment_class_id,
                "secondary_alignment_class_id": patch_axes.secondary_alignment_class_id,
                "primary_direction": list(patch_axes.primary_direction),
                "secondary_direction": list(patch_axes.secondary_direction),
                "confidence": patch_axes.confidence,
                "candidate_scores": _patch_axes_candidate_scores(patch_axes),
            }
            for patch_axes in sorted(
                relations.patch_axes.values(),
                key=lambda item: str(item.patch_id),
            )
        ],
    })
    return summary


def _quad_ladder_absence_counts(context: PipelineContext) -> dict[str, int]:
    """Patches without a quad ladder record: not all quads, or all quads with no reading."""

    source = context.source_snapshot
    with_record = {relation.patch_id for relation in context.relation_snapshot.patch_quad_ladder_relations}
    not_all_quads = 0
    without_reading = 0
    for patch_id, patch in context.topology_snapshot.patches.items():
        if patch_id in with_record:
            continue
        if all(is_ladder_quad(source.faces.get(face_id)) for face_id in patch.source_face_ids):
            without_reading += 1
        else:
            not_all_quads += 1
    return {
        "patch_quad_ladder_patches_not_all_quads": not_all_quads,
        "patch_quad_ladder_quad_patches_without_reading": without_reading,
    }


def _face_strength_counts(source: SourceMeshSnapshot) -> dict[str, int]:
    """Source faces by their raw Blender Face Strength mark; empty when no face has one."""

    counts: dict[str, int] = {}
    for face in source.faces.values():
        if face.face_strength is not None:
            counts[face.face_strength.value] = counts.get(face.face_strength.value, 0) + 1
    return dict(sorted(counts.items()))


def _patch_chain_shape_kind_counts(relations: RelationSnapshot) -> dict[str, int]:
    counts = {kind.value: 0 for kind in PatchChainShapeKind}
    for relation in relations.patch_chain_shape_relations:
        counts[relation.kind.value] += 1
    return counts


def _run_corner_kind_counts(relations: RelationSnapshot) -> dict[str, int]:
    counts = {kind.value: 0 for kind in RunCornerKind}
    for relation in relations.run_corner_relations:
        counts[relation.kind.value] += 1
    return counts


def _patch_chain_shape_relation_to_dict(relation) -> dict[str, object]:
    return {
        "id": relation.id,
        "patch_chain_id": str(relation.patch_chain_id),
        "chain_id": str(relation.chain_id),
        "patch_id": str(relation.patch_id),
        "kind": relation.kind.value,
        "segment_indices": list(relation.segment_indices),
        "start_source_vertex_id": str(relation.start_source_vertex_id),
        "end_source_vertex_id": str(relation.end_source_vertex_id),
        "length": relation.length,
        "surface_turn_max": relation.surface_turn_max,
        "surface_turning_total": relation.surface_turning_total,
        "tilt_min": relation.tilt_min,
        "tilt_max": relation.tilt_max,
        "is_planar": relation.is_planar,
        "law_error_max": relation.law_error_max,
        "confidence": relation.confidence,
    }


def _patch_axes_candidate_scores(patch_axes) -> list[dict[str, object]]:
    if not patch_axes.evidence:
        return []
    return list(patch_axes.evidence[0].data.get("candidate_scores", ()))


def _local_face_fan_to_dict(facts) -> dict[str, object]:
    return {
        "id": facts.id,
        "patch_id": str(facts.patch_id),
        "vertex_id": str(facts.vertex_id),
        "source_vertex_id": str(facts.source_vertex_id),
        "source_face_ids": [str(source_face_id) for source_face_id in facts.source_face_ids],
        "area": facts.area,
        "normal": list(facts.normal),
        "interior_angle_sum": facts.interior_angle_sum,
    }


def _loop_corner_to_dict(corner) -> dict[str, object]:
    return {
        "id": corner.id,
        "patch_id": str(corner.patch_id),
        "loop_id": str(corner.loop_id),
        "vertex_id": str(corner.vertex_id),
        "previous_patch_chain_id": str(corner.previous_patch_chain_id),
        "next_patch_chain_id": str(corner.next_patch_chain_id),
        "position_in_loop": corner.position_in_loop,
    }


def _run_endpoint_junction_to_dict(junction) -> dict[str, object]:
    return {
        "id": junction.id,
        "source_vertex_id": str(junction.source_vertex_id),
        "incident_run_endpoint_occurrences": [
            {
                "directional_evidence_id": directional_evidence_id,
                "endpoint_role": str(endpoint_role.value),
            }
            for directional_evidence_id, endpoint_role
            in junction.incident_run_endpoint_occurrences
        ],
    }


def _patch_to_dict(
    model: SurfaceModel,
    patch_id,
    source: SourceMeshSnapshot | None,
) -> InspectionDict:
    patch = model.patches[patch_id]
    return {
        "id": str(patch.id),
        "source_face_ids": [str(face_id) for face_id in patch.source_face_ids],
        "loops": [
            {
                "id": str(loop.id),
                "kind": str(loop.kind.value),
                "loop_index": loop.loop_index,
                "patch_chains": [
                    _patch_chain_to_dict(model, model.patch_chains[use_id], source)
                    for use_id in sorted(loop.patch_chain_ids, key=lambda item: model.patch_chains[item].position_in_loop)
                ],
            }
            for loop in sorted(
                (model.loops[loop_id] for loop_id in patch.loop_ids),
                key=lambda item: item.loop_index,
            )
        ],
    }


def _patch_chain_to_dict(
    model: SurfaceModel,
    use: PatchChain,
    source: SourceMeshSnapshot | None,
) -> InspectionDict:
    chain = model.chains[use.chain_id]
    use_start_vertex_id, use_end_vertex_id = patch_chain_vertices(model, use.id)
    start_vertex = model.vertices[chain.start_vertex_id]
    end_vertex = model.vertices[chain.end_vertex_id]
    chain_data: InspectionDict = {
        "id": str(chain.id),
        "source_edge_ids": [str(edge_id) for edge_id in chain.source_edge_ids],
        "source_edge_count": len(chain.source_edge_ids),
        "is_closed": chain.start_vertex_id == chain.end_vertex_id,
        "start_vertex_id": str(chain.start_vertex_id),
        "end_vertex_id": str(chain.end_vertex_id),
        "start_source_vertex_ids": [
            str(source_vertex_id)
            for source_vertex_id in start_vertex.source_vertex_ids
        ],
        "end_source_vertex_ids": [
            str(source_vertex_id)
            for source_vertex_id in end_vertex.source_vertex_ids
        ],
    }
    source_vertex_run = _source_vertex_run(source, chain.source_edge_ids)
    if source_vertex_run:
        chain_data["source_vertex_run"] = source_vertex_run
    return {
        "id": str(use.id),
        "patch_chain_id": str(use.id),
        "orientation_sign": use.orientation_sign,
        "position_in_loop": use.position_in_loop,
        "start_vertex_id": str(use_start_vertex_id),
        "end_vertex_id": str(use_end_vertex_id),
        "chain": chain_data,
    }


def _source_vertex_run(
    source: SourceMeshSnapshot | None,
    source_edge_ids,
) -> list[str]:
    if source is None or not source_edge_ids:
        return []

    first_edge = source.edges[source_edge_ids[0]]
    run = [first_edge.vertex_ids[0], first_edge.vertex_ids[1]]
    for edge_id in source_edge_ids[1:]:
        edge = source.edges[edge_id]
        if edge.vertex_ids[0] == run[-1]:
            run.append(edge.vertex_ids[1])
        elif edge.vertex_ids[1] == run[-1]:
            run.append(edge.vertex_ids[0])
        else:
            return []
    return [str(vertex_id) for vertex_id in run]


def _diagnostics_to_list(context: PipelineContext) -> list[dict[str, Any]]:
    diagnostics = list(context.diagnostics.diagnostics)
    return [
        {
            "code": diagnostic.code,
            "severity": str(diagnostic.severity.value),
            "message": diagnostic.message,
            "entity_ids": [str(entity_id) for entity_id in diagnostic.entity_ids],
        }
        for diagnostic in diagnostics
    ]
