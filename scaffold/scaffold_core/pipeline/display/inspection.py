"""
Layer: pipeline display

Rules:
- What the Structure Overlay shows of the stored lattice, and the pre-cut sections of the UV graph. Display only.
- Does not contain topology, geometry, relation, feature, or runtime logic.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass
from math import fsum, pi, sin

from scaffold_core.layer_3_relations.line_lattice import MeshLattice, NodeDefect, edge_sides, walks
from scaffold_core.layer_3_relations.model import PatchChainEndpointRole, PatchChainShapeKind
from scaffold_core.layer_5_runtime.islands import seam_directives, seam_gates
from scaffold_core.pipeline.display.chain_relations import chain_relations
from scaffold_core.pipeline.display.compound_structures import compound_structures
from scaffold_core.pipeline.display.patch_traits import patch_traits
from scaffold_core.user_filters.model import SeamDirectiveKind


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


@dataclass(frozen=True)
class Joint:
    """One Chain between two patches, as the Joints layer of the overlay draws it.

    kind: SEW_BY_RULE a JOIN directive asks for the seam, whatever its angles, and a later cut may still win; MUST_CUT the angles do not let it
    close, with or without a SPLIT; CUT_BY_RULE they do and a SPLIT directive cuts it; CAN_SEW they do and nothing
    cuts it here: the assembly may still cut it, for an overlap or a cycle. shapes: the shape of each of its two
    sides on its own patch (G0 DD-48), a caption that decides nothing. rule: the rule of the directive.
    """

    chain_id: str
    kind: str
    shapes: tuple[str, str]
    rule: str = ""


def inspect_joints(context) -> tuple[Joint, ...]:
    """The joints before the assembly: the angle verdict and the directives build_islands reads. A seam inside one
    patch (SEAM_SELF), a mesh border and a Chain of three or more sides have no PatchAdjacency and are no joint.
    The angles are asked as if no directive were there: a SPLIT does not make a seam that would close a must."""
    relations = context.relation_snapshot
    directives = seam_directives(context, relations.patch_adjacencies.values())
    gates, _ = seam_gates(context)

    def shape(use):
        kinds = [span.kind for span in relations.patch_chain_spans.get(use, ())]
        if PatchChainShapeKind.SURFACE_CURVE in kinds:
            return "curve"
        if not kinds or PatchChainShapeKind.UNRESOLVED in kinds:
            return "unknown"
        return "line" if len(kinds) == 1 else "corners"

    joints = []
    for key, adjacency in relations.patch_adjacencies.items():
        directive = directives.get(key)
        if directive and directive.kind is SeamDirectiveKind.JOIN:
            kind = "SEW_BY_RULE"
        elif not gates[key][0]:
            kind = "MUST_CUT"
        else:
            kind = "CUT_BY_RULE" if directive else "CAN_SEW"
        shapes = shape(adjacency.first_patch_chain_id), shape(adjacency.second_patch_chain_id)
        joints.append(Joint(adjacency.chain_id, kind, shapes, directive.rule if directive else ""))
    return tuple(joints)
