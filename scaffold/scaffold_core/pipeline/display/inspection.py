"""
Layer: pipeline display

Rules:
- What the Structure Overlay shows of the stored lattice, and the pre-cut sections of the UV graph. Display only.
- Does not contain topology, geometry, relation, feature, or runtime logic.
"""

from __future__ import annotations

from collections import Counter, defaultdict
from dataclasses import dataclass
from math import fsum, isfinite, nan, pi

from scaffold_core.layer_3_relations.line_lattice import MeshLattice, walks
from scaffold_core.layer_3_relations.model import PatchChainEndpointRole, PatchChainShapeKind
from scaffold_core.layer_5_runtime.islands import StitchOutcome
from scaffold_core.pipeline.display.chain_relations import chain_relations
from scaffold_core.pipeline.display.compound_structures import compound_structures
from scaffold_core.pipeline.display.patch_traits import patch_traits


def inspect_semantics(context, graph):
    """Reuse the pre-cut graph. The runtime only needs its structural sections."""
    relations = chain_relations(context, graph)
    traits = patch_traits(context, graph, relations)
    groups = tuple(compound_structures(context, graph, relations, traits))
    return relations, traits, groups


@dataclass(frozen=True)
class LatticeView:
    """The lattice of a mesh (G0 DD-56), the one the relation snapshot stores, as the overlay draws it.

    Display and inspection only: the patch lattices are read from mesh. Pairs of a node are shown as a count only.
    """

    mesh: MeshLattice

    @property
    def line_numbers(self) -> dict[str, int]:
        """The number of the line of the mesh each run lies on: the patch lines that go on through hinges share one."""
        following = {run: into for run, (into, _) in self.mesh.following.items()}
        runs = [run for lattice in self.mesh.patches for line in lattice.lines for run in line.run_ids]
        return {run: number for number, (ids, _) in enumerate(walks(runs, following)) for run in ids}

    @property
    def node_pair_count(self) -> int:
        return sum(len(pairs) for pairs in self.mesh.node_relations.values())


def inspect_lattice(context, graph) -> LatticeView:
    """The lattice of the mesh by Layer 3: the one the relation snapshot stores (G0 DD-56), built from the
    relation records, the Layer 2 facts and the Layer 0 source order; it reads no
    drift, chord, quilt or solver frame."""
    graph.require_topology(context)
    mesh = context.relation_snapshot.line_lattice
    if mesh is None:
        raise ValueError("LINE_LATTICE_REQUIRES_SOURCE")
    return LatticeView(mesh)


@dataclass(frozen=True)
class NodeMarker:
    """One node as the Nodes layer of the overlay draws it, at its source vertex.

    kind: NODE a corner of a loop inside the mesh, BEND a junction of runs inside a Chain, BORDER either of them on
    the border of the mesh or of the selection. turn: the turn of the border at a BORDER node, pi minus the face
    angles there (0 along a straight border of a flat sheet); None off the border and where the border passes the
    vertex more than once, which has no single turn.
    """

    source_vertex_id: str
    kind: str
    turn: float | None = None


def edge_sides(relations, geometry):
    """The PatchChain sides of every source edge on a patch boundary (one on the border of the mesh or of the
    selection) and its two source vertices."""
    sides, ends = defaultdict(int), {}
    for e in relations.patch_chain_directional_evidence:
        segments = geometry.chain_facts[e.parent_chain_id].segments
        for i in e.segment_indices:
            sides[segments[i].source_edge_id] += 1
            ends[segments[i].source_edge_id] = (segments[i].start_source_vertex_id, segments[i].end_source_vertex_id)
    return sides, ends


def inspect_nodes(context) -> tuple[NodeMarker, ...]:
    """Every node as the overlay draws it: the corners of the loops, then the junctions of runs inside
    a Chain, each once by source vertex. Display only."""
    relations, geometry = context.relation_snapshot, context.geometry_facts
    sides, ends = edge_sides(relations, geometry)
    border = Counter(v for edge, count in sides.items() if count == 1 for v in ends[edge])
    angles = defaultdict(list)
    for fan in geometry.local_face_fan_facts.values():
        angles[fan.source_vertex_id].append(fan.interior_angle_sum)
    vertices = context.topology_snapshot.vertices
    kinds = {v: "NODE" for v in sorted(v for c in relations.loop_corners for v in vertices[c.vertex_id].source_vertex_ids)}
    for junction in relations.run_endpoint_junctions:
        kinds.setdefault(junction.source_vertex_id, "BEND")
    return tuple(NodeMarker(v, "BORDER", turn=pi - fsum(angles[v]) if border[v] == 2 else None) if v in border
                 else NodeMarker(v, kind) for v, kind in kinds.items())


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


def inspect_joints(context, assembly, accepted=(), across=()) -> tuple[tuple[str, str, tuple, tuple, str], ...]:
    """Every seam decision of the accepted plan as the Joints layer draws it: (chain id, style, turns, sides, why).

    A seam inside one patch (SEAM_SELF), a mesh border and a Chain of three or more sides have no decision and are
    not drawn. turns: the angle at each edge in radians, convex > 0, None where it is not measured. sides: the shape of
    each side (G0 DD-48), which decides nothing, and how far its curves turn to the hollow side of the outline of the
    patch, > 0, and to the bulging one, < 0. why: the reason of a cut.
    A CYCLE is the layout even where the angles refuse it: they count the seams sewn before it (a box corner).
    accepted: the accepted proposals of the quilt plan. An opening of a ring of panels (G0 DD-55, the PANEL_RING
    record) that stays cut reads the one reason of the record, not the outcome the assembly met on it.
    across: (edge id, turn) at the sides of the accepted bevels, the turn from wall to wall, instead of the one there.
    Limit: under a SPLIT the plan does not ask the paired line proof, so a borderline line reads Must cut there.
    """
    spans = context.relation_snapshot.patch_chain_spans

    def shape(use):
        kinds = [span.kind for span in spans.get(use, ())]
        if PatchChainShapeKind.SURFACE_CURVE in kinds:
            return "curve"
        if not kinds or PatchChainShapeKind.UNRESOLVED in kinds:
            return "unknown"
        return "line" if len(kinds) == 1 else "corners"

    def bends(use):
        turns = [turn for span in spans.get(use, ()) if span.kind is PatchChainShapeKind.SURFACE_CURVE
                 for turn, _ in span.measured_turns]
        return fsum(t for t in turns if t > 0.), fsum(t for t in turns if t < 0.)

    seams = {seam.chain_id: seam for seam in context.relation_snapshot.patch_adjacencies.values()}
    across = dict(across)
    rings = {chain for p in accepted if p.scope.kind == "PANEL_RING" for chain in p.evidence.openings}
    joints = []
    for d in assembly.decisions:
        if d.accepted:
            style, why = "Sewn", ""
        elif (not d.gate_accepted and d.outcome is not StitchOutcome.CYCLE
              and all(isfinite(d.vertex_defects.get(v, nan)) for v in d.gate_vertex_ids)):
            style, why = "Must cut", "angles"
        elif d.chain_id in rings:
            style, why = "Cut by layout", "panel cut off: second frame of the ring"
        elif d.gate_accepted and d.outcome is StitchOutcome.SPLIT:
            style, why = "Cut by rule", d.directive.rule
        else:
            named = d.gate_accepted or d.outcome is StitchOutcome.CYCLE
            style, why = "Cut by layout", d.outcome.value.lower().replace("_", " ") if named else d.gate_reason
        turns = tuple(across.get(f.source_edge_id, f.signed_angle_radians) for f in seams[d.chain_id].segment_dihedrals)
        sides = tuple((shape(use), bends(use)) for use in (d.first_patch_chain_id, d.second_patch_chain_id))
        joints.append((d.chain_id, style, turns, sides, why))
    return tuple(joints)
