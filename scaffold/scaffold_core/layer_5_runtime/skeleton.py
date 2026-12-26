"""
Layer: 5 - Runtime

Rules:
- Selection-wide skeleton solve per docs/phases/G5a_skeleton_runtime.md.
- Solve nodes are occurrence-level; cut seam sides stay split, stitched
  seam sides are unioned by shared source vertex.
- One length equation per RUN connecting its OWN endpoints.
- An island line is a line of the lattice (MeshLattice.following) cut where
  the island does not stitch its hinge. Layer 5 decides nowhere else where a
  line goes on. Matching intervals of a stitched Chain are one line too.
- The G3 line lattice partitions ordinary supports once, before placement.
  A rigid frame or length-preserving boundary projection supplies signs,
  tests the requested constraints and anchors their equations.
  Without a common metric the runs of a line all run one way, along their
  uses, and each line takes one sign
  from the handedness of those right corners (convex turns left, reflex
  right); a line the island leaves closed or the corners contradict stays
  unsigned with a diagnostic, and a signed axis line the corners do not
  tie to the island's longest line is reported. A right corner turned over
  one bridge run (Layer 3 RunBridgedCornerRelation) links and orients the
  lines of its arriving and leaving runs as a RIGHT corner does; a bridge
  whose own line got no axis (OBLIQUE) is laid by one vector equation per
  axis from the two corner turns. A line the corners never reach stays OBLIQUE with a
  diagnostic. No world axes; roles and
  signs read no 3D directions, and the axis solve uses the signs as they
  are (plan Slice AM).
- A declared form (layer_4_features/form.py, G0 DD-50, DD-54) is read as records of its declaration (form.form_relations): its rails are
  lines, its inner corners straight, its two rails parallel and walked opposite ways. Its runs measure nothing;
  they ask for their lengths after the measured ones (_asked_lengths), so a form never moves a measured length.
  An island with a form has no rigid frame. A form the island cannot lay is refused by name and the island is
  laid again with the measured shape of that patch. Layer 5 recognises no strips itself.
- The two rails of a strip by role that the assembly unfolded are one
  direction: so the wall behind a mitred strip takes its axis over it. Over
  a square one (LADDER) its rows do that, and its rails ask for nothing.
- In a framed island each line is checked against the unfolded frame: it
  runs one way along its axis.
- The consumer of DD-47/49/51/52 (partition labels, line orientation
  by the corner turn law, bridge vectors, unreached lines) is
  frame_free.py.
- The per-axis solve is axis_solve.py: every equation group has its own
  gauge; a framed island anchors each group to its frame coordinates.
  Drift absorbed: a framed island shares its frame drift with the jog
  check (plan Slice U); a frame-free island takes 1 mm per metre of the
  larger of its two axis spans on both axes (plan Slices AK, AM).
- Contradictions -> UNCONSTRAINED + diagnostics, never silent smearing.
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, field, replace
from math import cos, dist, fsum, pi, sin
from typing import Any, Mapping

from scaffold_core.layer_2_geometry.measures import (
    RESIDUAL_TOLERANCE_PER_SPAN, cross, dot, max_station_error, normalize, subtract,
)
from scaffold_core.layer_3_relations.line_lattice import boundary_normals, walks
from scaffold_core.layer_3_relations.model import PatchChainShapeKind
from scaffold_core.layer_3_relations.roundoff import is_parallel, relative_match
from scaffold_core.layer_3_relations.run_corners import turns
from scaffold_core.layer_4_features.form import form_relations
from scaffold_core.layer_4_features.model import DeclaredForm
from scaffold_core.layer_5_runtime import frame_free
from scaffold_core.layer_5_runtime.axis_solve import (
    RESIDUAL_TOLERANCE,
    AxisSolve,
    component_roots,
    fit_axis,
    solve_axis,
)
from scaffold_core.layer_5_runtime.islands import (
    IslandAssembly,
    SeamRigidity,
    identity as _identity,
    is_rigid_seam,
    rotate as _rotate,
    unfold_rotation,
)
from scaffold_core.layer_5_runtime.strip_development import DEVELOPED_FRAME

# A run takes an axis in the rigid unfolded frame only parallel to it within tau_angle (roundoff.is_parallel,
# plan Slice S); steeper runs stay OBLIQUE.
NODE_FRAME_TOLERANCE = 1e-6  # relative to the island extent
UNFOLDED_FRAME = "UNFOLDED"
FRAME_FREE = "FRAME_FREE"
STRIP_LAYOUT = "STRIP"  # every patch of the island has a declared form


@dataclass(frozen=True)
class IslandSkeleton:
    island_id: str
    node_by_run_end: Mapping[tuple[str, str], str]
    axis_role_by_run: Mapping[str, str]
    axis_a: AxisSolve
    axis_b: AxisSolve
    diagnostics: tuple[str, ...]
    line_by_run: Mapping[str, str] = field(default_factory=dict)
    orientation_by_run: Mapping[str, float] = field(default_factory=dict)
    frame: str = FRAME_FREE
    node_frame_mismatches: tuple[str, ...] = ()
    vertex_by_run_end: Mapping[tuple[str, str], str] = field(default_factory=dict)
    line_frame_conflicts: tuple[str, ...] = ()
    # The vector of a run that welds nothing: a bridge of a bridged right corner, a run of a certified strip, or an
    # axis run of a line that leaves its axis (_leaning_vectors). Its role says which way it goes.
    bridge_vector_by_run: Mapping[str, tuple[float, float]] = field(default_factory=dict)
    # Runs no straight chord stands for, left to the fill: no stations.
    fill_run_ids: frozenset[str] = frozenset()
    # The declared forms this island lays, and the reason of each it cannot lay.
    laid_forms: tuple[DeclaredForm, ...] = ()
    refused_forms: tuple[tuple[str, str], ...] = ()
    frame_coordinates: Mapping[str, Mapping[str, float]] = field(default_factory=dict)  # axis -> node, if it has a frame
    released_kind_by_run: Mapping[str, str] = field(default_factory=dict)  # moved by a line of the user (lines.py)
    station_shares_by_run: Mapping[str, tuple[float, ...]] = field(default_factory=dict)  # START to END, on a line by its shape


@dataclass(frozen=True)
class _IslandFrame:
    """Checked local charts, transported into the same plane used for overlap."""

    rotation_by_patch: Mapping[str, tuple]
    offset_by_patch: Mapping[str, tuple]
    normal: tuple
    developments: Mapping[str, dict] = field(default_factory=dict)
    station_bounds: Mapping[str, float] = field(default_factory=dict)

    def point(self, patch, source_vertex, positions):
        point = self.developments.get(patch, positions)[source_vertex]
        rotated = _rotate(self.rotation_by_patch[patch], point)
        offset = self.offset_by_patch[patch]
        return tuple(rotated[i] + offset[i] for i in range(3))

    def direction(self, e):
        points = self.developments.get(e.patch_id)
        vector = subtract(points[e.end_source_vertex_id], points[e.start_source_vertex_id]) if points else e.direction
        return _rotate(self.rotation_by_patch[e.patch_id], vector)


@dataclass(frozen=True)
class _SelectionLookups:
    """Read-only lookups over the selection, shared by every island solve."""

    evidence_by_id: Mapping[str, Any]
    patch_chain_by_id: Mapping[str, Any]
    source_of_vertex: Mapping[str, str]
    position_of_source: Mapping[str, tuple]
    vertices_of_edge: Mapping[str, frozenset]
    faces_of_edge: Mapping[str, frozenset]
    fan_faces: Mapping[tuple[str, str], frozenset]
    fan_vertices: Mapping[tuple[str, str], frozenset]
    rigidity: SeamRigidity
    loops: tuple[tuple, ...]
    measured_corners: dict[tuple[str, str], Any]


def build_island_skeletons(
    context: Any, assembly: IslandAssembly, relations, rigidity, *, row_solver=None, development=None,
) -> tuple[IslandSkeleton, ...]:
    geometry = context.geometry_facts
    lookups = _selection_lookups(context, relations, rigidity)
    skeletons = []
    bridges = {rail for t in context.feature_snapshot.transitions if t.layout != "LADDER"
               for rail in t.patch_chain_ids} if context.feature_snapshot else ()
    for island in assembly.islands:
        forms = tuple(form for form in context.feature_snapshot.forms
                      if form.patch_id in island.patch_ids) if context.feature_snapshot else ()
        view, seen, refused = relations, lookups, {}
        while True:
            skeleton = _island_skeleton(
                island, assembly, view, geometry, seen, forms, bridges, row_solver=row_solver, development=development,
            )
            if not skeleton.refused_forms:
                break
            # The patch of a form the island cannot lay keeps its measured shape.
            refused.update(skeleton.refused_forms)
            forms = tuple(form for form in forms if form.patch_id not in refused)
            view = form_relations(context, forms)
            seen = replace(lookups, evidence_by_id={e.id: e for e in view.patch_chain_directional_evidence})
        skeletons.append(replace(skeleton, refused_forms=tuple(refused.items())))
    return tuple(skeletons)


def _selection_lookups(context: Any, relations, rigidity) -> _SelectionLookups:
    topology = context.topology_snapshot
    geometry = context.geometry_facts
    source = context.source_snapshot
    faces_of_edge: dict[str, set[str]] = {}
    for face_id, face in source.faces.items():
        for edge_id in face.edge_ids:
            faces_of_edge.setdefault(str(edge_id), set()).add(str(face_id))
    fan_faces: dict[tuple[str, str], set[str]] = {}
    fan_vertices: dict[tuple[str, str], set[str]] = {}
    for fan in geometry.local_face_fan_facts.values():
        fan_faces.setdefault((str(fan.patch_id), str(fan.vertex_id)), set()).update(
            str(face_id) for face_id in fan.source_face_ids
        )
        fan_vertices.setdefault((str(fan.patch_id), str(fan.source_vertex_id)), set()).add(str(fan.vertex_id))
    return _SelectionLookups(
        evidence_by_id={e.id: e for e in relations.patch_chain_directional_evidence},
        patch_chain_by_id={str(pc.id): pc for pc in topology.patch_chains.values()},
        source_of_vertex={
            str(vertex_id): (str(vertex.source_vertex_ids[0]) if vertex.source_vertex_ids else str(vertex_id))
            for vertex_id, vertex in topology.vertices.items()
        },
        position_of_source={str(vertex_id): vertex.position for vertex_id, vertex in source.vertices.items()},
        vertices_of_edge={
            str(edge_id): frozenset(str(vertex_id) for vertex_id in edge.vertex_ids)
            for edge_id, edge in source.edges.items()
        },
        faces_of_edge={edge_id: frozenset(faces) for edge_id, faces in faces_of_edge.items()},
        fan_faces={key: frozenset(faces) for key, faces in fan_faces.items()},
        fan_vertices={key: frozenset(vertices) for key, vertices in fan_vertices.items()},
        rigidity=rigidity,
        loops=tuple(loop.patch_chain_ids for loop in topology.loops.values()),
        measured_corners=turns(context.relation_snapshot.run_corner_relations),
    )


def _island_skeleton(island, assembly, relations, geometry, lookups, forms=(), bridges=(), *, row_solver=None,
                     development=None):
    diagnostics: list[str] = []
    patch_ids = set(island.patch_ids)
    direction_by_run = relations.line_lattice.direction_by_run
    runs = tuple(e for e in lookups.evidence_by_id.values() if str(e.patch_id) in patch_ids)
    node_by_run_end, vertex_by_run_end = _node_map(island, runs, relations, lookups, geometry)
    for run_id, role in sorted(set(node_by_run_end) - set(vertex_by_run_end)):
        diagnostics.append(
            f"run end on a seam-cut mid-chain vertex touches both seam sides: {run_id}:{role} -> unpinned"
        )
    corners, bridged = relations.run_corner_relations, relations.run_bridged_corner_relations
    # An island line is a line of the lattice cut where the island does not stitch the hinge (G0 DD-47, DD-56).
    walked = tuple(walks([e.id for e in runs],
                         {run: into for run, (into, hinge) in relations.line_lattice.following.items()
                          if hinge is None or hinge in island.stitched_chain_ids}))
    line_of = {run: _line_id(ids) for ids, _ in walked for run in ids}
    frame = None
    frame_coordinates = {"AXIS_A": None, "AXIS_B": None}
    bridge_vectors: dict[str, tuple[float, float]] = {}
    fill_runs: frozenset[str] = frozenset()
    formed = {form.patch_id for form in forms}
    shapes = [_form_sides(form, lookups.loops, runs) for form in forms]
    opposed = [(first[0].id, second[0].id) for first, _, second, _ in shapes]
    laid = {patch for patch, _ in island.frame.developments} if island.frame else ()
    rails = {e.id: e.patch_id for e in runs if e.patch_id in laid and e.patch_chain_id in bridges}
    # A patch with a form asks for its lengths, it does not measure them.
    soft = frozenset(e.id for e in runs if e.patch_id in formed)
    if development is not None:
        # A patch may bend. Its individual run vectors are metric bridges
        # in one common frame, with no snapping of sloping profiles.
        roles = {e.id: "OBLIQUE" for e in runs}
        signs = {}
        for e in runs:
            a = development[e.patch_id, e.start_source_vertex_id]
            b = development[e.patch_id, e.end_source_vertex_id]
            bridge_vectors[e.id] = b[0] - a[0], b[1] - a[1]
        mismatches = ()
        drift = RESIDUAL_TOLERANCE
        diagnostics.append(f"{DEVELOPED_FRAME} isometric profile bridges")
    else:
        # Every run follows its use, so the runs of a line run one way. A line the island leaves closed has no
        # ends: it stays unsigned and gives no length equation.
        signs = {run: 1. for ids, closed in walked if not closed for run in ids}
        diagnostics.extend(f"closed island line: {_line_id(ids)} -> unsigned" for ids, closed in walked if closed)
        line_of, signs, length_by_line = frame_free.join_stitched_lines(
            runs, line_of, signs, island.stitched_chain_ids, diagnostics
        )
        length_by_line, fill_runs = frame_free.surface_support(
            runs, line_of, length_by_line, island.stitched_chain_ids)
        available = tuple(e for e in runs if e.id not in fill_runs)
        # The directions in space of a patch with a form say nothing of the declaration.
        flat = {p: n for p, n in boundary_normals(runs, geometry).items() if p not in formed}
        tolerance = RESIDUAL_TOLERANCE_PER_SPAN * max((e.length for e in available), default=0.)
        errors = frame_free.chord_errors(available, geometry)
        chords = {e.id for e in available if e.id in errors
                  and errors[e.id] <= max(tolerance, RESIDUAL_TOLERANCE)}
        axis_by_line = frame_free.island_groups(
            available, line_of, length_by_line, corners, bridged, diagnostics,
            chords=chords, drift=tolerance, direction_by_run=direction_by_run, flat=flat,
            patch_facts=geometry.patch_facts, opposed=opposed, rails=rails,
        )
        roles = {
            e.id: "OBLIQUE" if e.id in fill_runs else axis_by_line.get(line_of.get(e.id), "OBLIQUE")
            for e in runs
        }
        # Only open lines with a committed axis can be oriented by either path.
        signed_axes = {key: role for key, role in roles.items() if key in signs and role != "OBLIQUE"}
        if not forms:  # a form leaves the island without a rigid frame
            frame = _unfolded_frame(island, assembly, geometry, lookups)
        metric = frame
        if len(patch_ids) == 1 and not forms and island.frame is None:
            patch, = patch_ids
            metric = (_IslandFrame({patch: _identity()}, {patch: (0., 0., 0.)}, flat[patch])
                      if patch in flat else None)
        if metric is None:
            frame_free.orient_lines_by_corners(
                signed_axes, line_of, signs, corners, diagnostics, bridged, length_by_line, opposed
            )
            bridge_vectors = frame_free.bridge_vectors(runs, roles, signs, bridged, diagnostics)
            frame_free.report_unreached_lines(runs, line_of, axis_by_line, bridge_vectors, diagnostics)
            mismatches: tuple[str, ...] = ()
            drift = None  # both axes share the larger measured span below
        else:
            framed = tuple(e for e in runs if str(e.patch_id) in metric.rotation_by_patch)
            for patch_id in sorted(patch_ids - set(metric.rotation_by_patch)):
                diagnostics.append(f"patch outside the rigid island frame: {patch_id} -> OBLIQUE")
            points, bounds, extent = _frame_points_by_node(metric, framed, node_by_run_end, lookups.position_of_source)
            drift = RESIDUAL_TOLERANCE_PER_SPAN * extent
            for e in framed:
                if e.patch_id in metric.developments and e.id in errors:
                    errors[e.id] = max_station_error(
                        geometry.chain_facts[e.parent_chain_id].segments, e.segment_indices, metric.developments[e.patch_id]
                    )
            straight = tuple(e for e in framed if e.id in errors and errors[e.id] <= max(drift, RESIDUAL_TOLERANCE))
            fill_runs |= frozenset(e.id for e in framed) - {e.id for e in straight}
            ordered = tuple(e for e in straight if e.id in signed_axes)
            signs, axes = _measure_supports(
                ordered, signed_axes, line_of, {e.id: metric.direction(e) for e in ordered},
                metric.normal, diagnostics, drift, seed=next(iter(axis_by_line), None),
            )
            roles = {key: role if key in signs else "OBLIQUE" for key, role in roles.items()}
            mismatches = () if frame is None else _node_frame_mismatches(points, bounds, extent)
            if axes is not None:
                frame_coordinates = _frame_coordinates(points, axes)
                bridge_vectors = _leaning_vectors([e for e in ordered if e.id in signs], roles, line_of,
                                                  node_by_run_end, frame_coordinates)
    line_conflicts = () if frame is None else _line_conflicts(walked, roles, signs)
    asked = _asked_lengths(shapes, runs, roles, signs, node_by_run_end, lookups.measured_corners)
    fits = _fit_axes(runs, roles, signs, node_by_run_end, bridge_vectors, soft, asked)
    if drift is None:
        drift = max(fit.drift for fit in fits)
    axis_a, axis_b = (solve_axis(fit, diagnostics, drift, frame_coordinates[fit.axis]) for fit in fits)
    # A node with no equation on either axis is not on the skeleton: the
    # frame alone would pin it, so it keeps no coordinate (stays fabric).
    frame_only = axis_a.frame_only_nodes & axis_b.frame_only_nodes
    if frame_only:
        axis_a, axis_b = (
            replace(solve, coordinate_by_node={
                node: value for node, value in solve.coordinate_by_node.items() if node not in frame_only
            })
            for solve in (axis_a, axis_b)
        )
    if fill_runs:
        for e in runs:
            if e.id in fill_runs and e.shape_kind is PatchChainShapeKind.SURFACE_LINE:
                diagnostics.append(f"station outside the rigid frame: {e.id} -> fill")
    refused = _unlaid_forms(forms, shapes, roles, signs, node_by_run_end, axis_a, axis_b)
    if development is not None:
        layout = DEVELOPED_FRAME
    elif formed == patch_ids:
        layout = STRIP_LAYOUT
    else:
        layout = FRAME_FREE if frame is None else UNFOLDED_FRAME
    skeleton = IslandSkeleton(
        island.id, node_by_run_end, roles, axis_a, axis_b, tuple(diagnostics),
        line_by_run=line_of,
        orientation_by_run=signs,
        frame=layout,
        node_frame_mismatches=mismatches,
        vertex_by_run_end=vertex_by_run_end,
        line_frame_conflicts=line_conflicts,
        bridge_vector_by_run=bridge_vectors,
        fill_run_ids=fill_runs,
        laid_forms=forms,
        refused_forms=refused,
        frame_coordinates=frame_coordinates if frame_coordinates["AXIS_A"] else {},
    )
    if row_solver is not None and not forms:
        # A row moves within the drift of the common frame, or of the solve itself where the island has no frame.
        placed = {solve.axis: frame_coordinates[solve.axis] or solve.coordinate_by_node for solve in (axis_a, axis_b)}
        return row_solver(skeleton, runs, lookups, placed, drift)
    return skeleton


def _fit_axes(runs, roles, signs, node_by_run_end, bridge_vectors, soft, asked):
    return tuple(
        fit_axis(axis, runs, roles, signs, node_by_run_end,
                 {k: vector[i] for k, vector in bridge_vectors.items()}, soft, asked[axis])
        for i, axis in enumerate(("AXIS_A", "AXIS_B"))
    )


def _form_sides(form, loops, runs):
    """The runs of one rail, the end after it, the other rail and the end after that, in the walk of their loop.

    The longer rail comes first: the form has its origin there, wherever the loop starts.
    """
    by_use = defaultdict(list)
    for e in runs:
        by_use[e.patch_chain_id].append(e)
    (first, *_), (second, *_) = form.rails
    loop = next(loop for loop in loops if first in loop)
    start = loop.index(first)
    loop = loop[start:] + loop[:start]
    half = loop.index(second)
    sides = (form.rails[0], loop[len(form.rails[0]):half], form.rails[1], loop[half + len(form.rails[1]):])
    sides = tuple([e for use in side for e in by_use[use]] for side in sides)
    return sides if fsum(e.length for e in sides[0]) >= fsum(e.length for e in sides[2]) else sides[2:] + sides[:2]


def _asked_lengths(shapes, runs, roles, signs, node_by_run_end, measured_corners):
    """What each declared form asks of the two axes, after the measured lengths: (start, end, offset, weight).

    A rail asks for its length, shared by its steps in proportion, an end for its own across the rails. The two
    rails deform alike, so a difference of theirs is halved. An end that is not square to the rails asks for the
    vector its two measured corners give it. A thin strip holds its ends and shares its rails, a wide one the other way.
    """
    asked = {"AXIS_A": [], "AXIS_B": []}

    def lengths(side, axis, stiffness):
        size = fsum(e.length for e in side)
        asked[axis].extend((node_by_run_end[e.id, "START"], node_by_run_end[e.id, "END"], signs[e.id] * e.length,
                            stiffness * size / e.length) for e in side)

    for first, after, second, behind in shapes:
        axis = roles[first[0].id]
        if axis == "OBLIQUE" or any(roles[e.id] != axis or e.id not in signs for e in (*first, *second)):
            continue
        cross_axis = "AXIS_B" if axis == "AXIS_A" else "AXIS_A"
        slender = fsum(e.length for e in (*first, *second)) / fsum(e.length for e in (*after, *behind))
        for rail, end, other in ((first, after, second), (second, behind, first)):
            lengths(rail, axis, 1. / slender)
            if all(roles[e.id] == cross_axis and e.id in signs for e in end):
                lengths(end, cross_axis, slender)
                continue
            corners = measured_corners.get((rail[-1].id, end[0].id)), measured_corners.get((end[-1].id, other[0].id))
            if None in corners:
                continue  # an end without a measured corner asks for nothing
            turn = (pi - corners[0].interior_angle_sum + corners[1].interior_angle_sum) / 2.
            size, ahead = fsum(e.length for e in end), signs[rail[0].id]
            left = ahead if axis == "AXIS_A" else -ahead  # the patch lies to the left of its walk
            nodes = node_by_run_end[end[0].id, "START"], node_by_run_end[end[-1].id, "END"]
            asked[axis].append((*nodes, ahead * size * cos(turn), slender))
            asked[cross_axis].append((*nodes, left * size * sin(turn), slender))
    return asked


def _unlaid_forms(forms, shapes, roles, signs, node_by_run_end, axis_a, axis_b):
    """The forms this island cannot lay, each with its reason."""
    refused = []
    for form, (first, _, second, _) in zip(forms, shapes):
        rails = (*first, *second)
        if any(roles[e.id] == "OBLIQUE" or e.id not in signs for e in rails):
            refused.append((form.patch_id, "NOT_TIED_TO_THE_LATTICE"))
            continue
        steps = []
        for e in rails:
            own, across = (axis_a, axis_b) if roles[e.id] == "AXIS_A" else (axis_b, axis_a)
            start, end = (node_by_run_end[e.id, role] for role in ("START", "END"))
            if {start, end} <= own.coordinate_by_node.keys() & across.coordinate_by_node.keys():
                steps.append(signs[e.id] * (own.coordinate_by_node[end] - own.coordinate_by_node[start]))
        if len(steps) < len(rails):
            refused.append((form.patch_id, "CONTRADICTS_MEASURED_LENGTHS"))
        elif min(steps) <= 0.:
            refused.append((form.patch_id, "RAIL_COLLAPSES"))
    return tuple(refused)


def _line_id(ids) -> str:
    """The label of an island line: its first run. No decision reads it."""
    return f"line:{ids[0]}"


def _line_conflicts(walked, roles, signs) -> tuple[str, ...]:
    """In a framed island a line runs one way along its axis: its axis runs all have one sign of the frame."""

    conflicts = []
    for ids, closed in walked:
        ways = {signs[run] > 0 for run in ids if roles.get(run) in ("AXIS_A", "AXIS_B") and signs.get(run)}
        if len(ways) > 1 and not closed:
            conflicts.append(f"island line runs against the unfolded frame: {_line_id(ids)}")
    return tuple(conflicts)


def _unfolded_frame(island, assembly, geometry, lookups) -> _IslandFrame | None:
    """Rigid stitch-tree unfolding of an island without curved patches.

    Each stitched hinge rotates the child patch about the hinge Chain by the
    angle between the patch normals, so the child lands in its parent's plane
    (parallel transport along the island's spanning tree). The frame crosses
    only rigid seams (islands.is_rigid_seam, shared with the island tree):
    a straight Chain (the Layer 3 straight-hinge rule), or a join of coplanar
    patches, which needs no rotation. A warped n-gon or a bent hinge between
    non-coplanar patches has no rotation axis; patches behind it stay outside
    the frame. An island with a curved patch has no rigid frame and keeps the
    frame-free derivation.
    """

    if island.frame is not None:
        checked = island.frame
        return _IslandFrame(
            {p: rotation for p, rotation, _ in checked.transforms},
            {p: offset for p, _, offset in checked.transforms},
            checked.normal, {p: dict(points) for p, points in checked.developments}, dict(checked.station_bounds),
        )
    patch_ids = tuple(island.patch_ids)
    rigidity = lookups.rigidity
    if not all(patch_id in rigidity.planar_patch_ids for patch_id in patch_ids):
        return None
    rigid_patch_ids = tuple(patch_id for patch_id in patch_ids if patch_id not in rigidity.warped_patch_ids)
    if not rigid_patch_ids:
        return None
    stitched = set(island.tree_chain_ids)
    tree: dict[str, list[tuple[str, str]]] = {}
    # Rigid trees keep their canonical root. A closure's Euclidean station
    # budget is invariant under rotating or translating that common frame.
    bounds = {}
    closures = set(island.closure_chain_ids)
    for decision in assembly.decisions:
        if decision.chain_id in closures and decision.accepted:
            for vertex, _ in decision.closure.station_gaps:
                bounds[vertex] = max(bounds.get(vertex, 0.), decision.closure.drift)
        if decision.accepted and decision.chain_id in stitched:
            tree.setdefault(decision.first_patch_id, []).append((decision.second_patch_id, decision.chain_id))
            tree.setdefault(decision.second_patch_id, []).append((decision.first_patch_id, decision.chain_id))
    facts = {patch_id: geometry.patch_facts[patch_id] for patch_id in patch_ids}
    root = max(rigid_patch_ids, key=lambda patch_id: facts[patch_id].area)  # a tie: the first in source order
    rotation = {root: _identity()}
    offset = {root: (0.0, 0.0, 0.0)}
    pending = [root]
    while pending:
        parent = pending.pop(0)
        for child, chain_id in sorted(tree.get(parent, ())):
            if child in rotation or not is_rigid_seam(rigidity, chain_id, parent, child):
                continue
            rotation[child] = unfold_rotation(rigidity, geometry, chain_id, parent, child, rotation[parent])
            hinge = geometry.chain_facts[chain_id].segments[0].start_position
            parent_hinge = _rotate(rotation[parent], hinge)
            child_hinge = _rotate(rotation[child], hinge)
            offset[child] = tuple(parent_hinge[i] + offset[parent][i] - child_hinge[i] for i in range(3))
            pending.append(child)
    return _IslandFrame(rotation, offset, normalize(facts[root].normal), station_bounds=bounds)


def _measure_supports(runs, roles, line_of, direction_of, normal, diagnostics, drift=None, *, seed=None):
    """Sign the structural groups. A metric can veto a constraint, never elect a direction.

    The axis is the direction of the seed line's longest run, unless it speaks for itself alone: the first run, the
    seed line first and the longest first, that more than half of the length keeps to within tau. One askew side would
    turn every level run of the quilt off its axis. Without such a run the first one stands.
    """
    members, along = defaultdict(list), {}
    for e in runs:
        if roles[e.id] != "OBLIQUE":
            members[line_of[e.id]].append(e)
            along[e.id] = normalize(direction_of[e.id])
            if roles[e.id] == "AXIS_B":
                along[e.id] = cross(along[e.id], normal)
    claimed = sorted((e for e in runs if roles[e.id] == "AXIS_A"),
                     key=lambda e: (line_of[e.id] == seed, e.length), reverse=True)  # a tie: the first in source order
    if not claimed:
        return {}, None
    half = fsum(e.length for e in runs if e.id in along) / 2

    def kept(e):
        across = cross(normal, along[e.id])
        return fsum(o.length for o in runs if o.id in along and relative_match(abs(dot(along[o.id], across)), 1.))

    axis_a = along[next((e for e in claimed if kept(e) > half), claimed[0]).id]
    axis_b = normalize(cross(normal, axis_a))
    signs = {}
    for group in members.values():
        accepted, jogs = {}, []
        for e in group:
            direction = normalize(direction_of[e.id])
            along, across = (axis_a, axis_b) if roles[e.id] == "AXIS_A" else (axis_b, axis_a)
            if is_parallel(direction, along) and (drift is None or e.length * abs(dot(direction, across)) <= drift):
                accepted[e.id] = 1. if dot(direction, along) > 0. else -1.
            else:
                jogs.append(e.id)
        if accepted:  # a run off the axis leaves it alone, however far it runs off; its line stays
            signs.update(accepted)
            diagnostics.extend(f"island line jogs in the unfolded frame: {key} -> OBLIQUE" for key in jogs)
    return signs, (axis_a, axis_b)


def _leaning_vectors(runs, roles, line_of, node_by_run_end, coordinates):
    """The measured vector of every run of a line with a run that leaves its axis by more than tau of its length.

    Role and sign say which way a run goes; they do not say that it goes nowhere else. Welded, its two ends would drop
    what it leaves the axis by, and two sides of one wall can each drop more than the wall is wide between them. A
    line is welded or measured whole: one weld inside a measured line would drop what the runs beside it keep.
    A quilt without a rigid frame keeps its welds: past a bend or a seam there is no common axis to lean from.
    """
    vectors, leaning = {}, set()
    for e in runs:
        start, end = node_by_run_end[e.id, "START"], node_by_run_end[e.id, "END"]
        vectors[e.id] = tuple(at[end] - at[start] for at in (coordinates["AXIS_A"], coordinates["AXIS_B"]))
        lean = abs(vectors[e.id][roles[e.id] == "AXIS_A"])
        if not relative_match(lean - RESIDUAL_TOLERANCE, e.length):
            leaning.add(line_of[e.id])
    return {e.id: vectors[e.id] for e in runs if line_of[e.id] in leaning}


def _frame_points_by_node(frame, runs, node_by_run_end, position_of_source):
    """Project each framed run end once for drift, occurrence checks and axis anchors."""

    points_by_node = defaultdict(list)
    bounds = {}
    for e in runs:
        for role, vertex in (("START", e.start_source_vertex_id), ("END", e.end_source_vertex_id)):
            node = node_by_run_end[e.id, role]
            points_by_node[node].append(frame.point(e.patch_id, vertex, position_of_source))
            if vertex in frame.station_bounds:
                bounds[node] = frame.station_bounds[vertex]
    points = [point for node_points in points_by_node.values() for point in node_points]
    extent = max(max(p[i] for p in points) - min(p[i] for p in points) for i in range(3)) if points else 0.
    return points_by_node, bounds, extent


def _frame_coordinates(points_by_node, axes):
    """Each framed node's mean unfolded position projected on AXIS_A and AXIS_B.

    The axis solve anchors every equation group to these coordinates, so all
    groups of a framed island share the frame's origin.
    """

    coordinates: dict[str, dict[str, float]] = {"AXIS_A": {}, "AXIS_B": {}}
    for node, points in points_by_node.items():
        mean = tuple(sum(point[i] for point in points) / len(points) for i in range(3))
        for axis_name, axis in zip(("AXIS_A", "AXIS_B"), axes):
            coordinates[axis_name][node] = dot(mean, axis)
    return coordinates


def _node_frame_mismatches(points_by_node, bounds, extent) -> tuple[str, ...]:
    """Solve nodes whose occurrences sit apart in the rigid unfolded frame."""

    tolerance = NODE_FRAME_TOLERANCE * max(extent, 1.0)
    mismatched = []
    for node, node_points in sorted(points_by_node.items()):
        spread = max(dist(a, b) for a in node_points for b in node_points) if node in bounds else max(
            max(point[i] for point in node_points) - min(point[i] for point in node_points)
            for i in range(3)
        )
        if spread > bounds.get(node, tolerance):
            mismatched.append(node)
    return tuple(mismatched)


def _run_path(e, geometry):
    """The run's segments walked from its START vertex to its END vertex.

    Each step is (segment length, segment position in the Chain's segment
    order, source vertex reached). None when the segments are not one path.
    """

    chain_facts = geometry.chain_facts.get(e.parent_chain_id)
    if chain_facts is None:
        return None
    # G2 numbers segments densely. Do not rescan a long slit for every short run.
    steps = chain_facts.segments
    if all(0 <= i < len(steps) and steps[i].segment_index == i for i in e.segment_indices):
        position_by_index = {i: i for i in e.segment_indices}
    else:
        position_by_index = {segment.segment_index: i for i, segment in enumerate(steps)}
    if not e.segment_indices or any(index not in position_by_index for index in e.segment_indices):
        return None
    segments = [chain_facts.segments[position_by_index[index]] for index in e.segment_indices]
    current = str(e.start_source_vertex_id)
    if e.orientation_sign == -1:
        segments.reverse()
    path = []
    for segment in segments:
        ends = (str(segment.start_source_vertex_id), str(segment.end_source_vertex_id))
        if current not in ends:
            return None
        current = ends[1] if current == ends[0] else ends[0]
        path.append((segment.length, position_by_index[segment.segment_index], current))
    if current != str(e.end_source_vertex_id):
        return None
    return path


def _node_map(island, runs, relations, lookups, geometry):
    """Occurrence-level solve nodes (DD-37 does the splitting for us).

    Chain-end nodes are the PatchChain's own occurrence vertex ids: plain
    corners naturally share one occurrence across adjacent patch chains,
    while cut/self-seam sides carry distinct occurrences and stay split -
    closed rims therefore never collapse into contradiction cycles.
    Mid-chain nodes distinguish repeated visits on a slit by face fan; stitched chains
    union both sides by source vertex.
    Also returns each run end's own vertex occurrence, the pin identity.
    """

    patch_chain_by_id = lookups.patch_chain_by_id
    source_of_vertex = lookups.source_of_vertex
    stitched = set(island.stitched_chain_ids)
    mids = defaultdict(lambda: defaultdict(list))
    raw: dict[tuple[str, str], str] = {}
    vertex_by_run_end: dict[tuple[str, str], str] = {}
    for e in runs:
        pc = patch_chain_by_id[str(e.patch_chain_id)]
        forward = e.orientation_sign == 1
        # Pick the occurrence whose SOURCE vertex matches the evidence end:
        # pc.start/end ordering is not reliably evidence-oriented.
        pc_start_source = source_of_vertex.get(str(pc.start_vertex_id), str(pc.start_vertex_id))
        pc_end_source = source_of_vertex.get(str(pc.end_vertex_id), str(pc.end_vertex_id))
        ambiguous = pc_start_source == pc_end_source
        # A run end is a chain end when it sits on a PatchChain end vertex. The
        # Chain's segment order can start elsewhere: a closed rim cut by a
        # SEAM_SELF starts its segments at an arbitrary ring vertex.
        chain_end_sources = (pc_start_source, pc_end_source)

        def _occurrence_for(source_vertex: str, prefer_start: bool):
            if not ambiguous:
                if source_vertex == pc_start_source:
                    return pc.start_vertex_id
                if source_vertex == pc_end_source:
                    return pc.end_vertex_id
            # Both PatchChain ends sit on one source vertex (a closed rim cut
            # by a SEAM_SELF): the seam side whose face fan holds the face on
            # the run's end edge is the run's own occurrence.
            touching = _faces_at_run_end(e, source_vertex, lookups)
            sides = {
                occurrence
                for occurrence in (pc.start_vertex_id, pc.end_vertex_id)
                if lookups.fan_faces.get((str(e.patch_id), str(occurrence)), frozenset()) & touching
            }
            if len(sides) == 1:
                return next(iter(sides))
            return pc.start_vertex_id if prefer_start == forward else pc.end_vertex_id

        for role, source_vertex, prefer_start in (
            ("START", str(e.start_source_vertex_id), True),
            ("END", str(e.end_source_vertex_id), False),
        ):
            if source_vertex in chain_end_sources:
                occurrence = _occurrence_for(source_vertex, prefer_start)
                node = f"occ:{occurrence}:pc:{e.patch_chain_id}"
            else:
                # A slit can walk the SAME edge twice within one use. Only the
                # segment on this visit identifies its face and hence its fan.
                touching = _faces_at_run_end(e, source_vertex, lookups)
                candidates = lookups.fan_vertices.get((str(e.patch_id), source_vertex), ())
                split = len(touching) > 1
                if split:
                    side = geometry.patch_chain_facts.get(e.patch_chain_id)
                    path = _run_path(e, geometry)
                    index = path[0 if prefer_start else -1][1] if path else None
                    faces = side.segment_side_face_ids if side else ()
                    face = faces[index] if index is not None and index < len(faces) else None
                    touching = touching & {str(face)} if face is not None else frozenset()
                occurrences = [
                    vertex for vertex in candidates
                    if lookups.fan_faces[str(e.patch_id), vertex] & touching
                ]
                occurrence = occurrences[0] if len(occurrences) == 1 else None
                visit = f":occ:{occurrence}" if split and len(candidates) > 1 else ""
                node = f"mid:{source_vertex}{visit}:pc:{e.patch_chain_id}"
                if occurrence is not None and pc.chain_id in stitched:
                    mids[pc.chain_id][source_vertex].append(node)
            if occurrence is not None:
                vertex_by_run_end[(e.id, role)] = str(occurrence)
            else:
                node = f"unresolved:{e.id}:{role}"
            raw[(e.id, role)] = node

    island_patch_set = set(island.patch_ids)
    # Within a loop, adjacent patch chains share their corner occurrence.
    links = [
        (f"occ:{c.vertex_id}:pc:{c.previous_patch_chain_id}", f"occ:{c.vertex_id}:pc:{c.next_patch_chain_id}")
        for c in relations.loop_corners if c.patch_id in island_patch_set
    ]
    uses_by_chain: dict[str, list] = {}
    for pc in patch_chain_by_id.values():
        if str(pc.chain_id) in stitched and str(pc.patch_id) in island_patch_set:
            uses_by_chain.setdefault(str(pc.chain_id), []).append(pc)
    for chain, uses in uses_by_chain.items():
        if len(uses) != 2:
            continue
        first, second = uses
        for end_a in (first.start_vertex_id, first.end_vertex_id):
            source_a = source_of_vertex.get(str(end_a), str(end_a))
            for end_b in (second.start_vertex_id, second.end_vertex_id):
                if source_of_vertex.get(str(end_b), str(end_b)) == source_a:
                    links.append((f"occ:{end_a}:pc:{first.id}", f"occ:{end_b}:pc:{second.id}"))
        for nodes in mids.get(chain, {}).values():
            links.extend((nodes[0], node) for node in nodes[1:])

    roots = component_roots(links, raw.values())
    return {key: roots[node] for key, node in raw.items()}, vertex_by_run_end


def _faces_at_run_end(e, source_vertex: str, lookups) -> frozenset:
    """Source faces on the run's own edges at one of its end vertices."""

    faces: set[str] = set()
    for edge_id in e.source_edge_ids:
        if source_vertex in lookups.vertices_of_edge.get(str(edge_id), frozenset()):
            faces.update(lookups.faces_of_edge.get(str(edge_id), frozenset()))
    return frozenset(faces)
