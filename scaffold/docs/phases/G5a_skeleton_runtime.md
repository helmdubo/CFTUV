# G5a — Skeleton Runtime (phase contract)

Phase start authorized by the user after artist validation of stage-1
structure (rails/families/junctions/seam verdicts on real meshes).
Layer 4 v0 exists since plan Slice Y: G5a reads it only through
DeclaredForm and its records (DD-18, DD-26, slice CUT-F; gate button-s: no second lattice). The user-filter stage exists since plan Slice AH (G0
DD-55): G5a reads it only through SeamDirective and LineDirective.

For new constraints and seam decisions, apply
[From recognition to UV constraints](../architecture/design_decisions.md#from-recognition-to-uv-constraints).
A recognition threshold alone cannot impose a UV equality or choose a stitch.

## Consumed API (validated by tracer + overlay consumption)

```text
Layer 1 topology, Layer 2 facts (incl. per-vertex angle defect,
LocalFaceFan), Layer 3: the mesh lattice (MeshLattice.following and
direction_by_run, G0 DD-56),
PatchAdjacency,
PatchChainDirectionalEvidence.
User-filter stage (pass 3): SeamDirective and LineDirective only;
never the patch classes or the world vertical.
```

## User-filter stage (pass 3)

`scaffold_core/user_filters/` runs after pass 2 and before Layer 5
(`run_pass_3_filters`; `PipelineContext.filter_snapshot`). It is not a layer.
Its options, classes and directives: G0 DD-55.

## Module contract (scaffold_core/layer_5_runtime/)

```text
islands.py   - island assembly: spanning tree of stitch decisions.
  Stitch gate (Level A): would-be-interior vertex set =
  mid-chain seam vertices tested |2pi - angle_sum| <= tolerance;
  chain endpoints excluded while they keep any remaining cut incidence
  (T-junction rule). SEAM_SELF always splits.
  A seam outside the tree stays cut unless the frame closes it (CLOSURE).
  Tree-edge priority (plan Slice P): rigid seams first (a straight hinge
  or a coplanar join between planar, unwarped patches; the same
  predicate, is_rigid_seam, decides what the rigid frame crosses), then
  the other accepted seams; longest first inside each group.
  Overlap gate (plan Slice U): a rigid stitch between two rigid parts
  stays cut when the smaller part, unfolded about the seam, would lie
  over the larger one; a non-rigid seam between two rigid parts stays
  cut; islands.unfold_rotation is the one unfolding for gate and frame.
  Quilts (plan Slice AH, G0 DD-55): an island is a quilt, the patches that
  lie together in UV as one chart. A SPLIT seam is never stitched,
  but for a later contact of a bevel junction, or its border with a
  patch of excluded faces alone. A JOIN
  seam is stitched without the angle gate when its patches are in
  different parts; it keeps the overlap gate only between two rigid parts
  over a rigid seam, otherwise it joins and the larger part's frame is
  kept. Tree order: rigid seams, then the other seams, then the JOIN seams;
  in a group the longer 3D length (PatchAdjacency.shared_length) first,
  equal lengths by the loops on their two sides, then in source order, the
  first in the source last (G0 DD-55; no name and no place decides). A strip with a declared form leaves the end
  seams its straight rails cannot carry (_leaving_ends, G0 DD-50).
  UV cut set (islands.uv_cut_chain_ids; SolveResult.uv_cut_chain_ids and
  uv_cut_source_edge_ids): every Chain with a source edge walked on two
  sides by the patch uses that no accepted decision stitched: seams
  between quilts, seams left cut inside a quilt, every SEAM_SELF Chain and
  every slit seam inside one patch. Mesh borders are cuts anyway and are
  not listed.

skeleton.py  - selection-wide solve:
  nodes = the source vertices where runs end, one per occurrence;
  one equation per RUN per axis connecting ITS OWN endpoints
  (the spike's chain-endpoint bug is contract-forbidden);
  axes = island-local AXIS_A/AXIS_B projected from the island lines in the
  island's unfolded frame (stitch-tree parallel transport);
  their direction is that of a run more than half of the axis length keeps
  to within tau, the seed line first, the longest first (slice AX-4);
  dense least squares per axis and per connected group of equations
  (axis_solve.py, plan Slice Z); in a rigid frame every group is
  anchored to the frame by the mean of its nodes' frame coordinate,
  without a frame only the largest group keeps its coordinates;
  snap and drift (plan Slice S): in the rigid frame a run takes an axis
  only within the planar tolerance angle (~5 degrees), and residuals up
  to 1 mm per metre of the island are drift: of its rigid frame's extent
  (the drift shared with the jog check, plan Slice U); without a frame,
  of the larger of its two axis spans, on both axes (plan Slice AK,
  skeleton._island_drift; before, the span along the solved axis), taken
  once with every signed run (plan Slice AM);
  lean (slice AX-3): a run on an axis welds its two ends into one
  coordinate across it. In the rigid frame a line with a run that leaves
  its axis by more than tau of its length is no weld: each run of the line
  gives its measured vector, as a bridge does, and keeps role and sign.
  Without a frame the weld stays: past a bend there is no common axis;
  signs: every equation takes its run's sign as given (lines, joins,
  corner orientation or frame); the solve compares no 3D
  directions (plan Slice AM; before, it turned an equation between the
  same two cross components by the dot product of run directions);
  spread safety: contradictory components -> UNCONSTRAINED, excluded,
  their vertices unpinned; residual reported;
  island lines: the lines of the lattice (MeshLattice.following) cut where
  the island does not stitch the hinge (CUT-3). The runs of a line run one
  way, along their uses; a line the island leaves closed has no ends and
  stays unsigned, with a diagnostic. A framed island checks its lines
  against the frame. In every island the lines of
  the two sides of a stitched Chain are then joined (plan Slice AK,
  frame_free.join_stitched_lines).
  Declared forms (slice CUT-F, G0 DD-50): an island with a form has no rigid
  frame and reads, inside a formed patch, the records of its form
  (form.form_relations) instead of the measured ones. _asked_lengths gives what the
  forms ask for; axis_solve solves it after the measured lengths, in the
  freedom they leave. A form that cannot be laid is refused by name
  (_unlaid_forms) and the island is solved again without it.

frame_free.py - the consumer of right corners in islands without a rigid
  frame (plan Slices X, AA, AD; split out of skeleton.py in Slice AF):
  axis bipartition, line orientation by the corner turn law, bridge
  vectors, the diagnostic for lines the corners never reach.
  join_stitched_lines (plan Slice AK, G0 DD-47), run after the line signs
  and before the bipartition: two signed runs of two different uses of a
  stitched Chain with the same segment_indices are one line; their
  relative factor is o_a * o_b * s_a * s_b (orientation signs of the uses,
  line signs of the runs) in a union-find with parity. Runs that overlap
  only in part are not joined. A pair that contradicts lines already
  joined keeps the line's orientation, with the diagnostic "stitched
  Chain sides disagree on their line orientation: ... -> one line, it
  keeps the orientation it had". A joined line keeps the id and
  orientation of its longest part (tie: the first in source order) and counts its
  stitched Chain once, and so does a line that goes on across a
  seam. It reads Layer 3 run fields, line signs and the island's
  stitched Chains only; it walks nothing.

axis_solve.py - the per-axis solve: components, equation groups, gauge,
  frame anchoring, residual tolerance and UNCONSTRAINED exclusion. Each
  own-axis run adds its sign times its length, the sign used as given
  (plan Slice AM: no 3D direction is compared; axis_span takes every
  signed run). AxisFit.asked holds what the declared forms ask for: it is
  solved second, with every group of measured lengths a rigid bar.

pins.py      - output model: vertex -> (uv, pinned flag, island id);
  stations (plan Slice Z): an axis run pins its inner source vertices at
  their arc-length points between its two end pins;
  runs left to the fill (IslandSkeleton.fill_run_ids) get no stations;
  form_outcomes: what became of every declared form.
uv_transfer.py - the ONLY bpy write boundary (G5 rule).
  write_pinned_uvs writes UVs+pins in the mesh's current mode without bpy
  operators. It does not call mode_set or unwrap; the artist runs
  Blender's U > Unwrap after the pins are written so the conformal fill
  is owned by Blender UI state.
  write_quilt_uvs (plan Slice AH) acts on the target object only. Before
  changing anything it refuses when the target is not visible, when a
  solved face is hidden (the unwrap skips hidden faces and then lays the
  visible ones differently) or when any other object is in Edit Mode. From
  Object Mode it saves the mesh's selection flags, deselects the other
  objects and enters Edit Mode. It writes the pins
  there, sets the seam flag of every edge of a solved face to "is a UV
  cut" for the duration of the call, selects the solved faces and runs
  Blender's conformal unwrap, so each quilt is one chart. A chart with
  fewer than two distinct pins is then rescaled so that its UV area is
  its 3D area. Finally it restores
  the seam flags, the exact vertex, edge and face selection flags, the
  mode, the object selection and the active object, also when the unwrap
  fails.
```

## Invariants (validation outputs, not hopes)

```text
1. axis-parallel: an axis-classified run's endpoints differ in UV only
   along its own axis (zero violations on flat-grid fixtures);
2. lstsq residual ~0 on developable grids; a residual above the
   island's drift (plan Slice S: 1 mm per metre of span; without a rigid
   frame, since plan Slice AK, of the larger axis span) must be
   accompanied by UNCONSTRAINED diagnostics, never silent smearing. A
   residual within the drift is spread by the solve (a closed outline
   whose mesh lengths miss closure by millimetres);
3. SEAM_SELF sides equal length in UV (band closure invariant);
4. degradation always carries diagnostics naming entities;
5. node/frame agreement (plan Slice N): in an island with a rigid unfolded
   frame, the occurrences unioned into one solve node coincide in that
   frame (node_frame_mismatches is a validation output);
6. line/frame agreement: in an island with a rigid unfolded frame an open
   island line runs one way along its axis (line_frame_conflicts is a
   validation output).
7. pin/frame agreement (plan Slice Z): in an island with a rigid unfolded
   frame every pinned run-end node lies within the island's drift of its
   frame position. No pin comes from an equation group that is not tied
   to a gauge: such a group is anchored to the frame, or unpinned with a
   diagnostic when the island has no frame.
8. stations (plan Slice Z): a station pin lies on the UV segment between
   its run's two end pins at its arc-length fraction and never replaces
   a run-end pin.
9. corner turn (plan Slice AA, G0 DD-51): at every Layer 3 RIGHT corner
   and every bridged right corner (plan Slice AD, G0 DD-52) whose two
   runs (arriving and leaving) have solved ends, the layout turns left at a convex
   corner and right at a reflex one, walking the loop. No island is
   mirrored and no line is flipped against its neighbours.
```

## Non-goals in G5a

Texel scale policy, packing, trim semantics, Layer 4 grammar,
WorldOrientation and curved-chain refinement (OQ-11 remainder). The world vertical of the
user-filter stage is not WorldOrientation; Layer 5 never reads it.
Placement and packing of charts are not done: quilts may overlap each
other in UV.

G5a has no order of runs or in-line sign of its own: the lines come from the
lattice (MeshLattice.following), cut by the island. Layer 5 must not
compensate for a missing step of a line by adding new order, loop-orientation,
BFS/greedy traversal or sign-propagation heuristics inside Layer 5 (the
relative orientation of whole lines is Layer 5's own, G0 DD-47: it flips
a line as a whole by Layer 3 RIGHT corners, plain or bridged, never one run). If a
fixture needs a line the lattice does not give, the correct G5a behavior is
to diagnose and degrade.

## Implemented status (H3)

```text
Layer 5 v0 is implemented in scaffold_core/layer_5_runtime/.

skeleton.py:
  selection-wide skeleton solve over the ends of directional runs;
  one length equation per directional run endpoint pair;
  island lines (CUT-3): a line of the lattice goes on inside one patch or
  through a hinge stitched in the island, so it splits at a cut seam and
  a ring opens exactly at the seam the island leaves cut; a closed line
  stays unsigned with a diagnostic; the check of invariant 6 goes to
  IslandSkeleton.line_frame_conflicts;
  rigid unfolded frame when no island patch is curved: each patch is
  rotated into the root plane along the stitch tree (rotation about the
  hinge Chain); the frame crosses only straight hinges (the Layer 3
  straight-hinge rule) or joins of coplanar patches (no rotation), warped
  n-gons and patches behind a bent hinge stay outside (OBLIQUE with a
  diagnostic);
  chain ends of a closed rim cut by a SEAM_SELF are matched to their own
  seam side through the face fan of the run's end edge;
  framed runs take AXIS_A / AXIS_B and their orientation sign from the
  unfolded direction (AXIS_A = longest island line, AXIS_B = root normal x
  AXIS_A, so islands are not mirrored); a run that is not
  parallel to its axis or leaves it by more than the island's drift is a jog
  (plan Slice T, slice CUT-8b): it alone goes OBLIQUE and its line keeps its
  axis;
  an island without a rigid frame bipartitions its lines into axes by the
  right corners of its patch surfaces (Layer 3 RunCornerRelation, plan
  Slice X), takes in-line run signs from its ordered
  island rails (plan Slice Q; a run on an unordered rail stays unsigned
  with a diagnostic and adds no length equation, but keeps its axis role,
  so it still joins its end nodes for the other axis), joins the lines of
  the two sides of a stitched Chain over the same segments (plan Slice
  AK) and orients the
  lines against each other by the turn of Layer 3 RIGHT corners (plan
  Slice AA, G0 DD-51): convex left, reflex right; no 3D directions;
  a right corner turned over one bridge run (Layer 3
  RunBridgedCornerRelation, plan Slice AD, G0 DD-52) links and orients
  the lines of its arriving and leaving runs the same way, and its
  OBLIQUE bridge is laid by one vector equation per axis from the two
  corner turns (IslandSkeleton.bridge_vector_by_run); a line the
  corners never reach stays OBLIQUE with a diagnostic naming it;
  contradictions are excluded as UNCONSTRAINED with diagnostics.

pins.py:
  run_skeleton_solve() orchestrates islands -> skeleton -> pinned UVs;
  pins are keyed by topology vertex occurrence (DD-37), so the two sides of
  a seam keep their own UV (plan Task Card M2); a run end on a seam-cut
  mid-chain vertex touches both seam sides and stays unpinned with a
  diagnostic;
  axis-parallel, SEAM_SELF length, node/frame and rail/line/frame checks
  are validation outputs.

uv_transfer.py:
  writes UV coordinates and pin flags only, and only on faces of the solved
  selection (Slice M1: faces outside it are never touched);
  a loop takes only the pin of its own vertex occurrence in its own patch,
  found through the face corner's Layer 2 face fan; there is no fallback to
  another patch's pin (Task Card M2);
  uses bmesh in Edit Mode and Object Mode (from_edit_mesh / from_mesh);
  write_pinned_uvs calls no bpy operators and performs no automatic
  unwrap; write_quilt_uvs (plan Slice AH) adds mode_set from Object Mode
  and one conformal unwrap with the UV cut set as seams, and restores the
  seam flags and the selection (see the module contract, and
  docs/agent_rules/blender_boundaries.md for what was tested).
```

## Blender workflow

```text
1. Select the target mesh faces, or select one mesh object in Object Mode
   to use all faces of that object.
2. Set the user filter in the Scaffold Graph debug panel if wanted
   (Split vertical from horizontal, Up axis, Angle; on, +Z and 45 by
   default in the panel).
3. Press Write UV (G5a), or Write UV and unwrap quilts.
4. Check the info-bar summary and console diagnostics.
5. After Write UV (G5a) only: in the UV Editor run U > Unwrap to fill the
   fabric between pinned rails. That unwrap uses the mesh's own seams, so
   seams the quilts stitched stay cuts there. Write UV and unwrap quilts
   runs the unwrap itself with each quilt as one chart.
```

Expected currently validated behavior:

```text
- cylinder tube with two seams: rectangular side band, one seam stitched
  inside the island and the other left open;
- extruded_cross: side band plus two separate cap islands;
- l_corridor_tunnel_seamed_folds: one island through the folds;
- artist_cyl32/Cylinder: 68 pins, residual about 4e-15, zero diagnostics
  in the validated capture;
- artist_cyl_multiseam (6 strips): 76 band pins on two straight rows,
  residual about 9e-7 (float32 capture noise), zero diagnostics.
```

Known limitation:

```text
artist_cross_band: the side band solves with aligned columns (before Slice N
its bottom row was silently mirrored: the closed rim's ends sat on the wrong
seam sides, residual 5e-15, zero diagnostics). The two planar end patches
close their loops only to 0.004; since plan Slice S the solve absorbs
drift of 1 mm per metre of island span, and they solve. (Since plan Slice
AK an island without a rigid frame measures that span as the larger of its
two axis spans, on both axes.)

artist_cyl_multiseam is RESOLVED (plan Slice L1). The collapse was a Layer 3
leak through curved shared Chains that welded the top and bottom rims into one
line. Layer 3 fixed it; the G5a solve itself is unchanged and must still not gain
local traversal heuristics.
```

## Tier 3 validation (buildings.blend, Blender 4.5.9, 2026-09)

`dev/tools/blender_smoke/` runs the real read and write boundaries headless on
the 13 seamed objects of the artist file; the baseline lives in
`dev/tools/blender_smoke/baselines/buildings_seamed.json`. All objects keep
zero axis-parallel violations, zero seam-length mismatches, zero opposite-side
family glue, zero loops changed outside the solved faces and zero node/frame
mismatches. At Slice N 60 of 62 islands have a rigid unfolded frame (the
frame-free bipartition no longer runs there), 97 of 10214 runs stay OBLIQUE,
and the remaining structure signals are 5 island lines through curved runs
and 10 patches outside a rigid frame (warped n-gons folded around a corner).

The numbers of the slices O-Z and AF-AM of 2026-11 are in git:
`git show e46cab5b:scaffold/docs/phases/G5a_skeleton_runtime.md`.
