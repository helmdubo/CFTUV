# AGENTS.md — Scaffold Core

Mandatory operating rules for AI agents working in this repository.

Scaffold Core is an immutable B-rep-inspired interpretation pipeline for topology-aware structural UV alignment.

This file is a router, not the full architecture.

Before changing UV recognition, joins or solve constraints, read
[From recognition to UV constraints](docs/architecture/design_decisions.md#from-recognition-to-uv-constraints).
Keep recognition, semantic relationships and solver constraints separate.

Full architectural contract:

```text
G0.md
```

Machine routing index:

```text
docs/context_map.yaml
```

---

## Current phase

```text
G5a - Skeleton Runtime (docs/phases/G5a_skeleton_runtime.md)
G4a - Layer 4 v0, the strip feature (docs/phases/G4a_strip_feature.md),
opened by the user in autonomous mode (plan decision 14), plus the bevel
kinds BEVEL_STRIP / BEVEL_JUNCTION approved by the user (G0 DD-54).
The user-filter stage scaffold_core/user_filters/ (pass 3, G0 DD-55, plan
Slice AH), opened by the user's direction that quilts are joined by
structure and split only by user filters.
G3 relation contracts remain frozen per G0; relation changes still
follow G3 rules below.
```

Allowed during G5a:

```text
scaffold_core/core/
scaffold_core/layer_0_source/
scaffold_core/layer_1_topology/
scaffold_core/layer_2_geometry/
scaffold_core/layer_3_relations/
scaffold_core/layer_4_features/
scaffold_core/layer_5_runtime/
scaffold_core/user_filters/
scaffold_core/pipeline/
scaffold_core/tests/
```

Forbidden during G5a:

```text
scaffold_core/api/
scaffold_core/ui/
```

Layer 4 holds the strip feature (G0 DD-50; its rails are two curved
opposite sides that bend the same way, plan Slice AJ) and the bevel kinds BEVEL_STRIP /
BEVEL_JUNCTION (G0 DD-54). With the option straighten_strips (button S) a
strip of either kind declares one form: its two rails are straight and
parallel. A further feature kind needs
the user's approval. Layer 5 may consume Layers 0-4 read-only and reads Layer 4
only through DeclaredForm and its sheet (layer_4_features/form.py). The user-filter stage (G0 DD-55) runs between
Layer 4 and Layer 5; Layer 5 reads it only through SeamDirective. bpy is allowed ONLY in
scaffold_core/layer_5_runtime/uv_transfer.py (the G5 write boundary).

Do not create future-phase directories.

---

## Read-only architecture

`G0.md` is read-only for agents.

Agents may read it. Agents may not modify it.

If a task conflicts with G0, stop and report:

- the conflicting G0 section;
- why the task cannot be completed under current G0;
- what amendment would be required.

---

## Routing table

Before coding, read only the routed docs needed for the task.

| Task | Read |
|---|---|
| Any change or review of the core: order of work, proof, report | `SKILL.md` |
| Any architecture question | `G0.md` |
| Active slice / Task Card roadmap | `docs/plans/uv_tracer_revision_plan.md` |
| Planning / Architect workflow | `docs/agent_rules/planning_workflow.md` |
| Codex workflow | `docs/agent_rules/codex_workflow.md` |
| Codex subagent workflow | `docs/agent_rules/codex_subagents.md` |
| Prompt templates | `docs/agent_rules/codex_prompt_library.md` |
| CFTUV migration / bridge | `docs/migration/cftuv_lessons.md` + `docs/migration/cftuv_bridge.md` |
| CFTUV parity fixtures | `docs/migration/cftuv_parity_fixtures.md` |
| G1 topology work | `docs/phases/G1_topology_snapshot.md` + `docs/layers/layer_1_topology.md` + `docs/architecture/segmentation_shell_policy.md` |
| G2 geometry facts | `docs/phases/G2_geometry_facts.md` + `G0.md` |
| G3 derived relations | `docs/phases/G3_derived_relations.md` + `G0.md` |
| Chain shape / line or curve per patch side | `docs/architecture/chain_shape_contract_draft.md` + `G0.md` DD-48 |
| G5a skeleton runtime / UV write | `docs/phases/G5a_skeleton_runtime.md` + `docs/agent_rules/blender_boundaries.md` |
| Layer 4 strip feature / DeclaredForm | `docs/phases/G4a_strip_feature.md` + `G0.md` DD-50 |
| User filters / world vertical option / quilts / UV cut set | `docs/phases/G5a_skeleton_runtime.md` + `G0.md` DD-55 |
| CFTUV reference scene / parity scoreboard | `dev/tools/cftuv_parity/README.md` |
| Patch segmentation / shell detection | `docs/architecture/segmentation_shell_policy.md` |
| Source mesh snapshot | `docs/layers/layer_0_source.md` |
| Import rule / new file | `docs/agent_rules/import_boundaries.md` |
| Bug fix / regression | `docs/agent_rules/minimal_patch_protocol.md` |
| New test | `docs/agent_rules/testing_rules.md` |
| Blender IO | `docs/agent_rules/blender_boundaries.md` |
| File split / new abstraction | `docs/agent_rules/anti_overengineering.md` |
| Design decision lookup | `docs/architecture/design_decisions.md` |

---

## G1 segmentation rule

Patch segmentation is seam-only by default.

Patch flood fill is blocked by:

```text
mesh/selection border
non-manifold selected edge
explicit Scaffold boundary mark
Blender UV Seam
```

Blender Sharp is not a default Patch boundary source.

A future optional command may support `make seams by sharps`, but Sharp must not become a hidden default segmentation source.

---

## G2 geometry rule

Layer 2 stores raw measured geometry facts only.

Allowed G2 facts:

```text
area
normal
centroid
length
chord direction
vertex position
degenerate geometry diagnostics
chain deviation from its chord
per-side side faces and their normals
patch area vector length (length of the sum of its triangle area vectors)
chain chord area vector (area vector of the chain closed by its chord)
```

Forbidden in Layer 2:

```text
H_FRAME
V_FRAME
WALL
FLOOR
SLOPE
WorldOrientation
DihedralKind
Feature
Pin
UV
```

Sawtooth/straightness work exists only as raw G2 geometry facts.

---

## G3 relations rule

Layer 3 stores derived relations over topology and geometry.
PatchQuadLadderRelation also reads the Layer 0 source face cycles (G0 DD-53).

## G3 relations status

Implemented in G3:

```text
PatchAdjacency
DihedralKind
RelationSnapshot
PatchChain incidence queries
ChainDirectionalRun
PatchChainDirectionalEvidence
LoopCorner v0
LocalFaceFanGeometryFacts
RunEndpointJunction v0 (G0 DD-44): the run ends at one source vertex, the node of the lattice; read by line_lattice, surface_paths and the display
PatchChainShapeRelation v0 (G0 DD-48; plan Slice W Stages A, B) per-side chain shape: surface line, surface curve or unresolved; a line stays within the tolerance at every vertex and turns at most 15 degrees in total (plan Slice AJ); one reader in Layers 3 and 5, the per-use chord shortcut of directional runs (G0 DD-30)
RunCornerRelation v0 (G0 DD-49; plan Slice X) evidence: STRAIGHT / RIGHT / OTHER corner between two run ends on one patch surface; read by the Layer 5 frame-free axis bipartition and line orientation
RunBridgedCornerRelation v0 (G0 DD-52; plan Slice AD) evidence: a right corner turned over exactly one bridge run between two OTHER corners; read by the Layer 5 frame-free bipartition, line orientation and bridge equations
PatchQuadLadderRelation v0 (G0 DD-53; plan Slice AE-1) evidence: the zero, one or two quad-ladder readings of an all-quad patch (columns, rails, ends, profile lines), pure topology; read by the Layer 4 bevel rule
Direction conventions and the corner turn law (G0 DD-51; plan Slice AA): a use walks its loop as its faces wind, an evidence follows its use, a reflex face corner is measured as reflex
Mesh lattice (G0 DD-56; lattice programme LAT-2): line_lattice.mesh_lattice builds it in pass 1, stored in the relation snapshot (and again for the sheet of a declared form, where a strip is straightened: form.declared_relations), from the relation snapshot, the Layer 2 facts and the Layer 0 indices of source order (no drift, no chord), which run each run goes on into (MeshLattice.following, CUT-3: the next run of its loop over a STRAIGHT corner, or the run behind a hinge whose two sides cover the same source edges when the pair is STRAIGHT; never from a SEAM_SELF side, over the tip of a cone or where the patch behind both runs turns), the one rule of it: Layer 4, the planner and Layer 5 read it, the spines too (they also go round a rim whose patch behind turns: surface_paths), each patch's lines (its runs that go on into each other, no Chain joined) and supports: every component of carrying relations (RIGHT and bridged corners, two groups; parallels, one group: the surface-line runs within the corner tolerance of their class's anchor, its longest run (a tie by source order), never a chain of neighbours, measured in the patch, on a fold only along a tangent common to all its faces) is a support, a contradictory one too, with its odd cycle named; its seed, group 0, is its strongest line (the longest; lengths within the line tolerance tie and a tie goes by source order), and each line records the relation it entered by; at each node (a RunEndpointJunction: a corner of a loop or a bend of a Chain) every pair of run ends has a relation: CORNER, SAME_CHAIN (the two sides of one source edge, of a Chain or of a slit, with its signed dihedral), ACROSS_HINGE (developed about the hinge runs at the node; it carries only through straight hinge runs, those along the same source edges on both sides, when every development is STRAIGHT or every one RIGHT, never OTHER) or AT_NODE (never carries); the skeleton joins supports by those carrying pairs into regions with one colouring or a named odd cycle; rings are named, and every vertex on a patch boundary inside the mesh has an angle defect, present by the corner tolerance alone (rule C; the Layer 2 error only marks it uncertain); a pair that carries STRAIGHT or RIGHT has a closure on the chords of its runs (exact by tau; no group, line or ring reads it); read by the spine links (surface_paths), by the planner for the wall ring it opens (seam_plan: a ring whose line goes on over each hinge, however exactly it closes), by the roles of the display (chain_relations.patch_chain_roles: the layer Compound spines and the UV graph, no decision; the planner's spines stay surface_paths), by the Structure Overlay (layers Lattice, Conflicts and Nodes; it shows a defect only at a node of the skeleton, where two carrying relations between lines with a group meet, and counts the rest) and inspection (pipeline.display.inspection.inspect_lattice); Layer 5 reads its lines and the directions inside a patch (direction_by_run), its groups only from LAT-7
Layer 4 v0 (G0 DD-50; plan Slices Y, AJ, CUT-F): strip feature candidates and instances; the rails are a rail pair, two opposite sides not straight on the surface whose Layer 2 chord area vectors, oriented by their uses, point opposite ways (they bend the same way); mirrored sides are no strip (NO_RAIL_PAIR)
Layer 4 bevel kinds (G0 DD-54; plan Slice AE-2): BEVEL_STRIP / BEVEL_JUNCTION records by the bound role, by the Layer 0 Blender Face Strength mark, or without them by a structural rule (candidates)
Declared form (G0 DD-26, DD-50, DD-54; CUT-F): with straighten_strips (off by default; button S only) an accepted strip, or an open bevel strip by role or mark whose rails are not both straight on its surface, says that its two rails are straight and parallel. The sheet (FeatureSnapshot.sheet) is the Layer 3 snapshot with the forms read into it; only the solver and islands._leaving_ends read it, the plan reads Layer 3. The form asks for its lengths in the freedom the measured lengths leave; it reads no edge or triangle inside the patch. Every form has a named outcome (SolveResult.form_outcomes): APPLIED, REFUSED or REPLACED
User-filter stage (G0 DD-55; plan Slice AH): scaffold_core/user_filters/, pass 3 between Layer 4 and Layer 5; with the user option world_up (a direction in the mesh's own space; None by default, and then the stage emits nothing) each patch is HORIZONTAL or VERTICAL, and a seam gets a SeamDirective: SPLIT between the two classes, JOIN between a bevel by mark and a patch of its class. Layer 5 islands are quilts; island assembly reads only the SeamDirectives, and the solve states the UV cut set; uv_transfer.write_quilt_uvs lays each quilt as one chart by Blender's conformal unwrap and restores the user's seams. The vertical is not WorldOrientation and feeds nothing into Layers 1-4
```

Which run a line goes on into is MeshLattice.following, the one rule of it
(G0 DD-56). Direction families, the scaffold graph, AlignmentClass and
PatchAxes were removed in CUT-4 (G0 v1.30); do not bring them back. Layer 5
takes its island lines from the lattice
(MeshLattice.following), cut where the island does not stitch the hinge; the
runs of a line run one way, along their uses, and a line left closed stays
unsigned. It then joins the lines of the two sides of a stitched
Chain where their runs cover the same Chain segments (identity, not
evidence: one UV per vertex in a quilt; plan Slice AK, G0 DD-47), and absorbs drift of 1 mm per metre of
its larger axis span, taken with every signed run (G0 DD-52). The axis
solve takes every equation's sign as given and compares no 3D
directions (plan Slice AM).

PatchChainShapeRelation v0 has one reader: directional runs take the chord
shortcut of a zigzag Chain per PatchChain use, only where the whole Chain is
one surface line on that side (plan Slice W Stage B, G0 DD-30). Nothing else
in Layer 3 or Layer 5 reads it. A curve record and a multi-segment line as
one run are later stages of `docs/architecture/chain_shape_contract_draft.md`.

Archived tracer spike (consumer tooling outside scaffold_core, preserved at Git revision `a47b8568`):

```text
dev/tools/tracer_spike/
```

The tracer spike consumes pipeline outputs like the debug addon. It must not
be imported by scaffold_core and must not move solve logic into the core.

Deferred in G3:

```text
WorldOrientation
```

Forbidden during G3:

```text
Layer 4 Feature Grammar
Layer 5 Runtime/Solve
UV transfer
API
UI
Blender add-on wrapper
```

Layer 3 must not import or depend on Layer 4 features, Layer 5 runtime/solve,
UV transfer, API, UI or Blender modules.

---

## Import rules

Allowed layer direction:

```text
Layer 0 → Layer 1 → Layer 2 → Layer 3 → Layer 4 → Layer 5
```

Lower layers must not import higher layers.

The user-filter stage `scaffold_core/user_filters/` sits between Layer 4 and
Layer 5. It imports `core`, `ids`, Layer 2 measures and the Layer 4 model,
never Layer 5. Layer 5 and `pipeline/` may import it; Layers 0-4 must not.

`pipeline/` may import layers.

`pipeline/display/` holds what the Structure Overlay and Inspect UV Graph show.
It reads the core and the plan. Nothing outside it may import it, and no
decision lives there (G0 DD-56; `docs/agent_rules/import_boundaries.md`).

Layers must not import:

```text
pipeline.passes
```

Limited exception: layer builders may type-import `pipeline.context.PipelineContext` if needed.

---

## Blender boundaries

Mesh read boundary:

```text
scaffold_core/layer_0_source/blender_io.py
```

UV write boundary, introduced only in G5:

```text
scaffold_core/layer_5_runtime/uv_transfer.py
```

Blender add-on UI code may import `bpy`, but it must not duplicate core logic.

---

## Anti-overengineering

Do not create:

```text
utils.py
helpers.py
common.py
manager.py
factory.py
service.py
registry.py
```

Do not add new top-level directories without architectural review.

Prefer frozen dataclasses and simple functions over service classes.

Split a file only when the rule in `docs/agent_rules/anti_overengineering.md` allows it.

---

## Minimal Patch Protocol

For bug fixes, regressions and small corrections:

- identify exact file/function/line range before editing;
- apply the smallest patch;
- do not refactor;
- do not rename;
- do not reformat unrelated code;
- separate `PATCH` from `NOTES`.

Full protocol:

```text
docs/agent_rules/minimal_patch_protocol.md
```

---

## Add-on metadata

Recommended Blender add-on metadata:

```python
bl_info = {
    "name": "Scaffold",
    "author": "...",
    "version": (0, 1, 0),
    "blender": (4, 0, 0),
    "category": "UV",
    "description": "Structural UV for architectural meshes",
    "location": "UV Editor > Sidebar > Scaffold",
}
```

`category = "UV"` is intentional.

---

## Final checklist

```text
[ ] I read the routed docs.
[ ] I stayed within current phase scope.
[ ] I did not create future-phase directories.
[ ] I did not introduce forbidden imports.
[ ] I did not add utils/helpers/managers/services.
[ ] I did not mutate lower-layer data from a higher layer.
[ ] I added or updated tests.
[ ] I did not reintroduce H/V or WALL/FLOOR/SLOPE as primary topology or geometry facts.
[ ] If this was a bug fix, I followed Minimal Patch Protocol.
```

When in doubt, choose the simpler structure.
