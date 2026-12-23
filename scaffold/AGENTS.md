# AGENTS.md — Scaffold Core

The map of boundaries and routes of the topology core `scaffold/scaffold_core`.
The contract is `G0.md`; where this file disagrees with it, G0 wins. Paths are
relative to `scaffold/`. A test holds this file to 150 lines: a rule that can
fail goes into a test, the reason of a decision into G0.

## Start by role

| Role | Read, in this order | Do not read |
|---|---|---|
| Coordinator | this file, `docs/ROLES.md`, `docs/STATE.md`, `docs/GATES.md`, the spec of the active gate | raw test logs, spike code |
| Gate Lead | this file, `SKILL.md`, `docs/ROLES.md` ("Жизнь гейта", "Когда проверяет Advisor", "Stop & Escalate"), `docs/STATE.md`, your gate spec, the DDs it names | other gates |
| Slice subagent | this file, `SKILL.md`, your slice in the gate spec, the DDs and files it names | `docs/STATE.md`, `docs/GATES.md`, `docs/ROLES.md`, other slices |
| R&D subagent | this file, the question you were given | `docs/STATE.md`, `docs/GATES.md` |
| Advisor | `SKILL.md`, the gate spec, the raw diff against main, the tests, the headings of `G0.md` and the DDs the diff touches | anybody's summary of the diff |

Who may change, decide and merge: `docs/ROLES.md`.

## Contract

`G0.md` holds the design decisions (DD) and the open questions (OQ). Open it by
section, never whole:

```text
git grep -n "^## DD-" G0.md
```

Only the Coordinator changes `G0.md`: a commit of its own with a changelog
entry. Anybody else who finds that a task contradicts G0 stops and reports the
section, why the task cannot be done under it and the text that would be needed.

Before changing UV recognition, joins or solve constraints, read
[From recognition to UV constraints](docs/architecture/design_decisions.md#from-recognition-to-uv-constraints).
Keep recognition, semantic relationships and solver constraints separate.

## Phase and directories

Current phase: G5a, the skeleton runtime, with G4a (Layer 4 v0) and the
user-filter stage open. `docs/context_map.yaml` lists the allowed and the
forbidden directories; `scaffold_core/tests/test_forbidden_imports.py` reads it.
`scaffold_core/api/` and `scaffold_core/ui/` do not exist: create no
future-phase directory and no new top-level directory. A further feature kind
in Layer 4 needs the user's approval.

## Layers

| Layer | Holds | Never |
|---|---|---|
| 0 `layer_0_source` | the immutable snapshot of the Blender mesh; `blender_io.py` is the only mesh read boundary | topology decisions |
| 1 `layer_1_topology` | patches, chains, loops, PatchChain uses | H/V roles, WALL / FLOOR / SLOPE, geometry measures |
| 2 `layer_2_geometry` | raw measured facts: area, normal, centroid, length, chord and the deviation from it, positions, the normals of the side faces, area vectors, degenerate-geometry diagnostics | H_FRAME, V_FRAME, WALL, FLOOR, SLOPE, WorldOrientation, DihedralKind, Feature, Pin, UV |
| 3 `layer_3_relations` | relations derived from Layers 1-2, the Layer 0 source order and its face cycles (DD-53); the mesh lattice (DD-56) | imports of Layer 4, Layer 5, Blender; trace paths, UV directions, solve behaviour |
| 4 `layer_4_features` | the strip feature (DD-50), the bevel kinds (DD-54), the declared form of button S (DD-26) | a decision of the solve |
| `user_filters` | the user's split of quilts, between Layer 4 and Layer 5 (DD-55) | WorldOrientation; anything fed back into Layers 1-4 |
| 5 `layer_5_runtime` | quilts, the skeleton solve, the UV write | a change of a lower layer's records |

Rules that the table does not say:

- Patch segmentation is seam-only. Flood fill stops at a mesh or selection
  border, a non-manifold selected edge, a Scaffold boundary mark and a Blender
  UV Seam. Blender Sharp is never a hidden boundary source.
- The result of a layer is immutable: a higher layer or a choice of the user
  lays a record beside it, never over it.
- Which run a line goes on into is `MeshLattice.following`, the one rule of it
  (DD-56). Direction families, the scaffold graph, AlignmentClass and PatchAxes
  were removed (G0 v1.30): do not bring them back.
- Layer 5 reads Layer 4 only through `DeclaredForm` and its records
  (`layer_4_features/form.py`, `form_relations`), and the user-filter stage only through
  `SeamDirective` and `LineDirective`. Island assembly also develops a patch by a Layer 4
  `Transition` that the plan hands it: never a pin, never a join.
- The axis solve takes the sign of every equation as given and compares no 3D
  directions.
- No cap, wall or floor semantics to repair a structural gap: find the
  structural cause.
- `dev/tools/` consumes the output of the pipeline. The core never imports it
  outside its tests, and no solve logic moves there.

## Imports

```text
Layer 0 -> Layer 1 -> Layer 2 -> Layer 3 -> Layer 4 -> user_filters -> Layer 5
```

- A lower layer never imports a higher one.
- `pipeline/` imports layers; a layer never imports `pipeline.passes`. A layer
  builder may type-import `pipeline.context.PipelineContext`.
- `pipeline/display/` holds what the Structure Overlay and Inspect UV Graph
  show. No core module outside it imports it, and no decision lives there.
- `bpy` in the core: only `layer_0_source/blender_io.py` reads the mesh and only
  `layer_5_runtime/uv_transfer.py` writes UV.

Details: `docs/agent_rules/import_boundaries.md`. The test:
`scaffold_core/tests/test_forbidden_imports.py`.

## Shape of the code

No module named `utils.py`, `helpers.py`, `common.py`, `manager.py`,
`factory.py`, `service.py`, `base.py`, `framework.py` or `registry.py`. Frozen
dataclasses and plain functions before service classes. When a file may be
split: `docs/agent_rules/anti_overengineering.md`.

## Routes

Read only what the task needs. A file marked *by section* is opened like G0:
`git grep -n "^## " <file>`, then the one section.

| Task | Read |
|---|---|
| Any change or review of the core: order of work, proof, report | `SKILL.md` |
| Roles, rights, the life of a gate, stop and escalate | `docs/ROLES.md` |
| What is open, debts, traps | `docs/STATE.md` |
| The epic and its gates | `docs/GATES.md`, then one file of `docs/gates/` |
| An architecture question | `G0.md` *by section* |
| Layer 0, the source snapshot | `docs/layers/layer_0_source.md` |
| Layer 1, segmentation, shells | `docs/phases/G1_topology_snapshot.md`, `docs/layers/layer_1_topology.md`, `docs/architecture/segmentation_shell_policy.md` |
| Layer 2 facts | `docs/phases/G2_geometry_facts.md` |
| Layer 3 relations, the lattice | `docs/phases/G3_derived_relations.md` *by section*, G0 DD-56 |
| Chain shape, line or curve per patch side | `docs/architecture/chain_shape_contract_draft.md`, G0 DD-48 |
| Layer 4, strips, bevels, DeclaredForm | `docs/phases/G4a_strip_feature.md`, G0 DD-50, DD-54 |
| Layer 5, quilts, user filters, the UV write | `docs/phases/G5a_skeleton_runtime.md` *by section*, G0 DD-55, `docs/agent_rules/blender_boundaries.md` |
| A new file or import | `docs/agent_rules/import_boundaries.md` |
| A new test, the test tiers, Blender smoke | `docs/agent_rules/testing_rules.md`, `dev/tools/blender_smoke/README.md` |
| CFTUV as an algorithm oracle | `docs/migration/cftuv_bridge.md`, `docs/migration/cftuv_lessons.md` |
| CFTUV parity | `docs/migration/cftuv_parity_fixtures.md`, `dev/tools/cftuv_parity/README.md` |

When in doubt, choose the simpler structure.
