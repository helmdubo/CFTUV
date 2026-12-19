# G3 - Derived Relations

G3 derives relation snapshots from immutable topology and raw geometry facts.

## Scope

Allowed:

- Layers 0-2 as inputs
- Layer 3 - Derived Relations
- Pipeline relation-building integration
- Diagnostics and G3 synthetic tests

Forbidden in G3:

- Layer 4 Feature Grammar
- Layer 5 Runtime/Solve
- FeatureRule / FeatureCandidate / FeatureInstance / FeatureConstraint
- UV transfer
- Blender UI package

## G3 package tree

These core implementation directories are allowed in G3:

```text
scaffold_core/core/
scaffold_core/layer_0_source/
scaffold_core/layer_1_topology/
scaffold_core/layer_2_geometry/
scaffold_core/layer_3_relations/
scaffold_core/pipeline/
scaffold_core/tests/
```

Forbidden future directories:

```text
scaffold_core/layer_4_features/
scaffold_core/layer_5_runtime/
scaffold_core/api/
scaffold_core/ui/
```

## Layer 3 Relations

Implemented:

- G3a - PatchAdjacency / DihedralKind / RelationSnapshot
- G3b1 - PatchChain incidence queries
- G3b2 - conservative ChainContinuationRelation
- G3c0 - ChainDirectionalRun
- G3c1 - PatchChainDirectionalEvidence
- G3c6 - LoopCorner v0
- LocalFaceFanGeometryFacts as Layer 2 geometry evidence consumed by Layer 3
- RunEndpointJunction (G0 DD-44)
- MeshLattice (G0 DD-56)

Deferred:

- WorldOrientation
- Layer 4 Feature Grammar
- Layer 5 Runtime / Solve

The records of G3c2-G3c5 and G3c7-G3c11 (direction classes, endpoint samples,
the scaffold graph and its continuity evidence) and the direction families were
removed by the lattice programme, the last of them in slice CUT-4: no decision
read them. Their contracts are in the git history of this file; what replaced
them is the lattice (G0 DD-56).

## Terminology

Current terminology for the final boundary graph model:

| Term | Meaning |
|---|---|
| `PatchChain` | Final patch-local oriented occurrence of a Chain in a BoundaryLoop. |
| `PatchChainDirectionalEvidence` | Derived directional measurement for a PatchChain. |
| `LocalFaceFanGeometryFacts` | Local owner-normal geometry evidence. |
| `LoopCorner` | Patch-local transition between adjacent PatchChains in one BoundaryLoop. |
| `RunEndpointJunction` | Implemented (G0 DD-44): the ends of directional runs at one source vertex. It is the node of the lattice. |
| `MeshLattice` | Implemented (G0 DD-56): the lines of every patch, the relations of every pair of run ends at a node, which run a line goes on into, the supports and their conflicts. |
| `PatchChainShapeRelation` | Implemented v0 (G0 DD-48): per PatchChain use, each piece between surface corners is a surface line, a surface curve or unresolved. One reader: the per-use chord shortcut of directional runs (DD-30). |
| `RunCornerRelation` | Implemented v0 (G0 DD-49): the corner between two run ends on one patch surface, STRAIGHT, RIGHT or OTHER. Read by the Layer 5 frame-free axis bipartition and line orientation (G0 DD-51). |
| `RunBridgedCornerRelation` | Implemented v0 (G0 DD-52): a right corner turned over one bridge run (two consecutive OTHER corners whose turns add up to a right angle). Read by the Layer 5 frame-free axis bipartition, line orientation and bridge equations. |
| `PatchQuadLadderRelation` | Implemented v0 (G0 DD-53): the zero, one or two ladder readings of a patch whose faces are all quads (columns between two rails, two ends or a closed ring). Pure topology. Read by the Layer 4 bevel rule (G0 DD-54). |

These are evidence or derived relation records; they are not Layer 1 topology.

## G3b1 PatchChain incidence

G3b1 implements PatchChain incidence queries as derived views over Vertex.
It does not implement disk-cycle ordering.
It does not implement ChainContinuationRelation.

## G3b2 — Conservative ChainContinuationRelation

Scope:
- Define continuation relations at topology vertices.
- Use G3b1 PatchChain incidence queries as input.
- Implement conservative TERMINUS / SPLIT first.
- SMOOTH / TURN are allowed only for trivial synthetic fixtures in Task E.
- Do not solve OQ-11.
- Do not create WorldOrientation.
- Do not mutate or re-id Layer 1 Chains.

Concept:

```text
At this Vertex, does this PatchChain continue into another PatchChain?
```

Conservative kinds for Task E:

```text
TERMINUS:
  A PatchChain reaches a Vertex and has no safe continuation candidate.

SPLIT:
  A PatchChain reaches a Vertex and multiple continuation candidates exist,
  but G3b2 cannot choose one safely.

SMOOTH:
  Deferred by default.
  Task E may support only on trivial synthetic fixtures where geometry is unambiguous.

TURN:
  Deferred by default.
  Task E may support only on trivial synthetic fixtures where geometry is unambiguous.
```

G3b2 conservative implementation must prefer TERMINUS/SPLIT over false
SMOOTH/TURN.

Proposed future model contract for Task E:

```python
@dataclass(frozen=True)
class ChainContinuationRelation:
    vertex_id: VertexId
    source_patch_chain_id: PatchChainId
    target_patch_chain_id: PatchChainId | None
    kind: ContinuationKind
    confidence: float
    evidence: tuple[Evidence, ...] = ()
```

Notes:
- `target_patch_chain_id = None` for TERMINUS.
- SPLIT is represented as one relation from the source use with no selected
  target. Candidate count is retained in evidence.
- No ContinuationId is required in the first implementation.
- RelationSnapshot may store continuations as a tuple.

Acceptance for Task E:
1. Continuation relations derive from Layer 1 + Layer 2 + G3b1 incidence only.
2. TERMINUS is produced when no safe target exists.
3. SPLIT is produced when multiple candidates exist.
4. SMOOTH / TURN are absent or fixture-only.
5. No Layer 1 Chain identity changes.
6. No H/V, WALL/FLOOR/SLOPE, Feature, Runtime, UV, or Solve terms.
7. Tests cover simple terminus, ambiguous split, non-manifold ambiguity, and skipped full-continuation policy.

## G3c0 - Chain directional refinement view

G3c0 implements `ChainDirectionalRun` as a Layer 3 derived view from Layer 2
segment geometry.

Scope:
- Derive direction-ready runs from `ChainGeometryFacts.segments`.
- Preserve Layer 1 Chain identity.
- Emit one run for one-segment, `STRAIGHT`, or `SAWTOOTH_STRAIGHT` Chains.
- Split `UNKNOWN`, closed, or direction-unstable polygonal Chains by adjacent
  segment direction compatibility.
- Do not merge across closed-loop wrap in v1.

This is a partial OQ-11 decision for straight/turning polygonal Chains only.
Curved policy, sawtooth tuning, user split marks, closed-loop wrap merge,
advanced corner detection and relation to disk-cycle ordering remain unresolved.

## G3c1 - Chain directional PatchChain evidence

G3c1 implements `PatchChainDirectionalEvidence` as a patch-local directional
occurrence derived from `ChainDirectionalRun` plus Layer 1 `PatchChain`.

Scope:
- Preserve per-PatchChain membership: the two uses of a Chain may lie on different lines.
- Reverse direction and source endpoints for negatively oriented PatchChains.
- Preserve Layer 1 Chain, PatchChain, BoundaryLoop and Patch identity.
- `PatchChainDirectionalEvidence` is derived directional evidence for a PatchChain.
  It is not a competing PatchChain identity.

## G3c6 - LoopCorner

G3c6 introduces `LoopCorner` as the patch-local transition between adjacent
PatchChains inside one BoundaryLoop at one materialized Vertex occurrence.

LoopCorner is patch-local. It is no node of the lattice by itself.

Implementation status:
- LoopCorner is implemented as a Layer 3 derived relation.
- One LoopCorner is built per BoundaryLoop position from final PatchChains.
- For the cylinder tube fixture this produces exactly four LoopCorners.

## Rules

Layer 3 is derived from:

```text
Layer 1 topology
Layer 2 geometry
Layer 0 overrides, where explicitly supported
```

Layer 3 must not depend on:

```text
Layer 4 features
Layer 5 runtime/solve
UV transfer
Blender UI
```

`DihedralKind` is an attribute of `PatchAdjacency`, not of `Chain`.

A query by Chain must return a list of adjacency records, not a single
dihedral value.

Signed dihedral computation must use both PatchChain orientations.

WorldOrientation labels must not feed the lines and directions of the lattice.

## G3a Acceptance

G3a is acceptable when:

1. `test_forbidden_imports.py` passes.
2. `test_module_docstrings.py` passes.
3. Patch adjacency is derived from shared two-patch Chains.
4. Border, SEAM_SELF and non-manifold Chains do not produce normal adjacency.
5. `DihedralKind` is stored on `PatchAdjacency`.
6. Pipeline output can carry a relation snapshot.
7. Layer 3 does not import Layer 4, Layer 5, API, UI or Blender modules.
8. Layer 3 stores no H/V, WALL/FLOOR/SLOPE, Feature, runtime, UV, or solve roles.
9. G3a relation builder does not use `WORLD_UP`.

## PatchChainShapeRelation v0

Implemented (G0 DD-48, plan Slice W Stage A). Per PatchChain use, each piece
between surface corners is a SURFACE_LINE, a SURFACE_CURVE or UNRESOLVED,
judged on that use's own patch surface from Layer 2 face-fan angle sums, and
cross-checked against the chain plane tilt. A piece is SURFACE_LINE only
when `roundoff.is_line` holds: every interior surface turn is within
tau_angle (`roundoff.ANGLE_TOLERANCE`, 0.1 rad) and its accumulated turn
(the largest absolute partial sum of its signed vertex surface turns) is at
most tau_line (`roundoff.LINE_TURN_TOLERANCE`, 15 degrees; plan Slice AJ,
one tolerance per concept since LAT-4): a zigzag stays a line, a slow arc
is a curve. The evidence data records `accumulated_turn`; the bound is not
stored, it is the one tau_line of roundoff (read by `line_measures`). Its one
reader in Layers 3 and 5 is the per-use chord shortcut of directional runs (Stage B, G0 DD-30): a zigzag Chain is
one run only for a use where it is one surface line. Contract and later
stages:
`docs/architecture/chain_shape_contract_draft.md`.

## RunCornerRelation v0

Implemented (G0 DD-49, plan Slice X). One record for the END of a run and the
START of the next run in the walk of their loop, with the patch's interior
angle there: STRAIGHT (the IN_PATCH_GEODESIC case), RIGHT (90 or 270 degrees)
or OTHER. The angle is the Layer 2 face fan that holds the faces beside the two
runs, so each pass of the boundary through one vertex reads its own sector. A
pair without one such fan is named RUN_CORNER_UNMEASURED. Evidence only; Layer 5 reads the RIGHT corners to
split the lines of a frame-free island into two axes.

## RunBridgedCornerRelation v0

Implemented (G0 DD-52, plan Slice AD). A directional run is straight on its
patch surface, so the boundary turns only at corners. One record for an
arriving run, a bridge run and a leaving run of one loop whose two corners
are RunCornerRelations of kind OTHER and whose turns add up to a right
angle (the combined angle theta1 + theta2 - pi is RIGHT by the DD-49
rule). No length is read; only two consecutive corners are summed, so a
chain of OTHER corners may give overlapping records. Built from the corner
records alone (`run_corners.py`). Evidence only; Layer 5 reads it in
islands without a rigid frame as it reads a RIGHT corner, and lays the
bridge by its two turns.

## PatchQuadLadderRelation v0

Implemented (G0 DD-53, plan Slice AE-1; `quad_ladders.py`). A patch whose
faces are all quads may be read as a ladder: columns are edge-ring walks
across the patch over interior edges, and a reading is a set of columns
that covers every face once and forms one path (two rails, two ends) or one
orientable cycle (a closed ring). A patch has zero, one or two readings;
all are kept in a fixed order that carries no meaning, and none is chosen.
A reading stores its columns, rails, ends, the uses they lie on and the
profile lines that tie rail A vertex i to rail B vertex i. It is the first
Layer 3 record built from the Layer 0 face cycles, and it reads no
geometry at all, so noise and curvature cannot change it. Evidence only;
the Layer 4 bevel rule chooses a reading.
