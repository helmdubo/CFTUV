# Design Decisions - Scaffold Core

This file mirrors the authoritative DD register in `G0.md`.

Agents may read this file for quick lookup. If it disagrees with `G0.md`, `G0.md` wins.

## From recognition to UV constraints

Apply DD-06, DD-14, DD-15, DD-18, DD-26, DD-49 and DD-55 together.

1. Geometry supplies measurements. A tolerance may identify a candidate such as a RIGHT corner. Preserve the measured shape and the source occurrences.
2. Resolve the meaning of a candidate from its relationships. Track which PatchChains share a support, which full rails belong to a strip, which contacts reach a junction and which seams are cut. A decision must identify its supporting relations and its scope.
3. Pass accepted feature constraints and seam directives through their respective interfaces. The solver checks compatibility with the connected skeleton and explicit guides before imposing a hard equality. A recognition tolerance alone cannot justify fixing U or V. When support is ambiguous or a trial fails, record the outcome and preserve the last valid solution.

For example, two unequal intervals on opposite rows can require a sloping side even when a corner is classified RIGHT. Test that the slope survives and that the opposite support stays straight. For bevels, test the actual sewn contact of a junction as well as the island count. Keep algorithm selection out of the artist's list of UV options.

## Glossary

### Current / implemented or conceptually active

| Term | Meaning |
|---|---|
| `Chain` | Shared/logical boundary run referenced by one or more PatchChains. |
| `PatchChain` | Final patch-local oriented occurrence of a Chain in a BoundaryLoop. |
| `BoundaryLoop` | Final ordered sequence of PatchChains. |
| `LocalFaceFanGeometryFacts` | Local owner-normal geometry evidence; not graph topology. |
| `ChainDirectionalRun` | Direction-ready measured run derived from Chain geometry. |
| `PatchChainDirectionalEvidence` | Derived directional measurement for a PatchChain; not competing PatchChain identity. |
| `LoopCorner` | Patch-local transition between adjacent PatchChains in one BoundaryLoop. |
| `RunEndpointJunction` | The ends of directional runs at one source vertex: the node of the lattice (DD-44). |
| `MeshLattice` | The lines, the relations of every pair of run ends at a node and the direction groups (DD-56). |

### Future / reserved nomenclature, not implemented yet

| Term | Meaning |
|---|---|
| `WorldOrientation` | Future/deferred parallel semantic overlay. The world vertical of the user-filter stage (DD-55) is a user option, not WorldOrientation. |

Future terms reserve naming and constraints only. They must not be implemented
outside explicit phase work.

## Core decisions

- **DD-01 - Topology is immutable snapshot.** Scaffold Core does not mutate topology in place.
- **DD-02 - PatchChain is mandatory.** All oriented boundary use is represented through `PatchChain`.
- **DD-03 - Topology and geometry are separate.** Layer 1 stores incidence/orientation; Layer 2 stores measured geometry.
- **DD-04 - H/V is not a primary stored role.** H/V-like labels are derived runtime/debug labels.
- **DD-05 - WALL/FLOOR/SLOPE is not a primary patch type.** World-facing semantics are deferred semantic overlays, not Layer 1 facts. The HORIZONTAL / VERTICAL class of the user-filter stage (DD-55) is a user filter's verdict inside that stage, not a patch type.
- **DD-06 - Relations are derived caches with provenance.** A relation names the runs, pieces and corners it was derived from; it carries no confidence and no free-form evidence (CUT-6).
- **DD-07 - A direction belongs to a PatchChain, not to a Chain.** The two uses of one Chain may lie on different lines, in different direction groups of their patches (DD-56).
- **DD-08 - Removed (CUT-4).** The main direction of a patch is the direction of its strongest line (DD-56).
- **DD-09 - Continuation is a Layer 3 relation.** Old ContinuationEdge becomes ChainContinuationRelation.
- **DD-10 - Dihedral is a PatchAdjacency relation.** Signed dihedral references patch pair, shared Chain and both PatchChains.
- **DD-11 - WorldOrientation is a deferred derived relation namespace.** SurfaceRole, WorldEdgeKind and WorldCornerKind are future derived semantics. The world vertical of the user-filter stage (DD-55) is a user option of that stage, not WorldOrientation, and creates none of these records.
- **DD-12 - Base WorldOrientation does not depend on Runtime/Solve.** Solve output must not redefine world semantics. Still holds: the user-filter stage runs before Layer 5 and reads no solve output.
- **DD-13 - Directions do not use WorldOrientation.** The lines and direction groups of the lattice come from patch-local directional evidence only. They must not use WORLD_UP vector bias, SurfaceRole labels or WorldOrientation labels. Still holds: the world vertical of the user-filter stage feeds nothing into Layers 1-4.
- **DD-14 - Runtime solve consumes lower layers only.** Runtime solve must not discover or mutate topology, geometry or base relations. It also consumes the user-filter stage (DD-55), and only its SeamDirectives and LineDirectives.
- **DD-15 - Feature recognition returns candidates, not decisions.** Rules produce FeatureCandidates; resolver produces FeatureInstances.
- **DD-16 - Full rebuild is preferred in v1.** Correctness and debuggability beat incremental complexity.
- **DD-17 - User overrides are inputs, not topology mutations.** Overrides affect rebuild interpretation.
- **DD-18 - Skeleton solve supports optional declared forms.** A DeclaredForm and the records it gives (form.form_relations, no second lattice) are the Layer 4 to Layer 5 bridge. SeamDirectives of the user-filter stage (DD-55) are a separate input of Layer 5 island assembly; LineDirectives (DD-57) are an input of the skeleton; neither carries a feature.
- **DD-19 - Two-pass maximum in v1.** No iterative feature/solve convergence loop.
- **DD-20 - Suppressed candidates are retained.** Suppressed/rejected/weak candidates are inspectable diagnostics.
- **DD-21 - Detail generation is external.** Detail/decal/wear systems consume Scaffold APIs.
- **DD-22 - SEAM_SELF is first-class.** Two PatchChains of one Chain in one Patch is supported.
- **DD-23 - Removed (CUT-4).** A patch may hold several supports, each with at most two direction groups (DD-56).
- **DD-24 - Direction clustering is conservative in v1.** Straight-like PatchChains only, chord direction only, fixed tolerance.
- **DD-25 - Layer 3 is frozen after Pass 1.** Pass 2 may consume Layer 3 but must not write to it.
- **DD-26 - DeclaredForm is first-class.** It says that the two rails of a patch are straight and parallel, and it is the only channel from accepted features into solve. The user-filter stage (DD-55) is not a feature: it reaches the solve only through SeamDirectives and LineDirectives.
- **DD-27 - G1 Patch segmentation is seam-only by default.** Patch flood fill is blocked by border, non-manifold selected edge, explicit Scaffold boundary mark, and Blender UV Seam. Blender Sharp is not a default boundary source.
- **DD-28 - G1 Shell detection ignores Patch boundaries.** Shells are selected-face edge-connected components. Seams and explicit Patch boundaries may split Patches but do not split Shells. Vertex-only contact does not connect Shells.

## DD-29 - Chain coalescing is staged

Layer 1 materializes final PatchChains from raw boundary elements.

Raw boundary sides, atomic source edges, draft boundary runs and raw boundary
cycles are builder internals. They are not public model entities.

Boundary coalescing uses topology/materialization context only:
- boundary run kind;
- Patch context;
- seam/cut side;
- neighbour context;
- loop materialization.

Border runs may coalesce into ordered Chains when materialization policy
identifies them as one final PatchChain.

Reason:
Cylinder tube without caps + one seam cut showed that edge-atomic border Chains
prevent correct materialized BoundaryLoop construction. Border ring runs must
be allowed to coalesce into final PatchChains.

Geometry may later describe or classify a final PatchChain, but it must not
create a competing public PatchChain identity.

## DD-30 - Chain refinement does not change Layer 1 Chain identity

Layer 1 Chain identity is topology-only. Geometry-driven refinement lives in
Layer 3 and produces derived sub-chain entities. It must
not split, rewrite, or re-id Layer 1 Chains.

## DD-31, DD-33, DD-38 to DD-43, DD-45, DD-46 - Removed

The endpoint relations, the scaffold graph and its nodes, the continuity
evidence and the direction families. No decision read them; slice CUT-4 removed
the last. What replaced them is DD-56.

## DD-32 - Surface normals for PatchChain are derived facts, not Layer 1 topology

Layer 1 `PatchChain` must not store face normals or averaged normals. A reader
takes them from Layer 2: the normals of the faces beside a segment, or
LocalFaceFanGeometryFacts.

## DD-34 - Final PatchChain is the single source of truth

BoundaryLoop contains final PatchChains. Raw boundary sides, atomic source edges
and draft runs are builder internals. The lattice reads final PatchChains, not
a parallel effective PatchChain layer.

## DD-35 - LoopCorner is patch-local

LoopCorner is the local transition between adjacent PatchChains inside one
BoundaryLoop. It chooses nothing and is no node of the lattice: a node is a
source vertex (DD-44).

## DD-36 - LocalFaceFan is geometry evidence, not graph topology

LocalFaceFanGeometryFacts provides the angle and the normal of a patch at a
vertex. It is no node and not a graph entity.

## DD-37 - Seam cuts may materialize duplicate topology Vertex occurrences

A seam cut may materialize multiple topology Vertex occurrences for one source
vertex.

One source vertex can appear on different sides of a materialized BoundaryLoop
or seam cut. These occurrences may receive distinct topology VertexIds while
retaining provenance to the same source vertex.

Reason:
Materialized UV-cut topology needs separate loop-side occurrences for the same
source vertex. This is required for correct BoundaryLoop traversal, PatchChain
construction and LoopCorner construction.

Implications:
- VertexId equality is topology-occurrence equality, not source-vertex equality.
- SourceVertexId equality is provenance equality.
- Layer 1 owns the occurrence of every face corner: one for the faces of a
  patch that inner edges join about the vertex. Layer 2 gathers its face
  fans by it and cuts nothing of its own; a topology without such an
  occurrence is refused by name (VERTEX_OCCURRENCE_MISSING).
- Public queries that need source-space grouping must explicitly group by SourceVertexId or structural provenance.
- A node of the lattice holds the run ends of every occurrence of its source vertex (DD-44).

## DD-44, DD-47 to DD-54, DD-56 to DD-58

Recorded in `G0.md` only.

## DD-55 - The user-filter stage and quilts

Summary; `G0.md` DD-55 is the full text (plan Slice AH).

- By default everything connected is one quilt, decided from structure; only a user filter splits; the user's seams stay as markup. A Layer 5 island is a quilt: the patches that lie together in UV as one chart, known as data before any unwrap.
- The stage `scaffold_core/user_filters/` runs once as pass 3, after Layer 4 and before Layer 5. It reads Layers 1-4 and writes nothing into them.
- Option `FilterOptions(world_up=None, horizontal_angle_degrees=45.0)`. With `world_up` None the filter itself emits only the diagnostic FILTER_AXIS_AMBIGUOUS; the words of the user (DD-57, DD-58) act without an up axis too. `world_up` is a direction in the mesh's own space; the unwrap buttons give the vertical of the scene, and no stage reads an up axis from the shape of a mesh.
- A patch is HORIZONTAL when the angle between its Layer 2 normal and the vertical, acos(|n . up|), is at most the option's angle, else VERTICAL; a patch with no usable normal (Layer 2 `area_vector_length` at most 1e-3 of its Layer 2 area) is VERTICAL with a diagnostic. A bevel by mark takes its class by rule (a strip from its neighbours that are not bevels, a junction from its strips; a tie is HORIZONTAL).
- SeamDirective SPLIT between patches of different classes; JOIN between patches of one class when one of them is a bevel by mark. Layer 5 reads only the SeamDirectives and LineDirectives: SPLIT is never stitched, JOIN is stitched without the angle gate and enters the tree after the other seams, longest 3D length first; equal lengths are settled by source order.
- The solve states the UV cut set: every seam the tree did not stitch, counted by edge sides, so a slit seam inside one patch and a SEAM_SELF Chain are cuts.
- The vertical is not WorldOrientation: it lives only in this stage, feeds nothing into Layers 1-4 and reaches Layer 5 only as SeamDirectives and LineDirectives. A guard test keeps it out of every other package.

## PatchChain directional evidence

Final PatchChain remains the public source of truth.

Layer 3 may derive directional evidence from final PatchChains to support
the lattice (DD-56).

Concepts:

```text
ChainDirectionalRun:
  Direction-ready measured run derived from Chain / PatchChain geometry.

PatchChainDirectionalEvidence:
  Patch-local directional evidence derived from final PatchChain.
  It may include source edges, segment indices, direction, length
  and the run it comes from.
```

These are evidence/views over final PatchChain. They are not competing
PatchChain identities.

## Future policy notes

A future optional command/flag may support:

```text
make seams by sharps
```

That future option should convert sharp information into seam/boundary input before segmentation. It must not make Sharp a hidden default segmentation source.

## Open questions

- **OQ-11 - Geometry-based Chain / PatchChain refinement policy.** Status: partially resolved. Final PatchChain is the public source of truth; raw boundary elements are builder internals; Layer 3 may derive directional evidence from final PatchChains; polygonal straight/turning Chains can be described by ChainDirectionalRun / PatchChain directional evidence; directional evidence must not become a competing PatchChain identity; which runs continue each other is resolved by the lattice (DD-56). Curved-chain policy, sawtooth tuning, user split marks, closed-loop wrap merge policy, advanced corner detection, and local face-fan refinement policy remain unresolved. See `G0.md` Section 6.
