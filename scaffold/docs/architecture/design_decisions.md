# Design Decisions - Scaffold Core

The register of design decisions is `G0.md`, read by section. This file holds
the one note below that the routes link to, and the two decisions that have no
section in G0.

## From recognition to UV constraints

Apply DD-06, DD-14, DD-15, DD-18, DD-26, DD-49 and DD-55 together.

1. Geometry supplies measurements. A tolerance may identify a candidate such as a RIGHT corner. Preserve the measured shape and the source occurrences.
2. Resolve the meaning of a candidate from its relationships. Track which PatchChains share a support, which full rails belong to a strip, which contacts reach a junction and which seams are cut. A decision must identify its supporting relations and its scope.
3. Pass accepted feature constraints and seam directives through their respective interfaces. The solver checks compatibility with the connected skeleton and explicit guides before imposing a hard equality. A recognition tolerance alone cannot justify fixing U or V. When support is ambiguous or a trial fails, record the outcome and preserve the last valid solution.

For example, two unequal intervals on opposite rows can require a sloping side even when a corner is classified RIGHT. Test that the slope survives and that the opposite support stays straight. For bevels, test the actual sewn contact of a junction as well as the island count. Keep algorithm selection out of the artist's list of UV options.

## DD-27 and DD-28

- **DD-27 - G1 Patch segmentation is seam-only by default.** Patch flood fill is blocked by border, non-manifold selected edge, explicit Scaffold boundary mark, and Blender UV Seam. Blender Sharp is not a default boundary source.
- **DD-28 - G1 Shell detection ignores Patch boundaries.** Shells are selected-face edge-connected components. Seams and explicit Patch boundaries may split Patches but do not split Shells. Vertex-only contact does not connect Shells.
