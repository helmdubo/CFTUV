# G4a — Layer 4 v0: the strip feature (phase contract)

Opened by the user in autonomous mode (plan decision 14, 2026-11-13) while
G5a is still the main phase. Layer 4 v0 holds the feature kind STRIP
(G0 DD-50) and the bevel kinds BEVEL_STRIP and BEVEL_JUNCTION (G0 DD-54,
plan Slice AE-2; at the end of this file). Since slice CUT-F a strip of
either kind reaches the solve in one way: a declared form.

## Why

The CFTUV reference lays a curved four-sided patch as a straight rectangle
when its "Straighten Strips" option is on: the front face of an arch (a flat
ring with bevels) and the body of a profiled half column, which is not
developable. Scaffold had no place for such a decision: it is not a fact of
the surface, it is a choice of parametrization. G0 puts choices of that kind
in Layer 4 and lets them reach the solve only as a declared form (DD-26).

## Module contract (scaffold_core/layer_4_features/)

```text
model.py  - frozen records: FeatureCandidate, FeatureInstance,
            DeclaredForm, Transition, FeatureSnapshot, FeatureOptions.
build.py  - build_feature_snapshot: the strip rule and the resolver.
bevels.py - the bevel records.
form.py   - the declared forms and the sheet: the Layer 3 relations with
            the forms read into them.
```

Layer 4 imports Layers 0-3 only. It never writes Layer 3 (DD-25) and never
imports Layer 5.

Pipeline: `run_pass_2_features(context, options)` stores a `feature_snapshot`
on the PipelineContext after Pass 1. Without Pass 2, or with the default
options, every output is identical to a run without Layer 4.

## The strip rule

```text
Candidate (evidence, always produced, DD-15, DD-20):
  a patch with exactly one boundary loop made of exactly four PatchChain
  uses. Per use: its 3D length, whether the use is one SURFACE_LINE piece
  (DD-48), and the Layer 2 chord area vector of its Chain as the use
  walks the loop (plan Slice AJ; flipped for a reversed use, none when the
  Chain has none).

Rail pair (plan Slice AJ):
  an opposite pair whose two uses are both not one surface line and whose
  chord area vectors, each oriented by its use, point opposite ways.
  Opposite sides of a loop are walked in opposite directions, so two sides
  that bend the same way in space have opposite vectors; mirrored sides
  (the two profiles of a flat wall) have the same one. A side without a
  vector (collinear, or bows that cancel exactly) is no rail. No floor on
  the bend, no bound on how alike the sides are. A single rail pair holds
  the rails whatever its length; when both pairs are rail pairs the longer
  one does (pair 0 on an exact tie). The other pair are the ends.

Instance (plans Slices AF, AJ):
  ACCEPTED when FeatureOptions.straighten_strips is on AND both uses of the
  longer opposite pair (the larger sum of the two 3D lengths; on an exact
  tie either pair) are not one surface line: curved, cornered or
  unresolved, AND the candidate has a rail pair. Bending in 3D is not
  read, so a wall of a cylinder is not a strip. Otherwise SUPPRESSED with
  a reason. The shape is graded first: already a rectangle, then long
  sides straight on the surface, then no rail pair (NO_RAIL_PAIR, "no
  curved opposite sides bend the same way (mirrored or unlike)"); a
  candidate that passes all three and only waits for the option is
  suppressed as option off (plan Slice AC). Suppressed instances stay inspectable.

Declared form (slice CUT-F, DD-26):
  patch id and the uses of its two rails in the walk of the loop. It says
  that the rails are straight and parallel, and nothing else.
```

The rule reads structure only: no world axis, no H/V, no patch types.
`straighten_strips` is a user option and is off by default.

## Consumer (Layer 5)

Layer 5 reads the forms and the sheet only; it does not recognise strips.

```text
The sheet (FeatureSnapshot.sheet, read through form.sheet_relations) is the
Layer 3 snapshot with each rail one surface line, the corners inside a rail
straight, the corner at the end of a rail turned by half of the turn beside
it, and the two rails parallel. Layer 3 itself never changes, and the plan of
quilts reads Layer 3.
The solver (skeleton.py) lays an island with a form from the sheet like any
frame-free island. The runs of the patch measure nothing; the form asks, in
the freedom the measured lengths leave (_asked_lengths):
  - each rail its length, shared by its steps in proportion;
  - each square end its width; an end that is not square the vector between
    its two measured corners.
An island whose every patch has a form has frame == "STRIP".
A strip leaves an end seam (islands._leaving_ends) when nothing ties the
neighbour behind it to the rails, or when the two ends measure two widths;
its rails are never left.
Every form has an outcome (SolveResult.form_outcomes): APPLIED, REFUSED
(NOT_TIED_TO_THE_LATTICE, CONTRADICTS_MEASURED_LENGTHS, RAIL_COLLAPSES; the
patch then keeps its measured shape) or REPLACED (RELIEF_STATIONS,
PROFILE_GRID). The operator names every form that was not applied.
```

## Results (2026-11, before slice CUT-F)

CFTUV parity on the reference scene, Straighten Strips on for Arc and
collumn as in the reference:

| Mesh | line recall | pin coverage |
|---|---|---|
| Arc | 67% -> 96% | 60% -> 85% |
| collumn | 0% -> 51% | 0% -> 54% |

The arch front face becomes a 2.90 x 0.44 rectangle (the arcs at the mean of
3.56 and 2.25), the column body a 6.54 x 2.88 rectangle. With the option off
all 25 replayed captures are identical to the run without Layer 4.

After plan Slice AJ (2026-11-15), strips on, after Blender 4.5's
conformal fill: the column body f1 takes its two arcs as rails and leaves
its profile seams to the fill (34 pins, 3.59 degrees of mean corner angle
error, edge error 0.087, 0 flips, 0 overlaps; before: 76 pins, 3.98,
0.096). The column's flat back face f355 is no strip (NO_RAIL_PAIR) and
is laid as an ordinary patch: 16 pins, 3.90 degrees, edge error 0.020,
identical to a run with the option off (before: 46 pins, 37.71 degrees).
The reference lays both as full rectangles, which the user's decision now
contradicts: collumn parity recall 100% to 16%, pin coverage 100% to 40%,
shape 53% to 49%. Arc is unchanged (96%, 97%, 100%). With strips on and
straighten_bevel_strips off, the marked strips c_arch_s2 f26,
e_arch_s2_n20 f26, d_cyl_s2 f112 and f114 lose 2 pins each, the inner
vertex of each 2-segment profile end, now a free end; with the bevel
option on (the default) their ladders lay them, unchanged.

## Known limits

```text
- Limits of the rail pair (plan Slice AJ): a wrong reading of the bend is
  possible only where the bow of a side is below its noise. An inflected
  (S-shaped) side is read by its net bow; an exactly symmetric S has none
  and is no rail. A cornered side counts as curved, as before: a planar
  band with a right-angle corner inside each long side is still accepted
  and straightened with the option on (a synthetic L band: 23.6 degrees
  after the fill against 0.0 unstraightened); the four one-face building
  patches the option accepts are unchanged; cutting such sides at their
  corners is not done. Only patches with one loop of exactly four uses
  are candidates: the noisy top u_rounded_wall_noise_top f0 (five uses,
  because of a 6 cm chamfer; 30 triangles inside) and f111 are not. The
  rails of a strip with free ends differ in length by the lean of its ends;
  only the rails are pinned, so the column's interior rings come
  out nearly straight, not exactly.
- No FeatureRule protocol or registry yet: one rule, plain functions.
```

## Bevel kinds (plan Slice AE-2, G0 DD-54)

Approved by the user (2026-11-13). Input: a Bevel was applied, its faces are
bounded by seams and cut by seams into strips and corner junctions, each a
patch; curved or noisy shapes included.

```text
BEVEL_STRIP / BEVEL_JUNCTION, one BevelInstance per bevel patch
(FeatureSnapshot.bevels), built by Pass 2 always. Layer 5 does not read
the records. With the option straighten_strips an accepted strip by role (a
bevel bound by the bevel tool) or by mark, with an open chosen reading,
declares the form above. Exception (plan Slice AI): a strip whose two rails
are each one use that is exactly one SURFACE_LINE on the strip's own side
already unfolds with straight rails (a planar mitred strip, a piece of a
cylinder) and declares none. The test is the rail shape, not planarity.
A record by structure alone is a candidate and never declares a form.
Without the option no bevel strip is straightened (slice CUT-F; before it a
strip by mark was laid from its ladder with any option).

Rule A, by the Layer 0 Face Strength mark (authoritative where any face of
the patch is marked): all MEDIUM -> strip, all WEAK -> junction; MEDIUM and
WEAK in one patch, or bevel faces with STRONG / unmarked faces -> SUPPRESSED
with a reason (the seams do not isolate the bevel). The strip's direction is
the ladder reading (G0 DD-53) whose rails have no bevel face across and
whose ends have a bevel face, the border or the patch itself across.

Rule B, by structure (only patches with no marked face), gives candidates,
not truth: a ladder patch with one end-strict reading is decided; a
non-ladder patch bounded only by ends of decided readings, undecided
ladders and the border is a junction; junctions decide the undecided
ladders next to them, in rounds to a fixpoint; a strip lies between two
patches that are not strips and has an end on a junction; a junction
joins at least one strip (G0 DD-54 has the definitions).

A strip keeps its reading, rail and end uses, the neighbour patches on each
rail, faces per column, column count, ring flag and a corner kind (CONVEX /
CONCAVE / MIXED / UNDEFINED, from PatchAdjacency). A junction keeps the
strips it joins in loop order, its other neighbours and a border flag.
```

Known limits of rule B: a miter without junction faces (every window corner
of Blender's default Bevel), a strip that runs to the mesh border, a
junction that also touches a main surface, a closed ring, a triangulated
bevel, a bevel between non-quad main surfaces. The mark finds all of these.
Known false positive of rule B: a quad band capped by non-quad patches
(the top of a free-standing slab with n-gon end caps). Known limit of rule
A: a strip that ends on an unbevelled face gets no direction. A plain quad
ladder is not a kind. The debugger draws rule B records on their own
layers ("by structure").

Known limits of a straightened bevel: parallel rails, so a strip of varying
width is not isometric; interior vertices of a multi-segment strip are left
to the fill; a closed ring and a strip without a reading (triangulated, or
ending on an unbevelled face) declare no form.

User filters: the first one is built (plan Slice AH, G0 DD-55, pass 3,
`scaffold_core/user_filters/`). With the user's world vertical a bevel
strip by mark takes the class (HORIZONTAL or VERTICAL) of its rail
neighbours, a junction the majority class of its strips, and a bevel by mark
is joined to the patches of its class. The world vertical is a user option
of that stage, never an input of Layers 1-4. Not built: filters that select
strips as under a ceiling, outer or inner corner. The corner kind beside a
curved neighbour needs a more local source than whole-patch normals.
