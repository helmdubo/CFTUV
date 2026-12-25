# Chain shape and surface relation contract (draft)

Status: approved by the user (2026-11-13). Stages A and B are implemented
(plan Slice W; G0 v1.7 DD-48, G0 v1.8 DD-30). Rule 1 was decided as option
(i). Stage C (one record for a curve) and Stage D (a line of several segments
as one run, placement of curves) are not implemented; their plan is in git,
`a6c81602`, this file.

As implemented in Stage A (this narrows the contract text below where they
differ):

- a piece ends at a surface corner, a surface turn of at least 42 degrees
  on that side (between a regular 9-gon at 40 and an 8-gon at 45);
- the surface turn is the face angle sum minus pi (DD-45 data); the plane
  tilt is the cross-check, run at interior vertices of a piece only;
- UNRESOLVED means a failed cross-check or a vertex with no single face
  fan for the use. A spatial piece still gets SURFACE_LINE or
  SURFACE_CURVE from its surface turns; a
  tilt that changes along a piece is not checked by itself;
- a closed Chain is read from the use's own start vertex;
- Layer 2 also stores the side face and its normal for every chain segment
  of a use.

The problem, the measurements that led here and the options of rule 1 are in git: `git show 09f9696a:scaffold/docs/architecture/chain_shape_contract_draft.md`.

## Terms

```text
chain piece        a maximal part of a Chain between real corners
plane of a piece   best-fit plane of its vertices (undefined for a straight piece)
tilt of a use      angle between that plane and the surface normal of one
                   PatchChain's own patch faces along the piece
surface turn       3D turn x sin(tilt): how much the piece turns when the
                   surface is laid flat
surface line       a piece whose surface turn stays inside the DD-45 tolerance
                   at every vertex and whose accumulated turn (largest
                   |partial sum| of its signed vertex turns) is at most 15
                   degrees (plan Slice AJ, G0 DD-48)
surface curve      a planar piece whose surface turn does not
```

A piece is judged per PatchChain use (DD-07, DD-45): one Chain may be a
surface line for one patch and a surface curve, or a cornered outline, for the
other. No world axis, no H/V, no patch type takes part.

## Contract

### Layer 2 (raw facts, additive)

`ChainGeometryFacts` gains, per Chain:

```text
chord_deviation     largest distance of a chain vertex from the chord
```

The plane of a Chain and the tilt of its side were stored here too; nothing
read them and CUT-6 removed them. Layer 3 measures both per piece.

These are measurements. Layer 2 does not classify a line or a curve, and the
existing `shape_hint` stays as it is.

### Layer 3 (evidence, per PatchChain use)

A shape relation record per use and piece:

```text
kind: SURFACE_LINE | SURFACE_CURVE | UNRESOLVED
surface_turn_max, surface_turning_total, tilt range, piece vertices
```

Since plan Slice AJ (G0 DD-48) the accumulated turn of a piece is judged
too. It is not stored (CUT-6). The bound is tau_line, 15 degrees: since LAT-4 it is
`roundoff.LINE_TURN_TOLERANCE`, read only by `roundoff.line_measures`
(`roundoff.is_line` decides). A piece
whose every vertex turn is within tau_angle but whose accumulated turn
exceeds tau_line is a SURFACE_CURVE: a slow arc. Over the
801 SURFACE_LINE pieces with inner vertices on all captures and the
buildings the accumulated turn is at most 1.91 degrees on the buildings and
5.48 on Main_wall; the next values are 36.5 (collumn f1's bottom ring) and
90.0 (u_rounded_wall_noise_top f111's rail). Exactly those two pieces
changed kind; no run, pin or frame moved.

`UNRESOLVED` covers a spatial piece, a tilt that changes along the piece, and
a warped single-face patch. It carries a diagnostic and decides nothing.

Validation output: at every interior vertex the predicted surface turn agrees
with the face angle sum of DD-45. A disagreement is a diagnostic naming the
vertex, never a silent choice of one of the two.

### Rules that change behaviour

1. The chord shortcut is taken per side (Stage B). A zigzag piece is one run
   only for a side where it is a surface line. On a side where it bends in
   the surface it is split at its corners like any other chain.
2. A surface curve is one record, not N single-run lines (Stage C).

## Interactions to guard

- A chain with real corners is cut at them before the tilt is measured; the
  tilt of a whole cornered chain mixes its pieces (`Main_wall.011`: 199 sides).
- A warped single-face patch has one averaged normal; its tilt means nothing
  and stays UNRESOLVED.
