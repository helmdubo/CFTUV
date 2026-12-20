# State - Scaffold Core

A snapshot, not a diary: only what the code, the tests, `G0.md` and git do not
say. Replace a line when it stops being true, do not append. No commit of main,
test count or list of finished work: git has them. The Coordinator rewrites this
file when a gate closes. A test holds it to 60 lines.

## What the user wants

- Every gate that changes the output ends with something to look at in
  Blender. A run of slices judged by numbers alone was stopped for this.
- Lower layers first: a consistent patch, line and island before the unwrap.
- Saw teeth are left for a late stage.

## For the user to look at

- The layer Joints of the Structure Overlay on building.005: which orange seams should be sewn.

## Open, the user's word

- Four policies of the user filter were chosen by an agent (G0 DD-55,
  "policies the agent chose").
- Wished for, not built: filters that pick bevels under a ceiling, at an outer
  corner or at an inner corner (for decals).

## Known debts

- `EPSILON = 1e-9` of `layer_2_geometry/measures.py` is absolute: a very small mesh can get other facts.
- A collapsed triangle whose repair makes new overlaps stays collapsed and the quilt is refused (`quilt_fill.py`, `_improved`); seen on building.005 and building_walls turned on their side.
- Two sides of a wall can be stitched through a window; with pins on one side only, the fill turns the other over. Seen on main turned on its side.
- On building_walls the stretch peak of one face depends on where the mesh stands: about 10 at the origin, 497 at (100, 100, 0). Cause not proven.
- The stitch gate judges a Chain whole: it may cut a closed Chain around a cube corner that could be unfolded when the rest is one patch with its own seam (from a review, not measured).
- A ring of walls whose curved panels have no frame keeps the frame of one rigid end panel and cuts the other off whole (FRAME_BARRIER). The 3D length of a seam chooses which (`_tree_edge_priority`), so a slanted end wins by millimetres and the wall rulings lean up to 9° in UV (rounded_wall.001).
- The same choice splits such a ring in two when one end leans 0.7-0.9 of that slant. A probe moved it into the plan (breaks of lattice lines at the hinges, then up, then length): both gone, of the ten meshes only roof regrouped.
- Up is no key: it exists only with the user filter on, and without it the probe split rings again. Next to measure: how close the corners of each rigid end are to right angles. Not yet run: a box of rigid panels, a ring with windows, button S, building_walls.
- Button S builds a second lattice on the straightened form (`declared_relations`, `layer_4_features/form.py`).
- Limits of quilts: G0 DD-55 ("stated limits"); of strips and bevels: `docs/phases/G4a_strip_feature.md`; open questions: G0 OQ-11.

## Traps

- Run `python -m pytest` from `scaffold/`: `scaffold_core/tests` alone leaves out the tests under `dev/tools`.
- Pictures and scenes to keep go to `dev/tools/blender_smoke/reports/`
  (git-ignored). The temp folder of a session has been wiped before.
- The CFTUV reference of `collumn` lays two patches as rectangles against a
  decision of the user: its low parity is meant (`dev/tools/cftuv_parity/README.md`).

## Where the past is

"plan Slice X", "plan decision N" and "plan standing rule N" name entries of the old plan. The old texts are in git:

```text
git show df98f354:scaffold/docs/plans/uv_tracer_revision_plan.md
git show df98f354:scaffold/docs/agent_handoff.md
git show df98f354:scaffold/AGENTS.md          # what Layer 3 held, entry by entry
git show df98f354:scaffold/G0.md              # the changelog before v1.42
git show a47b8568:docs/architecture/G0_full.md   # the G0 v1.2 draft
git log --diff-filter=D --name-only -- scaffold/docs/gates   # closed gate specs
```
