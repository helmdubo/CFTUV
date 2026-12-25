# State - Scaffold Core

A snapshot, not a diary: only what the code, the tests, `G0.md` and git do not say. Replace a line when it stops being true, do not append.
No commit of main, test count or list of finished work: git has them. The Coordinator rewrites this file when a gate closes. A test holds it to 60 lines.

## What the user wants

- Every gate that changes the output ends with something to look at in
  Blender. A run of slices judged by numbers alone was stopped for this.
- Lower layers first: a consistent patch, line and island before the unwrap; saw teeth are left for a late stage.
- Hard questions and the audits of gates go to an Advisor on Opus 5.6 (never Fable), a clean context in the Coordinator's session; the audit of a whole epic goes to a model of another maker. Hard slices and gates: Opus 5.6; every other task: Sonnet 5.6.

## For the user to look at

- PR #97, #101, #105, Select: Corners (Edit Mode): all outer or inner, upright or level corners at the seams; F9 changes the kind, Shift adds. Edges: Beveled takes a corner cut off by a bevel, by its faces: 252 on Main_wall.001 instead of 22. Scene: D:/CFTUV-work/bevels/whole/look/bevel_whole.blend.
- PR #106 and #107, U: walls that meet over a bevel lie in one quilt (2.002: 20 instead of 32), and Exclude on a strip leaves the other bevels as they are (83 of 84). Scenes: D:/CFTUV-work/bevels, bridge/look/bevel_bridge.blend, exclude/look/bevel_exclude.blend.
- PR #103 and #104, Select: Faces, Borders, Openings (Edit Mode): floors, walls, slopes; free edges, with or without the openings; the reveals of the windows; patches like the selected ones. Scenes: D:/CFTUV-work/selection, select-faces/look/select_faces.blend, openings/look/openings.blend.
- PR #89 and #100, Pick Patch, Detach Patch, Attach Patch (Edit Mode): exactly the selection lies in its own quilt, moved with G, a bevel strip or a junction too; U and S keep it apart until Attach. A junction without a place is named. Scene: D:/CFTUV-work/selection/detach-exact/look/detach.blend.
- PR #88 and #102, Straighten Edges (Edit Mode): the top of a wall is one straight line, the sides stand, the vertices stay in their columns. On the three scenes 83 of 116 uneven sides, the others are refused by name. Scene: D:/CFTUV-work/consolidation-2/straighten-gate/look/straighten.blend.
- PR #86 and #87, U and S keep a quilt where the user put it (switch Keep Texel Density); a stretch along one axis and moved vertices are lost and named. Switches Walls Apart, Cut Inner Corners. Scenes: E:/CFTUV-builds/2026-12-22, quilt-place/look/place.blend, filter-switches/look/switches.blend.

## Open, the user's word

- Four policies of the user filter were chosen by an agent (G0 DD-55, "policies the agent chose").
- Move Wall UV Cut can refuse a wall of one polygon with a straightened top (WALL_CUT_UV_FOLDED) though U lays it: `_verify_uv` measures the raw triangles, one with three corners on the line has no area (on main too).
- Codex on the selection epic: Detach grows by seams and takes the whole patch where a bevel has none (gate `bevel-pick`); `cut_inner_corners` cuts at a face without area; Straighten proves its line before `place_quilts`, which keeps a vertex moved by 5e-7 m.
- Wished for, not built: filters that pick bevels under a ceiling, at an outer corner or at an inner corner (for decals).

## Known debts

- `EPSILON = 1e-9` of `layer_2_geometry/measures.py` is absolute: a very small mesh can get other facts.
- A collapsed triangle whose repair makes new overlaps stays collapsed and the quilt is BROKEN (`quilt_fill.py`, `_improved`); seen on building.005 and building_walls turned on their side.
- Two sides of a wall can be stitched through a window; with pins on one side only, the fill turns the other over. Seen on main turned on its side.
- Not solved (gate mesh-place, PR #70): the stretch peak depends on where the mesh stands (building_walls 10 / 497). Repair is decided on the raw fill grid, refusal on the final one; one storage rule did not join them (rolled back).
  Blender's own unwrap differs by place. Next: repair on the final grid. Tests: `test_uv_quality_place.py` (xfail).
- The stitch gate judges a Chain whole: it may cut a closed Chain around a cube corner that could be unfolded when the rest is one patch with its own seam (from a review, not measured).
- Not decided for rings of panels: a box of rigid panels, a ring with windows; building_walls cannot be rebuilt from its capture (BEVEL_JOIN_INVALID_DATA).
- Button S, open: a hinge of two forms (`_stack(0,0,30,30)`) is refused NOT_TIED (xfail): a rail run there has two runs before it, against G0 DD-56; following across a form / non-form boundary has no test.
- Slits: the mouth of a slit is two variables of the solve, so the banks part by vertex noise; `pins._open_slits` hides it (without it 70 of 80 walls off by 1-10 µm get SLIT_CROSSED). A slit in a sewn quilt gets it at 1 µm 11 times of 20, at 10 µm 20 of 20: BROKEN.
- A flat strip of 3 x 2 with closed ends: the fill lays a rail end for end; a sound grid (stretch 1.0005) is refused ORDER_CHANGED and the folded fill stays (PR #95, `quilt_fill.py`, `_profile`).
- Bevels that are still not read: a junction touches a strip by its side (`lod00`, 141 strips of 188; `rounded_wall_noise_top.001`, all 12). Seam Bevel on all of Main_wall.001, then U: 306 quilts, one BROKEN: a pair of walls is lost.
- Select Borders without the openings drops the tops and bottoms of the walls of a house with a belt whose bevels are read: a square one keeps 8 edges of 12, a round one none; the ledge makes the outline of the patch wider (found in the audit of PR #105, on main too).
- Bevel strips end to end inside an opening overlap: `c_arch_s2`, `e_arch_s2_n20` with marks give one BROKEN quilt (PR #105). Limits of quilts: G0 DD-55 ("stated limits"); of strips and bevels: `docs/phases/G4a_strip_feature.md`; open questions: G0 OQ-11.

## Traps

- Run `python -m pytest` from `scaffold/`: `scaffold_core/tests` alone leaves out the tests under `dev/tools`.
- Pictures and scenes to keep go to `dev/tools/blender_smoke/reports/` (git-ignored). The temp folder of a session has been wiped before.
- The CFTUV reference of `collumn` lays two patches as rectangles against a decision of the user: its low parity is meant (`dev/tools/cftuv_parity/README.md`).

## Where the past is

"plan Slice X", "plan decision N" and "plan standing rule N" name entries of the old plan. The old texts are in git:

```text
git show df98f354:scaffold/docs/plans/uv_tracer_revision_plan.md
git show df98f354:scaffold/docs/agent_handoff.md
git show df98f354:scaffold/G0.md              # the changelog before v1.42
git log --diff-filter=D --name-only -- scaffold/docs/gates   # closed gate specs
```
