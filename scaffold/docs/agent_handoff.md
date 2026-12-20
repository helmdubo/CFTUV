# Agent Handoff - Scaffold Core

A snapshot, not a diary: only what the code, the tests, `G0.md` and git do not
say. Replace a line when it stops being true, do not append. No branch, commit
of main, test count or list of finished work: git and the pull requests have
them. A test holds this file to 60 lines.

## What the user wants

- Every slice that changes the output ends with something to look at in
  Blender. A run of slices judged by numbers alone was stopped for this.
- Lower layers first: a consistent patch, line and island before the unwrap.
- Saw teeth are left for a late stage.

## Open, the user's word

- Four policies of the user filter were chosen by an agent (G0 DD-55,
  "policies the agent chose").
- Wished for, not built: filters that pick bevels under a ceiling, at an outer
  corner or at an inner corner (for decals).

## Known debts

- `EPSILON = 1e-9` of `layer_2_geometry/measures.py` is absolute, so a mesh at
  a very small scale can get other facts.
- The limits of quilts are in G0 DD-55 ("stated limits"), those of strips and
  bevels in `docs/phases/G4a_strip_feature.md`, the open questions in G0 OQ-11.

## Traps

- Run `python -m pytest` from `scaffold/`: `scaffold_core/tests` alone leaves
  out the tests under `dev/tools`.
- Pictures and scenes to keep go to `dev/tools/blender_smoke/reports/`
  (git-ignored). The temp folder of a session has been wiped before.
- The CFTUV reference of `collumn` lays two patches as rectangles against a
  decision of the user: its low parity is meant (`dev/tools/cftuv_parity/README.md`).

## Where the past is

"plan Slice X", "plan decision N" and "plan standing rule N" in the code and the
documents name entries of the old plan. It and the old diary are in git:

```text
git show df98f354:scaffold/docs/plans/uv_tracer_revision_plan.md
git show df98f354:scaffold/docs/agent_handoff.md
```
