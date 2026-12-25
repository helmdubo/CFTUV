# Import Boundaries

This file is the operational import policy for Scaffold Core.

## Layer direction

Allowed conceptual direction:

```text
Layer 0 → Layer 1 → Layer 2 → Layer 3 → Layer 4 → Layer 5
```

Lower layers must not import higher layers.

The user-filter stage (G0 DD-55, plan Slice AH) is a package between Layer 4
and Layer 5, not a numbered layer:

```text
Layer 0 → Layer 1 → Layer 2 → Layer 3 → Layer 4 → user_filters → Layer 5
```

```text
scaffold_core/user_filters/ imports core, ids, the user's marks of
  Layer 0, Layer 2 measures, Layer 3 relations and the Layer 4 model; it never imports Layer 5.
Layer 5 (layer_5_runtime/islands.py) and pipeline/ import it.
Layers 0-4 and core must not import it.
```

## Pipeline rule

`pipeline/` orchestrates passes.

Allowed:

```text
pipeline imports layers
```

Forbidden:

```text
layers import pipeline.passes
layers call run_pass_*
```

Limited exception:

```python
from scaffold_core.pipeline.context import PipelineContext
```

Layer builder functions may type-reference `PipelineContext` when needed, but must not control pass order.

## Display rule

`pipeline/display/` holds what the Structure Overlay and Inspect UV Graph show
(CUT-6). It reads the layers and the plan; nothing in the core imports it:

```text
pipeline/display/ imports any layer, user_filters and pipeline
no module outside pipeline/display/ imports pipeline.display
no decision (cut, quilt, pin, UV) depends on it: the U and S buttons do not load it
```

A fact both need is measured in the core, where the decision reads it. A fact
only the display needs is computed in `pipeline/display/`.

## Selection rule

`pipeline/selection.py` answers a command that selects edges: it reads Layers
1-3 and stores nothing. No module of the core imports it (the same test): no
cut, quilt, pin or UV depends on the answer.

## Phase directory boundaries

During G5a, Layer 5 runtime exists and may consume Layers 0-4 read-only
(Layer 4 only through DeclaredForm and its records) and the user-filter stage (only
through SeamDirective and LineDirective). Layer 4 (`scaffold_core/layer_4_features/`, plan
decision 14) and `scaffold_core/user_filters/` (plan Slice AH) are open. The
following directories remain future/deferred:

```text
scaffold_core/api/
scaffold_core/ui/
```

`scaffold_core/layer_5_runtime/` is allowed during G5a. It must not be
imported by lower layers, and lower layers must not depend on runtime solve or
UV transfer output.

`bpy` remains forbidden in core except for:

```text
scaffold_core/layer_5_runtime/uv_transfer.py
```

## Enforced by test

`scaffold_core/tests/test_forbidden_imports.py` must scan imports and fail on boundary violations.
It also checks that the user-filter stage imports no Layer 5, that Layers
0-4 import nothing from it, and that no module of `core`, `constants` or a
layer package names the world vertical or the patch classes (the words
world_up, vertical, horizontal, patch_class and their spellings), and that
only `pipeline/display/` names `pipeline.display`. In the add-on
`tests/test_scaffold_display_boundary.py` checks that the buttons load none of it.
