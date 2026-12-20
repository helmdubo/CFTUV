# CFTUV

CFTUV (Constraint-First Trim UV) is a Blender addon for semi-procedural UV
unwrapping of architectural hard-surface meshes for trim sheet / tile workflows.

The core solve rule is **chain-first strongest-frontier**: scaffold grows chain
by chain from a global frontier pool across the whole quilt.

## Target

- Blender 4.1+ (legacy GPENCIL) through 4.5.x (GREASEPENCIL v3)
- Python 3.10+
- Hard-surface environment production meshes
- Trim sheet / tile UV workflows

## Layout

```text
cftuv/     Blender addon: analysis -> solve -> UV, plus the envelope debug adapter
kernel/    Blender-free exact envelope kernel, published as `cftuv-envelope-core`
tests/     Host test suite
tools/     Corpus validators, field gates, benchmarks
```

## Tests

```bash
python3 -m pytest tests                                # host addon
PYTHONPATH=kernel/src python3 -m pytest kernel/tests   # Blender-free kernel
```

A clean clone must be green. `tests/blender/` runs only inside Blender.
`tests/test_architecture.py` holds the project's structural rules in executable
form — it is the reason `AGENTS.md` can stay short.

## Documentation

| File | When to read |
|------|-------------|
| `AGENTS.md` | Always. The only mandatory read, ~145 lines |
| [EngineSession](engine_session.json) | Current Rust migration plan and acceptance criteria |
| [ROADMAP.md](ROADMAP.md) | Historical field benchmark and archive references |
| `ACCEPTANCE.md` | What the owner checks in Blender |
| `DECISIONS.md` | The decisions in force and why, one entry each; older ones are in git, the search command is at its top |

Everything under `docs/` is reference material for a specific task, not required
reading. How the code works is answered by the code.

## Validation

- Automated: `pytest` (host + kernel), including metamorphic and differential
  kernel tests
- In Blender: Grease Pencil debug layers (Analyze toggle), console diagnostics
  (Verbose Console toggle), regression snapshots, UV Editor inspection on the
  field mesh set listed in `ACCEPTANCE.md`
