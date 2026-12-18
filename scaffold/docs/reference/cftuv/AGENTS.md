# CFTUV Reference Rules

This folder contains SCAFFOLD-side reference notes for CFTUV migration.

The CFTUV source oracle is kept in Git history only:

```text
git ls-tree -r --name-only 19381fd2:scaffold/dev/tools/CFTUV
git show 19381fd2:scaffold/dev/tools/CFTUV/<file>.py
git show 19381fd2:scaffold/dev/tools/CFTUV/docs/<file>.md
```

Do not import it or run its files as SCAFFOLD code.
Do not bring it back into the tree.
Do not read CFTUV source in ordinary SCAFFOLD sessions.

Read CFTUV source only when:

- the user explicitly asks for CFTUV migration analysis;
- the routed task is `cftuv_algorithm_card` or `cftuv_migration`;
- the Task Card names exact CFTUV files to inspect.

When analyzing CFTUV, `scaffold_explorer` must output an Algorithm Card.
Do not copy implementation into SCAFFOLD directly.
