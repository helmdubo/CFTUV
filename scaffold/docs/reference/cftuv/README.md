# CFTUV Reference Docs

This folder contains SCAFFOLD-side reference notes for CFTUV migration.

It is not the CFTUV source-code location.

CFTUV source/reference code is kept in Git history only:

```text
git ls-tree -r --name-only 19381fd2:scaffold/dev/tools/CFTUV
git show 19381fd2:scaffold/dev/tools/CFTUV/<file>.py
git show 19381fd2:scaffold/dev/tools/CFTUV/docs/<file>.md
```

Use it only as a read-only algorithm oracle during explicit CFTUV migration /
Algorithm Card tasks.

Use this folder for lightweight reference notes that help agents understand how
CFTUV should be treated during migration.

Rules:

- ordinary SCAFFOLD tasks should not read CFTUV source;
- CFTUV source reading should be done by `scaffold_explorer`;
- SCAFFOLD implementation should normally consume an Algorithm Card, not CFTUV source directly;
- do not import or run CFTUV files from SCAFFOLD code/tests.

Primary migration docs:

```text
docs/migration/cftuv_lessons.md
docs/migration/cftuv_bridge.md
docs/migration/cftuv_parity_fixtures.md
```
