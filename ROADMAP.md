# [Действующий план миграции декалей на Rust](engine_session.json)

## Фаза 2 — исторический полевой замер

В Blender 4.3.2 на `building.002` со всеми seam-цепочками (13 доменов)
время расчёта снизилось с 870 до 24 с при цели ≤ 30 с.

Архив прежних этапов доступен через `git show 35146aec:ROADMAP.md`.
Предложение по восстановлению `UV → ScaffoldMap` сохранено в
`git show 35146aec:docs/cftuv_cleanup_followup.md`.
