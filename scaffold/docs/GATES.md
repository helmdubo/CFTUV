# Гейты SCAFFOLD

Эпик, с которым согласился владелец, и его гейты: одна строка на гейт. Закрытый
гейт из списка удаляется, его след — слитый PR. Пишет только координатор.
Тест держит файл в 50 строках и сверяет список с папкой `gates/`.

Строка гейта:

```text
- <ACTIVE или NEXT> · <гейт> · ветка <имя> · gates/<гейт>.md · <что будет видно в Blender>
```

`ACTIVE` — не больше одного. У `NEXT` спеки может ещё не быть: тогда вместо
файла стоит прочерк.

## Эпик

«Консолидация 1» закончена 2026-12-22 (PR #76, #79–#82). Осталось одно, ждёт слова владельца:
рельеф (станции, уровни, панели, заливка) и `apply_stations`, ≈ −1 700. Рельсы, полосы уклона
и пояса стен живые, не трогать. Список: `E:/CFTUV-builds/2026-12-21/consolidation/reconciled.md`.

Кандидаты следующей консолидации:
- берега одной щели согласует само решение, тогда уходит `pins._open_slits` (гейт slit-opening закрыт отказом, `STATE.md`); `ACROSS_SELF` и `ACROSS_SEVERAL` никто не различает;
- одно значение или один читатель (тесты): `KEPT` без исполняемой проверки; `index, loops` в `uv_transfer.py`; `solve_rows(enabled=)`, `rows_status(None)`, пара `bevels` / `join_bevels`, `SCAFFOLD_BEVEL_UNAVAILABLE` (`envelope_wall_cut.py`);
  `PatchLattice.supports`, `LatticeOddCycle`, `_odd_cycle`; `None` у `relations` и `rigidity` (`build_islands`, `solve_quilt_topology`, `wall_proposals`, `cycle_proposals`, `_panel_rings`);
- лишний расчёт `seam_rigidity`: дважды в `wall_cut.py` у пояса с боковыми швами, на каждую часть после отказа фаски (`cftuv/scaffold_bevel.py`), зря в оверлее (`prepare_quilts`);
- нет теста: номер линии через шарнир, опорная линия формы, метка погрешности длины; ветвистая группа в `_panel_rings`;
  пустая проверка в `test_a_form_between_two_measured_lengths_is_refused_by_name`; переходы от фаски по метке (`frame_transitions`); MEDIUM вместе с немечеными гранями; `ordered=` и `_improved` в `quilt_fill._profile`;
  в `_verify` пояса в `coupled` и квилт вне плана в `unmeasured`; в `retain_quilt_uvs` `source_degenerate`; `RELIEF_STATION_MOVED`;
- слой 1: ребро грани с чужой вершиной даёт безымянный `KeyError` (из Blender такой вход не приходит);
- квилт только с `reference_rows` связан с семьёй по высоте, но может взять прежнюю карту (`_verify`, `coupled`);
- `tools/blender_scaffold_facade.py` и `blender_scaffold_variants.py`: KeyError на квилте из плоских граней.

## Следующий эпик

«Фильтры и операторы над цепочками», владелец согласился 2026-12-22. Вход — швы,
тумблеры и слово о Chain или патче; меток на готовой UV нет, меш считается заново,
место квилта хранится (слово владельца, 2026-12-22). Фаска как мост — отдельный эпик. Старшинство: слово о Chain > фильтр > автоматика. Опыты и
черновик правок G0 (`g0_draft.md`): `E:/CFTUV-builds/2026-12-22/uv-editing/`. Горизонтальный верх при сторонах разной
длины — слово владельца. Между эпиками: аудит моделью другого производителя → список → согласие.

## Гейты

- ACTIVE · quilt-place · ветка claude/gate-quilt-place · gates/quilt-place.md · квилт остаётся там, куда его поставил пользователь; одна рабочая карта
- NEXT · cut-kept · ветка claude/gate-cut-kept · gates/cut-kept.md · идёт рядом с первым; разрез не отменяет фаски и пояс стен
- NEXT · filter-switches · ветка claude/gate-filter-switches · gates/filter-switches.md · тумблеры Walls Apart и Cut Inner Corners
- NEXT · straighten-chain · ветка claude/gate-straighten-chain · gates/straighten-chain.md · выбранный волнистый верх стены стал прямым
- NEXT · patch-apart · ветка claude/gate-patch-apart · gates/patch-apart.md · патч под курсором отделён в свой квилт
