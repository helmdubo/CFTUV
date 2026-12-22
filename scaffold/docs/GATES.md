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

«Консолидация 1», владелец согласился 2026-12-21: каждый гейт удаляет и нового не
добавляет; вывод побитово как main или каждое число поля ≤ main. Список и замеры:
`E:/CFTUV-builds/2026-12-21/consolidation/reconciled.md`, перепись `census/table.md`.

5. Правило B (фаски по структуре) и его текст в G0. ≈ −140.
6. Раскрытие щелей (`pins._open_slits`). ≈ −76.
7. Рельеф (станции, уровни, панели, заливка) и `apply_stations`, ≈ −1 700; рельсы,
   полосы уклона и пояса стен живые, не трогать. Слово владельца по каждой.

Кандидаты: исполняемая проверка читателя `KEPT`; `index, loops` в `uv_transfer.py`;
`solve_rows(enabled=)`, `rows_status(None)`, пара `bevels` / `join_bevels`,
`SCAFFOLD_BEVEL_UNAVAILABLE` (`envelope_wall_cut.py`): у продукта одно значение.
`PatchLattice.supports`, `LatticeOddCycle`, `_odd_cycle`: читает только показ и тесты.
Без теста (N8, PR #80): номер линии через шарнир, опорная линия формы, метка погрешности длины.
Нет теста: ветвистая группа в `_panel_rings` (`seam_plan.py`); пустая проверка в `test_a_form_between_two_measured_lengths_is_refused_by_name`.
G0 не называет исход CLOSURE; «the seam sewn last stays cut» (DD-55) неверно для плоского кольца.

## Следующий эпик

«Фильтры и операторы над цепочками», владелец согласился 2026-12-22. Вход — швы,
тумблеры и слово о Chain («эта прямая»); меток на готовой UV нет, меш считается
заново. Старшинство: слово о Chain > фильтр > автоматика. Опыты и
черновик правок G0 (`g0_draft.md`): `E:/CFTUV-builds/2026-12-22/uv-editing/`. Горизонтальный верх при сторонах разной
длины — слово владельца. Между эпиками: аудит моделью другого производителя → список → согласие.

## Гейты

- ACTIVE · bevel-rule-b · ветка claude/gate-bevel-rule-b · gates/bevel-rule-b.md · в Structure Overlay нет «фаски по структуре»; U и S побитово как main
- NEXT · no-uv-marks · ветка claude/gate-no-uv-marks · gates/no-uv-marks.md · панели Refine Active UV нет
- NEXT · quilt-apart · ветка claude/gate-quilt-apart · gates/quilt-apart.md · один негодный квилт не отменяет весь объект
- NEXT · filter-switches · ветка claude/gate-filter-switches · gates/filter-switches.md · тумблеры Walls Apart и Cut Inner Corners
- NEXT · straighten-chain · ветка claude/gate-straighten-chain · gates/straighten-chain.md · выбранный волнистый верх стены стал прямым
