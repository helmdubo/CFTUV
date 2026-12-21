# Гейт lattice-display

Спека одного гейта. Пишет координатор; Gate Lead ставит отметки срезов и пишет
раздел «Стоп». Не больше 120 строк. При закрытии гейта файл удаляется.

## Цель

Вопрос: почему каждое нажатие строит регионы, кольца и дефекты решётки, которые не
читает ни слой 4, ни план, ни слой 5 — только показ и тесты.
Готово, когда:
- в `layer_3_relations/line_lattice.py` нет `_skeleton`, `_flips`, `_rings`, `_tree_path`,
  `_root`, `_defects`, записей `SkeletonRegion`, `LatticeRing`, `NodeDefect`, свойств
  `odd_cycles`, `group_by_run`, полей `MeshLattice.regions / group_by_line / rings /
  defects`, полей `LatticeLine.via`, `PatchLattice.ungrouped_line_ids`;
- в показе нет того, что читало только их; остальные слои показа те же;
- снимки прогонов без Blender — байт в байт; поле трёх сцен, U и S, побитово как main.
Смотреть в Blender: Structure Overlay, слой Lattice: нет Seed, Ring, Odd cycle, цвета
группы по скелету и дефектов узлов (владелец согласился 2026-12-21). U и S те же.
Не трогать: `following`, `node_relations`, `PatchLattice.supports` и их
`odd_cycle` (группы внутри патча), `carries_a_direction`, `_snap`, `_strongest`,
`CycleOpening` плана — у них есть читатели в кнопке.
Обязательные DD: DD-56 (текст о регионах, кольцах и дефектах правит координатор до
закрытия), DD-47, раздел 2.2.
Удаляет: названное выше; в `pipeline/display/inspection.py` — `seed_line_ids`,
`ring_runs`, `defects`, `ring_holonomy` и их разметку; в `cftuv/scaffold_overlay.py` —
показ этих слоёв; тесты только о них.
Вывод спайка: поиск читателей по AST (аудит K1,
`E:/CFTUV-builds/2026-12-21/consolidation/audit.md`): ядро ≈ −215, показ ≈ −75,
хост ≈ −30, тесты ≈ −700. С гейта button-s слой 5 регионы не читает.
Новые сущности: 0.
Объём: ≤ 6 файлов на срез, нетто только минус.
Проверочная пара: `building_walls` (решётка с кольцами) и цилиндр со скошенными
торцами (связь через узел), снимки до и после.

## Срезы

- [x] **S1 Показ и хост.** Файлы: `pipeline/display/inspection.py`, что его читает в
      `dev/tools`, `cftuv/scaffold_overlay.py`, их тесты. Сделать: убрать слои и ключи
      отчёта. Приёмка: оверлей в фоновом Blender строится на трёх сценах без ошибок,
      оставшиеся слои побитово как main. Итог: 31 объект трёх сцен, оставшиеся слои равны на
      всех; цвет линии — её группа внутри патча, на 7 объектах он сменился; продукт +35/−136.
- [ ] **S2 Решётка.** Файлы: `line_lattice.py`, `test_mesh_lattice.py`,
      `test_lattice_closure.py`, `test_lattice_invariance.py`, `test_rule_c_mark.py`,
      `test_field_reads.py`, бюджеты. Сделать: удалить названное. Тест, который держал
      ещё и живое (`following`, отношения узлов, группы патча), переписать на живое, а
      не удалить: список таких тестов — в PR. Приёмка: `UNREAD_COUNT` и бюджеты вниз;
      `git grep -nE "SkeletonRegion|LatticeRing|NodeDefect|group_by_line|ungrouped_line_ids"
      -- '*.py'` пуст; снимки байт в байт; поломка `following` (снять шаг через
      шарнир) краснеет, как на main. Итог:
- [ ] **S3 Поле.** Сборка, фоновый Blender, три сцены, U и S против main, время нажатия.
      Приёмка: побитово; время ≤ main. Итог:

## Проверка гейта

Команды из `SKILL.md`; `python tools/guarded_changes.py origin/main HEAD` — каждая
строка объяснена. Ленивый ответ S2: удалён тест, который один держал живое правило, —
ловит поломка `following` и список переписанных тестов.

## Аудит

Код:

## Стоп
