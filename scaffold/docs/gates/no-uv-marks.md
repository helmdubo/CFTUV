# Гейт no-uv-marks

Спека одного гейта. Пишет координатор; Gate Lead ставит отметки срезов и пишет
раздел «Стоп». Не больше 120 строк. При закрытии гейта файл удаляется.

## Цель

Вопрос: почему в продукте есть ручные метки на готовой UV (Vertical, Horizontal,
Straight, Break, Anchor), если владелец 2026-12-22 решил, что правка — это выбор
над Chain с полным пересчётом, а таких меток не будет.
Готово, когда:
- панели «Refine Active UV» и вкладки «Scaffold UV» в UV-редакторе нет, оператор
  `hotspotuv.scaffold_mark` не зарегистрирован;
- `uv_marks.py`, `scaffold_uv_marks.py` и всё, что читали только они, удалено;
- U и S на трёх сценах побитово как main (UV, швы, пины, отчёт).
Смотреть в Blender: панель SCAFFOLD в Edit Mode — блока меток нет; остальное как было.
Не трогать: починку полос `quilt_fill._profile` (исход `SLIDING_GRID` остаётся, уходит
только список меток, который она отдаёт); параметр `ordered` у `solve_conformal`;
запись режима карты `_MAP_MODES` и её ключи — старые сцены читают их.
Обязательные DD: DD-17, раздел 2.2 `G0.md` (строку о метках снимает координатор до закрытия).
Удаляет:
- `layer_5_runtime/uv_marks.py` (312), `cftuv/scaffold_uv_marks.py` (289),
  `tests/test_uv_marks.py` (180), `tests/blender/test_scaffold_marks.py` (339);
- `uv_transfer.write_mark_uvs`, `summary["strip_marks"]` и `assignments` /
  `marked` / `guides` до `refine_quilts`; ветку `api.marks` моста;
- в `conformal.py`: `_project_lines`, `straight`, `allow_existing_flips` — кроме
  меток их читают только тесты;
- `seed_grid`, `ensure_fresh_name`, `_orphaned`, чтение `strip_marks` в операторе.
Вывод спайка: метка заново решает весь остров по 3D-метрике и сносит результат
кнопки S на 27 островах из 27; канал `strip_marks` в поле пуст, 0 островов из 707
(`E:/CFTUV-builds/2026-12-22/uv-editing/conclusion.md`).
Новые сущности: 0. Функция `_names` переезжает в `scaffold_uv_operator.py` как есть.
Объём: ≈ −700 строк продукта, ≈ −560 тестов; добавлено не больше 15 строк.
Проверочная пара: U и S на `rounded_wall_noise_top.001` (полосы, `_profile`
работает) и сцена с картой, на которой метки уже стояли.

## Срезы

- [x] **S1 Хост.** Файлы: `cftuv/scaffold_uv_marks.py`, `scaffold_uv_operator.py`,
      `envelope_production_operator.py`, `envelope_wall_cut.py`, `operators.py`,
      `tests/test_scaffold_belt_cut.py`, `tests/blender/test_scaffold_panel.py`,
      `test_scaffold_marks.py`. Сделать: снять панель, оператор и регистрацию; `_names` перенести.
      Принятое нажатие U или S снимает с меша скрытые атрибуты `.cftuv_ref_*` и
      `.cftuv_last_*` (пара, имя длиной 24 шестнадцатеричных знака): без панели их
      никто не прочтёт (вернуться к карте до первой метки уже нельзя). Отказ меш не
      трогает. Чужие атрибуты с похожим именем не трогать.
      Приёмка: тест в Blender — сцена с метками, нажали U: пары нет, прежняя карта
      UV побитово цела; атрибут без пары остался; отказ оставил пару. Режим старых
      карт читается.
      Итог: панели, оператора и `scaffold_uv_marks.py` нет; пары снимает последний шаг
      принятого нажатия (`_drop_old_marks`), активный атрибут остаётся. 11 поломок — 11 красных.
      Ещё файл: `tests/test_scaffold_display_boundary.py` звал снятый параметр `marks`.
- [x] **S2 Ядро.** Файлы: `uv_marks.py`, `uv_transfer.py`, `quilt_fill.py`,
      `conformal.py`, `test_uv_marks.py`, `test_conformal.py`, `test_quilt_fill.py`,
      `test_declared_form.py` (строка 280 зовёт `allow_existing_flips`: проверку оставить),
      `test_field_reads.py`, `lattice_budget.json`. Сделать: удалить названное.
      Приёмка: `git grep -nE "uv_marks|strip_marks|_project_lines|allow_existing_flips|write_mark_uvs|scaffold_mark|_orphaned|seed_grid|ensure_fresh_name" -- '*.py' '*.json'`
      пуст; бюджеты вниз; полный набор зелёный.
      Итог: grep пуст; ядро 2924 зелёных. Бюджеты: пороги решателя 31 → 27, сравнения 69 → 60,
      `KEPT` 126 → 117. Решатель на 450 случайных сетках побитово как база. 9 поломок — 9 красных.
      Сверх списка: `uv_quality.score_chart` потерял `track_pairs`, `retain_quilt_uvs` — второй ответ:
      их читали только метки.
- [x] **S3 Поле.** Сборка `tools/build_blender_addon.py`, фоновый Blender, три
      сцены, U и S против main. Приёмка: 62 прогона U и S: 58 побитово,
      4 без вердикта, как на main (скрытые объекты); Move Wall UV Cut, 1678 запросов: 20
      разрезов побитово, остальные с тем же отказом.
      Итог: 62 прогона — 58 побитово, 4 без вердикта, отличий 0; разрез 1678 — 20 побитово,
      1658 с тем же отказом. Карты с настоящими метками: 12 нажатий, пары сняты, UV, пины, швы и
      отчёт как на базе. `SLIDING_GRID` в поле не встречается ни разу, и на
      `rounded_wall_noise_top.001` тоже: починку полос сверил на 400 построенных полосах,
      174 с этим исходом, отличий 0.

## Проверка гейта

Команды из `SKILL.md`. Поле: скрипты гейта bevel-rule-b
(`E:/CFTUV-builds/2026-12-22/bevel-rule-b/scripts/`): они проверяют, из какой папки
загружен аддон. База — голова ветки до первого коммита гейта.
Удалённые тесты меток в страже объясняются одной строкой: удалён сам продукт.

## Аудит

Спека: Blocker нет (Advisor, 2026-12-22); отчёт — в PR спек.
Код:

## Стоп
