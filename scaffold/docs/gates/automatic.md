# Гейт automatic

Спека одного гейта. Пишет координатор; Gate Lead ставит отметки срезов и пишет
раздел «Стоп». Не больше 120 строк. При закрытии гейта файл удаляется.

## Цель

Вопрос: почему кнопки U и S несут второй, скрытый режим `automatic=False`, до
которого нельзя дойти из панели: кнопки всегда передают `straighten_strips`, и
пять настроек оператора без панели всегда читаются как «да».
Готово, когда:
- в ядре нет параметра и поля `automatic` (`pipeline/quilt_plan.py`: `prepare_quilts`,
  `QuiltInput.automatic` и ветки по нему) — путь кнопок остаётся единственным;
- в хосте нет пяти настроек без панели (`uv_structural_rows`, `uv_constrained_fill`,
  `uv_strip_rows`, `uv_respect_bevels`, `uv_join_bevels` в
  `cftuv/envelope_production_operator.py`) и веток по `automatic` в
  `cftuv/scaffold_uv_operator.py`, `cftuv/scaffold_bevel.py`, `cftuv/scaffold_overlay.py`;
  вызов оператора без аргумента ведёт себя как кнопка U (или даёт именованный отказ —
  выбор Gate Lead, записать в «Итог» S2);
- снимки 34 прогонов байт в байт; поле трёх сцен (`E:/testscene.blend`,
  `E:/building+.blend`, `E:/test_scene_straightenUV.blend`), кнопки U и S, побитово
  как main; Move Wall UV Cut — тот же результат на сценах, где он есть в поле.
Смотреть в Blender: ничего не меняется; панель та же.
Не трогать: `structural_rows` и `constrained` у Move Wall UV Cut
(`cftuv/envelope_wall_cut.py`, `pipeline/wall_cut.py` передают другие значения);
Structure Overlay и Inspect UV Graph — те же слои.
Обязательные DD: DD-55 (план и фильтр).
Удаляет: ручной режим кнопок (ядро ≈ −8, хост ≈ −40); тесты Blender, которые жмут
оператор без аргумента (`tests/blender/test_scaffold_panel.py`,
`test_scaffold_bevel_mapping.py`, `test_scaffold_height.py`), переводятся на путь
кнопки — каждая строка стража объяснена в PR.
Вывод спайка: аудит Advisor N2 (`E:/CFTUV-builds/2026-12-21/consolidation/audit.md`).
Новые сущности: 0.
Объём: ≤ 6 файлов на срез, нетто только минус.
Проверочная пара: снимки 34 прогонов; поле U и S; сцена с Move Wall UV Cut из
`tools/blender_field_sweep.py`, если она там есть, иначе тест `tests/test_scaffold_belt_cut.py`.

## Срезы

- [x] **S1 Ядро.** Файлы: `pipeline/quilt_plan.py`, читатели `prepare_quilts`.
      Сделать: убрать `automatic` — ветка кнопок остаётся. Приёмка: полный набор
      зелёный, снимки байт в байт. Итог: ушли параметр, поле, 5 веток и `structure is None`; набор 2945 passed, как
      на main; снимки 34 прогонов байт в байт. Они в `quilt_plan` не заходят, поэтому добавлены 77 прогонов плана
      (17 снимков и построенные меши: фаски, пояс, скат, стены, рельсы, рельеф) — тоже байт в байт; 6 поломок красные.
- [x] **S2 Хост.** Файлы: `cftuv/scaffold_uv_operator.py`, `envelope_production_operator.py`,
      `scaffold_bevel.py`, `scaffold_overlay.py`, тесты хоста. Сделать: убрать пять
      настроек и ветки `automatic`; оператор без аргумента = кнопка U или именованный
      отказ. Приёмка: `python3 -m pytest tests` зелёный; `tests/blender` в фоновом
      Blender зелёные. Итог: Gate Lead разрезал: S2a — тесты Blender на путь кнопки по старому коду,
      S2b — хост; порядок S2a, S2b, S1, S3: каждый коммит зелёный и в пределах 6 файлов.
      S2a принят: 3 теста зелёные на коде main, 4 поломки продукта красные; высота 0,25 при любой `uv_height_mode`
      (было 1,0 при OFF: кнопка всегда кладёт NEAREST), «настоящие швы = временные границы» держится и со склейкой.
      S2b принят: веток `automatic` и пяти настроек нет; вызов без аргумента — кнопка U (выбор Gate Lead: умолчание
      свойства False, SKIP_SAVE не помнит прошлую кнопку); хост 5326 passed (main 5316: случаи U добавлены к S),
      12 тестов Blender зелёные; 6 поломок красные. Не тронут `solve_rows(enabled=)` в `envelope_wall_cut.py`
      (файл закрыт спекой): из продукта туда теперь идёт только `True`.
- [x] **S3 Поле.** Сборка, фоновый Blender, три сцены, U и S против main;
      Move Wall UV Cut. Приёмка: всё побитово. Итог: U и S — 62 прогона: 58 побитово, 4 без вердикта
      (объект скрыт, та же ошибка на main), отличий 0; выгрузки UV 58 из 58, строки статуса равны. Move Wall UV Cut:
      1678 запросов по отвесным швам трёх сцен: 20 разрезов (3 меша) побитово, 1658 отказов с той же ошибкой, отличий 0.

## Проверка гейта

Команды из `SKILL.md`; `python tools/guarded_changes.py origin/main HEAD` — каждая
строка объяснена.

## Аудит

Круг 1:
Круг 2:

## Стоп

