# Гейт blender-45

## Цель

Вопрос: почему в продукте живут ветки для Blender младше 4.5, хотя владелец сказал «у нас 4.5»; `cftuv/debug.py` только пример.
Готово, когда: ветки GPENCIL (до 4.3) нет ни в продукте, ни в тестах, отладочный слой в 4.5 рисует те же штрихи, инструкции называют только 4.5.
Смотреть в Blender: Debug-слои анализа, Envelope debug и Structure Overlay выглядят как раньше.
Не трогать: `requires-python >= 3.10`, матрицу CI Python 3.10 и 3.11, `kernel/`, `cftuv_native/`, `artifacts/`, датированные записи о прошлых замерах, `docs/envelope_legacy_*`.
Обязательные DD: нет; правило — `DECISIONS.md`, 2026-12-24.
Удаляет: `_write_gp_v2_strokes`, тип `GPENCIL`, запасную коллекцию `grease_pencils`, `getattr` и `hasattr` на свойства, которые в 4.5 есть всегда или не бывают никогда; то же в `scaffold/dev/tools/scaffold_graph_debug/debug.py` (`line_change`, `strokes.new`). Ориентир −110 строк.
Вывод спайка: не было.
Новые сущности: 0.
Объём: ≤ 4 файла кода, остальное — тексты.
Проверочная пара: пустой кадр и кадр, где штрихи уже есть (именованный отказ `flush` остаётся).

## Срезы

- [x] **S1 Хост.** Файлы: `cftuv/debug.py`, `cftuv/__init__.py` (`bl_info["blender"]` сейчас (3, 0, 0) → (4, 5, 0)), `tests/blender/test_envelope_alpha_preview.py`, `test_envelope_debug_bridge.py`.
      Каждое свойство, у которого уходит `hasattr`, сперва проверить в живом Blender 4.5 на объекте нужного типа. Приёмка: штрихи (позиция, радиус, материал, замкнутость) равны main на `building`; Blender-тесты debug зелёные.
      Итог: `cftuv/debug.py` −72 строки; 11 дампов (`building`: Envelope 8722 штриха, Analyze 382 584; малые сцены) побайтово как main; шесть поломок красные. Тронуты ещё `tests/test_gp_bulk_write.py` (двойники v2) и `test_envelope_decal_width_live.py` (считал аннотации вместо GP).
- [x] **S2 Инструмент SCAFFOLD.** Файлы: `scaffold/dev/tools/scaffold_graph_debug/debug.py`, его тесты и `README.md`; версия в `scaffold/README.md`. Приёмка: та же сверка штрихов.
      Итог: `debug.py` инструмента −103 строки; Structure Overlay на `building` (12 209 штрихов, четыре состояния: сборка, толщина 2,5 и 0,4, перевёрнутая видимость) побайтово как main; четыре поломки пойманы. `bl_info` инструмента тоже (4, 5, 0).
- [x] **S3 Тексты.** Заголовки тестов `tests/blender/*` с «4.1» и «4.3», `docs/envelope_blender_debug_setup.md`, `docs/envelope_v0_debug_bridge.md`, `README.md`, `tools/install_to_blender.ps1` (пример версии).
      Приёмка: поиск «Blender 4.0–4.4» находит только датированные записи; список оставшихся — в отчёте.
      Итог: 11 текстов; `README.md` уже был верен. Сверх списка: `docs/cftuv_architecture.md`, `docs/cftuv_reference.md`, два комментария о расширениях. Остались датированные записи и файлы координатора: `G0.md`, `agent_rules/blender_boundaries.md`, `DECISIONS.md`.
- [x] **S4 Остаток (нашёл аудит кода S1–S3).** После слияния `one-caller`, отдельный PR. Файлы: `cftuv/envelope_wall_cut.py`, `scaffold_overlay.py`, `hotspot_editor.py`, `envelope_width_gpu_drag.py`, `mesh_identity.py`, `bevel_wings_blender.py`,
      `layer_0_source/blender_io.py` (чтение слова рёбер), `scaffold_graph_debug/draw_v2.py`, `tests/test_gp_bulk_write.py`, `tests/blender/test_scaffold_straight_word.py`.
      Убрать проверки свойств, которые в 4.5 есть всегда, и недостижимый отказ `WALL_CUT_CREATE_UV_MAP_FIRST`; каждое сперва проверить в живом 4.5. Слово рёбер в Edit Mode читать прямо, если 4.5 его показывает; иначе комментарий без ссылки на старую версию.
      Держать тестом отказ `stroke_count` и удаление блока данных в `clear_object`. `docs/envelope_blender_debug_setup.md` удалить в пользу `INSTALL.md`, если читателей нет.
      Приёмка: `git grep` проверок версии в продукте пуст; UV, выделение и штрихи прежние; обе названные поломки красные.
      Итог: проверки сняты в семи местах списка и в трёх вне его (`local_editable`, `_linked`, `_original_uid`); 17 дампов как main.
      Слово рёбер в Edit Mode читается из живого BMesh: `to_mesh` отдавал меш до последней правки, и Clear у Straighten после Subdivide снимал 6 слов из 12.
      Сверх среза, отдельным коммитом: кадры отладочного слоя снимаются с первого, объект с завершающим кадром даёт именованный отказ; раньше Blender зависал или падал.

## Проверка гейта

Команды из `SKILL.md`; хост целиком (`PYTHONPATH=kernel/src`), двумя половинами рядом; `tests/test_architecture.py` целиком. Blender 4.5: тесты debug, overlay, panel. Установленный аддон владельца не менять.

## Аудит

Удаление, штрихи как main: один аудит кода.
Спека: —
Код: S1–S3 — Blocker 0, Nit 7, строки стража обоснованы (PR #92). S4 — аудит вместе с его PR.

## Стоп

