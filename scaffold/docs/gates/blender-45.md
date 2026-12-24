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
      Итог: 11 текстов названы по 4.5; `README.md` уже был верен. Сверх списка: `docs/cftuv_architecture.md`, `docs/cftuv_reference.md` (учили обходить GPENCIL) и два комментария «Blender 4.2+» о расширениях. Остались датированные записи и три файла координатора (`G0.md`, `agent_rules/blender_boundaries.md`, `DECISIONS.md`).

## Проверка гейта

Команды из `SKILL.md`; хост целиком (`PYTHONPATH=kernel/src`), двумя половинами рядом; `tests/test_architecture.py` целиком. Blender 4.5: тесты debug, overlay, panel. Установленный аддон владельца не менять.

## Аудит

Удаление, штрихи как main: один аудит кода.
Спека: —
Код: —

## Стоп

