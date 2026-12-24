# Гейт one-caller

## Цель

Вопрос: почему у параметра одно значение, у имени нет читателя, а `seam_rigidity` считают снова; меши поля только пример.
Готово, когда: названного в срезах нет, `seam_rigidity` на нажатие U и S считается один раз (кроме отказа фаски), разрезы, куски и UV побитово как main на 25 мешах репозитория и трёх сценах владельца.
Смотреть в Blender: ничего нового; U, S и Move Wall UV Cut дают прежний лист.
Не трогать: станции рельефа, `relief*.py`, `profile_rails.py`, `lines.py`, `quilt_place.py`, `cftuv/debug.py`, `_open_slits` (долг в `STATE.md`), пороги.
Обязательные DD: DD-50, DD-54, DD-55, DD-56.
Удаляет: названное в S1–S3; ориентир −120 строк ядра, −25 хоста, −80 тестов. Числа — оценка по коду, не приёмка.
Вывод спайка: не было. Список сверен с кодом 8546a2b0 поиском читателей.
Новые сущности: 0.
Объём: S1 и S2 ≤ 6 файлов продукта каждый; нетто меньше нуля.
Проверочная пара: меш с фаской, которой отказано, и меш без фасок; пояс стены с боковыми швами и без них.

## Срезы

- [x] **S1 Одно значение.** Файлы: `cftuv/envelope_wall_cut.py`, `cftuv/scaffold_uv_operator.py`, `layer_4_features/bevels.py`, `layer_5_runtime/uv_transfer.py`, `uv_quality.py`, тесты.
      Сделать: `solve_rows(enabled=)` всегда True и `rows_status(None)` — убрать; `bevels` и `join_bevels` — один признак (`cftuv/scaffold_apart.py` зовёт без второго: проверить, что лишний импорт ему не вредит);
      `SCAFFOLD_BEVEL_UNAVAILABLE` уходит вместе с ним; `ACROSS_SELF` и `ACROSS_SEVERAL` — одно имя «ни край, ни один чужой патч»; `index, loops` в `uv_transfer.py` — если читателя нет.
      Приёмка: у каждого удалённого имени ноль упоминаний; побитово.
      Итог: все названные имена убраны, `index, loops` тоже: их длина строки тайно включала отчёт о растяжении, теперь это `stretch_report=`. 25 мешей и построенные случаи побитово как main.
- [x] **S2 Один расчёт жёсткости.** Файлы: `layer_5_runtime/islands.py`, `pins.py`, `pipeline/seam_plan.py`, `wall_belts.py`, `bevel_joins.py`, `wall_cut.py`, `cftuv/scaffold_bevel.py`, `cftuv/scaffold_overlay.py`, тесты.
      Сделать: `None` у `relations` и `rigidity` убрать там, где продукт всегда даёт значение; тесты передают его сами через одну функцию в `tests/fixtures`. Двойной расчёт в `wall_cut.py`, повтор на каждую часть после отказа фаски и лишний в оверлее — убрать, если значение то же.
      Приёмка: счётчик вызовов в тесте (образец `_ONCE` в `test_apart_rest.py`), красный при возвращённом повторе; побитово.
      Итог: владелец один, `ChainStructure.rigidity`, считается по спросу. U и S — 1 раз, оверлей без фасок — 0 (был 1), отказ фаски с n частями — 1 (было n), Move Wall UV Cut с боковыми швами — 1 (было 2). Побитово как main. Файлов продукта 10, а не 6: см. PR.
- [ ] **S3 Свидетель нечётного цикла.** Файлы: `layer_3_relations/line_lattice.py`, `test_field_reads.py`, `test_mesh_lattice.py`, `test_support_colouring.py`.
      `odd_cycle`, `LatticeOddCycle`, `_odd_cycle` читают только тесты. Убрать вместе с тестами свидетеля; тест, что три взаимно перпендикулярные линии дают одну опору, остаётся. `PatchLattice.supports` НЕ трогать: число опор читает оверлей.
      Правку DD-56 вносит координатор: Gate Lead присылает строки, которые перестали быть правдой.
- [ ] **S4 Дыры в тестах.** Только тесты: номер линии через шарнир; опорная линия формы; метка погрешности длины; ветвистая группа в `_panel_rings`; пустая проверка в `test_a_form_between_two_measured_lengths_is_refused_by_name`; `KEPT` получает исполняемую проверку читателя.
      Ещё из прежнего списка: переходы от фаски по метке (`frame_transitions`); MEDIUM вместе с немечеными гранями; `ordered=` и `_improved` в `quilt_fill._profile`; в `_verify` пояса в `coupled` и квилт вне плана в `unmeasured`; `source_degenerate` в `retain_quilt_uvs`; `RELIEF_STATION_MOVED`.
      Приёмка: каждый новый тест красный на названной в отчёте поломке. Нашлась ошибка продукта — в отчёт, не в дифф.

## Проверка гейта

Команды из `SKILL.md`; полный набор — `pytest` по всей `scaffold/`, числа сверить с `--collect-only`; `tests/test_architecture.py` целиком; все `.py` прочесть Python 3.10.
Blender 4.5: 17 файлов SCAFFOLD, части рядом. Поле: `testscene`, `building+`, `test_scene_straightenUV`, `facade_ground_floor`; скрытые объекты показать перед нажатием, отказ «hidden» — не прогон. `tools/blender_scaffold_facade.py` зелёный, sha UV прежний.

## Аудит

Удаление, побитово: один аудит кода.
Спека: —
Код: —

## Стоп

