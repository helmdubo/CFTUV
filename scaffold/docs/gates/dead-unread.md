# Гейт dead-unread

Спека одного гейта. Пишет координатор; Gate Lead ставит отметки срезов и пишет
раздел «Стоп». Не больше 120 строк. При закрытии гейта файл удаляется.

## Цель

Вопрос: почему ядро считает и хранит поля, которые никто не читает; правило
«у поля есть читатель» держит только слои 0–4, выше слоя 4 проверки нет.
Готово, когда:
- поля и функции из списка ниже удалены вместе с расчётом, который их питает;
- `test_field_reads.py` проверяет и `pipeline/` (без `pipeline/display/` как
  читателя-исключения — показ считается читателем, как сейчас), `layer_5_runtime/`
  и `user_filters/`; новый список непрочитанных выше слоя 4 пуст или каждая
  запись названа срезом, который её снимает;
- `UNREAD_COUNT` меньше 100 (ориентир ≈ 74);
- снимки 34 прогонов и поле трёх сцен (`E:/testscene.blend`, `E:/building+.blend`,
  `E:/test_scene_straightenUV.blend`), кнопки U и S, побитово как main.
Смотреть в Blender: ничего не меняется; любая разница в поле — стоп.
Не трогать: `MeshLattice.regions / rings / defects / group_by_line` и
`SkeletonRegion` (гейт 3 эпика); правило B (гейт 5); `pins._open_slits` (гейт 6);
подсистемы рельефа, профильных рельс, полос уклона, поясов стен (гейт 7);
`reference_rows`, `level_anchors`, `axis_edges`, `mesh_scale` — живые, читаются
через `getattr`.
Обязательные DD: DD-20 (подавленные кандидаты хранятся — проверить перед удалением `instances`), DD-54, DD-55.
Удаляет:
- слои 0–4, группы OPEN, CUT-7, FEATURES, DISPLAY списка `UNREAD`, у которых нет
  читателя ни в продукте, ни в хосте, ни в показе: `BevelInstance.column_count /
  other_neighbour_patch_ids / touches_mesh_border`, `FeatureInstance.candidate_id`,
  `FeatureSnapshot.instances`, `PatchQuadLadderReading.profile_edge_ids`,
  `PatchChainShapeRelation.surface_turn_max / tilt_min / tilt_max`,
  `PatchChainDirectionalEvidence.directional_run_id`, записи OPEN и CUT-7, которые
  повторяют свой ключ (каждое поле перед удалением — поиск по ядру, хосту, показу,
  `getattr`);
- выше слоя 4: `PanelRing.keeper / cut_off / tie`, `StitchDecision.adjacency_id`,
  `FrameClosure.rotation_error / normal_error / tree_path`, `AxisSolve.equation_count`,
  `ConformalResult.iterations`, поля `StretchReport` без читателя (замер Advisor: 9–14);
- `uv_transfer.write_pinned_uvs`, `write_quilt_uvs` (инструмент `dev/tools/blender_smoke`
  перевести на писатель продукта), `LAYOUT_UV_PER_MESH_UNIT` и параметр `layout_scale`,
  параметр `tolerance` у `islands._overlaps`, `horizontal_angle_degrees` фильтра,
  неиспользуемая привязка `solve=run_skeleton_solve` в `cftuv/envelope_wall_cut.py:54`.
Вывод спайка: аудит Advisor и стороннего аудитора, `E:/CFTUV-builds/2026-12-21/consolidation/`
(`audit.md` N3, N4; `reconciled.md` гейт 1).
Новые сущности: 0. Расширение `test_field_reads.py` — проверка, не сущность.
Объём: ≈ −135 строк ядра, ≈ −60 тестов; ≤ 6 файлов продукта на срез.
Проверочная пара: снимки 34 прогонов байт в байт; поле трёх сцен побитово.

## Срезы

- [x] **S1 Проверка выше слоя 4.** Файлы: `test_field_reads.py`. Сделать: тот же
      приём чтения на ходу для датаклассов `pipeline/`, `layer_5_runtime/`,
      `user_filters/`; найденные непрочитанные — в отдельную группу с именем среза,
      который их снимет (S2 или S3). Поля с читателем через `getattr` — читаемые.
      Приёмка: тест зелёный на main; поломка (новое поле без читателя в слое 5)
      краснеет. Итог: второй тест следит за 60 записями (269 чтений); после S3 — KEPT 126 полей с читателем вне
      прогона (функция-читатель в комментарии), COORDINATOR 7; группа S3 пуста; обе поломки красные.
      Расширено координатором: A (`BeltCut.plan`, `ConformalResult.steps`, `PanelRing.key / notes`,
      `StitchDecision.shared_length / signed_angle_radians`, `StructuralIdentity.edges`) и C (`PassTiming`,
      `pass_timings`) удаляются в S3; B (`PinChange.reason`, `SeamDirectiveChange.stage`) и D
      (`StretchReport.stretch_area_over_2 / worst_source_area`) остаются (читатели вне ядра).
- [x] **S2 Слои 0–4.** Удалить перечисленные поля слоёв 0–4 с их расчётом; снять их
      с `UNREAD`, `UNREAD_COUNT` вниз. Приёмка: полный набор зелёный; снимки
      34 прогонов байт в байт. Итог: удалены `BevelInstance.column_count / other_neighbour_patch_ids /
      touches_mesh_border`, `FeatureInstance.candidate_id`, `PatchQuadLadderReading.profile_edge_ids`,
      `PatchGeometryFacts.patch_id`, `VertexGeometryFacts.vertex_id`, `PatchChainGeometryFacts.patch_chain_id`;
      `UNREAD_COUNT` 100 → 93, бюджет решётки 76 → 74; снимки 34 прогонов байт в байт; набор 2947 passed (3.13, 3.11).
      4 поля оставлены (читатель вне продукта), решение координатора: `FeatureSnapshot.instances` (DD-20),
      `PatchChainShapeRelation.surface_turn_max / tilt_min / tilt_max` (overlay_v2.py). `directional_run_id` оставлен
      (решение координатора): держат проверки происхождения прогона. Кандидат консолидации: прогоны без
      происхождения в записи — решить, нужно ли оно продукту. Не удалены: `Shell.id` (читает
      `pipeline/profile_rails.py`), остальные OPEN и CUT-7 ключ не повторяют.
- [x] **S3 Выше слоя 4 и мёртвые писатели.** Удалить поля и функции списка выше
      слоя 4, `write_pinned_uvs`, `write_quilt_uvs` и прочее из «Удаляет»; группа S1
      пустеет. Приёмка: полный набор и `tests/` хоста зелёные; снимки байт в байт.
      Итог: Gate Lead разрезал на S3a (поля слоя 5) и S3b (план, параметры). Удалены `AxisSolve.equation_count`,
      `ConformalResult.iterations / steps`, `StitchDecision.adjacency_id / shared_length`, 8 полей `StretchReport`,
      `PassTiming` и `pass_timings` с замером проходов, `StructuralIdentity.edges`, `LAYOUT_UV_PER_MESH_UNIT` и
      `layout_scale`, привязка `solve` в `cftuv/envelope_wall_cut.py`; бюджет солвера 70 → 69; снимки байт в байт;
      набор 2945 passed (3.13, 3.11), хост 5316. Спека расходилась с кодом в 6 пунктах, решения координатора: 1 вернуть
      (`FrameClosure.rotation_error / normal_error / tree_path` показывает Inspect UV Graph), 2–6 оставить
      (`PanelRing.keeper / cut_off / tie / key / notes` — G0 DD-55; `BeltCut.plan` несёт план в тестах;
      `StitchDecision.signed_angle_radians` — копия слоя 3; `tolerance` у `islands._overlaps`;
      `horizontal_angle_degrees` задаёт отладочный оверлей). Аудит ошибся насчёт `tolerance`: он читается в теле
      (`limit = tolerance`), его передают тесты. Не удалены `write_pinned_uvs` / `write_quilt_uvs` (стоп-кран S3b):
      их зовут кнопка записи UV отладочной панели (`scaffold_graph_debug/operators.py:201–242`), `cftuv_parity`
      (`--pins-only`, у продукта аналога нет), `blender_smoke` и 4 теста; названы в G0.md:1403. Решение координатора:
      оставить (читатели в dev/tools, G0 их называет — тот же случай, что оверлей).
      Группа S1 в тесте пуста; 7 полей — в группе `COORDINATOR` с причиной.
- [x] **S4 Поле.** Сборка `tools/build_blender_addon.py`, фоновый Blender, три
      сцены, кнопки U и S против main. Приёмка: всё побитово. Итог: 62 прогона (testscene 48, building+ 10,
      straightenUV 4) побитово как main по UV, швам, булавкам, кускам и ошибкам (4 ошибки «объект скрыт» — те же,
      что на main); 58 выгрузок UV равны; в записях качества нет только 8 удалённых ключей `StretchReport`.

## Проверка гейта

Команды из `SKILL.md`; `python tools/guarded_changes.py origin/main HEAD` — каждая
строка объяснена (удалённое поле из теста — не ослабление, если поле удалено из кода).

## Аудит

Круг 1: Blocker — `test_layer_5_runtime.py:2402, 2409, 2512` — ослабление без основания: сняты три
`assert solve.equation_count == N`, хотя то же число осталось в `len(solve.equations)`. Исправлено:
`len(solve.equations)` в трёх местах и в `test_structural_rows.py`; поломка (мост с нулевым смещением даёт
уравнение) краснеет: `assert 2 == 1`.
Круг 2:

## Стоп

