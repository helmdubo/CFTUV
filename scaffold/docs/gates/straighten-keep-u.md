# Гейт straighten-keep-u

## Цель

Вопрос: почему Straighten Edges сдвигает вершины вдоль прямой и тянет за ними внутренние ряды; стена 6 × 2,5 м только пример.
Причины (опыт S0, S0b): места между концами делят прямую по длине (`lines.py`, `_places`, и `pins.py`, `_stations_by_run`); внутренние ряды двигают заливка Blender и поздняя починка `LOCAL_FREE` (`quilt_fill.py`).
Правило гейта: либо место из формы и ряды стоят, либо всё ровно как в main и названо. Хуже main не бывает.
Готово, когда: на плоской стене вершины прямой и внутренние ряды уходят вдоль неё не больше чем на 0,1 % шага колонок (сейчас 12,9 и 4,9); уложено 83 прямых из 116, каждая деленная по длине названа; карты без слова побитово прежние.
Смотреть в Blender: `straighten.blend`, «3 simple wall 6 x 2.5 m»: колонки после Straighten Edges вертикальны до самого верха.
Не трогать: `conformal.py`, слово на меше, Attach и Detach, место квилта, заливку патчей без прямой.
Обязательные DD: DD-57 (новый текст ниже), DD-17, DD-55, раздел 1 (строка о LineDirective), раздел 2.2.
Удаляет: деление по длине там, где форма известна; заливку Blender внутри патча с прямой.
Вывод спайка: `D:/CFTUV-work/consolidation-2/straighten-keep-u/spike.md`; аудит спеки с замерами и готовыми мешами — `../straighten-audit/spec_audit.md`.
Новые сущности: поле отвесных боков в `LineDirective`; функции формы бока и заливки; доли в `IslandSkeleton`; имена `LINE_BY_LENGTH` и `LINE_FILL_KEPT` — предупреждения о стоящей прямой, не отказы.
Объём: S1 ≤ 110 строк нетто, S2 ≤ 70. Бюджет решётки, обоснован аудитом спеки: солвер +3 вызова допуска (`relative_match`, `is_parallel`, `is_same_direction`), план +1 (`is_parallel`); сравнений с порогом +0.
Проверочная пара: стена с волной и фронтон от пола; стена с рельефом 5 см из треугольников при двух диагоналях; конус; крутые зубцы. Всё ещё повёрнутое и сдвинутое на десятки метров.

## Новый текст DD-57 (вносит координатор отдельным коммитом до аудита кода)

Вместо «Every other site divides the line of the two ends by measured length»:
«Every other site keeps its place in the shape of the wall. The side has the shape of its border in the plane of the patch where the border is flat, else the development by the lengths of its edges and the interior angles of its patch;
between every two fixed nodes it is laid on their chord as solved, and each vertex slides to the line along the axis on which the upright sides at its ends stand: the LineDirective names the runs of the patch that are upright by the up axis.
Where no upright side stands at an end, or without an up axis, along the axis nearer to the line, of two equal ones the axis of the seed.




























shape (the development turns the two sides at the ends otherwise than the solve stands them, no single fan at a vertex, sites that would go back or stand still), the whole path divides by measured length, the fill of Blender stays in its patches, and the outcome names it (LINE_BY_LENGTH)».
Вместо «There is no second fill»: «The inside of a patch beside a laid line is filled by the area-weighted conformal of the core between the places that hold, only where the pins of its line reach the fill.
A later repair moves its vertices along the axis the line slid on alone, so they stay in their columns; a repair of the float32 store is free. Where that fill refuses, the fill of Blender stays with every repair of it, and the outcome names it (LINE_FILL_KEPT)».
Пределы: «a line that climbs more than 45 degrees with no upright side at its ends slides level»; «a wall of one polygon has no vertices inside to share the stretch: up to 24 times as measured»; «on a wall that is not flat the place depends on its triangles».

## Срезы

- [x] **S1 Место из формы.** `layer_5_runtime/lines.py`, `pins.py`, `skeleton.py`, `user_filters/model.py`, `build.py`; `test_straight_lines.py`, бюджет.
      Плоскость края уже есть (`_Quilt.flat`, `_shape`): второй способ той же формы не заводить. Закреплённые узлы снять до укладки первого пути. Порядок — готовые `after <= before` и `same_place`.
      Приёмка: стена в четырёх позах, верх 30, 40, 44, 45, 46, 50, 60° между отвесными боками, фронтон и лестница от пола 15, 30, 44° — сдвиг не больше двух шагов хранения; цилиндр 90° ≤ 0,3 %;
      рельеф 5 см, две диагонали — одно место; конус и зубцы, идущие назад, — карта побитово main и имя; шесть прямых f369 и `Decor_Roof` f55, f56 — побитово main и имя.
      Поломки: голосует пол; ближняя ось всегда; внутренние углы на плоском крае; касательные вместо хорд. Тесты деления по длине переворачиваются, а не удаляются.
      Итог: сцены — уложено 83 и 83 из 116, 75 по форме (верх ≤ 0,02 % шага, кроме `Decor_Roof` f62: 12,3 → 6,3 и `…noise_top.001` f96: 8,0 → 0,2), 8 по длине побитово main и названы, 58 карт без слова побитово main; ряды внутри ждут S2. Код +107, имя `LINE_BY_LENGTH` (из S2) ещё +7.
- [x] **S2 Заливка патча с прямой.** `layer_5_runtime/quilt_fill.py`, `lines.py`, `uv_transfer.py` (`read_lines`), `cftuv/scaffold_uv_operator.py` (`_lines`, `_LINE_NAMES`); `test_straight_fill.py`, Blender-тест кнопки.
      `solve_conformal` с `shape_weight=0`, `proximity=0`, `density=1` в `_apply_layout` до сохранения `_wall_fill`; опоры — бока, пины, углы, общие с другими патчами. Починка в таком патче держит координату поперёк колонок (`anchors` вида `(u, None)`).
      Приёмка: ряды стены и трёх стен `rounded_wall_noise_top` ≤ 0,1 % шага; пик не выше main больше чем на 0,3, кроме `wall_noise_top` f2:0:1; стена, где заливка отказала, — карта main и имя; `facade_ground_floor` f72:0:1 (прямая не стоит) — побитово main;
      соседние патчи побитово; BROKEN не прибавилось; Move Wall UV Cut с прямой не ломается; кнопка с новым именем кладёт прямую и говорит имя.
      Поломки: параметры по умолчанию; починка двигает поперёк колонок; патч выбран по имени исхода; отказ молчит.
      Итог: ряды внутри трёх `rounded_wall_noise_top` ≤ 0,01 % шага (main до 17,3 %), пик ≤ main + 0,28 (`wall_noise_top` f2: 2,74 → 24,19), новых BROKEN на сценах нет; `facade_ground_floor` побитово main.
      У трёх прямых соседи сдвинулись целиком с квилтом, ≤ 8·10⁻⁵: его место считается по центру. На сценах заливка не отказала ни разу. Код +45.
- [x] **S3 Круги и сцена.** `tests/blender/test_scaffold_straight_rounds.py`. Straighten → Clear по 20 кругов, U и S по очереди: не хуже main, Clear возвращает карту побитово. Сцена и картинки «было — стало» для владельца.
      Итог: 20 кругов стены 6 × 2,5 м — карты каждого круга побитово первые, колонки ≤ 0,1 % шага (тест на main красный); на стенах сцен Clear, U и повтор побитово, как в main. Время пресса `Main_wall.001`: 5,46 и 5,52 с.

## Проверка гейта

Команды из `SKILL.md`; ядро целиком и на 3.11; три сцены (`testscene` — копия с sha1 2279b584, в новой нет `Vertical_Seams`), `facade_ground_floor`; объекты без слова побитово. Blender 4.5: straight, panel, detach, три `test_wall_cut*.py`. Время на `Main_wall.001`.

## Аудит

Меняет UV: один аудит спеки, один аудит кода.
Спека: начинать после правок; B1–B6 внесены (2026-12-25). Решение координатора: точки, идущие назад, — тоже «как в main и названо», а не отказ, поэтому держим 83.
Код: —

## Стоп

- Приёмка S2 просит при отказе заливки «карта main и имя», новый текст DD-57 — «the fill of Blender stays». Сделано по DD-57: верх по форме, внутри заливка Blender, имя `LINE_FILL_KEPT`.
  Карта main потребовала бы второго решения и второй развёртки. На сценах случая нет, на резких построенных стенах 3 из 100. Решает координатор.
