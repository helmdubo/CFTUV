# Гейт straighten-keep-u

## Цель

Вопрос: почему Straighten Edges сдвигает вершины вдоль прямой и тянет за ними внутренние ряды; стена 6 × 2,5 м только пример.
Причины (опыт S0, S0b): места между концами делят прямую по длине (`lines.py`, `_places`, и `pins.py`, `_stations_by_run`); внутренние ряды двигают заливка Blender и поздняя починка `LOCAL_FREE` (`quilt_fill.py`).
Готово, когда: на плоской стене вершины прямой и внутренние ряды уходят вдоль неё не больше чем на 0,1 % шага колонок (сейчас 12,9 и 4,9 %); уложено не меньше 83 прямых из 116; карты без слова побитово прежние.
Смотреть в Blender: `straighten.blend`, «3 simple wall 6 x 2.5 m»: после Straighten Edges колонки остаются вертикальными до самого верха.
Не трогать: `conformal.py`, слово на меше, Attach и Detach, место квилта, заливку патчей без прямой.
Обязательные DD: DD-57 (новый текст ниже), DD-17, DD-55, раздел 2.2.
Удаляет: деление по длине там, где форма патча известна; заливку Blender внутри патча с прямой.
Вывод спайка: `D:/CFTUV-work/consolidation-2/straighten-keep-u/spike.md`, повтор `repeat.sh wall`, `s0b`, `s0bfield`; ветка `research/straighten-keep-u` не вливается.
Новые сущности: функция развёртки бока и функция заливки; поле долей в `IslandSkeleton`; имена отказов `LINE_JOINTS_OUT_OF_ORDER` (есть) и `LINE_FILL_KEPT`.
Объём: S1 ≤ 90 строк нетто, S2 ≤ 45, S3 — тесты. Бюджет решётки солвера заполнен: до +3 вызовов допуска и +1 сравнение готовыми предикатами, решает Advisor; сперва поискать, что убрать.
Проверочная пара: стена с волной и крутые зубцы, где место в форме идёт назад; верх с уклоном 30, 45 и 60°; всё ещё повёрнутое и сдвинутое на десятки метров.

## Новый текст DD-57 (вносит координатор отдельным коммитом до аудита кода)

Вместо «Every other site divides the line of the two ends by measured length»:
«Every other site keeps its place in the shape of the wall.
The side is developed into the plane by the lengths of its edges and the interior angles of its patch, laid on the chord of the placed ends, and each vertex slides to the line along the axis on which the sides at the ends stand;
where the ends name two axes or none, along the axis nearer to the line, of two equal ones the axis of the seed. A path whose sites would go back or stand still is refused (LINE_JOINTS_OUT_OF_ORDER).
Where the development turns the two sides at the ends otherwise than the solve stands them (`is_same_direction`), the patch has no flat shape to keep: the whole path divides by measured length».
Вместо «There is no second fill»:
«The inside of a patch beside a laid line is filled by the area-weighted conformal of the core between the places that hold; no later step moves it. Where that fill refuses, the fill of Blender stays and the outcome names it (LINE_FILL_KEPT)».
Пределы: «a wall of one polygon has no vertices inside to share the stretch: beside an edge of 79 degrees it stretches 24 times»; строка про угол, скруглённый ступенями, — если путь идёт назад, он отказан по имени.

## Срезы

- [ ] **S1 Место из формы.** `layer_5_runtime/lines.py`, `pins.py`, `skeleton.py`; `test_straight_lines.py`.
      Закреплённые узлы пути снять до укладки первого пути: иначе второй путь того же шва видит узлы первого.
      Приёмка: плоская стена в четырёх позах и на 30, 40, 44, 45, 46, 50, 60° — сдвиг не больше двух шагов хранения; две стороны сшитого шва дают одно место; шесть прямых f369 `Main_wall.001` как в main; 83 из 116.
      Поломки: перпендикуляр вместо скольжения вдоль бока; ближняя ось всегда; касательные вместо хорд в проверке поворота. Тесты деления по длине переворачиваются, а не удаляются.
- [ ] **S2 Заливка патча с прямой.** `layer_5_runtime/quilt_fill.py`, `lines.py`; `test_straight_fill.py`.
      `solve_conformal` с `shape_weight=0`, `proximity=0`, `density=1`, сразу за `seed_levels`; опоры — бока, пины, углы, общие с другими патчами. Вершины этих патчей — в `contacts`: починка их не двигает. Отказ назван.
      Приёмка: внутренние ряды стены и трёх стен `rounded_wall_noise_top` ≤ 0,1 % шага; пик не выше заливки Blender больше чем на 0,1; переворотов 0; соседние патчи по кнопке побитово; проём и щели стоят.
      Поломки: параметры по умолчанию; снят запрет починки; отказ молчит.
- [ ] **S3 Круги и соседние кнопки.** `tests/blender/test_scaffold_straight_rounds.py` и `test_wall_cut*.py`, только тесты и найденное ими.
      Straighten → Clear по 20 кругов, U и S по очереди: не хуже main; Clear возвращает карту побитово. Move Wall UV Cut с прямой: его опора — заливка Blender (`check_wall_uvs`), проверить первым; не сходится — стоп. Сцена и две картинки «было — стало» для владельца.

## Проверка гейта

Команды из `SKILL.md`; ядро целиком и на 3.11; три сцены (`testscene` — копия с sha1 2279b584, в новой нет `Vertical_Seams`), `facade_ground_floor`; объекты без слова — побитово как main. Blender 4.5: файлы straight, panel, detach, три `test_wall_cut*.py`. Время нажатия на `Main_wall.001`.

## Аудит

Меняет UV: один аудит спеки, один аудит кода.
Спека: —
Код: —

## Стоп
