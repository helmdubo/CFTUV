"""Модель превью меша ширины из аффинного сертификата ядра: настоящий меш декали двигается между точными пересчётами, и каждое такое движение названо.

ЗАЧЕМ. Пока владелец тянет ширину, точный пересчёт стоит секунду и больше, а линии превью (`envelope_width_preview`) — не меш. Модель
позволяет за миллисекунды писать в СУЩЕСТВУЮЩИЙ меш декали позиции и UV на промежуточной ширине, пока точный счёт идёт в фоне, и точный
результат потом заменяет превью. Исход назван `PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`.

ОТКУДА ФОРМА. Раньше форму зависимости от ширины подбирали по двум-трём точным прогонам (многочлен через образцы, «досягаемость» модели, затравочные прогоны
при входе в инструмент). Теперь ядро выпускает её из ОДНОГО прогона: аффинный сертификат (`cftuv_envelope.materialize.parametric`, `ParametricCertificateV1`) несёт
ТОЧНЫЙ наклон по ширине позиции каждой вершины и произведений `u * alpha`, `v * alpha` каждой петли UV (внутри заверенного интервала с той же структурой они точно аффинны). Модель
не считает ничего и ничего не подбирает: она читает наклоны из образца точного прогона и складывает их с базой. Затравок нет, вход в инструмент не ждёт
второго прогона.

ЧТО ЗАВЕРЕНО, А ЧТО НЕТ (разведено в именах: «сертифицировано» — только первое).
  ЗАВЕРЕНО (ядро): ИНТЕРВАЛ ширины домена (`AlphaIntervalV1`, статус `CERTIFIED`: нет событий покрытия и резки) и АФФИННОСТЬ внутри него при неизменной структуре: значение при
  alpha0 плюс наклон на сдвиг равны точному прогону на сдвинутой ширине ТОЧНО (`SqrtSumV1`, `kernel/tests/parametric_theorem.py`); хост различает только округление binary64
  (позиция и наклон — по одному округлению точного).
  НЕ ЗАВЕРЕНО: решения тесселяции, силуэта, положения вершин `src:` у хоста, диагоналей ячейки и закон митры сварки (`interval.UNCERTIFIED`). Структуру домена на другой ширине
  проверяет СРАВНЕНИЕ апостериори, как раньше (подпись структуры ядра и токен локальных массивов): новый точный прогон судит предсказание модели (`deviation`), опровергнутый домен
  идёт в карантин (`advance_ledger`), а точный результат в любом случае заменяет превью.

ДОМЕНЫ ОТОБРАЖЕНИЯ (`PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1`, ПРИБЛИЖЁННЫЕ, названы отдельно от точных). Батч домена-развёртки аффинен так же точно, как плоского (ядро отдаёт те же числа и называет домен в
`approximate`), но хост сдвигает вершины меша вдоль нормалей вершин (нормированная смесь, не рациональная) и митрой сварки. Кадр такого домена — ТОЧНАЯ аффинная часть (`P0 + s * dt`, UV как у
остальных) плюс смещение, ЗАМОРОЖЕННОЕ на ширине сертификата: меш базы уже несёт смещение при `alpha0`, и оно просто остаётся. Ошибка кадра — изменение смещения за `dt`, порядка `offset * |dn/dalpha| * dt`
(и митры соседа в узлах стены): метры, не округление. Поэтому такой домен: (1) назван `PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1` в исходах модели, в кадре (`approximate_domains`) и в статусе — отдельно от точных;
(2) живёт не дальше `DISPLAY_APPROXIMATE_REACH_RATIO` доли ширины базы и не дальше, чем ОЦЕНКА его ошибки остаётся в пределе `DISPLAY_APPROXIMATE_ERROR_LIMIT` (0.1 мм):
`offset * rate * dt * DISPLAY_APPROXIMATE_ERROR_SAFETY` с `rate = |dn/dalpha|` из сертификата (ядро сверило его с конечной разностью собственных нормалей), `_display_reach`; дальше — `PREVIEW_DEVELOPABLE_FROZEN_NORMAL_REACH_END`, и домен
придержан на последней точной геометрии под этим именем; (3) судится и апостериори по тому же ПРЕДЕЛУ, а не по `DEVIATION_LIMIT_RATIO * alpha`: превысил — карантин журнала под
именем `PREVIEW_DOMAIN_QUARANTINED_AFTER_REFUTATION`; (4) сосед по стене с такой развёрткой (`partners`) приближён по той же причине (его узлы стены смещает нормаль соседа) и берёт скорость нормали соседа.
Кадр приближённого домена НИКОГДА не записывается как принятый результат: следующий точный счёт (lean-такт, подтверждение) заменяет его.

ЧТО НЕ ОБСЛУЖИВАЕТСЯ И ПОЧЕМУ (домен остаётся на последней точной геометрии под ИМЕНЕМ; линии превью показывают контур, а пересчёт ведёт точный путь).
  * сертификат выпущен на другой ширине, чем образец (`PARAM_CERTIFICATE_ALPHA_MISMATCH`: перенесённый результат несёт наклоны чужой точки);
  * названные ядром причины сертификата (`PARAM_*`): узел резки не аффинен, интервал не заверен, ... — имя берётся у сертификата;
  * у результата нет сертификата (`PARAM_NO_CERTIFICATE`: результат перенесён на другую ревизию либо шаг ширины выключен);
  * две петли одной сваренной вершины дали разные наклоны (`PARAM_WELD_SLOPE_DISAGREES`): сварка по равным позициям при alpha0 не держится на окне;
  * у соседа по стене нет сертификата, и нормали его вершин неизвестны (`PARAM_NON_AFFINE_WELD_NEIGHBOUR_NORMAL`, закон `WALL_MITER_OFFSET_V1`);
  * ширина вышла за интервал домена (`PARAM_INTERVAL_END`, в кадре).

ФОРМУЛЫ (ровно как в коде; `dt = alpha - alpha0`, на `dt = 0` ответ — база БИТОВО):
    позиция = P0 + s * dt                            (s — наклон сертификата, метры на метр; смещение декали над поверхностью — константа у плоского домена)
    uv      = uv0 + (S - uv0) * dt / alpha            (S — наклон произведения `uv * alpha`: оно аффинно, поэтому делитель стоит ВНЕ многочлена)

ГДЕ ПРЕВЬЮ ЖИВО. Вершина двигается, если ВСЕ домены, которым она принадлежит, смоделированы и не в карантине, а `alpha` строго внутри пересечения их интервалов; петля UV — если жив её
домен. Остальные остаются на геометрии базы (последняя точная), и кадр называет их числом и номерами патчей. Если не жив ни один домен, кадр отказан именем
(`PREVIEW_ALPHA_OUTSIDE_EVERY_INTERVAL` либо `PREVIEW_ALL_DOMAINS_QUARANTINED`) и равен базе.

ЖУРНАЛ ДОВЕРИЯ И ПОВТОРНЫЙ ДОПУСК (`TrustLedgerV1`, `advance_ledger`). Домен, предсказание которого точный прогон опроверг (`deviation.refuted`), входит в КАРАНТИН: во всех моделях того же
ключа образца он придержан под именем `PREVIEW_DOMAIN_QUARANTINED_AFTER_REFUTATION` и не двигается. Повторный допуск — по правилу: (1) каждое следующее точное обновление СЧИТАЕТ
предсказание карантинного домена «в тени» (оно не пишется в меш) на ширине, не равной базе модели и лежащей в НОМИНАЛЬНОЙ области домена (интервал ядра и `READMIT_NOMINAL_REACH_RATIO`
доли ширины базы); (2) предсказание в пределах `READMIT_ERROR_FRACTION` предела ошибки на расстоянии от базы не меньше `READMIT_MIN_DISTANCE_FRACTION` номинальной области — ЧИСТАЯ сверка;
`READMIT_CLEAN_CHECKS` таких сверок возвращают домен с СЖАТОЙ областью `min(номинал * 0.5^k, 0.5 * расстояние опровержения)` (`k` — число опровержений); (3) повторное опровержение
(в том числе в тени) сжимает область ещё вдвое, а третье — снимает модель этого домена до следующего нажатия кнопки (`PREVIEW_DOMAIN_ABANDONED_AFTER_REFUTATIONS`). Журнал живёт, пока
жив ключ образца, и забывается кнопкой «Build Decal Mesh». У аффинного сертификата опровержение редкость (структура сменилась внутри интервала, а токен не поймал); журнал — страховка.

САМОПРОВЕРКА (апостериорная). Каждый новый точный прогон (`deviation`) сверяет то, что модель предсказала бы на его ширине, с самим прогоном, домен за доменом; домен, отклонение которого
выше `DEVIATION_LIMIT_RATIO * alpha`, опровергнут и идёт в журнал доверия. Прогон на ширине базы ничего не проверяет (`PREVIEW_CHECK_SAMPLE_NOT_INDEPENDENT`): он воспроизвёл бы базу.

Модуль чистый: ни `bpy`, ни настроек, ни контроллера; его зовут и поток точного счёта (построить), и главный поток (кадр).
"""

from __future__ import annotations

import functools
import hashlib
import math
from dataclasses import dataclass, field, replace
from itertools import chain
from fractions import Fraction
from operator import attrgetter

import numpy as np

PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1 = "PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1"
#: Кадр «связного перетаскивания» (`coherent_frame`): за рукой идёт КАЖДЫЙ домен, у которого есть хоть какой-то наклон (см. «СВЯЗНЫЙ КАДР» ниже).
LIVE_DRAG_COHERENT_V1 = "LIVE_DRAG_COHERENT_V1"
#: Как домен идёт за рукой в связном кадре: наклоном сертификата за окном модели (конец интервала ядра, досягаемость, карантин, сварка), конечной разностью двух последних точных образцов
#: (у домена нет наклонов сертификата) либо стоит (нет ни того, ни другого: причина домена).
COHERENT_EXTRAPOLATED = "LIVE_DRAG_COHERENT_EXTRAPOLATED"
COHERENT_FINITE_DIFFERENCE = "LIVE_DRAG_COHERENT_FINITE_DIFFERENCE"
COHERENT_STANDING = "LIVE_DRAG_COHERENT_STANDING"
#: LIVE_DRAG_COHERENT_VERTEX_CLAMPED: вершина связного кадра остановлена на своей предельной ширине - конце дуги скелета (встреча со встречным фронтом) либо границе домена/патча, по сертификату ядра
#: (`KERNEL_LIMIT_FIELD`: ширина, до которой вершина идёт своим наклоном; у вершин резки - конец интервала домена). Остальные вершины идут дальше: полоса не выходит за свой домен и за линию встречи
#: (приближение: в точном ответе вершина после узла скелета идёт по линии встречи, а не стоит; принято координатором 2026-10-31). Без поля в сертификате предела нет (как прежде), это названо
#: `COHERENT_NO_VERTEX_LIMITS` в журнале.
COHERENT_VERTEX_CLAMPED = "LIVE_DRAG_COHERENT_VERTEX_CLAMPED"
COHERENT_NO_VERTEX_LIMITS = "LIVE_DRAG_COHERENT_NO_VERTEX_LIMITS"
#: Имена полей сертификата ядра (`ParametricCertificateV1`) с предельными ширинами каждой вершины (метры ширины, float64 в порядке `position_slopes`): верхняя - конец дуги скелета либо граница
#: (растущая ширина), нижняя - начало дуги (вершина родилась в узле: при сужении она не уходит за место рождения); `inf` / `-inf` - предела нет.
KERNEL_LIMIT_FIELD = "vertex_limit_widths"
KERNEL_FLOOR_FIELD = "vertex_floor_widths"

#: Статус заверенного интервала у ядра (`AlphaIntervalV1.status`): единственное, что здесь СЕРТИФИЦИРОВАНО вместе с аффинностью.
INTERVAL_CERTIFIED = "CERTIFIED"

#: Отказы целой модели и кадра.
REFUSED_KEY = "PREVIEW_KEY_MISMATCH"
REFUSED_NO_MODELLED_DOMAIN = "PREVIEW_NO_MODELLED_DOMAIN"
REFUSED_NO_MODEL = "PREVIEW_NO_MODEL"
REFUSED_ALPHA = "PREVIEW_ALPHA_NOT_POSITIVE_FINITE"
REFUSED_OUTSIDE_EVERY_INTERVAL = "PREVIEW_ALPHA_OUTSIDE_EVERY_INTERVAL"
REFUSED_ALL_QUARANTINED = "PREVIEW_ALL_DOMAINS_QUARANTINED"
REFUSED_NOT_INDEPENDENT = "PREVIEW_CHECK_SAMPLE_NOT_INDEPENDENT"

#: Исходы домена при построении (`MODELLED` либо причина, по которой домен остаётся на последней точной геометрии). Причины сертификата (`PARAM_*`) приходят от ядра как есть.
DOMAIN_MODELLED = "MODELLED"
DOMAIN_NOT_MATERIALIZED = "PREVIEW_DOMAIN_NOT_MATERIALIZED"
DOMAIN_NO_INTERVAL = "PREVIEW_DOMAIN_INTERVAL_NOT_CERTIFIED"
DOMAIN_NO_CERTIFICATE = "PARAM_NO_CERTIFICATE"
DOMAIN_SHAPE_MISMATCH = "PARAM_CERTIFICATE_SHAPE_MISMATCH"
DOMAIN_ALPHA_MISMATCH = "PARAM_CERTIFICATE_ALPHA_MISMATCH"
DOMAIN_WELD_DISAGREES = "PARAM_WELD_SLOPE_DISAGREES"
DOMAIN_WELD_PARTNER = "PARAM_NON_AFFINE_WELD_NEIGHBOUR_NORMAL"
#: Исход домена в кадре: ширина вышла за заверенный интервал домена (концы интервала — события ядра).
DOMAIN_HELD_OUTSIDE = "PARAM_INTERVAL_END"
#: Исходы журнала доверия: карантин после опровержения точным прогоном, возврат со сжатой областью, снятие модели домена.
DOMAIN_QUARANTINED = "PREVIEW_DOMAIN_QUARANTINED_AFTER_REFUTATION"
DOMAIN_READMITTED = "PREVIEW_DOMAIN_READMITTED_WITH_REDUCED_REACH"
DOMAIN_ABANDONED = "PREVIEW_DOMAIN_ABANDONED_AFTER_REFUTATIONS"
#: Имя причины ядра (`ParametricCertificateV1.approximate`), при которой смещение хоста по нормалям вершин делает меш неаффинным при аффинном батче.
DEVELOPABLE_MARKER = "PARAM_NON_AFFINE_DEVELOPABLE_OFFSET"
#: Домен ОТОБРАЖЕНИЯ: точная аффинная часть плюс смещение с нормалями, замороженными на ширине сертификата (см. «ДОМЕНЫ ОТОБРАЖЕНИЯ»); исход домена в модели.
DOMAIN_DISPLAY_APPROXIMATE = "PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1"
#: Исход домена в кадре: ширина вышла за досягаемость приближённого домена (концы интервала ядра ни при чём).
DOMAIN_HELD_DISPLAY_REACH = "PREVIEW_DEVELOPABLE_FROZEN_NORMAL_REACH_END"
#: Исходы, при которых домен ДВИГАЕТСЯ кадром (точный аффинный и приближённый).
SERVED_OUTCOMES = frozenset({DOMAIN_MODELLED, DOMAIN_DISPLAY_APPROXIMATE})

#: Состояния домена в журнале доверия.
TRUST_QUARANTINED = "QUARANTINED"
TRUST_REDUCED = "REDUCED"
TRUST_ABANDONED = "ABANDONED"

#: Номинальная область домена для ПОВТОРНОГО допуска (доля ширины базы): до опровержения домен живёт во всём интервале ядра, а после него возвращается не дальше этой доли (и сжатой журналом).
READMIT_NOMINAL_REACH_RATIO = 0.10
#: Досягаемость приближённого домена (доля ширины базы) и предел его ошибки против точного прогона (метры): замер ±6 % шагами по 0.5 % на полевых развёртках
#: (`tools/blender_drag_accuracy.py --steps 12`; владелец смотрит ±5 %, запас в один шаг) и решение хоста о том, что глазу ещё неважно; число пишется в запись самопроверки.
#: Превысил предел — карантин журнала.
DISPLAY_APPROXIMATE_REACH_RATIO = 0.06
DISPLAY_APPROXIMATE_ERROR_LIMIT = 1e-4
#: Запас оценки ошибки кадра домена-развёртки против первого порядка (`offset * |dn/dalpha| * dt`): кривизна нормали и митра узла стены. Замер (`tools/blender_drag_accuracy.py --safety 0 --steps 12`,
#: 175 записей доменов на `building` (патч 89), `rounded_wall_noise_top` (патчи 3, 4) и `cover.008` (пять патчей), ±6 %): отношение измеренной ошибки к оценке первого порядка не выше 1.000;
#: запас 1.5 оставляет место кривизне, которую эти сцены не показали.
DISPLAY_APPROXIMATE_ERROR_SAFETY = 1.5
#: Отличие наклонов одной сваренной вершины у двух доменов, выше которого сварка не держится на окне (метры на метр): наклоны одной точки — один и тот же точный наклон, округлённый независимо.
WELD_SLOPE_TOLERANCE = 1e-9

#: Отклонение превью от точного прогона, при котором домен опровергнут: доля ширины (метры у позиций, единицы тайла у UV). Это решение
#: хоста о том, что глазу ещё неважно (полпроцента ширины полосы), а не допуск ядра; число пишется в запись самопроверки.
DEVIATION_LIMIT_RATIO = 0.005

#: Правило повторного допуска (см. «ЖУРНАЛ ДОВЕРИЯ»): во сколько раз сжимается область за каждое опровержение, какую долю расстояния
#: опровержения она не переходит, сколько чистых независимых сверок в тени возвращают домен, какая доля предела ошибки считается чистой,
#: на каком расстоянии от базы (доля номинальной области) сверка чиста и сколько опровержений снимают модель домена.
TRUST_SCALE_PER_REFUTATION = 0.5
TRUST_CAP_FRACTION = 0.5
READMIT_CLEAN_CHECKS = 1
READMIT_ERROR_FRACTION = 0.5
READMIT_MIN_DISTANCE_FRACTION = 0.5
ABANDON_AFTER_REFUTATIONS = 3

_ALIVE_NEVER_LOW = math.inf
_ALIVE_NEVER_HIGH = -math.inf


@dataclass(frozen=True, slots=True, eq=False)
class DomainSampleV1:
    """Домен точного прогона на меше: что нужно модели (вершины меша, петли, интервал, токены структуры, наклоны сертификата)."""

    patch_id: int
    domain_id: str
    token: str
    structure: str
    #: Статус заверенного интервала (`CERTIFIED`, `AT_EVENT`, `NOT_CERTIFIED`) либо `""`, если записи нет.
    status: str
    low: float
    high: float | None
    #: Номера вершин МЕША по локальным вершинам домена (порядок ключей батча).
    vertices: object
    loop_start: int
    loop_count: int
    #: Домен-значение для точной проверки вхождения (`AlphaIntervalV1`) либо `None`.
    interval: object | None = None
    #: Наклоны аффинного сертификата ядра: позиции `(вершин, 3)` метры на метр и произведения `uv * alpha` `(петель, 2)`; `None` - сертификата нет либо он назвал причину (`markers`).
    slopes: object | None = None
    uv_slopes: object | None = None
    #: Названные причины, по которым домен не обслуживается (`PARAM_*`); пусто - сертификат с числами.
    markers: tuple = ()
    #: Названные причины ядра, по которым меш домена аффинен лишь приближённо при аффинном батче (развёртка: `PARAM_NON_AFFINE_DEVELOPABLE_OFFSET`); числа есть.
    approximate: tuple = ()
    #: Скорость поворота нормали смещения домена по ширине (`ParametricCertificateV1.approximate_rate`, 1/м): по ней считается досягаемость кадра (`_display_reach`).
    approximate_rate: float = 0.0
    #: Номера доменов (в порядке образца) соседей по стене, чьи нормали входят в смещение узлов этого домена (`MeshArraysV1.domain_partners`).
    partners: tuple = ()
    #: LIVE_DRAG_COHERENT_VERTEX_CLAMPED: предельная ширина каждой вершины домена (`KERNEL_LIMIT_FIELD` сертификата), `None` - поля нет.
    limits: object | None = None
    floors: object | None = None
    #: Ширина, при которой посчитаны нормали смещения домена (`normals_alpha` его результата, а без неё ширина сертификата); `nan` - ширина образца. Образец инкрементального такта (`envelope_width_composite`) хранит строки обслуженных доменов как были, поэтому у домена-развёртки
    #: нормали заморожены на ширине ПРЕЖНЕГО прогона, а не образца: досягаемость приближённого кадра (`_display_reach`) считается от неё.
    normal_alpha: float = float("nan")
    #: Закон `WALL_EDGE_SPLIT_V1` (`MeshArraysV1.domain_wall_splits`): петли меша этого домена, которых нет в виде домена; их наклоны - те же доли наклонов концов ребра.
    wall_splits: tuple = ()
    #: Наклоны позиций сертификата домена до закона `WALL_NODE_MEAN_LEVEL_V1` (`with_mean_slopes`); `None` - `slopes` и есть они.
    own_slopes: object | None = None


_DOMAIN_FIELDS = DomainSampleV1.__slots__
_DOMAIN_VALUES = attrgetter(*_DOMAIN_FIELDS)
_AT_VERTICES, _AT_LOOP_START, _AT_PARTNERS = (_DOMAIN_FIELDS.index(name) for name in ("vertices", "loop_start", "partners"))


def relocated_domain(domain: DomainSampleV1, vertices, loop_start: int, partners: tuple) -> DomainSampleV1:
    """Строка домена на новом месте в меше (номера вершин, начало петель, соседи по стене), всё прочее - те же объекты: то же, что `replace(domain, vertices=..., loop_start=..., partners=...)`,
    без его разбора полей на каждый вызов (ROWS_RELOCATED_V1: перекладка составного образца переносит так сотни строк за такт)."""

    values = list(_DOMAIN_VALUES(domain))
    values[_AT_VERTICES], values[_AT_LOOP_START], values[_AT_PARTNERS] = vertices, loop_start, partners
    return DomainSampleV1(*values)


@dataclass(frozen=True, slots=True, eq=False)
class MeshImageV1:
    """Меш точного прогона, кроме позиций и UV, в numpy (int32): всё, что `_fill_mesh` кладёт в меш, и ничего лишнего.

    Грани: начало каждой в плоском списке вершин, сам плоский список (индексы вершин меша по обходу граней), домен и номер владельца каждой грани; швы - пары вершин.
    Из образа и позиций с UV образца меш собирается на месте без питоновских кортежей (`envelope_production_mesh.rebuild_mesh_from_image`).
    """

    face_starts: object
    face_vertices: object
    face_domain: object
    face_owner: object
    seams: object
    edge_buffers: tuple | None = field(default=None, repr=False, compare=False)
    strip_groups: bytes | None = field(default=None, repr=False, compare=False)

    @property
    def face_count(self) -> int:
        return int(self.face_starts.shape[0])


def mesh_image_of(arrays) -> MeshImageV1:
    """Образ меша по массивам меша (`build_mesh_arrays`): те же числа, что кладёт в меш `_fill_mesh`, в numpy.

    У массивов нативной сборки (`arrays.buffers`, MESH_ASSEMBLY_BUFFERS_V1) образ берётся из буферов приведением к int32, без кортежей: те же числа и тот же `dtype`.
    """

    buffers = getattr(arrays, "buffers", None)
    if buffers is not None:
        return MeshImageV1(
            face_starts=buffers.face_starts[:-1].astype(np.int32),
            face_vertices=buffers.face_vertices.astype(np.int32),
            face_domain=buffers.face_domain_array.astype(np.int32),
            face_owner=buffers.face_owner_array.astype(np.int32),
            seams=buffers.seams_array.astype(np.int32).reshape(-1, 2),
            edge_buffers=getattr(buffers, "edge_buffers", None),
            strip_groups=getattr(buffers, "strip_groups", None),
        )
    faces = arrays.faces
    lengths = np.fromiter(map(len, faces), dtype=np.int32, count=len(faces))
    starts = np.zeros(len(faces), dtype=np.int32)
    if len(faces) > 1:
        np.cumsum(lengths[:-1], out=starts[1:])
    return MeshImageV1(
        face_starts=starts,
        face_vertices=np.fromiter(chain.from_iterable(faces), dtype=np.int32, count=int(lengths.sum())),
        face_domain=np.asarray(arrays.face_domain, dtype=np.int32),
        face_owner=np.asarray(arrays.face_owner, dtype=np.int32),
        seams=np.asarray(arrays.seam_edges, dtype=np.int32).reshape(-1, 2),
    )


def layout_digest_of(image: MeshImageV1, vertices: int, loops: int) -> str:
    """Отпечаток раскладки (без номеров владельцев): число вершин и петель, грани, домен каждой грани, швы."""

    digest = hashlib.blake2b(digest_size=16)
    digest.update(f"{vertices}:{loops}:{image.face_count}".encode("ascii"))
    for array in (image.face_starts, image.face_vertices, image.face_domain, image.seams):
        digest.update(array.tobytes())
    return digest.hexdigest()


@dataclass(frozen=True, slots=True, eq=False)
class PreviewSampleV1:
    """Точный прогон в виде, в котором модель его читает: массивы меша и домены. Неизменяем; ключ — чья это геометрия."""

    key: tuple
    alpha_text: str
    alpha: float
    positions: object
    uvs: object
    domains: tuple
    arrays_digest: str
    source_revision: str
    #: Отпечаток раскладки меша, которую кладёт `_fill_mesh` по этим массивам (число вершин и петель, грани, домен каждой грани, швы): два образца с равным отпечатком кладут меш
    #: одинаково во всём, кроме чисел позиций и UV и номеров владельцев граней, поэтому точный кадр одного вправе лечь в меш другого одной записью `co`, `uv` и `cftuv_owner`
    #: (WIDTH_REFRESH_LEAN_V1). Номера владельцев (`claim:N`) в отпечаток НЕ входят: ядро нумерует огибающие по отсортированным именам, имена несут ширину, и порядок меняется
    #: от ширины к ширине при той же структуре (на `building` у 480-500 граней из 907 уже при +0.1 %); это целочисленный атрибут граней, а не раскладка.
    layout_digest: str = ""
    #: Меш образца в numpy (`MeshImageV1`): из него меш пересобирается на месте, когда раскладка сменилась (точный lean-кадр, отмена после него).
    image: object = None
    #: Смещение декали над поверхностью (метры), с которым построены позиции образца (`MeshArraysV1.offset`): ошибка кадра домена-развёртки пропорциональна ему (`_display_reach`).
    offset: float = 0.0
    #: `{номер патча: результат домена}` прогонов, из которых сложен образец: ИХ сдвигает аффинный сертификат, когда инкрементальный такт (WIDTH_REFRESH_INCREMENTAL_V1) обслуживает домен, а не
    #: считает его заново. Домены без сертификата с числами сюда не входят (сдвигать нечем). Результат домена - прежний прогон на СВОЕЙ ширине (`certificate.alpha`), не копия, сдвинутая ранее.
    origins: object = None
    #: Раскладочные справочники образца (номер домена по патчу, домены по общей ссылке вершины, соседи по стене наоборот): считаются один раз и переходят к образцам той же раскладки (`envelope_width_composite`).
    cache: dict = field(default_factory=dict)
    #: Закон `WALL_NODE_MEAN_LEVEL_V1`: пары узлов `(домен, узел, домен, узел)`, ставшие одной вершиной (`with_mean_slopes`).
    wall_means: tuple = ()
    #: Закон сварки, под которым сложен образец (`MeshArraysV1.weld_law`): такт варит тем же законом; пусто - закон хоста по умолчанию.
    weld_law: tuple = ()

    @property
    def vertex_count(self) -> int:
        return int(self.positions.shape[0])

    @property
    def loop_count(self) -> int:
        return int(self.uvs.shape[0])

    @property
    def alpha_fraction(self) -> Fraction:
        return Fraction(self.alpha_text)

    @property
    def nbytes(self) -> int:
        return int(self.positions.nbytes + self.uvs.nbytes + sum(item.vertices.nbytes for item in self.domains))


@dataclass(frozen=True, slots=True)
class PreviewRefusalV1:
    """Отказ построения: имя и деталь (не молчание)."""

    outcome: str
    detail: str = ""


@dataclass(frozen=True, slots=True)
class DomainTrustV1:
    """Что журнал знает о доверии к модели одного домена: состояние, число опровержений, сжатие области и чистые сверки."""

    state: str
    refutations: int
    #: Множитель номинальной досягаемости: `TRUST_SCALE_PER_REFUTATION ** refutations`.
    scale: float
    #: Верхняя граница досягаемости (доля ширины базы), найденная опровержением: `TRUST_CAP_FRACTION` расстояния, на котором оно случилось.
    reach_cap: float
    #: Независимых чистых сверок в тени с последнего опровержения.
    clean_checks: int = 0


@dataclass(frozen=True, slots=True, eq=False)
class TrustLedgerV1:
    """Журнал доверия по ключу образца: `(патч, домен) -> DomainTrustV1`. Неизменяем по соглашению: `advance_ledger` даёт новый."""

    key: tuple
    entries: dict

    def get(self, patch_id: int, domain_id: str) -> DomainTrustV1 | None:
        return self.entries.get((int(patch_id), str(domain_id)))

    def counts(self) -> dict:
        found: dict = {}
        for entry in self.entries.values():
            found[entry.state] = found.get(entry.state, 0) + 1
        return found


def empty_ledger(key: tuple) -> TrustLedgerV1:
    return TrustLedgerV1(tuple(key), {})


@dataclass(frozen=True, slots=True, eq=False)
class PreviewModelV1:
    """Наклоны позиций и UV по вершинам и петлям базы, окна жизни доменов, исходы доменов и карантин: модель ИЗ АФФИННОГО СЕРТИФИКАТА одного точного прогона."""

    base: PreviewSampleV1
    #: Наклон позиции каждой вершины меша (метры на метр) и `d(uv * alpha) / d alpha - uv0` каждой петли: `uv = uv0 + e1 * dt / alpha`.
    a1: object
    e1: object
    vlow: object
    vhigh: object
    #: Число петель UV у каждого домена базы (петли домена лежат в `uvs` подряд, в порядке доменов): по нему живость домена
    #: раскладывается на петли без индекса на каждую петлю.
    loop_counts: object
    dlow: object
    dhigh: object
    #: `((патч, домен, исход, степень, досягаемость), ...)` по доменам базы: `MODELLED` со степенью 1 (аффинный сертификат) и досягаемостью (`None` — только интервал ядра; после
    #: возврата из карантина — доля ширины базы), `QUARANTINED`/`ABANDONED` с тем же наклоном (по нему идёт сверка в тени), либо причина со степенью 0.
    rows: tuple
    #: Карантин: булев массив по доменам и по вершинам (`None` — карантина нет). Окна `dlow`/`dhigh` и `vlow`/`vhigh` его не знают: сверка в
    #: тени считает предсказание по ним, а кадр двигает только то, что не в карантине.
    quarantined: object | None = None
    vertex_quarantined: object | None = None
    #: Окно ТЕНИ по доменам (интервал ядра и НОМИНАЛЬНАЯ область, не сжатая журналом): где предсказание карантинного домена судится в тени.
    shadow_low: object | None = None
    shadow_high: object | None = None
    #: Булев массив по доменам: кадр домена приближённый (`PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1`); `None` - таких доменов нет. Остаётся истиной и у домена в карантине.
    approximate: object | None = None

    @property
    def key(self) -> tuple:
        return self.base.key

    @property
    def base_alpha(self) -> float:
        return self.base.alpha

    @property
    def modelled_domains(self) -> int:
        """Домены, которые модель двигает: точные аффинные и приближённые (последние - `approximate_domains`)."""

        return sum(1 for row in self.rows if row[2] in SERVED_OUTCOMES)

    @property
    def approximate_domains(self) -> int:
        return sum(1 for row in self.rows if row[2] == DOMAIN_DISPLAY_APPROXIMATE)

    @property
    def domain_count(self) -> int:
        return len(self.rows)

    def reason_counts(self) -> dict:
        found: dict = {}
        for row in self.rows:
            if row[2] not in SERVED_OUTCOMES:
                found[row[2]] = found.get(row[2], 0) + 1
        return found

    @property
    def own_bytes(self) -> int:
        """Байты самой модели (наклоны, окна, индекс петель, карантин); база считается отдельно: она нужна и без неё."""

        arrays = (
            self.a1, self.e1, self.vlow, self.vhigh, self.loop_counts, self.dlow, self.dhigh,
            self.quarantined, self.vertex_quarantined, self.shadow_low, self.shadow_high, self.approximate,
        )
        return int(sum(item.nbytes for item in arrays if item is not None))

    @property
    def nbytes(self) -> int:
        return self.own_bytes + self.base.nbytes


@dataclass(frozen=True, slots=True)
class PreviewFrameV1:
    """Кадр превью: готовые к записи плоские массивы float32, живые и придержанные домены, отказ (пусто — кадр есть)."""

    alpha: float
    positions: object
    uvs: object
    live_domains: int
    held_domains: int
    #: Номера патчей придержанных доменов в порядке базы и их исход.
    held: tuple
    refusal: str = ""
    seconds: float = 0.0
    #: Сколько из живых доменов - приближённые (`PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1`); остальные живые точны.
    approximate_domains: int = 0
    #: LIVE_DRAG_COHERENT_V1 (`coherent_frame`): сколько живых доменов двигает наклон сертификата ЗА окном модели (`LIVE_DRAG_COHERENT_EXTRAPOLATED`, причины окна - `extrapolated_reasons`:
    #: `((имя, сколько), ...)`) и сколько - конечная разность двух последних точных образцов (`LIVE_DRAG_COHERENT_FINITE_DIFFERENCE`). У обычного кадра - нули.
    extrapolated: int = 0
    estimated: int = 0
    extrapolated_reasons: tuple = ()
    coherent: bool = False
    #: LIVE_DRAG_COHERENT_VERTEX_CLAMPED: сколько вершин связного кадра стоят на своей предельной ширине.
    clamped: int = 0

    @property
    def outcome(self) -> str:
        if self.coherent and not self.refusal:
            return LIVE_DRAG_COHERENT_V1
        return self.refusal or PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1


@dataclass(frozen=True, slots=True)
class DeviationV1:
    """Апостериорная сверка предсказания модели с точным прогоном: наибольшие отклонения, судимые домены и опровергнутые."""

    alpha: float
    max_position: float
    max_uv: float
    domains_checked: int
    domains_skipped: int
    worst_patch: int
    #: Номера доменов (в `rows`), отклонение которых выше предела.
    refuted: tuple
    refusal: str = ""
    #: Карантинные домены: номера (в `rows`), чьё предсказание в тени чисто (в пределах доли предела) и чьё выше предела.
    shadow_clean: tuple = ()
    shadow_refuted: tuple = ()
    #: Расстояние ширины прогона от базы модели, доля ширины базы; наибольшее отношение отклонения к пределу среди судимых доменов.
    relative_distance: float = 0.0
    worst_ratio: float = 0.0


# --------------------------------------------------------------------------
# Прогон -> образец
# --------------------------------------------------------------------------


def sample_of(results, arrays, *, key: tuple, alpha_text: str, origins: dict | None = None, finish: list | None = None) -> PreviewSampleV1:
    """Образец точного прогона: `arrays` — массивы меша тех же `results` (`build_mesh_arrays`), `key` — чья это геометрия.

    Домены берутся в порядке меша (`arrays.domain_keys`); запись интервала, подпись структуры и аффинный сертификат читаются из результата домена. Наклоны сертификата лежат в порядке вида
    домена (вершины по ключу батча, петли по граням), как и номера вершин меша и петли `uvs`, поэтому выравнивать их не нужно.

    `origins` - результаты, которые образец хранит для инкрементального такта (`PreviewSampleV1.origins`); без них образец хранит результаты `results`, у которых есть сертификат с числами.
    `finish` - список, куда пишется имя отказа порта строк при заказе `NATIVE` (`SAMPLE_ROWS_DECLINED`): быстрый кадр считает его `DRAG_FRAME_DECLINED_FINISH_<имя>`.
    """

    copy = getattr(arrays, "bevel_copy", None)  # BEVEL_FACES_BOTH_V2: домен копии граней бевела - в массивах, а не в результатах прогона
    partners = tuple(getattr(arrays, "domain_partners", ()) or ())
    wall_splits = tuple(getattr(arrays, "domain_wall_splits", ()) or ())
    buffers = getattr(arrays, "buffers", None)  # MESH_ASSEMBLY_BUFFERS_V1: числа из буферов нативной сборки, без кортежей (копии: образец свой)
    # PREVIEW_SAMPLE_ROWS_NATIVE_V1: строки доменов и origins одним вызовом порта; отказ порта назван (`FALLBACKS`, на быстром кадре - `finish`), строки строит эталон
    answer = None if buffers is None else _native_rows(results, arrays, buffers, copy, partners, wall_splits, alpha_text, origins is None)
    if answer is None:
        if buffers is not None and finish is not None:
            from .envelope_mesh_assembly import MESH_ASSEMBLY_NATIVE, mesh_assembly_backend

            if mesh_assembly_backend() == MESH_ASSEMBLY_NATIVE:
                finish.append(SAMPLE_ROWS_DECLINED)
        domains = _python_rows(results, arrays, buffers, copy, partners, wall_splits, alpha_text)
    else:
        domains = list(answer[0])
        if origins is None:
            origins = answer[1]
    if buffers is None:
        positions = np.asarray(arrays.positions, dtype=np.float64).reshape(-1, 3)
        uvs = np.asarray(arrays.uvs, dtype=np.float64).reshape(-1, 2)
    else:
        positions = np.array(buffers.positions_array, dtype=np.float64)
        uvs = np.array(buffers.uvs_array, dtype=np.float64)
    image = mesh_image_of(arrays)
    if origins is None:
        origins = {int(item.patch_id): item for item in results if _has_slopes_to_move(item)}
    return PreviewSampleV1(
        key=tuple(key),
        alpha_text=str(alpha_text),
        alpha=float(alpha_text),
        positions=positions,
        uvs=uvs,
        domains=with_mean_slopes(tuple(domains), tuple(getattr(arrays, "wall_means", ()) or ())),
        wall_means=tuple(getattr(arrays, "wall_means", ()) or ()),
        weld_law=tuple(getattr(arrays, "weld_law", ()) or ()),
        arrays_digest=str(arrays.digest),
        source_revision=str(arrays.source_revision),
        layout_digest=layout_digest_of(image, int(positions.shape[0]), int(uvs.shape[0])),
        image=image,
        offset=float(getattr(arrays, "offset", 0.0) or 0.0),
        origins=origins,
    )


#: PREVIEW_SAMPLE_ROWS_NATIVE_V1 (DRAG-FULL part 2d): операция порта, которая строит строки доменов образца и его origins одним вызовом (`cftuv_native.preview_sample_rows`);
#: её эталон - `_python_rows` (`domain_sample_of`) и `_has_slopes_to_move`, закреплены в `tick_pin.HOST_ROOTS`.
PREVIEW_SAMPLE_ROWS_OPERATION = "preview_sample_rows"
#: Имя отказа порта строк на быстром кадре перетаскивания (`DRAG_FRAME_DECLINED_FINISH_<имя>`): строки построил эталон.
SAMPLE_ROWS_DECLINED = "SAMPLE_ROWS"


def _native_rows(results, arrays, buffers, copy, partners: tuple, wall_splits: tuple, alpha_text: str, want_origins: bool):
    """`(строки, origins | None)` порта либо `None` (заказан эталон, колеса нет, порт отказал вход: названо в `FALLBACKS`). Номера вершин домена - вид одной int32-копии индекса кадра."""

    from .envelope_mesh_assembly import native_answer

    law = (
        DomainSampleV1, _DOMAIN_FIELDS, (DOMAIN_NO_CERTIFICATE, DOMAIN_ALPHA_MISMATCH, DOMAIN_SHAPE_MISMATCH), (KERNEL_LIMIT_FIELD, KERNEL_FLOOR_FIELD),
        np.frombuffer, np.asarray, np.float64, Fraction,
    )
    return native_answer(
        PREVIEW_SAMPLE_ROWS_OPERATION, law, tuple(results), copy, tuple(arrays.domain_keys), tuple(arrays.domain_loop_counts), tuple(arrays.domain_tokens),
        buffers.index_array.astype(np.int32), tuple(buffers.vertex_starts), partners, wall_splits, _alpha_of(alpha_text), bool(want_origins),
    )


def _python_rows(results, arrays, buffers, copy, partners: tuple, wall_splits: tuple, alpha_text: str) -> list:
    """Строки доменов образца путём питона (эталон порта PREVIEW_SAMPLE_ROWS_NATIVE_V1): `domain_sample_of` по доменам меша в его порядке."""

    by_key = {(item.patch_id, item.domain_id): item for item in results}
    if copy is not None:
        by_key[(copy.patch_id, copy.domain_id)] = copy
    domains = []
    start = 0
    for number, (patch_id, domain_id) in enumerate(arrays.domain_keys):
        count = int(arrays.domain_loop_counts[number])
        domains.append(
            domain_sample_of(
                by_key[(patch_id, domain_id)],
                token=str(arrays.domain_tokens[number]),
                vertices=np.asarray(arrays.domain_vertex_index[number], dtype=np.int32) if buffers is None else buffers.domain_index(number).astype(np.int32),
                loop_start=start,
                loop_count=count,
                partners=tuple(int(item) for item in partners[number]) if number < len(partners) else (),
                alpha_text=alpha_text,
                wall_splits=wall_splits[number] if number < len(wall_splits) else (),
            )
        )
        start += count
    return domains


def with_mean_slopes(domains: tuple, means: tuple) -> tuple:
    """Строки доменов, у которых наклон вершины закона `WALL_NODE_MEAN_LEVEL_V1` - среднее наклонов двух её узлов (`(домен, узел, домен, узел)`): вершина лежит посередине между двумя аффинными по ширине узлами, значит её наклон именно он.

    Сварка считает позицию из точных узлов сама (`mesh_weld`); здесь только кадр модели между тактами. Сосед без чисел: строка остаётся как есть, и `_weld_conflicts` назовёт домен. Читает `own_slopes`, поэтому повторный вызов над строками такта верен.
    """

    if not means:
        return domains
    rows = list(domains)
    edits: dict = {}
    for first, node, second, other in means:
        left, right = rows[first], rows[second]
        own_left = left.slopes if left.own_slopes is None else left.own_slopes
        own_right = right.slopes if right.own_slopes is None else right.own_slopes
        if own_left is None or own_right is None:
            continue
        middle = 0.5 * (own_left[node] + own_right[other])
        edits.setdefault(first, []).append((node, middle))
        edits.setdefault(second, []).append((other, middle))
    for number, changes in edits.items():
        row = rows[number]
        own = row.slopes if row.own_slopes is None else row.own_slopes
        slopes = np.array(own, dtype=np.float64)
        for local, value in changes:
            slopes[local] = value
        rows[number] = replace(row, slopes=slopes, own_slopes=own)
    return tuple(rows)


def domain_sample_of(result, *, token: str, vertices, loop_start: int, loop_count: int, partners: tuple, alpha_text: str, wall_splits: tuple = ()) -> DomainSampleV1:
    """Домен образца по результату домена: запись интервала, подпись структуры, наклоны сертификата (либо названные причины) и положение домена в меше (`vertices`, петли, соседи по стене)."""

    interval = getattr(result, "alpha_interval", None)
    certificate = getattr(result, "parametric", None)
    slopes, uv_slopes, markers = _certificate_slopes(certificate, int(vertices.shape[0]), int(loop_count), alpha_text, wall_splits)
    return DomainSampleV1(
        patch_id=int(result.patch_id),
        domain_id=str(result.domain_id),
        token=str(token),
        structure=str(getattr(result, "structure_digest", "")),
        status="" if interval is None else str(interval.status),
        low=float("nan") if interval is None else float(interval.low),
        high=None if interval is None or interval.high is None else float(interval.high),
        vertices=vertices,
        loop_start=int(loop_start),
        loop_count=int(loop_count),
        interval=interval,
        slopes=slopes,
        uv_slopes=uv_slopes,
        markers=markers,
        approximate=tuple(getattr(certificate, "approximate", ()) or ()) if slopes is not None else (),
        approximate_rate=float(getattr(certificate, "approximate_rate", 0.0) or 0.0) if slopes is not None else 0.0,
        partners=tuple(partners),
        wall_splits=tuple(wall_splits),
        normal_alpha=float(getattr(result, "normals_alpha", 0.0) or certificate.alpha) if slopes is not None else float("nan"),
        limits=kernel_vertex_limits(certificate, int(vertices.shape[0])) if slopes is not None else None,
        floors=kernel_vertex_limits(certificate, int(vertices.shape[0]), KERNEL_FLOOR_FIELD) if slopes is not None else None,
    )


def kernel_vertex_limits(certificate, vertices: int, name: str = KERNEL_LIMIT_FIELD):
    """Предельные ширины вершин домена из сертификата (`KERNEL_LIMIT_FIELD` либо `KERNEL_FLOOR_FIELD`, float64) либо `None`: поля нет либо его размер не тот (тогда предела нет, как прежде)."""

    raw = getattr(certificate, name, None)
    if raw is None:
        return None
    limits = np.frombuffer(raw, dtype=np.float64) if isinstance(raw, (bytes, bytearray, memoryview)) else np.asarray(raw, dtype=np.float64).reshape(-1)
    return limits if limits.shape == (vertices,) else None


def _has_slopes_to_move(result) -> bool:
    """Результат домена, который инкрементальный такт может сдвигать: материализован и несёт сертификат с числами."""

    certificate = getattr(result, "parametric", None)
    return result.is_materialized and certificate is not None and not certificate.markers and certificate.vertex_count > 0


@functools.lru_cache(maxsize=16)
def _alpha_of(alpha_text: str) -> Fraction:
    """`Fraction(alpha_text)`, разобранная один раз на текст ширины: образец сверяет с ней сертификат КАЖДОГО домена (~1000 разборов строки на нажатие `cover.008`)."""

    return Fraction(alpha_text)


def _certificate_slopes(certificate, vertices: int, loops: int, alpha_text: str, wall_splits: tuple = ()) -> tuple:
    """`(наклоны позиций, наклоны произведений uv * alpha, причины)` сертификата домена; чисел нет, когда сертификата нет, он назвал причину, он выпущен на другой ширине, чем образец, либо не сошёлся по размерам с видом домена."""

    if certificate is None:
        return None, None, (DOMAIN_NO_CERTIFICATE,)
    if certificate.markers:
        return None, None, tuple(certificate.markers)
    if certificate.alpha != _alpha_of(alpha_text):
        return None, None, (DOMAIN_ALPHA_MISMATCH,)
    if certificate.vertex_count != vertices or certificate.loop_count + len(wall_splits) != loops:
        return None, None, (DOMAIN_SHAPE_MISMATCH,)
    slopes = np.frombuffer(certificate.position_slopes, dtype=np.float64).reshape(-1, 3)
    uv_slopes = np.frombuffer(certificate.loop_slopes, dtype=np.float64).reshape(-1, 2)
    if wall_splits:
        # Новая петля - доля наклонов концов ребра: узел и конец ребра движутся по одному ребру, поэтому доля в окне сертификата постоянна.
        places = [item[0] for item in wall_splits]
        values = [uv_slopes[item[1]] + (uv_slopes[item[2]] - uv_slopes[item[1]]) * item[3] for item in wall_splits]
        uv_slopes = np.insert(uv_slopes, places, values, axis=0)
    return slopes, uv_slopes, ()


# --------------------------------------------------------------------------
# Журнал доверия
# --------------------------------------------------------------------------


def advance_ledger(ledger: TrustLedgerV1 | None, model: PreviewModelV1 | None, check: DeviationV1 | None):
    """`(новый журнал, события)` после апостериорной сверки `check` модели `model` с точным прогоном.

    События — `(патч, домен, имя)`: `DOMAIN_QUARANTINED`, `DOMAIN_ABANDONED`, `DOMAIN_READMITTED` (правило — в шапке модуля). Журнал другого
    ключа забыт: он говорил про другую геометрию. Сверка без вердикта (`refusal`) журнал не меняет.
    """

    if model is None:
        return (ledger if ledger is not None else empty_ledger(())), ()
    if ledger is None or ledger.key != model.key:
        ledger = empty_ledger(model.key)
    if check is None or check.refusal:
        return ledger, ()
    entries = dict(ledger.entries)
    events = []

    def refute(number: int) -> None:
        patch_id, domain_id = model.rows[number][0], model.rows[number][1]
        prior = entries.get((patch_id, domain_id))
        refutations = 1 if prior is None else prior.refutations + 1
        cap = min(math.inf if prior is None else prior.reach_cap, TRUST_CAP_FRACTION * check.relative_distance)
        abandoned = refutations >= ABANDON_AFTER_REFUTATIONS
        entries[(patch_id, domain_id)] = DomainTrustV1(
            TRUST_ABANDONED if abandoned else TRUST_QUARANTINED, refutations, TRUST_SCALE_PER_REFUTATION**refutations, cap
        )
        events.append((patch_id, domain_id, DOMAIN_ABANDONED if abandoned else DOMAIN_QUARANTINED))

    for number in (*check.refuted, *check.shadow_refuted):
        refute(int(number))
    for number in check.shadow_clean:
        patch_id, domain_id = model.rows[number][0], model.rows[number][1]
        entry = entries.get((patch_id, domain_id))
        if entry is None or entry.state != TRUST_QUARANTINED:
            continue
        clean = entry.clean_checks + 1
        if clean >= READMIT_CLEAN_CHECKS:
            entries[(patch_id, domain_id)] = replace(entry, state=TRUST_REDUCED, clean_checks=clean)
            events.append((patch_id, domain_id, DOMAIN_READMITTED))
        else:
            entries[(patch_id, domain_id)] = replace(entry, clean_checks=clean)
    if not events and entries == ledger.entries:
        return ledger, ()
    return TrustLedgerV1(ledger.key, entries), tuple(events)


# --------------------------------------------------------------------------
# Построение
# --------------------------------------------------------------------------


def _domain_reason(domain: DomainSampleV1) -> str:
    """`""` — домен обслуживается; иначе имя причины (без сравнения с другими прогонами: наклоны дал сертификат)."""

    if not domain.token:
        return DOMAIN_NOT_MATERIALIZED
    if domain.status != INTERVAL_CERTIFIED or domain.interval is None:
        return DOMAIN_NO_INTERVAL
    if domain.markers:
        return domain.markers[0]
    return ""


def _trusted_reach(reach, entry: DomainTrustV1 | None):
    """Область домена после возврата из карантина: `min(номинал * масштаб, предел опровержения)`; `None` без записи журнала (весь интервал ядра)."""

    if entry is None:
        return reach
    nominal = READMIT_NOMINAL_REACH_RATIO if reach is None else reach
    return min(nominal * entry.scale, entry.reach_cap)


@dataclass(frozen=True, slots=True, eq=False)
class _EntriesV1:
    """Раскладка образца как плоские массивы: пары `(домен, вершина меша)` подряд по доменам и порядок вершин для свёрток по вершине (считается один раз на раскладку, лежит в `PreviewSampleV1.cache`)."""

    domain: object
    vertex: object
    #: Начало записей каждого домена (длина доменов + 1) и число записей на вершину меша.
    bounds: object
    total: object
    #: Порядок записей по вершине (устойчивый), начала групп в нём и вершина каждой группы: свёртка по вершине без `ufunc.at`.
    order: object
    starts: object
    groups: object


def _entries_of(base: PreviewSampleV1) -> _EntriesV1:
    found = base.cache.get("entries")
    if found is None:
        lengths = np.fromiter((item.vertices.shape[0] for item in base.domains), dtype=np.int64, count=len(base.domains))
        vertex = np.concatenate([item.vertices for item in base.domains]).astype(np.int64) if len(base.domains) else np.zeros(0, dtype=np.int64)
        bounds = np.zeros(len(base.domains) + 1, dtype=np.int64)
        np.cumsum(lengths, out=bounds[1:])
        order = np.argsort(vertex, kind="stable")
        ordered = vertex[order]
        starts = np.flatnonzero(np.concatenate(([True], ordered[1:] != ordered[:-1]))) if ordered.size else np.zeros(0, dtype=np.int64)
        found = base.cache["entries"] = _EntriesV1(
            domain=np.repeat(np.arange(len(base.domains), dtype=np.int64), lengths),
            vertex=vertex,
            bounds=bounds,
            total=np.bincount(vertex, minlength=base.vertex_count),
            order=order,
            starts=starts,
            groups=ordered[starts] if ordered.size else np.zeros(0, dtype=np.int64),
        )
    return found


def _scatter_last(target, indices, values) -> None:
    """`target[indices] = values`, а у повторяющегося индекса остаётся ПОСЛЕДНЕЕ значение (порядок записей), без зависимости от порядка обхода внутри numpy."""

    if indices.size == 0:
        return
    order = np.argsort(indices, kind="stable")
    ordered = indices[order]
    last = np.concatenate((ordered[1:] != ordered[:-1], [True]))
    target[ordered[last]] = values[order][last]


def _weld_conflicts(base: PreviewSampleV1, modelled, slopes_of) -> set:
    """Номера доменов, у которых хоть одна сваренная вершина получила от другого домена иной наклон (больше `WELD_SLOPE_TOLERANCE`)."""

    entries = _entries_of(base)
    chosen = np.zeros(len(base.domains), dtype=bool)
    slopes = np.zeros((entries.vertex.shape[0], 3))
    for number in modelled:
        chosen[number] = True
        slopes[entries.bounds[number] : entries.bounds[number + 1]] = slopes_of[number]
    valid = chosen[entries.domain]
    if not valid.any():
        return set()
    low = np.minimum.reduceat(np.where(valid[:, None], slopes, np.inf)[entries.order], entries.starts, axis=0)
    high = np.maximum.reduceat(np.where(valid[:, None], slopes, -np.inf)[entries.order], entries.starts, axis=0)
    broken_group = (high - low).max(axis=1) > WELD_SLOPE_TOLERANCE
    if not broken_group.any():
        return set()
    broken = np.zeros(base.vertex_count, dtype=bool)
    broken[entries.groups] = broken_group
    return set(np.unique(entries.domain[broken[entries.vertex] & valid]).tolist())


def _partner_state(base: PreviewSampleV1, domain: DomainSampleV1) -> tuple:
    """`(заблокирован, приближён, скорость нормали соседей)` по соседям домена на стене (закон `WALL_MITER_OFFSET_V1`: узел смещается по нормалям ОБОИХ доменов).

    Сосед без сертификата: нормали его вершин неизвестны, домен не обслуживается. Сосед-развёртка (`approximate`): его нормали меняются с шириной, и узлы этого домена смещаются по ним,
    поэтому и его кадр приближён - по той же причине, что и у соседа (`PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1`), со скоростью нормали соседа.
    """

    blocked = approximate = False
    rate = 0.0
    for other in domain.partners:
        neighbour = base.domains[other]
        if DOMAIN_NO_CERTIFICATE in neighbour.markers:
            blocked = True
        elif neighbour.approximate:
            approximate = True
            rate = max(rate, neighbour.approximate_rate)
    return blocked, approximate, rate


def _normal_sources(base: PreviewSampleV1, domain: DomainSampleV1) -> list:
    """`[(скорость нормали, ширина, на которой нормали заморожены), ...]` приближённых источников смещения домена: его собственные нормали (развёртка) и нормали соседей по стене, которые тоже развёртки."""

    found = []
    for item in (domain, *(base.domains[other] for other in domain.partners)):
        if item.approximate:
            found.append((item.approximate_rate, base.alpha if item.normal_alpha != item.normal_alpha else item.normal_alpha))
    return found


def _display_reach(offset: float, rate: float, alpha: float) -> float:
    """Досягаемость приближённого домена (доля ширины базы): не больше `DISPLAY_APPROXIMATE_REACH_RATIO` и не дальше, чем оценка ошибки замороженного смещения остаётся в пределе.

    Смещение хоста идёт вдоль нормали вершины, и за сдвиг ширины `dt` оно меняется на `offset * |dn/dalpha| * dt` в первом порядке (скорость - `approximate_rate` сертификата, ядро сверило её
    с конечной разностью собственных нормалей). Оценка ошибки кадра - это с запасом `DISPLAY_APPROXIMATE_ERROR_SAFETY` (кривизна нормали, митра узла стены). Смещение неизвестно (ноль) - берётся
    общий потолок; скорость не число либо бесконечна - ноль (домен не двигается и назван).
    """

    per_width = offset * rate * DISPLAY_APPROXIMATE_ERROR_SAFETY
    if per_width != per_width:
        return 0.0
    if per_width <= 0.0:
        return DISPLAY_APPROXIMATE_REACH_RATIO
    return min(DISPLAY_APPROXIMATE_REACH_RATIO, DISPLAY_APPROXIMATE_ERROR_LIMIT / (per_width * alpha))


#: PREVIEW_MODEL_NATIVE_V1: операция порта `build_model` (`cftuv_native.preview_model_build`, `native/cftuv-python/src/preview_model.rs`), имена исходов и числа закона - отсюда.
PREVIEW_MODEL_OPERATION = "preview_model_build"
_NATIVE_NAMES = (
    DOMAIN_MODELLED, DOMAIN_NOT_MATERIALIZED, DOMAIN_NO_INTERVAL, DOMAIN_WELD_PARTNER, DOMAIN_WELD_DISAGREES, DOMAIN_DISPLAY_APPROXIMATE,
    DOMAIN_QUARANTINED, DOMAIN_ABANDONED, DOMAIN_NO_CERTIFICATE, INTERVAL_CERTIFIED, TRUST_QUARANTINED, TRUST_ABANDONED,
)
_NATIVE_LAW = (READMIT_NOMINAL_REACH_RATIO, DISPLAY_APPROXIMATE_REACH_RATIO, DISPLAY_APPROXIMATE_ERROR_LIMIT, DISPLAY_APPROXIMATE_ERROR_SAFETY, WELD_SLOPE_TOLERANCE)


def build_model(base: PreviewSampleV1, ledger: TrustLedgerV1 | None = None) -> PreviewModelV1 | PreviewRefusalV1:
    """Модель базы из аффинных сертификатов её доменов; отказ — именем. Ничего не подбирается и других прогонов не нужно.

    `ledger` — журнал доверия сессии: домены в карантине (или снятые) построены, но придержаны; вернувшиеся двигаются в сжатой области.

    PREVIEW_MODEL_NATIVE_V1: модель строит порт (`_native_model`: строки доменов читаются в Rust, те же операции binary64 в том же порядке), эталон - `python_model`; заказан эталон
    (`CFTUV_MESH_ASSEMBLY_BACKEND=PYTHON`) либо порт отказал вход - ответ эталона, откат назван (`envelope_mesh_assembly.FALLBACKS`).
    """

    found = _native_model(base, ledger)
    return python_model(base, ledger) if found is None else found


def _native_model(base: PreviewSampleV1, ledger: TrustLedgerV1 | None):
    """Модель (либо отказ без модели) порта, `None` - откат (заказан эталон, колеса нет, порт отказал вход: названо в `FALLBACKS`)."""

    from .envelope_mesh_assembly import native_answer

    trust = ledger.entries if ledger is not None and ledger.key == base.key else None
    uvs = np.ascontiguousarray(base.uvs, dtype=np.float64)
    answer = native_answer(PREVIEW_MODEL_OPERATION, base.domains, int(base.vertex_count), uvs, float(base.alpha), float(base.offset), trust, _NATIVE_NAMES, _NATIVE_LAW)
    if answer is None:
        return None
    rows, entries = answer[0], answer[1]
    if "entries" not in base.cache:
        domain, vertex, bounds, total, order, starts, groups = (np.frombuffer(item, dtype=np.int64) for item in entries)
        base.cache["entries"] = _EntriesV1(domain=domain, vertex=vertex, bounds=bounds, total=total, order=order, starts=starts, groups=groups)
    if len(answer) == 2:
        return PreviewRefusalV1(REFUSED_NO_MODELLED_DOMAIN, ", ".join(f"{name}={value}" for name, value in sorted(_reasons(rows).items())))
    a1, e1, vlow, vhigh, dlow, dhigh, quarantined, vertex_quarantined, shadow_low, shadow_high, approximate, held_back, any_approximate = answer[2:]

    def floats(data, width: int = 0):
        values = np.frombuffer(data, dtype=np.float64)
        return values.reshape(-1, width) if width else values

    flags = lambda data: np.frombuffer(data, dtype=bool)  # noqa: E731
    return PreviewModelV1(
        base=base,
        a1=floats(a1, 3),
        e1=floats(e1, 2),
        vlow=floats(vlow),
        vhigh=floats(vhigh),
        loop_counts=np.asarray([item.loop_count for item in base.domains], dtype=np.int32),
        dlow=floats(dlow),
        dhigh=floats(dhigh),
        rows=rows,
        quarantined=flags(quarantined) if held_back else None,
        vertex_quarantined=flags(vertex_quarantined) if held_back else None,
        shadow_low=floats(shadow_low) if held_back else None,
        shadow_high=floats(shadow_high) if held_back else None,
        approximate=flags(approximate) if any_approximate else None,
    )


def python_model(base: PreviewSampleV1, ledger: TrustLedgerV1 | None = None) -> PreviewModelV1 | PreviewRefusalV1:
    """`build_model` путём питона: замороженный эталон порта PREVIEW_MODEL_NATIVE_V1 (его исходник и исходники функций, которые он зовёт, сверяет по отпечатку `tests/test_native_preview_model.py`)."""

    count_v, count_l, count_d = base.vertex_count, base.loop_count, len(base.domains)
    loop_counts = np.asarray([item.loop_count for item in base.domains], dtype=np.int32)
    trust_of = ledger.get if ledger is not None and ledger.key == base.key else (lambda _patch, _domain: None)
    reasons: list = []
    approximate = np.zeros(count_d, dtype=bool)
    normal_rate = np.zeros(count_d)
    for number, domain in enumerate(base.domains):
        reason = _domain_reason(domain)
        if not reason:
            blocked, near_developable, partner_rate = _partner_state(base, domain)
            reason = DOMAIN_WELD_PARTNER if blocked else ""
            approximate[number] = bool(domain.approximate) or near_developable
            normal_rate[number] = max(domain.approximate_rate if domain.approximate else 0.0, partner_rate)
        reasons.append(reason)
    live = [number for number, reason in enumerate(reasons) if not reason]
    slopes_of = {number: base.domains[number].slopes for number in live}
    conflicts = _weld_conflicts(base, live, slopes_of) if live else set()
    for number in conflicts:
        reasons[number] = DOMAIN_WELD_DISAGREES
    a1 = np.zeros((count_v, 3))
    dlow = np.full(count_d, _ALIVE_NEVER_LOW)
    dhigh = np.full(count_d, _ALIVE_NEVER_HIGH)
    quarantined = np.zeros(count_d, dtype=bool)
    shadow_low = np.full(count_d, _ALIVE_NEVER_LOW)
    shadow_high = np.full(count_d, _ALIVE_NEVER_HIGH)
    rows = []
    modelled = []
    alpha0 = base.alpha
    for number, domain in enumerate(base.domains):
        if reasons[number]:
            rows.append((domain.patch_id, domain.domain_id, reasons[number], 0, None))
            continue
        entry = trust_of(domain.patch_id, domain.domain_id)
        near = bool(approximate[number])
        reach = _trusted_reach(_display_reach(base.offset, float(normal_rate[number]), alpha0) if near else None, entry)
        outcome = DOMAIN_DISPLAY_APPROXIMATE if near else DOMAIN_MODELLED
        low = domain.low
        high = math.inf if domain.high is None else domain.high
        if entry is not None and entry.state in (TRUST_QUARANTINED, TRUST_ABANDONED):
            outcome = DOMAIN_QUARANTINED if entry.state == TRUST_QUARANTINED else DOMAIN_ABANDONED
            quarantined[number] = True
            shadow_low[number], shadow_high[number] = max(low, alpha0 * (1.0 - READMIT_NOMINAL_REACH_RATIO)), min(high, alpha0 * (1.0 + READMIT_NOMINAL_REACH_RATIO))
        if reach is not None:
            low, high = max(low, alpha0 * (1.0 - reach)), min(high, alpha0 * (1.0 + reach))
        if near:
            # Нормали обслуженного домена могли быть заморожены на ширине ПРЕЖНЕГО прогона (образец инкрементального такта хранит его строку как была): кадр не дальше досягаемости от неё (на ширине образца окно то же).
            for rate, frozen in _normal_sources(base, domain):
                if frozen != alpha0:
                    span = _display_reach(base.offset, rate, frozen)
                    low, high = max(low, frozen * (1.0 - span)), min(high, frozen * (1.0 + span))
        dlow[number], dhigh[number] = low, high
        rows.append((domain.patch_id, domain.domain_id, outcome, 1, reach))
        modelled.append(number)
    if not modelled:
        return PreviewRefusalV1(REFUSED_NO_MODELLED_DOMAIN, ", ".join(f"{name}={value}" for name, value in sorted(_reasons(rows).items())))
    entries = _entries_of(base)
    slope_entries = np.zeros((entries.vertex.shape[0], 3))
    uv_slopes = np.zeros((count_l, 2))
    is_modelled = np.zeros(count_d, dtype=bool)
    for number in modelled:
        domain = base.domains[number]
        is_modelled[number] = True
        slope_entries[entries.bounds[number] : entries.bounds[number + 1]] = domain.slopes
        uv_slopes[domain.loop_start : domain.loop_start + domain.loop_count] = domain.uv_slopes
    _scatter_last(a1, entries.vertex[is_modelled[entries.domain]], slope_entries[is_modelled[entries.domain]])
    e1 = np.where(np.repeat(is_modelled, loop_counts)[:, None], uv_slopes - base.uvs, 0.0)
    vlow, vhigh, vertex_quarantined, frozen = _vertex_windows(base, modelled, dlow, dhigh, quarantined)
    a1[frozen] = 0.0
    held_back = bool(quarantined.any())
    return PreviewModelV1(
        base=base,
        a1=a1,
        e1=e1,
        vlow=vlow,
        vhigh=vhigh,
        loop_counts=loop_counts,
        dlow=dlow,
        dhigh=dhigh,
        rows=tuple(rows),
        quarantined=quarantined if held_back else None,
        vertex_quarantined=vertex_quarantined if held_back else None,
        shadow_low=shadow_low if held_back else None,
        shadow_high=shadow_high if held_back else None,
        approximate=approximate if approximate[modelled].any() else None,
    )


def _vertex_windows(base: PreviewSampleV1, modelled, dlow, dhigh, quarantined):
    """`(vlow, vhigh, вершины в карантине, замороженные)`: окно вершины — пересечение окон её доменов, и все её домены должны быть смоделированы.

    Вершина, принадлежащая хотя бы одному несмоделированному домену, заморожена (никогда не жива); вершина карантинного домена помечена отдельно: окно
    у неё есть (по нему считается тень), а кадр её не двигает.
    """

    count_v = base.vertex_count
    entries = _entries_of(base)
    chosen = np.zeros(len(base.domains), dtype=bool)
    chosen[list(modelled)] = True
    valid = chosen[entries.domain]
    alive = np.bincount(entries.vertex[valid], minlength=count_v)
    vlow = np.full(count_v, -math.inf)
    vhigh = np.full(count_v, math.inf)
    if entries.starts.size:
        vlow[entries.groups] = np.maximum.reduceat(np.where(valid, dlow[entries.domain], -math.inf)[entries.order], entries.starts)
        vhigh[entries.groups] = np.minimum.reduceat(np.where(valid, dhigh[entries.domain], math.inf)[entries.order], entries.starts)
    vertex_quarantined = np.zeros(count_v, dtype=bool)
    vertex_quarantined[entries.vertex[valid & quarantined[entries.domain]]] = True
    frozen = alive != entries.total
    vlow[frozen], vhigh[frozen] = _ALIVE_NEVER_LOW, _ALIVE_NEVER_HIGH
    return vlow, vhigh, vertex_quarantined, frozen


def _reasons(rows) -> dict:
    found: dict = {}
    for row in rows:
        if row[2] not in SERVED_OUTCOMES:
            found[row[2]] = found.get(row[2], 0) + 1
    return found


# --------------------------------------------------------------------------
# Кадр
# --------------------------------------------------------------------------


def _live_domains(model: PreviewModelV1, alpha: float):
    live_domain = (model.dlow < alpha) & (alpha < model.dhigh)
    if model.quarantined is not None:
        live_domain &= ~model.quarantined
    return live_domain


def _live_masks(model: PreviewModelV1, alpha: float):
    live_vertex = (model.vlow < alpha) & (alpha < model.vhigh)
    live_domain = _live_domains(model, alpha)
    if model.quarantined is not None:
        live_vertex &= ~model.vertex_quarantined
    return live_vertex, live_domain, np.repeat(live_domain, model.loop_counts)


def moving_patches(model: PreviewModelV1, held) -> frozenset:
    """Номера патчей, которые кадр модели двигает целиком: патчи базы без единого придержанного домена (`held` — пары `(патч, исход)` кадра).

    Остальное — придержанные домены (последняя точная геометрия) и патчи, которых в базе нет (домен отказан до меша): их меш не двигает, и
    линии превью (`PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1`) остаются именно там.
    """

    return frozenset(row[0] for row in model.rows) - frozenset(patch for patch, _reason in held)


def served_mask(model: PreviewModelV1, alpha: float):
    """Булев массив по доменам образца модели: модель двигает домен на ширине `alpha` (то же условие, что у кадра: интервал ядра, досягаемость, не в карантине). Инкрементальный такт обслуживает именно их."""

    return _live_domains(model, float(alpha))


def held_name(model: PreviewModelV1, number: int, alpha: float) -> str:
    """Имя причины, по которой модель не двигает домен номер `number` на ширине `alpha` (причина построения, карантин либо конец интервала)."""

    return _held_reason(model, number, float(alpha))[1]


def moving_patches_at(model: PreviewModelV1 | None, alpha: float) -> frozenset:
    """То же без кадра и без записи в меш: что двигала бы модель на ширине `alpha`. Пусто — модели нет, ширина негодна либо ни один домен не жив."""

    alpha = float(alpha)
    if model is None or not (math.isfinite(alpha) and alpha > 0.0):
        return frozenset()
    live = _live_domains(model, alpha)
    if not live.any():
        return frozenset()
    return moving_patches(model, [(model.rows[number][0], None) for number in np.flatnonzero(~live)])


def shadow_prediction(model: PreviewModelV1, number: int, alpha: float):
    """`(позиции вершин домена, UV его петель)` по наклонам модели на ширине `alpha`, как двигался бы домен, будь он допущен.

    Предсказание «в тени» карантинного домена: в кадр оно не идёт, им судится возврат домена (`deviation`). Формулы те же, что у кадра.
    """

    base = model.base
    domain = base.domains[number]
    dt = alpha - base.alpha
    vertices = domain.vertices
    positions = base.positions[vertices] + model.a1[vertices] * dt
    sl = slice(domain.loop_start, domain.loop_start + domain.loop_count)
    return positions, base.uvs[sl] + model.e1[sl] * (dt / alpha)


def positions_and_uvs(model: PreviewModelV1, alpha: float):
    """`(позиции (N, 3), UV (L, 2), маска живых доменов)` float64 на ширине `alpha`; на ширине базы — сама база."""

    base = model.base
    live_vertex, live_domain, live_loop = _live_masks(model, alpha)
    dt = alpha - base.alpha
    if dt == 0.0:
        return base.positions, base.uvs, live_domain
    moved = np.where(live_vertex, dt, 0.0)
    positions = base.positions + model.a1 * moved[:, None]
    scale = np.where(live_loop, dt / alpha, 0.0)
    uvs = base.uvs + model.e1 * scale[:, None]
    return positions, uvs, live_domain


def evaluate(model: PreviewModelV1 | None, alpha: float) -> PreviewFrameV1:
    """Кадр превью на ширине `alpha`: плоские float32 для `foreach_set`, живые и придержанные домены, отказ именем."""

    import time

    started = time.perf_counter()
    if model is None:
        return PreviewFrameV1(float(alpha), None, None, 0, 0, (), REFUSED_NO_MODEL)
    base = model.base
    alpha = float(alpha)
    if not (math.isfinite(alpha) and alpha > 0.0):
        return PreviewFrameV1(alpha, _flat32(base.positions), _flat32(base.uvs), 0, len(model.rows), (), REFUSED_ALPHA)
    positions, uvs, live = positions_and_uvs(model, alpha)
    held = tuple(_held_reason(model, number, alpha) for number in np.flatnonzero(~live))
    live_count = int(live.sum())
    refusal = _empty_frame_refusal(held) if live_count == 0 else ""
    approximate_live = 0 if model.approximate is None else int((live & model.approximate).sum())
    return PreviewFrameV1(
        alpha,
        _flat32(positions),
        _flat32(uvs),
        live_count,
        len(held),
        held,
        refusal,
        time.perf_counter() - started,
        approximate_live,
    )


def frame_summary(model: PreviewModelV1, alpha: float) -> PreviewFrameV1:
    """То же, что `evaluate`, БЕЗ массивов (`positions`, `uvs` - `None`): живые и придержанные домены и отказ. GPU_AFFINE_DRAG_V1: позиции и UV на этой ширине считают узлы Blender
    из тех же чисел модели (`gpu_rig_arrays`), а кадру нужны только его исходы - за O(доменов), не O(вершин)."""

    import time

    started = time.perf_counter()
    alpha = float(alpha)
    if not (math.isfinite(alpha) and alpha > 0.0):
        return PreviewFrameV1(alpha, None, None, 0, len(model.rows), (), REFUSED_ALPHA)
    live = _live_domains(model, alpha)
    held = tuple(_held_reason(model, number, alpha) for number in np.flatnonzero(~live))
    live_count = int(live.sum())
    refusal = _empty_frame_refusal(held) if live_count == 0 else ""
    approximate_live = 0 if model.approximate is None else int((live & model.approximate).sum())
    return PreviewFrameV1(alpha, None, None, live_count, len(held), held, refusal, time.perf_counter() - started, approximate_live)


def gpu_rig_inputs(model: PreviewModelV1) -> dict:
    """Массивы модели, из которых узлы Blender (GPU_AFFINE_DRAG_V1) считают кадр: ровно те, что читает `positions_and_uvs`."""

    return {
        "a1": model.a1, "e1": model.e1, "vlow": model.vlow, "vhigh": model.vhigh, "dlow": model.dlow, "dhigh": model.dhigh,
        "loop_counts": model.loop_counts, "quarantined": model.quarantined, "vertex_quarantined": model.vertex_quarantined,
    }


# --------------------------------------------------------------------------
# Связный кадр (LIVE_DRAG_COHERENT_V1)
# --------------------------------------------------------------------------
# СВЯЗНЫЙ КАДР. Обычный кадр двигает домен только внутри его окна (интервал ядра, досягаемость приближённого, не карантин), а остальные стоят на последней точной геометрии, пока
# точный такт их не заменит: часть меша идёт за рукой, часть стоит и потом прыгает. Связный кадр - решение владельца 2026-10-30 (ослабленный контракт, как у линий превью): пока рука
# движется, за ней идёт КАЖДЫЙ домен. Домен с наклонами сертификата идёт ими и за окном (экстраполяция, `COHERENT_EXTRAPOLATED` с причиной окна), домен без наклонов - конечной
# разностью двух последних точных образцов той же структуры (`COHERENT_FINITE_DIFFERENCE`), а без неё стоит под именем своей причины (`COHERENT_STANDING`). Кадр ПРИБЛИЖЁН и может быть
# виден неверным у столкновений (как линии); он только на экране: точный путь (такт на остановке руки, COMMIT) его не читает. Формулы - те же, что у обычного кадра, без окон.


@dataclass(frozen=True, slots=True, eq=False)
class CoherentSlopesV1:
    """Наклоны связного кадра по вершинам и петлям базы модели: у каждого домена, у которого они есть (сертификат либо конечная разность), и вид каждого домена."""

    model: PreviewModelV1
    a1: object
    e1: object
    #: По доменам базы: 0 - наклоны сертификата, 1 - конечная разность, 2 - стоит.
    kind: object
    #: `((патч, причина), ...)` стоящих доменов.
    standing: tuple
    #: LIVE_DRAG_COHERENT_VERTEX_CLAMPED: предельная ширина каждой вершины и каждой петли базы (не ниже ширины базы; `inf` - предела нет); `None` - ни у одного домена нет поля.
    vertex_cap: object = None
    loop_cap: object = None
    #: Нижние пределы (сужение): не выше ширины базы; `-inf` - предела нет; `None` - ни у одного домена нет поля.
    vertex_floor: object = None
    loop_floor: object = None

    @property
    def estimated(self) -> int:
        return int((self.kind == 1).sum())


def finite_difference(prior: dict | None, sample: PreviewSampleV1) -> tuple:
    """`(наклоны конечной разности, новый запас)` для доменов `sample` без наклонов сертификата. Запас `{(патч, домен): (ширина, структура, позиции, произведения uv*ширина)}` хранит такие домены
    прежних образцов; наклон есть у домена той же структуры и тех же размеров на другой ширине: `(P - P') / (a - a')` и `(uv*a - uv'*a') / (a - a')` (это наклон произведения, как у сертификата)."""

    prior = prior or {}
    found, kept = {}, {}
    for domain in sample.domains:
        if domain.slopes is not None:
            continue
        key = (domain.patch_id, domain.domain_id)
        positions = np.array(sample.positions[domain.vertices], dtype=np.float64)
        products = np.array(sample.uvs[domain.loop_start : domain.loop_start + domain.loop_count], dtype=np.float64) * sample.alpha
        kept[key] = (sample.alpha, domain.structure, positions, products)
        before = prior.get(key)
        if before is None or before[1] != domain.structure or before[2].shape != positions.shape or before[3].shape != products.shape or before[0] == sample.alpha:
            continue
        step = sample.alpha - before[0]
        found[key] = ((positions - before[2]) / step, (products - before[3]) / step)
    return found, kept


def coherent_slopes(model: PreviewModelV1, finite: dict | None = None) -> CoherentSlopesV1:
    """Наклоны связного кадра: сертификат у каждого домена, у которого есть числа (и тех, что модель не двигает: окно, карантин, сварка), конечная разность (`finite_difference`) у остальных.
    На общей вершине наклон сертификата побеждает конечную разность."""

    base = model.base
    entries = _entries_of(base)
    count = len(base.domains)
    kind = np.full(count, 2, dtype=np.int8)
    slope_entries = np.zeros((entries.vertex.shape[0], 3))
    e1 = np.zeros((base.loop_count, 2))
    standing = []
    finite = finite or {}
    for number, domain in enumerate(base.domains):
        estimate = finite.get((domain.patch_id, domain.domain_id))
        if domain.slopes is not None:
            slopes, products, kind[number] = domain.slopes, domain.uv_slopes, 0
        elif estimate is not None and estimate[0].shape == (domain.vertices.shape[0], 3) and estimate[1].shape == (domain.loop_count, 2):
            (slopes, products), kind[number] = estimate, 1
        else:
            standing.append((domain.patch_id, _domain_reason(domain) or COHERENT_STANDING))
            continue
        slope_entries[entries.bounds[number] : entries.bounds[number + 1]] = slopes
        loops = slice(domain.loop_start, domain.loop_start + domain.loop_count)
        e1[loops] = products - base.uvs[loops]
    a1 = np.zeros((base.vertex_count, 3))
    owner = kind[entries.domain]
    order = np.concatenate([np.flatnonzero(owner == 1), np.flatnonzero(owner == 0)])  # конечная разность первой: сертификат пишется последним и побеждает
    _scatter_last(a1, entries.vertex[order], slope_entries[order])
    vertex_cap, loop_cap = _coherent_caps(base, entries, "limits", math.inf, np.minimum)
    vertex_floor, loop_floor = _coherent_caps(base, entries, "floors", -math.inf, np.maximum)
    return CoherentSlopesV1(model, a1, e1, kind, tuple(standing), vertex_cap, loop_cap, vertex_floor, loop_floor)


def _coherent_caps(base: PreviewSampleV1, entries, field_name: str, open_value: float, tighter) -> tuple:
    """`(предел вершин, предел петель)` базы (LIVE_DRAG_COHERENT_VERTEX_CLAMPED) из поля доменов `field_name` (`limits` - верхний, `floors` - нижний): у сваренной вершины - самый тесный из
    пределов её доменов (`tighter`: `np.minimum` у верхнего, `np.maximum` у нижнего), у петли - предел её вершины; база всегда внутри (верхний не ниже, нижний не выше ширины базы)."""

    if not any(getattr(domain, field_name) is not None for domain in base.domains):
        return None, None
    per_entry = np.concatenate([getattr(domain, field_name) if getattr(domain, field_name) is not None else np.full(domain.vertices.shape[0], open_value) for domain in base.domains])
    vertex_cap = np.full(base.vertex_count, open_value)
    tighter.at(vertex_cap, entries.vertex, per_entry)
    (np.maximum if open_value > 0 else np.minimum)(vertex_cap, base.alpha, out=vertex_cap)
    loop_vertex = np.asarray(base.image.face_vertices, dtype=np.int64) if base.image is not None else None
    if loop_vertex is None or loop_vertex.shape[0] != base.loop_count:
        return vertex_cap, np.full(base.loop_count, open_value)
    return vertex_cap, vertex_cap[loop_vertex]


def _coherent_outcomes(model: PreviewModelV1, coherent: CoherentSlopesV1, alpha: float) -> tuple:
    """`(живые, придержанные, сколько за окном, причины окна)` связного кадра на ширине `alpha`."""

    regular = _live_domains(model, alpha)
    outside = np.flatnonzero((coherent.kind == 0) & ~regular)
    reasons: dict = {}
    for number in outside:
        name = _held_reason(model, int(number), alpha)[1]
        reasons[name] = reasons.get(name, 0) + 1
    live = int((coherent.kind != 2).sum())
    return live, coherent.standing, int(outside.size), tuple(sorted(reasons.items()))


def coherent_frame(model: PreviewModelV1, coherent: CoherentSlopesV1, alpha: float) -> PreviewFrameV1:
    """Связный кадр на ширине `alpha` (LIVE_DRAG_COHERENT_V1): `P0 + a1 * dt` и `uv0 + e1 * dt / alpha` у ВСЕХ вершин и петель базы, без окон; на ширине базы - сама база. Исходы названы."""

    import time

    started = time.perf_counter()
    base = model.base
    alpha = float(alpha)
    if not (math.isfinite(alpha) and alpha > 0.0):
        return PreviewFrameV1(alpha, _flat32(base.positions), _flat32(base.uvs), 0, len(model.rows), (), REFUSED_ALPHA, coherent=True)
    dt = alpha - base.alpha
    vertices, loops = _beyond(coherent.vertex_cap, coherent.vertex_floor, alpha), _beyond(coherent.loop_cap, coherent.loop_floor, alpha)
    clamped = int(vertices.shape[0])
    if dt == 0.0:
        positions, uvs = base.positions, base.uvs
    else:
        positions, uvs = base.positions + coherent.a1 * dt, base.uvs + coherent.e1 * (dt / alpha)
        if clamped:
            # Вершина на своём пределе стоит: её сдвиг - до предела (`clip(alpha, нижний, верхний) - alpha0`), UV - произведение `uv * alpha` на пределе, делённое на ширину кадра.
            # Переписываются только вершины и петли за пределом (кадр остальных - тот же, что без пределов, побитово; цена - по числу остановленных).
            moved = _clipped(alpha, coherent.vertex_cap, coherent.vertex_floor, vertices) - base.alpha
            positions[vertices] = base.positions[vertices] + coherent.a1[vertices] * moved[:, None]
            if loops.shape[0]:
                moved_loops = _clipped(alpha, coherent.loop_cap, coherent.loop_floor, loops) - base.alpha
                uv0 = base.uvs[loops]
                uvs[loops] = uv0 + coherent.e1[loops] * (moved_loops / alpha)[:, None] + uv0 * ((moved_loops - dt) / alpha)[:, None]
    live, standing, outside, reasons = _coherent_outcomes(model, coherent, alpha)
    refusal = REFUSED_NO_MODELLED_DOMAIN if live == 0 else ""
    return PreviewFrameV1(alpha, _flat32(positions), _flat32(uvs), live, len(standing), standing, refusal, time.perf_counter() - started, 0, outside, coherent.estimated, reasons, True, clamped)


def _beyond(cap, floor, alpha: float):
    """Номера вершин (петель), чей предел ширина `alpha` перешла: выше верхнего либо ниже нижнего (`None` - предела нет)."""

    if cap is None and floor is None:
        return np.zeros(0, dtype=np.int64)
    if floor is None:
        return np.flatnonzero(cap < alpha)
    if cap is None:
        return np.flatnonzero(floor > alpha)
    return np.flatnonzero((cap < alpha) | (floor > alpha))


def _clipped(alpha: float, cap, floor, indices):
    """Ширина, до которой идёт каждая вершина (петля) `indices`: `alpha` между её нижним и верхним пределом (`None` - предела нет)."""

    width = np.full(indices.shape[0], alpha)
    if cap is not None:
        np.minimum(width, cap[indices], out=width)
    if floor is not None:
        np.maximum(width, floor[indices], out=width)
    return width


def _clamped(coherent: CoherentSlopesV1, alpha: float) -> int:
    """Сколько вершин связного кадра на ширине `alpha` стоят на своём пределе (LIVE_DRAG_COHERENT_VERTEX_CLAMPED): за верхним при росте, за нижним при сужении."""

    return int(_beyond(coherent.vertex_cap, coherent.vertex_floor, alpha).shape[0])


def coherent_summary(model: PreviewModelV1, coherent: CoherentSlopesV1, alpha: float) -> PreviewFrameV1:
    """То же без массивов (GPU_AFFINE_DRAG_V1: позиции и UV считают узлы из `coherent_rig_inputs`)."""

    alpha = float(alpha)
    if not (math.isfinite(alpha) and alpha > 0.0):
        return PreviewFrameV1(alpha, None, None, 0, len(model.rows), (), REFUSED_ALPHA, coherent=True)
    live, standing, outside, reasons = _coherent_outcomes(model, coherent, alpha)
    refusal = REFUSED_NO_MODELLED_DOMAIN if live == 0 else ""
    return PreviewFrameV1(alpha, None, None, live, len(standing), standing, refusal, 0.0, 0, outside, coherent.estimated, reasons, True, _clamped(coherent, alpha))


def coherent_rig_inputs(model: PreviewModelV1, coherent: CoherentSlopesV1) -> dict:
    """Массивы узлов (GPU_AFFINE_DRAG_V1) для связного кадра: его наклоны и окна, открытые всем (`-inf < ширина < inf`), без карантина - узлы считают то же, что `coherent_frame`."""

    domains, vertices = len(model.rows), model.base.vertex_count
    return {
        "a1": coherent.a1, "e1": coherent.e1, "vlow": np.full(vertices, -math.inf), "vhigh": np.full(vertices, math.inf), "dlow": np.full(domains, -math.inf),
        "dhigh": np.full(domains, math.inf), "loop_counts": model.loop_counts, "quarantined": None, "vertex_quarantined": None,
        "vcap": coherent.vertex_cap, "lcap": coherent.loop_cap, "vfloor": coherent.vertex_floor, "lfloor": coherent.loop_floor,
    }


def _empty_frame_refusal(held: tuple) -> str:
    """Имя отказа кадра без живых доменов: все придержаны карантином — `PREVIEW_ALL_DOMAINS_QUARANTINED`, иначе ширина за областью."""

    if held and all(reason in (DOMAIN_QUARANTINED, DOMAIN_ABANDONED) for _patch, reason in held):
        return REFUSED_ALL_QUARANTINED
    return REFUSED_OUTSIDE_EVERY_INTERVAL


def _held_reason(model: PreviewModelV1, number: int, alpha: float) -> tuple:
    """`(патч, исход)` придержанного домена: причина из построения, карантин либо ширина за интервалом ядра (концы интервала — события)."""

    row = model.rows[number]
    if row[2] not in SERVED_OUTCOMES:
        return row[0], row[2]
    if row[2] == DOMAIN_DISPLAY_APPROXIMATE:
        # Кто держит: интервал ядра (концы - события) либо досягаемость приближённого кадра; интервал называется первым, он не зависит от нашей оценки.
        domain = model.base.domains[number]
        if domain.low < alpha and (domain.high is None or alpha < domain.high):
            return row[0], DOMAIN_HELD_DISPLAY_REACH
    return row[0], DOMAIN_HELD_OUTSIDE


def base_frame(sample: PreviewSampleV1) -> PreviewFrameV1:
    """Кадр самой базы: геометрия, как её записал точный путь (возврат при отмене); все домены живы, придержанных нет."""

    return PreviewFrameV1(sample.alpha, _flat32(sample.positions), _flat32(sample.uvs), len(sample.domains), 0, ())


def _flat32(values):
    return np.ascontiguousarray(values, dtype=np.float32).reshape(-1)


# --------------------------------------------------------------------------
# Самопроверка
# --------------------------------------------------------------------------


PREVIEW_DEVIATION_OPERATION = "preview_deviation_errors"


def _judged_errors(model: PreviewModelV1, sample: PreviewSampleV1, positions, uvs, live, twins: dict) -> dict:
    """`{номер домена: (ошибка позиции, ошибка UV)}` живых судимых доменов одним вызовом порта (PREVIEW_DEVIATION_NATIVE_V1); пусто - порт не отвечает (заказан эталон, колеса нет, вход отказан и
    назван в `FALLBACKS`), и `deviation` считает эталон - питоновские `errors` - сам. Судятся те же домены, что и в цикле `deviation`: живые, чей двойник того же токена и размеров."""

    from .envelope_mesh_assembly import native_answer

    numbers, mine, theirs = [], [], []
    for number, domain in enumerate(model.base.domains):
        if not live[number]:
            continue
        twin = twins.get((domain.patch_id, domain.domain_id))
        if twin is None or twin.token != domain.token or twin.vertices.shape != domain.vertices.shape or twin.loop_count != domain.loop_count:
            continue
        numbers.append(number)
        mine.append(domain)
        theirs.append(twin)
    if not numbers:
        return {}
    floats = lambda array: np.ascontiguousarray(array, dtype=np.float64)  # noqa: E731
    answer = native_answer(
        PREVIEW_DEVIATION_OPERATION, floats(positions), floats(uvs), floats(sample.positions), floats(sample.uvs), mine, theirs
    )
    if answer is None:
        return {}
    position_errors = np.frombuffer(answer[0], dtype=np.float64).tolist()
    uv_errors = np.frombuffer(answer[1], dtype=np.float64).tolist()
    return dict(zip(numbers, zip(position_errors, uv_errors)))


def deviation(model: PreviewModelV1 | None, sample: PreviewSampleV1) -> DeviationV1:
    """Что модель предсказала бы на ширине точного прогона `sample` и насколько это отличается от него, домен за доменом.

    Судятся домены, живые на этой ширине, чей токен и размеры те же. Предел — `DEVIATION_LIMIT_RATIO * alpha`; домены выше предела
    названы в `refuted` (номера в `rows`), и `advance_ledger` вводит их в карантин. Карантинные домены, чья область покрывает ширину,
    судятся «в тени» (`shadow_clean`, `shadow_refuted`): так домен возвращается либо снимается. Прогон другого ключа не судится
    (`PREVIEW_KEY_MISMATCH`), прогон на опорной ширине модели — тоже (`PREVIEW_CHECK_SAMPLE_NOT_INDEPENDENT`). Это ВЫБОРКА в одной
    точке, а не граница ошибки.
    """

    if model is None:
        return DeviationV1(sample.alpha, 0.0, 0.0, 0, 0, -1, (), REFUSED_NO_MODEL)
    if sample.key != model.key:
        return DeviationV1(sample.alpha, 0.0, 0.0, 0, 0, -1, (), REFUSED_KEY)
    alpha = sample.alpha
    if alpha == model.base.alpha:
        return DeviationV1(alpha, 0.0, 0.0, 0, 0, -1, (), REFUSED_NOT_INDEPENDENT)
    distance = abs(alpha - model.base.alpha) / model.base.alpha
    positions, uvs, live = positions_and_uvs(model, alpha)
    twins = {(item.patch_id, item.domain_id): item for item in sample.domains}
    base_limit = DEVIATION_LIMIT_RATIO * alpha
    worst_position = worst_uv = worst_ratio = 0.0
    worst_patch = -1
    checked = skipped = 0
    refuted, shadow_clean, shadow_refuted = [], [], []

    def errors(domain, twin, source_positions, source_uvs):
        position_error = float(np.max(np.abs(source_positions - sample.positions[twin.vertices]), initial=0.0))
        uv_error = float(
            np.max(
                np.abs(source_uvs - sample.uvs[twin.loop_start : twin.loop_start + twin.loop_count]),
                initial=0.0,
            )
        )
        return position_error, uv_error

    judged = _judged_errors(model, sample, positions, uvs, live, twins)
    for number, domain in enumerate(model.base.domains):
        in_shadow = (
            not live[number]
            and model.shadow_low is not None
            and model.rows[number][2] == DOMAIN_QUARANTINED
            and model.shadow_low[number] < alpha < model.shadow_high[number]
        )
        if not live[number] and not in_shadow:
            continue
        twin = twins.get((domain.patch_id, domain.domain_id))
        if twin is None or twin.token != domain.token or twin.vertices.shape != domain.vertices.shape or twin.loop_count != domain.loop_count:
            skipped += 1
            continue
        # Приближённый домен судится по своему, более строгому пределу (метры): его кадр - не округление, а замороженное смещение.
        limit = base_limit if model.approximate is None or not model.approximate[number] else min(base_limit, DISPLAY_APPROXIMATE_ERROR_LIMIT)
        if in_shadow:
            position_error, uv_error = errors(domain, twin, *shadow_prediction(model, number, alpha))
            if position_error > limit or uv_error > DEVIATION_LIMIT_RATIO:
                shadow_refuted.append(number)
            elif (
                position_error <= READMIT_ERROR_FRACTION * limit
                and uv_error <= READMIT_ERROR_FRACTION * DEVIATION_LIMIT_RATIO
                and distance >= READMIT_MIN_DISTANCE_FRACTION * model.rows[number][4]
            ):
                shadow_clean.append(number)
            continue
        checked += 1
        position_error, uv_error = judged[number] if number in judged else errors(
            domain,
            twin,
            positions[domain.vertices],
            uvs[domain.loop_start : domain.loop_start + domain.loop_count],
        )
        if position_error > worst_position:
            worst_position, worst_patch = position_error, domain.patch_id
        worst_uv = max(worst_uv, uv_error)
        worst_ratio = max(worst_ratio, position_error / limit, uv_error / DEVIATION_LIMIT_RATIO)
        if position_error > limit or uv_error > DEVIATION_LIMIT_RATIO:
            refuted.append(number)
    return DeviationV1(
        alpha, worst_position, worst_uv, checked, skipped, worst_patch, tuple(refuted), "",
        tuple(shadow_clean), tuple(shadow_refuted), distance, worst_ratio,
    )


__all__ = (
    "ABANDON_AFTER_REFUTATIONS",
    "COHERENT_EXTRAPOLATED",
    "COHERENT_FINITE_DIFFERENCE",
    "COHERENT_NO_VERTEX_LIMITS",
    "COHERENT_STANDING",
    "COHERENT_VERTEX_CLAMPED",
    "KERNEL_FLOOR_FIELD",
    "KERNEL_LIMIT_FIELD",
    "kernel_vertex_limits",
    "CoherentSlopesV1",
    "DEVELOPABLE_MARKER",
    "DEVIATION_LIMIT_RATIO",
    "DISPLAY_APPROXIMATE_ERROR_LIMIT",
    "DISPLAY_APPROXIMATE_ERROR_SAFETY",
    "DISPLAY_APPROXIMATE_REACH_RATIO",
    "DOMAIN_ABANDONED",
    "DOMAIN_ALPHA_MISMATCH",
    "DOMAIN_DISPLAY_APPROXIMATE",
    "DOMAIN_HELD_DISPLAY_REACH",
    "DOMAIN_HELD_OUTSIDE",
    "DOMAIN_MODELLED",
    "DOMAIN_NOT_MATERIALIZED",
    "DOMAIN_NO_CERTIFICATE",
    "DOMAIN_NO_INTERVAL",
    "DOMAIN_QUARANTINED",
    "DOMAIN_READMITTED",
    "DOMAIN_SHAPE_MISMATCH",
    "DOMAIN_WELD_DISAGREES",
    "DOMAIN_WELD_PARTNER",
    "DeviationV1",
    "DomainSampleV1",
    "DomainTrustV1",
    "INTERVAL_CERTIFIED",
    "LIVE_DRAG_COHERENT_V1",
    "PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1",
    "PreviewFrameV1",
    "PreviewModelV1",
    "PreviewRefusalV1",
    "PreviewSampleV1",
    "READMIT_CLEAN_CHECKS",
    "READMIT_ERROR_FRACTION",
    "READMIT_MIN_DISTANCE_FRACTION",
    "READMIT_NOMINAL_REACH_RATIO",
    "REFUSED_ALL_QUARANTINED",
    "REFUSED_ALPHA",
    "REFUSED_KEY",
    "REFUSED_NOT_INDEPENDENT",
    "REFUSED_NO_MODEL",
    "REFUSED_NO_MODELLED_DOMAIN",
    "REFUSED_OUTSIDE_EVERY_INTERVAL",
    "SERVED_OUTCOMES",
    "TRUST_ABANDONED",
    "TRUST_CAP_FRACTION",
    "TRUST_QUARANTINED",
    "TRUST_REDUCED",
    "TRUST_SCALE_PER_REFUTATION",
    "TrustLedgerV1",
    "WELD_SLOPE_TOLERANCE",
    "advance_ledger",
    "base_frame",
    "build_model",
    "coherent_frame",
    "coherent_rig_inputs",
    "coherent_slopes",
    "coherent_summary",
    "deviation",
    "domain_sample_of",
    "empty_ledger",
    "evaluate",
    "finite_difference",
    "frame_summary",
    "gpu_rig_inputs",
    "held_name",
    "moving_patches",
    "moving_patches_at",
    "positions_and_uvs",
    "sample_of",
    "served_mask",
    "shadow_prediction",
)
