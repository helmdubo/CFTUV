"""Хранилище по СОДЕРЖИМОМУ домена: подготовки и результаты переживают смену ревизии источника.

Кэши сессии (`envelope_debug_session`) держат всё под ревизией источника и сбрасываются с её
сменой: любая правка меша делала холодными ВСЕ домены. Здесь подготовка и результаты лежат под
ключом содержимого (`envelope_content_key.domain_content_key`), поэтому правка пересчитывает
только домены, чьё содержимое изменилось, а остальные берутся отсюда.

ЗАПИСЬ ХРАНИТ ВСЁ В ТОЙ ЖЕ ИДЕНТИЧНОСТИ, В КОТОРОЙ ПОСЧИТАНО. Подготовка непрозрачна: её нельзя
переименовать, не зная, что в ней зависит от идентичностей, поэтому она остаётся такой, какой её
посчитали при ревизии `labeling.revision`, и каждый результат, посчитанный на ней, получается с теми
же идентичностями; результат несёт запись своих идентичностей (`labels`) сам. Переименование делает
только `relabel_result`, и только на выходе (воркер пула, где оно параллельно, либо родитель):
идентичности хоста (ревизия, id запроса и номер патча буквально, токены по записи вывода) переписываются
на ревизию, запрос и патч прогона, а всё, что зависит от них, пересчитывается тем, чем считало ядро
(`geometry_batch_semantic_digest`, `canonical_json_bytes`, `offset_normals_digest`): батч после переноса
самосогласован (его читает `GeometryBatchCodecV1.loads` и проверяет собственный дайджест).

ЧТО ПЕРЕНОС НЕ ОБЕЩАЕТ. Ядро нумерует грани, регионы, огибающие и узлы (`node:N`) по ОТСОРТИРОВАННЫМ
именам, а имена выводятся хэшем от идентичностей хоста, то есть от ревизии: два холодных прогона ОДНОГО
содержимого при двух ревизиях различаются порядком граней, номерами `claim:N`/`region:N`/`node:N`,
хэшами `claim:envelope-instance:*`, числом операций точной арифметики и дайджестами, и это измерено, а
не предположено (`building`, 122 домена). Перенесённый результат — это ответ при первой ревизии с
переписанными идентичностями хоста, а не побитовая копия холодного прогона при новой, которой нет и между
двумя холодными: геометрия, UV, швы, нормали и числа те же, порядок граней и номера владельцев — метки
первого вычисления. Тесты держат именно это равенство (`tests/content_equivalence.py`), а не более сильное.

ПРОЦЕССНО-ЛОКАЛЬНО. Хранилище живёт и умирает с процессом: оно держит живые объекты подготовок и результатов и
НИКОГДА не пишется на диск. `ContentStoreV1.__reduce_ex__` отказывает в любой сериализации (pickle, copy), а тест
архитектуры запрещает коду хоста класть хранилище в файл: запись, пережившая смену кода, была бы устаревшим
результатом; ключ несёт отпечаток кода, но замком служит именно отсутствие диска.

ПАМЯТЬ — это не только хранилище. Предел записей (`entry_limit`: пол `CONTENT_STORE_ENTRY_LIMIT`, сверх него полторы наибольших сцены сессии;
около 0.1 МБ на запись с ручкой подготовки) держит саму запись; сверху живут перенесённые копии результатов текущей ревизии в кэше ревизии
(`production_result_limit`: по сцене, сбрасываются при смене ревизии) и пиклы тех подготовок, которые хранилище держит (порядка 6 МБ на
122 домена). Худший случай — от двух до трёх хранилищ, а не одно; цифры измерены и записаны в DECISIONS.

СЕРТИФИКАТ И LEAN-ПУТЬ. Перенос не теряет сертификат перетаскивания (`relabeled_certificate`: те же наклоны в порядке новых ключей вершин), и
домен на подготовке отсюда идёт lean-путём тика (`lean_carried`: перенос до вида), поэтому после правки он обслуживается сертификатом и
считается lean, как домен подготовки этой ревизии.

Модуль не знает ни Blender, ни ядра на уровне импорта: ядро берётся лениво, как у продуктового пути.
"""

from __future__ import annotations

import io
import pickle
import threading
from collections import OrderedDict
from dataclasses import dataclass, field, replace
from enum import Enum

from .envelope_lazy_preparation import canonical
from .envelope_production_result import LeanResultError
from .envelope_host_labels import (
    DomainLabelingV1,
    LabelMapV1,
    RelabelIncomplete,
    relabeled,
)

#: Сколько доменов по содержимому держит хранилище (вытесняется давнее по обращению) - ПОЛ: сверх него предел идёт за сценой (`size_for`,
#: CONTENT_STORE_BY_SCENE_V1). Запись с ручкой подготовки (`LazyPreparationV1`) на `cover.008`: пикл 63 КБ в среднем (до 0.7 МБ) и 15-70 КБ
#: результатов. Домен отсюда идёт lean-путём тика (CONTENT_LEAN_RELABEL_V1), поэтому хранилище на всю сцену не замедляет шаг ширины после правки.
CONTENT_STORE_ENTRY_LIMIT = 256
#: Сколько результатов (по ключу содержимого и слоту alpha/законов) держит хранилище - пол, сверх него тоже за сценой.
CONTENT_STORE_RESULT_LIMIT = 512
#: Названная причина, по которой сертификат перенесённого результата без чисел (`relabeled_certificate`): число вершин сертификата не равно батчу либо ключ повторён.
CERTIFICATE_RELABEL_REFUSED = "CONTENT_RELABEL_CERTIFICATE_REFUSED"
#: Счётчик домена, перенесённого на lean-тике полным обходом результата (`relabel_result`), а не проекцией батча (`_lean_moved`): ответ тот же, путь медленнее.
LEAN_RELABEL_FULL_WALK = "CONTENT_LEAN_RELABEL_FULL_WALK"
#: Сколько карт переноса (`relabeled`: запись, ревизия, id запроса, патч) помнит процесс: карта и её память строк служат каждому шагу ширины домена.
RELABEL_MAP_LIMIT = 256
_MISSING = object()
_MAPS: dict = {}
_MAPS_LOCK = threading.Lock()


class ContentRelabelFailed(ValueError):
    """Результат нельзя перенести на ревизию точно: домен считается заново, и отказ назван."""


@dataclass(frozen=True, slots=True)
class RelabelV1:
    """Куда перенести результат: ревизия, id запроса прогона и номер патча домена в нём.

    `base` — запись идентичностей подготовки: её получает результат, только что посчитанный на
    подготовке из хранилища (у него записи ещё нет); результату, который её уже несёт, она не нужна.
    """

    revision_to: str
    request_to: str
    patch_to: int
    base: DomainLabelingV1 | None = None


@dataclass(slots=True)
class ContentEntryV1:
    """Подготовка домена, идентичности, при которых она посчитана, и результаты на ней."""

    prepared: object
    labeling: DomainLabelingV1
    results: dict = field(default_factory=dict)


class ContentStoreV1:
    """Записи по ключу содержимого; вытеснение — по давности обращения.

    `on_forget(prepared)` вызывается, когда запись уходит (чистится пикл подготовки для воркеров).
    """

    def __init__(self, on_forget=None) -> None:
        self._entries: OrderedDict[str, ContentEntryV1] = OrderedDict()
        self._recent: OrderedDict[tuple, None] = OrderedDict()
        self._by_preparation: dict[int, str] = {}
        self._result_ids: dict[int, int] = {}
        self._on_forget = on_forget
        self._scene = 0

    def __reduce_ex__(self, protocol):
        raise TypeError("ContentStoreV1 is process-local and is never serialised")

    def __len__(self) -> int:
        return len(self._entries)

    def size_for(self, domains: int) -> None:
        """Прогон считает `domains` доменов: пределы записей и результатов не меньше полутора наибольших прогонов сессии (CONTENT_STORE_BY_SCENE_V1).

        Наибольший, а не последний: хранилище переживает смену ревизии и объекта, и меньший прогон не вытесняет домены большего.
        """

        self._scene = max(self._scene, int(domains))

    @property
    def entry_limit(self) -> int:
        return max(CONTENT_STORE_ENTRY_LIMIT, -(-3 * self._scene // 2))

    @property
    def result_limit(self) -> int:
        return max(CONTENT_STORE_RESULT_LIMIT, -(-3 * self._scene // 2))

    @property
    def result_count(self) -> int:
        return len(self._recent)

    def holds(self, item) -> bool:
        """Хранилище держит именно этот объект: подготовку либо результат (по ним живут их пиклы)."""

        item = canonical(item)
        key = self._by_preparation.get(id(item))
        entry = None if key is None else self._entries.get(key)
        if entry is not None and entry.prepared is item:
            return True
        return self._result_ids.get(id(item), 0) > 0

    def find(self, key: str) -> ContentEntryV1 | None:
        entry = self._entries.get(key)
        if entry is not None:
            self._entries.move_to_end(key)
        return entry

    def key_of(self, prepared) -> tuple[str, ContentEntryV1] | None:
        """`(ключ, запись)` подготовки, если хранилище держит именно этот объект."""

        prepared = canonical(prepared)
        key = self._by_preparation.get(id(prepared))
        entry = None if key is None else self._entries.get(key)
        if entry is None or entry.prepared is not prepared:
            return None
        return key, entry

    def replace_preparation(self, old, new) -> None:
        """Запись, что держала `old` (ручку подготовки), держит `new` (её развёрнутый объект): тождество в таблице то же, что у записи."""

        key = self._by_preparation.get(id(old))
        entry = None if key is None else self._entries.get(key)
        if entry is not None and entry.prepared is old:
            del self._by_preparation[id(old)]
            entry.prepared = new
            self._by_preparation[id(new)] = key

    def register_preparation(self, key: str, prepared, labeling: DomainLabelingV1) -> ContentEntryV1:
        """Запись под `key`; готовая запись с тем же ключом остаётся (подготовка та же по построению)."""

        known = self._entries.get(key)
        if known is not None:
            self._entries.move_to_end(key)
            return known
        prepared = canonical(prepared)
        entry = ContentEntryV1(prepared, labeling)
        self._entries[key] = entry
        self._by_preparation[id(prepared)] = key
        limit = self.entry_limit
        while len(self._entries) > limit:
            self._drop(next(iter(self._entries)))
        return entry

    def register_result(self, key: str, slot: tuple, result) -> None:
        """Результат домена в хранилище; без записи идентичностей (`result.labels`) не принимается.

        Результат несёт запись сам, поэтому слот держит ПЕРВЫЙ принятый ответ в любой ревизии (перенос
        на ревизию прогона идёт от записи, что лежит в результате, и перенесённые копии слот не
        занимают: возврат к ревизии, при которой слот посчитан, остаётся попаданием без переноса).
        """

        if getattr(result, "lean", False):
            raise LeanResultError("a lean result (WIDTH_REFRESH_LEAN_V1) is not stored by content: it has no batch to relabel onto another revision")
        entry = self._entries.get(key)
        if entry is None or getattr(result, "labels", None) is None or slot in entry.results:
            return
        entry.results[slot] = result
        self._result_ids[id(result)] = self._result_ids.get(id(result), 0) + 1
        pair = (key, slot)
        self._recent[pair] = None
        self._recent.move_to_end(pair)
        limit = self.result_limit
        while len(self._recent) > limit:
            old_key, old_slot = next(iter(self._recent))
            del self._recent[(old_key, old_slot)]
            old = self._entries.get(old_key)
            if old is not None:
                self._release_result(old.results.pop(old_slot, None))

    def _release_result(self, result) -> None:
        if result is None:
            return
        left = self._result_ids.get(id(result), 0) - 1
        if left > 0:
            self._result_ids[id(result)] = left
        else:
            self._result_ids.pop(id(result), None)
            if self._on_forget is not None:
                self._on_forget(result)

    def result(self, key: str, slot: tuple):
        entry = self._entries.get(key)
        found = None if entry is None else entry.results.get(slot)
        if found is not None:
            self._recent.move_to_end((key, slot))
        return found

    def forget(self, key: str) -> None:
        if key in self._entries:
            self._drop(key)

    def clear(self) -> None:
        for key in list(self._entries):
            self._drop(key)
        self._scene = 0

    def _drop(self, key: str) -> None:
        entry = self._entries.pop(key)
        for slot, result in entry.results.items():
            self._recent.pop((key, slot), None)
            self._release_result(result)
        self._by_preparation.pop(id(entry.prepared), None)
        if self._on_forget is not None:
            self._on_forget(entry.prepared)


def _rewritten(value, move: LabelMapV1):
    """Тот же объект, у которого каждая строка, несущая идентичность хоста, переписана `move`.

    Обход делает сам `pickle`: `persistent_id` видит каждую строку объекта и подменяет переписанную
    ссылкой на таблицу, `persistent_load` отдаёт её обратно. Тип объекта при этом не нужно знать:
    датаклассы, множества и кортежи батча собираются так же, как собирались бы для пула.
    """

    strings: list[str] = []
    index: dict[str, int | None] = {}
    str_subclass: dict[type, bool] = {}

    class _Out(pickle.Pickler):
        def persistent_id(self, item):
            kind = type(item)
            if kind is not str:
                foreign = str_subclass.get(kind)
                if foreign is None:
                    # Член `str`-перечисления — константа без идентичностей; любой другой потомок `str`
                    # обход бы пропустил молча, поэтому он называется.
                    foreign = issubclass(kind, str) and not issubclass(kind, Enum)
                    str_subclass[kind] = foreign
                if foreign:
                    raise RelabelIncomplete(f"{kind.__qualname__} is a str subclass: its value cannot be renamed")
                return None
            found = index.get(item, _MISSING)
            if found is _MISSING:
                moved = move(item)
                found = None
                if moved != item:
                    found = len(strings)
                    strings.append(moved)
                index[item] = found
            return found

    class _In(pickle.Unpickler):
        def persistent_load(self, pid):
            return strings[pid]

    buffer = io.BytesIO()
    _Out(buffer, protocol=pickle.HIGHEST_PROTOCOL).dump(value)
    return _In(io.BytesIO(buffer.getvalue())).load()


def _with_labels(result, labels):
    """Тот же результат с записью идентичностей; отложенный остаётся отложенным (`with_changes`)."""

    change = getattr(result, "with_changes", None)
    return replace(result, labels=labels) if change is None else change(labels=labels)


def carried_to_run(result, relabel: RelabelV1, *, digests: bool = True):
    """Результат домена при ревизии и запросе прогона: с записью (`base` для свежего) и перенесённый.

    Тот же код у воркера пула (там параллельно) и у родителя (пула нет либо перенос не вышел там). `digests=False` - перенос
    воркера, чей результат станет отложенным либо lean (`relabel_result`): дайджесты считает первое чтение, у lean их нет вовсе.
    """

    if result.labels is None:
        if relabel.base is None:
            raise ContentRelabelFailed("the result has no record of its host identities")
        result = _with_labels(result, relabel.base)
    return relabel_result(result, relabel.revision_to, relabel.request_to, relabel.patch_to, digests=digests)


def carried_or_kept(result, relabel: RelabelV1, *, digests: bool = True):
    """`carried_to_run`, а перенос, которого не вышло, - результат без переноса: родитель повторит перенос, получит тот же отказ, назовёт его и посчитает домен заново."""

    try:
        return carried_to_run(result, relabel, digests=digests)
    except ContentRelabelFailed:
        return result


def lean_carried(result, relabel: RelabelV1):
    """`(результат, lean)`: материализованный домен на подготовке из хранилища, перенесённый на прогон как lean-результат (CONTENT_LEAN_RELABEL_V1).

    Это `lean_result(carried_to_run(результат, digests=False))`, посчитанный без обхода батча (`_lean_moved`): вид, подпись структуры и
    сертификат lean-результату нужны, а перенесённый батч - нет. Проекция, которая не подошла, уступает полному переносу (тот же ответ,
    счётчик `LEAN_RELABEL_FULL_WALK`). Перенос, которого не вышло, - `(результат без переноса, False)`: домен идёт полным путём, и родитель
    называет отказ (`PRODUCTION_CONTENT_RELABEL_FAILED`) и считает домен заново, как без lean.
    """

    try:
        labeled = result if result.labels is not None or relabel.base is None else _with_labels(result, relabel.base)
        labeling = labeled.labels
        if labeling is None:
            raise ContentRelabelFailed("the result has no record of its host identities")
        if labeling.revision == relabel.revision_to and labeling.patch_id == relabel.patch_to:
            return labeled, True  # тот же меш и тот же патч: переносить нечего (`relabel_result`)
        fast = _lean_moved(labeled, labeling, relabel)
        if fast is not None:
            return fast, True
        moved = relabel_result(labeled, relabel.revision_to, relabel.request_to, relabel.patch_to, digests=False)
        return moved.with_changes(counters=(*moved.counters, (LEAN_RELABEL_FULL_WALK, 1))), True
    except ContentRelabelFailed:
        return result, False


def _relabeled_once(labeling, revision_to: str, request_to: str, patch_to: int):
    """`relabeled` один раз на процесс для той же записи и той же цели: та же пара `(запись, карта)`, а память строк карты служит каждому шагу ширины."""

    key = (labeling, revision_to, request_to, int(patch_to))
    try:
        found = _MAPS.get(key)
    except TypeError:  # часть записи не хешируется: без памяти, ответ тот же
        return relabeled(labeling, revision_to, request_to, patch_to)
    if found is None:
        found = relabeled(labeling, revision_to, request_to, patch_to)
        with _MAPS_LOCK:
            if len(_MAPS) >= RELABEL_MAP_LIMIT:
                _MAPS.clear()
            _MAPS[key] = found
    return found


class _Unprojectable(ValueError):
    """Запись батча не такова, какой её читает проекция: перенос идёт полным обходом."""


class _Name:
    __slots__ = ("value",)

    def __init__(self, value: str) -> None:
        self.value = value


class _Vertex:
    __slots__ = ("vert_key", "position", "semantic_location_ref")

    def __init__(self, vert_key, position, semantic_location_ref) -> None:
        self.vert_key, self.position, self.semantic_location_ref = vert_key, position, semantic_location_ref


class _Face:
    __slots__ = ("ordered_vert_keys", "uv_facts", "face_id", "ownership_claim_id", "semantic_region_id")

    def __init__(self, ordered_vert_keys, uv_facts, face_id, ownership_claim_id, semantic_region_id) -> None:
        self.ordered_vert_keys, self.uv_facts, self.face_id = ordered_vert_keys, uv_facts, face_id
        self.ownership_claim_id, self.semantic_region_id = ownership_claim_id, semantic_region_id


class _Uv:
    __slots__ = ("uv",)

    def __init__(self, uv) -> None:
        self.uv = uv


class _Fact:
    __slots__ = ("vert_key", "semantic_region_id")

    def __init__(self, vert_key, semantic_region_id) -> None:
        self.vert_key, self.semantic_region_id = vert_key, semantic_region_id


class _Path:
    __slots__ = ("ordered_vert_keys",)

    def __init__(self, ordered_vert_keys) -> None:
        self.ordered_vert_keys = ordered_vert_keys


class _Chain:
    __slots__ = ("ordered_vert_keys", "semantic_boundary_id")

    def __init__(self, ordered_vert_keys, semantic_boundary_id) -> None:
        self.ordered_vert_keys, self.semantic_boundary_id = ordered_vert_keys, semantic_boundary_id


class _Diagnostic:
    __slots__ = ("diagnostic_id",)

    def __init__(self, diagnostic_id) -> None:
        self.diagnostic_id = diagnostic_id


class _Batch:
    """Перенесённый батч, каким его читают вид (`build_domain_view`) и подпись структуры (`batch_structure`); иного у него нет (`AttributeError`)."""

    __slots__ = ("source_revision", "vertices", "faces", "station_facts", "boundary_chains", "interface_chains", "diagnostics")

    def __init__(self, *values) -> None:
        for name, value in zip(self.__slots__, values):
            setattr(self, name, value)


class _ViewInput:
    __slots__ = ("batch", "normal", "vertex_normals", "source_normal", "patch_id")

    def __init__(self, *values) -> None:
        for name, value in zip(self.__slots__, values):
            setattr(self, name, value)


def _vertex_order(item) -> str:
    return item.vert_key.value


def _projection(batch, move) -> tuple:
    """`(проекция, ключи вершин)`: батч с переименованными `move` строками ровно в тех полях, что читают вид и подпись структуры; ключи - прежние, по порядку."""

    def name(item):
        value = item.value
        if type(value) is not str:
            raise _Unprojectable(f"{type(item).__name__} carries {type(value).__name__}, not str")
        return _Name(move(value))

    def names(items) -> tuple:
        return tuple(name(item) for item in items)

    vertices, keys = [], []
    for vertex in sorted(batch.vertices, key=_vertex_order):
        keys.append(vertex.vert_key.value)
        ref = vertex.semantic_location_ref
        vertices.append(_Vertex(name(vertex.vert_key), vertex.position, None if ref is None else name(ref)))
    faces = tuple(
        _Face(names(face.ordered_vert_keys), tuple(_Uv(fact.uv) for fact in face.uv_facts), name(face.face_id), name(face.ownership_claim_id), name(face.semantic_region_id))
        for face in batch.faces
    )
    facts = tuple(_Fact(name(fact.vert_key), name(fact.semantic_region_id)) for fact in sorted(batch.station_facts, key=_vertex_order))
    boundary = tuple(_Chain(names(chain.ordered_vert_keys), name(chain.semantic_boundary_id)) for chain in sorted(batch.boundary_chains, key=lambda item: item.semantic_boundary_id.value))
    interface = tuple(_Path(names(chain.ordered_vert_keys)) for chain in sorted(batch.interface_chains, key=lambda item: tuple(key.value for key in item.ordered_vert_keys)))
    diagnostics = tuple(_Diagnostic(name(item.diagnostic_id)) for item in sorted(batch.diagnostics, key=lambda item: item.diagnostic_id.value))
    return _Batch(name(batch.source_revision), tuple(vertices), faces, facts, boundary, interface, diagnostics), keys


def _lean_moved(result, labeling, relabel: RelabelV1):
    """`lean_result(relabel_result(result, digests=False))` без обхода батча, либо `None` (проекция не подошла: полный перенос).

    Полный перенос переписывает весь граф записей батча (на `building` около 200 объектов на вершину, 90 % цены переноса), а lean-результат
    батча не несёт: из перенесённого батча он берёт вид, подпись структуры и порядок ключей сертификата. Здесь они считаются ТЕМИ ЖЕ функциями
    (`build_domain_view` с `encode_view`, `batch_structure`, `relabeled_certificate`) по проекции батча (`_projection`): записи, в которых каждая
    строка, которую эти функции читают, переписана той же картой. Остальные поля результата переписывает тот же обход (`_rewritten`).
    Чтение поля, которого в проекции нет, и запись не того вида - `None`, а не догадка. Вид порта (`native_view_bytes`) равен виду питона
    (VIEW_BYTES_NATIVE_V1), поэтому вид здесь считает питон.
    """

    from cftuv_envelope.materialize.structure import batch_structure

    from .envelope_production_result import _LAZY_FIELDS
    from .envelope_production_view import build_domain_view, structure_token
    from .envelope_view_bytes import ViewBytesUnsupported, encode_view

    state = result.__dict__
    batch = state.get("batch")
    if batch is None or state.get("heavy") is not None or state.get("lean") or state.get("view") is not None or state.get("view_bytes") is not None:
        return None
    try:
        new_labeling, move = _relabeled_once(labeling, relabel.revision_to, relabel.request_to, relabel.patch_to)
        try:
            projected, keys = _projection(batch, move)
        except (AttributeError, _Unprojectable):
            return None
        moved = _rewritten(replace(result, labels=None, batch=None), move)
    except RelabelIncomplete as exc:
        raise ContentRelabelFailed(str(exc)) from exc
    patch_to = int(relabel.patch_to)
    offset_digest = moved.offset_normals_digest
    if offset_digest:
        from cftuv_envelope.materialize.offset_normal import offset_normals_digest

        offset_digest = offset_normals_digest(moved.vertex_normals)
    try:
        structure = batch_structure(projected).digest if moved.structure_digest else ""
        view = build_domain_view(_ViewInput(projected, moved.normal, moved.vertex_normals, moved.source_normal, patch_to))
    except AttributeError:
        return None
    full = replace(
        moved,
        patch_id=patch_to,
        offset_normals_digest=offset_digest,
        structure_digest=structure,
        labels=new_labeling,
        parametric=relabeled_certificate(moved.parametric, keys, move),
    )
    lean = dict(full.__dict__)
    try:
        lean["view_bytes"] = encode_view(view, "" if view.failure is not None else structure_token(view))
        lean.pop("view", None)
    except ViewBytesUnsupported:
        lean["view"] = view
    for name in _LAZY_FIELDS:
        lean.pop(name, None)
    lean["lean"] = True
    copy = object.__new__(type(result))
    copy.__dict__.update(lean)
    return copy


def _ring(keys) -> tuple:
    keys = tuple(keys)
    start = keys.index(min(keys))
    return keys[start:] + keys[:start]


def _permuted(values, order, width: int):
    """`values` (по `width` чисел на вершину) в порядке `order` (номера вершин прежнего порядка)."""

    if isinstance(values, tuple):
        return tuple(values[index] for index in order)
    out = type(values)(values.typecode) if hasattr(values, "typecode") else []
    for index in order:
        out.extend(values[index * width:(index + 1) * width])
    return out


def relabeled_certificate(certificate, keys, move):
    """Сертификат перетаскивания результата, чьи ключи вершин `keys` перенос `move` переименовал (CONTENT_RELABEL_KEEPS_CERTIFICATE_V1).

    Сертификат (`ParametricCertificateV1`) несёт наклоны позиций, пределы и начала дуг ПО ВЕРШИНЕ в порядке ключей вершин батча
    (`parametric._sorted_vertices`), а вид перенесённого результата идёт в порядке НОВЫХ ключей (`move(ключ)`, как их переписал
    `_rewritten`): числа переставляются в этот порядок и сами не меняются (перенос меняет имена, а не геометрию). Петли UV идут в порядке
    граней батча, его перенос не трогает; кольца точного режима (`loop_ids`) начинаются заново с наименьшего нового ключа. Сертификат без
    чисел (названные причины) переносится как есть. Строки сертификата (`detail`, ключи точного режима) переписаны вместе с результатом.
    Число вершин, не равное батчу, либо два ключа под одним именем - не догадка, а названный отказ сертификата `CERTIFICATE_RELABEL_REFUSED`:
    домен тогда сертификатом не обслуживается и считается заново, как без него.
    """

    if certificate is None or not certificate.vertex_count:
        return certificate
    old = list(keys)
    new = [move(key) for key in old]
    count = len(old)
    if count != certificate.vertex_count or len(set(old)) != count or len(set(new)) != count:
        from cftuv_envelope.materialize.parametric import unavailable

        detail = f"{certificate.vertex_count} slopes for {count} vertices ({len(set(old))} keys, {len(set(new))} after the move)"
        return replace(unavailable(certificate.alpha, certificate.scale, CERTIFICATE_RELABEL_REFUSED, detail), memo=certificate.memo)
    rank = {index: number for number, index in enumerate(sorted(range(count), key=old.__getitem__))}
    order = [rank[index] for index in sorted(range(count), key=new.__getitem__)]
    if order == list(range(count)):
        return certificate
    changes = {
        "position_slopes": _permuted(certificate.position_slopes, order, 3),
        "vertex_limit_widths": _permuted(certificate.vertex_limit_widths, order, 1) if len(certificate.vertex_limit_widths) else certificate.vertex_limit_widths,
        "vertex_floor_widths": _permuted(certificate.vertex_floor_widths, order, 1) if len(certificate.vertex_floor_widths) else certificate.vertex_floor_widths,
    }
    exact = certificate.exact
    if exact is not None:
        changes["exact"] = replace(
            exact,
            vertex_keys=_permuted(exact.vertex_keys, order, 1),
            points0=_permuted(exact.points0, order, 1),
            point_slopes=_permuted(exact.point_slopes, order, 1),
            positions0=_permuted(exact.positions0, order, 1),
            position_slopes=_permuted(exact.position_slopes, order, 1),
            loop_ids=tuple((_ring(ring), key) for ring, key in exact.loop_ids),
        )
    return replace(certificate, **changes)


def relabel_result(result, revision_to: str, request_to: str, patch_to: int, *, digests: bool = True):
    """Результат домена при ревизии `revision_to`, id запроса `request_to`, патче `patch_to`: идентичности переписаны.

    Дайджесты батча пересчитаны ядром. Перенос нужен, когда меняются ревизия или номер патча; одна смена id
    запроса его не вызывает (результат несёт id запроса своего вычисления, как и прежде), а при переносе
    id запроса становится текущим. Сертификат перетаскивания переносится с результатом (`relabeled_certificate`).
    `digests=False` - перенос воркера (CONTENT_RELABEL_DIGESTS_DEFERRED_V1): дайджесты не считаются здесь, батч несёт
    `PENDING_SEMANTIC_DIGEST`, а `content_digest` пуст - их считает первое чтение отложенного результата (`deferred_result`),
    как у батча воркера без дайджестов; у lean-результата их нет по построению. Остальное - то же.

    Результат без записи идентичностей (`labels`) и результат, в котором осталась неучтённая
    идентичность хоста, не переносятся: `ContentRelabelFailed`, домен считается заново.
    """

    labeling = result.labels
    if labeling is None:
        raise ContentRelabelFailed("the result has no record of its host identities")
    if labeling.revision == revision_to and labeling.patch_id == patch_to:
        # Тот же меш и тот же номер патча: id запроса — метка вычисления (как у результата из кэша ревизии), и
        # смена выделения в другом месте не стоит переноса.
        return result
    try:
        new_labeling, move = _relabeled_once(labeling, revision_to, request_to, patch_to)
        # Перенос идёт по ПОЛНОМУ результату: отложенный (вид и пикл батча воркера) разворачивается, а вид не переживает переписывание.
        full = result.materialized(with_digest=False) if hasattr(result, "materialized") else result
        moved = _rewritten(replace(full, labels=None), move)
    except RelabelIncomplete as exc:
        raise ContentRelabelFailed(str(exc)) from exc
    batch = moved.batch
    content_digest = moved.content_digest
    offset_digest = moved.offset_normals_digest
    certificate = moved.parametric if full.batch is None else relabeled_certificate(moved.parametric, [item.vert_key.value for item in sorted(full.batch.vertices, key=_vertex_order)], move)
    if batch is not None and digests:
        from hashlib import sha256

        from cftuv_envelope.canonical import canonical_json_bytes, geometry_batch_semantic_digest
        from cftuv_envelope.ids import SemanticDigestValue

        batch = replace(
            batch,
            semantic_digest=SemanticDigestValue(geometry_batch_semantic_digest(batch).sha256_hex),
        )
        content_digest = sha256(canonical_json_bytes(batch)).hexdigest()
    elif batch is not None:
        from cftuv_envelope.canonical import PENDING_SEMANTIC_DIGEST
        from cftuv_envelope.ids import SemanticDigestValue

        batch = replace(batch, semantic_digest=SemanticDigestValue(PENDING_SEMANTIC_DIGEST))
        content_digest = ""
    if offset_digest:
        from cftuv_envelope.materialize.offset_normal import offset_normals_digest

        offset_digest = offset_normals_digest(moved.vertex_normals)
    structure = ""
    if batch is not None and moved.structure_digest:
        # Ключи вершин несут идентичности ревизии: подпись структуры перенесённого батча - подпись ЕГО ключей.
        from cftuv_envelope.materialize.structure import batch_structure

        structure = batch_structure(batch).digest
    return replace(
        moved,
        patch_id=int(patch_to),
        batch=batch,
        content_digest=content_digest,
        offset_normals_digest=offset_digest,
        structure_digest=structure,
        labels=new_labeling,
        parametric=certificate,
    )


__all__ = (
    "CERTIFICATE_RELABEL_REFUSED",
    "CONTENT_STORE_ENTRY_LIMIT",
    "CONTENT_STORE_RESULT_LIMIT",
    "ContentEntryV1",
    "ContentRelabelFailed",
    "ContentStoreV1",
    "RelabelV1",
    "carried_or_kept",
    "carried_to_run",
    "lean_carried",
    "relabel_result",
    "relabeled_certificate",
)
