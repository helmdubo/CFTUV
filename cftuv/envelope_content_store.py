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
считается lean, как домен подготовки этой ревизии. Шаг ширины переносит вид склейкой вида порта с выученными подписью и токеном
(`_spliced`, CONTENT_LEAN_SPLICE_V1), а COMMIT - отложенно: батч переносится при первом чтении (`deferred_carried`, CONTENT_RELABEL_AT_THAW_V1).

Модуль не знает ни Blender, ни ядра на уровне импорта: ядро берётся лениво, как у продуктового пути.
"""

from __future__ import annotations

import io
import pickle
import threading
from array import array
from collections import OrderedDict
from dataclasses import dataclass, field, replace
from enum import Enum
from fractions import Fraction
from itertools import chain

from .envelope_lazy_preparation import canonical
from .envelope_production_result import LeanResultError
from .envelope_host_labels import (
    DomainLabelingV1,
    LabelMapV1,
    RelabelIncomplete,
    note_relabel_fallback,
    relabeled,
    size_labelings_for,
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
#: RELABEL_FALLBACKS_NAMED_V1 - медленные пути переноса по имени, счётом процесса (`note_relabel_fallback`; не счётчики домена: путь зависит от памяти воркера, а не от
#: ответа). Lean-перенос шёл точной проекцией (`_projected`), а не склейкой: склейка для подписи структуры ещё не выучена (первый шаг после правки), отказана для неё
#: либо не сошлась (нет вида порта, токена вида или переписывание не вышло).
LEAN_SPLICE_UNLEARNED = "CONTENT_LEAN_SPLICE_UNLEARNED"
LEAN_SPLICE_REFUSED = "CONTENT_LEAN_SPLICE_REFUSED"
LEAN_SPLICE_MISSED = "CONTENT_LEAN_SPLICE_MISSED"
#: THAW_PROOF_V1: байты упакованного батча не доказали, что перенос при первом чтении не откажет, и это проверил точный обход (`_thaw_proven`); обход нашёл строку,
#: которую не перенести (домен уходит без переноса, родитель называет отказ и считает его заново).
THAW_PROOF_FULL_WALK = "CONTENT_THAW_PROOF_FULL_WALK"
THAW_PROOF_REFUSED = "CONTENT_THAW_PROOF_REFUSED"
#: Вытеснение карты устаревшей ревизии и давней по обращению, запись, которая не хешируется (карта без памяти), очистка выученных склеек карты.
RELABEL_MAP_STALE_EVICTED = "RELABEL_MAP_STALE_EVICTED"
RELABEL_MAP_LRU_EVICTED = "RELABEL_MAP_LRU_EVICTED"
RELABEL_MAP_UNHASHABLE = "RELABEL_MAP_UNHASHABLE"
LEAN_SPLICE_MEMORY_CLEARED = "CONTENT_LEAN_SPLICE_MEMORY_CLEARED"
#: Сколько карт переноса (`relabeled`: запись, ревизия, id запроса, патч) помнит процесс: карта и её память строк служат каждому шагу ширины домена - ПОЛ.
#: RELABEL_MEMORIES_BY_STORE_V1: сверх пола предел идёт за доменами, которые процесс переносит (`size_relabel_memories`), `max(пол, 2 * доменов)`: в родителе домены -
#: наибольший прогон хранилища по содержимому (`size_for`), в воркере - подготовки его памяти (`envelope_worker_store`); две ревизии (до правки и после) помещаются целиком.
#: Полная память отдаёт сперва карты устаревших ревизий (не из `RECENT_REVISIONS` последних по обращению: прогон переносит на свою ревизию, а чтение батча, перенесённого
#: прежним прогоном, - на его), затем давние по обращению (`_kept`), и каждое вытеснение названо; очистки целиком нет (она стирала карты текущего тика).
RELABEL_MAP_LIMIT = 256
RELABEL_MAPS_PER_DOMAIN = 2
RECENT_REVISIONS = 4
#: CONTENT_LEAN_SPLICE_V1: сколько выученных склеек (подпись структуры и токен вида, `_learned`) помнит одна карта: структура домена на шагах ширины меняется редко.
SPLICE_LIMIT = 64
_MISSING = object()
_REFUSED = object()
_MAPS: OrderedDict = OrderedDict()
_HELD: OrderedDict = OrderedDict()
_MAPS_LOCK = threading.Lock()
_MEMORY_DOMAINS: dict = {}
_SWEPT: dict = {}
_REVISIONS: OrderedDict = OrderedDict()


def size_relabel_memories(domains: int, source: str) -> None:
    """RELABEL_MEMORIES_BY_STORE_V1: процесс переносит до `domains` доменов по источнику `source` (`"content"` - хранилище родителя, `"worker"` - память подготовок
    воркера): за наибольшим из источников идут предел карт переноса (`relabel_map_limit`) и память записей идентичностей (`size_labelings_for`)."""

    _MEMORY_DOMAINS[source] = int(domains)
    size_labelings_for(domains, source)


def relabel_map_limit() -> int:
    """`max(RELABEL_MAP_LIMIT, RELABEL_MAPS_PER_DOMAIN * доменов наибольшего источника процесса)`."""

    return max(RELABEL_MAP_LIMIT, RELABEL_MAPS_PER_DOMAIN * max(_MEMORY_DOMAINS.values(), default=0))


def _used(revision: str) -> None:
    """Под замком: ревизия цели переноса - последняя по обращению (`RECENT_REVISIONS` последних - не устаревшие)."""

    _REVISIONS[revision] = None
    _REVISIONS.move_to_end(revision)
    if len(_REVISIONS) > RECENT_REVISIONS:
        _REVISIONS.popitem(last=False)


def _kept(memory: OrderedDict, key, value, revision_of) -> None:
    """Под замком: `memory[key] = value`, последним по обращению. Полная память отдаёт сперва записи устаревших ревизий (`revision_of(ключ, значение)` не из последних
    по обращению; один просмотр на набор последних), затем давние по обращению; каждое вытеснение названо (`RELABEL_MAP_STALE_EVICTED`, `RELABEL_MAP_LRU_EVICTED`)."""

    if key in memory:
        memory.move_to_end(key)
    else:
        limit = relabel_map_limit()
        recent = frozenset(_REVISIONS)
        if len(memory) >= limit and _SWEPT.get(id(memory)) != recent:
            _SWEPT[id(memory)] = recent
            stale = [item for item, held in memory.items() if revision_of(item, held) not in recent]
            for item in stale:
                del memory[item]
            note_relabel_fallback(RELABEL_MAP_STALE_EVICTED, len(stale))
        while len(memory) >= limit:
            memory.popitem(last=False)
            note_relabel_fallback(RELABEL_MAP_LRU_EVICTED)
    memory[key] = value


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
        Карты переноса и память записей идентичностей процесса (RELABEL_MEMORIES_BY_STORE_V1, `size_relabel_memories`) идут за той же сценой: домены отсюда
        переносятся на каждом тике, и их записи едут в каждой задаче.
        """

        self._scene = max(self._scene, int(domains))
        size_relabel_memories(self._scene, "content")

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

    buffer = io.BytesIO()
    out = _MovingPickler(buffer, move)
    out.dump(value)
    return _MovedUnpickler(io.BytesIO(buffer.getvalue()), out.strings).load()


#: Потомок `str` - перечисление (константа без идентичностей) либо нет (`_MovingPickler` его называет): ответ - свойство класса.
_STR_SUBCLASS: dict[type, bool] = {}


class _MovingPickler(pickle.Pickler):
    """Пикл обхода `_rewritten`: переписанная строка уходит ссылкой на таблицу `strings` (классы - на уровне модуля: класс на вызов стоил десятки мкс)."""

    def __init__(self, file, move) -> None:
        super().__init__(file, protocol=pickle.HIGHEST_PROTOCOL)
        self.move, self.strings, self.index = move, [], {}

    def persistent_id(self, item):
        kind = type(item)
        if kind is not str:
            foreign = _STR_SUBCLASS.get(kind)
            if foreign is None:
                # Член `str`-перечисления — константа без идентичностей; любой другой потомок `str`
                # обход бы пропустил молча, поэтому он называется.
                foreign = _STR_SUBCLASS[kind] = issubclass(kind, str) and not issubclass(kind, Enum)
            if foreign:
                raise RelabelIncomplete(f"{kind.__qualname__} is a str subclass: its value cannot be renamed")
            if kind is DomainLabelingV1:  # запись пиклится байтами (LABELING_BY_BYTES_V1): её строк обход не видит, и молча она не переносится
                raise RelabelIncomplete("a record of host identities inside the walked value cannot be renamed by the walk")
            return None
        found = self.index.get(item, _MISSING)
        if found is _MISSING:
            moved = self.move(item)
            found = None
            if moved != item:
                found = len(self.strings)
                self.strings.append(moved)
            self.index[item] = found
        return found


class _MovedUnpickler(pickle.Unpickler):
    def __init__(self, file, strings: list) -> None:
        super().__init__(file)
        self.strings = strings

    def persistent_load(self, pid):
        return self.strings[pid]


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


def deferred_carried(result, relabel: RelabelV1):
    """Отложенный результат (`deferred_result`) домена на подготовке из хранилища, перенесённый на прогон, без обхода батча (CONTENT_RELABEL_AT_THAW_V1).

    Это `deferred_result(carried_to_run(результат, digests=False))`, в котором всё, что читает родитель, перенесено сразу (вид, подпись структуры,
    сертификат, поля - lean-переносом `lean_carried`), а батч и нормали вершин упакованы ПРЕЖНИМИ (`_MovedHeavy`) и переносятся при первом чтении (`_thaw`
    результата: распаковка зовёт `_moved_heavy`). COMMIT батч не читает: обход графа записей (3 мс на домен `cover.008`) идёт только у того, кто его читает
    (перенос на следующую ревизию, отчёт). THAW_PROOF_V1: что перенос при чтении не откажет, доказано ЗДЕСЬ (`_thaw_proven`), до того как результат станет ответом:
    иначе отказ всплыл бы у читателя батча позже, мимо названного пересчёта. Строка, которую не перенести, - результат без переноса, и родитель называет отказ
    (`PRODUCTION_CONTENT_RELABEL_FAILED`) и считает домен заново. Lean-результат хранилище не принимает (`register_result`), поэтому его батч не читает никто, и доказательство ему не нужно.
    Lean-перенос, которого не вышло, - то, что дал `lean_carried` (полный перенос, счётчик `LEAN_RELABEL_FULL_WALK`, либо результат без переноса).
    """

    import zlib

    from .envelope_batch_pack import pack
    from .envelope_production_result import HEAVY_COMPRESSION_LEVEL, PICKLE_PROTOCOL

    moved, carried = lean_carried(result, relabel)
    if not carried or not moved.__dict__.get("lean") or result.__dict__.get("batch") is None:
        return moved
    labeling = result.labels if result.labels is not None else relabel.base
    state = dict(moved.__dict__)
    inner = pack((result.batch, result.vertex_normals))
    if not _thaw_proven(inner, (result.batch, result.vertex_normals), labeling, relabel):
        return result
    heavy = _MovedHeavy(inner, labeling, relabel.revision_to, relabel.request_to, int(relabel.patch_to))
    state.update(lean=False, heavy=zlib.compress(pickle.dumps(heavy, protocol=PICKLE_PROTOCOL), HEAVY_COMPRESSION_LEVEL))
    copy = object.__new__(type(result))
    copy.__dict__.update(state)
    return copy


def _thaw_proven(inner: bytes, graph, labeling, relabel: RelabelV1) -> bool:
    """THAW_PROOF_V1: перенос графа при первом чтении (`_moved_heavy`) не откажет. Доказывают байты `inner` (`LabelMapV1.refusal_in_packed`; запись идентичностей
    внутри графа обход не переносит, и её имя в байтах - не доказательство), а без доказательства - точный обход `graph` (тот самый граф, что распакует чтение:
    COMMIT_BATCH_PACK_V1), и это названо (`THAW_PROOF_FULL_WALK`); строка, которую не перенести, - `False` и `THAW_PROOF_REFUSED`."""

    from .envelope_batch_pack import MAGIC, graph_strings_from

    _labels, move, _splices = _relabeled_once(labeling, relabel.revision_to, relabel.request_to, int(relabel.patch_to))
    if inner.startswith(MAGIC) and b"DomainLabelingV1" not in inner and not move.refusal_in_packed(inner, graph_strings_from):
        return True
    note_relabel_fallback(THAW_PROOF_FULL_WALK)
    try:
        _MovingPickler(io.BytesIO(), move).dump(graph)
    except RelabelIncomplete:
        note_relabel_fallback(THAW_PROOF_REFUSED)
        return False
    return True


class _MovedHeavy:
    """Байты батча и нормалей вершин ПРЕЖНИХ идентичностей и цель переноса: пикл распаковывается вызовом `_moved_heavy` (CONTENT_RELABEL_AT_THAW_V1)."""

    __slots__ = ("packed", "labeling", "revision_to", "request_to", "patch_to")

    def __init__(self, packed: bytes, labeling, revision_to: str, request_to: str, patch_to: int) -> None:
        self.packed, self.labeling, self.revision_to, self.request_to, self.patch_to = packed, labeling, revision_to, request_to, patch_to

    def __reduce__(self):
        return _moved_heavy, (self.packed, self.labeling, self.revision_to, self.request_to, self.patch_to)


def _moved_heavy(packed: bytes, labeling, revision_to: str, request_to: str, patch_to: int):
    """`(батч, нормали вершин)` из байтов прежних идентичностей, перенесённые на цель; батч без дайджеста (его запечатывает `_thaw`), как после переноса воркера."""

    from cftuv_envelope.canonical import PENDING_SEMANTIC_DIGEST
    from cftuv_envelope.ids import SemanticDigestValue

    from .envelope_batch_pack import unpack

    batch, vertex_normals = unpack(packed)
    try:
        _labels, move, _splices = _relabeled_once(labeling, revision_to, request_to, patch_to)
        batch, vertex_normals = _rewritten((batch, vertex_normals), move)
    except RelabelIncomplete as exc:
        raise ContentRelabelFailed(f"the batch moved at its first read: {exc}") from exc
    return replace(batch, semantic_digest=SemanticDigestValue(PENDING_SEMANTIC_DIGEST)), vertex_normals


def _relabeled_once(labeling, revision_to: str, request_to: str, patch_to: int):
    """`(запись, карта, склейки)`: `relabeled` один раз на процесс для той же записи и той же цели; память строк карты и выученные склейки
    lean-переноса (`_learned`, CONTENT_LEAN_SPLICE_V1) служат каждому шагу ширины. Тот же объект записи (байты записи разбираются в один объект: LABELING_BY_BYTES_V1) находит карту без хэша записи."""

    target = (revision_to, request_to, int(patch_to))
    held = _HELD.get(id(labeling))
    if held is not None and held[0] is labeling and held[1] == target:
        with _MAPS_LOCK:
            _used(revision_to)
            if id(labeling) in _HELD:
                _HELD.move_to_end(id(labeling))
        return held[2]
    key = (labeling, *target)
    try:
        found = _MAPS.get(key)
    except TypeError:  # часть записи не хешируется: без памяти, ответ тот же
        note_relabel_fallback(RELABEL_MAP_UNHASHABLE)
        return (*relabeled(labeling, revision_to, request_to, patch_to), {})
    if found is None:
        found = (*relabeled(labeling, revision_to, request_to, patch_to), {})
    with _MAPS_LOCK:
        _used(revision_to)
        _kept(_MAPS, key, found, _key_revision)
        _kept(_HELD, id(labeling), (labeling, target, found), _held_revision)  # объект держится памятью: его `id` не достанется другому
    return found


def _key_revision(key, _found) -> str:
    return key[1]


def _held_revision(_key, held) -> str:
    return held[1][0]


#: Неизменяемые значения без строк: обход `_rewritten` вернул бы равное значение того же типа.
_AS_IS = frozenset({int, float, bool, type(None), Fraction, bytes})
_STR = frozenset({str})
_TUPLE = frozenset({tuple})
_PAIR = frozenset({2})
_FIELDS: dict = {}


def _moved_value(value, move):
    """`value` со строками, переписанными `move`, - то же, что дал бы обход `_rewritten`: строки, кортежи (счётчики, диагностики, нормали вершин) и
    объекты, которые пикл собирает по состоянию (сертификат, интервал alpha, запись бэкенда: `_form`) - напрямую, числа - как есть, любой другой объект - его
    собственным обходом (`_rewritten`: он же называет потомка `str`, которого не переписать)."""

    kind = type(value)
    if kind is str:
        return move(value)
    if kind is tuple:
        return _moved_tuple(value, move)
    if kind in _AS_IS:
        return value
    if kind is array:
        return value[:]  # числа без строк, но изменяемые: копия, как у обхода
    form = _form(kind)
    if form is None:
        return _rewritten(value, move)
    copy = kind.__new__(kind)  # то, что делает пикл класса: `copyreg.__newobj__`, затем состояние
    if form is _STATE:
        state = value.__getstate__()
        if state is not None:  # пикл не пишет `None`-состояния и не зовёт `__setstate__`
            copy.__setstate__([_moved_value(item, move) for item in state] if type(state) is list else _moved_value(state, move))
        return copy
    for name in form:  # `_dataclass_setstate` по полям
        object.__setattr__(copy, name, _moved_value(getattr(value, name), move))
    return copy


def _moved_tuple(value: tuple, move) -> tuple:
    kinds = set(map(type, value))
    if kinds <= _AS_IS:
        return value
    if kinds == _STR:
        return _strings(value, move)
    if kinds == _TUPLE:
        inner = set(map(type, chain.from_iterable(value)))
        if inner <= _AS_IS:
            return value  # нормали вершин
        if inner - _AS_IS == _STR and set(map(len, value)) == _PAIR:
            names, numbers = zip(*value)
            if set(map(type, names)) == _STR and set(map(type, numbers)) <= _AS_IS:
                return tuple(zip(_strings(names, move), numbers))  # счётчики: (имя, число)
    return tuple([_moved_value(item, move) for item in value])


def _strings(values: tuple, move) -> tuple:
    many = getattr(move, "moved_all", None)
    return tuple(map(move, values)) if many is None else many(values)


_STATE = object()


def _form(kind):
    """Как пикл собирает объект класса: имена полей (пара `_dataclass_getstate`/`_dataclass_setstate`, `envelope_slots_pickle.carried`), `_STATE` (свои
    `__getstate__`/`__setstate__` при сводке `object`: `copyreg.__newobj__`, затем `__setstate__` разобранного состояния) либо `None` (иное: обход `_rewritten`)."""

    found = _FIELDS.get(kind, _MISSING)
    if found is _MISSING:
        import copyreg
        from dataclasses import fields

        from .envelope_slots_pickle import carried

        found = None
        if carried(kind):
            found = tuple(item.name for item in fields(kind))
        elif (
            kind.__reduce_ex__ is object.__reduce_ex__ and kind.__reduce__ is object.__reduce__ and kind not in copyreg.dispatch_table
            and callable(getattr(kind, "__setstate__", None)) and not hasattr(kind, "__getnewargs_ex__") and not hasattr(kind, "__getnewargs__")
        ):
            found = _STATE
        _FIELDS[kind] = found
    return found


def _moved_state(state: dict, move) -> dict:
    """Поля результата без батча и записи, переписанные `move` по одному (`_moved_value`): `_rewritten(replace(результат, labels=None, batch=None))` без пикла целого результата."""

    return {name: None if name in ("batch", "labels") else _moved_value(value, move) for name, value in state.items()}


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
    строка, которую эти функции читают, переписана той же картой. Остальные поля результата переписываются по одному (`_moved_state`) так, как их переписал бы обход `_rewritten`.
    Чтение поля, которого в проекции нет, и запись не того вида - `None`, а не догадка. Вид порта (`native_view_bytes`) равен виду питона
    (VIEW_BYTES_NATIVE_V1), поэтому вид здесь считает питон.

    CONTENT_LEAN_SPLICE_V1. Проекция и вид питона стоят больше миллисекунды на домен на КАЖДОМ шаге ширины. Склейка (`_spliced`) берёт вид порта ПРЕЖНИХ
    идентичностей и переписывает в нём строки (`relabeled_view_bytes`), а подпись структуры и токен вида - выученные: перенесённые подпись и токен - функции
    прежних (подпись структуры - отпечаток ключей вершин, граней, фактов и цепей; токен - граней, швов и ссылок вершин) и карты, поэтому выученное на одном
    шаге верно на любом шаге с теми же прежними подписью и токеном. Выучивает их точный путь (`_learned`): склейка учится, только если она побайтно равна виду
    точного пути, а порядок ключей вершин после переноса тот же; иначе подпись структуры отказана для карты, и домен идёт точным путём.
    """

    from .envelope_production_result import _LAZY_FIELDS

    state = result.__dict__
    batch = state.get("batch")
    if batch is None or state.get("heavy") is not None or state.get("lean") or state.get("view") is not None or state.get("view_bytes") is not None:
        return None
    patch_to = int(relabel.patch_to)
    try:
        new_labeling, move, splices = _relabeled_once(labeling, relabel.revision_to, relabel.request_to, patch_to)
        moved = _moved_state(state, move)
        found = _spliced(result, move, splices, patch_to)
        if type(found) is str:  # склейки нет: точная проекция, и почему - названо (RELABEL_FALLBACKS_NAMED_V1)
            note_relabel_fallback(found)
            found = _projected(result, batch, move, splices, patch_to, moved)
    except RelabelIncomplete as exc:
        raise ContentRelabelFailed(str(exc)) from exc
    if found is None:
        return None
    view, structure, keys = found
    offset_digest = moved["offset_normals_digest"]
    if offset_digest:
        from cftuv_envelope.materialize.offset_normal import offset_normals_digest

        offset_digest = offset_normals_digest(moved["vertex_normals"])
    parametric = relabeled_certificate(moved["parametric"], keys, move)
    moved.update(patch_id=patch_to, offset_normals_digest=offset_digest, structure_digest=structure, labels=new_labeling, parametric=parametric, lean=True)
    if type(view) is bytes:
        moved["view_bytes"] = view
        moved.pop("view", None)
    else:
        moved["view"] = view
    for name in _LAZY_FIELDS:
        moved.pop(name, None)
    copy = object.__new__(type(result))
    copy.__dict__.update(moved)
    return copy


def _spliced(result, move, splices: dict, patch_to: int):
    """`(байты вида, подпись структуры, прежние ключи вершин)` lean-переноса склейкой (CONTENT_LEAN_SPLICE_V1) либо имя, почему её нет: не выучена
    (`LEAN_SPLICE_UNLEARNED`), отказана для подписи структуры (`LEAN_SPLICE_REFUSED`), не сошлась - нет вида порта, токена вида или переписывание не вышло (`LEAN_SPLICE_MISSED`)."""

    from .envelope_view_bytes import native_view_bytes, relabeled_view_bytes, view_token

    structure = result.__dict__.get("structure_digest")
    learned = splices.get(("structure", structure)) if structure else None
    if learned is None or learned is _REFUSED:
        return LEAN_SPLICE_UNLEARNED if learned is None else LEAN_SPLICE_REFUSED
    data = native_view_bytes(result)
    token = None if data is None else splices.get(("token", view_token(data)))
    spliced = None if token is None else relabeled_view_bytes(data, move, patch_to, token, splices)
    if len(splices) > SPLICE_LIMIT:
        with _MAPS_LOCK:
            splices.clear()
        note_relabel_fallback(LEAN_SPLICE_MEMORY_CLEARED)
    return LEAN_SPLICE_MISSED if spliced is None else (spliced, *learned)


def _projected(result, batch, move, splices: dict, patch_to: int, moved: dict):
    """`(вид байтами либо объектом, подпись структуры, прежние ключи вершин)` точного lean-переноса по проекции батча (`_projection`) либо `None`; учит склейку (`_learned`)."""

    from cftuv_envelope.materialize.structure import batch_structure

    from .envelope_production_view import build_domain_view, structure_token
    from .envelope_view_bytes import ViewBytesUnsupported, encode_view

    try:
        projected, keys = _projection(batch, move)
        structure = batch_structure(projected).digest if result.__dict__.get("structure_digest") else ""
        view = build_domain_view(_ViewInput(projected, moved["normal"], moved["vertex_normals"], moved["source_normal"], patch_to))
    except (AttributeError, _Unprojectable):
        return None
    try:
        data = encode_view(view, "" if view.failure is not None else structure_token(view))
    except ViewBytesUnsupported:
        return view, structure, keys
    _learned(result, move, splices, patch_to, keys, structure, data)
    return data, structure, keys


def _learned(result, move, splices: dict, patch_to: int, keys: list, structure: str, data: bytes) -> None:
    """Учит склейку по точному lean-переносу этого шага: подпись структуры (с прежними ключами) и токен вида, если склейка вида порта побайтно равна
    точному виду `data`, а перенос не меняет порядка ключей вершин; иначе подпись структуры отказана для этой карты."""

    from .envelope_view_bytes import native_view_bytes, relabeled_view_bytes, view_token

    before = result.__dict__.get("structure_digest")
    token = view_token(data)
    if not before or not token or splices.get(("structure", before)) is _REFUSED:
        return  # вид-отказ (без токена) ничему не учит
    native = native_view_bytes(result)
    if native is None:
        return
    ordered = [move(key) for key in keys]
    good = ordered == sorted(ordered) and relabeled_view_bytes(native, move, patch_to, token, splices) == data
    with _MAPS_LOCK:
        if len(splices) >= SPLICE_LIMIT:
            splices.clear()
            note_relabel_fallback(LEAN_SPLICE_MEMORY_CLEARED)
        splices[("structure", before)] = (structure, tuple(keys)) if good else _REFUSED
        if good:
            splices[("token", view_token(native))] = token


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
        new_labeling, move, _splices = _relabeled_once(labeling, revision_to, request_to, patch_to)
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
    "deferred_carried",
    "lean_carried",
    "relabel_result",
    "relabeled_certificate",
)
