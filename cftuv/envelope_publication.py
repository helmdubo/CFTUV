"""Публикация кэшей полного COMMIT только после записи меша."""

from dataclasses import replace

from .envelope_content_store import ContentStoreV1
from .envelope_lazy_preparation import canonical
from .envelope_production_result import LeanResultError, ProductionCancelled


class PublicationJournal:
    """Одноразовый журнал. Незавершённый, отменённый или сброшенный прогон публиковать нельзя."""

    def __init__(self):
        self._started = False
        self._pending = None
        self.generation = None

    def begin(self, controller, bundle, object_key, data_key):
        if self._started:
            raise RuntimeError("a publication journal belongs to one COMMIT")
        self._started = True
        # get_topology_export сбрасывает всю сессию при смене ревизии. Фон не может начать такой сброс.
        known = controller._source_state_by_object.get(object_key)
        if known is not None and known != (data_key, controller._revision_value(bundle.source_revision)):
            raise ProductionCancelled("unpublished COMMIT belongs to another source revision")
        self._invalidation = controller.invalidation_count

    def stage(self, controller):
        return _StagedResults(controller)

    def seal(self, run):
        self.generation = run.controller.generation
        self._pending = (run.controller, run.cancel, self._invalidation, run.journal.operations)

    def publish(self):
        if self._pending is None:
            raise RuntimeError("no completed COMMIT to publish")
        (controller, cancel, invalidation, operations), self._pending = self._pending, None
        if controller.invalidation_count != invalidation or cancel is not None and cancel.is_set():
            raise ProductionCancelled("unpublished COMMIT was superseded")
        for method, args in operations:
            method(*args)


def result_caches(run):
    return getattr(run, "journal", None) or run.controller


class _StagedResults:
    """Локальные индексы нужны и для чтения. Попадания двигают LRU, повторы видят записи первого прохода."""

    def __init__(self, controller):
        self.controller = controller
        self.operations = []
        self.content_store = _StagedContent(controller.content_store, self.operations)
        self._cache = controller._production_result_cache.copy()
        self._bindings = {}

    def content_binding(self, binding):
        if binding in self._bindings:
            return self._bindings[binding]
        return self.controller.content_binding(binding)

    def bind_content_key(self, binding, key):
        self._bindings[binding] = key
        self.operations.append((self.controller.bind_content_key, (binding, key)))

    def peek_production_result(self, key):
        result = self._cache.get(key)
        if result is not None:
            self._cache.move_to_end(key)
            self.operations.append((self.controller.peek_production_result, (key,)))
        return result

    def remember_production_result(self, key, result):
        if result.lean:
            raise LeanResultError("a lean result cannot be published")
        self._cache[key] = result
        self._cache.move_to_end(key)
        while len(self._cache) > self.controller.production_result_limit:
            self._cache.popitem(last=False)
        self.operations.append((self.controller.remember_production_result, (key, result)))


class _StagedContent(ContentStoreV1):
    """Те же правила слотов и вытеснения. Копируются только индексы, вытеснение не снимает пиклы сессии."""

    def __init__(self, source, operations):
        super().__init__()
        self._source = source
        self._operations = operations
        self._scene = source._scene
        self._entries.update((k, replace(v, results=v.results.copy())) for k, v in source._entries.items())
        self._recent = source._recent.copy()
        self._by_preparation = source._by_preparation.copy()
        self._result_ids = source._result_ids.copy()

    def key_of(self, prepared):
        held = super().key_of(prepared)
        if held is not None:
            return held
        # Развёрнутая за время расчёта ручка уже заменена в сессии, а здесь ещё лежит в исходной записи.
        live = self._source.key_of(prepared)
        if live is not None:
            entry = self._entries.get(live[0])
            if entry is not None and canonical(entry.prepared) is canonical(prepared):
                return live[0], entry
        return None

    def find(self, key):
        entry = super().find(key)
        if entry is not None:
            self._operations.append((self._source.find, (key,)))
        return entry

    def result(self, key, slot):
        result = super().result(key, slot)
        if result is not None:
            self._operations.append((self._source.result, (key, slot)))
        return result

    def forget(self, key):
        super().forget(key)
        self._operations.append((self._source.forget, (key,)))

    def register_preparation(self, key, prepared, labeling):
        entry = super().register_preparation(key, prepared, labeling)
        self._operations.append((self._source.register_preparation, (key, prepared, labeling)))
        return entry

    def register_result(self, key, slot, result):
        super().register_result(key, slot, result)
        self._operations.append((self._source.register_result, (key, slot, result)))
