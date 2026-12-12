"""WindowManager-owned lifecycle and caches for Envelope debug.

The controller has no module-global instance.  Blender stores one controller
on the active WindowManager as ``_cftuv_envelope_debug_session``.
"""

from __future__ import annotations

import pickle
import sys
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass
from functools import cached_property
from typing import Callable, Hashable, TYPE_CHECKING

from .envelope_chart_band import band_facts_of, policy_alpha, tightened_export
from .envelope_content_store import ContentStoreV1
from .envelope_lazy_preparation import LazyPreparationV1
from .envelope_production_result import LeanResultError
from .envelope_debug_profile import EnvelopeDebugProfileBuilderV1
from .envelope_scan_memo import ScanMemoV1
from .envelope_snapshot_check import SNAPSHOT_CHECK_COUNTERS, budget_key, refusal_reason
from .envelope_identity_held import IdentityHeldDict
from .envelope_export_input import (
    build_host_export_input,
    patch_metric_from_worker,
    replay_export_records,
)
from .envelope_metric_export import (
    EnvelopeDomainGeometryExportV1,
    EnvelopePatchMetricExportV1,
    band_key_of,
    build_envelope_domain_geometry_export,
    build_envelope_patch_metric_export,
)
from .envelope_topology_export import (
    EnvelopeTopologyExportV1,
    StageInputsMemoV1,
    build_envelope_topology_export,
    metric_law_key,
)

if TYPE_CHECKING:
    from .surface_ir import AnalysisBundle, SourceRevision


COMPILE_CONTRACT_ALPHA_INDEPENDENT = False
WINDOW_MANAGER_SESSION_ATTRIBUTE = "_cftuv_envelope_debug_session"
#: Пол предела результатов продуктового пути в сессии (вытесняется давнее по обращению): `building` (122 домена) в четыре прогона
#: при разных alpha. Сверх пола предел идёт за сценой (`production_result_limit`, CACHE_LIMITS_BY_SCENE_V1): при 512 на `cover.008`
#: (1053 домена) повторное нажатие находило 507 результатов из 1050 и считало остальные (0.50 с вместо 0.06 с).
PRODUCTION_RESULT_CACHE_LIMIT = 512
#: Предел памяти замечаний к снапшотам доменов (по давности): домены одной ревизии (сотни на `building`) в него
#: входят с запасом, а сессия с несколькими мешами не копит снапшоты без счёта. Меш крупнее предела (`cover.008`, 1051 домен)
#: растит память до числа записей кэша метрик (`_patch_metric_cache` держит те же снапшоты, и памяти сверх неё запись не стоит):
#: при пределе в 512 каждый шаг ширины проверял заново ВСЕ снапшоты, а это 1.1 с родителя до первой задачи пула. С этим законом
#: вытеснений нет (замер CACHE_LIMITS_BY_SCENE_V1: `cover.008`, нажатие, правка и десять шагов ширины - ни одного).
SNAPSHOT_ISSUES_CACHE_LIMIT = 512


@dataclass(frozen=True, slots=True)
class CompiledEnvelopeCacheKeyV1:
    """Compile-static key; intentionally excludes requested alpha."""

    source_revision_value: str
    selected_chain_use_ids: tuple[str, ...]
    policy_values: tuple[str, ...]

    @classmethod
    def from_request(cls, source_revision_value: str, request):
        def value(item) -> str:
            return str(item.value) if hasattr(item, "value") else str(item)

        return cls(
            str(source_revision_value),
            tuple(
                sorted(value(item) for item in request.selected_chain_use_ids)
            ),
            tuple(
                value(getattr(request, name))
                for name in (
                    "metric_space",
                    "angular_profile_family_id",
                    "angular_profile_selection_policy_id",
                    "max_subturn_parameter_id",
                    "max_subturn_value_id",
                    "max_subturn_exact_value",
                    "cap_policy_id",
                    "boundary_policy_id",
                    "interaction_policy_id",
                    "ownership_policy_id",
                    "material_policy_id",
                    "uv_policy_id",
                    "developable_stretch_budget",
                    "chart_reach_cap",
                )
            ),
        )


@dataclass(frozen=True, slots=True)
class QueueSessionStateV1:
    """Последний прогон движка QUEUE: чем перерисовать при смене alpha.

    Хранится сессией, а не панелью: подготовка — самая дорогая часть, и
    ползунок обязан находить её там же, где её оставила кнопка. Сцены
    неизменяемы, поэтому лёгкий путь переиспользует их как есть.
    """

    source_object_name: str
    topology_scene: object
    exact_scenes: tuple
    #: `(patch_id, patch_domain_id, ConveyorPreparationV1)` по каждому домену,
    #: дошедшему до подготовки. Домены, отказавшие раньше, сюда не попадают.
    entries: tuple
    receipts: tuple
    density: int | None


@dataclass(frozen=True, slots=True)
class _CachedMetricFailure:
    outcome: object
    message: str
    patch_domain_id: str | None

    def raise_error(self) -> None:
        from .envelope_request_export import EnvelopeHostAdapterError

        raise EnvelopeHostAdapterError(
            self.outcome,
            self.message,
            patch_domain_id=self.patch_domain_id,
        )


class _WorkerExportHooks:
    """Выгрузка снапшота доменов в воркерах пула, сквозь кэш метрики сессии.

    Три вызова склейки пула (`envelope_queue_pool`): провайдер входа выгрузки
    (`export_provider`), приём ответа воркера (`export_adopter`) и провайдер
    снапшота, который родитель зовёт в любом случае (`snapshot_provider`).
    Ответ воркера ждёт здесь своего домена и проходит кэш метрики как промах со
    сборкой: счётчики, счёт сборок и запомненный отказ те же, что у выгрузки в
    родителе.
    """

    def __init__(
        self,
        controller: EnvelopeDebugSessionController,
        topology_export: EnvelopeTopologyExportV1,
        profile: EnvelopeDebugProfileBuilderV1 | None,
        adopt_checks: bool = False,
    ) -> None:
        self._controller = controller
        self._topology_export = topology_export
        self._profile = profile
        #: Продуктовый путь читает память замечаний (`snapshot_issues`) и принимает чистую проверку воркера; отладочный не читает её,
        #: и его профиль не получает счётчиков принятия (отпечаток отладки не зависит от размещения).
        self._adopt_checks = adopt_checks
        self._adopted: dict[int, object] = {}

    def snapshot_provider(self, patch_id: int, _domain_id: str):
        topology_export = self._topology_export
        worker_result = self._adopted.pop(int(patch_id), None)
        metric = self._controller.get_patch_metric(
            topology_export,
            patch_id,
            profile=self._profile,
            build=(
                None
                if worker_result is None
                else lambda: self._adopt_worker_metric(topology_export, patch_id, worker_result)
            ),
        )
        return self._controller.get_domain_geometry(
            metric,
            profile=self._profile,
        ).snapshot

    def _adopt_worker_metric(self, topology_export, patch_id, worker_result):
        """Метрика из ответа воркера; чистая проверка его снапшота принимается в память замечаний (исход - счётчик профиля)."""

        metric = patch_metric_from_worker(topology_export, patch_id, worker_result)
        if not self._adopt_checks:
            return metric
        reason = self._controller.adopt_snapshot_check(
            metric.snapshot,
            worker_result.snapshot_check,
            revision=topology_export.source_revision_value,
            domain_id=metric.patch_domain_id,
        )
        if self._profile is not None:
            self._profile.add_counter(SNAPSHOT_CHECK_COUNTERS[reason], 1)
        return metric

    def export_provider(self, patch_id, alpha, request_id, density):
        # Метрика в кэше — выгрузка домена попадание, и воркеру её не отдают:
        # подготовки без метрики в кэше не бывает, поэтому домен с холодной
        # метрикой всегда идёт воркеру целиком.
        if self._controller.has_patch_metric(self._topology_export, patch_id):
            return None
        return build_host_export_input(
            self._topology_export,
            patch_id,
            alpha=alpha,
            request_id=request_id,
            density=density,
        )

    def export_adopter(self, patch_id, result) -> None:
        replay_export_records(self._profile, result)
        self._adopted[int(patch_id)] = result


class EnvelopeDebugSessionController:
    """Explicit SourceRevision-scoped cache owner for one WindowManager."""

    # The direct resident path owns its data in the native engine. Only the
    # Python conveyor needs these caches, each on its first use.
    @cached_property
    def _source_state_by_object(self) -> dict[Hashable, tuple[Hashable, str]]:
        return {}

    @cached_property
    def _analysis_bundle_cache(self) -> dict[tuple[Hashable, str], AnalysisBundle]:
        return {}

    @cached_property
    def _topology_export_cache(self) -> dict[str, EnvelopeTopologyExportV1]:
        return {}

    @cached_property
    def _patch_metric_cache(self) -> dict[tuple[str, str, object], EnvelopePatchMetricExportV1 | _CachedMetricFailure]:
        return {}

    @cached_property
    def _domain_geometry_cache(self) -> dict[tuple[str, str, object], EnvelopeDomainGeometryExportV1]:
        return {}

    @cached_property
    def _compiled_envelope_cache(self) -> dict[CompiledEnvelopeCacheKeyV1, object]:
        return {}

    @cached_property
    def _conveyor_preparation_cache(self) -> IdentityHeldDict:
        # Подготовка очереди alpha-НЕЗАВИСИМА (ядро доказало это побитовым
        # совпадением скелета при alpha 0.25 и 0.5), поэтому ключ её и не
        # содержит: только ревизия источника, домен и выделенные рёбра домена.
        return IdentityHeldDict()

    @cached_property
    def _stage_inputs_memo(self) -> StageInputsMemoV1:
        # Пролог продуктового прогона (сцена топологии, перечень доменов, `DecalRequestId`) по `(ревизия, выделение)`:
        # ширина, плотность и допуски его не меняют, а считался он на каждом шаге. Живёт, пока жива ревизия.
        return StageInputsMemoV1()

    @cached_property
    def _scan_memo(self) -> ScanMemoV1:
        # Входы доменов продуктового прогона по `(ревизия, выделение, политика)`: ширина меняет в них одно поле запроса.
        return ScanMemoV1()

    @cached_property
    def _band_chart_cap(self) -> dict[tuple, object]:
        # Суженная досягаемость последней разрешённой полосы домена (`None` - карта под досягаемостью запроса) по ключу
        # `(ревизия, домен, допуск, ключ полосы)`. Суженная карта зависит от alpha, а подготовка - нет по построению:
        # смена досягаемости убирает подготовки домена из кэша сессии (`_note_band_chart`).
        return {}

    @cached_property
    def _production_result_cache(self) -> OrderedDict[tuple, object]:
        # Результаты продуктового пути по доменам: функция подготовки (её ключ), alpha и
        # законов, поэтому тот же ключ даёт тот же ответ без единого покрытия. Вытеснение
        # — по давности обращения, предел - по сцене (`production_result_limit`).
        return OrderedDict()

    @cached_property
    def _content_store(self) -> ContentStoreV1:
        # Подготовки и результаты продуктового пути ПО СОДЕРЖИМОМУ домена: смена ревизии источника их не
        # сбрасывает (правка меша пересчитывает только домены, чьё содержимое изменилось), а `clear()` —
        # полный сброс — сбрасывает. Ключи и перенос на ревизию — `envelope_content_store`.
        return ContentStoreV1(on_forget=self._forget_preparation_blob)

    @cached_property
    def _content_bindings(self) -> dict[tuple, str]:
        # Ключ содержимого домена по `(ревизия, домен, выделение, плотность, допуск)`: ключ — функция входа
        # домена, а вход при этих пяти один, поэтому повторное нажатие не строит ни вход, ни ключ заново.
        # Привязка живёт, пока жива ревизия.
        return {}

    @cached_property
    def _snapshot_issues(self) -> OrderedDict[tuple[int, object], tuple[object, tuple]]:
        # Замечания проверки снапшота домена по тождеству снапшота и допуску растяжения запроса: от alpha они
        # не зависят, а запрос к снапшоту собирается на КАЖДОМ нажатии. Запись держит сам снапшот (занятое
        # тождество не уходит другому).
        return OrderedDict()

    @cached_property
    def _cache_build_counts(self) -> dict[tuple[str, object], int]:
        return {}

    def __reduce_ex__(self, protocol):
        raise TypeError("EnvelopeDebugSessionController is process-local")

    def __init__(self) -> None:
        self._queue_session: QueueSessionStateV1 | None = None
        # Наибольшее число доменов одного продуктового прогона этой ревизии (`note_sweep`): от него предел кэша результатов.
        self._sweep_domains = 0
        # SNAPSHOT_BYTE_CHECK_FIRST_PRESS_IN_BACKGROUND_V1: фоновая проверка первого нажатия (задача) и домены, чьи байты она не приняла: `{домен: (ревизия, патч, отказ)}`;
        # следующее действие отказывает их (`_scan`). Домен несёт ревизию, поэтому пометки живут, пока жива ревизия.
        self._byte_check_job = None
        self._byte_check_pending = None  # SNAPSHOT_BYTE_CHECK_LAUNCH_AFTER_BUTTON_V1: запуск, отложенный до конца кнопки (`PendingByteCheckV1`)
        self._byte_check_refusals: dict[str, tuple] = {}
        self._byte_check_lock = threading.Lock()
        # Пиклы подготовок для воркеров пула (покрытие кэшированных подготовок
        # считается в них): живут и чистятся вместе с кэшем подготовок.
        self._preparation_blobs = None
        # Развороты ручек подготовок (`live_preparation`): `[сколько, ЦП потока, стена]` за жизнь сессии.
        self._lazy_unpickled = [0, 0.0, 0.0]
        self._lazy_lock = threading.RLock()
        self._build_counts: dict[str, int] = {
            "ANALYSIS_BUNDLE": 0,
            "TOPOLOGY_EXPORT": 0,
            "PATCH_METRIC": 0,
            "DOMAIN_GEOMETRY": 0,
            "COMPILED_ENVELOPE": 0,
            "CONVEYOR_PREPARATION": 0,
        }
        self._invalidation_count = 0
        #: DRAG_FRAME_FAST_LANE_V1 (`envelope_drag_frame`): поколение того, что скан шага ширины читает у сессии (метрики, геометрии, подготовки,
        #: результаты, привязки ключей, пометки фоновой проверки, выгрузка топологии): каждая запись в них его двигает, и кадр, снятый при
        #: другом поколении, не берётся. Снятый кадр (`DragFrameCaptureV1`) либо `None`; номера патчей, чей повтор лотереи привязки кадр уже видел.
        self._generation = 0
        self.drag_frame = None
        self.width_engine = None
        self.width_engine_generation = 0
        self.drag_frame_retry_patches = frozenset()
        #: Планировщик фонового превью alpha (`envelope_alpha_preview_gp.scheduler_of`) либо `None`,
        #: пока ползунок ничего не заказывал. Его поток считает на подготовках этой сессии, поэтому
        #: любой тяжёлый синхронный путь сперва зовёт `quiesce_preview`.
        self.alpha_preview = None
        #: Живая ширина декали (`envelope_width_live`): планировщик точного пересчёта продуктового меша, запись
        #: последнего «Build Decal Mesh» (`LastProductionBuildV1`: пакет анализа, выделение, ключи, входы превью)
        #: и текущее мгновенное превью (`WidthPreviewStateV1`) либо `None`. Запись и превью — данные ревизии:
        #: смена ревизии и полный сброс их роняют.
        self.width_live = None
        self.width_build = None
        self.width_preview = None
        #: Имя источника, чью декаль сейчас адресуют инструменты ширины (активный объект, `retarget`): смена его
        #: снимает превью; запись кнопки (`width_build`) при этом остаётся, она про СВОЙ источник.
        self.width_target = None
        #: Превью МЕША ширины (`envelope_width_mesh_preview`): образец точного прогона, чья геометрия лежит в меше (с наклонами его аффинного сертификата),
        #: модель образца на экране (либо названный отказ), журнал доверия к её доменам, владение мешем
        #: (тождество, поколение и отпечаток раскладки точной записи), что меш показывает сейчас и счётчики.
        #: Всё это данные ревизии и записи кнопки: смена ревизии и полный сброс их роняют.
        #: Перетаскивание модального инструмента ширины идёт (`begin_adjust` .. `finish_adjust`): только пока оно идёт, действуют точные lean-кадры (WIDTH_REFRESH_LEAN_V1).
        self.width_drag_active = False
        #: `DragOriginV1`: что показывали перед первым точным lean-кадром перетаскивания (к этому возвращает отмена) либо `None`.
        self.width_drag_origin = None
        #: `LiveDragLogV1` (LIVE_DRAG_STREAM_V1, `envelope_width_stream`): журнал последнего перетаскивания с живым точным мешем либо `None` (настройка выключена).
        self.width_live_drag = None
        #: Идёт запись ширины подтверждения живого перетаскивания (LIVE_DRAG_NO_LINES_AFTER_CONFIRM_V1): её калбэк пишет меш без линий.
        self.width_confirm_live = False
        self.width_drag_event = None  # (идентичность перетаскивания, номер перемены ширины)
        self.width_confirm_event = None  # только на время единственной записи RNA
        self.width_resume = None  # вытесненное подтверждение на случай отмены следующего перетаскивания
        #: `(ширина, сдвиг)` кадра события руки, который ещё не записан (LIVE_DRAG_WRITE_COALESCED_V1: пишет таймер, один раз на такт главного цикла) либо `None`.
        self.width_frame_pending = None
        #: GPU_AFFINE_DRAG_V1 (`envelope_width_gpu_drag`): перетаскивание идёт с настройкой «GPU affine drag» и что поставлено на объект декали (`GpuRigV1`) либо `None`.
        self.width_gpu_drag = False
        self.width_gpu_rig = None
        #: LIVE_DRAG_COHERENT_V1: перетаскивание идёт с настройкой «Coherent drag» (от начала инструмента до записи ширины подтверждения): кадр двигает каждый домен.
        self.width_coherent_drag = False
        #: `SourceCheckV1`: отпечаток массивов меша источника и отпечаток ревизии, что полный путь дал для него (`envelope_source_check`): шаг ширины не обходит bmesh, пока байты те же.
        self.width_source_check = None
        self.reset_width_mesh_preview()

    def reset_width_mesh_preview(self) -> None:
        """Образцы, модель, журнал доверия, владение мешем и состояние кадра превью меша забыты (ревизия сменилась, сессия сброшена, файл загружен)."""

        self.width_playback = self.width_playback_stats = None
        self.width_displayed = None
        self.width_model = None
        self.width_model_refusal = None
        self.width_trust = None
        #: `IncrementalStateV1` (WIDTH_REFRESH_INCREMENTAL_V1): сколько инкрементальных тактов прошло с последней полной сверки образца на экране и когда она была; `None` - сверки нет (полный такт).
        self.width_incremental = None
        self.width_mesh_owner = None
        self.width_layout_generation = 0
        self.width_mesh_preview = None
        self.width_preview_log = None
        #: LIVE_DRAG_COHERENT_V1 (`envelope_width_mesh_preview.coherent_now`): наклоны связного кадра модели на экране, наклоны конечной разности доменов без сертификата и их запас прежних образцов.
        self.width_coherent = None
        self.width_coherent_finite = None
        self.width_coherent_prior = None

    def _preview_schedulers(self) -> tuple:
        return tuple(item for item in (self.alpha_preview, self.width_live) if item is not None)

    def _restore_cancelled_commit(self, request) -> None:
        """A policy change or another Build retired the COMMIT before its timer could settle."""

        engine = self.width_engine
        if request is None or self.width_drag_active or getattr(engine, "committed", None) is None:
            return
        from .envelope_production_result import REFRESH_COMMIT
        from .envelope_width_live import _checked_objects
        from .envelope_width_mesh_preview import restore_committed

        target = request.payload
        if getattr(target, "destination", None) is None or target.grade != REFRESH_COMMIT:
            return
        if engine.released or engine.native.generation != self.width_engine_generation:
            return
        owner = self.width_mesh_owner
        if owner is None or owner.sample is not self.width_displayed or owner.generation != self.width_layout_generation:
            return
        try:
            # Validate the identities bound at confirmation, using its original policy.
            _checked_objects(self, target)
        except (ReferenceError, RuntimeError, ValueError):
            return
        restore_committed(self)

    def quiesce_preview(self, reason: str, *, restore: bool = True) -> None:
        """Останавливает фоновые счёты (превью alpha и живая ширина) и ждёт конца их потоков (перед кнопкой)."""

        request = getattr(self.width_live, "latest_request", None) if restore else None
        for scheduler in self._preview_schedulers():
            scheduler.quiesce(reason)
        self._restore_cancelled_commit(request)

    def supersede_preview(self, reason: str, *, restore: bool = False) -> None:
        """Снимает заказы превью и просит потоки остановиться, не дожидаясь (калбэки свойств)."""

        request = getattr(self.width_live, "latest_request", None) if restore else None
        for scheduler in self._preview_schedulers():
            scheduler.supersede(reason)
        self._restore_cancelled_commit(request)

    @property
    def build_counts(self) -> dict[str, int]:
        return dict(self._build_counts)

    @property
    def invalidation_count(self) -> int:
        return self._invalidation_count

    @property
    def generation(self) -> int:
        """DRAG_FRAME_FAST_LANE_V1: поколение кэшей, которые читает скан (растёт на каждой их записи)."""

        return self._generation

    def _moved(self) -> None:
        self._generation += 1

    def production_result_keys(self) -> tuple:
        """Ключи кэша результатов (DRAG_FRAME_FAST_LANE_V1: какие ширины кадр отдаёт полному пути); давность не трогается."""

        return tuple(self._production_result_cache)

    @property
    def queue_session(self) -> QueueSessionStateV1 | None:
        return self._queue_session

    @property
    def content_store(self) -> ContentStoreV1:
        return self._content_store

    @property
    def byte_check_job(self):
        """Последняя фоновая проверка первого нажатия (`envelope_byte_check_background.ByteCheckJobV1`) либо `None`."""

        return self._byte_check_job

    def start_byte_check_job(self, job) -> None:
        """Сессия знает новую задачу фоновой проверки; прежняя, если ещё идёт, остановлена (задача одна)."""

        with self._byte_check_lock:
            previous, self._byte_check_job = self._byte_check_job, job
        if previous is not None and previous is not job:
            previous.stop.set()

    def scan_is_order_free(self, run) -> bool:
        """Решение сканирования по домену не зависит ни от какого другого домена (SCAN_BEHIND_THE_POOL_V1): в сессии нет ни метрик, ни подготовок, ни результатов, ни привязок ключей, ни записей хранилища, ни пометок фона, ни записей сборки этого прогона.

        Тогда каждый домен холодный с лёгким входом выгрузки, и порядок обхода доменов ничего не меняет. Любая запись в любом из этих мест - обход по порядку, как прежде.
        """

        from .envelope_scan_memo import request_alpha, scan_key

        if (
            self._patch_metric_cache
            or self._conveyor_preparation_cache
            or self._production_result_cache
            or self._content_bindings
            or self._byte_check_refusals
            or len(self._content_store)
        ):
            return False
        alpha = request_alpha(run.alpha)
        key = None if alpha is None else scan_key(run)
        records = None if key is None else self._scan_memo.records_of(key)
        return not records

    def hold_byte_check_launch(self, pending) -> None:
        """Прогон отдал запуск фоновой проверки сессии: он стартует после хвоста кнопки (`launch_pending_byte_check`); прежний нестартовавший запуск назван оборванным."""

        with self._byte_check_lock:
            previous, self._byte_check_pending = self._byte_check_pending, pending
        if previous is not None and previous is not pending:
            previous.abandon("a newer press replaced the launch before it started")

    def launch_pending_byte_check(self):
        """Запуск, который ждёт конца кнопки, стартует (задача фоновой проверки либо `None`: ждущего нет, или отложенного нет, или пул не умеет шагов). Второй вызов ничего не делает."""

        with self._byte_check_lock:
            pending, self._byte_check_pending = self._byte_check_pending, None
        return None if pending is None else pending.start()

    def refuse_byte_checked_domain(self, job, violation) -> None:
        """Фон нашёл домен, чьи байты не прошли круг кодека: следующее действие отказывает его тем же исходом хоста, что отказала бы проверка на нажатии."""

        from .envelope_host_outcomes import EnvelopeDebugHostOutcome
        from .envelope_production_scan import released
        from .envelope_request_export import EnvelopeHostAdapterError

        patch_id, content_key = job.domains.get(violation.domain_id, (None, None))
        error = released(EnvelopeHostAdapterError(EnvelopeDebugHostOutcome(violation.outcome_name), violation.message, patch_domain_id=violation.patch_domain_id))
        with self._byte_check_lock:
            if self._byte_check_job is not job:
                return  # задачу сменили либо сессию сбросили: пометка про прежнюю ревизию
            self._byte_check_refusals[violation.domain_id] = (job.revision, patch_id, error)
            self._moved()
        if content_key is not None:
            self._content_store.forget(content_key)

    def byte_check_refusal(self, domain_id: str):
        """Отказ домена, помеченный фоновой проверкой, либо `None`."""

        found = self._byte_check_refusals.get(domain_id)
        return None if found is None else found[2]

    def byte_check_refused_patches(self, revision: str) -> frozenset:
        """Номера патчей ревизии, чьи домены помечены фоновой проверкой (для подмножества инкрементального такта)."""

        return frozenset(patch for rev, patch, _error in tuple(self._byte_check_refusals.values()) if rev == revision and patch is not None)

    def _drop_byte_check(self) -> None:
        with self._byte_check_lock:
            job, self._byte_check_job = self._byte_check_job, None
            pending, self._byte_check_pending = self._byte_check_pending, None
            self._byte_check_refusals.clear()
            self._moved()
        if job is not None:
            job.stop.set()
        if pending is not None:
            pending.abandon("the session was reset before the launch")

    @property
    def stage_inputs_memo(self) -> StageInputsMemoV1:
        return self._stage_inputs_memo

    @property
    def scan_memo(self) -> ScanMemoV1:
        return self._scan_memo

    def content_binding(self, binding: tuple) -> str | None:
        return self._content_bindings.get(binding)

    def bind_content_key(self, binding: tuple, key: str) -> None:
        self._content_bindings[binding] = key
        self._moved()

    def _forget_preparation_blob(self, prepared) -> None:
        """Пикл подготовки уходит, когда её не держит ни хранилище по содержимому (его предел вытесняет записи), ни кэш подготовок сессии.

        Хранилище вызывает это на каждой вытесненной записи, но подготовку может держать кэш подготовок: `cover.008` (1051 домен)
        вытесняет из 256 записей хранилища три четверти доменов, и первый шаг ширины перепикливал их все (~6 с родителя).
        """

        cache = vars(self).get("_conveyor_preparation_cache")
        if self._preparation_blobs is not None and (cache is None or not cache.holds(prepared)):
            self._preparation_blobs.discard(prepared)

    @property
    def preparation_blobs(self):
        if self._preparation_blobs is None:
            from .envelope_queue_pool import PreparationBlobsV1

            self._preparation_blobs = PreparationBlobsV1()
        return self._preparation_blobs

    def snapshot_issues(self, snapshot, stretch_budget=None) -> tuple:
        """`validate_analysis_snapshot(snapshot, developable_stretch_budget=...)`: один раз на объект снапшота
        и допуск растяжения за сессию (замечания зависят от допуска, как и сам запрос; `stretch_budget` —
        любое число с `numerator`/`denominator`, `None` — допуск самого снапшота)."""

        budget = budget_key(stretch_budget)
        key = (id(snapshot), budget)
        known = self._snapshot_issues.get(key)
        if known is None or known[0] is not snapshot:
            from .envelope_request_export import _load_kernel

            kernel, _ = _load_kernel(sympy_module=False)
            known = self._remember_snapshot_issues(
                key, snapshot, tuple(kernel.validate_analysis_snapshot(snapshot, developable_stretch_budget=budget))
            )
        else:
            self._snapshot_issues.move_to_end(key)
        return known[1]

    def _remember_snapshot_issues(self, key, snapshot, issues) -> tuple:
        known = (snapshot, issues)
        self._snapshot_issues[key] = known
        limit = max(SNAPSHOT_ISSUES_CACHE_LIMIT, len(self._patch_metric_cache))
        while len(self._snapshot_issues) > limit:
            self._snapshot_issues.popitem(last=False)
        return known

    def adopt_snapshot_check(self, snapshot, clean, *, revision: str, domain_id: str) -> str:
        """Чистая проверка, которую воркер сделал снапшоту, - в память замечаний вместо второй такой же (`envelope_snapshot_check`).

        `""` - принята: запись `(снапшот, допуск воркера) -> ()` ложится туда, куда легла бы проверка родителя, и ровно тем же
        значением (`snapshot_issues` читает её как свою). Иначе имя причины, и снапшот проверяется как раньше.
        """

        reason = refusal_reason(snapshot, clean, revision=revision, domain_id=domain_id)
        if not reason:
            self._remember_snapshot_issues((id(snapshot), clean.budget), snapshot, ())
        return reason

    def slider_coverage_pool(self, workers: int, profile):
        """Пул покрытия для ползунка alpha либо `None`: тогда считает родитель.

        Пул берётся только живой, уже поднятый кнопкой на ЭТО число воркеров:
        старт воркеров посреди перетаскивания стоил бы секунд.
        """

        from .envelope_worker_python import transport_available

        if not transport_available():
            return None
        from .envelope_domain_pool import peek_domain_pool
        from .envelope_queue_pool import SliderCoveragePool

        pool = peek_domain_pool(workers)
        if pool is None:
            return None
        return SliderCoveragePool(pool, self.preparation_blobs, profile)

    def clear(self) -> None:
        """Полный сброс сессии: кэши ревизии, хранилище по содержимому, пиклы подготовок и память сертификата вложения ядра.

        Память сертификата (`cftuv_envelope._embedding`) ключуется ЗНАЧЕНИЯМИ входа и потому смену ревизии источника
        переживает, как хранилище по содержимому; полный сброс забывает и её (ядро могло и не загружаться - тогда ей нечего).
        """

        self.quiesce_preview("session cleared", restore=False)
        self._drop_revision_scoped()
        store = vars(self).get("_content_store")
        if store is not None:
            store.clear()
        if self._preparation_blobs is not None:
            self._preparation_blobs.clear()
        embedding = sys.modules.get("cftuv_envelope._embedding")
        if embedding is not None:
            embedding.clear_embedding_memo()

    def _drop_revision_scoped(self) -> None:
        from .envelope_engine_session import release_engine

        release_engine(self)
        # Read the instance directly so resetting a resident session never
        # calls a cache factory. Keep existing objects alive for their users.
        for name in (
            "_source_state_by_object", "_analysis_bundle_cache", "_topology_export_cache",
            "_patch_metric_cache", "_domain_geometry_cache", "_compiled_envelope_cache",
            "_conveyor_preparation_cache", "_band_chart_cap", "_production_result_cache",
            "_stage_inputs_memo", "_scan_memo", "_snapshot_issues", "_content_bindings",
        ):
            cache = vars(self).get(name)
            if cache is not None:
                cache.clear()
        self._sweep_domains = 0
        self._queue_session = None
        self._drop_byte_check()
        self.width_build = None
        self.width_preview = None
        self.width_target = None
        self.width_drag_active = False
        self.width_drag_origin = None
        self.width_live_drag = None
        self.width_confirm_live = False
        self.width_drag_event = self.width_confirm_event = None
        self.width_resume = None
        self.width_frame_pending = None
        self.width_gpu_drag = False
        self.width_gpu_rig = None  # остаток на объекте (если был) снимают запись файла, загрузка и начало следующего перетаскивания (`GPU_DRAG_REMOVED_*`)
        self.width_coherent_drag = False
        self.width_source_check = None
        self.reset_width_mesh_preview()
        self._invalidation_count += 1
        self.drag_frame = None
        self.drag_frame_retry_patches = frozenset()
        self._moved()

    def _invalidate_revision_scoped(self) -> None:
        """Смена ревизии источника: кэши ревизии сброшены, хранилище по содержимому и его пиклы живут."""

        self.quiesce_preview("session cleared", restore=False)  # поток превью читает подготовки сессии: стоп и ожидание, как и при полном сбросе
        self._drop_revision_scoped()
        if self._preparation_blobs is not None:
            store = vars(self).get("_content_store")
            if store is None:
                self._preparation_blobs.clear()
            else:
                self._preparation_blobs.retain(store.holds)

    def _prepare_source(
        self,
        source_object_key: Hashable,
        source_data_key: Hashable,
        source_revision_value: str,
        profile: EnvelopeDebugProfileBuilderV1 | None,
    ) -> None:
        state = (source_data_key, source_revision_value)
        previous = self._source_state_by_object.get(source_object_key)
        if previous is not None and previous != state:
            self._invalidate_revision_scoped()
            if profile is not None:
                profile.set_counter("SESSION_CACHE_INVALIDATED", 1)
        self._source_state_by_object[source_object_key] = state
        if profile is not None:
            profile.set_counter(
                "SESSION_CACHE_INVALIDATION_COUNT",
                self._invalidation_count,
            )

    def _record_cache(
        self,
        profile: EnvelopeDebugProfileBuilderV1 | None,
        layer: str,
        hit: bool,
        *,
        patch_domain_id: str | None = None,
        cache_key: object | None = None,
    ) -> None:
        if profile is None:
            return
        profile.set_counter(
            f"{layer}_CACHE_HIT",
            int(hit),
            patch_domain_id,
        )
        profile.set_counter(
            f"{layer}_CACHE_MISS",
            int(not hit),
            patch_domain_id,
        )
        profile.set_counter(
            f"{layer}_BUILD_COUNT",
            self._cache_build_counts.get(
                (layer, cache_key),
                self._build_counts[layer],
            ),
            patch_domain_id,
        )

    @staticmethod
    def _revision_value(source_revision: SourceRevision) -> str:
        """Ключ состояния источника для кэшей сессии: ревизия И политика лестницы кривизны.

        Метрика домена зависит от политики лестницы хоста, а ревизия источника — нет, поэтому
        ключ без политики отдавал бы метрику, построенную при другой политике. Здесь политика
        только ключ кэша (смена состояния сбрасывает все кэши); идентичности внутри снапшота
        выводятся из ревизии источника сами и этой надстройки не видят.
        """

        from . import envelope_request_export as export_module

        policy = export_module.HOST_CURVATURE_LADDER_POLICY.value
        return f"{export_module._revision_value(source_revision)}|curvature-ladder:{policy}"

    def get_analysis_bundle(
        self,
        source_object_key: Hashable,
        source_data_key: Hashable,
        source_revision: SourceRevision,
        build: Callable[[], AnalysisBundle],
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
    ) -> AnalysisBundle:
        revision = self._revision_value(source_revision)
        self._prepare_source(
            source_object_key,
            source_data_key,
            revision,
            profile,
        )
        key = (source_object_key, revision)
        cached = self._analysis_bundle_cache.get(key)
        if cached is not None:
            if profile is not None:
                with profile.measure("ANALYSIS_BUNDLE"):
                    pass
            self._record_cache(
                profile,
                "ANALYSIS_BUNDLE",
                True,
                cache_key=key,
            )
            return cached
        if profile is None:
            bundle = build()
        else:
            with profile.measure("ANALYSIS_BUNDLE"):
                bundle = build()
        if (
            str(bundle.source_revision.source_name)
            != str(source_revision.source_name)
            or str(bundle.source_revision.digest) != str(source_revision.digest)
        ):
            raise ValueError(
                "analysis builder returned a different SourceRevision"
            )
        self._analysis_bundle_cache[key] = bundle
        self._build_counts["ANALYSIS_BUNDLE"] += 1
        self._cache_build_counts[("ANALYSIS_BUNDLE", key)] = (
            self._cache_build_counts.get(("ANALYSIS_BUNDLE", key), 0) + 1
        )
        self._record_cache(
            profile,
            "ANALYSIS_BUNDLE",
            False,
            cache_key=key,
        )
        return bundle

    def get_topology_export(
        self,
        analysis_bundle: AnalysisBundle,
        source_object_key: Hashable,
        source_data_key: Hashable,
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
    ) -> EnvelopeTopologyExportV1:
        revision = self._revision_value(analysis_bundle.source_revision)
        self._prepare_source(
            source_object_key,
            source_data_key,
            revision,
            profile,
        )
        cached = self._topology_export_cache.get(revision)
        if cached is not None:
            self._record_cache(
                profile,
                "TOPOLOGY_EXPORT",
                True,
                cache_key=revision,
            )
            return cached
        if profile is None:
            export = build_envelope_topology_export(analysis_bundle)
        else:
            with profile.measure("TOPOLOGY_EXPORT"):
                export = build_envelope_topology_export(
                    analysis_bundle,
                    profile=profile,
                )
        self._topology_export_cache[revision] = export
        self._moved()
        self._build_counts["TOPOLOGY_EXPORT"] += 1
        self._cache_build_counts[("TOPOLOGY_EXPORT", revision)] = (
            self._cache_build_counts.get(
                ("TOPOLOGY_EXPORT", revision),
                0,
            )
            + 1
        )
        self._record_cache(
            profile,
            "TOPOLOGY_EXPORT",
            False,
            cache_key=revision,
        )
        return export

    def has_patch_metric(
        self,
        topology_export: EnvelopeTopologyExportV1,
        patch_id: int,
    ) -> bool:
        """Есть ли метрика патча в кэше. Счётчиков не пишет: это вопрос, не сборка."""

        domain_id = topology_export.patch_domain_id_by_patch[int(patch_id)]
        key = (topology_export.source_revision_value, domain_id, topology_export.developable_stretch_budget) + metric_law_key(topology_export)
        return key in self._patch_metric_cache

    @staticmethod
    def _patch_metric_key(topology_export: EnvelopeTopologyExportV1, domain_id: str) -> tuple:
        return (topology_export.source_revision_value, domain_id, topology_export.developable_stretch_budget) + metric_law_key(topology_export)

    @staticmethod
    def _domain_geometry_key(metric_export: EnvelopePatchMetricExportV1) -> tuple:
        band = () if metric_export.band_key is None else (metric_export.band_key,)
        return (metric_export.source_revision_value, metric_export.patch_domain_id, metric_export.developable_stretch_budget) + band + metric_law_key(metric_export)

    def peek_domain_snapshot(self, topology_export: EnvelopeTopologyExportV1, patch_id: int):
        """Снапшот домена патча, когда `get_patch_metric` и `get_domain_geometry` ОБА отдали бы его из кэша (метрика целого патча, не запомненный отказ), иначе `None`.

        Ничего не строит, счётчиков не пишет и ничего не бросает - как эти два вызова на попадании без профиля (SCAN_REUSED_ENTRY_WITHOUT_BACKEND_BLOCK_V1: так скан берёт вход домена из записи сборки).
        """

        export = topology_export.without_chart_band()
        domain_id = export.patch_domain_id_by_patch.get(int(patch_id))
        metric = None if domain_id is None else self._patch_metric_cache.get(self._patch_metric_key(export, domain_id))
        if metric is None or isinstance(metric, _CachedMetricFailure):
            return None
        geometry = self._domain_geometry_cache.get(self._domain_geometry_key(metric))
        return None if geometry is None else geometry.snapshot

    def get_patch_metric(
        self,
        topology_export: EnvelopeTopologyExportV1,
        patch_id: int,
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
        build: Callable[[], EnvelopePatchMetricExportV1] | None = None,
    ) -> EnvelopePatchMetricExportV1:
        """Метрика патча: целого (кэш не зависит от выделения), а после её именованного отказа - полоса.

        Полоса вокруг выбранных цепей строится ТОЛЬКО когда политика полосы названа (`topology_export.chart_band`) и
        целый патч не развернулся по причине из триггеров лестницы; её кэш ключуется выделением и досягаемостью, поэтому
        смена выделения не пересобирает метрики целых патчей. Воркеры пула полос не строят: их отказ целого патча
        (`build`) разрешает родитель.
        """

        from .envelope_chart_band import band_trigger_host_outcomes
        from .envelope_request_export import EnvelopeHostAdapterError

        try:
            return self._whole_patch_metric(
                topology_export.without_chart_band(), patch_id, profile=profile, build=build
            )
        except EnvelopeHostAdapterError as refused:
            if topology_export.chart_band is None or refused.outcome not in band_trigger_host_outcomes():
                raise
            return self._band_patch_metric(topology_export, patch_id, profile=profile)

    def _band_patch_metric(
        self,
        topology_export: EnvelopeTopologyExportV1,
        patch_id: int,
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
    ) -> EnvelopePatchMetricExportV1:
        """Метрика-полоса патча из кэша либо собранная; отказ полосы запоминается так же, как отказ целого патча.

        Карта под досягаемостью запроса может отказать швом разреза кольца либо растяжением, хотя декали нужна лишь её
        собственная досягаемость `alpha * (1 + b)`: тогда полоса пересобирается ОДИН раз под ней (`tightened_export`,
        `CHART_REACH_TIGHTENED_FOR_SEAM`), со своим ключом кэша - точной досягаемостью. Отказ суженной карты остаётся
        названным отказом, второй попытки нет. Отказ карты запроса от alpha не зависит и кэшируется один раз.
        """

        cached = self._cached_band_metric(topology_export, patch_id, profile)
        narrow = None
        if isinstance(cached, _CachedMetricFailure):
            narrow = tightened_export(topology_export, cached.outcome)
            if narrow is not None:
                note = (
                    f"[tightened: reach cap {float(topology_export.chart_band.reach_cap):.6g} m -> "
                    f"{float(narrow.chart_band.tightened_reach_cap):.6g} m after {getattr(cached.outcome, 'value', cached.outcome)}] "
                )
                cached = self._cached_band_metric(narrow, patch_id, profile, note=note)
        self._note_band_chart(topology_export, patch_id, None if narrow is None else narrow.chart_band.tightened_reach_cap)
        if isinstance(cached, _CachedMetricFailure):
            cached.raise_error()
        return cached

    def _cached_band_metric(
        self,
        topology_export: EnvelopeTopologyExportV1,
        patch_id: int,
        profile: EnvelopeDebugProfileBuilderV1 | None,
        *,
        note: str = "",
    ):
        """Метрика-полоса либо запомненный отказ под ключом полосы экспорта (`note` - приставка к тексту отказа)."""

        from .envelope_request_export import EnvelopeHostAdapterError

        domain_id = topology_export.patch_domain_id_by_patch[int(patch_id)]
        band_key = band_key_of(topology_export, patch_id)
        key = (topology_export.source_revision_value, domain_id, topology_export.developable_stretch_budget, band_key) + metric_law_key(topology_export)
        cached = self._patch_metric_cache.get(key)
        if cached is None:
            try:
                cached = build_envelope_patch_metric_export(topology_export, patch_id, profile=profile)
            except EnvelopeHostAdapterError as exc:
                cached = _CachedMetricFailure(exc.outcome, note + str(exc), exc.patch_domain_id)
            self._patch_metric_cache[key] = cached
            self._moved()
            self._build_counts["PATCH_METRIC"] += 1
            self._cache_build_counts[("PATCH_METRIC", key)] = self._cache_build_counts.get(("PATCH_METRIC", key), 0) + 1
            self._record_cache(profile, "PATCH_METRIC", False, patch_domain_id=domain_id, cache_key=key)
        else:
            self._record_cache(profile, "PATCH_METRIC", True, patch_domain_id=domain_id, cache_key=key)
        return cached

    def _note_band_chart(self, topology_export: EnvelopeTopologyExportV1, patch_id: int, cap) -> None:
        """Суженная досягаемость карты домена изменилась (alpha сменилась) - подготовки домена в кэше сессии устарели.

        Подготовка очереди alpha-независима по построению, но у суженной карты носитель - функция alpha, и подготовка на
        карте прежней досягаемости не отдаётся: её убирают здесь, до того как кто-либо за ней обратится (карту домена
        разрешают раньше подготовки в каждом пути). Первая запись ничего не убирает: подготовок до неё не было.
        """

        revision = topology_export.source_revision_value
        domain_id = topology_export.patch_domain_id_by_patch[int(patch_id)]
        key = (revision, domain_id, topology_export.developable_stretch_budget, band_key_of(topology_export, patch_id)) + metric_law_key(topology_export)
        known = self._band_chart_cap.get(key, cap)
        self._band_chart_cap[key] = cap
        if known == cap:
            return
        for stale in [item for item in self._conveyor_preparation_cache if item[0] == revision and item[1] == domain_id]:
            prepared = self._conveyor_preparation_cache.pop(stale)
            self._moved()
            if not self._content_store.holds(prepared):
                self._forget_preparation_blob(prepared)

    def _whole_patch_metric(
        self,
        topology_export: EnvelopeTopologyExportV1,
        patch_id: int,
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
        build: Callable[[], EnvelopePatchMetricExportV1] | None = None,
    ) -> EnvelopePatchMetricExportV1:
        """Метрика целого патча из кэша либо собранная и запомненная.

        `build` — готовая выгрузка, которую сделал воркер пула (либо её отказ:
        она поднимает `EnvelopeHostAdapterError`). Она проходит кэш как промах со
        сборкой: счётчики, счёт сборок и запомненный отказ те же, что у выгрузки
        в родителе.
        """

        domain_id = topology_export.patch_domain_id_by_patch[int(patch_id)]
        key = self._patch_metric_key(topology_export, domain_id)
        cached = self._patch_metric_cache.get(key)
        if cached is not None:
            self._record_cache(
                profile,
                "PATCH_METRIC",
                True,
                patch_domain_id=domain_id,
                cache_key=key,
            )
            if isinstance(cached, _CachedMetricFailure):
                cached.raise_error()
            return cached
        try:
            metric = (
                build()
                if build is not None
                else build_envelope_patch_metric_export(
                    topology_export,
                    patch_id,
                    profile=profile,
                )
            )
        except Exception as exc:
            from .envelope_request_export import EnvelopeHostAdapterError

            self._build_counts["PATCH_METRIC"] += 1
            self._cache_build_counts[("PATCH_METRIC", key)] = (
                self._cache_build_counts.get(
                    ("PATCH_METRIC", key),
                    0,
                )
                + 1
            )
            self._record_cache(
                profile,
                "PATCH_METRIC",
                False,
                patch_domain_id=domain_id,
                cache_key=key,
            )
            if isinstance(exc, EnvelopeHostAdapterError):
                self._patch_metric_cache[key] = _CachedMetricFailure(
                    exc.outcome,
                    str(exc),
                    exc.patch_domain_id,
                )
                self._moved()
            raise
        self._patch_metric_cache[key] = metric
        self._moved()
        self._build_counts["PATCH_METRIC"] += 1
        self._cache_build_counts[("PATCH_METRIC", key)] = (
            self._cache_build_counts.get(("PATCH_METRIC", key), 0) + 1
        )
        self._record_cache(
            profile,
            "PATCH_METRIC",
            False,
            patch_domain_id=domain_id,
            cache_key=key,
        )
        return metric

    def get_domain_geometry(
        self,
        metric_export: EnvelopePatchMetricExportV1,
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
    ) -> EnvelopeDomainGeometryExportV1:
        key = self._domain_geometry_key(metric_export)
        cached = self._domain_geometry_cache.get(key)
        if cached is not None:
            self._record_cache(
                profile,
                "DOMAIN_GEOMETRY",
                True,
                patch_domain_id=metric_export.patch_domain_id,
                cache_key=key,
            )
            return cached
        geometry = build_envelope_domain_geometry_export(
            metric_export,
            profile=profile,
        )
        self._domain_geometry_cache[key] = geometry
        self._moved()
        self._build_counts["DOMAIN_GEOMETRY"] += 1
        self._cache_build_counts[("DOMAIN_GEOMETRY", key)] = (
            self._cache_build_counts.get(("DOMAIN_GEOMETRY", key), 0) + 1
        )
        self._record_cache(
            profile,
            "DOMAIN_GEOMETRY",
            False,
            patch_domain_id=metric_export.patch_domain_id,
            cache_key=key,
        )
        return geometry

    @staticmethod
    def _preparation_key(
        source_revision_value: str,
        patch_domain_id: str,
        selected_edge_ids: frozenset[int],
        request,
        skeleton_id: str | None = None,
        grid_scale_law: str | None = None,
    ):
        """Ключ подготовки: ревизия, домен, выделение, подпись политики запроса и ИДЕНТИЧНОСТЬ СТАДИИ СКЕЛЕТА.

        `grid_scale_law` - закон выбора масштаба решётки, под которым построен снапшот подготовки (`None`: умолчание ядра, ключ прежний). Подготовка
        повторной попытки после отказа лотереи привязки (`SOURCE_SNAP_PLANE_PRESERVED_RETRY_V1`) строится на ДРУГОМ снапшоте при том же запросе, и
        без этого элемента легла бы под ключ обычной (а обычная - под её ключ): кэш отдал бы не ту.

        Скелет считается в подготовке, и подготовка, построенная Python, не читается как построенная Rust (и наоборот; пересобранное колесо — другая идентичность):
        пятый элемент ключа — `skeleton_identity_of` (`PYTHON` | `NATIVE:<native_build_id()>`). Без `skeleton_id` берётся идентичность умолчания стадии
        (отладочный путь стадию не заказывает). Покрытие и резка в подготовке не считаются, поэтому их бэкенд в ключе подготовки не нужен.
        """

        from .envelope_kernel_backend import skeleton_identity_of
        from .envelope_request_policy import envelope_request_policy_signature

        return (
            str(source_revision_value),
            str(patch_domain_id),
            frozenset(int(item) for item in selected_edge_ids),
            envelope_request_policy_signature(request),
            skeleton_identity_of() if skeleton_id is None else str(skeleton_id),
        ) + (() if grid_scale_law is None else (("grid_scale_law", str(grid_scale_law)),))

    def live_preparation(self, item):
        """Живая подготовка: ручка (`LazyPreparationV1`) разворачивается из пикла ОДИН раз и заменяется объектом везде, где её держит сессия.

        Другое (живой объект, `None`) возвращается как есть. Разворот идёт под замком сессии: поток превью и главный поток не развернут одну
        ручку дважды и не оставят два объекта одной подготовки. Цена разворота копится в `lazy_unpickled`.
        """

        if type(item) is not LazyPreparationV1:
            return item
        with self._lazy_lock:
            if item.live is None:
                cpu, wall = time.thread_time(), time.perf_counter()
                live = pickle.loads(item.blob)
                cache_key = item.cache_key
                if cache_key is not None and self._conveyor_preparation_cache.get(cache_key) is item:
                    self._conveyor_preparation_cache[cache_key] = live
                    self._moved()
                self._content_store.replace_preparation(item, live)
                if item.tick is None and item.wire is not None:  # TICK_DOMAIN_NATIVE_V1: the domain's tick side outlives the handle
                    from .envelope_tick_domain import side_of

                    side_of(item)  # THREAD-1a2: one side per handle, set under the tick's lock (the frame's tick may set it too)
                blobs = self.preparation_blobs if item.tick is not None else self._preparation_blobs
                if blobs is not None:
                    blobs.adopt(live, item.blob, item.key, item.tick)
                    blobs.discard(item)
                item.live = live
                self._lazy_unpickled[0] += 1
                self._lazy_unpickled[1] += time.thread_time() - cpu
                self._lazy_unpickled[2] += time.perf_counter() - wall
            return item.live

    def preparation_facts(self, item) -> tuple | None:
        """Факты карт-полос снапшота подготовки (`band_facts_of`): у ручки - присланные воркером, иначе по снапшоту живой подготовки.

        `None` - снапшота нет: подготовка отказала раньше геометрического контекста (`DOMAIN_GEOMETRY_REFUSED`), и фактов у неё нет.
        """

        if type(item) is LazyPreparationV1 and item.facts is not None:
            return item.facts
        context = self.live_preparation(item).context
        return None if context is None else band_facts_of(context.snapshot)

    @property
    def lazy_unpickled(self) -> tuple:
        """`(сколько ручек развёрнуто, секунды ЦП потока, секунды стены)` за жизнь сессии: цена, которую родитель платит за живые подготовки."""

        return tuple(self._lazy_unpickled)

    def peek_conveyor_item_by_key(self, key: tuple):
        """Подготовка из кэша по готовому ключу (`_preparation_key`) КАК ЕСТЬ - живой объект либо ручка (`LazyPreparationV1`), либо `None`: вопрос, счётчиков не пишет."""

        return self._conveyor_preparation_cache.get(key)

    def peek_conveyor_item(
        self,
        source_revision_value: str,
        patch_domain_id: str,
        selected_edge_ids: frozenset[int],
        request,
        *,
        skeleton_id: str | None = None,
        grid_scale_law: str | None = None,
    ):
        """`peek_conveyor_preparation`, но подготовка КАК ЕСТЬ (ручка не разворачивается): ею пользуется продуктовый путь, которому пикла достаточно."""

        return self.peek_conveyor_item_by_key(
            self._preparation_key(
                source_revision_value, patch_domain_id, selected_edge_ids, request, skeleton_id, grid_scale_law
            )
        )

    def peek_conveyor_preparation(
        self,
        source_revision_value: str,
        patch_domain_id: str,
        selected_edge_ids: frozenset[int],
        request,
        *,
        skeleton_id: str | None = None,
        grid_scale_law: str | None = None,
    ):
        """Живая подготовка из кэша либо `None`. Счётчиков не пишет: это вопрос.

        Попадание записывает `get_conveyor_preparation` — когда домен принят.
        """

        return self.live_preparation(
            self.peek_conveyor_item(
                source_revision_value,
                patch_domain_id,
                selected_edge_ids,
                request,
                skeleton_id=skeleton_id,
                grid_scale_law=grid_scale_law,
            )
        )

    def get_conveyor_preparation(
        self,
        source_revision_value: str,
        patch_domain_id: str,
        selected_edge_ids: frozenset[int],
        request,
        build,
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
        skeleton_id: str | None = None,
        grid_scale_law: str | None = None,
    ):
        """Живая подготовка очереди из кэша либо построенная и запомненная (`get_conveyor_item`, ручка разворачивается)."""

        return self.live_preparation(
            self.get_conveyor_item(
                source_revision_value,
                patch_domain_id,
                selected_edge_ids,
                request,
                build,
                profile=profile,
                skeleton_id=skeleton_id,
                grid_scale_law=grid_scale_law,
            )
        )

    def get_conveyor_item(
        self,
        source_revision_value: str,
        patch_domain_id: str,
        selected_edge_ids: frozenset[int],
        request,
        build,
        *,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
        skeleton_id: str | None = None,
        grid_scale_law: str | None = None,
    ):
        """Подготовка очереди из кэша либо построенная и запомненная, КАК ЕСТЬ: живой объект либо ручка (`LazyPreparationV1`, ответ воркера).

        Ключ не содержит alpha намеренно, но содержит каноническую подпись
        angular policy: геометрия подготовки зависит от плотности веера. Он несёт и идентичность
        стадии скелета (`skeleton_id`, см. `_preparation_key`): подготовки Python и Rust не смешиваются.
        """

        key = self._preparation_key(
            source_revision_value,
            patch_domain_id,
            selected_edge_ids,
            request,
            skeleton_id,
            grid_scale_law,
        )
        cached = self._conveyor_preparation_cache.get(key)
        if cached is not None:
            self._record_cache(
                profile,
                "CONVEYOR_PREPARATION",
                True,
                patch_domain_id=patch_domain_id,
                cache_key=key,
            )
            return cached
        prepared = build()
        if type(prepared) is LazyPreparationV1:
            prepared.cache_key = key
        self._conveyor_preparation_cache[key] = prepared
        self._moved()
        self._build_counts["CONVEYOR_PREPARATION"] += 1
        self._cache_build_counts[("CONVEYOR_PREPARATION", key)] = (
            self._cache_build_counts.get(("CONVEYOR_PREPARATION", key), 0) + 1
        )
        self._record_cache(
            profile,
            "CONVEYOR_PREPARATION",
            False,
            patch_domain_id=patch_domain_id,
            cache_key=key,
        )
        return prepared

    def worker_export_hooks(
        self,
        topology_export: EnvelopeTopologyExportV1,
        profile: EnvelopeDebugProfileBuilderV1 | None,
    ) -> _WorkerExportHooks:
        """Выгрузка домена в воркерах пула сквозь кэш метрики этой сессии (продуктовый путь: принимает и чистую проверку снапшота воркером)."""

        return _WorkerExportHooks(self, topology_export, profile, adopt_checks=True)

    def production_result_key(
        self,
        source_revision_value: str,
        patch_domain_id: str,
        selected_edge_ids: frozenset[int],
        request,
        *laws: Hashable,
        skeleton_id: str | None = None,
        grid_scale_law: str | None = None,
    ) -> tuple:
        """Ключ результата продуктового пути: ключ подготовки и всё, что вне её.

        Подготовка alpha-независима и от законов материализации не зависит, а
        результат домена — функция подготовки, alpha и этих законов (`laws`: alpha
        текстом, закон UV, закон топологии, закон подъёма). Числа воркеров и размещения
        в ключе нет намеренно: размещение не меняет ответ.
        """

        return (
            self._preparation_key(
                source_revision_value,
                patch_domain_id,
                selected_edge_ids,
                request,
                skeleton_id,
                grid_scale_law,
            ),
            *laws,
        )

    def peek_production_result(self, key: tuple):
        """Результат домена под ключом либо `None`; обращение освежает давность."""

        found = self._production_result_cache.get(key)
        if found is not None:
            self._production_result_cache.move_to_end(key)
        return found

    def remember_production_result(self, key: tuple, result) -> None:
        if getattr(result, "lean", False):
            raise LeanResultError("a lean result (WIDTH_REFRESH_LEAN_V1) is not stored in the result cache: it would answer a later full lookup without a batch")
        cache = self._production_result_cache
        cache[key] = result
        cache.move_to_end(key)
        self._moved()
        limit = self.production_result_limit
        while len(cache) > limit:
            cache.popitem(last=False)

    def note_sweep(self, domains: int) -> None:
        """Прогон этой ревизии считает `domains` доменов: пределы кэша результатов (CACHE_LIMITS_BY_SCENE_V1) и хранилища по содержимому (CONTENT_STORE_BY_SCENE_V1) не меньше полутора таких прогонов."""

        self._sweep_domains = max(self._sweep_domains, int(domains))
        self._content_store.size_for(domains)

    @property
    def production_result_limit(self) -> int:
        """`max(PRODUCTION_RESULT_CACHE_LIMIT, ceil(1.5 * доменов наибольшего прогона ревизии))`: повторное нажатие находит весь прогон, а не его последнюю часть."""

        return max(PRODUCTION_RESULT_CACHE_LIMIT, -(-3 * self._sweep_domains // 2))

    @property
    def production_result_count(self) -> int:
        return len(self._production_result_cache)

    def remember_queue_session(self, state: QueueSessionStateV1) -> None:
        self._queue_session = state

    def invalidate_queue_session(self) -> None:
        """Сбрасывает только warm redraw, сохраняя правильно ключённые кэши."""

        self.supersede_preview("warm session dropped", restore=True)
        self._queue_session = None

    def evaluate_staged(
        self,
        analysis_bundle: AnalysisBundle,
        selected_physical_edge_ids: frozenset[int],
        alpha: float,
        *,
        source_object_key: Hashable,
        source_data_key: Hashable,
        profile: EnvelopeDebugProfileBuilderV1 | None = None,
        engine: str = "LEGACY",
        density,
        workers: int = 0,
        developable_stretch_budget=None,
        chart_reach_cap=None, silhouette_uv_slide=None,
    ):
        from .envelope_queue_export import (
            ENVELOPE_DEBUG_ENGINE_QUEUE,
            evaluate_envelope_queue_staged,
        )
        from .envelope_request_export import (
            evaluate_envelope_debug_staged as _evaluate,
        )

        self.quiesce_preview("Envelope debug build")
        topology_export = self.get_topology_export(
            analysis_bundle,
            source_object_key,
            source_data_key,
            profile=profile,
        ).with_developable_stretch_budget(developable_stretch_budget).with_silhouette_uv_slide(
            silhouette_uv_slide
        ).with_chart_band(chart_reach_cap, selected_physical_edge_ids, policy_alpha(alpha))
        if profile is not None:
            profile.set_counter(
                "COMPILED_ENVELOPE_CACHE_ENABLED",
                int(COMPILE_CONTRACT_ALPHA_INDEPENDENT),
            )
            profile.set_counter(
                "COMPILED_ENVELOPE_CACHE_BYPASS_ALPHA_DEPENDENT",
                int(not COMPILE_CONTRACT_ALPHA_INDEPENDENT),
            )
            profile.set_counter(
                "COMPILED_ENVELOPE_BUILD_COUNT",
                self._build_counts["COMPILED_ENVELOPE"],
            )

        hooks = _WorkerExportHooks(self, topology_export, profile)
        snapshot_provider = hooks.snapshot_provider

        if str(engine) != ENVELOPE_DEBUG_ENGINE_QUEUE:
            return _evaluate(
                analysis_bundle,
                selected_physical_edge_ids,
                alpha,
                profile=profile,
                topology_export=topology_export,
                domain_snapshot_provider=snapshot_provider,
                density=density,
            )

        revision = topology_export.source_revision_value

        def preparation_provider(
            _patch_id,
            domain_id,
            selected_edges,
            snapshot,
            request,
        ):
            from cftuv_envelope.wavefront import prepare_conveyor

            return self.get_conveyor_preparation(
                revision,
                domain_id,
                selected_edges,
                request,
                lambda: prepare_conveyor(snapshot, request),
                profile=profile,
            )

        def cached_preparation(domain_id, selected_edges, request):
            return self.peek_conveyor_preparation(
                revision, domain_id, selected_edges, request
            )

        def preparation_adopter(
            _patch_id,
            domain_id,
            selected_edges,
            request,
            prepared,
        ):
            # Подготовка воркера входит в кэш тем же путём, что и собранная
            # здесь: промах со сборкой, счётчики и ключ те же.
            return self.get_conveyor_preparation(
                revision,
                domain_id,
                selected_edges,
                request,
                lambda: prepared,
                profile=profile,
            )

        return evaluate_envelope_queue_staged(
            analysis_bundle,
            selected_physical_edge_ids,
            alpha,
            profile=profile,
            topology_export=topology_export,
            domain_snapshot_provider=snapshot_provider,
            preparation_provider=preparation_provider,
            domain_pool=_diagnostic_pool(workers, profile),
            cached_preparation=cached_preparation,
            preparation_blobs=self.preparation_blobs,
            preparation_adopter=preparation_adopter,
            export_provider=hooks.export_provider,
            export_adopter=hooks.export_adopter,
            density=density,
        )


def _diagnostic_pool(workers, profile):
    from .envelope_worker_python import read_worker_python, transport_available

    if transport_available():
        from .envelope_domain_pool import get_domain_pool

        return get_domain_pool(workers, read_worker_python())
    if int(workers) >= 2:
        from .envelope_queue_export import POOL_UNAVAILABLE

        if profile is not None:
            profile.set_counter(POOL_UNAVAILABLE, 1)
        print("[CFTUV][Debug] DIAGNOSTIC_TRANSPORT_UNAVAILABLE: running sequentially", flush=True)
    return None


def remember_queue_session(
    controller: EnvelopeDebugSessionController,
    source_name: str,
    topology_scene,
    exact_scenes,
    evaluation,
    *,
    density,
):
    """Запомнить подготовки очереди, чтобы ползунок нашёл их тёплыми.

    `None` — очередь не считалась (движок LEGACY либо ни один домен до
    подготовки не дошёл), и рисовать её слои нечем.
    """

    from .envelope_queue_export import build_queue_scene
    from .envelope_request_policy import normalize_envelope_fan_density

    queue_domains = evaluation.queue_domains
    if not queue_domains:
        return None
    controller.remember_queue_session(
        QueueSessionStateV1(
            str(source_name),
            topology_scene,
            tuple(exact_scenes),
            tuple(
                (item.patch_id, item.patch_domain_id, item.preparation)
                for item in queue_domains
                if item.preparation is not None
            ),
            evaluation.receipts,
            normalize_envelope_fan_density(density),
        )
    )
    return build_queue_scene(queue_domains)


def evaluate_envelope_debug_staged(
    analysis_bundle: AnalysisBundle,
    selected_physical_edge_ids: frozenset[int],
    alpha: float,
    *,
    profile: EnvelopeDebugProfileBuilderV1 | None = None,
    controller: EnvelopeDebugSessionController | None = None,
    source_object_key: Hashable | None = None,
    source_data_key: Hashable | None = None,
    engine: str = "LEGACY",
    density=None,
    workers: int = 0,
    developable_stretch_budget=None,
    chart_reach_cap=None,
    silhouette_uv_slide=None,
):
    """Compatibility entry point with optional persistent session reuse.

    `workers` (>= 2) включает пул доменов движка QUEUE. Он работает только с
    сессией: кэш подготовок, который пул обходит и пополняет, живёт в
    контроллере, поэтому без `controller` параметр ничего не меняет.
    """

    if controller is None:
        from .envelope_queue_export import (
            ENVELOPE_DEBUG_ENGINE_QUEUE,
            evaluate_envelope_queue_staged,
        )
        from .envelope_request_export import (
            evaluate_envelope_debug_staged as _evaluate,
        )

        topology_export = build_envelope_topology_export(
            analysis_bundle,
            profile=profile,
        ).with_developable_stretch_budget(developable_stretch_budget).with_silhouette_uv_slide(
            silhouette_uv_slide
        ).with_chart_band(chart_reach_cap, selected_physical_edge_ids)
        run = (
            evaluate_envelope_queue_staged
            if str(engine) == ENVELOPE_DEBUG_ENGINE_QUEUE
            else _evaluate
        )
        return run(
            analysis_bundle,
            selected_physical_edge_ids,
            alpha,
            profile=profile,
            topology_export=topology_export,
            density=density,
        )
    if source_object_key is None or source_data_key is None:
        raise ValueError(
            "persistent Envelope debug session requires source object/data keys"
        )
    return controller.evaluate_staged(
        analysis_bundle,
        selected_physical_edge_ids,
        alpha,
        source_object_key=source_object_key,
        source_data_key=source_data_key,
        profile=profile,
        engine=engine,
        density=density,
        workers=workers,
        developable_stretch_budget=developable_stretch_budget,
        chart_reach_cap=chart_reach_cap,
        silhouette_uv_slide=silhouette_uv_slide,
    )


class _WindowManagerSessionAttribute:
    """Blender RNA-compatible runtime attribute descriptor."""

    def __init__(self) -> None:
        self._controllers: dict[int, EnvelopeDebugSessionController] = {}

    def __get__(self, instance, _owner):
        if instance is None:
            return self
        return self._controllers.get(int(instance.as_pointer()))

    def __set__(self, instance, value) -> None:
        if not isinstance(value, EnvelopeDebugSessionController):
            raise TypeError(
                "WindowManager Envelope session must be "
                "EnvelopeDebugSessionController"
            )
        self._controllers[int(instance.as_pointer())] = value

    def __delete__(self, instance) -> None:
        controller = self._controllers.pop(
            int(instance.as_pointer()),
            None,
        )
        if controller is not None:
            controller.clear()

    def clear_all(self) -> None:
        for controller in self._controllers.values():
            controller.clear()
        self._controllers.clear()

    def forget_width_state(self) -> None:
        """Загрузка файла: запись кнопки и превью живой ширины говорят про сцену, которой больше нет.

        Контроллер окна переживает загрузку (ключ — указатель окна, он может повториться), а имя источника
        в новом файле может совпасть: устаревшее превью нарисовалось бы на чужом объекте.
        """

        from .envelope_engine_session import release_engine

        for controller in self._controllers.values():
            controller.quiesce_preview("file loaded", restore=False)
            release_engine(controller)
            controller.width_build = None
            controller.width_preview = None
            controller.width_target = None
            controller.reset_width_mesh_preview()


def register_window_manager_session_attribute() -> None:
    """Install the runtime descriptor; no controller is module-global."""

    import bpy
    from .envelope_production_operator import register_production_operator
    from .envelope_worker_python import install_worker_python_preference

    install_worker_python_preference()
    register_production_operator()
    existing = getattr(
        bpy.types.WindowManager,
        WINDOW_MANAGER_SESSION_ATTRIBUTE,
        None,
    )
    if existing is not None and hasattr(existing, "clear_all"):
        existing.clear_all()
    setattr(
        bpy.types.WindowManager,
        WINDOW_MANAGER_SESSION_ATTRIBUTE,
        _WindowManagerSessionAttribute(),
    )


def shutdown_domain_pool() -> None:
    """Stop workers only if this add-on instance has loaded the pool."""

    pool = sys.modules.get(f"{__package__}.envelope_domain_pool")
    if pool is not None:
        pool.shutdown_domain_pool()


def unregister_window_manager_session_attribute() -> None:
    # Воркеры пула — подпроцессы: снятие аддона обязано их остановить. Первым
    # делом и до `import bpy`: `operators.unregister` зовёт это же ПЕРЕД чисткой
    # GP, а здесь — ещё раз, идемпотентно, если вызвали только эту функцию.
    shutdown_domain_pool()
    import bpy
    from .envelope_production_operator import unregister_production_operator

    unregister_production_operator()
    existing = getattr(
        bpy.types.WindowManager,
        WINDOW_MANAGER_SESSION_ATTRIBUTE,
        None,
    )
    if existing is not None and hasattr(existing, "clear_all"):
        existing.clear_all()
    if hasattr(bpy.types.WindowManager, WINDOW_MANAGER_SESSION_ATTRIBUTE):
        delattr(
            bpy.types.WindowManager,
            WINDOW_MANAGER_SESSION_ATTRIBUTE,
        )


__all__ = (
    "COMPILE_CONTRACT_ALPHA_INDEPENDENT",
    "CompiledEnvelopeCacheKeyV1",
    "EnvelopeDebugSessionController",
    "QueueSessionStateV1",
    "WINDOW_MANAGER_SESSION_ATTRIBUTE",
    "evaluate_envelope_debug_staged",
    "register_window_manager_session_attribute",
    "remember_queue_session",
    "shutdown_domain_pool",
    "unregister_window_manager_session_attribute",
)
