"""Шим нативного ускорителя: ЕДИНСТВЕННЫЙ импортёр расширения `cftuv_native._core` (правило — `tests/test_architecture.py`).

Шим переводит объекты ядра в буферы целой операции и воспроизводит её побочные эффекты (бюджет точной работы, память
канонизации), как их воспроизводит попадание `clip_memo`. Тихого отката на Python здесь нет: нет расширения — `ImportError`.

Потоки: каждый публичный метод `CostMirror` идёт под ОДНОЙ процессной блокировкой `cost.NATIVE_LOCK` (синхронизация памяти, нативная операция, журнал, статьи и
счётчики — целиком): продукт зовёт `coverage_at` из потока предпросмотра alpha и из главного, а таблицы памяти и сессия — состояние процесса.

Три части:

* числа (`run_number_ops`): сценарий операций в ОДНОМ вызове, только для сверки с эталоном;
* целые операции: `coverage_at` (`wavefront.coverage._coverage_at`, с разбиениями, которые нативная сессия переводит один раз), `clip_geometry`
  (`materialize.clip.clip_geometry`: подъём плоскости переводится один раз, результат строится из Rust, нормали смещения пишутся в плоскость) и `build_skeleton`
  (`wavefront.skeleton.build_skeleton`: полигон читается из объектов Python, `SkeletonV1` строится из Rust, статьи бюджета и строка `superlevel` пишутся в бюджет; контракт — `skeleton_op.py`);
  все сверены с ОДНОЙ версией эталона и отказываются по имени, если дерево ядра ушло от неё (`pin`, `native_status`, `NativePortStale`);
* стоимость (`default_mirror`, `new_mirror`, `sign`, `divided_by`, ...): долгоживущая нативная сессия владеет зеркалом памяти
  канонизации, а `cost.CostMirror` держит зеркало равным настоящим таблицам Python до вызова и применяет журнал изменений
  к ним после (бюджет, `SIGN_COUNTS`, `UNBUDGETED_WORK`, исключения). Подробности — в `cost.py`.

Четвёртая целая операция — `snap_embedding_certificate` (`_embedding._compute_source_snap_embedding_certificate`: чистый лист без состояния, бюджета и памяти; контракт — `embedding_op.py`): отказ порта — `NativePortUnsupported` ДО вычисления,
исключение эталона (`ValueError`) поднимается с его текстом.

Пятая целая операция — `effective_alpha_contacts` (`reference.boundary._native_contacts`: предфильтр «контактов нет» и точный лист контактов ОДНОЙ пары опорный отрезок — отрезок границы; кадр источника
переводится один раз, пара идёт по четырём текстам; чистый лист без состояния; контракт — `effective_alpha_op.py`): пару, которую порт не несёт, он отказывает по имени ДО вычисления (`NativePortUnsupported`),
и её считает эталон со своими счётами и своим резервным путём через sympy.

Шестая целая операция — `snapshot_check` (проверка снапшота анализа, которую воркер EXPORT делает дважды на домен: `validate_analysis_snapshot` и `validate_reference_geometry_payload`; контракт — `snapshot_check_op.py`):
ЧИСТО ИЛИ ОТКАЗ. Расширение либо доказывает, что валидаторы Python не нашли бы ничего, и возвращает свидетельство (с приращениями счётчиков, которые эти валидаторы оставили бы), либо отказывает по имени ДО любого
эффекта (`NativePortUnsupported`), и вызывающий гонит валидаторы Python как раньше: отказ с его текстом выдаёт эталон, а не порт.

Седьмая целая операция — `frame` (допуск плоской рамки домена на выгрузке: первая ступень `planar_metric.build_rational_affine_planar_metric` на источнике, привязанном к решётке, — точная плоскость, окно шага, перебор масштабов, канонический репер;
контракт — `frame_op.py`): ПРИНЯТЬ ИЛИ ОТКАЗАТЬ. Расширение либо строит `RationalAffinePlanarMetricV2`, который построил бы Python, либо отказывает по имени ДО любого эффекта (`NativePortUnsupported`): околоплоская проекция, развёртка
кривого патча и полосы, отказы с их текстом и исключения — это эталон, а не порт.

`radical_v2_eval` — не стадия продукта, а ВОЗМОЖНОСТЬ расширения (`native_status()["radical_v2"]`, закрепление `reference/radical_v2.py`): программа операций над `RadicalSumV2` (`native/cftuv-radical`, побитовое
зеркало эталона S2 — цены, отказы, тексты, провода) для сверки с эталоном и замеров; хост её не зовёт, потребитель появится с переносом ядра плотности на Rust. Контракт программы — `tools/native_radical_v2_corpus.py`.

Отказ целой операции бывает двух видов (`NATIVE_REFUSALS`, `cost.ORACLE_STATUSES`). Исход ЭТАЛОНА (`MaterializationRefusal`, `ExactCanonicalizationWorkBudgetExhausted`,
`OverflowError`, `ValueError`, `ZeroDivisionError`, `KeyError`, ...) оставляет частичные эффекты ровно так, как их оставляет исключение Python. Отказ ПОРТА
(`NativePortStale`, `NativeUnsupportedPython`, `NativePortUnsupported` — в том числе поздний, посреди вычисления —, `NativeDivisionDiverged`) оставляет ВСЁ видимое из
Python состояние, как оно было до вызова: статьи бюджета, `SIGN_COUNTS`, `UNBUDGETED_WORK`, четыре таблицы памяти с порядком, `plane._normal_by_position`, `store`,
`traces`. Вызывающий вправе запустить эталон на тех же бюджете, плоскости и таблицах и получить исход и состояние чистого прогона эталона.

Личность сборки: `native_build_id()` — содержательный отпечаток (sha256) нативного кода, шима и эталона, против которого собрано колесо, устойчивый к перелинковке (`buildid.py`).
Совпадение вшитого отпечатка эталона с установленным деревом ядра — целый вердикт пинов быстрого пути продукта (`pin.certified`, PIN_REFERENCE_CERTIFIED_V1).

Доступ к слотам (`Fraction`, `SqrtSumV1`, `FaceCoverageV1`, `LocalPoint3V1`): по смещению, найденному пробой настоящего экземпляра, либо по протоколу атрибутов. Режим читается ОДИН раз при импорте
расширения из `CFTUV_NATIVE_SLOTS`: `auto` (умолчание: смещение там, где проба подтвердила раскладку, иначе протокол атрибутов), `raw` (только смещение; раскладка, которую проба не подтвердила, —
названный отказ при привязке классов, а не тихий откат) и `attr` (только протокол атрибутов, проб нет); неизвестное значение — названный отказ импорта. `slot_mode()` называет режим процесса,
`slot_counters()` — какой путь слотов реально прошёл вызов (тест принудительного режима доказывает, что режим сработал, а не предполагает это).
"""

from __future__ import annotations

from . import _core, chain_station_op, codec, cost, density_op, effective_alpha_op, embedding_op, frame_op, host_oracle, lazy_batch, materialize_hot_op, materialize_w1_op, pin, snapshot_check_op, tick_pin

__all__ = (
    "CostMirror",
    "NATIVE_REFUSALS",
    "NativeDivisionDiverged",
    "NativePortStale",
    "NativePortUnsupported",
    "NativeUnsupportedPython",
    "apply_silhouette",
    "assemble_batch",
    "canonical_json_bytes",
    "instantiate",
    "key_slopes",
    "build_skeleton",
    "build_domain_topology_v1",
    "compile_domain_sources_v1",
    "DOMAIN_SOURCE_PLAN_SCHEMA",
    "DOMAIN_PREPARATION_SCHEMA",
    "REGION_BRIDGE_SCHEMA",
    "FACE_PARTITION_SCHEMA",
    "prepare_retry_faces",
    "EVALUATION_GEOMETRY_SCHEMA",
    "SUPPORT_DIRECTIONS_SCHEMA",
    "ANGULAR_FAN_SCHEMA",
    "BINDING_REASONS_SCHEMA",
    "binding_lift_oracle_unchanged",
    "ARRIVAL_LAWS_SCHEMA",
    "RESOLVE_ALPHAS_SCHEMA",
    "resolve_alphas_oracle_unchanged",
    "resolve_alphas_unit_covector",
    "TEMPLATE_RECORD_SCHEMA",
    "recorded_template",
    "coverage_serial",
    "CERTIFICATE_FLAT_SCHEMA",
    "CERTIFICATE_SURFACE_MEMO_SCHEMA",
    "STRAIGHT_UV_SCHEMA",
    "straight_uv",
    "SHAPED_TAIL_SCHEMA",
    "BATCH_HANDLE_SCHEMA",
    "TAIL_READERS_SCHEMA",
    "shaped_tail",
    "shaped_tail_verdict",
    "FACT_SLOPES_SCHEMA",
    "fact_slopes",
    "EVENT_TABLE_SCHEMA",
    "event_table",
    "COVERED_REGIONS_SCHEMA",
    "covered_regions",
    "STATION_FLOWS_SCHEMA",
    "station_flows",
    "STATION_RADICALS_SCHEMA",
    "RESIDENT_FAN_SCHEMA",
    "DENSITY_BINDINGS_SCHEMA",
    "density_bindings_oracle_unchanged",
    "synthetic_principal_fan",
    "DENSITY_TURN_SCHEMA",
    "density_turn_certified",
    "density_turn_oracle_unchanged",
    "DENSITY_CORNER_SCHEMA",
    "prepare_domain_sources_v1",
    "bind_domain_partitions",
    "domain_coverage_scope",
    "chain_station_plans",
    "clip_geometry",
    "clip_seam_run",
    "clip_seam_table",
    "coverage_at",
    "default_mirror",
    "reset_exact_memory",
    "set_w1_table_limit",
    "density_compute",
    "density_compute_candidate",
    "density_compute_with_memo",
    "density_compute_with_memo_candidate",
    "DensityNativeInternalErrorV1",
    "divide_with_prime_universe",
    "divided_by",
    "effective_alpha_contacts",
    "exact_mesh",
    "angular_compute",
    "angular_patch",
    "warm_angular",
    "warm_chain_station",
    "frame_metric",
    "frame_raw_layouts",
    "canonical_triangles",
    "last_w1_timings",
    "lift_vertices",
    "surface_vertex_facts",
    "unfold_u",
    "source_lift",
    "warm_materialize_hot",
    "last_snapshot_check_timings",
    "last_frame_timings",
    "int_round_trip",
    "last_clip_timings",
    "last_coverage_timings",
    "last_skeleton_timings",
    "native_build_id",
    "native_build_parts",
    "native_status",
    "native_version",
    "new_clip_seam_session",
    "new_skeleton_seam_session",
    "new_mirror",
    "number_op_table",
    "oracle_statuses",
    "prime_support",
    "prime_universe_remembered",
    "radical",
    "radicals",
    "radical_sum",
    "radical_v2_eval",
    "reset_slot_counters",
    "run_number_ops",
    "sign",
    "snap_embedding_certificate",
    "skeleton_oracle_statuses",
    "skeleton_seam_run",
    "skeleton_seam_table",
    "slot_counters",
    "slot_mode",
    "mesh_assemble",
    "mesh_cross_seams",
    "mesh_half_edges",
    "mesh_off_plane",
    "mesh_reports",
    "mesh_splice_rebuilt",
    "preview_model_build",
    "preview_deviation_errors",
    "preview_sample_rows",
    "SAMPLE_ROWS_SCHEMA",
    "rebase_view_bytes",
    "REBASE_VIEWS_SCHEMA",
    "domain_view_bytes",
    "batch_checks",
    "mesh_splice_weld",
    "mesh_weld",
    "graph_pack",
    "graph_unpack",
    "graph_facts",
    "snapshot_pack",
    "content_key_digest",
    "CONTENT_KEY_NATIVE_SCHEMA",
    "GRAPH_FACTS_SCHEMA",
    "snapshot_check",
    "snapshot_check_raw_layouts",
    "warm_snapshot_check",
    "warm_frame",
    "squarefree_split",
    "tree_digest",
    "tree_reference_digest",
)

CostMirror = cost.CostMirror
DOMAIN_SOURCE_PLAN_SCHEMA = getattr(_core, "DOMAIN_SOURCE_PLAN_SCHEMA", 0)
NativePortStale = pin.NativePortStale
NativePortUnsupported = pin.NativePortUnsupported


EVALUATION_GEOMETRY_SCHEMA = getattr(_core, "EVALUATION_GEOMETRY_SCHEMA", 0)
DENSITY_CORNER_SCHEMA = getattr(_core, "DENSITY_CORNER_SCHEMA", 0)
pack_cold_reply_v1 = getattr(_core, "pack_cold_reply_v1", None)
unpack_cold_reply_v1 = getattr(_core, "unpack_cold_reply_v1", None)
# PREPARED_DOMAIN_WIRE_V1: the prepared domain as a `cftuv-prepared` wire Rust reads with no Python object (`envelope_prepared_wire`); an older wheel answers 0
# and the parent keeps the pickle only.
PREPARED_WIRE_SCHEMA = getattr(_core, "PREPARED_WIRE_SCHEMA", 0)
PreparedWire = getattr(_core, "PreparedWire", None)
prepared_wire_encode_v1 = getattr(_core, "prepared_wire_encode_v1", None)
# PREPARED_WIRE_REFUSAL_V1: the wire of a preparation PREPARE refused (its outcome and detail), and what a wire carries read back
prepared_wire_refusal_encode_v1 = getattr(_core, "prepared_wire_refusal_encode_v1", None)
prepared_wire_refusal_decode_v1 = getattr(_core, "prepared_wire_refusal_decode_v1", None)
prepared_wire_decode_v1 = getattr(_core, "prepared_wire_decode_v1", None)
prepared_wire_decode_all_v1 = getattr(_core, "prepared_wire_decode_all_v1", None)
# PREPARED_DOMAIN_WIRE_MATERIALIZE_V1: the tick's admission judges over an admission row and the names they read (test seams; the product never calls them)
tick_admit_v1 = getattr(_core, "tick_admit_v1", None)
tick_admit_known_values = getattr(_core, "tick_admit_known_values", None)
tick_opposition_judge_v1 = getattr(_core, "tick_opposition_judge_v1", None)  # OPPOSITION_FACTS_ON_WIRE_V1: the opposition judge over the writer's facts (test seam)
# TICK_DOMAIN_NATIVE_V1: one domain's drag tick as one crossing over its wire (`cftuv-tick`, host shim `envelope_tick_domain`); an older wheel answers 0 and the
# reference ticks every domain.
TICK_DOMAIN_SCHEMA = getattr(_core, "TICK_DOMAIN_SCHEMA", 0)
TickDomain = getattr(_core, "TickDomain", None)
ENGINE_SESSION_SCHEMA = getattr(_core, "ENGINE_SESSION_SCHEMA", 0)
EngineSessionV1 = getattr(_core, "EngineSessionV1", None)
PlaybackV1 = getattr(_core, "PlaybackV1", None)
bevel_faces_v1 = getattr(_core, "bevel_faces_v1", None)
strip_groups_v1 = getattr(_core, "strip_groups_v1", None)
corner_plan_v1 = getattr(_core, "corner_plan_v1", None)
CommitRecordV1 = getattr(_core, "CommitRecordV1", None)
tick_domain_open_v1 = getattr(_core, "tick_domain_open_v1", None)
tick_domain_known_values = getattr(_core, "tick_domain_known_values", None)
# TICK_BATCH_THREADS_V1: the ticks of every domain of a frame as one crossing on a pool of threads (`envelope_tick_domain.tick_frame`); an older wheel answers 0
# and every domain is ticked as before.
TICK_BATCH_SCHEMA = getattr(_core, "TICK_BATCH_SCHEMA", 0)
tick_batch_v1 = getattr(_core, "tick_batch_v1", None)
tick_commit_batch_v1 = getattr(_core, "tick_commit_batch_v1", None)
tick_coverage_batch_v1 = getattr(_core, "tick_coverage_batch_v1", None)
# THREAD-1a2 (schema 2): the run's cancel flag the batch reads without the GIL, and the run's policy declined before anything is opened
TickCancelV1 = getattr(_core, "TickCancelV1", None)
tick_policy_decline_v1 = getattr(_core, "tick_policy_decline_v1", None)
# TICK_CERTIFICATE_ORDER_V1: whether the tick reads the drag certificate as ordered in this process (`parametric_enabled()`'s switch); `None` on an older wheel
tick_certificate_ordered_v1 = getattr(_core, "tick_certificate_ordered_v1", None)
# TICK_CERTIFICATE_FLAT_V1: the order the tick reads, `(ordered, stepped, slope_memo, verify)` of the reference's four switches; `None` on an older wheel
tick_certificate_order_v1 = getattr(_core, "tick_certificate_order_v1", None)
# TICK_ANSWERS_KEPT_V1 (THREAD-1b, slice 1b-2): a frame's tick answers kept in Rust under the frame's tag (`tick_batch_v1(frame=...)`); an older wheel
# answers 0 and the batch answers bytes, as before.
TICK_FRAME_SCHEMA = getattr(_core, "TICK_FRAME_SCHEMA", 0)
TickFrameV1 = getattr(_core, "TickFrameV1", None)
TickAnswerV1 = getattr(_core, "TickAnswerV1", None)
# TICK_SETTLE_NATIVE_V1 (DRAG-FULL, part 1): the lean results of a frame's kept answers read in one call (`envelope_tick_domain._read_answer` per
# domain otherwise); an older wheel answers 0 and the host reads each answer itself.
TICK_SETTLE_SCHEMA = getattr(_core, "TICK_SETTLE_SCHEMA", 0)
tick_settle_v1 = getattr(_core, "tick_settle_v1", None)
# FRAME_TALLY_NATIVE_V1 (DRAG-FULL, part 1): the tail's walks over a frame's results; an older wheel answers 0 and the host walks them.
FRAME_TALLY_SCHEMA = getattr(_core, "FRAME_TALLY_SCHEMA", 0)
lean_counter_totals_v1 = getattr(_core, "lean_counter_totals_v1", None)
backend_groups_v1 = getattr(_core, "backend_groups_v1", None)
# RUN_TALLY_NATIVE_V1 (DRAG-FULL part 2c): the run's counters over its results; an older wheel has none and the host walks them.
run_counter_totals_v1 = getattr(_core, "run_counter_totals_v1", None)
# DRAG_FRAME_FAST_LANE_V1 (DRAG-FULL, part 2b): a steady lean drag frame's batch and settle in one call over the handles the host captured
# (`cftuv/envelope_drag_frame.py`); an older wheel answers 0 and every frame takes the full path.
DRAG_FRAME_SCHEMA = getattr(_core, "DRAG_FRAME_SCHEMA", 0)
#: PREVIEW_SAMPLE_ROWS_NATIVE_V1 (DRAG-FULL part 2d): the version of `preview_sample_rows` (0 - an older wheel: the host's rows answer, by name)
SAMPLE_ROWS_SCHEMA = getattr(_core, "SAMPLE_ROWS_SCHEMA", 0)
#: REBASED_VIEW_BYTES_V1 (DRAG-FULL part 2e): the version of `rebase_view_bytes` (0 - an older wheel: the host rebases the served views in Python, by name)
REBASE_VIEWS_SCHEMA = getattr(_core, "REBASE_VIEWS_SCHEMA", 0)
DragFrameV1 = getattr(_core, "DragFrameV1", None)
ANGULAR_FAN_SCHEMA = getattr(_core, "ANGULAR_FAN_SCHEMA", 0)
# EVALUATION_BINDING_REASONS_NATIVE_V1: `OwnedSupports.binding_reasons` / `subturn_feasible`; an older wheel answers 0 and the reference decides.
BINDING_REASONS_SCHEMA = getattr(_core, "BINDING_REASONS_SCHEMA", 0)
# EVALUATION_SUBTURN_LIFT_NATIVE_V1: schema 2 reads the turn witness of a strict lift; the reference function it mirrors is the one it was compared with
# (`cost.BINDING_LIFT_FUNCTIONS`), otherwise a lifted spec is not sent and the reference decides it.
binding_lift_oracle_unchanged = cost.binding_lift_oracle_unchanged
# ARRIVAL_LAWS_NATIVE_V1: `OwnedSupports.strip_laws` / `fan_laws`; an older wheel answers 0 and the reference reads the laws.
ARRIVAL_LAWS_SCHEMA = getattr(_core, "ARRIVAL_LAWS_SCHEMA", 0)
RESOLVE_ALPHAS_SCHEMA = getattr(_core, "RESOLVE_ALPHAS_SCHEMA", 0)
# the reference functions the resolver mirrors are the ones it was compared with (`cost.RESOLVE_ALPHAS_FUNCTIONS`); otherwise the domain defers `ORACLE_MOVED`
resolve_alphas_oracle_unchanged = cost.resolve_alphas_oracle_unchanged
# SQUARE_CLASS_SYMPY_V1: the covector of one unit row as the resolver writes it, for the differential test against `_project_unit`; `None` in an older wheel
resolve_alphas_unit_covector = getattr(_core, "resolve_alphas_unit_covector", None)
# TEMPLATE_RECORD_NATIVE_V1: `Session.recorded_template`; an older wheel answers 0 and `build_template` records every template.
TEMPLATE_RECORD_SCHEMA = getattr(_core, "TEMPLATE_RECORD_SCHEMA", 0)
# CERTIFICATE_FLAT_NATIVE_V1: `Session.certificate_flat`; an older wheel answers 0 and a flat domain's certificate is the reference `_certificate_tail` by rule.
CERTIFICATE_FLAT_SCHEMA = getattr(_core, "CERTIFICATE_FLAT_SCHEMA", 0)
# CERTIFICATE_SURFACE_MEMO_V1: `certificate_core` of a bound surface leads its slope source (`source=`) as the oracle's loop; an older wheel answers 0 and the backend
# calls it without `source` by rule (its `memo` label counts the facts only, as before).
CERTIFICATE_SURFACE_MEMO_SCHEMA = getattr(_core, "CERTIFICATE_SURFACE_MEMO_SCHEMA", 0)
# STRAIGHT_UV_NATIVE_V1: `Session.hot_straight_uv`; an older wheel answers 0 and `uv_straighten.map_straight_uv` is the reference by rule.
STRAIGHT_UV_SCHEMA = getattr(_core, "STRAIGHT_UV_SCHEMA", 0)
# SHAPED_TAIL_NATIVE_V1: `Session.hot_shaped_tail`; an older wheel answers 0 and `domain._staged_tail` runs stage by stage by rule.
SHAPED_TAIL_SCHEMA = getattr(_core, "SHAPED_TAIL_SCHEMA", 0)
# BATCH_HANDLE_NATIVE_V1: `Session.hot_shaped_tail(..., handle)` answers a `BatchHandle` the native readers read (`lazy_batch`); an older wheel answers 0 and the
# fused tail builds the records as before by rule.
BATCH_HANDLE_SCHEMA = getattr(_core, "BATCH_HANDLE_SCHEMA", 0)
# TAIL_READERS_NATIVE_V1: `Session.hot_shaped_tail(..., handle, facts)` answers the handle with its counts, shape counters, sorted keys and mesh in the tail's crossing
# (`lazy_batch`); an older wheel answers 0 and each reader asks the handle as before by rule.
TAIL_READERS_SCHEMA = getattr(_core, "TAIL_READERS_SCHEMA", 0)
# FACT_SLOPES_NATIVE_V1: `Session.hot_fact_slopes`; an older wheel answers 0 and `parametric._SlopeSource.facts` is the reference by rule.
FACT_SLOPES_SCHEMA = getattr(_core, "FACT_SLOPES_SCHEMA", 0)
# EVENT_TABLE_NATIVE_V1: `Session.hot_event_table`; an older wheel answers 0 and `interval._build_table` is the reference by rule.
EVENT_TABLE_SCHEMA = getattr(_core, "EVENT_TABLE_SCHEMA", 0)
# COVERED_REGIONS_NATIVE_V1: `Session.w1_covered_regions`; an older wheel answers 0 and `domain._covered_regions` is the reference by rule.
COVERED_REGIONS_SCHEMA = getattr(_core, "COVERED_REGIONS_SCHEMA", 0)
# STATION_FLOWS_NATIVE_V1: `station_flows` (the flow tables of the chain station table); an older wheel answers 0 and the reference builds them by rule.
STATION_FLOWS_SCHEMA = getattr(_core, "STATION_FLOWS_SCHEMA", 0)
# STATION_RADICALS_NATIVE_V1: `radicals` (a cost script that stops at its first failure); an older wheel answers 0 and the station radicals are the reference loop by rule.
STATION_RADICALS_SCHEMA = getattr(_core, "STATION_RADICALS_SCHEMA", 0)
# RESIDENT_FAN_NATIVE_V1: `OwnedSupports.fan_handle` / `OwnedAngularFan`; an older wheel answers 0 and the fan is read as a wire.
RESIDENT_FAN_SCHEMA = getattr(_core, "RESIDENT_FAN_SCHEMA", 0)
# DENSITY_BINDINGS_NATIVE_V1: `OwnedAngularFan.density_bindings`; an older wheel answers 0 and the reference checks every Density binding.
# The reference functions the check mirrors are the ones it was compared with (`cost.DENSITY_BINDINGS_FUNCTIONS`); otherwise the fan defers `ORACLE_MOVED`.
DENSITY_BINDINGS_SCHEMA = getattr(_core, "DENSITY_BINDINGS_SCHEMA", 0)
density_bindings_oracle_unchanged = cost.density_bindings_oracle_unchanged
# The resident principal fan of a synthetic Density chart, for the differential tests of the fan's consumers.
synthetic_principal_fan = getattr(_core, "synthetic_principal_fan", None)
# DENSITY_TURN_CERTIFIED_V1: `density_turn_certified` proves the angle certificate of a Density-bounded domain; an older wheel answers 0 and the
# reference decides every one. The reference functions it mirrors are the ones it was compared with (`cost.DENSITY_TURN_FUNCTIONS`).
DENSITY_TURN_SCHEMA = getattr(_core, "DENSITY_TURN_SCHEMA", 0)
density_turn_certified = getattr(_core, "density_turn_certified", None)
density_turn_oracle_unchanged = cost.density_turn_oracle_unchanged
SUPPORT_DIRECTIONS_SCHEMA = getattr(_core, "SUPPORT_DIRECTIONS_SCHEMA", 0)
REGION_BRIDGE_SCHEMA = getattr(_core, "REGION_BRIDGE_SCHEMA", 0)
FACE_PARTITION_SCHEMA = getattr(_core, "FACE_PARTITION_SCHEMA", 0)
DOMAIN_PREPARATION_SCHEMA = getattr(_core, "DOMAIN_PREPARATION_SCHEMA", 0)


def prepare_domain_sources_v1(request: bytes):
    function = getattr(_core, "prepare_domain_sources_v1", None)
    if function is None or DOMAIN_PREPARATION_SCHEMA != 1:
        raise NativePortStale("native binary lacks the domain preparation owner")
    return function(request)


domain_coverage_scope = cost.domain_coverage_scope


def bind_domain_partitions(owner, regions, snapshot_bytes, request_bytes):
    return default_mirror().bind_domain_partitions(owner, regions, snapshot_bytes, request_bytes)


def prepare_retry_faces(owner, polygon, owner_by_edge, wall_spans):
    """Bind a resolved reference bridge to the same domain for native skeleton and faces."""
    from . import skeleton_op

    with cost.NATIVE_LOCK:
        mirror = default_mirror()
        if not mirror._skeleton_bound:
            skeleton_op.bind(mirror)
        return mirror._session.prepare_retry_faces(owner, polygon, owner_by_edge, wall_spans)


def build_domain_topology_v1(request: bytes) -> bytes:
    function = getattr(_core, "build_domain_topology_v1", None)
    if function is None:
        raise NativePortStale("native binary lacks build_domain_topology_v1")
    return function(request)


def compile_domain_sources_v1(request: bytes) -> bytes:
    function = getattr(_core, "compile_domain_sources_v1", None)
    if function is None:
        raise NativePortStale("native binary lacks compile_domain_sources_v1")
    return function(request)

NativeUnsupportedPython = pin.NativeUnsupportedPython
NativeDivisionDiverged = cost.NativeDivisionDiverged
DensityNativeInternalErrorV1 = density_op.DensityNativeInternalErrorV1

#: The exceptions `coverage_at` and `clip_geometry` raise for a refusal of the PORT (not an outcome of the oracle). Each of them leaves every Python-visible state
#: exactly as it was before the call (budget articles, `SIGN_COUNTS`, `UNBUDGETED_WORK`, the four memory tables with their order, `plane._normal_by_position`,
#: the `store`, the `traces`), so the caller may run the Python oracle on the same budget, plane and tables. Not in the tuple: the exceptions of the oracle
#: (`MaterializationRefusal`, `ExactCanonicalizationWorkBudgetExhausted`, `OverflowError`, `ValueError`, `ZeroDivisionError`, `KeyError`, ...), which leave the partial
#: effects the oracle's own exception leaves.
NATIVE_REFUSALS = (NativePortStale, NativeUnsupportedPython, NativePortUnsupported, NativeDivisionDiverged)

_DEFAULT: list = []
_BUILD: list = []


def native_version() -> str:
    return _core.version()


def native_build_parts() -> dict:
    """`{"id", "rust", "shim", "reference", "version"}`: the content identity of this build and the three parts it is made of (`buildid.py`).

    `rust` is the sha256 of the Rust sources the extension was built from (embedded at build time), `shim` the sha256 of the shim's own `.py` files as they are
    now, `reference` the sha256 of the frozen Python reference the build was made against (embedded at build time, PIN_REFERENCE_CERTIFIED_V1); all normalise
    CRLF to LF. Computed once per process.
    """

    with cost.NATIVE_LOCK:
        if not _BUILD:
            from . import buildid  # imported when the identity is asked, not with the shim

            rust, shim, reference = _core.source_digest(), buildid.shim_digest(), _core.reference_digest()
            _BUILD.append({"id": buildid.compose(rust, shim, reference), "rust": rust, "shim": shim, "reference": reference, "version": _core.version()})
        return dict(_BUILD[0])


# PIN_REFERENCE_CERTIFIED_V1: the reference digest the build embeds goes to the pin (which imports no extension); the installed kernel tree is hashed once,
# here, when it is already importable (otherwise at the first verdict). Equal is the whole-reference verdict of the fast path (`pin.certified`).
pin.register_reference(_core.reference_digest())


#: The environment variable the extension reads the process-wide slot mode from, once, when it is imported (see the module note).
SLOT_MODE_ENVIRONMENT = "CFTUV_NATIVE_SLOTS"

#: The slot modes: `auto` (raw where the probe confirms the layout), `raw` (forced, a failed probe is a named refusal), `attr` (forced attribute protocol).
SLOT_MODES = ("auto", "raw", "attr")

#: The names of the four slot counters, in the order the extension reports them.
SLOT_COUNTER_NAMES = ("raw_reads", "attr_reads", "raw_builds", "attr_builds")


def slot_mode() -> str:
    """`raw`, `attr` or `auto`: the process-wide slot mode, read from `CFTUV_NATIVE_SLOTS` once when the extension was imported (a mirror made with `new_mirror(slots=...)` has its own)."""

    return _core.process_slot_mode()


def slot_counters() -> dict:
    """`{"raw_reads", "attr_reads", "raw_builds", "attr_builds"}`: which path the slot accesses of the whole operations took since the process started or `reset_slot_counters()`.

    A read is one slot of an input object (`Fraction._numerator`, `SqrtSumV1.terms`, ...), a build one result instance (`Fraction`, `SqrtSumV1`, `FaceCoverageV1`, `LocalPoint3V1`); `raw` is the
    offset path, `attr` the attribute protocol. The counters are process-wide (every mirror adds to them).
    """

    return dict(zip(SLOT_COUNTER_NAMES, _core.slot_counters()))


def reset_slot_counters() -> None:
    """Zeroes the four slot counters (`slot_counters`)."""

    _core.reset_slot_counters()


def native_build_id() -> str:
    """A content identity of this build: 64 lowercase hex characters, the sha256 of the Rust sources it was built from, of the shim's `.py` files and of the reference it was built against.

    Stable across relinks and rebuilds of the same content (the MSVC link stamps a timestamp and a PDB GUID into `_core.pyd`, so the binary's bytes are NOT the identity),
    different whenever the native code, its manifests or the shim change. See `buildid.py` and `tools/native_build_id.py`.
    """

    return native_build_parts()["id"]


def oracle_statuses() -> tuple:
    """Test-only: the status codes the extension treats as outcomes of the oracle (`refusal.rs`); `cost.ORACLE_STATUSES` is the same table."""

    return tuple(_core.oracle_statuses())


def tree_digest(native_root) -> str:
    """Test-only: the digest of the Rust sources of the workspace at `native_root`, by the algorithm `build.rs` embeds (`digest.rs`, `tools/native_build_id.py`)."""

    return _core.tree_digest(str(native_root))


def tree_reference_digest(package) -> str:
    """Test-only: the reference digest of the package at `package`, by the algorithm `build.rs` embeds (`digest.rs`; `buildid.reference_digest` is the same rule in Python)."""

    return _core.tree_reference_digest(str(package))


def native_status() -> dict:
    """`{operation: "available" | "stale(files)" | "unsupported_python"}` for the whole operations (`coverage`, `clip`, `skeleton`, `snap_embedding`, `effective_alpha`, `materialize_w1`, `snapshot_check`) and the capability `radical_v2` (the mirror of the `RadicalSumV2` oracle, not a product stage).

    `unsupported_python` only below the floor (`pin.MINIMUM_PYTHON`, 3.11); the ports are tested on 3.11 and 3.13 (`pin.TESTED_PYTHON`) and nothing in their
    answers depends on the interpreter version (the kernel names the CPython 3.11 sort and float fold explicitly, `_cpython311.py`).

    `reference` (PIN_REFERENCE_CERTIFIED_V1, `pin.reference_status`) names the mode of the pins: `available` (the installed reference is the tree the build
    embeds: the whole-reference fast path), `exact(<why>)` or `unsupported_python`.
    """

    found = pin.native_status()
    from . import angular_op  # the ANGULAR facade is imported when it is asked, not with the shim

    found["angular"] = angular_op.status()
    found["chain_station"] = chain_station_op.status()
    found["domain_topology"] = "available" if DOMAIN_SOURCE_PLAN_SCHEMA == 2 and all(
        hasattr(_core, name) for name in ("build_domain_topology_v1", "compile_domain_sources_v1")
    ) else "unavailable"
    found["materialize_hot"] = materialize_hot_op.status()
    # SHAPED_TAIL_DECLINE_TRACED_V1: the fused paths of `materialize_hot` with their own verdicts (a moved reference takes the stages, named here and per call)
    # COVERED_REGIONS_NATIVE_V1: the covered regions of W1 with their own verdict (`materialize_w1_op.COVERED_REGIONS_FUNCTIONS`)
    for key, verdict in (
        (materialize_hot_op.TAIL_OPERATION, materialize_hot_op.tail_verdict),
        (materialize_hot_op.EVENT_TABLE_OPERATION, materialize_hot_op.event_table_verdict),
        (materialize_w1_op.COVERED_REGIONS_OPERATION, materialize_w1_op.covered_regions_verdict),
    ):
        state = verdict()
        found[key] = f"stale({', '.join(state[1])})" if state[0] == "stale" else state[0]
    if "density" not in found:
        found["density"] = "pending_validation" if hasattr(_core, "density_compute") else "unavailable"
    return found


def chain_station_plans(snapshot, patch_domain_id, budget=None):
    """`CHAIN_STATION_PLAN_V1`: the frozenset of `ChainStationPlanV1` the Python law answers, or `NativePortUnsupported` naming why the port declined (see `chain_station_op.py`).
    `budget` - the request's chord budget (CHORD_BUDGET_FROM_OFFSET_V1); `None` - the reference."""
    return chain_station_op.chain_station_plans(_core, snapshot, patch_domain_id, budget)


def warm_chain_station() -> bool:
    """Binds the native chain station law to the live kernel ahead of the first domain (`chain_station_op.warm`)."""
    return chain_station_op.warm(_core)


def density_compute(batch):
    """Целый raw batch; до согласованного pin доступен только candidate entry."""
    if not hasattr(_core, "density_compute"):
        raise NativePortUnsupported("density_compute: extension capability is absent")
    return density_op.density_compute(_core.density_compute, batch)


def density_compute_candidate(batch):
    """Явный opt-in для differential; никаких product/default изменений."""
    if not hasattr(_core, "density_compute"):
        raise NativePortUnsupported("density_compute: extension capability is absent")
    return density_op.density_compute(_core.density_compute, batch, candidate=True)


def density_compute_with_memo(batch, snapshot):
    """Density с host-owned immutable successful-attempt snapshot и delta."""
    if not hasattr(_core, "density_compute_with_memo"):
        raise NativePortUnsupported("density_compute_with_memo: extension capability is absent")
    return density_op.density_compute_with_memo(_core.density_compute_with_memo, batch, snapshot)


def density_compute_with_memo_candidate(batch, snapshot):
    """Явная candidate сверка; не включает pin/default."""
    if not hasattr(_core, "density_compute_with_memo"):
        raise NativePortUnsupported("density_compute_with_memo: extension capability is absent")
    return density_op.density_compute_with_memo(_core.density_compute_with_memo, batch, snapshot, candidate=True)


def int_round_trip(value: int) -> int:
    """Test-only: an `int` through the boundary conversions (`pyobj.rs`) and back."""

    return _core.int_round_trip(value)


def number_op_table() -> tuple[tuple[int, str], ...]:
    """`(opcode, name)` of every number operation the extension knows."""

    return tuple(_core.number_op_table())


def run_number_ops(ops, *, strict: bool = True, memo: bool = True) -> list:
    """Test-only differential entry: a whole script of number operations in ONE crossing.

    `ops` is a sequence of `(operation name, arguments)`; the result is one decoded value per operation, a
    `codec.NativeError` where the operation failed with a named error (`OverflowError`, `ZeroDivisionError`,
    `ValueError`). `strict` makes the native decoder check that every rational is in lowest terms; `memo=False`
    turns the radicand-product memory off. A buffer the extension refuses is a `ValueError`.
    """

    return codec.decode_response(_core.run_number_ops(codec.encode_request(ops, strict=strict, memo=memo)))


def new_mirror(slots: str | None = None) -> cost.CostMirror:
    """A new native session with its own mirror (empty): for tests and for callers that isolate state.

    `slots` (`SLOT_MODES`): the slot mode of THIS session alone (tests); `None` takes the process-wide mode (`slot_mode()`). `raw` is refused by name, at the first call that binds the
    kernel classes, when the probe does not confirm a layout.
    """

    return cost.CostMirror(_core.Session(slots))


def default_mirror() -> cost.CostMirror:
    """The process-wide mirror: one native session per process, matching the process-wide Python tables."""

    with cost.NATIVE_LOCK:
        if not _DEFAULT:
            _DEFAULT.append(new_mirror())
        return _DEFAULT[0]


def set_w1_table_limit(limit: int) -> None:
    """How many W1 tables (`materialize_w1.rs`, one per preparation) the process-wide session keeps converted (CACHE_LIMITS_BY_SCENE_V1): the host sizes it by
    the preparations its worker store holds. A cache has no answer to change: the limit moves only the time of converting a table again."""

    with cost.NATIVE_LOCK:
        default_mirror()._session.set_w1_table_limit(int(limit))


def reset_exact_memory() -> None:
    """The session half of `exact_sqrt_sum.reset_factorization_memory()`, called right after it (EXACT_MEMORY_RESET_TOGETHER_V1): the process-wide mirror forgets
    its four tables, its product cache and its view of the host's tables, as the host has just emptied them, so the next call syncs only what the host wrote since
    (an empty view matches empty tables) instead of diffing the last domain's tables away. The session's memory after that sync is the one the diff would leave.
    Nothing to forget before a call made the mirror."""

    if _DEFAULT:
        _DEFAULT[0].invalidate()


def coverage_at(partition, alpha, work_budget=None, store=None, traces=None):
    """`wavefront.coverage._coverage_at(partition, alpha, work_budget, store)`, native and whole (see `CostMirror.coverage_at`).

    A refusal of the port (`NATIVE_REFUSALS`) leaves every Python-visible state exactly as before the call; an exception of the oracle leaves its partial effects.
    """

    return default_mirror().coverage_at(partition, alpha, work_budget, store, traces)

def recorded_template(partition, alpha, after=None):
    """The coverage template the last native `coverage_at` recorded for `partition` at `alpha` (see `CostMirror.recorded_template`); `after`: the
    `coverage_serial()` taken before the reader's own call (schema 2)."""

    return default_mirror().recorded_template(partition, alpha, after)


def coverage_serial() -> int:
    """The number of native `coverage_at` calls of the default mirror (TEMPLATE_RECORD_NATIVE_V1, schema 2)."""

    return default_mirror().coverage_serial()


def clip_geometry(plane, budget, *, points, cycles, polygons, law, seam, fans, flows, by_faces, inert=frozenset(), chord=None):
    """`materialize.clip.clip_geometry(plane, budget, ...)`, native and whole (see `CostMirror.clip_geometry`).

    A refusal of the port (`NATIVE_REFUSALS`) leaves every Python-visible state exactly as before the call; an exception of the oracle leaves its partial effects.
    """

    return default_mirror().clip_geometry(plane, budget, points=points, cycles=cycles, polygons=polygons, law=law, seam=seam, fans=fans, flows=flows, by_faces=by_faces, inert=inert, chord=chord)


def build_skeleton(polygon, *, split_search=None, work_budget=None, dense_hydration=False):
    """`wavefront.skeleton.build_skeleton(polygon, *, split_search, work_budget, dense_hydration)`, native and whole (see `CostMirror.build_skeleton` and `skeleton_op.py`).

    `split_search=None` is the oracle's default (the motorcycle search). A refusal of the port (`NATIVE_REFUSALS`) leaves every Python-visible state exactly as before the call, so the caller
    may run the oracle on the same budget and memory tables; an exception of the oracle leaves its partial effects, and is raised with the oracle's text.
    """

    return default_mirror().build_skeleton(polygon, work_budget=work_budget, split_search=split_search, dense_hydration=dense_hydration)


def snap_embedding_certificate(before, after, faces, intended_corners, unclassifiable_corners, snapping_law):
    """`_embedding._compute_source_snap_embedding_certificate(before, after, faces, intended_corners, unclassifiable_corners, snapping_law)`, native and whole (see `embedding_op.py`).

    Returns the oracle's `SourceSnapEmbeddingCertificateV1`; raises the oracle's `ValueError` (inconsistent physical edge) with its text. A refusal of the port (`NATIVE_REFUSALS`: a stale pin, an input
    the port does not carry) changes nothing anywhere, so the caller runs the oracle on the same arguments.
    """

    return embedding_op.snap_embedding_certificate(_core.snap_embedding, before, after, faces, intended_corners, unclassifiable_corners, snapping_law)


def snapshot_check(snapshot, scope=snapshot_check_op.SCOPE_ANALYSIS_AND_REFERENCE):
    """`SnapshotCheckV1` когда валидаторы Python области `scope` ничего бы не нашли в `snapshot`, иначе `NativePortUnsupported` с причиной (см. `snapshot_check_op.py`).

    Отказ порта (`NATIVE_REFUSALS`: устаревший пин, снапшот, которого порт не несёт) ничего не меняет; вызывающий гонит валидаторы Python на том же снапшоте.
    """

    return snapshot_check_op.snapshot_check(_core, snapshot, scope)



def _mesh_answer(answer):
    """The answer of a `mesh_*` operation, or its decline (a `str` from the extension) as `NativePortUnsupported` before anything changed."""

    if isinstance(answer, str):
        raise NativePortUnsupported(f"mesh_assembly: {answer}")
    return answer


def mesh_off_plane(positions, faces):
    """`(worst metres, faces off by a nanometre)` of `mesh_checks.off_plane_measure`; `NATIVE_REFUSALS` when the pin moved or the arrays are not carried."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_off_plane(positions, faces))


def mesh_cross_seams(faces, uvs, face_domain):
    """The sorted fold edges of `mesh_checks.cross_domain_seams`; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_cross_seams(faces, uvs, face_domain))


def mesh_half_edges(faces):
    """`mesh_checks.half_edge_conflicts`; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_half_edges(faces))


def mesh_reports(positions, faces, uvs, face_domain, face_owner, seams, chains):
    """`(digest, (junctions, clip vertices), (worst, off), conflicts)` of the `mesh_checks` reports in one read; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_reports(positions, faces, uvs, face_domain, face_owner, seams, chains))


def mesh_weld(domains, offset, law):
    """The tuple of `mesh_weld.weld_core` under the host's law `(miter limit, pivot epsilon, residual epsilon, wall sine)`; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_weld(domains, offset, law))


def mesh_assemble(views, patch_ids, offset, law, reports, digest=True, blender_buffers=False):
    """The buffers of `build_mesh_arrays` straight from the VIEW_BYTES_V1 of the materialized domains (MESH_ASSEMBLY_BUFFERS_V1): the parse, the weld, the glue
    (`mesh_glue.glue_domains`), the fold seams and, when `reports`, the reports in one pass; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_assemble(views, patch_ids, offset, law, reports, digest, blender_buffers))


#: FRAME_MESH_V1 (THREAD-1b): the version of the frame entry (`frame_mesh`); an older wheel answers 0 and has no `frame_mesh_v1`.
FRAME_MESH_SCHEMA = getattr(_core, "FRAME_MESH_SCHEMA", 0)


def frame_mesh(entries, patch_ids, offset, law, reports, digest=True, blender_buffers=False, frame=None):
    """FRAME_MESH_V1: the buffers of `mesh_assemble` for a lean drag frame in one call, an entry per materialized domain: the tick answer of a
    domain the native tick answered, kept in Rust (`TickAnswerV1`), with its view read in place, never decoded in Python, or the VIEW_BYTES_V1 of
    a domain the pool or the reference answered; the same tuple as `mesh_assemble` over the same views. `frame` - the frame's `(width text, uv
    policy, topology law, lift law, decal offset)`: kept answers without it, of another width or laws, or of two frames decline by name
    (`TICK_ANSWER_STALE`, TICK_ANSWER_STALE_NAMED_V1); with it raw tick bytes decline (`TICK_ANSWER_UNTAGGED`). `NATIVE_REFUSALS` as
    `mesh_off_plane` (an older wheel: no `frame_mesh_v1`)."""

    pin.require("mesh_assembly")
    entry = getattr(_core, "frame_mesh_v1", None)
    if entry is None:
        raise NativePortUnsupported("frame_mesh: this wheel predates FRAME_MESH_V1")
    return _mesh_answer(entry(entries, patch_ids, offset, law, reports, digest, blender_buffers, frame))


def mesh_splice_weld(views, rebases, alpha, offset, law, frame=None):
    """COMPOSITE_SPLICE_NATIVE_V1: `weld_vertices` over the VIEW_BYTES_V1 of a composite group at the width of the tick (a rebase `(position slopes, loop slopes,
    certificate alpha)` moves a served view first, `None` keeps it): `(positions f64x3, index u32, vertex counts, partners)`; `frame` as `frame_mesh`'s, required
    with kept answers; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_splice_weld(views, rebases, alpha, offset, law, frame))


def mesh_splice_rebuilt(views, rebases, alpha, mappings, patch_ids, frame=None):
    """COMPOSITE_SPLICE_NATIVE_V1: the faces, owners, view seams and fold seams of the rebuilt views of a composite splice in the new numbering (`mappings`:
    int64 bytes per view); `frame` as `mesh_splice_weld`'s; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.mesh_splice_rebuilt(views, rebases, alpha, mappings, patch_ids, frame))


def preview_model_build(domains, vertex_count, uvs, alpha0, offset, trust, names, law):
    """PREVIEW_MODEL_NATIVE_V1: `envelope_width_preview_model.build_model` over the rows of a sample (the host's Python is the oracle, its digest is pinned by the host:
    `tests/test_native_preview_model.py`): `(rows, entries, arrays..., held back, approximate)` or `(rows, entries)` when no domain is modelled; `NATIVE_REFUSALS` as `mesh_off_plane`."""

    return _mesh_answer(_core.preview_model_build(domains, vertex_count, uvs, alpha0, offset, trust, names, law))


def preview_sample_rows(law, results, bevel_copy, domain_keys, loop_counts, tokens, index, vertex_starts, partners, wall_splits, alpha, origins):
    """PREVIEW_SAMPLE_ROWS_NATIVE_V1: `(rows, origins | None)` of `envelope_width_preview_model.sample_of` - the rows of `domain_sample_of` over the mesh's domains and the
    origins (`_has_slopes_to_move`) in one call (the host's Python is the oracle: `tests/test_native_sample_rows.py`, pinned in `tick_pin.HOST_ROOTS`);
    `NATIVE_REFUSALS` as `mesh_off_plane`."""

    return _mesh_answer(_core.preview_sample_rows_v1(law, results, bevel_copy, domain_keys, loop_counts, tokens, index, vertex_starts, partners, wall_splits, alpha, origins))


def rebase_view_bytes(views, rebases, alpha):
    """REBASED_VIEW_BYTES_V1: the views of `rebase_result` as VIEW_BYTES_V1 in one call - per view (bytes or a kept tick answer) and rebase `(position slopes, loop slopes,
    certificate alpha, vertex count, loop count)` the moved bytes, the view's own bytes (a zero step) or `None` (the host rebases that one the Python way: the oracle
    is `envelope_width_rebase.rebased_view`, `tests/test_envelope_width_incremental.py`); `NATIVE_REFUSALS` as `mesh_off_plane`."""

    pin.require("mesh_assembly")
    return _mesh_answer(_core.rebase_view_bytes(views, rebases, alpha))


def preview_deviation_errors(positions, uvs, exact_positions, exact_uvs, domains, twins):
    """PREVIEW_DEVIATION_NATIVE_V1: `(position errors, UV errors)` float64 bytes, one per pair `domains[i]`, `twins[i]`: the largest `|predicted - exact|` over the vertices and loops
    of the pair (the oracle is `envelope_width_preview_model.deviation`'s Python `errors`: `tests/test_native_preview_deviation.py`); `NATIVE_REFUSALS` as `mesh_off_plane`."""

    return _mesh_answer(_core.preview_deviation_errors(positions, uvs, exact_positions, exact_uvs, domains, twins))


def graph_pack(value) -> bytes:
    """COMMIT_BATCH_PACK_V1: the object graph `value` as the bytes `graph_unpack` turns into the graph `pickle.loads(pickle.dumps(value))` builds (`graph_pack.rs`).

    The oracle is pickle (stdlib), so there is no pin. A graph the packer does not carry is `NativePortUnsupported` with the reason, before anything changed.
    """

    # BATCH_HANDLE_NATIVE_V1: a batch of native rows is packed as its `plain()` wherever it sits (`__cftuv_plain_form__`; the subclass never leaves the process)
    found = _core.graph_pack(value)
    if isinstance(found, str):
        raise NativePortUnsupported(f"graph_pack: {found}")
    return found


def graph_unpack(data: bytes):
    """The graph `graph_pack` wrote; `ValueError` for a buffer it did not write (a class that moved or changed its fields included)."""

    return _core.graph_unpack(data)


#: SNAPSHOT_HANDLE_V1: `graph_facts` reads a `graph_pack` buffer without building it (`graph_facts.rs`); 0 - the wheel predates it.
GRAPH_FACTS_SCHEMA = getattr(_core, "GRAPH_FACTS_SCHEMA", 0)


def graph_facts(data: bytes, paths, oracle) -> list:
    """SNAPSHOT_HANDLE_V1: `[oracle(graph_unpack(data), path) for path in paths]` from the bytes, nothing built (`graph_facts.rs`).

    `oracle` is the host's `envelope_snapshot_handle.evaluate_path`: what the reader mirrors of its module is pinned (`host_oracle.GRAPH_FACTS_FUNCTIONS`), and
    a moved definition is `NativePortStale` naming it. A wheel without the reader, a buffer the reader does not answer (every buffer `graph_unpack` refuses
    among them) and a path it cannot answer are `NativePortUnsupported` with the reason: the host reads the facts on the built snapshot instead.
    """

    if GRAPH_FACTS_SCHEMA != 1:
        raise NativePortUnsupported(f"graph_facts: this wheel's schema is {GRAPH_FACTS_SCHEMA}, the host reads schema 1 (SNAPSHOT_HANDLE_V1)")
    host_oracle.require(host_oracle.GRAPH_FACTS_OPERATION, host_oracle.GRAPH_FACTS_FUNCTIONS, oracle, "graph_facts")
    try:
        return _core.graph_facts(data, paths)
    except Exception as error:  # noqa: BLE001 - whatever the bytes make the reader raise is a refusal of those bytes, named
        raise NativePortUnsupported(f"graph_facts: {type(error).__name__}: {error}") from error


def snapshot_pack(value) -> bytes:
    """SNAPSHOT_HANDLE_V1: `graph_pack(value)` for a reader that answers it with `graph_facts`; `NativePortUnsupported` (the host pickles) when this wheel has no `graph_facts`."""

    if GRAPH_FACTS_SCHEMA != 1:
        raise NativePortUnsupported(f"snapshot_pack: this wheel's graph_facts schema is {GRAPH_FACTS_SCHEMA}, the host reads schema 1 (SNAPSHOT_HANDLE_V1)")
    return graph_pack(value)


#: CONTENT_KEY_NATIVE_V1: `content_key_digest` writes the content key of a domain (`content_key.rs`); 0 - the wheel predates it.
CONTENT_KEY_NATIVE_SCHEMA = getattr(_core, "CONTENT_KEY_NATIVE_SCHEMA", 0)


def content_key_digest(head, named, revision: str, patches: dict, fields) -> str:
    """CONTENT_KEY_NATIVE_V1: sha256 hex of `"\\x1e".join([*head, *(prefix + _Encoder(revision, patches).encode(value) for prefix, value in named)])` (`content_key.rs`).

    The oracle is the host's `envelope_content_key._Encoder`; `fields(class)` is the host's own field names of a dataclass (`_fields`), and what the writer
    mirrors of their module is pinned (`host_oracle.CONTENT_KEY_FUNCTIONS`): a moved definition is `NativePortStale` naming it. A wheel without the writer
    and a value the writer does not carry exactly (a class the oracle refuses, a patch number outside the domain, an enum member whose name is not a str)
    are `NativePortUnsupported` with the reason: the host writes the key with its encoder, which answers or refuses as it always did.
    """

    if CONTENT_KEY_NATIVE_SCHEMA != 1:
        raise NativePortUnsupported(f"content_key_digest: this wheel's schema is {CONTENT_KEY_NATIVE_SCHEMA}, the host writes schema 1 (CONTENT_KEY_NATIVE_V1)")
    host_oracle.require(host_oracle.CONTENT_KEY_OPERATION, host_oracle.CONTENT_KEY_FUNCTIONS, fields, "content_key_digest")
    from enum import Enum
    from fractions import Fraction

    done, answer = _core.content_key_digest(list(head), named, revision, patches, Fraction, Enum, fields)
    if not done:
        raise NativePortUnsupported(f"content_key_digest: {answer}")
    return answer


def warm_snapshot_check() -> bool:
    """Binds the `snapshot_check` reader to the live kernel ahead of the first domain (see `snapshot_check_op.warm`); `True` when bound."""

    return snapshot_check_op.warm(_core)


def snapshot_check_raw_layouts() -> dict:
    """`{class name: True when the raw slot reader confirmed that class's layout}` of the `snapshot_check` reader (all True under `auto`/`raw`, all False under `attr`; see `CFTUV_NATIVE_SLOTS`)."""

    return snapshot_check_op.raw_layouts(_core)


def last_snapshot_check_timings() -> tuple:
    """Nanoseconds of the last `snapshot_check`: `(read the graph, check the model)`."""

    return snapshot_check_op.last_timings()


def frame_metric(*, source_vertices, source_faces, owner_patch_id, source_revision, patch_domain_id, source_lineage, grid_policy, grid_scale_law=None):
    """`RationalAffinePlanarMetricV2` владельца, как его построил бы `planar_metric.build_rational_affine_planar_metric` для патча, точно плоского после привязки источника, иначе `NativePortUnsupported` с причиной (см. `frame_op.py`).

    Отказ порта (`NATIVE_REFUSALS`: устаревший пин, патч, которого порт не несёт) ничего не меняет; вызывающий гонит построитель Python на тех же аргументах.
    """

    return frame_op.frame_metric(
        _core,
        source_vertices=source_vertices,
        source_faces=source_faces,
        owner_patch_id=owner_patch_id,
        source_revision=source_revision,
        patch_domain_id=patch_domain_id,
        source_lineage=source_lineage,
        grid_policy=grid_policy,
        grid_scale_law=grid_scale_law,
    )


def warm_frame() -> bool:
    """Binds the `frame` reader/builder to the live kernel ahead of the first domain (see `frame_op.warm`); `True` when bound."""

    return frame_op.warm(_core)


def frame_raw_layouts() -> dict:
    """`{class name: True when the raw slot access confirmed that class's layout}` of the `frame` reader/builder (all True under `auto`/`raw`, all False under `attr`; see `CFTUV_NATIVE_SLOTS`)."""

    return frame_op.raw_layouts(_core)


def last_frame_timings() -> tuple:
    """Nanoseconds of the last `frame_metric`: `(read the graph, compute, build the metric)`."""

    return frame_op.last_timings()


def effective_alpha_contacts(source, boundary, frame):
    """`(prefilter rejected, prefilter passed, contacts)` пары, как их даёт `reference.boundary._native_contacts` (см. `effective_alpha_op.py`).

    `contacts` — кортеж `(alpha, station, point)` эталона. Отказ порта (`NATIVE_REFUSALS`: устаревший пин, пара, которую порт не несёт) ничего не меняет, вызывающий считает эталон.
    """

    return effective_alpha_op.effective_alpha_contacts(_core, source, boundary, frame)


def exact_mesh(frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap=None, consumed_piece=True):
    """`materialize.mesh.exact_mesh(...)`, native and whole (see `CostMirror.exact_mesh` and `materialize_w1_op.py`).

    A refusal of the port (`NATIVE_REFUSALS`) leaves every Python-visible state exactly as before the call, so the caller may run the oracle on the same budget, notes and memory tables; an
    exception of the oracle leaves its partial effects, and is raised with the oracle's text.
    """

    return default_mirror().exact_mesh(frame_faces, region_ids, layout, table, notes, chord_names, lattice_alpha, budget, chart_cw, law, exact_plane, lap, consumed_piece)


def apply_silhouette(source, budget):
    """`materialize.silhouette.apply_silhouette(source, budget)`, native and whole (see `materialize_hot_op.py`): a refusal of the port leaves every Python-visible state as before the call."""

    return materialize_hot_op.apply_silhouette(default_mirror(), source, budget)


def assemble_batch(**arguments):
    """`materialize.assemble.assemble_batch(...)`: the records native, the batch as the oracle builds it (see `materialize_hot_op.py`)."""

    return materialize_hot_op.assemble_batch(default_mirror(), **arguments)


def canonical_json_bytes(value):
    """`codec.canonical_json_bytes(value)`, the same bytes (see `materialize_hot_op.canonical_json_bytes`)."""

    return materialize_hot_op.canonical_json_bytes(default_mirror(), value)


def side_inputs(points_before, cycles_before, facts_before, key_slope, fact_slope, shift):
    """`parametric._side_inputs(...)`, the same points, contours and facts of a side cut (see `materialize_hot_op.side_inputs`)."""

    return materialize_hot_op.side_inputs(default_mirror(), points_before, cycles_before, facts_before, key_slope, fact_slope, shift)


def clip_slope_values(cut, up, down, facts_before, facts_after, facts_up, facts_down, delta):
    """`parametric._clip_slope_values(...)`, the same slopes or the same refusal (see `materialize_hot_op.clip_slope_values`)."""

    return materialize_hot_op.clip_slope_values(default_mirror(), cut, up, down, facts_before, facts_after, facts_up, facts_down, delta)


def certificate_side_slopes(inputs, step, key_slope, fact_slope):
    """`parametric._clip_slopes_at(inputs, step, key_slope, fact_slope)`: the side cuts of the drag certificate in one native call (see `materialize_w1_op.certificate_side_slopes`)."""

    return materialize_w1_op.certificate_side_slopes(default_mirror(), inputs, step, key_slope, fact_slope)


def certificate_core(inputs, batch, interval, request, key_slope, fact_slope, fact_floats, developable, source=None):
    """`parametric._certificate_tail(...)`: the side cuts, the slopes and the arrays of the drag certificate in one native call (see `materialize_w1_op.certificate_core`).
    `source`: the certificate's slope source, whose position hits, misses and memory are kept as the oracle's loop keeps them (CERTIFICATE_FLAT_NATIVE_V1,
    CERTIFICATE_SURFACE_MEMO_V1)."""

    return materialize_w1_op.certificate_core(default_mirror(), inputs, batch, interval, request, key_slope, fact_slope, fact_floats, developable, source)


def clip_memo_key(inputs, triangles, policy):
    """`clip_memo.clip_key(inputs, triangles, policy)`, the same hexdigest (see `materialize_hot_op.clip_memo_key`)."""

    return materialize_hot_op.clip_memo_key(default_mirror(), inputs, triangles, policy)


def instantiate(template, partition, alpha, work_budget):
    """`coverage_template.instantiate(template, partition, alpha, work_budget)`, the same coverage or `None` (see `materialize_hot_op.instantiate`)."""

    return materialize_hot_op.instantiate(default_mirror(), template, partition, alpha, work_budget)


def key_slopes(prepared, coverage, templates, points):
    """`parametric.key_slopes_of(prepared, coverage, templates, points)`, the same dict (see `materialize_hot_op.key_slopes`)."""

    return materialize_hot_op.key_slopes(default_mirror(), prepared, coverage, templates, points)


def lift_vertices(points, plane):
    """`materialize.assemble.lift_vertices(points, plane)` on a `PlaneLiftV1` or a `BoundSurfaceLiftV1` (SURFACE_LIFT_NATIVE_V1), native (see `materialize_hot_op.py`)."""

    return materialize_hot_op.lift_vertices(default_mirror(), points, plane)


def unfold_u(data):
    """`materialize.uv_unfold.unfold(data)` (UNFOLD_ALONG_U_V1), native (see `materialize_hot_op.unfold_u`): no state, a refusal of the port changes nothing."""

    return materialize_hot_op.unfold_u(default_mirror(), data, _core.unfold_u, _core.unfold_constants)


def straight_uv(frame_faces, layout, canonical, rings, points, facts, final_facts, positions, scale, hold_source=True):
    """`materialize.uv_straighten._straight_uv(...)` whole (STRAIGHT_UV_NATIVE_V1, see `materialize_hot_op.straight_uv`): no state, a refusal of the port changes nothing."""

    return materialize_hot_op.straight_uv(default_mirror(), _core.unfold_constants, frame_faces, layout, canonical, rings, points, facts, final_facts, positions, scale, hold_source)


def shaped_tail(source, budget, straight, assembly, capture):
    """`materialize.domain._staged_tail(...)` under SILHOUETTE_TOPOLOGY_V1 and UV_DIRECT_STRIP_V1 in one call (SHAPED_TAIL_NATIVE_V1, see `materialize_hot_op.shaped_tail`):
    `(batch, counters, note, UV counters, UV values, UV forms, seconds after the pass)`; a refusal of the port leaves every Python-visible state as before the call."""

    return materialize_hot_op.shaped_tail(default_mirror(), _core.unfold_constants, source, budget, straight, assembly, capture)


def shaped_tail_verdict() -> tuple:
    """`("available",)` or `("stale", names)` of the fused tail's mirrored functions (`materialize_hot_op.tail_verdict`): the caller skips a stale tail before any
    attempt and names it (SHAPED_TAIL_DECLINE_TRACED_V1)."""

    return materialize_hot_op.tail_verdict()


def fact_slopes(frame_faces, cycles, layout, key_slope, rungs, roots):
    """`(parametric._fact_slopes_of(...), its _fact_floats)` (FACT_SLOPES_NATIVE_V1, see `materialize_hot_op.fact_slopes`): no state, a refusal of the port changes nothing."""

    return materialize_hot_op.fact_slopes(default_mirror(), frame_faces, cycles, layout, key_slope, rungs, roots)


def event_table(prepared, triangles, scale):
    """`materialize.interval._build_table(prepared, triangles, scale)` (EVENT_TABLE_NATIVE_V1, see `materialize_hot_op.event_table`): no state but the partitions
    the coverage keeps converted, a refusal of the port changes nothing."""

    return materialize_hot_op.event_table(default_mirror(), prepared, triangles, scale)


def covered_regions(prepared, coverage, spans, budget):
    """`materialize.domain._covered_regions(prepared, coverage, table, spans, budget, clock)` without its clock (COVERED_REGIONS_NATIVE_V1, see
    `materialize_w1_op.covered_regions`): `(items, stats, match, laps)`; a refusal of the port changes nothing."""

    return materialize_w1_op.covered_regions(default_mirror(), prepared, coverage, spans, budget)


def station_flows(context, uses, by_use, flows, gram, budget):
    """`materialize.stations._flow_tables(...)` without its in-place appends (STATION_FLOWS_NATIVE_V1, see `materialize_w1_op.station_flows`):
    `(runs, edges, restarted, flow_of_run, frame_of_run, joins, skips, unnamed, cuts)`; a refusal of the port changes nothing."""

    return materialize_w1_op.station_flows(default_mirror(), context, uses, by_use, flows, gram, budget)


def surface_vertex_facts(plane, items, floats):
    """`[parametric._surface_vertex_facts(triangle, point, slope, floats) for (name, point, slope) in items]` on a `BoundSurfaceLiftV1` (SURFACE_LIFT_NATIVE_V1, see `materialize_hot_op.py`)."""

    return materialize_hot_op.surface_vertex_facts(default_mirror(), plane, items, floats)


def source_lift(plane, positions, triangles, host_positions, step, polygons, points, budget, reverse):
    """`materialize.domain._sourced(...)` (the law `SOURCE_VERTEX_LIFTED_AT_HOST_POSITION_V1` and the check of the emitted faces), native and whole (see `materialize_hot_op.py`)."""

    return materialize_hot_op.source_lift(default_mirror(), plane, positions, triangles, host_positions, step, polygons, points, budget, reverse)


def warm_materialize_hot() -> bool:
    """Binds the native SILHOUETTE operations to the live kernel ahead of the first domain (`materialize_hot_op.warm`)."""

    return materialize_hot_op.warm(default_mirror())


def canonical_triangles(frame_faces, cycles, budget, reverse):
    """`materialize.mesh.canonical_triangles(frame_faces, cycles, budget, reverse)`, native and whole (see `materialize_w1_op.py`)."""

    return default_mirror().canonical_triangles(frame_faces, cycles, budget, reverse)


def piece_triangles(polygons, points, budget):
    """`clip.piece_triangles(polygons, points, budget)`, native and whole (see `materialize_w1_op.piece_triangles`)."""

    return materialize_w1_op.piece_triangles(default_mirror(), polygons, points, budget)


def seam_edges(frame_faces, polygons, facts, layout, lattice_alpha):
    """`clip.seam_edges(frame_faces, polygons, facts, layout, lattice_alpha)`, the same frozenset (see `materialize_w1_op.seam_edges`)."""

    return materialize_w1_op.seam_edges(default_mirror(), frame_faces, polygons, facts, layout, lattice_alpha)


def chord_station_values(frame_faces, lists, layout, table, budget, tally, chords, anchors):
    """`materialize.mesh.station_values(frame_faces, lists, layout, table, lattice_alpha, budget, tally, chords=chords, anchors=anchors)` of the clip stage, native and whole
    (see `materialize_w1_op.chord_stations`)."""

    return default_mirror().chord_station_values(frame_faces, lists, layout, table, budget, tally, chords, anchors)


def last_w1_timings() -> tuple:
    """Nanoseconds of the last W1 call of the default mirror: `(sync in, native call, post, total, tables, arguments, compute, result, memory log)`."""

    return default_mirror().last_w1_timings


def radical_v2_eval(program, *, passes: int = 0, inner: int = 1) -> tuple:
    """`(outcomes, run_ns, timings)` of a PROGRAM over `RadicalSumV2` (`native/cftuv-radical`, the mirror of `reference/radical_v2.py`): the test and bench entry of the capability `radical_v2`.

    `program` is a sequence of instruction tuples and `outcomes` one outcome tuple per instruction, both defined in `tools/native_radical_v2_corpus.py` (and in `cftuv_radical::program`). `run_ns` is the
    time the extension took to RUN the program (decoding and encoding excluded); with `passes > 0` `timings` holds the nanoseconds of each instruction (the best of `passes` passes, each instruction
    executed `inner` times in a row), else `None`. A defect of the program is a `ValueError`; a stale pin (`reference/radical_v2.py` moved past the mirror) is the named `NativePortStale`.
    """

    pin.require("radical_v2")
    return _core.radical_v2_eval(program, passes, inner)


def last_skeleton_timings() -> tuple:
    """Nanoseconds of the last `build_skeleton` of the default mirror: `(sync in, native call, post, total, arguments, compute, result, memory log)`."""

    return default_mirror().last_skeleton_timings


def skeleton_oracle_statuses() -> tuple:
    """Test-only: the status codes of `build_skeleton` the extension treats as outcomes of the oracle (`skeleton.rs`); `skeleton_op.SKELETON_STATUSES` is the same table."""

    return tuple(_core.skeleton_oracle_statuses())


def last_clip_timings() -> tuple:
    """Nanoseconds of the last `clip_geometry` of the default mirror: `(sync in, native call, post, total, plane, arguments, compute, result)`."""

    return default_mirror().last_clip_timings


def last_coverage_timings() -> tuple:
    """Nanoseconds of the last `coverage_at` of the default mirror: `(sync in, native call, post, total, prepare, arguments, compute, result, memory log)`."""

    return default_mirror().last_timings


def sign(value, *, filter_bits: int = 64, budget=None) -> int:
    """`SqrtSumV1.sign(filter_bits=..., budget=...)`, native; budget, counters and memory updated like Python's."""

    return default_mirror().sign(value, filter_bits=filter_bits, budget=budget)


def divided_by(numerator, denominator, budget=None):
    """`numerator.divided_by(denominator, budget)`, native."""

    return default_mirror().divided_by(numerator, denominator, budget)


def divide_with_prime_universe(numerator, denominator, prime_universe, budget=None):
    """`_divide_with_prime_universe(numerator, denominator, prime_universe, budget)`, native."""

    return default_mirror().divide_with_prime_universe(numerator, denominator, prime_universe, budget)


def radical(coefficient, radicand, budget=None):
    """`SqrtSumV1.radical(coefficient, radicand, budget)`, native."""

    return default_mirror().radical(coefficient, radicand, budget)


def radicals(radicands, budget=None) -> list:
    """`[SqrtSumV1.radical(1, value, budget) for value in radicands]`, native, in one call that stops at its first failure (STATION_RADICALS_NATIVE_V1)."""

    return default_mirror().radicals(radicands, budget)


def radical_sum(parts, budget=None):
    """`radical_sum(parts, budget)`, native."""

    return default_mirror().radical_sum(parts, budget)


def squarefree_split(n: int, budget=None) -> tuple:
    """`squarefree_split(n, budget)`, native."""

    return default_mirror().squarefree_split(n, budget)


def prime_support(radicand: int, budget=None) -> tuple:
    """`prime_support(radicand, budget)`, native."""

    return default_mirror().prime_support(radicand, budget)


def prime_universe_remembered(q_values, budget=None, store=None) -> tuple:
    """`prime_universe_remembered(q_values, budget, store)` with the default `build`, native."""

    return default_mirror().prime_universe_remembered(q_values, budget, store)


def new_clip_seam_session():
    """Test-only: a fresh native session for the clip differential seams (`cftuv_native.clip_seams`)."""

    return _core.Session()


def clip_seam_run(session, request: bytes) -> bytes:
    """Test-only: ONE clip seam (`cftuv-clip/src/seam.rs`) on `session`; the answer buffer is decoded by `clip_seams`."""

    return _core.clip_seam_run(session, request)


def clip_seam_table() -> tuple[tuple[int, str], ...]:
    """Test-only: `(opcode, name)` of every clip seam the extension knows."""

    return tuple(_core.clip_seam_table())


def new_skeleton_seam_session():
    """Test-only: a fresh native session for the skeleton differential seams (`cftuv_native.skeleton_seams`)."""

    return _core.Session()


def skeleton_seam_run(session, request: bytes) -> bytes:
    """Test-only: ONE skeleton seam (`cftuv-skeleton/src/seam.rs`) on `session`; the answer buffer is decoded by `skeleton_seams`."""

    return _core.skeleton_seam_run(session, request)


def skeleton_seam_table() -> tuple[tuple[int, str], ...]:
    """Test-only: `(opcode, name)` of every skeleton seam the extension knows."""

    return tuple(_core.skeleton_seam_table())


def angular_compute(*, binding_inputs, dependencies, raw, symbolic_mode, before_assemble):
    """Whole ANGULAR operation; unavailable until approved profile pins exist."""
    from . import angular_op

    return angular_op.angular_compute(_core,binding_inputs=binding_inputs,dependencies=dependencies,
                                      raw=raw,symbolic_mode=symbolic_mode,before_assemble=before_assemble)


def angular_patch(patch):
    """Test-only: the raw single-patch ANGULAR evaluator on an encoded wire dict (`angular_wire.encode` shape): `(0, plans)` or `(2, tag, detail)`.

    No pins, no binding, no assembly, no effects: the whole operation is `angular_compute`, which declines while no profile is approved."""
    return _core.angular_patch(patch)


def warm_angular(*, binding_inputs, dependencies):
    """Warm checked bindings using caller-supplied actual host dependencies."""
    from . import angular_op

    return angular_op.warm(_core,binding_inputs=binding_inputs,dependencies=dependencies)


from .materialized_buffers import materialized_buffer_operand, materialized_buffer_scope

MESH_MATERIALIZATION_SCHEMA = getattr(_core, "MESH_MATERIALIZATION_SCHEMA", 0)


def domain_view_bytes(batch, normal, vertex_normals, source_normal, patch_id):
    """VIEW_BYTES_NATIVE_V1: `envelope_view_bytes.encode_view(build_domain_view(result), structure_token(view))` of a materialized domain, read from its batch in one pass
    (`domain_view.rs`; the host's Python is the oracle, its digest is pinned by the host: `tests/test_native_domain_view.py`). A view the oracle would refuse to the writer or
    the encoder would not repeat, and an input the port does not read like Python, is `NativePortUnsupported` with the reason, before anything changed."""

    # BATCH_HANDLE_NATIVE_V1: a batch of native rows with the mesh its tail captured is read from the handle (no record built); any other batch from its records.
    # TICK-1: the view and its structure token (BLAKE2b) are the pyo3-free core `cftuv_tick::view`; the shim no longer hands `hashlib.blake2b` in.
    handle = lazy_batch.handle_of(batch) if BATCH_HANDLE_SCHEMA == 1 else None
    resident = materialized_buffer_operand(batch)
    if handle is not None and resident is not None:
        found = _core.domain_view_bytes(batch, normal, vertex_normals, source_normal, patch_id, resident, handle)
    else:
        found = _core.domain_view_bytes(batch, normal, vertex_normals, source_normal, patch_id, resident)
    if isinstance(found, str):
        raise NativePortUnsupported(f"domain_view_bytes: {found}")
    return found


def batch_checks(batch, schema, digest_class, source_normal, vertex_normals, copy_mark, validate, audit, structure):
    """BATCH_READERS_NATIVE_V1: the worker's readers of a materialized batch in one pass (`batch_checks.rs`): `(proved clean | None, audit fields | None, (digest, parts) | None)`
    for `validation.validate_geometry_batch(batch, check_semantic_digest=False)` (`True`: the oracle finds no issue; `False`: not proven, the host asks the oracle),
    `materialize.audit.audit_batch` and `materialize.structure.batch_structure` (the host's Python is the oracle, its sources are pinned by `tests/test_native_batch_checks.py`).
    An input the oracle would raise on, or the port does not read like Python, is `NativePortUnsupported` with the reason, before anything changed."""

    # BATCH_HANDLE_NATIVE_V1: a batch of native rows is read from its handle (no record built)
    handle = lazy_batch.handle_of(batch) if BATCH_HANDLE_SCHEMA == 1 else None
    if handle is not None:
        found = _core.batch_checks(batch, schema, digest_class, source_normal, vertex_normals, copy_mark, validate, audit, structure, handle)
    else:
        found = _core.batch_checks(batch, schema, digest_class, source_normal, vertex_normals, copy_mark, validate, audit, structure)
    if isinstance(found, str):
        raise NativePortUnsupported(f"batch_checks: {found}")
    return found
