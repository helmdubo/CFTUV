"""Воркер продуктового пути: домен на готовой подготовке (`produce_domain`), подготовка холодного домена и задачи пула.

Вынесено из `envelope_production_export.py` ПЕРЕНОСОМ без изменения поведения (PRODUCTION_EXPORT_SPLIT_V1). Здесь всё, что исполняется
в воркере пула и тем же кодом в родителе (малая партия, пул недоступен, задача упала): `produce_domain` (покрытие на подготовке и
материализация, общий код всех путей), `prepare_for_production_recorded` (подготовка под блоком бэкенда) и две задачи воркера
(`solve_production_task`, `solve_cold_production_task`). Сторона родителя (сканирование, досчёт, пересылка) остаётся в
`envelope_production_export` и `envelope_production_scan`; все имена по-прежнему доступны из `envelope_production_export`.
"""

from __future__ import annotations

import time
import traceback
from dataclasses import replace

from .envelope_content_store import carried_or_kept, deferred_carried, lean_carried
from .envelope_kernel_backend import (
    DEFAULT_KERNEL_BACKEND,
    PreparationRefused,
    entered_backend,
    ledger_record,
    prepared_under_backend,
    with_kernel_backend,
    with_preparation_record,
)
from .envelope_production_result import (
    ColdProductionInputV1,
    MATERIALIZED,
    PLACEMENT_WORKER,
    PRODUCTION_TOPOLOGY_LAW,
    PRODUCTION_TOPOLOGY_LAWS,
    PRODUCTION_UV_POLICY,
    ProductionDomainResultV1,
    _placed,
    _raised,
    _refusal,
    deferred_result,
    lean_result,
)
from .envelope_request_policy import ENVELOPE_UV_POLICIES
from .envelope_snap_retry import snap_scale_notes
from .surface_ir import HOST_NEAR_PLANAR_LIFT_POLICY

#: PRODUCTION_EMPTY_BATCH_REFUSED_V1: материализованный домен без граней либо вершин (ширина <= 0: огибающая пуста) - отказ по имени, а не нормаль плоскости (у развёртки её нет: PRODUCTION_DOMAIN_RAISED).
OUTCOME_PRODUCTION_EMPTY_BATCH = "PRODUCTION_EMPTY_BATCH"

def _source_normal(prepared):
    """Нормаль первой (по имени) исходной грани патча-владельца либо `None`."""

    owner = prepared.compilation.owner_patch_id
    faces = sorted(
        (
            item
            for item in prepared.context.snapshot.surface_ir.source_faces
            if item.patch_id == owner
        ),
        key=lambda item: item.face_id.value,
    )
    normal = faces[0].polygon_normal if faces else None
    return None if normal is None else (normal.x, normal.y, normal.z)


def _summary_normal(vertex_normals):
    """Нормированное среднее нормалей вершин развёртки либо `None` (у плоского домена их нет).

    Суммы - `left_fold_sum` (SUMMARY_NORMAL_LEFT_FOLD_V1): встроенный `sum` у float в CPython 3.12+ компенсирует, в 3.11 (Blender) - левая свёртка;
    нативный тик (`cftuv_tick::materialized::summary_normal`) повторяет 3.11, и ответ не зависит от версии интерпретатора.
    """

    if not vertex_normals:
        return None
    from cftuv_envelope._cpython311 import left_fold_sum

    total = [left_fold_sum(item[1][axis] for item in vertex_normals) for axis in range(3)]
    length = left_fold_sum(axis * axis for axis in total) ** 0.5
    if not length:
        return None
    from cftuv_envelope.numeric import LocalVector3V1

    return LocalVector3V1(*(axis / length for axis in total))


def _has_faces_and_vertices(batch) -> bool:
    """Есть и грани, и вершины (батч нативных строк, BATCH_HANDLE_NATIVE_V1, считает их без постройки записей: `native_counts`)."""
    return all(batch.native_counts() if hasattr(batch, "native_counts") else (batch.faces, batch.vertices))


@with_kernel_backend
def produce_domain(
    patch_id: int,
    domain_id: str,
    prepared,
    alpha_text: str,
    *,
    uv_policy_id: str = PRODUCTION_UV_POLICY,
    topology_law: str = PRODUCTION_TOPOLOGY_LAW,
    defer: bool = False,
    lean: bool = False,
    decal_offset: str = "", relabel=None,
) -> ProductionDomainResultV1:
    """Покрытие на готовой подготовке и материализация: общий код всех путей.

    Его зовут воркер пула (`solve_production_task`) и родитель (малая партия,
    пул недоступен, задача упала, ноль воркеров) — размещение не меняет ответ,
    потому что код один. Память разложений сбрасывается перед доменом: статьи
    бюджета материализации не зависят от истории процесса (как у кнопки отладки).
    Исключение внутри домена не роняет пул и не теряется: оно называется.

    `defer=True` (так считает воркер) — отложенный результат (`deferred_result`): дайджесты не считаются (ядро `digests=False`),
    вид домена посчитан, батч упакован в байты. Прочитанное из него равно результату `defer=False`.

    `lean=True` (WIDTH_REFRESH_LEAN_V1; подразумевает `defer`) - lean-результат (`lean_result`): тот же вид, но батч НЕ пакуется (пикл и zlib - работа, нужная только
    зафиксированному ответу), а проверка и аудит батча отложены до COMMIT (LEAN_TICK_DIAGNOSTICS_DEFERRED_V1, кроме выборки одного домена из 16): отказ `VALIDATE`
    либо `AUDIT` на lean-тике виден только у выборки, счётчики аудита - только у неё; геометрия та же. `decal_offset` - CHORD_BUDGET_FROM_OFFSET_V1 (`decal_offset_text`).
    `relabel`: подготовка из хранилища - домен переносится на прогон до вида и упаковки (`lean_carried`, CONTENT_LEAN_RELABEL_V1; при `defer` - `deferred_carried`, батч при первом чтении); не вышло - без переноса.
    """

    defer = defer or lean

    if uv_policy_id not in ENVELOPE_UV_POLICIES:
        raise ValueError(f"unknown UV policy {uv_policy_id!r}")
    if topology_law not in PRODUCTION_TOPOLOGY_LAWS:
        raise ValueError(f"unknown decal topology law {topology_law!r}")
    started = time.perf_counter()
    try:
        from cftuv_envelope.backend import reset_exact_memory
        from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
        from cftuv_envelope.exact_sqrt_sum import reset_unbudgeted_work
        from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1
        from cftuv_envelope.materialize.admit import (
            admit_domain,
            materialization_request,
        )
        from cftuv_envelope.materialize.lift import plane_normal_binary64
        from cftuv_envelope.domain_preparation import production_step

        reset_exact_memory()  # память канонизации и сессия нативного ядра вместе (EXACT_MEMORY_RESET_TOGETHER_V1)
        reset_unbudgeted_work()
        if prepared.outcome.value != "EXACT":
            # Ядро называет это само: подготовка без компиляции запроса не
            # имеет, и отказ приходит из `admit` до любой работы.
            refused = admit_domain(prepared, None, None)
            return _refusal(patch_id, domain_id, refused.outcome.value, refused.detail, time.perf_counter() - started)
        # Покрытие из шаблона внутри заверенного интервала ширины, иначе полный путь с записью шаблона; ответ в обоих случаях один.
        stepped = production_step(
            prepared,
            alpha_text,
            request=materialization_request(prepared, uv_policy_id=uv_policy_id, decal_offset=decal_offset or None),
            near_planar_lift_law=NearPlanarLiftLawV1(HOST_NEAR_PLANAR_LIFT_POLICY.value),
            decal_topology_law=DecalTopologyLawV1(topology_law),
            digests=not defer,
            defer_checks=lean,  # LEAN_TICK_DIAGNOSTICS_DEFERRED_V1: проверка и аудит батча - на COMMIT (и у выборки lean-тика)
            parametric=True,  # аффинный сертификат перетаскивания: `CFTUV_PARAMETRIC=0` в окружении процесса его выключает
        )
        result = stepped.result
        if not result.is_materialized:
            return _refusal(patch_id, domain_id, result.outcome.value, result.detail, time.perf_counter() - started)
        normal = _summary_normal(result.vertex_normals)
        if normal is None and not _has_faces_and_vertices(result.batch):
            detail = f"the batch has no faces or no vertices at width {alpha_text}: no plane normal to offset along"
            return _refusal(patch_id, domain_id, OUTCOME_PRODUCTION_EMPTY_BATCH, detail, time.perf_counter() - started)
        normal = normal or plane_normal_binary64(prepared.context.frame)
        produced = ProductionDomainResultV1(
            patch_id=int(patch_id),
            domain_id=str(domain_id),
            outcome=MATERIALIZED,
            batch=result.batch,
            detail="",
            counters=tuple((str(name), value) for name, value in result.counters),
            normal=(normal.x, normal.y, normal.z),
            content_digest=result.content_digest,
            diagnostics=(*result.diagnostics, *snap_scale_notes(prepared)),
            source_normal=_source_normal(prepared),
            chart_orientation=str(prepared.context.frame.chart_orientation.value),
            vertex_normals=tuple(result.vertex_normals),
            offset_normal_law=result.offset_normal_law,
            offset_normals_digest=result.offset_normals_digest,
            decal_topology_law=result.decal_topology_law.value,
            seconds=time.perf_counter() - started,
            clip_memo=result.clip_memo, station_memo=result.station_memo,
            alpha_interval=result.interval,
            structure_digest="" if result.structure is None else result.structure.digest,
            step_path=stepped.path,
            parametric=result.parametric,
            uv_policy_id=str(uv_policy_id),
        )
        if relabel is not None:  # отложенный перенос батча - при первом чтении (CONTENT_RELABEL_AT_THAW_V1)
            produced, lean = lean_carried(produced, relabel) if lean else (deferred_carried(produced, relabel) if defer else carried_or_kept(produced, relabel), False)
        if defer:
            produced = (lean_result if lean else deferred_result)(produced).with_changes(seconds=time.perf_counter() - started)
        return produced
    except Exception as exc:  # noqa: BLE001 - исход называется, а не теряется
        return _raised(exc, patch_id, domain_id, time.perf_counter() - started)


def prepare_for_production_recorded(
    snapshot,
    request,
    *,
    backend: str = DEFAULT_KERNEL_BACKEND,
    skeleton_backend: str | None = None,
    embedding_backend: str | None = None,
    density_backend: str | None = None,
    borrowed_ledger=None,
    checker=None,
):
    """`(подготовка, запись бэкенда | None)`: подготовка очереди с холодной памятью разложений под блоком бэкенда; `checker` - `WorkerSnapshotCheck` задачи воркера (ту же проверку снапшота отдаёт он, `clean_issues_for`).

    Холодный бюджет каждого домена независим от предыдущих задач воркера.

    Скелет считается ЗДЕСЬ (`prepare_conveyor` -> `_prepare_region` -> `backend.skeleton_compute`), а не в `produce_domain`, поэтому блок бэкенда стоит
    вокруг подготовки (`prepared_under_backend`) и в родителе, и в воркере пула; запись подготовки (скелет отдельно) идёт к записи материализации
    (`with_preparation_record`). Обе стадии `PYTHON` — записи нет, путь побитово равен вызову без блока. Домен, которому нативное ядро отказало по имени, отказан
    `PreparationRefused`: подготовки у него нет.
    """

    from cftuv_envelope.backend import reset_exact_memory
    from cftuv_envelope.exact_sqrt_sum import reset_unbudgeted_work
    from cftuv_envelope.wavefront import prepare_conveyor
    from .envelope_native_preparation import production_builder

    reset_exact_memory()  # память канонизации и сессия нативного ядра вместе (EXACT_MEMORY_RESET_TOGETHER_V1)
    reset_unbudgeted_work()
    def prepare():
        def build():
            return prepare_conveyor(snapshot, request, snapshot_issues=checker and checker.clean_issues_for(snapshot, request.developable_stretch_budget))

        return production_builder(build, snapshot, request, (backend, skeleton_backend, embedding_backend, density_backend))

    return prepared_under_backend(prepare, backend, skeleton_backend, embedding_backend, density_backend=density_backend, borrowed_ledger=borrowed_ledger)


def prepare_for_production(
    snapshot,
    request,
    *,
    backend: str = DEFAULT_KERNEL_BACKEND,
    skeleton_backend: str | None = None,
    embedding_backend: str | None = None,
    density_backend: str | None = None,
):
    """Подготовка очереди с холодной памятью разложений (то, что делала кнопка отладки) без записи бэкенда: `prepare_for_production_recorded(...)[0]`."""

    return prepare_for_production_recorded(snapshot, request, backend=backend, skeleton_backend=skeleton_backend, embedding_backend=embedding_backend, density_backend=density_backend)[0]


def solve_cold_production_task(task):
    """Один журнал экспорта и подготовки, включая ранний отказ; вложенная подготовка его заимствует."""

    from .envelope_domain_pool import DomainTaskResultV1

    with entered_backend(task.backend, task.skeleton_backend, task.embedding_backend, density_backend=task.density_backend) as ledger:
        try:
            reply = _solve_cold_production_task(task, ledger)
        except Exception:  # тот же ответ ошибки пула, но запись экспорта не теряется
            reply = DomainTaskResultV1(task.task_id, error=traceback.format_exc())
    record = ledger_record(ledger)
    if reply.production is not None:
        return replace(reply, production=with_preparation_record(reply.production, record))
    return replace(reply, backend_record=record)


def _solve_cold_production_task(task, ledger):
    """Воркер пула: холодный домен целиком — выгрузка (если нужна), подготовка, материализация.

    Подготовка и материализация идут подряд тем же кодом, что и порознь (`prepare_for_production`
    и `produce_domain`, который сам обнуляет память перед покрытием), поэтому ответ тот же, что
    у домена на подготовке из кэша. Ответ несёт и подготовку: у родителя её ещё нет, и в кэш
    сессии она входит так же, как подготовка отладочного вычислителя. Отказ выгрузки приходит
    ответом-отказом (`refusal`) и разбирается родителем, как разобрал бы он сам.
    """

    from .envelope_export_input import TaskInputsV1, task_inputs

    inputs = task_inputs(task)
    if not isinstance(inputs, TaskInputsV1):
        return inputs
    started = time.perf_counter()
    try:
        prepared, preparation_record = prepare_for_production_recorded(
            inputs.snapshot,
            inputs.request,
            backend=task.backend,
            skeleton_backend=task.skeleton_backend,
            embedding_backend=task.embedding_backend,
            density_backend=task.density_backend,
            borrowed_ledger=ledger,
            checker=inputs.checker,
        )
    except PreparationRefused as refused:
        # Нативное ядро отказало скелету по имени: домен отказан этим именем (эталону он не отдаётся), подготовки у него нет.
        prepare_seconds = time.perf_counter() - started
        inputs.profile.add_timing("QUEUE_PREPARE", prepare_seconds, task.domain_id)
        return inputs.result(
            prepared=None,
            production=_placed(
                _refusal(task.patch_id, task.domain_id, refused.outcome, refused.detail, prepare_seconds).with_changes(
                    backend_record=refused.record, labels=inputs.labeling
                ),
                PLACEMENT_WORKER,
            ),
            snapshot=inputs.snapshot if inputs.exported else None,
            request=inputs.request if inputs.exported else None,
        )
    prepare_seconds = time.perf_counter() - started
    inputs.profile.add_timing("QUEUE_PREPARE", prepare_seconds, task.domain_id)
    produced = produce_domain(
        task.patch_id,
        task.domain_id,
        prepared,
        task.alpha_text,
        uv_policy_id=task.cold.uv_policy_id,
        decal_offset=getattr(task.cold, "decal_offset", ""),
        topology_law=task.cold.topology_law,
        defer=True,
        backend=task.backend, skeleton_backend=task.skeleton_backend, embedding_backend=task.embedding_backend, density_backend=task.density_backend,
    )
    return inputs.result(
        prepared=prepared,
        production=_placed(
            with_preparation_record(produced, preparation_record).with_changes(
                seconds=produced.seconds + prepare_seconds,
                labels=inputs.labeling,
            ),
            PLACEMENT_WORKER,
        ),
        snapshot=inputs.snapshot if inputs.exported else None,
        request=inputs.request if inputs.exported else None,
    )


def solve_production_task(task):
    """Воркер пула: домен продуктового пути на присланной подготовке.

    Ответ — `DomainTaskResultV1` с полем `production`; подготовку обратно не
    шлют, она у родителя уже есть.
    """

    from .envelope_domain_pool import DomainTaskResultV1
    from .envelope_worker_store import prepared_of

    production = task.production
    payload = prepared_of(production, retain=not production.carried)
    lean = production.lean and not production.carried  # готовый результат из хранилища переносится полным путём; подготовка из хранилища - lean с переносом (CONTENT_LEAN_RELABEL_V1)
    result = (
        payload
        if production.carried
        else produce_domain(
            task.patch_id,
            _domain_of_preparation(task.domain_id, production.relabel),
            payload,
            task.alpha_text,
            uv_policy_id=production.uv_policy_id,
            decal_offset=getattr(production, "decal_offset", ""),
            topology_law=production.topology_law,
            defer=True,
            lean=lean,
            relabel=production.relabel,
            backend=task.backend, skeleton_backend=task.skeleton_backend, embedding_backend=task.embedding_backend, density_backend=task.density_backend,
        )
    )
    if production.relabel is not None and not result.lean:
        # Готовый результат из хранилища и отказ домена; у перенесённого уже - тот же объект. Дайджесты считает первое чтение (CONTENT_RELABEL_DIGESTS_DEFERRED_V1).
        result = carried_or_kept(result, production.relabel, digests=False)
    return DomainTaskResultV1(
        task.task_id,
        production=_placed(deferred_result(result), PLACEMENT_WORKER),
    )


def _domain_of_preparation(domain_id: str, relabel) -> str:
    """Перенос результата сохраняет домен исходной ревизии до перенумерации."""

    if relabel is None or relabel.base is None:
        return domain_id
    return relabel.base.domain_id()


def cold_task(run, entry, task_id: int, laws: ColdProductionInputV1):
    """Задача пула холодного домена: вход выгрузки (или готовые снапшот и запрос) и законы прогона; общая для полного списка и для потокового обхода (SCAN_BEHIND_THE_POOL_V1)."""

    from .envelope_domain_pool import DomainTaskV1

    snapshot, request = entry.inputs or (None, None)
    return DomainTaskV1(
        task_id,
        entry.patch_id,
        entry.domain_id,
        snapshot,
        request,
        run.alpha_text,
        entry.selected,
        export=entry.export,
        cold=laws,
        affinity=entry.domain_id,
        backend=run.backend,
        skeleton_backend=run.skeleton_backend,
        embedding_backend=run.embedding_backend,
        density_backend=run.density_backend,
    )
