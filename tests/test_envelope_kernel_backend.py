"""Выбор бэкенда ядра в хосте (KERNEL-BACKEND): настройка, запись на домене, строка журнала, ключи кэшей.

Нативный бэкенд — переключатель, а не политика запроса: ответ побитово один. Что держат тесты:

1. УМОЛЧАНИЕ ПРОДУКТА — `NATIVE` (решение владельца 2026-10-07), и оно названо ОДНИМ местом (`DEFAULT_KERNEL_BACKEND`). Явный `PYTHON` —
   ответ тот же, записи нет, строки журнала нет, память резки не сбрасывается. ЭТАЛОН ОТВЕТА В ЭТОМ ФАЙЛЕ — ВСЕГДА ЯВНЫЙ `PYTHON`
   (`_python`): прогон «по умолчанию» эталоном быть не может, умолчание не Python.
2. С NATIVE топология требует бинарника. Отсутствие операции — именованный отказ подготовки. Покрытие и резка отдельно сохраняют свои условия отката.
3. КЛЮЧИ НЕ СМЕШИВАЮТСЯ. Результат одного бэкенда не берётся из кэша другого: ни в кэше ревизии, ни по содержимому.
4. СТРОКА ЖУРНАЛА: `BACKEND native: coverage/clip 120, skeleton 118, embedding 118 | python: coverage/clip 2 (NATIVE_PORT_STALE: patch 7, 9)`.
5. ЗАДАЧА ПУЛА НЕСЁТ БЭКЕНД, а внешний воркер берёт каталог `cftuv_native` у родителя.
8. ГЛАВНЫЙ ПЕРЕКЛЮЧАТЕЛЬ ОДИН: `kernel_backend` заказывает ВСЕ стадии (покрытие и резка, скелет, вложение), порядки выводит `stage_orders` в одном месте; `PYTHON` -
   эталон на каждой стадии продуктового пути (кнопка, воркеры пула, живая ширина), `NATIVE` - каждая стадия заказана нативной; постадийный выбор живёт только в API.
"""

from __future__ import annotations

import pickle
import contextlib
import os
import sys
import types
from types import SimpleNamespace

import pytest

from cftuv import envelope_content_key as content_key
from cftuv import envelope_domain_pool as pool_module
from cftuv import envelope_kernel_backend as host_backend
from cftuv import envelope_production_export as production
from cftuv.envelope_debug_session import EnvelopeDebugSessionController
from cftuv.envelope_production_export import PLACEMENT_CACHED, PLACEMENT_PARENT
from test_envelope_production_content import ROW, _press, pool, row  # noqa: F401 - фикстуры и помощник прогона
from content_equivalence import result_projection

from cftuv_envelope import backend as kernel_backend

#: Отпечаток сборки подставного нативного ядра (`native_build_id()`).
BUILD_ID = "ab" * 32


@pytest.fixture(autouse=True)
def _backend_state(monkeypatch):
    """Вердикт загрузки нативного ядра и «последний бэкенд процесса» не переживают тест; колеса в процессе нет."""

    monkeypatch.setitem(sys.modules, "cftuv_native", None)
    monkeypatch.setattr(host_backend, "_LAST_BACKEND", [host_backend.DEFAULT_KERNEL_BACKEND])
    kernel_backend.refresh_native()
    monkeypatch.delenv("CFTUV_ANGULAR_BACKEND", raising=False)
    monkeypatch.delenv("CFTUV_DOMAIN_TOPOLOGY_BACKEND", raising=False)
    yield
    kernel_backend.refresh_native()


def _fake_native(**attributes):
    """Подставной `cftuv_native` с тем, что хост требует от колеса (`backend._REQUIRED`); `attributes` переопределяют и дополняют."""

    class Stale(RuntimeError):
        pass

    class Unsupported(RuntimeError):
        pass

    class UnsupportedPython(RuntimeError):
        pass

    class NativeDivisionDiverged(ArithmeticError):
        pass

    module = types.ModuleType("cftuv_native")
    module.NativePortStale, module.NativePortUnsupported, module.NativeUnsupportedPython = Stale, Unsupported, UnsupportedPython
    module.NativeDivisionDiverged = NativeDivisionDiverged
    module.NATIVE_REFUSALS = (Stale, UnsupportedPython, Unsupported, NativeDivisionDiverged)
    module.coverage_at = module.clip_geometry = module.native_status = lambda *a, **k: None
    module.native_version = lambda: "0.1.0"
    module.native_build_id = lambda: BUILD_ID
    for name, value in attributes.items():
        setattr(module, name, value)
    sys.modules["cftuv_native"] = module
    kernel_backend.refresh_native()
    return module


@contextlib.contextmanager
def _stage_environment(order):
    """`CFTUV_EFFECTIVE_ALPHA_BACKEND=order`, `CFTUV_MATERIALIZE_W1_BACKEND=order` и `CFTUV_SNAPSHOT_CHECK_BACKEND=order` на время блока (крюк A/B и тестов: порядок ОДНОЙ стадии мимо главного переключателя)."""

    saved = {name: os.environ.get(name) for name in host_backend.STAGE_ENVIRONMENT.values()}
    for name in saved:
        os.environ[name] = order
    try:
        yield
    finally:
        for name, value in saved.items():
            if value is None:
                os.environ.pop(name, None)
            else:
                os.environ[name] = value


def _run(bundle, *, backend=None, controller=None, workers=0):
    controller = controller or EnvelopeDebugSessionController()
    if backend is None:
        return _press(bundle, controller, workers=workers)
    from cftuv.envelope_production_export import run_production

    # здесь изолируется coverage/clip: скелет и вложение - порядками API, лист резолвера эффективной alpha и W1 материализации - средой (у `run_production` порядка этих стадий нет); прогон без аргументов проверяет умолчания
    # These tests isolate coverage/clip and their fallback ledger. The production
    # master switch with required topology is exercised by _press and _master.
    with _stage_environment("PYTHON"):
        return run_production(
            controller,
            bundle,
            frozenset(range(ROW)),
            0.25,
            source_object_key="object",
            source_data_key="mesh",
            density=None,
            workers=workers,
            kernel_backend=backend,
            skeleton_backend="PYTHON",
            embedding_backend="PYTHON",
        )


def _python(bundle, **kwargs):
    """Прогон на ЯВНОМ `PYTHON`: эталон ответа. Умолчание продукта — `NATIVE`, поэтому «прогон без заказа» эталоном быть не может."""

    return _run(bundle, backend="PYTHON", **kwargs)


def _projection(run):
    return [result_projection(item) for item in run.results]


# --------------------------------------------------------------------------
# 1. Умолчание продукта — NATIVE; явный PYTHON молчит
# --------------------------------------------------------------------------


def test_the_setting_defaults_to_native_a_chosen_python_stays_python_and_an_unknown_name_is_refused():
    assert host_backend.DEFAULT_KERNEL_BACKEND == "NATIVE"
    assert host_backend.kernel_backend_of(SimpleNamespace()) == "NATIVE"
    assert host_backend.kernel_backend_of(SimpleNamespace(kernel_backend="NATIVE")) == "NATIVE"
    assert host_backend.kernel_backend_of(SimpleNamespace(kernel_backend="PYTHON")) == "PYTHON"
    assert host_backend.normalize_kernel_backend(" native ") == "NATIVE"
    with pytest.raises(ValueError, match="unknown kernel backend"):
        host_backend.normalize_kernel_backend("RUST")
    # порядок пунктов — формат хранения в сцене (индекс): PYTHON = 0, NATIVE = 1; сцена с выбранным `PYTHON` читает его и после смены умолчания
    assert [item[0] for item in host_backend.KERNEL_BACKEND_ITEMS] == ["PYTHON", "NATIVE"]
    assert host_backend.KERNEL_BACKEND_ITEMS[1][1] == "Native (Rust)"
    assert "Default" in host_backend.KERNEL_BACKEND_ITEMS[1][2] and "Default" not in host_backend.KERNEL_BACKEND_ITEMS[0][2]


def test_the_default_press_is_the_native_press_and_names_who_computed_while_an_explicit_python_press_stays_silent(row):
    default = _run(row)
    python = _python(row)

    assert default.kernel_backend == "NATIVE" and python.kernel_backend == "PYTHON"
    assert len(default.results) == ROW
    for item in default.results:
        assert item.outcome == "NATIVE_UNAVAILABLE" and item.batch is None
        assert "compile_domain_sources_v1" in item.detail
        record = item.backend_record
        assert record.domain_topology_native_calls == 0
        assert record.domain_plan_native_calls == 0
        assert [entry[:3] for entry in record.domain_topology_refusals] == [
            ("NATIVE_UNAVAILABLE", "compile_domain_sources_v1", 1)
        ]
    # явный `PYTHON`: записи нет, строки журнала нет, в строке панели бэкенда нет
    assert all(item.backend_record is None for item in python.results)
    assert host_backend.backend_console_lines(python.results, "PYTHON", "PYTHON") == []
    assert host_backend.backend_timing_suffix(python.results, "PYTHON", "PYTHON") == ""
    assert "native:" not in production.production_timing_text(python) and "python:" not in production.production_timing_text(python)


def test_source_compiler_without_state_owner_preserves_the_named_refusal(row):
    _fake_native(
        DOMAIN_SOURCE_PLAN_SCHEMA=kernel_backend.DOMAIN_PLAN_SCHEMA,
        native_status=lambda: {"domain_topology": "available"},
        compile_domain_sources_v1=lambda _: pytest.fail("stateless compiler used for a production preparation"),
    )
    assert not kernel_backend.native_status().domain_topology_available
    for item in _run(row).results:
        assert item.outcome == "NATIVE_PORT_STALE" and item.batch is None
        assert "prepare_domain_sources_v1" in item.detail


@pytest.mark.parametrize(
    ("geometry_schema", "support_schema", "fan_schema", "density_schema", "region_schema"),
    [(0, 0, 0, 0, 0), (1, 0, 0, 0, 0), (1, 1, 0, 0, 0),
     (1, 1, 1, 0, 0), (1, 1, 1, 1, 0), (1, 1, 1, 1, 1)],
)
def test_previous_domain_owner_without_face_partition_refuses_before_build(
    row, geometry_schema, support_schema, fan_schema, density_schema, region_schema,
):
    _fake_native(
        DOMAIN_SOURCE_PLAN_SCHEMA=kernel_backend.DOMAIN_PLAN_SCHEMA, DOMAIN_PREPARATION_SCHEMA=1,
        EVALUATION_GEOMETRY_SCHEMA=geometry_schema, SUPPORT_DIRECTIONS_SCHEMA=support_schema, ANGULAR_FAN_SCHEMA=fan_schema, DENSITY_CORNER_SCHEMA=density_schema, REGION_BRIDGE_SCHEMA=region_schema,
        compile_domain_sources_v1=lambda _: pytest.fail("obsolete source compiler ran"),
        prepare_domain_sources_v1=lambda _: pytest.fail("obsolete owner was constructed"),
        bind_domain_partitions=lambda *args: pytest.fail("obsolete partition binder ran"),
        domain_coverage_scope=lambda *args: pytest.fail("obsolete owner evaluated a width"),
        native_status=lambda: {"domain_topology": "available"},
    )
    assert not kernel_backend.native_status().domain_topology_available
    for item in _run(row).results:
        assert item.outcome == "NATIVE_PORT_STALE" and item.batch is None
        assert "evaluation geometry schema 1" in item.detail
        assert "support directions schema 1" in item.detail
        assert "angular fan schema 1" in item.detail
        assert "density corner schema 1" in item.detail
        assert "region bridge schema 1" in item.detail
        assert "face partition schema 1" in item.detail
        assert item.backend_record.domain_geometry_native_calls == 0


def test_topology_only_wheel_refuses_missing_source_compilation_before_materialization(row):
    _fake_native(
        native_status=lambda: {"domain_topology": "available"},
        build_domain_topology_v1=lambda _request: pytest.fail("topology ran before plan compilation"),
    )
    assert not kernel_backend.native_status().domain_topology_available
    run = _run(row)
    assert len(run.results) == ROW
    for item in run.results:
        assert item.outcome == "NATIVE_UNAVAILABLE" and item.batch is None
        assert "installed native wheel lacks compile_domain_sources_v1" in item.detail


def test_the_installed_topology_builds_the_same_domains_as_the_reference(row, monkeypatch):
    monkeypatch.delitem(sys.modules, "cftuv_native")
    kernel_backend.refresh_native()
    module, _detail = kernel_backend._native()
    if module is None:
        pytest.skip("native integration requires the installed wheel")
    native = _run(row)
    reference = _python(row)
    assert _projection(native) == _projection(reference)
    assert len(native.results) == ROW
    assert all(item.backend_record.domain_topology_native_calls == 1 for item in native.results)
    assert all(item.backend_record.domain_plan_native_calls == 1 for item in native.results)
    assert f"native source plans {ROW}" in " ".join(host_backend.backend_console_lines(native.results, "NATIVE"))


def test_structural_only_compiler_is_rejected_before_angular_profile_selection(row):
    _fake_native(
        native_status=lambda: {"domain_topology": "available"},
        compile_domain_sources_v1=lambda _request: pytest.fail("incompatible compiler was invoked"),
    )
    assert not kernel_backend.native_status().domain_topology_available
    result = _run(row)
    assert len(result.results) == ROW
    assert all(item.outcome == "NATIVE_PORT_STALE" and item.batch is None for item in result.results)


@pytest.mark.parametrize("name", ["PYTHON", "NATIVE"])
def test_a_press_of_the_backend_the_process_already_runs_never_clears_the_clip_memo(row, monkeypatch, name):
    from cftuv_envelope.materialize.clip_memo import MEMO

    cleared = []
    monkeypatch.setattr(host_backend, "_LAST_BACKEND", [name])
    monkeypatch.setattr(MEMO, "clear", lambda: cleared.append(1))
    _run(row, backend=name)
    _run(row, backend=name, controller=EnvelopeDebugSessionController())
    assert cleared == []


# Правило «умолчание бэкенда названо одним местом (главный переключатель), у стадии умолчания нет» - исполняемое, в `tests/test_architecture.py`
# (`test_every_backend_default_of_the_host_is_the_one_named_constant`, красный контроль, одна настройка сцены).


# --------------------------------------------------------------------------
# 2. Заказ называет исполнителя
# --------------------------------------------------------------------------


def test_isolated_coverage_clip_without_the_wheel_gives_the_python_answer_and_names_every_computed_domain(row):
    reference = _python(row)
    native = _run(row, backend="NATIVE")

    assert native.kernel_backend == "NATIVE"
    assert _projection(native) == _projection(reference)
    assert [item.content_digest for item in native.results] == [item.content_digest for item in reference.results]
    records = [item.backend_record for item in native.results]
    assert all(record is not None and record.requested == "NATIVE" for record in records)
    assert all(record.ran == "python" and record.native_calls == 0 for record in records)
    # Точки диспетчеризации ядра подключены не везде: «колеса нет» и «домен не позвал ни одной операции» — разные названные исходы.
    allowed = {"NATIVE_UNAVAILABLE", "NATIVE_NOT_REACHED"}
    assert all(record.outcomes and set(record.outcomes) <= allowed for record in records)
    lines = host_backend.backend_console_lines(native.results, "NATIVE")
    assert len(lines) == 1 and lines[0].startswith("[CFTUV][Production] BACKEND native: coverage/clip 0 | python: coverage/clip " + str(ROW))
    assert "NATIVE_UNAVAILABLE: patch" in lines[0] or "NATIVE_NOT_REACHED: patch" in lines[0]
    assert lines[0].endswith(" | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology")  # `_run` изолирует покрытие и резку: остальные стадии заказаны на PYTHON порядками API
    assert f" | native: coverage/clip 0 | python: coverage/clip {ROW}" in production.production_timing_text(native)


def test_no_press_replaces_a_name_in_the_kernel_and_the_backends_give_the_same_answer(row):
    """Диспетчеры подключены в самом ядре: ни `PYTHON`, ни `NATIVE` ничего не ставит в процесс (подмены имён нет), воркер и главный процесс равны с первого домена."""

    from cftuv_envelope.materialize import clip
    from cftuv_envelope.wavefront import coverage

    oracles = (clip.clip_geometry, coverage._coverage_at)
    for name in ("install_dispatch", "uninstall_dispatch", "dispatch_installed"):
        assert not hasattr(kernel_backend, name) and not hasattr(host_backend, name), name
    python = _python(row)
    native = _run(row, backend="NATIVE", controller=EnvelopeDebugSessionController())
    again = _python(row, controller=EnvelopeDebugSessionController())
    assert (clip.clip_geometry, coverage._coverage_at) == oracles
    assert clip.clip_geometry is not kernel_backend.clip_compute
    assert _projection(again) == _projection(native) == _projection(python)


def test_a_native_press_after_a_python_press_recomputes_and_never_reads_the_python_cache(row):
    controller = EnvelopeDebugSessionController()
    python = _python(row, controller=controller)
    assert python.counter(production.PRODUCTION_RESULT_CACHE_MISS) == ROW

    native = _run(row, backend="NATIVE", controller=controller)
    assert (native.counter(production.PRODUCTION_RESULT_CACHE_HIT), native.counter(production.PRODUCTION_RESULT_CACHE_MISS)) == (0, ROW)
    assert all(item.placement != PLACEMENT_CACHED for item in native.results)

    again = _run(row, backend="NATIVE", controller=controller)
    assert (again.counter(production.PRODUCTION_RESULT_CACHE_HIT), again.counter(production.PRODUCTION_RESULT_CACHE_MISS)) == (ROW, 0)
    assert all(item.placement == PLACEMENT_CACHED for item in again.results)
    # Домен из кэша не считался в этом прогоне: в счёт исполнителей он не идёт, а назван отдельно.
    line = host_backend.backend_console_lines(again.results, "NATIVE", "PYTHON", "PYTHON")[0]
    assert line == f"[CFTUV][Production] BACKEND native: coverage/clip 0 | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology | cached {ROW}"

    back = _python(row, controller=controller)
    assert (back.counter(production.PRODUCTION_RESULT_CACHE_HIT), back.counter(production.PRODUCTION_RESULT_CACHE_MISS)) == (ROW, 0)


def test_the_backend_travels_with_the_task_and_the_record_comes_back_from_the_worker(row, pool):
    tasks: list = []
    original = pool.run

    def spy(batch):
        tasks.extend(batch)
        return original(batch)

    pool.run = spy
    run = _run(row, backend="NATIVE", workers=2)

    assert tasks and {task.backend for task in tasks} == {"NATIVE"}
    assert all(item.backend_record is not None and item.backend_record.requested == "NATIVE" for item in run.results)
    assert all(item.placement == production.PLACEMENT_WORKER for item in run.results)
    assert _projection(run) == _projection(_python(row))

    # заказ без слова — умолчание продукта, оно едет в задачу воркера; явный `PYTHON` едет как есть
    tasks.clear()
    _run(row, controller=EnvelopeDebugSessionController(), workers=2)
    assert tasks and {task.backend for task in tasks} == {"NATIVE"}
    tasks.clear()
    _python(row, controller=EnvelopeDebugSessionController(), workers=2)
    assert tasks and {task.backend for task in tasks} == {"PYTHON"}


def test_the_task_default_is_the_product_default_and_a_task_pickles_with_its_backend():
    task = pool_module.DomainTaskV1(1, 0, "d", None, None, "0.25", frozenset())
    assert task.backend == "NATIVE" == host_backend.DEFAULT_KERNEL_BACKEND
    assert pickle.loads(pickle.dumps(task)).backend == "NATIVE"
    assert pickle.loads(pickle.dumps(pool_module.DomainTaskV1(1, 0, "d", None, None, "0.25", frozenset(), backend="PYTHON"))).backend == "PYTHON"


def test_a_backend_switch_clears_the_clip_memo_once_per_switch(row, monkeypatch):
    from cftuv_envelope.materialize.clip_memo import MEMO

    cleared = []
    monkeypatch.setattr(host_backend, "_LAST_BACKEND", ["PYTHON"])
    monkeypatch.setattr(MEMO, "clear", lambda: cleared.append(host_backend._LAST_BACKEND[0]))
    _python(row)
    _run(row, backend="NATIVE")
    _run(row, backend="NATIVE", controller=EnvelopeDebugSessionController())
    _run(row, controller=EnvelopeDebugSessionController())  # без заказа — умолчание продукта, тот же `NATIVE`: сброса нет
    _python(row, controller=EnvelopeDebugSessionController())
    assert cleared == ["PYTHON", "NATIVE"]  # метка читается ДО записи: первый сброс — при уходе с PYTHON, второй — при возврате


def test_an_installed_native_module_changes_the_identity_not_the_answer(row):
    module = _fake_native()

    assert host_backend.backend_identity_of("NATIVE", "PYTHON", "PYTHON", "PYTHON", "PYTHON", "PYTHON", frame_backend="PYTHON", density_backend="PYTHON", angular_backend="PYTHON", chain_station_backend="PYTHON") == f"NATIVE:{BUILD_ID}"
    assert host_backend.backend_identity_of("PYTHON", "PYTHON", "PYTHON", "PYTHON", "PYTHON", "PYTHON") == "PYTHON"
    # сертификат вложения, лист эффективной alpha и W1 материализации без слова - как главный переключатель (`NATIVE`): идентичность несёт и их
    assert host_backend.backend_identity_of("NATIVE", "PYTHON") == f"NATIVE:{BUILD_ID}|snap_embedding=NATIVE:{BUILD_ID}|effective_alpha=NATIVE:{BUILD_ID}|materialize_w1=NATIVE:{BUILD_ID}|snapshot_check=NATIVE:{BUILD_ID}|frame=NATIVE:{BUILD_ID}|density=NATIVE:{BUILD_ID}|angular=NATIVE:{BUILD_ID}|chain_station=NATIVE:{BUILD_ID}"
    assert _projection(_run(row, backend="NATIVE")) == _projection(_python(row))
    # другая сборка при том же номере колеса — другая идентичность (ключи кэшей не читают результат прежней сборки)
    module.native_build_id = lambda: "cd" * 32
    kernel_backend.refresh_native()
    assert host_backend.backend_identity_of("NATIVE", "PYTHON", "PYTHON", "PYTHON", "PYTHON", "PYTHON", frame_backend="PYTHON", density_backend="PYTHON", angular_backend="PYTHON", chain_station_backend="PYTHON") == "NATIVE:" + "cd" * 32


# --------------------------------------------------------------------------
# 3. Ключи не смешиваются
# --------------------------------------------------------------------------


def test_the_execution_identity_adds_the_backend_to_the_code_fingerprint_and_leaves_the_fingerprint_alone(monkeypatch):
    kernel_fingerprint, host_fingerprint = content_key.code_identity()
    for variable in host_backend.STAGE_ENVIRONMENT.values():
        monkeypatch.setenv(variable, "PYTHON")  # лист эффективной alpha и W1 материализации идут за главным переключателем; здесь они изолированы средой (порядка этих стадий у `execution_identity` нет)
    assert content_key.execution_identity("PYTHON", "PYTHON", "PYTHON") == (kernel_fingerprint, host_fingerprint, "PYTHON")
    assert content_key.execution_identity("NATIVE", "PYTHON", "PYTHON") == (kernel_fingerprint, host_fingerprint, "NATIVE:unavailable|domain_topology=PYTHON")
    assert content_key.execution_identity("PYTHON", "PYTHON") == (kernel_fingerprint, host_fingerprint, "PYTHON")  # стадия без слова - как главный переключатель
    assert content_key.execution_identity("PYTHON") == (kernel_fingerprint, host_fingerprint, "PYTHON")
    assert content_key.execution_identity("PYTHON", "PYTHON", "NATIVE") == (kernel_fingerprint, host_fingerprint, "PYTHON|snap_embedding=NATIVE:unavailable")
    for variable in host_backend.STAGE_ENVIRONMENT.values():
        monkeypatch.delenv(variable)
    assert content_key.execution_identity("NATIVE", "PYTHON", "PYTHON") == (
        kernel_fingerprint,
        host_fingerprint,
        "NATIVE:unavailable|effective_alpha=NATIVE:unavailable|materialize_w1=NATIVE:unavailable|snapshot_check=NATIVE:unavailable|frame=NATIVE:unavailable|density=NATIVE:unavailable|angular=NATIVE:unavailable|chain_station=NATIVE:unavailable",
    )  # умолчание: обе стадии идут за переключателем
    assert len(content_key.code_identity()) == 2
    for variable in host_backend.STAGE_ENVIRONMENT.values():
        monkeypatch.setenv(variable, "PYTHON")
    # с колесом идентичность исполнения несёт отпечаток сборки (`native_build_id()`), а не номер колеса
    _fake_native()
    assert content_key.execution_identity("NATIVE", "PYTHON", "PYTHON") == (kernel_fingerprint, host_fingerprint, f"NATIVE:{BUILD_ID}|domain_topology=PYTHON")


def test_the_content_key_and_the_result_slot_carry_the_backend(row):
    first = content_key.result_slot("0.25", "UV", "TOPOLOGY", "LIFT", "PYTHON")
    assert first != content_key.result_slot("0.25", "UV", "TOPOLOGY", "LIFT", f"NATIVE:{BUILD_ID}")
    # без идентичности слот несёт идентичность умолчания продукта (без колеса — `NATIVE:unavailable`), а не молчаливый `PYTHON`
    default = content_key.result_slot("0.25", "UV", "TOPOLOGY", "LIFT")
    assert default == content_key.result_slot("0.25", "UV", "TOPOLOGY", "LIFT", host_backend.backend_identity_of(host_backend.DEFAULT_KERNEL_BACKEND))
    assert default == content_key.result_slot("0.25", "UV", "TOPOLOGY", "LIFT", "NATIVE:unavailable|skeleton=NATIVE:unavailable|snap_embedding=NATIVE:unavailable|effective_alpha=NATIVE:unavailable|materialize_w1=NATIVE:unavailable|snapshot_check=NATIVE:unavailable|frame=NATIVE:unavailable|density=NATIVE:unavailable|angular=NATIVE:unavailable|chain_station=NATIVE:unavailable") != first
    assert content_key.execution_identity() == content_key.execution_identity(host_backend.DEFAULT_KERNEL_BACKEND)
    assert content_key.result_slot("0.25", "UV", "TOPOLOGY", "LIFT", f"NATIVE:{BUILD_ID}") != content_key.result_slot(
        "0.25", "UV", "TOPOLOGY", "LIFT", "NATIVE:" + "cd" * 32
    )


def test_a_native_press_after_a_python_press_does_not_take_results_from_the_content_store(row):
    """Хранилище по содержимому: ключ и слот результата несут бэкенд, поэтому другой бэкенд не читает чужую запись."""

    controller = EnvelopeDebugSessionController()
    _python(row, controller=controller)

    from cftuv.envelope_production_export import _slot

    python_run = SimpleNamespace(
        alpha_text="0.25", uv_policy_id="UV", uv_context=None, topology_law="T", backend_id="PYTHON", decal_offset=""
    )
    native_run = SimpleNamespace(
        alpha_text="0.25", uv_policy_id="UV", uv_context=None, topology_law="T", backend_id=f"NATIVE:{BUILD_ID}", decal_offset=""
    )
    assert _slot(python_run) != _slot(native_run)

    native = _run(row, backend="NATIVE", controller=controller)
    assert native.counter(production.PRODUCTION_CONTENT_RESULT_REUSED) == 0
    assert native.counter(production.PRODUCTION_RESULT_CACHE_MISS) == ROW


# --------------------------------------------------------------------------
# 4. Строка журнала
# --------------------------------------------------------------------------


def _record(ran, patch, *outcomes):
    from cftuv_envelope.backend import BackendRecordV1

    calls = {"native": (3, 0), "python": (0, 3), "mixed": (2, 1)}[ran]
    return SimpleNamespace(
        patch_id=patch,
        placement=PLACEMENT_PARENT,
        backend_record=BackendRecordV1("NATIVE", *calls, tuple((name, "clip", 1, "detail") for name in outcomes)),
    )


def test_the_journal_line_names_native_python_mixed_cached_and_the_patches_of_every_fallback():
    results = [_record("native", patch) for patch in range(120)]
    results += [_record("python", 7, "NATIVE_PORT_STALE"), _record("python", 9, "NATIVE_PORT_STALE")]
    results.pop(7)
    results.pop(8)  # патчи 7 и 9 заменены записями с откатом
    summary = host_backend.backend_summary(results, "NATIVE", "PYTHON")

    tally = summary.stage("coverage_clip")
    assert (tally.native, tally.python, summary.cached) == (118, 2, 0)
    assert host_backend.backend_text(summary) == "native: coverage/clip 118 | python: coverage/clip 2 (NATIVE_PORT_STALE: patch 7, 9) | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology"
    assert host_backend.backend_console_lines(results, "NATIVE", "PYTHON") == [
        "[CFTUV][Production] BACKEND native: coverage/clip 118 | python: coverage/clip 2 (NATIVE_PORT_STALE: patch 7, 9) | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology"
    ]
    # строка панели: те же части без причин; стадия на PYTHON по порядку API в ней не называется
    assert host_backend.backend_timing_suffix(results, "NATIVE", "PYTHON") == " | native: coverage/clip 118 | python: coverage/clip 2"


def test_the_journal_line_counts_mixed_and_cached_domains_and_caps_the_patch_list():
    results = [_record("mixed", patch, "NATIVE_PORT_UNSUPPORTED") for patch in range(15)]
    results.append(SimpleNamespace(patch_id=99, placement=PLACEMENT_CACHED, backend_record=None))
    results.append(SimpleNamespace(patch_id=98, placement=PLACEMENT_PARENT, backend_record=None))  # отказ входа: исполнителя не было
    text = host_backend.backend_text(host_backend.backend_summary(results, "NATIVE", "PYTHON"))

    assert text.startswith("native: coverage/clip 0 | python: coverage/clip 15 (NATIVE_PORT_UNSUPPORTED: patch 0, 1, 2")  # домен со смешанным счётом - в откатах
    assert "... (+3))" in text and text.endswith(" | cached 1")
    assert text.count("patch") == 1


def test_a_domain_that_called_no_native_operation_is_named_not_reached_in_the_line():
    from cftuv_envelope.backend import BackendRecordV1

    result = SimpleNamespace(patch_id=4, placement=PLACEMENT_PARENT, backend_record=BackendRecordV1("NATIVE", 0, 0))
    assert host_backend.backend_text(host_backend.backend_summary([result], "NATIVE", "PYTHON")) == (
        "native: coverage/clip 0 | python: coverage/clip 1 (NATIVE_NOT_REACHED: patch 4) | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology"
    )


def test_the_panel_line_names_not_reached_domains_apart_from_python_fallbacks():
    """BACKEND_NOT_REACHED_SPLIT_V1: на тике ширины покрытие из шаблона считает `instantiate` под W1, у покрытия/резки нет ни одной операции (`NATIVE_NOT_REACHED`);
    строка панели без причин не называет такие домены `python:` (откатом на Python, которого не было), а считает их отдельной частью `not reached:`."""

    from cftuv_envelope.backend import BackendRecordV1

    results = [_record("native", patch) for patch in range(5)]
    results += [SimpleNamespace(patch_id=10 + patch, placement=PLACEMENT_PARENT, backend_record=BackendRecordV1("NATIVE", 0, 0)) for patch in range(89)]
    results.append(_record("python", 200, "NATIVE_PORT_STALE"))
    summary = host_backend.backend_summary(results, "NATIVE", "PYTHON")
    tally = summary.stage("coverage_clip")
    assert (tally.native, tally.python, tally.not_reached) == (5, 90, 89)
    assert host_backend.backend_timing_suffix(results, "NATIVE", "PYTHON") == " | native: coverage/clip 5 | python: coverage/clip 1 | not reached: coverage/clip 89"
    # журнал с причинами - прежний счёт: исход назван в скобках
    assert host_backend.backend_text(summary).startswith("native: coverage/clip 5 | python: coverage/clip 90 (NATIVE_NOT_REACHED: patch 10, 11")
    only_unreached = results[:94]
    assert host_backend.backend_timing_suffix(only_unreached, "NATIVE", "PYTHON") == " | native: coverage/clip 5 | not reached: coverage/clip 89"


# --------------------------------------------------------------------------
# 5. Внешний воркер берёт каталог нативного ядра у родителя
# --------------------------------------------------------------------------


def test_an_external_worker_gets_the_native_package_directory_when_the_parent_finds_it(monkeypatch, tmp_path):
    package = tmp_path / "modules" / "cftuv_native"
    package.mkdir(parents=True)
    (package / "__init__.py").write_text("", encoding="utf-8")
    real = pool_module.package_directory
    monkeypatch.setattr(
        pool_module, "package_directory", lambda name: str(package) if name == "cftuv_native" else real(name)
    )
    pool = pool_module.DomainPool(1, external_python=sys.executable)
    _python, specification, _host = pool._external_plan()
    assert str(tmp_path / "modules") in specification["sys_path"]
    assert specification["after_stdlib"] is True

    monkeypatch.setattr(pool_module, "package_directory", lambda name: None if name == "cftuv_native" else real(name))
    _python, without, _host = pool._external_plan()
    assert str(tmp_path / "modules") not in without["sys_path"]
    assert pool_module.OPTIONAL_HOST_PACKAGES == ("cftuv_native",)


# --------------------------------------------------------------------------
# 6. Поздний отказ порта после частичных эффектов называет домен
# --------------------------------------------------------------------------


@pytest.mark.parametrize(
    "outcome, detail",
    [
        ("NATIVE_PARTIAL_EFFECTS_REFUSED", "NativePortUnsupported: late"),
        ("NATIVE_DIVISION_DIVERGED", "NativeDivisionDiverged: the generic division fallback did not finish"),
    ],
)
def test_a_domain_refusal_of_the_native_core_names_the_domain_whatever_the_stage_returned(outcome, detail):
    @host_backend.with_kernel_backend
    def produce(patch_id, domain_id):
        # стадию, проглотившую исключение, имитирует результат, вернувшийся как ни в чём не бывало
        kernel_backend._SCOPE.get().note_refusal("clip", kernel_backend.BackendOutcomeV1(outcome), detail)
        return production._refusal(patch_id, domain_id, "MATERIALIZED", "", 1.5)

    refused = produce(7, "domain-7", backend="NATIVE")

    assert (refused.outcome, refused.patch_id, refused.domain_id, refused.seconds) == (outcome, 7, "domain-7", 1.5)
    assert detail in refused.detail
    assert refused.backend_record.outcomes == (outcome,) and refused.backend_record.ran == "python"
    # под явным `PYTHON` ничего не записывается и ничего не называется; без слова — умолчание продукта, оно называет исполнителя
    @host_backend.with_kernel_backend
    def plain(patch_id, domain_id):
        return production._refusal(patch_id, domain_id, "MATERIALIZED", "")

    assert plain(7, "domain-7", backend="PYTHON", skeleton_backend="PYTHON", embedding_backend="PYTHON").outcome == "MATERIALIZED"
    assert plain(7, "domain-7", backend="PYTHON", skeleton_backend="PYTHON", embedding_backend="PYTHON").backend_record is None
    assert plain(7, "domain-7").backend_record is not None and plain(7, "domain-7").backend_record.requested == "NATIVE"


def test_a_press_whose_native_coverage_refuses_late_names_every_domain_instead_of_computing_on_dirty_state(row):
    module = _fake_native()
    Unsupported = module.NativePortUnsupported
    asked = []

    def late(partition, alpha, work_budget=None, store=None, traces=None):
        asked.append(1)
        work_budget.gcd_operations += 1  # порт успел заплатить, а потом отказал по имени
        raise Unsupported("a sort of 64 nodes or more")

    module.coverage_at = late
    kernel_backend.refresh_native()

    native = _run(row, backend="NATIVE")

    assert asked
    assert {item.outcome for item in native.results} == {"NATIVE_PARTIAL_EFFECTS_REFUSED"}
    assert all(item.batch is None and item.detail.startswith("coverage: Unsupported: a sort of 64 nodes") for item in native.results)
    line = host_backend.backend_console_lines(native.results, "NATIVE")[0]
    assert "NATIVE_PARTIAL_EFFECTS_REFUSED: patch" in line
    # тот же заказ с честным откатом (ничего не тронуто) даёт ответ эталона
    def clean(partition, alpha, work_budget=None, store=None, traces=None):
        raise Unsupported("declined before any effect")

    module.coverage_at = clean
    kernel_backend.refresh_native()
    assert _projection(_run(row, backend="NATIVE", controller=EnvelopeDebugSessionController())) == _projection(_python(row))


def test_a_press_whose_native_division_diverges_refuses_every_domain_by_name_and_never_asks_the_oracle(row):
    """`NativeDivisionDiverged`: эталон на этом входе не завершился бы, поэтому домен отказан `NATIVE_DIVISION_DIVERGED`, а не откатом на Python."""

    module = _fake_native()
    asked = []

    def diverge(partition, alpha, work_budget=None, store=None, traces=None):
        asked.append(1)
        raise module.NativeDivisionDiverged("the generic division fallback did not finish")

    module.coverage_at = diverge
    kernel_backend.refresh_native()

    native = _run(row, backend="NATIVE")

    assert asked
    assert {item.outcome for item in native.results} == {"NATIVE_DIVISION_DIVERGED"}
    assert all(item.batch is None and item.detail.startswith("coverage: NativeDivisionDiverged") for item in native.results)
    assert all(item.backend_record.outcomes == ("NATIVE_DIVISION_DIVERGED",) for item in native.results)
    assert "NATIVE_DIVISION_DIVERGED: patch" in host_backend.backend_console_lines(native.results, "NATIVE")[0]


def test_a_press_whose_native_core_breaks_down_before_any_effect_gives_the_python_answer_and_names_the_defect(row):
    """Дефект порта до эффектов (вход, который расширение не несёт; паника Rust): домен считает эталон, ответ тот же, а в строке журнала — `NATIVE_INTERNAL_ERROR`."""

    module = _fake_native()

    def panic(partition, alpha, work_budget=None, store=None, traces=None):
        raise RuntimeError("Session.coverage_at: native panic: index out of bounds")

    module.coverage_at = panic
    kernel_backend.refresh_native()

    native = _run(row, backend="NATIVE", controller=EnvelopeDebugSessionController())

    assert _projection(native) == _projection(_python(row))
    assert all("NATIVE_INTERNAL_ERROR" in item.backend_record.outcomes for item in native.results if item.placement != PLACEMENT_CACHED)
    line = host_backend.backend_console_lines(native.results, "NATIVE")[0]
    assert "NATIVE_INTERNAL_ERROR: patch" in line


# --------------------------------------------------------------------------
# 7. Поток живой ширины задаёт бэкенд сам
# --------------------------------------------------------------------------


def test_a_worker_thread_gets_its_backend_from_its_own_argument_and_not_from_the_thread_that_started_it(row):
    import threading

    results: dict = {}

    def work(name, backend):
        results[name] = _run(row, backend=backend, controller=EnvelopeDebugSessionController())

    with kernel_backend.use_backend("NATIVE"):
        thread = threading.Thread(target=work, args=("python_inside_native", "PYTHON"))
        thread.start()
        thread.join()
    with kernel_backend.use_backend("PYTHON"):
        thread = threading.Thread(target=work, args=("native_inside_python", "NATIVE"))
        thread.start()
        thread.join()

    assert all(item.backend_record is None for item in results["python_inside_native"].results)
    assert all(item.backend_record is not None and item.backend_record.requested == "NATIVE" for item in results["native_inside_python"].results)
    assert _projection(results["python_inside_native"]) == _projection(results["native_inside_python"])


def test_the_live_width_thread_passes_the_backend_of_the_last_build_to_run_production():
    import ast
    import dataclasses
    from pathlib import Path

    from cftuv.envelope_width_live import LastProductionBuildV1

    defaults = {item.name: item.default for item in dataclasses.fields(LastProductionBuildV1)}
    assert defaults["kernel_backend"] == "NATIVE" and defaults["skeleton_backend"] is None and defaults["embedding_backend"] is None  # стадии - как главный переключатель
    path = Path(__file__).resolve().parents[1] / "cftuv" / "envelope_width_live.py"
    tree = ast.parse(path.read_text(encoding="utf-8"))
    begin = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == "_begin")
    compute = next(node for node in ast.walk(begin) if isinstance(node, ast.FunctionDef) and node.name == "compute")
    # снято в главном потоке из записи кнопки, а не прочитано потоком из настроек
    captured = [
        node
        for node in begin.body
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id == "kernel_backend"
    ]
    assert len(captured) == 1 and ast.unparse(captured[0].value) == "record.kernel_backend"
    skeleton = [
        node
        for node in begin.body
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id == "skeleton_backend"
    ]
    assert len(skeleton) == 1 and ast.unparse(skeleton[0].value) == "record.skeleton_backend"
    embedding = [
        node
        for node in begin.body
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id == "embedding_backend"
    ]
    assert len(embedding) == 1 and ast.unparse(embedding[0].value) == "record.embedding_backend"
    calls = [node for node in ast.walk(compute) if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "run_production"]
    assert len(calls) == 1
    passed = {item.arg: ast.unparse(item.value) for item in calls[0].keywords}
    assert passed.get("kernel_backend") == "kernel_backend" and passed.get("skeleton_backend") == "skeleton_backend"
    assert passed.get("embedding_backend") == "embedding_backend"  # живая ширина считает ТЕМИ ЖЕ порядками, что и кнопка, - на всех стадиях
    assert "record" not in {node.id for node in ast.walk(compute) if isinstance(node, ast.Name)}


# --------------------------------------------------------------------------
# 8. Главный переключатель один
# --------------------------------------------------------------------------


def _master(bundle, master, *, controller=None, workers=0):
    """Прогон ТОЛЬКО с главным переключателем: порядки стадий выводит продукт (в API стадий не названо)."""

    from cftuv.envelope_production_export import run_production

    return run_production(
        controller or EnvelopeDebugSessionController(),
        bundle,
        frozenset(range(ROW)),
        0.25,
        source_object_key="object",
        source_data_key="mesh",
        density=None,
        workers=workers,
        kernel_backend=master,
    )


def test_the_stage_orders_come_from_the_master_switch_in_one_place_and_cover_every_kernel_stage(monkeypatch):
    import dataclasses
    import inspect

    # MATERIALIZE_W1_NATIVE_DEFAULT_V1: every stage, W1 of the MATERIALIZE chain included, follows the master switch
    assert host_backend.stage_orders("PYTHON").as_arguments() == ("PYTHON",) * 6
    assert host_backend.stage_orders("NATIVE").as_arguments() == ("NATIVE",) * 6
    assert host_backend.stage_orders().as_arguments() == (host_backend.DEFAULT_KERNEL_BACKEND,) * 6
    for field, position in (("skeleton_backend", 1), ("embedding_backend", 2), ("effective_alpha_backend", 3), ("materialize_backend", 4), ("snapshot_check_backend", 5)):
        expected = ["NATIVE"] * 6
        expected[position] = "PYTHON"
        assert host_backend.stage_orders("NATIVE", **{field: "PYTHON"}).as_arguments() == tuple(expected)
    assert host_backend.stage_orders("NATIVE", frame_backend="PYTHON").as_keywords() == {"frame_backend": "PYTHON", "density_backend": "NATIVE", "angular_backend": "NATIVE", "chain_station_backend": "NATIVE", "domain_topology_backend": "NATIVE"}
    with pytest.raises(ValueError, match="unknown kernel backend"):
        host_backend.stage_orders("NATIVE", skeleton_backend="RUST")
    # КАЖДАЯ стадия ядра принадлежит главному переключателю: новый аргумент `use_backend` без поля порядка, подписи и признака статуса красит этот тест
    stages = [name for name, _label in host_backend.STAGES]
    assert stages == [item.name for item in dataclasses.fields(host_backend.StageOrdersV1)]
    signature = inspect.signature(kernel_backend.use_backend)
    # Density — публичная стадия, но API ядра сохраняет шесть позиционных аргументов.
    density = signature.parameters["density_backend"]
    assert density.kind is inspect.Parameter.KEYWORD_ONLY
    assert density.default is kernel_backend.KernelBackendV1.PYTHON
    assert (kernel_backend.DENSITY, kernel_backend.ANGULAR, kernel_backend.CHAIN_STATION) == tuple(stages[-4:-1])
    assert stages[-1] == "domain_topology"
    stage_arguments = [name for name in signature.parameters if name not in ("borrowed_ledger", "density_backend", "frame_backend", "angular_backend", "chain_station_backend", "domain_topology_backend")]
    monkeypatch.delenv("CFTUV_DENSITY_BACKEND", raising=False)
    assert host_backend.resolve_density_backend("NATIVE") == "NATIVE"
    assert len(stage_arguments) == len(stages) - 5, (stage_arguments, stages)
    assert host_backend.stage_orders().as_keywords() == {"frame_backend": "NATIVE", "density_backend": "NATIVE", "angular_backend": "NATIVE", "chain_station_backend": "NATIVE", "domain_topology_backend": "NATIVE"}
    assert {kernel_backend.SKELETON, kernel_backend.EMBEDDING} <= set(stages)
    assert set(host_backend._STATUS_FLAGS) == set(stages)
    assert all(hasattr(kernel_backend.NativeStatusV1, flag) for flag in host_backend._STATUS_FLAGS.values())
    # блок ядра, открытый порядками главного переключателя: PYTHON - без журнала, NATIVE - журнал заказывает каждую стадию
    with host_backend.entered_backend("PYTHON") as ledger:
        assert ledger is None
        assert (kernel_backend.active_backend(), kernel_backend.active_skeleton_backend(), kernel_backend.active_embedding_backend()) == (kernel_backend.KernelBackendV1.PYTHON,) * 3
    with host_backend.entered_backend("NATIVE") as ledger:
        assert (ledger.requested, ledger.skeleton_requested, ledger.embedding_requested) == ("NATIVE",) * 3
        assert (kernel_backend.active_backend(), kernel_backend.active_skeleton_backend(), kernel_backend.active_embedding_backend()) == (kernel_backend.KernelBackendV1.NATIVE,) * 3
        assert ledger.density_requested == kernel_backend.KernelBackendV1.NATIVE.value
        assert kernel_backend.active_density_backend() is kernel_backend.KernelBackendV1.NATIVE


@pytest.mark.parametrize("master", ["PYTHON", "NATIVE"])
def test_the_master_switch_alone_orders_every_stage_in_the_parent_the_pool_workers_and_the_records(row, pool, master):
    tasks: list = []
    original = pool.run

    def spy(batch):
        tasks.extend(batch)
        return original(batch)

    pool.run = spy
    pooled = _master(row, master, workers=2)
    inline = _master(row, master)

    for run in (pooled, inline):
        assert (run.kernel_backend, run.skeleton_backend, run.embedding_backend) == (master,) * 3
    # воркеры пула получают порядки ВСЕХ стадий готовыми именами
    assert tasks and {(task.backend, task.skeleton_backend, task.embedding_backend) for task in tasks} == {(master,) * 3}
    assert all(item.placement == production.PLACEMENT_WORKER for item in pooled.results)
    if master == "PYTHON":
        assert all(item.backend_record is None for item in (*pooled.results, *inline.results))
        assert host_backend.backend_console_lines(pooled.results, "PYTHON") == [] and host_backend.backend_timing_suffix(inline.results, "PYTHON") == ""
    else:
        for item in (*pooled.results, *inline.results):
            record = item.backend_record
            assert (record.requested, record.skeleton_requested, record.embedding_requested) == ("NATIVE",) * 3
        for run in (pooled, inline):
            line = host_backend.backend_console_lines(run.results, run.kernel_backend, run.skeleton_backend, run.embedding_backend)[0]
            assert "native: coverage/clip " in line and ", skeleton " in line and ", embedding " in line and [part for part in line.split(" | ") if part.startswith("ordered python:")] == []
    assert _projection(pooled) == _projection(inline)
    if master == "PYTHON":
        assert _projection(inline) == _projection(_python(row))
    else:
        assert all(item.outcome == "NATIVE_UNAVAILABLE" for item in (*pooled.results, *inline.results))


def test_the_task_the_run_and_the_live_width_record_settle_every_stage_from_the_master_switch():
    from cftuv.envelope_width_live import LastProductionBuildV1

    def task(**orders):
        return pool_module.DomainTaskV1(1, 0, "d", None, None, "0.25", frozenset(), **orders)

    def record(**orders):
        return LastProductionBuildV1(
            source_name="s", source_object_key=1, source_data_key=2, source_digest="d", analysis_bundle=None, selected=frozenset(),
            density=None, stretch_percent=20, invalidation_count=0, preview_inputs=None, width=0.25, **orders,
        )

    for make, master in ((task, "backend"), (record, "kernel_backend")):
        for name in ("PYTHON", "NATIVE"):
            built = make(**{master: name})
            assert (getattr(built, master), built.skeleton_backend, built.embedding_backend) == (name,) * 3
        # явный постадийный порядок (API) остаётся как есть и переживает пикл
        mixed = make(**{master: "PYTHON"}, skeleton_backend="NATIVE")
        assert (getattr(mixed, master), mixed.skeleton_backend, mixed.embedding_backend) == ("PYTHON", "NATIVE", "PYTHON")
        assert make().embedding_backend == "NATIVE" == make().skeleton_backend
    assert pickle.loads(pickle.dumps(task(backend="PYTHON"))).embedding_backend == "PYTHON"


def test_the_panel_has_one_dropdown_and_one_status_line_and_the_button_passes_only_the_master_switch():
    import ast
    from pathlib import Path

    from cftuv.envelope_kernel_backend import draw_kernel_backend_row

    source = (Path(__file__).resolve().parents[1] / "cftuv" / "envelope_production_operator.py").read_text(encoding="utf-8")
    tree = ast.parse(source)
    group = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "HOTSPOTUV_DecalMeshSettings")
    backend_properties = [node.target.id for node in group.body if isinstance(node, ast.AnnAssign) and "backend" in node.target.id]
    assert backend_properties == ["kernel_backend"]  # отдельной настройки стадии в сцене нет
    # прогон стоит в методе `_press_run`, который зовёт тело `_build_and_write` (его `execute` вызывает до запуска фоновой проверки); раунды разреза Both
    # (BOTH_PATCH_SPLIT_V1) зовут тот же `_press_run`, поэтому вызов прогона в модуле один
    body = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == "_build_and_write")
    assert any(isinstance(node, ast.Attribute) and node.attr == "_press_run" for node in ast.walk(body))
    calls = [node for node in ast.walk(tree) if isinstance(node, ast.Call) and getattr(node.func, "id", "") == "run_production"]
    assert len(calls) == 1
    assert {item.arg for item in calls[0].keywords if item.arg and "backend" in item.arg} == {"kernel_backend"}  # порядки стадий выводит `run_production`

    class Layout:
        def __init__(self):
            self.calls = []

        def prop(self, _data, name):
            self.calls.append(("prop", name))

        def label(self, *, text, icon):
            self.calls.append(("label", text, icon))

    layout = Layout()
    draw_kernel_backend_row(layout, SimpleNamespace(kernel_backend="NATIVE"))
    assert [item[0] for item in layout.calls] == ["prop", "label"] and layout.calls[0][1] == "kernel_backend"
    assert layout.calls[1][1:] == ("Native unavailable: domain topology requires an updated Rust kernel", "ERROR")  # колеса в процессе нет (фикстура)
    draw_kernel_backend_row(layout := Layout(), SimpleNamespace())  # без свойства (вне Blender) - ничего
    assert layout.calls == []


def test_the_status_line_lists_the_stages_available_natively_for_either_position_of_the_switch():
    def status(**stages):
        return kernel_backend.NativeStatusV1(
            stages.get("coverage", "available"), stages.get("clip", "available"), "0.1.0", "", BUILD_ID,
            stages.get("skeleton", "available"), stages.get("embedding", "available"), stages.get("effective_alpha", "available"), stages.get("materialize_w1", "available"), stages.get("snapshot_check", "available"), stages.get("frame", "available"), density=stages.get("density", "available"), angular=stages.get("angular", "available"), chain_station=stages.get("chain_station", "available"), domain_topology=stages.get("domain_topology", "available"),
        )

    line = host_backend.native_status_line
    assert line("NATIVE", status()) == ("Native (Rust): coverage/clip, skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology", "CHECKMARK")
    assert line("NATIVE", status(skeleton="stale(x)")) == ("Native: coverage/clip, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology; Python: skeleton", "ERROR")
    assert line("NATIVE", status(clip="unavailable")) == ("Native: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology; Python: coverage/clip", "ERROR")
    assert line("NATIVE", status(effective_alpha="unavailable")) == ("Native: coverage/clip, skeleton, embedding, materialize W1, snapshot check, frame, density, angular, chain station, domain topology; Python: effective alpha", "ERROR")
    assert line("NATIVE", status(materialize_w1="unavailable")) == ("Native: coverage/clip, skeleton, embedding, effective alpha, snapshot check, frame, density, angular, chain station, domain topology; Python: materialize W1", "ERROR")
    assert line("NATIVE", status(snapshot_check="unavailable")) == ("Native: coverage/clip, skeleton, embedding, effective alpha, materialize W1, frame, density, angular, chain station, domain topology; Python: snapshot check", "ERROR")
    assert line("NATIVE", status(coverage="unavailable", clip="unavailable", skeleton="unavailable", embedding="unavailable", effective_alpha="unavailable", materialize_w1="unavailable", snapshot_check="unavailable", frame="unavailable", density="unavailable", angular="unavailable", chain_station="unavailable", domain_topology="unavailable")) == (
        "Native unavailable: domain topology requires an updated Rust kernel",
        "ERROR",
    )
    assert line("PYTHON", status()) == ("Python for all stages; native ready: coverage/clip, skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology", "INFO")
    assert line("PYTHON", status(embedding="unavailable", skeleton="unavailable", effective_alpha="unavailable", materialize_w1="unavailable", snapshot_check="unavailable", frame="unavailable", density="unavailable", angular="unavailable", chain_station="unavailable", domain_topology="unavailable")) == ("Python for all stages; native ready: coverage/clip", "INFO")
    # настоящее состояние ядра в процессе: подставное колесо со всеми семью операциями
    _fake_native(
        DOMAIN_SOURCE_PLAN_SCHEMA=kernel_backend.DOMAIN_PLAN_SCHEMA,
        compile_domain_sources_v1=lambda _request: pytest.fail("checking availability must not build a plan"),
        DOMAIN_PREPARATION_SCHEMA=1,
        EVALUATION_GEOMETRY_SCHEMA=1,
        SUPPORT_DIRECTIONS_SCHEMA=1,
        ANGULAR_FAN_SCHEMA=1,
        DENSITY_CORNER_SCHEMA=1, REGION_BRIDGE_SCHEMA=1, FACE_PARTITION_SCHEMA=1,
        prepare_domain_sources_v1=lambda _request: pytest.fail("checking availability must not prepare a domain"),
        bind_domain_partitions=lambda *args: pytest.fail("unexpected partition preparation"),
        domain_coverage_scope=lambda *args: pytest.fail("unexpected evaluation"),
        native_status=lambda: {
            "coverage": "available", "clip": "available", "skeleton": "available", "snap_embedding": "available", "effective_alpha": "available", "materialize_w1": "available", "snapshot_check": "available", "frame": "available", "density": "available", "angular": "available", "chain_station": "available", "domain_topology": "available",
        }
    )
    assert line("NATIVE", kernel_backend.native_status())[0] == "Native (Rust): coverage/clip, skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology"


class _SceneGroup:
    """Группа свойств Blender в малом: ключи хранят индексы пунктов (`PYTHON` = 0, `NATIVE` = 1), а `kernel_backend` читается именем."""

    def __init__(self, **stored):
        self.store = dict(stored)

    def __getitem__(self, key):
        return self.store[key]

    def __delitem__(self, key):
        del self.store[key]

    @property
    def kernel_backend(self):
        return host_backend.KERNEL_BACKEND_ITEMS[self.store["kernel_backend"]][0] if "kernel_backend" in self.store else "NATIVE"

    @kernel_backend.setter
    def kernel_backend(self, value):
        self.store["kernel_backend"] = [item[0] for item in host_backend.KERNEL_BACKEND_ITEMS].index(value)
        host_backend.drop_legacy_skeleton_setting(self)  # так сцена Blender зовёт update-обработчик свойства


@pytest.mark.parametrize("kernel", [None, 0, 1])
@pytest.mark.parametrize("legacy", [None, 0, 1])
def test_a_stored_python_in_either_old_setting_makes_the_master_switch_python_and_the_old_key_folds_away(kernel, legacy):
    stored = {}
    if kernel is not None:
        stored["kernel_backend"] = kernel
    if legacy is not None:
        stored["skeleton_backend"] = legacy
    expected = "PYTHON" if 0 in (kernel, legacy) else "NATIVE"  # явно сохранённый PYTHON в любой из двух; ничего не сохранено - умолчание NATIVE

    group = _SceneGroup(**stored)
    assert host_backend.kernel_backend_of(group) == expected  # чтение учитывает старый ключ и ничего не пишет
    assert group.store == stored
    folded = host_backend.fold_legacy_skeleton_setting(group)
    assert folded == (None if legacy is None else ("PYTHON", "NATIVE")[legacy])
    assert "skeleton_backend" not in group.store
    assert host_backend.kernel_backend_of(group) == expected and group.kernel_backend == expected
    # переносится только явный PYTHON: NATIVE старой настройки и пустая сцена не записывают переключатель
    assert ("kernel_backend" in group.store) == (kernel is not None or legacy == 0)
    # выбор владельца после переноса не перебивается прошлым
    group.kernel_backend = "NATIVE"
    assert host_backend.kernel_backend_of(group) == "NATIVE"


def test_a_choice_of_the_switch_beats_a_not_yet_folded_old_python_key():
    group = _SceneGroup(skeleton_backend=0)
    assert host_backend.kernel_backend_of(group) == "PYTHON"  # прежний PYTHON стадии говорит за переключатель, пока его не перенесли
    group.kernel_backend = "NATIVE"  # владелец выбрал сам: update-обработчик снимает прежний ключ
    assert "skeleton_backend" not in group.store and host_backend.kernel_backend_of(group) == "NATIVE"
    assert host_backend.legacy_skeleton_choice(SimpleNamespace(skeleton_backend="RUST")) is None  # нечитаемый ключ не роняет чтение
    assert host_backend.legacy_skeleton_choice(_SceneGroup(skeleton_backend=7)) is None


# --------------------------------------------------------------------------
# 6. Лист контактов резолвера эффективной alpha: стадия за главным переключателем; среда - крюк A/B
# --------------------------------------------------------------------------

ALPHA_ENVIRONMENT = host_backend.STAGE_ENVIRONMENT["effective_alpha"]
W1_ENVIRONMENT = host_backend.STAGE_ENVIRONMENT["materialize_w1"]
SNAPSHOT_ENVIRONMENT = host_backend.STAGE_ENVIRONMENT["snapshot_check"]
FRAME_ENVIRONMENT = host_backend.STAGE_ENVIRONMENT["frame"]


def test_the_effective_alpha_stage_follows_the_master_switch_and_only_the_environment_isolates_it(monkeypatch):
    monkeypatch.delenv(ALPHA_ENVIRONMENT, raising=False)
    assert ALPHA_ENVIRONMENT == "CFTUV_EFFECTIVE_ALPHA_BACKEND" and host_backend.STAGE_ENVIRONMENT == {"effective_alpha": ALPHA_ENVIRONMENT, "materialize_w1": W1_ENVIRONMENT, "snapshot_check": SNAPSHOT_ENVIRONMENT, "frame": FRAME_ENVIRONMENT, "density": "CFTUV_DENSITY_BACKEND", "angular": "CFTUV_ANGULAR_BACKEND", "chain_station": "CFTUV_CHAIN_STATION_BACKEND", "domain_topology": "CFTUV_DOMAIN_TOPOLOGY_BACKEND"}
    assert not hasattr(host_backend, "STAGE_HOLDS") and not hasattr(host_backend, "held_order"), "no stage is held back from the master switch: the mechanism is gone"
    assert [host_backend.stage_orders(master).effective_alpha for master in ("PYTHON", "NATIVE")] == ["PYTHON", "NATIVE"]
    assert host_backend.stage_orders().effective_alpha == host_backend.DEFAULT_KERNEL_BACKEND == "NATIVE"
    monkeypatch.setenv(ALPHA_ENVIRONMENT, "PYTHON")
    assert host_backend.stage_orders("NATIVE").effective_alpha == "PYTHON", "the environment isolates the stage under the master NATIVE"
    assert host_backend.stage_orders("NATIVE").skeleton == "NATIVE", "and only that stage"
    monkeypatch.setenv(ALPHA_ENVIRONMENT, "NATIVE")
    assert host_backend.stage_orders("NATIVE").effective_alpha == "NATIVE"
    assert host_backend.stage_orders("PYTHON").effective_alpha == "PYTHON", "the master PYTHON keeps the frozen reference on every stage; the environment never lifts it"
    assert host_backend.stage_orders("NATIVE", effective_alpha_backend="PYTHON").effective_alpha == "PYTHON", "an explicit order of the stage (API, tools) wins"
    monkeypatch.setenv(ALPHA_ENVIRONMENT, " python ")
    assert host_backend.stage_orders("NATIVE").effective_alpha == "PYTHON"
    monkeypatch.setenv(ALPHA_ENVIRONMENT, "RUST")
    with pytest.raises(ValueError, match="unknown kernel backend"):
        host_backend.stage_orders("NATIVE")
    monkeypatch.setenv(ALPHA_ENVIRONMENT, "")
    assert host_backend.stage_orders("NATIVE").effective_alpha == "NATIVE", "an empty variable is no order: the master switch governs"


def test_the_effective_alpha_stage_enters_the_kernel_block_and_the_identity_by_default_and_the_environment_leaves_both(monkeypatch):
    monkeypatch.delenv(ALPHA_ENVIRONMENT, raising=False)
    default = host_backend.backend_identity_of("NATIVE")
    word = f"|effective_alpha={kernel_backend.stage_identity('NATIVE')}"
    assert word in default, "the default of the product names the executor of the stage"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert (ledger.requested, ledger.effective_alpha_requested) == ("NATIVE", "NATIVE")
        assert kernel_backend.active_effective_alpha_backend() is kernel_backend.KernelBackendV1.NATIVE
    # the stage ordered to the reference by its own name (API, tools) or by the environment: its identity word is the reference
    isolated = host_backend.backend_identity_of("NATIVE", effective_alpha_backend="PYTHON")
    assert isolated == default.replace(word, "") and "effective_alpha" not in isolated
    monkeypatch.setenv(ALPHA_ENVIRONMENT, "PYTHON")
    assert host_backend.backend_identity_of("NATIVE") == isolated and host_backend.backend_identity_of("PYTHON") == "PYTHON"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert ledger.effective_alpha_requested == "PYTHON" and kernel_backend.active_effective_alpha_backend() is kernel_backend.KernelBackendV1.PYTHON
    monkeypatch.setenv(ALPHA_ENVIRONMENT, "NATIVE")
    with host_backend.entered_backend("PYTHON") as ledger:
        assert ledger is None, "the master PYTHON opens no block even when the environment orders the stage"


def test_the_journal_names_the_effective_alpha_stage_as_ordered_python_when_it_is_isolated_and_says_what_it_did_when_native():
    from cftuv_envelope.backend import BackendRecordV1

    def result(patch, **fields):
        return SimpleNamespace(patch_id=patch, placement=PLACEMENT_PARENT, backend_record=BackendRecordV1("NATIVE", 3, 0, **fields))

    isolated = [result(1), result(2)]
    assert host_backend.backend_text(host_backend.backend_summary(isolated, "NATIVE", "PYTHON")) == "native: coverage/clip 2 | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology"
    ordered = [
        result(1, effective_alpha_requested="NATIVE", effective_alpha_native_calls=40),
        result(2, effective_alpha_requested="NATIVE", effective_alpha_native_calls=38, effective_alpha_python_calls=2, effective_alpha_fallbacks=(("NATIVE_PORT_UNSUPPORTED", "effective_alpha", 2, "d"),)),
    ]
    summary = host_backend.backend_summary(ordered, "NATIVE", "PYTHON")
    assert summary.stage("effective_alpha").native == 1 and summary.stage("effective_alpha").python == 1
    assert host_backend.backend_text(summary) == (
        "native: coverage/clip 2, effective alpha 1 | python: effective alpha 1 (NATIVE_PORT_UNSUPPORTED: patch 2) | ordered python: skeleton, embedding, materialize W1, snapshot check, frame, density, angular, chain station, domain topology"
    )
    assert host_backend.backend_timing_suffix(ordered, "NATIVE", "PYTHON") == " | native: coverage/clip 2, effective alpha 1 | python: effective alpha 1"
    # the panel line is the owner's switch: the stage is part of what it promises, like the other four
    absent = kernel_backend.NativeStatusV1("available", "available", "0.1.0", "", BUILD_ID, "available", "available", "unavailable")
    assert host_backend.native_status_line("NATIVE", absent) == ("Native unavailable: domain topology requires an updated Rust kernel", "ERROR")


# --------------------------------------------------------------------------
# 7. W1 of the MATERIALIZE chain: a stage of the master switch (MATERIALIZE_W1_NATIVE_DEFAULT_V1); the environment is the hook of the A/B and the tests
# --------------------------------------------------------------------------


def test_the_w1_stage_follows_the_master_switch_and_only_the_environment_isolates_it(monkeypatch):
    monkeypatch.delenv(W1_ENVIRONMENT, raising=False)
    assert W1_ENVIRONMENT == "CFTUV_MATERIALIZE_W1_BACKEND"
    assert [host_backend.stage_orders(master).materialize_w1 for master in ("PYTHON", "NATIVE")] == ["PYTHON", "NATIVE"], "the master NATIVE orders the stage like the others"
    assert host_backend.stage_orders().materialize_w1 == host_backend.DEFAULT_KERNEL_BACKEND == "NATIVE"
    monkeypatch.setenv(W1_ENVIRONMENT, "PYTHON")
    isolated = host_backend.stage_orders("NATIVE")
    assert isolated.materialize_w1 == "PYTHON", "the environment isolates the stage under the master NATIVE"
    assert (isolated.coverage_clip, isolated.skeleton, isolated.snap_embedding, isolated.effective_alpha) == ("NATIVE",) * 4, "and only that stage"
    monkeypatch.setenv(W1_ENVIRONMENT, "NATIVE")
    assert host_backend.stage_orders("NATIVE").materialize_w1 == "NATIVE"
    assert host_backend.stage_orders("PYTHON").materialize_w1 == "PYTHON", "the master PYTHON keeps the frozen reference on every stage; the environment never lifts it"
    assert host_backend.stage_orders("NATIVE", materialize_backend="PYTHON").materialize_w1 == "PYTHON", "an explicit order of the stage (API, tools) wins"
    monkeypatch.setenv(W1_ENVIRONMENT, " python ")
    assert host_backend.stage_orders("NATIVE").materialize_w1 == "PYTHON"
    monkeypatch.setenv(W1_ENVIRONMENT, "RUST")
    with pytest.raises(ValueError, match="unknown kernel backend"):
        host_backend.stage_orders("NATIVE")
    monkeypatch.setenv(W1_ENVIRONMENT, "")
    assert host_backend.stage_orders("NATIVE").materialize_w1 == "NATIVE", "an empty variable is no order: the master switch governs"


def test_the_w1_stage_enters_the_kernel_block_and_the_identity_by_default_and_the_environment_leaves_both(monkeypatch):
    monkeypatch.delenv(W1_ENVIRONMENT, raising=False)
    default = host_backend.backend_identity_of("NATIVE")
    word = f"|materialize_w1={kernel_backend.stage_identity('NATIVE')}"
    assert word in default, "the default of the product names the executor of the stage"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert (ledger.requested, ledger.materialize_requested) == ("NATIVE", "NATIVE")
        assert kernel_backend.active_materialize_backend() is kernel_backend.KernelBackendV1.NATIVE
    # the stage ordered to the reference by its own name (API, tools) or by the environment: its identity word is the reference
    isolated = host_backend.backend_identity_of("NATIVE", materialize_backend="PYTHON")
    assert isolated == default.replace(word, "") and "materialize_w1" not in isolated
    monkeypatch.setenv(W1_ENVIRONMENT, "PYTHON")
    assert host_backend.backend_identity_of("NATIVE") == isolated and host_backend.backend_identity_of("PYTHON") == "PYTHON"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert ledger.materialize_requested == "PYTHON" and kernel_backend.active_materialize_backend() is kernel_backend.KernelBackendV1.PYTHON
    monkeypatch.setenv(W1_ENVIRONMENT, "NATIVE")
    with host_backend.entered_backend("PYTHON") as ledger:
        assert ledger is None, "the master PYTHON opens no block even when the environment orders the stage"


def test_the_journal_and_the_panel_count_the_w1_stage_like_the_others():
    from cftuv_envelope.backend import BackendRecordV1

    def result(patch, **fields):
        return SimpleNamespace(patch_id=patch, placement=PLACEMENT_PARENT, backend_record=BackendRecordV1("NATIVE", 3, 0, **fields))

    # isolated (ordered to the reference): named in `ordered python` without a count, like the stages the API orders to Python
    isolated = [result(1, materialize_requested="PYTHON"), result(2, materialize_requested="PYTHON")]
    assert host_backend.backend_text(host_backend.backend_summary(isolated, "NATIVE", "PYTHON")) == "native: coverage/clip 2 | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology"
    ordered = [
        result(1, materialize_requested="NATIVE", materialize_native_calls=40),
        result(2, materialize_requested="NATIVE", materialize_native_calls=38, materialize_python_calls=2, materialize_fallbacks=(("NATIVE_PORT_UNSUPPORTED", "materialize_w1", 2, "d"),)),
    ]
    summary = host_backend.backend_summary(ordered, "NATIVE", "PYTHON")
    assert summary.stage("materialize_w1").native == 1 and summary.stage("materialize_w1").python == 1
    assert host_backend.backend_text(summary) == (
        "native: coverage/clip 2, materialize W1 1 | python: materialize W1 1 (NATIVE_PORT_UNSUPPORTED: patch 2) | ordered python: skeleton, embedding, effective alpha, snapshot check, frame, density, angular, chain station, domain topology"
    )
    assert host_backend.backend_timing_suffix(ordered, "NATIVE", "PYTHON") == " | native: coverage/clip 2, materialize W1 1 | python: materialize W1 1"
    # the panel line is the owner's switch: the stage is part of what it promises, like the others
    ready = kernel_backend.NativeStatusV1("available", "available", "1", "", "id", "available", "available", "available", "available", "available", "available", density="available", angular="available", chain_station="available", domain_topology="available")
    assert host_backend.native_status_line("NATIVE", ready) == ("Native (Rust): coverage/clip, skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology", "CHECKMARK")
    missing = kernel_backend.NativeStatusV1("available", "available", "1", "", "id", "available", "available", "available", "unavailable", "available", "available", density="available", angular="available", chain_station="available", domain_topology="available")
    assert host_backend.native_status_line("NATIVE", missing) == ("Native: coverage/clip, skeleton, embedding, effective alpha, snapshot check, frame, density, angular, chain station, domain topology; Python: materialize W1", "ERROR")
    assert host_backend.native_status_line("PYTHON", ready)[0].endswith("native ready: coverage/clip, skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology")


# --------------------------------------------------------------------------
# 8. The snapshot check of the EXPORT stage: a stage of the master switch (SNAPSHOT_CHECK_NATIVE_DEFAULT_V1); the environment is the hook of the A/B and the tests
# --------------------------------------------------------------------------


def test_the_snapshot_check_stage_follows_the_master_switch_and_only_the_environment_isolates_it(monkeypatch):
    monkeypatch.delenv(SNAPSHOT_ENVIRONMENT, raising=False)
    assert SNAPSHOT_ENVIRONMENT == "CFTUV_SNAPSHOT_CHECK_BACKEND"
    assert [host_backend.stage_orders(master).snapshot_check for master in ("PYTHON", "NATIVE")] == ["PYTHON", "NATIVE"], "the master NATIVE orders the stage like the others"
    assert host_backend.stage_orders().snapshot_check == host_backend.DEFAULT_KERNEL_BACKEND == "NATIVE"
    monkeypatch.setenv(SNAPSHOT_ENVIRONMENT, "PYTHON")
    isolated = host_backend.stage_orders("NATIVE")
    assert isolated.snapshot_check == "PYTHON", "the environment isolates the stage under the master NATIVE"
    assert (isolated.coverage_clip, isolated.skeleton, isolated.snap_embedding, isolated.effective_alpha, isolated.materialize_w1) == ("NATIVE",) * 5, "and only that stage"
    monkeypatch.setenv(SNAPSHOT_ENVIRONMENT, "NATIVE")
    assert host_backend.stage_orders("NATIVE").snapshot_check == "NATIVE"
    assert host_backend.stage_orders("PYTHON").snapshot_check == "PYTHON", "the master PYTHON keeps the frozen reference on every stage; the environment never lifts it"
    assert host_backend.stage_orders("NATIVE", snapshot_check_backend="PYTHON").snapshot_check == "PYTHON", "an explicit order of the stage (API, tools) wins"
    monkeypatch.setenv(SNAPSHOT_ENVIRONMENT, "RUST")
    with pytest.raises(ValueError, match="unknown kernel backend"):
        host_backend.stage_orders("NATIVE")
    monkeypatch.setenv(SNAPSHOT_ENVIRONMENT, "")
    assert host_backend.stage_orders("NATIVE").snapshot_check == "NATIVE", "an empty variable is no order: the master switch governs"


def test_the_snapshot_check_stage_enters_the_kernel_block_and_the_identity_by_default_and_the_environment_leaves_both(monkeypatch):
    monkeypatch.delenv(SNAPSHOT_ENVIRONMENT, raising=False)
    default = host_backend.backend_identity_of("NATIVE")
    word = f"|snapshot_check={kernel_backend.stage_identity('NATIVE')}"
    assert word + "|frame=" in default, "the default of the product names the executor of the stage"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert (ledger.requested, ledger.snapshot_check_requested) == ("NATIVE", "NATIVE")
        assert kernel_backend.active_snapshot_check_backend() is kernel_backend.KernelBackendV1.NATIVE
    isolated = host_backend.backend_identity_of("NATIVE", snapshot_check_backend="PYTHON")
    assert isolated == default.replace(word, "") and "snapshot_check" not in isolated
    monkeypatch.setenv(SNAPSHOT_ENVIRONMENT, "PYTHON")
    assert host_backend.backend_identity_of("NATIVE") == isolated and host_backend.backend_identity_of("PYTHON") == "PYTHON"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert ledger.snapshot_check_requested == "PYTHON" and kernel_backend.active_snapshot_check_backend() is kernel_backend.KernelBackendV1.PYTHON
    monkeypatch.setenv(SNAPSHOT_ENVIRONMENT, "NATIVE")
    with host_backend.entered_backend("PYTHON") as ledger:
        assert ledger is None, "the master PYTHON opens no block even when the environment orders the stage"


def test_the_journal_and_the_panel_count_the_snapshot_check_stage_like_the_others():
    from cftuv_envelope.backend import BackendRecordV1

    def result(patch, **fields):
        return SimpleNamespace(patch_id=patch, placement=PLACEMENT_PARENT, backend_record=BackendRecordV1("NATIVE", 3, 0, **fields))

    ordered = [
        result(1, snapshot_check_requested="NATIVE", snapshot_check_native_calls=2),
        result(2, snapshot_check_requested="NATIVE", snapshot_check_native_calls=1, snapshot_check_python_calls=1, snapshot_check_fallbacks=(("NATIVE_PORT_UNSUPPORTED", "snapshot_check", 1, "d"),)),
    ]
    summary = host_backend.backend_summary(ordered, "NATIVE", "PYTHON")
    assert summary.stage("snapshot_check").native == 1 and summary.stage("snapshot_check").python == 1
    assert host_backend.backend_text(summary) == (
        "native: coverage/clip 2, snapshot check 1 | python: snapshot check 1 (NATIVE_PORT_UNSUPPORTED: patch 2) | ordered python: skeleton, embedding, effective alpha, materialize W1, frame, density, angular, chain station, domain topology"
    )
    assert host_backend.backend_timing_suffix(ordered, "NATIVE", "PYTHON") == " | native: coverage/clip 2, snapshot check 1 | python: snapshot check 1"
    record = BackendRecordV1("NATIVE", 3, 0, snapshot_check_requested="NATIVE", snapshot_check_native_calls=2).as_record()
    assert record["snapshot_check_ran"] == "native" and record["snapshot_check_native_calls"] == 2 and record["snapshot_check_outcomes"] == []
    merged = BackendRecordV1("NATIVE", 3, 0, snapshot_check_requested="NATIVE", snapshot_check_native_calls=2).merged(BackendRecordV1("NATIVE", 0, 0, snapshot_check_requested="NATIVE", snapshot_check_python_calls=1))
    assert (merged.snapshot_check_native_calls, merged.snapshot_check_python_calls, merged.snapshot_check_ran) == (2, 1, "mixed")
    ready = kernel_backend.NativeStatusV1("available", "available", "1", "", "id", "available", "available", "available", "available", "available", "available", density="available", angular="available", chain_station="available", domain_topology="available")
    assert host_backend.native_status_line("NATIVE", ready) == ("Native (Rust): coverage/clip, skeleton, embedding, effective alpha, materialize W1, snapshot check, frame, density, angular, chain station, domain topology", "CHECKMARK")
    missing = kernel_backend.NativeStatusV1("available", "available", "1", "", "id", "available", "available", "available", "available", "unavailable", "available", density="available", angular="available", chain_station="available", domain_topology="available")
    assert host_backend.native_status_line("NATIVE", missing) == ("Native: coverage/clip, skeleton, embedding, effective alpha, materialize W1, frame, density, angular, chain station, domain topology; Python: snapshot check", "ERROR")


# --------------------------------------------------------------------------
# 9. The frame admission of the EXPORT stage: a stage of the master switch (FRAME_NATIVE_DEFAULT_V1); the environment is the hook of the A/B and the tests
# --------------------------------------------------------------------------


def test_the_frame_stage_follows_the_master_switch_enters_the_identity_and_only_the_environment_isolates_it(monkeypatch):
    monkeypatch.delenv(FRAME_ENVIRONMENT, raising=False)
    assert FRAME_ENVIRONMENT == "CFTUV_FRAME_BACKEND"
    assert [host_backend.stage_orders(master).frame for master in ("PYTHON", "NATIVE")] == ["PYTHON", "NATIVE"]
    default = host_backend.backend_identity_of("NATIVE")
    word = f"|frame={kernel_backend.stage_identity('NATIVE')}"
    assert word + "|density=" in default, "the default of the product names the executor of the stage"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert ledger.frame_requested == "NATIVE" and kernel_backend.active_frame_backend() is kernel_backend.KernelBackendV1.NATIVE
    monkeypatch.setenv(FRAME_ENVIRONMENT, "PYTHON")
    isolated = host_backend.stage_orders("NATIVE")
    assert isolated.frame == "PYTHON" and isolated.as_arguments()[:6] == ("NATIVE",) * 6, "the environment isolates the stage, and only that stage"
    assert host_backend.backend_identity_of("NATIVE") == default.replace(word, "") and "frame" not in host_backend.backend_identity_of("NATIVE")
    with host_backend.entered_backend("NATIVE") as ledger:
        assert ledger.frame_requested == "PYTHON" and kernel_backend.active_frame_backend() is kernel_backend.KernelBackendV1.PYTHON
    monkeypatch.setenv(FRAME_ENVIRONMENT, "NATIVE")
    assert host_backend.stage_orders("PYTHON").frame == "PYTHON", "the master PYTHON keeps the frozen reference on every stage; the environment never lifts it"


def test_the_journal_and_the_panel_count_the_frame_stage_like_the_others():
    from cftuv_envelope.backend import BackendRecordV1

    def result(patch, **fields):
        return SimpleNamespace(patch_id=patch, placement=PLACEMENT_PARENT, backend_record=BackendRecordV1("NATIVE", 3, 0, **fields))

    ordered = [
        result(1, frame_requested="NATIVE", frame_native_calls=1),
        result(2, frame_requested="NATIVE", frame_python_calls=1, frame_fallbacks=(("NATIVE_PORT_UNSUPPORTED", "frame", 1, "d"),)),
    ]
    summary = host_backend.backend_summary(ordered, "NATIVE", "PYTHON")
    assert summary.stage("frame").native == 1 and summary.stage("frame").python == 1
    assert host_backend.backend_text(summary) == (
        "native: coverage/clip 2, frame 1 | python: frame 1 (NATIVE_PORT_UNSUPPORTED: patch 2) | ordered python: skeleton, embedding, effective alpha, materialize W1, snapshot check, density, angular, chain station, domain topology"
    )
    merged = BackendRecordV1("NATIVE", 3, 0, frame_requested="NATIVE", frame_native_calls=1).merged(BackendRecordV1("NATIVE", 0, 0, frame_requested="NATIVE", frame_python_calls=1))
    assert (merged.frame_native_calls, merged.frame_python_calls, merged.frame_ran) == (1, 1, "mixed")
    missing = kernel_backend.NativeStatusV1("available", "available", "1", "", "id", "available", "available", "available", "available", "available", "unavailable", density="available", angular="available", chain_station="available", domain_topology="available")
    assert host_backend.native_status_line("NATIVE", missing) == ("Native: coverage/clip, skeleton, embedding, effective alpha, materialize W1, snapshot check, density, angular, chain station, domain topology; Python: frame", "ERROR")


# ANGULAR_NATIVE_BY_DEFAULT_V1: the stage follows the master switch; the environment (or the low-level keyword) isolates it.
def test_angular_follows_the_master_switch_and_the_environment_or_the_keyword_isolates_it(monkeypatch):
    monkeypatch.delenv("CFTUV_ANGULAR_BACKEND", raising=False)
    assert [host_backend.stage_orders(master).angular for master in ("PYTHON", "NATIVE")] == ["PYTHON", "NATIVE"]
    assert len(host_backend.stage_orders("NATIVE").as_arguments()) == 6
    with host_backend.entered_backend("NATIVE") as ledger:
        assert ledger.angular_requested == "NATIVE" and kernel_backend.active_angular_backend() is kernel_backend.KernelBackendV1.NATIVE
    monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", "PYTHON")
    assert host_backend.stage_orders("NATIVE").angular == "PYTHON"
    assert host_backend.stage_orders("PYTHON").angular == "PYTHON"
    assert host_backend.stage_orders("NATIVE", angular_backend="NATIVE").angular == "NATIVE"
    assert host_backend.stage_orders("PYTHON", angular_backend="NATIVE").angular == "NATIVE"
    with host_backend.entered_backend("NATIVE") as ledger:
        assert ledger.angular_requested == "PYTHON" and kernel_backend.active_angular_backend() is kernel_backend.KernelBackendV1.PYTHON
    monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", "RUST")
    with pytest.raises(ValueError, match="unknown kernel backend"):
        host_backend.stage_orders("NATIVE")


def test_angular_identity_and_environment_scope_do_not_need_task_field(monkeypatch):
    _fake_native()
    base = host_backend.backend_identity_of("NATIVE")
    isolated = host_backend.backend_identity_of("NATIVE", angular_backend="PYTHON")
    assert "|angular=" not in isolated
    assert base == isolated.replace(f"|chain_station=NATIVE:{BUILD_ID}", f"|angular=NATIVE:{BUILD_ID}|chain_station=NATIVE:{BUILD_ID}")
    monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", "PYTHON")
    assert host_backend.backend_identity_of("NATIVE") == isolated
    assert host_backend.backend_identity_of("PYTHON") == "PYTHON"
    monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", "NATIVE")
    assert host_backend.backend_identity_of("NATIVE") == base
    with host_backend.entered_backend("NATIVE") as owner:
        value, record = host_backend.prepared_under_backend(
            lambda: kernel_backend.active_angular_backend(), "NATIVE", borrowed_ledger=owner)
        assert value is kernel_backend.KernelBackendV1.NATIVE and record is None
        monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", "PYTHON")
        with pytest.raises(ValueError, match="BACKEND_BORROW_SCOPE_MISMATCH"):
            host_backend.prepared_under_backend(lambda: None, "NATIVE", borrowed_ledger=owner)
    import dataclasses
    assert "angular_backend" not in {f.name for f in dataclasses.fields(pool_module.DomainTaskV1)}


def test_angular_summary_uses_recorded_stage_and_preserves_named_fallback():
    def result(patch, **fields):
        return SimpleNamespace(patch_id=patch, placement=PLACEMENT_PARENT,
                               backend_record=kernel_backend.BackendRecordV1("NATIVE", 1, 0, angular_requested="NATIVE", **fields))
    summary = host_backend.backend_summary([
        result(1, angular_native_calls=1),
        result(2, angular_python_calls=1, angular_fallbacks=(("NATIVE_PORT_UNSUPPORTED", "angular", 1, "shape"),)),
    ], "NATIVE")
    assert summary.stage("angular").requested == "NATIVE"
    assert (summary.stage("angular").native, summary.stage("angular").python) == (1, 1)
    assert "angular 1 (NATIVE_PORT_UNSUPPORTED: patch 2)" in host_backend.backend_text(summary)
    assert "angular" not in host_backend.backend_text(summary).split("ordered python:")[-1]


def test_angular_panel_demands_native_availability_like_every_stage_of_the_switch(monkeypatch):
    monkeypatch.delenv("CFTUV_ANGULAR_BACKEND", raising=False)
    ready = kernel_backend.NativeStatusV1("available", "available", "1", "", "id", "available", "available", "available", "available", "available", "available", density="available", chain_station="available", domain_topology="available")
    text, icon = host_backend.native_status_line("NATIVE", ready)
    assert icon == "ERROR" and text.endswith("Python: angular"), "the default orders the stage: an unavailable port is named"
    from dataclasses import replace
    assert host_backend.native_status_line("NATIVE", replace(ready, angular="available"))[0].endswith(", angular, chain station, domain topology")
    assert host_backend.native_status_line("NATIVE", replace(ready, angular="available"))[1] == "CHECKMARK"
    monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", "PYTHON")
    text, icon = host_backend.native_status_line("NATIVE", ready)
    assert icon == "ERROR" and text.endswith("Python: angular"), "like every stage, the panel describes the switch, not the isolation"
    monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", "RUST")
    with pytest.raises(ValueError, match="unknown kernel backend"):
        host_backend.native_status_line("NATIVE", ready)


@pytest.mark.parametrize("order", [None, "PYTHON", "NATIVE"])
def test_product_angular_environment_matches_content_identity_and_rejects_keyword(monkeypatch, order):
    from cftuv.envelope_content_key import execution_identity
    _fake_native()
    if order is None:
        monkeypatch.delenv("CFTUV_ANGULAR_BACKEND", raising=False)
    else:
        monkeypatch.setenv("CFTUV_ANGULAR_BACKEND", order)
    seen = []
    class ProductResult:
        def with_changes(self, **changes):
            self.record = changes['backend_record']
            return self
    @host_backend.with_kernel_backend
    def product():
        seen.append(kernel_backend.active_angular_backend().value)
        return ProductResult()
    result = product(backend="NATIVE")
    identity = execution_identity("NATIVE")[-1]
    expected = "PYTHON" if order == "PYTHON" else "NATIVE"
    assert seen == [expected] and result.record.angular_requested == expected
    assert ("|angular=NATIVE:" + BUILD_ID in identity) == (expected == "NATIVE")
    seen.clear()
    # Reject even if a decorated target could otherwise accept arbitrary kwargs:
    # the production route has no matching task/content-key field for an override.
    with pytest.raises(TypeError, match="execution identity"):
        product(backend="NATIVE", angular_backend="NATIVE")
    assert not seen


def test_angular_explicit_keyword_is_low_level_only_and_not_an_uncarried_product_override():
    import inspect
    for function in (host_backend.stage_orders, host_backend.backend_identity_of):
        assert inspect.signature(function).parameters['angular_backend'].kind is inspect.Parameter.KEYWORD_ONLY
    for function in (host_backend.entered_backend, host_backend.prepared_under_backend,
                     host_backend.backend_summary, host_backend.backend_console_lines,
                     host_backend.backend_timing_suffix):
        assert 'angular_backend' not in inspect.signature(function).parameters
    with pytest.raises(TypeError, match='angular_backend'):
        host_backend.entered_backend('NATIVE', angular_backend='NATIVE').__enter__()
