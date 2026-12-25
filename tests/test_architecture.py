"""Исполняемые архитектурные инварианты проекта.

Этот файл — замена прозаическому разделу правил в `AGENTS.md`.

Причина существования: в этом репозитории уже прошёл естественный эксперимент.
Инвариант «ядро не импортирует bpy» был выражен кодом (`kernel/tests/test_isolation.py`
плюс `kernel/tools/check_forbidden_imports.py`) и не нарушался ни разу. Инварианты,
записанные прозой в `AGENTS.md`, разъехались с реальностью: `band_operator.py` был
объявлен удалённым в двух документах и при этом лежал в дереве, а раздел про
тестирование утверждал «No formal tests» при 761 живом тесте.

Правило простое: **инвариант, который не исполняется, — это слух.**

Файл намеренно использует только stdlib (`ast`, `pathlib`), не импортирует ни
`bpy`, ни `mathutils`, ни сам пакет `cftuv`. Он должен запускаться в любом
окружении, включая чистый клон без единой зависимости.

Как читать провал теста: сообщение об ошибке само говорит, что делать. Если
правило больше не нужно — удалите его здесь, а не обходите.
"""

from __future__ import annotations

import ast
import re
import sys
from functools import cache
from pathlib import Path

import pytest


REPO_ROOT = Path(__file__).resolve().parents[1]

HOST_PACKAGE = REPO_ROOT / "cftuv"
KERNEL_SOURCE = REPO_ROOT / "kernel" / "src"
TOOLS = REPO_ROOT / "tools"
TESTS = REPO_ROOT / "tests"


# --------------------------------------------------------------------------
# Общие помощники
# --------------------------------------------------------------------------


@cache
def _python_files(root: Path) -> tuple[Path, ...]:
    return tuple(sorted(path for path in root.rglob("*.py")))


@cache
def _source_text(path: Path) -> str:
    return path.read_text(encoding="utf-8")


@cache
def _parse(path: Path) -> ast.Module:
    return ast.parse(_source_text(path), filename=str(path))


def _imported_roots(path: Path) -> set[str]:
    """Имена, на которые ссылается модуль своими импортами.

    Учитываются все три формы, встречающиеся в проекте:
    `from .model import ...` (относительная), `import model` (плоская, из
    fallback-веток) и `from cftuv.model import ...` (пакетная из тестов).
    Для пакетной формы возвращается и корень `cftuv`, и имя подмодуля —
    иначе ссылки из тестов невидимы и живой модуль выглядит сиротой.
    """

    def _expand(dotted: str) -> set[str]:
        segments = dotted.split(".")
        names = {segments[0]}
        if segments[0] in {"cftuv", "cftuv_envelope"} and len(segments) > 1:
            names.add(segments[1])
        return names

    roots: set[str] = set()
    for node in ast.walk(_parse(path)):
        if isinstance(node, ast.Import):
            for alias in node.names:
                roots |= _expand(alias.name)
        elif isinstance(node, ast.ImportFrom) and node.module:
            roots |= _expand(node.module)
            if node.module in {"cftuv", "cftuv_envelope"}:
                roots |= {alias.name for alias in node.names}  # `from cftuv import module`
        elif isinstance(node, ast.ImportFrom) and node.level:
            roots |= {alias.name for alias in node.names}  # `from . import module`
    return roots


def _relative(path: Path) -> str:
    return path.relative_to(REPO_ROOT).as_posix()


@cache
def _line_count(path: Path) -> int:
    return len(_source_text(path).splitlines())


def _max_function_lines(path: Path) -> tuple[int, str]:
    longest = 0
    name = ""
    for node in ast.walk(_parse(path)):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            if node.end_lineno is None:
                continue
            length = node.end_lineno - node.lineno
            if length > longest:
                longest, name = length, node.name
    return longest, name


# --------------------------------------------------------------------------
# 1. Границы слоёв — импортные стены
#
# Каждое правило здесь было пунктом раздела «Invariants» в AGENTS.md.
# Теперь оно проверяется, а не обещается.
# --------------------------------------------------------------------------


def test_model_layer_is_free_of_blender_runtime():
    """AGENTS.md #1: `model.py` не импортирует `bpy`/`bmesh` (только `mathutils`).

    Топологический IR обязан оставаться переносимым: его читают тесты, экспорт
    в ядро и standalone-инструменты, где Blender недоступен.
    """

    forbidden = {"bpy", "bmesh"} & _imported_roots(HOST_PACKAGE / "model.py")
    assert not forbidden, (
        f"cftuv/model.py импортирует {sorted(forbidden)}. "
        "IR обязан быть переносимым — вынесите работу с Blender в вызывающий слой."
    )


def test_debug_layer_never_reads_bmesh_directly():
    """AGENTS.md #4: `debug.py` не читает BMesh — только PatchGraph.

    Иначе визуализация начинает расходиться с тем, что реально видел солвер,
    и перестаёт быть средством проверки.
    """

    assert "bmesh" not in _imported_roots(HOST_PACKAGE / "debug.py"), (
        "cftuv/debug.py импортирует bmesh. Визуализация должна строиться "
        "из PatchGraph/AnalysisBundle, иначе она показывает не то, что решал солвер."
    )


def test_analysis_layer_never_imports_solve_layer():
    """AGENTS.md #3: анализ не знает о солвере. Поток строго `analysis -> solve`.

    Обратное ребро делает форму патча зависимой от runtime-роли, а это ровно
    та цикличность, которую запрещает контракт слоёв ролей.
    """

    offenders = {}
    for path in _python_files(HOST_PACKAGE):
        if not path.name.startswith("analysis"):
            continue
        leaked = {
            root
            for root in _imported_roots(path)
            if root.startswith(("solve", "frontier"))
        }
        if leaked:
            offenders[_relative(path)] = sorted(leaked)
    assert not offenders, (
        f"Слой анализа импортирует слой решения: {offenders}. "
        "Поток обязан быть односторонним: analysis -> solve."
    )


def test_frontier_runtime_is_free_of_blender():
    """Ядро размещения (`frontier_*.py`) не должно зависеть от Blender.

    Это то, что делает фронтир тестируемым без Blender и переносимым дальше.
    Запись UV — обязанность `solve_transfer.py`, ему Blender разрешён.
    """

    offenders = {}
    for path in _python_files(HOST_PACKAGE):
        if not path.name.startswith("frontier_"):
            continue
        leaked = {"bpy", "bmesh"} & _imported_roots(path)
        if leaked:
            offenders[_relative(path)] = sorted(leaked)
    assert not offenders, (
        f"Runtime фронтира зависит от Blender: {offenders}. "
        "Запись в UV принадлежит solve_transfer.py, а не логике размещения."
    )


#: HOTSPOT_MARKUP_V1: формат разметки и отображение в атлас - чистые функции; Blender (текст, материал, меш, панель, редактор) - только в своих слоях.
#: HOTSPOT_ISLAND_MARKS_V1: острова, запись v2 и якоря - тоже чистые (`hotspot_islands`); операторы и панель - `hotspot_island_ops`.
HOTSPOT_PURE_MODULES = ("hotspot_markup.py", "hotspot_mapping.py", "hotspot_islands.py")


def test_the_hotspot_format_and_mapping_are_free_of_blender():
    """Разметка Hotspot и отображение UV ядра в атлас проверяются без Blender: ни `bpy`, ни `bmesh`, ни `gpu`, и ни одного модуля хоста, кроме друг друга."""

    offenders = {}
    for name in HOTSPOT_PURE_MODULES:
        roots = _imported_roots(HOST_PACKAGE / name)
        leaked = ({"bpy", "bmesh", "gpu", "mathutils", "blf"} & roots) | {root for root in roots if (HOST_PACKAGE / f"{root}.py").exists() and f"{root}.py" not in HOTSPOT_PURE_MODULES}
        if leaked:
            offenders[name] = sorted(leaked)
    assert not offenders, f"чистые слои Hotspot импортируют Blender или хост: {offenders}"


def test_alpha_preview_core_is_free_of_blender_runtime():
    """Планировщик фонового превью alpha не импортирует `bpy`: таймеры и цель приходят параметрами.

    Тогда его закон (пауза, слияние, один полёт, устаревшее) проверяется без Blender, а поток счёта,
    которому он принадлежит, не может незаметно дотянуться до данных Blender через импорт.
    """

    leaked = {"bpy", "bmesh", "mathutils"} & _imported_roots(
        HOST_PACKAGE / "envelope_alpha_preview.py"
    )
    assert not leaked, (
        f"envelope_alpha_preview.py импортирует {sorted(leaked)}. Данные Blender читает и пишет "
        "только главный поток (envelope_alpha_preview_gp: begin/valid/apply)."
    )


#: Имена, которые смеет использовать функция, исполняемая ПОТОКОМ счёта превью: питоновские объекты,
#: захваченные на главном потоке, ядро и отмена. Ни `bpy`, ни настроек, ни контроллера.
_PREVIEW_COMPUTE_NAMES = frozenset(
    {
        "entries",
        "alpha_text",
        "coverage_pool",
        "cancel",
        "recompute_queue_coverage",
        "CoverageCancelled",
        "PreviewCancelled",
        "exc",
        "str",
    }
)


def test_the_alpha_preview_worker_thread_function_touches_no_blender_data():
    """AGENTS.md (хост): данные Blender из потока не читаются и не пишутся.

    Поток счёта исполняет `compute` из `_begin`; все её имена обязаны быть из названного набора.
    Новое имя (`bpy`, `settings`, `controller`, `context`) — повод остановиться и вынести это в
    `_apply`/`_validity`, которые идут на главном потоке.
    """

    path = HOST_PACKAGE / "envelope_alpha_preview_gp.py"
    begin = next(
        node
        for node in ast.walk(_parse(path))
        if isinstance(node, ast.FunctionDef) and node.name == "_begin"
    )
    compute = next(
        node
        for node in ast.walk(begin)
        if isinstance(node, ast.FunctionDef) and node.name == "compute"
    )
    used = {node.id for node in ast.walk(compute) if isinstance(node, ast.Name)}
    used -= {arg.arg for arg in compute.args.args}
    foreign = used - _PREVIEW_COMPUTE_NAMES
    assert not foreign, (
        f"функция потока счёта превью использует {sorted(foreign)}: потоку нельзя ничего, "
        "что читает или пишет данные Blender."
    )


def test_the_alpha_slider_callback_only_orders_the_preview():
    """Калбэк `update` ползунка alpha не считает и не рисует на главном потоке.

    Прежний путь (`update_queue_alpha`: покрытие, пул и перерисовка слоёв прямо в калбэке) стоил 0.3 с
    на `2` и до 1.2 с на `building` на КАЖДОЕ движение мыши. Возврат к нему ловится здесь.
    """

    path = HOST_PACKAGE / "operators.py"
    callback = next(
        node
        for node in ast.walk(_parse(path))
        if isinstance(node, ast.FunctionDef)
        and node.name == "_update_envelope_debug_alpha"
    )
    names = {node.id for node in ast.walk(callback) if isinstance(node, ast.Name)} | {
        node.module or ""
        for node in ast.walk(callback)
        if isinstance(node, ast.ImportFrom)
    }
    assert "schedule_alpha_preview" in {
        alias.name
        for node in ast.walk(callback)
        if isinstance(node, ast.ImportFrom)
        for alias in node.names
    }
    heavy = {
        "update_queue_alpha",
        "recompute_queue_coverage",
        "redraw_envelope_queue_layers",
    }
    assert not (heavy & names), sorted(heavy & names)
    assert not any(
        "update_queue_alpha" in _source_text(item)
        for item in _python_files(HOST_PACKAGE)
        if item.name != "operators.py"
    ), "update_queue_alpha удалён (синхронный счёт в калбэке); его возврат — регресс"


def _module_level_import_roots(path: Path) -> set[str]:
    """Корни импортов ТОЛЬКО верхнего уровня модуля (ленивые импорты внутри функций не в счёт)."""

    roots: set[str] = set()
    for node in _parse(path).body:
        if isinstance(node, ast.Import):
            roots |= {alias.name.split(".")[0] for alias in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module:
            roots.add(node.module.split(".")[0])
    return roots


def test_the_width_preview_and_adjust_cores_and_the_live_glue_load_without_blender():
    """Превью ширины и автомат инструмента не знают Blender вовсе; склейка живой ширины тянет `bpy` лишь лениво.

    Тогда геометрия превью и закон инструмента проверяются без Blender, а модуль, который их держит, не может
    незаметно дотянуться до данных Blender на импорте.
    """

    for name in ("envelope_width_preview.py", "envelope_width_adjust.py"):
        leaked = {"bpy", "bmesh", "mathutils", "gpu"} & _imported_roots(HOST_PACKAGE / name)
        assert not leaked, f"{name} импортирует {sorted(leaked)}: превью и автомат чистые"
    for name in ("envelope_width_live.py", "envelope_width_session.py", "envelope_width_mesh_preview.py"):
        leaked = {"bpy", "bmesh", "mathutils", "gpu"} & _module_level_import_roots(HOST_PACKAGE / name)
        assert not leaked, f"{name} импортирует {sorted(leaked)} на верхнем уровне: только лениво, внутри функций"
    # Модель превью меша — чистая математика над массивами: ей Blender не нужен нигде, даже лениво.
    leaked = {"bpy", "bmesh", "mathutils", "gpu"} & _imported_roots(HOST_PACKAGE / "envelope_width_preview_model.py")
    assert not leaked, f"envelope_width_preview_model.py импортирует {sorted(leaked)}: модель чистая (её строит поток счёта)"


#: Имена, которые смеет использовать функция, исполняемая ПОТОКОМ точного пересчёта живой ширины: объекты,
#: захваченные на главном потоке (пакет анализа, выделение, ключи, пул, допуски растяжения и UV), прогон продуктового пути и отмена.
_WIDTH_COMPUTE_NAMES = frozenset(
    {
        "run_production",
        "ProductionCancelled",
        "PreviewCancelled",
        "controller",
        "bundle",
        "selected",
        "alpha",
        "object_key",
        "data_key",
        "density",
        "budget",
        "slide",
        "kernel_backend",
        "skeleton_backend",
        "embedding_backend",
        "density_backend",
        "uv_policy_id",
        "pool",
        "cancel",
        "exc",
        "str",
        # Хвост потока (`finish_live_run`): массивы меша, образец, модель, сверка и журнал доверия строятся ТАМ, а не на главном потоке;
        # все они значения (неизменяемые образцы, модели, журналы и числа), захваченные `_begin` на главном потоке.
        "finish_live_run",
        # Журнал неопубликованного COMMIT содержит операции кэшей без объектов Blender.
        "journal",
        # GC_PAUSED_DURING_WIDTH_TICK_V1: декоратор паузы циклического сборщика на самом `compute` (питоновский, данных Blender не читает; состояние сборщика - процесса).
        "gc_paused_function",
        "trust",
        "run",
        "offset",
        "key",
        "displayed",
        "aux",
        "previous",
        "prime",
        "lean",
        # WIDTH_REFRESH_INCREMENTAL_V1: решение тика (`plan_tick`: чистая функция значений, ни `bpy`, ни записи в сессию) читает класс заказа и запись сверки, захваченные `_begin` на главном потоке.
        "plan",
        "plan_tick",
        # UV_POLICY_TRANSPORT_V1: признак чужого ключа захвачен главным потоком; именованный полный план не читает Blender.
        "foreign",
        "full_plan",
        "REASON_MODEL_FOREIGN",
        "REFRESH_INCREMENTAL",
        # LIVE_DRAG_PREEMPTED_TICK_NOT_AWAITED_V1: замок модуля «один счёт за раз» - не данные Blender.
        "_TICK_LOCK",
        "grade",
        "state",
        # LIVE_DRAG_STREAM_V1: политика потокового такта (`StreamPolicyV1`: отложить срок сверки / полная сверка в простое) - неизменяемое значение, собранное `_begin` из заказа на главном потоке.
        "stream",
    }
)


def test_the_width_live_worker_thread_function_touches_no_blender_data():
    """Поток точного пересчёта ширины исполняет `compute` из `_begin`: имена только из названного набора.

    Контроллер и пакет анализа — питоновские объекты сессии, не данные Blender; `bpy`, объекты, настройки и
    контекст читает только главный поток (`_begin`, `_validity`, `_apply`).
    """

    path = HOST_PACKAGE / "envelope_width_live.py"
    begin = next(
        node
        for node in ast.walk(_parse(path))
        if isinstance(node, ast.FunctionDef) and node.name == "_begin"
    )
    compute = next(
        node
        for node in ast.walk(begin)
        if isinstance(node, ast.FunctionDef) and node.name == "compute"
    )
    used = {node.id for node in ast.walk(compute) if isinstance(node, ast.Name)}
    used -= {arg.arg for arg in compute.args.args}
    foreign = used - _WIDTH_COMPUTE_NAMES
    journal = _parse(HOST_PACKAGE / "envelope_publication.py")
    assert not any(
        isinstance(item, ast.Name) and item.id == "bpy"
        or isinstance(item, ast.alias) and item.name == "bpy"
        or isinstance(item, ast.ImportFrom) and item.module == "bpy"
        for item in ast.walk(journal)
    )
    for name in ("density_backend", "uv_policy_id"):
        captured = [node for node in begin.body if isinstance(node, ast.Assign)
                    and any(isinstance(target, ast.Name) and target.id == name for target in node.targets)]
        assert len(captured) == 1
        assert isinstance(captured[0].value, ast.Attribute) and captured[0].value.attr == name
        assert isinstance(captured[0].value.value, ast.Name) and captured[0].value.value.id == "record"
        assert captured[0].lineno < compute.lineno
    assert not foreign, (
        f"функция потока точной ширины использует {sorted(foreign)}: потоку нельзя ничего, "
        "что читает или пишет данные Blender."
    )
    calls = {
        node.func.id
        for node in ast.walk(compute)
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
    }
    assert "run_production" in calls


def test_the_width_overlay_only_draws_and_never_computes_the_geometry():
    """Обработчик отрисовки рисует готовые линии: формулы геометрии живут в чистой функции, которую тестируют."""

    path = HOST_PACKAGE / "envelope_width_overlay.py"
    names = {node.id for node in ast.walk(_parse(path)) if isinstance(node, ast.Name)} | {
        alias.name
        for node in ast.walk(_parse(path))
        if isinstance(node, ast.ImportFrom)
        for alias in node.names
    }
    assert not ({"compute_width_preview", "build_preview_inputs", "chain_centroid"} & names)
    assert "envelope_width_preview" not in _imported_roots(path)


def _writer_references(path: Path) -> set[str]:
    """Какие писатели меша декали модуль вызывает либо импортирует (по AST, а не по тексту)."""

    found = set()
    for node in ast.walk(_parse(path)):
        if isinstance(node, ast.Call):
            callee = node.func.id if isinstance(node.func, ast.Name) else getattr(node.func, "attr", "")
            found.add(callee)
        elif isinstance(node, ast.ImportFrom):
            found |= {alias.name for alias in node.names}
    return found & {"rewrite_decal_mesh", "write_decal_object"}


def test_the_width_tool_never_writes_the_mesh_from_the_preview_path():
    """Линии превью не пишутся в меш: писатели точного результата зовут только точные пути (кнопка и точный результат живой ширины).

    Превью МЕША (`PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`) пишет в меш другой писатель, `write_preview_geometry`, и о нём — следующий тест.
    """

    callers = {}
    for path in _python_files(HOST_PACKAGE):
        if path.name == "envelope_production_mesh.py":
            continue
        for writer in _writer_references(path):
            callers.setdefault(writer, set()).add(path.name)
    assert callers == {
        "rewrite_decal_mesh": {"envelope_width_live.py"},
        "write_decal_object": {"envelope_production_operator.py"},
    }, callers


def _callers_of(writer: str) -> dict:
    """`{файл: {функции, которые зовут писатель}}` по хосту, кроме самого модуля писателя."""

    callers = {}
    for path in _python_files(HOST_PACKAGE):
        if path.name == "envelope_production_mesh.py":
            continue
        for node in ast.walk(_parse(path)):
            if isinstance(node, ast.FunctionDef):
                for call in ast.walk(node):
                    if isinstance(call, ast.Call) and _called_names_of(call) == writer:
                        callers.setdefault(path.name, set()).add(node.name)
    return callers


def test_only_the_preview_mesh_glue_writes_the_preview_geometry_and_only_under_the_ownership_check():
    """Позиции и UV превью пишут два писателя (`write_preview_geometry` по месту, `rebuild_mesh_from_image` с пересборкой на месте), и звать их вправе лишь кадр модели, возврат базы
    и укладка образца (`_lay_down`), а ту зовут только точный lean-кадр и отмена после него.

    Превью меша двигает ТОТ ЖЕ меш на месте (`foreach_set`), не создавая и не освобождая датаблоки: поэтому его можно звать из таймера и модального оператора, не трогая шаг отмены.
    Любой другой вызов писателя — повод остановиться: превью, записанное мимо проверки состава меша (`_mesh_problem`), легло бы на чужую геометрию. Правило расширено
    WIDTH_REFRESH_LEAN_V1: точный кадр во время перетаскивания обязан пересобирать меш, когда раскладка сменилась, и отмена обязана вернуть то, что было.
    """

    glue = "envelope_width_mesh_preview.py"
    assert _callers_of("write_preview_geometry") == {glue: {"preview_mesh_now", "restore_base_mesh", "_lay_down"}}
    assert _callers_of("rebuild_mesh_from_image") == {glue: {"_lay_down"}}
    assert _callers_of("restore_geometry") == {glue: {"_recover_write"}}
    assert _callers_of("_recover_write") == {glue: {"preview_mesh_now", "lean_exact_now", "_restore_origin"}}
    rollback = _functions_of(glue)["_recover_write"]
    attrs = {node.attr for node in ast.walk(rollback) if isinstance(node, ast.Attribute)}
    assert {"width_mesh_owner", "sample", "as_pointer", "session_uid", "mesh_uid", "object_uid"} <= attrs
    assert {"drop_model", "capture_ownership"} <= _called_names(rollback)
    # LIVE_DRAG_ONE_WRITE_V1: `lay_exact_now` - числа образца на экране, когда кадр к курсору не лёг (под той же проверкой владения).
    assert _callers_of("_lay_down") == {glue: {"lean_exact_now", "_restore_origin", "lay_exact_now"}}
    path = HOST_PACKAGE / glue
    for function in ("preview_mesh_now", "restore_base_mesh", "lean_exact_now", "_restore_origin", "lay_exact_now"):
        node = next(item for item in ast.walk(_parse(path)) if isinstance(item, ast.FunctionDef) and item.name == function)
        assert "_mesh_problem" in _called_names(node), f"{function} пишет превью, не спросив, принадлежит ли меш сертификату"
    for function in ("lean_exact_now", "_restore_origin", "lay_exact_now"):
        node = next(item for item in ast.walk(_parse(path)) if isinstance(item, ast.FunctionDef) and item.name == function)
        assert "capture_ownership" in _called_names(node) and "drop_model" in _called_names(node), f"{function}: пересборка меша без владения и без снятия модели"


def _functions_of(name: str) -> dict:
    return {
        node.name: node
        for node in ast.walk(_parse(HOST_PACKAGE / name))
        if isinstance(node, ast.FunctionDef)
    }


def test_every_exact_write_of_the_decal_mesh_records_the_mesh_ownership_in_the_same_function():
    """Точная запись меша (кнопка, точный результат живой ширины) фиксирует владение мешем СРАЗУ после записи (`capture_ownership`).

    Превью меша пишется только в меш, которым владеет сессия: тождество объекта и датаблока, поколение раскладки и её отпечаток, снятые
    сразу после точной записи (аудит ad6074f, F2). Функция, которая ставит образец на экран (`note_button_display`, `note_exact_display`), без
    фиксации владения оставила бы превью без доказательства, что меш тот, а размеры и свойства такого доказательства не дают.
    """

    found: dict = {}
    for path in _python_files(HOST_PACKAGE):
        if path.name == "envelope_width_mesh_preview.py":
            continue
        for node in ast.walk(_parse(path)):
            if isinstance(node, ast.FunctionDef):
                names = _called_names(node)
                for noted in ("note_button_display", "note_exact_display"):
                    if noted in names:
                        found.setdefault(noted, {})[(path.name, node.name)] = "capture_ownership" in names
    assert set(found) == {"note_button_display", "note_exact_display"}, found
    assert {key[0] for key in found["note_button_display"]} == {"envelope_production_operator.py"}, found
    assert {key[0] for key in found["note_exact_display"]} == {"envelope_width_live.py"}, found
    assert all(captured for item in found.values() for captured in item.values()), found


def test_the_decal_ownership_is_checked_before_a_preview_write_and_every_external_change_drops_the_model():
    """Кадр сверяет владение (поколение, указатели и `session_uid`), а внешнее изменение (история, depsgraph) снимает модель названно.

    Строго, а не «сверим потом»: после шага истории или чужого обновления геометрии декали указатели, счётчики и свойства меша
    не доказывают ничего (аудит ad6074f, F2).
    """

    preview = _functions_of("envelope_width_mesh_preview.py")
    problem = preview["_mesh_problem"]
    attributes = {node.attr for node in ast.walk(problem) if isinstance(node, ast.Attribute)}
    assert {"width_mesh_owner", "sample", "as_pointer", "session_uid", "recheck_after"} <= attributes, sorted(attributes)
    assert "_read_layout" in _called_names(problem)
    for function in ("preview_mesh_now", "restore_base_mesh", "note_history", "note_decal_updates"):
        assert "drop_model" in _called_names(preview[function]), f"{function} не снимает модель названно"
    assert "_mesh_problem" in _called_names(preview["preview_mesh_now"]) and "_mesh_problem" in _called_names(preview["restore_base_mesh"])
    assert "note_decal_updates" in _called_names(_functions_of("envelope_width_live.py")["note_depsgraph"])
    assert "note_depsgraph" in _called_names(_functions_of("envelope_width_modal.py")["_after_depsgraph"])
    assert "note_history" in _called_names(_functions_of("envelope_width_live.py")["reconcile_after_history"])


def test_a_refuted_domain_reaches_the_trust_ledger_and_the_next_model_is_built_under_it():
    """Опровержение точным прогоном не только записывается: оно двигает журнал доверия, а следующая модель строится под ним (аудит F5)."""

    preview = _functions_of("envelope_width_mesh_preview.py")
    assert {"deviation", "advance_ledger", "_model_or_refusal"} <= _called_names(preview["finish_live_run"])
    assert "build_model" in _called_names(preview["_model_or_refusal"])
    assigned = {
        target.attr
        for node in ast.walk(preview["note_exact_display"])
        if isinstance(node, ast.Assign)
        for target in node.targets
        if isinstance(target, ast.Attribute)
    }
    assert "width_trust" in assigned, "точный результат обязан положить журнал доверия в сессию"
    compute = next(
        node
        for node in ast.walk(_functions_of("envelope_width_live.py")["_begin"])
        if isinstance(node, ast.FunctionDef) and node.name == "compute"
    )
    keywords = {
        keyword.arg
        for call in ast.walk(compute)
        if isinstance(call, ast.Call) and _called_names_of(call) == "finish_live_run"
        for keyword in call.keywords
    }
    assert "trust" in keywords, "поток точного счёта обязан получить журнал доверия значением"


#: Слова, в которых хост вправе называть `certificate`: исход, названный решением владельца (S6a), причины модели про сертификат ядра и ссылки на сам сертификат домена.
_SANCTIONED_CERTIFICATE_WORDS = frozenset(
    {
        "PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1",
        "DOMAIN_NO_CERTIFICATE",
        "PARAM_NO_CERTIFICATE",
        "DOMAIN_SHAPE_MISMATCH",
        "PARAM_CERTIFICATE_SHAPE_MISMATCH",
        "PARAM_CERTIFICATE_ALPHA_MISMATCH",
        "_certificate_slopes",
        "certificate",
    }
)


def test_the_preview_model_names_the_certificate_only_as_the_kernel_artifact_and_says_the_structure_is_verified_afterwards():
    """Модель превью не обещает больше, чем есть (аудит ad6074f, F4; пересмотрено S6a, `PREVIEW_MESH_FROM_AFFINE_CERTIFICATE_V1`).

    Раньше слово «сертификат» было запрещено вовсе: многочлен через образцы — эвристика без границы ошибки. Теперь форму зависимости выпускает ядро: аффинный сертификат одного
    прогона (`cftuv_envelope.materialize.parametric`), точный внутри заверенного интервала при неизменной структуре. Решения тесселяции, силуэта и митры сварки он НЕ заверяет, и это
    остаётся апостериорной сверкой. Поэтому слово разрешено ровно в таких местах: исход, причины модели и ссылка на сам сертификат домена (`_SANCTIONED_CERTIFICATE_WORDS`), а КАЖДАЯ строка
    статуса, которая его называет, обязана тут же сказать, на чём он стоит и что проверяется потом: «affine certificate» и «structure verified afterwards» либо «of one exact run».
    """

    assert not (HOST_PACKAGE / "envelope_width_certificate.py").exists(), "модель превью называется `envelope_width_preview_model`"
    for name in (
        "envelope_width_preview_model.py",
        "envelope_width_mesh_preview.py",
        "envelope_width_live.py",
        "envelope_width_session.py",
        "envelope_width_modal.py",
    ):
        tree = _parse(HOST_PACKAGE / name)
        docstrings = {
            id(node.body[0].value)
            for node in ast.walk(tree)
            if isinstance(node, (ast.Module, ast.FunctionDef, ast.ClassDef))
            and node.body
            and isinstance(node.body[0], ast.Expr)
            and isinstance(node.body[0].value, ast.Constant)
        }
        words = []
        for node in ast.walk(tree):
            if isinstance(node, ast.Name):
                words.append(node.id)
            elif isinstance(node, ast.Attribute):
                words.append(node.attr)
            elif isinstance(node, (ast.FunctionDef, ast.ClassDef)):
                words.append(node.name)
            elif isinstance(node, ast.arg):
                words.append(node.arg)
            elif isinstance(node, ast.alias):
                words.append(node.name)
            elif isinstance(node, ast.Constant) and isinstance(node.value, str) and id(node) not in docstrings:
                words.append(node.value)
        unsanctioned = []
        for word in words:
            if "certificate" not in word.lower() or word in _SANCTIONED_CERTIFICATE_WORDS:
                continue
            lowered = word.lower()
            honest = "affine certificate" in lowered and ("structure verified afterwards" in lowered or "of one exact run" in lowered)
            constant_name = word == word.upper() and "_" in word and "CERTIFICATE" in word and word in _SANCTIONED_CERTIFICATE_WORDS
            if not (honest or constant_name):
                unsanctioned.append(word)
        assert not unsanctioned, f"{name} называет модель превью сертификатом там, где это не разрешено: {unsanctioned}"


FORBIDDEN_PREVIEW_NAMES = frozenset(
    {
        "_newton",
        "request_prime",
        "ensure_prime",
        "next_prime_alpha",
        "note_prime",
        "wants_prime",
        "prime_scheduler_of",
        "width_prime",
        "width_aux",
        "width_prime_attempts",
        "PURPOSE_PRIME",
        "PRIME_ATTEMPTS",
        "CURVED_REACH_RATIO",
        "CHORD_REACH_RATIO",
        "CURVATURE_NOISE_ULPS",
    }
)


def test_the_preview_model_is_read_from_the_certificate_never_fitted_and_never_primed():
    """Форму зависимости от ширины даёт сертификат ядра из ОДНОГО прогона (S6a): подгонки многочлена по образцам, «досягаемости» модели и затравочных прогонов при входе в инструмент больше нет.

    Возврат любого из прежних имён — возврат второго прогона на входе (0.8 с на `building`, 6 с на `cover.008`) и приблизительной формы там, где ядро знает точную.
    """

    found = []
    for path in _python_files(HOST_PACKAGE):
        tree = _parse(path)
        for node in ast.walk(tree):
            names = []
            if isinstance(node, (ast.FunctionDef, ast.ClassDef)):
                names.append(node.name)
            elif isinstance(node, ast.Name):
                names.append(node.id)
            elif isinstance(node, ast.Attribute):
                names.append(node.attr)
            elif isinstance(node, ast.alias):
                names.append(node.name)
            elif isinstance(node, ast.arg):
                names.append(node.arg)
            elif isinstance(node, ast.keyword) and node.arg:
                names.append(node.arg)
            found += [(path.name, name) for name in names if name in FORBIDDEN_PREVIEW_NAMES]
    assert not found, f"вернулась подгонка или затравка превью: {sorted(set(found))}"


def test_the_affine_certificate_is_computed_after_the_answer_and_never_inside_its_stages():
    """Сертификат (`materialize.parametric`) считается ПОСЛЕ ответа и на своём бюджете: ни счётчики, ни статьи `EXACT_WORK_*`, ни дайджесты, ни память резки он не двигает.

    Исполняемо: в `_materialize_domain` вызов `certificate_of` стоит ПОСЛЕ вычисления счётчиков (`_counters`), валидации и аудита, а в `parametric.py` резка в боковых точках идёт мимо памяти
    резки и на `unlimited_reference_budget`, а не на бюджете домена.
    """

    materialize = REPO_ROOT / "kernel" / "src" / "cftuv_envelope" / "materialize"
    body = next(node for node in ast.walk(_parse(materialize / "domain.py")) if isinstance(node, ast.FunctionDef) and node.name == "_materialize_domain")
    where: dict = {}
    for node in ast.walk(body):
        if isinstance(node, ast.Call):
            where.setdefault(_called_names_of(node), node.lineno)
    assert "certificate_of" in where, "_materialize_domain не зовёт certificate_of"
    for earlier in ("_counters", "batch_readers", "_step_facts"):
        assert earlier in where, f"_materialize_domain не зовёт {earlier}"
        assert where["certificate_of"] > where[earlier], f"сертификат считается раньше {earlier}: он мог бы сдвинуть ответ"
    source = (materialize / "parametric.py").read_text(encoding="utf-8")
    assert "unlimited_reference_budget" in source and "use_memo=False" in source, "боковые резки идут мимо памяти резки и на своём бюджете"
    assert "clip_memo_disabled" not in source and "_SIDE_CUT_LOCK" not in source, "мимо памяти - параметр вызова, а не флаг процесса под замком (CLIP_MEMO_MODE_PER_CALL_V1)"


def test_a_model_frame_is_computed_and_written_only_by_the_preview_and_never_enters_a_committed_result():
    """PREVIEW_DEVELOPABLE_FROZEN_NORMAL_V1: кадр модели (в нём приближённые домены-развёртки) существует только на экране.

    Исполняемо: кадр модели (`evaluate`) зовёт ровно один вход главного потока — `preview_mesh_now` в `envelope_width_mesh_preview.py`; его позиции и UV (`positions_and_uvs`, `shadow_prediction`)
    читают только сама модель; а `write_preview_geometry` зовут кадр модели (`preview_mesh_now`) и кадры самой базы (`base_frame`: отмена, lean-замена). Точный результат (кнопка, lean-такт, подтверждение) модуль
    модели не импортирует вовсе: приближённые числа не попадают в `ProductionDomainResultV1`, образец и дайджест.
    """

    callers: dict = {}
    for path in _python_files(HOST_PACKAGE):
        for function in (node for node in ast.walk(_parse(path)) if isinstance(node, ast.FunctionDef)):
            for node in ast.walk(function):
                if isinstance(node, ast.Call):
                    name = _called_names_of(node)
                    if name in ("evaluate", "coherent_frame", "positions_and_uvs", "shadow_prediction"):
                        callers.setdefault(name, set()).add((path.name, function.name))
    assert callers.get("evaluate", set()) >= {("envelope_width_mesh_preview.py", "preview_mesh_now")}
    assert {item for item in callers["evaluate"] if item[0] != "envelope_width_preview_model.py"} == {("envelope_width_mesh_preview.py", "preview_mesh_now")}, callers["evaluate"]
    # LIVE_DRAG_COHERENT_V1: связный кадр (экстраполяция за окно, конечная разность) - тоже только экран, тот же единственный вход.
    assert {item for item in callers.get("coherent_frame", set()) if item[0] != "envelope_width_preview_model.py"} == {("envelope_width_mesh_preview.py", "preview_mesh_now")}, callers.get("coherent_frame")
    # Составной образец инкрементального такта (WIDTH_REFRESH_INCREMENTAL_V1, `envelope_width_composite`) - второй читатель кадра модели: обслуженные домены он двигает тем же `positions_and_uvs`, что кадр мыши, и ничего не пишет в
    # меш (меш пишет только `lean_exact_now` через `_lay_down`); поэтому он единственный, кроме слоя превью, кому разрешено знать модель.
    readers = {"positions_and_uvs": {("envelope_width_composite.py", "compose_sample")}, "shadow_prediction": set()}
    for name in ("positions_and_uvs", "shadow_prediction"):
        outside = {item for item in callers.get(name, set()) if item[0] != "envelope_width_preview_model.py"} - readers[name]
        assert not outside, f"кадр модели ({name}) читает не модель: {sorted(outside)}"
    importers = sorted(path.name for path in _python_files(HOST_PACKAGE) if _imports_module(path, "envelope_width_preview_model"))
    assert importers == ["envelope_width_composite.py", "envelope_width_mesh_preview.py"], f"модель превью импортирует не только слой превью и составной образец: {importers}"
    frame_writers = set()
    for path in _python_files(HOST_PACKAGE):
        for function in (node for node in ast.walk(_parse(path)) if isinstance(node, ast.FunctionDef)):
            calls = [node for node in ast.walk(function) if isinstance(node, ast.Call)]
            if any(_called_names_of(call) == "write_preview_geometry" for call in calls):
                frame_writers.add((path.name, function.name, any(_called_names_of(call) in ("evaluate", "coherent_frame") for call in calls)))
    assert {item[:2] for item in frame_writers if item[2]} == {("envelope_width_mesh_preview.py", "preview_mesh_now")}, frame_writers


def test_only_the_live_tick_serves_domains_by_the_certificate_and_only_the_rebase_module_makes_a_rebased_result():
    """WIDTH_REFRESH_INCREMENTAL_V1: результат домена, сдвинутый сертификатом, существует только внутри тика перетаскивания и на экране.

    Исполняемо: `rebased_result` зовёт ровно `envelope_width_rebase.py` (никто больше не собирает такую копию); `run_production(served=...)` зовёт ровно поток счёта живой ширины (`compute` в `_begin`), поэтому
    кнопка, подтверждение и COMMIT-обновление не получают ни одного обслуженного домена; а сами модули сдвига и политики чистые (ни `bpy`, ни настроек, ни сессии).
    """

    makers, servers = set(), set()
    for path in _python_files(HOST_PACKAGE):
        for node in ast.walk(_parse(path)):
            if not isinstance(node, ast.Call):
                continue
            name = _called_names_of(node)
            if name == "rebased_result":
                makers.add(path.name)
            if name == "run_production" and any(keyword.arg in ("served", "skipped") for keyword in node.keywords):
                servers.add(path.name)
    assert makers == {"envelope_width_rebase.py"}, makers
    assert servers == {"envelope_width_live.py"}, servers
    for name in ("envelope_width_rebase.py", "envelope_width_incremental.py"):
        leaked = {"bpy", "bmesh", "mathutils", "gpu"} & _imported_roots(HOST_PACKAGE / name)
        assert not leaked, f"{name} импортирует {sorted(leaked)}: сдвиг и политика сверки чистые (их зовёт поток счёта)"
    source = (HOST_PACKAGE / "envelope_width_incremental.py").read_text(encoding="utf-8")
    assert "time" not in _imported_roots(HOST_PACKAGE / "envelope_width_incremental.py"), "политика сверки считает значения (путь ширины, число тактов), а не часы"
    leaked = {"bpy", "bmesh", "mathutils", "gpu"} & _imported_roots(HOST_PACKAGE / "envelope_width_composite.py")
    assert not leaked, f"составной образец импортирует {sorted(leaked)}: он чистый (его зовёт поток счёта)"
    assert "INCREMENTAL_VERIFY_AFTER_TICKS" in source and "INCREMENTAL_VERIFY_AFTER_DISTANCE" in source


def test_a_tick_that_serves_domains_is_never_a_committed_answer():
    """Обслуженный сертификатом результат не ложится в кэши и не пишется писателем с квитанцией: lean-метка стоит на самом результате, а `run_production` отказывает `served` без `lean`.

    Поведение (отказ, `LeanResultError` у кэшей, лишь lean-массивы) держит `tests/test_envelope_width_incremental.py`; здесь закреплено, что отказ стоит в коде прогона и что копия строится как lean-результат.
    """

    export = _parse(HOST_PACKAGE / "envelope_production_export.py")
    run_production = next(node for node in ast.walk(export) if isinstance(node, ast.FunctionDef) and node.name == "run_production")
    guard = [node for node in ast.walk(run_production) if isinstance(node, ast.If) and "served" in {item.id for item in ast.walk(node.test) if isinstance(item, ast.Name)} and "lean" in {item.id for item in ast.walk(node.test) if isinstance(item, ast.Name)}]
    assert guard and any(isinstance(item, ast.Raise) for item in ast.walk(guard[0])), "served / skipped без lean не отказан"
    result = _parse(HOST_PACKAGE / "envelope_production_result.py")
    maker = next(node for node in ast.walk(result) if isinstance(node, ast.FunctionDef) and node.name == "rebased_result")
    assert any(isinstance(node, ast.keyword) and node.arg == "lean" for node in ast.walk(maker)), "копия не помечена lean"


def _imports_module(path: Path, module: str) -> bool:
    """Модуль импортирует `module` относительно пакета (`from .module import ...`) либо по полному имени."""

    for node in ast.walk(_parse(path)):
        if isinstance(node, ast.ImportFrom) and node.module and (node.module == module or node.module.endswith("." + module)):
            return True
        if isinstance(node, ast.Import) and any(alias.name.endswith(module) for alias in node.names):
            return True
    return False
def _called_names_of(call: ast.Call) -> str:
    return call.func.id if isinstance(call.func, ast.Name) else getattr(call.func, "attr", "")


#: Входы инструмента ширины и вопрос, который каждый из них обязан задавать: у АКТИВНОГО объекта есть своя декаль,
#: а запись кнопки этого окна — про него (`envelope_width_live.availability_problem`). Запись кнопки одна на окно, и
#: вход без этого вопроса правит декаль объекта, который уже не активен (ошибка владельца: «аджастмент есть, а сетки
#: для аджастмента нет»).
_WIDTH_ENTRY_POINTS = (
    ("envelope_width_modal.py", "poll", "poll_problem"),
    ("envelope_width_modal.py", "invoke", "poll_problem"),
    ("envelope_width_session.py", "poll_problem", "width_problem"),
    ("envelope_width_session.py", "begin_adjust", "poll_problem"),
    ("envelope_width_live.py", "schedule_width_live", "width_problem"),
    ("envelope_width_live.py", "reconcile_after_history", "width_problem"),
    ("envelope_width_live.py", "draw_decal_width_rows", "width_problem"),
    ("envelope_width_live.py", "sync_width_field", "width_problem"),
    ("envelope_width_live.py", "follow_active_object", "width_problem"),
    ("envelope_width_live.py", "request_drag_tick", "width_problem"),
    ("envelope_width_live.py", "width_problem", "availability_problem"),
)


def _called_names(function: ast.FunctionDef) -> set[str]:
    return {
        node.func.id if isinstance(node.func, ast.Name) else getattr(node.func, "attr", "")
        for node in ast.walk(function)
        if isinstance(node, ast.Call)
    }


def test_every_press_refuses_a_width_that_is_not_positive_before_the_pool():
    """WIDTH_NOT_POSITIVE_REFUSED_AT_PRESS_V1: кнопка (`execute`) и такт/COMMIT живой ширины (`_begin`) спрашивают `width_refusal` раньше пула и прогона.

    На ширине <= 0 огибающая пуста: прогон дал бы пустые батчи, отказы доменов и пустой меш вместо прежнего (полевая регрессия 2026-10-30).
    """

    for module, function, later in (("envelope_production_operator.py", "execute", "_build_and_write"), ("envelope_width_live.py", "_begin", "peek_domain_pool")):
        calls = [node for node in ast.walk(_functions_of(module)[function]) if isinstance(node, ast.Call)]
        first = {name: min(node.lineno for node in calls if _called_names_of(node) == name) for name in ("width_refusal", later)}
        assert first["width_refusal"] < first[later], f"{module}:{function} спрашивает `width_refusal` после `{later}`"


def test_the_width_session_a_tool_fakes_for_the_confirm_carries_everything_the_confirm_reads():
    """`finish_adjust` читает у сессии инструмента ширины несколько полей. Инструмент замера, который подтверждает перетаскивание поддельной
    сессией (`tools/blender_live_drag.py`: он ведёт планировщик, а не автомат), обязан дать их все - иначе подтверждение падает в Blender,
    а не здесь (WIDTH_FLOOR_POSITIVE_V1 добавил `floor_hits`).
    """

    finish = _functions_of("envelope_width_session.py")["finish_adjust"]
    read = {
        node.attr
        for node in ast.walk(finish)
        if isinstance(node, ast.Attribute) and isinstance(node.value, ast.Attribute) and node.value.attr == "session"
    }
    assert {"width", "phase", "floor_hits"} <= read, read
    fakes = [
        keyword.value
        for call in ast.walk(_parse(TOOLS / "blender_live_drag.py"))
        if isinstance(call, ast.Call) and _called_names_of(call) == "SimpleNamespace"
        for keyword in call.keywords
        if keyword.arg == "session" and isinstance(keyword.value, ast.Call)
    ]
    assert fakes, "the live drag tool confirms with a fake session"
    for fake in fakes:
        given = {keyword.arg for keyword in fake.keywords}
        assert read <= given, f"the fake session of the live drag tool lacks {sorted(read - given)}"


def test_a_drag_event_never_computes_the_full_contour_while_the_mesh_model_can_move_the_mesh():
    """PREVIEW_CONTOUR_ONLY_WHERE_MODEL_HELD_V1: событие перетаскивания и калбэк ползунка идут через `width_event_preview`.

    Линии превью на каждом событии стоили 4.9 мс (`building`) и 34 мс (`cover.008`, до 480) против 0.6 и 3.1 мс кадра настоящего меша
    (`DRAG_PATH_MAP.md`, T9). Прямой вызов `preview_now` без набора пропуска в этих входах вернул бы цену и линии поверх живого меша.
    Вход инструмента (`begin_adjust`) зовёт `preview_now` только с набором пропуска: `moving_now`.
    """

    for module, function in (("envelope_width_session.py", "apply_step"), ("envelope_width_live.py", "schedule_width_live")):
        node = _functions_of(module)[function]
        names = _called_names(node)
        assert "width_event_preview" in names, f"{module}:{function} обходит единый путь события превью"
        assert not names & {"preview_now", "preview_mesh_now"}, f"{module}:{function} зовёт линии или кадр мимо `width_event_preview`"
    begin = _functions_of("envelope_width_session.py")["begin_adjust"]
    entry_calls = [call for call in ast.walk(begin) if isinstance(call, ast.Call) and _called_names_of(call) == "preview_now"]
    assert entry_calls and all(len(call.args) >= 4 or any(key.arg == "skip_patches" for key in call.keywords) for call in entry_calls)
    assert "moving_now" in _called_names(begin)
    event = _functions_of("envelope_width_live.py")["width_event_preview"]
    assert {"preview_mesh_now", "preview_now"} <= _called_names(event)


@pytest.mark.parametrize("module, function, question", _WIDTH_ENTRY_POINTS)
def test_every_width_entry_point_asks_whether_the_active_object_has_its_own_decal(module, function, question):
    path = HOST_PACKAGE / module
    found = [
        node
        for node in ast.walk(_parse(path))
        if isinstance(node, ast.FunctionDef) and node.name == function
    ]
    assert found, f"{module}: функции {function} нет"
    assert all(question in _called_names(node) for node in found), (
        f"{module}:{function} не зовёт {question}: вход инструмента ширины обходит вопрос "
        "«есть ли у активного объекта своя свежая декаль»."
    )


def test_the_width_tool_names_the_reason_on_the_disabled_button_and_follows_the_active_object():
    """Отключённая кнопка называет причину (`poll_message_set`), а смена активного объекта идёт через depsgraph."""

    path = HOST_PACKAGE / "envelope_width_modal.py"
    poll = next(
        node
        for node in ast.walk(_parse(path))
        if isinstance(node, ast.FunctionDef) and node.name == "poll"
    )
    assert "poll_message_set" in _called_names(poll)
    handlers = next(
        node.value
        for node in _parse(path).body
        if isinstance(node, ast.Assign) and any(getattr(t, "id", "") == "_HANDLERS" for t in node.targets)
    )
    registered = {
        item.elts[0].value for item in handlers.elts if isinstance(item, ast.Tuple)
    }
    assert "depsgraph_update_post" in registered, sorted(registered)


# --------------------------------------------------------------------------
# 2. Мёртвый код
# --------------------------------------------------------------------------


# Модули, на которые не ссылается ни один импорт, но которые нужны как точки
# входа. Всё остальное без входящих ссылок — мёртвый код.
ENTRY_POINT_MODULES = frozenset({"__init__"})


def test_no_orphan_modules_in_host_package():
    """Модуль без единой входящей ссылки — мёртвый код, удаляйте его.

    Этот тест пойман на реальном случае: `cftuv/band_operator.py` (447 строк)
    пережил объявленное удаление. История сохранилась в Git на 35146aec.
    """

    modules = {
        path.stem for path in _python_files(HOST_PACKAGE)
    } - ENTRY_POINT_MODULES

    referenced: set[str] = set()
    for path in _python_files(HOST_PACKAGE) + _python_files(TESTS) + _python_files(TOOLS):
        for root in _imported_roots(path):
            if root in modules and root != path.stem:
                referenced.add(root)

    orphans = sorted(modules - referenced)
    assert not orphans, (
        f"Модули без входящих ссылок: {orphans}. "
        "Мёртвый код удаляется, а не сохраняется «на всякий случай» — "
        "история git помнит его и без этого."
    )


DELETED_LEGACY_PATHS = (
    "Hotspot_UV_v2_5_19.py",
    "Hotspot_UV_v2_5_26.py",
    ".tmp_review",
    "cftuv/band_operator.py",
    # Фаза 4 роадмапа: legacy decal-конвейеры PATCH_VORONOI и RAIL_PLANAR
    # вместе со всем хостом, который существовал только ради них.
    "cftuv/decals.py",
    "cftuv/decal_voronoi.py",
    "cftuv/decal_rails.py",
    "cftuv/decal_rail_geometry.py",
    "cftuv/decal_charts.py",
    "cftuv/decal_chart_admission.py",
    "cftuv/decal_chart_measurement.py",
    "cftuv/decal_chart_parametrization.py",
    "cftuv/decal_atlas.py",
    "cftuv/decal_corner_model.py",
    "cftuv/decal_distance_witness.py",
    "cftuv/decal_diagram.py",
    "cftuv/decal_geometry.py",
    "cftuv/decal_session.py",
    "cftuv/decal_modal.py",
    "cftuv/decal_gpu_preview.py",
    "cftuv/decal_transform.py",
    # UNIFORM_UV_CUT_V1 (решение владельца 2026-12-08): режим UV «Uniform trim» вырезан целиком до переноса на Rust.
    "cftuv/envelope_uniform_context.py",
    "kernel/src/cftuv_envelope/materialize/uv_phase.py",
    "kernel/src/cftuv_envelope/materialize/uv_uniform.py",
    "kernel/tests/test_materialize_uniform_uv.py",
)

#: UNIFORM_UV_CUT_V1: имена вырезанного режима «Uniform trim» в исходниках хоста, ядра, нативного кода и инструментов. Имя закона
#: (`UV_UNIFORM_TRIM_FAN_V1`) остаётся только там, где сохранённая сцена читается как «Straight strips» с исходом `UV_MODE_RETIRED:UNIFORM`.
#: Закон наклонов UV-форм (`uniform_uv_slopes`, тексты отказов `UV_UNIFORM_SLOPE_*`) и счётчики силуэта `UNIFORM_*` - DIRECT, не этот режим.
CUT_UNIFORM_NAMES = (
    "UV_UNIFORM_TRIM_FAN_V1",
    "ENVELOPE_UV_POLICY_UNIFORM_TRIM_FAN",
    "uv_context",
    "UV_CONTEXT",
    "UniformUvPhase",
    "UniformUvPlanV1",
    "UniformUvRefusal",
    "compile_uniform_uv_context",
    "compile_uniform_phase_plan",
    "collect_phase_facts",
    "with_uniform_context",
    "build_uniform_plan",
    "map_uniform_uv",
    "plan_from_context",
    "uniform_support_graph",
    "envelope_uniform_context",
    "uv_uniform",
    "uv_phase",
    "_uniform_plan",
    "_uniform_mapping",
    "uv_anchored",
    "UNIFORM_BASIS_MISMATCH",
    "BEVEL_WINGS_OFF_UNDER_UNIFORM",
)
CUT_UNIFORM_NAME_KEPT_IN = {"UV_UNIFORM_TRIM_FAN_V1": {"cftuv/envelope_request_policy.py"}}


def test_the_cut_uniform_uv_mode_stays_cut():
    """UNIFORM_UV_CUT_V1: имена режима «Uniform trim» не возвращаются в исходники; вернуть режим - осознанный коммит, который правит эту таблицу."""

    roots = ("cftuv", "kernel/src", "native", "tools")
    found = []
    for root in roots:
        for path in sorted((REPO_ROOT / root).rglob("*")):
            if path.suffix not in (".py", ".rs") or not path.is_file() or "target" in path.relative_to(REPO_ROOT).parts:
                continue
            relative = path.relative_to(REPO_ROOT).as_posix()
            text = path.read_text(encoding="utf-8")
            for name in CUT_UNIFORM_NAMES:
                if re.search(rf"(?<![A-Za-z0-9_]){re.escape(name)}(?![A-Za-z0-9_])", text) and relative not in CUT_UNIFORM_NAME_KEPT_IN.get(name, ()):
                    found.append((relative, name))
    assert not found, f"имена вырезанного режима Uniform trim вернулись: {found}"


def test_deleted_legacy_stays_deleted():
    """Удалённое легаси не возвращается: монолит, BAND-оператор, decal-конвейеры.

    `AGENTS.md` требовал этого прозой; правило нарушалось. Теперь оно исполняемое.
    Decal-конвейеров было три, и каждая возможность стоила втрое; остался один —
    envelope-ядро. Возвращение старого движка — не откат, а третий конвейер снова.
    """

    resurrected = [name for name in DELETED_LEGACY_PATHS if (REPO_ROOT / name).exists()]
    assert not resurrected, (
        f"Удалённое легаси вернулось в дерево: {resurrected}. "
        "Если код снова нужен — достаньте его из истории git осознанным коммитом "
        "и удалите запись из DELETED_LEGACY_PATHS."
    )


# --------------------------------------------------------------------------
# 3. Бюджеты размера — храповик
#
# Значения ниже заморожены по состоянию на момент введения бюджетов.
# Их можно только УМЕНЬШАТЬ. Увеличение значения в таблице — это заявление
# «я осознанно наращиваю долг», и оно должно обсуждаться, а не проходить молча.
#
# Файла нет в таблице => действует строгий лимит для нового кода.
# --------------------------------------------------------------------------


NEW_MODULE_LINE_LIMIT = 2000
NEW_FUNCTION_LINE_LIMIT = 120


# Модули, превышающие NEW_MODULE_LINE_LIMIT на момент заморозки.
MODULE_LINE_ALLOWANCE = {
    # Реестр допусков - данные, одна запись на допуск (~35 строк); WALL_NODE_NEAR_WELD_V1 вывела его за предел, три записи UNFOLD_ALONG_U_V1 (вырожденный треугольник,
    # страж растяжения, равенство нативного порта; ~18 строк каждая) - до 2090. Лечение - разбить реестр на модули по стадиям.
    "kernel/src/cftuv_envelope/contracts/tolerance_policy.py": 2100,
    # DENS-PROJECTIVE-CHART: владелец разрешил узкий остаточный потолок после
    # extraction exact-atlas helpers в sibling `adaptive_density_atlas.py`.
    # Старый single-chart закон оставлен в исходном модуле ради byte-stability.
    "kernel/src/cftuv_envelope/reference/adaptive_density_fan.py": 2200,
    # 3107 -> 3053 (измерение угла ушло в ядро) -> 3070. +17 куплены осознанно:
    # семь счётчиков стадии INTERACTION, самой дорогой в поле (4595 мс из
    # 11.8 с на центральном патче) и единственной, про которую до них нечего
    # было сказать. Оптимизировать вслепую дороже семнадцати строк. Файл всё
    # ещё на 37 строк меньше, чем был до этой ветки, и по-прежнему числится
    # открытым блокером HOST_REQUEST_EXPORT_COMPLEXITY: его настоящее лечение —
    # генерация маппера из JSON-схемы, а не бритьё строк.
    # 3086 -> 3101. +15 за счётчики привязки к решётке (R0). Заведены ДО самой
    # решётки намеренно: срез, который её вводит, иначе нечем принимать, а
    # счётчик, появившийся вместе с изменением, не может показать, что было до
    # него. Ниже — прежняя запись про ALGEBRAIC_CANONICALIZATIONS.
    # 3070 -> 3086. +16 за ALGEBRAIC_CANONICALIZATIONS — единственную величину,
    # которая объяснила полевое время после того, как его не объяснили ни
    # пересечения, ни число вкладов, ни длина чисел, ни сканы локализации точки.
    # Профиль bf6: 95 с из 158 в `_canonical_expr`.
    # 3114 -> 3115. +1: `grid_policy=` в вызове построения метрики. Политику
    # решётки хост обязан называть сам — ядро её за него не выбирает, ровно как
    # с планарностью, — и одна строка это ровно тот минимум, которым это
    # называется.
    # 3115 -> 3098. −17: пролог постадийного прогона (сцена топологии, перечень
    # доменов, их выделенные рёбра и `DecalRequestId`) вынесен в
    # `envelope_topology_export.stage_domain_inputs`. Второй движок (QUEUE)
    # обязан адресовать домены ТЕМИ ЖЕ номерами, иначе его колонка несравнима
    # с эталонной; копия пролога сделала бы сравнимость свойством копии.
    # Блокер HOST_REQUEST_EXPORT_COMPLEXITY остаётся открытым — файл стал
    # меньше, но не перестал быть слишком большим.
    # 3098 -> 3055. −43: разрешение выделения владельца (дополнение до полных
    # PhysicalChain, области доменов, проверка пары швов) вынесено в
    # `envelope_topology_export.resolve_selection_scope`. Выделение — факт
    # топологии хоста, а не запроса: тот же ответ нужен обоим движкам и
    # совместимому пути, и три копии дополнения разошлись бы. Блокер по-прежнему
    # открыт.
    # 3055 -> 3093. +38 за разведение схлопнутого имени отказа метрики. Хост
    # сводил ВСЕ `PlanarMetricAdmissionError` к
    # `RUNTIME_NEAR_PLANAR_PROJECTION_POLICY_REQUIRED`, поэтому поле читало
    # «нужна near-planar политика» ровно тогда, когда она уже была включена, а
    # отказал бюджет невязки. Куплены: пять имён исходов ядра в
    # `EnvelopeDebugHostOutcome`, перенос исхода ПО ИМЕНИ (`_host_outcome_for`)
    # вместо одной константы и `METRIC_STAGE_OUTCOMES` — множество отказов
    # ступени METRIC, названное один раз, чтобы разведение имени не переносило
    # домен на ступень COMPILE молча. Дешевле не выходит: имя, указывающее не на
    # ту причину, стоило полевой сессии диагностики. Блокер
    # HOST_REQUEST_EXPORT_COMPLEXITY по-прежнему открыт.
    # 3093 -> 2921. −172 при ДОБАВЛЕННОМ законе разреза физической цепочки по
    # точному излому (~172 строки: точный тест коллинеарности в 3D, обобщение
    # `_normalize_physical_seam_partitions` с PATCH-швов на все виды цепей,
    # `_angular_sites` — вершины разреза наравне с объявленными углами).
    # Оплачено удалением мёртвого `_exact_frame` (344 строки, вызовов ноль:
    # рациональная аффинная метрика вытеснила точный кадр ещё в прошлой ветке,
    # а orphan-тест ловит модули, не функции). Число опущено до фактического:
    # храповик затягивается там, где освободилось место, иначе освобождённое
    # место молча превращается в разрешение расти обратно.
    # 2921 -> 2919. −2 при добавленных исходах метрики (σ NEAR_PLANAR V2)
    # политике укладки и политике репера хоста: трёхстрочные члены enum склеены
    # в однострочные, новый параметр метрики встал в существующий вызов. Число
    # опущено до фактического.
    # 2919 -> 2916. −3 при ДОБАВЛЕННЫХ девяти исходах ступени развёртки (S1 DEVELOPABLE) в
    # `EnvelopeDebugHostOutcome` и в `METRIC_STAGE_OUTCOMES` и одной строке политики лестницы
    # кривизны в вызове метрики: семь трёхстрочных членов enum склеены в однострочные, а
    # девятнадцать имён множества ступени METRIC разложены по два в строке. Число опущено до
    # фактического.
    # 2916 -> 2911. −5 при ДОБАВЛЕННОМ имени отказа прямизны объявленной цепи
    # (`DEVELOPABLE_DECLARED_STRAIGHT_CHAIN_BENT`: член enum и имя в множестве METRIC), одном
    # параметре метрики и одной строке выборки объявленных прямыми цепей из снапшота: сигнатура
    # `_rational_affine_metric` и её вызов уложены в меньшее число строк. Число опущено до
    # фактического.
    # 2911 -> 2915. +4 за допуск растяжения развёртки ЗАПРОСА (STRETCH-BUDGET-POLICY): параметр `budget` метрики и
    # `developable_stretch_budget` в вызове ядра, в `build_envelope_decal_request` и в вызове запроса постадийного прогона.
    # Строки оформлены обычно (по одному аргументу), а не склеены ради потолка: аудит нашёл склейки нечитаемыми. Блокер
    # HOST_REQUEST_EXPORT_COMPLEXITY по-прежнему открыт.
    # 2915 -> 2918. +3 за память замечаний снапшота (PERF MATERIALIZE-SPEED): параметр `snapshot_issues_of` у
    # `build_envelope_decal_request` и его вызов с допуском растяжения запроса (замечания от допуска зависят, и память
    # сессии ключует по нему). Число поднято осознанно, до фактического.
    # 2918 -> 2945. +27 за полосовую карту (ПОЛОСА-C1): четыре исхода хоста (`EnvelopeDebugHostOutcome`) и три из них в
    # `METRIC_STAGE_OUTCOMES` (+7), параметр `chart_band` метрики и его вызов (+5), пропуск углов вне карты-полосы
    # (`ANGULAR_CORNERS_BEYOND_CHART_REACH`: перехват `BeyondChartReach` вокруг двух опор, проверка грани вне носителя и
    # параметр `triangle_ids` построителя углов, +12), политика досягаемости в запросе и отказ по alpha (`chart_reach_cap`, +3
    # вызова помощников). Сама логика полосы (выбор цепей, триггеры, отказ по alpha, координаты карты-полосы) вынесена в
    # `envelope_chart_band.py`, чтобы файл не рос ею. Блокер HOST_REQUEST_EXPORT_COMPLEXITY по-прежнему открыт. Число поднято
    # осознанно, до фактического.
    # 2945 -> 2880. −65 при добавленных трёх исходах разреза кольца (+3 члена `EnvelopeDebugHostOutcome`, +1 строка
    # `METRIC_STAGE_OUTCOMES`), именах карты у вершин разреза (`chart_edge_ends`, `chart_face_points`, пропуск углов на пути
    # разреза: +5) и новом правиле объявленного угла без стыка цепей (+5). Перечень мест поворота `_angular_sites` (66 строк)
    # вынесен в `envelope_angular_sites.angular_sites`: правило про объявленные углы на гладких замкнутых петлях - свой модуль,
    # а файл на потолке растёт только вызовами. Число опущено до фактического: храповик затягивается там, где освободилось
    # место. Блокер HOST_REQUEST_EXPORT_COMPLEXITY по-прежнему открыт.
    # 2880 -> 2882. +2 за факт хоста «грани соседа шва» (`AnalysisSnapshotV1.seam_neighbour_faces`, план станций цепей): импорт
    # помощника и его вызов в сборке снапшота; сама логика (какие грани соседа касаются внутренних вершин цепей) живёт в
    # `envelope_seam_neighbours.py`, а срез поверхности несёт `envelope_topology_export._PatchSurfaceIdView.neighbour_faces`.
    # Число поднято осознанно, до фактического.
    # 2882 -> 2884. +2 за закон масштаба решётки повторной попытки после отказа лотереи привязки (SOURCE_SNAP_PLANE_PRESERVED_RETRY_V1): строка
    # передачи закона ядру (только если он заказан) и строка его чтения из экспорта топологии. Повтор, множество отказов, ключи и запись
    # исхода живут в `envelope_snap_retry.py`. Число поднято осознанно, до фактического.
    # 2884 -> 2410. -474: EXPORT_SLICE_S0, ПЕРЕНОС без изменения поведения: цикл угловых отношений (`_build_angular_relations`, замыкания `owner_support` и
    # `direction_payload`, 399 строк) ушёл в `envelope_angular_relations.py` (шов `angular`), в большом файле остался псевдоним прежнего имени и вызов. Число опущено до
    # фактического: храповик затягивается там, где освободилось место. Блокер HOST_REQUEST_EXPORT_COMPLEXITY по-прежнему открыт.
    "cftuv/envelope_request_export.py": 2410,
    # 2000 -> 2029. +29 сверх общего потолка куплены осознанно (CANCELLED_REPLIES_READ_BY_THE_NEXT_RUN_V1): долг воркера (`owed`), побудка (`_Wake`), сторож отмены
    # прогона и чтение долга следующим читателем (прогон и шаг простоя) живут рядом с протоколом труб, который они продолжают; вынос в соседний модуль потребовал бы
    # импорта частных имён протокола. Число - фактическое.
    # 2029 -> 2031. +2 (POOL_REPLY_MODULES_PREIMPORTED_V1): список модулей воркера до «готов» стал функцией (`load_worker_modules`), которую зовёт и старт пула
    # родителя (`_launch`): родитель поднимает модули ответа тем же списком, а не своим.
    # 2031 -> 2032. +1 (SLOTS_DATACLASS_PICKLE_V1): импорт `envelope_slots_pickle.dumps`, которым теперь снимаются кадры и пикл подготовки холодного ответа; сам пикл - в своём модуле.
    # 2032 -> 1985. -47: тождество окружения (`kernel_fingerprint`, `package_directory`, `describe_environment`) ушло в `envelope_pool_environment` (ПЕРЕНОС, имена переэкспортированы),
    # ожидание прогрева и живых невзятых процессов - в `envelope_pool_worker_start`; на освободившемся месте - исходы раннего старта и граница прогрева (ревью HOST-1). Число - фактическое.
    "cftuv/envelope_domain_pool.py": 1985,
    # 2000 -> 2004. +4: проверка нормали плоскости сменила предмет. Прежде
    # валидатор требовал побитового равенства `A × B`, то есть закреплял
    # КОНКРЕТНЫЙ вывод нормали, а не свойство плоскости, и любой другой (лучше
    # обусловленный) вывод объявлялся дефектом. Теперь проверяется
    # коллинеарность объявленной нормали с `A × B`; это на четыре строки
    # длиннее — нужны обе величины и защита от вырожденного базиса. Модуль
    # стоял РОВНО на общем потолке, поэтому запись появилась, а не выросла.
    # 2004 -> 1772. −232: ветка near-planar в проверку метрики не помещалась, а
    # потолок не поднимается. Проверки рациональной аффинной метрики уехали в
    # `validation_metric.py`, общий словарь отказов (код, запись, сборка) — в
    # `validation_issues.py`; оба соседа укладываются в строгий лимит нового
    # кода без записи в этой таблице. Число опущено до фактического: храповик
    # затягивается там, где освободилось место, иначе освобождённое место
    # молча превращается в разрешение расти обратно.
    # 1772 -> 1731. −41: сверка реконструкции карты с источником и пересчёт
    # сертификата искажения ширины (NEAR_PLANAR V2) вынесены из
    # `validate_analysis_snapshot` в `validation_metric.validate_metric_against_source`.
    # Число опущено до фактического: храповик затягивается там, где
    # освободилось место.
    # 1731 -> 1729. −2 при ДОБАВЛЕННОЙ проверке записей обработки угла плана: сама проверка живёт в
    # `validation_corner_treatment.py` (два вызова здесь), а место под них оплачено сведением
    # шестистрочной ссылки восстановлений канонического угла в одну строку. Число опущено до фактического.
    # 1729 -> 1726. -3 при слиянии ZERO-LENGTH-EDGE (+1 строка ссылки `validation_source_edges`) и JOIN-FLOW:
    # место оплачено сведением пятистрочной ссылки `validation_metric` в одну строку. Число опущено до фактического.
    # 1726 -> 1750. +24 за допуск растяжения развёртки ЗАПРОСА (STRETCH-BUDGET-POLICY): параметр `developable_stretch_budget`
    # проверки снапшота и его проводка в сверку метрики, проверка границ допуска в `validate_decal_request` и связь снапшота с
    # запросом в двух местах (`validate_snapshot_request_references`, `validate_cross_contract_references`). Строки оформлены
    # обычно, а не склеены под потолок. Число поднято осознанно, до фактического.
    # 1750 -> 1753. +3 за полосовую карту (ПОЛОСА-C1): проверка политики полосы против запроса в двух местах
    # (`validate_snapshot_request_references`, `validate_cross_contract_references`), проверка законности `chart_reach_cap` в
    # `validate_decal_request`, сверка покрытия вершин метрикой (полоса покрывает носитель, а не весь патч) и ссылка на помощников
    # `validation_band` в импортах. Сами проверки живут в `validation_band.py` и `validation_metric.metric_covers_patch`.
    # Число поднято осознанно, до фактического.
    # 1753 -> 1750. −3 при ДОБАВЛЕННЫХ проверках плана станций цепей и граней соседа шва: сами проверки живут в
    # `validation_chain_station.py` (два вызова и одна строка импорта здесь), а место оплачено сведением семистрочного импорта
    # `validation_issues` в одну строку. Число опущено до фактического: храповик затягивается там, где освободилось место.
    # 1750 -> 1265. -485: EXPORT_SLICE_S0, ПЕРЕНОС без изменения поведения: `validate_analysis_snapshot` с интервальными предикатами и разбором пар маршрутов стыка ушла в
    # `validation_snapshot.py` (шов `snapshot_check`), три помощника списка - в `validation_issues.py`. Число опущено до фактического.
    "kernel/src/cftuv_envelope/validation.py": 1265,
    # 1987 -> 2010. +23 за выбор бэкенда ядра (KERNEL-BACKEND): бэкенд едет в прогон, задачу пула и ключи кэшей результата
    # (`_result_key`, `_slot`, `_binding`, ключ записи сборки, ключ содержимого), запись бэкенда лежит в результате домена, а
    # строка журнала и сама настройка живут в `envelope_kernel_backend.py` (здесь — декоратор `produce_domain`, пять мест проводки
    # и два поля прогона). Файл стоял на 13 строках от общего потолка; вынести кусок, не трогая десяток имён, которые
    # импортируют тесты и инструменты, нечем. Число поднято осознанно, до фактического.
    # 2010 -> 1910: статус, консоль, квитанция и JSON-свидетельство вынесены в `envelope_production_report.py` (место под подготовку под блоком бэкенда).
    # 1910 -> 1918. +8 при слиянии выпуска batch2: UI-MASTER-BACKEND (+10: порядки стадий прогона, `settle_stage_orders` в `_RunInputsV1.__post_init__`)
    # и COVER008-B2 (+11: закон масштаба решётки прогона, свойство `grid_scale_law`) каждый стоял под потолком 1910 над общей основой в 1897 строк,
    # вместе дали 1918. Число поднято осознанно, до фактического.
    # 1918 -> 1952. +34 за родительский путь холодного нажатия (HOST-PARENT-PATH): подготовка воркера остаётся ручкой-пиклом (`LazyPreparationV1`, +7 в
    # `_adopt_cold`), досчёт домена в родителе разворачивает её в `_produced_by_parent` (+22, из `_complete_ready` ушло 12), решения по подготовке
    # идут по фактам карт-полос (+4), входы холодных доменов пишутся в записи сборки (`_record_cold_inputs`, два поля и вызов: +17), счётчики копятся
    # по прогону (+2). Сами таблицы и счётчики разворота живут в `envelope_lazy_preparation.py`, запись сборки - в `envelope_scan_memo.py`.
    # Число поднято осознанно, до фактического.
    # 1952 -> 1954. +2 за ту же проверку снапшота внутри воркера (WORKER_REUSES_ITS_SNAPSHOT_CHECK_V1): параметр `checker` у
    # `prepare_for_production_recorded` и его передача из `_solve_cold_production_task`. Решение «та же ли это проверка» принимает
    # `WorkerSnapshotCheck.clean_issues_for` (`envelope_snapshot_check.py`), здесь только проводка; остальное втиснуто в существующие строки.
    # 1954 -> 1957. +3 за выборку круга кодека над снапшотом (SNAPSHOT_BYTE_CHECK_SAMPLED_V1): импорт плана, поле плана в `ColdProductionInputV1` (воркер кладёт его в
    # экспорт топологии задачи) и запись итогов решений в конце нажатия (`finish_press` в `_record_content_counters`); `run_production` получает план одной вставкой в цепочку
    # экспорта топологии (его длина не выросла). Сам план, выборка и счётчики живут в `envelope_snapshot_byte_check.py`. Число поднято осознанно, до фактического.
    # 1957 -> 1100. -857: PRODUCTION_EXPORT_SPLIT_V1, ПЕРЕНОС без изменения поведения (чистый перенос: 112 верхних определений AST-идентичны старому файлу). Потолок 1957 стоял на 43 строки
    # под общим пределом и был тормозом: каждое полезное изменение (быстрый путь шага ширины, кэши между тиками) упиралось не в смысл, а в число, а вынести кусок, не трогая десяток имён,
    # которые импортируют тесты и инструменты, было нечем. Теперь тип результата и имена (`envelope_production_result`), воркерная сторона (`envelope_production_task`) и сканирование
    # (`envelope_production_scan`) лежат в своих модулях, а все прежние имена по-прежнему доступны из `envelope_production_export` (переэкспорт). Потолки новых модулей - не общий
    # предел 2000, а размер модуля с запасом на рост (около 10 % сверх факта: 1003 / 410 / 363 / 460 строк на WIDTH_REFRESH_LEAN_V1).
    "cftuv/envelope_production_export.py": 1100,
    # 450 -> 459. +9 за VIEW_BYTES_V1: поле `view_bytes`, значение поля `view` без значения класса (`_no_view`: иначе чтение вида из байтов не доходит до `__getattr__`),
    # ветка разбора в `__getattr__` и снятие байтов там, где снимается вид (`__getstate__`, `materialized`, `with_changes`, `rebased_result`). Кодек, запись вида в
    # состояние (`put_view`) и разбор с памятью (`cached_view`) живут в `envelope_view_bytes`; модуль стоял на строку под потолком. Число поднято осознанно, до фактического.
    "cftuv/envelope_production_result.py": 462,  # +2: закон UV прогона в результате (`uv_policy_id`), от него зависит закон сварки стен; +1: имена полей `with_changes` раз на класс (WITH_CHANGES_NAMES_ONCE_V1)
    "cftuv/envelope_production_task.py": 400,
    # 500 -> 520. +19 за домен из записи сборки без блока бэкенда на домен (SCAN_REUSED_ENTRY_WITHOUT_BACKEND_BLOCK_V1): `_Scan._reused` (запись пустого блока раз на обход,
    # модуль ядра раз на обход) и одна проверка `peek_domain_snapshot` перед блоком. Сама проверка кэшей живёт в `envelope_debug_session`, память идентичности домена - в `envelope_scan_memo`.
    "cftuv/envelope_production_scan.py": 520,
}


# Файлы, в которых самая длинная функция превышает NEW_FUNCTION_LINE_LIMIT
# на момент заморозки.
FUNCTION_LINE_ALLOWANCE = {
    "cftuv/analysis_derived.py": 651,
    "kernel/src/cftuv_envelope/debug_scene.py": 595,
    "tools/validate_envelope_ec0.py": 594,
    "kernel/src/cftuv_envelope/reference/compile.py": 538,
    # 509 -> 504. -5: цикл угловых отношений ушёл в `envelope_angular_relations.py` (EXPORT_SLICE_S0); самой длинной стала сборка снапшота.
    "cftuv/envelope_request_export.py": 504,
    # ПЕРЕНОС той же функции без изменения (EXPORT_SLICE_S0): 400 строк, как были в большом файле; долг не вырос, а переехал и разбиению подлежит там же.
    "cftuv/envelope_angular_relations.py": 400,
    # 480 -> 487. +7 за развязку эталона закона сохранения от `RawCoverage`:
    # параметр `conservation` со значением по умолчанию, его строка разрешения
    # и четыре строки докстроки о том, что от эталона требуется. Логика
    # инварианта не тронута — `_loop_set_signature` была общей на обе подписи
    # ещё до среза, к `RawCoverage` был привязан только аргумент. Долг признан:
    # `apply_policy_b` подлежит разбиению на этапы конвейера (сбор вкладов,
    # крой, доказательство), и семь строк этого не отменяют.
    "kernel/src/cftuv_envelope/interactions/policy_b.py": 487,
    # 426 -> 395: блок сверки метрики с источником ушёл в `validation_metric`.
    # 395 -> 401. +6 в `validate_analysis_snapshot`: параметр допуска запроса в сигнатуре (+4) и в сверке метрики с
    # источником (+2), без склейки строк.
    # 401 -> 339. -62: `validate_analysis_snapshot` ушла в `validation_snapshot.py` (EXPORT_SLICE_S0); самой длинной стала проверка прямой цепочки.
    "kernel/src/cftuv_envelope/validation.py": 339,
    # ПЕРЕНОС той же функции без изменения (EXPORT_SLICE_S0): 400 строк, как были; долг переехал вместе с функцией, а не вырос.
    "kernel/src/cftuv_envelope/validation_snapshot.py": 400,
    # +5: снятие дельты счётчика локализации точки и два поля в union. Плата за
    # то, чтобы следующий полевой прогон отвечал на вопрос, а не ставил его
    # заново; `exact_union` всё равно подлежит разбиению на этапы конвейера.
    "kernel/src/cftuv_envelope/reference/arrangement.py": 413,
    "kernel/src/cftuv_envelope/interactions/mutual_arrival.py": 385,
    "cftuv/frontier_rescue.py": 353,
    "kernel/src/cftuv_envelope/interactions/arrival.py": 344,
    "cftuv/analysis_validation.py": 336,
    # −28: словарь счётчиков arrangement вынесен в `_union_counters`.
    "kernel/src/cftuv_envelope/reference/raw_coverage.py": 291,
    "cftuv/solve_transfer.py": 317,
    "cftuv/solve_reporting.py": 293,
    "cftuv/solve_report_anomalies.py": 250,
    # 228 -> 208: панель Envelope Debug вынесена из `draw` в
    # `_draw_envelope_debug_box`, поэтому самой длинной стала `execute`.
    "cftuv/operators.py": 208,
    "cftuv/structural_tokens.py": 201,
    "cftuv/frontier_eval.py": 201,
    "cftuv/solve_frontier.py": 197,
    "kernel/src/cftuv_envelope/reference/boundary.py": 193,
    "kernel/src/cftuv_envelope/planar_metric.py": 190,
    # +1: печать диагностик ядра, а не только отказов.
    # 180 -> 174: сборка sidecar и запись свойств GP-объекта вынесены из
    # `render_staged_envelope_debug` отдельными функциями, и свойства объекта
    # теперь берутся из того же payload, что и sidecar, а не из второго
    # источника тех же полей.
    # 174 -> 154: отрисовка точных сцен доменов и сборка их идентичностей ушли
    # в `_accumulate_exact_scenes`. Функция стояла РОВНО на потолке, и слой
    # отказа домена было некуда вызвать.
    # 154 -> 145: строка `writer.commit()` массовой записи GP не помещалась в
    # `render_staged_envelope_debug`, стоявшую РОВНО на потолке. Счётчики GP и
    # запись sidecar/профиля ушли в `_record_gp_render` и `_write_debug_texts`;
    # самой длинной стала `_render_exact_scene`, потолок затянут до неё.
    "cftuv/envelope_debug_renderer.py": 145,
    "kernel/src/cftuv_envelope/interactions/validation.py": 167,
    "cftuv/analysis_boundary_loops.py": 163,
    "tools/benchmark_envelope_metric_models.py": 161,
    "cftuv/frontier_score.py": 161,
    "tools/export_envelope_metric_patch.py": 156,
    "tools/export_building_002_point_contact_fixture.py": 154,
    "cftuv/analysis_surface.py": 146,
    "kernel/src/cftuv_envelope/reference/angular.py": 145,
    "cftuv/frontier_finalize.py": 142,
    # 136 -> 116: пролог scope (топология и адресация доменов) вынесен в
    # `_scope_inputs`, чтобы стадия QUEUE встала рядом с RAW, а не вместо
    # чьей-нибудь строки.
    "tools/run_envelope_mr1_building_gate.py": 116,
    # 135 -> 133: запись треугольника заливки в `create_visualization`
    # (`_new_gp_stroke`, материал, стиль, цикл по точкам) стала одной строкой
    # `batch.add`.
    "cftuv/debug.py": 133,
    "kernel/src/cftuv_envelope/reference/strip.py": 134,
    "cftuv/solve_report_metrics.py": 133,
    "kernel/src/cftuv_envelope/reference/validation.py": 129,
    "cftuv/solve_planning.py": 128,
    "kernel/src/cftuv_envelope/interactions/resolved_coverage.py": 122,
    "cftuv/band_spine.py": 122,
}


def _budgeted_files() -> tuple[Path, ...]:
    return (
        _python_files(HOST_PACKAGE)
        + _python_files(KERNEL_SOURCE)
        + _python_files(TOOLS)
    )


@pytest.mark.parametrize(
    "path", _budgeted_files(), ids=lambda path: _relative(path)
)
def test_module_stays_within_line_budget(path: Path):
    """Ни один модуль не растёт сверх своего замороженного размера.

    `decal_voronoi.py` дорос до 16 889 строк не по чьему-то решению, а потому
    что росту ничто не сопротивлялось.
    """

    name = _relative(path)
    budget = MODULE_LINE_ALLOWANCE.get(name, NEW_MODULE_LINE_LIMIT)
    actual = _line_count(path)
    assert actual <= budget, (
        f"{name}: {actual} строк при бюджете {budget}. "
        "Разделите модуль. Поднятие числа в MODULE_LINE_ALLOWANCE — "
        "осознанное наращивание долга, а не способ починить тест."
    )


@pytest.mark.parametrize(
    "path", _budgeted_files(), ids=lambda path: _relative(path)
)
def test_functions_stay_within_line_budget(path: Path):
    """Ни одна функция не растёт сверх замороженного предела для своего файла.

    Функцию на 1815 строк с 322 ветвлениями (`_m1_surface_arrangement`)
    невозможно сверить с контрактом — а весь проект держится на контрактах.
    """

    name = _relative(path)
    budget = FUNCTION_LINE_ALLOWANCE.get(name, NEW_FUNCTION_LINE_LIMIT)
    actual, function_name = _max_function_lines(path)
    assert actual <= budget, (
        f"{name}: функция `{function_name}` занимает {actual} строк "
        f"при бюджете {budget}. Разбейте её на этапы конвейера."
    )


# --------------------------------------------------------------------------
# 4. Бюджет обязательного чтения
# --------------------------------------------------------------------------


MANDATORY_READING_LINE_LIMIT = 150


def test_mandatory_reading_stays_small():
    """`AGENTS.md` — единственный обязательный к чтению документ, и он короткий.

    До введения бюджета обязательное чтение занимало 2705 строк в шести файлах.
    Агент сжигал на него половину контекста и всё равно не знал, что
    `band_operator.py` не должен существовать, — потому что правило было прозой.

    Всё, что длиннее этого предела, должно быть тестом, именованным исходом
    или типом, а не текстом.
    """

    actual = _line_count(REPO_ROOT / "AGENTS.md")
    assert actual <= MANDATORY_READING_LINE_LIMIT, (
        f"AGENTS.md: {actual} строк при бюджете {MANDATORY_READING_LINE_LIMIT}. "
        "Правило вида «нельзя X» переносится в этот файл как проверка; "
        "объяснение того, как работает код, удаляется — код скажет лучше."
    )


@pytest.mark.parametrize("name, limit", [
    ("scaffold/docs/STATE.md", 60),  # снимок, а не дневник: строку заменяют, а не дописывают
    ("scaffold/docs/GATES.md", 50),  # одна строка на гейт, закрытые удаляются
    ("scaffold/docs/ROLES.md", 95),
    ("scaffold/AGENTS.md", 150),
    ("scaffold/SKILL.md", 110),
])
def test_scaffold_reading_stays_small(name, limit):
    """Снимок состояния был дневником на 1459 строк и говорил неправду о сегодняшнем дне."""
    actual = _line_count(REPO_ROOT / name)
    assert actual <= limit, f"{name}: {actual} строк при пределе {limit}."


SCAFFOLD_ROUTE_WHOLE_FILE_LIMIT = 250


def test_scaffold_routes_open_long_files_by_section():
    """Маршрут в длинный файл без раздела заставлял читать 549 строк ради одной темы.

    Файл длиннее предела в таблице маршрутов `scaffold/AGENTS.md` помечен
    *by section*: его открывают по заголовку, как `G0.md`.
    """
    text = (REPO_ROOT / "scaffold" / "AGENTS.md").read_text(encoding="utf-8")
    routes = text.split("## Routes", 1)[1]
    unmarked = []
    for row in routes.splitlines():
        if not row.startswith("|"):
            continue
        for path, mark in re.findall(r"`([\w./-]+\.md)`( \*by section\*)?", row):
            target = REPO_ROOT / "scaffold" / path
            if target.is_file() and not mark and _line_count(target) > SCAFFOLD_ROUTE_WHOLE_FILE_LIMIT:
                unmarked.append(f"{path}: {_line_count(target)} строк")
    assert not unmarked, "Пометьте *by section* в маршрутах scaffold/AGENTS.md: " + ", ".join(unmarked)


GATES_DIRECTORY = REPO_ROOT / "scaffold" / "docs" / "gates"
OPEN_GATE_LIMIT = 5
GATE_SPEC_LINE_LIMIT = 120
SNAPSHOT_LINE_CHARACTERS = 300


def _gate_specs():
    return sorted(path for path in GATES_DIRECTORY.glob("*.md") if path.name != "TEMPLATE.md")


def test_gate_specs_are_few_short_and_listed():
    """Спека гейта живёт, пока гейт открыт: закрыли — удалили. Список `GATES.md` и папка говорят одно."""
    specs = _gate_specs()
    index = _source_text(REPO_ROOT / "scaffold" / "docs" / "GATES.md")
    assert len(specs) <= OPEN_GATE_LIMIT, [path.name for path in specs]
    for path in specs:
        assert _line_count(path) <= GATE_SPEC_LINE_LIMIT, path.name
    lines = index.split("\n## Гейты\n", 1)[1].splitlines()
    gates = [line for line in lines if re.match(r"\s*([-*+]|\d+\.)\s", line)]
    assert all(re.fullmatch(r"- (ACTIVE|NEXT) · [^·]+ · ветка [^·]+ · (gates/[\w.-]+\.md|—) · [^·]+", line) for line in gates), gates
    listed = set(re.findall(r"gates/([\w.-]+\.md)", "\n".join(gates)))
    assert listed == {path.name for path in specs}, "GATES.md и docs/gates/ расходятся"
    assert sum(line.startswith("- ACTIVE") for line in gates) <= 1, "активный гейт один"


def test_snapshot_lines_are_short():
    """Предел в строках не ловит дневник в одну строку на десять тысяч знаков."""
    for path in (REPO_ROOT / "scaffold/docs/STATE.md", REPO_ROOT / "scaffold/docs/GATES.md", *_gate_specs()):
        long = [number for number, line in enumerate(_source_text(path).splitlines(), 1)
                if len(line) > SNAPSHOT_LINE_CHARACTERS]
        assert not long, f"{path.name}: строки {long} длиннее {SNAPSHOT_LINE_CHARACTERS} знаков"


G0_CHANGELOG_LINE_LIMIT = 120


def test_g0_changelog_keeps_the_latest_versions():
    """Changelog G0 занимал 734 строки из 2338: история версий лежит в git."""
    text = _source_text(REPO_ROOT / "scaffold" / "G0.md")
    changelog = text.split("\n# Changelog\n", 1)[1].split("\n# 0. Executive Summary", 1)[0]
    assert len(changelog.splitlines()) <= G0_CHANGELOG_LINE_LIMIT


DECISIONS_BYTE_LIMIT = 48 * 1024
DECISION_CHARACTERS = 600


def _lf_bytes(path: Path) -> int:
    """Размер с LF: на Windows файл может лежать с CRLF."""
    return len(_source_text(path).replace("\r\n", "\n").encode("utf-8"))


def test_decisions_log_stays_concise_and_bounded():
    """Журнал дорос до 2,5 МБ. В файле только действующие решения, прежние записи — в git."""
    path = REPO_ROOT / "DECISIONS.md"
    size = _lf_bytes(path)
    assert size <= DECISIONS_BYTE_LIMIT, f"DECISIONS.md: {size} байт при пределе {DECISIONS_BYTE_LIMIT}. Удалите отменённое."
    long = [number for number, line in enumerate(_source_text(path).splitlines(), 1) if len(line) > DECISION_CHARACTERS]
    assert not long, f"DECISIONS.md: строки {long} длиннее {DECISION_CHARACTERS} знаков"


def test_links_into_decisions_have_their_anchor():
    """Ссылка на убранную запись молча ведёт в начало файла."""
    anchors = set(re.findall(r'<a id="([^"]+)"></a>', _source_text(REPO_ROOT / "DECISIONS.md")))
    assert "scaffold-editable-structure" in anchors, "пропал якорь цели SCAFFOLD"
    linked = {name: set(re.findall(r"DECISIONS\.md#([\w-]+)", _source_text(REPO_ROOT / name))) for name in _markdown_in_worktree()}
    assert linked["AGENTS.md"], "AGENTS.md больше не ведёт к решениям о SCAFFOLD"
    missing = {name: sorted(links - anchors) for name, links in linked.items() if links - anchors}
    assert not missing, f"нет якорей в DECISIONS.md: {missing}"


# --------------------------------------------------------------------------
# 5. Гигиена репозитория
# --------------------------------------------------------------------------


LARGE_FILE_BYTES = 512 * 1024

# Крупные файлы, попавшие в git до введения правила. История их уже содержит,
# переписывание истории — отдельное осознанное действие. Новые крупные файлы
# должны идти через LFS (см. .gitattributes).
KNOWN_LARGE_FILE_COUNT = 5
SCAFFOLD_REFERENCE_CAPTURES = {
    "scaffold/dev/tools/cftuv_parity/reference/Main_wall.capture.json",
    "scaffold/dev/tools/cftuv_parity/reference/building_walls.capture.json",
}


#: Каталог сборки нативного ускорителя (`cargo`): гигабайт объектных файлов, в `.gitignore`, частью репозитория не
#: является — ровно как рабочие каталоги субагентов `.claude`. Исключён по ПУТИ, а не по имени `target`: каталог с таким
#: именем в другом месте дерева остаётся под правилом.
NATIVE_BUILD_OUTPUT = ("native", "target")


def _is_native_build_output(path: Path) -> bool:
    return path.relative_to(REPO_ROOT).parts[: len(NATIVE_BUILD_OUTPUT)] == NATIVE_BUILD_OUTPUT


def _large_files_in_worktree() -> tuple[str, ...]:
    """Крупные файлы в рабочем дереве, кроме заведомо исключённых каталогов."""

    # `.claude` — рабочие каталоги субагентов: git-worktree с полной копией
    # репозитория на время запуска. Без этого исключения тест считал крупные
    # файлы по разу на каждого работающего агента и падал не от роста дерева,
    # а от того, что кто-то в этот момент работал. Каталог в `.gitignore`,
    # то есть частью репозитория не является — считать его нечего.
    skipped_roots = {".git", "__pycache__", ".claude"}
    large: list[str] = []
    for path in REPO_ROOT.rglob("*"):
        if not path.is_file():
            continue
        if skipped_roots & set(path.relative_to(REPO_ROOT).parts):
            continue
        if _is_native_build_output(path):
            continue
        if path.stat().st_size > LARGE_FILE_BYTES:
            large.append(_relative(path))
    return tuple(sorted(large))


def test_large_binary_count_does_not_grow():
    """Число крупных файлов в дереве не растёт.

    69 PNG-скриншотов и 2 .blend-файла (~76 МБ) удалены из рабочего дерева:
    владелец подтвердил, что они устарели и недостаточного качества. В истории
    git они остаются — правило не откатывает прошлое, оно останавливает рост.
    Осталось 6 крупных файлов: JSON-корпуса и результаты замеров, они текстовые
    и служат спецификацией поведения.
    """

    files = _large_files_in_worktree()
    imported = {name for name in files if name.startswith("scaffold/")}
    assert imported <= SCAFFOLD_REFERENCE_CAPTURES, imported - SCAFFOLD_REFERENCE_CAPTURES
    large = tuple(name for name in files if name not in imported)
    assert len(large) <= KNOWN_LARGE_FILE_COUNT, (
        f"Крупных файлов стало {len(large)} при разрешённых "
        f"{KNOWN_LARGE_FILE_COUNT}. Новые: см. список выше. "
        "Бинарные свидетельства складывайте под LFS или во внешнее хранилище "
        "со ссылкой из handoff-записи.\n"
        + "\n".join(f"  {name}" for name in large[:80])
    )


# Вне `scaffold/` столько документов, сколько есть. Удалили документ — опустите число.
KNOWN_MARKDOWN_COUNT = 36
SCAFFOLD_MARKDOWN_COUNT = 35  # 30 постоянных и пять мест под спеки открытых гейтов (OPEN_GATE_LIMIT)


def _markdown_in_worktree() -> tuple[str, ...]:
    # Тот же список исключений, что у крупных файлов, и по той же причине:
    # `.claude` — рабочие каталоги субагентов, полные копии репозитория на
    # время запуска. Плюс `.pytest_cache`, где лежит собственный README pytest:
    # он не наш документ и в бюджет попадать не должен.
    skipped_roots = {".git", "__pycache__", ".claude", ".pytest_cache"}
    found: list[str] = []
    for path in REPO_ROOT.rglob("*.md"):
        if not path.is_file():
            continue
        if skipped_roots & set(path.relative_to(REPO_ROOT).parts):
            continue
        if _is_native_build_output(path):
            continue
        found.append(_relative(path))
    return tuple(sorted(found))


def test_markdown_document_count_does_not_grow():
    """Число документов в дереве не растёт. Это храповик, а не запрет.

    История, ради которой правило существует. Обязательное чтение однажды
    разрослось до 2705 строк в шести файлах; его срезали до `AGENTS.md` в 150
    строк и закрыли бюджетом (`test_mandatory_reading_stays_short`). Но сорняк
    вырос сбоку: к 2026-07-27 в дереве лежало 148 документов на ~34 000 строк, и
    среди них — `docs/agent_execution/envelope_v1/` из 47 файлов: мастер-план,
    протокол агента, 33 карточки, `HANDOFF_TEMPLATE.md` и
    `SESSION_BOOTSTRAP_TEMPLATE.md`. Всю эту систему отменила Фаза 3 роадмапа
    словами «Один чеклист вместо карт и handoff-документов» — но отменённое
    лежало рядом с отменяющим и ничем не было помечено, а шаблоны handoff прямо
    приглашали проблему вернуться.

    Бюджет на обязательное чтение этого не поймал: он меряет ОДИН файл, а
    разрастание пошло по другим. Здесь меряется дерево целиком.

    Почему храповик, а не потолок «сколько не жалко». Новый документ завести
    можно — но только удалив другой или изменив это число, то есть в диффе,
    который владелец увидит. Молча документы больше не заводятся. Правило не
    откатывает прошлое: 100 оставшихся документов оно не трогает, оно
    останавливает рост.
    """

    files = _markdown_in_worktree()
    scaffold = [name for name in files if name.startswith("scaffold/")]
    assert len(scaffold) <= SCAFFOLD_MARKDOWN_COUNT, scaffold
    documents = [name for name in files if not name.startswith("scaffold/")]
    assert len(documents) <= KNOWN_MARKDOWN_COUNT, (
        f"Документов стало {len(documents)} при разрешённых "
        f"{KNOWN_MARKDOWN_COUNT}.\n"
        "Прежде чем поднимать число: `AGENTS.md` требует вместо документа "
        "писать тест, а вместо запрета — падающую проверку. Прозой пишется "
        "только строка в `DECISIONS.md`.\n"
        + "\n".join(f"  {name}" for name in documents)
    )


# Объём с LF на 2026-12-20 плюс 2 % и 5 % (договор ядра растёт с гейтами). Удалили документ — опустите число.
KNOWN_MARKDOWN_BYTES = 439_200
SCAFFOLD_MARKDOWN_BYTES = 305_000


def test_markdown_total_bytes_do_not_grow():
    """Счётчик документов не видит, что растёт старый файл. У `DECISIONS.md` и спек открытых гейтов пределы свои."""
    own = {"DECISIONS.md", *(_relative(path) for path in _gate_specs())}
    sizes = {name: _lf_bytes(REPO_ROOT / name) for name in _markdown_in_worktree() if name not in own}
    scaffold = sum(size for name, size in sizes.items() if name.startswith("scaffold/"))
    assert scaffold <= SCAFFOLD_MARKDOWN_BYTES, f"scaffold/: {scaffold} байт при пределе {SCAFFOLD_MARKDOWN_BYTES}"
    rest = sum(sizes.values()) - scaffold
    assert rest <= KNOWN_MARKDOWN_BYTES, f"вне scaffold/: {rest} байт при пределе {KNOWN_MARKDOWN_BYTES}"


# Конструкции, которых нет в Windows PowerShell 5.1. Ключ в том, что каждая из
# них — ошибка РАЗБОРА, а не выполнения: скрипт падает целиком, не выполнив ни
# строки, поэтому никакая проверка внутри скрипта от них не спасает.
POWERSHELL_7_ONLY = (
    ("??", "оператор ?? (null-coalescing) появился в PowerShell 7"),
    ("?.", "оператор ?. (null-conditional) появился в PowerShell 7"),
    ("-Parallel", "ForEach-Object -Parallel появился в PowerShell 7"),
    ("-AsHashtable", "ConvertFrom-Json -AsHashtable появился в PowerShell 6"),
    ("Join-String", "командлет Join-String появился в PowerShell 6"),
    ("$PSStyle", "$PSStyle появился в PowerShell 7.2"),
)


def test_windows_scripts_stay_within_powershell_5_1():
    """Скрипты установки обязаны разбираться Windows PowerShell 5.1.

    Оплачено полем. `install_to_blender.ps1` содержал `??`, и у владельца
    установка не запускалась ВООБЩЕ: в 5.1 это ошибка разбора, а не выполнения,
    поэтому скрипт падал целиком, не выполнив ни строки и не напечатав ни одной
    своей диагностики. Владелец увидел `Unexpected token '??'` и всё.

    Почему правилом, а не аккуратностью. PowerShell 7 ставится отдельно, а в
    Windows штатно стоит 5.1 — значит писать надо под 5.1, и проверять это
    обязан не человек, а тест: в контейнере PowerShell'а нет, разобрать скрипт
    здесь нечем, и единственная защита от повторения — запрет на конструкции,
    которых в 5.1 не существует.

    Список намеренно узкий: только то, что ломает РАЗБОР. Расширять его до
    полноты не нужно — он должен ловить класс, который уже случился.
    """

    offenders: list[str] = []
    for path in sorted((REPO_ROOT / "tools").glob("*.ps1")):
        text = path.read_text(encoding="utf-8")
        for number, line in enumerate(text.splitlines(), start=1):
            code = line.split("#", 1)[0]
            for token, reason in POWERSHELL_7_ONLY:
                if token in code:
                    offenders.append(
                        f"{_relative(path)}:{number}: {reason}\n    {line.strip()}"
                    )
    assert not offenders, (
        "В скриптах установки есть синтаксис, которого нет в Windows "
        "PowerShell 5.1. Это ошибка РАЗБОРА: скрипт не выполнит ни строки.\n"
        + "\n".join(offenders)
    )


def test_binary_evidence_is_declared_binary():
    """`.gitattributes` помечает типы бинарных свидетельств как binary.

    Это не переносит их в LFS — миграция переписывает историю и остаётся
    осознанным действием владельца. Пометка лишь не даёт git считать PNG и
    .blend текстом и нормализовать в них переводы строк.
    """

    attributes = REPO_ROOT / ".gitattributes"
    assert attributes.exists(), (
        ".gitattributes отсутствует — git будет считать новые PNG/blend текстом."
    )
    declared = attributes.read_text(encoding="utf-8")
    for suffix in ("*.png", "*.jpg", "*.blend"):
        assert f"{suffix}" in declared, (
            f"{suffix} не объявлен в .gitattributes."
        )


# --------------------------------------------------------------------------
# Точная работа мимо бюджета: хостовая половина запрета
# --------------------------------------------------------------------------

# Правило — общее с ядром и живёт ОДНИМ модулем
# (`kernel/tests/exact_work_budget_ban.py`). Здесь оно только применяется к
# `cftuv/`: адаптер хоста тоже зовёт точную арифметику ядра, и ровно там
# нашлись два последних места из дыры BUDGET-COVERAGE-STRUCTURAL — усечение
# контуров для картинки (`coverage_at` без счёта, 281 вызов `sign` на трёх
# полевых доменах) и проверка простоты слитого контура (`contour_crossings`,
# 36 вызовов). Без этой проверки хост может открыть дыру заново, а ядро об
# этом не узнает: его сюита `cftuv/` не читает.
#
# Разбираются ТОЛЬКО модули хоста, действительно трогающие ядро. Причина
# измерена, а не гигиеническая: правило ловит вызов по ИМЕНИ, а в словаре
# хоста `normalized` — это `mathutils.Vector.normalized`, и на всём пакете имя
# совпадает шестьдесят раз при трёх настоящих кандидатах. Список исключений из
# шестидесяти строк шума не проверял бы ничего.
_HOST_EXACT_WORK_EXEMPTIONS: dict[tuple[str, str], tuple[int, str]] = {
    # `mathutils.Vector.normalized()` в отрисовке отладки — совпадение имени с
    # `EventTimeV1.normalized`, к точной арифметике отношения не имеет.
    ("cftuv/envelope_debug_renderer.py", "normalized"): (
        3,
        "RECEIVER_IS_NOT_A_SQRT_SUM",
    ),
}


@cache
def _exact_work_budget_ban():
    """Общее правило запрета, загруженное из `kernel/tests` по пути.

    Именно по пути, а не импортом пакета: хостовая сюита не имеет права
    зависеть от того, лежит ли `kernel/tests` на `sys.path`, а копия правила
    рядом разошлась бы с оригиналом.
    """

    import importlib.util

    path = REPO_ROOT / "kernel" / "tests" / "exact_work_budget_ban.py"
    spec = importlib.util.spec_from_file_location(
        "_exact_work_budget_ban", path
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_host_adapter_never_calls_exact_arithmetic_without_a_budget():
    """Хост, зовущий ядро, обязан называть бюджет — иначе счёт без исхода.

    Нарушение здесь СТРОИТСЯ ровно так же, как в ядре: проверка правила на
    заведомо нарушающем фрагменте живёт в
    `kernel/tests/test_exact_work_budget_coverage.py`, и это тот же самый код.
    """

    ban = _exact_work_budget_ban()
    grouped: dict[tuple[str, str], list[int]] = {}
    for path in _python_files(HOST_PACKAGE):
        source = _source_text(path)
        if "cftuv_envelope" not in source:
            continue
        module = _relative(path)
        for _, name, lineno in ban.unbudgeted_sites_in_source(source, module):
            grouped.setdefault((module, name), []).append(lineno)

    offenders = sorted(
        f"{module}:{sorted(lines)} -> {name}"
        for (module, name), lines in grouped.items()
        if len(lines) > _HOST_EXACT_WORK_EXEMPTIONS.get((module, name), (0,))[0]
    )
    assert not offenders, (
        "адаптер хоста зовёт точную арифметику ядра без названного бюджета:\n"
        + "\n".join(offenders)
        + "\n\nНазовите бюджет в вызове (у экспорта он свой, stage=EXPORT) "
        "либо заведите место в _HOST_EXACT_WORK_EXEMPTIONS с причиной из "
        "kernel/tests/exact_work_budget_ban.EXEMPTION_REASONS."
    )


def test_host_exact_work_exemptions_name_a_registered_reason():
    """Исключение хоста ссылается на общий словарь причин, а не на свои слова."""

    reasons = _exact_work_budget_ban().EXEMPTION_REASONS
    for key, (_, reason) in _HOST_EXACT_WORK_EXEMPTIONS.items():
        assert reason in reasons, (key, reason)


# --------------------------------------------------------------------------
# 10. Хранилище по содержимому процессно-локально
# --------------------------------------------------------------------------

_STORE_NAMES = frozenset({"content_store", "_content_store", "ContentStoreV1"})
_SERIALISING_CALLS = frozenset(
    {
        ("pickle", "dump"),
        ("pickle", "dumps"),
        ("json", "dump"),
        ("json", "dumps"),
        ("marshal", "dump"),
        ("marshal", "dumps"),
        ("shelve", "open"),
    }
)
#: Модули, которых у хранилища быть не должно: у него нет ни диска, ни базы.
_STORE_FORBIDDEN_IMPORTS = frozenset(
    {"os", "pathlib", "shelve", "marshal", "sqlite3", "dbm", "tempfile", "shutil", "json"}
)


def _mentions_store(node: ast.AST) -> bool:
    for child in ast.walk(node):
        if isinstance(child, ast.Name) and child.id in _STORE_NAMES:
            return True
        if isinstance(child, ast.Attribute) and child.attr in _STORE_NAMES:
            return True
    return False


def test_the_content_store_is_never_serialised_to_disk():
    """`ContentStoreV1` держит живые объекты подготовок и результатов ЭТОГО процесса и на диск не пишется.

    Запись, пережившая смену кода, была бы устаревшим результатом (ключ несёт отпечаток кода, но замок —
    отсутствие диска). Рантайм-замок: `ContentStoreV1.__reduce_ex__` отказывает в сериализации
    (тест в `tests/test_envelope_content_store.py`); здесь — статический: хост не отдаёт
    хранилище в pickle/json/marshal/shelve, а модуль хранилища не импортирует ни файловых, ни БД-модулей и
    не зовёт `open`/`pickle.dump`/`pickle.load` (его `pickle` работает только с `BytesIO`).
    """

    offenders = []
    for path in _python_files(HOST_PACKAGE):
        source = _source_text(path)
        if "content_store" not in source and "ContentStoreV1" not in source:
            continue
        for node in ast.walk(_parse(path)):
            if not (
                isinstance(node, ast.Call)
                and isinstance(node.func, ast.Attribute)
                and isinstance(node.func.value, ast.Name)
                and (node.func.value.id, node.func.attr) in _SERIALISING_CALLS
            ):
                continue
            arguments = [*node.args, *(item.value for item in node.keywords)]
            if any(_mentions_store(argument) for argument in arguments):
                offenders.append(f"{_relative(path)}:{node.lineno} {node.func.value.id}.{node.func.attr}")
    assert not offenders, "хранилище по содержимому отдано сериализатору:\n" + "\n".join(offenders)

    store_module = HOST_PACKAGE / "envelope_content_store.py"
    imported = _imported_roots(store_module)
    assert not imported & _STORE_FORBIDDEN_IMPORTS, sorted(imported & _STORE_FORBIDDEN_IMPORTS)
    for node in ast.walk(_parse(store_module)):
        if isinstance(node, ast.Call):
            function = node.func
            name = function.id if isinstance(function, ast.Name) else getattr(function, "attr", "")
            assert name not in {"open", "write_bytes", "write_text"}, (name, node.lineno)
            if isinstance(function, ast.Attribute) and isinstance(function.value, ast.Name):
                assert (function.value.id, function.attr) not in {("pickle", "dump"), ("pickle", "load")}, node.lineno


# --------------------------------------------------------------------------
# Порядок множеств батча в хосте
# --------------------------------------------------------------------------
#
# `GeometryBatchV1.vertices / station_facts / semantic_regions / boundary_chains / interface_chains / diagnostics` — `frozenset`,
# и порядок их обхода ходит с `PYTHONHASHSEED`. Хост, который идёт по ним «как лежат», выдаёт квитанцию, зависящую от зерна
# процесса: на `walls.003` предупреждение `ADAPTER_SEAM_T_JUNCTIONS` появлялось у трёх зёрен из шести при побитово равном
# меше (первая цепь вершины зависела от порядка цепей). Обход идёт через `sorted(...)`: порядок по ключу, а не по хешу.
# Ловится прямой обход (`for`, включение) поля батча; множество, сначала сложенное в переменную, правило не видит —
# его ловит подпроцессный тест на разных зёрнах (`test_envelope_production_weld.py`).

_BATCH_FROZENSET_FIELDS = frozenset(
    {
        "vertices",
        "station_facts",
        "semantic_regions",
        "boundary_chains",
        "interface_chains",
        "diagnostics",
        "contract_versions",
    }
)


def _batch_set_field(node: ast.AST) -> str | None:
    """Имя поля-множества батча, если выражение его называет: `<...>batch.<поле>` либо `getattr(<...>, "<поле>", ...)`."""

    if isinstance(node, ast.Attribute) and node.attr in _BATCH_FROZENSET_FIELDS:
        owner = node.value
        owner_name = owner.id if isinstance(owner, ast.Name) else getattr(owner, "attr", "")
        return node.attr if owner_name == "batch" else None
    if (
        isinstance(node, ast.Call)
        and isinstance(node.func, ast.Name)
        and node.func.id == "getattr"
        and len(node.args) >= 2
        and isinstance(node.args[1], ast.Constant)
        and node.args[1].value in _BATCH_FROZENSET_FIELDS
    ):
        return node.args[1].value
    return None


def _unsorted_batch_set_walks(tree: ast.AST) -> list[tuple[int, str]]:
    """`(строка, поле)` обходов поля-множества батча мимо `sorted(...)`: в `for` и в источниках включений."""

    found: list[tuple[int, str]] = []

    def visit(node: ast.AST) -> None:
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "sorted":
            return
        field = _batch_set_field(node)
        if field is not None:
            found.append((node.lineno, field))
            return
        for child in ast.iter_child_nodes(node):
            visit(child)

    for node in ast.walk(tree):
        if isinstance(node, (ast.For, ast.AsyncFor, ast.comprehension)):
            visit(node.iter)
    return sorted(found)


def test_the_batch_set_walk_rule_flags_an_unsorted_walk_and_passes_a_sorted_one():
    unsorted = (
        "for chain in batch.boundary_chains:\n"
        "    pass\n"
        "names = [k for k in getattr(batch, 'interface_chains', ()) or ()]\n"
        "pairs = {v for v in result.batch.vertices}\n"
    )
    ordered = (
        "for chain in sorted(batch.boundary_chains, key=len):\n"
        "    pass\n"
        "count = len(batch.vertices)\n"
    )

    assert _unsorted_batch_set_walks(ast.parse(unsorted)) == [
        (1, "boundary_chains"),
        (3, "interface_chains"),
        (4, "vertices"),
    ]
    assert _unsorted_batch_set_walks(ast.parse(ordered)) == []


def test_the_host_never_walks_a_batch_frozenset_in_hash_order():
    offenders = [
        f"{_relative(path)}:{line} .{field}"
        for path in _python_files(HOST_PACKAGE)
        for line, field in _unsorted_batch_set_walks(_parse(path))
    ]
    assert not offenders, (
        "хост идёт по `frozenset` батча в хеш-порядке (ответ зависит от PYTHONHASHSEED):\n"
        + "\n".join(offenders)
        + "\n\nОбходите через sorted(..., key=<имя или ключ вершин>)."
    )


# --------------------------------------------------------------------------
# Нативный ускоритель: одна точка входа
# --------------------------------------------------------------------------
#
# Расширение `cftuv_native._core` (Rust, `native/`) импортирует ТОЛЬКО шим `cftuv_native/__init__.py`: он переводит
# объекты ядра в буферы целой операции и воспроизводит её побочные эффекты (бюджет, память канонизации). Второй
# импортёр расширения обошёл бы этот перевод — и вместе с ним сверку с Python-эталоном.

NATIVE_EXTENSION = "cftuv_native._core"
NATIVE_SHIM = "native/cftuv-python/python/cftuv_native/__init__.py"


def _native_extension_imports(tree: ast.AST, inside_package: bool) -> list[int]:
    """Строки, где модуль добирается до расширения: импортом в любой форме либо строкой с его именем."""

    found = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            if any(alias.name == NATIVE_EXTENSION or alias.name.startswith(NATIVE_EXTENSION + ".") for alias in node.names):
                found.append(node.lineno)
        elif isinstance(node, ast.ImportFrom):
            module = node.module or ""
            names = {alias.name for alias in node.names}
            if node.level == 0 and (
                module == NATIVE_EXTENSION
                or module.startswith(NATIVE_EXTENSION + ".")
                or (module == "cftuv_native" and "_core" in names)
            ):
                found.append(node.lineno)
            elif node.level > 0 and inside_package and (module.split(".")[0] == "_core" or (not module and "_core" in names)):
                found.append(node.lineno)
        elif isinstance(node, ast.Constant) and isinstance(node.value, str) and NATIVE_EXTENSION in node.value:
            found.append(node.lineno)
    return sorted(found)


def _repository_python_files() -> tuple[Path, ...]:
    skipped_roots = {".git", "__pycache__", ".claude"}
    return tuple(
        path
        for path in sorted(REPO_ROOT.rglob("*.py"))
        if not (skipped_roots & set(path.relative_to(REPO_ROOT).parts)) and not _is_native_build_output(path)
    )


def test_the_native_extension_rule_flags_every_import_form():
    planted = (
        "import cftuv_native._core\n"
        "from cftuv_native import _core\n"
        "from cftuv_native._core import Session\n"
        "import importlib\n"
        "module = importlib.import_module('cftuv_native._core')\n"
        "import cftuv_native\n"
    )
    assert _native_extension_imports(ast.parse(planted), inside_package=False) == [1, 2, 3, 5]
    relative = "from . import _core\nfrom ._core import Session\nfrom . import codec\n"
    assert _native_extension_imports(ast.parse(relative), inside_package=True) == [1, 2]


def test_only_the_shim_imports_the_native_extension():
    offenders = []
    for path in _repository_python_files():
        name = _relative(path)
        # Шим — единственный импортёр; этот файл называет расширение строкой, потому что держит само правило.
        if name in (NATIVE_SHIM, _relative(Path(__file__).resolve())):
            continue
        inside = name.startswith("native/cftuv-python/python/cftuv_native/")
        lines = _native_extension_imports(_parse(path), inside_package=inside)
        if lines:
            offenders.append(f"{name}:{lines}")
    assert not offenders, (
        f"расширение {NATIVE_EXTENSION} импортируется мимо шима {NATIVE_SHIM}:\n"
        + "\n".join(offenders)
        + "\n\nЗовите `cftuv_native` (шим): он переводит вход и воспроизводит бюджет и память канонизации."
    )


# --------------------------------------------------------------------------
# Нативный ускоритель: пин эталона
# --------------------------------------------------------------------------
#
# Нативная операция побитово равна ОДНОЙ версии ядра на Python. `native/cftuv-python/python/cftuv_native/pin.py` держит sha256 тех файлов эталона, которые
# порт зеркалит; шим отказывается названным `NativePortStale`, если дерево ушло от пина (`tests/test_native_pin.py` проверяет сам механизм). Здесь — то, что
# проверяется без расширения и в чистом клоне: у каждого файла списков ровно один дайджест. Исчезновение или переименование зеркалимого файла ядро
# НЕ краснит: Python-сессия двигает ядро свободно, а шим называет порт устаревшим (`NativePortStale`, файл назван); догон порта — отдельная работа.
# CONTRACT_PARITY_V1: у стадий, где продукт — Rust (`pin.RUST_PRODUCT_OPERATIONS`), рантайм дрейф эталона только называет (`reference_drift`), а краснит этот набор
# (`test_python_sources_of_rust_only_stages_stay_at_their_pin`, `test_functions_mirrored_by_rust_product_stages_stay_at_their_pin`).

NATIVE_PIN = "native/cftuv-python/python/cftuv_native/pin.py"


def _load_native_pin():
    import importlib.util

    spec = importlib.util.spec_from_file_location("_cftuv_native_pin_under_test", REPO_ROOT / NATIVE_PIN)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_native_pins_hold_one_digest_per_mirrored_file():
    pin = _load_native_pin()
    listed = {name for files in pin.OPERATION_FILES.values() for name in files}
    assert set(pin.OPERATION_FILES) == {"coverage", "clip", "skeleton", "snap_embedding", "effective_alpha", "materialize_w1", "snapshot_check", "frame", "radical_v2", "density", "angular", "mesh_assembly"}
    assert set(pin.PINS) == listed, "у каждого файла списка ровно один пин и ни одного лишнего"
    assert all(len(digest) == 64 and set(digest) <= set("0123456789abcdef") for digest in pin.PINS.values())
    assert all(len(set(files)) == len(files) for files in pin.OPERATION_FILES.values())


def test_the_radical_v2_mirror_is_a_leaf_crate_with_no_float_in_its_algebra_and_no_product_stage():
    """`native/cftuv-radical` mirrors `reference/radical_v2.py` (S2: no sympy, no factorisation, no float). The crate depends on the big-integer library alone, so the density core
    that is ported onto it does not drag in the `SqrtSumV1` stack; its algebra modules have no binary64 anywhere; and `radical_v2` is a capability of the extension, not a stage the product runs."""

    import re

    crate = REPO_ROOT / "native" / "cftuv-radical"
    manifest = (crate / "Cargo.toml").read_text(encoding="utf-8")
    dependencies = re.search(r"^\[dependencies\]\s*$(.*?)(?=^\[|\Z)", manifest, re.MULTILINE | re.DOTALL).group(1)
    assert {line.split("=")[0].strip().split(".")[0] for line in dependencies.splitlines() if "=" in line and not line.lstrip().startswith("#")} == {"dashu-int", "dashu-base"}
    for module in ("arith", "canon", "ladder", "text", "value", "work"):
        source = re.sub(r"//[^\n]*", "", (crate / "src" / f"{module}.rs").read_text(encoding="utf-8"))
        assert not re.search(r"\bf(32|64)\b", source), f"{module}.rs: a float in the exact algebra"
    assert "radical_v2" not in RUST_ONLY_OPERATIONS


def test_the_snapshot_check_crate_is_pure_and_can_only_attest_or_decline():
    """`native/cftuv-snapshot` is the proof that the Python snapshot validators would report nothing (EXPORT S3). It is pure (big integers and the exact layers, no Python, no I/O, no unsafe), and its
    verdict has two answers only: an attestation or a NAMED decline. There is no third ("refused"): a snapshot with an issue is declined, and the Python validators, which run exactly as before, say
    what is wrong. Silent acceptance is what the rule 4 of AGENTS.md forbids; the one place where the port speaks is the attestation, and its soundness is the mutation corpus
    (`tests/test_native_snapshot_check.py`). The shim raises nothing but the decline (or the stale pin), so the host fallback is the only road for everything the port did not prove."""

    import re

    crate = REPO_ROOT / "native" / "cftuv-snapshot"
    manifest = (crate / "Cargo.toml").read_text(encoding="utf-8")
    dependencies = re.search(r"^\[dependencies\]\s*$(.*?)(?=^\[|\Z)", manifest, re.MULTILINE | re.DOTALL).group(1)
    assert {line.split("=")[0].strip().split(".")[0] for line in dependencies.splitlines() if "=" in line and not line.lstrip().startswith("#")} == {"dashu-int", "cftuv-core", "cftuv-canon"}
    for source in sorted((crate / "src").glob("*.rs")):
        text = re.sub(r"//[^\n]*", "", source.read_text(encoding="utf-8"))
        assert not re.search(r"pyo3|\bunsafe\b|std::(fs|env|process|net|thread)\b", text), f"{source.name}: the proof is pure"
    verdict = re.sub(r"//[^\n]*", "", (crate / "src" / "verdict.rs").read_text(encoding="utf-8"))
    variants = re.search(r"pub enum Reason \{(.*?)\}", verdict, re.DOTALL).group(1)
    assert re.findall(r"^\s*([A-Z][A-Za-z]+),", variants, re.MULTILINE) == ["Issue", "Unsupported", "Shape", "Mode", "Undecided"], "a decline has a named reason; there is no refusal"
    assert not re.search(r"Refus|Reject", verdict)
    shim = ast.parse((REPO_ROOT / "native" / "cftuv-python" / "python" / "cftuv_native" / "snapshot_check_op.py").read_text(encoding="utf-8"))
    raised = {ast.unparse(node.exc.func if isinstance(node.exc, ast.Call) else node.exc) for node in ast.walk(shim) if isinstance(node, ast.Raise) and node.exc is not None}
    assert raised <= {"pin.NativePortUnsupported", "pin.NativePortStale"}, f"the shim answers with an attestation, a decline or a stale pin; raised: {sorted(raised)}"


def test_the_frame_crate_is_pure_and_can_only_answer_or_decline():
    """`native/cftuv-frame` is the first rung of the planar-grid admission of EXPORT (S5): the metric of a patch exactly planar after the source snap. It is pure (big integers, the exact layer and the
    embedding certificate, no Python, no I/O, no unsafe), and its outcome has two answers only: the metric the Python builder would build, or a NAMED decline. There is no refusal of its own: the near-planar
    projection, the unfolding, the refusals with their texts and the exceptions are the builder's, which runs exactly as before; the soundness is the mutation corpus (`tests/test_native_frame.py`)."""

    import re

    crate = REPO_ROOT / "native" / "cftuv-frame"
    manifest = (crate / "Cargo.toml").read_text(encoding="utf-8")
    dependencies = re.search(r"^\[dependencies\]\s*$(.*?)(?=^\[|\Z)", manifest, re.MULTILINE | re.DOTALL).group(1)
    assert {line.split("=")[0].strip().split(".")[0] for line in dependencies.splitlines() if "=" in line and not line.lstrip().startswith("#")} == {"dashu-int", "cftuv-core", "cftuv-embedding"}
    for source in sorted((crate / "src").glob("*.rs")):
        text = re.sub(r"//[^\n]*", "", source.read_text(encoding="utf-8"))
        assert not re.search(r"pyo3|\bunsafe\b|std::(fs|env|process|net|thread)\b|Refus|Reject", text), f"{source.name}: the frame is pure and never refuses"
    model = re.sub(r"//[^\n]*", "", (crate / "src" / "model.rs").read_text(encoding="utf-8"))
    variants = re.search(r"pub enum Reason \{(.*?)\}", model, re.DOTALL).group(1)
    assert re.findall(r"^\s*([A-Z][A-Za-z]+),", variants, re.MULTILINE) == ["Law", "Shape", "Plane", "Grid", "Frame", "Range"], "a decline has a named reason; there is no refusal"
    shim = ast.parse((REPO_ROOT / "native" / "cftuv-python" / "python" / "cftuv_native" / "frame_op.py").read_text(encoding="utf-8"))
    raised = {ast.unparse(node.exc.func if isinstance(node.exc, ast.Call) else node.exc) for node in ast.walk(shim) if isinstance(node, ast.Raise) and node.exc is not None}
    assert raised <= {"pin.NativePortUnsupported", "pin.NativePortStale"}, f"the shim answers with a metric, a decline or a stale pin; raised: {sorted(raised)}"


def test_the_prepared_wire_crate_is_plain_data_with_named_refusals():
    """`native/cftuv-prepared` is the wire of one prepared domain (PREPARED_DOMAIN_WIRE_V1): the parent keeps it as bytes and Rust threads decode it with no Python object and no GIL
    (THREAD-1). So the crate and everything it links are free of pyo3 (read from `Cargo.lock`, not trusted from the manifest), it does no I/O and no unsafe, and every way a wire can be
    refused is one `PREPARED_WIRE_*` name: a corrupt or partial wire never decodes to a partial value (rule 4 of AGENTS.md; the round trips are `tests/test_native_prepared_wire.py`)."""

    import re

    crate = REPO_ROOT / "native" / "cftuv-prepared"
    manifest = (crate / "Cargo.toml").read_text(encoding="utf-8")
    dependencies = re.search(r"^\[dependencies\]\s*$(.*?)(?=^\[|\Z)", manifest, re.MULTILINE | re.DOTALL).group(1)
    assert {line.split("=")[0].strip().split(".")[0] for line in dependencies.splitlines() if "=" in line and not line.lstrip().startswith("#")} == {
        "cftuv-canon", "cftuv-core", "cftuv-domain-topology", "lz4_flex", "twox-hash",  # the canon's own `is_prime` proves the primes of the stations memory
    }
    graph = {}
    for block in (REPO_ROOT / "native" / "Cargo.lock").read_text(encoding="utf-8").split("[[package]]")[1:]:
        name = re.search(r'^name = "([^"]+)"', block, re.MULTILINE).group(1)
        listed = re.search(r"^dependencies = \[(.*?)\]", block, re.MULTILINE | re.DOTALL)
        graph.setdefault(name, set()).update(item.split()[0] for item in re.findall(r'"([^"]+)"', listed.group(1) if listed else ""))
    linked, frontier = set(), ["cftuv-prepared"]
    while frontier:
        for item in graph[frontier.pop()] - linked:
            linked.add(item)
            frontier.append(item)
    assert not {item for item in linked if item.startswith("pyo3") or item == "cftuv-python"}, "the wire links no Python"
    names = set()
    for source in sorted((crate / "src").glob("*.rs")):
        text = re.sub(r"//[^\n]*", "", source.read_text(encoding="utf-8"))
        assert not re.search(r"pyo3|\bunsafe\b|std::(fs|env|process|net|thread)\b", text), f"{source.name}: the wire is plain data"
        if source.name != "tests.rs":
            names.update(re.findall(r'"(PREPARED_[A-Z_]+)"', text))
    assert names and all(name.startswith("PREPARED_WIRE_") for name in names), sorted(names)
    container = re.sub(r"//[^\n]*", "", (crate / "src" / "container.rs").read_text(encoding="utf-8"))
    variants = re.findall(r"^\s*([A-Z][A-Za-z]+)(?:\(|,)", re.search(r"pub enum Refusal \{(.*?)\}", container, re.DOTALL).group(1), re.MULTILINE)
    assert len(variants) == len(set(re.findall(r"Refusal::([A-Z][A-Za-z]+)(?:\(.*?\))? => \"PREPARED_WIRE_", container))), "every refusal has its name"


def test_the_tick_crate_links_no_python_and_names_every_decline_scope():
    """`native/cftuv-tick` is the domain tick (TICK_DOMAIN_NATIVE_V1): one domain's width as ONE Rust call with no Python object and no GIL inside (THREAD-1
    runs it on Rust threads). So the crate and everything it links are free of pyo3 (read from `Cargo.lock`), it does no I/O and no unsafe; and the scope of
    every decline is a named variant (`Decline`): kept for the domain, the one-way transition at a width, or the run's call only - nothing else."""

    import re

    crate = REPO_ROOT / "native" / "cftuv-tick"
    graph = {}
    for block in (REPO_ROOT / "native" / "Cargo.lock").read_text(encoding="utf-8").split("[[package]]")[1:]:
        name = re.search(r'^name = "([^"]+)"', block, re.MULTILINE).group(1)
        listed = re.search(r"^dependencies = \[(.*?)\]", block, re.MULTILINE | re.DOTALL)
        graph.setdefault(name, set()).update(item.split()[0] for item in re.findall(r'"([^"]+)"', listed.group(1) if listed else ""))
    linked, frontier = set(), ["cftuv-tick"]
    while frontier:
        for item in graph[frontier.pop()] - linked:
            linked.add(item)
            frontier.append(item)
    assert "cftuv-prepared" in linked and not {item for item in linked if item.startswith("pyo3") or item == "cftuv-python"}, "the tick links no Python"
    for source in sorted((crate / "src").glob("*.rs")):
        text = re.sub(r"//[^\n]*", "", source.read_text(encoding="utf-8"))
        assert not re.search(r"pyo3|\bunsafe\b|std::(fs|env|process|net)\b", text), f"{source.name}: the tick is pure"
    lib = re.sub(r"//[^\n]*", "", (crate / "src" / "lib.rs").read_text(encoding="utf-8"))
    variants = re.findall(r"^\s*([A-Z][A-Za-z]+)\(String\),", re.search(r"pub enum Decline \{(.*?)\}", lib, re.DOTALL).group(1), re.MULTILINE)
    assert variants == ["Unsupported", "Input", "Internal", "AtWidth", "Run"], variants
    assert re.search(r"fn sticky\(&self\) -> bool \{\s*!matches!\(self, Decline::Run\(_\)\)\s*\}", lib), "only a decline of the run is not kept"


def test_the_frame_batch_is_the_single_tick_on_its_own_pool():
    """TICK_BATCH_THREADS_V1: the batch of a frame (`tick_batch.rs`) is the single tick N times, so the two forms keep ONE set of stickiness rules: the
    pyo3 `tick` / `coverage_v1` and the batch all run the same detached bodies (`tick_with_records`, `coverage_detached`). The batch runs on its own pool
    (`ThreadPoolBuilder`, `install`), never on rayon's global one (a library that ran there would share the threads of the frame), and the lean frame of
    the host reaches it through `tick_frame` in `_dispatch`, before the pool ships anything."""

    import re

    source = REPO_ROOT / "native" / "cftuv-python" / "src"
    single = re.sub(r"//[^\n]*", "", (source / "tick_domain.rs").read_text(encoding="utf-8"))
    batch = re.sub(r"//[^\n]*", "", (source / "tick_batch.rs").read_text(encoding="utf-8"))
    assert re.search(r"py\.detach\(\|\| self\.tick_detached\(alpha_text, &policy\)\)", single), "the single tick runs the shared body"
    assert re.search(r"py\.detach\(\|\| self\.coverage_detached\(alpha_text\)\)", single), "the single seam runs the shared body"
    single_tick = single[single.index("fn tick_detached("):single.index("fn tick_with_records(")]
    assert "self.tick_with_records(alpha_text, policy)" in single_tick
    assert "handle.tick_with_records(alpha_text, policy)" in batch and "handle.coverage_detached(" in batch and "tick_domain(" not in batch
    assert "ThreadPoolBuilder::new()" in batch and "pool.install(" in batch
    assert not re.search(r"rayon::(spawn|scope|join)\b|ThreadPoolBuilder::new\(\)[^;]*\.build_global\(", batch), "the batch never uses rayon's global pool"
    export = (HOST_PACKAGE / "envelope_production_export.py").read_text(encoding="utf-8")
    dispatch = export[export.index("def _dispatch("): export.index("def settle_dispatch(")]
    assert dispatch.index("tick_frame(run, ready)") < dispatch.index("_ship_preparations("), "the frame is ticked before the pool ships it"
    # THREAD-1a2: the frame's decisions end with its dispatch (L5); the tick never runs rayon under its handle's lock (a nested pool would wait
    # on the batch's threads while they wait on the lock): the tick crate and the handle do not know rayon
    assert "frame_settled(run, lambda: settle_dispatch(" in dispatch, "the frame's decisions end with the dispatch that made them"
    tick_crate = (REPO_ROOT / "native" / "cftuv-tick" / "Cargo.toml").read_text(encoding="utf-8")
    assert "rayon" not in tick_crate and "rayon" not in single, "no rayon under the handle's lock"


# --------------------------------------------------------------------------
# 11. Цена вычисления домена - функция его входа: бюджет подготовки не меняется покрытием
# --------------------------------------------------------------------------
# PRICE-WITHOUT-HISTORY (DECISIONS 2026-10-06). Покрытие каждого вычисления считает на КОПИИ состояния подготовки
# (`ExactWorkBudgetV1.forked`), а `at_stage` меняет сам бюджет: до правила покрытие звало `at_stage("COVERAGE")` на бюджете подготовки,
# холодная цена покрытия ездила в пикле, и тёплые шаги копились на ней (1724, 1726, 1728 ...). `at_stage` зовёт ТОЛЬКО начало подготовки.

_AT_STAGE_ALLOWED = {("kernel/src/cftuv_envelope/wavefront/conveyor.py", "_domain_work_budget")}


def _at_stage_calls(tree: ast.AST) -> list[tuple[str, int]]:
    """`(имя функции, строка)` вызовов `<...>.at_stage(...)`; вне функции имя пусто."""

    found: list[tuple[str, int]] = []

    def visit(node: ast.AST, function: str) -> None:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            function = node.name
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "at_stage":
            found.append((function, node.lineno))
        for child in ast.iter_child_nodes(node):
            visit(child, function)

    visit(tree, "")
    return sorted(found)


def test_the_at_stage_rule_flags_a_coverage_that_switches_the_stage_of_the_preparation_budget():
    spoiled = "def conveyor_coverage(prepared):\n    budget = prepared.work_budget\n    budget.at_stage('COVERAGE')\n"
    honest = "def conveyor_coverage(prepared):\n    budget = prepared.work_budget.forked('COVERAGE')\n"

    assert _at_stage_calls(ast.parse(spoiled)) == [("conveyor_coverage", 3)]
    assert _at_stage_calls(ast.parse(honest)) == []


def test_only_the_preparation_switches_the_stage_of_the_domain_budget():
    offenders = [
        f"{_relative(path)}:{line} {function or '<module>'}"
        for path in _python_files(KERNEL_SOURCE)
        for function, line in _at_stage_calls(_parse(path))
        if (_relative(path), function) not in _AT_STAGE_ALLOWED
    ]
    assert not offenders, (
        "стадию бюджета меняет не подготовка (цена вычисления станет свойством истории):\n"
        + "\n".join(offenders)
        + "\n\nПокрытию и материализации - `work_budget.forked(<стадия>)`, а не `at_stage`."
    )


# --------------------------------------------------------------------------
# 12. Нативное ядро видно остальному коду только через `backend.py`
# --------------------------------------------------------------------------
# KERNEL-BACKEND (DECISIONS 2026-10-06). Нативный бэкенд — переключатель, а не вторая реализация, и тихого отката на Python у него
# нет: любое его исключение из перечня названо и записано в журнал домена. Это держится на ОДНОМ месте, где нативное ядро
# загружается, и где его отсутствие превращается в именованный исход. Второй импортёр (ядро, хост, инструмент, тест) мог бы
# вызвать нативную операцию мимо журнала, и домен, посчитанный не тем бэкендом, остался бы без имени.

NATIVE_PACKAGE = "cftuv_native"
NATIVE_IMPORTER = "kernel/src/cftuv_envelope/backend.py"
_DYNAMIC_IMPORTS = frozenset({"import_module", "__import__"})


def _native_imports(tree: ast.AST) -> list[tuple[int, str]]:
    """`(строка, форма)` импортов `cftuv_native`: оператором либо строковым аргументом `import_module`/`__import__`."""

    found: list[tuple[int, str]] = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            found += [
                (node.lineno, f"import {alias.name}")
                for alias in node.names
                if alias.name.split(".")[0] == NATIVE_PACKAGE
            ]
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
            if node.module.split(".")[0] == NATIVE_PACKAGE:
                found.append((node.lineno, f"from {node.module} import ..."))
        elif isinstance(node, ast.Call) and node.args:
            function = node.func
            name = function.id if isinstance(function, ast.Name) else getattr(function, "attr", "")
            first = node.args[0]
            if (
                name in _DYNAMIC_IMPORTS
                and isinstance(first, ast.Constant)
                and isinstance(first.value, str)
                and first.value.split(".")[0] == NATIVE_PACKAGE
            ):
                found.append((node.lineno, f"{name}({first.value!r})"))
    return sorted(found)


def test_the_native_import_rule_flags_every_form_of_import_and_passes_a_clean_module():
    spoiled = (
        "import cftuv_native\n"
        "import cftuv_native.codec as codec\n"
        "from cftuv_native import coverage_at\n"
        "import importlib\n"
        "importlib.import_module('cftuv_native')\n"
        "__import__('cftuv_native.cost')\n"
    )
    honest = (
        "import sys\n"
        "from cftuv_envelope import backend\n"
        "sys.modules['cftuv_native'] = None\n"
        "importlib.import_module('cftuv_envelope.backend')\n"
        "native = 'cftuv_native'\n"
    )

    assert [line for line, _form in _native_imports(ast.parse(spoiled))] == [1, 2, 3, 5, 6]
    assert _native_imports(ast.parse(honest)) == []


#: Собственные инструменты и тесты нативного порта (сессия `native/`): корпус, бенчмарки и дифференциальные тесты зовут `cftuv_native` напрямую,
#: потому что проверяют САМ порт. Продукт (`cftuv/`, `kernel/src/`) и остальные инструменты идут через `backend.py`.
NATIVE_PORT_FAMILY = ("tools/native_", "tests/test_native_")


#: Собственные инструменты и тесты нативного порта (сессия `native/`): корпус, бенчмарки и дифференциальные тесты зовут `cftuv_native` напрямую,
#: потому что проверяют САМ порт. Продукт (`cftuv/`, `kernel/src/`) и остальные инструменты идут через `backend.py`.
NATIVE_PORT_FAMILY = ("tools/native_", "tests/test_native_")


#: Собственные инструменты и тесты нативного порта (сессия `native/`): корпус, бенчмарки и дифференциальные тесты зовут `cftuv_native` напрямую,
#: потому что проверяют САМ порт. Продукт (`cftuv/`, `kernel/src/`) и остальные инструменты идут через `backend.py`.
NATIVE_PORT_FAMILY = ("tools/native_", "tests/test_native_")


def test_only_the_backend_module_imports_the_native_package():
    scanned = (
        _python_files(HOST_PACKAGE)
        + _python_files(KERNEL_SOURCE)
        + _python_files(TOOLS)
        + _python_files(TESTS)
        + _python_files(REPO_ROOT / "kernel" / "tests")
    )
    offenders = [
        f"{_relative(path)}:{line} {form}"
        for path in scanned
        if _relative(path) != NATIVE_IMPORTER and not _relative(path).startswith(NATIVE_PORT_FAMILY)
        for line, form in _native_imports(_parse(path))
    ]
    assert not offenders, (
        "нативное ядро импортируется мимо `cftuv_envelope/backend.py`:\n"
        + "\n".join(offenders)
        + "\n\nИспользуйте `backend.native_status()` и `backend.use_backend(...)`: откат на Python обязан быть назван."
    )
    assert _native_imports(_parse(REPO_ROOT / NATIVE_IMPORTER)), "backend.py перестал быть импортёром cftuv_native"
    # продукт не входит в исключение: оно только для собственных инструментов и тестов порта
    product = _python_files(HOST_PACKAGE) + _python_files(KERNEL_SOURCE)
    assert not [path for path in product if _relative(path).startswith(NATIVE_PORT_FAMILY)]


def test_the_product_resets_the_exact_memory_together_with_the_native_session():
    """EXACT_MEMORY_RESET_TOGETHER_V1: граница домена в продукте (`cftuv/`, `kernel/src/`) сбрасывает память канонизации через `backend.reset_exact_memory()`, который
    сбрасывает с ней и память сессии нативного ядра; прямой `reset_factorization_memory()` оставил бы сессии сравнение с таблицами прошлого домена на следующем
    вызове. Исключения - сам эталон (`exact_sqrt_sum.py`, `isolated_factorization_memory`) и `backend.py`."""

    allowed = {"kernel/src/cftuv_envelope/exact_sqrt_sum.py", NATIVE_IMPORTER}
    offenders = [
        f"{_relative(path)}:{node.lineno}"
        for path in _python_files(HOST_PACKAGE) + _python_files(KERNEL_SOURCE)
        if _relative(path) not in allowed
        for node in ast.walk(_parse(path))
        if isinstance(node, ast.Call) and (getattr(node.func, "id", None) or getattr(node.func, "attr", None)) == "reset_factorization_memory"
    ]
    assert not offenders, f"сброс памяти канонизации мимо `backend.reset_exact_memory()`: {offenders}"
    assert "reset_factorization_memory()" in (REPO_ROOT / NATIVE_IMPORTER).read_text(encoding="utf-8")


def _dispatch_hooks(tree: ast.AST) -> bool:
    """Файл обращается к модулю `backend` (импорт `backend` либо имя `backend.<...>`): в нём стоит диспетчер бэкенда."""

    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and any(alias.name == "backend" for alias in node.names):
            return True
        if isinstance(node, ast.Name) and node.id == "backend":
            return True
    return False


def test_the_dispatch_hook_detector_flags_a_wired_module_and_passes_a_plain_one():
    wired = "from .. import backend\n\ndef f():\n    return backend.coverage_compute(1)\n"
    plain = "from .sqrt_sum import SqrtSumV1\n\ndef f():\n    return _coverage_at(1)\n"
    assert _dispatch_hooks(ast.parse(wired))
    assert not _dispatch_hooks(ast.parse(plain))


def _call_sites(tree: ast.AST, name: str) -> list[tuple[str, ...]]:
    """Вызовы `name(...)` (по имени либо как атрибут) и цепочка охватывающих функций каждого (внешняя первой)."""

    found: list[tuple[str, ...]] = []

    def visit(node: ast.AST, stack: tuple[str, ...]) -> None:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            stack = (*stack, node.name)
        if isinstance(node, ast.Call):
            func = node.func
            if (isinstance(func, ast.Name) and func.id == name) or (isinstance(func, ast.Attribute) and func.attr == name):
                found.append(stack)
        for child in ast.iter_child_nodes(node):
            visit(child, stack)

    visit(tree, ())
    return found


#: Где хост строит подготовку (`prepare_conveyor`): скелет считается в ней, и блок бэкенда обязан стоять вокруг. Внешняя функция: что вокруг.
#: `prepare_for_production_recorded` и `run_queue_domain` ставят блок сами (`prepared_under_backend`); провайдер подготовки отладочной сессии
#: (`evaluate_staged` -> `preparation_provider`) вызывается ИЗНУТРИ блока `run_queue_domain`, поэтому своего блока не ставит (второй заслонил бы запись первого).
_PREPARATION_SITES = {
    "envelope_production_task.py": {"prepare_for_production_recorded"},
    "envelope_queue_export.py": {"run_queue_domain"},
    "envelope_debug_session.py": {"evaluate_staged"},
}


def test_every_host_preparation_stands_under_the_backend_block():
    """Новый путь, строящий подготовку мимо блока бэкенда, считал бы скелет эталоном при заказе нативного (и записи бы не было): тихий разнобой стадий."""

    sites: dict[str, set[str]] = {}
    for path in _python_files(HOST_PACKAGE):
        for stack in _call_sites(_parse(path), "prepare_conveyor"):
            sites.setdefault(path.name, set()).add(stack[0] if stack else "<module>")
    assert sites == _PREPARATION_SITES, (
        f"подготовка строится в {sites}, а блок бэкенда стоит в {_PREPARATION_SITES}: новому пути нужен `prepared_under_backend` "
        "(`envelope_kernel_backend`) либо он идёт изнутри блока `run_queue_domain`, и тогда его место называется здесь"
    )
    for name in ("envelope_production_task.py", "envelope_queue_export.py"):
        scoped = {stack[0] for stack in _call_sites(_parse(HOST_PACKAGE / name), "prepared_under_backend")}
        assert scoped == _PREPARATION_SITES[name], name
    # холодная задача воркера и родитель строят подготовку одной функцией, блок которой несёт запись скелета;
    # задача воркера открывает журнал в `solve_cold_production_task`, а подготовку зовёт `_solve_cold_production_task`, заимствуя его
    # (воркерная сторона - `envelope_production_task`, родитель - `envelope_production_export`: PRODUCTION_EXPORT_SPLIT_V1)
    task = _parse(HOST_PACKAGE / "envelope_production_task.py")
    export = _parse(HOST_PACKAGE / "envelope_production_export.py")
    assert any(stack[0] == "_solve_cold_production_task" for stack in _call_sites(task, "prepare_for_production_recorded")), "_solve_cold_production_task"
    assert any(stack[0] == "_produce_cold_in_parent" for stack in _call_sites(export, "prepare_for_production_recorded")), "_produce_cold_in_parent"
    assert any(stack[0] == "solve_cold_production_task" for stack in _call_sites(task, "_solve_cold_production_task")), "solve_cold_production_task"


def test_the_skeleton_is_called_in_the_kernel_only_through_the_dispatcher():
    """`build_skeleton` зовёт только диспетчер бэкенда (эталон берётся при вызове, `backend._python_skeleton`); `_prepare_region` зовёт `backend.skeleton_compute`."""

    callers: dict[str, int] = {}
    for path in _python_files(KERNEL_SOURCE):
        count = len(_call_sites(_parse(path), "build_skeleton"))
        if count:
            callers[_relative(path)] = count
    # единственный вызов по имени — `module.build_skeleton(...)` нативного шима внутри `backend.skeleton_compute`; эталон диспетчер зовёт через `oracle(...)`
    assert callers == {"kernel/src/cftuv_envelope/backend.py": 1}, f"build_skeleton зовут мимо диспетчера: {sorted(callers)}"
    conveyor = KERNEL_SOURCE / "cftuv_envelope" / "wavefront" / "conveyor.py"
    assert [stack[0] for stack in _call_sites(_parse(conveyor), "skeleton_compute")] == ["_prepare_region"]
    assert not any(isinstance(node, ast.ImportFrom) and any(alias.name == "build_skeleton" for alias in node.names) for node in ast.walk(_parse(conveyor)))
    backend_module = KERNEL_SOURCE / "cftuv_envelope" / "backend.py"
    assert "from .wavefront.skeleton import build_skeleton" in _source_text(backend_module)


#: Стадии, переведённые на Rust насовсем (решение владельца 2026-10-07: пересадка ядра по стадиям). Законы такой стадии меняются
#: ТОЛЬКО в Rust; её Python-файлы — замороженный эталон-архив. Правка закреплённого файла такой стадии — это работа Rust-сессии:
#: порт и новое закрепление в одном изменении, иначе эталон тихо разъехался бы с продуктом (продукт по умолчанию считает на Rust).
#: CONTRACT_PARITY_V1: список один — `cftuv_native.pin.RUST_PRODUCT_OPERATIONS`; рантайм таких стадий дрейф эталона только называет, а ловит его этот набор (CI).
RUST_ONLY_OPERATIONS = _load_native_pin().RUST_PRODUCT_OPERATIONS


def test_the_rust_product_operations_are_the_named_list():
    """Перевод стадии в «продукт — Rust» (её рантайм перестаёт отказывать по дрейфу эталона) — решение, а не побочный эффект: список назван здесь буквально."""

    assert RUST_ONLY_OPERATIONS == ("coverage", "clip", "skeleton", "snap_embedding", "effective_alpha", "materialize_w1", "snapshot_check", "density")
    assert not {"frame", "mesh_assembly", "angular", "radical_v2"} & set(RUST_ONLY_OPERATIONS), "where Python is still in the product, the stale pin stays a named refusal"


#: Функции эталона из незакреплённых целиком файлов, которые зеркалит Rust стадий-продуктов: `(файл шима, имя таблицы)`; таблица — `((файл ядра, имя, sha256), ...)`.
MIRRORED_FUNCTION_TABLES = (
    ("effective_alpha_op.py", "SHAPE_FUNCTIONS"),
    ("materialize_w1_op.py", "SHAPE_FUNCTIONS"),
    # SHAPED_TAIL_NATIVE_V1: the staged tail of `_assemble` the fused call replaces whole; a moved one would quietly hand every step back to the stages
    ("materialize_hot_op.py", "TAIL_FUNCTIONS"),
    # EVENT_TABLE_NATIVE_V1: `interval._build_table` and what it calls; a moved one would quietly hand every table back to the reference
    ("materialize_hot_op.py", "EVENT_TABLE_FUNCTIONS"),
    # BATCH_HANDLE_NATIVE_V1: what the batch of native rows replaces of the kernel or needs from it; a moved one would quietly hand every batch back to the records
    ("materialize_hot_op.py", "HANDLE_FUNCTIONS"),
    # COVERED_REGIONS_NATIVE_V1: `domain._covered_regions` and its area check; a moved one would quietly hand every domain's merge back to the reference
    ("materialize_w1_op.py", "COVERED_REGIONS_FUNCTIONS"),
    ("snapshot_check_op.py", "SHAPE_FUNCTIONS"),
    # the drag tick (`native/cftuv-tick`) pins closures, not functions: `test_the_closures_the_drag_tick_mirrors_stay_at_their_pin` (TICK_PIN_CLOSURE_V1)
)


def _shim_literal(file: str, name: str):
    tree = _parse(REPO_ROOT / "native" / "cftuv-python" / "python" / "cftuv_native" / file)
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(isinstance(target, ast.Name) and target.id == name for target in node.targets):
            return ast.literal_eval(node.value)
    raise AssertionError(f"{file} has no literal {name}")


_DIGEST_PIN: list = []


def _live_source_digest(file: str, qualified: str):
    """The shims' digest of a mirrored function: its source and what it reads from its module (`pin.mirrored_digest`, MIRRORED_READS_V1)."""

    import importlib

    if str(KERNEL_SOURCE) not in sys.path:
        sys.path.insert(0, str(KERNEL_SOURCE))
    if not _DIGEST_PIN:
        _DIGEST_PIN.append(_load_native_pin())
    found = importlib.import_module("cftuv_envelope." + file[:-3].replace("/", "."))
    try:
        for part in qualified.split("."):
            found = getattr(found, part)
        return _DIGEST_PIN[0].mirrored_digest(found)
    except (AttributeError, OSError, TypeError):
        return None


def test_functions_mirrored_by_rust_product_stages_stay_at_their_pin():
    """CONTRACT_PARITY_V1: рантайм стадии-продукта функцию эталона, ушедшую от дайджеста, только называет (`reference_drift`); провал — здесь, в CI.

    Таблицы `SHAPE_FUNCTIONS` шимов и `EDGE_KIND_DIGEST` (закон `seam_edges` стадии резки) равны дайджестам исходников живого ядра; правка такой функции идёт с перевыпуском
    таблицы (`python -m cftuv_native.<шим>`) от Rust-сессии, в одном изменении."""

    drift = []
    for shim, table in MIRRORED_FUNCTION_TABLES:
        for file, name, wanted in _shim_literal(shim, table):
            if _live_source_digest(file, name) != wanted:
                drift.append(f"{shim}: {file}:{name}")
    if _live_source_digest("materialize/assemble.py", "edge_kind") != _shim_literal("materialize_w1_op.py", "EDGE_KIND_DIGEST"):
        drift.append("materialize_w1_op.py: materialize/assemble.py:edge_kind")
    assert not drift, "функция эталона, которую зеркалит Rust стадии-продукта, изменена мимо закрепления:\n" + "\n".join(drift)


_TICK_PIN_PACKAGE = "_cftuv_native_contract_parity"


def _tick_pin_package():
    """`(pin, tick_pin)` of the shim package without `__init__` (no extension): every shim module of the package is imported afresh against the new `pin`."""

    import importlib

    for name in [name for name in sys.modules if name.startswith(_TICK_PIN_PACKAGE + ".")]:
        sys.modules.pop(name, None)
    pin, _density_pin = _pin_package()
    if str(KERNEL_SOURCE) not in sys.path:
        sys.path.insert(0, str(KERNEL_SOURCE))
    return pin, importlib.import_module(f"{_TICK_PIN_PACKAGE}.tick_pin")


def _appended(pin, files: dict):
    """`pin.read_source` that appends `files[name]` to the named files (a moved reference without touching the tree)."""

    original = pin.read_source

    def reading(root, name):
        found = original(root, name)
        return found + files[name].encode("utf-8") if name in files and found is not None else found

    return reading


def test_the_closures_the_drag_tick_mirrors_stay_at_their_pin():
    """TICK_PIN_CLOSURE_V1: тик перетаскивания зеркалит ЗАМЫКАНИЯ корней (`KERNEL_ROOTS`, `HOST_ROOTS` шима `tick_pin`): определения и привязки модулей,
    до которых корни доходят по имени через своё дерево. Таблицы `KERNEL_CLOSURE` и `HOST_CLOSURE` (дайджест на файл) равны живым деревьям; правка
    члена замыкания, новый помощник либо перепривязанный импорт идёт вместе с портом (`native/cftuv-tick`) и новой таблицей (`python -m
    cftuv_native.tick_pin`) от Rust-сессии; рантайм без неё отказывает прогону тика по имени (`UNSUPPORTED:TICK_PORT_STALE`)."""

    _pin, tick_pin = _tick_pin_package()
    host, kernel = tick_pin.closure_digests("cftuv")
    moved = [f"host: {file}" for file in tick_pin._compared(tick_pin.HOST_CLOSURE, host)]
    moved += [f"kernel: {file}" for file in tick_pin._compared(tick_pin.KERNEL_CLOSURE, kernel)]
    assert not moved, "замыкание, которое зеркалит тик перетаскивания, изменено мимо закрепления (`python -m cftuv_native.tick_pin`):\n" + "\n".join(moved)
    assert not [file for file in (*tick_pin.HOST_CLOSURE, *tick_pin.KERNEL_CLOSURE) if file.endswith("(missing)")], "a root the tree does not define"
    assert not set(tick_pin.KERNEL_CLOSURE) & tick_pin.linked_files(), "a file a linked operation pins whole is held by its own pin, not twice"


def test_exact_tick_walk_reads_only_the_host_files_covered_by_the_shortcut(monkeypatch):
    pin, tick = _tick_pin_package()
    root = tick._host_tree("cftuv").root
    reads = set()
    original = pin.read_source

    def observe(directory, name):
        if directory == root:
            reads.add(name)
        return original(directory, name)

    monkeypatch.setattr(pin, "read_source", observe)
    host, kernel = tick.closure_digests("cftuv", kernel=False)
    assert kernel is None and host == tick.HOST_CLOSURE
    assert reads == set(host), "a probe outside the source digest (even a miss) invalidates the shortcut"
    assert tick._host_source_digest("cftuv") == tick.HOST_SOURCE_SHA256, "review the exact closure before renewing HOST_SOURCE_SHA256"


def test_tick_host_source_shortcut_checks_edits_and_does_not_replace_exact_mode(monkeypatch):
    pin, tick = _tick_pin_package()
    calls = []
    exact = tick.closure_digests

    def record(package, kernel):
        calls.append(kernel)
        return exact(package, kernel)

    monkeypatch.setattr(tick, "closure_digests", record)
    monkeypatch.setattr(pin, "certified", lambda: True)
    assert tick._closure_verdict("cftuv") == () and not calls
    original = pin.read_source
    name = "envelope_view_bytes.py"
    monkeypatch.setattr(pin, "read_source", _appended(pin, {name: "\n# metadata only\n"}))
    pin.refresh()
    assert tick._closure_verdict("cftuv") == () and calls == [False]
    monkeypatch.setattr(pin, "read_source", _appended(pin, {name: "\ndef _float_rows(rows):\n    return rows\n"}))
    pin.refresh()
    assert tick._closure_verdict("cftuv") == ((tick.HOST_OPERATION, f"stale({name})"),)
    assert calls == [False, False]
    monkeypatch.setattr(pin, "read_source", lambda root, path: None if path == name else original(root, path))
    pin.refresh()
    assert tick._closure_verdict("cftuv") and calls[-1] is False
    monkeypatch.setattr(pin, "read_source", original)
    monkeypatch.setattr(pin, "certified", lambda: False)
    pin.refresh()
    assert tick._closure_verdict("cftuv") == () and calls[-1] is True
    pin.refresh()


def _below_the_floor(pin, tick_pin) -> None:
    """Below the floor of the ports (`pin.MINIMUM_PYTHON`; the host suite also runs on 3.10) the tick's pin names the floor (`unsupported_python`), and
    the checks of its verdicts belong to a supported interpreter: the live shapes the linked tables pin differ by interpreter (3.10 repeats an inherited
    slot in the `__slots__` of a dataclass with `slots=True`), so a forced verdict there would read a linked table as `stale` that is not."""

    pin.refresh()
    assert tick_pin.status("cftuv") == "unsupported_python"
    from native_gate import skip_for_interpreter

    skip_for_interpreter(f"the tick pin's verdicts belong to Python >= {pin.MINIMUM_PYTHON}")


def test_below_the_floor_the_tick_pin_names_the_floor_before_any_stale(monkeypatch):
    """TICK_PIN_LINKED_V1: below the floor of the ports the tick's pin is ONE `unsupported_python` - before any moved closure and any linked table that
    reads as moved (a 3.10 process never reports a misleading `density: stale`); the shim declines the run with that name. On every interpreter."""

    import importlib
    from types import SimpleNamespace

    from cftuv import envelope_tick_domain as shim

    pin, tick_pin = _tick_pin_package()
    cost = importlib.import_module(f"{_TICK_PIN_PACKAGE}.cost")
    monkeypatch.setattr(pin, "python_supported", lambda: False)
    monkeypatch.setattr(pin, "certified", lambda: False)
    monkeypatch.setattr(pin, "read_source", _appended(pin, {"envelope_view_bytes.py": "\n\ndef _float_rows(rows):\n    return rows\n"}))
    monkeypatch.setattr(cost, "TEMPLATE_RECORD_FUNCTIONS", ((*cost.TEMPLATE_RECORD_FUNCTIONS[0][:2], "0" * 64), *cost.TEMPLATE_RECORD_FUNCTIONS[1:]))
    pin.refresh()
    assert tick_pin.verdict("cftuv") == ("unsupported_python",) and tick_pin.status("cftuv") == "unsupported_python"
    assert tick_pin.linked_verdict() == ((tick_pin.LINKED_OPERATION, "unsupported_python"),), "the combiner names the floor first too"
    assert shim._tick_pin(SimpleNamespace(tick_pin=tick_pin)) == f"{shim.TICK_PORT_STALE}: unsupported_python"
    monkeypatch.undo()
    pin.refresh()


def test_a_moved_tick_closure_is_named_by_the_runtime_pin(monkeypatch):
    """TICK_PIN_CLOSURE_V1: рантайм пина тика (`cftuv_native.tick_pin.status`, без расширения) - `available` на живых деревьях; помощник, до которого
    корень доходит лишь транзитивно, перепривязанный в файле, - файл назван; определение, до которого тик не доходит, - не сдвиг; вердикт снимается
    заново после `pin.refresh()`; под вердиктом всего эталона (`pin.certified`) хост проверяется всё равно."""

    pin, tick_pin = _tick_pin_package()
    if not pin.python_supported():
        _below_the_floor(pin, tick_pin)
    monkeypatch.setattr(pin, "certified", lambda: False)
    pin.refresh()
    assert tick_pin.status("cftuv") == "available"
    unreached = "\n\ndef _never_reached_by_the_tick():\n    return 0\n"
    monkeypatch.setattr(pin, "read_source", _appended(pin, {"materialize/parametric.py": unreached, "envelope_view_bytes.py": unreached}))
    pin.refresh()
    assert tick_pin.status("cftuv") == "available", "a definition the tick does not reach is not its reference"
    moved = {
        "envelope_view_bytes.py": "\n\ndef _float_rows(rows):\n    return rows\n",  # reached only through `encode_view` -> `_encode`
        "materialize/parametric.py": "\n\ndef _step_for(*args):\n    return None\n",
    }
    monkeypatch.setattr(pin, "read_source", _appended(pin, moved))
    assert tick_pin.status("cftuv") == "available", "the verdict is once per process"
    pin.refresh()
    assert tick_pin.status("cftuv") == "tick_domain.host: stale(envelope_view_bytes.py); tick_domain: stale(materialize/parametric.py)"
    monkeypatch.setattr(pin, "certified", lambda: True)  # PIN_REFERENCE_CERTIFIED_V1: the kernel tree is the build's; the host is always checked
    pin.refresh()
    assert tick_pin.status("cftuv") == "tick_domain.host: stale(envelope_view_bytes.py)"
    monkeypatch.undo()
    pin.refresh()


def test_the_operations_the_tick_links_are_the_crates_it_links():
    """TICK_PIN_LINKED_V1: `LINKED_CRATES` шима `tick_pin` - ровно крейты, которые `native/cftuv-tick` связывает (транзитивно, по `path`-зависимостям),
    и каждая операция, чей вердикт стоит за крейтом, спрашивается тиком (`LINKED_OPERATIONS`); новый крейт в тике без решения о его вердикте - здесь."""

    import re

    def linked(crate: str) -> set:
        manifest = (REPO_ROOT / "native" / crate / "Cargo.toml").read_text(encoding="utf-8")
        section = re.search(r"^\[dependencies\]\s*$(.*?)(?=^\[|\Z)", manifest, re.MULTILINE | re.DOTALL).group(1)
        return {match.group(1) for match in re.finditer(r'^(cftuv-[\w-]+)\s*=\s*\{[^}]*path\s*=\s*"\.\./([\w-]+)"', section, re.MULTILINE)}

    found, queue = set(), ["cftuv-tick"]
    while queue:
        for crate in linked(queue.pop()) - found:
            found.add(crate)
            queue.append(crate)
    _pin, tick_pin = _tick_pin_package()
    assert set(tick_pin.LINKED_CRATES) == found, f"the tick links {sorted(found)}"
    asked = {operation for operations in tick_pin.LINKED_CRATES.values() if not isinstance(operations, str) for operation in operations}
    assert asked == set(tick_pin.LINKED_OPERATIONS) and len(set(tick_pin.LINKED_OPERATIONS)) == len(tick_pin.LINKED_OPERATIONS)
    assert {"materialize_hot", "materialize_hot.shaped_tail", "materialize_hot.event_table", "materialize_hot.batch_handle", "materialize_w1", "clip",
            "coverage", "cost.template_record", "cost.resolve_alphas", "chain_station"} <= asked
    assert all(isinstance(why, str) and why for why in tick_pin.LINKED_CRATES.values() if isinstance(why, str))


def test_every_operation_the_tick_links_declines_the_tick_by_name(monkeypatch):
    """TICK_PIN_LINKED_V1 (M1): одна сдвинутая функция (либо файл) каждой таблицы операции, чей Rust связывает тик, - отказ прогона тика по имени
    этой операции (`UNSUPPORTED:TICK_PORT_STALE: <операция>: <статус>`, `envelope_tick_domain._tick_pin`), а не ответ прежним законом. Сдвиг - подмена
    живой функции (дайджест `pin.mirrored_digest`), чтения файла (`pin.read_source`) либо строки таблицы (дайджест `cost.oracle_digest` читается из
    файла модуля); дерево не трогается."""

    import importlib
    from types import SimpleNamespace

    from cftuv import envelope_tick_domain as shim

    pin, tick_pin = _tick_pin_package()
    if not pin.python_supported():
        _below_the_floor(pin, tick_pin)
    shims = {name: importlib.import_module(f"{_TICK_PIN_PACKAGE}.{name}") for name in ("materialize_hot_op", "materialize_w1_op", "effective_alpha_op", "cost", "chain_station_op")}
    monkeypatch.setattr(pin, "certified", lambda: False)
    monkeypatch.setattr(pin, "kernel_root", lambda: KERNEL_SOURCE / "cftuv_envelope")
    pin.refresh()
    stage = SimpleNamespace(tick_pin=tick_pin)
    assert shim._tick_pin(stage) == "", tick_pin.status(shim.__package__)

    def moved_function(*args, **kwargs):
        return "moved"

    def function(table):
        def move(patch):
            file, name, _digest = table[0]
            owner = importlib.import_module("cftuv_envelope." + file[: -len(".py")].replace("/", "."))
            *path, last = name.split(".")
            for part in path:
                owner = getattr(owner, part)
            patch.setattr(owner, last, moved_function)

        return move

    def file(name):
        return lambda patch: patch.setattr(pin, "read_source", _appended(pin, {name: "\n# moved\n"}))

    def row(module, table):
        return lambda patch: patch.setattr(module, table, ((*getattr(module, table)[0][:2], "0" * 64), *getattr(module, table)[1:]))

    hot, w1, alpha, cost, stations = (shims[name] for name in ("materialize_hot_op", "materialize_w1_op", "effective_alpha_op", "cost", "chain_station_op"))
    cases = [
        ("materialize_hot", file(next(iter(hot.APPROVED_PINS)))),
        ("materialize_hot", function(hot.SHAPE_FUNCTIONS)),
        ("materialize_hot.shaped_tail", function(hot.TAIL_FUNCTIONS)),
        ("materialize_hot.event_table", function(hot.EVENT_TABLE_FUNCTIONS)),
        ("materialize_hot.batch_handle", function(hot.HANDLE_FUNCTIONS)),
        ("materialize_w1", function(w1.SHAPE_FUNCTIONS)),
        ("materialize_w1.covered_regions", function(w1.COVERED_REGIONS_FUNCTIONS)),
        ("effective_alpha", function(alpha.SHAPE_FUNCTIONS)),
        ("cost.template_record", row(cost, "TEMPLATE_RECORD_FUNCTIONS")),
        ("cost.resolve_alphas", row(cost, "RESOLVE_ALPHAS_FUNCTIONS")),
        ("chain_station", file(next(iter(stations.APPROVED_PINS)))),
    ]
    operations = ("materialize_w1", "clip", "coverage", "effective_alpha", "skeleton", "density", "angular", "frame", "snap_embedding", "snapshot_check")
    cases += [(operation, file(pin.OPERATION_FILES[operation][0])) for operation in operations]
    assert {operation for operation, _move in cases} == set(tick_pin.LINKED_OPERATIONS)
    for operation, move in cases:
        with monkeypatch.context() as patch:
            move(patch)
            pin.refresh()
            declined = shim._tick_pin(stage)
            found = tick_pin.verdict(shim.__package__)
            assert found[0] == "stale" and operation in {name for name, _status in found[1]}, (operation, found)
            assert declined == f"{shim.TICK_PORT_STALE}: {tick_pin.status(shim.__package__)}" and f"{operation}: " in declined, declined
            assert shim.counter_of(declined) == "TICK_DOMAIN_DECLINED_UNSUPPORTED_TICK_PORT_STALE"
        pin.refresh()
    assert shim._tick_pin(stage) == ""


_CITED_SPAN = re.compile(r"`([^`]+)`")
_CITED_LEAD = re.compile(r"^([A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)*)")
_CITED_CALL = re.compile(r"([A-Za-z_][A-Za-z0-9_]*(?:\.[A-Za-z_][A-Za-z0-9_]*)*)\(")
_CITED_FILE = re.compile(r"^(?:cftuv/)?[\w/]+\.py::([\w.]+)$")


def _rust_comments(path: Path):
    """`(line, text)` of the comment blocks of a Rust file: consecutive comment lines joined (a citation may wrap)."""

    block, start = [], None
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        at = line.find("//")
        if at >= 0 and line[:at].count('"') % 2 == 0:
            start = number if start is None else start
            block.append(line[at:].lstrip("/!").strip())
            if line[:at].strip():
                yield start, " ".join(block)
                block, start = [], None
        elif block:
            yield start, " ".join(block)
            block, start = [], None
    if block:
        yield start, " ".join(block)


def _python_definitions() -> dict:
    """`{name: [(tree, file, module, qualified)]}` of the top-level definitions and the methods (`Class.method`) of the kernel and the add-on."""

    found: dict = {}
    for tree, root in (("kernel", KERNEL_SOURCE / "cftuv_envelope"), ("host", HOST_PACKAGE)):
        for path in sorted(root.rglob("*.py")):
            file = path.relative_to(root).as_posix()
            module = file[: -len(".py")].replace("/", ".").removesuffix(".__init__")
            for node in _parse(path).body:
                if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.ClassDef)):
                    found.setdefault(node.name, []).append((tree, file, module, node.name))
                    for item in node.body if isinstance(node, ast.ClassDef) else ():
                        if isinstance(item, (ast.FunctionDef, ast.AsyncFunctionDef)):
                            found.setdefault(f"{node.name}.{item.name}", []).append((tree, file, module, f"{node.name}.{item.name}"))
    return found


def _cited_definitions(definitions: dict, cited: str) -> list:
    """The Python definitions a citation names: the name itself (`_assemble`, `Class.method`), else `module.name` by the module's dotted tail
    (`domain._covered_regions`, `wavefront.conveyor.conveyor_coverage`); nothing - not a Python definition (a field, a Rust item)."""

    if cited in definitions:
        return definitions[cited]
    parts = cited.split(".")
    for cut in range(1, len(parts)):
        qualifier, name = ".".join(parts[:cut]), ".".join(parts[cut:])
        rows = [row for row in definitions.get(name, []) if row[2] == qualifier or row[2].endswith("." + qualifier)]
        if rows:
            return rows
    return []


def test_every_python_name_the_drag_tick_cites_is_pinned():
    """TICK_PIN_CITATIONS_V1 (M2): каждое имя Python, которое комментарий `native/cftuv-tick/src` цитирует в обратных кавычках (`name`, `module.name`,
    `Class.method`, `name(...)`, `file.py::name`) и которое называет определение ядра либо аддона, закреплено: в замыкании тика (`KERNEL_CLOSURE`,
    `HOST_CLOSURE`; метод - и как член своего класса), в файле, который операция, связанная тиком, закрепляет целиком, в таблице функций такой
    операции - либо названо в `UNPINNED_CITATIONS` шима `tick_pin` с причиной в одну строку. Новая цитата без пина валит CI; запись списка, которую
    крейт больше не цитирует, - тоже."""

    import importlib

    pin, tick_pin = _tick_pin_package()
    host, kernel = tick_pin.walks("cftuv")
    pinned = {("kernel", file, name) for file, name in kernel.names()} | {("host", file, name) for file, name in host.names()}
    whole = tick_pin.linked_files()
    tables = set()
    for shim, names in (("materialize_hot_op", ("SHAPE_FUNCTIONS", "TAIL_FUNCTIONS", "EVENT_TABLE_FUNCTIONS", "HANDLE_FUNCTIONS")),
                        ("materialize_w1_op", ("SHAPE_FUNCTIONS", "COVERED_REGIONS_FUNCTIONS")), ("effective_alpha_op", ("SHAPE_FUNCTIONS",))):
        module = importlib.import_module(f"{_TICK_PIN_PACKAGE}.{shim}")
        tables |= {("kernel", row[0], row[1]) for name in names for row in getattr(module, name)}
    cost = importlib.import_module(f"{_TICK_PIN_PACKAGE}.cost")
    tables |= {("kernel", module.replace(".", "/") + ".py", name) for module, name, _digest in (*cost.TEMPLATE_RECORD_FUNCTIONS, *cost.RESOLVE_ALPHAS_FUNCTIONS)}

    def held(row) -> bool:
        tree, file, _module, qualified = row
        owners = [qualified.split(".")[0], qualified]
        return (tree == "kernel" and file in whole) or any((tree, file, owner) in pinned | tables for owner in owners)

    definitions = _python_definitions()
    cited: dict = {}
    drag = [REPO_ROOT / "native" / "cftuv-python" / "src" / name for name in tick_pin.DRAG_RUST_FILES]  # DRAG-FULL: the frame's Rust beyond the crate
    assert all(path.is_file() for path in drag), [path.name for path in drag if not path.is_file()]
    for path in [*sorted((REPO_ROOT / "native" / "cftuv-tick" / "src").glob("*.rs")), *drag]:
        for line, text in _rust_comments(path):
            for span in _CITED_SPAN.findall(text):
                span = span.strip()
                named = _CITED_FILE.match(span)
                names = {named.group(1)} if named else set() if "::" in span else {*_CITED_CALL.findall(span), *_CITED_LEAD.findall(span)}
                for name in names:
                    rows = _cited_definitions(definitions, name)
                    if rows:
                        cited.setdefault(name, (rows, []))[1].append(f"{path.name}:{line}")
    unpinned = {name: sites for name, (rows, sites) in cited.items() if not any(held(row) for row in rows)}
    allowed = tick_pin.UNPINNED_CITATIONS
    missing = {name: sites for name, sites in unpinned.items() if name not in allowed}
    assert not missing, "крейт тика цитирует имя Python вне его пина (корень в `KERNEL_ROOTS`/`HOST_ROOTS` либо строка `UNPINNED_CITATIONS` с причиной):\n" + "\n".join(
        f"{name} ({', '.join(sorted(set(sites))[:3])}): {[f'{row[1]}:{row[3]}' for row in cited[name][0]][:3]}" for name, sites in sorted(missing.items())
    )
    assert set(allowed) <= set(unpinned), f"stale entries of UNPINNED_CITATIONS (pinned or no longer cited): {sorted(set(allowed) - set(unpinned))}"
    assert all(isinstance(why, str) and why.strip() and "\n" not in why for why in allowed.values())
    assert len(cited) > 150, "the scan finds the citations of the crate (a broken scan would pass vacuously)"


def test_the_tick_pin_does_not_depend_on_the_add_on_package_name():
    """TICK_PIN_PACKAGE_FREE_V1 (m3): аддон, установленный под другим именем пакета (`bl_ext.<репозиторий>.cftuv`), даёт те же дайджесты замыкания
    хоста (файлы по пути в дереве, текст без живых значений), и шим тика под этим именем спрашивает пин своим `__package__` и получает `available`, а
    не вечный `TICK_PORT_STALE` (ниже порога портов - тот же названный порог, что под `cftuv`)."""

    import importlib
    import types
    from types import SimpleNamespace

    pin, tick_pin = _tick_pin_package()
    alias = "_cftuv_installed_under_another_name"
    package = types.ModuleType(alias)
    package.__path__ = [str(HOST_PACKAGE)]
    sys.modules[alias] = package
    try:
        renamed = importlib.import_module(f"{alias}.envelope_tick_domain")
        assert renamed.__package__ == alias
        assert tick_pin.closure_digests(alias)[0] == tick_pin.closure_digests("cftuv")[0] == tick_pin.HOST_CLOSURE
        pin.refresh()
        expected = "" if pin.python_supported() else f"{renamed.TICK_PORT_STALE}: unsupported_python"  # below the floor: the floor, by name
        assert renamed._tick_pin(SimpleNamespace(tick_pin=tick_pin)) == expected, tick_pin.status(alias)
    finally:
        for name in [name for name in sys.modules if name == alias or name.startswith(alias + ".")]:
            sys.modules.pop(name, None)
        pin.refresh()


#: STATION_FLOWS_NATIVE_V1: the functions of `stations.py` that `cftuv-mesh/src/flows.rs` and `cftuv-python/src/station_flows.rs` port, at the digest
#: (`pin.mirrored_digest`, MIRRORED_READS_V1) of the source the port was written against. There is no run-time table: this check is the stale guard.
STATION_FLOWS_PORTED = (
    ("materialize/stations.py", "_flow_tables", "986ab05d49fa966636e2b67e784825ce3dcf304fd673f575b5ff2c3853402f48"),
    ("materialize/stations.py", "_planned_flows", "6f03697261703972ccf5d619ae4ec380eaef6b98079bcd1f852a9f8a0fc53a3f"),
    ("materialize/stations.py", "_use_order", "d0056a03c4d650d91452cb5e787aff428daedd3f0961e73536fdb98c5b1eb916"),
    ("materialize/stations.py", "_order_or_reason", "f49b143b61e5bd33a99e1e6604d3588ff8c5ad05a46b6909ccb8027ad8b7fcde"),
    ("materialize/stations.py", "_pair_index", "eec36f88f085ac54620b503038c8dee1a07bfa81e413d92b430c7f2b5358a190"),
    ("materialize/stations.py", "_use_steps", "eec24492723c30e9eaa9df39e7e9a068668fb16dba3593f42843628a7086ee1a"),
    ("materialize/stations.py", "_use_runs_built", "ebfb4ce6ba02fc08fc5bfd9731bd8f98fee279e72f772cdd5bade1b766852601"),
    ("materialize/stations.py", "length_squared_g", "c3ab880735641f1e052cb24d811a9cc467f6b9649b7b8e40616ff794e57718bf"),
)


def test_station_flows_reference_is_the_ported_one():
    """STATION_FLOWS_NATIVE_V1: правка эталона, который перенесён в Rust (`_flow_tables` и то, что он зовёт), идёт в одном изменении с портом и с этой
    таблицей (Rust-сессия); без колеса — дайджесты исходников живого ядра. Тексты записей (`OPENING_FRAME_SUFFIX`, `SKIP_USE_*`) шим передаёт живыми."""

    drift = [f"{file}:{name}" for file, name, wanted in STATION_FLOWS_PORTED if _live_source_digest(file, name) != wanted]
    assert not drift, "эталон потоков станций изменён мимо порта (cftuv-mesh/src/flows.rs, cftuv-python/src/station_flows.rs):\n" + "\n".join(drift)


def _pin_package():
    """`cftuv_native.pin` и `density_pin` пакетом без `__init__` (без расширения): рантайм пина проверяется в чистом клоне."""

    import importlib
    import types

    name = "_cftuv_native_contract_parity"
    package = types.ModuleType(name)
    package.__path__ = [str(REPO_ROOT / "native" / "cftuv-python" / "python" / "cftuv_native")]
    sys.modules[name] = package
    for child in ("pin", "density_pin"):
        sys.modules.pop(f"{name}.{child}", None)
    return importlib.import_module(f"{name}.pin"), importlib.import_module(f"{name}.density_pin")


def test_a_moved_reference_of_a_rust_product_stage_is_reported_and_never_refused_at_runtime(monkeypatch):
    """CONTRACT_PARITY_V1: дрейф эталона стадии-продукта — не отказ продукта (стадия `available`, дрейф назван в `native_status()`); там, где Python ещё в продукте, —
    прежний именованный `NativePortStale`; структурное изменение классов, из которых Rust строит ответ, — отказ и у стадии-продукта."""

    pin, density_pin = _pin_package()
    original = pin.read_source

    def reading(root, file):
        found = original(root, file)
        return found if file not in ("materialize/clip_cells.py", "planar_metric.py") or found is None else found + b"\n# the reference moved\n"

    monkeypatch.setattr(pin, "kernel_root", lambda: KERNEL_SOURCE / "cftuv_envelope")
    monkeypatch.setattr(pin, "python_supported", lambda: True)  # the host suite also runs on 3.10: the floor of the ports is not what is under test
    monkeypatch.setattr(pin, "read_source", reading)
    monkeypatch.setattr(density_pin, "runtime_stale", lambda: ())
    pin.refresh()
    pin.require("clip")
    assert pin.status("clip") == "available"
    assert pin.reference_drift() == {"clip": ("materialize/clip_cells.py",)}
    status = pin.native_status()
    assert status["clip"] == "available" and status[pin.REFERENCE_DRIFT_KEY] == "clip: materialize/clip_cells.py"
    with pytest.raises(pin.NativePortStale, match="planar_metric.py"):
        pin.require("frame")
    assert status["frame"] == "stale(planar_metric.py)"

    pin.check_mirrored_functions("effective_alpha", (("reference/metric.py", "_product is the function the Rust code mirrors", False),))
    assert pin.drift("effective_alpha") == ("reference/metric.py (_product is the function the Rust code mirrors)",)
    with pytest.raises(pin.NativePortStale, match="frame_rung"):
        pin.check_mirrored_functions("frame", (("planar_metric.py", "frame_rung", False),))
    with pytest.raises(pin.NativePortStale, match="slots"):
        pin.check_shapes((("wavefront/skeleton.py", "slots", False),))

    monkeypatch.setattr(density_pin, "runtime_stale", lambda: ("mpmath:version", "reference/common.py:stable_id (live)", "ids.py:EnvelopeSpecId (shape)"))
    assert pin.verdict("density") == ("stale", ("ids.py:EnvelopeSpecId (shape)",)), "a class shape the Rust side builds from still refuses"
    assert set(pin.drift("density")) >= {"mpmath:version", "reference/common.py:stable_id (live)"}
    monkeypatch.setattr(density_pin, "runtime_stale", lambda: ("mpmath:version",))
    pin.require("density")
    monkeypatch.undo()
    pin.refresh()


def test_density_is_rust_only_and_its_narrow_closure_stays_at_the_pin():
    """Density закреплён целиком и по общей узкой зависимости; radical_v2 остаётся самостоятельным кандидатом."""

    import importlib.util

    assert "density" in RUST_ONLY_OPERATIONS and "radical_v2" not in RUST_ONLY_OPERATIONS
    path = REPO_ROOT / "native/cftuv-python/python/cftuv_native/density_pin.py"
    spec = importlib.util.spec_from_file_location("_density_promotion_pin", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.stale_sources(KERNEL_SOURCE / "cftuv_envelope") == ()
    assert module.expected_closure_digest() == _load_native_pin().DENSITY_CLOSURE_DIGEST


def test_python_sources_of_rust_only_stages_stay_at_their_pin():
    """Python-файлы стадий из `RUST_ONLY_OPERATIONS` побитово равны закреплению (`cftuv_native/pin.py`); исчезнувший файл — тоже дрейф."""

    import hashlib

    pin = _load_native_pin()
    root = KERNEL_SOURCE / "cftuv_envelope"
    drift = []
    for operation in RUST_ONLY_OPERATIONS:
        for name in pin.OPERATION_FILES[operation]:
            path = root / name
            found = hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest() if path.exists() else None
            if found != pin.PINS[name]:
                drift.append(f"{operation}: {name}" + ("" if path.exists() else " (missing)"))
    assert not drift, (
        "стадия переведена на Rust, а её Python-эталон изменён мимо закрепления:\n"
        + "\n".join(drift)
        + "\n\nЗакон этой стадии меняется в Rust: правка Python-файла идёт вместе с портом и новым закреплением "
        "(`python -m cftuv_native.pin`) от Rust-сессии, в одном изменении."
    )


def test_a_dispatch_hook_in_a_pinned_oracle_file_comes_with_its_new_pin():
    """Диспетчер в закреплённом файле эталона делает порт `stale`, пока закрепление (`python -m cftuv_native.pin`) не перевыпущено.

    Диспетчер покрытия стоит в НЕзакреплённых файлах (`conveyor.py`, `step.py`); диспетчер резки — в `cut_domain` закреплённого `materialize/clip.py`
    (`run_clip(backend.clip_compute, ...)`, без подмены имён при запуске). Правка закреплённого файла допустима только вместе с новым закреплением
    в том же слиянии: тогда дайджест файла равен записи `PINS`, и этот тест зелёный; иначе он называет файл (резка названа `stale(materialize/clip.py)`).
    """

    import hashlib

    pin = _load_native_pin()
    pinned = {name for files in pin.OPERATION_FILES.values() for name in files}
    root = KERNEL_SOURCE / "cftuv_envelope"
    stale = []
    for name in sorted(pinned):
        path = root / name
        if path.exists() and _dispatch_hooks(_parse(path)):
            digest = hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest()
            if digest != pin.PINS[name]:
                stale.append(name)
    assert not stale, (
        "диспетчер бэкенда вписан в закреплённый файл эталона без нового закрепления: "
        + ", ".join(stale)
        + "\n\nПеревыпустите закрепления (`python -m cftuv_native.pin`) вместе с правкой либо переставьте диспетчер в незакреплённый файл."
    )


# --------------------------------------------------------------------------
# 13. Установщики подменяют каталог, а не стирают установленное
# --------------------------------------------------------------------------
# Прежний `Deploy` стирал старую копию аддона целиком и копировал новую. Когда воркеры пула открытого Blender держали .pyc ядра,
# стирание обрывалось на середине: штамп установки исчезал, аддон оставался наполовину стёртым. Теперь новая копия собирается и
# сверяется в стороне, занятые файлы называются ДО подмены, а старый каталог уходит одним переименованием
# (`tools/install_common.ps1`). Правило держит форму: оба установщика зовут `Get-LockedFiles` и `Install-Directories` и не стирают
# целевой каталог напрямую.

_INSTALLERS = ("install_to_blender.ps1", "install_native_to_blender.ps1")


def test_the_installers_swap_directories_and_never_erase_the_installed_copy_first():
    problems: list[str] = []
    for name in _INSTALLERS:
        text = (TOOLS / name).read_text(encoding="utf-8")
        for required in ("install_common.ps1", "Get-LockedFiles", "Install-Directories"):
            if required not in text:
                problems.append(f"tools/{name}: нет {required}")
        for forbidden in ("Remove-Item -Recurse -Force $target", "Remove-Item -Recurse -Force $packageTarget"):
            if forbidden in text:
                problems.append(f"tools/{name}: стирает установленное напрямую ({forbidden})")
    common = (TOOLS / "install_common.ps1").read_text(encoding="utf-8")
    for required in ("Directory]::Move", "function Undo-Install", "function Commit-Install"):
        if required not in common:
            problems.append(f"tools/install_common.ps1: нет {required}")
    assert not problems, "установщик теряет прежнюю установку при сбое:\n" + "\n".join(problems)


# --------------------------------------------------------------------------
# 14. Каждое стороннее имя, которое импортируют код и тесты, объявлено для CI
# --------------------------------------------------------------------------
# Прежний CI ставил `pytest sympy` и месяцами падал на сборе двумя `ModuleNotFoundError: numpy`: `cftuv/envelope_width_certificate.py`
# импортирует numpy (в Blender он есть), а список зависимостей workflow об этом не знал. Единственное место версий —
# `tests/requirements.txt`; здесь держится, что (1) любое стороннее имя из `cftuv/`, `tests/`, `tools/`, `kernel/` в нём названо или
# отнесено к тому, что даёт Blender, (2) чистое ядро по-прежнему просит только sympy, (3) workflow ставят именно этот файл,
# (4) матрица Python покрывает и заявленный пол (`kernel/pyproject.toml`), и интерпретатор Blender (3.11, на нём собирается нативное колесо).

#: Даёт сам Blender (4.5: CPython 3.11.11, numpy 1.26.4); в CI заменяется заглушками `tests/conftest.py`.
_BLENDER_PROVIDED = frozenset({"bpy", "bmesh", "mathutils", "gpu", "gpu_extras", "bpy_extras", "addon_utils", "blf"})
#: Нативное расширение собирается отдельно (`native/`), не из PyPI; host-тесты пропускают его по названному статусу `unavailable`.
_NATIVE_EXTENSION = frozenset({"cftuv_native"})
#: Зависимость, которая приходит вместе с объявленной (`sympy` тянет `mpmath`).
_BROUGHT_BY = {"mpmath": "sympy"}
_CI_REQUIREMENTS = TESTS / "requirements.txt"
_CI_WORKFLOWS = REPO_ROOT / ".github" / "workflows"


def _declared_requirements() -> set[str]:
    names: set[str] = set()
    for line in _CI_REQUIREMENTS.read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].strip()
        if line:
            names.add(re.split(r"[=<>!~\[;\s]", line, maxsplit=1)[0].lower().replace("-", "_"))
    return names


def _third_party_imports(folders) -> dict[str, set[str]]:
    """`{стороннее имя: {файлы, что его импортируют}}`: не стандартная библиотека и не модуль, лежащий в самих деревьях проекта."""

    files = [path for folder in folders for path in _python_files(folder)]
    own = {path.stem for path in files} | {path.parent.name for path in files} | {"cftuv", "cftuv_envelope", "research"}
    found: dict[str, set[str]] = {}
    for path in files:
        for node in ast.walk(_parse(path)):
            if isinstance(node, ast.Import):
                roots = [alias.name.split(".")[0] for alias in node.names]
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                roots = [node.module.split(".")[0]]
            else:
                continue
            for root in roots:
                if root not in sys.stdlib_module_names and root not in own:
                    found.setdefault(root, set()).add(_relative(path))
    return found


def test_every_third_party_import_is_declared_for_ci():
    declared = _declared_requirements()
    known = declared | _BLENDER_PROVIDED | _NATIVE_EXTENSION | {name for name, parent in _BROUGHT_BY.items() if parent in declared}
    found = _third_party_imports([HOST_PACKAGE, TESTS, TOOLS, KERNEL_SOURCE, REPO_ROOT / "kernel" / "tests", REPO_ROOT / "kernel" / "tools"])
    # The UV package ships in this checkout. Only its guarded host adapter imports it.
    assert found.pop("scaffold_core", set()) == {"cftuv/envelope_wall_cut.py"}
    missing = {name: sorted(files)[:3] for name, files in found.items() if name not in known}

    assert not missing, (
        "CI_DEPENDENCY_UNDECLARED: стороннее имя импортируется, а в tests/requirements.txt его нет "
        f"(workflow его не поставит, и сбор тестов упадёт ModuleNotFoundError): {missing}"
    )
    assert {"numpy", "sympy", "pytest"} <= declared, "tests/requirements.txt потерял зависимость, которую импортирует хост"


def test_scaffold_is_in_tree_and_confined_to_the_guarded_host_loader():
    from importlib.util import find_spec

    package = REPO_ROOT / "scaffold" / "scaffold_core"
    assert Path(find_spec("scaffold_core").origin).resolve() == package / "__init__.py"
    assert (package / "pipeline" / "quilt_plan.py").is_file()
    tree = _parse(HOST_PACKAGE / "envelope_wall_cut.py")
    loader, = (node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "_scaffold")
    guarded, = (node for node in loader.body if isinstance(node, ast.Try))
    assert any(isinstance(h.type, ast.Name) and h.type.id == "ImportError" for h in guarded.handlers)
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            assert all(alias.name.split(".")[0] != "scaffold_core" for alias in node.names)
        if isinstance(node, ast.ImportFrom) and (node.module or "").split(".")[0] == "scaffold_core":
            assert node in guarded.body


def test_the_pure_kernel_asks_for_nothing_but_sympy():
    kernel = set(_third_party_imports([KERNEL_SOURCE]))
    extra = kernel - {"sympy", "mpmath"} - _NATIVE_EXTENSION

    assert not extra, (
        f"чистое ядро (kernel/src) потребовало стороннее имя сверх sympy: {sorted(extra)}; "
        "оно ставится колесом `cftuv-envelope-core` с одной зависимостью, и CI-ветка 3.10 его не получит"
    )


def test_the_host_workflows_install_the_declared_requirements():
    for name in ("host-suite.yml", "envelope-kernel.yml"):
        text = (_CI_WORKFLOWS / name).read_text(encoding="utf-8")
        assert "-r tests/requirements.txt" in text, f"{name}: host-тесты запускаются без tests/requirements.txt: зависимости разойдутся с набором"
        assert "sympy==" not in text and "numpy==" not in text, f"{name}: версия зависимости прибита в workflow, а не в tests/requirements.txt"


def _top_level_env(text: str) -> dict:
    """The workflow-level `env:` block (the lines indented by two spaces right under a column-0 `env:`)."""

    found, inside = {}, False
    for line in text.splitlines():
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        if not line.startswith(" "):
            inside = line.rstrip() == "env:"
            continue
        if inside and line.startswith("  ") and not line.startswith("   ") and ":" in line:
            key, _, value = line.strip().partition(":")
            found[key] = value.strip()
    return found


def test_ci_runs_the_strict_test_tier():
    """TEST_TIERS_V1: a local run is the product tier, every CI workflow that runs pytest pins the STRICT tier at the workflow level
    (the canonicity audit and the second closure pass of kernel/tests/conftest.py), and no step takes it back."""

    workflows = sorted(_CI_WORKFLOWS.glob("*.yml"))
    running = [path for path in workflows if "pytest" in path.read_text(encoding="utf-8")]
    assert {path.name for path in running} >= {"envelope-kernel.yml", "native.yml", "host-suite.yml"}
    for path in running:
        text = path.read_text(encoding="utf-8")
        assert _top_level_env(text).get("CFTUV_STRICT_TESTS") == '"1"', f"{path.name}: the workflow-level env does not pin CFTUV_STRICT_TESTS: \"1\" (TEST_TIERS_V1)"
        settings = re.findall(r"CFTUV_STRICT_TESTS\s*[:=]\s*(\S+)", text)
        assert settings == ['"1"'], f"{path.name}: CFTUV_STRICT_TESTS is set more than once or to another value: {settings}"
        assert not re.search(r"env\s+(-i\b|-u\s+CFTUV_STRICT_TESTS|--ignore-environment)", text), f"{path.name}: a step runs the tests without the tier's environment"
        for switch in ("CFTUV_CANONICAL_AUDIT", "CFTUV_SYMBOLIC_REPLAY_CHECK"):
            assert not re.search(rf"{switch}\s*[:=]\s*\"?0", text), f"{path.name}: a step switches {switch} off under the strict tier"
    conftest = (REPO_ROOT / "kernel" / "tests" / "conftest.py").read_text(encoding="utf-8")
    assert "tier_switches()" in conftest and "set_canonical_audit(_AUDIT)" in conftest, "kernel/tests/conftest.py no longer takes its switches from the tier"


def test_the_python_matrix_covers_the_declared_floor_and_the_blender_interpreter():
    floor = re.search(r'requires-python\s*=\s*">=(\d+\.\d+)"', (REPO_ROOT / "kernel" / "pyproject.toml").read_text(encoding="utf-8"))
    assert floor is not None, "kernel/pyproject.toml без requires-python"
    for name in ("host-suite.yml", "envelope-kernel.yml"):
        text = (_CI_WORKFLOWS / name).read_text(encoding="utf-8")
        lines = [line for line in text.splitlines() if "python-version:" in line]
        versions = {version for line in lines for version in re.findall(r'"(3\.\d+)"', line)}
        assert floor.group(1) in versions, f"{name}: нет ветки на заявленном полу Python {floor.group(1)}: {sorted(versions)}"
        assert "3.11" in versions, f"{name}: нет ветки на CPython 3.11 (Blender 4.5, нативное колесо `abi3-py311`): {sorted(versions)}"


def _portable_ast_dump(node) -> str:
    """`ast.dump` без пустых полей: одинаков на 3.10–3.13 (3.12 добавил `type_params=[]`, 3.13 перестал печатать пустые поля)."""

    if isinstance(node, ast.AST):
        parts = []
        for name in node._fields:
            value = getattr(node, name, None)
            if value is None or (isinstance(value, list) and not value):
                continue
            parts.append(f"{name}={_portable_ast_dump(value)}")
        return f"{type(node).__name__}({', '.join(parts)})"
    if isinstance(node, list):
        return "[" + ", ".join(_portable_ast_dump(item) for item in node) + "]"
    return repr(node)


# B1_HOST_DISPATCH_V1: выбор исполнителя не становится законом памяти сертификатов.
def test_embedding_hook_preserves_the_value_memo_and_frozen_python_leaf():
    import copy
    import hashlib

    tree = _parse(KERNEL_SOURCE / "cftuv_envelope" / "_embedding.py")
    node = copy.deepcopy(next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "build_source_snap_embedding_certificate"))
    calls = [n for n in ast.walk(node) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and isinstance(n.func.value, ast.Name) and n.func.value.id == "backend"]
    assert [n.func.attr for n in calls].count("embedding_compute") == 3
    assert [n.func.attr for n in calls].count("note_embedding_cache_hit") == 1

    class OriginalMemo(ast.NodeTransformer):
        def visit_ImportFrom(self, n):
            return None if n.level == 1 and n.module is None and [a.name for a in n.names] == ["backend"] else n

        def visit_Expr(self, n):
            if isinstance(n.value, ast.Call) and isinstance(n.value.func, ast.Attribute) and n.value.func.attr == "note_embedding_cache_hit":
                return None
            return self.generic_visit(n)

        def visit_Call(self, n):
            if isinstance(n.func, ast.Attribute) and isinstance(n.func.value, ast.Name) and n.func.value.id == "backend" and n.func.attr == "embedding_compute":
                n.func = ast.Name(id="_compute_source_snap_embedding_certificate", ctx=ast.Load())
            return self.generic_visit(n)

    original = OriginalMemo().visit(node)
    # дайджест обёртки до хука (a9744e54), снятый на 3.10, 3.11 и 3.13 одинаково
    assert hashlib.sha256(_portable_ast_dump(original).encode()).hexdigest() == "29107da47955c0e78171a6f214b2525dc1067c33d142ec0bb16e160707b24a9a", "B1 changed memo value/code key, normalization, lock, LRU, or returned identity"
    dispatcher = _parse(KERNEL_SOURCE / "cftuv_envelope" / "backend.py")
    required = next(n for n in dispatcher.body if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "_REQUIRED" for t in n.targets))
    assert "snap_embedding_certificate" not in ast.dump(required), "B1 must not disable the older three-operation wheel"
    assert "snap_embedding" in RUST_ONLY_OPERATIONS, "EMBEDDING_NATIVE_DEFAULT_V1: the certificate stage is Rust-only after the strict field A/B and parity"


# EFFECTIVE_ALPHA_NATIVE_V1: the pair step of the resolver is chosen at ONE call, and choosing it is not a law of the pair.
def test_effective_alpha_hook_is_one_call_and_the_function_without_it_is_the_oracle_s_own():
    import copy
    import hashlib

    boundary_tree = _parse(KERNEL_SOURCE / "cftuv_envelope" / "reference" / "boundary.py")
    node = copy.deepcopy(next(n for n in boundary_tree.body if isinstance(n, ast.FunctionDef) and n.name == "_contact_candidates"))
    hooks = [
        n for n in ast.walk(node)
        if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and isinstance(n.func.value, ast.Name) and n.func.value.id == "kernel_backend" and n.func.attr == "effective_alpha_compute"
    ]
    assert len(hooks) == 1 and isinstance(hooks[0].args[0], ast.Name) and hooks[0].args[0].id == "_native_contacts", "the oracle is the first argument of the dispatcher"
    everywhere = [
        path for path in (KERNEL_SOURCE / "cftuv_envelope").rglob("*.py")
        if "effective_alpha_compute(" in path.read_text(encoding="utf-8") and path.name not in ("backend.py",)
    ]
    assert [path.name for path in everywhere] == ["boundary.py"], "the dispatcher is called from the pair function and nowhere else"

    class Original(ast.NodeTransformer):
        def visit_Call(self, n):
            if n is hooks[0]:
                return ast.Call(func=n.args[0], args=n.args[1:], keywords=n.keywords)
            return self.generic_visit(n)

    # the digest of `_contact_candidates` before the hook (08e8ab67), taken the same way on 3.10, 3.11 and 3.13
    original = Original().visit(node)
    assert hashlib.sha256(_portable_ast_dump(original).encode()).hexdigest() == "65ba820c5e3c5864a687af55bceeee1b6eb3de2032230d186cd3a760de51c9ae", (
        "the pair function changed besides the dispatcher call: counts, the refusal route or the SHADOW comparison are part of what the port mirrors (`_native_contacts` is checked in the shim)"
    )
    dispatcher = _parse(KERNEL_SOURCE / "cftuv_envelope" / "backend.py")
    required = next(n for n in dispatcher.body if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "_REQUIRED" for t in n.targets))
    assert "effective_alpha_contacts" not in ast.dump(required), "the fifth stage must not disable an older wheel that lacks it"


# --------------------------------------------------------------------------
# Главный переключатель бэкенда ядра: одно именованное умолчание, стадии без своих
# --------------------------------------------------------------------------

#: Имена параметров, полей и свойств сцены, которыми хост заказывает бэкенд ядра.
_BACKEND_NAMES = frozenset({"backend", "kernel_backend", "backend_id", "skeleton_backend", "embedding_backend", "density_backend", "angular_backend"})
#: Постадийные параметры имеют None: stage_orders выводит их из master (ANGULAR тоже, ANGULAR_NATIVE_BY_DEFAULT_V1).
_BACKEND_STAGE_NAMES = frozenset({"skeleton_backend", "embedding_backend", "density_backend", "angular_backend"})
_BACKEND_MASTER_DEFAULTS = frozenset({"DEFAULT_KERNEL_BACKEND", "None"})


def _backend_defaults(tree: ast.Module, file: str) -> list:
    """`[(файл, имя, текст умолчания)]` по параметрам функций, полям записей и свойствам сцены (`kernel_backend: EnumProperty(..., default=...)`)."""

    found: list = []
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            arguments = node.args
            positional = [*arguments.posonlyargs, *arguments.args]
            pairs = list(zip(positional[len(positional) - len(arguments.defaults) :], arguments.defaults))
            pairs += [(arg, default) for arg, default in zip(arguments.kwonlyargs, arguments.kw_defaults) if default is not None]
            found += [(file, arg.arg, ast.unparse(default)) for arg, default in pairs if arg.arg in _BACKEND_NAMES]
        elif isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name) and node.target.id in _BACKEND_NAMES:
            value = node.value
            if value is None and isinstance(node.annotation, ast.Call):
                value = next((item.value for item in node.annotation.keywords if item.arg == "default"), None)
            if value is not None:
                if isinstance(value, ast.Call) and isinstance(value.func, ast.Name) and value.func.id == "field":
                    value = next((item.value for item in value.keywords if item.arg == "default"), value)
                found.append((file, node.target.id, ast.unparse(value)))
    return found


def _backend_violations(tree: ast.Module, file: str) -> list:
    """Умолчание не из единственного места либо имя бэкенда литералом в вызове: `[(файл, имя, что нашли)]`."""

    bad = [
        item
        for item in _backend_defaults(tree, file)
        if item[2] not in (frozenset({"None"}) if item[1] in _BACKEND_STAGE_NAMES else _BACKEND_MASTER_DEFAULTS)
    ]
    bad += [
        (file, node.arg, f"literal {node.value.value!r} at line {node.lineno}")
        for node in ast.walk(tree)
        if isinstance(node, ast.keyword)
        and node.arg in _BACKEND_NAMES
        and isinstance(node.value, ast.Constant)
        and isinstance(node.value.value, str)
    ]
    return bad


#: Места проводки, которые правило обязано видеть: прогон, задача пула, запись живой ширины, свойство сцены, ключи кэшей и постадийные порядки API.
_BACKEND_WIRING_SITES = (
    ("envelope_kernel_backend.py", "backend"),
    ("envelope_production_export.py", "kernel_backend"),
    ("envelope_production_scan.py", "backend"),  # `_RunInputsV1.backend` (PRODUCTION_EXPORT_SPLIT_V1)
    ("envelope_production_task.py", "backend"),  # `produce_domain`, `prepare_for_production_recorded`
    ("envelope_domain_pool.py", "backend"),
    ("envelope_width_live.py", "kernel_backend"),
    ("envelope_production_operator.py", "kernel_backend"),
    ("envelope_content_key.py", "backend"),
    ("envelope_content_key.py", "backend_id"),
    ("envelope_kernel_backend.py", "skeleton_backend"),
    ("envelope_production_export.py", "skeleton_backend"),
    ("envelope_domain_pool.py", "skeleton_backend"),
    ("envelope_queue_export.py", "skeleton_backend"),
    ("envelope_width_live.py", "skeleton_backend"),
    ("envelope_width_live.py", "embedding_backend"),
    ("envelope_content_key.py", "skeleton_backend"),
    ("envelope_kernel_backend.py", "embedding_backend"),
    ("envelope_kernel_backend.py", "angular_backend"),
    ("envelope_production_export.py", "embedding_backend"),
    ("envelope_domain_pool.py", "embedding_backend"),
    ("envelope_content_key.py", "embedding_backend"),
)


def test_every_backend_default_of_the_host_is_the_one_named_constant():
    """Умолчание бэкенда названо ОДНИМ местом — главным переключателем `DEFAULT_KERNEL_BACKEND`; у стадии умолчания нет.

    Литерал `"PYTHON"`/`"NATIVE"` в умолчании параметра, поля либо свойства сцены — дефект: прогон, задача пула, запись живой ширины и настройка сцены разошлись бы молча.
    `backend_id` без значения — `None` (идентичность берётся у умолчания). Порядок стадии (`skeleton_backend`, `embedding_backend`) без слова — `None`, то есть «как главный
    переключатель» (`stage_orders`): прогон с `kernel_backend="PYTHON"` без слов о стадиях считает эталон на ВСЕХ стадиях. Литерал имени бэкенда в вызове на продуктовом пути
    (`skeleton_backend="PYTHON"`) — тоже дефект: постадийный порядок живёт только в API и инструментах (`tools/`), а не в хосте.
    """

    found: list = []
    violations: list = []
    for path in _python_files(HOST_PACKAGE):
        tree = _parse(path)
        found += _backend_defaults(tree, path.name)
        violations += _backend_violations(tree, path.name)
    assert not violations, violations
    # единственная константа умолчания: ни у одной стадии своей нет
    module = _parse(HOST_PACKAGE / "envelope_kernel_backend.py")
    constants = {
        target.id
        for node in module.body
        if isinstance(node, ast.Assign)
        for target in node.targets
        if isinstance(target, ast.Name) and target.id.startswith("DEFAULT_") and target.id.endswith("_BACKEND")
    }
    assert constants == {"DEFAULT_KERNEL_BACKEND"}, constants
    # правило не пустое: оно видит каждое место проводки
    seen = {(file, name) for file, name, _default in found}
    missing = [site for site in _BACKEND_WIRING_SITES if site not in seen]
    assert not missing, missing


def test_the_backend_default_rule_flags_a_spoiled_source_and_passes_an_honest_one():
    spoiled = (
        "def run(kernel_backend='PYTHON', skeleton_backend='NATIVE', embedding_backend=DEFAULT_KERNEL_BACKEND):\n"
        "    return other(skeleton_backend='PYTHON')\n"
        "class Record:\n"
        "    backend: str = 'NATIVE'\n"
        "    skeleton_backend: str = DEFAULT_SKELETON_BACKEND\n"
    )
    honest = (
        "def run(kernel_backend=DEFAULT_KERNEL_BACKEND, skeleton_backend=None, embedding_backend=None, backend_id=None):\n"
        "    return other(kernel_backend=kernel_backend, skeleton_backend=skeleton_backend)\n"
        "class Record:\n"
        "    backend: str = DEFAULT_KERNEL_BACKEND\n"
        "    skeleton_backend: str | None = None\n"
    )
    assert len(_backend_violations(ast.parse(spoiled), "spoiled.py")) == 6
    assert _backend_violations(ast.parse(honest), "honest.py") == []
    keyword_record = "class Record:\n    density_backend: str | None = field(default=None, kw_only=True)\n"
    assert _backend_violations(ast.parse(keyword_record), "honest.py") == []
    assert _backend_violations(ast.parse(keyword_record.replace("default=None", "default='NATIVE'")), "spoiled.py") == [
        ("spoiled.py", "density_backend", "'NATIVE'")
    ]


def test_the_scene_has_exactly_one_backend_setting_the_master_switch():
    """Настройка владельца одна: «Kernel backend» заказывает все стадии; отдельного свойства стадии в сцене и в панели нет."""

    group = next(
        node
        for node in _parse(HOST_PACKAGE / "envelope_production_operator.py").body
        if isinstance(node, ast.ClassDef) and node.name == "HOTSPOTUV_DecalMeshSettings"
    )
    properties = [node.target.id for node in group.body if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name)]
    assert [name for name in properties if "backend" in name] == ["kernel_backend"], properties


def test_the_button_starts_the_byte_check_after_its_tail_and_nobody_else_defers_it():
    """SNAPSHOT_BYTE_CHECK_LAUNCH_AFTER_BUTTON_V1: фоновая проверка первого нажатия занимает первичные ядра и замедляла хвост кнопки на +0.14..0.17 с.

    Прогон с `defer_byte_check=True` оставляет запуск в сессии, и тот, кто так просил, обязан запустить его (`launch_pending_byte_check`) в `finally` своего хвоста, иначе запуск пропал бы молча
    (сессия назовёт его оборванным только при сбросе или новом запуске). Поэтому отложить запуск вправе один вызывающий - оператор, и запускает он его в `finally` после хвоста, до таймера, который читает задачу.
    """

    deferring = {}
    for path in _python_files(HOST_PACKAGE):
        for node in ast.walk(_parse(path)):
            if isinstance(node, ast.Call) and _called_names_of(node) == "run_production":
                for keyword in node.keywords:
                    if keyword.arg == "defer_byte_check":
                        deferring.setdefault(path.name, []).append(isinstance(keyword.value, ast.Constant) and keyword.value.value is True)
    assert deferring == {"envelope_production_operator.py": [True]}, deferring
    execute = _functions_of("envelope_production_operator.py")["execute"]
    launched = [
        node
        for node in ast.walk(execute)
        if isinstance(node, ast.Try) and any(_called_names_of(call) == "launch_pending_byte_check" for statement in node.finalbody for call in ast.walk(statement) if isinstance(call, ast.Call))
    ]
    assert launched, "оператор не запускает отложенную фоновую проверку в finally"
    body_calls = {_called_names_of(call) for statement in launched[0].body for call in ast.walk(statement) if isinstance(call, ast.Call)}
    assert "_build_and_write" in body_calls, "запуск стоит не после хвоста кнопки"
    watch_lines = [call.lineno for call in ast.walk(execute) if isinstance(call, ast.Call) and _called_names_of(call) == "_watch_byte_check"]
    assert watch_lines and min(watch_lines) > launched[0].lineno, "таймер статуса читает задачу, которой ещё нет"


# --------------------------------------------------------------------------
# 15. SymPy не импортируется загрузкой модулей продукта (SYMPY_LAZY_IMPORT_V1)
# --------------------------------------------------------------------------
# Перепись 2026-12-08: родитель Blender импортировал SymPy (~0.7 с, ~435 модулей, +36 МБ) ради проверки версии закрепа и ни разу им не
# считал; ядро импортировало его уже загрузкой модулей. Ядро берёт SymPy через `cftuv_envelope._lazy_sympy` (при первом обращении), хост и
# шим нативного ядра - внутри функций. Воркер пула поднимает его сам и названно (`envelope_pool_worker_start.warm_worker_sympy`).

NATIVE_SHIM_PACKAGE = REPO_ROOT / "native" / "cftuv-python" / "python" / "cftuv_native"


def _import_time_sympy(tree: ast.AST) -> list[int]:
    """Строки, где SymPy импортируется ПРИ ЗАГРУЗКЕ модуля: вне тела функции (декораторы и значения по умолчанию исполняются при загрузке)."""

    found: list[int] = []

    def sympy_name(name) -> bool:
        return isinstance(name, str) and name.split(".")[0] == "sympy"

    def visit(node: ast.AST) -> None:
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
            for loaded in (*node.decorator_list, *node.args.defaults, *(value for value in node.args.kw_defaults if value is not None)):
                visit(loaded)
            return
        if isinstance(node, ast.Lambda):
            for loaded in (*node.args.defaults, *(value for value in node.args.kw_defaults if value is not None)):
                visit(loaded)
            return
        if isinstance(node, ast.Import) and any(sympy_name(alias.name) for alias in node.names):
            found.append(node.lineno)
        elif isinstance(node, ast.ImportFrom) and node.level == 0 and sympy_name(node.module):
            found.append(node.lineno)
        elif (
            isinstance(node, ast.Call)
            and _called_names_of(node) in {"import_module", "__import__"}
            and node.args
            and isinstance(node.args[0], ast.Constant)
            and sympy_name(node.args[0].value)
        ):
            found.append(node.lineno)
        for child in ast.iter_child_nodes(node):
            visit(child)

    visit(tree)
    return found


def test_no_product_module_imports_sympy_when_it_is_loaded():
    """Ни модуль хоста, ни модуль ядра, ни шим нативного ядра не импортирует SymPy загрузкой: только внутри функции (редкий путь, воркер, эталон)."""

    offenders = {
        _relative(path): lines
        for folder in (HOST_PACKAGE, KERNEL_SOURCE / "cftuv_envelope", NATIVE_SHIM_PACKAGE)
        for path in _python_files(folder)
        if (lines := _import_time_sympy(_parse(path)))
    }
    assert not offenders, (
        f"SYMPY_IMPORTED_AT_LOAD: {offenders}. Ядро - `from ._lazy_sympy import sp` (импорт при первом обращении), хост и шим - импорт внутри функции"
    )


def test_the_import_time_sympy_rule_sees_what_it_names():
    spoiled = (
        "import sympy as sp\n"
        "from sympy import Rational\n"
        "import sympy.core\n"
        "try:\n    import importlib; importlib.import_module('sympy')\nexcept ImportError:\n    pass\n"
        "class Holder:\n    module = __import__('sympy')\n"
        "@decorate(__import__('sympy'))\ndef f(x=__import__('sympy')):\n    import sympy\n"
    )
    honest = (
        "from ._lazy_sympy import sp\n"
        "def f():\n    import sympy\n    from sympy import Rational\n    return sympy, Rational\n"
        "g = lambda: __import__('sympy')\n"
        "class Holder:\n    def method(self):\n        import sympy as sp\n        return sp\n"
    )
    assert _import_time_sympy(ast.parse(spoiled)) == [1, 2, 3, 5, 9, 10, 11]
    assert _import_time_sympy(ast.parse(honest)) == []

def test_resident_frames_are_computed_without_python_domain_transport():
    """A Blender frame is a request and immutable buffers. The engine runs without a Python host."""
    engine = REPO_ROOT / "native" / "cftuv-session"
    manifest = (engine / "Cargo.toml").read_text(encoding="utf-8")
    assert "pyo3" not in manifest and "cftuv-python" not in manifest
    for path in (engine / "src").rglob("*.rs"):
        source = re.sub(r"//[^\n]*", "", path.read_text(encoding="utf-8"))
        assert not re.search(r"\b(pyo3|serde_json|pickle|PyObject)\b|\bPython\s*(::|<)", source), path

    adapter = REPO_ROOT / "cftuv" / "envelope_width_playback.py"
    tree = ast.parse(adapter.read_text(encoding="utf-8"))
    forbidden = {"pickle", "json", "DomainSampleV1", "ProductionDomainResultV1", "tick_domain", "build_model", "compose_sample"}
    names = {item.id for item in ast.walk(tree) if isinstance(item, ast.Name)}
    names.update(item.attr for item in ast.walk(tree) if isinstance(item, ast.Attribute))
    assert not names.intersection(forbidden)
    for item in ast.walk(tree):
        if isinstance(item, ast.FunctionDef) and item.name in {"advance", "motion_buffers", "_result", "take"}:
            assert not any(isinstance(child, (ast.For, ast.comprehension)) for child in ast.walk(item)), item.name


def test_cover_retry_is_an_analysis_decision_and_not_an_exception_parser():
    for module in ("envelope_resident.py", "envelope_resident_faces.py", "envelope_production_operator.py"):
        source = (HOST_PACKAGE / module).read_text(encoding="utf-8")
        assert "InvalidLoopClassification" not in source and "classification_faces" not in source, module
    source = (REPO_ROOT / "native/cftuv-python/src/source_mesh.rs").read_text(encoding="utf-8")
    assert "InvalidSource::InvalidLoopClassification(patch)" in source and "cover_cuts.take()" in source


def test_hotspot_connectivity_is_native_and_the_bare_host_corner_oracle_is_frozen():
    import hashlib

    def functions(module):
        text = (HOST_PACKAGE / module).read_text(encoding="utf-8")
        return text, {f.name: f for f in ast.parse(text).body if isinstance(f, ast.FunctionDef)}

    text, mapping = functions("hotspot_mapping.py")
    oracle = "\n".join(ast.get_source_segment(text, mapping[name]) for name in ("_shared_pairs", "_reference_corner_plan"))
    assert hashlib.sha256(oracle.encode()).hexdigest() == "2543669fe46306a296fc2fa20cff73dbfac0cd4288bdb1784576fb754db35647"
    _, islands = functions("hotspot_islands.py")
    _, blender = functions("hotspot_blender.py")
    for function, entry in ((islands["strip_border_groups"], "strip_groups_v1"),
                            (mapping["corner_plan"], "corner_plan_v1"),
                            (blender["mesh_arrays"], "strip_border_groups")):
        tree = list(ast.walk(function))
        names = {item.id for item in tree if isinstance(item, ast.Name)}
        names.update(item.attr for item in tree if isinstance(item, ast.Attribute))
        names.update(item.value for item in tree if isinstance(item, ast.Constant) and isinstance(item.value, str))
        assert entry in names, function.name
        assert not names.intersection({"lexsort", "argsort", "minimum", "bincount", "neighbours", "_shared_pairs", "unique"})
        assert not any(isinstance(item, ast.While) for item in tree)
    for node in ast.walk(mapping["corner_plan"]):
        if isinstance(node, ast.Try):
            assert "_reference_corner_plan" not in ast.unparse(node)


def _mesh_lattice_uses(tree: ast.Module) -> list[int]:
    """Lines that reach the lattice builder by name: an import of it, an attribute or a bare name."""
    found = []
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and any(alias.name == "mesh_lattice" for alias in node.names):
            found.append(node.lineno)
        elif isinstance(node, ast.Attribute) and node.attr == "mesh_lattice":
            found.append(node.lineno)
        elif isinstance(node, ast.Name) and node.id == "mesh_lattice":
            found.append(node.lineno)
    return sorted(set(found))


def test_only_pass_1_builds_the_lattice():
    """G0 DD-26, DD-56 (gate button-s): the lattice is built once, in pass 1. Only layer_3_relations/build.py reaches
    mesh_lattice; line_lattice.py defines it. A form, the solver or any other module that calls it again would build
    a second lattice."""
    spoiled = "from a.line_lattice import mesh_lattice\nimport a.line_lattice as l\nl.mesh_lattice(1)\nmesh_lattice(2)\n"
    assert _mesh_lattice_uses(ast.parse(spoiled)) == [1, 3, 4]
    assert _mesh_lattice_uses(ast.parse("from a.line_lattice import node_steps\nnode_steps(1)\n")) == []
    core = REPO_ROOT / "scaffold" / "scaffold_core"
    allowed = {core / "layer_3_relations" / "build.py", core / "layer_3_relations" / "line_lattice.py"}
    files = [p for p in core.rglob("*.py") if "tests" not in p.relative_to(core).parts]
    assert len(files) > 50
    reached = {p.relative_to(core).as_posix(): lines for p in files if p not in allowed
               and (lines := _mesh_lattice_uses(_parse(p)))}
    assert reached == {}, f"mesh_lattice is reached after pass 1: {reached}"
    assert _mesh_lattice_uses(_parse(core / "layer_3_relations" / "build.py"))
