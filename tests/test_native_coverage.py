"""Нативное `coverage._coverage_at` ЦЕЛИКОМ равно эталону на Python (`native/cftuv-core/src/coverage.rs`, `native/cftuv-python/src/coverage.rs`, шим `cftuv_native.coverage_at`).

Эталон — `kernel/src/cftuv_envelope/wavefront/coverage.py`. Ответ операции — не только `CoverageV1`: цена (шесть статей `ExactWorkBudgetV1`, на месте), память
канонизации (четыре таблицы С ПОРЯДКОМ, на месте), `SIGN_COUNTS`, `UNBUDGETED_WORK` (вызов без бюджета), запись `prime-universe` в `store` и исключение (тип
и текст). Всё это сверяется с ЖИВЫМ эталоном в том же интерпретаторе от ОДНОГО и того же состояния «до» (`native_corpus.compare_outcomes`: результат каноническим
кодом, где `int` и `Fraction` различны). Сверх канонической записи проверяется то, чего она не видит: ТОЖДЕСТВО объектов (грань без усечения возвращает
тот же кортеж точек, усечённая — те же объекты точек и новые на разрезах; `owner`, `alpha`, `polygon_doubled_area`, `work_budget` — те же объекты, что на входе),
точные типы (`CoverageV1`, `FaceCoverageV1`, `SqrtSumV1`, `tuple`, `int`/`Fraction` в слотах) и равенство `==` самого эталона.

Операнды: 1. ПОЛЕВОЙ корпус (`E:\\cftuv_native_corpus\\`: около 200 записей покрытия с настоящих мешей (шаг ширины ядра воспроизводит покрытие из шаблона и зовёт `_coverage_at` реже) и производные записи с урезанным потолком), каждая запись — на свежей
нативной сессии И на общей сессии всего модуля (синхронизация памяти между чужими состояниями); 2. СИНТЕТИЧЕСКИЙ корпус, записанный `native_corpus.Recorder`
с вызовов `coverage._coverage_at` на фигурах `kernel/tests/wavefront_cases.py` и на настоящем малом домене: отказ `PARTITION_IS_NOT_EXACT`, отрицательная
alpha, `work_budget=None` (как зовёт `region_contours`), `store=None`, `int`-alpha, `int`-коэффициенты в точках, знаки, которые оболочка 64 бит не решает (alpha в
2^-110 от настоящего корня: сопряжение), веса рёбер; 3. ПОВТОР alpha на одной сессии (кэш разбиения, попадание в `store`) и несколько разбиений в одной сессии
(предел кэша); 4. СВИП ПОТОЛКА: деталь исчерпания и частичное состояние на каждой границе; 5. отказы шима: именованные, без тихого отката на Python.

Модуль пропускается с названной причиной, пока расширение не собрано (`python tools/native_build.py`).
"""

from __future__ import annotations

import collections
import contextlib
import dataclasses
import hashlib
import importlib.util
import math
import os
import pickle
import sys
import time
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for _path in (ROOT / "kernel" / "src", ROOT / "kernel" / "tests"):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

try:
    import mpmath  # noqa: F401
except ModuleNotFoundError:  # питон Blender: сторонние пакеты ядра лежат среди пользовательских модулей Blender
    _modules = Path(os.environ.get("APPDATA", "")) / "Blender Foundation" / "Blender" / "4.5" / "scripts" / "modules"
    if _modules.is_dir():
        sys.path.append(str(_modules))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    pytest.skip(
        "расширение cftuv_native не собрано: `python tools/native_build.py` ставит его в dev-venv (сверка нативного покрытия с эталоном пропущена)",
        allow_module_level=True,
    )

from native_gate import field_tier, skip_unless_available  # noqa: E402

skip_unless_available(cftuv_native, "coverage")

import cftuv_envelope.exact_sqrt_sum as exact  # noqa: E402
from cftuv_envelope.exact_sqrt_sum import SqrtSumV1  # noqa: E402
from cftuv_envelope.wavefront import build_skeleton  # noqa: E402
from cftuv_envelope.wavefront import coverage as coverage_module  # noqa: E402
from cftuv_envelope.wavefront.coverage import CoverageOutcome, CoverageV1, FaceCoverageV1  # noqa: E402
from cftuv_envelope.wavefront.faces import FaceOutcome, FaceV1, build_faces  # noqa: E402


def _load_corpus_tool():
    cached = sys.modules.get("native_corpus")
    if cached is not None:
        return cached
    spec = importlib.util.spec_from_file_location("native_corpus", ROOT / "tools" / "native_corpus.py")
    module = importlib.util.module_from_spec(spec)
    sys.modules["native_corpus"] = module
    spec.loader.exec_module(module)
    return module


nc = _load_corpus_tool()

COMPARED = collections.Counter()
ARTICLES = nc._ARTICLES


@pytest.fixture(autouse=True)
def _kernel_process_state_is_given_back():
    """Эталон и нативная сторона пишут в процессные счётчики и память ядра; тест их не оставляет."""

    counts = dict(exact.SIGN_COUNTS)
    unbudgeted = exact.UNBUDGETED_WORK.spent_by_article()
    with exact.isolated_factorization_memory():
        yield
    exact.SIGN_COUNTS.update(counts)
    for name, value in zip(ARTICLES, unbudgeted):
        setattr(exact.UNBUDGETED_WORK, name, value)


@pytest.fixture(scope="module", autouse=True)
def _report_the_comparison_counts(request):
    yield
    reporter = request.config.pluginmanager.get_plugin("terminalreporter")
    if reporter is not None:
        reporter.write_line("native coverage compared with the Python oracle: " + ", ".join(f"{name} {count}" for name, count in sorted(COMPARED.items())))


@pytest.fixture(scope="module")
def shared_mirror():
    """Одна сессия на все записи модуля: между записями процесс меняет состояние целиком, зеркало памяти обязано это пережить."""

    return cftuv_native.new_mirror()


# --------------------------------------------------------------------------
# Исполнение и сравнение
# --------------------------------------------------------------------------


@contextlib.contextmanager
def process_state_given_back():
    """Холодная память канонизации внутри блока; счётчики знаков и неоплаченная работа после блока — как были (между двумя прогонами одного сценария)."""

    counts = dict(exact.SIGN_COUNTS)
    unbudgeted = exact.UNBUDGETED_WORK.spent_by_article()
    with exact.isolated_factorization_memory():
        yield
    exact.SIGN_COUNTS.update(counts)
    for name, value in zip(ARTICLES, unbudgeted):
        setattr(exact.UNBUDGETED_WORK, name, value)


def run_native(mirror, call) -> nc.Outcome:
    """Нативный вызов с теми же аргументами, что у эталона; исход — тем же `Outcome` (исключение: тип и текст)."""

    started = time.perf_counter()
    try:
        result, error = mirror.coverage_at(call.args[0], call.args[1], call.budget, call.store), None
    except Exception as exc:  # noqa: BLE001 - исключение операции — часть её исхода
        result, error = None, (type(exc).__qualname__, str(exc))
    seconds = time.perf_counter() - started
    return nc.Outcome(result, error, nc.capture_state(call.budget, call.store), nc.observe(call), seconds)


def identity_view(partition, result):
    """Что видно только по тождеству объектов: у каждой грани — `owner` тот же, `points` тот же кортеж / `()` / индекс оригинальной точки либо `None` (новая)."""

    view = []
    for face, covered in zip(partition.faces, result.faces):
        if covered.points is face.points:
            points = "unchanged"
        else:
            originals = {id(point): index for index, point in enumerate(face.points)}
            points = tuple(originals.get(id(point)) for point in covered.points)
        view.append((covered.owner is face.owner, points))
    return view


def _is_canonical_fraction(value) -> bool:
    return type(value) is Fraction and value.denominator > 0 and math.gcd(value.numerator, value.denominator) == 1


def assert_wellformed(result, partition, alpha, budget) -> None:
    """Точные типы и тождества результата, которых `canonical` не различает."""

    assert type(result) is CoverageV1 and type(result.faces) is tuple
    assert result.alpha is alpha
    # the oracle's refusals are built without the budget (the field keeps its default)
    assert result.work_budget is (budget if result.outcome is CoverageOutcome.EXACT else None)
    assert result.polygon_doubled_area is partition.polygon_doubled_area
    sums = [result.doubled_area]
    if result.outcome is CoverageOutcome.EXACT:
        assert result.detail == "" and len(result.faces) == len(partition.faces)
        for covered in result.faces:
            assert type(covered) is FaceCoverageV1 and type(covered.points) is tuple
            sums.append(covered.doubled_area)
            for point in covered.points:
                assert type(point) is tuple and len(point) == 2
                sums.extend(point)
    for value in sums:
        assert type(value) is SqrtSumV1 and type(value.terms) is tuple
        for term in value.terms:
            assert type(term) is tuple and len(term) == 2 and type(term[0]) is int and term[0] >= 1
            assert type(term[1]) is int or _is_canonical_fraction(term[1])
            assert term[1] != 0
        assert [term[0] for term in value.terms] == sorted({term[0] for term in value.terms})
        hash(value)


def check_call(mirror, op, blob, before, label: str, *, expected=None):
    """Один вызов от состояния `before`: эталон, потом нативная сторона от ТОГО ЖЕ состояния; исходы равны точно."""

    oracle_call = nc.prepare_call(op, blob, before)
    oracle = nc.execute(oracle_call)
    native_call = nc.prepare_call(op, blob, before)
    native = run_native(mirror, native_call)
    found = nc.parity_differences(op, before, oracle, native)  # CONTRACT_PARITY_V1
    assert not found, f"{label}: " + "; ".join(str(item) for item in found[:4])
    if expected is not None:
        recorded = nc.parity_differences(op, before, expected, native)
        assert not recorded, f"{label} (against the recording): " + "; ".join(str(item) for item in recorded[:4])
    if oracle.result is not None:
        partition, alpha = native_call.args
        assert_wellformed(native.result, partition, alpha, native_call.budget)
        assert_wellformed(oracle.result, oracle_call.args[0], oracle_call.args[1], oracle_call.budget)
        assert nc.contract_canonical(nc.answer_view(op, native.result)) == nc.contract_canonical(nc.answer_view(op, oracle.result))
        if native.result.outcome is CoverageOutcome.EXACT:
            assert identity_view(partition, native.result) == identity_view(oracle_call.args[0], oracle.result), label
    COMPARED["calls"] += 1
    COMPARED["exceptions"] += oracle.exception is not None
    COMPARED["conjugated signs"] += oracle.after.sign_counts["closed_by_conjugation"] - before.sign_counts["closed_by_conjugation"]
    return oracle


# --------------------------------------------------------------------------
# 1. Полевой корпус
# --------------------------------------------------------------------------


def _corpus_directory() -> Path | None:
    return nc.matching_corpus()


def _field_rows():
    directory = _corpus_directory()
    if directory is None:
        return directory, []
    rows = [row for row in nc.load_index(directory)["records"] if row["op"] == nc.OP_COVERAGE]
    return directory, rows


CORPUS_DIRECTORY, FIELD_ROWS = _field_rows()
FIELD_PARAMS = (
    [pytest.param(row, id=row["id"] + ("-derived" if row.get("derived") else "")) for row in FIELD_ROWS]
    if FIELD_ROWS
    else [pytest.param(None, marks=pytest.mark.skip(reason=nc.describe_missing_corpus() + ": настоящие вызовы не сверены"))]
)


#: the tests that need the owner's FIELD corpus (calls recorded from the Blender scene): tier `native_field`, which the native CI deselects by name
needs_field = field_tier(bool(FIELD_ROWS), nc.describe_missing_corpus() + ": настоящие вызовы не сверены")


@needs_field
@pytest.mark.parametrize("row", FIELD_PARAMS)
def test_every_field_record_equals_the_oracle_on_a_fresh_and_on_the_shared_session(row, shared_mirror):
    record = nc.read_record(CORPUS_DIRECTORY / row["path"])
    before = record.before()
    expected = record.expected()
    check_call(cftuv_native.new_mirror(), record.op, record.call_blob, before, row["id"] + " [fresh session]", expected=expected)
    check_call(shared_mirror, record.op, record.call_blob, before, row["id"] + " [shared session]", expected=expected)
    COMPARED["field records"] += 1


@needs_field
def test_the_field_corpus_reaches_the_branches_it_is_meant_to_pin():
    if not FIELD_ROWS:
        pytest.skip("корпус не собран: настоящие вызовы не сверены")
    kinds = collections.Counter()
    for row in FIELD_ROWS:
        kinds["derived" if row.get("derived") else "field"] += 1
        kinds["raised" if row["exception"] else "answered"] += 1
        kinds["with store" if nc.read_record(CORPUS_DIRECTORY / row["path"]).before().store else "empty store"] += 1
    assert kinds["field"] > 150 and kinds["derived"] >= 25 and kinds["raised"] >= 20 and kinds["empty store"] > 0, kinds


# --------------------------------------------------------------------------
# 2. Синтетический корпус: Recorder на вызовах `_coverage_at`
# --------------------------------------------------------------------------

#: Фигуры, дающие грани с несколькими радикалами: полевой контур (злые радикалы), звёзды, ромб, 45-градусные гребни; плюс осевые и весовые.
SYNTHETIC_FIGURES = ("axis_square", "right_triangle", "diamond", "ell", "comb_2", "cross", "staircase", "u_shape", "field_building_002_scale_64", "star_9_seed_0", "star_9_seed_3")


def _figures():
    import wavefront_cases

    named = dict(wavefront_cases.named_corpus())
    figures = [(name, named[name]) for name in SYNTHETIC_FIGURES if name in named]
    weighted = {name: polygon for name, polygon in wavefront_cases.partial_source_corpus() if name.startswith(("rect_12x8_source_bottom", "ell_12_all_sources_bottom", "ell_12_source_edge_0"))}
    return figures + sorted(weighted.items())


def _int_coefficients(partition):
    """Тот же разбиение, но целые коэффициенты у тех, что целые: значения равны, типы нет (`int` проходит в ответ сквозь `+` и `-`)."""

    def narrow(value: SqrtSumV1) -> SqrtSumV1:
        return SqrtSumV1(tuple((m, c.numerator if type(c) is Fraction and c.denominator == 1 else c) for m, c in value.terms))

    faces = tuple(dataclasses.replace(face, points=tuple((narrow(x), narrow(y)) for x, y in face.points)) for face in partition.faces)
    return dataclasses.replace(partition, faces=faces)


def near_root_alpha(face: FaceV1, index: int, bits: int = 110) -> Fraction | None:
    """alpha, при которой фронт грани проходит в 2^-bits от вершины `index`: знак там оболочка 64 бит не решает (сопряжение)."""

    base = coverage_module._value(face.line, face.points[index], SqrtSumV1.zero())
    if base.is_rational():
        return None
    low, high = base.enclosure(bits + 40)
    speed_low, speed_high = SqrtSumV1.radical(1, face.line.q).enclosure(bits + 40)
    ratio = ((low + high) / 2) / ((speed_low + speed_high) / 2)
    if ratio <= 0:
        return None
    return Fraction(round(ratio * 2**bits), 2**bits)


def _record_synthetic(recorder) -> dict:
    """Пишет в корпус вызовы `_coverage_at` на фигурах и их вариациях; возвращает счёт видов вызовов."""

    kinds: collections.Counter = collections.Counter()
    call = coverage_module._coverage_at

    def make_budget(cap=None):
        return exact.exact_work_budget(stage="COVERAGE", domain_id="synthetic", superlevel="L1", cap=cap)

    for name, polygon in _figures():
        recorder.context.update(mesh=name, mesh_digest="synthetic")
        partition = build_faces(polygon, build_skeleton(polygon))
        recorder.begin_domain(None, name, None)
        if partition.outcome is not FaceOutcome.EXACT:
            call(partition, Fraction(1), make_budget(), {})
            kinds["natural refusal"] += 1
            continue
        with exact.isolated_factorization_memory():
            _record_figure(recorder, call, make_budget, kinds, polygon, partition)
    return kinds


def _record_figure(recorder, call, make_budget, kinds, polygon, partition) -> None:
    """Вызовы на одной фигуре: память канонизации холодная в начале (первый вызов с бюджетом платит за разложения)."""

    xs = [x for loop in polygon.loops for x, _ in loop.points]
    ys = [y for loop in polygon.loops for _, y in loop.points]
    span = max(max(xs) - min(xs), max(ys) - min(ys))
    ladder = [Fraction(span * step, 8) for step in (0, 1, 2, 3, 5, 8)]
    store: dict = {}
    budget = make_budget()
    for alpha in ladder:
        call(partition, alpha, budget, store)
        call(partition, alpha, None, None)
        kinds["alpha ladder"] += 2
    call(partition, Fraction(-1, 3), make_budget(), {})
    call(partition, Fraction(-2), None, None)
    call(partition, 3, make_budget(), {})
    call(partition, 0, make_budget(), {})
    call(partition, Fraction(7, 3), None, {})
    call(partition, Fraction(7, 3), make_budget(), None)
    call(dataclasses.replace(partition, outcome=FaceOutcome.FACE_CHAIN_DOES_NOT_CLOSE), Fraction(1), make_budget(), {})
    kinds["refusals, int alpha, no budget, no store"] += 8
    narrowed = _int_coefficients(partition)
    narrow_store: dict = {}
    for alpha in ladder[1:5]:
        call(narrowed, alpha, make_budget(), narrow_store)
        kinds["int coefficients"] += 1
    # знаки, которых оболочка 64 бит не решает: alpha в 2^-110 от настоящего корня одной вершины
    near = 0
    for face in partition.faces:
        for index in range(len(face.points)):
            alpha = near_root_alpha(face, index)
            if alpha is not None and near < 3:
                call(partition, alpha, make_budget(), {})
                call(partition, alpha, None, None)
                near += 1
                kinds["near a root"] += 2


@pytest.fixture(scope="module")
def synthetic(tmp_path_factory):
    """Корпус синтетических вызовов `_coverage_at`: `(рекордер, счёт видов)`. Запись ставится вместо операции на время сборки корпуса."""

    root = tmp_path_factory.mktemp("native_coverage_corpus")
    recorder = nc.Recorder(root, {"python": sys.version.split()[0], "kernel_identity": "synthetic", "git_head": "synthetic"})
    saved = coverage_module._coverage_at
    coverage_module._coverage_at = recorder.wrap(nc.OP_COVERAGE, saved)
    try:
        with exact.isolated_factorization_memory():
            kinds = _record_synthetic(recorder)
            kinds.update(_record_real_domain(recorder))
    finally:
        coverage_module._coverage_at = saved
    recorder.write_index()
    return recorder, kinds


def _record_real_domain(recorder) -> collections.Counter:
    """Настоящий малый домен ядра (складка): вызовы `coverage_at` из `region_contours` и `conveyor_coverage` с бюджетом и `store` подготовки."""

    import developable_factories as df
    from developable_route import materialize_developable

    from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
    from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1

    recorder.context.update(mesh="fold_strip", mesh_digest="synthetic", alpha="3.5")
    recorder.begin_domain(None, "fold_strip", "3.5")
    before = len(recorder.rows)
    result, _prepared = materialize_developable(
        df.fold_strip(),
        ("r0a", "r0b"),
        alpha="3.5",
        decal_topology_law=DecalTopologyLawV1.PLANAR_POLYGONS_V1,
        near_planar_lift_law=NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1,
    )
    assert result.is_materialized, result.detail
    return collections.Counter({"real domain": len(recorder.rows) - before})


def test_the_synthetic_corpus_reaches_every_branch_the_field_corpus_lacks(synthetic):
    recorder, kinds = synthetic
    outcomes = collections.Counter(row["outcome"] for row in recorder.rows)
    assert len(recorder.rows) > 150, len(recorder.rows)
    assert {"EXACT", "PARTITION_IS_NOT_EXACT", "ALPHA_IS_NEGATIVE"} <= set(outcomes), outcomes
    assert kinds["near a root"] >= 6 and kinds["int coefficients"] >= 4 and kinds["real domain"] >= 1, kinds
    budgeted = collections.Counter(row["budget"] for row in recorder.rows)
    assert budgeted[True] and budgeted[False], budgeted


def test_every_synthetic_call_equals_the_oracle_on_a_fresh_and_on_the_shared_session(synthetic, shared_mirror):
    recorder, _kinds = synthetic
    conjugated = ints = refusals = no_store = 0
    for row in recorder.rows:
        record = nc.read_record(recorder.root / row["path"])
        before = record.before()
        expected = record.expected()
        label = f"{row['id']} {row['mesh']} alpha={row['lattice_alpha']}"
        check_call(cftuv_native.new_mirror(), record.op, record.call_blob, before, label + " [fresh]", expected=expected)
        oracle = check_call(shared_mirror, record.op, record.call_blob, before, label + " [shared]", expected=expected)
        conjugated += oracle.after.sign_counts["closed_by_conjugation"] - before.sign_counts["closed_by_conjugation"]
        refusals += oracle.result is not None and oracle.result.outcome is not CoverageOutcome.EXACT
        ints += oracle.result is not None and any(type(c) is int for covered in oracle.result.faces for p in covered.points for s in p for _, c in s.terms)
        no_store += record.before().store is None
    assert conjugated > 0, "no sign went through the conjugation: the near-root alphas missed their vertices"
    assert refusals >= 20 and ints >= 1 and no_store >= 10, (refusals, ints, no_store)
    COMPARED["synthetic records"] += len(recorder.rows)


def test_the_contract_gate_of_the_coverage_differential_names_a_moved_geometry_and_frees_the_representation(synthetic, shared_mirror):
    """CONTRACT_PARITY_V1 mutation test of this family: `check_call` gates on `nc.parity_differences`; a moved covered area is a GEOMETRY_ERROR it names,
    the same answer in another representation (ints as Fractions, tuples as lists, a reworded text, other service counters) passes."""

    recorder, _kinds = synthetic
    for row in (row for row in recorder.rows if row["outcome"] == "EXACT"):
        record = nc.read_record(recorder.root / row["path"])
        before = record.before()
        oracle = nc.execute(nc.prepare_call(record.op, record.call_blob, before))
        if oracle.result is not None and oracle.result.doubled_area.terms:
            break
    else:
        raise AssertionError("no exact synthetic call covers a non-zero area")
    native = run_native(shared_mirror, nc.prepare_call(record.op, record.call_blob, before))
    assert nc.parity_differences(record.op, before, oracle, native) == []
    assert [item.field for item in nc.parity_differences(record.op, before, oracle, nc.mutate_geometry(record.op, native))] == ["result.doubled_area"]
    assert nc.parity_differences(record.op, before, oracle, nc.mutate_representation(record.op, native)) == []
    assert nc.compare_outcomes(record.op, before, oracle, nc.mutate_representation(record.op, native)), "the bytes see it; the contract frees it"


# --------------------------------------------------------------------------
# 3. Повтор alpha на одной сессии, предел кэша, ответ кэша
# --------------------------------------------------------------------------


def _chain_records(count: int = 6):
    """Записи поля для цепочек: самые тяжёлые по каждому мешу и пара малых."""

    if not FIELD_ROWS:
        pytest.skip("корпус не собран: настоящие вызовы не сверены")
    fresh = [row for row in FIELD_ROWS if not row.get("derived") and not row["exception"]]
    by_mesh: dict = {}
    for row in sorted(fresh, key=lambda item: -item["bytes"]):
        by_mesh.setdefault(row["mesh"], []).append(row)
    picked = [rows[0] for rows in by_mesh.values()] + [rows[-1] for rows in by_mesh.values()]
    return picked[:count] + picked[-2:]


def _steps(alpha: Fraction):
    return [alpha, alpha * Fraction(3, 4), alpha / 2, alpha * Fraction(5, 4), alpha, Fraction(0), alpha + Fraction(1, 7), alpha * Fraction(3, 4), alpha * 3]


def _run_chain(runner, partition, alphas, budget, store):
    """Исполняет alpha подряд на ОДНОМ бюджете и ОДНОМ `store`; после каждого шага — исход и снимок процесса."""

    trace = []
    for alpha in alphas:
        try:
            result, error = runner(partition, alpha, budget, store), None
        except Exception as exc:  # noqa: BLE001
            result, error = None, (type(exc).__qualname__, str(exc))
        trace.append(nc.Outcome(result, error, nc.capture_state(budget, store), {}, 0.0))
    return trace


@needs_field
def test_repeated_alphas_on_one_session_reuse_the_partition_and_hit_the_store(shared_mirror):
    records = _chain_records()
    mirror = cftuv_native.new_mirror()
    for row in records:
        record = nc.read_record(CORPUS_DIRECTORY / row["path"])
        before = record.before()
        oracle_call = nc.prepare_call(record.op, record.call_blob, before)
        alphas = _steps(oracle_call.args[1])
        oracle = _run_chain(coverage_module._coverage_at, oracle_call.args[0], alphas, oracle_call.budget, oracle_call.store)
        native_call = nc.prepare_call(record.op, record.call_blob, before)
        partition = native_call.args[0]
        before_cache = mirror._session.coverage_cache()[0]
        native = _run_chain(mirror.coverage_at, partition, alphas, native_call.budget, native_call.store)
        for step, (want, got) in enumerate(zip(oracle, native)):
            found = nc.parity_differences(nc.OP_COVERAGE, before, want, got)  # CONTRACT_PARITY_V1
            assert not found, f"{row['id']} step {step} alpha={alphas[step]}: " + "; ".join(str(item) for item in found[:3])
        assert mirror._session.coverage_cache()[0] == before_cache + 1, "the partition is converted once and kept"
        COMPARED["chain steps"] += len(alphas)


@needs_field
def test_the_second_call_on_a_partition_is_a_store_hit_that_replays_the_recorded_price(shared_mirror):
    """Попадание в `store` под бюджетом платит ЗАПИСАННУЮ цену вселенной (цена вычисления не зависит от истории), а не ноль; ответ, статьи и запись равны эталону."""

    if not FIELD_ROWS:
        pytest.skip("корпус не собран: настоящие вызовы не сверены")
    row = next(item for item in FIELD_ROWS if item["mesh"] == "building" and not item.get("derived") and not item["exception"])
    record = nc.read_record(CORPUS_DIRECTORY / row["path"])
    call = nc.prepare_call(record.op, record.call_blob, record.before())
    partition, alpha = call.args
    mirror = cftuv_native.new_mirror()

    def drive(function):
        store: dict = {}
        budget = exact.unlimited_reference_budget(stage="COVERAGE")
        with process_state_given_back():
            function(partition, alpha, budget, store)
            first = budget.spent_by_article()
            function(partition, alpha, budget, store)
            second = budget.spent_by_article()
            function(partition, alpha * Fraction(3, 4), budget, store)
            state = nc.capture_state(budget, store)
        return first, second, state

    want_first, want_second, want_state = drive(coverage_module._coverage_at)
    first, second, state = drive(mirror.coverage_at)
    assert (first, second) == (want_first, want_second) and nc.canonical(state.store) == nc.canonical(want_state.store)
    assert len(state.store) == 1, "another alpha does not remember another universe"
    price = state.store[0][1][2]
    assert price is not None and sum(price) > 0 and sum(first) > 0
    assert all(later - earlier >= paid for earlier, later, paid in zip(first, second, price)), "the second call pays at least the recorded price of the universe"


def _store_partition():
    import wavefront_cases

    figure = wavefront_cases.right_triangle(12)
    return build_faces(figure, build_skeleton(figure))


def _drive_store(function, partition, steps):
    """Шаги `(alpha, budget, store_edit)` на одном `store`; исход каждого — `Outcome` со снимком процесса (память, статьи, запись `prime-universe`).

    `budget`: `None` (вызов без бюджета), `"unlimited"`, `("cap", число)` или `("fits", запас)` — потолок равен цене, записанной в `store`, плюс `запас`
    (запас -1: цена не влезает под потолок). `store_edit(store)` правит `store` перед вызовом (чужая запись)."""

    store: dict = {}
    trace = []
    for alpha, spec, edit in steps:
        if edit is not None:
            edit(store)
        if spec is None:
            budget = None
        elif spec == "unlimited":
            budget = exact.exact_work_budget(stage="COVERAGE", domain_id="price", superlevel="L1")
        elif spec[0] == "cap":
            budget = exact.exact_work_budget(stage="COVERAGE", domain_id="price", superlevel="L1", cap=spec[1])
        else:
            recorded = next((value[2] for value in store.values() if len(value) == 4 and value[2] is not None), (0,) * 6)
            budget = exact.exact_work_budget(stage="COVERAGE", domain_id="price", superlevel="L1", cap=sum(recorded) + spec[1])
        try:
            result, error = function(partition, alpha, budget, store), None
        except Exception as exc:  # noqa: BLE001
            result, error = None, (type(exc).__qualname__, str(exc))
        trace.append(nc.Outcome(result, error, nc.capture_state(budget, store), {}, 0.0))
    return trace


def _old_two_tuple(store):
    key, record = next(iter(store.items()))
    store[key] = record[:2]


STORE_SCENARIOS = {
    "a miss, then hits that replay the recorded price": [(Fraction(2), "unlimited", None), (Fraction(5, 2), "unlimited", None), (Fraction(3), "unlimited", None)],
    "a hit whose price fits the cap exactly": [(Fraction(2), "unlimited", None), (Fraction(5, 2), ("fits", 400), None)],
    "a hit whose price does not fit is computed again and the record replaced": [(Fraction(2), "unlimited", None), (Fraction(5, 2), ("fits", -1), None), (Fraction(3), "unlimited", None)],
    "a hit over a cap that cannot even hold the price of the rest": [(Fraction(2), "unlimited", None), (Fraction(5, 2), ("cap", 1), None), (Fraction(3), ("cap", 0), None)],
    "a record without a price is no hit for a budgeted call": [(Fraction(2), None, None), (Fraction(5, 2), "unlimited", None), (Fraction(3), "unlimited", None)],
    "an unbudgeted call hits a record with a price and pays nothing": [(Fraction(2), "unlimited", None), (Fraction(5, 2), None, None), (Fraction(3), None, None)],
    "a record of the old two-part shape is a miss that replaces it": [(Fraction(2), "unlimited", None), (Fraction(5, 2), "unlimited", _old_two_tuple), (Fraction(3), "unlimited", None)],
    "a record of the old shape under no budget": [(Fraction(2), None, None), (Fraction(5, 2), None, _old_two_tuple), (Fraction(3), None, None)],
}


@pytest.mark.parametrize("name", sorted(STORE_SCENARIOS))
def test_the_store_record_and_its_price_follow_the_oracle(name):
    """`(universe, delta, price, memory)`: промах пишет запись с ценой и `FactorizationMemoryDeltaV1`; попадание под бюджетом повторяет цену, не влезшую под потолок цену
    считает заново и заменяет запись, запись без цены и запись старой формы — промах; вызов без бюджета платит ноль."""

    partition = _store_partition()
    steps = STORE_SCENARIOS[name]
    with process_state_given_back():
        before = nc.capture_state(exact.exact_work_budget(stage="COVERAGE", domain_id="price", superlevel="L1"), {})
        wanted = _drive_store(coverage_module._coverage_at, partition, steps)
    mirror = cftuv_native.new_mirror()
    with process_state_given_back():
        got = _drive_store(mirror.coverage_at, pickle.loads(pickle.dumps(partition)), steps)
    for index, (want, have) in enumerate(zip(wanted, got)):
        found = nc.compare_outcomes(nc.OP_COVERAGE, before, want, have)  # (a): the store record and its price are what this test pins
        assert not found, f"{name}, step {index}: " + "; ".join(str(item) for item in found[:3])
    final = [value for _key, value in got[-1].after.store]
    assert len(final) == 1 and len(final[0]) == 4 and type(final[0][3]) is exact.FactorizationMemoryDeltaV1, "every scenario ends with the record of the new shape"
    COMPARED["store scenarios"] += 1


def test_a_stored_tuple_that_is_no_record_is_a_miss_that_replaces_it():
    partition = _store_partition()
    mirror = cftuv_native.new_mirror()
    with exact.isolated_factorization_memory():
        probe: dict = {}
        coverage_module._coverage_at(partition, Fraction(2), None, probe)
    key = next(iter(probe))
    for junk in ((), (1, 2, 3), (1, 2, 3, 4, 5), ((2,), (), None)):
        stores = ({}, {})
        for store in stores:
            store[key] = junk
        with process_state_given_back():
            want = coverage_module._coverage_at(partition, Fraction(2), exact.exact_work_budget(stage="COVERAGE"), stores[0])
            state_want = nc.capture_state(None, stores[0])
        with process_state_given_back():
            got = mirror.coverage_at(partition, Fraction(2), exact.exact_work_budget(stage="COVERAGE"), stores[1])
            state_got = nc.capture_state(None, stores[1])
        assert got == want and nc.canonical(state_got.store) == nc.canonical(state_want.store), junk
        replaced = next(iter(stores[1].values()))
        assert len(replaced) == 4 and replaced[2] is not None and type(replaced[3]) is exact.FactorizationMemoryDeltaV1, junk


@pytest.mark.parametrize("name", ["CoverageV1", "FaceCoverageV1"])
def test_a_new_slotted_field_of_a_coverage_result_class_is_refused_when_the_classes_bind(monkeypatch, name):
    """CONTRACT_GATES_FIX_V1, finding 3: Rust fills the known slots of `CoverageV1` / `FaceCoverageV1`; a slot it does not know would stay unset.
    The binding checks the shape (`pin.check_shapes`), so the call refuses by name before it touches any state."""

    original = getattr(coverage_module, name)
    mutated = dataclasses.make_dataclass(name, [("contract_gates_extra", int, dataclasses.field(default=0))], bases=(original,), frozen=True, slots=True)
    monkeypatch.setattr(coverage_module, name, mutated)
    partition = _store_partition()
    mirror = cftuv_native.new_mirror()
    budget = exact.exact_work_budget(stage="COVERAGE")
    articles = budget.spent_by_article()
    with pytest.raises(cftuv_native.NativePortStale, match=f"{name} fields"):
        mirror.coverage_at(partition, Fraction(2), budget, {})
    assert budget.spent_by_article() == articles


def _isolated_chain(function, partition, alphas, budget):
    """Как зовёт покрытие конвейер ядра: каждый регион — на КОПИИ бюджета подготовки и под холодной памятью канонизации, память вызывающего возвращается."""

    store: dict = {}
    trace = []
    for alpha in alphas:
        fork = budget.forked("COVERAGE")
        with exact.isolated_factorization_memory():
            try:
                result, error = function(partition, alpha, fork, store), None
            except Exception as exc:  # noqa: BLE001
                result, error = None, (type(exc).__qualname__, str(exc))
            outcome = nc.Outcome(result, error, nc.capture_state(fork, store), {}, 0.0)
        trace.append((outcome, list(exact._FACTORIZATION_MEMO.items())))
    return trace


def test_a_coverage_on_a_fork_of_the_budget_under_an_isolated_memory_is_what_the_conveyor_asks():
    """Покрытие региона на `budget.forked("COVERAGE")` под `isolated_factorization_memory()`: исход, цена на копии и память вызывающего после блока равны эталону."""

    partition = _store_partition()
    ladder = [Fraction(2), Fraction(5, 2), Fraction(3), Fraction(2), Fraction(7, 2)]
    results = []
    for cap in (None, 40, 2):
        with process_state_given_back():
            # the caller's memory holds something the isolated blocks must give back untouched
            exact.squarefree_split(2 * 3 * 3 * 5)
            budget = exact.exact_work_budget(stage="PREPARE", domain_id="fork", superlevel="L1", cap=cap)
            before = nc.capture_state(budget, {})
            wanted = _isolated_chain(coverage_module._coverage_at, partition, ladder, budget)
            kept_memory = list(exact._FACTORIZATION_MEMO.items())
            preparation = budget.spent_by_article()
        mirror = cftuv_native.new_mirror()
        with process_state_given_back():
            exact.squarefree_split(2 * 3 * 3 * 5)
            budget = exact.exact_work_budget(stage="PREPARE", domain_id="fork", superlevel="L1", cap=cap)
            got = _isolated_chain(mirror.coverage_at, pickle.loads(pickle.dumps(partition)), ladder, budget)
            assert list(exact._FACTORIZATION_MEMO.items()) == kept_memory, "the caller's memory is back after every isolated block"
            assert budget.spent_by_article() == preparation, "the preparation budget is not changed by the coverage on its forks"
        for index, ((want, want_memory), (have, have_memory)) in enumerate(zip(wanted, got)):
            found = nc.compare_outcomes(nc.OP_COVERAGE, before, want, have)
            assert not found and want_memory == have_memory, f"cap {cap}, step {index}: " + "; ".join(str(item) for item in found[:3])
        results.append(sum(1 for want, _memory in wanted if want.exception is not None))
        COMPARED["isolated forks"] += len(ladder)
    assert results[0] == 0 and results[2] > 0, results


def run_traced(function, call):
    """Вызов с пятым аргументом `traces` (записывающий проход шага ширины): `(Outcome, traces)`; исключение — часть исхода, а накопленные записи остаются."""

    traces: list = []
    try:
        result, error = function(call.args[0], call.args[1], call.budget, call.store, traces), None
    except Exception as exc:  # noqa: BLE001
        result, error = None, (type(exc).__qualname__, str(exc))
    return nc.Outcome(result, error, nc.capture_state(call.budget, call.store), nc.observe(call), 0.0), traces


def check_traced(mirror, op, blob, before, label: str):
    """Запись знаков `(signs, values)` по граням: тот же список, те же типы (`list`, `tuple`, `SqrtSumV1` с `int` и `Fraction`), та же частичная запись при исчерпании."""

    oracle, wanted = run_traced(coverage_module._coverage_at, nc.prepare_call(op, blob, before))
    native, got = run_traced(mirror.coverage_at, nc.prepare_call(op, blob, before))
    found = nc.parity_differences(op, before, oracle, native)  # CONTRACT_PARITY_V1; the traces stay exact: the step template replays them
    assert not found, f"{label}: " + "; ".join(str(item) for item in found[:3])
    assert nc.canonical(wanted) == nc.canonical(got), f"{label}: the traces differ"
    assert wanted == got and len(wanted) == len(got)
    for signs, values in got:
        assert type(signs) is list and type(values) is list and len(signs) == len(values) and all(type(sign) is int for sign in signs)
        assert all(type(value) is SqrtSumV1 for value in values)
    COMPARED["traced calls"] += 1
    COMPARED["traced faces"] += len(got)
    return oracle, got


def test_frozen_coverage_traces_commit_only_completed_faces_across_budget_caps():
    """Полевая граница хранится в CI: не публикует неоконченную грань, но сохраняет уже оконченные."""
    path = ROOT / "tests/data/native_coverage_trace_budget_boundary.rec"
    assert hashlib.sha256(path.read_bytes()).hexdigest() == "64bfb46fb671f0459f91043617dffc480433f5cbff99b16d00bccf896eb26be0"
    record = nc.read_record(path)
    before = record.before()
    mirror = cftuv_native.new_mirror()
    boundary = dataclasses.replace(before, budget={**before.budget, "cap": 1776, "mode": "BOUNDED"})
    exhausted, traces = check_traced(mirror, record.op, record.call_blob, boundary, "frozen building p40 cap=1776")
    assert exhausted.exception is not None and "operation=SQUAREFREE_SPLIT" in exhausted.exception[1]
    assert traces == [], "исчерпание внутри первой грани не публикует её знаки"
    unlimited = dataclasses.replace(before, budget={**before.budget, "cap": None, "mode": "UNLIMITED_REFERENCE"})
    completed = nc.execute(nc.prepare_call(record.op, record.call_blob, unlimited))
    assert completed.exception is None
    start = sum(before.budget["articles"])
    cost = sum(completed.after.budget["articles"]) - start
    partial = 0
    for cap in sorted(set(_cap_values(start, cost)) | {1775, 1777}):
        starved = dataclasses.replace(before, budget={**before.budget, "cap": cap, "mode": "BOUNDED"})
        outcome, traces = check_traced(mirror, record.op, record.call_blob, starved, f"frozen building p40 cap={cap}")
        partial += outcome.exception is not None and bool(traces)
    assert partial > 0, "потолки должны проверять сохранение граней, оконченных до отказа следующей"


@needs_field
def test_the_sign_traces_of_the_recording_pass_equal_the_oracles(shared_mirror):
    """`_coverage_at(..., traces)`: знаки и значения по граням на полевых записях (каждая третья), включая исчерпание посреди грани и частичную запись."""

    if not FIELD_ROWS:
        pytest.skip("корпус не собран: настоящие вызовы не сверены")
    mirror = cftuv_native.new_mirror()
    checked = exhausted = 0
    for row in FIELD_ROWS[::3]:
        record = nc.read_record(CORPUS_DIRECTORY / row["path"])
        oracle, traces = check_traced(mirror, record.op, record.call_blob, record.before(), row["id"])
        checked += 1
        exhausted += oracle.exception is not None
        assert traces or oracle.exception is not None or oracle.result is None or not oracle.result.faces
    assert checked > 20


@needs_field
def test_the_sign_traces_stop_where_the_oracles_stop_under_every_cap():
    """Свип потолка с записью знаков: список `traces` после исчерпания держит ровно те грани, чьи знаки успели посчитаться."""

    if not FIELD_ROWS:
        pytest.skip("корпус не собран: настоящие вызовы не сверены")
    candidates = [row for row in FIELD_ROWS if not row.get("derived") and not row["exception"] and row["budget"]]
    small = sorted(candidates, key=lambda row: row["bytes"])
    mirror = cftuv_native.new_mirror()
    partial = 0
    for row in (small[0], small[len(small) // 2]):
        record = nc.read_record(CORPUS_DIRECTORY / row["path"])
        before = record.before()
        unlimited = dataclasses.replace(before, budget={**before.budget, "cap": None, "mode": "UNLIMITED_REFERENCE"})
        cost = nc.execute(nc.prepare_call(record.op, record.call_blob, unlimited))
        spent = sum(after - was for after, was in zip(cost.after.budget["articles"], before.budget["articles"]))
        start = sum(before.budget["articles"])
        for cap in _cap_values(start, spent):
            starved = dataclasses.replace(before, budget={**before.budget, "cap": cap, "mode": "BOUNDED"})
            oracle, traces = check_traced(mirror, record.op, record.call_blob, starved, f"{row['id']} cap={cap}")
            partial += oracle.exception is not None and bool(traces)
    assert partial > 0, "no cap ended an exhaustion after at least one face had its traces"


def test_the_sign_traces_of_the_refusals_and_of_a_call_without_a_budget_are_the_oracles():
    partition = _small_partition()
    mirror = cftuv_native.new_mirror()
    for alpha in (Fraction(-1), Fraction(0), Fraction(3, 2), Fraction(9)):
        wanted: list = []
        got: list = []
        want = coverage_module._coverage_at(partition, alpha, None, None, wanted)
        have = mirror.coverage_at(partition, alpha, None, None, got)
        assert have == want and nc.canonical(wanted) == nc.canonical(got) and (alpha < 0) == (not got)
    refused = dataclasses.replace(partition, outcome=FaceOutcome.FACE_CHAIN_AMBIGUOUS, faces=())
    traces: list = []
    assert mirror.coverage_at(refused, Fraction(1), None, None, traces).outcome is CoverageOutcome.PARTITION_IS_NOT_EXACT and traces == []
    with pytest.raises(TypeError, match="traces"):
        mirror.coverage_at(partition, Fraction(1), None, None, ())


def test_the_partition_cache_is_bounded_and_an_evicted_partition_still_answers(shared_mirror):
    import wavefront_cases

    mirror = cftuv_native.new_mirror()
    polygon = wavefront_cases.axis_square(8)
    base = build_faces(polygon, build_skeleton(polygon))
    copies = [pickle.loads(pickle.dumps(base)) for _ in range(70)]
    want = coverage_module._coverage_at(base, Fraction(3), None, None)
    for partition in copies:
        got = mirror.coverage_at(partition, Fraction(3))
        assert got == want
    assert mirror._session.coverage_cache()[0] <= 64
    again = mirror.coverage_at(copies[0], Fraction(3))
    assert again == want and again.faces[0].owner is copies[0].faces[0].owner
    mirror._session.forget_coverage()
    assert mirror._session.coverage_cache() == (0, 0)
    assert mirror.coverage_at(copies[1], Fraction(3)) == want


def test_the_identity_caches_count_their_work_and_the_host_sizes_the_w1_tables(shared_mirror):
    """CACHE_LIMITS_BY_SCENE_V1: `(попадания, преобразования, вытеснения, держится, предел)` кэшей тождества сессии; предел таблиц W1 ставит хост."""

    import wavefront_cases

    mirror = cftuv_native.new_mirror()
    polygon = wavefront_cases.axis_square(8)
    base = build_faces(polygon, build_skeleton(polygon))
    copies = [pickle.loads(pickle.dumps(base)) for _ in range(66)]
    for partition in copies:
        mirror.coverage_at(partition, Fraction(3))
    hits, converted, evicted, kept, limit = mirror._session.identity_cache_stats()[0]
    assert (converted, evicted, kept, limit) == (66, 2, 64, 64)
    mirror.coverage_at(copies[-1], Fraction(3))
    after = mirror._session.identity_cache_stats()[0]
    assert after[1:3] == (converted, evicted) and after[0] > hits  # a kept partition is found, not converted again
    assert mirror._session.identity_cache_stats()[2][4] == 8
    mirror._session.set_w1_table_limit(300)
    assert mirror._session.identity_cache_stats()[2][3:] == (0, 300)


def test_a_store_that_is_not_a_plain_dict_is_read_and_written_through_its_methods():
    import wavefront_cases

    class Store(dict):
        pass

    polygon = wavefront_cases.right_triangle(12)
    partition = build_faces(polygon, build_skeleton(polygon))
    mirror = cftuv_native.new_mirror()
    oracle_store, native_store = Store(), Store()
    budget_a, budget_b = exact.exact_work_budget(stage="COVERAGE"), exact.exact_work_budget(stage="COVERAGE")
    for alpha in (Fraction(1), Fraction(2)):
        want = coverage_module._coverage_at(partition, alpha, budget_a, oracle_store)
        got = mirror.coverage_at(partition, alpha, budget_b, native_store)
        assert got == want
    assert list(native_store) == list(oracle_store) and budget_a.spent_by_article() == budget_b.spent_by_article()


# --------------------------------------------------------------------------
# 4. Свип потолка
# --------------------------------------------------------------------------


def _cap_values(start: int, cost: int) -> list:
    """Потолки `start .. start+cost+1`: все у начала, геометрическая сетка, все у конца (там и лежит граница отказа)."""

    values = set(range(start, start + min(cost, 40) + 1))
    step = 1
    while step < cost:
        values.add(start + step)
        values.add(start + (step * 3) // 2)
        step *= 2
    values.update(range(max(start, start + cost - 10), start + cost + 2))
    return sorted(values)


def _sweep(row, mirror) -> int:
    record = nc.read_record(CORPUS_DIRECTORY / row["path"])
    before = record.before()
    unlimited = dataclasses.replace(before, budget={**before.budget, "cap": None, "mode": "UNLIMITED_REFERENCE"})
    cost = nc.execute(nc.prepare_call(record.op, record.call_blob, unlimited))
    spent = sum(after - was for after, was in zip(cost.after.budget["articles"], before.budget["articles"]))
    start = sum(before.budget["articles"])
    refused = 0
    for cap in _cap_values(start, spent):
        starved = dataclasses.replace(before, budget={**before.budget, "cap": cap, "mode": "BOUNDED"})
        oracle = check_call(mirror, record.op, record.call_blob, starved, f"{row['id']} cap={cap}")
        refused += oracle.exception is not None
    return refused


@needs_field
def test_a_cap_sweep_over_real_records_gives_the_same_exhaustion_and_the_same_partial_state(shared_mirror):
    if not FIELD_ROWS:
        pytest.skip("корпус не собран: настоящие вызовы не сверены")
    candidates = [row for row in FIELD_ROWS if not row.get("derived") and not row["exception"] and row["budget"]]
    small = sorted(candidates, key=lambda row: row["bytes"])
    picked = [small[0], small[len(small) // 4], small[len(small) // 2], small[-1]]
    refused = sum(_sweep(row, shared_mirror) for row in picked)
    assert refused > 10, "the sweep must meet the exhaustion"
    COMPARED["swept records"] += len(picked)


def test_a_cap_sweep_over_a_synthetic_call_that_factors_and_divides(synthetic, shared_mirror):
    recorder, _kinds = synthetic
    rows = [row for row in recorder.rows if row["mesh"].startswith("field_building") and row["outcome"] == "EXACT" and row["budget"]]
    assert rows
    row = rows[0]
    record = nc.read_record(recorder.root / row["path"])
    before = record.before()
    unlimited = dataclasses.replace(before, budget={**before.budget, "cap": None, "mode": "UNLIMITED_REFERENCE"})
    cost = nc.execute(nc.prepare_call(record.op, record.call_blob, unlimited))
    spent = sum(after - was for after, was in zip(cost.after.budget["articles"], before.budget["articles"]))
    assert spent > 0
    start = sum(before.budget["articles"])
    exhausted = 0
    for cap in _cap_values(start, spent):
        starved = dataclasses.replace(before, budget={**before.budget, "cap": cap, "mode": "BOUNDED"})
        exhausted += check_call(shared_mirror, record.op, record.call_blob, starved, f"{row['id']} cap={cap}").exception is not None
    assert exhausted > 0


# --------------------------------------------------------------------------
# 5. Отказы шима и крайние входы
# --------------------------------------------------------------------------


def _small_partition():
    import wavefront_cases

    polygon = wavefront_cases.axis_square(8)
    return build_faces(polygon, build_skeleton(polygon))


def test_each_fresh_session_uses_the_domain_resident_partition():
    if getattr(cftuv_native, "DOMAIN_PREPARATION_SCHEMA", 0) != 1:
        pytest.skip("requires the domain preparation extension")
    from cftuv.envelope_production_task import prepare_for_production
    from cftuv_envelope.codec import AnalysisSnapshotCodecV1, DecalRequestCodecV1

    fixture = ROOT / "kernel/fixtures/building_002_weighted_normals_v1"
    snapshot = AnalysisSnapshotCodecV1.loads((fixture / "analysis_snapshot.json").read_bytes())
    request = DecalRequestCodecV1.loads((fixture / "decal_request.json").read_bytes())
    prepared = prepare_for_production(snapshot, request, backend="NATIVE")
    partition = prepared.regions[0].partition
    binding = prepared.partition_binding
    assert binding.stats() == (1, 0, 0)
    for alpha in (Fraction(0), Fraction(3, 7), Fraction(65, 9)):
        expected = coverage_module._coverage_at(partition, alpha, None, None)
        with cftuv_native.domain_coverage_scope(binding):
            actual = cftuv_native.new_mirror().coverage_at(partition, alpha)
        assert actual == expected
    assert binding.stats() == (1, 3, 0)
    other = _small_partition()
    with cftuv_native.domain_coverage_scope(binding):
        result = cftuv_native.new_mirror().coverage_at(other, Fraction(1, 5))
    assert result == coverage_module._coverage_at(other, Fraction(1, 5), None, None)
    assert binding.stats() == (1, 3, 1)


def test_a_face_without_a_supporting_line_raises_the_oracles_value_error_and_spends_nothing():
    partition = _small_partition()
    faces = (partition.faces[0], dataclasses.replace(partition.faces[1], line=None), *partition.faces[2:])
    broken = dataclasses.replace(partition, faces=faces)
    mirror = cftuv_native.new_mirror()
    budget_a, budget_b = exact.exact_work_budget(stage="COVERAGE"), exact.exact_work_budget(stage="COVERAGE")
    with pytest.raises(ValueError) as oracle:
        coverage_module._coverage_at(broken, Fraction(1), budget_a, {})
    with pytest.raises(ValueError) as native:
        mirror.coverage_at(broken, Fraction(1), budget_b, {})
    assert str(oracle.value) == str(native.value)
    assert budget_a.spent_by_article() == budget_b.spent_by_article() == (0, 0, 0, 0, 0, 0)
    assert mirror.coverage_at(partition, Fraction(1)) == coverage_module._coverage_at(partition, Fraction(1), None, None)


def test_the_refusals_are_the_oracles_and_cost_nothing():
    partition = _small_partition()
    mirror = cftuv_native.new_mirror()
    budget = exact.exact_work_budget(stage="COVERAGE")
    for alpha in (Fraction(-1, 3), Fraction(-5), -1):
        got = mirror.coverage_at(partition, alpha, budget, {})
        want = coverage_module._coverage_at(partition, alpha, budget, {})
        assert got == want and got.outcome is CoverageOutcome.ALPHA_IS_NEGATIVE and got.detail == str(alpha) and got.alpha is alpha
    refused = dataclasses.replace(partition, outcome=FaceOutcome.FACE_CHAIN_AMBIGUOUS, faces=())
    got = mirror.coverage_at(refused, Fraction(1), budget, {})
    assert got == coverage_module._coverage_at(refused, Fraction(1), budget, {})
    assert got.outcome is CoverageOutcome.PARTITION_IS_NOT_EXACT and got.detail == "FACE_CHAIN_AMBIGUOUS" and got.faces == ()
    assert budget.spent == 0


def test_an_alpha_the_extension_cannot_carry_is_refused_by_name_and_the_session_survives():
    partition = _small_partition()
    mirror = cftuv_native.new_mirror()
    for alpha in (0.5, 1.0):
        with pytest.raises(TypeError, match="cftuv_native"):
            mirror.coverage_at(partition, alpha)
    with pytest.raises(TypeError):  # the oracle's own first comparison refuses it too
        mirror.coverage_at(partition, "1/2")
    assert mirror.coverage_at(partition, Fraction(1)) == coverage_module._coverage_at(partition, Fraction(1), None, None)


def test_a_partition_the_extension_cannot_carry_is_refused_by_name_and_the_session_survives():
    partition = _small_partition()
    mirror = cftuv_native.new_mirror()
    face = partition.faces[0]
    wrong = (
        ("a coordinate that is not a SqrtSumV1", (((1, 2), face.points[0][1]), *face.points[1:])),
        ("a non-canonical sum", ((SqrtSumV1(((2, Fraction(1)), (1, Fraction(1)))), face.points[0][1]), *face.points[1:])),
        ("a float coefficient", ((SqrtSumV1(((1, 0.5),)), face.points[0][1]), *face.points[1:])),
        ("a point of three", ((*face.points[0], face.points[0][0]), *face.points[1:])),
    )
    for what, points in wrong:
        broken = dataclasses.replace(partition, faces=(dataclasses.replace(face, points=points), *partition.faces[1:]))
        with pytest.raises(TypeError, match="cftuv_native"):
            mirror.coverage_at(broken, Fraction(1))
        assert mirror.coverage_at(partition, Fraction(1)) == coverage_module._coverage_at(partition, Fraction(1), None, None), what


def test_a_session_without_the_bound_classes_says_so_instead_of_guessing():
    session = type(cftuv_native.new_mirror()._session)()
    with pytest.raises(RuntimeError, match="not bound"):
        session.coverage_at(object(), Fraction(1), None, None, None, None, ([], set(), {}, {}, {}), None)


def _cut_chain(runner, partition, steps):
    """Alpha по очереди на ОДНОМ бюджете и ОДНОМ `store`; между вызовами `steps` портит память канонизации. Снимок процесса после каждого вызова."""

    budget = exact.exact_work_budget(stage="COVERAGE", domain_id="poison", superlevel="L1")
    store: dict = {}
    trace = []
    for alpha, damage in steps:
        if damage is not None:
            damage()
        try:
            result, error = runner(partition, alpha, budget, store), None
        except Exception as exc:  # noqa: BLE001
            result, error = None, (type(exc).__qualname__, str(exc))
        trace.append(nc.Outcome(result, error, nc.capture_state(budget, store), {}, 0.0))
    return trace


def test_a_memory_changed_between_calls_costs_the_planned_cut_what_it_costs_the_oracle():
    """План ребра держит простые, о которых спрашивает цикл сопряжений; память, изменённая между вызовами, обязана дать ту же цену, что у эталона.

    Забытая запись `squarefree_split` простого и забытый носитель платят бюджет заново, полный сброс платит всё заново, а переставленная запись
    факторизации меняет порядок вытеснения. План не вправе помнить ничего, что эта память ему не подтвердила. (Подменять запись памяти ЧУЖОЙ нельзя: цикл
    сопряжений эталона на неканоническом знаменателе не кончается.)
    """

    import wavefront_cases

    figure = wavefront_cases.right_triangle(12)
    partition = build_faces(figure, build_skeleton(figure))
    ladder = [Fraction(2), Fraction(5, 2), Fraction(3), Fraction(7, 2)]

    def forget_a_split():
        exact._SQUAREFREE_MEMO.pop(2, None)
        exact._PRIME_SUPPORT_MEMO.clear()

    def reorder():
        for key in list(exact._FACTORIZATION_MEMO)[:3]:
            exact._FACTORIZATION_MEMO[key] = exact._FACTORIZATION_MEMO.pop(key)

    def forget_everything():
        exact.reset_factorization_memory()

    steps = [(ladder[0], None), (ladder[1], None), (ladder[2], forget_a_split), (ladder[3], reorder), (ladder[0], forget_everything), (ladder[1], None), (ladder[2], forget_a_split)]
    mirror = cftuv_native.new_mirror()
    counts = dict(exact.SIGN_COUNTS)
    with exact.isolated_factorization_memory():
        before = nc.capture_state(exact.exact_work_budget(stage="COVERAGE", domain_id="poison", superlevel="L1"), {})
        wanted = _cut_chain(coverage_module._coverage_at, partition, steps)
    exact.SIGN_COUNTS.update(counts)
    with exact.isolated_factorization_memory():
        got = _cut_chain(mirror.coverage_at, pickle.loads(pickle.dumps(partition)), steps)
    for index, (want, have) in enumerate(zip(wanted, got)):
        found = nc.compare_outcomes(nc.OP_COVERAGE, before, want, have)
        assert not found, f"step {index}: " + "; ".join(str(item) for item in found[:3])
    assert any(step.result is not None and any(len(face.points) >= 3 for face in step.result.faces) for step in got)


def test_budget_and_store_effects_land_before_the_exhaustion_is_raised():
    """Исчерпание посреди ячейки: статьи, счётчики, память и запись `store` — как их оставляет исключение эталона."""

    partition = _small_partition()
    mirror = cftuv_native.new_mirror()
    for cap in range(0, 12):
        budget_a, budget_b = exact.exact_work_budget(stage="COVERAGE", cap=cap), exact.exact_work_budget(stage="COVERAGE", cap=cap)
        store_a, store_b = {}, {}
        with exact.isolated_factorization_memory():
            counts = dict(exact.SIGN_COUNTS)
            try:
                coverage_module._coverage_at(partition, Fraction(3), budget_a, store_a)
                raised_a = None
            except exact.ExactCanonicalizationWorkBudgetExhausted as exc:
                raised_a = str(exc)
            state_a = nc.capture_state(budget_a, store_a)
            exact.SIGN_COUNTS.update(counts)
        with exact.isolated_factorization_memory():
            try:
                mirror.coverage_at(partition, Fraction(3), budget_b, store_b)
                raised_b = None
            except exact.ExactCanonicalizationWorkBudgetExhausted as exc:
                raised_b = str(exc)
            state_b = nc.capture_state(budget_b, store_b)
            exact.SIGN_COUNTS.update(counts)
        assert raised_a == raised_b and state_a.budget == state_b.budget and state_a.store == state_b.store, cap

