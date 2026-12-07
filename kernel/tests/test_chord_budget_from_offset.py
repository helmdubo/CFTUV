"""CHORD_BUDGET_FROM_OFFSET_V1: допуск глубины хорды - смещение декали запроса x 1/4, в одном месте (`clip_cells.chord_budget`).

Три синтетических образца при смещении 1 мм (допуск 0.25 мм) против опорного 0.02 м (допуск 5 мм):

(a) квадрат 1 м, угол поднят на 4 мм: при опорном допуске грань остаётся целой поперёк диагонали, при 1 мм её режет диагональ;
(b) L-шестиугольник со скрученным углом рядом с плоским пятиугольником: при 1 мм у кривой грани больше кусков, а глубина
    оставленных кусков и хорда силуэта не выше допуска запроса;
(c) план станций цепей: складка 0.6 мм у шва инертна при опорном допуске и не инертна при допуске 0.25 мм.

Опорное смещение даёт прежний ответ побитово: счётчиков допуска запроса нет, планы - планы компиляции.
"""

from __future__ import annotations

from fractions import Fraction

import pytest

import developable_factories as df
from developable_route import materialize_developable
from test_chain_station_plan import DOMAIN_A, World, _pair_depth

from cftuv_envelope import _chain_station as law
from cftuv_envelope.contracts.chain_station import ChainStationDispositionV1 as StationDisposition
from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
from cftuv_envelope.contracts.metric import DEFAULT_DECAL_OFFSET, NearPlanarLiftLawV1
from cftuv_envelope.materialize import clip_cells
from cftuv_envelope.materialize.admit import MaterializationOutcome
from cftuv_envelope.materialize import domain as domain_module, step as step_module
from cftuv_envelope.materialize.admit import materialization_request
from cftuv_envelope.materialize.domain import CHORD_BUDGET_NM, STATION_PLANS_AT_REQUEST_BUDGET, materialize_domain
from cftuv_envelope.materialize.memo import MEMO_ENTRY_LIMIT, memo_of
from cftuv_envelope.materialize.offset_normal import OFFSET_REFERENCE_METRES
from cftuv_envelope.materialize.step import answer_differences, step_domain

MILLIMETRE = Fraction(1, 1000)
LAWS = dict(near_planar_lift_law=NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1, decal_topology_law=DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1)
KEPT_WHOLE = "MATERIALIZE_CLIP_DIAGONAL_FACES_KEPT_WHOLE"
OVER_BUDGET = "MATERIALIZE_CLIP_DIAGONAL_MAX_CHORD_OVER_BUDGET_NANOMETRES"
KEPT_DEPTH = "MATERIALIZE_CLIP_DIAGONAL_MAX_CHORD_KEPT_NANOMETRES"


def _quad(raise_by=0.004):
    rings = [((0.0, 0.0, 0.0), (0.0, 1.0, 0.0)), ((1.0, 0.0, 0.0), (1.0, 1.0, raise_by))]
    return df.surface(df.strip_points(rings), df.strip_cycles(2))


def _l_shape():
    points = {
        "r": (1.0, 1.0, 0.0), "p1": (1.0, 2.0, 0.0), "p2": (0.0, 2.0, 0.003), "p3": (0.0, 0.0, 0.0), "p4": (2.0, 0.0, 0.0), "p5": (2.0, 1.0, 0.0),
        "q1": (4.0, 0.0, 0.0), "q2": (4.0, 1.0, 0.0), "q3": (3.0, 1.25, 0.0),
    }
    points = {name: (x + 0.2 * y, y, z) for name, (x, y, z) in points.items()}
    return df.surface(points, [["r", "p1", "p2", "p3", "p4", "p5"], ["p4", "q1", "q2", "q3", "p5"]])


def _on_segment(point, a, b, tol=1e-5):
    ab = [b[i] - a[i] for i in range(3)]
    t = sum((point[i] - a[i]) * ab[i] for i in range(3)) / sum(x * x for x in ab)
    if not 1e-6 < t < 1 - 1e-6:
        return False
    return sum((point[i] - a[i] - t * ab[i]) ** 2 for i in range(3)) ** 0.5 < tol


def test_the_budget_is_the_offset_times_a_quarter_and_the_reference_is_the_same_object():
    assert clip_cells.CLIP_DIAGONAL_CHORD_FRACTION == Fraction(1, 4)
    assert clip_cells.chord_budget(None) is clip_cells.CLIP_DIAGONAL_CHORD_BUDGET == DEFAULT_DECAL_OFFSET / 4 == Fraction(1, 200)
    assert clip_cells.chord_budget(DEFAULT_DECAL_OFFSET) is clip_cells.CLIP_DIAGONAL_CHORD_BUDGET
    assert clip_cells.chord_budget(MILLIMETRE) == Fraction(1, 4000)


def test_a_the_raised_quad_stays_whole_at_the_reference_and_is_cut_by_its_diagonal_at_one_millimetre():
    parts = _quad()
    reference, _ = materialize_developable(parts, ("r0a", "r0b"), alpha="0.8", **LAWS)
    fine, _ = materialize_developable(parts, ("r0a", "r0b"), alpha="0.8", decal_offset=MILLIMETRE, **LAWS)
    assert reference.is_materialized and fine.is_materialized
    ref, got = dict(reference.counters), dict(fine.counters)

    assert ref[KEPT_WHOLE] == 1 and len(reference.batch.faces) == 1 and CHORD_BUDGET_NM not in ref
    assert got[KEPT_WHOLE] == 0 and got[OVER_BUDGET] > 0 and len(fine.batch.faces) == 2
    assert got[CHORD_BUDGET_NM] == 250_000 and (reference.station_memo, fine.station_memo) == ("", "MISS")
    diagonal = ((0.0, 0.0, 0.0), (1.0, 1.0, 0.004))
    vertices = {(v.position.x, v.position.y, v.position.z) for v in fine.batch.vertices}
    assert sum(_on_segment(point, *diagonal) for point in vertices) == 1


def test_b_the_twisted_l_is_cut_finer_at_one_millimetre_and_every_kept_chord_is_within_the_request_budget():
    parts = _l_shape()
    reference, _ = materialize_developable(parts, ("p3", "p4", "q1"), alpha="1.5", **LAWS)
    fine, _ = materialize_developable(parts, ("p3", "p4", "q1"), alpha="1.5", decal_offset=MILLIMETRE, **LAWS)
    assert reference.is_materialized and fine.is_materialized
    ref, got = dict(reference.counters), dict(fine.counters)

    assert len(fine.batch.faces) > len(reference.batch.faces)
    assert got[KEPT_DEPTH] < ref[KEPT_DEPTH]
    assert got["MATERIALIZE_SILHOUETTE_MAX_CHORD_NM"] <= got[CHORD_BUDGET_NM] == 250_000
    assert got[STATION_PLANS_AT_REQUEST_BUDGET] == 1 and CHORD_BUDGET_NM not in ref


def test_c_a_fold_inert_at_the_reference_budget_is_not_inert_at_a_quarter_millimetre():
    world = World(2, heights_b=[0.0, 0.0, 0.0006])
    snapshot = world.snapshot()
    depth = _pair_depth(world, *world.faces_b)
    assert 1 / 4000 < depth < 1 / 200  # 0.25 мм < глубина складки < 5 мм

    def dispositions(budget):
        (plan,) = law.chain_station_plans(snapshot, DOMAIN_A, budget=budget)
        return [station.disposition for station in plan.stations], plan.flatness_budget

    reference, recorded = dispositions(None)
    fine, fine_recorded = dispositions(clip_cells.chord_budget(MILLIMETRE))
    assert reference == [StationDisposition.FREE] and recorded == law.budget_record()
    assert fine == [StationDisposition.REQUIRED] and (fine_recorded.numerator, fine_recorded.denominator) == (1, 4000)


@pytest.mark.parametrize("offset", [Fraction(0), Fraction(-1, 50), Fraction(51, 100)])
def test_an_offset_outside_the_lawful_range_is_refused_by_name_before_any_work(offset):
    result, _ = materialize_developable(_quad(), ("r0a", "r0b"), alpha="0.8", decal_offset=offset, **LAWS)
    assert result.outcome is MaterializationOutcome.DECAL_OFFSET_OUT_OF_RANGE


def _held(parts=None, route=("r0a", "r0b")):
    from developable_route import developable_domain
    from materialize_factories import prepare_and_cover

    snapshot, request = developable_domain(_quad() if parts is None else parts, route, alpha="1")
    return prepare_and_cover(snapshot, request)


def _materialize(prepared, coverage, offset, **laws):
    request = materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1", decal_offset=offset)
    return materialize_domain(prepared, coverage, request=request, **(laws or LAWS))


def test_a_repeat_at_the_same_offset_gives_the_same_answer_and_only_the_label_names_the_memory():
    """Счётчик ответа не зависит от памяти подготовки: повтор на 1 мм - тот же ответ, а `MISS`/`HIT` - только метка запуска."""

    prepared, coverage = _held()
    first, second = (_materialize(prepared, coverage, MILLIMETRE) for _ in range(2))
    assert answer_differences(first, second) == ()
    assert (first.station_memo, second.station_memo) == ("MISS", "HIT")
    assert not any(name == "MATERIALIZE_STATION_PLANS_RECOMPUTED" for name, _ in first.counters)


def test_a_law_that_never_reads_the_station_plans_does_not_compute_them_for_its_counters():
    prepared, coverage = _held()
    planar = dict(near_planar_lift_law=NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1, decal_topology_law=DecalTopologyLawV1.PLANAR_POLYGONS_V1)
    result = _materialize(prepared, coverage, MILLIMETRE, **planar)
    got = dict(result.counters)
    assert result.is_materialized and got[CHORD_BUDGET_NM] == 250_000 and STATION_PLANS_AT_REQUEST_BUDGET not in got
    assert result.station_memo == "" and "station_plans" not in memo_of(prepared).slots


def test_offset_changes_replace_one_slot_per_kind_and_never_evict_the_step_certificate():
    """Пятое новое смещение вытесняло сертификат шага ширины из очереди памяти (`FALLBACK:NO_CERTIFICATE`); теперь у записей под допуском
    запроса одно заменяемое место на вид, и очередь видит только опорные записи."""

    prepared, _coverage = _held()
    memo = memo_of(prepared)

    def step(width, offset):
        request = materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1", decal_offset=offset)
        return step_domain(prepared, width, request=request, **LAWS)

    assert step("0.8", None).path == "FALLBACK:" + step_module.FALLBACK_NO_CERTIFICATE
    for index in range(MEMO_ENTRY_LIMIT + 2):
        offset = MILLIMETRE * (index + 1) / 7
        assert step("0.8", offset).path == "FAST_HIT", index
        assert set(memo.slots) <= {"station_plans", "surface_lift"} and all(key[1] != "station_plans" for key in memo.entries)
    assert memo.slots["station_plans"][0][2] == clip_cells.chord_budget(offset)
    assert step("0.8004", None).path == "FAST_HIT"


def test_a_tick_at_an_offset_after_a_certificate_at_the_reference_verifies_clean(monkeypatch):
    monkeypatch.setenv(step_module.ENVIRONMENT_VERIFY, "1")
    prepared, _coverage = _held()
    paths = []
    for width, offset in (("0.8", None), ("0.8008", MILLIMETRE), ("0.8016", MILLIMETRE)):
        request = materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1", decal_offset=offset)
        paths.append(step_domain(prepared, width, request=request, **LAWS).path)
    assert paths == ["FALLBACK:" + step_module.FALLBACK_NO_CERTIFICATE, "FAST_HIT", "FAST_HIT"]


@pytest.mark.parametrize(
    "offset, judged",
    [(None, None), (MILLIMETRE, MILLIMETRE), (OFFSET_REFERENCE_METRES, None), (OFFSET_REFERENCE_METRES + Fraction(1, 10**9), None), (Fraction(1, 2), None)],
)
def test_opposition_is_judged_at_the_smaller_of_the_offset_and_the_reference(monkeypatch, offset, judged):
    """Выше опорного смещения противостояние нормалей судится на опорном (домены, допущенные опорным, не отказывают), ниже - на настоящем."""

    from types import SimpleNamespace

    seen = []

    def lift(frame, snapshot, owner, scale, *offset_argument):
        seen.append(offset_argument[0] if offset_argument else None)
        return SimpleNamespace(bind=lambda budget: "bound")

    monkeypatch.setattr(domain_module, "surface_lift_of", lift)
    prepared = SimpleNamespace(context=SimpleNamespace(frame=None, snapshot=None), compilation=SimpleNamespace(owner_patch_id=None))
    admission = SimpleNamespace(lift_law=SimpleNamespace(onto_surface=True))
    assert domain_module._lift_of(prepared, admission, 1, None, offset) == "bound"
    assert seen == [judged]
