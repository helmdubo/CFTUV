"""Хранилище по содержимому и перенос результата домена на другую ревизию.

Перенос обещает ровно одно: ответ при первой ревизии с переписанными идентичностями хоста равен холодному
прогону на новой — с точностью до меток, которые ядро выводит само от ревизии (порядок граней, номера
`claim:N`/`region:N`/`node:N`, хэши `claim:envelope-instance:*`, число операций точной арифметики). Что именно
сравнивается и что нет, написано в `content_equivalence`. Чего перенос не делает, он называет: результат без
записи идентичностей и результат с неучтённой идентичностью хоста — `ContentRelabelFailed`, а не догадка.
"""

from __future__ import annotations

import dataclasses
import hashlib
import pickle
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

KERNEL_SRC = Path(__file__).resolve().parents[1] / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

from cftuv import envelope_content_store as store_module  # noqa: E402
from cftuv.envelope_content_store import (  # noqa: E402
    ContentRelabelFailed,
    ContentStoreV1,
    RelabelV1,
    carried_to_run,
    relabel_result,
)
from content_equivalence import result_projection  # noqa: E402
from content_fixtures import cold_domain, renumbered, with_revision  # noqa: E402
from envelope_fixture_bundles import quad_row_bundle  # noqa: E402

ROW = 5
EDGES = frozenset(range(ROW))


@pytest.fixture(autouse=True)
def _fresh_maps(monkeypatch):
    """Карты переноса, выученные склейки (CONTENT_LEAN_SPLICE_V1) и пределы памяти по доменам процесса (RELABEL_MEMORIES_BY_STORE_V1) - память процесса: каждый тест начинает без них."""

    from collections import OrderedDict

    from cftuv import envelope_host_labels

    for name in ("_MAPS", "_HELD", "_REVISIONS"):
        monkeypatch.setattr(store_module, name, OrderedDict())
    for name in ("_MEMORY_DOMAINS", "_SWEPT"):
        monkeypatch.setattr(store_module, name, {})
    monkeypatch.setattr(envelope_host_labels, "_DOMAINS", {})
    monkeypatch.setattr(envelope_host_labels, "RELABEL_FALLBACKS", {})


def _moved_scene(lifted=0.0, shift=3):
    """Тот же меш в двух видах: исходный и другой (другой объект, ревизия, номера патчей)."""

    source = with_revision(quad_row_bundle(ROW, lifted_corner=lifted), "row")
    target = with_revision(
        renumbered(source, {patch: patch + shift for patch in range(ROW)}), "another-object", "d" * 64
    )
    return source, target, shift


def _pair(patch, *, lifted=0.0, shift=3):
    """`(результат на источнике, результат холодного прогона на цели, куда переносить)`."""

    source, target, shift = _moved_scene(lifted, shift)
    before, _prepared, _revision, _request = cold_domain(source, patch, EDGES)
    cold, _prepared, revision_to, request_to = cold_domain(target, patch + shift, EDGES)
    return before, cold, RelabelV1(revision_to, request_to, patch + shift)


# --------------------------------------------------------------------------
# Перенос равен холодному прогону на цели
# --------------------------------------------------------------------------


@pytest.mark.parametrize("patch", range(ROW))
def test_a_moved_result_is_the_answer_of_a_cold_run_at_the_target(patch):
    before, cold, relabel = _pair(patch)

    moved = carried_to_run(before, relabel)

    assert moved is not before
    assert moved.patch_id == cold.patch_id
    assert moved.domain_id == cold.domain_id
    assert result_projection(moved) == result_projection(cold)
    assert moved.labels.revision == relabel.revision_to
    assert moved.labels.patch_id == relabel.patch_to


@pytest.mark.parametrize("patch", range(ROW))
def test_a_moved_result_recomputes_the_structure_signature_of_its_new_keys_and_keeps_the_interval(patch):
    from cftuv_envelope.materialize.structure import batch_structure

    before, cold, relabel = _pair(patch)

    moved = carried_to_run(before, relabel)

    assert moved.structure_digest and cold.structure_digest
    assert moved.structure_digest == batch_structure(moved.batch).digest == cold.structure_digest
    assert before.alpha_interval is not None and moved.alpha_interval == before.alpha_interval == cold.alpha_interval


def test_two_cold_runs_of_one_content_agree_up_to_kernel_labels():
    """Один и тот же домен при двух ревизиях: числа ответа те же, дайджесты — нет (они покрывают метки ревизии)."""

    source = with_revision(quad_row_bundle(ROW), "row")
    renamed = with_revision(source, "another-object", "c" * 64)
    first, _prepared, _revision, _request = cold_domain(source, 2, EDGES)
    second, _prepared, _revision, _request = cold_domain(renamed, 2, EDGES)

    one, other = result_projection(first), result_projection(second)
    for name in ("outcome", "counters", "normal", "source_normal", "chart_orientation", "decal_topology_law"):
        assert one[name] == other[name], name
    assert first.content_digest != second.content_digest
    assert first.batch.semantic_digest != second.batch.semantic_digest


# --------------------------------------------------------------------------
# Сертификат перетаскивания переносится с результатом (CONTENT_RELABEL_KEEPS_CERTIFICATE_V1)
# --------------------------------------------------------------------------


def _vertex_rows(result):
    """`{позиция: [(наклон позиции, предел, начало дуги), ...]}`: строки сертификата по вершинам вида. Вершины двух ревизий сравниваются по месту, а не по имени (метки ядра разные)."""

    from cftuv.envelope_production_view import build_domain_view

    positions = build_domain_view(result).vertices.positions
    certificate = result.parametric
    rows: dict = {}
    for index, position in enumerate(positions):
        slope = tuple(certificate.position_slopes[3 * index : 3 * index + 3])
        rows.setdefault(position, []).append((slope, certificate.vertex_limit_widths[index], certificate.vertex_floor_widths[index]))
    return {key: sorted(value) for key, value in rows.items()}


def _loop_rows(result):
    """`{(место грани, место вершины): [наклоны петли UV]}`: петля называется местами своей грани и вершины (порядок граней двух ревизий разный)."""

    from cftuv.envelope_production_view import build_domain_view

    view = build_domain_view(result)
    positions = view.vertices.positions
    slopes = result.parametric.loop_slopes
    rows: dict = {}
    loop = 0
    for face in view.faces:
        place = frozenset(positions[index] for index in face)
        for index in face:
            rows.setdefault((place, positions[index]), []).append(tuple(slopes[2 * loop : 2 * loop + 2]))
            loop += 1
    assert loop == len(view.uvs) == result.parametric.loop_count
    return {key: sorted(value) for key, value in rows.items()}


@pytest.mark.parametrize("patch", range(ROW))
def test_a_moved_certificate_is_the_certificate_of_a_cold_run_at_the_target_and_never_wider(patch):
    """Перенесённый сертификат - сертификат холодного прогона на цели: те же наклоны у тех же вершин и петель, те же пределы и тот же интервал ядра.

    СОСТОЯТЕЛЬНОСТЬ: обслуженный сертификатом домен не уходит дальше, чем позволил бы свежий счёт, - пределы вершин и интервал не шире свежих (здесь они равны).
    """

    before, cold, relabel = _pair(patch)

    moved = carried_to_run(before, relabel)
    one, fresh = moved.parametric, cold.parametric

    assert one is not None and fresh is not None and one.vertex_count and not one.markers  # сертификат с числами: проверка не пуста
    shape = ("law", "alpha", "scale", "markers", "approximate", "vertex_count", "loop_count", "approximate_rate")
    assert [getattr(one, name) for name in shape] == [getattr(fresh, name) for name in shape]
    assert _vertex_rows(moved) == _vertex_rows(cold)  # наклоны, пределы и начала дуг каждой вершины: равны, значит не шире
    assert _loop_rows(moved) == _loop_rows(cold)
    low, high = moved.alpha_interval.low, moved.alpha_interval.high
    assert low >= cold.alpha_interval.low and (cold.alpha_interval.high is None or (high is not None and high <= cold.alpha_interval.high))


def test_a_moved_certificate_carries_the_moved_view_to_the_exact_moved_answer_at_another_width():
    """Сдвиг перенесённого результата его сертификатом (`rebase_result`) равен точному счёту на другой ширине, перенесённому тем же переносом: числа стоят у своих вершин."""

    _assert_rebased_to_the_exact_answer(2)


def _assert_rebased_to_the_exact_answer(patch):
    from cftuv.envelope_production_view import build_domain_view
    from cftuv.envelope_width_rebase import rebase_result

    source, target, shift = _moved_scene()
    cold, _prepared, revision_to, request_to = cold_domain(target, patch + shift, EDGES)
    relabel = RelabelV1(revision_to, request_to, patch + shift)
    moved = carried_to_run(cold_domain(source, patch, EDGES)[0], relabel)
    interval = moved.alpha_interval
    wider = 0.25 * 1.02 if interval.high is None else (0.25 + float(interval.high)) / 2
    assert interval.status == "CERTIFIED" and wider > 0.25

    rebased, reason = rebase_result(moved, str(wider))
    exact = build_domain_view(carried_to_run(cold_domain(source, patch, EDGES, alpha=wider)[0], relabel))

    assert reason == "" and rebased.view.faces == exact.faces and rebased.view.vertices.refs == exact.vertices.refs
    gap = max(abs(a - b) for one, two in zip(rebased.view.vertices.positions, exact.vertices.positions) for a, b in zip(one, two))
    uv_gap = max(abs(a - b) for one, two in zip(rebased.view.uvs, exact.uvs) for a, b in zip(one, two))
    assert gap <= 1e-9 and uv_gap <= 1e-9
    assert any(abs(a - b) > 1e-6 for one, two in zip(build_domain_view(moved).vertices.positions, exact.vertices.positions) for a, b in zip(one, two))  # ширина сдвинула вершины: проверка не пуста
    cold_rebased = sorted(rebase_result(cold, str(wider))[0].view.vertices.positions)  # и сдвигу холодного прогона на цели
    assert len(cold_rebased) == len(rebased.view.vertices.positions)
    assert all(abs(a - b) <= 1e-9 for one, two in zip(cold_rebased, sorted(rebased.view.vertices.positions)) for a, b in zip(one, two))


@pytest.fixture
def reordering_vertex_ids(monkeypatch):
    """Идентичности вершин хоста с записанным токеном перед номером (`host-vertex:<ревизия>:<токен>:<n>`): перенос переименовывает токен, и новые ключи вершин идут
    в ДРУГОМ порядке. У `host-vertex:<ревизия>:<n>` перенос порядка ключей не меняет (ревизия у всех ключей домена одна), и перестановка сертификата не исполнялась бы."""

    from cftuv import envelope_request_export
    from cftuv.envelope_host_labels import stable_token

    original = envelope_request_export._source_ids

    def hashed(kernel, revision, bundle):
        vertex_ids, *rest = original(kernel, revision, bundle)
        return ({number: kernel.SourceVertexId(f"host-vertex:{revision}:{stable_token('vertex-order', revision, number)}:{number}") for number in vertex_ids}, *rest)

    monkeypatch.setattr(envelope_request_export, "_source_ids", hashed)


@pytest.mark.parametrize("exact", (False, True), ids=("float", "exact"))
def test_a_move_that_reorders_the_vertex_keys_carries_every_field_of_the_certificate_of_a_cold_run(exact, reordering_vertex_ids, monkeypatch):
    """CONTENT_RELABEL_KEEPS_CERTIFICATE_V1 на переносе, который ПЕРЕСТАВЛЯЕТ ключи вершин (`relabeled_certificate` переставляет числа, `_permuted`).

    С холодным прогоном на цели сравнивается всё, что есть число в мире: наклоны позиций, пределы и начала дуг КАЖДОЙ вершины (поэлементно, в порядке новых ключей),
    наклоны петель UV по месту грани и вершины, интервал, вид. Решётку карты домена (масштаб, начало, кольца граней - то, в чём записаны точные поля) ядро выбирает
    по порядку идентичностей, и холодный прогон при другом их порядке выбирает другую: это метка вычисления, как порядок граней (`content_equivalence`), поэтому
    точные поля (`parametric_exact`) сравниваются с сертификатом ИСТОЧНИКА по имени вершины - каждое число стоит у своей вершины, кольца `loop_ids` переименованы и
    начинаются с наименьшего нового ключа. Сдвиг сертификатом на другую ширину (`rebase_result`) - точный ответ на ней."""

    from cftuv_envelope import domain_preparation

    from cftuv.envelope_content_store import _relabeled_once, _ring

    if exact:
        step = domain_preparation.production_step
        monkeypatch.setattr(domain_preparation, "production_step", lambda prepared, alpha_text, **options: step(prepared, alpha_text, **options, parametric_exact=True))
    reordered = []
    for patch in range(ROW):
        before, cold, relabel = _pair(patch)
        keys = sorted(item.vert_key.value for item in before.batch.vertices)
        move = _relabeled_once(before.labels, relabel.revision_to, relabel.request_to, relabel.patch_to)[1]
        if [move(key) for key in keys] != sorted(map(move, keys)):
            reordered.append(patch)

        moved = carried_to_run(before, relabel)
        one, fresh, source = moved.parametric, cold.parametric, before.parametric
        new_keys = sorted(item.vert_key.value for item in moved.batch.vertices)

        assert one.vertex_count and not one.markers and (one.exact is not None) == exact == (fresh.exact is not None)
        shape = ("law", "alpha", "markers", "approximate", "vertex_count", "loop_count", "approximate_rate")
        assert [getattr(one, name) for name in shape] == [getattr(fresh, name) for name in shape]
        for name in ("position_slopes", "vertex_limit_widths", "vertex_floor_widths"):
            assert list(getattr(one, name)) == list(getattr(fresh, name)), name
        assert new_keys == sorted(item.vert_key.value for item in cold.batch.vertices) == sorted(map(move, keys))
        assert _vertex_rows(moved) == _vertex_rows(cold)
        # Интервал - интервал источника (та же геометрия); его float-концы ядро округляет в своей решётке (здесь до 4e-15 у концов 0 и 2).
        interval, fresh_interval = moved.alpha_interval, cold.alpha_interval
        assert interval == before.alpha_interval and interval.status == fresh_interval.status
        assert abs(interval.high - fresh_interval.high) <= 1e-12 and abs(interval.low - fresh_interval.low) <= 1e-12
        # Петли UV - float-наклоны ядра: холодный прогон при другом порядке идентичностей округляет их иначе (до 1e-15).
        loops, cold_loops = _loop_rows(moved), _loop_rows(cold)
        assert loops.keys() == cold_loops.keys()
        assert all(abs(a - b) <= 1e-12 for key in loops for first, second in zip(loops[key], cold_loops[key]) for a, b in zip(first, second))
        rows = lambda certificate, names: {name: (tuple(certificate.position_slopes[3 * at : 3 * at + 3]), certificate.vertex_limit_widths[at], certificate.vertex_floor_widths[at]) for at, name in enumerate(names)}  # noqa: E731
        assert rows(one, new_keys) == {move(name): row for name, row in rows(source, keys).items()}
        if exact:
            assert one.scale == source.scale and one.exact.vertex_keys == tuple(new_keys) and source.exact.vertex_keys == tuple(keys)
            for name in ("points0", "point_slopes", "positions0", "position_slopes"):
                assert dict(zip(new_keys, getattr(one.exact, name))) == {move(key): value for key, value in zip(keys, getattr(source.exact, name))}, name
            assert one.exact.loop_ids == tuple((_ring(map(move, ring)), move(key)) for ring, key in source.exact.loop_ids)
            assert (one.exact.loops0, one.exact.loop_slopes, one.exact.scale) == (source.exact.loops0, source.exact.loop_slopes, source.exact.scale)
    assert len(reordered) >= 2, reordered  # перенос переставил ключи: перестановка исполнялась
    _assert_rebased_to_the_exact_answer(reordered[0])


def test_a_certificate_that_does_not_fit_the_batch_is_refused_by_name_and_an_identity_move_keeps_the_object():
    from array import array

    from cftuv.envelope_content_store import CERTIFICATE_RELABEL_REFUSED, relabeled_certificate

    before, _cold, _relabel = _pair(1)
    certificate = before.parametric
    keys = [item.vert_key.value for item in before.batch.vertices]

    assert relabeled_certificate(certificate, keys, lambda key: key) is certificate
    assert relabeled_certificate(None, keys, str.upper) is None
    refused = relabeled_certificate(certificate, keys[:-1], lambda key: key)
    assert refused.markers == (CERTIFICATE_RELABEL_REFUSED,) and refused.vertex_count == 0 and refused.position_slopes == array("d")
    collided = relabeled_certificate(certificate, keys, lambda key: "same")
    assert collided.markers == (CERTIFICATE_RELABEL_REFUSED,)
    reverse = {key: f"{len(keys) - rank:08d}" for rank, key in enumerate(sorted(keys))}
    backwards = relabeled_certificate(certificate, keys, reverse.__getitem__)  # новые имена идут в обратном порядке
    count = certificate.vertex_count
    assert list(backwards.position_slopes) == [value for row in reversed(range(count)) for value in certificate.position_slopes[3 * row : 3 * row + 3]]
    assert list(backwards.vertex_limit_widths) == list(reversed(certificate.vertex_limit_widths))
    assert backwards.loop_slopes is certificate.loop_slopes  # петли идут в порядке граней: перенос их не трогает


# --------------------------------------------------------------------------
# Lean-перенос без обхода батча (CONTENT_LEAN_RELABEL_V1)
# --------------------------------------------------------------------------


def _walked_and_fresh(patch, lifted=0.0):
    """`(lean-результат полного переноса, свежий результат на источнике, куда переносить)`: то, что воркер получил бы от `produce_domain`."""

    from cftuv.envelope_production_result import lean_result

    before, _cold, relabel = _pair(patch, lifted=lifted)
    fresh = before.materialized(with_digest=False)
    return lean_result(carried_to_run(fresh, relabel, digests=False)), fresh, relabel


def _refused(*_args, **_kwargs):
    raise AssertionError("the lean move walked the whole result")


def _fields_of(value):
    """Значение для сравнения: датакласс - кортежем полей (сертификат сравнивается по тождеству, а не по полям)."""

    return dataclasses.astuple(value) if dataclasses.is_dataclass(value) and not isinstance(value, type) else value


def _paths(call):
    """`(ответ call(), медленные пути переноса, названные за вызов)` (RELABEL_FALLBACKS_NAMED_V1: счёт процесса по имени)."""

    from cftuv import envelope_host_labels

    envelope_host_labels.RELABEL_FALLBACKS.clear()
    found = call()
    return found, dict(envelope_host_labels.RELABEL_FALLBACKS)


@pytest.mark.parametrize("patch, lifted", [*((patch, 0.0) for patch in range(ROW)), (ROW - 1, 1.0)])
def test_a_lean_move_is_the_lean_result_of_the_full_move_without_walking_the_batch(patch, lifted, monkeypatch):
    """Вид (байты), подпись структуры, сертификат, нормали и каждое другое поле - те же, что у lean-результата полного переноса; батч не обходится."""

    from cftuv.envelope_content_store import LEAN_SPLICE_UNLEARNED, lean_carried

    walked, fresh, relabel = _walked_and_fresh(patch, lifted)
    monkeypatch.setattr(store_module, "relabel_result", _refused)

    (moved, lean), paths = _paths(lambda: lean_carried(fresh, relabel))

    assert lean and moved.lean and walked.lean
    assert moved.__dict__.keys() == walked.__dict__.keys()
    for name, value in walked.__dict__.items():
        assert _fields_of(moved.__dict__[name]) == _fields_of(value), name
    assert paths == {LEAN_SPLICE_UNLEARNED: 1}  # первый шаг карты: склейка ещё не выучена, точная проекция, и это названо
    assert moved.view_bytes and moved.view == walked.view and moved.structure_digest == walked.structure_digest != fresh.structure_digest
    assert moved.labels.revision == relabel.revision_to and moved.patch_id == relabel.patch_to


def test_a_batch_the_projection_cannot_read_is_moved_by_the_full_walk_and_named(monkeypatch):
    from cftuv.envelope_content_store import LEAN_RELABEL_FULL_WALK, lean_carried
    from cftuv.envelope_production_result import lean_result

    walked, fresh, relabel = _walked_and_fresh(2)

    def unreadable(batch, move):
        raise AttributeError("a field the projection does not carry")

    monkeypatch.setattr(store_module, "_projection", unreadable)
    moved, lean = lean_carried(fresh, relabel)
    moved = lean_result(moved)  # так его делает lean `produce_domain`

    assert lean and moved.lean
    assert dict(moved.counters)[LEAN_RELABEL_FULL_WALK] == 1
    assert (moved.view_bytes, moved.structure_digest, _fields_of(moved.parametric)) == (walked.view_bytes, walked.structure_digest, _fields_of(walked.parametric))
    unlabeled = fresh.with_changes(labels=None)
    assert lean_carried(unlabeled, relabel) == (unlabeled, False)  # без записи идентичностей переноса нет: домен идёт полным путём


def _at_widths(patch, *alphas):
    """`(свежие результаты источника на ширинах alphas, куда переносить)`: один домен, одна подготовка, шаги ширины, как их считает воркер."""

    from cftuv.envelope_production_task import produce_domain

    source, target, shift = _moved_scene()
    before, prepared, _revision, _request = cold_domain(source, patch, EDGES)
    _cold, _prepared, revision_to, request_to = cold_domain(target, patch + shift, EDGES)
    fresh = []
    for alpha in alphas:
        # `produce_domain` снаружи кладёт вид порта (`capture_materialized_buffers`); перенос воркера идёт внутри него, до вида
        state = dict(produce_domain(before.patch_id, before.domain_id, prepared, alpha).with_changes(labels=before.labels).__dict__)
        state.pop("view_bytes", None)
        fresh.append(object.__new__(type(before)))
        fresh[-1].__dict__.update(state)
    return fresh, RelabelV1(revision_to, request_to, patch + shift)


def _assert_same_fields(moved, walked):
    assert moved.__dict__.keys() == walked.__dict__.keys()
    for name, value in walked.__dict__.items():
        assert _fields_of(moved.__dict__[name]) == _fields_of(value), name


@pytest.mark.parametrize("patch", [0, 2])
def test_a_learned_splice_moves_a_later_width_without_the_projection_and_equals_the_full_move(patch, monkeypatch):
    """CONTENT_LEAN_SPLICE_V1: точный перенос одного шага учит склейку; следующий шаг той же структуры идёт склейкой вида порта (без проекции батча) и равен
    lean-результату полного переноса поле в поле."""

    from cftuv.envelope_content_store import lean_carried
    from cftuv.envelope_production_result import lean_result
    from cftuv.envelope_view_bytes import native_view_bytes

    (first, second), relabel = _at_widths(patch, "0.25", "0.2501")
    if native_view_bytes(first) is None:
        pytest.skip("the native view bytes (VIEW_BYTES_NATIVE_V1) are not available: the splice has nothing to splice")
    assert first.structure_digest == second.structure_digest and first.view_bytes is None
    walked = lean_result(carried_to_run(second, relabel, digests=False))
    (taught, lean), paths = _paths(lambda: lean_carried(first, relabel))
    assert lean and taught.lean and paths == {store_module.LEAN_SPLICE_UNLEARNED: 1}
    monkeypatch.setattr(store_module, "_projection", _refused)

    (moved, lean), paths = _paths(lambda: lean_carried(second, relabel))

    assert lean and moved.lean and paths == {}  # склейка: медленного пути нет, и называть нечего
    _assert_same_fields(moved, walked)
    assert moved.view == walked.view and moved.view_bytes != taught.view_bytes


def test_a_splice_that_does_not_match_the_exact_move_is_refused_for_the_structure_and_the_exact_move_goes_on(monkeypatch):
    from cftuv import envelope_view_bytes as view_module
    from cftuv.envelope_content_store import lean_carried
    from cftuv.envelope_production_result import lean_result

    (first, second), relabel = _at_widths(2, "0.25", "0.2501")
    if view_module.native_view_bytes(first) is None:
        pytest.skip("the native view bytes (VIEW_BYTES_NATIVE_V1) are not available: no splice is learned, none is refused")
    walked = lean_result(carried_to_run(second, relabel, digests=False))
    monkeypatch.setattr(view_module, "relabeled_view_bytes", lambda *args: b"not the exact view")
    lean_carried(first, relabel)
    projections = []
    original = store_module._projection
    monkeypatch.setattr(store_module, "_projection", lambda batch, move: projections.append(1) or original(batch, move))

    (moved, lean), paths = _paths(lambda: lean_carried(second, relabel))

    assert lean and projections == [1] and paths == {store_module.LEAN_SPLICE_REFUSED: 1}
    _assert_same_fields(moved, walked)
    assert all(value is store_module._REFUSED for key, value in next(iter(store_module._MAPS.values()))[2].items() if key[0] == "structure")


@pytest.mark.parametrize("patch", [0, 2, ROW - 1])
def test_a_deferred_carried_result_is_the_deferred_full_move_and_moves_its_batch_at_the_first_read(patch, monkeypatch):
    """CONTENT_RELABEL_AT_THAW_V1: всё, что читает родитель, равно отложенному результату полного переноса; батч, нормали вершин и оба дайджеста после
    первого чтения - те же; при упаковке батч не обходится."""

    import zlib

    from cftuv.envelope_content_store import deferred_carried
    from cftuv.envelope_production_result import deferred_result

    (fresh,), relabel = _at_widths(patch, "0.25")
    walked = deferred_result(carried_to_run(fresh, relabel, digests=False))
    monkeypatch.setattr(store_module, "relabel_result", _refused)

    moved, paths = _paths(lambda: deferred_carried(fresh, relabel))

    assert moved.__dict__.keys() == walked.__dict__.keys() and not moved.lean and moved.is_materialized
    for name, value in walked.__dict__.items():
        if name != "heavy":
            assert _fields_of(moved.__dict__[name]) == _fields_of(value), name
    from cftuv.envelope_batch_pack import pack

    walk = {} if pack((fresh.batch, fresh.vertex_normals)).startswith(b"CGP1") else {store_module.THAW_PROOF_FULL_WALK: 1}  # без порта батч - пикл, его доказывает обход
    assert paths == {store_module.LEAN_SPLICE_UNLEARNED: 1, **walk}  # байты доказали чтение (THAW_PROOF_V1): точного обхода не было
    assert pickle.loads(zlib.decompress(moved.heavy)) is not None  # the batch moves at the first read
    monkeypatch.undo()
    read, full = moved.materialized(), walked.materialized()
    assert read.batch == full.batch and read.batch.semantic_digest == full.batch.semantic_digest
    assert read.vertex_normals == full.vertex_normals and read.content_digest == full.content_digest
    later = pickle.loads(pickle.dumps(moved))  # the pool pickles it: the move travels with the bytes
    assert later.batch == full.batch and later.content_digest == full.content_digest


def test_a_batch_that_cannot_be_moved_at_its_first_read_is_refused_by_name():
    from cftuv.envelope_content_store import _moved_heavy
    from cftuv.envelope_batch_pack import pack

    (fresh,), relabel = _at_widths(1, "0.25")
    foreign = dataclasses.replace(fresh.batch.plain() if hasattr(fresh.batch, "plain") else fresh.batch, schema_version="host-vertex:" + fresh.labels.revision + ":host-v0:patch:" + "f" * 24)
    with pytest.raises(ContentRelabelFailed, match="first read"):
        _moved_heavy(pack((foreign, fresh.vertex_normals)), fresh.labels, relabel.revision_to, relabel.request_to, relabel.patch_to)


@pytest.mark.parametrize(
    "planted",
    ("host-vertex:{revision}:host-v0:patch:" + "f" * 24, "host-debug-diagnostic:" + "f" * 24, "chain-source:host-patch:x:1:" + "f" * 24),
    ids=("typed", "direct", "chain-source"),
)
def test_a_deferred_move_whose_first_read_would_refuse_is_not_handed_out(planted, monkeypatch):
    """THAW_PROOF_V1: чужой токен в поле батча, которого не читают ни вид, ни подпись структуры (`schema_version`), ловится до того, как результат станет ответом.
    COMMIT не отдаёт результат, чьё первое чтение откажет позже мимо названного пересчёта: домен уходит без переноса, отказ назван (`THAW_PROOF_REFUSED`), а перенос
    родителя называет его (`ContentRelabelFailed` -> `PRODUCTION_CONTENT_RELABEL_FAILED`) и считает домен заново. Без порта (батч пиклом) то же доказывает точный обход."""

    from cftuv.envelope_batch_pack import graph_strings_from, pack
    from cftuv.envelope_content_store import THAW_PROOF_REFUSED, _relabeled_once, deferred_carried

    (fresh,), relabel = _at_widths(1, "0.25")
    batch = fresh.batch.plain() if hasattr(fresh.batch, "plain") else fresh.batch
    bad = fresh.with_changes(batch=dataclasses.replace(batch, schema_version=planted.format(revision=fresh.labels.revision)))
    _labels, move, _splices = _relabeled_once(fresh.labels, relabel.revision_to, relabel.request_to, relabel.patch_to)
    inner = pack((bad.batch, bad.vertex_normals))
    if inner.startswith(b"CGP1"):
        assert "f" * 24 in move.refusal_in_packed(inner, graph_strings_from)
        assert move.refusal_in_packed(pack((batch, fresh.vertex_normals)), graph_strings_from) == ""

    moved, paths = _paths(lambda: deferred_carried(bad, relabel))

    assert moved is bad and moved.labels.revision != relabel.revision_to
    assert paths == {store_module.LEAN_SPLICE_UNLEARNED: 1, store_module.THAW_PROOF_FULL_WALK: 1, THAW_PROOF_REFUSED: 1}  # байты не доказали, обход нашёл строку
    with pytest.raises(ContentRelabelFailed):
        carried_to_run(moved, relabel, digests=False)


def test_a_deferred_move_the_bytes_do_not_prove_is_proven_by_the_exact_walk_and_named(monkeypatch):
    """THAW_PROOF_V1: доказательство байтов консервативно; без него перенос проверяет точный обход, ответ тот же, а домен называет путь (`THAW_PROOF_FULL_WALK`)."""

    from cftuv.envelope_content_store import THAW_PROOF_FULL_WALK, deferred_carried
    from cftuv.envelope_host_labels import LabelMapV1

    from cftuv.envelope_batch_pack import pack

    (fresh,), relabel = _at_widths(2, "0.25")
    if not pack((fresh.batch, fresh.vertex_normals)).startswith(b"CGP1"):
        pytest.skip("without the port the batch is pickled, and every deferred move is proven by the exact walk")
    proven, by_bytes = _paths(lambda: deferred_carried(fresh, relabel))
    monkeypatch.setattr(LabelMapV1, "refusal_in_packed", lambda self, data, strings_from: "unproven")

    walked, by_walk = _paths(lambda: deferred_carried(fresh, relabel))

    assert THAW_PROOF_FULL_WALK not in by_bytes and by_walk[THAW_PROOF_FULL_WALK] == 1
    assert walked.materialized().batch == proven.materialized().batch


def test_the_fields_are_moved_one_by_one_as_the_whole_walk_moves_them_and_a_foreign_str_is_refused():
    from cftuv.envelope_content_store import _moved_state, _relabeled_once, _rewritten, lean_carried

    before, _cold, relabel = _pair(1)
    fresh = before.materialized(with_digest=False)
    _labels, move, _splices = _relabeled_once(fresh.labels, relabel.revision_to, relabel.request_to, relabel.patch_to)

    walked = _rewritten(dataclasses.replace(fresh, labels=None, batch=None), move).__dict__
    moved = _moved_state(fresh.__dict__, move)

    # `replace` строит результат конструктором: вид (поле вне конструктора) у него пуст, у переписанных по одному полей его нет вовсе - lean-перенос кладёт вид сам
    assert walked.pop("view") is None and moved.keys() == walked.keys(), set(moved) ^ set(walked)
    for name, value in walked.items():
        assert _fields_of(moved[name]) == _fields_of(value), name

    class Tag(str):
        pass

    foreign = fresh.with_changes(diagnostics=(*fresh.diagnostics, Tag("host-vertex:" + fresh.labels.revision + ":5")))
    assert lean_carried(foreign, relabel) == (foreign, False)


def _typed(value):
    """Значение с типом каждой части: быстрый путь обязан дать не только равное, но и того же типа (кортеж не список, массив не кортеж, дробь не float)."""

    if isinstance(value, (tuple, list)):
        return type(value), [_typed(item) for item in value]
    if hasattr(value, "typecode"):
        return type(value), value.typecode, list(value)
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return type(value), [_typed(getattr(value, item.name)) for item in dataclasses.fields(value)]
    return type(value), value


def test_a_value_moved_directly_is_the_value_and_the_types_the_whole_walk_gives():
    """Быстрые пути `_moved_value` (кортежи чисел, строк и пар «имя-число», slots-датаклассы ядра, массивы, дроби) дают то же, что обход `_rewritten`, с теми же типами."""

    from array import array
    from fractions import Fraction

    from cftuv.envelope_content_store import _moved_value, _relabeled_once, _rewritten

    before, _cold, relabel = _pair(1)
    fresh = before.materialized(with_digest=False)
    _labels, move, _splices = _relabeled_once(fresh.labels, relabel.revision_to, relabel.request_to, relabel.patch_to)
    old = "host-vertex:" + fresh.labels.revision + ":5"
    assert move(old) != old
    values = (
        (1.0, 2, True, None, Fraction(1, 3), b"\x00"),
        ((0.0, 1.0, 2.0), (3.0, 4.0, 5.0)),
        (old, "plain"),
        (("COUNTER", 3), (old, 4.5)),
        (("x", 1, 2), (old, (1.0,)), ()),
        ((old, "two"), (1, 2)),
        array("d", [1.0, 2.0]),
        fresh.parametric,
        fresh.alpha_interval,
        fresh.backend_record,
        (fresh.parametric, [old], {old: 1}),
    )
    for value in values:
        assert _typed(_moved_value(value, move)) == _typed(_rewritten(value, move)), value


def test_a_labeling_travels_as_its_bytes_taken_once_and_read_once_and_the_walk_names_one_it_cannot_rename():
    """LABELING_BY_BYTES_V1: запись идентичностей (в задаче домена из хранилища и в его ответе) снимается в байты один раз на объект записи, равные байты дают
    тот же объект записи (его карта переноса уже в памяти), а обход `_rewritten`, который строк записи не видит, называет её, а не пропускает молча."""

    from cftuv import envelope_host_labels as labels_module
    from cftuv.envelope_content_store import _relabeled_once, _rewritten
    from cftuv.envelope_host_labels import RelabelIncomplete
    from cftuv.envelope_slots_pickle import dumps

    before, _cold, relabel = _pair(1)
    labeling = before.materialized(with_digest=False).labels
    target = RelabelV1(relabel.revision_to, relabel.request_to, relabel.patch_to, labeling)

    first, second = pickle.loads(dumps(target)), pickle.loads(pickle.dumps(target))

    assert first == target == second and first.base is second.base and first.base == labeling
    assert labels_module._BYTES_OF[id(labeling)] == (labeling, labels_module.labeling_bytes(labeling))
    assert pickle.loads(pickle.dumps(relabel)) == relabel and relabel.base is None
    _labels, move, _splices = _relabeled_once(labeling, relabel.revision_to, relabel.request_to, relabel.patch_to)
    with pytest.raises(RelabelIncomplete, match="record of host identities"):
        _rewritten(("text", labeling), move)


def test_a_labeling_read_from_its_bytes_is_the_same_record_and_the_labeling_memory_follows_the_scene(monkeypatch):
    """LABELINGS_BY_SCENE_V1: байты записи - строки токенов кортежами, разбор даёт равную запись из `HostTokenV1`; память записей процесса растёт за наибольшим
    прогоном хранилища (`size_for`), меньший прогон её не сжимает, и до предела она не очищается (на полу 2048 родитель `cover.008` очищал её на каждом тике после правки)."""

    from cftuv import envelope_host_labels as labels_module
    from cftuv.envelope_host_labels import HostTokenV1

    monkeypatch.setattr(labels_module, "_BYTES_OF", {})
    monkeypatch.setattr(labels_module, "_OF_BYTES", {})
    before, _cold, _relabel = _pair(1)
    labeling = before.materialized(with_digest=False).labels

    data = labels_module.labeling_bytes(labeling)
    read = labels_module._labeling_of_bytes(data)

    assert read == labeling and read is not labeling and read.tokens and all(type(item) is HostTokenV1 for item in read.tokens)
    assert labels_module._labeling_of_bytes(data) is read and labels_module.labeling_bytes(read) is data
    assert labels_module.labeling_limit() == labels_module.LABELING_BYTES_LIMIT
    store = ContentStoreV1()
    store.size_for(1051)
    store.size_for(10)
    assert labels_module.labeling_limit() == labels_module.LABELINGS_PER_DOMAIN * 1051
    many = [dataclasses.replace(labeling, patch_id=number) for number in range(labels_module.LABELING_BYTES_LIMIT + 10)]
    for item in many:
        labels_module.labeling_bytes(item)
    assert len(labels_module._BYTES_OF) == len(many) + 2


def test_the_relabel_maps_follow_the_domains_the_process_relabels_and_give_up_stale_revisions_first():
    """RELABEL_MEMORIES_BY_STORE_V1: карт переноса процесс держит `max(256, 2 * доменов)` - в родителе за хранилищем по содержимому, в воркере за его памятью
    подготовок, по наибольшему источнику. Полная память не очищается целиком: уходят сперва карты устаревших ревизий, затем давние по обращению, и каждое
    вытеснение названо (RELABEL_FALLBACKS_NAMED_V1)."""

    from cftuv import envelope_host_labels as labels_module
    from cftuv.envelope_content_store import RELABEL_MAP_LRU_EVICTED, RELABEL_MAP_STALE_EVICTED, _relabeled_once, relabel_map_limit, size_relabel_memories

    before, _cold, relabel = _pair(1)
    labeling = before.materialized(with_digest=False).labels
    floor, request = store_module.RELABEL_MAP_LIMIT, relabel.request_to
    counted = labels_module.RELABEL_FALLBACKS

    def fill(count, revision):
        store_module._MAPS.clear()
        for patch in range(count):
            _relabeled_once(labeling, revision, request, patch)
        return len(store_module._MAPS)

    assert relabel_map_limit() == floor and fill(floor + 20, "rev-0") == floor
    assert counted == {RELABEL_MAP_LRU_EVICTED: 20} and (labeling, "rev-0", request, 19) not in store_module._MAPS and (labeling, "rev-0", request, 20) in store_module._MAPS
    _relabeled_once(labeling, "rev-0", request, 20)  # обращение: карта - последняя, давней по обращению уходит другая
    _relabeled_once(labeling, "rev-0", request, floor + 20)
    assert (labeling, "rev-0", request, 20) in store_module._MAPS and (labeling, "rev-0", request, 21) not in store_module._MAPS
    counted.clear()
    for number in range(1, store_module.RECENT_REVISIONS + 1):  # правки: новые ревизии; прежняя устаревает, когда последних по обращению уже RECENT_REVISIONS других
        _relabeled_once(labeling, f"rev-{number}", request, 0)
    recent = store_module.RECENT_REVISIONS
    assert {key[1] for key in store_module._MAPS} == {f"rev-{number}" for number in range(1, recent + 1)}
    assert counted == {RELABEL_MAP_LRU_EVICTED: recent - 1, RELABEL_MAP_STALE_EVICTED: floor - (recent - 1)}
    size_relabel_memories(200, "worker")
    assert relabel_map_limit() == 400 and labels_module.labeling_limit() == labels_module.LABELING_BYTES_LIMIT
    counted.clear()
    assert fill(floor + 20, "rev-9") == floor + 20 and RELABEL_MAP_LRU_EVICTED not in counted
    ContentStoreV1().size_for(1051)
    assert relabel_map_limit() == 2 * 1051 and labels_module.labeling_limit() == labels_module.LABELINGS_PER_DOMAIN * 1051
    size_relabel_memories(5, "worker")
    assert relabel_map_limit() == 2 * 1051


def _encoded(names, refs, revision, patch_id, move=None):
    """Байты маленького вида (одна грань, цепи `names`, ссылки `refs`) и его токен; `move` - те же байты после переименования строк."""

    from cftuv.envelope_production_view import DomainViewV1, structure_token
    from cftuv.envelope_production_weld import DomainVerticesV1
    from cftuv.envelope_view_bytes import encode_view

    move = move or (lambda text: text)
    positions, normals, faces = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)), ((0.0, 0.0, 1.0),) * 3, ((0, 1, 2),)
    walls = tuple((0, 1) for name in names if name.split(":")[1] == "WALL")
    chains = tuple((move(name), (move(f"v:{revision}:0"), move(f"v:{revision}:1"))) for name in names)
    view = DomainViewV1(None, DomainVerticesV1(patch_id, positions, normals, tuple(None if ref is None else move(ref) for ref in refs), walls, faces), faces, ((0.0, 0.0), (1.0, 0.0), (0.0, 1.0)), (0,), ((0, 1),), chains, move(revision))
    token = structure_token(view)
    return encode_view(view, token), token


def test_view_bytes_with_moved_texts_are_the_bytes_of_the_moved_view_or_none_when_the_order_or_the_texts_would_change():
    from cftuv.envelope_view_bytes import encode_view, relabeled_view_bytes
    from cftuv.envelope_production_view import _failed

    names, refs = ("boundary:SOURCE:Q1", "boundary:SOURCE:Q2", "boundary:WALL:Q3"), ("loc:Q:0", "loc:Q:1", None)

    def rename(text):
        return text.replace("Q", "R")

    data, _token = _encoded(names, refs, "Q", 4)
    expected, token = _encoded(names, refs, "Q", 9, rename)
    assert relabeled_view_bytes(data, rename, 9, token) == expected
    assert relabeled_view_bytes(data, lambda text: {"boundary:SOURCE:Q1": "boundary:SOURCE:Q9"}.get(text, text), 9, token) is None  # the chains change order
    assert relabeled_view_bytes(data, lambda text: {"boundary:SOURCE:Q2": "boundary:WALL:Q0"}.get(text, text), 9, token) is None  # a chain becomes a wall
    assert relabeled_view_bytes(data, lambda text: "loc:Q:0" if text == "loc:Q:1" else text, 9, token) is None  # two texts merge
    assert relabeled_view_bytes(encode_view(_failed("ADAPTER_EMPTY_BATCH", "none"), ""), rename, 9, token) is None
    memo, moves = {}, []

    def counted(text):
        moves.append(text)
        return rename(text)

    # память карты: тот же раздел строк на следующем шаге ширины не переписывается заново, а номер патча и токен - данные этого вызова
    assert relabeled_view_bytes(data, counted, 9, token, memo) == expected and moves and len(memo) == 1
    moves.clear()
    assert relabeled_view_bytes(data, counted, 9, token, memo) == expected and not moves
    assert relabeled_view_bytes(data, counted, 7, token, memo) == _encoded(names, refs, "Q", 7, rename)[0] and not moves


def test_every_field_of_a_result_is_classified_for_the_move():
    """Поле результата либо переписывается обходом строк, либо пересчитывается явно, либо не несёт идентичностей.

    Новое поле без решения — красный тест: дайджест или номер, не пересчитанные при переносе, остались бы
    устаревшими молча.
    """

    from cftuv.envelope_production_export import ProductionDomainResultV1

    rewritten_strings = {"domain_id", "outcome", "detail", "diagnostics", "vertex_normals", "batch", "counters"}
    # Аффинный сертификат (S6a) идёт в порядке ключей вершин: перенос переставляет его числа в порядок новых ключей (`relabeled_certificate`,
    # CONTENT_RELABEL_KEEPS_CERTIFICATE_V1) - `test_a_moved_certificate_is_the_certificate_of_a_cold_run_at_the_target_and_never_wider`.
    recomputed = {"patch_id", "content_digest", "offset_normals_digest", "labels", "structure_digest", "parametric"}
    # Присланный воркером вид и пикл батча несут чужие идентичности: перенос их НЕ переписывает, а сбрасывает (результат переноса
    # собран заново без них, воркер выводит их снова) - `test_a_moved_result_carries_neither_the_old_view_nor_the_old_batch_bytes`.
    # Вид байтами (VIEW_BYTES_V1) - тот же присланный вид: сбрасывается вместе с ним (`materialized`).
    dropped = {"view", "view_bytes", "heavy"}
    identity_free = {
        "normal",
        "source_normal",
        "chart_orientation",
        "offset_normal_law",
        "decal_topology_law",
        "seconds",
        "placement",
        "clip_memo",
        "station_memo",
        # Заверенный интервал ширины - числа и названия, ключей и идентичностей ревизии в нём нет.
        "alpha_interval",
        # Путь шага ширины (`FAST_HIT` / `FALLBACK:<причина>`) - метка запуска, идентичностей в ней нет.
        "step_path",
        # Запись бэкенда ядра (`BackendRecordV1`): числа и имена исходов, идентичностей хоста в них нет.
        "backend_record",
        # Метка класса обновления (WIDTH_REFRESH_LEAN_V1): флаг без идентичностей. Lean-результат получают переносом (`lean_carried`, CONTENT_LEAN_RELABEL_V1), а хранилище его не принимает (`LeanResultError`).
        "lean",
        # Ширина, на которой заморожены нормали смещения сдвинутой копии (WIDTH_REFRESH_INCREMENTAL_V1): число, ключей в нём нет; у настоящего результата 0.0, а сдвинутая копия lean и хранилищем не принимается.
        "normals_alpha",
        "uv_policy_id",
    }

    names = {item.name for item in dataclasses.fields(ProductionDomainResultV1)}

    assert names == rewritten_strings | recomputed | dropped | identity_free


def test_a_moved_unfolded_domain_keeps_its_offset_normals_under_the_new_names():
    before, cold, relabel = _pair(ROW - 1, lifted=1.0)
    assert before.offset_normal_law == "SOURCE_VERTEX_ANGLE_WEIGHTED_NORMAL_V1"

    moved = carried_to_run(before, relabel)

    assert result_projection(moved) == result_projection(cold)
    from cftuv_envelope.materialize.offset_normal import offset_normals_digest

    assert moved.offset_normals_digest == offset_normals_digest(moved.vertex_normals) != before.offset_normals_digest
    assert {name for name, _ in moved.vertex_normals} == {item.vert_key.value for item in moved.batch.vertices}


def test_a_moved_batch_is_self_consistent_for_the_kernel():
    """Дайджесты батча пересчитаны ядром: кодек читает батч и сверяет собственный дайджест."""

    from cftuv_envelope import GeometryBatchCodecV1
    from cftuv_envelope.canonical import canonical_json_bytes, geometry_batch_semantic_digest

    before, _cold, relabel = _pair(2)

    moved = carried_to_run(before, relabel)

    assert GeometryBatchCodecV1.loads(GeometryBatchCodecV1.dumps(moved.batch)) == moved.batch
    assert moved.batch.semantic_digest.value == geometry_batch_semantic_digest(moved.batch).sha256_hex
    assert moved.content_digest == hashlib.sha256(canonical_json_bytes(moved.batch)).hexdigest()
    assert moved.content_digest != before.content_digest
    assert moved.batch.semantic_digest != before.batch.semantic_digest


def test_nothing_of_the_old_identities_survives_in_a_moved_result():
    before, _cold, relabel = _pair(2)

    moved = carried_to_run(before, relabel)
    raw = pickle.dumps(moved)

    assert before.labels.revision.encode() not in raw
    assert before.labels.request_id.encode() not in raw
    old_tokens = {
        item.token for item in before.labels.tokens if item.token not in {n.token for n in moved.labels.tokens}
    }
    assert old_tokens and not any(token.encode() in raw for token in old_tokens)
    assert f"host-patch:{before.labels.revision}:{before.labels.patch_id}".encode() not in raw
    assert before.labels.tokens != moved.labels.tokens


def test_moving_to_the_same_identities_returns_the_same_object():
    before, _cold, _relabel = _pair(1)
    labels = before.labels

    same = RelabelV1(labels.revision, labels.request_id, labels.patch_id)

    assert carried_to_run(before, same) is before
    assert relabel_result(before, labels.revision, labels.request_id, labels.patch_id) is before
    # Другой id запроса при той же ревизии и том же патче переноса не требует: он метка вычисления.
    assert relabel_result(before, labels.revision, "another-request", labels.patch_id) is before


def test_a_refusal_is_moved_like_an_answer():
    """Отказ материализатора — тоже ответ: исход и деталь называют идентичности хоста, и они переписываются."""

    before, cold, relabel = _pair(2)
    revision = before.labels.revision
    refusal = dataclasses.replace(
        before,
        outcome="STATION_CHAIN_UNNAMED",
        batch=None,
        content_digest="",
        counters=(),
        vertex_normals=(),
        offset_normals_digest="",
        diagnostics=(),
        detail=f"vertex host-vertex:{revision}:5 of {before.domain_id}",
    )

    moved = carried_to_run(refusal, relabel)

    assert moved.outcome == "STATION_CHAIN_UNNAMED" and moved.batch is None and moved.content_digest == ""
    assert moved.detail == f"vertex host-vertex:{relabel.revision_to}:5 of {cold.domain_id}"
    assert moved.domain_id == cold.domain_id and moved.patch_id == cold.patch_id


# --------------------------------------------------------------------------
# Чего перенос не делает: называет
# --------------------------------------------------------------------------


def test_a_result_without_a_record_is_not_moved():
    before, _cold, relabel = _pair(1)
    bare = dataclasses.replace(before, labels=None)

    with pytest.raises(ContentRelabelFailed):
        carried_to_run(bare, relabel)
    # Свежий результат на подготовке из хранилища получает запись подготовки (`base`) и переносится.
    moved = carried_to_run(bare, dataclasses.replace(relabel, base=before.labels))
    assert moved.labels.revision == relabel.revision_to


def test_an_identity_of_the_host_outside_the_record_is_named_not_moved():
    before, _cold, relabel = _pair(1)
    foreign = dataclasses.replace(
        before, detail=f"stray host-v0:chain-use:{'0' * 24} in {before.labels.revision}"
    )

    with pytest.raises(ContentRelabelFailed, match="not in the record"):
        carried_to_run(foreign, relabel)


def test_a_chain_source_lineage_outside_the_record_is_named_not_moved():
    before, _cold, relabel = _pair(1)
    foreign = dataclasses.replace(before, detail=f"chain-source:host-patch:x:1:{'1' * 24}")

    with pytest.raises(ContentRelabelFailed):
        carried_to_run(foreign, relabel)


def test_a_str_subclass_in_a_result_is_named_not_skipped():
    """Обход переписывает `type(x) is str`; потомок `str` обход пропустил бы молча, поэтому он называется."""

    class Tag(str):
        pass

    before, _cold, relabel = _pair(1)
    foreign = dataclasses.replace(before, detail=Tag("host-vertex:" + before.labels.revision + ":5"))

    with pytest.raises(ContentRelabelFailed, match="str subclass"):
        carried_to_run(foreign, relabel)


def _walk(value, seen):
    """Каждый узел графа результата: датаклассы по полям, контейнеры по элементам."""

    if id(value) in seen:
        return
    seen.add(id(value))
    yield value
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        for item in dataclasses.fields(value):
            yield from _walk(getattr(value, item.name), seen)
    elif isinstance(value, dict):
        for key, item in value.items():
            yield from _walk(key, seen)
            yield from _walk(item, seen)
    elif isinstance(value, (tuple, list, set, frozenset)):
        for item in value:
            yield from _walk(item, seen)


def test_no_value_of_a_result_is_a_str_subclass_outside_the_enums():
    """Обход переноса видит `type(x) is str`: потомков `str` в настоящих батчах быть не должно (кроме перечислений)."""

    import enum

    results = []
    for lifted in (0.0, 1.0):  # плоские домены и развёрнутый (нормали вершин)
        bundle = with_revision(quad_row_bundle(ROW, lifted_corner=lifted), "row")
        results += [cold_domain(bundle, patch, EDGES)[0] for patch in range(ROW)]
    assert any(item.vertex_normals for item in results)

    strings = 0
    for result in results:
        for value in _walk(result, set()):
            if isinstance(value, str) and not isinstance(value, enum.Enum):
                assert type(value) is str, (type(value), value)
                strings += 1
    assert strings > 1000


# --------------------------------------------------------------------------
# Хранилище
# --------------------------------------------------------------------------


def test_the_store_is_process_local_and_refuses_every_serialisation():
    import copy

    store = ContentStoreV1()
    store.register_preparation("k", object(), object())

    for dump in (pickle.dumps, copy.copy, copy.deepcopy):
        with pytest.raises(TypeError, match="process-local"):
            dump(store)
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController

    with pytest.raises(TypeError, match="process-local"):
        pickle.dumps(EnvelopeDebugSessionController())


def _labeled():
    return SimpleNamespace(labels=object())


def test_the_store_serves_a_preparation_and_its_results_by_key():
    forgotten = []
    store = ContentStoreV1(on_forget=forgotten.append)
    prepared, labeling = object(), object()
    first, other = _labeled(), _labeled()

    entry = store.register_preparation("k", prepared, labeling)
    store.register_result("k", ("a",), first)
    store.register_result("k", ("a",), other)  # слот занимает первый
    store.register_result("k", ("b",), other)

    assert store.find("k") is entry and entry.prepared is prepared
    assert store.result("k", ("a",)) is first and store.result("k", ("b",)) is other
    assert store.result("k", ("c",)) is None and store.result("missing", ("a",)) is None
    assert store.key_of(prepared) == ("k", entry) and store.key_of(object()) is None
    assert store.holds(prepared) and store.holds(first) and store.holds(other)
    assert not store.holds(object())
    assert len(store) == 1 and store.result_count == 2
    # Результат без записи идентичностей в хранилище не принимается.
    store.register_result("k", ("z",), SimpleNamespace(labels=None))
    store.register_result("absent", ("a",), _labeled())
    assert store.result_count == 2
    assert store.register_preparation("k", object(), object()) is entry

    store.forget("k")

    assert len(store) == 0 and store.result_count == 0 and not store.holds(prepared)
    assert {id(item) for item in forgotten} == {id(prepared), id(first), id(other)}


def test_the_store_forgets_the_oldest_entry_and_the_oldest_result(monkeypatch):
    monkeypatch.setattr(store_module, "CONTENT_STORE_ENTRY_LIMIT", 2)
    monkeypatch.setattr(store_module, "CONTENT_STORE_RESULT_LIMIT", 3)
    forgotten = []
    store = ContentStoreV1(on_forget=forgotten.append)
    objects = {name: object() for name in "abc"}

    for name in "ab":
        store.register_preparation(name, objects[name], object())
        store.register_result(name, ("s",), _labeled())
        store.register_result(name, ("t",), _labeled())
    assert store.result_count == 3  # самый давний результат вытеснен
    store.find("a")  # обращение освежает давность записи
    store.register_preparation("c", objects["c"], object())

    assert len(store) == 2 and store.find("b") is None
    assert objects["b"] in forgotten and store.holds(objects["a"]) and store.holds(objects["c"])
    assert store.result_count <= 3


def test_clearing_the_store_forgets_every_object():
    forgotten = []
    store = ContentStoreV1(on_forget=forgotten.append)
    for name in "xyz":
        store.register_preparation(name, object(), object())
        store.register_result(name, ("s",), _labeled())

    store.clear()

    assert len(store) == 0 and store.result_count == 0 and len(forgotten) == 6
