"""PREVIEW_DEVIATION_NATIVE_V1: самопроверка превью (`deviation`) портом против питоновских `errors`.

Держится одно: при заказе `NATIVE` `DeviationV1` РАВЕН `DeviationV1` эталона до бита (числа, судимые, опровергнутые, номера доменов), потому что он кормит журнал доверия
(карантин, модель, меш). Равенство NaN - «оба NaN» (какой именно NaN - не число и ни в одном сравнении не участвует). Эталон - питоновский цикл `errors` в `deviation`
(`CFTUV_MESH_ASSEMBLY_BACKEND=PYTHON`).
"""

from __future__ import annotations

import dataclasses
import math
import random
import struct
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "kernel" / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "kernel" / "src"))

from cftuv import envelope_mesh_assembly as assembly  # noqa: E402
from cftuv import envelope_width_preview_model as pm  # noqa: E402
from test_native_preview_model import _random_sample  # noqa: E402

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or not hasattr(cftuv_native, "preview_deviation_errors"), reason="расширение cftuv_native не собрано (или собрано без preview_deviation_errors)"
)


def _number(value):
    return "nan" if isinstance(value, float) and math.isnan(value) else struct.pack("<d", value)


def _signature(check: pm.DeviationV1) -> tuple:
    """Все поля `DeviationV1`: числа по битам (NaN как «nan»), остальное как есть."""

    return tuple(
        _number(value) if isinstance(value, float) else value for value in (getattr(check, field.name) for field in dataclasses.fields(check))
    )


def _exact_run(model: pm.PreviewModelV1, rng: random.Random, alpha: float, *, damage: bool) -> pm.PreviewSampleV1:
    """Точный прогон того же ключа и тех же доменов на ширине `alpha`: предсказание модели плюс шум, где-то NaN, inf, -inf; часть доменов - без двойника."""

    positions, uvs, _live = pm.positions_and_uvs(model, alpha)
    positions = positions + np.array([[rng.gauss(0.0, 1e-4) for _ in range(3)] for _ in range(positions.shape[0])])
    uvs = uvs + np.array([[rng.gauss(0.0, 1e-4) for _ in range(2)] for _ in range(uvs.shape[0])]).reshape(-1, 2)
    if damage:
        for array in (positions, uvs):
            flat = array.reshape(-1)
            for _ in range(rng.randint(1, 3)):
                if flat.size:
                    flat[rng.randrange(flat.size)] = rng.choice((math.nan, math.inf, -math.inf))
    domains = tuple(
        dataclasses.replace(item, token="other") if rng.random() < 0.1 else item for item in model.base.domains
    )
    return dataclasses.replace(model.base, alpha=alpha, alpha_text=repr(alpha), positions=positions, uvs=uvs, domains=domains, cache={})


def _both(model, exact, monkeypatch):
    monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_NATIVE)
    native = pm.deviation(model, exact)
    monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_PYTHON)
    reference = pm.deviation(model, exact)
    return native, reference


@needs_native
def test_the_native_deviation_is_the_python_deviation_bit_for_bit_on_random_samples(monkeypatch):
    rng = random.Random(20261209)
    compared = damaged = judged = refuted = 0
    for _ in range(500):
        base, ledger = _random_sample(rng, alpha=rng.choice((0.25, 0.031, 1.5)))
        model = pm.build_model(base, ledger)
        if isinstance(model, pm.PreviewRefusalV1):
            continue
        for damage in (False, True):
            alpha = base.alpha * rng.choice((0.9, 0.97, 1.03, 1.1))
            exact = _exact_run(model, rng, alpha, damage=damage)
            native, reference = _both(model, exact, monkeypatch)
            assert _signature(native) == _signature(reference), (native, reference)
            compared += 1
            damaged += damage
            judged += reference.domains_checked
            refuted += bool(reference.refuted)
    assert compared > 300 and damaged > 150 and judged > 500 and refuted > 20, (compared, damaged, judged, refuted)
    assert not any(key[1] == pm.PREVIEW_DEVIATION_OPERATION for key in assembly.FALLBACKS), assembly.FALLBACKS


def _python_errors(domain, twin, positions, uvs, exact_positions, exact_uvs):
    """Эталон: питоновские `errors` `deviation`."""

    position = float(np.max(np.abs(positions[domain.vertices] - exact_positions[twin.vertices]), initial=0.0))
    uv = float(
        np.max(
            np.abs(uvs[domain.loop_start : domain.loop_start + domain.loop_count] - exact_uvs[twin.loop_start : twin.loop_start + twin.loop_count]),
            initial=0.0,
        )
    )
    return position, uv


def _pair(vertices, loop_start, loop_count, dtype=np.int32):
    return SimpleNamespace(vertices=np.asarray(vertices, dtype=dtype), loop_start=loop_start, loop_count=loop_count)


@needs_native
def test_the_native_errors_are_the_python_errors_on_edge_domains():
    """Пустой домен, домен из одной вершины, NaN, inf, -inf, inf - inf, нули и отрицательный нуль, int32 и int64."""

    rng = np.random.default_rng(5)
    positions = rng.normal(size=(12, 3))
    uvs = rng.normal(size=(9, 2))
    exact_positions = positions + rng.normal(size=(12, 3)) * 1e-3
    exact_uvs = uvs + rng.normal(size=(9, 2)) * 1e-3
    exact_positions[3, 1] = math.nan
    exact_positions[5, 0] = math.inf
    positions[5, 0] = math.inf
    exact_positions[7, 2] = -math.inf
    exact_uvs[4, 0] = math.inf
    positions[6] = -0.0
    exact_positions[6] = 0.0
    domains = [
        _pair([], 0, 0),
        _pair([1], 0, 0),
        _pair([0, 1, 2], 0, 3),
        _pair([3, 4], 3, 2),
        _pair([5], 4, 1),
        _pair([5, 6, 7], 5, 2, np.int64),
        _pair([6], 8, 1),
        _pair([11, 10, 9, 8], 0, 9, np.int64),
    ]
    twins = [
        _pair([], 2, 0),
        _pair([2], 5, 0),
        _pair([4, 5, 6], 0, 3),
        _pair([1, 2], 3, 2),
        _pair([5], 4, 1),
        _pair([7, 6, 5], 5, 2, np.int64),
        _pair([6], 8, 1),
        _pair([8, 9, 10, 11], 0, 9),
    ]
    answer = cftuv_native.preview_deviation_errors(positions, uvs, exact_positions, exact_uvs, domains, twins)
    mine = [np.frombuffer(item, dtype=np.float64).tolist() for item in answer]
    for number, (domain, twin) in enumerate(zip(domains, twins)):
        position, uv = _python_errors(domain, twin, positions, uvs, exact_positions, exact_uvs)
        assert _number(mine[0][number]) == _number(position), (number, "position", mine[0][number], position)
        assert _number(mine[1][number]) == _number(uv), (number, "uv", mine[1][number], uv)


@needs_native
@pytest.mark.parametrize(
    "case",
    ("vertex_outside", "vertex_negative", "loops_outside", "loops_negative", "size_differs", "positions_float32", "positions_two_columns", "not_contiguous", "not_a_list"),
)
def test_an_input_the_port_would_not_repeat_is_declined_by_name(case):
    positions, uvs = np.zeros((4, 3)), np.zeros((3, 2))
    domains, twins = [_pair([0, 1], 0, 2)], [_pair([0, 1], 0, 2)]
    if case == "vertex_outside":
        domains = [_pair([4], 0, 0)]
        twins = [_pair([0], 0, 0)]
    elif case == "vertex_negative":
        twins = [_pair([0, -1], 0, 2)]
    elif case == "loops_outside":
        domains = [_pair([0, 1], 2, 2)]
    elif case == "loops_negative":
        twins = [_pair([0, 1], -1, 2)]
    elif case == "size_differs":
        twins = [_pair([0], 0, 2)]
    elif case == "positions_float32":
        positions = positions.astype(np.float32)
    elif case == "positions_two_columns":
        positions = np.zeros((4, 2))
    elif case == "not_contiguous":
        positions = np.zeros((4, 6))[:, ::2]
    elif case == "not_a_list":
        domains = tuple(domains)
    with pytest.raises(cftuv_native.NativePortUnsupported):
        cftuv_native.preview_deviation_errors(positions, uvs, positions, uvs, domains, twins)


@needs_native
def test_a_declined_deviation_is_answered_by_the_python_loop_and_the_fallback_is_named(monkeypatch):
    rng = random.Random(11)
    for _ in range(50):
        base, ledger = _random_sample(rng, alpha=0.25)
        model = pm.build_model(base, ledger)
        if not isinstance(model, pm.PreviewRefusalV1) and model.base.domains:
            break
    exact = _exact_run(model, rng, 0.27, damage=False)
    positions, uvs, _live = pm.positions_and_uvs(model, 0.27)
    live = np.ones(len(model.base.domains), dtype=bool)
    twins = {(item.patch_id, item.domain_id): item for item in model.base.domains}
    # a twin whose vertices lie outside the exact array (the shape is the same): numpy would raise, the port declines by name and the Python loop answers
    first = model.base.domains[0]
    twins[(first.patch_id, first.domain_id)] = pm.relocated_domain(first, np.full(first.vertices.shape, exact.vertex_count + 3, dtype=np.int32), first.loop_start, ())
    monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_NATIVE)
    assembly.FALLBACKS.clear()
    assert pm._judged_errors(model, exact, positions, uvs, live, twins) == {}
    assert any(key[1] == pm.PREVIEW_DEVIATION_OPERATION for key in assembly.FALLBACKS), assembly.FALLBACKS


def test_the_python_order_answers_without_the_port(monkeypatch):
    rng = random.Random(3)
    for _ in range(50):
        base, ledger = _random_sample(rng, alpha=0.25)
        model = pm.build_model(base, ledger)
        if not isinstance(model, pm.PreviewRefusalV1):
            break
    exact = _exact_run(model, rng, 0.27, damage=False)
    monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_PYTHON)
    live = pm.positions_and_uvs(model, 0.27)
    assert pm._judged_errors(model, exact, live[0], live[1], live[2], {}) == {}
    assert pm.deviation(model, exact).refusal == ""
