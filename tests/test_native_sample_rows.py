"""PREVIEW_SAMPLE_ROWS_NATIVE_V1 (DRAG-FULL part 2d): the domain rows and origins of a preview sample built by the port against the host's Python.

What is executable here (synthetic fixtures only):
* on real lean runs (a drag of a row of quads, flat and unfolded, on the native route of the tick) the rows of `sample_of` under `NATIVE` equal the
  rows of the reference (`CFTUV_MESH_ASSEMBLY_BACKEND=PYTHON`, `_python_rows` + `domain_sample_of`) field by field: arrays by dtype, shape and
  bytes, floats by their bits, everything else by value and type; the origins are the same results;
* on random rows (certificates with and without numbers, of another width or shape, slopes as bytes and as `array('d')`, limits of every kind,
  intervals with fractions and without an upper end, wall splits at random places incl. repeated ones and the end) the port's rows equal the
  reference's the same way;
* a decline of the port is named (`FALLBACKS`) and the reference answers; on the drag frame's fast lane it is counted as
  `DRAG_FRAME_DECLINED_FINISH_SAMPLE_ROWS` and the panel line stays the fast lane's.
"""

from __future__ import annotations

import math
import random
import struct
import sys
from array import array
from fractions import Fraction
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src", ROOT / "tests"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

from cftuv import envelope_frame_tally as tally  # noqa: E402
from cftuv import envelope_mesh_assembly as assembly  # noqa: E402
from cftuv import envelope_width_preview_model as pm  # noqa: E402
from cftuv.envelope_production_result import PLACEMENT_REBASED  # noqa: E402
from cftuv_envelope.materialize.parametric import ParametricCertificateV1  # noqa: E402

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or not getattr(cftuv_native, "SAMPLE_ROWS_SCHEMA", 0), reason="расширение cftuv_native не собрано (или собрано без preview_sample_rows)"
)


def _value(value):
    if isinstance(value, np.ndarray):
        return ("array", value.dtype.str, value.shape, value.tobytes())
    if isinstance(value, float):
        return ("float", "nan" if math.isnan(value) else struct.pack("<d", value))
    return (type(value).__name__, value)


def _row(row) -> tuple:
    return tuple(_value(getattr(row, name)) for name in pm._DOMAIN_FIELDS)


def _rows(rows) -> list:
    return [_row(row) for row in rows]


# --------------------------------------------------------------------------
# random rows
# --------------------------------------------------------------------------


def _floats(rng, count, kind):
    values = [rng.choice((rng.uniform(-2.0, 2.0), 0.0, -0.0, math.inf)) for _ in range(count)]
    return array("d", values) if kind == "array" else struct.pack(f"<{count}d", *values)


def _certificate(rng, alpha, vertices, loops):
    kind = rng.random()
    if kind < 0.1:
        return None
    markers = ("PARAM_SOMETHING",) if kind < 0.2 else ()
    cert_alpha = alpha if rng.random() < 0.9 else alpha + Fraction(1, 7)
    vertex_count = vertices if rng.random() < 0.95 else vertices + 1
    store = rng.choice(("bytes", "array"))
    limits = rng.choice((None, "bytes", "array", "short"))

    def limit():
        if limits is None:
            return array("d")
        if limits == "short":
            return _floats(rng, max(0, vertices - 1), "bytes")
        return _floats(rng, vertices, limits)

    return ParametricCertificateV1(
        "LAW", cert_alpha, 1, markers, "", vertex_count, loops, _floats(rng, vertices * 3, store), _floats(rng, loops * 2, store),
        approximate=rng.choice(((), ("PARAM_NON_AFFINE_DEVELOPABLE_OFFSET",), ["PARAM_X"])), approximate_rate=rng.choice((0.0, 0.25, 3)),
        vertex_limit_widths=limit(), vertex_floor_widths=limit(),
    )


def _random_case(rng):
    alpha_text = rng.choice(("0.25", "0.2262", "1.5"))
    alpha = Fraction(alpha_text)
    results, keys, loop_counts, tokens, counts, partners, splits = [], [], [], [], [], [], []
    for number in range(rng.randint(1, 12)):
        vertices, loops = rng.randint(0, 6), rng.randint(0, 8)
        split = []
        if loops and rng.random() < 0.4:
            for _ in range(rng.randint(1, 3)):
                split.append((rng.randint(0, loops), rng.randrange(loops), rng.randrange(loops), rng.choice((0.5, 0.125, rng.random()))))
        interval = None if rng.random() < 0.2 else SimpleNamespace(
            status=rng.choice(("CERTIFIED", "AT_EVENT")), low=rng.choice((Fraction(1, 5), 0.1, 2)), high=rng.choice((None, Fraction(3, 2), 0.75)),
        )
        result = SimpleNamespace(
            patch_id=number * 3, domain_id=f"d{number}", alpha_interval=interval, parametric=_certificate(rng, alpha, vertices, loops),
            structure_digest=f"s{number}", normals_alpha=rng.choice((0.0, 0.3)),
        )
        if rng.random() < 0.2:
            del result.structure_digest
        results.append(result)
        keys.append((result.patch_id, result.domain_id))
        loop_counts.append(loops + len(split))
        tokens.append(f"t{number}")
        counts.append(vertices)
        partners.append(tuple(rng.randrange(12) for _ in range(rng.randint(0, 2))))
        splits.append(tuple(split))
    rng.shuffle(results)
    starts = [0]
    for count in counts:
        starts.append(starts[-1] + count)
    index = np.array([rng.randrange(100) for _ in range(starts[-1])], dtype=np.uint32)
    buffers = SimpleNamespace(index_array=index, vertex_starts=tuple(starts), domain_index=lambda number: index[starts[number]:starts[number + 1]])
    arrays = SimpleNamespace(domain_keys=tuple(keys), domain_loop_counts=tuple(loop_counts), domain_tokens=tuple(tokens))
    cut = rng.randint(0, len(keys))  # the tables may be shorter than the domains (the oracle's `number < len(...)`)
    return results, arrays, buffers, tuple(partners[:cut]), tuple(splits), alpha_text


@needs_native
def test_the_native_rows_are_the_python_rows_on_random_domains(monkeypatch):
    monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_NATIVE)
    rng = random.Random(20261210)
    seen_splits = 0
    for _ in range(300):
        results, arrays, buffers, partners, splits, alpha_text = _random_case(rng)
        answer = pm._native_rows(results, arrays, buffers, None, partners, splits, alpha_text, False)
        assert answer is not None and answer[1] is None
        reference = pm._python_rows(results, arrays, buffers, None, partners, splits, alpha_text)
        assert _rows(answer[0]) == _rows(reference)
        seen_splits += sum(1 for row in reference if row.wall_splits and row.uv_slopes is not None)
    assert seen_splits > 20, "the random rows exercise the wall split of the loop slopes"


@needs_native
def test_the_native_rows_keep_no_object_past_the_call(monkeypatch):
    """The 1000-tick memory gate of 2d found +2 blocks per domain per tick: PyO3 0.29's `PySlice::new` leaks its integers, which shows only past
    the small-int cache. Here the domains start past it (a padded index); the port must not grow the interpreter's blocks per call."""

    import gc

    monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_NATIVE)
    results, arrays, buffers, partners, splits, alpha_text = _random_case(random.Random(5))
    pad = 1000
    padded = SimpleNamespace(
        index_array=np.concatenate([np.zeros(pad, dtype=np.uint32), buffers.index_array]), vertex_starts=tuple(pad + start for start in buffers.vertex_starts),
    )

    def call():
        answer = pm._native_rows(results, arrays, padded, None, partners, splits, alpha_text, False)
        assert answer is not None and len(answer[0]) == len(arrays.domain_keys)

    for _ in range(20):
        call()
    gc.collect()
    before = sys.getallocatedblocks()
    for _ in range(200):
        call()
    gc.collect()
    assert (sys.getallocatedblocks() - before) / 200 < 0.5, "the port keeps objects past the call (a leaked reference)"


def test_no_native_source_builds_a_slice_by_pyo3s_leaking_constructor():
    """`PySlice::new` (PyO3 0.29) leaks its three integers; the native sources use `pyobj::slice`."""

    import re

    found = [
        f"{path.relative_to(ROOT)}:{number}"
        for path in sorted((ROOT / "native").rglob("*.rs"))
        if "target" not in path.relative_to(ROOT).parts
        for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1)
        if re.search(r"PySlice::new\s*\(", line)
    ]
    assert not found, found


# --------------------------------------------------------------------------
# real lean runs
# --------------------------------------------------------------------------


def _lean_runs():
    from cftuv.envelope_debug_session import EnvelopeDebugSessionController
    from cftuv.envelope_production_export import run_production
    from content_fixtures import with_revision
    from envelope_fixture_bundles import quad_row_bundle

    for lifted in (0.0, 1.0):
        bundle = with_revision(quad_row_bundle(5, lifted_corner=lifted), f"rows{lifted}")
        controller = EnvelopeDebugSessionController()

        def press(alpha, lean):
            return run_production(
                controller, bundle, frozenset(range(5)), alpha, source_object_key="object", source_data_key="mesh", density=None, workers=0, lean=lean,
                decal_offset=0.001,
            )

        press(0.25, False)
        for width in (0.2262, 0.231, 0.2405):
            yield press(width, True), width


def _arrays(run, width):
    from cftuv.envelope_content_key import decal_offset_text
    from cftuv.envelope_production_mesh import build_mesh_arrays
    from cftuv.envelope_tick_domain import frame_laws

    frame = frame_laws(str(float(width)), run.uv_policy_id, run.topology_law, decal_offset_text(0.001))
    return build_mesh_arrays(run.results, 0.001, reports=False, digest=False, frame=frame)


@needs_native
def test_the_native_sample_is_the_python_sample_on_lean_runs(monkeypatch):
    checked = 0
    for run, width in _lean_runs():
        arrays = _arrays(run, width)
        monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_NATIVE)
        finish: list = []
        native = pm.sample_of(run.results, arrays, key=("k",), alpha_text=str(float(width)), finish=finish)
        monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_PYTHON)
        reference = pm.sample_of(run.results, arrays, key=("k",), alpha_text=str(float(width)), finish=finish)
        assert not finish
        assert _rows(native.domains) == _rows(reference.domains) and native.domains
        assert native.origins.keys() == reference.origins.keys() and all(native.origins[key] is reference.origins[key] for key in native.origins)
        assert native.layout_digest == reference.layout_digest and native.positions.tobytes() == reference.positions.tobytes()
        checked += sum(1 for row in native.domains if row.slopes is not None)
        # MATERIALIZED_READ_IN_RUST_V1: the walk's materialized count over the host's own results (the mirror of the property, not a call per result)
        assert cftuv_native._core.lean_counter_totals_v1(list(run.results), PLACEMENT_REBASED, [])[:2] == tally.lean_counter_walk(run.results, PLACEMENT_REBASED)[:2]
    assert checked, "the lean runs carry certificates with numbers"


@needs_native
def test_a_declined_port_is_named_and_the_reference_answers(monkeypatch):
    monkeypatch.setenv(assembly.MESH_ASSEMBLY_ENVIRONMENT, assembly.MESH_ASSEMBLY_NATIVE)
    run, width = next(_lean_runs())
    arrays = _arrays(run, width)
    expected = _rows(pm.sample_of(run.results, arrays, key=("k",), alpha_text=str(float(width))).domains)
    monkeypatch.setattr(pm, "_DOMAIN_FIELDS", tuple(reversed(pm._DOMAIN_FIELDS)))
    before = sum(count for (outcome, operation), (count, _detail) in assembly.FALLBACKS.items() if operation == pm.PREVIEW_SAMPLE_ROWS_OPERATION)
    finish: list = []
    sample = pm.sample_of(run.results, arrays, key=("k",), alpha_text=str(float(width)), finish=finish)
    after = sum(count for (outcome, operation), (count, _detail) in assembly.FALLBACKS.items() if operation == pm.PREVIEW_SAMPLE_ROWS_OPERATION)
    assert finish == [pm.SAMPLE_ROWS_DECLINED] and after == before + 1
    monkeypatch.undo()
    assert _rows(sample.domains) == expected


@needs_native
def test_a_finish_decline_on_the_fast_lane_is_counted_by_name(monkeypatch):
    from cftuv import envelope_drag_frame as drag
    from cftuv.envelope_kernel_backend import TICK_DOMAIN_ENVIRONMENT
    from cftuv.envelope_production_export import _run_counters, production_timing_text
    from cftuv.envelope_width_mesh_preview import finish_live_run
    from tick_routes import skip_without_tick

    monkeypatch.delenv(TICK_DOMAIN_ENVIRONMENT, raising=False)
    monkeypatch.delenv(drag.DRAG_FRAME_ENV, raising=False)
    skip_without_tick()
    if drag._native() is None:
        pytest.skip(f"the fast lane needs the extension's drag frame (DRAG_FRAME_SCHEMA {drag.DRAG_FRAME_SCHEMA})")
    runs = list(_lean_runs())[:3]
    run, width = runs[-1]
    assert _run_counters(run.profile).get(drag.COUNTER_FAST), "the third lean tick of a drag takes the fast lane"
    monkeypatch.setattr(pm, "_DOMAIN_FIELDS", tuple(reversed(pm._DOMAIN_FIELDS)))
    live = finish_live_run(run, alpha=width, offset=0.001, key=("k",), displayed=None, previous=None, lean=True)
    counters = _run_counters(live.run.profile)
    assert counters.get(drag.COUNTER_DECLINED + "FINISH_" + pm.SAMPLE_ROWS_DECLINED) == 1 and live.sample.domains
    assert "drag frame: fast lane" in production_timing_text(live.run) and live.timing == production_timing_text(live.run)
    full, full_width = runs[0]
    live = finish_live_run(full, alpha=full_width, offset=0.001, key=("k",), displayed=None, previous=None, lean=True)
    assert live.run is full, "the full path names it in FALLBACKS only"
