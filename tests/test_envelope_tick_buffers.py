"""TICK_BUFFERS_V1: байты тика повторяют lean-результат без потерь, и обратный путь шима даёт тот же результат."""

from __future__ import annotations

import sys
from array import array
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / "kernel" / "src") not in sys.path:
    sys.path.insert(0, str(ROOT / "kernel" / "src"))

from cftuv.envelope_production_result import ProductionDomainResultV1, _refusal  # noqa: E402
from cftuv.envelope_tick_buffers import (  # noqa: E402
    TickBuffersUnsupported,
    decode_tick_buffers,
    encode_tick_buffers,
    tick_buffers_digest,
)
from cftuv_envelope.materialize.interval import AlphaIntervalV1  # noqa: E402
from cftuv_envelope.materialize.parametric import PARAMETRIC_LAW, ParametricCertificateV1  # noqa: E402


def _lean(view: bytes = b"CFVB-synthetic", **changes):
    certificate = ParametricCertificateV1(
        PARAMETRIC_LAW, Fraction(1, 40), 7, (), "", 2, 1, array("d", [0.0, -0.0, 1.5, 2.0, 3.0, -4.25]), array("d", [0.5, 0.25]),
        counters=(("PARAM_MOVING_VERTICES", 1),), approximate=("PARAM_NON_AFFINE_DEVELOPABLE_OFFSET",), approximate_rate=0.5, memo="HIT",
        vertex_limit_widths=array("d", [float("inf"), 0.03]), vertex_floor_widths=array("d", [float("-inf"), 0.02]),
    )
    fields = dict(
        patch_id=3, domain_id="patch:3/domain:0", outcome="MATERIALIZED", batch=None, detail="", counters=(("A", 1), ("B", -2)),
        normal=(0.0, 0.0, 1.0), diagnostics=("line one", "строка два"), source_normal=(0.0, -0.0, 1.0), chart_orientation="COORDINATE_CCW",
        offset_normal_law="", offset_normals_digest="e3b0", decal_topology_law="SILHOUETTE_TOPOLOGY_V1", clip_memo="OFF",
        alpha_interval=AlphaIntervalV1("CERTIFIED", "", 0.025, 0.02, None, 12, 0), structure_digest="ab" * 20, step_path="FAST_HIT",
        parametric=certificate, uv_policy_id="UV_DIRECT_STRIP_V1",
    )
    fields.update(changes)
    result = ProductionDomainResultV1(**fields)
    state = dict(result.__dict__)
    for name in ("batch", "vertex_normals", "content_digest", "view"):
        state.pop(name, None)
    state.update(view_bytes=view, lean=True)
    copy = object.__new__(ProductionDomainResultV1)
    copy.__dict__.update(state)
    return copy


def test_a_lean_result_round_trips_bit_for_bit():
    data = encode_tick_buffers(_lean())
    back = decode_tick_buffers(data, 3, "patch:3/domain:0")

    assert encode_tick_buffers(back) == data
    assert back.lean and back.view_bytes == b"CFVB-synthetic" and back.is_materialized
    assert back.parametric.position_slopes.tobytes() == array("d", [0.0, -0.0, 1.5, 2.0, 3.0, -4.25]).tobytes()
    assert back.alpha_interval == _lean().alpha_interval
    assert len(tick_buffers_digest(data)) == 64


def test_a_refusal_round_trips_without_a_view():
    refused = _refusal(3, "patch:3/domain:0", "EXACT_WORK_BUDGET_EXHAUSTED", "MATERIALIZE patch:3 ...")
    data = encode_tick_buffers(refused)
    back = decode_tick_buffers(data, 3, "patch:3/domain:0")

    assert encode_tick_buffers(back) == data
    assert back.outcome == "EXACT_WORK_BUDGET_EXHAUSTED" and not back.is_materialized


def test_every_answer_field_moves_the_digest():
    base = tick_buffers_digest(encode_tick_buffers(_lean()))
    for changes in (
        {"counters": (("A", 2), ("B", -2))}, {"diagnostics": ("line one",)}, {"step_path": "FALLBACK:NO_CERTIFICATE"},
        {"normal": (0.0, 0.0, -1.0)}, {"alpha_interval": None}, {"parametric": None}, {"structure_digest": ""},
    ):
        assert tick_buffers_digest(encode_tick_buffers(_lean(**changes))) != base, changes
    assert tick_buffers_digest(encode_tick_buffers(_lean(view=b"CFVB-other"))) != base


def test_what_the_bytes_would_not_repeat_is_named():
    with pytest.raises(TickBuffersUnsupported):
        encode_tick_buffers(_lean(counters=(("A", 1.0),)))
    with pytest.raises(TickBuffersUnsupported):
        encode_tick_buffers(_lean(view=None))
    with pytest.raises(TickBuffersUnsupported):
        decode_tick_buffers(encode_tick_buffers(_lean()) + b"\0", 3, "d")
