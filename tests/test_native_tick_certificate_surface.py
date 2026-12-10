"""TICK_CERTIFICATE_SURFACE_V1 executed with no corpus: the drag certificate of a domain lifted onto its source triangles (`certificate_surface.rs`) against the
reference's `produce_domain`, byte for byte (TICK_BYTES_NORMALIZED_V1), on the synthetic domains of the kernel's own factories.

Per case one history of widths on a reference side and a tick side (each its own preparation, as the product has them): a grid of factors of the requested width, then,
for every window the reference certifies, the widths just inside both ends of it, the middle, and the two ends themselves (the exact floats the window names). The tick
must answer natively where the reference answers a certificate, its bytes must be the reference's, and the history must reach the branch the case stands for:
the certificate that is OK with clip node slopes and with clip fact slopes, a developable one with a normal rate above zero, `PARAM_WINDOW_NOT_CERTIFIED` at an event,
`PARAM_NON_AFFINE_CLIP_NODE`. The branches no synthetic domain reaches (`PARAM_CLIP_REFUSED`, `PARAM_CLIP_STRUCTURE_CHANGED`, `PARAM_NON_AFFINE_CLIP_FACT`,
`PARAM_NON_AFFINE_LIFT_ON_EDGE`, `PARAM_LIFT_UNSUPPORTED`) are the Rust unit tests of `certificate_surface.rs` on hand-built cuts, with the expected values of the oracle.

A step memo hit (a width strictly inside the window an earlier width recorded) reads the templates of that width and not its own: its bytes must be the bytes of a
fresh handle that computes the same width cold.

The tests skip where the extension is not built (`cftuv_native`), or is built before the surface certificate.
"""

from __future__ import annotations

import sys
from collections import Counter
from decimal import Decimal
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for entry in (ROOT, ROOT / "kernel" / "src", ROOT / "kernel" / "tests"):
    if str(entry) not in sys.path:
        sys.path.insert(0, str(entry))

cftuv_native = pytest.importorskip("cftuv_native")
pytest.importorskip("cftuv_envelope")

ROUTE = ("r0a", "r0b")
FACTORS = ("1", "0.31", "0.47", "0.62", "0.74", "0.83", "0.91", "0.97", "1.003", "1.04", "1.11", "1.23", "1.41", "1.7", "2.3", "3.1", "1")
INSIDE = (Fraction(1, 10**9), Fraction(1, 10**5), Fraction(1, 300), Fraction(1, 17), Fraction(1, 2))
MAX_WINDOWS = 8


@pytest.fixture(autouse=True)
def _a_host_patch_name(monkeypatch):
    """The tick answers a domain whose owner is a host patch (`host-patch:<revision>:<n>`, `host_patch_id`): the factories name theirs `patch`."""

    import reference_factories

    real = reference_factories.PatchId
    monkeypatch.setattr(reference_factories, "PatchId", lambda value: real("host-patch:straight-fixture:0" if value == "patch" else value))


def _developable(make, alpha, *arguments):
    def build():
        import developable_factories as factories
        from developable_route import developable_domain

        return developable_domain(getattr(factories, make)(*arguments), ROUTE, alpha="1"), alpha

    return build


def _fixture(name):
    def build():
        import materialize_factories as factories

        return factories.load_fixture(name), None

    return build


# case -> (domain, width, what its history must have reached)
CASES = {
    "fold": (_developable("fold_strip", "0.3"), {"OK", "developable rate>0", "PARAM_WINDOW_NOT_CERTIFIED"}),
    "slant": (_developable("slant_fold", "0.7"), {"OK", "developable rate>0", "clip node slopes", "clip fact slopes", "PARAM_WINDOW_NOT_CERTIFIED"}),
    "kinked": (_developable("kinked_fold_strip", "2.5", 0.25), {"OK", "developable rate>0", "clip fact slopes", "PARAM_NON_AFFINE_CLIP_NODE"}),
    "spiral3": (_developable("spiral_strip", "0.3", 3), {"OK", "clip node slopes", "clip fact slopes", "PARAM_NON_AFFINE_CLIP_NODE", "PARAM_WINDOW_NOT_CERTIFIED"}),
    "mesh2": (_fixture("mesh2_patch0_cut_fans_v1"), {"OK", "PARAM_WINDOW_NOT_CERTIFIED"}),
}


def _text(value: Fraction | Decimal) -> str:
    if isinstance(value, Fraction):
        value = Decimal(value.numerator) / Decimal(value.denominator)
    return format(value, "f")


def _prepared(case):
    from cftuv.envelope_production_task import prepare_for_production_recorded

    (snapshot, request), alpha = case()
    prepared = prepare_for_production_recorded(snapshot, request)[0]
    return snapshot, request, alpha, prepared


def _ticks(snapshot, request, prepared_of, widths, *, fresh):
    """`[(backend, outcome, normalized bytes | None, certificate | None)]` per width on a handle of one preparation, or on a handle of its own per width
    (`fresh`: every width computed cold)."""

    from cftuv.envelope_production_result import PRODUCTION_TOPOLOGY_LAW, PRODUCTION_UV_POLICY
    from cftuv.envelope_production_task import produce_domain
    from cftuv.envelope_tick_domain import ticked
    from tools import native_tick_gate as gate

    prepared = prepared_of()
    domain_id = prepared.compilation.plan_key.patch_domain_id.value
    patch_no = int(prepared.compilation.owner_patch_id.value.rsplit(":", 1)[1])
    holder = None if fresh is None else gate._tick_holder(prepared)

    def reference(width):
        return produce_domain(patch_no, domain_id, prepared, width, lean=True, backend="NATIVE")

    found = []
    for width in widths:
        if fresh:
            holder = gate._tick_holder(prepared)
        if holder is None:
            result, backend = reference(width), "REFERENCE"
            raw = None
        else:
            holder.raw = None
            result, backend = ticked(
                holder, lambda width=width: reference(width), patch_no, domain_id, width,
                uv_policy_id=PRODUCTION_UV_POLICY, topology_law=PRODUCTION_TOPOLOGY_LAW, decal_offset="",
            )
            raw = holder.raw if backend == "NATIVE" else None
        data = gate.tick_bytes_of(result, raw)
        found.append((backend, str(result.outcome), None if data is None else gate.normalized_tick_bytes(data), data, getattr(result, "parametric", None)))
    return found


def _windows(snapshot, request, base, scout):
    """The certified windows the reference sees over the grid of widths: `{(low hex, high hex | None)}` in the order met."""

    from cftuv.envelope_production_task import produce_domain
    from tools import native_tick_gate as gate

    domain_id = scout.compilation.plan_key.patch_domain_id.value
    patch_no = int(scout.compilation.owner_patch_id.value.rsplit(":", 1)[1])
    found = {}
    for factor in FACTORS:
        width = str(base * Decimal(factor))
        window = gate.interval_of(produce_domain(patch_no, domain_id, scout, width, lean=True, backend="NATIVE"))
        if window is not None and window[0] == "CERTIFIED":
            found[(window[1], window[2])] = None
    return list(found)


def _widths_of(windows, base):
    """The grid, then in every window (at most `MAX_WINDOWS`) the widths just inside both ends, the middle and the ends themselves."""

    widths = [str(base * Decimal(factor)) for factor in FACTORS]
    for low_hex, high_hex in windows[:MAX_WINDOWS]:
        low = Fraction(float.fromhex(low_hex))
        if high_hex is None:
            widths.append(_text(low + Fraction(1, 10**6)))
            continue
        high = Fraction(float.fromhex(high_hex))
        for part in INSIDE:
            widths.append(_text(low + (high - low) * part))
            widths.append(_text(high - (high - low) * part))
        # exactly at the ends: the window's floats, as the exact decimal text they have
        widths.extend(format(Decimal(float.fromhex(end)), "f") for end in (low_hex, high_hex) if float.fromhex(end) > 0)
    return [width for width in widths if Decimal(width) > 0]


def _marks(certificate) -> set[str]:
    """What branch of the certificate the reference's answer is."""

    if certificate is None:
        return {"no certificate"}
    markers = [str(marker) for marker in certificate.markers]
    if markers:
        return set(markers)
    found = {"OK"}
    counters = dict(certificate.counters)
    if counters.get("PARAMETRIC_CLIP_NODE_SLOPES"):
        found.add("clip node slopes")
    if counters.get("PARAMETRIC_CLIP_FACT_SLOPES"):
        found.add("clip fact slopes")
    if certificate.approximate and certificate.approximate_rate > 0:
        found.add("developable rate>0")
    return found


_FIRST_ANSWER: list = []


def _native_wheel(case):
    """The case prepared, or a skip where the extension is not built (the module is skipped whole) or predates the certificate of a surface domain: it answers a
    domain of that kind with the sticky decline `NOT_PORTED:CERTIFICATE_SURFACE` (the extension has no schema constant for it, so it is asked once, on a slanted fold)."""

    if not hasattr(cftuv_native, "tick_domain_open_v1"):
        pytest.skip("the extension has no native domain tick")
    if not _FIRST_ANSWER:
        snapshot, request, alpha, _scout = _prepared(CASES["slant"][0])
        from cftuv.envelope_production_task import prepare_for_production_recorded

        _FIRST_ANSWER.append(_ticks(snapshot, request, lambda: prepare_for_production_recorded(snapshot, request)[0], [alpha], fresh=False)[0][0])
    if _FIRST_ANSWER[0] != "NATIVE":
        pytest.skip(f"the extension predates TICK_CERTIFICATE_SURFACE_V1 ({_FIRST_ANSWER[0]})")
    snapshot, request, alpha, scout = _prepared(case)
    base = Decimal(alpha) if alpha is not None else Decimal(str(scout.requested_alpha.value))
    return snapshot, request, base, scout

@pytest.mark.parametrize("name", sorted(CASES))
def test_the_surface_certificate_is_the_references_bytes_in_and_at_the_ends_of_its_windows(name):
    from cftuv.envelope_production_task import prepare_for_production_recorded
    from tools import native_tick_gate as gate

    case, expected = CASES[name]
    snapshot, request, base, scout = _native_wheel(case)
    windows = _windows(snapshot, request, base, scout)
    assert windows, f"{name}: the reference certifies no window: the history would prove nothing"
    widths = _widths_of(windows, base)

    def prepare():
        return prepare_for_production_recorded(snapshot, request)[0]

    reference = _ticks(snapshot, request, prepare, widths, fresh=None)
    native = _ticks(snapshot, request, prepare, widths, fresh=False)
    reached: Counter = Counter()
    for width, ref, tick in zip(widths, reference, native, strict=True):
        assert tick[0] == "NATIVE", f"{name} at {width}: the tick declined ({tick[0]}) where the reference answered {ref[1]}"
        assert tick[1] == ref[1], (name, width, ref[1], tick[1])
        assert tick[2] == ref[2], (name, width, gate.tick_bytes_difference(ref[3], tick[3]))
        reached.update(_marks(ref[4]))
    assert expected <= set(reached), (name, "the history did not reach", sorted(expected - set(reached)), dict(reached))


@pytest.mark.parametrize("name", ["slant", "spiral3"])
def test_a_step_memo_hit_is_the_references_hit_and_a_cold_width_is_the_references_cold_width(name):
    """The surface answer's step memo: a width records its templates, the widths strictly inside its window read them (the limits of a cut point are the recording
    width's floats), so a hit is not always the bytes of a cold compute - it is the bytes of the REFERENCE's hit, and a width computed cold (a handle that saw no other
    width) is the reference's cold bytes. The history takes the width again and the ends of the window (not strictly inside: their own record) too."""

    from cftuv.envelope_production_task import prepare_for_production_recorded

    case, _ = CASES[name]
    snapshot, request, base, scout = _native_wheel(case)
    windows = [window for window in _windows(snapshot, request, base, scout) if window[1] is not None]
    assert windows, f"{name}: no bounded certified window"
    widths = []
    for low_hex, high_hex in windows[:3]:
        low, high = Fraction(float.fromhex(low_hex)), Fraction(float.fromhex(high_hex))
        middle = _text(low + (high - low) / 2)
        widths += [middle, _text(low + (high - low) / 17), _text(high - (high - low) / 17), middle, format(Decimal(float.fromhex(low_hex)), "f"), middle]

    def prepare():
        return prepare_for_production_recorded(snapshot, request)[0]

    warm = _ticks(snapshot, request, prepare, widths, fresh=False)
    reference = _ticks(snapshot, request, prepare, widths, fresh=None)
    cold = _ticks(snapshot, request, prepare, widths, fresh=True)
    cold_reference = [_ticks(snapshot, request, prepare, [width], fresh=None)[0] for width in widths]
    stale = 0
    for width, hot, ref, fresh, ref_cold in zip(widths, warm, reference, cold, cold_reference, strict=True):
        assert hot[0] == fresh[0] == "NATIVE", (name, width, hot[0], fresh[0])
        assert hot[2] == ref[2], (name, width, "a hit is not the reference's hit")
        assert fresh[2] == ref_cold[2], (name, width, "a cold width is not the reference's cold width")
        stale += hot[2] != fresh[2]
    if name == "spiral3":
        assert stale, "no width read a recorded template that differs from its own: the hit path was not exercised"