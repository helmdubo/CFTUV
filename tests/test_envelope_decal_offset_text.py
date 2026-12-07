"""CHORD_BUDGET_FROM_OFFSET_V1: the decal offset of the host as the exact text of the request field.

The Blender property is a float32: the panel's 0.02 is read as 0.019999999552965164. It must still be the reference offset (empty text:
keys, slots and the materialization request bit for bit as before), and 5 mm / 1 mm must be 1/200 / 1/1000, not binary fractions.
"""

from fractions import Fraction
import struct

import pytest

from cftuv.envelope_content_key import OUTCOME_DECAL_OFFSET_OUT_OF_RANGE, DecalOffsetOutOfRange, decal_offset_text, offset_key


def _float32(value: float) -> float:
    return struct.unpack("<f", struct.pack("<f", value))[0]


@pytest.mark.parametrize(
    ("offset", "text"),
    [
        (None, ""), ("", ""), (0.02, ""), (_float32(0.02), ""), (Fraction(1, 50), ""), ("1/50", ""),
        (_float32(0.005), "1/200"), (0.005, "1/200"), (_float32(0.001), "1/1000"), (0.001, "1/1000"), (Fraction(1, 4000), "1/4000"),
        (0.1 + 0.2, "7500000000000001/25000000000000000"),  # not exact in float32: its own shortest decimal, 0.30000000000000004
    ],
)
def test_the_offset_text_reads_a_float32_panel_value_by_its_shortest_float32_decimal(offset, text):
    assert decal_offset_text(offset) == text


@pytest.mark.parametrize(
    "offset",
    [float("nan"), float("inf"), float("-inf"), 0.0, -0.0, _float32(-0.02), _float32(0.50000006), 1e30, "nan", "0", " ", Fraction(0), Fraction(51, 100)],
)
def test_an_unlawful_offset_is_the_named_refusal_not_a_bare_value_error(offset):
    with pytest.raises(DecalOffsetOutOfRange) as caught:
        decal_offset_text(offset)
    assert caught.value.outcome == OUTCOME_DECAL_OFFSET_OUT_OF_RANGE == "DECAL_OFFSET_OUT_OF_RANGE"
    assert str(caught.value).startswith("DECAL_OFFSET_OUT_OF_RANGE: ")


def test_the_panel_bounds_are_hard_and_lie_inside_the_kernel_range():
    import ast
    from pathlib import Path

    from cftuv.envelope_production_mesh import DECAL_OFFSET_MAX, DECAL_OFFSET_MIN
    from cftuv_envelope.contracts.metric import MAX_DECAL_OFFSET

    assert decal_offset_text(_float32(DECAL_OFFSET_MIN)) == decal_offset_text(DECAL_OFFSET_MIN) == "1/10000"
    assert decal_offset_text(_float32(DECAL_OFFSET_MAX)) == "1/2" and MAX_DECAL_OFFSET == Fraction(1, 2)
    source = (Path(__file__).resolve().parents[1] / "cftuv" / "envelope_production_operator.py").read_text(encoding="utf-8")
    group = next(node for node in ast.parse(source).body if isinstance(node, ast.ClassDef) and node.name == "HOTSPOTUV_DecalMeshSettings")
    offset = next(node.annotation for node in group.body if isinstance(node, ast.AnnAssign) and node.target.id == "offset")
    keywords = {item.arg: ast.unparse(item.value) for item in offset.keywords}
    assert (keywords.get("min"), keywords.get("max")) == ("DECAL_OFFSET_MIN", "DECAL_OFFSET_MAX") and "soft_max" not in keywords


def test_the_press_judges_the_offset_once_before_any_work():
    """Смещение вне закона - одна строка нажатия (`outcome` исключения), а не отказ ядра у каждого домена: прогон не трогает ни контроллер, ни пакет."""

    from cftuv.envelope_production_export import run_production

    class Untouched:
        def __getattr__(self, name):
            raise AssertionError(f"the press touched `{name}` before judging the offset")

    with pytest.raises(DecalOffsetOutOfRange):
        run_production(Untouched(), Untouched(), (), 1.0, source_object_key=0, source_data_key=0, density=None, decal_offset=float("nan"), domain_pool=Untouched())


def test_the_chord_receipt_line_counts_the_station_memo_labels_not_an_answer_counter():
    from types import SimpleNamespace

    from cftuv.envelope_production_report import CHORD_BUDGET_NM, chord_budget_lines

    rows = [SimpleNamespace(counters=((CHORD_BUDGET_NM, 250_000),), station_memo=label) for label in ("MISS", "HIT", "HIT", "")]
    rows.append(SimpleNamespace(counters=(), station_memo=""))
    expected = "[CFTUV][Production] CHORD: budget 0.2500 mm in effect on 4 domains (decal offset x 1/4), plans recomputed 1, from memory 2"
    assert chord_budget_lines(rows) == [expected] and chord_budget_lines(rows[-1:]) == []


def test_the_reference_offset_leaves_the_key_as_it_was_and_another_offset_is_its_last_element():
    key = ("patch", 3)
    assert offset_key(key, decal_offset_text(_float32(0.02))) is key
    assert offset_key(key, decal_offset_text(_float32(0.001))) == (*key, ("decal_offset", "1/1000"))
