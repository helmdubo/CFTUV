"""CHORD_BUDGET_FROM_OFFSET_V1: the decal offset of the host as the exact text of the request field.

The Blender property is a float32: the panel's 0.02 is read as 0.019999999552965164. It must still be the reference offset (empty text:
keys, slots and the materialization request bit for bit as before), and 5 mm / 1 mm must be 1/200 / 1/1000, not binary fractions.
"""

from fractions import Fraction
import struct

import pytest

from cftuv.envelope_content_key import decal_offset_text, offset_key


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


def test_the_reference_offset_leaves_the_key_as_it_was_and_another_offset_is_its_last_element():
    key = ("patch", 3)
    assert offset_key(key, decal_offset_text(_float32(0.02))) is key
    assert offset_key(key, decal_offset_text(_float32(0.001))) == (*key, ("decal_offset", "1/1000"))
