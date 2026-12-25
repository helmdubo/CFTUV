"""Массовая запись штрихов GP: контракт GREASEPENCIL v3 и индексов sidecar.

Blender здесь нет, поэтому frame/drawing — записывающие двойники: они и есть
измерение. Равенство ДАННЫХ с прежней записью «штрих за штрихом» доказано не
здесь, а дампами GP на `building` (Blender 4.5) и смоках (4.3, 4.5):
`artifacts/gp_render_bulk/`.
"""

from __future__ import annotations

from fractions import Fraction
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from cftuv.debug import (
    _GP_V3_RADIUS_PER_PIXEL,
    GreasePencilDebugWriter,
    _GpStrokeBatch,
    _clear_gp_layer,
    _write_gp_strokes,
)
from cftuv.envelope_debug_renderer import _exact_float


def _point(x, y, z):
    return SimpleNamespace(x=x, y=y, z=z)


class _Attribute:
    def __init__(self, data_type, domain):
        self.data_type = data_type
        self.domain = domain
        self.written = {}
        self.data = self

    def foreach_set(self, field, values):
        self.written[field] = list(values)


class _Attributes:
    def __init__(self):
        self.items = {"position": _Attribute("FLOAT_VECTOR", "POINT")}

    def get(self, name):
        return self.items.get(name)

    def new(self, name, data_type, domain):
        self.items[name] = _Attribute(data_type, domain)
        return self.items[name]


class _V3Drawing:
    def __init__(self, stroke_count=0):
        self.strokes = [None] * stroke_count
        self.attributes = _Attributes()
        self.add_strokes_calls = []
        self.tagged = 0

    def add_strokes(self, sizes):
        self.add_strokes_calls.append(list(sizes))
        self.strokes = self.strokes + [None] * len(sizes)

    def tag_positions_changed(self):
        self.tagged += 1


SPECS = [
    ([_point(0, 0, 0), _point(1, 0, 0)], 3, 4, False),
    ([_point(0, 1, 0), _point(1, 1, 0), _point(2, 1, 0)], 0, 9, True),
]


def test_v3_frame_takes_all_strokes_in_one_add_strokes_and_array_writes():
    drawing = _V3Drawing()

    _write_gp_strokes(SimpleNamespace(drawing=drawing), SPECS)

    assert drawing.add_strokes_calls == [[2, 3]]
    attributes = drawing.attributes.items
    assert attributes["position"].written["vector"] == [
        0, 0, 0, 1, 0, 0, 0, 1, 0, 1, 1, 0, 2, 1, 0,
    ]
    assert attributes["radius"].written["value"] == [
        max(0.0005, 4 * _GP_V3_RADIUS_PER_PIXEL)
    ] * 2 + [max(0.0005, 9 * _GP_V3_RADIUS_PER_PIXEL)] * 3
    assert attributes["opacity"].written["value"] == [1.0] * 5
    assert attributes["material_index"].written["value"] == [3, 0]
    assert attributes["cyclic"].written["value"] == [False, True]
    assert (
        attributes["material_index"].data_type,
        attributes["material_index"].domain,
    ) == ("INT", "CURVE")
    assert (attributes["cyclic"].data_type, attributes["cyclic"].domain) == (
        "BOOLEAN",
        "CURVE",
    )
    assert drawing.tagged == 1


def test_v3_writes_the_attributes_the_per_stroke_path_created_even_when_trivial():
    """Все пять атрибутов нужны и тогда, когда значения нулевые/ложные.

    Запись «по одному» создавала `material_index`, `cyclic`, `opacity` и
    `radius` сеттером каждого штриха; дамп drawing на `building` сверяет набор
    атрибутов побитово, и пропуск «лишнего» нуля его бы изменил.
    """

    drawing = _V3Drawing()

    _write_gp_strokes(
        SimpleNamespace(drawing=drawing),
        [([_point(0, 0, 0), _point(1, 0, 0)], 0, 1, False)],
    )

    assert set(drawing.attributes.items) == {
        "position",
        "radius",
        "opacity",
        "material_index",
        "cyclic",
    }


def test_v3_refuses_a_drawing_that_already_has_strokes():
    with pytest.raises(RuntimeError, match="empty drawing"):
        _write_gp_strokes(SimpleNamespace(drawing=_V3Drawing(1)), SPECS)


def test_frame_without_a_drawing_is_a_named_failure():
    with pytest.raises(RuntimeError, match="frame has no drawing"):
        _write_gp_strokes(SimpleNamespace(drawing=None), SPECS)


def test_batch_add_on_a_frame_without_a_drawing_is_the_same_named_failure():
    with pytest.raises(RuntimeError, match="frame has no drawing"):
        _GpStrokeBatch().add(
            SimpleNamespace(drawing=None), [_point(0, 0, 0), _point(1, 0, 0)], 0
        )


def _writer(frames):
    writer = GreasePencilDebugWriter.__new__(GreasePencilDebugWriter)
    writer._frames = frames
    writer._batch = _GpStrokeBatch()
    return writer


def test_stroke_count_of_a_frame_without_a_drawing_is_the_same_named_failure():
    with pytest.raises(RuntimeError, match="frame has no drawing"):
        _writer({"a": SimpleNamespace(drawing=None)}).stroke_count()


def test_stroke_count_adds_the_pending_strokes_to_the_written_ones():
    written, fresh = SimpleNamespace(drawing=_V3Drawing(2)), SimpleNamespace(drawing=_V3Drawing())
    writer = _writer({"a": written, "b": fresh})
    writer._batch.add(fresh, [_point(0, 0, 0), _point(1, 0, 0)], 0)

    assert writer.stroke_count() == 3


FIXED = "a frame of a fixed duration"


class _Frames(list):
    """Кадры слоя, как в Blender 4.5: кадр сразу за кадром с длительностью не снимается, а становится завершающим.
    Снять завершающий нельзя, поэтому такая попытка роняет тест, а не крутит цикл."""

    def remove(self, frame_number):
        at = next(i for i, item in enumerate(self) if item.frame_number == frame_number)
        if self[at].drawing is None:
            pytest.fail("remove() of an end frame")
        if at and self[at - 1].fixed:
            self[at].drawing = None
        else:
            del self[at]


def _layers(*rows):
    data = SimpleNamespace(layers=[])
    for row in rows:
        frames = _Frames(SimpleNamespace(frame_number=n, drawing=_V3Drawing() if drawn else None, fixed=drawn == FIXED)
                         for n, drawn in enumerate(row))
        data.layers.append(SimpleNamespace(id_data=data, frames=frames))
    return data.layers


@pytest.mark.parametrize("rows", [
    [(True, False)],
    [(True, False, True)],
    [(True,), (True, False)],  # в соседнем слое: снятие кадров первого портит и его
])
def test_clearing_beside_an_end_frame_is_a_named_failure_that_removes_nothing(rows):
    layers = _layers(*rows)

    with pytest.raises(RuntimeError, match="object has an end frame: press Clear and build again"):
        _clear_gp_layer(layers[0])

    assert [len(layer.frames) for layer in layers] == [len(row) for row in rows]


@pytest.mark.parametrize("row", [(True, True, True), (True, FIXED, True), (FIXED, FIXED, FIXED)])
def test_clearing_a_layer_without_an_end_frame_leaves_no_frames_in_it_alone(row):
    layers = _layers(row, (True,))

    _clear_gp_layer(layers[0])

    assert [len(layer.frames) for layer in layers] == [0, 1]


def test_empty_batch_writes_nothing():
    drawing = _V3Drawing()

    _write_gp_strokes(SimpleNamespace(drawing=drawing), [])

    assert drawing.add_strokes_calls == []


def test_batch_hands_out_the_index_the_stroke_will_have_in_its_frame():
    """Индекс в sidecar — число штрихов кадра к моменту добавления.

    Штрих короче двух точек не рисуется и индекса не занимает: `None`, как и
    при записи по одному.
    """

    frame_a = SimpleNamespace(drawing=_V3Drawing())
    frame_b = SimpleNamespace(drawing=_V3Drawing())
    batch = _GpStrokeBatch()
    line = [_point(0, 0, 0), _point(1, 0, 0)]

    assert batch.add(frame_a, line, 0) == 0
    assert batch.add(frame_b, line, 0) == 0
    assert batch.add(frame_a, [_point(0, 0, 0)], 0) is None
    assert batch.add(frame_a, line, 0, cyclic=True) == 1
    assert batch.pending() == 3
    assert frame_a.drawing.add_strokes_calls == []


def test_batch_flush_writes_each_frame_once_and_empties_itself():
    frame_a = SimpleNamespace(drawing=_V3Drawing())
    frame_b = SimpleNamespace(drawing=_V3Drawing())
    batch = _GpStrokeBatch()
    line = [_point(0, 0, 0), _point(1, 0, 0)]
    batch.add(frame_a, line, 0)
    batch.add(frame_b, line, 0)
    batch.add(frame_a, line, 0)

    batch.flush()

    assert frame_a.drawing.add_strokes_calls == [[2, 2]]
    assert frame_b.drawing.add_strokes_calls == [[2]]
    assert batch.pending() == 0
    batch.flush()
    assert frame_a.drawing.add_strokes_calls == [[2, 2]]


def test_batch_index_continues_after_a_frame_that_already_has_strokes():
    frame = SimpleNamespace(drawing=_V3Drawing(2))
    batch = _GpStrokeBatch()

    assert batch.add(
        frame, [_point(0, 0, 0), _point(1, 0, 0)], 0
    ) == 2
    with pytest.raises(RuntimeError, match="empty drawing"):
        batch.flush()
    assert frame.drawing.add_strokes_calls == []


class _CountingSympy:
    def __init__(self):
        self.calls = []

    def sympify(self, expression):
        self.calls.append(expression)
        return Fraction(expression)


def test_exact_coordinate_is_parsed_once_per_distinct_string():
    """10 336 координат `building` — это 490 разных строк.

    Разбор строки в sympy стоил 3.8 с из 4.6 с отрисовки; функция чистая, так
    что повтор строки обязан быть обращением к памяти, а не к парсеру.
    """

    sympy = _CountingSympy()
    _exact_float.cache_clear()

    values = [
        _exact_float(text, sympy)
        for text in ("1/3", "2", "1/3", "2", "1/3")
    ]

    assert values == [float(Fraction(1, 3)), 2.0] * 2 + [float(Fraction(1, 3))]
    assert sympy.calls == ["1/3", "2"]
    _exact_float.cache_clear()


def test_exact_coordinate_reads_the_v2_canon_text_the_kernel_writes(monkeypatch):
    """Строка канона V2 (`Sqrt(Rational(P, Q))`, знак впереди) - не `srepr`: `sympify` читал её как неопределённую функцию `Sqrt`, и `float` падал.

    Читатель строки - тот же, что её пишет (`ExactScalar.as_expr`); рациональные строки и прежняя форма идут прежним путём.
    """

    import sympy

    monkeypatch.syspath_prepend(str(Path(__file__).resolve().parents[1] / "kernel" / "src"))
    from cftuv_envelope.reference.native_exact import RadicalSumV1, canonical_text

    with pytest.raises(TypeError):
        float(sympy.sympify("Sqrt(Rational(2, 1))"))  # красный контроль: прежний разбор строки V2 не читал
    _exact_float.cache_clear()
    for square, sign in ((Fraction(2), 1), (Fraction(81, 5), -1), (Fraction(65537**2 * 100003), 1), (Fraction(14, 9), -1)):
        text = canonical_text(RadicalSumV1.sqrt_of_rational(square).scaled(sign))
        assert text == ("-" if sign < 0 else "") + f"Sqrt(Rational({square.numerator}, {square.denominator}))"
        assert _exact_float(text, sympy) == pytest.approx(sign * math.sqrt(square), rel=1e-14)
    assert _exact_float("Rational(-5, 4)", sympy) == -1.25
    assert _exact_float("Mul(Rational(9, 5), Pow(Integer(5), Rational(1, 2)))", sympy) == pytest.approx(9 / 5 * math.sqrt(5), rel=1e-14)
    _exact_float.cache_clear()
