"""The native slopes of the facts before the cut (FACT_SLOPES_NATIVE_V1, `native/cftuv-python/src/fact_slopes.rs`) against the reference `parametric._fact_slopes_of`
with `_fact_floats`: the same `(found, floats)` object for object (shared station and transverse objects, the module's `_ZERO` and `_ZERO_PAIR`), or the same
`ParametricRefusal`, on every call the drag certificates of the kernel's cases make, two widths each. The identity of a line decides which formulas are one
(`id(line)`): a `copy.copy` of a line at a rung is another formula in both. An input the port does not carry is a named decline and the reference answers;
an older wheel (`FACT_SLOPES_SCHEMA` 0) and the PYTHON stage take the reference by rule.
"""

from __future__ import annotations

import copy
import dataclasses
import sys
from decimal import Decimal
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT / "kernel" / "src", ROOT / "kernel" / "tests", ROOT / "tests"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "FACT_SLOPES_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без fact_slopes)"
)


@pytest.fixture
def approved():
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    assert op.status() == "available", op.status()
    yield
    op.refresh()


def _reference(frame_faces, cycles, layout, key_slope, rungs, roots):
    from cftuv_envelope.materialize import parametric

    found = parametric._fact_slopes_of(frame_faces, cycles, layout, key_slope, rungs, roots)
    return found, parametric._fact_floats(found)


def _outcome(function, *arguments):
    from cftuv_envelope.materialize import parametric

    try:
        return ("ok", function(*arguments))
    except parametric.ParametricRefusal as exc:
        return ("raise", (type(exc).__name__, exc.name, exc.detail, str(exc)))


def _sharing(found, item) -> list:
    """The slots grouped by the identity of their pair's `item`-th object: which slots hold the same object."""

    groups: dict = {}
    for index, pair in enumerate(found.values()):
        groups.setdefault(id(pair[item]), []).append(index)
    return sorted(groups.values())


def _same(reference, native) -> None:
    from cftuv_envelope.materialize import parametric
    from test_native_straight_uv import canon

    assert native[0] == reference[0], (reference, native)
    if reference[0] == "raise":
        assert native[1] == reference[1]
        return
    (found, floats), (expected, expected_floats) = native[1], reference[1]
    assert type(found) is dict and type(floats) is dict
    assert canon(found) == canon(expected) and canon(floats) == canon(expected_floats)
    for pair, wanted in zip(found.values(), expected.values()):
        assert type(pair) is tuple and (pair is parametric._ZERO_PAIR) == (wanted is parametric._ZERO_PAIR)
        assert [item is parametric._ZERO for item in pair] == [item is parametric._ZERO for item in wanted]
    for item in (0, 1):
        assert _sharing(found, item) == _sharing(expected, item)


def _compared(monkeypatch):
    """Every `_fact_slopes_of` call of the cases' certificates under the W1 stage NATIVE: `(arguments, reference outcome, port outcome)`, both at the call."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import parametric
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import step_domain
    from test_native_straight_uv import _preparations

    calls = []

    def compare(*arguments):
        reference = _outcome(_reference, *arguments)
        calls.append((arguments, reference, _outcome(cftuv_native.fact_slopes, *arguments)))
        if reference[0] == "raise":
            raise parametric.ParametricRefusal(reference[1][1], reference[1][2])
        return reference[1]

    monkeypatch.setattr(parametric, "_native_fact_slopes", compare)
    with backend.use_backend("NATIVE", materialize_backend="NATIVE"), memo_disabled():
        for prepare, laws, alpha in _preparations():
            prepared = prepare()
            text = str(prepared.requested_alpha.value) if alpha is None else alpha
            for width in (text, str(Decimal(text) * Decimal("1.001"))):
                step_domain(
                    prepared, width, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"), near_planar_lift_law=laws[0],
                    decal_topology_law=laws[1], digests=False, parametric=True,
                )
    return calls


@pytest.fixture(scope="module")
def captured():
    if cftuv_native is None or getattr(cftuv_native, "FACT_SLOPES_SCHEMA", 0) != 1:
        pytest.skip("no fact_slopes in the wheel")
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    patch = pytest.MonkeyPatch()
    try:
        return _compared(patch)
    finally:
        patch.undo()
        op.refresh()


@needs_native
def test_every_fact_slopes_of_the_cases_is_the_references(approved, captured):
    from cftuv_envelope.materialize import parametric

    assert len(captured) >= 8, len(captured)
    seen = {"slots": 0, "zero_pairs": 0, "fans": 0, "rung_slots": 0}
    for arguments, reference, native in captured:
        _same(reference, native)
        assert reference[0] == "ok"
        found = reference[1][0]
        seen["slots"] += len(found)
        seen["zero_pairs"] += sum(pair is parametric._ZERO_PAIR for pair in found.values())
        seen["fans"] += sum(pair[0] is parametric._ZERO and pair is not parametric._ZERO_PAIR for pair in found.values())
        seen["rung_slots"] += sum(slot in arguments[4] for slot in found)
    assert seen["slots"] > 300 and seen["rung_slots"] and seen["zero_pairs"] and seen["fans"], seen


def _with_lines(arguments, change):
    """The same call with the line of every face that `change(face, cycle)` answers replaced by that answer (regions kept: `region_of` reads the face's keys)."""

    frame_faces, cycles, layout, key_slope, rungs, roots = arguments
    faces = []
    changed = 0
    for face, cycle in zip(frame_faces, cycles):
        line = change(face, cycle)
        if line is not None:
            face = dataclasses.replace(face, line=line)
            changed += 1
        faces.append(face)
    return (tuple(faces), cycles, layout, key_slope, rungs, roots), changed


@needs_native
def test_a_copied_line_is_another_formula_in_both(approved, captured):
    """`id(line)` decides which formulas are one: a `copy.copy` of the line of a face that holds a rung vertex (or, without rungs, of every other face) makes another
    formula for the same slot in the reference and in the port, and the two answer (or refuse) alike."""

    changed = 0
    for arguments, _expected, _port in captured:
        keys = {key for _region, key in arguments[4]}
        index = iter(range(10**9))

        def at_rung(face, cycle, keys=keys, index=index):
            hit = any(key in keys for key, _point in cycle) if keys else next(index) % 2 == 0
            return copy.copy(face.line) if hit else None

        mutated, count = _with_lines(arguments, at_rung)
        changed += count
        _same(_outcome(_reference, *mutated), _outcome(cftuv_native.fact_slopes, *mutated))
    assert changed > 50, changed


@needs_native
def test_rung_and_identity_refusals_are_the_references(approved, captured):
    """A moving non-fan face repeated with a COPY of its line is a second formula of its slots: made a rung, its station sum moves (`2 s`); repeated with the line
    moved off its value (`a + 1`), its `r` differs - at a rung and between equal answers. The reference refuses by each of its three texts, the port alike; and
    every slot made a rung answers or refuses alike."""

    kinds = set()
    for arguments, _expected, _port in captured:
        frame_faces, cycles, layout, key_slope, rungs, roots = arguments
        slots = frozenset((layout.region_of(face), key) for face, cycle in zip(frame_faces, cycles) for key, _point in cycle)
        variants = [(frame_faces, cycles, layout, key_slope, slots, roots)]
        chosen = next(((face, cycle) for face, cycle in zip(frame_faces, cycles) if not face.is_fan and any(key_slope.get(key) is not None for key, _point in cycle)), None)
        if chosen is not None:
            face, cycle = chosen
            key = next(key for key, _point in cycle if key_slope.get(key) is not None)
            slot = (layout.region_of(face), key)
            twin = copy.copy(face.line)
            moved = copy.copy(face.line)
            object.__setattr__(moved, "a", face.line.a + 1)
            for line, rung in ((twin, True), (moved, False), (moved, True)):
                extra = dataclasses.replace(face, line=line)
                variants.append((tuple(frame_faces) + (extra,), tuple(cycles) + (cycle,), layout, key_slope, frozenset(rungs) | ({slot} if rung else set()), roots))
        for variant in variants:
            reference = _outcome(_reference, *variant)
            _same(reference, _outcome(cftuv_native.fact_slopes, *variant))
            if reference[0] == "raise":
                kinds.add(reference[1][2].split(": ", 1)[1])
    assert kinds == {"r slopes differ", "the station sum moves", "equal answers with different slopes"}, kinds


@needs_native
def test_an_input_the_port_does_not_carry_is_declined_and_the_reference_answers(approved, captured):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import parametric

    arguments = next(item[0] for item in captured if any(value is not None for value in item[0][3].values()))
    frame_faces, cycles, layout, key_slope, rungs, roots = arguments
    broken = {key: (list(value) if value is not None else None) for key, value in key_slope.items()}
    with pytest.raises(cftuv_native.NativePortUnsupported):
        cftuv_native.fact_slopes(frame_faces, cycles, layout, broken, rungs, roots)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        found = parametric._slopes_and_floats(frame_faces, cycles, layout, broken, rungs, None)
    _same(_outcome(_reference, frame_faces, cycles, layout, broken, rungs, roots), ("ok", found))
    assert any(item[0] == "NATIVE_PORT_UNSUPPORTED" and "fact_slopes" in item[-1] for item in ledger.record().materialize_fallbacks), ledger.record().materialize_fallbacks
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        _same(_outcome(_reference, *arguments), ("ok", parametric._slopes_and_floats(frame_faces, cycles, layout, key_slope, rungs, None)))
    assert not ledger.record().materialize_fallbacks and ledger.record().materialize_native_calls == 1


@needs_native
def test_a_vertex_key_utf8_cannot_encode_is_declined_by_name(approved, captured):
    """The review of COLD-3: a vertex key UTF-8 cannot encode (a lone surrogate) with a slope, in the cycles, the key slopes and the rungs, is declined by name (the shared
    `materialize_hot.rs::utf8`), not a `UnicodeEncodeError`, and the reference answers."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import parametric
    from test_native_straight_uv import UNENCODABLE, _renamed

    arguments = next(item[0] for item in captured if any(value is not None for value in item[0][3].values()))
    frame_faces, cycles, layout, key_slope, rungs, roots = arguments
    old = next(key for key, value in key_slope.items() if value is not None)
    cycles, key_slope, rungs = (_renamed(item, old, UNENCODABLE) for item in (cycles, key_slope, rungs))
    assert key_slope[UNENCODABLE] is not None and any(key == UNENCODABLE for cycle in cycles for key, _point in cycle)
    with pytest.raises(cftuv_native.NativePortUnsupported, match="UTF-8"):
        cftuv_native.fact_slopes(frame_faces, cycles, layout, key_slope, rungs, roots)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        found = parametric._slopes_and_floats(frame_faces, cycles, layout, key_slope, rungs, None)
    _same(_outcome(_reference, frame_faces, cycles, layout, key_slope, rungs, roots), ("ok", found))
    fallbacks = ledger.record().materialize_fallbacks
    assert any(item[0] == "NATIVE_PORT_UNSUPPORTED" and "UTF-8" in item[-1] for item in fallbacks), fallbacks


@needs_native
def test_an_older_wheel_and_the_python_stage_take_the_reference_by_rule(approved, captured, monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import parametric

    arguments = captured[0][0]
    frame_faces, cycles, layout, key_slope, rungs, _roots = arguments
    calls = []
    real = cftuv_native.fact_slopes
    monkeypatch.setattr(cftuv_native, "fact_slopes", lambda *args: calls.append(args) or real(*args))
    expected = _outcome(_reference, *arguments)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE"):
        _same(expected, ("ok", parametric._slopes_and_floats(frame_faces, cycles, layout, key_slope, rungs, None)))
    assert len(calls) == 1
    with backend.use_backend("PYTHON", materialize_backend="PYTHON"):
        _same(expected, ("ok", parametric._slopes_and_floats(frame_faces, cycles, layout, key_slope, rungs, None)))
    monkeypatch.setattr(cftuv_native, "FACT_SLOPES_SCHEMA", 0)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        _same(expected, ("ok", parametric._slopes_and_floats(frame_faces, cycles, layout, key_slope, rungs, None)))
    assert len(calls) == 1 and not ledger.record().materialize_fallbacks


def test_the_slope_source_dispatches_the_pure_part_after_the_roots():
    import ast

    text = (ROOT / "kernel/src/cftuv_envelope/materialize/parametric.py").read_text(encoding="utf-8")
    tree = ast.parse(text)

    def calls_in(name):
        body = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == name)
        return [node.func.id for node in ast.walk(body) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)]

    assert calls_in("_slopes_and_floats")[:2] == ["_fact_roots", "_native_fact_slopes"]
    assert "_fact_slopes" not in calls_in("facts"), "the slope source must reach the port through `_slopes_and_floats`"
