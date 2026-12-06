"""The native `uv_straighten.map_straight_uv` (STRAIGHT_UV_NATIVE_V1, `native/cftuv-python/src/straight_uv.rs`) against the reference `_straight_uv`: the same
`(values, forms, counters)` bit for bit, in the same order, with the reference's objects where it keeps them (a held or unlocated slot's `s`, every slot's `r`,
the module's `ZERO`), on every call the kernel's fixtures make under UV_DIRECT_STRIP_V1 (field domains, cut fans, a sagging wall, developable folds and a
quarter cylinder under both topology laws, two widths each). An input the port does not carry is a named decline and the reference answers; an older wheel
(`STRAIGHT_UV_SCHEMA` 0) and the PYTHON stage take the reference by rule, without calling the port.
"""

from __future__ import annotations

import dataclasses
import enum
import sys
from decimal import Decimal
from fractions import Fraction
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT / "kernel" / "src", ROOT / "kernel" / "tests"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

try:
    import cftuv_native
except ModuleNotFoundError as error:
    if error.name != "cftuv_native":
        raise
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "STRAIGHT_UV_SCHEMA", 0) != 1, reason="расширение cftuv_native не собрано (или собрано без straight_uv)"
)


@pytest.fixture
def approved():
    from cftuv_native import materialize_hot_op as op

    op.refresh()
    assert op.status() == "available", op.status()
    yield
    op.refresh()


def canon(value):
    """A structural form that tells an `int` from a `Fraction` and a float by its bits."""

    if value is None or isinstance(value, bool):
        return value
    if isinstance(value, float):
        return ["f", value.hex()]
    if isinstance(value, int):
        return ["i", int(value)]
    if isinstance(value, Fraction):
        return ["F", value.numerator, value.denominator]
    if isinstance(value, str):
        return value
    if isinstance(value, enum.Enum):
        return ["E", type(value).__name__, value.name]
    if dataclasses.is_dataclass(value) and not isinstance(value, type):
        return ["D", type(value).__name__, [[item.name, canon(getattr(value, item.name))] for item in dataclasses.fields(value)]]
    if isinstance(value, tuple):
        return ["t", [canon(item) for item in value]]
    if isinstance(value, list):
        return ["l", [canon(item) for item in value]]
    if isinstance(value, dict):
        return ["d", [[canon(key), canon(item)] for key, item in value.items()]]
    return ["r", type(value).__name__, repr(value)]


def _preparations():
    """`(prepare, (lift law, topology law), alpha | None)`: the fixtures of `test_native_unfold` and the developable domains of `test_native_surface_lift`."""

    import developable_factories as df
    import materialize_factories as factories
    from developable_route import developable_domain
    from materialize_factories import prepare_and_cover

    from cftuv_envelope.contracts.geometry_batch import DecalTopologyLawV1
    from cftuv_envelope.contracts.metric import NearPlanarLiftLawV1
    from cftuv_envelope.wavefront import prepare_conveyor

    host = (NearPlanarLiftLawV1.SOURCE_FACES_CLIPPED_V1, DecalTopologyLawV1.SILHOUETTE_TOPOLOGY_V1)
    certified = (NearPlanarLiftLawV1.SOURCE_TRIANGLES_CLIPPED_V1, DecalTopologyLawV1.PLANAR_POLYGONS_V1)
    cases = []
    for name in ("building_002_full_selection_v1", "building_002_point_contact_v1", "mesh2_patch0_cut_fans_v1", "sagging_wall_convex_partition_v1"):
        def prepare(name=name):
            snapshot, request = factories.load_fixture(name)
            return prepare_conveyor(snapshot, request)

        cases.append((prepare, host, None))
    for make, alpha in ((df.fold_strip, "0.3"), (df.slant_fold, "0.7"), (df.quarter_cylinder, "0.7")):
        for laws in (certified, host):
            def prepare(make=make):
                snapshot, request = developable_domain(make(), ("r0a", "r0b"), alpha="1")
                return prepare_and_cover(snapshot, request)[0]

            cases.append((prepare, laws, alpha))
    return cases


def _run(prepare, laws, alpha):
    from cftuv_envelope.materialize.admit import materialization_request
    from cftuv_envelope.materialize.clip_memo import memo_disabled
    from cftuv_envelope.materialize.step import step_domain

    prepared = prepare()
    text = str(prepared.requested_alpha.value) if alpha is None else alpha
    with memo_disabled():
        for width in (text, str(Decimal(text) * Decimal("0.5"))):
            step_domain(
                prepared, width, request=materialization_request(prepared, uv_policy_id="UV_DIRECT_STRIP_V1"), near_planar_lift_law=laws[0],
                decal_topology_law=laws[1], digests=False,
            )


def _compared(monkeypatch):
    """Every `map_straight_uv` call of the fixtures under the W1 stage NATIVE: `(arguments, reference answer, port answer)`, both computed at the call. The fused
    tail (SHAPED_TAIL_NATIVE_V1) is held off: it would answer the host-law steps without calling `map_straight_uv` (`tests/test_native_shaped_tail.py`)."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import domain, uv_straighten

    monkeypatch.setattr(domain, "_native_tail", lambda *arguments: None)
    calls = []

    def compare(*arguments):
        reference = uv_straighten._straight_uv(*arguments)
        calls.append((arguments, reference, cftuv_native.straight_uv(*arguments)))
        return reference

    monkeypatch.setattr(uv_straighten, "_native_straight", compare)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE"):
        for case in _preparations():
            _run(*case)
    return calls


@needs_native
def test_every_straight_uv_of_the_fixtures_is_the_references_bit_for_bit(approved, monkeypatch):
    from cftuv_envelope.materialize import uv_straighten

    calls = _compared(monkeypatch)
    assert len(calls) >= 16, len(calls)
    seen = {"held": 0, "solved": 0, "interpolated": 0, "outside": 0, "flipped": 0, "gap": 0}
    for arguments, reference, native in calls:
        facts, final_facts = arguments[5], arguments[6]
        assert type(native) is tuple and type(native[0]) is dict and type(native[1]) is dict and type(native[2]) is tuple
        assert canon(native) == canon(reference)
        values, forms, counters = native
        for slot, (value, r) in values.items():
            reference_value, reference_r = reference[0][slot]
            assert r is final_facts[slot][1] and reference_r is final_facts[slot][1]
            assert (value is facts[slot][0]) == (reference_value is facts[slot][0])
            seen["held" if value is facts[slot][0] else "solved"] += 1
            (form,) = forms[slot]
            (reference_form,) = reference[1][slot]
            assert form[0] is value
            assert [item is uv_straighten.ZERO for item in form[1:]] == [item is uv_straighten.ZERO for item in reference_form[1:]]
        named = dict(counters)
        seen["interpolated"] += named.get(uv_straighten.INTERPOLATED, 0)
        seen["outside"] += named.get(uv_straighten.INTERPOLATED_OUTSIDE, 0)
        seen["flipped"] += named[uv_straighten.EMITTED_FLIPPED]
        seen["gap"] += named[uv_straighten.CENTROID_GAP] > 0
    # the fixtures reach the branches of the reference, not only the solved row
    assert seen["held"] and seen["solved"] > 500 and seen["interpolated"] and seen["gap"], seen


@needs_native
def test_an_input_the_port_does_not_carry_is_declined_and_the_reference_answers(approved, monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import uv_straighten

    arguments, reference, _native = _compared(monkeypatch)[0]
    monkeypatch.undo()
    # a fact as a list: the reference unpacks it, the port reads only tuples
    facts = {slot: list(fact) for slot, fact in arguments[5].items()}
    broken = arguments[:5] + (facts,) + arguments[6:]
    with pytest.raises(cftuv_native.NativePortUnsupported):
        cftuv_native.straight_uv(*broken)
    with pytest.raises(cftuv_native.NativePortUnsupported):
        cftuv_native.straight_uv(*arguments[:8], 0, arguments[9])
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        found = uv_straighten.map_straight_uv(*broken)
        expected = uv_straighten._straight_uv(*broken)
    assert canon(found) == canon(expected)
    assert any(item[0] == "NATIVE_PORT_UNSUPPORTED" and "straight_uv" in item[-1] for item in ledger.record().materialize_fallbacks), ledger.record().materialize_fallbacks
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert canon(uv_straighten.map_straight_uv(*arguments)) == canon(reference)
    assert not ledger.record().materialize_fallbacks, ledger.record().materialize_fallbacks


def _renamed(value, old: str, new: str):
    """`value` with the str `old` renamed `new` wherever a list, tuple, frozenset or dict holds it (keys and items; every other object kept as it is)."""

    if type(value) is str:
        return new if value == old else value
    if type(value) in (tuple, list, frozenset):
        return type(value)(_renamed(item, old, new) for item in value)
    if type(value) is dict:
        return {_renamed(key, old, new): _renamed(item, old, new) for key, item in value.items()}
    return value


#: A vertex key UTF-8 cannot encode: a lone surrogate.
UNENCODABLE = "v\udc80x"


@needs_native
def test_a_vertex_key_utf8_cannot_encode_is_declined_by_name(approved, monkeypatch):
    """The review of COLD-3: a vertex key UTF-8 cannot encode (a lone surrogate), renamed in every table, is an input the port does not carry - declined by
    name (`materialize_hot.rs::utf8`, shared by `straight_uv`, `fact_slopes`, the silhouette and the assembly), not a `UnicodeEncodeError` - and the
    reference answers."""

    from cftuv_envelope import backend
    from cftuv_envelope.materialize import uv_straighten

    arguments, _reference, _native = _compared(monkeypatch)[0]
    monkeypatch.undo()
    old = next(iter(arguments[4]))
    renamed = arguments[:2] + tuple(_renamed(item, old, UNENCODABLE) for item in arguments[2:8]) + arguments[8:]
    assert UNENCODABLE in renamed[4] and UNENCODABLE in renamed[7]
    with pytest.raises(cftuv_native.NativePortUnsupported, match="UTF-8"):
        cftuv_native.straight_uv(*renamed)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        found = uv_straighten.map_straight_uv(*renamed)
    assert canon(found) == canon(uv_straighten._straight_uv(*renamed))
    fallbacks = ledger.record().materialize_fallbacks
    assert any(item[0] == "NATIVE_PORT_UNSUPPORTED" and "UTF-8" in item[-1] for item in fallbacks), fallbacks


@needs_native
def test_an_older_wheel_and_the_python_stage_take_the_reference_by_rule(approved, monkeypatch):
    from cftuv_envelope import backend
    from cftuv_envelope.materialize import uv_straighten

    arguments, reference, _native = _compared(monkeypatch)[0]
    monkeypatch.undo()
    calls = []
    real = cftuv_native.straight_uv
    monkeypatch.setattr(cftuv_native, "straight_uv", lambda *args: calls.append(args) or real(*args))
    with backend.use_backend("PYTHON", materialize_backend="NATIVE"):
        assert canon(uv_straighten.map_straight_uv(*arguments)) == canon(reference)
    assert len(calls) == 1
    with backend.use_backend("PYTHON", materialize_backend="PYTHON"):
        assert canon(uv_straighten.map_straight_uv(*arguments)) == canon(reference)
    monkeypatch.setattr(cftuv_native, "STRAIGHT_UV_SCHEMA", 0)
    with backend.use_backend("PYTHON", materialize_backend="NATIVE") as ledger:
        assert canon(uv_straighten.map_straight_uv(*arguments)) == canon(reference)
    assert len(calls) == 1 and not ledger.record().materialize_fallbacks


def test_the_straight_law_dispatches_the_whole_function():
    import ast

    text = (ROOT / "kernel/src/cftuv_envelope/materialize/uv_straighten.py").read_text(encoding="utf-8")
    tree = ast.parse(text)
    body = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "map_straight_uv")
    called = {node.func.id for node in ast.walk(body) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)}
    assert called == {"_native_straight", "_straight_uv"}, called
    native = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "_native_straight")
    assert "backend.MATERIALIZE_W1" in ast.unparse(native) and "STRAIGHT_UV_SCHEMA" in ast.unparse(native)
