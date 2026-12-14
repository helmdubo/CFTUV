"""Реестр UV-законов запроса: хост объявляет, ядро умеет — и имена не расходятся."""

from __future__ import annotations

import ast
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

KERNEL_SRC = Path(__file__).resolve().parents[1] / "kernel" / "src"
if str(KERNEL_SRC) not in sys.path:
    sys.path.insert(0, str(KERNEL_SRC))

from cftuv.envelope_request_policy import (  # noqa: E402
    DEFAULT_ENVELOPE_MAX_STRETCH_PERCENT,
    DEFAULT_ENVELOPE_STRETCH_BUDGET,
    ENVELOPE_MAX_STRETCH_PERCENT_RANGE,
    ENVELOPE_PRODUCT_UV_POLICY_ITEMS,
    ENVELOPE_UV_POLICIES,
    ENVELOPE_UV_POLICY_DEBUG_NO_UV,
    ENVELOPE_UV_POLICY_DIRECT_STRIP,
    RETIRED_UV_POLICY_UNIFORM_TRIM_FAN,
    UV_MODE_RETIRED_UNIFORM,
    build_envelope_request_contract,
    envelope_angular_policy,
    envelope_decal_request_id_value,
    envelope_dissolve_uv_slide,
    envelope_request_policy_signature,
    envelope_silhouette_uv_slide,
    envelope_stretch_budget,
    stored_uv_policy,
)


def _request(**kwargs):
    import cftuv_envelope as kernel
    from decimal import Decimal

    return build_envelope_request_contract(
        kernel,
        kernel.DecalRequestId("request"),
        frozenset(),
        Decimal("0.25"),
        envelope_angular_policy(kernel, None),
        **kwargs,
    )


def test_the_host_registry_names_exactly_the_laws_the_kernel_can_materialize():
    """Продуктовый закон хоста — тот, что умеет материализатор; отладочный — нет."""

    from cftuv_envelope.materialize.uv_law import SUPPORTED_UV_POLICIES

    product_ids = {item[0] for item in ENVELOPE_PRODUCT_UV_POLICY_ITEMS}
    assert product_ids == {ENVELOPE_UV_POLICY_DIRECT_STRIP}  # UNIFORM_UV_CUT_V1
    assert set(ENVELOPE_UV_POLICIES) == product_ids | {ENVELOPE_UV_POLICY_DEBUG_NO_UV}
    assert {item.value for item in SUPPORTED_UV_POLICIES} == product_ids
    assert ENVELOPE_UV_POLICY_DEBUG_NO_UV not in {
        item.value for item in SUPPORTED_UV_POLICIES
    }


def test_the_debug_request_keeps_its_policy_and_the_product_one_is_selectable():
    uv_policy_id = ENVELOPE_UV_POLICY_DIRECT_STRIP
    assert _request().uv_policy_id.value == "ENVELOPE_DEBUG_NO_UV_V1"
    chosen = _request(uv_policy_id=uv_policy_id)
    assert chosen.uv_policy_id.value == uv_policy_id
    # Закон — единственное, что отличает запросы.
    import dataclasses

    assert dataclasses.replace(
        chosen, uv_policy_id=_request().uv_policy_id
    ) == _request()


def test_an_unknown_uv_policy_is_an_error_and_not_a_silent_substitution():
    with pytest.raises(ValueError, match="unknown UV policy"):
        _request(uv_policy_id="SOMETHING_ELSE")
    # UNIFORM_UV_CUT_V1: the cut law is not a request law any more; only a stored scene setting is mapped (`stored_uv_policy`), by name
    with pytest.raises(ValueError, match="unknown UV policy"):
        _request(uv_policy_id=RETIRED_UV_POLICY_UNIFORM_TRIM_FAN)


class _StoredSettings(SimpleNamespace):
    """Blender's settings group: the enum reads the stored number of a removed item as '', `get` returns the raw stored number."""

    def get(self, name, default=None):
        return self.raw.get(name, default)


@pytest.mark.parametrize(("settings", "expected"), (
    (SimpleNamespace(), (ENVELOPE_UV_POLICY_DIRECT_STRIP, "")),
    (SimpleNamespace(uv_policy_id=ENVELOPE_UV_POLICY_DIRECT_STRIP), (ENVELOPE_UV_POLICY_DIRECT_STRIP, "")),
    (_StoredSettings(uv_policy_id=ENVELOPE_UV_POLICY_DIRECT_STRIP, raw={}), (ENVELOPE_UV_POLICY_DIRECT_STRIP, "")),
    (_StoredSettings(uv_policy_id="", raw={"uv_policy_id": 1}), (ENVELOPE_UV_POLICY_DIRECT_STRIP, UV_MODE_RETIRED_UNIFORM)),
    (SimpleNamespace(uv_policy_id=RETIRED_UV_POLICY_UNIFORM_TRIM_FAN), (ENVELOPE_UV_POLICY_DIRECT_STRIP, UV_MODE_RETIRED_UNIFORM)),
    (_StoredSettings(uv_policy_id="", raw={"uv_policy_id": 7}), ("", "")),
    (SimpleNamespace(uv_policy_id="SOMETHING_ELSE"), ("SOMETHING_ELSE", "")),
), ids=("old-scene", "direct", "direct-stored", "retired-stored-number", "retired-name", "unknown-number", "unknown-name"))
def test_a_stored_uniform_scene_reads_as_direct_with_the_named_outcome_and_nothing_else_is_substituted(settings, expected):
    """UNIFORM_UV_CUT_V1: the stored number of the cut item (1) or its name is Straight strips with `UV_MODE_RETIRED:UNIFORM`;
    any other unknown value stays as it is, so the request names it (`unknown UV policy`) instead of a silent substitution."""

    assert stored_uv_policy(settings) == expected
    assert UV_MODE_RETIRED_UNIFORM == "UV_MODE_RETIRED:UNIFORM"


def _production_operator_tree():
    path = Path(__file__).resolve().parents[1] / "cftuv" / "envelope_production_operator.py"
    return ast.parse(path.read_text(encoding="utf-8"), filename=str(path))


def test_the_product_uv_choice_defaults_to_direct_and_only_changes_the_next_build():
    from cftuv.envelope_production_export import PRODUCTION_UV_POLICY

    group = next(node for node in _production_operator_tree().body if isinstance(node, ast.ClassDef) and node.name == "HOTSPOTUV_DecalMeshSettings")
    prop = next(node.annotation for node in group.body if isinstance(node, ast.AnnAssign) and node.target.id == "uv_policy_id")
    assert isinstance(prop.func, ast.Name) and prop.func.id == "EnumProperty"
    definition = eval(compile(ast.Expression(prop), "uv_property", "eval"), {
        "EnumProperty": lambda **kwargs: kwargs,
        "ENVELOPE_PRODUCT_UV_POLICY_ITEMS": ENVELOPE_PRODUCT_UV_POLICY_ITEMS,
        "ENVELOPE_UV_POLICY_DIRECT_STRIP": ENVELOPE_UV_POLICY_DIRECT_STRIP,
    })

    assert definition["default"] == PRODUCTION_UV_POLICY == ENVELOPE_UV_POLICY_DIRECT_STRIP
    assert [item[0] for item in definition["items"]] == [ENVELOPE_UV_POLICY_DIRECT_STRIP]  # UNIFORM_UV_CUT_V1
    assert "update" not in definition  # Смена выбора не переписывает уже построенный меш или запись живой ширины.
    assert "next Build Decal Mesh" in definition["description"]


@pytest.mark.parametrize("saved_policy", (None, ENVELOPE_UV_POLICY_DIRECT_STRIP, RETIRED_UV_POLICY_UNIFORM_TRIM_FAN), ids=("old-scene", "direct", "retired-uniform-trim"))
def test_the_button_explicitly_orders_the_selected_uv_law_and_old_settings_keep_direct(monkeypatch, saved_policy):
    from cftuv import envelope_production_export

    # Исполняется настоящее тело кнопки без Blender; расчёт останавливается сразу после чтения его явного заказа.
    captured = {}

    def capture_request(*_args, **kwargs):
        captured.update(kwargs)
        raise RuntimeError("request captured")

    monkeypatch.setattr(envelope_production_export, "run_production", capture_request)
    # тело кнопки и её прогон (`_press_run`: его зовут и раунды разреза Both, BOTH_PATCH_SPLIT_V1)
    methods = [node for node in ast.walk(_production_operator_tree()) if isinstance(node, ast.FunctionDef) and node.name in ("_build_and_write", "_press_run")]
    namespace = {
        "__package__": "cftuv",
        "ENVELOPE_UV_POLICY_DIRECT_STRIP": ENVELOPE_UV_POLICY_DIRECT_STRIP,
        "SETTINGS_ATTRIBUTE": "hotspotuv_decal_mesh",
        "_runtime_key": id,
        "source_revision_from_bmesh": lambda *_args: "revision",
        "build_analysis_bundle": lambda *_args: object(),
        "_restore_edge_selection": lambda *_args: None,
    }
    exec(compile(ast.Module(body=methods, type_ignores=[]), "production_button", "exec"), namespace)
    mesh_settings = SimpleNamespace()
    if saved_policy is not None:
        mesh_settings.uv_policy_id = saved_policy
    settings = SimpleNamespace(envelope_debug_alpha=0.25, envelope_debug_fan_density="1", envelope_debug_max_stretch=20,
                               envelope_debug_dissolve_uv_tolerance=0.390625, envelope_debug_workers=0)
    context = SimpleNamespace(scene=SimpleNamespace(hotspotuv_settings=settings, hotspotuv_decal_mesh=mesh_settings))

    class Faces(tuple):
        def ensure_lookup_table(self):
            pass

    button = SimpleNamespace(report=lambda *_args: None)
    button._press_run = lambda *args: namespace["_press_run"](button, *args)
    result = namespace["_build_and_write"](
        button, context,
        SimpleNamespace(get_analysis_bundle=lambda *_args: object()),
        SimpleNamespace(data=object()), SimpleNamespace(faces=Faces()), [1], "PYTHON",
    )

    assert result == {"CANCELLED"} and mesh_settings.status == "Decal mesh failed: RuntimeError"
    # UNIFORM_UV_CUT_V1: a scene that stores the cut Uniform trim is ordered as Straight strips
    assert captured["uv_policy_id"] == (ENVELOPE_UV_POLICY_DIRECT_STRIP if saved_policy in (None, RETIRED_UV_POLICY_UNIFORM_TRIM_FAN) else saved_policy)
    assert captured["kernel_backend"] == "PYTHON" and captured["defer_byte_check"] is True


@pytest.mark.parametrize("stored", ("name", "number", "direct"))
def test_a_retired_uniform_scene_is_named_in_the_status_the_console_and_the_report_level(capsys, stored):
    """UNIFORM_UV_CUT_V1, rule 4: the built mesh of a scene that stores the cut Uniform trim names `UV_MODE_RETIRED:UNIFORM` in the saved
    status line and the console, and the button reports WARNING; a DIRECT scene gets neither."""

    tree = _production_operator_tree()
    helper = next(node for node in tree.body if isinstance(node, ast.FunctionDef) and node.name == "_retired_uv_mode")
    namespace = {"__package__": "cftuv"}
    exec(compile(ast.Module(body=[helper], type_ignores=[]), "retired_uv_mode", "exec"), namespace)
    if stored == "name":
        mesh_settings = SimpleNamespace(uv_policy_id=RETIRED_UV_POLICY_UNIFORM_TRIM_FAN, status="Decal mesh: 3 faces")
    elif stored == "number":
        mesh_settings = _StoredSettings(uv_policy_id="", raw={"uv_policy_id": 1}, status="Decal mesh: 3 faces")
    else:
        mesh_settings = SimpleNamespace(uv_policy_id=ENVELOPE_UV_POLICY_DIRECT_STRIP, status="Decal mesh: 3 faces")

    retired = namespace["_retired_uv_mode"](mesh_settings)

    console = capsys.readouterr().out
    if stored == "direct":
        assert retired == "" and mesh_settings.status == "Decal mesh: 3 faces" and console == ""
    else:
        assert retired == UV_MODE_RETIRED_UNIFORM
        assert mesh_settings.status == f"Decal mesh: 3 faces | {UV_MODE_RETIRED_UNIFORM}"
        assert UV_MODE_RETIRED_UNIFORM in console and "UNIFORM_UV_CUT_V1" in console
    # the button calls it after the status line is final and raises the report level by its answer
    build = next(node for node in ast.walk(tree) if isinstance(node, ast.FunctionDef) and node.name == "_build_and_write")
    source = ast.unparse(build)
    assert source.count("retired = _retired_uv_mode(mesh_settings)") == 1
    level, = [node for node in ast.walk(build) if isinstance(node, ast.IfExp)
              and any(isinstance(name, ast.Name) and name.id == "retired" for name in ast.walk(node.test))]
    report = compile(ast.Expression(level), "report_level", "eval")
    for warning, unresolved in ((False, False), (True, False), (False, True)):
        scope = dict(warning=warning, unresolved=unresolved, retired=retired,
                     receipt=None, receipt_report_level=lambda _: "INFO")
        assert eval(report, scope) == ("WARNING" if warning or unresolved or retired else "INFO")


# --------------------------------------------------------------------------
# Допуск растяжения развёртки — политика запроса («Max stretch» панели)
# --------------------------------------------------------------------------


def test_the_panel_percent_is_an_exact_rational_and_the_default_is_the_kernels():
    from fractions import Fraction

    from cftuv_envelope.contracts.metric import DEFAULT_DEVELOPABLE_STRETCH_BUDGET

    assert DEFAULT_ENVELOPE_MAX_STRETCH_PERCENT == 20
    assert DEFAULT_ENVELOPE_STRETCH_BUDGET == DEFAULT_DEVELOPABLE_STRETCH_BUDGET == Fraction(1, 5)
    assert ENVELOPE_MAX_STRETCH_PERCENT_RANGE == (1, 50)
    # Умолчание панели запросу не нужно называть: запрос с умолчанием побитово прежний.
    assert envelope_stretch_budget(None) is None
    assert envelope_stretch_budget(20) is None
    assert envelope_stretch_budget(35) == Fraction(7, 20)
    assert envelope_stretch_budget(1) == Fraction(1, 100)
    assert envelope_stretch_budget(50) == Fraction(1, 2)


@pytest.mark.parametrize("percent", (0, 51, -5, True, 12.5, "20"))
def test_a_percent_outside_the_panel_or_not_an_exact_int_is_an_error(percent):
    with pytest.raises(ValueError, match="Max stretch"):
        envelope_stretch_budget(percent)


def test_a_request_without_a_budget_is_the_legacy_request_byte_for_byte():
    import cftuv_envelope as kernel

    request = _request()
    assert request.developable_stretch_budget == kernel.ExactRationalV1(1, 5)
    assert b"developable_stretch_budget" not in kernel.DecalRequestCodecV1.dumps(request)
    named_default = build_envelope_request_contract(
        kernel,
        kernel.DecalRequestId("request"),
        frozenset(),
        __import__("decimal").Decimal("0.25"),
        envelope_angular_policy(kernel, None, DEFAULT_ENVELOPE_STRETCH_BUDGET),
    )
    assert named_default == request


def test_a_non_default_budget_reaches_the_request_the_policy_signature_and_the_request_id():
    from fractions import Fraction

    import cftuv_envelope as kernel
    from decimal import Decimal

    def build(budget, density=None):
        policy = envelope_angular_policy(kernel, density, budget)
        return policy, build_envelope_request_contract(
            kernel, kernel.DecalRequestId("request"), frozenset(), Decimal("0.25"), policy
        )

    default_policy, default = build(None)
    wide_policy, wide = build(Fraction(7, 20))
    assert wide.developable_stretch_budget == kernel.ExactRationalV1(7, 20)
    assert envelope_request_policy_signature(default)[-1] == "1/5"
    assert envelope_request_policy_signature(wide)[-1] == "7/20"
    assert envelope_request_policy_signature(default)[:-1] == envelope_request_policy_signature(wide)[:-1]

    def request_id(policy):
        def typed(*parts):
            return "|".join(str(item) for item in parts)

        return envelope_decal_request_id_value(typed, "rev", (), "base", policy)

    assert request_id(default_policy) == "base"
    assert request_id(wide_policy) != "base"
    assert request_id(wide_policy) == envelope_decal_request_id_value(
        lambda *parts: "|".join(str(item) for item in parts), "rev", (), "base", wide_policy
    )
    # Плотность и допуск складываются: оба выбора видны в идентичности запроса.
    density_policy, _ = build(None, 2)
    both_policy, _ = build(Fraction(7, 20), 2)
    assert len({request_id(default_policy), request_id(density_policy), request_id(wide_policy), request_id(both_policy)}) == 4


def test_the_silhouette_slide_default_is_the_kernels_and_a_named_one_reaches_the_request_the_signature_and_the_id():
    from decimal import Decimal
    from fractions import Fraction

    import cftuv_envelope as kernel
    from cftuv.envelope_request_policy import DEFAULT_ENVELOPE_SILHOUETTE_UV_SLIDE
    from cftuv_envelope.contracts.metric import DEFAULT_SILHOUETTE_UV_SLIDE

    assert DEFAULT_ENVELOPE_SILHOUETTE_UV_SLIDE == DEFAULT_SILHOUETTE_UV_SLIDE == Fraction(1, 256)
    assert envelope_silhouette_uv_slide(None) is None and envelope_silhouette_uv_slide(Fraction(1, 256)) is None
    assert envelope_silhouette_uv_slide(Fraction(1, 128)) == Fraction(1, 128)
    assert envelope_silhouette_uv_slide(0) == 0  # нуль законен: точное правило, без допуска
    with pytest.raises(ValueError, match="non-negative fraction"):
        envelope_silhouette_uv_slide(Fraction(-1, 256))

    def build(slide, reach=None):
        policy = envelope_angular_policy(kernel, None, None, reach, slide)
        return policy, build_envelope_request_contract(
            kernel, kernel.DecalRequestId("request"), frozenset(), Decimal("0.25"), policy
        )

    default_policy, default = build(None)
    named_policy, named = build(Fraction(1, 128))
    assert default == _request() and b"silhouette_uv_slide" not in kernel.DecalRequestCodecV1.dumps(default)
    assert named.silhouette_uv_slide == kernel.ExactRationalV1(1, 128)
    assert envelope_request_policy_signature(named) == envelope_request_policy_signature(default) + ("slide=1/128",)

    def request_id(policy):
        return envelope_decal_request_id_value(lambda *parts: "|".join(str(item) for item in parts), "rev", (), "base", policy)

    reach_policy, _ = build(None, Fraction(1, 4))
    both_policy, both = build(Fraction(1, 128), Fraction(1, 4))
    assert request_id(default_policy) == "base" and request_id(named_policy) != "base"
    assert len({request_id(default_policy), request_id(named_policy), request_id(reach_policy), request_id(both_policy)}) == 4
    assert envelope_request_policy_signature(both)[-2:] == ("reach=1/4", "slide=1/128")


def test_every_host_caller_that_passes_the_fan_density_also_passes_the_stretch_budget():
    """Ручки запроса идут парой: вызов без допуска вернул бы молча умолчание ядра при другом числе на панели."""

    import ast

    host = Path(__file__).resolve().parents[1] / "cftuv"
    seen = 0
    for name in ("operators.py", "envelope_production_operator.py"):
        tree = ast.parse((host / name).read_text(encoding="utf-8"))
        for node in ast.walk(tree):
            if not isinstance(node, ast.Call):
                continue
            callee = node.func.id if isinstance(node.func, ast.Name) else getattr(node.func, "attr", "")
            if callee not in {"evaluate_envelope_debug_staged", "run_production"}:
                continue
            keywords = {item.arg for item in node.keywords}
            if "density" in keywords:
                seen += 1
                assert "developable_stretch_budget" in keywords, (name, node.lineno)
                assert "silhouette_uv_slide" in keywords, (name, node.lineno)
    assert seen == 2


def test_the_panel_draws_max_stretch_next_to_fan_density_and_the_property_is_an_int_percent():
    import ast

    host = Path(__file__).resolve().parents[1] / "cftuv"
    panel = (host / "envelope_debug_panel.py").read_text(encoding="utf-8")
    assert panel.index('"envelope_debug_fan_density"') < panel.index('"envelope_debug_max_stretch"')
    assert panel.index('"envelope_debug_max_stretch"') < panel.index('"envelope_debug_workers"')
    tree = ast.parse((host / "operators.py").read_text(encoding="utf-8"))
    declared = {
        node.target.id: node.annotation
        for node in ast.walk(tree)
        if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name)
    }
    prop = declared["envelope_debug_max_stretch"]
    assert prop.func.id == "IntProperty"
    keywords = {item.arg: ast.unparse(item.value) for item in prop.keywords}
    assert keywords["default"] == "DEFAULT_ENVELOPE_MAX_STRETCH_PERCENT"
    assert keywords["update"] == "_update_envelope_debug_max_stretch"


def test_the_dissolve_tolerance_percent_is_an_exact_fraction_and_the_panel_default_is_the_kernels():
    from fractions import Fraction

    from cftuv.envelope_request_policy import DEFAULT_ENVELOPE_DISSOLVE_UV_PERCENT, ENVELOPE_DISSOLVE_UV_PERCENT_RANGE
    from cftuv_envelope.contracts.metric import DEFAULT_SILHOUETTE_UV_SLIDE, MAX_SILHOUETTE_UV_SLIDE

    assert Fraction(DEFAULT_ENVELOPE_DISSOLVE_UV_PERCENT) / 100 == DEFAULT_SILHOUETTE_UV_SLIDE == Fraction(1, 256)
    assert Fraction(ENVELOPE_DISSOLVE_UV_PERCENT_RANGE[1]) / 100 == MAX_SILHOUETTE_UV_SLIDE and ENVELOPE_DISSOLVE_UV_PERCENT_RANGE[0] == 0.0
    # Умолчание ползунка — тот же запрос, что без поля: `FloatProperty` (binary32) возвращает диадическое число тождественно.
    import struct

    assert struct.unpack("f", struct.pack("f", DEFAULT_ENVELOPE_DISSOLVE_UV_PERCENT))[0] == DEFAULT_ENVELOPE_DISSOLVE_UV_PERCENT
    assert envelope_dissolve_uv_slide(None) is None and envelope_dissolve_uv_slide(DEFAULT_ENVELOPE_DISSOLVE_UV_PERCENT) is None
    assert envelope_dissolve_uv_slide(0.0) == Fraction(0)
    assert envelope_dissolve_uv_slide(0.5) == Fraction(1, 200) and envelope_dissolve_uv_slide(6.25) == Fraction(1, 16)
    # Значение от binary32 ползунка округляется до сотой доли процента: шума двоичной дроби в запросе нет.
    assert envelope_dissolve_uv_slide(struct.unpack("f", struct.pack("f", 0.4))[0]) == Fraction(1, 250)
    for bad in (-0.01, 6.26):
        with pytest.raises(ValueError, match="Dissolve UV tolerance"):
            envelope_dissolve_uv_slide(bad)


def test_the_panel_draws_the_dissolve_tolerance_next_to_max_stretch_and_the_property_is_a_float_percent():
    import ast

    host = Path(__file__).resolve().parents[1] / "cftuv"
    panel = (host / "envelope_debug_panel.py").read_text(encoding="utf-8")
    assert panel.index('"envelope_debug_max_stretch"') < panel.index('"envelope_debug_dissolve_uv_tolerance"') < panel.index('"envelope_debug_workers"')
    tree = ast.parse((host / "operators.py").read_text(encoding="utf-8"))
    declared = {node.target.id: node.annotation for node in ast.walk(tree) if isinstance(node, ast.AnnAssign) and isinstance(node.target, ast.Name)}
    prop = declared["envelope_debug_dissolve_uv_tolerance"]
    assert prop.func.id == "FloatProperty"
    assert {item.arg: ast.unparse(item.value) for item in prop.keywords}["update"] == "_update_envelope_debug_dissolve_uv"
    assert [ast.unparse(item.value) for item in prop.keywords if item.arg is None] == ["ENVELOPE_DISSOLVE_UV_PROPERTY"]
    from cftuv.envelope_request_policy import ENVELOPE_DISSOLVE_UV_PROPERTY

    assert ENVELOPE_DISSOLVE_UV_PROPERTY["name"] == "Dissolve UV tolerance (%)" and ENVELOPE_DISSOLVE_UV_PROPERTY["precision"] == 2
