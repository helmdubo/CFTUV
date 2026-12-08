"""Живые Density pins проверяются без загрузки расширения и без вычисления геометрии."""
from __future__ import annotations

import ast
import dataclasses
from fractions import Fraction
import hashlib
import importlib
import importlib.machinery
import inspect
from pathlib import Path
import sys
import types

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "kernel/src"))
PACKAGE = "_density_pin_test"
package = types.ModuleType(PACKAGE)
package.__path__ = [str(ROOT / "native/cftuv-python/python/cftuv_native")]
package.__spec__ = importlib.machinery.ModuleSpec(PACKAGE, loader=None, is_package=True)
sys.modules[PACKAGE] = package
pins = importlib.import_module(PACKAGE + ".density_pin")
pin = importlib.import_module(PACKAGE + ".pin")

# Пин Density определён только там, где нативная операция вообще поддержана (`pin.MINIMUM_PYTHON`): ниже вердикт `unsupported_python`,
# и живой отпечаток формы там другой по самому интерпретатору (Python 3.10 повторяет унаследованный слот в `__slots__` датакласса с `slots=True`).
@pytest.fixture(autouse=True)
def _density_pins_belong_to_a_supported_interpreter():
    if not pin.python_supported():
        from native_gate import skip_for_interpreter
        skip_for_interpreter(f"Density pins belong to Python >= {pin.MINIMUM_PYTHON}")


def test_live_closure_matches_loaded_oracle():
    assert pins.runtime_stale() == ()


def test_warm_checks_do_not_read_source_again(monkeypatch):
    assert pins.runtime_stale() == ()
    def forbidden(*args):
        raise AssertionError("warm source read")
    monkeypatch.setattr(pins.inspect, "getsource", forbidden)
    assert pins.runtime_stale() == ()


def test_in_place_code_replacement_is_stale_and_restore_recovers():
    function = pins._resolve("reference/common.py", "stable_id")
    original = function.__code__
    assert pins.runtime_stale() == ()
    try:
        function.__code__ = (lambda *args: "wrong").__code__
        assert "reference/common.py:stable_id (live)" in pins.runtime_stale()
    finally:
        function.__code__ = original
    assert pins.runtime_stale() == ()


def test_mutable_constant_change_after_warm_is_stale():
    table = pins._resolve("_density_policy.py", "CANONICAL_ROTATION_TABLE")
    assert pins.runtime_stale() == ()
    original = dict(table)
    try:
        table.clear()
        assert "_density_policy.py:CANONICAL_ROTATION_TABLE (constant)" in pins.runtime_stale()
    finally:
        table.update(original)
    assert pins.runtime_stale() == ()


def _witnessed_digest(key, value):
    """`_cached_value_digest`, and the digest of a fresh `_freeze` of the same value: the witness answers only what freezing again answers."""

    found = pins._cached_value_digest(key, value)
    assert found == pins._value_digest(value)
    return found


def test_the_identity_witness_sees_every_in_place_edit_a_freeze_reads():
    """DENSITY_PIN_IDENTITY_WITNESS_V1: the kept digest answers only while every object `_freeze` reads is the object it read last time."""

    key = ("witness-test", object())
    inner = [1, "a"]
    value = {"inner": inner, "nested": (Fraction(1, 3), frozenset({2, 3})), "set": {4, 5}, "kind": int, "deep": ((1, (2,)), [3])}
    first = _witnessed_digest(key, value)
    assert _witnessed_digest(key, value) == first
    inner.append(2)  # a list edited in place inside a dict
    second = _witnessed_digest(key, value)
    assert second != first
    value["set"].add(6)  # a set edited in place
    third = _witnessed_digest(key, value)
    assert third not in (first, second)
    value["deep"][1].append(4)  # a list inside a tuple: the tuple is not immutable, its items are walked
    fourth = _witnessed_digest(key, value)
    assert fourth not in (first, second, third)
    value["nested"] = (Fraction(1, 3), frozenset({2, 3}))  # rebound to an equal value: frozen again, the same digest
    assert _witnessed_digest(key, value) == fourth
    value["kind"] = str  # a class rebound
    assert _witnessed_digest(key, value) != fourth
    value["kind"] = int
    assert _witnessed_digest(key, value) == fourth


def test_a_miss_digests_the_packed_tree_so_a_bool_is_not_an_int():
    """`1 == True` and `0 == False` as frozen trees, not as their packed text: a constant rebound from one to the other is a new digest."""

    for before, after in ((1, True), (0, False), (True, 1), ((1, 2), (True, 2)), ([0], [False])):
        key = ("witness-bool", object())
        first = _witnessed_digest(key, before)
        assert _witnessed_digest(key, after) != first


def test_the_witness_reads_enum_members_and_fraction_slots_in_place():
    """An enum member's `_name_`/`_value_`, its class's module and qualified name, and a Fraction's slots are read by `_freeze`: an in-place
    edit of any of them is a new digest, also inside a tuple that would otherwise be proven immutable."""

    import enum

    class Mode(enum.Enum):
        A = 1
        B = (2, 3)

    class Weird(enum.Enum):  # a callable member of a mutable value: no qualified name of its own, its value is walked
        A = [1]

        def __call__(self):
            return 1

    third = Fraction(1, 3)
    value = (Mode.A, Mode.B, third)
    key = ("witness-enum", object())
    first = _witnessed_digest(key, value)
    assert _witnessed_digest(key, value) == first
    edits = (
        (Mode.A, "_value_", 7), (Mode.A, "_name_", "Z"), (Mode, "__qualname__", "Renamed"), (Mode, "__module__", "elsewhere"),
        (third, "_numerator", 2), (third, "_denominator", 5),
    )
    for target, name, replacement in edits:
        original = getattr(target, name)
        setattr(target, name, replacement)
        try:
            assert _witnessed_digest(key, value) != first, name
        finally:
            setattr(target, name, original)
        assert _witnessed_digest(key, value) == first
    weird, key = [Weird.A], ("witness-weird", object())
    first = _witnessed_digest(key, weird)
    Weird.A.value.append(2)
    assert _witnessed_digest(key, weird) != first


def test_a_witness_hit_does_not_freeze_and_a_value_without_a_witness_freezes_on_every_call(monkeypatch):
    @dataclasses.dataclass
    class Row:
        items: list

    frozen = []
    real = pins._freeze
    monkeypatch.setattr(pins, "_freeze", lambda value: frozen.append(value) or real(value))
    plain = [1, 2]
    for _ in range(3):
        pins._cached_value_digest(("witness-plain", id(plain)), plain)
    assert sum(item is plain for item in frozen) == 1  # frozen once; the witness answers the next two
    row = Row([1])
    rows = [row]
    key = ("witness-record", id(row))
    first = pins._cached_value_digest(key, rows)
    second = pins._cached_value_digest(key, rows)
    assert first == second and sum(item is rows for item in frozen) == 2  # a record has no witness: frozen on every call
    row.items.append(2)
    assert pins._cached_value_digest(key, rows) != first
    unsupported = [object()]
    for _ in range(2):
        with pytest.raises(TypeError):
            pins._cached_value_digest(("witness-unsupported", id(unsupported)), unsupported)


def _first_dataclass_row():
    file, name, _ = next(row for row in pins.CLASSES if dataclasses.is_dataclass(pins._resolve(row[0], row[1])))
    return file, name, pins._resolve(file, name)


def test_dataclass_field_schema_change_after_bind_is_out_of_contract_and_named_at_the_next_bind():
    """DENSITY_SHAPES_BOUND_ONCE_V1: the schema is taken when the class is bound (worker start); an in-place change of a BOUND class is out of contract
    (the per-call check does not see it), and the next bind (`pin.refresh` / `unbind`) names it."""

    file, name, cls = _first_dataclass_row()
    field = dataclasses.fields(cls)[0]
    original = field.compare
    pins.unbind()
    assert pins.runtime_stale() == ()
    try:
        field.compare = not original
        assert pins.runtime_stale() == ()
        pins.unbind()
        assert file + ":" + name + " (shape)" in pins.runtime_stale()
    finally:
        field.compare = original
        pins.unbind()
    assert pins.runtime_stale() == ()


def test_dataclass_field_schema_change_before_bind_refuses_by_name(monkeypatch):
    file, name, cls = _first_dataclass_row()
    field = dataclasses.fields(cls)[0]
    original = field.compare
    pin.refresh()
    try:
        field.compare = not original
        assert file + ":" + name + " (shape)" in pins.runtime_stale()
        pin.refresh()
        monkeypatch.setitem(pin._VERDICTS, "density", ("available",))
        with pytest.raises(pin.NativePortStale, match=name.split(".")[-1]):
            pin.require("density")
    finally:
        field.compare = original
        pin.refresh()
    assert pins.runtime_stale() == ()


def test_a_bound_class_is_not_digested_again_per_call(monkeypatch):
    pins.unbind()
    assert pins.runtime_stale() == ()

    def forbidden(*args):
        raise AssertionError("schema taken again on a warm call")

    monkeypatch.setattr(pins, "_class_digest", forbidden)
    monkeypatch.setattr(pins, "_class_shape", forbidden)
    assert pins.runtime_stale() == ()


def test_a_module_attribute_naming_another_class_is_stale_on_the_next_call(monkeypatch):
    file, name, cls = _first_dataclass_row()
    assert pins.runtime_stale() == ()
    owner = pins._module(file)
    parts = name.split(".")
    for part in parts[:-1]:
        owner = getattr(owner, part)
    impostor = dataclasses.make_dataclass(cls.__name__, [("other", int)])
    monkeypatch.setattr(owner, parts[-1], impostor)
    assert file + ":" + name + " (shape)" in pins.runtime_stale()
    monkeypatch.undo()
    assert pins.runtime_stale() == ()


def test_dataclass_method_code_change_is_stale():
    file, name, _ = next(row for row in pins.CLASSES if hasattr(pins._resolve(row[0], row[1]), "__post_init__"))
    method = pins._resolve(file, name).__post_init__
    original = method.__code__
    assert pins.runtime_stale() == ()
    try:
        method.__code__ = (lambda self: None).__code__
        assert file + ":" + name + " (shape)" in pins.runtime_stale()
    finally:
        method.__code__ = original
    assert pins.runtime_stale() == ()


def test_shared_source_helper_mutation_is_scoped(tmp_path):
    root = ROOT / "kernel/src/cftuv_envelope"
    files = {row[0] for rows in (pins.FUNCTIONS, pins.SOURCE_CONSTANTS, pins.SOURCE_ENUMS) for row in rows}
    for file in files:
        target = tmp_path / file
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((root / file).read_bytes())
    assert pins.stale_sources(tmp_path) == ()
    target = tmp_path / "reference/common.py"
    text = target.read_text(encoding="utf8")
    target.write_text(text + "\n# unrelated editable host detail\n", encoding="utf8")
    assert pins.stale_sources(tmp_path) == ()
    target.write_text(text.replace("def stable_id(", "def renamed_stable_id("), encoding="utf8")
    assert "reference/common.py:stable_id (missing/invalid)" in pins.stale_sources(tmp_path)


def test_live_drift_of_a_constant_is_reported_per_call_and_does_not_refuse_the_rust_product(monkeypatch):
    """CONTRACT_PARITY_V1: Density is a Rust-product stage; a moved constant of the frozen reference is drift named per call (`reference_drift`), not a refusal.
    A class shape the Rust side builds from still refuses (the `(shape)` tests above)."""

    pin.refresh()
    monkeypatch.setitem(pin._VERDICTS, "density", ("available",))
    module = pins._module("_authoring_intent.py")
    monkeypatch.setattr(module, "CANONICAL_RESTORATION_ARTIST_ERROR", 0)
    pin.require("density")
    assert pin.status("density") == "available"
    assert any("CANONICAL_RESTORATION_ARTIST_ERROR" in item for item in pin.reference_drift()["density"])
    monkeypatch.undo()
    pin.require("density")
    assert "density" not in pin.reference_drift(), "the drift is read again on every call"
    pin.refresh()


def test_dependency_version_refuses(monkeypatch):
    module = importlib.import_module("mpmath")
    monkeypatch.setattr(module, "__version__", "future")
    assert "mpmath:version" in pins.runtime_stale()


def test_the_pinned_versions_are_read_without_importing_the_packages():
    """SYMPY_LAZY_IMPORT_V1: the parent of the pool checks the SymPy and mpmath versions of the pin (`package_versions_stale`, `runtime_stale`) without
    importing them; a clean interpreter reads what the import would give and leaves both unloaded."""

    import os
    import subprocess

    script = "\n".join((
        "import importlib, importlib.util, sys",
        f"spec = importlib.util.spec_from_file_location('_standalone_density_pin', {str(ROOT / 'native/cftuv-python/python/cftuv_native/density_pin.py')!r})",
        "module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)",
        "read = {package: module.installed_version(package) for package, _ in module.VERSIONS}",
        "stale = module.package_versions_stale()",
        "loaded = [package for package, _ in module.VERSIONS if package in sys.modules]",
        "imported = {package: importlib.import_module(package).__version__ for package, _ in module.VERSIONS}",
        "print('VERSIONS', read == imported, stale, loaded)",
    ))
    environment = dict(os.environ, PYTHONPATH=str(ROOT / "kernel/src"))  # the reader is the kernel's (`cftuv_envelope._lazy_sympy`)
    completed = subprocess.run([sys.executable, "-c", script], capture_output=True, text=True, timeout=300, env=environment)
    assert completed.returncode == 0, completed.stderr
    assert completed.stdout.strip().splitlines()[-1] == "VERSIONS True () []"


def test_no_unrelated_shared_modules_are_whole_pinned():
    assert pin.DENSITY_FILES == pins.FILES
    assert pin.DENSITY_CLOSURE_DIGEST == pins.expected_closure_digest()
    for file in ("reference/common.py", "reference/compile.py", "_density_policy.py", "reference/direction_binding.py",
                 "reference/density_raw_v1.py", "reference/density_attach_v1.py", "reference/density_compile_v1.py"):
        assert file not in pins.FILES
    assert "reference/density_result_v1.py" in pins.FILES


def test_pin_metadata_remains_loadable_without_a_package():
    import importlib.util
    spec = importlib.util.spec_from_file_location("_standalone_density_pin", ROOT / "native/cftuv-python/python/cftuv_native/pin.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    assert module.OPERATION_FILES["density"] == pins.FILES


def test_transitive_numeric_file_change_is_rejected(tmp_path):
    root = ROOT / "kernel/src/cftuv_envelope"
    for file in pins.FILES:
        target = tmp_path / file
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes((root / file).read_bytes())
    assert pin.stale_files("density", tmp_path) == ()
    target = tmp_path / "reference/density_construct_v1.py"
    target.write_bytes(target.read_bytes() + b"\n# changed numeric admission\n")
    assert pin.stale_files("density", tmp_path) == ("reference/density_construct_v1.py",)


def test_density_identity_includes_expected_closure_only(monkeypatch):
    monkeypatch.setattr(pin, "digests", lambda operation, root=None: {"file": "digest"})
    previous = hashlib.sha256(b"file digest\n").hexdigest()
    for operation in pin.OPERATION_FILES:
        if operation != "density":
            assert pin.fingerprint(operation) == previous
    first = pin.fingerprint("density")
    assert first != previous
    monkeypatch.setattr(pin, "DENSITY_CLOSURE_DIGEST", "changed expected contract")
    assert pin.fingerprint("density") != first


# --------------------------------------------------------------------------
# DENSITY_SHAPES_BOUND_ONCE_V1 parity corpus: every pinned class, every perturbation the contract keeps, answered as the per-call reference answers
# --------------------------------------------------------------------------


def _reference_runtime_stale():
    """The per-call check before DENSITY_SHAPES_BOUND_ONCE_V1 (fc817d2d), verbatim but for the name: every class schema taken again on every call."""

    failures = []
    for package_name, wanted in pins.VERSIONS:
        try:
            if importlib.import_module(package_name).__version__ != wanted:
                failures.append(package_name + ":version")
        except (ImportError, AttributeError):
            failures.append(package_name + ":version (missing)")
    for file, qualified, wanted in pins.FUNCTIONS:
        try:
            if pins._source_digest(pins._resolve(file, qualified)) != wanted:
                failures.append(file + ":" + qualified + " (live)")
        except (ImportError, AttributeError, OSError, TypeError):
            failures.append(file + ":" + qualified + " (live missing/invalid)")
    for rows, reader, suffix in ((pins.CONSTANTS, pins._value_digest, "constant"), (pins.CLASSES, pins._class_digest, "shape")):
        for file, qualified, wanted in rows:
            try:
                value = pins._resolve(file, qualified)
                digest = pins._cached_value_digest((file, qualified), value) if suffix == "constant" else reader(value)
                if digest != wanted:
                    failures.append(file + ":" + qualified + " (" + suffix + ")")
            except (ImportError, AttributeError, OSError, TypeError, ValueError):
                failures.append(file + ":" + qualified + " (" + suffix + " missing/invalid)")
    for file, qualified, names, wanted in pins.ENUM_SUBSETS:
        try:
            if pins._cached_value_digest((file, qualified, names), pins._enum_subset(file, qualified, names)) != wanted:
                failures.append(file + ":" + qualified + " (enum subset)")
        except (ImportError, AttributeError, TypeError):
            failures.append(file + ":" + qualified + " (enum subset missing/invalid)")
    return tuple(failures)


def _owner(file, qualified):
    owner = pins._module(file)
    parts = qualified.split(".")
    for part in parts[:-1]:
        owner = getattr(owner, part)
    return owner, parts[-1]


def test_every_pinned_class_and_every_kept_perturbation_is_answered_as_the_per_call_reference(monkeypatch):
    checked = {"unchanged": 0, "rebound after bind": 0, "method code after bind": 0, "schema before bind": 0, "missing after bind": 0}

    def same(label):
        found = pins.runtime_stale()
        assert found == _reference_runtime_stale(), label
        return found

    pins.unbind()
    assert same("unchanged") == ()
    checked["unchanged"] += 1
    for file, qualified, _wanted in pins.CLASSES:
        cls = pins._resolve(file, qualified)
        owner, name = _owner(file, qualified)
        # the module attribute names another class: seen on the next call, without a rebind
        monkeypatch.setattr(owner, name, type(cls.__name__, (), {}))
        assert file + ":" + qualified + " (shape)" in same(f"{qualified} rebound")
        monkeypatch.undo()
        assert same(f"{qualified} restored") == ()
        checked["rebound after bind"] += 1
        # the attribute is gone: named missing/invalid on the next call
        monkeypatch.delattr(owner, name)
        assert file + ":" + qualified + " (shape missing/invalid)" in same(f"{qualified} deleted")
        monkeypatch.undo()
        assert same(f"{qualified} restored") == ()
        checked["missing after bind"] += 1
        # a checked method gets other code in place: seen on the next call
        for method_name in ("__post_init__", "validate_candidate"):  # literal: the checked methods of the contract, not the module's own list
            method = cls.__dict__.get(method_name)
            if method is None or not hasattr(method, "__code__"):
                continue
            original = method.__code__
            method.__code__ = (lambda self, *args, **kwargs: None).__code__
            try:
                assert file + ":" + qualified + " (shape)" in same(f"{qualified}.{method_name} code")
            finally:
                method.__code__ = original
            assert same(f"{qualified}.{method_name} restored") == ()
            checked["method code after bind"] += 1
        # the schema changed in place BEFORE the bind: named by both
        if dataclasses.is_dataclass(cls) and dataclasses.fields(cls):
            field = dataclasses.fields(cls)[0]
            original = field.compare
            pins.unbind()
            field.compare = not original
            try:
                assert file + ":" + qualified + " (shape)" in same(f"{qualified} schema before bind")
            finally:
                field.compare = original
                pins.unbind()
            assert same(f"{qualified} schema restored") == ()
            checked["schema before bind"] += 1
    assert checked["rebound after bind"] == checked["missing after bind"] == len(pins.CLASSES) and checked["method code after bind"] > 19 and checked["schema before bind"], checked


# --------------------------------------------------------------------------
# DENSITY_PIN_PROBE_WITNESS_V1: a warm call answers from its probes; every drift the full check sees is seen through them
# --------------------------------------------------------------------------


def test_a_warm_check_answers_from_its_probes_without_resolving_a_name(monkeypatch):
    # The counting chain is in place before the full check: the manifest records it, so the warm calls below are answered from the probes.
    calls = []
    original_chain, original_witness = pins._probed_chain, pins._witness
    monkeypatch.setattr(pins, "_probed_chain", lambda *args: calls.append(args[1]) or original_chain(*args))
    pins.unbind()
    assert pins.runtime_stale() == () and calls  # the full check, which records the probes
    calls.clear()
    assert pins.runtime_stale() == () and not calls
    # A rebound helper is a new check: the manifest no longer matches and the full check runs (and answers the same).
    monkeypatch.setattr(pins, "_witness", lambda *args: original_witness(*args))
    assert pins.runtime_stale() == () and calls
    monkeypatch.undo()
    pins.unbind()


# The names the full check reads that are not in the manifest by design: the pin tables (named in it directly), the caches and the probe
# record (state, refilled from the live objects: the answer does not depend on which dict holds them) and the warm path itself.
_MANIFEST_TABLES = {"VERSIONS", "FUNCTIONS", "CONSTANTS", "CLASSES", "ENUM_SUBSETS"}
_CHECK_STATE = {"_PROBED", "_SOURCE_CACHE", "_VALUE_CACHE", "_CLASS_CACHE", "_BOUND", "_MODULE_NAMES", "_QUALIFIED_PARTS"}
_WARM_PATH = {"_probed_answer", "_manifest", "_HELPERS"}


def _reachable_globals(module, start):
    """The module-level names read by `start` and by every module function it reads, transitively (the AST of the module's source)."""

    tree = ast.parse(inspect.getsource(module))
    functions = {node.name: node for node in tree.body if isinstance(node, ast.FunctionDef)}
    namespace = vars(module)
    seen, found, pending = set(), set(), [start]
    while pending:
        name = pending.pop()
        if name in seen:
            continue
        seen.add(name)
        node = functions[name]
        local = {item.arg for item in ast.walk(node) if isinstance(item, ast.arg)}
        local |= {item.id for item in ast.walk(node) if isinstance(item, ast.Name) and isinstance(item.ctx, ast.Store)}
        for item in ast.walk(node):
            if isinstance(item, ast.Name) and isinstance(item.ctx, ast.Load) and item.id not in local and item.id in namespace:
                found.add(item.id)
                if item.id in functions:
                    pending.append(item.id)
    return found


def test_the_manifest_holds_every_name_the_full_check_reads():
    """DENSITY_PIN_PROBE_WITNESS_V1 (review of PREPARE-5, H4): the warm answer is the recorded answer of the full check, so it relies on every
    name the full check reads; the manifest holds exactly those, besides the tables, the state and the warm path."""

    reached = _reachable_globals(pins, "runtime_stale")
    assert _MANIFEST_TABLES <= reached and {"_live_module", "_methods", "_immutable", "_value_digest", "_packed", "_class_shape", "_module"} <= reached
    assert len(set(pins._HELPERS)) == len(pins._HELPERS)
    assert set(pins._HELPERS) == reached - _MANIFEST_TABLES - _CHECK_STATE - _WARM_PATH


def _check_outcome(call):
    try:
        return ("answer", call())
    except Exception as error:  # noqa: BLE001 - the outcome of a rebound helper is compared, whatever it raises
        return ("raised", type(error).__name__, str(error))


@pytest.mark.parametrize("name", pins._HELPERS)
def test_a_rebound_manifest_name_declines_the_probes_and_answers_as_the_full_check(monkeypatch, name):
    """Each manifest name rebound after a warm call (a function to a stub that raises, a value to another object): the probes decline, and
    the call answers what a fresh full check answers with the same rebinding."""

    pins.unbind()
    assert pins.runtime_stale() == () and pins._probed_answer() == ()
    original = getattr(pins, name)

    def rebound(*args, **kwargs):
        raise TypeError("rebound " + name)

    monkeypatch.setattr(pins, name, rebound if callable(original) else object())
    try:
        assert pins._probed_answer() is None, name
        warm = _check_outcome(pins.runtime_stale)
        pins._PROBED.clear()
        assert _check_outcome(pins.runtime_stale) == warm, name
    finally:
        monkeypatch.undo()
        pins.unbind()
        pins._VALUE_CACHE.clear()
        pins._CLASS_CACHE.clear()
    assert pins.runtime_stale() == ()


def test_every_function_constant_module_and_version_drift_is_seen_through_the_probes(monkeypatch):
    def same(label):
        found = pins.runtime_stale()
        assert found == _reference_runtime_stale(), label
        return found

    pins.unbind()
    assert same("unchanged") == ()
    for file, qualified, _wanted in pins.FUNCTIONS:
        owner, name = _owner(file, qualified)
        monkeypatch.setattr(owner, name, lambda *args: None)
        assert file + ":" + qualified + " (live)" in same(f"{qualified} rebound")
        monkeypatch.undo()
        assert same(f"{qualified} restored") == ()
    for file, qualified, _wanted in pins.CONSTANTS:
        owner, name = _owner(file, qualified)
        monkeypatch.setattr(owner, name, ("another", "value"))
        assert file + ":" + qualified + " (constant)" in same(f"{qualified} rebound")
        monkeypatch.undo()
        assert same(f"{qualified} restored") == ()
        monkeypatch.delattr(owner, name)
        assert file + ":" + qualified + " (constant missing/invalid)" in same(f"{qualified} deleted")
        monkeypatch.undo()
        assert same(f"{qualified} restored") == ()
    # a constant's Fraction slot rebound in place: read on every call, through the walk
    for file, qualified, _wanted in pins.CONSTANTS:
        value = pins._resolve(file, qualified)
        if type(value) is Fraction:
            original = value._numerator
            value._numerator = original + 1
            try:
                assert file + ":" + qualified + " (constant)" in same(f"{qualified} numerator")
            finally:
                value._numerator = original
            assert same(f"{qualified} numerator restored") == ()
            break
    else:
        pytest.fail("no Fraction constant to rebind in place")
    # the module entry replaced in `sys.modules`: the probes no longer hold, the full check names what it reads
    file, qualified, _wanted = pins.FUNCTIONS[0]
    name = "cftuv_envelope." + file[:-3].replace("/", ".")
    monkeypatch.setitem(sys.modules, name, types.ModuleType(name))
    assert file + ":" + qualified + " (live missing/invalid)" in same("module replaced")
    monkeypatch.undo()
    assert same("module restored") == ()
    # a dependency's version string
    package_name, _version = pins.VERSIONS[0]
    monkeypatch.setattr(importlib.import_module(package_name), "__version__", "0.0.0")
    assert package_name + ":version" in same("version")
    monkeypatch.undo()
    assert same("version restored") == ()
