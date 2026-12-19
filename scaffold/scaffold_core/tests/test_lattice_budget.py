"""
Layer: tests

Rules:
- The gate of the lattice scheme, no more decision places, is an executable budget.
- Count the decision places of scaffold_core outside tests by an AST walk, per group, category and file.
- Groups follow the phases: the lattice (Layers 2-4), the plan (pipeline, user_filters), the solver
  (Layer 5); shared code below them is its own group.
- A category of a group above its budget fails; below it fails too until the budget is lowered (a ratchet).
  The files behind each number must match lattice_budget.json exactly.
- A rewrite that only hides a place (an alias, a hoisted literal, a default argument, a getter key, a format
  spec, a predicate passed without a call) still counts it. Each place in the source counts once: a call of a
  function that wraps a predicate is not counted again, as a call of a function that compares with a named
  threshold is not (LAT-4). The tolerance predicates of roundoff are derived from it: every public function
  that decides by one of its constants.
- lattice_budget.json holds the budgets, the files behind them and the measures of the
  scheme each category decides.
- Its debts are what a later slice removes. They never grow: DEBTS is their number (a ratchet), each debt
  names the code that leaves with it, and every growth of a group is a debt.
- One tolerance per concept (LAT-4): the tolerance names are read only inside the predicates of roundoff, the
  concepts "прямая" and "прямой угол" of the lattice group have one owner each, and the retired names and the
  literals 0.996 and 0.2 are gone. That is the measure of LAT-4, not the sum of places: the places its
  predicates moved are noted in the lattice group and leave with LAT-5. Outside roundoff no ordering of the
  lattice group compares with an angle constant (pi, radians, degrees, a trig of a constant, under any alias) or
  a name bound to one, in its own module or the one it is imported from, and nothing reads roundoff by getattr;
  the one exception is a debt's anchor in its own file. Known limit: a predicate given a scaled input
  (angle_match(turn * 2 / 3)) is invisible to a static count; the behavioural band tests hold it.
- No production logic here.
"""

import ast
import json
import re
from collections import Counter
from pathlib import Path

import pytest

CORE = Path(__file__).resolve().parents[1]
BUDGET = Path(__file__).with_name("lattice_budget.json")
CATEGORIES = ("tolerance_calls", "float_thresholds", "named_threshold_compares", "raw_value_keys", "round_calls",
              "position_reads")
UNSIGNED = {0., 1.}  # a sign test or a unit bound is no threshold; 0.5 and 2.0 are
ANGLE_CALLS = {"radians", "degrees", "cos", "sin", "tan", "acos", "asin", "atan", "atan2"}
RAW_VALUES = {"length", "area", "shared_length", "chord_length", "span", "weight", "total"}
RAW_CONTAINERS = re.compile(r"length|area|weight|span|total|point|position")
ORDERING = (ast.Lt, ast.LtE, ast.Gt, ast.GtE)
ROUNDING = {"int", "floor", "ceil", "trunc"}
DIGITS = re.compile(r"\.\d")
POSITIONS = {"position", "start_position", "end_position"}
POSITION_LAYERS = ("layer_3_relations/", "layer_4_features/", "pipeline/", "layer_5_runtime/")
POSITION_EXEMPT = {"layer_5_runtime/uv_transfer.py", "layer_5_runtime/uv_quality.py", "pipeline/height_layout.py"}
DEBTS = 2  # CUT-8a paid the K5 seed, CUT-4 paid 3 (two graph relations, the axes of a patch), CUT-3 the classes of the up axis; 7 recorded by LAT-2, 2 by LAT-4 (K5 seed, the law at 5 degrees), 1 by LAT-5 (the spine graph, a long
# base for the lattice); LAT-5 paid 2 (Junction, the B-fields), LAT-6a 1 (the spine graph); a paid debt lowers it
GROUPS = {  # the three phases of the programme; the rest of the package is shared code below them
    "lattice": ("layer_2_geometry/", "layer_3_relations/", "layer_4_features/"),
    "plan": ("pipeline/", "user_filters/"),
    "solver": ("layer_5_runtime/",),
}


def _name(func):
    return func.id if isinstance(func, ast.Name) else func.attr if isinstance(func, ast.Attribute) else None


ROUNDOFF_FILE = CORE / "layer_3_relations" / "roundoff.py"


def roundoff_predicates(tree):
    """The public predicates of roundoff that decide by a tolerance (LAT-4 review, second round): a function
    that reads a module constant of roundoff, itself or through a function it calls, and decides, by an ordering
    or by a call of such a predicate. A mark (uncertain in its name) decides nothing; a measure compares nothing."""
    constants = {t.id for node in tree.body if isinstance(node, ast.Assign) for t in node.targets
                 if isinstance(t, ast.Name) and not isinstance(getattr(node.value, "value", None), str)}
    functions = {node.name: node for node in tree.body if isinstance(node, ast.FunctionDef)}
    called = {name: {_name(n.func) for n in ast.walk(f) if isinstance(n, ast.Call)} & set(functions)
              for name, f in functions.items()}
    reads = {name for name, f in functions.items()
             if any(isinstance(n, ast.Name) and n.id in constants for n in ast.walk(f))}
    while more := {name for name in functions if called[name] & reads} - reads:
        reads |= more
    ordering = {name for name, f in functions.items()
                if any(isinstance(n, ast.Compare) and any(isinstance(op, ORDERING) for op in n.ops)
                       for n in ast.walk(f))}
    public = {name for name in reads if not name.startswith("_") and "uncertain" not in name}
    decides = public & ordering
    while more := {name for name in public if called[name] & decides} - decides:
        decides |= more
    return decides


TOLERANCE_CALLS = roundoff_predicates(ast.parse(ROUNDOFF_FILE.read_text(encoding="utf-8"))) | {
    # the helpers outside roundoff that measure against a tolerance
    "isclose", "float32_radius", "direction_roundoff", "line_precision", "surface_turn_error", "tangent_mismatch",
    "max_station_error", "profile_translation", "interval_chord",
}


def _floats(node):
    """Float literals other than 0 and 1 under a node, by their place in the file."""
    places = {(n.lineno, n.col_offset) for n in ast.walk(node)
              if isinstance(n, ast.Constant) and type(n.value) is float and n.value not in UNSIGNED}
    powers = {(n.lineno, n.col_offset) for n in ast.walk(node)  # 10 ** -k
              if isinstance(n, ast.BinOp) and isinstance(n.op, ast.Pow)
              and isinstance(n.left, ast.Constant) and n.left.value == 10}
    return places | powers


def _raw_read(node):
    """A read of a raw length, area or position: an attribute, or a container named after one."""
    for n in ast.walk(node):
        if isinstance(n, ast.Attribute) and n.attr in RAW_VALUES:
            return True
        if isinstance(n, ast.Subscript) and RAW_CONTAINERS.search(_name(n.value) or ""):
            return True
        if (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "get"
                and RAW_CONTAINERS.search(_name(n.func.value) or "")):
            return True
    return False


def _raw_key(key):
    """A sort key or priority that orders by a raw value: a lambda, a getter or a bound lookup."""
    if isinstance(key, ast.Lambda):  # a subscript orders by whatever the entry holds, often a raw score
        return _raw_read(key.body) or any(isinstance(n, ast.Subscript) for n in ast.walk(key.body))
    if isinstance(key, ast.Call) and _name(key.func) in {"attrgetter", "itemgetter"}:
        return any(isinstance(a, ast.Constant) and isinstance(a.value, str)
                   and (a.value in RAW_VALUES or RAW_CONTAINERS.search(a.value)) for a in key.args)
    if isinstance(key, ast.Attribute) and key.attr in {"get", "__getitem__"}:
        return bool(RAW_CONTAINERS.search(_name(key.value) or ""))
    return False


def _tolerance_names(tree):
    """The counted predicates and their aliases, by import or by assignment. A function that wraps one is the
    place of its call, once; its own calls are not counted again (each place in the source counts once, LAT-4)."""
    names = set(TOLERANCE_CALLS)
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom):
            names |= {a.asname for a in node.names if a.asname and a.name in TOLERANCE_CALLS}
        elif isinstance(node, ast.Assign) and _name(node.value) in TOLERANCE_CALLS:
            names |= {t.id for t in node.targets if isinstance(t, ast.Name)}
    return names


def _references(tree, names):
    """Reads of a counted predicate other than the callee of a call: map(angle_match, xs), key=roundoff.is_line
    (an attribute only on an imported name: a record field of the same name is no predicate)."""
    callees = {id(n.func) for n in ast.walk(tree) if isinstance(n, ast.Call)}
    imported = {a.asname or a.name.split(".")[0] for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom))
                for a in n.names}
    return sum(id(n) not in callees and _name(n) in names and isinstance(n.ctx, ast.Load)
               and (isinstance(n, ast.Name) or (isinstance(n, ast.Attribute) and _name(n.value) in imported
                                                and isinstance(n.value, ast.Name)))
               for n in ast.walk(tree) if isinstance(n, (ast.Name, ast.Attribute)))


def _threshold_names(tree):
    """Names bound to a float threshold: module-level assignments of any case and float defaults."""
    names = set()
    for node in tree.body:
        targets = (node.targets if isinstance(node, ast.Assign)
                   else [node.target] if isinstance(node, ast.AnnAssign) else [])
        if getattr(node, "value", None) is not None and _floats(node.value):
            names |= {t.id for t in targets if isinstance(t, ast.Name)}
    for node in ast.walk(tree):
        if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            arguments = node.args.posonlyargs + node.args.args
            names |= {a.arg for a, d in zip(arguments[len(arguments) - len(node.args.defaults):], node.args.defaults)
                      if _floats(d)}
            names |= {a.arg for a, d in zip(node.args.kwonlyargs, node.args.kw_defaults)
                      if d is not None and _floats(d)}
    return names


def _named_threshold(compare, names):
    """A comparison against an UPPER_CASE name; an ordering also against an UPPER_CASE attribute
    (module.CONSTANT) or a name bound to a float threshold. An enum member compared for equality
    reads a relation kind, not a threshold."""
    ordering = any(isinstance(op, ORDERING) for op in compare.ops)
    for operand in (compare.left, *compare.comparators):
        for n in ast.walk(operand):
            if isinstance(n, ast.Name) and ((n.id.isupper() and len(n.id) > 1) or (ordering and n.id in names)):
                return True
            if ordering and isinstance(n, ast.Attribute) and n.attr.isupper() and len(n.attr) > 1:
                return True
    return False


def _rounding(call):
    """round(), a scale-and-truncate, or a format spec with digits."""
    called = _name(call.func)
    if called == "round" and isinstance(call.func, ast.Name):
        return True
    if called in ROUNDING and any(
            isinstance(n, ast.BinOp) and isinstance(n.op, (ast.Mult, ast.Div)) and any(
                isinstance(side, ast.Constant) and isinstance(side.value, (int, float)) and abs(side.value) >= 10
                for side in (n.left, n.right))
            for a in call.args for n in ast.walk(a)):
        return True
    if called == "format" and isinstance(call.func, ast.Name):
        return any(isinstance(a, ast.Constant) and isinstance(a.value, str) and DIGITS.search(a.value)
                   for a in call.args[1:])
    if called == "format" and isinstance(call.func, ast.Attribute) and isinstance(call.func.value, ast.Constant):
        return bool(re.search(r"\{[^}]*:[^}]*\.\d", str(call.func.value.value)))
    return False


def _count(tree, path):
    found = Counter()
    thresholds = set()
    positions = path.startswith(POSITION_LAYERS) and path not in POSITION_EXEMPT
    tolerance, threshold_names = _tolerance_names(tree), _threshold_names(tree)
    for node in tree.body:  # module-level constants of any case
        if isinstance(node, (ast.Assign, ast.AnnAssign)) and node.value is not None:
            thresholds |= _floats(node.value)
    for node in ast.walk(tree):
        if isinstance(node, ast.Compare):
            thresholds |= _floats(node)
            found["named_threshold_compares"] += _named_threshold(node, threshold_names)
        elif isinstance(node, ast.ClassDef):
            for item in node.body:
                if isinstance(item, (ast.Assign, ast.AnnAssign)) and item.value is not None:
                    thresholds |= _floats(item.value)
        elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef, ast.Lambda)):
            for default in (*node.args.defaults, *(d for d in node.args.kw_defaults if d is not None)):
                thresholds |= _floats(default)
        elif isinstance(node, ast.FormattedValue):
            found["round_calls"] += bool(node.format_spec and DIGITS.search(ast.unparse(node.format_spec)))
        elif isinstance(node, ast.Attribute):
            found["position_reads"] += positions and node.attr in POSITIONS
        elif isinstance(node, ast.Call):
            called, builtin = _name(node.func), isinstance(node.func, ast.Name)
            found["tolerance_calls"] += called in tolerance
            found["position_reads"] += positions and (called == "vertex_vector" or (
                called == "getattr" and any(isinstance(a, ast.Constant) and a.value in POSITIONS for a in node.args)))
            found["round_calls"] += _rounding(node)
            keys = [k.value for k in node.keywords if k.arg == "key"]
            sorting = (builtin and called in {"max", "min", "sorted"}) or (not builtin and called == "sort")
            found["raw_value_keys"] += sorting and any(_raw_key(key) for key in keys)
            found["raw_value_keys"] += (builtin and called in {"max", "min"} and not keys and len(node.args) == 1
                                        and isinstance(node.args[0], (ast.GeneratorExp, ast.ListComp))
                                        and _raw_read(node.args[0].elt))
            found["raw_value_keys"] += called in {"heappush", "heappushpop", "heapreplace"} and len(node.args) > 1 \
                and _raw_read(node.args[1])
            if called in ANGLE_CALLS:
                for argument in node.args:
                    thresholds |= _floats(argument)
    found["float_thresholds"] = len(thresholds)
    found["tolerance_calls"] += _references(tree, tolerance)
    return found


def group_of(path):
    """The phase group of a file: the lattice, the plan, the solver, or shared code below them."""
    return next((group for group, dirs in GROUPS.items() if path.startswith(dirs)), "shared")


def decision_places():
    """{group: {category: {file: count}}} over scaffold_core outside tests."""
    places = {group: {category: {} for category in CATEGORIES} for group in (*GROUPS, "shared")}
    for file in sorted(CORE.rglob("*.py")):
        path = file.relative_to(CORE).as_posix()
        if path.startswith("tests/"):
            continue
        for category, count in _count(ast.parse(file.read_text(encoding="utf-8")), path).items():
            if count:
                places[group_of(path)][category][path] = count
    return places


@pytest.fixture(scope="module")
def places():
    return decision_places()


@pytest.fixture(scope="module")
def budget():
    return json.loads(BUDGET.read_text(encoding="utf-8"))


@pytest.mark.parametrize("group", (*GROUPS, "shared"))
@pytest.mark.parametrize("category", CATEGORIES)
def test_decision_places_stay_within_the_lattice_budget(group, category, places, budget):
    found, limit, known = places[group][category], budget["budget"][group][category], budget["files"][group][category]
    total = sum(found.values())
    grown = {path: f"{known.get(path, 0)} -> {count}" for path, count in found.items() if count > known.get(path, 0)}
    where = f"{group} ({budget['groups'][group]['name']}) {category}"
    assert total <= limit, f"{where}: {total} decision places over the budget {limit}; grown: {grown}"
    assert total >= limit, f"{where}: {total} < {limit}: опусти бюджет до {total} (and the files in {BUDGET.name})"
    moved = {path: f"{known.get(path, 0)} -> {found.get(path, 0)}" for path in {*found, *known}
             if found.get(path, 0) != known.get(path, 0)}
    assert not moved, f"{where}: the same total in other files; update the files in {BUDGET.name}: {moved}"


def test_every_category_names_the_measures_it_decides(budget):
    measures = {"прямая", "прямой угол", "оси", "роли"}
    assert set(budget["measures"]) == set(CATEGORIES)
    assert all(names and set(names) <= measures for names in budget["measures"].values())
    assert set(budget["groups"]) == set(budget["budget"]) == set(budget["files"]) == {*GROUPS, "shared"}
    assert all(tuple(budget["groups"][group]["dirs"]) == dirs for group, dirs in GROUPS.items())
    for group in budget["budget"]:
        assert set(budget["budget"][group]) == set(budget["files"][group]) == set(CATEGORIES)
        assert all(sum(budget["files"][group][c].values()) == budget["budget"][group][c] for c in CATEGORIES)


def _defines(path, anchor):
    """The file holds the anchor: a class, function or imported or used name, or Class.field."""
    tree = ast.parse((CORE / path).read_text(encoding="utf-8"))
    owner, _, field = anchor.rpartition(".")
    if owner:
        return any(isinstance(node, ast.ClassDef) and node.name == owner and any(
            isinstance(item, ast.AnnAssign) and isinstance(item.target, ast.Name) and item.target.id == field
            for item in node.body) for node in ast.walk(tree))
    return any((isinstance(node, (ast.ClassDef, ast.FunctionDef)) and node.name == anchor)
               or (isinstance(node, ast.alias) and anchor in (node.name, node.asname))
               or (isinstance(node, ast.Name) and node.id == anchor) for node in ast.walk(tree))


def test_the_debts_do_not_grow_and_each_is_still_owed(budget):
    debts = budget["debts"]["entries"]
    assert len(debts) <= DEBTS, f"{len(debts)} debts over the {DEBTS} recorded: a debt is paid, not added"
    assert len(debts) >= DEBTS, f"{len(debts)} < {DEBTS} debts: lower DEBTS to {len(debts)}"
    for debt in debts:
        assert debt["removes"] and debt["why"] and re.fullmatch(r"LAT-\d+", debt["slice"]), debt
        assert debt["anchors"], f"{debt['removes']}: a debt names the code that leaves with it"
        # A debt is paid only when every anchor is gone; an anchor gone while others stay leaves the list.
        gone = [anchor for anchor in debt["anchors"] if not _defines(*anchor.split("::"))]
        assert len(gone) < len(debt["anchors"]), f"{debt['removes']}: every anchor is gone; the debt is paid, " \
                                                 "remove it and lower DEBTS"
        assert not gone, f"{debt['removes']}: {gone} is gone and the rest stays: drop it from the anchors, the debt " \
                         "is still owed"
    # A group grows only as a recorded debt.
    assert set(budget["growth"]) <= {debt.get("growth") for debt in debts}


@pytest.mark.parametrize("hidden,plain", [
    ("from r import structural_match as ok\nok(a, b)\nok(c, d)\n", "structural_match(a, b)\nstructural_match(c, d)\n"),
    ("lim = 1e-3\nif a < lim: pass\nif b < lim: pass\nif c < lim: pass\n",
     "if a < 1e-3: pass\nif b < 1e-3: pass\nif c < 1e-3: pass\n"),
    ("def f(x, lim=1e-3):\n    return x < lim\n", "def f(x):\n    return x < 1e-3\n"),
    ("from operator import attrgetter\nm = max(rs, key=attrgetter('length'))\n",
     "m = max(rs, key=lambda e: e.length)\n"),
    ("rs.sort(key=lambda e: -e.area)\n", "rs = sorted(rs, key=lambda e: -e.area)\n"),
    ("a = min(ls, key=lambda l: -lengths[l])\n", "a = min(ls, key=lambda l: -l.length)\n"),
    ("scores.sort(key=lambda entry: -entry[0])\n", "scores.sort(key=lambda entry: -entry.area)\n"),
    ("m = max(lengths[l] for l in ls)\n", "m = max(ls, key=lambda l: l.length).length\n"),
    ("k = int(x * 1e6 + .5)\n", "k = round(x, 6)\n"),
    ("k = f'{x:.9g}'\n", "k = round(x, 9)\n"),
    ("p = getattr(v, 'position')\n", "p = v.position\n"),
    ("if d > 1 - sin(.0436) ** 2 / 2: pass\n", "if d > cos(radians(5.)): pass\n"),
    ("if dot(a, b) > .5: pass\n", "if dot(a, b) > .51: pass\n"),
    ("class K:\n    LIMIT = 1e-3\n", "LIMIT = 1e-3\n"),
    ("if x < 10 ** -6: pass\n", "if x < 1e-6: pass\n"),
    ("if x < roundoff.STRUCTURAL_TOLERANCE: pass\n", "if x < 1e-4: pass\n"),
    ("from r import angle_match\nok = all(map(angle_match, xs))\n", "ok = all(angle_match(x) for x in xs)\n"),
    ("ok = angle_match\nok(a)\nok(b)\n", "angle_match(a)\nangle_match(b)\n"),
    ("from s import roundoff\nks = map(roundoff.angle_kind, ds)\n", "ks = [angle_kind(d) for d in ds]\n"),
])
def test_a_rewrite_never_hides_a_decision_place(hidden, plain):
    path = "layer_3_relations/x.py"
    assert sum(_count(ast.parse(hidden), path).values()) >= sum(_count(ast.parse(plain), path).values()) >= 1


def test_a_wrapper_counts_once_like_a_function_that_compares_with_a_named_threshold():
    # The symmetric rule (LAT-4): the place is the call of the predicate or the comparison, once; the calls of
    # the function that holds it are not places. Moving a comparison into a predicate moves the place only.
    path = "layer_3_relations/x.py"
    wrapped = "def ok(r, e):\n    return structural_match(r, e)\nok(a, b)\nok(c, d)\nok(e, f)\n"
    compared = "def ok(r):\n    return r < LIMIT\nok(a)\nok(c)\nok(e)\n"
    assert sum(_count(ast.parse(wrapped), path).values()) == sum(_count(ast.parse(compared), path).values()) == 1


def test_the_tolerance_predicates_are_the_deciding_public_functions_of_roundoff():
    # LAT-4 review, second round: the counted names follow roundoff.
    derived = roundoff_predicates(ast.parse(ROUNDOFF_FILE.read_text(encoding="utf-8")))
    assert {"structural_match", "relative_match", "angle_match", "angle_kind", "is_line", "is_direction_line",
            "is_parallel", "is_perpendicular", "is_same_direction", "is_surface_corner"} <= derived
    marks_and_measures = {"uncertain_near", "relative_uncertain", "angle_uncertain", "uncertain_within",
                          "line_measures", "structural_measures", "beyond_angle", "nearest_right", "corner_residual",
                          "vector_angle", "accumulated_turn"}
    assert not derived & marks_and_measures
    assert derived <= TOLERANCE_CALLS
    probe = ast.parse("from scaffold_core.layer_3_relations.roundoff import is_parallel\n"
                      "def _probe(u, v):\n    return is_parallel(u, v)\n")
    assert _count(probe, "layer_3_relations/relief.py")["tolerance_calls"] == 1


def test_a_record_field_named_like_a_predicate_is_no_reference():
    field = "def parity(self):\n    return {0: 1}.get(self.angle_kind)\n"
    assert _count(ast.parse(field), "layer_3_relations/x.py")["tolerance_calls"] == 0


# =========================================================================== LAT-4: one tolerance per concept

TAU_NAMES = {"STRUCTURAL_TOLERANCE", "ANGLE_TOLERANCE", "LINE_TURN_TOLERANCE", "RIGHT_CORNER_ANGLES"}
ROUNDOFF = "layer_3_relations/roundoff.py"
# The concepts of the scheme and the one name each is defined by: the reader of that name owns the concept.
CONCEPT_NAMES = {"прямая": "LINE_TURN_TOLERANCE", "прямой угол": "RIGHT_CORNER_ANGLES"}
OWNERS = {"прямая": "line_measures", "прямой угол": "nearest_right"}
RETIRED_NAMES = {  # the names LAT-4 removed: the old tolerances of one concept and their private predicates
    "DIRECTION_COMPATIBILITY_MIN_DOT", "ORTHOGONAL_MAX_ABS_DOT", "GEODESIC_STRAIGHT_TOLERANCE",
    "SURFACE_LINE_MAX_ACCUMULATED_TURN", "PLANAR_PATCH_MIN_NORMAL_DOT", "AXIS_CLASS_MIN_COS", "STRAIGHTNESS_TOLERANCE",
    "STITCH_DEFECT_TOLERANCE", "DIRECTION_STABLE_EPSILON", "is_surface_line", "run_corner_kind", "_dihedral_kind",
    "_is_direction_compatible", "_non_parallel",
}
RETIRED_LITERALS = {.996, .2}  # cos 5.13 degrees and |cos| 11.5 degrees


def _sources():
    for file in sorted(CORE.rglob("*.py")):
        path = file.relative_to(CORE).as_posix()
        if not path.startswith("tests/"):
            yield path, ast.parse(file.read_text(encoding="utf-8"))


def _readers(tree, names):
    """{name: {function}} of the functions (or <module>) that read each name."""
    readers = {}

    def walk(node, owner):
        for child in ast.iter_child_nodes(node):
            inner = child.name if isinstance(child, (ast.FunctionDef, ast.AsyncFunctionDef)) else owner
            if isinstance(child, ast.Name) and isinstance(child.ctx, ast.Load) and child.id in names:
                readers.setdefault(child.id, set()).add(owner)
            if isinstance(child, ast.Attribute) and child.attr in names:
                readers.setdefault(child.attr, set()).add(owner)
            walk(child, inner)

    walk(tree, "<module>")
    return readers


def test_the_tolerance_names_are_read_only_inside_the_predicates_of_roundoff():
    outside = {path: sorted(names) for path, tree in _sources() if path != ROUNDOFF
               for names in [set(_readers(tree, TAU_NAMES))] if names}
    imported = {path for path, tree in _sources() if path != ROUNDOFF and any(
        isinstance(node, ast.ImportFrom) and any(alias.name in TAU_NAMES for alias in node.names)
        for node in ast.walk(tree))}
    assert outside == {} and imported == set(), (outside, imported)
    readers = _readers(dict(_sources())[ROUNDOFF], TAU_NAMES)
    assert all("<module>" not in functions for functions in readers.values()), readers


def test_each_concept_of_the_lattice_has_one_owner():
    # The measure of the scheme (STUDY section 1.7): "прямая" and "прямой угол" in the group "решётка" equal 1.
    owners = {concept: set() for concept in CONCEPT_NAMES}
    for path, tree in _sources():
        if group_of(path) != "lattice":
            continue
        readers = _readers(tree, set(CONCEPT_NAMES.values()))
        for concept, name in CONCEPT_NAMES.items():
            owners[concept] |= {f"{path}::{function}" for function in readers.get(name, ())}
    assert {concept: len(functions) for concept, functions in owners.items()} == dict.fromkeys(CONCEPT_NAMES, 1)
    assert owners == {concept: {f"{ROUNDOFF}::{OWNERS[concept]}"} for concept in CONCEPT_NAMES}


def test_the_retired_names_and_literals_are_gone():
    found = {}
    for path, tree in _sources():
        for node in ast.walk(tree):  # a read, a definition or an import of a retired name (a record field may stay)
            name = (node.id if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load)
                    else node.name if isinstance(node, (ast.FunctionDef, ast.ClassDef, ast.alias)) else None)
            if name in RETIRED_NAMES:
                found.setdefault(path, set()).add(name)
            if (group_of(path) == "lattice" and isinstance(node, ast.Constant) and isinstance(node.value, float)
                    and node.value in RETIRED_LITERALS):
                found.setdefault(path, set()).add(repr(node.value))
        for node in ast.walk(tree):
            if isinstance(node, ast.Assign):
                for target in node.targets:
                    if isinstance(target, ast.Name) and target.id in RETIRED_NAMES:
                        found.setdefault(path, set()).add(target.id)
    assert found == {}


# The angle constants of the lattice (LAT-4 review, D). The tests above find the tau names; these find an angle
# that decides without them: an ordering with pi, radians(..), degrees(..), a trig of a constant or a name bound
# to one, and a getattr of roundoff. An alias of pi or an angle call (an import as, an assignment) is resolved,
# and a name another module binds to an angle constant is one where it is imported (LAT-4 review, second round).
# A known limit: a predicate given a scaled input (angle_match(turn * 2 / 3)) widens its tolerance and is no
# constant; the static count cannot see it, the behavioural band tests (test_tau_angle_band) hold it.
CONSTANT_ANGLE_CALLS = {"radians", "degrees", "cos", "sin", "tan"}
ANGLE_NAMES = CONSTANT_ANGLE_CALLS | {"pi"}
# The anchor of a LAT-6 debt (the law at 5 degrees; LAT-5 moved it), in its own file only; it leaves with the debt.
ANGLE_DEBTS = {("layer_3_relations/patch_chain_shape.py", "LAW_ERROR_MAX")}


def _module(path):
    return "scaffold_core." + path.removesuffix(".py").removesuffix("/__init__").replace("/", ".")


def _attribute(node):
    """module.name of an attribute read on a module alias, as angle_constant_names binds it."""
    return f"{node.value.id}.{node.attr}" if isinstance(node.value, ast.Name) else None


def _angle_aliases(tree):
    """{local name: pi or an angle call} of the aliases a module makes: an import as, an assignment of the name."""
    aliases = {}
    for n in ast.walk(tree):
        if isinstance(n, ast.ImportFrom) and n.module == "math":
            aliases |= {a.asname: a.name for a in n.names if a.asname and a.name in ANGLE_NAMES}
        elif isinstance(n, ast.Assign) and isinstance(n.value, (ast.Name, ast.Attribute)):
            if (name := _name(n.value)) in ANGLE_NAMES:
                aliases |= {t.id: name for t in n.targets if isinstance(t, ast.Name) and t.id != name}
    return aliases


def _constant(node, aliases, bound):
    """Numbers, pi and the names bound to an angle constant under arithmetic and the angle calls."""
    if isinstance(node, ast.Constant):
        return isinstance(node.value, (int, float))
    if isinstance(node, ast.Name):
        return aliases.get(node.id, node.id) == "pi" or node.id in bound
    if isinstance(node, ast.Attribute):
        return node.attr == "pi" or _attribute(node) in bound
    if isinstance(node, ast.BinOp):
        return _constant(node.left, aliases, bound) and _constant(node.right, aliases, bound)
    if isinstance(node, ast.UnaryOp):
        return _constant(node.operand, aliases, bound)
    return (isinstance(node, ast.Call) and aliases.get(_name(node.func), _name(node.func)) in CONSTANT_ANGLE_CALLS
            and all(_constant(a, aliases, bound) for a in node.args))


def _angle_constant(node, aliases=None, bound=frozenset()):
    """A constant expression that names an angle: pi, an angle call or a name bound to one is in it."""
    aliases = aliases or {}
    return _constant(node, aliases, bound) and any(
        aliases.get(_name(n), _name(n)) == "pi" or (isinstance(n, ast.Name) and n.id in bound)
        or (isinstance(n, ast.Attribute) and _attribute(n) in bound) or (isinstance(n, ast.Call) and aliases.get(_name(n.func), _name(n.func)) in CONSTANT_ANGLE_CALLS)
        for n in ast.walk(node) if isinstance(n, (ast.Name, ast.Attribute, ast.Call)))


def angle_constant_names(tree, path="", imported=None):
    """The names a module binds to an angle constant, with those it imports from a module that binds them
    (imported: {module: names}) and their attributes on an imported module, as "alias.name"."""
    aliases, imported = _angle_aliases(tree), imported or {}
    bound = set()
    for n in ast.walk(tree):
        if isinstance(n, ast.ImportFrom) and n.module:
            bound |= {a.asname or a.name for a in n.names if a.name in imported.get(n.module, ())}
            bound |= {f"{a.asname or a.name}.{name}" for a in n.names
                      for name in imported.get(f"{n.module}.{a.name}", ())}
        elif isinstance(n, ast.Import):
            bound |= {f"{a.asname}.{name}" for a in n.names if a.asname for name in imported.get(a.name, ())}
    while True:
        more = {t.id for n in ast.walk(tree) if isinstance(n, (ast.Assign, ast.AnnAssign)) and n.value is not None
                and _angle_constant(n.value, aliases, bound)
                for t in (n.targets if isinstance(n, ast.Assign) else [n.target]) if isinstance(t, ast.Name)}
        if more <= bound:
            return bound - {name for owner, name in ANGLE_DEBTS if owner == path}
        bound |= more


def module_angle_constants():
    """{module: the names it binds to an angle constant} over scaffold_core outside tests, through imports."""
    trees = dict(_sources())
    found = {}
    while True:
        now = {_module(path): {name for name in angle_constant_names(tree, "", found) if "." not in name}
               for path, tree in trees.items()}
        if now == found:
            return found
        found = now


def angle_constant_decisions(tree, path="", imported=None):
    """Lines where an ordering compares with an angle constant or a name bound to one, or getattr reads roundoff."""
    aliases, bound = _angle_aliases(tree), angle_constant_names(tree, path, imported)
    modules = {"roundoff"} | {a.asname for n in ast.walk(tree) if isinstance(n, (ast.Import, ast.ImportFrom))
                              for a in n.names if a.asname and a.name.rsplit(".", 1)[-1] == "roundoff"}
    found = []
    for n in ast.walk(tree):
        if isinstance(n, ast.Compare) and any(isinstance(op, ORDERING) for op in n.ops):
            if any(isinstance(sub, ast.expr) and _angle_constant(sub, aliases, bound)
                   for operand in (n.left, *n.comparators) for sub in ast.walk(operand)):
                found.append(n.lineno)
        elif isinstance(n, ast.Call) and _name(n.func) == "getattr" and n.args and _name(n.args[0]) in modules:
            found.append(n.lineno)
    return found


@pytest.fixture(scope="module")
def angle_constants():
    return module_angle_constants()


def test_no_angle_constant_decides_in_the_lattice_outside_roundoff(budget, angle_constants):
    found = {path: lines for path, tree in _sources() if group_of(path) == "lattice" and path != ROUNDOFF
             if (lines := angle_constant_decisions(tree, path, angle_constants))}
    assert found == {}
    anchors = {tuple(anchor.split("::")) for debt in budget["debts"]["entries"] for anchor in debt["anchors"]}
    assert ANGLE_DEBTS <= anchors, "the debt is paid: remove its anchor from ANGLE_DEBTS"
    assert all(name in angle_constants[_module(path)] for path, name in ANGLE_DEBTS)


ANGLE_BYPASSES = {  # the review's probes (LAT-4 review, D and the second round's bypass2.py)
    "getattr": ("from scaffold_core.layer_3_relations import roundoff as _module\n"
                "def _probe(a):\n    return a <= getattr(_module, 'ANGLE_' + 'TOLERANCE')\n"),
    "radians_of_an_int": "from math import radians\n_limit = radians(6)\ndef _probe(a):\n    return a <= _limit\n",
    "pi_fraction": "from math import pi\ndef _probe(a):\n    return abs(a - pi / 2) <= pi / 31\n",
    "right_target": "from math import pi\ndef _probe(a, b):\n    return abs(a - pi / 2) <= b\n",
    "cos_of_a_literal": "from math import cos\ndef _probe(u, v):\n    return u[0] * v[0] >= cos(0.0894)\n",
    "math_alias_attr": "import math as m\ndef _probe(a):\n    return a <= m.pi / 31\n",
    "pi_alias_lower": "from math import pi as half_turn\ndef _probe(a):\n    return abs(a - half_turn / 2) <= half_turn / 31\n",
    "radians_alias": "from math import radians as _r\n_limit = _r(5)\ndef _probe(a):\n    return a <= _limit\n",
    "radians_assigned": "from math import radians\n_r = radians\ndef _probe(a):\n    return a <= _r(5)\n",
    "a_bound_name_of_a_bound_name": "from math import pi\nhalf = pi / 2\nlimit = half / 31\ndef _probe(a):\n    return a <= limit\n",
    "law_name_reused": "from math import radians\nLAW_ERROR_MAX = radians(9)\ndef _probe(a):\n    return a <= LAW_ERROR_MAX\n",
}
IMPORTED_BYPASSES = {  # a name another module binds to an angle constant: (that module's source, the probe)
    "lowercase_from_shared": (
        "scaffold_core.core.diagnostics", "from math import radians as _r\nturn_limit = _r(5)\n",
        "from scaffold_core.core.diagnostics import turn_limit\ndef _probe(a):\n    return a <= turn_limit\n"),
    "law_name_imported": (
        "scaffold_core.layer_3_relations.patch_chain_shape", "from math import radians\nLAW_ERROR_MAX = radians(5.0)\n",
        "from scaffold_core.layer_3_relations.patch_chain_shape import LAW_ERROR_MAX\n"
        "def _probe(a):\n    return a <= LAW_ERROR_MAX\n"),
    "module_attribute": (
        "scaffold_core.core.diagnostics", "from math import radians\nturn_limit = radians(5)\n",
        "from scaffold_core.core import diagnostics as ev\ndef _probe(a):\n    return a <= ev.turn_limit * 2\n"),
}


@pytest.mark.parametrize("name", sorted(ANGLE_BYPASSES))
def test_an_angle_constant_or_a_getattr_of_roundoff_is_caught(name):
    assert angle_constant_decisions(ast.parse(ANGLE_BYPASSES[name]), "layer_3_relations/relief.py")


@pytest.mark.parametrize("name", sorted(IMPORTED_BYPASSES))
def test_a_name_another_module_binds_to_an_angle_constant_is_caught_where_it_is_imported(name):
    module, source, probe = IMPORTED_BYPASSES[name]
    imported = {module: angle_constant_names(ast.parse(source))}
    assert angle_constant_decisions(ast.parse(probe), "layer_3_relations/relief.py", imported)


def test_the_other_probes_of_the_second_round_are_caught_by_the_count_or_the_tau_names():
    # bypass2.py: a bare literal is a float threshold of the count; a tau name read at a module's top level (in
    # roundoff) or imported elsewhere fails the tau names test.
    bare = ast.parse("def _probe(a):\n    return a <= 0.0873\n")
    assert _count(bare, "layer_3_relations/relief.py")["float_thresholds"] == 1
    imported = ast.parse("from scaffold_core.layer_3_relations.roundoff import ANGLE_TOLERANCE\n"
                         "tau = ANGLE_TOLERANCE * 1.5\ndef _probe(a):\n    return a <= tau\n")
    assert _readers(imported, TAU_NAMES) == {"ANGLE_TOLERANCE": {"<module>"}}
    in_roundoff = ast.parse("ANGLE_TOLERANCE = 0.1\nturn_limit = ANGLE_TOLERANCE * 1.5\n")
    assert "<module>" in _readers(in_roundoff, TAU_NAMES)["ANGLE_TOLERANCE"]


def test_the_debt_of_the_law_is_excused_only_in_its_own_file():
    source = "from math import radians\nLAW_ERROR_MAX = radians(5.0)\ndef _probe(a):\n    return a > LAW_ERROR_MAX\n"
    assert not angle_constant_decisions(ast.parse(source), "layer_3_relations/patch_chain_shape.py")
    assert angle_constant_decisions(ast.parse(source), "layer_3_relations/relief.py")
