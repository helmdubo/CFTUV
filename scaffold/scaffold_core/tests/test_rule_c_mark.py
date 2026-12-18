"""
Layer: tests

Rules:
- Rule C (lattice programme, LAT-3): the tolerance decides a relation; the
  measurement error only marks it UNCERTAIN. No decision reads the mark.
- Guard it three ways. Lexically: outside the rule, the reports and the code
  that fills a mark, nothing reads a mark field, names it in a string or
  matches it in a pattern, and no counter kind is named again. By taint: no
  mark reaches a branch. By behaviour: flipping every mark changes nothing but
  the marks.
- The places where an error still decides outside the rule are listed with
  the slice that removes them; the list only shrinks.
- No production logic here.
"""

import ast
import re
import sys
from collections import Counter
from contextlib import contextmanager
from dataclasses import fields, is_dataclass
from pathlib import Path

import pytest

from scaffold_core.layer_3_relations import line_lattice, roundoff
from scaffold_core.layer_3_relations.roundoff import (
    STRUCTURAL_TOLERANCE, structural_match, uncertain_near, uncertain_reached, uncertain_within,
)
from scaffold_core.tests.test_bevel_joins import _corner
from scaffold_core.tests.test_lattice_invariance import (
    _bent_ring, _chamfered, _exact_ring, _stair, lattice_of, moved, plan_signature, relation_signature, relations,
    solve,
)
from scaffold_core.tests.test_rounded_paths import _rounded
from scaffold_core.tests.test_surface_precision import _panels
from scaffold_core.tests.test_window_transitions import _wall

CORE = Path(__file__).resolve().parents[1]
OWNER = "layer_3_relations/roundoff.py"
REPORTS = {"pipeline/inspection.py", "pipeline/uv_graph.py"}  # they show the mark, they decide nothing
# A file that declares a mark and fills it may read only these mark fields of its own records. The lattice
# (LAT-3) copies the mark of a corner it relates into its relation and marks a ring by the relations that close it;
# a spine link (LAT-6a) copies the mark of the lattice closure that decided it.
FILLERS = {"layer_3_relations/patch_chain_shape.py": {"uncertain_corner"},
           "layer_3_relations/line_lattice.py": {"uncertain"},
           "layer_3_relations/surface_paths.py": {"uncertain"}}
# The producers of a mark, read from the rule: every function of roundoff named after the mark, and (below, once
# the walk is defined) every function of roundoff that returns one.
MARK_CALLS = {node.name for node in ast.parse((CORE / OWNER).read_text(encoding="utf-8")).body
              if isinstance(node, ast.FunctionDef) and "uncertain" in node.name}
MUTATORS = {"append", "extend", "add", "update", "insert", "setdefault"}
BUILTINS = {"any", "all", "sum", "tuple", "list", "set", "frozenset", "zip", "max", "min", "sorted", "bool",
            "reversed", "enumerate", "iter", "next", "filter", "map", "int", "float", "abs"}


def _mark_field(name):
    return isinstance(name, str) and "uncertain" in name


def _name(node):
    return node.id if isinstance(node, ast.Name) else node.attr if isinstance(node, ast.Attribute) else None


def _marked(node, tainted, functions):
    """Whether an expression carries a mark: a mark call or field, a name or module function that carries one,
    or a builtin over one. Any other call is opaque: a record built with a mark in a field is no mark itself."""
    if isinstance(node, ast.Call):
        name = _name(node.func)
        if name in MARK_CALLS or name in functions:
            return True
        if isinstance(node.func, ast.Name) and name in BUILTINS:
            return any(_marked(a, tainted, functions) for a in (*node.args, *(k.value for k in node.keywords)))
        return isinstance(node.func, ast.Attribute) and _marked(node.func.value, tainted, functions)
    if isinstance(node, ast.Attribute):
        return _mark_field(node.attr) or _marked(node.value, tainted, functions)
    if isinstance(node, ast.Name):
        return node.id in tainted and isinstance(node.ctx, ast.Load)
    return any(_marked(child, tainted, functions) for child in ast.iter_child_nodes(node))


def _targets(node):
    """Names bound by an assignment target; a subscript or attribute store binds its base."""
    if isinstance(node, ast.Name):
        return {node.id}
    if isinstance(node, (ast.Tuple, ast.List)):
        return set().union(set(), *(_targets(n) for n in node.elts))
    if isinstance(node, (ast.Starred, ast.Subscript, ast.Attribute)):
        return _targets(node.value)
    return set()


def _taint(tree):
    """Names and module functions that carry a mark, to a fixpoint. Coarse on purpose: a name is one per module.
    A producer imported under another name is a producer."""
    tainted = set()
    functions = {alias.asname for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)
                 for alias in node.names if alias.asname and alias.name in MARK_CALLS}
    while True:
        before = len(tainted), len(functions)
        for n in ast.walk(tree):
            if isinstance(n, (ast.Assign, ast.AugAssign, ast.AnnAssign)) and n.value is not None:
                if _marked(n.value, tainted, functions):
                    for target in (n.targets if isinstance(n, ast.Assign) else [n.target]):
                        tainted |= _targets(target)
            elif isinstance(n, ast.NamedExpr) and _marked(n.value, tainted, functions):
                tainted |= _targets(n.target)
            elif isinstance(n, (ast.For, ast.comprehension)) and _marked(n.iter, tainted, functions):
                tainted |= _targets(n.target)
            elif (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr in MUTATORS
                  and any(_marked(a, tainted, functions) for a in n.args)):
                tainted |= _targets(n.func.value)
            elif isinstance(n, (ast.FunctionDef, ast.Lambda)):
                body = [n.body] if isinstance(n, ast.Lambda) else [
                    r.value for r in ast.walk(n) if isinstance(r, (ast.Return, ast.Yield)) and r.value is not None]
                if isinstance(n, ast.FunctionDef) and any(_marked(v, tainted, functions) for v in body):
                    functions.add(n.name)
        if (len(tainted), len(functions)) == before:
            return tainted, functions


MARK_CALLS |= _taint(ast.parse((CORE / OWNER).read_text(encoding="utf-8")))[1]


def _identity_with_none(node):
    return (isinstance(node, ast.Compare) and all(isinstance(op, (ast.Is, ast.IsNot)) for op in node.ops)
            and all(isinstance(c, ast.Constant) and c.value is None for c in node.comparators))


def mark_branches(tree):
    """Lines where a mark reaches a branch, a filter, a sort key or an index."""
    tainted, functions = _taint(tree)
    places = []
    for n in ast.walk(tree):
        tests = []
        if isinstance(n, (ast.If, ast.While, ast.IfExp, ast.Assert)):
            tests.append(n.test)
        elif isinstance(n, ast.comprehension):
            tests.extend(n.ifs)
        elif isinstance(n, ast.keyword) and n.arg == "key":
            tests.append(n.value)
        elif isinstance(n, ast.Subscript) and isinstance(n.ctx, ast.Load):
            tests.append(n.slice)
        elif isinstance(n, ast.Match):
            tests.append(n.subject)
        places += [t.lineno for t in tests if not _identity_with_none(t) and _marked(t, tainted, functions)]
    return sorted(set(places))


def _folded(node):
    """A string the expression spells from constants alone, or None."""
    if isinstance(node, ast.Constant) and isinstance(node.value, str):
        return node.value
    if isinstance(node, ast.BinOp) and isinstance(node.op, ast.Add):
        left, right = _folded(node.left), _folded(node.right)
        return None if left is None or right is None else left + right
    if isinstance(node, ast.JoinedStr):
        parts = [_folded(v) for v in node.values]
        return None if None in parts else "".join(parts)
    return None


def _counter_kinds():
    """The kinds production names as the first argument of uncertain_count."""
    kinds = set()
    for _, text in _production():
        for n in ast.walk(ast.parse(text)):
            if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "uncertain_count" and n.args:
                kinds.add(_folded(n.args[0]))
    return kinds - {None}


def mark_reads(tree, readable=frozenset(), kinds=frozenset()):
    """Lines that read a mark outside the rule: a mark field, a string naming one or the counter, a pattern."""
    docstrings = {id(n.value) for n in ast.walk(tree) if isinstance(n, ast.Expr)}
    counted = {id(n.args[0]) for n in ast.walk(tree)
               if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "uncertain_count" and n.args}
    places = []
    for n in ast.walk(tree):
        if isinstance(n, ast.Attribute) and isinstance(n.ctx, ast.Load) and _mark_field(n.attr):
            if n.attr not in readable:
                places.append(n.lineno)
        elif isinstance(n, ast.Name) and n.id == "UNCERTAIN_CODE":
            places.append(n.lineno)
        elif isinstance(n, ast.MatchClass) and any(_mark_field(a) for a in n.kwd_attrs):
            places.append(n.lineno)
        elif isinstance(n, (ast.Constant, ast.BinOp, ast.JoinedStr)) and id(n) not in docstrings | counted:
            text = _folded(n)  # a field is named by an identifier; a sentence for the user names none
            if text and ((text.isidentifier() and "uncertain" in text) or "STRUCTURAL_UNCERTAIN" in text
                         or text in kinds):
                places.append(n.lineno)
    return sorted(set(places))


def _production():
    for file in sorted(CORE.rglob("*.py")):
        path = file.relative_to(CORE).as_posix()
        if not path.startswith("tests/"):
            yield path, file.read_text(encoding="utf-8")


def _sources():
    """Every production file the guard reads: all but the rule and the reports."""
    return ((path, text) for path, text in _production() if path != OWNER and path not in REPORTS)


def test_no_decision_of_layers_two_to_five_the_plan_or_the_filter_reads_the_mark():
    found = {path: lines for path, text in _sources() if (lines := mark_branches(ast.parse(text)))}
    assert found == {}


def test_nothing_outside_the_rule_the_reports_and_the_fillers_reads_a_mark():
    kinds = _counter_kinds()
    assert kinds >= {"PROFILE_TRANSLATION", "WINDOW_CONTACT", "WINDOW_PLANAR", "STRIP_STRAIGHT_CONTACT"}
    found = {path: lines for path, text in _sources()
             if (lines := mark_reads(ast.parse(text), FILLERS.get(path, frozenset()), kinds))}
    assert found == {}


# The advisor's attempts to read a mark past the walk (LAT-3 review). Each is caught by one of the guards.
BYPASSES = {
    "if_uncertain_continue": "for relation in rels:\n    if relation.uncertain:\n        continue\n",
    "filter_lambda": "kept = tuple(filter(lambda r: not r.uncertain, rels))\nreturn_value = kept\n",
    "filter_into_record": "snap = Snapshot(corners=tuple(filter(lambda r: not r.uncertain, rels)))\n",
    "sorted_key_attrgetter": "from operator import attrgetter\nrs = sorted(rs, key=attrgetter('uncertain'))\n",
    "key_lambda": "rs = sorted(rs, key=lambda r: (r.uncertain, r.id))\n",
    "getattr": "if getattr(r, 'uncertain'):\n    pass\n",
    "getattr_name": "F = 'uncer' + 'tain'\nif getattr(r, F):\n    pass\n",
    "vars": "if vars(r)['uncertain']:\n    pass\n",
    "asdict": "import dataclasses\nif dataclasses.asdict(r)['uncertain']:\n    pass\n",
    "asdict_get": "from dataclasses import asdict\nif asdict(r).get('uncertain'):\n    pass\n",
    "boolop_return": "def corner(r):\n    return r.kind is RIGHT and not r.uncertain\n",
    "boolop_assign_to_record": "ok = r.kind is RIGHT and not r.uncertain\nout.append(Rec(ok=ok))\n",
    "comprehension_filter_via_zip": "kept = [r for r, m in zip(rs, [x.uncertain for x in rs]) if not m]\n",
    "compress": "import itertools\nkept = list(itertools.compress(rs, [not x.uncertain for x in rs]))\n",
    "dict_comp_drop": "kept = {r.id: r for r in rs if r.uncertain is False}\n",
    "multiply": "weight = 1.0 - 0.5 * r.uncertain\nrec = Rec(weight=weight)\n",
    "diag_read": "if any(d.code == 'STRUCTURAL_' + 'UNCERTAIN' for d in snapshot.diagnostics):\n    pass\n",
    "diag_kind": "if any(d.evidence.get('kind') == 'WINDOW_CONTACT' for d in snapshot.diagnostics):\n    pass\n",
    "diag_kind_fstring": "if any(d.message.startswith(f'WINDOW_CONTACT') for d in diagnostics):\n    pass\n",
    "ternary_in_call": "out.append(Rec(kind=OTHER if r.uncertain else r.kind))\n",
    "attribute_mark_other_name": "flag = r.uncertain\nif flag:\n    pass\n",
    "match_case": "match r:\n    case R(uncertain=True):\n        pass\n",
    "walrus_in_call": "out.extend(x for x in rs if (m := x.uncertain) is False)\n",
    "min_default": "best = min(rs, key=lambda r: r.uncertain)\n",
    "set_difference": "bad = {r for r in rs if r.uncertain}\n",
    "set_difference2": "bad = set(map(lambda r: r.id, filter(lambda r: r.uncertain, rs)))\n",
    "helper_of_another_module": "def is_sure(r):\n    return not r.uncertain\n",
    "parallel_field": "if rows[k].parallel_uncertain:\n    pass\n",
    "the_counter_code": "from scaffold_core.layer_3_relations.roundoff import UNCERTAIN_CODE\nx = UNCERTAIN_CODE\n",
    # The LAT-4 review: a wrapper of the rule and a producer under another name.
    "angle_uncertain_branch": "for r in rs:\n    if angle_uncertain(r.residual, r.error):\n        continue\n",
    "relative_uncertain_branch": "x = 1 if relative_uncertain(a, b, c) else 2\n",
    "alias_within": ("from scaffold_core.layer_3_relations.roundoff import uncertain_within as sure\n"
                     "for r in rs:\n    if sure(r.measures):\n        continue\n"),
    "alias_near_module": ("from scaffold_core.layer_3_relations import roundoff as r\n"
                          "if r.uncertain_near(a, b):\n    pass\n"),
}


@pytest.mark.parametrize("name", sorted(BYPASSES))
def test_every_known_way_to_read_a_mark_is_caught(name):
    tree = ast.parse(BYPASSES[name])
    assert mark_reads(tree, kinds=_counter_kinds()) or mark_branches(tree)


@pytest.mark.parametrize("path,anchor,line", [
    ("layer_5_runtime/islands.py", "segments, folds = a.segments, cut.segment_dihedrals",
     "folds = tuple(filter(lambda f: not getattr(f, 'uncertain', False), folds))"),
    ("layer_5_runtime/islands.py", "segments, folds = a.segments, cut.segment_dihedrals",
     "if any(f.uncertain for f in folds): return False"),
    ("layer_4_features/transitions.py", "error = straight_chord_error(facts[k])",
     "if getattr(pieces, 'uncer' + 'tain', False): continue"),
    ("layer_3_relations/surface_paths.py", "closure = found[0].closure if len(found) == 1 else None",
     "status = 'TURN' if closure is not None and closure.uncertain else status"),
    ("layer_3_relations/line_lattice.py", "residual = development_residual(angle, relation.angle_kind) * lever",
     "residual = residual if not uncertain_near(residual, error * lever) else 0."),
    ("layer_3_relations/patch_chain_shape.py", "corners = {i for i, t in enumerate(turns) if t and t.corner}",
     "corners = {i for i in corners if not turns[i].uncertain_corner}"),
])
def test_a_mark_injected_into_production_is_caught(path, anchor, line):
    text = (CORE / path).read_text(encoding="utf-8")
    start = text.index(anchor)
    end = text.index("\n", start) + 1
    indent = text[text.rfind("\n", 0, start) + 1:start]
    tree = ast.parse(text[:end] + indent + line + "\n" + text[end:])
    assert mark_reads(tree, FILLERS.get(path, frozenset()), _counter_kinds()) or mark_branches(tree)


# Where an error still decides outside the rule: (file, function) -> (count, the slice that removes it, why).
# Found by calls to roundoff_match and by comparisons with an error-named value or an error measure.
KNOWN_ERROR_DECISIONS = {
    ("layer_2_geometry/measures.py", "triangle_signs"): (1, "CERTIFICATE", "the sign of a stored area"),
    ("layer_3_relations/build.py", "_build_patch_adjacency"): (1, "NO_DECISION", "an index into a list of errors"),
    ("layer_3_relations/patch_chain_shape.py", "_piece_record"): (1, "RESIDUAL", "a law residual against 5 deg"),
    ("layer_3_relations/patch_chain_shape.py", "_piece_diagnostics"): (1, "RESIDUAL", "the same, a diagnostic"),
    ("layer_4_features/transitions.py", "_boundary_roles"): (1, "CERTIFICATE", "the sign of a winding, +-2 pi"),
    ("layer_5_runtime/islands.py", "_same_corner_support"): (3, "LAT-7", "roundoff_match joins corner supports"),
    ("layer_5_runtime/islands.py", "_station_proof"): (1, "LAT-6", "a normal error gates a stitch proof"),
    ("layer_5_runtime/islands.py", "_overlaps"): (1, "LAT-6", "a contact error widens the overlap limit"),
    ("layer_5_runtime/quilt_fill.py", "_uncertain_tip"): (1, "CERTIFICATE", "the sign of a tip triangle"),
    ("layer_5_runtime/relief_fill.py", "_free_tips"): (2, "LAT-10", "a storage step decides a free tip"),
    ("layer_5_runtime/skeleton.py", "_island_skeleton"): (2, "LAT-7", "run errors decide straight solver lines"),
    ("layer_5_runtime/slit_fill.py", "_separate"): (1, "LAT-10", "a storage step separates slit banks"),
    ("pipeline/bevel_joins.py", "_rank_contacts"): (1, "LAT-6", "an error ties contact lengths"),
    ("pipeline/height_layout.py", "_band_placement"): (1, "LAT-6", "roundoff_match picks a band direction"),
    ("pipeline/height_layout.py", "_reverse_tied_supports"): (1, "LAT-6", "roundoff_match ties supports"),
    ("pipeline/height_layout.py", "measure"): (1, "RESIDUAL", "a height residual, a diagnostic"),
    ("pipeline/patch_traits.py", "_profile"): (1, "LAT-6", "a fit error decides a profile trait"),
    ("pipeline/profile_rails.py", "_matches"): (1, "LAT-6", "errors separate rail points"),
    ("user_filters/build.py", "_swaps_wall_axes"): (2, "LAT-6", "a hinge angle error gates a wall swap"),
    ("user_filters/build.py", "_structural_axis"): (2, "LAT-6", "an uncertainty ties the filter axis"),
    ("user_filters/build.py", "near_limit"): (1, "LAT-6", "an error marks a patch near the filter limit"),
}
ERROR_NAME = re.compile(r"(^|_)(error|errors|uncertainty|roundoff)(_|$)", re.I)
ERROR_MEASURES = {"float32_radius", "direction_roundoff", "straight_chord_error", "radius", "float32_half_widths",
                  "polygon_vector_error", "surface_turn_error", "tangent_mismatch", "max_station_error",
                  "storage_step"}


def _error_valued(node):
    for n in ast.walk(node):
        if isinstance(n, (ast.Name, ast.Attribute)) and ERROR_NAME.search(_name(n)):
            return True
        if isinstance(n, ast.Call) and _name(n.func) in ERROR_MEASURES:
            return True
    return False


def error_decisions(tree):
    """(function, line) of every roundoff_match call and every ordering against an error-valued expression."""
    owner = {}
    for function in ast.walk(tree):
        if isinstance(function, (ast.FunctionDef, ast.AsyncFunctionDef)):
            for n in ast.walk(function):
                owner.setdefault(id(n), function.name) if n is function else owner.__setitem__(id(n), function.name)
    found = []
    for n in ast.walk(tree):
        if isinstance(n, ast.Call) and _name(n.func) == "roundoff_match":
            found.append((owner.get(id(n), "<module>"), n.lineno))
        elif (isinstance(n, ast.Compare) and any(isinstance(o, (ast.Lt, ast.LtE, ast.Gt, ast.GtE)) for o in n.ops)
              and _error_valued(n)):
            found.append((owner.get(id(n), "<module>"), n.lineno))
    return found


def test_the_places_where_an_error_still_decides_never_grow():
    found = Counter((path, function) for path, text in _production() if path != OWNER
                    for function, _ in error_decisions(ast.parse(text)))
    known = Counter({place: count for place, (count, _, _) in KNOWN_ERROR_DECISIONS.items()})
    assert found - known == Counter(), "a new place lets the error decide: decide by tau (rule C) instead"
    assert known - found == Counter(), "a known place is gone: remove it from KNOWN_ERROR_DECISIONS"
    # LAT-5 moved its places to the slices that remove them (study LAT-5 §4): island assembly and seams LAT-6,
    # island lines and groups LAT-7, the fillers LAT-10. Only moved: the places are the same.
    assert {label for _, label, _ in KNOWN_ERROR_DECISIONS.values()} <= {
        "LAT-6", "LAT-7", "LAT-10", "CERTIFICATE", "RESIDUAL", "NO_DECISION"}


@pytest.mark.parametrize("hidden", [
    "if r.uncertain:\n    pass\n",
    "m = uncertain_near(a, b)\nif m:\n    pass\n",
    "marks.append(uncertain_near(a, b))\nif marks:\n    pass\n",
    "def f(a, b):\n    return uncertain_near(a, b)\nx = 1 if f(a, b) else 2\n",
    "rs = sorted(rs, key=lambda r: r.uncertain)\n",
    "ys = [y for y in xs if y.uncertain_corner]\n",
    "for m in (uncertain_within(ms),):\n    assert m\n",
    "d[k] |= uncertain_near(a, b)\nwhile d:\n    pass\n",
    "x = table[r.uncertain]\n",
    "m = relative_uncertain(a, b, c)\nif m:\n    pass\n",
])
def test_the_walk_finds_a_mark_in_a_branch(hidden):
    assert mark_branches(ast.parse(hidden))


@pytest.mark.parametrize("plain", [
    "record = R(uncertain=uncertain_near(a, b))\n",
    "marks.append((k, uncertain_near(a, b)))\nif marks is None:\n    pass\nd = uncertain_count('K', marks)\n",
    "mark = any((uncertain_near(a, b), ok and uncertain_near(c, d)))\nif ok:\n    pass\n",
])
def test_the_walk_lets_a_mark_flow_into_a_record(plain):
    assert mark_branches(ast.parse(plain)) == []


def test_the_tolerance_decides_and_the_error_only_marks():
    tau = STRUCTURAL_TOLERANCE
    for residual, error, match, mark in ((.7, .6, True, True), (1.3, .6, False, True), (.3, .6, True, False),
                                         (1.7, .6, False, False), (.99, 0., True, False), (0., 5., True, True)):
        assert (structural_match(residual * tau, error * tau), uncertain_near(residual * tau, error * tau)) == (
            match, mark)
    # A conjunction can flip only if every member can pass and one is uncertain.
    assert uncertain_within([(.5 * tau, .1 * tau, tau), (.9 * tau, .2 * tau, tau)])
    assert not uncertain_within([(3. * tau, .1 * tau, tau), (.9 * tau, .2 * tau, tau)])
    assert not uncertain_within([(.5 * tau, .1 * tau, tau), (.2 * tau, .1 * tau, tau)])
    # Groups decided in order: a group after a failed one is not reached.
    groups = [[(3. * tau, .1 * tau)], [(.9 * tau, .2 * tau)]]
    assert not uncertain_reached(groups, [False, True])
    assert uncertain_reached(groups[::-1], [True, False])


@contextmanager
def flipped(mark):
    """Every mark of rule C set to `mark`: each producer, in the rule and in every module that bound it."""
    patched = []
    producers = {id(roundoff.uncertain_near), id(roundoff.uncertain_within)}
    for name, module in list(sys.modules.items()):
        if name.startswith("scaffold_core.") and not name.startswith("scaffold_core.tests"):
            for bound, value in list(module.__dict__.items()):  # under its own name or an alias
                if callable(value) and id(value) in producers:
                    patched.append((module, bound, value))
    for module, producer, _ in patched:
        setattr(module, producer, lambda *args, **kwargs: mark)
    try:
        yield
    finally:
        for module, producer, original in reversed(patched):
            setattr(module, producer, original)


def _unmarked(value):
    """A value with every mark field and STRUCTURAL_UNCERTAIN counter removed, for comparison."""
    if is_dataclass(value) and not isinstance(value, type):
        return tuple((f.name, _unmarked(getattr(value, f.name))) for f in fields(value) if not _mark_field(f.name))
    if isinstance(value, dict):
        return tuple(sorted((str(k), _unmarked(v)) for k, v in value.items()))
    if isinstance(value, (tuple, list, frozenset, set)):
        items = [_unmarked(v) for v in value if getattr(v, "code", None) != "STRUCTURAL_UNCERTAIN"]
        return tuple(sorted(items, key=repr)) if isinstance(value, (set, frozenset)) else tuple(items)
    return value


def _everything(source):
    """Relations, records, plan and UV of the automatic path, as values."""
    context, plan, result = solve(source)
    rel, features = context.relation_snapshot, context.feature_snapshot
    return {
        "signature": relation_signature(context), "plan": plan_signature(context, plan, result),
        "relations": _unmarked(rel), "features": _unmarked(features),
        "uv": tuple(sorted((v.patch_id, v.vertex_id, v.uv, v.pinned) for v in result.vertices)),
    }


CASES = {
    "bent ring 10 um at 200 m": lambda: _bent_ring(10, 200, 200.),
    "rounded k 4 at 200 m, 1 um": lambda: moved(_rounded(4, .3).source_snapshot, 0., 200., 1, 5),
    "stair 1 um rotated": lambda: moved(_stair(2., 4., 5., .15), 13., 64., 1, 3),
    "panels R 1940": lambda: _panels(.15, midpoint=.002, offset=(200, 80, 27)).source_snapshot,
    "exact ring": _exact_ring,
    "perforated wall with jambs": lambda: _wall().source_snapshot,
    "bevel strip with a split rail": lambda: _corner(cuts=("e1",))[0].source_snapshot,
    "chamfers a length tie apart 20 m out": lambda: moved(_chamfered(1.5e-4), 0., 20.),
}
REACHED = {  # a counter the flip must reach on that fixture
    "perforated wall with jambs": {"WINDOW_CONTACT", "WINDOW_PLANAR"},
    "bevel strip with a split rail": {"STRIP_STRAIGHT_CONTACT"},
}


@pytest.mark.parametrize("case", sorted(CASES))
def test_flipping_every_mark_changes_nothing_but_the_marks(case):
    source = CASES[case]()
    reference = _everything(source)
    for mark in (True, False):
        with flipped(mark):
            assert _everything(source) == reference
            context = relations(source)
            corners = context.relation_snapshot.run_corner_relations
            assert corners and {c.uncertain for c in corners} == {mark}  # the flip reached the records
            # And the lattice: every measured relation of a patch or a node, every ring that closes through
            # relations, every defect.
            mesh = lattice_of(context)
            paired = [r for p in mesh.patches for r in p.relations]
            paired += [r for rs in mesh.node_relations.values() for r in rs if r.angle is not None]
            assert paired and {r.uncertain for r in paired} == {mark}
            # The closures on the chords of the runs (LAT-6a), measured where the lattice decides them.
            closures = [r.closure for rs in mesh.node_relations.values() for r in rs if r.closure is not None]
            assert {c.uncertain for c in closures} <= {mark}
            assert {r.uncertain for r in mesh.rings if r.relations} | {d.uncertain for d in mesh.defects} <= {mark}
            # The length tiers: the seed of every support and the root of every region (LAT-4).
            assert {s.uncertain for p in mesh.patches for s in p.supports} | {r.uncertain for r in mesh.regions} == {
                mark}
            counted = {d.evidence["kind"] for d in context.feature_snapshot.diagnostics
                       if d.code == roundoff.UNCERTAIN_CODE}
            assert REACHED.get(case, set()) <= counted if mark else not counted
