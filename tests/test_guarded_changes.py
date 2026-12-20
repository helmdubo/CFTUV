"""tools/guarded_changes.py: что обязан увидеть Advisor и о чём его не беспокоят."""

import importlib.util
import json
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
_spec = importlib.util.spec_from_file_location("guarded_changes", ROOT / "tools/guarded_changes.py")
guard = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(guard)

TEST = "tests/test_a.py"
START = {
    TEST: "def test_a():\n    x = value(skew=.0015)\n    assert x > .0005\n",
    "tests/data/mesh.json": "[1]\n",
    "core.py": "LIMIT = 1\n",
    guard.CORE + "solve.py": "DRIFT = 1.e-3\n",
    "scaffold/G0.md": "v1\n",
    guard.BUDGET: json.dumps({"budget": {"solver": {"round_calls": 7}}, "note": 1}),
}


def _found(tmp_path, monkeypatch, changes):
    """The findings for one commit of changes (None deletes a file) over START."""
    monkeypatch.chdir(tmp_path)

    def git(*args):
        subprocess.run(("git", "-c", "user.name=t", "-c", "user.email=t@t", "-c", "core.autocrlf=false", *args),
                       check=True, capture_output=True)

    def commit(files):
        for name, text in files.items():
            path = tmp_path / name
            if text is None:
                path.unlink()
            else:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text(text, encoding="utf8")
        git("add", "-A")
        git("commit", "-qm", "x")

    git("init", "-q")
    commit(START)
    git("branch", "base")
    commit(changes)
    git("branch", "work")
    git("checkout", "-q", "base")
    commit({"tests/test_a.py": "# main went on without this branch\n"})
    return guard.findings("base", "work")


@pytest.mark.parametrize("path, text, line", [
    (TEST, START[TEST].replace(".0005", ".00002"), "- assert x > .0005"),
    (TEST, START[TEST].replace(".0015", ".00009"), "- x = value(skew=.0015)"),  # weaker data, the same assert
    (TEST, "import pytest\n@pytest.mark.xfail\n" + START[TEST], "+ @pytest.mark.xfail"),
    (TEST, None, "файл удалён"),
    ("tests/data/mesh.json", "[2]\n", "изменены эталонные данные"),
    ("scaffold/G0.md", "v2\n", guard.NOTE),
    (".github/workflows/new.yml", "on: push\n", "меняются сами правила"),
    ("scaffold/conftest.py", "collect_ignore = ['tests']\n", "меняются сами правила"),
    (guard.CORE + "solve.py", "DRIFT = 2.e-3\n", "- DRIFT = 1.e-3"),
    (TEST, START[TEST].replace("    assert", "    if x:\n        assert"), "- assert x > .0005"),
    (TEST, START[TEST].replace("    assert", "    return\n    assert"), "+ return"),
    (TEST, "pytest.importorskip('numpy')\n" + START[TEST], "+ pytest.importorskip('numpy')"),
    (guard.BUDGET, START[guard.BUDGET].replace("7", "8"), "solver / round_calls: 7 -> 8"),
])
def test_a_weakened_check_is_shown(tmp_path, monkeypatch, path, text, line):
    assert _found(tmp_path, monkeypatch, {path: text}) == {path: [line]}


@pytest.mark.parametrize("changes", [
    {"core.py": "LIMIT = 2\n"},
    {"tests/test_b.py": "def test_b():\n    assert 1\n"},
    {TEST: START[TEST] + "    assert x < 1\n"},
    {TEST: "# moved\n" + "".join(reversed(START[TEST].splitlines(keepends=True)))},
    {guard.BUDGET: START[guard.BUDGET].replace("7", "6")},
])
def test_ordinary_work_calls_nobody(tmp_path, monkeypatch, changes):
    assert _found(tmp_path, monkeypatch, changes) == {}


@pytest.mark.parametrize("changes, code", [({TEST: None}, 3), ({"core.py": "LIMIT = 2\n"}, 0)])
def test_the_exit_code_tells_a_finding_from_a_failure(tmp_path, monkeypatch, changes, code):
    """The label lets code 3 pass and nothing else; a Python error gives 1."""
    _found(tmp_path, monkeypatch, changes)
    assert guard.main("base", "work") == code
    with pytest.raises(subprocess.CalledProcessError):
        guard.main("base", "no-such-commit")


@pytest.mark.parametrize("path", [
    "AGENTS.md", "scaffold/SKILL.md", "scaffold/docs/ROLES.md", "tests/test_architecture.py", "tools/guarded_changes.py",
    ".github/workflows/new.yml", "conftest.py", "scaffold/pytest.ini",
])
def test_a_change_of_the_rules_needs_the_label(tmp_path, monkeypatch, path):
    assert _found(tmp_path, monkeypatch, {path: "x\n"}) == {path: ["меняются сами правила"]}
    assert guard.main("base", "work") == 3


@pytest.mark.parametrize("path", ["scaffold/G0.md", "scaffold/AGENTS.md"])
@pytest.mark.parametrize("more, code", [({}, 0), ({TEST: None}, 3)])
def test_the_contract_of_the_core_is_a_note(tmp_path, monkeypatch, capsys, path, more, code):
    """The coordinator changes it without the label, and it is printed; beside a weakened check it hides nothing."""
    assert path in _found(tmp_path, monkeypatch, {path: "v2\n", **more})
    assert guard.main("base", "work") == code
    printed = capsys.readouterr().out
    assert path in printed and guard.NOTE in printed


def test_one_of_two_equal_checks_is_a_lost_check():
    assert guard.weakened_test("assert a\nassert a\n", "assert a\n") == ["- assert a"]


def test_every_guarded_file_exists():
    """A renamed file would drop out of the guard in silence."""
    assert all((ROOT / name).is_file() for name in (*guard.RULES, *guard.NOTES, guard.BUDGET))
