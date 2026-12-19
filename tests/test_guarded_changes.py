"""tools/guarded_changes.py: что обязан увидеть владелец и о чём его не беспокоят."""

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
    git("tag", "base")
    commit(changes)
    return guard.findings("base", "HEAD")


@pytest.mark.parametrize("path, text, line", [
    (TEST, START[TEST].replace(".0005", ".00002"), "- assert x > .0005"),
    (TEST, START[TEST].replace(".0015", ".00009"), "- x = value(skew=.0015)"),  # weaker data, the same assert
    (TEST, "import pytest\n@pytest.mark.xfail\n" + START[TEST], "+ @pytest.mark.xfail"),
    (TEST, None, "файл удалён"),
    ("tests/data/mesh.json", "[2]\n", "изменены эталонные данные"),
    ("scaffold/G0.md", "v2\n", "меняются сами правила или допуски"),
    (".github/workflows/new.yml", "on: push\n", "меняются сами правила или допуски"),
    (guard.BUDGET, START[guard.BUDGET].replace("7", "8"), "solver / round_calls: 7 -> 8"),
])
def test_a_weakened_check_is_shown_to_the_owner(tmp_path, monkeypatch, path, text, line):
    assert _found(tmp_path, monkeypatch, {path: text}) == {path: [line]}


@pytest.mark.parametrize("changes", [
    {"core.py": "LIMIT = 2\n"},
    {"tests/test_b.py": "def test_b():\n    assert 1\n"},
    {TEST: START[TEST] + "    assert x < 1\n"},
    {TEST: "# moved\n" + "".join(reversed(START[TEST].splitlines(keepends=True)))},
    {guard.BUDGET: START[guard.BUDGET].replace("7", "6")},
])
def test_ordinary_work_does_not_call_the_owner(tmp_path, monkeypatch, changes):
    assert _found(tmp_path, monkeypatch, changes) == {}


def test_every_guarded_file_exists():
    """A renamed file would drop out of the guard in silence."""
    assert all((ROOT / name).is_file() for name in (*guard.RULES, guard.BUDGET))
