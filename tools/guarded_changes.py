"""Что в изменении ослабляет проверки: список для координатора и Advisor.

    python tools/guarded_changes.py <base> <head>

Печатает находки и выходит с кодом 3, если они есть (1 и 2 — сбой самого скрипта, метка его не пропускает): .github/workflows/guarded-changes.yml
пропускает такой PR только меткой. Её ставит координатор, когда Advisor письменно назвал ослабление обоснованным.
Находка не значит, что правка плоха: она значит, что её должен проверить не автор. Правка договора ядра (NOTES) — сведение, кода 3 не даёт.
"""

import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import PurePosixPath

BUDGET = "scaffold/scaffold_core/tests/lattice_budget.json"
RULES = ("AGENTS.md", "scaffold/AGENTS.md", "scaffold/SKILL.md", "scaffold/docs/ROLES.md", "tests/test_architecture.py",
         "tools/guarded_changes.py")
NOTES = ("scaffold/G0.md",)  # printed, code 0
NOTE = "сведение: меняется договор ядра"
SETTINGS = ("conftest.py", "pytest.ini")  # wherever they are, new ones too: they can switch a whole folder off
CORE = "scaffold/scaffold_core/"
CHECKS = re.compile(r"\b(assert|raises|parametrize|approx)\b")
SWITCHED_OFF = re.compile(r"\b(xfail|skip|skipif|importorskip|except)\b|^\s*(return|continue)$")
THRESHOLD = re.compile(r"^_?[A-Z][A-Z0-9_]*\b[^=]*=.*\d")


def _git(*args):
    return subprocess.run(("git", "-c", "core.quotepath=off", *args), check=True, capture_output=True).stdout


def _text(commit, path):
    return _git("show", f"{commit}:{path}").decode("utf8", "replace")


def _numbers(value, path=()):
    """Every number of a nested record by its path."""
    if isinstance(value, dict):
        return {k: n for key, item in value.items() for k, n in _numbers(item, (*path, key)).items()}
    return {path: value} if isinstance(value, (int, float)) else {}


def raised_budget(before, after):
    """The counters that grew. A lowered budget is what a slice is for."""
    old, new = (_numbers(json.loads(text)["budget"]) for text in (before, after))
    return [f"{' / '.join(k)}: {old.get(k, 0)} -> {n}" for k, n in new.items() if n > old.get(k, 0)]


def _lines(text):
    """With their indent: a check put under a new condition is another check."""
    return Counter(line.rstrip() for line in text.splitlines() if line.strip() and not line.lstrip().startswith("#"))


def weakened_test(before, after):
    """The switches an existing test gained, then the lines it lost, checks first. A moved line is not lost."""
    old, new = _lines(before), _lines(after)
    lost = sorted(old - new, key=lambda line: not CHECKS.search(line))
    return [f"+ {line.strip()}" for line in new - old if SWITCHED_OFF.search(line)] + [f"- {line.strip()}" for line in lost]


def moved_threshold(before, after):
    """The named numbers of the core that changed."""
    return [f"- {line}" for line in _lines(before) - _lines(after) if THRESHOLD.search(line)]


def findings(base, head):
    """{path: [what has to be seen]} of head against its merge base with base."""
    start = _git("merge-base", base, head).decode().strip()
    fields = _git("diff", "--name-status", "--no-renames", "-z", start, head).decode("utf8").split("\0")
    found = {}
    for status, path in zip(fields[::2], fields[1::2]):
        parts = PurePosixPath(path).parts
        if path in RULES or parts[0] == ".github" or parts[-1] in SETTINGS:
            found[path] = ["меняются сами правила"]
        elif path in NOTES:
            found[path] = [NOTE]
        elif status == "A":
            continue
        elif not {"tests", "fixtures"} & set(parts):
            if status == "M" and path.startswith(CORE) and path.endswith(".py"):
                found[path] = moved_threshold(_text(start, path), _text(head, path))
        elif status == "D":
            found[path] = ["файл удалён"]
        elif path == BUDGET:
            found[path] = raised_budget(_text(start, path), _text(head, path))
        elif path.endswith(".py"):
            found[path] = weakened_test(_text(start, path), _text(head, path))
        else:
            found[path] = ["изменены эталонные данные"]
    return {path: lines for path, lines in found.items() if lines}


def main(base, head):
    found = findings(base, head)
    for path, lines in found.items():
        print(f"\n{path}")
        shown = max(12, sum(line[0] == "+" or bool(CHECKS.search(line)) for line in lines))
        for line in lines[:shown]:
            print(f"    {line[:160]}")
        if len(lines) > shown:
            print(f"    ... ещё {len(lines) - shown} строк без проверок")
    weakened = sum(lines != [NOTE] for lines in found.values())
    print(f"\nНужно «ослабление обосновано» от Advisor, файлов: {weakened}" if weakened else "\nПроверки не ослаблены.")
    return 3 if weakened else 0


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf8")
    sys.exit(main(*sys.argv[1:]))
