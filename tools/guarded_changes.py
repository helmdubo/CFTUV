"""Что в изменении ослабляет проверки: список для владельца.

    python tools/guarded_changes.py <base> <head>

Печатает находки и выходит с кодом 1, если они есть. Решает владелец: .github/workflows/guarded-changes.yml
пропускает такой PR только меткой. Находка не значит, что правка плоха: она значит, что её должен увидеть человек.
"""

import json
import re
import subprocess
import sys
from collections import Counter
from pathlib import PurePosixPath

BUDGET = "scaffold/scaffold_core/tests/lattice_budget.json"
RULES = ("AGENTS.md", "pytest.ini", "scaffold/AGENTS.md", "scaffold/G0.md", "scaffold/SKILL.md",
         "scaffold/scaffold_core/layer_3_relations/roundoff.py", "tools/guarded_changes.py")
SWITCHED_OFF = re.compile(r"\b(xfail|skip|skipif|importorskip)\b")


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


def weakened_test(before, after):
    """Lines an existing test lost, wherever they stood, and the switches it gained. A moved line is not lost."""
    old, new = (Counter(line.strip() for line in text.splitlines() if line.strip()) for text in (before, after))
    return ([f"- {line}" for line in old - new if not line.startswith("#")]
            + [f"+ {line}" for line in new - old if SWITCHED_OFF.search(line)])


def findings(base, head):
    """{path: [what the owner has to see]} of head against its merge base with base."""
    start = _git("merge-base", base, head).decode().strip()
    fields = _git("diff", "--name-status", "--no-renames", "-z", start, head).decode("utf8").split("\0")
    found = {}
    for status, path in zip(fields[::2], fields[1::2]):
        if path in RULES or path.startswith(".github/"):
            found[path] = ["меняются сами правила или допуски"]
        elif "tests" not in PurePosixPath(path).parts or status == "A":
            continue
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
        for line in lines[:12]:
            print(f"    {line[:160]}")
        if len(lines) > 12:
            print(f"    ... ещё {len(lines) - 12}")
    print(f"\nНужно решение владельца, файлов: {len(found)}" if found else "Проверки не ослаблены.")
    return bool(found)


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf8")
    sys.exit(main(*sys.argv[1:]))
