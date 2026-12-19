"""The U and S buttons load no display code: what the overlay and Inspect UV Graph show is loaded when they open."""

import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DISPLAY = "scaffold_core.pipeline.display"
PROBE = f"""
import importlib.util, sys
sys.path[:0] = [{str(ROOT)!r}, {str(ROOT / "scaffold")!r}, {str(ROOT / "kernel" / "src")!r}]
spec = importlib.util.spec_from_file_location("stubs", {str(ROOT / "tests" / "conftest.py")!r})
spec.loader.exec_module(importlib.util.module_from_spec(spec))
from cftuv import envelope_wall_cut as bridge
shown = lambda: sorted(name for name in sys.modules if name.startswith({DISPLAY!r}))
bridge._scaffold(bands=True)
bridge._scaffold(bevels=True, join_bevels=True, bands=True)
bridge._scaffold(marks=True)
print("buttons", shown())
bridge._scaffold(graph=True)
print("graph", len(shown()) > 0)
"""


def test_the_buttons_load_no_display_module():
    # A fresh interpreter: this one has loaded the display for other tests.
    done = subprocess.run([sys.executable, "-B", "-c", PROBE], capture_output=True, text=True, timeout=120,
                          env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"})
    assert done.returncode == 0, done.stderr
    assert done.stdout.split("\n")[:2] == ["buttons []", "graph True"]


def test_one_place_of_the_add_on_loads_the_display():
    named = {path.name: text.count("pipeline.display") for path in (ROOT / "cftuv").glob("*.py")
             if "pipeline.display" in (text := path.read_text(encoding="utf-8"))}
    assert set(named) == {"envelope_wall_cut.py"}
