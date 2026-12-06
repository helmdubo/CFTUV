"""The run-time pin of the add-on's oracles (`cftuv_native.host_oracle`): an edit of an oracle the ports mirror, made in a copy of the add-on imported by a
fresh interpreter, makes the port decline `NativePortStale` naming the definitions the edit moved, and only those; the host then answers with its (edited)
oracle, the decline named and counted (`FALLBACKS`, `host_oracle.DECLINES`). The unedited copy is answered by the ports.

`graph_facts` (SNAPSHOT_HANDLE_V1) mirrors `envelope_snapshot_handle.evaluate_path` and what it calls; `content_key_digest` (CONTENT_KEY_NATIVE_V1) mirrors
`envelope_content_key._Encoder` and what it calls, the module's constants and `_HANDLERS` included (what a definition reads of its module is in its digest).
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]

try:
    import cftuv_native
except ImportError:  # pragma: no cover - the extension is not built here
    cftuv_native = None

needs_native = pytest.mark.skipif(
    cftuv_native is None or getattr(cftuv_native, "GRAPH_FACTS_SCHEMA", 0) != 1 or getattr(cftuv_native, "CONTENT_KEY_NATIVE_SCHEMA", 0) != 1,
    reason="расширение cftuv_native не собрано (или собрано без graph_facts и content_key_digest)",
)

_SNAPSHOT = ROOT / "kernel" / "fixtures" / "building_patch10_density4_v1" / "analysis_snapshot.json"

_PROBE = r"""
import hashlib, json, sys
from pathlib import Path
import cftuv_envelope as kernel
import cftuv_native
from cftuv import envelope_content_key as ck, envelope_snapshot_handle as sh
from cftuv_native import host_oracle

out = {"files": [ck.__file__, sh.__file__]}
out["content_key"] = host_oracle.verdict(host_oracle.CONTENT_KEY_OPERATION, host_oracle.CONTENT_KEY_FUNCTIONS, ck._fields)
out["graph_facts"] = host_oracle.verdict(host_oracle.GRAPH_FACTS_OPERATION, host_oracle.GRAPH_FACTS_FUNCTIONS, sh.evaluate_path)

named = [("value=", (5, "s", 2.5, None))]
key = ck._key_digest(ck._Encoder("rev", {}), ["head"], named, "NATIVE")
oracle = hashlib.sha256(("head\x1e" + "value=" + ck._Encoder("rev", {}).encode(named[0][1])).encode("utf-8")).hexdigest()
out["key_is_the_oracles"] = key == oracle
out["key_fallbacks"] = sorted(str(getattr(outcome, "value", outcome)) + ":" + operation for outcome, operation in ck.FALLBACKS)
out["key_counts"] = dict(ck.COUNTS)

snapshot = kernel.AnalysisSnapshotCodecV1.loads_with_compatibility_receipt(Path(sys.argv[1]).read_bytes()).record
paths = (("patch_domains", "#"), ("source_revision", "value"), ("missing", "@"))
lazy = sh.lazy_snapshot(cftuv_native.snapshot_pack(snapshot))
found = sh.facts_of(lazy, paths)
out["facts_are_the_oracles"] = found == [sh.evaluate_path(snapshot, path) for path in paths]
out["facts_fallbacks"] = sorted(str(getattr(outcome, "value", outcome)) + ":" + operation for outcome, operation in sh.FALLBACKS)
out["facts_counts"] = {name: sh.COUNTS[name] for name in ("facts", "facts_declined")}
out["declines"] = sum(host_oracle.DECLINES.values())
print(json.dumps(out))
"""

#: `(file, old, new, (stale content key definitions), (stale graph facts definitions))`: one edit of an oracle and what it moves.
_EDITS = (
    ("envelope_content_key.py", 'int: lambda self, value: f"i{value};"', 'int: lambda self, value: f"I{value};"', ("_Encoder", "_record_handler"), ()),
    ("envelope_content_key.py", 'return f"s{len(value)}:{value};"', 'return f"S{len(value)}:{value};"', ("_Encoder",), ()),
    ("envelope_content_key.py", '_REVISION_MARK = "\\x00R"', '_REVISION_MARK = "\\x00Q"', ("_Encoder",), ()),
    ("envelope_content_key.py", 'return f"e{type(value).__qualname__}.{value.name};"', 'return f"E{type(value).__qualname__}.{value.name};"', ("_enum_text",), ()),
    ("envelope_content_key.py", 'head = f"D{kind.__qualname__}["', 'head = f"R{kind.__qualname__}["', ("_record_handler",), ()),
    ("envelope_content_key.py", '_PATCH_FIELDS = frozenset({"patch_id", "neighbor_patch_id"})', '_PATCH_FIELDS = frozenset({"patch_id", "neighbor_patch_id", "owner"})', ("_record_handler",), ()),
    ("envelope_content_key.py", "names = tuple(item.name for item in dataclasses.fields(cls))", "names = tuple(sorted(item.name for item in dataclasses.fields(cls)))", ("_fields",), ()),
    ("envelope_content_key.py", "key = (self.revision, id(value), rank)", "key = (self.revision, id(value), rank, 0)", ("_shared_handler",), ()),
    ("envelope_snapshot_handle.py", "        return len(value)\n", "        return len(value) + 1000\n", (), ("evaluate_path",)),
    ("envelope_snapshot_handle.py", "return tuple(item.name for item in dataclasses.fields(value))", "return tuple(sorted(item.name for item in dataclasses.fields(value)))", (), ("_field_names",)),
    ("envelope_snapshot_handle.py", 'if rest == ("@",):\n        return None', 'if rest == ("@",):\n        return ()', (), ("_absent_class",)),
)


@needs_native
def test_an_edit_of_an_oracle_in_a_fresh_interpreter_makes_its_port_decline_by_name_and_the_host_answers(tmp_path):
    package = tmp_path / "cftuv"
    shutil.copytree(ROOT / "cftuv", package, ignore=shutil.ignore_patterns("__pycache__"))
    environment = dict(os.environ, PYTHONPATH=os.pathsep.join([str(tmp_path), str(ROOT / "kernel" / "src"), *(path for path in sys.path if path)]), PYTHONDONTWRITEBYTECODE="1")
    for name in ("PYTHONSAFEPATH", "CFTUV_CONTENT_KEY", "CFTUV_SNAPSHOT_HANDLE"):
        environment.pop(name, None)

    def probe() -> dict:
        done = subprocess.run([sys.executable, "-B", "-c", _PROBE, str(_SNAPSHOT)], env=environment, capture_output=True, text=True, cwd=str(tmp_path), timeout=600)
        assert done.returncode == 0, done.stderr[-3000:]
        found = json.loads(done.stdout.strip().splitlines()[-1])
        assert all(Path(file).resolve().is_relative_to(package.resolve()) for file in found["files"]), found["files"]
        return found

    clean = probe()
    assert clean["content_key"] == ["available"] and clean["graph_facts"] == ["available"], clean
    assert clean["key_is_the_oracles"] and clean["key_fallbacks"] == [] and clean["key_counts"]["native"] == 1, clean
    assert clean["facts_are_the_oracles"] and clean["facts_fallbacks"] == [] and clean["facts_counts"] == {"facts": 1, "facts_declined": 0} and clean["declines"] == 0, clean
    for file, old, new, key_stale, facts_stale in _EDITS:
        path = package / file
        text = path.read_text(encoding="utf-8")
        assert text.count(old) == 1, (file, old)
        path.write_text(text.replace(old, new), encoding="utf-8", newline="\n")
        try:
            found = probe()
        finally:
            path.write_text(text, encoding="utf-8", newline="\n")
        wanted_key = ["stale", [f"{file}:{name}" for name in key_stale]] if key_stale else ["available"]
        wanted_facts = ["stale", [f"{file}:{name}" for name in facts_stale]] if facts_stale else ["available"]
        assert found["content_key"] == wanted_key and found["graph_facts"] == wanted_facts, (old, found)
        # the host answers with its own (edited) oracle: the key and the facts are the edited oracle's, the decline named and counted
        assert found["key_is_the_oracles"] and found["facts_are_the_oracles"], (old, found)
        assert found["key_fallbacks"] == (["NATIVE_PORT_STALE:content_key_digest"] if key_stale else []), (old, found)
        assert found["key_counts"]["python" if key_stale else "native"] == 1, (old, found)
        assert found["facts_fallbacks"] == (["NATIVE_PORT_STALE:graph_facts"] if facts_stale else []), (old, found)
        assert found["facts_counts"] == ({"facts": 0, "facts_declined": 1} if facts_stale else {"facts": 1, "facts_declined": 0}), (old, found)
        assert found["declines"] == bool(key_stale) + bool(facts_stale), (old, found)
