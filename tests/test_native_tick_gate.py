"""`tools/native_tick_gate.py compare` не проходит пусто: UNSUPPORTED, ноль MATERIALIZED, одно колесо при `--cross-wheel`, смесь колёс и меньше двух путей - провал."""

from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from tools import native_tick_gate as gate  # noqa: E402


def _write(path: Path, wheel: str, widths, *, mode: str = "reference", extra=()) -> str:
    records = [{"domain": "patch:1/domain:0", "mode": mode, "wheel": wheel, "widths": widths}, *extra]
    path.write_text("".join(json.dumps(record) + "\n" for record in records), encoding="utf-8")
    return str(path)


MATERIALIZED = [["cold", "MATERIALIZED", "a" * 64, "FALLBACK:NO_CERTIFICATE"], ["x1.005", "MATERIALIZED", "b" * 64, "FAST_HIT"]]


def test_equal_runs_of_two_wheels_pass(tmp_path, capsys):
    a = _write(tmp_path / "a.jsonl", "wheel-a", MATERIALIZED)
    b = _write(tmp_path / "b.jsonl", "wheel-b", MATERIALIZED)

    assert gate.compare([a, b, "--cross-wheel"]) == 0
    summary = json.loads(capsys.readouterr().out.splitlines()[0])
    assert summary["same"] == 2 and summary["sides"][0]["outcomes"] == {"MATERIALIZED": 2}


def test_equal_unsupported_digests_fail(tmp_path, capsys):
    widths = [*MATERIALIZED, ["x1.01", "MATERIALIZED", "UNSUPPORTED:a slope is not a float", "FAST_HIT"]]
    a = _write(tmp_path / "a.jsonl", "wheel-a", widths)
    b = _write(tmp_path / "b.jsonl", "wheel-b", widths)

    assert gate.compare([a, b]) == 1
    out = capsys.readouterr().out
    assert "UNSUPPORTED" in out and '"a slope is not a float": 1' in out


def test_no_materialized_width_fails(tmp_path):
    refused = [["cold", "COVERAGE_IS_NOT_EXACT", "c" * 64, ""]]
    a = _write(tmp_path / "a.jsonl", "wheel-a", refused)
    b = _write(tmp_path / "b.jsonl", "wheel-b", refused)

    assert gate.compare([a, b]) == 1


def test_prepare_refused_on_both_sides_fails(tmp_path):
    a = tmp_path / "a.jsonl"
    b = tmp_path / "b.jsonl"
    for path, wheel in ((a, "wheel-a"), (b, "wheel-b")):
        path.write_text(json.dumps({"domain": "d", "mode": "reference", "wheel": wheel, "widths": [], "prepare": "X"}) + "\n", encoding="utf-8")

    assert gate.compare([str(a), str(b)]) == 1


def test_the_same_wheel_on_both_sides_is_refused_when_cross_wheel_is_claimed(tmp_path):
    a = _write(tmp_path / "a.jsonl", "wheel-a", MATERIALIZED)
    b = _write(tmp_path / "b.jsonl", "wheel-a", MATERIALIZED)

    with pytest.raises(SystemExit, match="both runs come from the wheel"):
        gate.compare([a, b, "--cross-wheel"])
    assert gate.compare([a, b]) == 0


def test_a_file_mixing_wheels_or_without_identity_is_refused(tmp_path):
    other = {"domain": "patch:2/domain:0", "mode": "reference", "wheel": "wheel-c", "widths": MATERIALIZED}
    mixed = _write(tmp_path / "mixed.jsonl", "wheel-a", MATERIALIZED, extra=(other,))
    plain = _write(tmp_path / "plain.jsonl", "wheel-b", MATERIALIZED)
    with pytest.raises(SystemExit, match="mixes wheels"):
        gate.compare([mixed, plain])
    old = tmp_path / "old.jsonl"
    old.write_text(json.dumps({"domain": "patch:1/domain:0", "widths": MATERIALIZED}) + "\n", encoding="utf-8")
    with pytest.raises(SystemExit, match="no wheel identity"):
        gate.compare([str(old), plain])


def test_fewer_than_two_paths_is_a_usage_error(tmp_path):
    assert gate.compare([]) == 2
    assert gate.compare([_write(tmp_path / "a.jsonl", "wheel-a", MATERIALIZED)]) == 2


def test_native_mode_is_refused_until_the_tick_exists(tmp_path):
    assert gate.run(["tasks.xz", "--out", str(tmp_path / "x.jsonl"), "--mode", "native"]) == 2
